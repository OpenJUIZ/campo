use std::collections::{BTreeMap, HashMap, HashSet};
use std::sync::mpsc::{self, RecvTimeoutError};
use std::sync::Arc;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use sim_physics::{
    load_urdf_into_engine, validate_dt, JointLimit, JointTarget, JointType, LoadedUrdfModel,
    PhysicsEngine, PhysicsError, Pose, RapierPhysicsEngine, UrdfLoadOptions,
};
use sim_urdf::{JointTypeInfo, ModelStructure};
use tokio::sync::{oneshot, watch};

/// Default fixed simulation timestep (60 Hz).
pub const DEFAULT_SIM_DT: f64 = 1.0 / 60.0;

/// Upper bound on steps allowed in a single `step` request to avoid runaway CPU blocking.
pub const MAX_STEP_COUNT: u32 = 10_000;

/// Factory function that constructs an engine-agnostic [`PhysicsEngine`] instance.
pub type EngineFactory = Box<dyn Fn() -> Box<dyn PhysicsEngine> + Send + Sync>;

/// Observer notified synchronously whenever the physics engine advances a step or resets.
pub trait SimStepObserver: Send + Sync {
    /// Invoked immediately after a single physics step of `dt` seconds completes.
    fn on_step(&self, dt: f64);

    /// Invoked when the simulation world is reset, loaded, or unloaded.
    fn on_reset(&self);
}

/// Execution state of the simulation loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SimStatus {
    Paused,
    Running,
}

/// World-space pose of a simulated body/link in URDF Z-up coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimObjectPose {
    pub id: String,
    pub position: [f64; 3],
    pub rotation: [f64; 4],
}

/// Kinematic and dynamic snapshot of a single joint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimJointState {
    pub name: String,
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
}

/// Detailed joint metadata, kinematic/dynamic state, and active actuator target.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimJointInfo {
    pub name: String,
    pub joint_type: JointType,
    pub actuated: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limit: Option<JointLimit>,
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
    pub target: JointTarget,
}

/// Snapshot of all joints in the currently loaded simulation model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimJointsSnapshot {
    pub model_id: Option<String>,
    pub sim_time: f64,
    pub joints: Vec<SimJointInfo>,
}

/// Point-in-time snapshot of the simulation world and control status.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SimStateSnapshot {
    pub status: SimStatus,
    pub sim_time: f64,
    pub dt: f64,
    pub model_id: Option<String>,
    pub objects: Vec<SimObjectPose>,
    pub joints: Vec<SimJointState>,
}

/// Options accepted when loading a URDF model into the simulation world.
#[derive(Debug, Clone, PartialEq)]
pub struct SimLoadParams {
    pub fix_base: bool,
    pub add_ground_plane: bool,
    pub ground_height: f64,
    pub base_pose: Pose,
}

impl Default for SimLoadParams {
    fn default() -> Self {
        Self {
            fix_base: true,
            add_ground_plane: true,
            ground_height: 0.0,
            base_pose: Pose::identity(),
        }
    }
}

impl SimLoadParams {
    pub fn to_urdf_load_options(&self) -> UrdfLoadOptions {
        UrdfLoadOptions::default()
            .with_fix_base(self.fix_base)
            .with_ground_plane(self.add_ground_plane)
            .with_ground_height(self.ground_height)
            .with_base_pose(self.base_pose)
    }
}

/// Errors returned by [`SimManager`] operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SimError {
    InvalidArgument(String),
    NotFound(String),
    Internal(String),
}

impl std::fmt::Display for SimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidArgument(msg) | Self::NotFound(msg) | Self::Internal(msg) => {
                f.write_str(msg)
            }
        }
    }
}

impl std::error::Error for SimError {}

impl From<PhysicsError> for SimError {
    fn from(err: PhysicsError) -> Self {
        match err {
            PhysicsError::InvalidArgument(msg)
            | PhysicsError::InvalidJointConnection { reason: msg, .. } => {
                Self::InvalidArgument(msg)
            }
            PhysicsError::UnsupportedJointType(jt) => {
                Self::InvalidArgument(format!("unsupported joint type: {jt:?}"))
            }
            PhysicsError::BodyNotFound(h) => Self::NotFound(format!("body not found: {h}")),
            PhysicsError::JointNotFound(h) => Self::NotFound(format!("joint not found: {h}")),
            PhysicsError::EngineFailure(msg) => Self::Internal(msg),
        }
    }
}

#[derive(Debug, Clone)]
struct JointMeta {
    name: String,
    joint_type: JointType,
    limit: Option<JointLimit>,
}

struct LoadedModelState {
    model_id: String,
    structure: ModelStructure,
    options: UrdfLoadOptions,
    loaded: LoadedUrdfModel,
    joint_meta: Vec<JointMeta>,
    joint_targets: BTreeMap<String, JointTarget>,
}

impl LoadedModelState {
    fn new(
        model_id: String,
        structure: ModelStructure,
        options: UrdfLoadOptions,
        loaded: LoadedUrdfModel,
    ) -> Self {
        let joint_meta = build_joint_meta(&structure);
        let joint_targets = default_joint_targets(&joint_meta);
        Self {
            model_id,
            structure,
            options,
            loaded,
            joint_meta,
            joint_targets,
        }
    }

    fn reset_targets(&mut self) {
        self.joint_targets = default_joint_targets(&self.joint_meta);
    }

    fn joint_meta_by_name(&self, name: &str) -> Option<&JointMeta> {
        self.joint_meta.iter().find(|meta| meta.name == name)
    }
}

fn build_joint_meta(structure: &ModelStructure) -> Vec<JointMeta> {
    structure
        .joints
        .iter()
        .filter_map(|joint| {
            let joint_type = match joint.joint_type {
                JointTypeInfo::Revolute => JointType::Revolute,
                JointTypeInfo::Continuous => JointType::Continuous,
                JointTypeInfo::Prismatic => JointType::Prismatic,
                JointTypeInfo::Fixed => JointType::Fixed,
                JointTypeInfo::Spherical => JointType::Spherical,
                JointTypeInfo::Floating => JointType::Floating,
                JointTypeInfo::Planar => return None,
            };
            let limit = joint.limit.as_ref().map(|lim| {
                let (lower, upper) = if lim.lower <= lim.upper {
                    (lim.lower, lim.upper)
                } else {
                    (lim.upper, lim.lower)
                };
                JointLimit {
                    lower,
                    upper,
                    max_effort: (lim.effort > 0.0).then_some(lim.effort),
                    max_velocity: (lim.velocity > 0.0).then_some(lim.velocity),
                }
            });
            Some(JointMeta {
                name: joint.name.clone(),
                joint_type,
                limit,
            })
        })
        .collect()
}

fn default_joint_targets(joint_meta: &[JointMeta]) -> BTreeMap<String, JointTarget> {
    joint_meta
        .iter()
        .map(|meta| (meta.name.clone(), JointTarget::Free))
        .collect()
}

enum SimCommand {
    Load {
        model_id: String,
        structure: ModelStructure,
        options: Box<UrdfLoadOptions>,
        reply: oneshot::Sender<Result<SimStateSnapshot, SimError>>,
    },
    Unload {
        only_if_model_id: Option<String>,
        reply: oneshot::Sender<SimStateSnapshot>,
    },
    Play {
        reply: oneshot::Sender<SimStateSnapshot>,
    },
    Pause {
        reply: oneshot::Sender<SimStateSnapshot>,
    },
    Reset {
        reply: oneshot::Sender<Result<SimStateSnapshot, SimError>>,
    },
    Step {
        steps: u32,
        dt: Option<f64>,
        reply: oneshot::Sender<Result<SimStateSnapshot, SimError>>,
    },
    GetJoints {
        reply: oneshot::Sender<SimJointsSnapshot>,
    },
    SetJointTargets {
        targets: Vec<(String, JointTarget)>,
        reply: oneshot::Sender<Result<SimStateSnapshot, SimError>>,
    },
}

/// Manages a physics world through the engine-agnostic [`PhysicsEngine`] trait on a
/// dedicated OS thread with a fixed-timestep background loop and lock-free state snapshots.
pub struct SimManager {
    cmd_tx: mpsc::Sender<SimCommand>,
    state_rx: watch::Receiver<SimStateSnapshot>,
}

impl SimManager {
    /// Creates a new [`SimManager`] using the default `rapier3d` backend and 60 Hz timestep.
    pub fn new() -> Result<Self, SimError> {
        Self::with_factory(
            Box::new(|| Box::new(RapierPhysicsEngine::new())),
            DEFAULT_SIM_DT,
        )
    }

    /// Creates a new [`SimManager`] using the default `rapier3d` backend, 60 Hz timestep,
    /// and a step synchronization observer (e.g. `SimStepEC` driver).
    pub fn new_with_observer(observer: Arc<dyn SimStepObserver>) -> Result<Self, SimError> {
        Self::with_factory_and_observer(
            Box::new(|| Box::new(RapierPhysicsEngine::new())),
            DEFAULT_SIM_DT,
            Some(observer),
        )
    }

    /// Creates a new [`SimManager`] with a custom [`PhysicsEngine`] factory and fixed timestep `dt`.
    pub fn with_factory(factory: EngineFactory, dt: f64) -> Result<Self, SimError> {
        Self::with_factory_and_observer(factory, dt, None)
    }

    /// Creates a new [`SimManager`] with a custom [`PhysicsEngine`] factory, fixed timestep `dt`,
    /// and an optional [`SimStepObserver`].
    pub fn with_factory_and_observer(
        factory: EngineFactory,
        dt: f64,
        observer: Option<Arc<dyn SimStepObserver>>,
    ) -> Result<Self, SimError> {
        validate_dt(dt)?;

        let initial_snapshot = SimStateSnapshot {
            status: SimStatus::Paused,
            sim_time: 0.0,
            dt,
            model_id: None,
            objects: Vec::new(),
            joints: Vec::new(),
        };

        let (cmd_tx, cmd_rx) = mpsc::channel::<SimCommand>();
        let (state_tx, state_rx) = watch::channel(initial_snapshot);

        std::thread::Builder::new()
            .name("campo-sim-loop".to_string())
            .spawn(move || {
                run_sim_loop(factory, dt, cmd_rx, state_tx, observer);
            })
            .map_err(|e| SimError::Internal(format!("failed to spawn simulation thread: {e}")))?;

        Ok(Self { cmd_tx, state_rx })
    }

    /// Returns the latest simulation snapshot without blocking the physics thread.
    pub fn snapshot(&self) -> SimStateSnapshot {
        self.state_rx.borrow().clone()
    }

    /// Subscribes to live simulation state updates (used by WebSocket broadcasters).
    pub fn subscribe(&self) -> watch::Receiver<SimStateSnapshot> {
        self.state_rx.clone()
    }

    /// Loads a URDF model structure into a fresh physics world and pauses at `sim_time = 0.0`.
    pub async fn load_model(
        &self,
        model_id: String,
        structure: ModelStructure,
        params: SimLoadParams,
    ) -> Result<SimStateSnapshot, SimError> {
        let options = Box::new(params.to_urdf_load_options());
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Load {
                model_id,
                structure,
                options,
                reply: reply_tx,
            })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))?
    }

    /// Unloads the active model and resets the physics world to an empty paused state.
    pub async fn unload_model(&self) -> Result<SimStateSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Unload {
                only_if_model_id: None,
                reply: reply_tx,
            })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))
    }

    /// Unloads the active model only if its `model_id` matches `model_id`.
    pub async fn unload_if_loaded(&self, model_id: &str) -> Result<SimStateSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Unload {
                only_if_model_id: Some(model_id.to_string()),
                reply: reply_tx,
            })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))
    }

    /// Starts or resumes the fixed-timestep simulation loop.
    pub async fn play(&self) -> Result<SimStateSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Play { reply: reply_tx })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))
    }

    /// Pauses the simulation loop.
    pub async fn pause(&self) -> Result<SimStateSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Pause { reply: reply_tx })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))
    }

    /// Resets the active model to its initial pose, sets `sim_time = 0.0`, and pauses.
    pub async fn reset(&self) -> Result<SimStateSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Reset { reply: reply_tx })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))?
    }

    /// Advances the simulation deterministically by `steps` steps (default `dt` if `None`).
    /// Works in both `Paused` and `Running` states.
    pub async fn step(&self, steps: u32, dt: Option<f64>) -> Result<SimStateSnapshot, SimError> {
        if steps == 0 {
            return Err(SimError::InvalidArgument(
                "steps must be at least 1".to_string(),
            ));
        }
        if steps > MAX_STEP_COUNT {
            return Err(SimError::InvalidArgument(format!(
                "steps must be <= {MAX_STEP_COUNT}, got {steps}"
            )));
        }
        if let Some(custom_dt) = dt {
            validate_dt(custom_dt)?;
        }

        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::Step {
                steps,
                dt,
                reply: reply_tx,
            })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))?
    }

    /// Returns detailed kinematic, dynamic, metadata, and target states for all joints.
    pub async fn get_joints(&self) -> Result<SimJointsSnapshot, SimError> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::GetJoints { reply: reply_tx })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))
    }

    /// Sets an actuator target on a named joint of the currently loaded model.
    pub async fn set_joint_target(
        &self,
        joint_name: String,
        target: JointTarget,
    ) -> Result<SimStateSnapshot, SimError> {
        self.set_joint_targets(vec![(joint_name, target)]).await
    }

    /// Sets actuator targets for multiple joints atomically.
    ///
    /// All entries are validated (non-empty, unique names, finite/valid values,
    /// existing joints, and actuated joint types for non-`Free` targets) before any
    /// command is applied to the physics engine.
    pub async fn set_joint_targets(
        &self,
        targets: Vec<(String, JointTarget)>,
    ) -> Result<SimStateSnapshot, SimError> {
        if targets.is_empty() {
            return Err(SimError::InvalidArgument(
                "targets must not be empty".to_string(),
            ));
        }
        let mut seen: HashSet<&str> = HashSet::with_capacity(targets.len());
        for (name, target) in &targets {
            if name.trim().is_empty() {
                return Err(SimError::InvalidArgument(
                    "joint name must not be empty".to_string(),
                ));
            }
            if !seen.insert(name.as_str()) {
                return Err(SimError::InvalidArgument(format!(
                    "duplicate joint name '{name}' in batch target request"
                )));
            }
            target.validate()?;
        }

        let (reply_tx, reply_rx) = oneshot::channel();
        self.cmd_tx
            .send(SimCommand::SetJointTargets {
                targets,
                reply: reply_tx,
            })
            .map_err(|_| SimError::Internal("simulation thread has stopped".to_string()))?;

        reply_rx
            .await
            .map_err(|_| SimError::Internal("simulation thread dropped reply".to_string()))?
    }
}

fn build_snapshot(
    engine: &dyn PhysicsEngine,
    status: SimStatus,
    dt: f64,
    loaded_model: Option<&LoadedModelState>,
) -> SimStateSnapshot {
    let ground_body = loaded_model.and_then(|m| m.loaded.ground_body);
    let objects = engine
        .get_body_poses()
        .into_iter()
        .filter(|bp| Some(bp.handle) != ground_body)
        .map(|bp| SimObjectPose {
            id: bp.name,
            position: bp.pose.position,
            rotation: bp.pose.rotation,
        })
        .collect();

    let joints = engine
        .get_joint_states()
        .into_iter()
        .map(|js| SimJointState {
            name: js.name,
            position: js.position,
            velocity: js.velocity,
            effort: js.effort,
        })
        .collect();

    SimStateSnapshot {
        status,
        sim_time: engine.sim_time(),
        dt,
        model_id: loaded_model.map(|m| m.model_id.clone()),
        objects,
        joints,
    }
}

fn build_joints_snapshot(
    engine: &dyn PhysicsEngine,
    loaded_model: Option<&LoadedModelState>,
) -> SimJointsSnapshot {
    let sim_time = engine.sim_time();
    let Some(active) = loaded_model else {
        return SimJointsSnapshot {
            model_id: None,
            sim_time,
            joints: Vec::new(),
        };
    };

    let state_map: HashMap<String, sim_physics::JointState> = engine
        .get_joint_states()
        .into_iter()
        .map(|js| (js.name.clone(), js))
        .collect();

    let joints = active
        .joint_meta
        .iter()
        .map(|meta| {
            let (position, velocity, effort) = state_map
                .get(&meta.name)
                .map(|s| (s.position, s.velocity, s.effort))
                .unwrap_or((0.0, 0.0, 0.0));
            let target = active
                .joint_targets
                .get(&meta.name)
                .copied()
                .unwrap_or(JointTarget::Free);
            SimJointInfo {
                name: meta.name.clone(),
                joint_type: meta.joint_type,
                actuated: meta.joint_type.is_actuated(),
                limit: meta.limit,
                position,
                velocity,
                effort,
                target,
            }
        })
        .collect();

    SimJointsSnapshot {
        model_id: Some(active.model_id.clone()),
        sim_time,
        joints,
    }
}

fn run_sim_loop(
    factory: EngineFactory,
    dt: f64,
    cmd_rx: mpsc::Receiver<SimCommand>,
    state_tx: watch::Sender<SimStateSnapshot>,
    observer: Option<Arc<dyn SimStepObserver>>,
) {
    let mut engine = factory();
    let mut status = SimStatus::Paused;
    let mut loaded_model: Option<LoadedModelState> = None;
    let step_duration = Duration::from_secs_f64(dt);
    let mut next_tick = Instant::now() + step_duration;

    let notify_step = |step_dt: f64| {
        if let Some(obs) = observer.as_ref() {
            obs.on_step(step_dt);
        }
    };
    let notify_reset = || {
        if let Some(obs) = observer.as_ref() {
            obs.on_reset();
        }
    };

    let handle_command = |cmd: SimCommand,
                          engine: &mut Box<dyn PhysicsEngine>,
                          status: &mut SimStatus,
                          loaded_model: &mut Option<LoadedModelState>,
                          next_tick: &mut Instant| {
        match cmd {
            SimCommand::Load {
                model_id,
                structure,
                options,
                reply,
            } => {
                // Build into a fresh engine so a failed load never corrupts existing world state.
                let mut next_engine = factory();
                match load_urdf_into_engine(next_engine.as_mut(), &structure, &options) {
                    Ok(loaded) => {
                        *engine = next_engine;
                        *status = SimStatus::Paused;
                        *loaded_model =
                            Some(LoadedModelState::new(model_id, structure, *options, loaded));
                        notify_reset();
                        let snap =
                            build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                        let _ = state_tx.send(snap.clone());
                        let _ = reply.send(Ok(snap));
                    }
                    Err(err) => {
                        let _ = reply.send(Err(SimError::from(err)));
                    }
                }
            }
            SimCommand::Unload {
                only_if_model_id,
                reply,
            } => {
                let should_unload = match (&only_if_model_id, loaded_model.as_ref()) {
                    (None, _) => true,
                    (Some(target_id), Some(active)) => active.model_id == *target_id,
                    (Some(_), None) => false,
                };
                if should_unload {
                    *engine = factory();
                    *status = SimStatus::Paused;
                    *loaded_model = None;
                    notify_reset();
                }
                let snap = build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                let _ = state_tx.send(snap.clone());
                let _ = reply.send(snap);
            }
            SimCommand::Play { reply } => {
                if *status != SimStatus::Running {
                    *status = SimStatus::Running;
                    *next_tick = Instant::now() + step_duration;
                }
                let snap = build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                let _ = state_tx.send(snap.clone());
                let _ = reply.send(snap);
            }
            SimCommand::Pause { reply } => {
                *status = SimStatus::Paused;
                let snap = build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                let _ = state_tx.send(snap.clone());
                let _ = reply.send(snap);
            }
            SimCommand::Reset { reply } => {
                let mut next_engine = factory();
                let res = if let Some(active) = loaded_model.as_mut() {
                    load_urdf_into_engine(next_engine.as_mut(), &active.structure, &active.options)
                        .map(|reloaded| {
                            active.loaded = reloaded;
                            active.reset_targets();
                        })
                } else {
                    Ok(())
                };

                match res {
                    Ok(()) => {
                        *engine = next_engine;
                        *status = SimStatus::Paused;
                        notify_reset();
                        let snap =
                            build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                        let _ = state_tx.send(snap.clone());
                        let _ = reply.send(Ok(snap));
                    }
                    Err(err) => {
                        let _ = reply.send(Err(SimError::from(err)));
                    }
                }
            }
            SimCommand::Step {
                steps,
                dt: custom_dt,
                reply,
            } => {
                let step_dt = custom_dt.unwrap_or(dt);
                let mut err_out = None;
                for _ in 0..steps {
                    match engine.step(step_dt) {
                        Ok(()) => notify_step(step_dt),
                        Err(err) => {
                            err_out = Some(SimError::from(err));
                            break;
                        }
                    }
                }
                match err_out {
                    Some(err) => {
                        let _ = reply.send(Err(err));
                    }
                    None => {
                        let snap =
                            build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                        let _ = state_tx.send(snap.clone());
                        let _ = reply.send(Ok(snap));
                    }
                }
            }
            SimCommand::GetJoints { reply } => {
                let snap = build_joints_snapshot(engine.as_ref(), loaded_model.as_ref());
                let _ = reply.send(snap);
            }
            SimCommand::SetJointTargets { targets, reply } => {
                let Some(active) = loaded_model.as_mut() else {
                    let _ = reply.send(Err(SimError::InvalidArgument(
                        "no model is currently loaded".to_string(),
                    )));
                    return;
                };

                // Phase 1: pre-validate every target before mutating physics state so
                // invalid requests never leave partially applied commands.
                let mut resolved = Vec::with_capacity(targets.len());
                for (joint_name, target) in targets {
                    let Some(handle) = active.loaded.joint_handle(&joint_name) else {
                        let _ = reply.send(Err(SimError::NotFound(format!(
                            "joint '{joint_name}' not found in loaded model"
                        ))));
                        return;
                    };
                    if let Some(meta) = active.joint_meta_by_name(&joint_name) {
                        if !meta.joint_type.is_actuated() && !matches!(target, JointTarget::Free) {
                            let _ = reply.send(Err(SimError::InvalidArgument(format!(
                                "joint '{joint_name}' of type {:?} cannot be actuated",
                                meta.joint_type
                            ))));
                            return;
                        }
                    }
                    resolved.push((joint_name, handle, target));
                }

                // Phase 2: apply all validated commands atomically.
                for (joint_name, handle, target) in resolved {
                    if let Err(err) = engine.set_joint_target(handle, target) {
                        let _ = reply.send(Err(SimError::from(err)));
                        return;
                    }
                    active.joint_targets.insert(joint_name, target);
                }

                let snap = build_snapshot(engine.as_ref(), *status, dt, loaded_model.as_ref());
                let _ = state_tx.send(snap.clone());
                let _ = reply.send(Ok(snap));
            }
        }
    };

    loop {
        match status {
            SimStatus::Paused => match cmd_rx.recv() {
                Ok(cmd) => handle_command(
                    cmd,
                    &mut engine,
                    &mut status,
                    &mut loaded_model,
                    &mut next_tick,
                ),
                Err(_) => break,
            },
            SimStatus::Running => {
                let now = Instant::now();
                let wait = next_tick.saturating_duration_since(now);
                match cmd_rx.recv_timeout(wait) {
                    Ok(cmd) => handle_command(
                        cmd,
                        &mut engine,
                        &mut status,
                        &mut loaded_model,
                        &mut next_tick,
                    ),
                    Err(RecvTimeoutError::Timeout) => {
                        if engine.step(dt).is_ok() {
                            notify_step(dt);
                            let snap =
                                build_snapshot(engine.as_ref(), status, dt, loaded_model.as_ref());
                            let _ = state_tx.send(snap);
                        }
                        next_tick += step_duration;
                        let after = Instant::now();
                        if after.saturating_duration_since(next_tick) > step_duration * 5 {
                            next_tick = after + step_duration;
                        }
                    }
                    Err(RecvTimeoutError::Disconnected) => break,
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_physics::{
        BodyHandle, BodyPose, ColliderDesc, ColliderHandle, JointDesc, JointHandle, JointState,
        PhysicsResult, RigidBodyDesc, Vec3, DEFAULT_GRAVITY,
    };
    use sim_urdf::parse_urdf;

    /// Minimal fake `PhysicsEngine` verifying that `SimManager` is truly engine-agnostic.
    struct MockPhysicsEngine {
        sim_time: f64,
        gravity: Vec3,
        bodies: Vec<BodyPose>,
        joints: Vec<JointState>,
        next_handle: u64,
    }

    impl MockPhysicsEngine {
        fn new() -> Self {
            Self {
                sim_time: 0.0,
                gravity: DEFAULT_GRAVITY,
                bodies: Vec::new(),
                joints: Vec::new(),
                next_handle: 1,
            }
        }
    }

    impl PhysicsEngine for MockPhysicsEngine {
        fn reset(&mut self) {
            self.sim_time = 0.0;
            self.bodies.clear();
            self.joints.clear();
            self.next_handle = 1;
        }

        fn step(&mut self, dt: f64) -> PhysicsResult<()> {
            validate_dt(dt)?;
            self.sim_time += dt;
            for body in &mut self.bodies {
                body.pose.position[2] += 1.0 * dt;
            }
            for joint in &mut self.joints {
                joint.position += 0.5 * dt;
            }
            Ok(())
        }

        fn sim_time(&self) -> f64 {
            self.sim_time
        }

        fn set_gravity(&mut self, gravity: Vec3) -> PhysicsResult<()> {
            self.gravity = gravity;
            Ok(())
        }

        fn gravity(&self) -> Vec3 {
            self.gravity
        }

        fn add_body(&mut self, desc: RigidBodyDesc) -> PhysicsResult<BodyHandle> {
            desc.validate()?;
            let handle = BodyHandle::new(self.next_handle);
            self.next_handle += 1;
            self.bodies.push(BodyPose {
                handle,
                name: desc.name,
                pose: desc.initial_pose,
                linear_velocity: [0.0; 3],
                angular_velocity: [0.0; 3],
            });
            Ok(handle)
        }

        fn add_collider(&mut self, desc: ColliderDesc) -> PhysicsResult<ColliderHandle> {
            desc.validate()?;
            let handle = ColliderHandle::new(self.next_handle);
            self.next_handle += 1;
            Ok(handle)
        }

        fn add_joint(&mut self, desc: JointDesc) -> PhysicsResult<JointHandle> {
            desc.validate()?;
            let handle = JointHandle::new(self.next_handle);
            self.next_handle += 1;
            self.joints.push(JointState {
                handle,
                name: desc.name,
                position: 0.0,
                velocity: 0.0,
                effort: 0.0,
            });
            Ok(handle)
        }

        fn set_joint_target(
            &mut self,
            handle: JointHandle,
            target: JointTarget,
        ) -> PhysicsResult<()> {
            target.validate()?;
            if self.joints.iter().any(|j| j.handle == handle) {
                Ok(())
            } else {
                Err(PhysicsError::JointNotFound(handle))
            }
        }

        fn get_body_pose(&self, handle: BodyHandle) -> PhysicsResult<BodyPose> {
            self.bodies
                .iter()
                .find(|b| b.handle == handle)
                .cloned()
                .ok_or(PhysicsError::BodyNotFound(handle))
        }

        fn get_body_poses(&self) -> Vec<BodyPose> {
            self.bodies.clone()
        }

        fn get_joint_state(&self, handle: JointHandle) -> PhysicsResult<JointState> {
            self.joints
                .iter()
                .find(|j| j.handle == handle)
                .cloned()
                .ok_or(PhysicsError::JointNotFound(handle))
        }

        fn get_joint_states(&self) -> Vec<JointState> {
            self.joints.clone()
        }
    }

    #[tokio::test]
    async fn sim_manager_runs_with_engine_agnostic_factory() {
        let manager =
            SimManager::with_factory(Box::new(|| Box::new(MockPhysicsEngine::new())), 0.01)
                .expect("failed to create SimManager");

        let urdf = r#"<?xml version="1.0"?>
<robot name="mock_bot">
  <link name="base_link"/>
  <link name="tip_link"/>
  <joint name="j1" type="revolute">
    <parent link="base_link"/>
    <child link="tip_link"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
</robot>"#;
        let structure = parse_urdf(urdf, "mock-bot").expect("valid URDF");

        let loaded = manager
            .load_model("mock-bot".to_string(), structure, SimLoadParams::default())
            .await
            .expect("load should succeed");
        assert_eq!(loaded.status, SimStatus::Paused);
        assert_eq!(loaded.sim_time, 0.0);
        assert_eq!(loaded.model_id.as_deref(), Some("mock-bot"));
        assert_eq!(loaded.objects.len(), 2);
        assert_eq!(loaded.joints.len(), 1);

        // Step while paused
        let stepped = manager.step(5, Some(0.02)).await.expect("step failed");
        assert!((stepped.sim_time - 0.1).abs() < 1e-9);
        assert!((stepped.joints[0].position - 0.05).abs() < 1e-9);

        // Reset restores sim_time = 0 and initial positions
        let reset = manager.reset().await.expect("reset failed");
        assert_eq!(reset.status, SimStatus::Paused);
        assert_eq!(reset.sim_time, 0.0);
        assert_eq!(reset.joints[0].position, 0.0);

        // Play advances automatically, pause stops it
        manager.play().await.expect("play failed");
        tokio::time::sleep(Duration::from_millis(60)).await;
        let paused = manager.pause().await.expect("pause failed");
        assert_eq!(paused.status, SimStatus::Paused);
        assert!(paused.sim_time > 0.0);

        // Joint target hook (for Issue #28) works on loaded joint and rejects unknown joint
        manager
            .set_joint_target(
                "j1".to_string(),
                JointTarget::Position {
                    target: 1.0,
                    stiffness: 10.0,
                    damping: 1.0,
                    max_force: None,
                },
            )
            .await
            .expect("valid joint target should succeed");
        let missing = manager
            .set_joint_target("missing".to_string(), JointTarget::Free)
            .await;
        assert!(matches!(missing, Err(SimError::NotFound(_))));
    }

    #[tokio::test]
    async fn sim_manager_validates_step_arguments() {
        let manager =
            SimManager::with_factory(Box::new(|| Box::new(MockPhysicsEngine::new())), 0.01)
                .expect("failed to create SimManager");

        assert!(matches!(
            manager.step(0, None).await,
            Err(SimError::InvalidArgument(_))
        ));
        assert!(matches!(
            manager.step(MAX_STEP_COUNT + 1, None).await,
            Err(SimError::InvalidArgument(_))
        ));
        assert!(matches!(
            manager.step(1, Some(0.0)).await,
            Err(SimError::InvalidArgument(_))
        ));
        assert!(matches!(
            manager.step(1, Some(-0.01)).await,
            Err(SimError::InvalidArgument(_))
        ));
    }
}
