use axum::body::Bytes;
use axum::extract::{Path as AxumPath, State};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post, put};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use sim_physics::{JointTarget, Pose};
use sim_urdf::ModelStorageError;

use crate::sim_manager::{SimError, SimJointsSnapshot, SimLoadParams, SimStateSnapshot};
use crate::AppState;

/// Default PD proportional gain used when omitted in a `position` target request.
const DEFAULT_POSITION_STIFFNESS: f64 = 100.0;
/// Default PD derivative gain used when omitted in a `position` target request.
const DEFAULT_POSITION_DAMPING: f64 = 10.0;
/// Default damping gain used when omitted in a `velocity` target request.
const DEFAULT_VELOCITY_DAMPING: f64 = 10.0;

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

struct SimApiError {
    status: StatusCode,
    message: String,
}

impl SimApiError {
    fn bad_request(message: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            message: message.into(),
        }
    }

    fn internal(message: impl Into<String>) -> Self {
        Self {
            status: StatusCode::INTERNAL_SERVER_ERROR,
            message: message.into(),
        }
    }
}

impl From<SimError> for SimApiError {
    fn from(err: SimError) -> Self {
        match err {
            SimError::InvalidArgument(msg) => Self {
                status: StatusCode::BAD_REQUEST,
                message: msg,
            },
            SimError::NotFound(msg) => Self {
                status: StatusCode::NOT_FOUND,
                message: msg,
            },
            SimError::Internal(msg) => Self {
                status: StatusCode::INTERNAL_SERVER_ERROR,
                message: msg,
            },
        }
    }
}

impl From<ModelStorageError> for SimApiError {
    fn from(err: ModelStorageError) -> Self {
        let status = match err {
            ModelStorageError::InvalidModelId(_)
            | ModelStorageError::InvalidModelName(_)
            | ModelStorageError::InvalidPath(_)
            | ModelStorageError::InvalidUrdf(_)
            | ModelStorageError::InvalidArchive(_) => StatusCode::BAD_REQUEST,
            ModelStorageError::NotFound(_) => StatusCode::NOT_FOUND,
            ModelStorageError::Io(_) | ModelStorageError::Json(_) => {
                StatusCode::INTERNAL_SERVER_ERROR
            }
        };
        Self {
            status,
            message: err.to_string(),
        }
    }
}

impl IntoResponse for SimApiError {
    fn into_response(self) -> Response {
        (
            self.status,
            Json(ErrorBody {
                error: self.message,
            }),
        )
            .into_response()
    }
}

#[derive(Debug, Deserialize)]
struct LoadSimRequest {
    model_id: String,
    fix_base: Option<bool>,
    add_ground_plane: Option<bool>,
    ground_height: Option<f64>,
    base_pose: Option<Pose>,
}

#[derive(Debug, Default, Deserialize)]
struct StepSimRequest {
    steps: Option<u32>,
    dt: Option<f64>,
}

#[derive(Debug, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
enum JointTargetRequest {
    Free,
    Position {
        target: f64,
        stiffness: Option<f64>,
        damping: Option<f64>,
        max_force: Option<f64>,
    },
    Velocity {
        target: f64,
        damping: Option<f64>,
        max_force: Option<f64>,
    },
    Torque {
        effort: f64,
    },
}

impl JointTargetRequest {
    fn into_joint_target(self) -> JointTarget {
        match self {
            Self::Free => JointTarget::Free,
            Self::Position {
                target,
                stiffness,
                damping,
                max_force,
            } => JointTarget::Position {
                target,
                stiffness: stiffness.unwrap_or(DEFAULT_POSITION_STIFFNESS),
                damping: damping.unwrap_or(DEFAULT_POSITION_DAMPING),
                max_force,
            },
            Self::Velocity {
                target,
                damping,
                max_force,
            } => JointTarget::Velocity {
                target,
                damping: damping.unwrap_or(DEFAULT_VELOCITY_DAMPING),
                max_force,
            },
            Self::Torque { effort } => JointTarget::Torque { effort },
        }
    }
}

#[derive(Debug, Deserialize)]
struct NamedJointTargetRequest {
    name: String,
    #[serde(flatten)]
    target: JointTargetRequest,
}

#[derive(Debug, Deserialize)]
struct SetJointTargetsRequest {
    targets: Vec<NamedJointTargetRequest>,
}

pub(crate) fn router() -> Router<AppState> {
    Router::new()
        .route("/api/sim/load", post(load_sim_handler))
        .route("/api/sim/unload", post(unload_sim_handler))
        .route("/api/sim/play", post(play_sim_handler))
        .route("/api/sim/pause", post(pause_sim_handler))
        .route("/api/sim/reset", post(reset_sim_handler))
        .route("/api/sim/step", post(step_sim_handler))
        .route("/api/sim/state", get(get_sim_state_handler))
        .route("/api/sim/joints", get(get_sim_joints_handler))
        .route("/api/sim/joints/targets", post(set_joint_targets_handler))
        .route(
            "/api/sim/joints/:name/target",
            put(set_joint_target_handler),
        )
}

async fn load_sim_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    if body.is_empty() {
        return Err(SimApiError::bad_request("request body is required"));
    }

    let req: LoadSimRequest = serde_json::from_slice(&body)
        .map_err(|e| SimApiError::bad_request(format!("invalid load request payload: {e}")))?;

    let model_id = req.model_id.trim().to_string();
    if model_id.is_empty() {
        return Err(SimApiError::bad_request("model_id must not be empty"));
    }

    let defaults = SimLoadParams::default();
    let params = SimLoadParams {
        fix_base: req.fix_base.unwrap_or(defaults.fix_base),
        add_ground_plane: req.add_ground_plane.unwrap_or(defaults.add_ground_plane),
        ground_height: req.ground_height.unwrap_or(defaults.ground_height),
        base_pose: req.base_pose.unwrap_or(defaults.base_pose),
    };

    // Validate load parameters before touching storage or physics.
    if let Err(err) = params.base_pose.validate() {
        return Err(SimApiError::from(SimError::from(err)));
    }
    if !params.ground_height.is_finite() {
        return Err(SimApiError::bad_request("ground_height must be finite"));
    }

    let storage = state.model_storage.clone();
    let lookup_id = model_id.clone();
    let structure = tokio::task::spawn_blocking(move || storage.get_model_structure(&lookup_id))
        .await
        .map_err(|e| SimApiError::internal(format!("storage task failed: {e}")))??;

    let snapshot = state
        .sim_manager
        .load_model(model_id, structure, params)
        .await?;
    Ok(Json(snapshot))
}

async fn unload_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.unload_model().await?;
    Ok(Json(snapshot))
}

async fn play_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.play().await?;
    Ok(Json(snapshot))
}

async fn pause_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.pause().await?;
    Ok(Json(snapshot))
}

async fn reset_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.reset().await?;
    Ok(Json(snapshot))
}

async fn step_sim_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let req: StepSimRequest = if body.is_empty() {
        StepSimRequest::default()
    } else {
        serde_json::from_slice(&body)
            .map_err(|e| SimApiError::bad_request(format!("invalid step request payload: {e}")))?
    };

    let steps = req.steps.unwrap_or(1);
    let snapshot = state.sim_manager.step(steps, req.dt).await?;
    Ok(Json(snapshot))
}

async fn get_sim_state_handler(State(state): State<AppState>) -> Json<SimStateSnapshot> {
    Json(state.sim_manager.snapshot())
}

async fn get_sim_joints_handler(
    State(state): State<AppState>,
) -> Result<Json<SimJointsSnapshot>, SimApiError> {
    let joints = state.sim_manager.get_joints().await?;
    Ok(Json(joints))
}

async fn set_joint_target_handler(
    State(state): State<AppState>,
    AxumPath(name): AxumPath<String>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    if body.is_empty() {
        return Err(SimApiError::bad_request("request body is required"));
    }

    let req: JointTargetRequest = serde_json::from_slice(&body).map_err(|e| {
        SimApiError::bad_request(format!("invalid joint target request payload: {e}"))
    })?;

    let snapshot = state
        .sim_manager
        .set_joint_target(name, req.into_joint_target())
        .await?;
    Ok(Json(snapshot))
}

async fn set_joint_targets_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    if body.is_empty() {
        return Err(SimApiError::bad_request("request body is required"));
    }

    let req: SetJointTargetsRequest = serde_json::from_slice(&body).map_err(|e| {
        SimApiError::bad_request(format!("invalid joint targets request payload: {e}"))
    })?;

    let targets = req
        .targets
        .into_iter()
        .map(|entry| (entry.name, entry.target.into_joint_target()))
        .collect();

    let snapshot = state.sim_manager.set_joint_targets(targets).await?;
    Ok(Json(snapshot))
}
