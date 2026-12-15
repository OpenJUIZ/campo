use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI};

use rapier3d_f64::math::{
    Matrix as RapierMatrix, Pose as RapierPose, Rotation as RapierRotation, Vector as RapierVector,
};
use rapier3d_f64::prelude::{
    BroadPhaseBvh, CCDSolver, ColliderBuilder, ColliderHandle as RapierColliderHandle, ColliderSet,
    GenericJoint, GenericJointBuilder, ImpulseJointHandle, ImpulseJointSet, IntegrationParameters,
    IslandManager, JointAxesMask, JointAxis, MassProperties as RapierMassProperties, MotorModel,
    MultibodyJointSet, NarrowPhase, PhysicsPipeline, RigidBodyBuilder,
    RigidBodyHandle as RapierBodyHandle, RigidBodySet, SharedShape, SoftBodySet,
};

use crate::engine::{validate_dt, validate_gravity, PhysicsEngine};
use crate::error::{PhysicsError, PhysicsResult};
use crate::math::{vec3_normalize, Pose, Quat, Vec3};
use crate::types::{
    BodyHandle, BodyPose, ColliderDesc, ColliderHandle, ColliderShape, InertiaTensor, JointDesc,
    JointDynamics, JointHandle, JointLimit, JointState, JointTarget, JointType, MassProperties,
    RigidBodyDesc, RigidBodyType,
};
use crate::DEFAULT_GRAVITY;

struct BodyRecord {
    name: String,
    rapier_handle: RapierBodyHandle,
    has_explicit_mass: bool,
}

struct JointRecord {
    name: String,
    joint_type: JointType,
    rapier_handle: ImpulseJointHandle,
    limit: Option<JointLimit>,
    dynamics: JointDynamics,
    target: JointTarget,
    last_effort: f64,
    unwrapped_angle: f64,
    prev_wrapped_angle: f64,
}

/// `rapier3d-f64` implementation of [`PhysicsEngine`].
///
/// All `rapier3d_f64` types remain private to this module so upper layers
/// never depend on engine-specific internals.
pub struct RapierPhysicsEngine {
    gravity: Vec3,
    sim_time: f64,
    next_id: u64,

    pipeline: PhysicsPipeline,
    integration_parameters: IntegrationParameters,
    island_manager: IslandManager,
    broad_phase: BroadPhaseBvh,
    narrow_phase: NarrowPhase,
    rigid_body_set: RigidBodySet,
    collider_set: ColliderSet,
    impulse_joint_set: ImpulseJointSet,
    multibody_joint_set: MultibodyJointSet,
    soft_body_set: SoftBodySet,
    ccd_solver: CCDSolver,

    bodies: BTreeMap<BodyHandle, BodyRecord>,
    colliders: BTreeMap<ColliderHandle, RapierColliderHandle>,
    joints: BTreeMap<JointHandle, JointRecord>,
}

impl Default for RapierPhysicsEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl RapierPhysicsEngine {
    /// Creates a new empty physics world with [`DEFAULT_GRAVITY`].
    pub fn new() -> Self {
        Self::new_with_validated_gravity(DEFAULT_GRAVITY)
    }

    /// Creates a new empty physics world with the specified gravity vector.
    pub fn with_gravity(gravity: Vec3) -> PhysicsResult<Self> {
        validate_gravity(gravity)?;
        Ok(Self::new_with_validated_gravity(gravity))
    }

    fn new_with_validated_gravity(gravity: Vec3) -> Self {
        Self {
            gravity,
            sim_time: 0.0,
            next_id: 1,
            pipeline: PhysicsPipeline::new(),
            integration_parameters: IntegrationParameters::default(),
            island_manager: IslandManager::new(),
            broad_phase: BroadPhaseBvh::new(),
            narrow_phase: NarrowPhase::new(),
            rigid_body_set: RigidBodySet::new(),
            collider_set: ColliderSet::new(),
            impulse_joint_set: ImpulseJointSet::new(),
            multibody_joint_set: MultibodyJointSet::new(),
            soft_body_set: SoftBodySet::new(),
            ccd_solver: CCDSolver::new(),
            bodies: BTreeMap::new(),
            colliders: BTreeMap::new(),
            joints: BTreeMap::new(),
        }
    }

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    fn build_body_pose(&self, handle: BodyHandle, record: &BodyRecord) -> PhysicsResult<BodyPose> {
        let rb = self
            .rigid_body_set
            .get(record.rapier_handle)
            .ok_or_else(|| {
                PhysicsError::EngineFailure(format!(
                    "internal rigid body missing for handle {handle}"
                ))
            })?;

        Ok(BodyPose {
            handle,
            name: record.name.clone(),
            pose: from_rapier_pose(*rb.position()),
            linear_velocity: from_rapier_vec(rb.linvel()),
            angular_velocity: from_rapier_vec(rb.angvel()),
        })
    }

    fn compute_wrapped_angle(&self, rapier_joint_handle: ImpulseJointHandle) -> Option<f64> {
        let joint = self.impulse_joint_set.get(rapier_joint_handle)?;
        let rb1 = self.rigid_body_set.get(joint.body1())?;
        let rb2 = self.rigid_body_set.get(joint.body2())?;

        let joint_rot1 = *rb1.rotation() * joint.data.local_frame1.rotation;
        let joint_rot2 = *rb2.rotation() * joint.data.local_frame2.rotation;
        let rel = joint_rot1.inverse() * joint_rot2;
        let (x, w) = if rel.w < 0.0 {
            (-rel.x, -rel.w)
        } else {
            (rel.x, rel.w)
        };
        Some(2.0 * x.atan2(w))
    }

    fn build_joint_state(
        &self,
        handle: JointHandle,
        record: &JointRecord,
    ) -> PhysicsResult<JointState> {
        let joint = self
            .impulse_joint_set
            .get(record.rapier_handle)
            .ok_or_else(|| {
                PhysicsError::EngineFailure(format!("internal joint missing for handle {handle}"))
            })?;
        let rb1 = self.rigid_body_set.get(joint.body1()).ok_or_else(|| {
            PhysicsError::EngineFailure(format!(
                "internal parent rigid body missing for joint {handle}"
            ))
        })?;
        let rb2 = self.rigid_body_set.get(joint.body2()).ok_or_else(|| {
            PhysicsError::EngineFailure(format!(
                "internal child rigid body missing for joint {handle}"
            ))
        })?;

        let (position, velocity, effort) = match record.joint_type {
            JointType::Revolute | JointType::Continuous => {
                let joint_rot1 = *rb1.rotation() * joint.data.local_frame1.rotation;
                let world_axis = joint_rot1 * RapierVector::X;
                let rel_angvel = rb2.angvel() - rb1.angvel();
                let vel = rel_angvel.dot(world_axis);
                (record.unwrapped_angle, vel, record.last_effort)
            }
            JointType::Prismatic => {
                let frame1_world = *rb1.position() * joint.data.local_frame1;
                let frame2_world = *rb2.position() * joint.data.local_frame2;
                let world_axis = frame1_world.rotation * RapierVector::X;
                let pos = (frame2_world.translation - frame1_world.translation).dot(world_axis);
                let v1 = rb1.velocity_at_point(frame1_world.translation);
                let v2 = rb2.velocity_at_point(frame2_world.translation);
                let vel = (v2 - v1).dot(world_axis);
                (pos, vel, record.last_effort)
            }
            JointType::Fixed | JointType::Spherical | JointType::Floating => (0.0, 0.0, 0.0),
        };

        Ok(JointState {
            handle,
            name: record.name.clone(),
            position,
            velocity,
            effort,
        })
    }

    fn apply_joint_motor_config(
        rapier_joint: &mut GenericJoint,
        joint_type: JointType,
        limit: Option<JointLimit>,
        dynamics: JointDynamics,
        target: JointTarget,
    ) {
        let Some(axis) = actuated_axis(joint_type) else {
            return;
        };

        match target {
            JointTarget::Free | JointTarget::Torque { .. } => {
                if dynamics.damping > 0.0 {
                    rapier_joint.set_motor_model(axis, MotorModel::ForceBased);
                    rapier_joint.set_motor(axis, 0.0, 0.0, 0.0, dynamics.damping);
                    rapier_joint.set_motor_max_force(axis, f64::MAX);
                } else {
                    rapier_joint.motor_axes.remove(axis.into());
                    rapier_joint.motors[axis as usize].impulse = 0.0;
                }
            }
            JointTarget::Position {
                target,
                stiffness,
                damping,
                max_force,
            } => {
                let effective_damping = damping + dynamics.damping;
                let effective_max_force = combine_max_force(max_force, limit);
                rapier_joint.set_motor_model(axis, MotorModel::ForceBased);
                rapier_joint.set_motor(axis, target, 0.0, stiffness, effective_damping);
                rapier_joint.set_motor_max_force(axis, effective_max_force);
            }
            JointTarget::Velocity {
                target,
                damping,
                max_force,
            } => {
                let effective_damping = damping + dynamics.damping;
                let effective_max_force = combine_max_force(max_force, limit);
                rapier_joint.set_motor_model(axis, MotorModel::ForceBased);
                rapier_joint.set_motor(axis, 0.0, target, 0.0, effective_damping);
                rapier_joint.set_motor_max_force(axis, effective_max_force);
            }
        }
    }
}

impl PhysicsEngine for RapierPhysicsEngine {
    fn reset(&mut self) {
        let preserved_gravity = self.gravity;
        *self = Self::new_with_validated_gravity(preserved_gravity);
    }

    fn step(&mut self, dt: f64) -> PhysicsResult<()> {
        validate_dt(dt)?;
        self.integration_parameters.dt = dt;

        // Apply direct torque / force targets for this step and remember modified bodies.
        let mut actuated_bodies: Vec<RapierBodyHandle> = Vec::new();
        let mut torque_efforts: Vec<(JointHandle, f64)> = Vec::new();

        for (&handle, record) in &self.joints {
            if let JointTarget::Torque { effort } = record.target {
                let clamped = clamp_effort(effort, record.limit);
                torque_efforts.push((handle, clamped));

                if clamped == 0.0 {
                    continue;
                }

                let Some(joint) = self.impulse_joint_set.get(record.rapier_handle) else {
                    continue;
                };
                let b1_handle = joint.body1();
                let b2_handle = joint.body2();
                let local_frame1 = joint.data.local_frame1;
                let local_frame2 = joint.data.local_frame2;

                let (Some(rb1), Some(rb2)) = (
                    self.rigid_body_set.get(b1_handle),
                    self.rigid_body_set.get(b2_handle),
                ) else {
                    continue;
                };

                let frame1_world = *rb1.position() * local_frame1;
                let frame2_world = *rb2.position() * local_frame2;
                let world_axis = frame1_world.rotation * RapierVector::X;

                match record.joint_type {
                    JointType::Revolute | JointType::Continuous => {
                        let torque = world_axis * clamped;
                        if let Some(rb2_mut) = self.rigid_body_set.get_mut(b2_handle) {
                            rb2_mut.add_torque(torque, true);
                            actuated_bodies.push(b2_handle);
                        }
                        if let Some(rb1_mut) = self.rigid_body_set.get_mut(b1_handle) {
                            rb1_mut.add_torque(-torque, true);
                            actuated_bodies.push(b1_handle);
                        }
                    }
                    JointType::Prismatic => {
                        let force = world_axis * clamped;
                        let point = frame2_world.translation;
                        if let Some(rb2_mut) = self.rigid_body_set.get_mut(b2_handle) {
                            rb2_mut.add_force_at_point(force, point, true);
                            actuated_bodies.push(b2_handle);
                        }
                        if let Some(rb1_mut) = self.rigid_body_set.get_mut(b1_handle) {
                            rb1_mut.add_force_at_point(-force, point, true);
                            actuated_bodies.push(b1_handle);
                        }
                    }
                    JointType::Fixed | JointType::Spherical | JointType::Floating => {}
                }
            }
        }

        let gravity = to_rapier_vec(self.gravity);
        self.pipeline.step(
            gravity,
            &self.integration_parameters,
            &mut self.island_manager,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.impulse_joint_set,
            &mut self.multibody_joint_set,
            &mut self.soft_body_set,
            &mut self.ccd_solver,
            &(),
            &(),
        );

        // Clear one-step user forces/torques so they are not accumulated across future steps.
        for body_handle in actuated_bodies {
            if let Some(rb) = self.rigid_body_set.get_mut(body_handle) {
                rb.reset_forces(false);
                rb.reset_torques(false);
            }
        }

        self.sim_time += dt;

        // Record applied direct torque efforts.
        for (handle, effort) in torque_efforts {
            if let Some(record) = self.joints.get_mut(&handle) {
                record.last_effort = effort;
            }
        }

        // Update unwrapped angles and motor-reported efforts for all joints.
        let joint_handles: Vec<JointHandle> = self.joints.keys().copied().collect();
        for handle in joint_handles {
            let Some(rapier_handle) = self.joints.get(&handle).map(|r| r.rapier_handle) else {
                continue;
            };
            let new_wrapped = self.compute_wrapped_angle(rapier_handle);
            let motor_impulse = self.impulse_joint_set.get(rapier_handle).and_then(|j| {
                let axis = actuated_axis(self.joints[&handle].joint_type)?;
                Some(j.data.motors[axis as usize].impulse)
            });

            if let Some(record) = self.joints.get_mut(&handle) {
                if matches!(
                    record.joint_type,
                    JointType::Revolute | JointType::Continuous
                ) {
                    if let Some(wrapped) = new_wrapped {
                        let delta = wrap_angle_diff(wrapped - record.prev_wrapped_angle);
                        record.unwrapped_angle += delta;
                        record.prev_wrapped_angle = wrapped;
                    }
                }

                match record.target {
                    JointTarget::Free => {
                        record.last_effort = 0.0;
                    }
                    JointTarget::Position { .. } | JointTarget::Velocity { .. } => {
                        // Rapier's TGS solver divides each step into `num_solver_iterations`
                        // substeps and writes back the last substep's impulse (applying `-impulse`
                        // to body2/child). Convert back to actuator force/torque along +axis.
                        let substep_dt =
                            dt / (self.integration_parameters.num_solver_iterations.max(1) as f64);
                        record.last_effort = -motor_impulse.unwrap_or(0.0) / substep_dt;
                    }
                    JointTarget::Torque { .. } => {
                        // Already recorded above from clamped effort.
                    }
                }
            }
        }

        Ok(())
    }

    fn sim_time(&self) -> f64 {
        self.sim_time
    }

    fn set_gravity(&mut self, gravity: Vec3) -> PhysicsResult<()> {
        validate_gravity(gravity)?;
        self.gravity = gravity;
        Ok(())
    }

    fn gravity(&self) -> Vec3 {
        self.gravity
    }

    fn add_body(&mut self, desc: RigidBodyDesc) -> PhysicsResult<BodyHandle> {
        desc.validate()?;
        let initial_pose = desc.initial_pose.normalized()?;

        let mut builder = match desc.body_type {
            RigidBodyType::Fixed => RigidBodyBuilder::fixed(),
            RigidBodyType::Dynamic => RigidBodyBuilder::dynamic(),
            RigidBodyType::Kinematic => RigidBodyBuilder::kinematic_position_based(),
        };

        builder = builder
            .pose(to_rapier_pose(initial_pose))
            .linear_damping(desc.linear_damping)
            .angular_damping(desc.angular_damping)
            .can_sleep(desc.can_sleep);

        let has_explicit_mass = if let Some(mp) = desc.mass_properties {
            if desc.body_type == RigidBodyType::Dynamic {
                builder = builder.additional_mass_properties(to_rapier_mass_properties(mp));
            }
            true
        } else {
            false
        };

        let rapier_handle = self.rigid_body_set.insert(builder.build());
        let handle = BodyHandle::new(self.alloc_id());
        self.bodies.insert(
            handle,
            BodyRecord {
                name: desc.name,
                rapier_handle,
                has_explicit_mass,
            },
        );
        Ok(handle)
    }

    fn add_collider(&mut self, desc: ColliderDesc) -> PhysicsResult<ColliderHandle> {
        desc.validate()?;
        let body_record = self
            .bodies
            .get(&desc.body)
            .ok_or(PhysicsError::BodyNotFound(desc.body))?;

        let local_pose = desc.local_pose.normalized()?;
        let (mut builder, effective_local_pose) = match desc.shape {
            ColliderShape::Box { size } => (
                ColliderBuilder::cuboid(size[0] * 0.5, size[1] * 0.5, size[2] * 0.5),
                local_pose,
            ),
            ColliderShape::Sphere { radius } => (ColliderBuilder::ball(radius), local_pose),
            ColliderShape::Cylinder { radius, length } => {
                // URDF / sim_physics cylinders are aligned along local Z, while Rapier's
                // Cylinder is aligned along local Y. Rotate +90 deg around local X to map +Y -> +Z.
                let y_to_z = Pose::from_xyz_rpy([0.0, 0.0, 0.0], [FRAC_PI_2, 0.0, 0.0]);
                (
                    ColliderBuilder::cylinder(length * 0.5, radius),
                    local_pose.compose(&y_to_z),
                )
            }
            ColliderShape::Capsule { radius, length } => {
                (ColliderBuilder::capsule_z(length * 0.5, radius), local_pose)
            }
            ColliderShape::HalfSpace { normal } => {
                let unit_normal = vec3_normalize(normal)?;
                (
                    ColliderBuilder::new(SharedShape::halfspace(to_rapier_vec(unit_normal))),
                    local_pose,
                )
            }
            ColliderShape::TriMesh { vertices, indices } => {
                let verts = vertices.into_iter().map(to_rapier_vec).collect();
                let trimesh = ColliderBuilder::trimesh(verts, indices)
                    .map_err(|e| PhysicsError::EngineFailure(e.to_string()))?;
                (trimesh, local_pose)
            }
        };

        builder = builder
            .position(to_rapier_pose(effective_local_pose))
            .friction(desc.material.friction)
            .restitution(desc.material.restitution)
            .sensor(desc.is_sensor);

        if let Some(density) = desc.material.density {
            builder = builder.density(density);
        } else if body_record.has_explicit_mass {
            // Preserve the rigid body's explicitly configured mass properties instead of
            // adding collider volume * default density on top.
            builder = builder.density(0.0);
        }

        let rapier_collider = self.collider_set.insert_with_parent(
            builder.build(),
            body_record.rapier_handle,
            &mut self.rigid_body_set,
        );
        let handle = ColliderHandle::new(self.alloc_id());
        self.colliders.insert(handle, rapier_collider);
        Ok(handle)
    }

    fn add_joint(&mut self, desc: JointDesc) -> PhysicsResult<JointHandle> {
        desc.validate()?;
        let parent_record = self
            .bodies
            .get(&desc.parent)
            .ok_or(PhysicsError::BodyNotFound(desc.parent))?;
        let child_record = self
            .bodies
            .get(&desc.child)
            .ok_or(PhysicsError::BodyNotFound(desc.child))?;

        let parent_rapier = parent_record.rapier_handle;
        let child_rapier = child_record.rapier_handle;

        let parent_anchor = desc.parent_anchor.normalized()?;
        let child_anchor = desc.child_anchor.normalized()?;

        let mut generic = match desc.joint_type {
            JointType::Revolute | JointType::Continuous => {
                let axis = vec3_normalize(desc.axis)?;
                let axis_rot = GenericJoint::complete_ang_frame(to_rapier_vec(axis));
                let frame1 = to_rapier_pose(parent_anchor) * RapierPose::from_rotation(axis_rot);
                let frame2 = to_rapier_pose(child_anchor) * RapierPose::from_rotation(axis_rot);
                let mut builder = GenericJointBuilder::new(JointAxesMask::LOCKED_REVOLUTE_AXES)
                    .local_frame1(frame1)
                    .local_frame2(frame2)
                    .contacts_enabled(desc.contacts_enabled);
                if desc.joint_type == JointType::Revolute {
                    if let Some(limit) = desc.limit {
                        builder = builder.limits(JointAxis::AngX, [limit.lower, limit.upper]);
                    }
                }
                builder.build()
            }
            JointType::Prismatic => {
                let axis = vec3_normalize(desc.axis)?;
                let axis_rot = GenericJoint::complete_ang_frame(to_rapier_vec(axis));
                let frame1 = to_rapier_pose(parent_anchor) * RapierPose::from_rotation(axis_rot);
                let frame2 = to_rapier_pose(child_anchor) * RapierPose::from_rotation(axis_rot);
                let mut builder = GenericJointBuilder::new(JointAxesMask::LOCKED_PRISMATIC_AXES)
                    .local_frame1(frame1)
                    .local_frame2(frame2)
                    .contacts_enabled(desc.contacts_enabled);
                if let Some(limit) = desc.limit {
                    builder = builder.limits(JointAxis::LinX, [limit.lower, limit.upper]);
                }
                builder.build()
            }
            JointType::Fixed => GenericJointBuilder::new(JointAxesMask::LOCKED_FIXED_AXES)
                .local_frame1(to_rapier_pose(parent_anchor))
                .local_frame2(to_rapier_pose(child_anchor))
                .contacts_enabled(desc.contacts_enabled)
                .build(),
            JointType::Spherical => GenericJointBuilder::new(JointAxesMask::LOCKED_SPHERICAL_AXES)
                .local_frame1(to_rapier_pose(parent_anchor))
                .local_frame2(to_rapier_pose(child_anchor))
                .contacts_enabled(desc.contacts_enabled)
                .build(),
            JointType::Floating => GenericJointBuilder::new(JointAxesMask::empty())
                .local_frame1(to_rapier_pose(parent_anchor))
                .local_frame2(to_rapier_pose(child_anchor))
                .contacts_enabled(desc.contacts_enabled)
                .build(),
        };

        Self::apply_joint_motor_config(
            &mut generic,
            desc.joint_type,
            desc.limit,
            desc.dynamics,
            JointTarget::Free,
        );

        let rapier_handle =
            self.impulse_joint_set
                .insert(parent_rapier, child_rapier, generic, true);

        let initial_wrapped = self.compute_wrapped_angle(rapier_handle).unwrap_or(0.0);

        let handle = JointHandle::new(self.alloc_id());
        self.joints.insert(
            handle,
            JointRecord {
                name: desc.name,
                joint_type: desc.joint_type,
                rapier_handle,
                limit: desc.limit,
                dynamics: desc.dynamics,
                target: JointTarget::Free,
                last_effort: 0.0,
                unwrapped_angle: initial_wrapped,
                prev_wrapped_angle: initial_wrapped,
            },
        );
        Ok(handle)
    }

    fn set_joint_target(&mut self, handle: JointHandle, target: JointTarget) -> PhysicsResult<()> {
        target.validate()?;

        let (joint_type, rapier_handle, limit, dynamics) = {
            let record = self
                .joints
                .get(&handle)
                .ok_or(PhysicsError::JointNotFound(handle))?;
            if actuated_axis(record.joint_type).is_none() && !matches!(target, JointTarget::Free) {
                return Err(PhysicsError::UnsupportedJointType(record.joint_type));
            }
            (
                record.joint_type,
                record.rapier_handle,
                record.limit,
                record.dynamics,
            )
        };

        if let Some(joint) = self.impulse_joint_set.get_mut(rapier_handle, true) {
            Self::apply_joint_motor_config(&mut joint.data, joint_type, limit, dynamics, target);
        }

        if let Some(record) = self.joints.get_mut(&handle) {
            record.target = target;
            if matches!(target, JointTarget::Free) {
                record.last_effort = 0.0;
            }
        }

        Ok(())
    }

    fn get_body_pose(&self, handle: BodyHandle) -> PhysicsResult<BodyPose> {
        let record = self
            .bodies
            .get(&handle)
            .ok_or(PhysicsError::BodyNotFound(handle))?;
        self.build_body_pose(handle, record)
    }

    fn get_body_poses(&self) -> Vec<BodyPose> {
        self.bodies
            .iter()
            .filter_map(|(&handle, record)| self.build_body_pose(handle, record).ok())
            .collect()
    }

    fn get_joint_state(&self, handle: JointHandle) -> PhysicsResult<JointState> {
        let record = self
            .joints
            .get(&handle)
            .ok_or(PhysicsError::JointNotFound(handle))?;
        self.build_joint_state(handle, record)
    }

    fn get_joint_states(&self) -> Vec<JointState> {
        self.joints
            .iter()
            .filter_map(|(&handle, record)| self.build_joint_state(handle, record).ok())
            .collect()
    }
}

fn actuated_axis(joint_type: JointType) -> Option<JointAxis> {
    match joint_type {
        JointType::Revolute | JointType::Continuous => Some(JointAxis::AngX),
        JointType::Prismatic => Some(JointAxis::LinX),
        JointType::Fixed | JointType::Spherical | JointType::Floating => None,
    }
}

fn combine_max_force(target_max: Option<f64>, limit: Option<JointLimit>) -> f64 {
    let limit_max = limit.and_then(|l| l.max_effort);
    match (target_max, limit_max) {
        (Some(a), Some(b)) => a.min(b),
        (Some(a), None) => a,
        (None, Some(b)) => b,
        (None, None) => f64::MAX,
    }
}

fn clamp_effort(effort: f64, limit: Option<JointLimit>) -> f64 {
    if let Some(max_effort) = limit.and_then(|l| l.max_effort) {
        effort.clamp(-max_effort, max_effort)
    } else {
        effort
    }
}

fn wrap_angle_diff(mut diff: f64) -> f64 {
    while diff > PI {
        diff -= 2.0 * PI;
    }
    while diff < -PI {
        diff += 2.0 * PI;
    }
    diff
}

fn to_rapier_vec(v: Vec3) -> RapierVector {
    RapierVector::new(v[0], v[1], v[2])
}

fn from_rapier_vec(v: RapierVector) -> Vec3 {
    [v.x, v.y, v.z]
}

fn to_rapier_rot(q: Quat) -> RapierRotation {
    RapierRotation::from_xyzw(q[0], q[1], q[2], q[3]).normalize()
}

fn from_rapier_rot(r: RapierRotation) -> Quat {
    [r.x, r.y, r.z, r.w]
}

fn to_rapier_pose(pose: Pose) -> RapierPose {
    RapierPose::from_parts(to_rapier_vec(pose.position), to_rapier_rot(pose.rotation))
}

fn from_rapier_pose(pose: RapierPose) -> Pose {
    Pose {
        position: from_rapier_vec(pose.translation),
        rotation: from_rapier_rot(pose.rotation),
    }
}

fn to_rapier_mass_properties(mp: MassProperties) -> RapierMassProperties {
    let com = to_rapier_vec(mp.center_of_mass);
    if let Some(inertia) = mp.inertia {
        if has_positive_inertia(inertia) {
            let mat = RapierMatrix::from_cols(
                RapierVector::new(inertia.ixx, inertia.ixy, inertia.ixz),
                RapierVector::new(inertia.ixy, inertia.iyy, inertia.iyz),
                RapierVector::new(inertia.ixz, inertia.iyz, inertia.izz),
            );
            return RapierMassProperties::with_inertia_matrix(com, mp.mass, mat);
        }
    }
    // Fallback isotropic angular inertia so dynamic bodies without an explicit inertia
    // tensor remain numerically stable even with zero-density or absent colliders.
    let fallback_inertia = (0.01 * mp.mass).max(1e-4);
    RapierMassProperties::new(com, mp.mass, RapierVector::splat(fallback_inertia))
}

fn has_positive_inertia(inertia: InertiaTensor) -> bool {
    inertia.ixx > 1e-12 || inertia.iyy > 1e-12 || inertia.izz > 1e-12
}
