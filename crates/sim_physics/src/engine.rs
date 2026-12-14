use crate::error::{PhysicsError, PhysicsResult};
use crate::math::{vec3_is_finite, Vec3};
use crate::types::{
    BodyHandle, BodyPose, ColliderDesc, ColliderHandle, JointDesc, JointHandle, JointState,
    JointTarget, RigidBodyDesc,
};

/// Validates a simulation step duration `dt` (must be finite and strictly positive).
pub fn validate_dt(dt: f64) -> PhysicsResult<()> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(PhysicsError::InvalidArgument(format!(
            "timestep dt must be finite and strictly positive, got {dt}"
        )));
    }
    Ok(())
}

/// Validates a gravity vector (all components must be finite).
pub fn validate_gravity(gravity: Vec3) -> PhysicsResult<()> {
    if !vec3_is_finite(gravity) {
        return Err(PhysicsError::InvalidArgument(format!(
            "gravity vector contains non-finite values: {gravity:?}"
        )));
    }
    Ok(())
}

/// Engine-agnostic rigid-body and multibody physics abstraction.
///
/// Implementations (e.g., `rapier3d`, future `MuJoCo`) own all engine-specific state
/// behind this trait so upper layers never depend on engine internals.
pub trait PhysicsEngine: Send {
    /// Resets the physics world, clearing all bodies, colliders, and joints and setting
    /// `sim_time` to `0.0`. The configured gravity vector is preserved across resets.
    fn reset(&mut self);

    /// Advances the physics world by `dt` seconds (`dt > 0.0` and finite).
    fn step(&mut self, dt: f64) -> PhysicsResult<()>;

    /// Returns elapsed simulation time in seconds since initialization or last reset.
    fn sim_time(&self) -> f64;

    /// Sets the global gravity vector in m/s^2.
    fn set_gravity(&mut self, gravity: Vec3) -> PhysicsResult<()>;

    /// Returns the current global gravity vector in m/s^2.
    fn gravity(&self) -> Vec3;

    /// Adds a rigid body and returns its opaque handle.
    fn add_body(&mut self, desc: RigidBodyDesc) -> PhysicsResult<BodyHandle>;

    /// Attaches a collider to an existing rigid body and returns its opaque handle.
    fn add_collider(&mut self, desc: ColliderDesc) -> PhysicsResult<ColliderHandle>;

    /// Adds a joint between two existing rigid bodies and returns its opaque handle.
    fn add_joint(&mut self, desc: JointDesc) -> PhysicsResult<JointHandle>;

    /// Applies an actuator command to an existing joint.
    fn set_joint_target(&mut self, handle: JointHandle, target: JointTarget) -> PhysicsResult<()>;

    /// Queries the pose and velocity of a single rigid body.
    fn get_body_pose(&self, handle: BodyHandle) -> PhysicsResult<BodyPose>;

    /// Queries poses and velocities of all rigid bodies in deterministic handle order.
    fn get_body_poses(&self) -> Vec<BodyPose>;

    /// Queries the kinematic/dynamic state of a single joint.
    fn get_joint_state(&self, handle: JointHandle) -> PhysicsResult<JointState>;

    /// Queries the kinematic/dynamic states of all joints in deterministic handle order.
    fn get_joint_states(&self) -> Vec<JointState>;
}
