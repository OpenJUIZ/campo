//! Engine-agnostic physics abstraction layer for `campo`.
//!
//! Upper layers (`campo_server`, `sim_urdf` converters, MCP tools, `juiz` integration)
//! depend only on [`PhysicsEngine`] and the intermediate types defined in this crate,
//! without exposing engine-specific types (such as `rapier3d`).

mod engine;
mod error;
mod math;
#[cfg(feature = "physics-rapier")]
mod rapier;
mod types;
#[cfg(feature = "urdf")]
mod urdf;

pub use engine::{validate_dt, validate_gravity, PhysicsEngine};
pub use error::{PhysicsError, PhysicsResult};
pub use math::{
    quat_conjugate, quat_from_rpy, quat_identity, quat_multiply, quat_normalize, quat_rotate_vec3,
    quat_to_rpy, vec3_is_finite, vec3_norm, vec3_normalize, Pose, Quat, Vec3,
};
#[cfg(feature = "physics-rapier")]
pub use rapier::RapierPhysicsEngine;
pub use types::{
    BodyHandle, BodyPose, ColliderDesc, ColliderHandle, ColliderMaterial, ColliderShape,
    InertiaTensor, JointDesc, JointDynamics, JointHandle, JointLimit, JointState, JointTarget,
    JointType, MassProperties, RigidBodyDesc, RigidBodyType,
};
#[cfg(feature = "urdf")]
pub use urdf::{load_urdf_into_engine, LoadedUrdfModel, UrdfLoadOptions};

/// Default gravity vector in URDF Z-up right-handed coordinates (m/s^2).
pub const DEFAULT_GRAVITY: Vec3 = [0.0, 0.0, -9.81];
