use thiserror::Error;

use crate::types::{BodyHandle, JointHandle, JointType};

/// Result alias for `sim_physics` operations.
pub type PhysicsResult<T> = Result<T, PhysicsError>;

/// Engine-agnostic error type returned by [`crate::PhysicsEngine`] operations.
#[derive(Debug, Error, Clone, PartialEq)]
pub enum PhysicsError {
    #[error("invalid argument: {0}")]
    InvalidArgument(String),

    #[error("rigid body not found: {0}")]
    BodyNotFound(BodyHandle),

    #[error("joint not found: {0}")]
    JointNotFound(JointHandle),

    #[error("unsupported joint type: {0:?}")]
    UnsupportedJointType(JointType),

    #[error("invalid joint connection between parent {parent} and child {child}: {reason}")]
    InvalidJointConnection {
        parent: BodyHandle,
        child: BodyHandle,
        reason: String,
    },

    #[error("physics engine failure: {0}")]
    EngineFailure(String),
}
