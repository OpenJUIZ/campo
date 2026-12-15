use std::fmt;

use serde::{Deserialize, Serialize};

use crate::error::{PhysicsError, PhysicsResult};
use crate::math::{vec3_is_finite, vec3_normalize, Pose, Vec3};

/// Opaque identifier for a rigid body managed by a [`crate::PhysicsEngine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct BodyHandle(u64);

impl BodyHandle {
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }
}

impl fmt::Display for BodyHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "body#{}", self.0)
    }
}

/// Opaque identifier for a collider managed by a [`crate::PhysicsEngine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct ColliderHandle(u64);

impl ColliderHandle {
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }
}

impl fmt::Display for ColliderHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "collider#{}", self.0)
    }
}

/// Opaque identifier for a joint managed by a [`crate::PhysicsEngine`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(transparent)]
pub struct JointHandle(u64);

impl JointHandle {
    pub const fn new(raw: u64) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> u64 {
        self.0
    }
}

impl fmt::Display for JointHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "joint#{}", self.0)
    }
}

/// Motion type of a rigid body.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RigidBodyType {
    Fixed,
    Dynamic,
    Kinematic,
}

/// Symmetric 3x3 inertia tensor expressed in the body inertial frame (kg*m^2).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct InertiaTensor {
    pub ixx: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyy: f64,
    pub iyz: f64,
    pub izz: f64,
}

impl InertiaTensor {
    pub fn diagonal(ixx: f64, iyy: f64, izz: f64) -> Self {
        Self {
            ixx,
            ixy: 0.0,
            ixz: 0.0,
            iyy,
            iyz: 0.0,
            izz,
        }
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        let components = [self.ixx, self.ixy, self.ixz, self.iyy, self.iyz, self.izz];
        if !components.iter().all(|v| v.is_finite()) {
            return Err(PhysicsError::InvalidArgument(
                "inertia tensor contains non-finite values".to_string(),
            ));
        }
        if self.ixx < 0.0 || self.iyy < 0.0 || self.izz < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "inertia diagonal components must be non-negative: ({}, {}, {})",
                self.ixx, self.iyy, self.izz
            )));
        }
        Ok(())
    }
}

/// Mass and inertial properties of a rigid body.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct MassProperties {
    pub mass: f64,
    pub center_of_mass: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<InertiaTensor>,
}

impl MassProperties {
    pub fn from_mass(mass: f64) -> Self {
        Self {
            mass,
            center_of_mass: [0.0, 0.0, 0.0],
            inertia: None,
        }
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        if !self.mass.is_finite() || self.mass < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "mass must be finite and non-negative, got {}",
                self.mass
            )));
        }
        if !vec3_is_finite(self.center_of_mass) {
            return Err(PhysicsError::InvalidArgument(format!(
                "center_of_mass contains non-finite values: {:?}",
                self.center_of_mass
            )));
        }
        if let Some(inertia) = &self.inertia {
            inertia.validate()?;
        }
        Ok(())
    }
}

/// Engine-agnostic description used to create a rigid body.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RigidBodyDesc {
    pub name: String,
    pub body_type: RigidBodyType,
    pub initial_pose: Pose,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_properties: Option<MassProperties>,
    pub linear_damping: f64,
    pub angular_damping: f64,
    pub can_sleep: bool,
}

impl RigidBodyDesc {
    pub fn dynamic(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            body_type: RigidBodyType::Dynamic,
            initial_pose: Pose::identity(),
            mass_properties: None,
            linear_damping: 0.0,
            angular_damping: 0.0,
            can_sleep: true,
        }
    }

    pub fn fixed(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            body_type: RigidBodyType::Fixed,
            initial_pose: Pose::identity(),
            mass_properties: None,
            linear_damping: 0.0,
            angular_damping: 0.0,
            can_sleep: true,
        }
    }

    pub fn kinematic(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            body_type: RigidBodyType::Kinematic,
            initial_pose: Pose::identity(),
            mass_properties: None,
            linear_damping: 0.0,
            angular_damping: 0.0,
            can_sleep: true,
        }
    }

    pub fn with_pose(mut self, pose: Pose) -> Self {
        self.initial_pose = pose;
        self
    }

    pub fn with_mass_properties(mut self, mass_properties: MassProperties) -> Self {
        self.mass_properties = Some(mass_properties);
        self
    }

    pub fn with_damping(mut self, linear: f64, angular: f64) -> Self {
        self.linear_damping = linear;
        self.angular_damping = angular;
        self
    }

    pub fn with_can_sleep(mut self, can_sleep: bool) -> Self {
        self.can_sleep = can_sleep;
        self
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        if self.name.trim().is_empty() {
            return Err(PhysicsError::InvalidArgument(
                "rigid body name must not be empty".to_string(),
            ));
        }
        self.initial_pose.validate()?;
        if !self.linear_damping.is_finite() || self.linear_damping < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "linear_damping must be finite and non-negative, got {}",
                self.linear_damping
            )));
        }
        if !self.angular_damping.is_finite() || self.angular_damping < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "angular_damping must be finite and non-negative, got {}",
                self.angular_damping
            )));
        }
        if let Some(mp) = &self.mass_properties {
            mp.validate()?;
            if self.body_type == RigidBodyType::Dynamic && mp.mass <= 0.0 {
                return Err(PhysicsError::InvalidArgument(format!(
                    "dynamic rigid body '{}' must have positive mass, got {}",
                    self.name, mp.mass
                )));
            }
        }
        Ok(())
    }
}

/// Collision shape geometry independent of the underlying physics engine.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ColliderShape {
    /// Axis-aligned box with full dimensions `[sx, sy, sz]` in meters.
    Box { size: Vec3 },
    /// Sphere with `radius` in meters.
    Sphere { radius: f64 },
    /// Cylinder aligned along local Z axis (URDF convention) with `radius` and total `length`.
    Cylinder { radius: f64, length: f64 },
    /// Capsule aligned along local Z axis with `radius` and cylindrical segment `length`.
    Capsule { radius: f64, length: f64 },
    /// Infinite half-space plane defined by its outward `normal` vector.
    HalfSpace { normal: Vec3 },
    /// Triangle mesh specified by vertex positions and triangle index triples.
    TriMesh {
        vertices: Vec<Vec3>,
        indices: Vec<[u32; 3]>,
    },
}

impl ColliderShape {
    pub fn half_extents(&self) -> Option<Vec3> {
        match self {
            Self::Box { size } => Some([size[0] * 0.5, size[1] * 0.5, size[2] * 0.5]),
            _ => None,
        }
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        match self {
            Self::Box { size } => {
                if !vec3_is_finite(*size) || size.iter().any(|&dim| dim <= 0.0) {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "box size dimensions must be finite and positive: {size:?}"
                    )));
                }
            }
            Self::Sphere { radius } => {
                if !radius.is_finite() || *radius <= 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "sphere radius must be finite and positive, got {radius}"
                    )));
                }
            }
            Self::Cylinder { radius, length } => {
                if !radius.is_finite() || *radius <= 0.0 || !length.is_finite() || *length <= 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "cylinder radius and length must be finite and positive, got radius={radius}, length={length}"
                    )));
                }
            }
            Self::Capsule { radius, length } => {
                if !radius.is_finite() || *radius <= 0.0 || !length.is_finite() || *length < 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "capsule requires finite radius > 0 and length >= 0, got radius={radius}, length={length}"
                    )));
                }
            }
            Self::HalfSpace { normal } => {
                vec3_normalize(*normal)?;
            }
            Self::TriMesh { vertices, indices } => {
                if vertices.is_empty() || indices.is_empty() {
                    return Err(PhysicsError::InvalidArgument(
                        "trimesh must contain at least one vertex and one triangle".to_string(),
                    ));
                }
                if !vertices.iter().all(|v| vec3_is_finite(*v)) {
                    return Err(PhysicsError::InvalidArgument(
                        "trimesh vertices contain non-finite coordinates".to_string(),
                    ));
                }
                let vertex_count = vertices.len();
                for tri in indices {
                    if tri.iter().any(|&idx| (idx as usize) >= vertex_count) {
                        return Err(PhysicsError::InvalidArgument(format!(
                            "trimesh index {tri:?} out of bounds for {vertex_count} vertices"
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

/// Surface material properties for a collider.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ColliderMaterial {
    pub friction: f64,
    pub restitution: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub density: Option<f64>,
}

impl Default for ColliderMaterial {
    fn default() -> Self {
        Self {
            friction: 0.5,
            restitution: 0.0,
            density: None,
        }
    }
}

impl ColliderMaterial {
    pub fn validate(&self) -> PhysicsResult<()> {
        if !self.friction.is_finite() || self.friction < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "friction must be finite and non-negative, got {}",
                self.friction
            )));
        }
        if !self.restitution.is_finite() || !(0.0..=1.0).contains(&self.restitution) {
            return Err(PhysicsError::InvalidArgument(format!(
                "restitution must be finite and in [0.0, 1.0], got {}",
                self.restitution
            )));
        }
        if let Some(density) = self.density {
            if !density.is_finite() || density <= 0.0 {
                return Err(PhysicsError::InvalidArgument(format!(
                    "density must be finite and positive, got {density}"
                )));
            }
        }
        Ok(())
    }
}

/// Engine-agnostic description used to attach a collider to a rigid body.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ColliderDesc {
    pub body: BodyHandle,
    pub shape: ColliderShape,
    pub local_pose: Pose,
    pub material: ColliderMaterial,
    pub is_sensor: bool,
}

impl ColliderDesc {
    pub fn new(body: BodyHandle, shape: ColliderShape) -> Self {
        Self {
            body,
            shape,
            local_pose: Pose::identity(),
            material: ColliderMaterial::default(),
            is_sensor: false,
        }
    }

    pub fn with_local_pose(mut self, local_pose: Pose) -> Self {
        self.local_pose = local_pose;
        self
    }

    pub fn with_material(mut self, material: ColliderMaterial) -> Self {
        self.material = material;
        self
    }

    pub fn with_sensor(mut self, is_sensor: bool) -> Self {
        self.is_sensor = is_sensor;
        self
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        self.shape.validate()?;
        self.local_pose.validate()?;
        self.material.validate()?;
        Ok(())
    }
}

/// Joint kinematic type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointType {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Spherical,
    Floating,
}

impl JointType {
    /// Returns `true` for 1-DoF joints that support motor/effort actuation.
    pub const fn is_actuated(self) -> bool {
        matches!(self, Self::Revolute | Self::Continuous | Self::Prismatic)
    }
}

/// Motion and effort limits for a 1-DoF joint.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointLimit {
    pub lower: f64,
    pub upper: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_effort: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_velocity: Option<f64>,
}

impl JointLimit {
    pub fn validate(&self) -> PhysicsResult<()> {
        if !self.lower.is_finite() || !self.upper.is_finite() {
            return Err(PhysicsError::InvalidArgument(
                "joint limit bounds must be finite".to_string(),
            ));
        }
        if self.lower > self.upper {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint limit lower ({}) must be <= upper ({})",
                self.lower, self.upper
            )));
        }
        if let Some(max_effort) = self.max_effort {
            if !max_effort.is_finite() || max_effort < 0.0 {
                return Err(PhysicsError::InvalidArgument(format!(
                    "joint max_effort must be finite and non-negative, got {max_effort}"
                )));
            }
        }
        if let Some(max_velocity) = self.max_velocity {
            if !max_velocity.is_finite() || max_velocity < 0.0 {
                return Err(PhysicsError::InvalidArgument(format!(
                    "joint max_velocity must be finite and non-negative, got {max_velocity}"
                )));
            }
        }
        Ok(())
    }
}

/// Passive dynamic properties of a joint.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct JointDynamics {
    pub damping: f64,
    pub friction: f64,
}

impl Default for JointDynamics {
    fn default() -> Self {
        Self {
            damping: 0.0,
            friction: 0.0,
        }
    }
}

impl JointDynamics {
    pub fn validate(&self) -> PhysicsResult<()> {
        if !self.damping.is_finite() || self.damping < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint damping must be finite and non-negative, got {}",
                self.damping
            )));
        }
        if !self.friction.is_finite() || self.friction < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint friction must be finite and non-negative, got {}",
                self.friction
            )));
        }
        Ok(())
    }
}

/// Engine-agnostic description used to create a joint connecting two rigid bodies.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointDesc {
    pub name: String,
    pub joint_type: JointType,
    pub parent: BodyHandle,
    pub child: BodyHandle,
    pub parent_anchor: Pose,
    pub child_anchor: Pose,
    pub axis: Vec3,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limit: Option<JointLimit>,
    pub dynamics: JointDynamics,
    pub contacts_enabled: bool,
}

impl JointDesc {
    pub fn new(
        name: impl Into<String>,
        joint_type: JointType,
        parent: BodyHandle,
        child: BodyHandle,
    ) -> Self {
        Self {
            name: name.into(),
            joint_type,
            parent,
            child,
            parent_anchor: Pose::identity(),
            child_anchor: Pose::identity(),
            axis: [1.0, 0.0, 0.0],
            limit: None,
            dynamics: JointDynamics::default(),
            contacts_enabled: false,
        }
    }

    pub fn with_anchors(mut self, parent_anchor: Pose, child_anchor: Pose) -> Self {
        self.parent_anchor = parent_anchor;
        self.child_anchor = child_anchor;
        self
    }

    pub fn with_axis(mut self, axis: Vec3) -> Self {
        self.axis = axis;
        self
    }

    pub fn with_limit(mut self, limit: JointLimit) -> Self {
        self.limit = Some(limit);
        self
    }

    pub fn with_dynamics(mut self, dynamics: JointDynamics) -> Self {
        self.dynamics = dynamics;
        self
    }

    pub fn with_contacts_enabled(mut self, enabled: bool) -> Self {
        self.contacts_enabled = enabled;
        self
    }

    pub fn validate(&self) -> PhysicsResult<()> {
        if self.name.trim().is_empty() {
            return Err(PhysicsError::InvalidArgument(
                "joint name must not be empty".to_string(),
            ));
        }
        if self.parent == self.child {
            return Err(PhysicsError::InvalidJointConnection {
                parent: self.parent,
                child: self.child,
                reason: "parent and child rigid bodies must be distinct".to_string(),
            });
        }
        self.parent_anchor.validate()?;
        self.child_anchor.validate()?;

        match self.joint_type {
            JointType::Revolute | JointType::Continuous | JointType::Prismatic => {
                vec3_normalize(self.axis)?;
            }
            JointType::Fixed | JointType::Spherical | JointType::Floating => {
                if !vec3_is_finite(self.axis) {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint axis contains non-finite values: {:?}",
                        self.axis
                    )));
                }
            }
        }

        if let Some(limit) = &self.limit {
            limit.validate()?;
        }
        self.dynamics.validate()?;
        Ok(())
    }
}

/// Joint actuator target command.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum JointTarget {
    /// Disables motor actuation on the joint.
    Free,
    /// PD position control target (radians for revolute/continuous, meters for prismatic).
    Position {
        target: f64,
        stiffness: f64,
        damping: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_force: Option<f64>,
    },
    /// Velocity control target (rad/s or m/s).
    Velocity {
        target: f64,
        damping: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        max_force: Option<f64>,
    },
    /// Direct torque (Nm) or force (N) command.
    Torque { effort: f64 },
}

impl JointTarget {
    pub fn validate(&self) -> PhysicsResult<()> {
        match *self {
            Self::Free => Ok(()),
            Self::Position {
                target,
                stiffness,
                damping,
                max_force,
            } => {
                if !target.is_finite() {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint position target must be finite, got {target}"
                    )));
                }
                if !stiffness.is_finite() || stiffness < 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint stiffness must be finite and non-negative, got {stiffness}"
                    )));
                }
                if !damping.is_finite() || damping < 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint damping must be finite and non-negative, got {damping}"
                    )));
                }
                validate_optional_max_force(max_force)
            }
            Self::Velocity {
                target,
                damping,
                max_force,
            } => {
                if !target.is_finite() {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint velocity target must be finite, got {target}"
                    )));
                }
                if !damping.is_finite() || damping < 0.0 {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint damping must be finite and non-negative, got {damping}"
                    )));
                }
                validate_optional_max_force(max_force)
            }
            Self::Torque { effort } => {
                if !effort.is_finite() {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "joint torque effort must be finite, got {effort}"
                    )));
                }
                Ok(())
            }
        }
    }
}

fn validate_optional_max_force(max_force: Option<f64>) -> PhysicsResult<()> {
    if let Some(limit) = max_force {
        if !limit.is_finite() || limit < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint max_force must be finite and non-negative, got {limit}"
            )));
        }
    }
    Ok(())
}

/// Snapshot of a rigid body's world pose and velocities.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyPose {
    pub handle: BodyHandle,
    pub name: String,
    pub pose: Pose,
    pub linear_velocity: Vec3,
    pub angular_velocity: Vec3,
}

/// Snapshot of a joint's kinematic and dynamic state.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointState {
    pub handle: JointHandle,
    pub name: String,
    pub position: f64,
    pub velocity: f64,
    pub effort: f64,
}
