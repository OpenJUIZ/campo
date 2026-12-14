use std::collections::{BTreeMap, HashMap, HashSet, VecDeque};

use serde::{Deserialize, Serialize};
use sim_urdf::{
    GeometryInfo, InertiaInfo, InertialInfo, JointInfo, JointTypeInfo, LinkInfo, ModelStructure,
};

use crate::engine::PhysicsEngine;
use crate::error::{PhysicsError, PhysicsResult};
use crate::math::{quat_from_rpy, quat_rotate_vec3, vec3_norm, Pose, Quat};
use crate::types::{
    BodyHandle, ColliderDesc, ColliderHandle, ColliderMaterial, ColliderShape, InertiaTensor,
    JointDesc, JointDynamics, JointHandle, JointLimit, JointType, MassProperties, RigidBodyDesc,
};

const GROUND_BODY_NAME: &str = "__ground_plane__";

/// Options controlling how a URDF [`ModelStructure`] is loaded into a [`PhysicsEngine`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct UrdfLoadOptions {
    /// World pose applied to root links.
    pub base_pose: Pose,
    /// When `true`, root links are created as fixed bodies; when `false`, as dynamic bodies.
    pub fix_base: bool,
    /// When `true`, adds a horizontal static ground plane (`HalfSpace`, normal `+Z`).
    pub add_ground_plane: bool,
    /// Z height (meters) of the optional ground plane.
    pub ground_height: f64,
    /// Fallback mass (kg) for dynamic links without valid `<inertial>` mass.
    pub default_link_mass: f64,
    /// Default collider surface material.
    pub default_material: ColliderMaterial,
    /// Default passive joint damping applied to non-fixed joints.
    pub default_joint_damping: f64,
    /// Whether dynamic robot links are allowed to sleep.
    pub can_sleep: bool,
    /// Whether collisions between parent and child links connected by a joint are enabled.
    pub joint_contacts_enabled: bool,
}

impl Default for UrdfLoadOptions {
    fn default() -> Self {
        Self {
            base_pose: Pose::identity(),
            fix_base: true,
            add_ground_plane: false,
            ground_height: 0.0,
            default_link_mass: 1.0,
            default_material: ColliderMaterial::default(),
            default_joint_damping: 0.0,
            can_sleep: false,
            joint_contacts_enabled: false,
        }
    }
}

impl UrdfLoadOptions {
    pub fn with_base_pose(mut self, base_pose: Pose) -> Self {
        self.base_pose = base_pose;
        self
    }

    pub fn with_fix_base(mut self, fix_base: bool) -> Self {
        self.fix_base = fix_base;
        self
    }

    pub fn with_ground_plane(mut self, add_ground_plane: bool) -> Self {
        self.add_ground_plane = add_ground_plane;
        self
    }

    pub fn with_ground_height(mut self, ground_height: f64) -> Self {
        self.ground_height = ground_height;
        self
    }

    pub fn with_default_link_mass(mut self, mass: f64) -> Self {
        self.default_link_mass = mass;
        self
    }

    pub fn with_default_material(mut self, material: ColliderMaterial) -> Self {
        self.default_material = material;
        self
    }

    pub fn with_default_joint_damping(mut self, damping: f64) -> Self {
        self.default_joint_damping = damping;
        self
    }

    pub fn with_can_sleep(mut self, can_sleep: bool) -> Self {
        self.can_sleep = can_sleep;
        self
    }

    pub fn with_joint_contacts_enabled(mut self, enabled: bool) -> Self {
        self.joint_contacts_enabled = enabled;
        self
    }

    fn validate(&self) -> PhysicsResult<()> {
        self.base_pose.validate()?;
        if !self.ground_height.is_finite() {
            return Err(PhysicsError::InvalidArgument(format!(
                "ground_height must be finite, got {}",
                self.ground_height
            )));
        }
        if !self.default_link_mass.is_finite() || self.default_link_mass <= 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "default_link_mass must be finite and positive, got {}",
                self.default_link_mass
            )));
        }
        self.default_material.validate()?;
        if !self.default_joint_damping.is_finite() || self.default_joint_damping < 0.0 {
            return Err(PhysicsError::InvalidArgument(format!(
                "default_joint_damping must be finite and non-negative, got {}",
                self.default_joint_damping
            )));
        }
        Ok(())
    }
}

/// Result of loading a URDF model into a [`PhysicsEngine`], containing handle mappings.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LoadedUrdfModel {
    pub model_name: String,
    pub root_links: Vec<String>,
    pub link_bodies: BTreeMap<String, BodyHandle>,
    pub joint_handles: BTreeMap<String, JointHandle>,
    pub link_colliders: BTreeMap<String, Vec<ColliderHandle>>,
    pub ground_body: Option<BodyHandle>,
    pub ground_collider: Option<ColliderHandle>,
    pub warnings: Vec<String>,
}

impl LoadedUrdfModel {
    pub fn body_handle(&self, link_name: &str) -> Option<BodyHandle> {
        self.link_bodies.get(link_name).copied()
    }

    pub fn joint_handle(&self, joint_name: &str) -> Option<JointHandle> {
        self.joint_handles.get(joint_name).copied()
    }
}

/// Converts a parsed URDF [`ModelStructure`] into rigid bodies, colliders, and joints
/// inside any engine-agnostic [`PhysicsEngine`].
pub fn load_urdf_into_engine(
    engine: &mut dyn PhysicsEngine,
    model: &ModelStructure,
    options: &UrdfLoadOptions,
) -> PhysicsResult<LoadedUrdfModel> {
    options.validate()?;

    if model.links.is_empty() {
        return Err(PhysicsError::InvalidArgument(
            "URDF model must contain at least one link".to_string(),
        ));
    }

    // Index links and validate uniqueness.
    let mut link_map: HashMap<&str, &LinkInfo> = HashMap::with_capacity(model.links.len());
    for link in &model.links {
        if link.name.trim().is_empty() {
            return Err(PhysicsError::InvalidArgument(
                "URDF link name must not be empty".to_string(),
            ));
        }
        if link_map.insert(link.name.as_str(), link).is_some() {
            return Err(PhysicsError::InvalidArgument(format!(
                "duplicate URDF link name '{}'",
                link.name
            )));
        }
    }

    // Validate joints and build kinematic tree adjacency.
    let mut joint_names: HashSet<&str> = HashSet::with_capacity(model.joints.len());
    let mut children_by_parent: HashMap<&str, Vec<&JointInfo>> = HashMap::new();
    let mut child_links: HashSet<&str> = HashSet::with_capacity(model.joints.len());

    for joint in &model.joints {
        if joint.name.trim().is_empty() {
            return Err(PhysicsError::InvalidArgument(
                "URDF joint name must not be empty".to_string(),
            ));
        }
        if !joint_names.insert(joint.name.as_str()) {
            return Err(PhysicsError::InvalidArgument(format!(
                "duplicate URDF joint name '{}'",
                joint.name
            )));
        }
        if !link_map.contains_key(joint.parent.as_str()) {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint '{}' references unknown parent link '{}'",
                joint.name, joint.parent
            )));
        }
        if !link_map.contains_key(joint.child.as_str()) {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint '{}' references unknown child link '{}'",
                joint.name, joint.child
            )));
        }
        if joint.parent == joint.child {
            return Err(PhysicsError::InvalidArgument(format!(
                "joint '{}' connects link '{}' to itself",
                joint.name, joint.parent
            )));
        }
        if !child_links.insert(joint.child.as_str()) {
            return Err(PhysicsError::InvalidArgument(format!(
                "link '{}' has multiple parent joints (closed loops are not supported)",
                joint.child
            )));
        }
        // Validate joint type up front so we fail before mutating the engine.
        convert_joint_type(joint.joint_type, &joint.name)?;

        children_by_parent
            .entry(joint.parent.as_str())
            .or_default()
            .push(joint);
    }

    // Identify root links in URDF declaration order.
    let root_links: Vec<String> = model
        .links
        .iter()
        .filter(|l| !child_links.contains(l.name.as_str()))
        .map(|l| l.name.clone())
        .collect();

    if root_links.is_empty() {
        return Err(PhysicsError::InvalidArgument(
            "URDF model has no root link (kinematic cycle detected)".to_string(),
        ));
    }

    // Forward kinematics (BFS from roots) to compute initial world poses for all links at q = 0.
    let base_pose = options.base_pose.normalized()?;
    let mut world_poses: HashMap<&str, Pose> = HashMap::with_capacity(model.links.len());
    let mut queue: VecDeque<&str> = VecDeque::with_capacity(model.links.len());

    for root in &root_links {
        world_poses.insert(root.as_str(), base_pose);
        queue.push_back(root.as_str());
    }

    while let Some(parent_name) = queue.pop_front() {
        let parent_pose = world_poses[parent_name];
        if let Some(outgoing) = children_by_parent.get(parent_name) {
            for joint in outgoing {
                let joint_origin = Pose::from_xyz_rpy(joint.origin.xyz, joint.origin.rpy);
                let child_pose = parent_pose.compose(&joint_origin).normalized()?;
                if world_poses
                    .insert(joint.child.as_str(), child_pose)
                    .is_some()
                {
                    return Err(PhysicsError::InvalidArgument(format!(
                        "kinematic cycle detected involving link '{}'",
                        joint.child
                    )));
                }
                queue.push_back(joint.child.as_str());
            }
        }
    }

    if world_poses.len() != model.links.len() {
        return Err(PhysicsError::InvalidArgument(
            "URDF kinematic graph contains a cycle or disconnected closed loop".to_string(),
        ));
    }

    let root_set: HashSet<&str> = root_links.iter().map(String::as_str).collect();
    let mut link_bodies: BTreeMap<String, BodyHandle> = BTreeMap::new();
    let mut link_colliders: BTreeMap<String, Vec<ColliderHandle>> = BTreeMap::new();
    let mut joint_handles: BTreeMap<String, JointHandle> = BTreeMap::new();
    let mut warnings: Vec<String> = Vec::new();

    // Optional ground plane.
    let (ground_body, ground_collider) = if options.add_ground_plane {
        let body = engine.add_body(
            RigidBodyDesc::fixed(GROUND_BODY_NAME).with_pose(Pose::from_position([
                0.0,
                0.0,
                options.ground_height,
            ])),
        )?;
        let collider = engine.add_collider(
            ColliderDesc::new(
                body,
                ColliderShape::HalfSpace {
                    normal: [0.0, 0.0, 1.0],
                },
            )
            .with_material(options.default_material),
        )?;
        (Some(body), Some(collider))
    } else {
        (None, None)
    };

    // Create rigid bodies and colliders for every link.
    for link in &model.links {
        let pose = world_poses[link.name.as_str()];
        let is_fixed = options.fix_base && root_set.contains(link.name.as_str());

        let mut body_desc = if is_fixed {
            RigidBodyDesc::fixed(&link.name)
        } else {
            let mass_props =
                build_mass_properties(link.inertial.as_ref(), options.default_link_mass);
            RigidBodyDesc::dynamic(&link.name).with_mass_properties(mass_props)
        };
        body_desc = body_desc.with_pose(pose).with_can_sleep(options.can_sleep);

        let body_handle = engine.add_body(body_desc)?;
        link_bodies.insert(link.name.clone(), body_handle);

        let mut col_handles = Vec::new();
        for collision in &link.collisions {
            let local_pose = Pose::from_xyz_rpy(collision.origin.xyz, collision.origin.rpy);
            match convert_geometry(&collision.geometry) {
                Some(shape) => {
                    let col_handle = engine.add_collider(
                        ColliderDesc::new(body_handle, shape)
                            .with_local_pose(local_pose)
                            .with_material(options.default_material),
                    )?;
                    col_handles.push(col_handle);
                }
                None => {
                    if let GeometryInfo::Mesh { filename, .. } = &collision.geometry {
                        warnings.push(format!(
                            "skipped mesh collider '{filename}' on link '{}' (mesh geometry loading requires resolved triangles)",
                            link.name
                        ));
                    }
                }
            }
        }
        link_colliders.insert(link.name.clone(), col_handles);
    }

    // Create joints connecting parent and child links.
    for joint in &model.joints {
        let joint_type = convert_joint_type(joint.joint_type, &joint.name)?;
        let parent_body = link_bodies[&joint.parent];
        let child_body = link_bodies[&joint.child];
        let parent_anchor = Pose::from_xyz_rpy(joint.origin.xyz, joint.origin.rpy);

        // URDF default axis is [1, 0, 0] when omitted; handle zero vectors gracefully.
        let axis = if vec3_norm(joint.axis) > 1e-12 {
            joint.axis
        } else {
            [1.0, 0.0, 0.0]
        };

        let mut desc = JointDesc::new(&joint.name, joint_type, parent_body, child_body)
            .with_anchors(parent_anchor, Pose::identity())
            .with_axis(axis)
            .with_contacts_enabled(options.joint_contacts_enabled);

        if joint_type != JointType::Fixed {
            desc = desc.with_dynamics(JointDynamics {
                damping: options.default_joint_damping,
                friction: 0.0,
            });
        }

        if let Some(limit) = &joint.limit {
            let max_effort = (limit.effort > 0.0).then_some(limit.effort);
            let max_velocity = (limit.velocity > 0.0).then_some(limit.velocity);
            let (lower, upper) = if limit.lower <= limit.upper {
                (limit.lower, limit.upper)
            } else {
                warnings.push(format!(
                    "joint '{}' has lower limit ({}) > upper limit ({}); swapping bounds",
                    joint.name, limit.lower, limit.upper
                ));
                (limit.upper, limit.lower)
            };
            desc = desc.with_limit(JointLimit {
                lower,
                upper,
                max_effort,
                max_velocity,
            });
        }

        let handle = engine.add_joint(desc)?;
        joint_handles.insert(joint.name.clone(), handle);
    }

    Ok(LoadedUrdfModel {
        model_name: model.name.clone(),
        root_links,
        link_bodies,
        joint_handles,
        link_colliders,
        ground_body,
        ground_collider,
        warnings,
    })
}

fn convert_joint_type(jt: JointTypeInfo, joint_name: &str) -> PhysicsResult<JointType> {
    match jt {
        JointTypeInfo::Revolute => Ok(JointType::Revolute),
        JointTypeInfo::Continuous => Ok(JointType::Continuous),
        JointTypeInfo::Prismatic => Ok(JointType::Prismatic),
        JointTypeInfo::Fixed => Ok(JointType::Fixed),
        JointTypeInfo::Spherical => Ok(JointType::Spherical),
        JointTypeInfo::Floating => Ok(JointType::Floating),
        JointTypeInfo::Planar => Err(PhysicsError::InvalidArgument(format!(
            "joint '{joint_name}' uses unsupported URDF joint type 'planar'"
        ))),
    }
}

fn convert_geometry(geom: &GeometryInfo) -> Option<ColliderShape> {
    match geom {
        GeometryInfo::Box { size } => Some(ColliderShape::Box { size: *size }),
        GeometryInfo::Sphere { radius } => Some(ColliderShape::Sphere { radius: *radius }),
        GeometryInfo::Cylinder { radius, length } => Some(ColliderShape::Cylinder {
            radius: *radius,
            length: *length,
        }),
        GeometryInfo::Capsule { radius, length } => Some(ColliderShape::Capsule {
            radius: *radius,
            length: *length,
        }),
        GeometryInfo::Mesh { .. } => None,
    }
}

fn build_mass_properties(inertial: Option<&InertialInfo>, default_mass: f64) -> MassProperties {
    let Some(info) = inertial else {
        return MassProperties::from_mass(default_mass);
    };

    let mass = if info.mass.is_finite() && info.mass > 0.0 {
        info.mass
    } else {
        default_mass
    };

    let center_of_mass = info.origin.xyz;
    let has_inertia = info.inertia.ixx > 0.0 || info.inertia.iyy > 0.0 || info.inertia.izz > 0.0;
    let inertia = if has_inertia {
        let rot = quat_from_rpy(info.origin.rpy);
        Some(rotate_inertia_tensor(&info.inertia, rot))
    } else {
        None
    };

    MassProperties {
        mass,
        center_of_mass,
        inertia,
    }
}

/// Rotates a symmetric inertia tensor `I_inertial` from the URDF inertial frame into
/// the link frame via `I_link = R * I_inertial * R^T`.
fn rotate_inertia_tensor(inertia: &InertiaInfo, q: Quat) -> InertiaTensor {
    let c0 = quat_rotate_vec3(q, [1.0, 0.0, 0.0]);
    let c1 = quat_rotate_vec3(q, [0.0, 1.0, 0.0]);
    let c2 = quat_rotate_vec3(q, [0.0, 0.0, 1.0]);
    // Rotation matrix R has columns c0, c1, c2 -> R[row][col].
    let r = [
        [c0[0], c1[0], c2[0]],
        [c0[1], c1[1], c2[1]],
        [c0[2], c1[2], c2[2]],
    ];
    let i_mat = [
        [inertia.ixx, inertia.ixy, inertia.ixz],
        [inertia.ixy, inertia.iyy, inertia.iyz],
        [inertia.ixz, inertia.iyz, inertia.izz],
    ];

    // tmp = R * I
    let mut tmp = [[0.0_f64; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            tmp[row][col] =
                r[row][0] * i_mat[0][col] + r[row][1] * i_mat[1][col] + r[row][2] * i_mat[2][col];
        }
    }

    // res = tmp * R^T
    let mut res = [[0.0_f64; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            res[row][col] =
                tmp[row][0] * r[col][0] + tmp[row][1] * r[col][1] + tmp[row][2] * r[col][2];
        }
    }

    InertiaTensor {
        ixx: res[0][0].max(0.0),
        ixy: 0.5 * (res[0][1] + res[1][0]),
        ixz: 0.5 * (res[0][2] + res[2][0]),
        iyy: res[1][1].max(0.0),
        iyz: 0.5 * (res[1][2] + res[2][1]),
        izz: res[2][2].max(0.0),
    }
}
