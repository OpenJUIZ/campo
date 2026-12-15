#![cfg(feature = "urdf")]

use std::collections::BTreeMap;

use sim_physics::{
    load_urdf_into_engine, validate_dt, validate_gravity, BodyHandle, BodyPose, ColliderDesc,
    ColliderHandle, ColliderShape, JointDesc, JointHandle, JointState, JointTarget, JointType,
    PhysicsEngine, PhysicsError, PhysicsResult, Pose, RigidBodyDesc, RigidBodyType,
    UrdfLoadOptions, Vec3, DEFAULT_GRAVITY,
};
use sim_urdf::{
    parse_urdf, GeometryInfo, JointInfo, JointTypeInfo, LinkInfo, ModelStructure, OriginInfo,
};

/// Minimal mock PhysicsEngine to verify that `load_urdf_into_engine` is completely
/// engine-agnostic and works without `rapier3d`.
struct RecordingEngine {
    gravity: Vec3,
    sim_time: f64,
    next_id: u64,
    bodies: BTreeMap<BodyHandle, RigidBodyDesc>,
    colliders: BTreeMap<ColliderHandle, ColliderDesc>,
    joints: BTreeMap<JointHandle, JointDesc>,
}

impl RecordingEngine {
    fn new() -> Self {
        Self {
            gravity: DEFAULT_GRAVITY,
            sim_time: 0.0,
            next_id: 1,
            bodies: BTreeMap::new(),
            colliders: BTreeMap::new(),
            joints: BTreeMap::new(),
        }
    }

    fn alloc(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }
}

impl PhysicsEngine for RecordingEngine {
    fn reset(&mut self) {
        self.sim_time = 0.0;
        self.next_id = 1;
        self.bodies.clear();
        self.colliders.clear();
        self.joints.clear();
    }

    fn step(&mut self, dt: f64) -> PhysicsResult<()> {
        validate_dt(dt)?;
        self.sim_time += dt;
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
        let handle = BodyHandle::new(self.alloc());
        self.bodies.insert(handle, desc);
        Ok(handle)
    }

    fn add_collider(&mut self, desc: ColliderDesc) -> PhysicsResult<ColliderHandle> {
        desc.validate()?;
        if !self.bodies.contains_key(&desc.body) {
            return Err(PhysicsError::BodyNotFound(desc.body));
        }
        let handle = ColliderHandle::new(self.alloc());
        self.colliders.insert(handle, desc);
        Ok(handle)
    }

    fn add_joint(&mut self, desc: JointDesc) -> PhysicsResult<JointHandle> {
        desc.validate()?;
        if !self.bodies.contains_key(&desc.parent) {
            return Err(PhysicsError::BodyNotFound(desc.parent));
        }
        if !self.bodies.contains_key(&desc.child) {
            return Err(PhysicsError::BodyNotFound(desc.child));
        }
        let handle = JointHandle::new(self.alloc());
        self.joints.insert(handle, desc);
        Ok(handle)
    }

    fn set_joint_target(&mut self, handle: JointHandle, target: JointTarget) -> PhysicsResult<()> {
        target.validate()?;
        if !self.joints.contains_key(&handle) {
            return Err(PhysicsError::JointNotFound(handle));
        }
        Ok(())
    }

    fn get_body_pose(&self, handle: BodyHandle) -> PhysicsResult<BodyPose> {
        let desc = self
            .bodies
            .get(&handle)
            .ok_or(PhysicsError::BodyNotFound(handle))?;
        Ok(BodyPose {
            handle,
            name: desc.name.clone(),
            pose: desc.initial_pose,
            linear_velocity: [0.0; 3],
            angular_velocity: [0.0; 3],
        })
    }

    fn get_body_poses(&self) -> Vec<BodyPose> {
        self.bodies
            .iter()
            .map(|(&handle, desc)| BodyPose {
                handle,
                name: desc.name.clone(),
                pose: desc.initial_pose,
                linear_velocity: [0.0; 3],
                angular_velocity: [0.0; 3],
            })
            .collect()
    }

    fn get_joint_state(&self, handle: JointHandle) -> PhysicsResult<JointState> {
        let desc = self
            .joints
            .get(&handle)
            .ok_or(PhysicsError::JointNotFound(handle))?;
        Ok(JointState {
            handle,
            name: desc.name.clone(),
            position: 0.0,
            velocity: 0.0,
            effort: 0.0,
        })
    }

    fn get_joint_states(&self) -> Vec<JointState> {
        self.joints
            .iter()
            .map(|(&handle, desc)| JointState {
                handle,
                name: desc.name.clone(),
                position: 0.0,
                velocity: 0.0,
                effort: 0.0,
            })
            .collect()
    }
}

const SAMPLE_ARM_URDF: &str = r#"<?xml version="1.0"?>
<robot name="test_arm">
  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <mass value="5.0"/>
      <inertia ixx="0.1" ixy="0" ixz="0" iyy="0.1" iyz="0" izz="0.1"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry>
        <box size="0.4 0.4 0.1"/>
      </geometry>
    </collision>
  </link>

  <link name="link_1">
    <inertial>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.005"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.05" length="0.5"/>
      </geometry>
    </collision>
  </link>

  <link name="link_2">
    <inertial>
      <origin xyz="0.2 0 0" rpy="0 0 0"/>
      <mass value="0.8"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <origin xyz="0.2 0 0" rpy="0 0 0"/>
      <geometry>
        <sphere radius="0.06"/>
      </geometry>
    </collision>
  </link>

  <link name="tool_link">
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://test_arm/meshes/tool.stl"/>
      </geometry>
    </collision>
  </link>

  <joint name="joint_1" type="revolute">
    <parent link="base_link"/>
    <child link="link_1"/>
    <origin xyz="0 0 0.1" rpy="0 0 1.5707963267948966"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="20.0" velocity="2.0"/>
  </joint>

  <joint name="joint_2" type="prismatic">
    <parent link="link_1"/>
    <child link="link_2"/>
    <origin xyz="0.3 0 0.5" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.1" upper="0.3" effort="30.0" velocity="1.0"/>
  </joint>

  <joint name="tool_fixed" type="fixed">
    <parent link="link_2"/>
    <child link="tool_link"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
  </joint>
</robot>
"#;

#[test]
fn urdf_loader_builds_kinematic_tree_poses_and_handles_engine_agnostically() {
    let model = parse_urdf(SAMPLE_ARM_URDF, "test-arm").unwrap();
    let mut engine = RecordingEngine::new();

    let options = UrdfLoadOptions::default()
        .with_base_pose(Pose::from_position([1.0, 2.0, 0.5]))
        .with_fix_base(true)
        .with_ground_plane(true)
        .with_ground_height(0.0)
        .with_default_link_mass(0.25);

    let loaded = load_urdf_into_engine(&mut engine, &model, &options).unwrap();

    assert_eq!(loaded.model_name, "test_arm");
    assert_eq!(loaded.root_links, vec!["base_link".to_string()]);
    assert_eq!(loaded.link_bodies.len(), 4);
    assert_eq!(loaded.joint_handles.len(), 3);
    assert!(loaded.ground_body.is_some());
    assert!(loaded.ground_collider.is_some());

    // Mesh collision skipped with warning
    assert!(
        loaded.warnings.iter().any(|w| w.contains("tool_link")),
        "expected warning for unsupported mesh collider on tool_link, got {:?}",
        loaded.warnings
    );

    // Base link is Fixed at base_pose
    let base_handle = loaded.body_handle("base_link").unwrap();
    let base_desc = &engine.bodies[&base_handle];
    assert_eq!(base_desc.body_type, RigidBodyType::Fixed);
    assert_eq!(base_desc.initial_pose.position, [1.0, 2.0, 0.5]);

    // link_1 is Dynamic at base_pose + [0, 0, 0.1] with yaw = +PI/2
    let link1_handle = loaded.body_handle("link_1").unwrap();
    let link1_desc = &engine.bodies[&link1_handle];
    assert_eq!(link1_desc.body_type, RigidBodyType::Dynamic);
    assert!((link1_desc.initial_pose.position[0] - 1.0).abs() < 1e-9);
    assert!((link1_desc.initial_pose.position[1] - 2.0).abs() < 1e-9);
    assert!((link1_desc.initial_pose.position[2] - 0.6).abs() < 1e-9);

    // link_2 is transformed through link_1's +PI/2 yaw: local [0.3, 0, 0.5] -> world [0, 0.3, 0.5]
    let link2_handle = loaded.body_handle("link_2").unwrap();
    let link2_pose = engine.bodies[&link2_handle].initial_pose;
    assert!(
        (link2_pose.position[0] - 1.0).abs() < 1e-6,
        "expected link_2 x=1.0, got {}",
        link2_pose.position[0]
    );
    assert!(
        (link2_pose.position[1] - 2.3).abs() < 1e-6,
        "expected link_2 y=2.3, got {}",
        link2_pose.position[1]
    );
    assert!(
        (link2_pose.position[2] - 1.1).abs() < 1e-6,
        "expected link_2 z=1.1, got {}",
        link2_pose.position[2]
    );

    // tool_link omitted <inertial> so it receives default_link_mass = 0.25
    let tool_handle = loaded.body_handle("tool_link").unwrap();
    let tool_desc = &engine.bodies[&tool_handle];
    assert_eq!(tool_desc.mass_properties.unwrap().mass, 0.25);

    // Check joint definitions
    let j1_handle = loaded.joint_handle("joint_1").unwrap();
    let j1_desc = &engine.joints[&j1_handle];
    assert_eq!(j1_desc.joint_type, JointType::Revolute);
    assert_eq!(j1_desc.parent, base_handle);
    assert_eq!(j1_desc.child, link1_handle);
    assert_eq!(j1_desc.axis, [0.0, 0.0, 1.0]);
    let j1_lim = j1_desc.limit.unwrap();
    assert_eq!(j1_lim.lower, -1.5);
    assert_eq!(j1_lim.upper, 1.5);
    assert_eq!(j1_lim.max_effort, Some(20.0));
    assert_eq!(j1_lim.max_velocity, Some(2.0));

    let j2_handle = loaded.joint_handle("joint_2").unwrap();
    assert_eq!(engine.joints[&j2_handle].joint_type, JointType::Prismatic);

    let jf_handle = loaded.joint_handle("tool_fixed").unwrap();
    assert_eq!(engine.joints[&jf_handle].joint_type, JointType::Fixed);

    // Ground collider is HalfSpace with +Z normal
    let ground_col = loaded.ground_collider.unwrap();
    assert_eq!(
        engine.colliders[&ground_col].shape,
        ColliderShape::HalfSpace {
            normal: [0.0, 0.0, 1.0]
        }
    );
}

#[test]
fn urdf_loader_rejects_invalid_structures() {
    let mut engine = RecordingEngine::new();
    let opts = UrdfLoadOptions::default();

    // Empty links
    let empty = ModelStructure {
        name: "empty".to_string(),
        links: vec![],
        joints: vec![],
        materials: vec![],
    };
    assert!(matches!(
        load_urdf_into_engine(&mut engine, &empty, &opts),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Cycle: A -> B -> A
    let cyclic = ModelStructure {
        name: "cyclic".to_string(),
        links: vec![
            LinkInfo {
                name: "a".to_string(),
                visuals: vec![],
                collisions: vec![],
                inertial: None,
            },
            LinkInfo {
                name: "b".to_string(),
                visuals: vec![],
                collisions: vec![],
                inertial: None,
            },
        ],
        joints: vec![
            JointInfo {
                name: "j1".to_string(),
                joint_type: JointTypeInfo::Revolute,
                parent: "a".to_string(),
                child: "b".to_string(),
                origin: OriginInfo::default(),
                axis: [0.0, 0.0, 1.0],
                limit: None,
            },
            JointInfo {
                name: "j2".to_string(),
                joint_type: JointTypeInfo::Revolute,
                parent: "b".to_string(),
                child: "a".to_string(),
                origin: OriginInfo::default(),
                axis: [0.0, 0.0, 1.0],
                limit: None,
            },
        ],
        materials: vec![],
    };
    assert!(matches!(
        load_urdf_into_engine(&mut engine, &cyclic, &opts),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Missing child link reference
    let dangling = ModelStructure {
        name: "dangling".to_string(),
        links: vec![LinkInfo {
            name: "a".to_string(),
            visuals: vec![],
            collisions: vec![],
            inertial: None,
        }],
        joints: vec![JointInfo {
            name: "j1".to_string(),
            joint_type: JointTypeInfo::Fixed,
            parent: "a".to_string(),
            child: "missing".to_string(),
            origin: OriginInfo::default(),
            axis: [1.0, 0.0, 0.0],
            limit: None,
        }],
        materials: vec![],
    };
    assert!(matches!(
        load_urdf_into_engine(&mut engine, &dangling, &opts),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Unsupported planar joint
    let planar = ModelStructure {
        name: "planar".to_string(),
        links: vec![
            LinkInfo {
                name: "a".to_string(),
                visuals: vec![],
                collisions: vec![],
                inertial: None,
            },
            LinkInfo {
                name: "b".to_string(),
                visuals: vec![],
                collisions: vec![],
                inertial: None,
            },
        ],
        joints: vec![JointInfo {
            name: "j_planar".to_string(),
            joint_type: JointTypeInfo::Planar,
            parent: "a".to_string(),
            child: "b".to_string(),
            origin: OriginInfo::default(),
            axis: [0.0, 0.0, 1.0],
            limit: None,
        }],
        materials: vec![],
    };
    assert!(matches!(
        load_urdf_into_engine(&mut engine, &planar, &opts),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Non-positive default mass rejected
    let single = ModelStructure {
        name: "single".to_string(),
        links: vec![LinkInfo {
            name: "base".to_string(),
            visuals: vec![],
            collisions: vec![sim_urdf::CollisionInfo {
                name: None,
                origin: OriginInfo::default(),
                geometry: GeometryInfo::Sphere { radius: 0.1 },
            }],
            inertial: None,
        }],
        joints: vec![],
        materials: vec![],
    };
    assert!(matches!(
        load_urdf_into_engine(
            &mut engine,
            &single,
            &UrdfLoadOptions::default().with_default_link_mass(0.0),
        ),
        Err(PhysicsError::InvalidArgument(_))
    ));
}

#[cfg(feature = "physics-rapier")]
#[test]
fn urdf_arm_loads_into_rapier_and_tracks_joint_targets() {
    use sim_physics::RapierPhysicsEngine;

    let model = parse_urdf(SAMPLE_ARM_URDF, "arm-sim").unwrap();
    let mut engine = RapierPhysicsEngine::new();
    let options = UrdfLoadOptions::default()
        .with_fix_base(true)
        .with_ground_plane(true);

    let loaded = load_urdf_into_engine(&mut engine, &model, &options).unwrap();

    let j1 = loaded.joint_handle("joint_1").unwrap();
    let j2 = loaded.joint_handle("joint_2").unwrap();

    engine
        .set_joint_target(
            j1,
            JointTarget::Position {
                target: 0.75,
                stiffness: 80.0,
                damping: 12.0,
                max_force: Some(20.0),
            },
        )
        .unwrap();
    engine
        .set_joint_target(
            j2,
            JointTarget::Position {
                target: 0.2,
                stiffness: 120.0,
                damping: 20.0,
                max_force: Some(30.0),
            },
        )
        .unwrap();

    let dt = 1.0 / 240.0;
    for _ in 0..480 {
        engine.step(dt).unwrap();
    }

    let j1_state = engine.get_joint_state(j1).unwrap();
    let j2_state = engine.get_joint_state(j2).unwrap();

    assert!(
        (j1_state.position - 0.75).abs() < 0.08,
        "URDF revolute joint_1 should converge to 0.75 rad, got {}",
        j1_state.position
    );
    assert!(
        (j2_state.position - 0.2).abs() < 0.04,
        "URDF prismatic joint_2 should converge to 0.2 m, got {}",
        j2_state.position
    );
}

#[cfg(feature = "physics-rapier")]
#[test]
fn urdf_floating_base_robot_drops_onto_ground_plane() {
    use std::f64::consts::FRAC_PI_2;

    use sim_physics::RapierPhysicsEngine;

    let urdf_xml = r#"<?xml version="1.0"?>
<robot name="box_bot">
  <link name="chassis">
    <inertial>
      <origin xyz="0 0 0" rpy="0 0 0.78539816339"/>
      <mass value="2.0"/>
      <inertia ixx="0.05" ixy="0" ixz="0" iyy="0.08" iyz="0" izz="0.1"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="0.4 0.4 0.2"/>
      </geometry>
    </collision>
  </link>
  <link name="mast">
    <inertial>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <mass value="0.5"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.005"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.04" length="0.3"/>
      </geometry>
    </collision>
  </link>
  <joint name="mast_joint" type="fixed">
    <parent link="chassis"/>
    <child link="mast"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>
</robot>
"#;

    let model = parse_urdf(urdf_xml, "box-bot").unwrap();
    let mut engine = RapierPhysicsEngine::new();
    let options = UrdfLoadOptions::default()
        .with_base_pose(Pose::from_xyz_rpy([0.0, 0.0, 0.8], [0.0, 0.0, FRAC_PI_2]))
        .with_fix_base(false)
        .with_ground_plane(true)
        .with_ground_height(0.0);

    let loaded = load_urdf_into_engine(&mut engine, &model, &options).unwrap();
    let chassis = loaded.body_handle("chassis").unwrap();

    let dt = 1.0 / 240.0;
    for _ in 0..480 {
        engine.step(dt).unwrap();
    }

    // Chassis box height is 0.2 -> rests at z ~ 0.1 on z = 0 ground plane
    let chassis_pose = engine.get_body_pose(chassis).unwrap();
    assert!(
        (chassis_pose.pose.position[2] - 0.1).abs() < 0.03,
        "floating-base chassis should land and rest at z~0.1, got {}",
        chassis_pose.pose.position[2]
    );
    assert!(chassis_pose.linear_velocity[2].abs() < 0.05);
}

#[cfg(feature = "physics-rapier")]
#[test]
fn urdf_limit_effort_clamps_torque_and_pd_motor_commands() {
    use sim_physics::RapierPhysicsEngine;

    let urdf_xml = r#"<?xml version="1.0"?>
<robot name="limited_arm">
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
  </link>
  <link name="arm_link">
    <inertial>
      <origin xyz="0.5 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
  </link>
  <joint name="limited_shoulder" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 2.0" rpy="0 0 0"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-1.57" upper="1.57" effort="1.5" velocity="5.0"/>
  </joint>
</robot>
"#;

    let model = parse_urdf(urdf_xml, "limited-arm").unwrap();
    let mut engine = RapierPhysicsEngine::new();
    let loaded = load_urdf_into_engine(
        &mut engine,
        &model,
        &UrdfLoadOptions::default().with_fix_base(true),
    )
    .unwrap();
    let joint = loaded.joint_handle("limited_shoulder").unwrap();

    // Direct torque exceeding URDF effort=1.5 is clamped
    engine
        .set_joint_target(joint, JointTarget::Torque { effort: 12.0 })
        .unwrap();
    engine.step(1.0 / 240.0).unwrap();
    let torque_state = engine.get_joint_state(joint).unwrap();
    assert!((torque_state.effort - 1.5).abs() < 1e-9);

    // PD position without explicit max_force is also clamped to URDF effort=1.5
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.0,
                stiffness: 400.0,
                damping: 30.0,
                max_force: None,
            },
        )
        .unwrap();
    for _ in 0..120 {
        engine.step(1.0 / 240.0).unwrap();
    }
    let pd_state = engine.get_joint_state(joint).unwrap();
    assert!(
        pd_state.effort.abs() <= 1.65,
        "PD motor effort should be clamped by URDF limit effort=1.5, got {:.3}",
        pd_state.effort
    );
}
