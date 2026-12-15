#![cfg(feature = "physics-rapier")]

use std::f64::consts::{FRAC_PI_2, PI};

use sim_physics::{
    BodyHandle, ColliderDesc, ColliderMaterial, ColliderShape, InertiaTensor, JointDesc,
    JointDynamics, JointHandle, JointLimit, JointTarget, JointType, MassProperties, PhysicsEngine,
    PhysicsError, Pose, RapierPhysicsEngine, RigidBodyDesc, DEFAULT_GRAVITY,
};

const DT: f64 = 1.0 / 240.0;

fn step_n(engine: &mut dyn PhysicsEngine, steps: usize, dt: f64) {
    for _ in 0..steps {
        engine.step(dt).expect("step should succeed");
    }
}

#[test]
fn rapier_engine_contract_send_errors_and_reset() {
    let mut engine: Box<dyn PhysicsEngine> = Box::new(RapierPhysicsEngine::new());
    assert_eq!(engine.gravity(), DEFAULT_GRAVITY);
    assert_eq!(engine.sim_time(), 0.0);

    // Invalid dt & gravity
    assert!(matches!(
        engine.step(0.0),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        engine.step(-0.01),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        engine.step(f64::NAN),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        engine.set_gravity([0.0, f64::INFINITY, 0.0]),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Missing handles
    let missing_body = BodyHandle::new(999);
    let missing_joint = JointHandle::new(999);
    assert_eq!(
        engine.get_body_pose(missing_body),
        Err(PhysicsError::BodyNotFound(missing_body))
    );
    assert_eq!(
        engine.add_collider(ColliderDesc::new(
            missing_body,
            ColliderShape::Sphere { radius: 0.1 },
        )),
        Err(PhysicsError::BodyNotFound(missing_body))
    );
    assert_eq!(
        engine.get_joint_state(missing_joint),
        Err(PhysicsError::JointNotFound(missing_joint))
    );
    assert_eq!(
        engine.set_joint_target(missing_joint, JointTarget::Free),
        Err(PhysicsError::JointNotFound(missing_joint))
    );

    // Custom gravity is preserved across reset, entities & sim_time cleared
    engine.set_gravity([0.0, 0.0, -3.72]).unwrap();
    let b1 = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let b2 = engine
        .add_body(
            RigidBodyDesc::dynamic("arm")
                .with_pose(Pose::from_position([0.0, 0.0, 1.0]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    let j1 = engine
        .add_joint(
            JointDesc::new("hinge", JointType::Revolute, b1, b2)
                .with_anchors(Pose::from_position([0.0, 0.0, 1.0]), Pose::identity())
                .with_axis([0.0, 1.0, 0.0]),
        )
        .unwrap();

    // Move across thread to prove Send
    let mut engine = std::thread::spawn(move || {
        step_n(engine.as_mut(), 10, 0.01);
        assert!((engine.sim_time() - 0.1).abs() < 1e-12);
        assert_eq!(engine.get_body_poses().len(), 2);
        assert_eq!(engine.get_joint_states().len(), 1);
        engine
    })
    .join()
    .unwrap();

    engine.reset();
    assert_eq!(engine.sim_time(), 0.0);
    assert_eq!(engine.gravity(), [0.0, 0.0, -3.72]);
    assert!(engine.get_body_poses().is_empty());
    assert!(engine.get_joint_states().is_empty());
    assert_eq!(
        engine.get_body_pose(b1),
        Err(PhysicsError::BodyNotFound(b1))
    );
    assert_eq!(
        engine.get_joint_state(j1),
        Err(PhysicsError::JointNotFound(j1))
    );
}

#[test]
fn free_fall_matches_kinematics_and_fixed_body_stays_still() {
    let mut engine = RapierPhysicsEngine::new();
    let initial_z = 10.0;

    let fixed = engine
        .add_body(RigidBodyDesc::fixed("anchor").with_pose(Pose::from_position([1.0, 2.0, 3.0])))
        .unwrap();
    let ball = engine
        .add_body(
            RigidBodyDesc::dynamic("falling_ball")
                .with_pose(Pose::from_position([0.0, 0.0, initial_z]))
                .with_mass_properties(MassProperties::from_mass(2.0))
                .with_can_sleep(false),
        )
        .unwrap();

    let steps = 240; // 1.0 second
    step_n(&mut engine, steps, DT);

    let t = engine.sim_time();
    assert!((t - 1.0).abs() < 1e-9);

    let expected_z = initial_z + 0.5 * DEFAULT_GRAVITY[2] * t * t;
    let expected_vz = DEFAULT_GRAVITY[2] * t;

    let ball_pose = engine.get_body_pose(ball).unwrap();
    assert!(
        (ball_pose.pose.position[2] - expected_z).abs() < 0.05,
        "expected z near {expected_z}, got {}",
        ball_pose.pose.position[2]
    );
    assert!(
        (ball_pose.linear_velocity[2] - expected_vz).abs() < 0.05,
        "expected vz near {expected_vz}, got {}",
        ball_pose.linear_velocity[2]
    );

    let fixed_pose = engine.get_body_pose(fixed).unwrap();
    assert_eq!(fixed_pose.pose.position, [1.0, 2.0, 3.0]);
    assert_eq!(fixed_pose.linear_velocity, [0.0, 0.0, 0.0]);
}

#[test]
fn ground_collision_supports_box_sphere_cylinder_and_capsule_with_z_up_convention() {
    let mut engine = RapierPhysicsEngine::new();

    // Static ground plane at z = 0 with outward normal +Z
    let ground = engine.add_body(RigidBodyDesc::fixed("ground")).unwrap();
    engine
        .add_collider(ColliderDesc::new(
            ground,
            ColliderShape::HalfSpace {
                normal: [0.0, 0.0, 1.0],
            },
        ))
        .unwrap();

    // 1. Box: full size [0.4, 0.4, 0.6] -> rests at z = 0.3
    let box_body = engine
        .add_body(
            RigidBodyDesc::dynamic("box")
                .with_pose(Pose::from_position([-3.0, 0.0, 1.0]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(ColliderDesc::new(
            box_body,
            ColliderShape::Box {
                size: [0.4, 0.4, 0.6],
            },
        ))
        .unwrap();

    // 2. Sphere: radius 0.25 -> rests at z = 0.25
    let sphere_body = engine
        .add_body(
            RigidBodyDesc::dynamic("sphere")
                .with_pose(Pose::from_position([-1.0, 0.0, 1.0]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(ColliderDesc::new(
            sphere_body,
            ColliderShape::Sphere { radius: 0.25 },
        ))
        .unwrap();

    // 3. Cylinder aligned along local Z axis: radius 0.3, length 1.2 -> rests at z = 0.6
    //    (If Rapier's Y-axis cylinder were NOT rotated to Z-axis, it would rest at z = 0.3!)
    let cyl_body = engine
        .add_body(
            RigidBodyDesc::dynamic("cylinder")
                .with_pose(Pose::from_position([1.0, 0.0, 1.2]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(ColliderDesc::new(
            cyl_body,
            ColliderShape::Cylinder {
                radius: 0.3,
                length: 1.2,
            },
        ))
        .unwrap();

    // 4. Capsule aligned along local Z axis: radius 0.2, cylindrical length 0.8 -> total height 1.2, rests at z = 0.6
    //    Start slightly above ground so it stays upright on landing check.
    let cap_body = engine
        .add_body(
            RigidBodyDesc::dynamic("capsule")
                .with_pose(Pose::from_position([3.0, 0.0, 0.7]))
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_damping(0.5, 5.0),
        )
        .unwrap();
    engine
        .add_collider(ColliderDesc::new(
            cap_body,
            ColliderShape::Capsule {
                radius: 0.2,
                length: 0.8,
            },
        ))
        .unwrap();

    step_n(&mut engine, 480, DT); // 2.0 seconds

    let box_z = engine.get_body_pose(box_body).unwrap().pose.position[2];
    let sphere_z = engine.get_body_pose(sphere_body).unwrap().pose.position[2];
    let cyl_z = engine.get_body_pose(cyl_body).unwrap().pose.position[2];
    let cap_z = engine.get_body_pose(cap_body).unwrap().pose.position[2];

    assert!((box_z - 0.3).abs() < 0.03, "box z={box_z}, expected ~0.3");
    assert!(
        (sphere_z - 0.25).abs() < 0.03,
        "sphere z={sphere_z}, expected ~0.25"
    );
    assert!(
        (cyl_z - 0.6).abs() < 0.04,
        "Z-aligned cylinder z={cyl_z}, expected ~0.6 (not Y-aligned 0.3)"
    );
    assert!(
        (cap_z - 0.6).abs() < 0.04,
        "Z-aligned capsule z={cap_z}, expected ~0.6"
    );

    // Ensure settled near rest
    assert!(engine.get_body_pose(box_body).unwrap().linear_velocity[2].abs() < 0.05);
    assert!(engine.get_body_pose(cyl_body).unwrap().linear_velocity[2].abs() < 0.05);
}

#[test]
fn trimesh_floor_supports_sphere_and_sensor_does_not_block() {
    let mut engine = RapierPhysicsEngine::new();

    // TriMesh floor at z = 0
    let floor = engine.add_body(RigidBodyDesc::fixed("mesh_floor")).unwrap();
    engine
        .add_collider(ColliderDesc::new(
            floor,
            ColliderShape::TriMesh {
                vertices: vec![
                    [-2.0, -2.0, 0.0],
                    [2.0, -2.0, 0.0],
                    [2.0, 2.0, 0.0],
                    [-2.0, 2.0, 0.0],
                ],
                indices: vec![[0, 1, 2], [0, 2, 3]],
            },
        ))
        .unwrap();

    // Sensor platform at z = 0.8 (should NOT stop the ball)
    let sensor_body = engine
        .add_body(RigidBodyDesc::fixed("sensor_zone"))
        .unwrap();
    engine
        .add_collider(
            ColliderDesc::new(
                sensor_body,
                ColliderShape::Box {
                    size: [2.0, 2.0, 0.1],
                },
            )
            .with_local_pose(Pose::from_position([0.0, 0.0, 0.8]))
            .with_sensor(true),
        )
        .unwrap();

    let ball = engine
        .add_body(
            RigidBodyDesc::dynamic("ball")
                .with_pose(Pose::from_position([0.0, 0.0, 1.5]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(ColliderDesc::new(
            ball,
            ColliderShape::Sphere { radius: 0.2 },
        ))
        .unwrap();

    step_n(&mut engine, 480, DT);

    let ball_z = engine.get_body_pose(ball).unwrap().pose.position[2];
    assert!(
        (ball_z - 0.2).abs() < 0.03,
        "ball should pass through sensor and rest on trimesh at z~0.2, got {ball_z}"
    );
}

#[test]
fn revolute_joint_respects_limits_and_tracks_position_control() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();

    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let link = engine
        .add_body(
            RigidBodyDesc::dynamic("link")
                .with_pose(Pose::from_position([0.5, 0.0, 0.0]))
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.05, 0.05, 0.05)),
                })
                .with_can_sleep(false),
        )
        .unwrap();

    let joint = engine
        .add_joint(
            JointDesc::new("rev_z", JointType::Revolute, base, link)
                .with_anchors(Pose::identity(), Pose::from_position([-0.5, 0.0, 0.0]))
                .with_axis([0.0, 0.0, 1.0])
                .with_limit(JointLimit {
                    lower: -0.5,
                    upper: 0.8,
                    max_effort: Some(50.0),
                    max_velocity: None,
                }),
        )
        .unwrap();

    // 1. Command position inside limits: target = 0.6 rad
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.6,
                stiffness: 40.0,
                damping: 8.0,
                max_force: Some(25.0),
            },
        )
        .unwrap();

    step_n(&mut engine, 360, DT); // 1.5s
    let state = engine.get_joint_state(joint).unwrap();
    assert!(
        (state.position - 0.6).abs() < 0.05,
        "expected revolute angle near 0.6, got {}",
        state.position
    );
    assert!(state.velocity.abs() < 0.1);

    // 2. Command beyond upper limit (1.5 rad > 0.8 rad) -> must clamp at <= upper limit
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 1.5,
                stiffness: 60.0,
                damping: 10.0,
                max_force: Some(30.0),
            },
        )
        .unwrap();

    step_n(&mut engine, 360, DT);
    let clamped_state = engine.get_joint_state(joint).unwrap();
    assert!(
        clamped_state.position <= 0.85,
        "revolute angle should respect upper limit 0.8, got {}",
        clamped_state.position
    );
    assert!(
        clamped_state.position >= 0.7,
        "revolute angle should reach near upper limit 0.8, got {}",
        clamped_state.position
    );
}

#[test]
fn revolute_joint_torque_and_velocity_control_work_on_arbitrary_axis() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();

    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let rotor = engine
        .add_body(
            RigidBodyDesc::dynamic("rotor")
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.1, 0.1, 0.1)),
                })
                .with_can_sleep(false),
        )
        .unwrap();

    // Tilted axis [0, 1, 1] normalized
    let joint = engine
        .add_joint(
            JointDesc::new("rev_tilted", JointType::Continuous, base, rotor)
                .with_axis([0.0, 1.0, 1.0])
                .with_dynamics(JointDynamics {
                    damping: 0.05,
                    friction: 0.0,
                }),
        )
        .unwrap();

    // Direct torque control
    engine
        .set_joint_target(joint, JointTarget::Torque { effort: 0.5 })
        .unwrap();
    step_n(&mut engine, 120, DT); // 0.5s
    let after_torque = engine.get_joint_state(joint).unwrap();
    assert!(
        after_torque.velocity > 1.0,
        "positive torque should produce positive angular velocity, got {}",
        after_torque.velocity
    );
    assert!(
        (after_torque.effort - 0.5).abs() < 1e-6,
        "reported effort should match applied torque 0.5, got {}",
        after_torque.effort
    );

    // Switch to velocity control: target = -3.0 rad/s
    engine
        .set_joint_target(
            joint,
            JointTarget::Velocity {
                target: -3.0,
                damping: 5.0,
                max_force: Some(20.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 240, DT); // 1.0s
    let after_vel = engine.get_joint_state(joint).unwrap();
    assert!(
        (after_vel.velocity - (-3.0)).abs() < 0.2,
        "expected angular velocity near -3.0, got {}",
        after_vel.velocity
    );

    // Switch to Free: effort becomes 0 and passive damping slows it down
    engine.set_joint_target(joint, JointTarget::Free).unwrap();
    step_n(&mut engine, 240, DT);
    let after_free = engine.get_joint_state(joint).unwrap();
    assert_eq!(after_free.effort, 0.0);
    assert!(
        after_free.velocity.abs() < after_vel.velocity.abs(),
        "passive damping should slow joint when Free"
    );
}

#[test]
fn continuous_joint_rotates_past_two_pi_without_wrapping_back() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();

    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let wheel = engine
        .add_body(
            RigidBodyDesc::dynamic("wheel")
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.05, 0.05, 0.05)),
                })
                .with_can_sleep(false),
        )
        .unwrap();

    let joint = engine
        .add_joint(
            JointDesc::new("wheel_joint", JointType::Continuous, base, wheel)
                .with_axis([0.0, 1.0, 0.0]),
        )
        .unwrap();

    engine
        .set_joint_target(
            joint,
            JointTarget::Velocity {
                target: 6.0, // ~1 rev/sec
                damping: 5.0,
                max_force: Some(20.0),
            },
        )
        .unwrap();

    step_n(&mut engine, 360, DT); // 1.5s -> ~9.0 rad > 2*PI
    let state = engine.get_joint_state(joint).unwrap();
    assert!(
        state.position > 2.0 * PI,
        "continuous joint should unwrap beyond 2*PI ({}), got {}",
        2.0 * PI,
        state.position
    );
}

#[test]
fn prismatic_joint_motion_limits_and_position_control() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();

    let rail = engine.add_body(RigidBodyDesc::fixed("rail")).unwrap();
    let slider = engine
        .add_body(
            RigidBodyDesc::dynamic("slider")
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();

    let joint = engine
        .add_joint(
            JointDesc::new("slider_z", JointType::Prismatic, rail, slider)
                .with_axis([0.0, 0.0, 1.0])
                .with_limit(JointLimit {
                    lower: -0.2,
                    upper: 0.5,
                    max_effort: Some(50.0),
                    max_velocity: None,
                }),
        )
        .unwrap();

    // 1. Target inside limits: 0.35 m
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.35,
                stiffness: 60.0,
                damping: 12.0,
                max_force: Some(40.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 360, DT);
    let state = engine.get_joint_state(joint).unwrap();
    let pose = engine.get_body_pose(slider).unwrap();
    assert!(
        (state.position - 0.35).abs() < 0.03,
        "expected prismatic position ~0.35, got {}",
        state.position
    );
    assert!(
        (pose.pose.position[2] - 0.35).abs() < 0.03,
        "slider world z should match joint position"
    );
    // Lateral motion must stay locked near 0
    assert!(pose.pose.position[0].abs() < 1e-3);
    assert!(pose.pose.position[1].abs() < 1e-3);

    // 2. Push past upper limit (1.0 > 0.5) using force
    engine
        .set_joint_target(joint, JointTarget::Torque { effort: 20.0 })
        .unwrap();
    step_n(&mut engine, 240, DT);
    let clamped = engine.get_joint_state(joint).unwrap();
    assert!(
        clamped.position <= 0.54,
        "prismatic joint should clamp at upper limit 0.5, got {}",
        clamped.position
    );
    assert!(
        clamped.position >= 0.45,
        "prismatic joint should reach upper limit 0.5, got {}",
        clamped.position
    );
}

#[test]
fn fixed_joint_welds_bodies_and_spherical_joint_keeps_anchor_coincident() {
    let mut engine = RapierPhysicsEngine::new();

    // Fixed joint pair falling together under gravity
    let parent = engine
        .add_body(
            RigidBodyDesc::dynamic("parent")
                .with_pose(Pose::from_position([0.0, 0.0, 5.0]))
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();
    let child = engine
        .add_body(
            RigidBodyDesc::dynamic("child")
                .with_pose(Pose::from_position([0.0, 0.0, 5.5]))
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();
    let fixed_joint = engine
        .add_joint(
            JointDesc::new("weld", JointType::Fixed, parent, child)
                .with_anchors(Pose::from_position([0.0, 0.0, 0.5]), Pose::identity()),
        )
        .unwrap();

    // Non-Free target on Fixed joint should return UnsupportedJointType
    assert_eq!(
        engine.set_joint_target(fixed_joint, JointTarget::Torque { effort: 1.0 }),
        Err(PhysicsError::UnsupportedJointType(JointType::Fixed))
    );

    // Spherical pendulum attached to fixed pivot
    let pivot = engine
        .add_body(RigidBodyDesc::fixed("pivot").with_pose(Pose::from_position([3.0, 0.0, 2.0])))
        .unwrap();
    let bob = engine
        .add_body(
            RigidBodyDesc::dynamic("bob")
                .with_pose(Pose::from_position([4.0, 0.0, 2.0]))
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();
    engine
        .add_joint(
            JointDesc::new("ball_socket", JointType::Spherical, pivot, bob)
                .with_anchors(Pose::identity(), Pose::from_position([-1.0, 0.0, 0.0])),
        )
        .unwrap();

    step_n(&mut engine, 120, DT); // 0.5s

    // Fixed pair maintains 0.5m offset
    let p_pose = engine.get_body_pose(parent).unwrap().pose;
    let c_pose = engine.get_body_pose(child).unwrap().pose;
    let dx = c_pose.position[0] - p_pose.position[0];
    let dy = c_pose.position[1] - p_pose.position[1];
    let dz = c_pose.position[2] - p_pose.position[2];
    let dist = (dx * dx + dy * dy + dz * dz).sqrt();
    assert!(
        (dist - 0.5).abs() < 0.01,
        "fixed joint should keep offset 0.5, got {dist}"
    );
    assert!(
        p_pose.position[2] < 4.5,
        "welded pair should fall under gravity"
    );

    // Spherical bob swings down while staying 1.0m from pivot
    let bob_pose = engine.get_body_pose(bob).unwrap().pose;
    let bdx = bob_pose.position[0] - 3.0;
    let bdy = bob_pose.position[1] - 0.0;
    let bdz = bob_pose.position[2] - 2.0;
    let bob_dist = (bdx * bdx + bdy * bdy + bdz * bdz).sqrt();
    assert!(
        (bob_dist - 1.0).abs() < 0.02,
        "spherical joint should keep anchor distance 1.0, got {bob_dist}"
    );
    assert!(
        bob_pose.position[2] < 1.8,
        "spherical pendulum bob should swing downward under gravity"
    );
}

#[test]
fn stepping_is_deterministic_across_instances_and_after_reset() {
    fn build_and_run(
        engine: &mut RapierPhysicsEngine,
    ) -> (Vec<sim_physics::BodyPose>, Vec<sim_physics::JointState>) {
        let ground = engine.add_body(RigidBodyDesc::fixed("ground")).unwrap();
        engine
            .add_collider(ColliderDesc::new(
                ground,
                ColliderShape::HalfSpace {
                    normal: [0.0, 0.0, 1.0],
                },
            ))
            .unwrap();

        let base = engine
            .add_body(RigidBodyDesc::fixed("base").with_pose(Pose::from_position([0.0, 0.0, 1.0])))
            .unwrap();
        let arm = engine
            .add_body(
                RigidBodyDesc::dynamic("arm")
                    .with_pose(Pose::from_xyz_rpy([0.5, 0.0, 1.0], [0.0, 0.0, FRAC_PI_2]))
                    .with_mass_properties(MassProperties {
                        mass: 1.5,
                        center_of_mass: [0.0, 0.0, 0.0],
                        inertia: Some(InertiaTensor::diagonal(0.05, 0.05, 0.05)),
                    })
                    .with_can_sleep(false),
            )
            .unwrap();
        engine
            .add_collider(
                ColliderDesc::new(
                    arm,
                    ColliderShape::Box {
                        size: [0.4, 0.1, 0.1],
                    },
                )
                .with_material(ColliderMaterial {
                    friction: 0.6,
                    restitution: 0.2,
                    density: None,
                }),
            )
            .unwrap();
        let joint = engine
            .add_joint(
                JointDesc::new("shoulder", JointType::Revolute, base, arm)
                    .with_anchors(
                        Pose::identity(),
                        Pose::from_xyz_rpy([0.0, 0.5, 0.0], [0.0, 0.0, -FRAC_PI_2]),
                    )
                    .with_axis([0.0, 1.0, 0.0]),
            )
            .unwrap();
        engine
            .set_joint_target(
                joint,
                JointTarget::Position {
                    target: 0.4,
                    stiffness: 30.0,
                    damping: 4.0,
                    max_force: Some(15.0),
                },
            )
            .unwrap();

        step_n(engine, 120, DT);
        (engine.get_body_poses(), engine.get_joint_states())
    }

    let mut engine_a = RapierPhysicsEngine::new();
    let (poses_a, joints_a) = build_and_run(&mut engine_a);

    let mut engine_b = RapierPhysicsEngine::new();
    let (poses_b, joints_b) = build_and_run(&mut engine_b);

    assert_eq!(
        poses_a, poses_b,
        "independent instances must produce identical states"
    );
    assert_eq!(
        joints_a, joints_b,
        "independent instances must produce identical joint states"
    );

    engine_a.reset();
    let (poses_reset, joints_reset) = build_and_run(&mut engine_a);
    assert_eq!(
        poses_a, poses_reset,
        "reset engine must reproduce identical states"
    );
    assert_eq!(
        joints_a, joints_reset,
        "reset engine must reproduce identical joint states"
    );
}

#[test]
fn motor_effort_matches_gravity_holding_torque_sign_and_magnitude() {
    let mut engine = RapierPhysicsEngine::new(); // gravity = [0, 0, -9.81]

    // Fixed pivot at [0, 0, 1]; arm mass 1 kg at +X = 0.5 m from pivot.
    // Joint axis is [0, -1, 0], so positive rotation lifts +X toward +Z (against gravity).
    // Holding horizontally requires positive torque tau = m * g * L = 1.0 * 9.81 * 0.5 = +4.905 Nm.
    let base = engine
        .add_body(RigidBodyDesc::fixed("base").with_pose(Pose::from_position([0.0, 0.0, 1.0])))
        .unwrap();
    let arm = engine
        .add_body(
            RigidBodyDesc::dynamic("arm")
                .with_pose(Pose::from_position([0.5, 0.0, 1.0]))
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.02, 0.02, 0.02)),
                })
                .with_can_sleep(false),
        )
        .unwrap();
    let joint = engine
        .add_joint(
            JointDesc::new("shoulder", JointType::Revolute, base, arm)
                .with_anchors(Pose::identity(), Pose::from_position([-0.5, 0.0, 0.0]))
                .with_axis([0.0, -1.0, 0.0]),
        )
        .unwrap();

    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.0,
                stiffness: 500.0,
                damping: 40.0,
                max_force: Some(50.0),
            },
        )
        .unwrap();

    step_n(&mut engine, 480, DT); // settle at horizontal equilibrium
    let state = engine.get_joint_state(joint).unwrap();
    let expected_torque = 1.0 * 9.81 * 0.5;
    assert!(
        (state.effort - expected_torque).abs() < 0.35,
        "expected holding torque near +{expected_torque:.3} Nm, got {:.3} Nm (pos={:.4})",
        state.effort,
        state.position
    );
}

#[test]
fn restitution_controls_bounce_height() {
    let mut engine = RapierPhysicsEngine::new();
    let ground = engine.add_body(RigidBodyDesc::fixed("ground")).unwrap();
    engine
        .add_collider(
            ColliderDesc::new(
                ground,
                ColliderShape::HalfSpace {
                    normal: [0.0, 0.0, 1.0],
                },
            )
            .with_material(ColliderMaterial {
                friction: 0.5,
                restitution: 1.0,
                density: None,
            }),
        )
        .unwrap();

    let dead_ball = engine
        .add_body(
            RigidBodyDesc::dynamic("dead")
                .with_pose(Pose::from_position([-1.0, 0.0, 1.0]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(
            ColliderDesc::new(dead_ball, ColliderShape::Sphere { radius: 0.1 }).with_material(
                ColliderMaterial {
                    friction: 0.5,
                    restitution: 0.0,
                    density: None,
                },
            ),
        )
        .unwrap();

    let bouncy_ball = engine
        .add_body(
            RigidBodyDesc::dynamic("bouncy")
                .with_pose(Pose::from_position([1.0, 0.0, 1.0]))
                .with_mass_properties(MassProperties::from_mass(1.0)),
        )
        .unwrap();
    engine
        .add_collider(
            ColliderDesc::new(bouncy_ball, ColliderShape::Sphere { radius: 0.1 }).with_material(
                ColliderMaterial {
                    friction: 0.5,
                    restitution: 0.9,
                    density: None,
                },
            ),
        )
        .unwrap();

    // Wait past first impact (~0.43s) and sample peak bounce height in [0.55s, 0.95s]
    step_n(&mut engine, 132, DT);
    let mut max_dead_z = 0.0_f64;
    let mut max_bouncy_z = 0.0_f64;
    for _ in 0..96 {
        engine.step(DT).unwrap();
        max_dead_z = max_dead_z.max(engine.get_body_pose(dead_ball).unwrap().pose.position[2]);
        max_bouncy_z =
            max_bouncy_z.max(engine.get_body_pose(bouncy_ball).unwrap().pose.position[2]);
    }

    assert!(
        max_bouncy_z > max_dead_z + 0.25,
        "bouncy sphere (max_z={max_bouncy_z:.3}) should bounce higher than dead sphere (max_z={max_dead_z:.3})"
    );
}

#[test]
fn joint_type_is_actuated_classification() {
    assert!(JointType::Revolute.is_actuated());
    assert!(JointType::Continuous.is_actuated());
    assert!(JointType::Prismatic.is_actuated());
    assert!(!JointType::Fixed.is_actuated());
    assert!(!JointType::Spherical.is_actuated());
    assert!(!JointType::Floating.is_actuated());
}

#[test]
fn prismatic_joint_effort_sign_velocity_and_max_force_clamp() {
    let mut engine = RapierPhysicsEngine::new(); // gravity = [0, 0, -9.81]

    let rail = engine
        .add_body(RigidBodyDesc::fixed("rail").with_pose(Pose::from_position([0.0, 0.0, 2.0])))
        .unwrap();
    let carriage = engine
        .add_body(
            RigidBodyDesc::dynamic("carriage")
                .with_pose(Pose::from_position([0.0, 0.0, 2.0]))
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();

    let joint = engine
        .add_joint(
            JointDesc::new("lift_z", JointType::Prismatic, rail, carriage)
                .with_axis([0.0, 0.0, 1.0])
                .with_limit(JointLimit {
                    lower: -1.0,
                    upper: 1.0,
                    max_effort: Some(30.0),
                    max_velocity: None,
                }),
        )
        .unwrap();

    // 1. Hold carriage at 0.25m against gravity: requires +m*g = +9.81 N along +Z
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.25,
                stiffness: 600.0,
                damping: 50.0,
                max_force: None,
            },
        )
        .unwrap();
    step_n(&mut engine, 480, DT);
    let held = engine.get_joint_state(joint).unwrap();
    assert!(
        (held.position - 0.25).abs() < 0.03,
        "expected prismatic position near 0.25, got {}",
        held.position
    );
    assert!(
        (held.effort - 9.81).abs() < 0.8,
        "expected prismatic holding force near +9.81 N, got {:.3} N",
        held.effort
    );

    // 2. Clamp max_force below gravity (3.0 N < 9.81 N): carriage cannot hold and effort <= 3.0 N
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.5,
                stiffness: 600.0,
                damping: 50.0,
                max_force: Some(3.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 120, DT);
    let clamped = engine.get_joint_state(joint).unwrap();
    assert!(
        clamped.effort.abs() <= 3.15,
        "prismatic motor effort should clamp to <= 3.0 N, got {:.3} N",
        clamped.effort
    );
    assert!(
        clamped.position < 0.1,
        "carriage with max_force=3.0 N should drop under 9.81 N gravity, got pos={:.3}",
        clamped.position
    );

    // 3. Velocity control in zero gravity converges to target linear velocity
    let mut zero_g = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();
    let r2 = zero_g.add_body(RigidBodyDesc::fixed("rail")).unwrap();
    let c2 = zero_g
        .add_body(
            RigidBodyDesc::dynamic("carriage")
                .with_mass_properties(MassProperties::from_mass(1.0))
                .with_can_sleep(false),
        )
        .unwrap();
    let j2 = zero_g
        .add_joint(
            JointDesc::new("slide_x", JointType::Prismatic, r2, c2).with_axis([1.0, 0.0, 0.0]),
        )
        .unwrap();
    zero_g
        .set_joint_target(
            j2,
            JointTarget::Velocity {
                target: 0.8,
                damping: 10.0,
                max_force: Some(25.0),
            },
        )
        .unwrap();
    step_n(&mut zero_g, 240, DT);
    let vel_state = zero_g.get_joint_state(j2).unwrap();
    assert!(
        (vel_state.velocity - 0.8).abs() < 0.08,
        "expected prismatic velocity near 0.8 m/s, got {:.3}",
        vel_state.velocity
    );
}

#[test]
fn revolute_and_prismatic_torque_clamps_to_limit_max_effort() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();

    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let rotor = engine
        .add_body(
            RigidBodyDesc::dynamic("rotor")
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.5, 0.5, 0.5)),
                })
                .with_can_sleep(false),
        )
        .unwrap();
    let rev = engine
        .add_joint(
            JointDesc::new("rev", JointType::Continuous, base, rotor)
                .with_axis([0.0, 0.0, 1.0])
                .with_limit(JointLimit {
                    lower: -PI,
                    upper: PI,
                    max_effort: Some(1.5),
                    max_velocity: None,
                }),
        )
        .unwrap();

    let slider = engine
        .add_body(
            RigidBodyDesc::dynamic("slider")
                .with_mass_properties(MassProperties::from_mass(2.0))
                .with_can_sleep(false),
        )
        .unwrap();
    let pris = engine
        .add_joint(
            JointDesc::new("pris", JointType::Prismatic, base, slider)
                .with_axis([1.0, 0.0, 0.0])
                .with_limit(JointLimit {
                    lower: -5.0,
                    upper: 5.0,
                    max_effort: Some(2.0),
                    max_velocity: None,
                }),
        )
        .unwrap();

    // Positive over-limit torque/force commands
    engine
        .set_joint_target(rev, JointTarget::Torque { effort: 25.0 })
        .unwrap();
    engine
        .set_joint_target(pris, JointTarget::Torque { effort: -50.0 })
        .unwrap();

    step_n(&mut engine, 120, DT); // 0.5s

    let rev_state = engine.get_joint_state(rev).unwrap();
    let pris_state = engine.get_joint_state(pris).unwrap();
    assert!((rev_state.effort - 1.5).abs() < 1e-9);
    assert!((pris_state.effort - (-2.0)).abs() < 1e-9);

    // Expected angular velocity: alpha * t = (1.5 / 0.5) * 0.5 = 1.5 rad/s
    assert!(
        (rev_state.velocity - 1.5).abs() < 0.1,
        "clamped revolute velocity should be ~1.5 rad/s, got {:.3}",
        rev_state.velocity
    );
    // Expected linear velocity: a * t = (-2.0 / 2.0) * 0.5 = -0.5 m/s
    assert!(
        (pris_state.velocity - (-0.5)).abs() < 0.05,
        "clamped prismatic velocity should be ~-0.5 m/s, got {:.3}",
        pris_state.velocity
    );
}

#[test]
fn revolute_pd_position_respects_limit_max_effort_and_zero_max_force() {
    let mut engine = RapierPhysicsEngine::new(); // gravity = [0, 0, -9.81]
    let base = engine
        .add_body(RigidBodyDesc::fixed("base").with_pose(Pose::from_position([0.0, 0.0, 2.0])))
        .unwrap();
    let arm = engine
        .add_body(
            RigidBodyDesc::dynamic("arm")
                .with_pose(Pose::from_position([0.5, 0.0, 2.0]))
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.02, 0.02, 0.02)),
                })
                .with_can_sleep(false),
        )
        .unwrap();
    // Needs 4.905 Nm to hold horizontally; limit max_effort = 1.2 Nm
    let joint = engine
        .add_joint(
            JointDesc::new("shoulder", JointType::Revolute, base, arm)
                .with_anchors(Pose::identity(), Pose::from_position([-0.5, 0.0, 0.0]))
                .with_axis([0.0, -1.0, 0.0])
                .with_limit(JointLimit {
                    lower: -FRAC_PI_2,
                    upper: FRAC_PI_2,
                    max_effort: Some(1.2),
                    max_velocity: None,
                }),
        )
        .unwrap();

    // Target requests higher max_force (50.0), but limit.max_effort (1.2) must cap it
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.0,
                stiffness: 500.0,
                damping: 30.0,
                max_force: Some(50.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 120, DT);
    let capped = engine.get_joint_state(joint).unwrap();
    assert!(
        capped.effort.abs() <= 1.3,
        "effort should be capped by limit.max_effort=1.2, got {:.3}",
        capped.effort
    );
    assert!(
        capped.position < -0.1,
        "under-powered arm should sag below horizontal, got {:.3}",
        capped.position
    );

    // Zero max_force produces zero motor effort
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.5,
                stiffness: 500.0,
                damping: 30.0,
                max_force: Some(0.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 30, DT);
    let zero_force = engine.get_joint_state(joint).unwrap();
    assert!(
        zero_force.effort.abs() < 1e-6,
        "max_force=0 must produce 0 effort, got {:.6}",
        zero_force.effort
    );
}

#[test]
fn non_actuated_joints_reject_motor_commands_but_allow_free() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();
    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();

    for (name, jt) in [
        ("fixed_j", JointType::Fixed),
        ("spherical_j", JointType::Spherical),
        ("floating_j", JointType::Floating),
    ] {
        let child = engine
            .add_body(
                RigidBodyDesc::dynamic(format!("{name}_child"))
                    .with_mass_properties(MassProperties::from_mass(1.0)),
            )
            .unwrap();
        let handle = engine
            .add_joint(JointDesc::new(name, jt, base, child))
            .unwrap();

        assert_eq!(engine.set_joint_target(handle, JointTarget::Free), Ok(()));
        assert_eq!(
            engine.set_joint_target(
                handle,
                JointTarget::Position {
                    target: 0.5,
                    stiffness: 10.0,
                    damping: 2.0,
                    max_force: None,
                },
            ),
            Err(PhysicsError::UnsupportedJointType(jt))
        );
        assert_eq!(
            engine.set_joint_target(
                handle,
                JointTarget::Velocity {
                    target: 1.0,
                    damping: 2.0,
                    max_force: None,
                },
            ),
            Err(PhysicsError::UnsupportedJointType(jt))
        );
        assert_eq!(
            engine.set_joint_target(handle, JointTarget::Torque { effort: 1.0 }),
            Err(PhysicsError::UnsupportedJointType(jt))
        );
    }
}

#[test]
fn sleeping_body_wakes_up_on_joint_target_command() {
    let mut engine = RapierPhysicsEngine::with_gravity([0.0, 0.0, 0.0]).unwrap();
    let base = engine.add_body(RigidBodyDesc::fixed("base")).unwrap();
    let link = engine
        .add_body(
            RigidBodyDesc::dynamic("sleepy_link")
                .with_mass_properties(MassProperties {
                    mass: 1.0,
                    center_of_mass: [0.0, 0.0, 0.0],
                    inertia: Some(InertiaTensor::diagonal(0.05, 0.05, 0.05)),
                })
                .with_can_sleep(true),
        )
        .unwrap();
    let joint = engine
        .add_joint(
            JointDesc::new("sleepy_hinge", JointType::Revolute, base, link)
                .with_axis([0.0, 0.0, 1.0]),
        )
        .unwrap();

    // Let the dynamic body fall asleep completely (2+ seconds stationary)
    step_n(&mut engine, 600, DT);

    // Command a new position target — body must wake up and converge
    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 0.7,
                stiffness: 60.0,
                damping: 8.0,
                max_force: Some(20.0),
            },
        )
        .unwrap();
    step_n(&mut engine, 360, DT);

    let state = engine.get_joint_state(joint).unwrap();
    assert!(
        (state.position - 0.7).abs() < 0.05,
        "sleeping body should wake up and track target 0.7 rad, got {:.4}",
        state.position
    );
}
