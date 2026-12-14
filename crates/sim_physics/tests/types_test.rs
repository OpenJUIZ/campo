use sim_physics::{
    BodyHandle, BodyPose, ColliderDesc, ColliderHandle, ColliderMaterial, ColliderShape,
    InertiaTensor, JointDesc, JointDynamics, JointHandle, JointLimit, JointState, JointTarget,
    JointType, MassProperties, PhysicsError, Pose, RigidBodyDesc, RigidBodyType,
};

#[test]
fn handles_format_compare_and_serialize_transparently() {
    let b1 = BodyHandle::new(1);
    let b2 = BodyHandle::new(2);
    assert!(b1 < b2);
    assert_eq!(b1.raw(), 1);
    assert_eq!(b1.to_string(), "body#1");
    assert_eq!(serde_json::to_string(&b1).unwrap(), "1");
    assert_eq!(serde_json::from_str::<BodyHandle>("1").unwrap(), b1);

    let c1 = ColliderHandle::new(10);
    assert_eq!(c1.raw(), 10);
    assert_eq!(c1.to_string(), "collider#10");

    let j1 = JointHandle::new(42);
    assert_eq!(j1.raw(), 42);
    assert_eq!(j1.to_string(), "joint#42");
    assert_eq!(serde_json::to_string(&j1).unwrap(), "42");
}

#[test]
fn rigid_body_desc_validation_and_serde_roundtrip() {
    let valid = RigidBodyDesc::dynamic("base_link")
        .with_pose(Pose {
            position: [0.0, 0.0, 1.0],
            rotation: [0.0, 0.0, 0.6, 0.8],
        })
        .with_mass_properties(MassProperties {
            mass: 2.5,
            center_of_mass: [0.0, 0.0, 0.1],
            inertia: Some(InertiaTensor::diagonal(0.1, 0.1, 0.2)),
        })
        .with_damping(0.05, 0.1)
        .with_can_sleep(false);

    assert!(valid.validate().is_ok());

    let json = serde_json::to_string(&valid).unwrap();
    let decoded: RigidBodyDesc = serde_json::from_str(&json).unwrap();
    assert_eq!(decoded, valid);

    let trig_pose = RigidBodyDesc::dynamic("trig_link")
        .with_pose(Pose::from_xyz_rpy([0.0, 0.0, 1.0], [0.0, 0.0, 0.5]));
    assert!(trig_pose.validate().is_ok());
    let trig_decoded: RigidBodyDesc =
        serde_json::from_str(&serde_json::to_string(&trig_pose).unwrap()).unwrap();
    for i in 0..4 {
        assert!(
            (trig_decoded.initial_pose.rotation[i] - trig_pose.initial_pose.rotation[i]).abs()
                < 1e-15
        );
    }

    // Empty name
    let empty_name = RigidBodyDesc::dynamic("   ");
    assert!(matches!(
        empty_name.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Negative damping
    let neg_damping = RigidBodyDesc::dynamic("arm").with_damping(-0.1, 0.0);
    assert!(matches!(
        neg_damping.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Negative mass
    let neg_mass =
        RigidBodyDesc::dynamic("arm").with_mass_properties(MassProperties::from_mass(-1.0));
    assert!(matches!(
        neg_mass.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Negative diagonal inertia
    let bad_inertia = RigidBodyDesc::dynamic("arm").with_mass_properties(MassProperties {
        mass: 1.0,
        center_of_mass: [0.0, 0.0, 0.0],
        inertia: Some(InertiaTensor::diagonal(-0.1, 0.2, 0.2)),
    });
    assert!(matches!(
        bad_inertia.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Dynamic body with zero mass should be rejected when explicit MassProperties are provided
    let zero_dynamic_mass =
        RigidBodyDesc::dynamic("arm").with_mass_properties(MassProperties::from_mass(0.0));
    assert!(matches!(
        zero_dynamic_mass.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Fixed body with zero mass is allowed
    let fixed_body =
        RigidBodyDesc::fixed("ground").with_mass_properties(MassProperties::from_mass(0.0));
    assert_eq!(fixed_body.body_type, RigidBodyType::Fixed);
    assert!(fixed_body.validate().is_ok());
}

#[test]
fn collider_desc_validation_and_shapes() {
    let body = BodyHandle::new(1);

    let box_shape = ColliderShape::Box {
        size: [0.4, 0.6, 0.8],
    };
    assert_eq!(box_shape.half_extents(), Some([0.2, 0.3, 0.4]));
    assert!(ColliderDesc::new(body, box_shape).validate().is_ok());

    assert!(
        ColliderDesc::new(body, ColliderShape::Sphere { radius: 0.25 })
            .validate()
            .is_ok()
    );
    assert!(ColliderDesc::new(
        body,
        ColliderShape::Cylinder {
            radius: 0.1,
            length: 0.5
        }
    )
    .validate()
    .is_ok());
    assert!(ColliderDesc::new(
        body,
        ColliderShape::Capsule {
            radius: 0.1,
            length: 0.0
        }
    )
    .validate()
    .is_ok());
    assert!(ColliderDesc::new(
        body,
        ColliderShape::HalfSpace {
            normal: [0.0, 0.0, 1.0]
        }
    )
    .validate()
    .is_ok());
    assert!(ColliderDesc::new(
        body,
        ColliderShape::TriMesh {
            vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            indices: vec![[0, 1, 2]],
        }
    )
    .validate()
    .is_ok());

    // Invalid shapes
    assert!(matches!(
        ColliderDesc::new(
            body,
            ColliderShape::Box {
                size: [0.0, 1.0, 1.0]
            }
        )
        .validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        ColliderDesc::new(body, ColliderShape::Sphere { radius: -0.5 }).validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        ColliderDesc::new(
            body,
            ColliderShape::Cylinder {
                radius: 0.1,
                length: 0.0
            }
        )
        .validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        ColliderDesc::new(
            body,
            ColliderShape::HalfSpace {
                normal: [0.0, 0.0, 0.0]
            }
        )
        .validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        ColliderDesc::new(
            body,
            ColliderShape::TriMesh {
                vertices: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]],
                indices: vec![[0, 1, 2]],
            }
        )
        .validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Invalid material
    let bad_restitution = ColliderDesc::new(body, ColliderShape::Sphere { radius: 0.1 })
        .with_material(ColliderMaterial {
            friction: 0.5,
            restitution: 1.5,
            density: None,
        });
    assert!(matches!(
        bad_restitution.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    let bad_density = ColliderDesc::new(body, ColliderShape::Sphere { radius: 0.1 }).with_material(
        ColliderMaterial {
            friction: 0.5,
            restitution: 0.2,
            density: Some(0.0),
        },
    );
    assert!(matches!(
        bad_density.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
}

#[test]
fn joint_desc_and_target_validation_and_serde() {
    let parent = BodyHandle::new(1);
    let child = BodyHandle::new(2);

    let joint = JointDesc::new("shoulder_pitch", JointType::Revolute, parent, child)
        .with_anchors(Pose::from_position([0.0, 0.0, 0.5]), Pose::identity())
        .with_axis([0.0, 1.0, 0.0])
        .with_limit(JointLimit {
            lower: -1.5,
            upper: 1.5,
            max_effort: Some(20.0),
            max_velocity: Some(3.0),
        })
        .with_dynamics(JointDynamics {
            damping: 0.2,
            friction: 0.05,
        });

    assert!(joint.validate().is_ok());

    let json = serde_json::to_string(&joint).unwrap();
    let decoded: JointDesc = serde_json::from_str(&json).unwrap();
    assert_eq!(decoded, joint);

    // Self-connecting joint must fail with InvalidJointConnection
    let self_joint = JointDesc::new("bad", JointType::Fixed, parent, parent);
    assert!(matches!(
        self_joint.validate(),
        Err(PhysicsError::InvalidJointConnection { .. })
    ));

    // Zero axis for Revolute must fail
    let zero_axis =
        JointDesc::new("zero_axis", JointType::Revolute, parent, child).with_axis([0.0, 0.0, 0.0]);
    assert!(matches!(
        zero_axis.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // Fixed joint allows default or zero axis as long as it is finite
    let fixed_zero_axis =
        JointDesc::new("fixed_mount", JointType::Fixed, parent, child).with_axis([0.0, 0.0, 0.0]);
    assert!(fixed_zero_axis.validate().is_ok());

    // Lower > upper in JointLimit must fail
    let bad_limit =
        JointDesc::new("bad_limit", JointType::Prismatic, parent, child).with_limit(JointLimit {
            lower: 1.0,
            upper: -1.0,
            max_effort: None,
            max_velocity: None,
        });
    assert!(matches!(
        bad_limit.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    // JointTarget validation & serde
    let targets = [
        JointTarget::Free,
        JointTarget::Position {
            target: 0.5,
            stiffness: 100.0,
            damping: 10.0,
            max_force: Some(50.0),
        },
        JointTarget::Velocity {
            target: -1.0,
            damping: 5.0,
            max_force: None,
        },
        JointTarget::Torque { effort: 2.5 },
    ];
    for target in targets {
        assert!(target.validate().is_ok());
        let serialized = serde_json::to_string(&target).unwrap();
        let deserialized: JointTarget = serde_json::from_str(&serialized).unwrap();
        assert_eq!(deserialized, target);
    }

    assert!(matches!(
        JointTarget::Position {
            target: 0.0,
            stiffness: -1.0,
            damping: 1.0,
            max_force: None,
        }
        .validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        JointTarget::Torque { effort: f64::NAN }.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));
}

#[test]
fn state_snapshots_roundtrip_as_json() {
    let body_pose = BodyPose {
        handle: BodyHandle::new(3),
        name: "link_1".to_string(),
        pose: Pose::from_xyz_rpy([0.1, 0.2, 0.3], [0.0, 0.0, 0.0]),
        linear_velocity: [0.0, 0.0, -0.5],
        angular_velocity: [0.0, 0.1, 0.0],
    };
    let json = serde_json::to_string(&body_pose).unwrap();
    assert_eq!(serde_json::from_str::<BodyPose>(&json).unwrap(), body_pose);

    let joint_state = JointState {
        handle: JointHandle::new(7),
        name: "joint_1".to_string(),
        position: 0.75,
        velocity: -0.1,
        effort: 1.25,
    };
    let json = serde_json::to_string(&joint_state).unwrap();
    assert_eq!(
        serde_json::from_str::<JointState>(&json).unwrap(),
        joint_state
    );
}
