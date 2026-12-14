use std::collections::BTreeMap;

use sim_physics::{
    validate_dt, validate_gravity, BodyHandle, BodyPose, ColliderDesc, ColliderHandle,
    ColliderShape, JointDesc, JointHandle, JointState, JointTarget, JointType, PhysicsEngine,
    PhysicsError, PhysicsResult, Pose, RigidBodyDesc, RigidBodyType, Vec3, DEFAULT_GRAVITY,
};

struct StoredBody {
    desc: RigidBodyDesc,
    pose: Pose,
    linear_velocity: Vec3,
    angular_velocity: Vec3,
}

struct StoredJoint {
    desc: JointDesc,
    target: JointTarget,
    position: f64,
    velocity: f64,
    effort: f64,
}

/// Minimal in-memory reference implementation used to verify `PhysicsEngine`
/// trait ergonomics, object safety, and contract semantics without any
/// external physics engine dependency.
struct InMemoryPhysicsEngine {
    gravity: Vec3,
    sim_time: f64,
    next_id: u64,
    bodies: BTreeMap<BodyHandle, StoredBody>,
    colliders: BTreeMap<ColliderHandle, ColliderDesc>,
    joints: BTreeMap<JointHandle, StoredJoint>,
}

impl InMemoryPhysicsEngine {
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

    fn alloc_id(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }
}

impl PhysicsEngine for InMemoryPhysicsEngine {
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

        // Simple Euler integration for dynamic bodies under gravity
        for body in self.bodies.values_mut() {
            if body.desc.body_type == RigidBodyType::Dynamic {
                for i in 0..3 {
                    body.linear_velocity[i] += self.gravity[i] * dt;
                    body.pose.position[i] += body.linear_velocity[i] * dt;
                }
            }
        }

        // Simple kinematic response for mock joint targets
        for joint in self.joints.values_mut() {
            match joint.target {
                JointTarget::Free => {
                    joint.effort = 0.0;
                }
                JointTarget::Position {
                    target,
                    stiffness,
                    damping,
                    ..
                } => {
                    let error = target - joint.position;
                    joint.effort = stiffness * error - damping * joint.velocity;
                    joint.velocity = error / dt.max(1e-6);
                    joint.position = target;
                }
                JointTarget::Velocity { target, .. } => {
                    joint.velocity = target;
                    joint.position += target * dt;
                }
                JointTarget::Torque { effort } => {
                    joint.effort = effort;
                    joint.velocity += effort * dt;
                    joint.position += joint.velocity * dt;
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
        let handle = BodyHandle::new(self.alloc_id());
        let initial_pose = desc.initial_pose.normalized()?;
        self.bodies.insert(
            handle,
            StoredBody {
                desc,
                pose: initial_pose,
                linear_velocity: [0.0, 0.0, 0.0],
                angular_velocity: [0.0, 0.0, 0.0],
            },
        );
        Ok(handle)
    }

    fn add_collider(&mut self, desc: ColliderDesc) -> PhysicsResult<ColliderHandle> {
        desc.validate()?;
        if !self.bodies.contains_key(&desc.body) {
            return Err(PhysicsError::BodyNotFound(desc.body));
        }
        let handle = ColliderHandle::new(self.alloc_id());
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
        let handle = JointHandle::new(self.alloc_id());
        self.joints.insert(
            handle,
            StoredJoint {
                desc,
                target: JointTarget::Free,
                position: 0.0,
                velocity: 0.0,
                effort: 0.0,
            },
        );
        Ok(handle)
    }

    fn set_joint_target(&mut self, handle: JointHandle, target: JointTarget) -> PhysicsResult<()> {
        target.validate()?;
        let joint = self
            .joints
            .get_mut(&handle)
            .ok_or(PhysicsError::JointNotFound(handle))?;
        joint.target = target;
        Ok(())
    }

    fn get_body_pose(&self, handle: BodyHandle) -> PhysicsResult<BodyPose> {
        let body = self
            .bodies
            .get(&handle)
            .ok_or(PhysicsError::BodyNotFound(handle))?;
        Ok(BodyPose {
            handle,
            name: body.desc.name.clone(),
            pose: body.pose,
            linear_velocity: body.linear_velocity,
            angular_velocity: body.angular_velocity,
        })
    }

    fn get_body_poses(&self) -> Vec<BodyPose> {
        self.bodies
            .iter()
            .map(|(&handle, body)| BodyPose {
                handle,
                name: body.desc.name.clone(),
                pose: body.pose,
                linear_velocity: body.linear_velocity,
                angular_velocity: body.angular_velocity,
            })
            .collect()
    }

    fn get_joint_state(&self, handle: JointHandle) -> PhysicsResult<JointState> {
        let joint = self
            .joints
            .get(&handle)
            .ok_or(PhysicsError::JointNotFound(handle))?;
        Ok(JointState {
            handle,
            name: joint.desc.name.clone(),
            position: joint.position,
            velocity: joint.velocity,
            effort: joint.effort,
        })
    }

    fn get_joint_states(&self) -> Vec<JointState> {
        self.joints
            .iter()
            .map(|(&handle, joint)| JointState {
                handle,
                name: joint.desc.name.clone(),
                position: joint.position,
                velocity: joint.velocity,
                effort: joint.effort,
            })
            .collect()
    }
}

#[test]
fn dt_and_gravity_validators_reject_invalid_inputs() {
    assert!(validate_dt(1.0 / 60.0).is_ok());
    assert!(matches!(
        validate_dt(0.0),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        validate_dt(-0.01),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        validate_dt(f64::NAN),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        validate_dt(f64::INFINITY),
        Err(PhysicsError::InvalidArgument(_))
    ));

    assert!(validate_gravity(DEFAULT_GRAVITY).is_ok());
    assert!(validate_gravity([0.0, 0.0, 0.0]).is_ok());
    assert!(matches!(
        validate_gravity([0.0, f64::NAN, -9.81]),
        Err(PhysicsError::InvalidArgument(_))
    ));
}

#[test]
fn physics_engine_trait_is_object_safe_and_send() {
    let mut engine: Box<dyn PhysicsEngine> = Box::new(InMemoryPhysicsEngine::new());
    assert_eq!(engine.gravity(), DEFAULT_GRAVITY);
    assert_eq!(engine.sim_time(), 0.0);

    let base = engine
        .add_body(RigidBodyDesc::fixed("base_link"))
        .expect("fixed base should be added");
    let link1 = engine
        .add_body(RigidBodyDesc::dynamic("link_1").with_pose(Pose::from_position([0.0, 0.0, 1.0])))
        .expect("dynamic link should be added");

    engine
        .add_collider(ColliderDesc::new(
            link1,
            ColliderShape::Box {
                size: [0.2, 0.2, 0.2],
            },
        ))
        .expect("collider should attach to existing body");

    let joint = engine
        .add_joint(
            JointDesc::new("joint_1", JointType::Revolute, base, link1).with_axis([0.0, 0.0, 1.0]),
        )
        .expect("joint should connect parent and child");

    engine
        .set_joint_target(
            joint,
            JointTarget::Position {
                target: 1.25,
                stiffness: 50.0,
                damping: 5.0,
                max_force: Some(10.0),
            },
        )
        .expect("joint target should be accepted");

    // Verify engine can be moved across threads (`Send`)
    let handle = std::thread::spawn(move || {
        engine.step(0.01).expect("valid dt should succeed");
        let sim_time = engine.sim_time();
        let body_poses = engine.get_body_poses();
        let joint_state = engine.get_joint_state(joint).expect("joint exists");
        (sim_time, body_poses, joint_state)
    });

    let (sim_time, body_poses, joint_state) = handle.join().unwrap();
    assert!((sim_time - 0.01).abs() < 1e-12);
    assert_eq!(body_poses.len(), 2);
    assert_eq!(body_poses[0].handle, base);
    assert_eq!(body_poses[1].handle, link1);
    assert!(body_poses[1].pose.position[2] < 1.0);
    assert!((joint_state.position - 1.25).abs() < 1e-12);
}

#[test]
fn physics_engine_error_handling_and_reset_contract() {
    let mut engine: Box<dyn PhysicsEngine> = Box::new(InMemoryPhysicsEngine::new());

    // Invalid dt and gravity
    assert!(matches!(
        engine.step(0.0),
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
            ColliderShape::Sphere { radius: 0.1 }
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

    // Add entities, change gravity, advance time, then reset
    engine.set_gravity([0.0, -9.81, 0.0]).unwrap();
    let b1 = engine.add_body(RigidBodyDesc::fixed("b1")).unwrap();
    let b2 = engine.add_body(RigidBodyDesc::dynamic("b2")).unwrap();
    let j1 = engine
        .add_joint(JointDesc::new("j1", JointType::Continuous, b1, b2))
        .unwrap();
    engine.step(0.02).unwrap();

    assert_eq!(engine.get_body_poses().len(), 2);
    assert_eq!(engine.get_joint_states().len(), 1);
    assert!(engine.sim_time() > 0.0);

    engine.reset();
    assert_eq!(engine.sim_time(), 0.0);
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
    // Gravity setting is preserved across reset
    assert_eq!(engine.gravity(), [0.0, -9.81, 0.0]);
}
