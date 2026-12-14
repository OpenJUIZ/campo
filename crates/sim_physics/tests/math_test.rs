use std::f64::consts::FRAC_PI_2;

use sim_physics::{
    quat_conjugate, quat_from_rpy, quat_identity, quat_multiply, quat_normalize, quat_rotate_vec3,
    quat_to_rpy, vec3_is_finite, vec3_norm, vec3_normalize, PhysicsError, Pose, Quat, Vec3,
};

const EPS: f64 = 1e-9;

fn assert_vec3_approx(actual: Vec3, expected: Vec3, tol: f64) {
    for i in 0..3 {
        assert!(
            (actual[i] - expected[i]).abs() <= tol,
            "vec3 mismatch at index {i}: actual={actual:?}, expected={expected:?} (tol={tol})"
        );
    }
}

fn assert_quat_equiv(actual: Quat, expected: Quat, tol: f64) {
    let dot = actual[0] * expected[0]
        + actual[1] * expected[1]
        + actual[2] * expected[2]
        + actual[3] * expected[3];
    assert!(
        dot.abs() >= 1.0 - tol,
        "quaternion mismatch: actual={actual:?}, expected={expected:?}, |dot|={}",
        dot.abs()
    );
}

#[test]
fn vec3_helpers_validate_and_normalize() {
    assert!(vec3_is_finite([1.0, -2.5, 0.0]));
    assert!(!vec3_is_finite([f64::NAN, 0.0, 0.0]));
    assert!(!vec3_is_finite([0.0, f64::INFINITY, 0.0]));

    assert!((vec3_norm([3.0, 4.0, 0.0]) - 5.0).abs() < EPS);

    let unit = vec3_normalize([0.0, 3.0, 4.0]).expect("non-zero vector should normalize");
    assert_vec3_approx(unit, [0.0, 0.6, 0.8], EPS);

    assert!(matches!(
        vec3_normalize([0.0, 0.0, 0.0]),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        vec3_normalize([f64::NAN, 1.0, 0.0]),
        Err(PhysicsError::InvalidArgument(_))
    ));
}

#[test]
fn quat_normalize_conjugate_and_multiply() {
    assert_eq!(quat_identity(), [0.0, 0.0, 0.0, 1.0]);

    let normalized = quat_normalize([0.0, 0.0, 2.0, 2.0]).expect("non-zero quat should normalize");
    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    assert_quat_equiv(normalized, [0.0, 0.0, inv_sqrt2, inv_sqrt2], EPS);

    assert!(matches!(
        quat_normalize([0.0, 0.0, 0.0, 0.0]),
        Err(PhysicsError::InvalidArgument(_))
    ));
    assert!(matches!(
        quat_normalize([0.0, 0.0, f64::INFINITY, 1.0]),
        Err(PhysicsError::InvalidArgument(_))
    ));

    let conj = quat_conjugate(normalized);
    let prod = quat_multiply(normalized, conj);
    assert_quat_equiv(prod, quat_identity(), EPS);
}

#[test]
fn quat_from_rpy_follows_urdf_fixed_xyz_order() {
    // 90 deg yaw about +Z maps +X to +Y
    let q_yaw = quat_from_rpy([0.0, 0.0, FRAC_PI_2]);
    assert_vec3_approx(
        quat_rotate_vec3(q_yaw, [1.0, 0.0, 0.0]),
        [0.0, 1.0, 0.0],
        EPS,
    );

    // 90 deg pitch about +Y maps +Z to +X
    let q_pitch = quat_from_rpy([0.0, FRAC_PI_2, 0.0]);
    assert_vec3_approx(
        quat_rotate_vec3(q_pitch, [0.0, 0.0, 1.0]),
        [1.0, 0.0, 0.0],
        EPS,
    );

    // 90 deg roll about +X maps +Y to +Z
    let q_roll = quat_from_rpy([FRAC_PI_2, 0.0, 0.0]);
    assert_vec3_approx(
        quat_rotate_vec3(q_roll, [0.0, 1.0, 0.0]),
        [0.0, 0.0, 1.0],
        EPS,
    );

    // Composite URDF fixed-axis order: roll (X), then pitch (Y), then yaw (Z)
    // i.e. q = q_z(yaw) * q_y(pitch) * q_x(roll)
    let rpy = [0.3, -0.4, 0.7];
    let q_combined = quat_from_rpy(rpy);
    let q_expected = quat_multiply(
        quat_from_rpy([0.0, 0.0, rpy[2]]),
        quat_multiply(
            quat_from_rpy([0.0, rpy[1], 0.0]),
            quat_from_rpy([rpy[0], 0.0, 0.0]),
        ),
    );
    assert_quat_equiv(q_combined, q_expected, EPS);

    let recovered = quat_to_rpy(q_combined);
    assert_vec3_approx(recovered, rpy, 1e-7);
}

#[test]
fn quat_to_rpy_handles_gimbal_lock() {
    for pitch in [FRAC_PI_2, -FRAC_PI_2] {
        let q = quat_from_rpy([0.2, pitch, 0.5]);
        let recovered_q = quat_from_rpy(quat_to_rpy(q));
        assert_quat_equiv(recovered_q, q, 1e-7);
    }
}

#[test]
fn pose_compose_inverse_and_transform_point() {
    let p1 = Pose::from_xyz_rpy([1.0, 2.0, 3.0], [0.0, 0.0, FRAC_PI_2]);
    let p2 = Pose::from_xyz_rpy([0.5, -0.25, 0.75], [0.2, -0.3, 0.4]);

    let composed = p1.compose(&p2);
    let pt = [0.4, -0.8, 1.2];
    let direct = composed.transform_point(pt);
    let stepped = p1.transform_point(p2.transform_point(pt));
    assert_vec3_approx(direct, stepped, 1e-8);

    let inv = composed.inverse();
    let roundtrip = composed.compose(&inv);
    assert_vec3_approx(roundtrip.position, [0.0, 0.0, 0.0], 1e-8);
    assert_quat_equiv(roundtrip.rotation, quat_identity(), 1e-8);
}

#[test]
fn pose_validation_and_normalization() {
    let valid = Pose::from_xyz_rpy([1.0, 2.0, 3.0], [0.1, 0.2, 0.3]);
    assert!(valid.validate().is_ok());

    let unnormalized = Pose {
        position: [1.0, 0.0, 0.0],
        rotation: [0.0, 0.0, 0.0, 2.0],
    };
    assert!(matches!(
        unnormalized.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    let fixed = unnormalized
        .normalized()
        .expect("non-zero quaternion should normalize");
    assert!(fixed.validate().is_ok());
    assert_quat_equiv(fixed.rotation, quat_identity(), EPS);

    let nan_pose = Pose {
        position: [f64::NAN, 0.0, 0.0],
        rotation: quat_identity(),
    };
    assert!(matches!(
        nan_pose.validate(),
        Err(PhysicsError::InvalidArgument(_))
    ));

    let zero_quat_pose = Pose {
        position: [0.0, 0.0, 0.0],
        rotation: [0.0, 0.0, 0.0, 0.0],
    };
    assert!(matches!(
        zero_quat_pose.normalized(),
        Err(PhysicsError::InvalidArgument(_))
    ));
}
