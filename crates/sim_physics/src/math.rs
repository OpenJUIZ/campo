use serde::{Deserialize, Serialize};

use crate::error::{PhysicsError, PhysicsResult};

/// 3D vector `[x, y, z]` in meters (or m/s, m/s^2, etc.).
pub type Vec3 = [f64; 3];

/// Unit quaternion `[x, y, z, w]` representing a 3D orientation.
pub type Quat = [f64; 4];

const UNIT_QUAT_TOLERANCE: f64 = 1e-4;
const NORM_EPSILON: f64 = 1e-12;

/// 3D rigid body pose (translation + unit quaternion orientation).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Pose {
    pub position: Vec3,
    pub rotation: Quat,
}

impl Default for Pose {
    fn default() -> Self {
        Self::identity()
    }
}

impl Pose {
    /// Identity pose at the origin with zero rotation.
    pub fn identity() -> Self {
        Self {
            position: [0.0, 0.0, 0.0],
            rotation: quat_identity(),
        }
    }

    /// Pose with the given translation and identity rotation.
    pub fn from_position(position: Vec3) -> Self {
        Self {
            position,
            rotation: quat_identity(),
        }
    }

    /// Pose constructed from URDF `xyz` translation and fixed-axis `rpy` Euler angles (radians).
    pub fn from_xyz_rpy(xyz: Vec3, rpy: Vec3) -> Self {
        Self {
            position: xyz,
            rotation: quat_from_rpy(rpy),
        }
    }

    /// Validates that `position` is finite and `rotation` is a finite unit quaternion.
    pub fn validate(&self) -> PhysicsResult<()> {
        if !vec3_is_finite(self.position) {
            return Err(PhysicsError::InvalidArgument(format!(
                "pose position contains non-finite values: {:?}",
                self.position
            )));
        }
        if !quat_is_finite(self.rotation) {
            return Err(PhysicsError::InvalidArgument(format!(
                "pose rotation contains non-finite values: {:?}",
                self.rotation
            )));
        }
        let norm = quat_norm(self.rotation);
        if (norm - 1.0).abs() > UNIT_QUAT_TOLERANCE {
            return Err(PhysicsError::InvalidArgument(format!(
                "pose rotation quaternion is not unit length (norm={norm}): {:?}",
                self.rotation
            )));
        }
        Ok(())
    }

    /// Returns a copy of this pose with its rotation normalized to unit length.
    pub fn normalized(&self) -> PhysicsResult<Self> {
        if !vec3_is_finite(self.position) {
            return Err(PhysicsError::InvalidArgument(format!(
                "pose position contains non-finite values: {:?}",
                self.position
            )));
        }
        Ok(Self {
            position: self.position,
            rotation: quat_normalize(self.rotation)?,
        })
    }

    /// Composes `self` followed by `other` (`T_self * T_other`).
    pub fn compose(&self, other: &Pose) -> Pose {
        let rotated = quat_rotate_vec3(self.rotation, other.position);
        Pose {
            position: [
                self.position[0] + rotated[0],
                self.position[1] + rotated[1],
                self.position[2] + rotated[2],
            ],
            rotation: quat_multiply(self.rotation, other.rotation),
        }
    }

    /// Returns the rigid inverse `T^-1` assuming `self.rotation` is a unit quaternion.
    pub fn inverse(&self) -> Pose {
        let inv_rot = quat_conjugate(self.rotation);
        let neg_pos = [-self.position[0], -self.position[1], -self.position[2]];
        Pose {
            position: quat_rotate_vec3(inv_rot, neg_pos),
            rotation: inv_rot,
        }
    }

    /// Transforms a 3D point from local coordinates to world coordinates.
    pub fn transform_point(&self, point: Vec3) -> Vec3 {
        let rotated = quat_rotate_vec3(self.rotation, point);
        [
            self.position[0] + rotated[0],
            self.position[1] + rotated[1],
            self.position[2] + rotated[2],
        ]
    }
}

/// Returns `true` if all three components of `v` are finite.
pub fn vec3_is_finite(v: Vec3) -> bool {
    v.iter().all(|c| c.is_finite())
}

/// Returns the Euclidean norm of `v`.
pub fn vec3_norm(v: Vec3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// Normalizes a finite non-zero 3D vector to unit length.
pub fn vec3_normalize(v: Vec3) -> PhysicsResult<Vec3> {
    if !vec3_is_finite(v) {
        return Err(PhysicsError::InvalidArgument(format!(
            "vector contains non-finite values: {v:?}"
        )));
    }
    let norm = vec3_norm(v);
    if norm <= NORM_EPSILON {
        return Err(PhysicsError::InvalidArgument(format!(
            "cannot normalize zero-length vector: {v:?}"
        )));
    }
    Ok([v[0] / norm, v[1] / norm, v[2] / norm])
}

/// Identity quaternion `[0, 0, 0, 1]`.
pub fn quat_identity() -> Quat {
    [0.0, 0.0, 0.0, 1.0]
}

fn quat_is_finite(q: Quat) -> bool {
    q.iter().all(|c| c.is_finite())
}

fn quat_norm(q: Quat) -> f64 {
    (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt()
}

/// Normalizes a finite non-zero quaternion `[x, y, z, w]` to unit length.
pub fn quat_normalize(q: Quat) -> PhysicsResult<Quat> {
    if !quat_is_finite(q) {
        return Err(PhysicsError::InvalidArgument(format!(
            "quaternion contains non-finite values: {q:?}"
        )));
    }
    let norm = quat_norm(q);
    if norm <= NORM_EPSILON {
        return Err(PhysicsError::InvalidArgument(format!(
            "cannot normalize zero-length quaternion: {q:?}"
        )));
    }
    Ok([q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm])
}

/// Conjugate `[-x, -y, -z, w]` (equal to the inverse for unit quaternions).
pub fn quat_conjugate(q: Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

/// Hamilton product `a * b` for quaternions stored in `[x, y, z, w]` order.
pub fn quat_multiply(a: Quat, b: Quat) -> Quat {
    let [ax, ay, az, aw] = a;
    let [bx, by, bz, bw] = b;
    [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]
}

/// Rotates a 3D vector `v` by unit quaternion `q`.
pub fn quat_rotate_vec3(q: Quat, v: Vec3) -> Vec3 {
    let [qx, qy, qz, qw] = q;
    let [vx, vy, vz] = v;

    let tx = 2.0 * (qy * vz - qz * vy);
    let ty = 2.0 * (qz * vx - qx * vz);
    let tz = 2.0 * (qx * vy - qy * vx);

    [
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    ]
}

/// Converts URDF fixed-axis `[roll, pitch, yaw]` (radians) into a unit quaternion `[x, y, z, w]`.
///
/// Follows the URDF convention: fixed-axis X (roll), Y (pitch), Z (yaw),
/// equivalent to intrinsic ZYX: `q = q_z(yaw) * q_y(pitch) * q_x(roll)`.
pub fn quat_from_rpy(rpy: Vec3) -> Quat {
    let [roll, pitch, yaw] = rpy;
    let (sr, cr) = (roll * 0.5).sin_cos();
    let (sp, cp) = (pitch * 0.5).sin_cos();
    let (sy, cy) = (yaw * 0.5).sin_cos();

    [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]
}

/// Converts a quaternion `[x, y, z, w]` into URDF fixed-axis `[roll, pitch, yaw]` (radians).
pub fn quat_to_rpy(q: Quat) -> Vec3 {
    let [x, y, z, w] = quat_normalize(q).unwrap_or_else(|_| quat_identity());

    let sinp = 2.0 * (w * y - z * x);
    if sinp.abs() >= 1.0 - 1e-9 {
        let pitch = std::f64::consts::FRAC_PI_2.copysign(sinp);
        let roll = 0.0;
        let yaw = 2.0 * z.atan2(w);
        return [roll, pitch, yaw];
    }

    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = sinr_cosp.atan2(cosr_cosp);

    let pitch = sinp.clamp(-1.0, 1.0).asin();

    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = siny_cosp.atan2(cosy_cosp);

    [roll, pitch, yaw]
}
