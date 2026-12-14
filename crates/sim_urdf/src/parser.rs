use std::collections::HashMap;

use serde::{Deserialize, Serialize};
use urdf_rs::{Geometry, JointType, Material, Pose};

use crate::path::{resolve_mesh_url, validate_model_id};
use crate::ModelStorageError;

/// 3D pose origin (`xyz` translation in meters, `rpy` Euler angles in radians).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct OriginInfo {
    pub xyz: [f64; 3],
    pub rpy: [f64; 3],
}

impl From<&Pose> for OriginInfo {
    fn from(pose: &Pose) -> Self {
        Self {
            xyz: pose.xyz.0,
            rpy: pose.rpy.0,
        }
    }
}

/// Visual material properties resolved for frontend rendering.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialInfo {
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rgba: Option<[f64; 4]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub texture: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub texture_url: Option<String>,
}

/// Link visual or collision geometry with resolved mesh URLs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum GeometryInfo {
    Box {
        size: [f64; 3],
    },
    Cylinder {
        radius: f64,
        length: f64,
    },
    Capsule {
        radius: f64,
        length: f64,
    },
    Sphere {
        radius: f64,
    },
    Mesh {
        filename: String,
        url: String,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        scale: Option<[f64; 3]>,
    },
}

/// Visual element attached to a link.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VisualInfo {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    pub origin: OriginInfo,
    pub geometry: GeometryInfo,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<MaterialInfo>,
}

/// Collision element attached to a link.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CollisionInfo {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    pub origin: OriginInfo,
    pub geometry: GeometryInfo,
}

/// 3x3 symmetric inertia tensor components.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InertiaInfo {
    pub ixx: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyy: f64,
    pub iyz: f64,
    pub izz: f64,
}

/// Link inertial properties.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InertialInfo {
    pub origin: OriginInfo,
    pub mass: f64,
    pub inertia: InertiaInfo,
}

/// Parsed robot link representation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkInfo {
    pub name: String,
    pub visuals: Vec<VisualInfo>,
    pub collisions: Vec<CollisionInfo>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertial: Option<InertialInfo>,
}

/// Joint kinematic type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JointTypeInfo {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    Spherical,
}

impl From<&JointType> for JointTypeInfo {
    fn from(jt: &JointType) -> Self {
        match jt {
            JointType::Revolute => Self::Revolute,
            JointType::Continuous => Self::Continuous,
            JointType::Prismatic => Self::Prismatic,
            JointType::Fixed => Self::Fixed,
            JointType::Floating => Self::Floating,
            JointType::Planar => Self::Planar,
            JointType::Spherical => Self::Spherical,
        }
    }
}

/// Joint motion limits.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointLimitInfo {
    pub lower: f64,
    pub upper: f64,
    pub effort: f64,
    pub velocity: f64,
}

/// Parsed robot joint representation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JointInfo {
    pub name: String,
    pub joint_type: JointTypeInfo,
    pub parent: String,
    pub child: String,
    pub origin: OriginInfo,
    pub axis: [f64; 3],
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limit: Option<JointLimitInfo>,
}

/// Structured URDF robot model suitable for JSON API responses and 3D rendering.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelStructure {
    pub name: String,
    pub links: Vec<LinkInfo>,
    pub joints: Vec<JointInfo>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub materials: Vec<MaterialInfo>,
}

/// Parses URDF XML into a frontend-friendly [`ModelStructure`] and resolves all
/// mesh and texture references to `/api/models/<model_id>/meshes/...` URLs.
pub fn parse_urdf(urdf_xml: &str, model_id: &str) -> Result<ModelStructure, ModelStorageError> {
    validate_model_id(model_id)?;

    if urdf_xml.trim().is_empty() {
        return Err(ModelStorageError::InvalidUrdf(
            "URDF content is empty".to_string(),
        ));
    }

    let robot = urdf_rs::read_from_string(urdf_xml)
        .map_err(|e| ModelStorageError::InvalidUrdf(e.to_string()))?;

    if robot.links.is_empty() {
        return Err(ModelStorageError::InvalidUrdf(
            "URDF robot must contain at least one <link>".to_string(),
        ));
    }

    let mut root_materials = Vec::with_capacity(robot.materials.len());
    let mut material_lookup: HashMap<String, MaterialInfo> =
        HashMap::with_capacity(robot.materials.len());

    for mat in &robot.materials {
        let info = convert_material(mat, model_id, None)?;
        if !info.name.is_empty() {
            material_lookup.insert(info.name.clone(), info.clone());
        }
        root_materials.push(info);
    }

    let mut links = Vec::with_capacity(robot.links.len());
    for link in &robot.links {
        let mut visuals = Vec::with_capacity(link.visual.len());
        for vis in &link.visual {
            let geometry = convert_geometry(&vis.geometry, model_id)?;
            let material = match &vis.material {
                Some(mat) => Some(convert_material(mat, model_id, Some(&material_lookup))?),
                None => None,
            };
            visuals.push(VisualInfo {
                name: vis.name.clone(),
                origin: OriginInfo::from(&vis.origin),
                geometry,
                material,
            });
        }

        let mut collisions = Vec::with_capacity(link.collision.len());
        for col in &link.collision {
            let geometry = convert_geometry(&col.geometry, model_id)?;
            collisions.push(CollisionInfo {
                name: col.name.clone(),
                origin: OriginInfo::from(&col.origin),
                geometry,
            });
        }

        let inertial = extract_inertial(&link.inertial);

        links.push(LinkInfo {
            name: link.name.clone(),
            visuals,
            collisions,
            inertial,
        });
    }

    let mut joints = Vec::with_capacity(robot.joints.len());
    for joint in &robot.joints {
        let joint_type = JointTypeInfo::from(&joint.joint_type);
        let limit = extract_joint_limit(joint_type, &joint.limit);
        joints.push(JointInfo {
            name: joint.name.clone(),
            joint_type,
            parent: joint.parent.link.clone(),
            child: joint.child.link.clone(),
            origin: OriginInfo::from(&joint.origin),
            axis: joint.axis.xyz.0,
            limit,
        });
    }

    Ok(ModelStructure {
        name: robot.name,
        links,
        joints,
        materials: root_materials,
    })
}

/// Validates URDF XML syntax and mesh references, returning the parsed robot name.
pub fn validate_urdf(urdf_xml: &str) -> Result<String, ModelStorageError> {
    let structure = parse_urdf(urdf_xml, "validation")?;
    Ok(structure.name)
}

fn convert_material(
    mat: &Material,
    model_id: &str,
    lookup: Option<&HashMap<String, MaterialInfo>>,
) -> Result<MaterialInfo, ModelStorageError> {
    let fallback = lookup.and_then(|map| map.get(&mat.name));

    let rgba = mat
        .color
        .as_ref()
        .map(|c| c.rgba.0)
        .or_else(|| fallback.and_then(|m| m.rgba));

    let (texture, texture_url) = match &mat.texture {
        Some(tex) => {
            let url = resolve_mesh_url(model_id, &tex.filename)?;
            (Some(tex.filename.clone()), Some(url))
        }
        None => (
            fallback.and_then(|m| m.texture.clone()),
            fallback.and_then(|m| m.texture_url.clone()),
        ),
    };

    Ok(MaterialInfo {
        name: mat.name.clone(),
        rgba,
        texture,
        texture_url,
    })
}

fn convert_geometry(geom: &Geometry, model_id: &str) -> Result<GeometryInfo, ModelStorageError> {
    match geom {
        Geometry::Box { size } => Ok(GeometryInfo::Box { size: size.0 }),
        Geometry::Cylinder { radius, length } => Ok(GeometryInfo::Cylinder {
            radius: *radius,
            length: *length,
        }),
        Geometry::Capsule { radius, length } => Ok(GeometryInfo::Capsule {
            radius: *radius,
            length: *length,
        }),
        Geometry::Sphere { radius } => Ok(GeometryInfo::Sphere { radius: *radius }),
        Geometry::Mesh { filename, scale } => {
            let url = resolve_mesh_url(model_id, filename)?;
            Ok(GeometryInfo::Mesh {
                filename: filename.clone(),
                url,
                scale: scale.map(|s| s.0),
            })
        }
    }
}

fn extract_inertial(inertial: &urdf_rs::Inertial) -> Option<InertialInfo> {
    let has_data = inertial.mass.value != 0.0
        || inertial.inertia.ixx != 0.0
        || inertial.inertia.ixy != 0.0
        || inertial.inertia.ixz != 0.0
        || inertial.inertia.iyy != 0.0
        || inertial.inertia.iyz != 0.0
        || inertial.inertia.izz != 0.0;

    if !has_data {
        return None;
    }

    Some(InertialInfo {
        origin: OriginInfo::from(&inertial.origin),
        mass: inertial.mass.value,
        inertia: InertiaInfo {
            ixx: inertial.inertia.ixx,
            ixy: inertial.inertia.ixy,
            ixz: inertial.inertia.ixz,
            iyy: inertial.inertia.iyy,
            iyz: inertial.inertia.iyz,
            izz: inertial.inertia.izz,
        },
    })
}

fn finite_or_zero(value: f64) -> f64 {
    if value.is_finite() {
        value
    } else {
        0.0
    }
}

fn extract_joint_limit(
    joint_type: JointTypeInfo,
    limit: &urdf_rs::JointLimit,
) -> Option<JointLimitInfo> {
    let lower = finite_or_zero(limit.lower);
    let upper = finite_or_zero(limit.upper);
    let effort = finite_or_zero(limit.effort);
    let velocity = finite_or_zero(limit.velocity);

    let has_nonzero = lower != 0.0 || upper != 0.0 || effort != 0.0 || velocity != 0.0;
    let requires_limit = matches!(
        joint_type,
        JointTypeInfo::Revolute | JointTypeInfo::Prismatic
    );

    if !requires_limit && !has_nonzero {
        return None;
    }

    Some(JointLimitInfo {
        lower,
        upper,
        effort,
        velocity,
    })
}
