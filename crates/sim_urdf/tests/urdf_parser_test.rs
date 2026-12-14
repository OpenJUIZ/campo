use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use serde_json::Value;
use sim_urdf::{
    parse_urdf, GeometryInfo, JointTypeInfo, MeshFile, ModelStorage, ModelStorageError,
    ModelStructure, NewModel, OriginInfo,
};

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDataDir {
    path: PathBuf,
}

impl TempDataDir {
    fn new() -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "campo_sim_urdf_parser_test_{}_{}",
            std::process::id(),
            n
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("failed to create temp dir");
        Self { path }
    }
}

impl Drop for TempDataDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

const SAMPLE_URDF: &str = r#"<?xml version="1.0"?>
<robot name="demo_arm">
  <material name="shared_blue">
    <color rgba="0.1 0.2 0.8 1.0"/>
  </material>
  <material name="textured_mat">
    <texture filename="package://demo_arm/meshes/textures/metal.png"/>
  </material>

  <link name="base_link">
    <inertial>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <mass value="2.5"/>
      <inertia ixx="0.1" ixy="0.0" ixz="0.0" iyy="0.2" iyz="0.0" izz="0.3"/>
    </inertial>
    <visual name="base_box">
      <origin xyz="0 0 0.1" rpy="0 0 1.57"/>
      <geometry>
        <box size="0.4 0.3 0.2"/>
      </geometry>
      <material name="shared_blue"/>
    </visual>
    <collision name="base_col">
      <origin xyz="0 0 0.1"/>
      <geometry>
        <cylinder radius="0.2" length="0.2"/>
      </geometry>
    </collision>
  </link>

  <link name="arm_link">
    <visual>
      <origin xyz="0.1 0.2 0.3" rpy="-0.1 0.2 -0.3"/>
      <geometry>
        <mesh filename="package://demo_arm/meshes/visual/arm.stl" scale="0.01 0.01 0.01"/>
      </geometry>
      <material name="inline_red">
        <color rgba="0.9 0.1 0.1 0.8"/>
      </material>
    </visual>
    <visual>
      <geometry>
        <sphere radius="0.05"/>
      </geometry>
      <material name="textured_mat"/>
    </visual>
    <collision>
      <geometry>
        <mesh filename="./meshes/collision/arm_col.obj"/>
      </geometry>
    </collision>
  </link>

  <joint name="shoulder_joint" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.57" upper="1.57" effort="10.0" velocity="2.0"/>
  </joint>
</robot>
"#;

#[test]
fn parses_links_joints_geometries_materials_and_resolves_mesh_urls() {
    let structure: ModelStructure =
        parse_urdf(SAMPLE_URDF, "demo-arm-1").expect("parse_urdf should succeed");

    assert_eq!(structure.name, "demo_arm");
    assert_eq!(structure.links.len(), 2);
    assert_eq!(structure.joints.len(), 1);
    assert_eq!(structure.materials.len(), 2);

    // base_link checks
    let base = &structure.links[0];
    assert_eq!(base.name, "base_link");
    let inertial = base
        .inertial
        .as_ref()
        .expect("base_link should have inertial");
    assert!((inertial.mass - 2.5).abs() < 1e-9);
    assert_eq!(inertial.origin.xyz, [0.0, 0.0, 0.05]);
    assert!((inertial.inertia.izz - 0.3).abs() < 1e-9);

    assert_eq!(base.visuals.len(), 1);
    let base_vis = &base.visuals[0];
    assert_eq!(base_vis.name.as_deref(), Some("base_box"));
    assert_eq!(
        base_vis.origin,
        OriginInfo {
            xyz: [0.0, 0.0, 0.1],
            rpy: [0.0, 0.0, 1.57],
        }
    );
    assert_eq!(
        base_vis.geometry,
        GeometryInfo::Box {
            size: [0.4, 0.3, 0.2]
        }
    );
    // Material color resolved from root <material name="shared_blue">
    let base_mat = base_vis.material.as_ref().expect("expected material");
    assert_eq!(base_mat.name, "shared_blue");
    assert_eq!(base_mat.rgba, Some([0.1, 0.2, 0.8, 1.0]));

    assert_eq!(base.collisions.len(), 1);
    assert_eq!(
        base.collisions[0].geometry,
        GeometryInfo::Cylinder {
            radius: 0.2,
            length: 0.2,
        }
    );
    assert_eq!(base.collisions[0].origin.xyz, [0.0, 0.0, 0.1]);
    assert_eq!(base.collisions[0].origin.rpy, [0.0, 0.0, 0.0]);

    // arm_link checks
    let arm = &structure.links[1];
    assert_eq!(arm.name, "arm_link");
    assert!(arm.inertial.is_none());
    assert_eq!(arm.visuals.len(), 2);

    let arm_mesh_vis = &arm.visuals[0];
    assert_eq!(
        arm_mesh_vis.geometry,
        GeometryInfo::Mesh {
            filename: "package://demo_arm/meshes/visual/arm.stl".to_string(),
            url: "/api/models/demo-arm-1/meshes/visual/arm.stl".to_string(),
            scale: Some([0.01, 0.01, 0.01]),
        }
    );
    assert_eq!(
        arm_mesh_vis.material.as_ref().and_then(|m| m.rgba),
        Some([0.9, 0.1, 0.1, 0.8])
    );

    let arm_sphere_vis = &arm.visuals[1];
    assert_eq!(
        arm_sphere_vis.geometry,
        GeometryInfo::Sphere { radius: 0.05 }
    );
    let tex_mat = arm_sphere_vis
        .material
        .as_ref()
        .expect("expected textured_mat");
    assert_eq!(tex_mat.name, "textured_mat");
    assert_eq!(
        tex_mat.texture_url.as_deref(),
        Some("/api/models/demo-arm-1/meshes/textures/metal.png")
    );

    assert_eq!(arm.collisions.len(), 1);
    assert_eq!(
        arm.collisions[0].geometry,
        GeometryInfo::Mesh {
            filename: "./meshes/collision/arm_col.obj".to_string(),
            url: "/api/models/demo-arm-1/meshes/collision/arm_col.obj".to_string(),
            scale: None,
        }
    );

    // joint checks
    let joint = &structure.joints[0];
    assert_eq!(joint.name, "shoulder_joint");
    assert_eq!(joint.joint_type, JointTypeInfo::Revolute);
    assert_eq!(joint.parent, "base_link");
    assert_eq!(joint.child, "arm_link");
    assert_eq!(joint.origin.xyz, [0.0, 0.0, 0.2]);
    assert_eq!(joint.axis, [0.0, 1.0, 0.0]);
    let limit = joint
        .limit
        .as_ref()
        .expect("revolute joint should have limit");
    assert!((limit.lower - (-1.57)).abs() < 1e-9);
    assert!((limit.upper - 1.57).abs() < 1e-9);
    assert!((limit.effort - 10.0).abs() < 1e-9);
    assert!((limit.velocity - 2.0).abs() < 1e-9);

    // JSON serialization structure verification for frontend consumption
    let json_val: Value = serde_json::to_value(&structure).expect("serialize to JSON");
    assert_eq!(json_val["name"], "demo_arm");
    assert_eq!(
        json_val["links"][0]["visuals"][0]["geometry"]["type"],
        "box"
    );
    assert_eq!(
        json_val["links"][1]["visuals"][0]["geometry"]["type"],
        "mesh"
    );
    assert_eq!(
        json_val["links"][1]["visuals"][0]["geometry"]["url"],
        "/api/models/demo-arm-1/meshes/visual/arm.stl"
    );
    assert_eq!(json_val["joints"][0]["joint_type"], "revolute");

    // Roundtrip deserialization
    let roundtrip: ModelStructure =
        serde_json::from_value(json_val).expect("roundtrip deserialize");
    assert_eq!(roundtrip, structure);
}

#[test]
fn rejects_malformed_urdf_empty_robot_and_unsafe_mesh_paths() {
    assert!(matches!(
        parse_urdf("not xml at all", "bot-1"),
        Err(ModelStorageError::InvalidUrdf(_))
    ));
    assert!(matches!(
        parse_urdf("<robot name=\"unclosed\"><link name=\"a\">", "bot-1"),
        Err(ModelStorageError::InvalidUrdf(_))
    ));
    assert!(matches!(
        parse_urdf("<not_a_robot name=\"x\"/>", "bot-1"),
        Err(ModelStorageError::InvalidUrdf(_))
    ));
    assert!(matches!(
        parse_urdf(r#"<robot name="empty"></robot>"#, "bot-1"),
        Err(ModelStorageError::InvalidUrdf(_))
    ));

    // Unsafe mesh filename traversal
    let bad_mesh_urdf = r#"
        <robot name="bad_mesh">
          <link name="base">
            <visual>
              <geometry>
                <mesh filename="../../etc/passwd"/>
              </geometry>
            </visual>
          </link>
        </robot>
    "#;
    assert!(matches!(
        parse_urdf(bad_mesh_urdf, "bot-1"),
        Err(ModelStorageError::InvalidPath(_))
    ));

    // Invalid model ID
    assert!(matches!(
        parse_urdf(SAMPLE_URDF, "../bad"),
        Err(ModelStorageError::InvalidModelId(_))
    ));
}

#[test]
fn storage_get_model_structure_parses_saved_urdf_or_returns_not_found() {
    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);

    storage
        .save_model(&NewModel {
            id: "arm-store".to_string(),
            name: "Arm Store".to_string(),
            urdf: SAMPLE_URDF.to_string(),
            meshes: vec![MeshFile {
                relative_path: PathBuf::from("visual/arm.stl"),
                bytes: b"solid arm\nendsolid arm\n".to_vec(),
            }],
            description: None,
            thumbnail: None,
            initial_pose: None,
        })
        .expect("save_model failed");

    let structure = storage
        .get_model_structure("arm-store")
        .expect("get_model_structure failed");
    assert_eq!(structure.name, "demo_arm");
    assert_eq!(
        structure.links[1].visuals[0].geometry,
        GeometryInfo::Mesh {
            filename: "package://demo_arm/meshes/visual/arm.stl".to_string(),
            url: "/api/models/arm-store/meshes/visual/arm.stl".to_string(),
            scale: Some([0.01, 0.01, 0.01]),
        }
    );

    assert!(matches!(
        storage.get_model_structure("nonexistent"),
        Err(ModelStorageError::NotFound(_))
    ));
}
