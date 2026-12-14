use std::fs;
use std::io::{Cursor, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use campo_server::AppConfig;
use reqwest::multipart::{Form, Part};
use reqwest::StatusCode;
use sim_urdf::{GeometryInfo, JointTypeInfo, ModelMetadata, ModelStructure};
use tokio::net::TcpListener;
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipWriter};

static TEST_DIR_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEST_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!("{prefix}_{}_{}", std::process::id(), id));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("failed to create temp dir");
        Self { path }
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

async fn spawn_server(data_dir: PathBuf) -> String {
    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app_with_config(AppConfig {
        static_dir: None,
        data_dir,
    })
    .expect("failed to create app");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    format!("http://{addr}")
}

fn build_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
    let mut buf = Cursor::new(Vec::new());
    {
        let mut writer = ZipWriter::new(&mut buf);
        let options = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        for (name, data) in entries {
            writer
                .start_file(*name, options)
                .expect("start_file failed");
            writer.write_all(data).expect("write_all failed");
        }
        writer.finish().expect("finish zip failed");
    }
    buf.into_inner()
}

const SINGLE_URDF: &str = r#"<?xml version="1.0"?>
<robot name="primitive_bot">
  <material name="green">
    <color rgba="0.1 0.8 0.2 1.0"/>
  </material>
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <geometry>
        <box size="0.5 0.5 0.5"/>
      </geometry>
      <material name="green"/>
    </visual>
  </link>
  <link name="pole_link">
    <visual>
      <geometry>
        <cylinder radius="0.05" length="0.6"/>
      </geometry>
    </visual>
  </link>
  <joint name="base_to_pole" type="revolute">
    <parent link="base_link"/>
    <child link="pole_link"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="5.0" velocity="1.0"/>
  </joint>
</robot>
"#;

const MESH_URDF: &str = r#"<?xml version="1.0"?>
<robot name="mesh_arm">
  <link name="base_link">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://mesh_arm/meshes/arm.stl" scale="1 1 1"/>
      </geometry>
    </visual>
    <visual>
      <origin xyz="0 0 0.5" rpy="0 0 0"/>
      <geometry>
        <mesh filename="meshes/visual/hand.obj"/>
      </geometry>
    </visual>
  </link>
</robot>
"#;

#[tokio::test]
async fn uploads_single_urdf_and_returns_parsed_structure() {
    let data_dir = TempDir::new("campo_upload_single_urdf");
    let base_url = spawn_server(data_dir.path.clone()).await;
    let client = reqwest::Client::new();

    let form = Form::new()
        .text("id", "single-bot")
        .text("name", "Single Bot")
        .text("description", "Simple primitive robot")
        .part(
            "file",
            Part::bytes(SINGLE_URDF.as_bytes().to_vec())
                .file_name("primitive_bot.urdf")
                .mime_str("application/xml")
                .unwrap(),
        );

    let upload_resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(form)
        .send()
        .await
        .expect("POST /api/models failed");
    assert_eq!(upload_resp.status(), StatusCode::CREATED);

    let meta: ModelMetadata = upload_resp.json().await.expect("invalid ModelMetadata");
    assert_eq!(meta.id, "single-bot");
    assert_eq!(meta.name, "Single Bot");
    assert_eq!(meta.description.as_deref(), Some("Simple primitive robot"));

    // Verify GET /api/models/:id/structure
    let struct_resp = client
        .get(format!("{base_url}/api/models/single-bot/structure"))
        .send()
        .await
        .expect("GET structure failed");
    assert_eq!(struct_resp.status(), StatusCode::OK);

    let structure: ModelStructure = struct_resp.json().await.expect("invalid ModelStructure");
    assert_eq!(structure.name, "primitive_bot");
    assert_eq!(structure.links.len(), 2);
    assert_eq!(structure.joints.len(), 1);
    assert_eq!(
        structure.links[0].visuals[0].geometry,
        GeometryInfo::Box {
            size: [0.5, 0.5, 0.5]
        }
    );
    assert_eq!(
        structure.links[0].visuals[0]
            .material
            .as_ref()
            .and_then(|m| m.rgba),
        Some([0.1, 0.8, 0.2, 1.0])
    );
    assert_eq!(structure.joints[0].joint_type, JointTypeInfo::Revolute);

    // Nonexistent model structure -> 404
    let missing_resp = client
        .get(format!("{base_url}/api/models/does-not-exist/structure"))
        .send()
        .await
        .expect("GET missing structure failed");
    assert_eq!(missing_resp.status(), StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn generates_unique_id_and_defaults_name_from_urdf_when_omitted() {
    let data_dir = TempDir::new("campo_upload_auto_id");
    let base_url = spawn_server(data_dir.path.clone()).await;
    let client = reqwest::Client::new();

    let mut ids = Vec::new();
    for _ in 0..2 {
        let form = Form::new().part(
            "file",
            Part::bytes(SINGLE_URDF.as_bytes().to_vec()).file_name("primitive_bot.urdf"),
        );
        let resp = client
            .post(format!("{base_url}/api/models"))
            .multipart(form)
            .send()
            .await
            .expect("POST /api/models failed");
        assert_eq!(resp.status(), StatusCode::CREATED);
        let meta: ModelMetadata = resp.json().await.expect("invalid meta");
        assert_eq!(meta.name, "primitive_bot");
        assert!(!meta.id.is_empty());
        ids.push(meta.id);
    }

    assert_ne!(ids[0], ids[1], "auto-generated model IDs must be unique");

    let list: Vec<ModelMetadata> = client
        .get(format!("{base_url}/api/models"))
        .send()
        .await
        .expect("GET /api/models failed")
        .json()
        .await
        .expect("invalid model list");
    assert_eq!(list.len(), 2);
}

#[tokio::test]
async fn uploads_zip_with_meshes_resolves_urls_and_serves_mesh_assets() {
    let data_dir = TempDir::new("campo_upload_zip");
    let base_url = spawn_server(data_dir.path.clone()).await;
    let client = reqwest::Client::new();

    let stl_bytes = b"solid arm\nendsolid arm\n";
    let obj_bytes = b"v 0 0 0\nv 1 0 0\nv 0 1 0\n";
    let zip_bytes = build_zip(&[
        ("my_arm/urdf/mesh_arm.urdf", MESH_URDF.as_bytes()),
        ("my_arm/meshes/arm.stl", stl_bytes),
        ("my_arm/meshes/visual/hand.obj", obj_bytes),
        ("__MACOSX/my_arm/urdf/._mesh_arm.urdf", b"ignored"),
    ]);

    let form = Form::new().text("id", "mesh-arm-1").part(
        "file",
        Part::bytes(zip_bytes)
            .file_name("mesh_arm.zip")
            .mime_str("application/zip")
            .unwrap(),
    );

    let upload_resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(form)
        .send()
        .await
        .expect("POST zip failed");
    assert_eq!(upload_resp.status(), StatusCode::CREATED);
    let meta: ModelMetadata = upload_resp.json().await.expect("invalid meta");
    assert_eq!(meta.id, "mesh-arm-1");
    assert_eq!(meta.name, "mesh_arm");

    // Fetch parsed structure and verify resolved URLs actually serve the uploaded meshes
    let structure: ModelStructure = client
        .get(format!("{base_url}/api/models/mesh-arm-1/structure"))
        .send()
        .await
        .expect("GET structure failed")
        .json()
        .await
        .expect("invalid structure");

    let visuals = &structure.links[0].visuals;
    assert_eq!(visuals.len(), 2);

    let GeometryInfo::Mesh {
        filename: f0,
        url: u0,
        scale: s0,
    } = &visuals[0].geometry
    else {
        panic!("expected mesh geometry 0");
    };
    assert_eq!(f0, "package://mesh_arm/meshes/arm.stl");
    assert_eq!(u0, "/api/models/mesh-arm-1/meshes/arm.stl");
    assert_eq!(*s0, Some([1.0, 1.0, 1.0]));

    let GeometryInfo::Mesh {
        filename: f1,
        url: u1,
        scale: s1,
    } = &visuals[1].geometry
    else {
        panic!("expected mesh geometry 1");
    };
    assert_eq!(f1, "meshes/visual/hand.obj");
    assert_eq!(u1, "/api/models/mesh-arm-1/meshes/visual/hand.obj");
    assert_eq!(*s1, None);

    // Actually GET both resolved mesh URLs
    let stl_resp = client
        .get(format!("{base_url}{u0}"))
        .send()
        .await
        .expect("GET arm.stl failed");
    assert_eq!(stl_resp.status(), StatusCode::OK);
    assert_eq!(
        stl_resp
            .headers()
            .get(reqwest::header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok()),
        Some("model/stl")
    );
    assert_eq!(stl_resp.bytes().await.unwrap().as_ref(), stl_bytes);

    let obj_resp = client
        .get(format!("{base_url}{u1}"))
        .send()
        .await
        .expect("GET hand.obj failed");
    assert_eq!(obj_resp.status(), StatusCode::OK);
    assert_eq!(
        obj_resp
            .headers()
            .get(reqwest::header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok()),
        Some("model/obj")
    );
    assert_eq!(obj_resp.bytes().await.unwrap().as_ref(), obj_bytes);

    // Deleting removes structure as well
    let del_resp = client
        .delete(format!("{base_url}/api/models/mesh-arm-1"))
        .send()
        .await
        .expect("DELETE failed");
    assert_eq!(del_resp.status(), StatusCode::NO_CONTENT);

    let after_del = client
        .get(format!("{base_url}/api/models/mesh-arm-1/structure"))
        .send()
        .await
        .expect("GET structure after delete failed");
    assert_eq!(after_del.status(), StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn rejects_invalid_urdf_corrupt_zip_traversal_zip_and_bad_id_with_400() {
    let data_dir = TempDir::new("campo_upload_invalid");
    let base_url = spawn_server(data_dir.path.clone()).await;
    let client = reqwest::Client::new();

    // 1. Missing `file` field
    let missing_file = Form::new().text("name", "No File");
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(missing_file)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // 2. Malformed URDF XML
    let bad_urdf = Form::new().part(
        "file",
        Part::bytes(b"<robot name=\"broken\"><link".to_vec()).file_name("broken.urdf"),
    );
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(bad_urdf)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // 3. Corrupt ZIP
    let corrupt_zip = Form::new().part(
        "file",
        Part::bytes(b"not a real zip".to_vec()).file_name("bad.zip"),
    );
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(corrupt_zip)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // 4. ZIP missing .urdf
    let no_urdf_zip = build_zip(&[("meshes/arm.stl", b"solid arm")]);
    let form = Form::new().part("file", Part::bytes(no_urdf_zip).file_name("no_urdf.zip"));
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(form)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // 5. ZIP containing path traversal
    let traversal_zip = build_zip(&[
        ("robot.urdf", SINGLE_URDF.as_bytes()),
        ("../escape.stl", b"pwn"),
    ]);
    let form = Form::new().part(
        "file",
        Part::bytes(traversal_zip).file_name("traversal.zip"),
    );
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(form)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // 6. Invalid explicit model id
    let bad_id_form = Form::new().text("id", "../evil").part(
        "file",
        Part::bytes(SINGLE_URDF.as_bytes().to_vec()).file_name("ok.urdf"),
    );
    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(bad_id_form)
        .send()
        .await
        .unwrap();
    assert_eq!(resp.status(), StatusCode::BAD_REQUEST);

    // Storage must still be completely empty
    let models: Vec<ModelMetadata> = client
        .get(format!("{base_url}/api/models"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert!(models.is_empty());
}

#[tokio::test]
async fn accepts_zip_upload_larger_than_axum_default_2mib_body_limit() {
    let data_dir = TempDir::new("campo_upload_large_zip");
    let base_url = spawn_server(data_dir.path.clone()).await;
    let client = reqwest::Client::new();

    // Generate ~2.5 MiB of incompressible pseudo-random bytes so the HTTP body exceeds 2 MiB
    let mut mesh_bytes = vec![0u8; 2_600_000];
    let mut state: u64 = 0x1234_5678_9abc_def0;
    for byte in &mut mesh_bytes {
        state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        *byte = (state >> 56) as u8;
    }

    let zip_bytes = build_zip(&[
        ("robot.urdf", MESH_URDF.as_bytes()),
        ("meshes/arm.stl", &mesh_bytes),
    ]);
    assert!(
        zip_bytes.len() > 2 * 1024 * 1024,
        "test ZIP must exceed Axum default 2 MiB limit, got {} bytes",
        zip_bytes.len()
    );

    let form = Form::new().text("id", "large-bot").part(
        "file",
        Part::bytes(zip_bytes)
            .file_name("large_bot.zip")
            .mime_str("application/zip")
            .unwrap(),
    );

    let resp = client
        .post(format!("{base_url}/api/models"))
        .multipart(form)
        .send()
        .await
        .expect("POST large zip failed");
    assert_eq!(resp.status(), StatusCode::CREATED);

    let mesh_resp = client
        .get(format!("{base_url}/api/models/large-bot/meshes/arm.stl"))
        .send()
        .await
        .expect("GET large mesh failed");
    assert_eq!(mesh_resp.status(), StatusCode::OK);
    assert_eq!(mesh_resp.bytes().await.unwrap().len(), mesh_bytes.len());
}
