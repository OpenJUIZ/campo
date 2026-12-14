use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use campo_server::AppConfig;
use reqwest::StatusCode;
use serde_json::Value;
use sim_urdf::{InitialPose, MeshFile, ModelMetadata, ModelStorage, NewModel};
use tokio::net::TcpListener;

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

async fn spawn_server_with_config(config: AppConfig) -> String {
    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app_with_config(config).expect("failed to create app");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    format!("http://{addr}")
}

fn seed_sample_model(storage: &ModelStorage, id: &str, name: &str) -> ModelMetadata {
    storage
        .save_model(&NewModel {
            id: id.to_string(),
            name: name.to_string(),
            urdf: format!(
                r#"<?xml version="1.0"?><robot name="{name}"><link name="base"/></robot>"#
            ),
            meshes: vec![
                MeshFile {
                    relative_path: PathBuf::from("arm.stl"),
                    bytes: b"solid arm\nendsolid arm\n".to_vec(),
                },
                MeshFile {
                    relative_path: PathBuf::from("visual/hand.obj"),
                    bytes: b"v 0 0 0\n".to_vec(),
                },
                MeshFile {
                    relative_path: PathBuf::from("visual/body.dae"),
                    bytes: b"<COLLADA></COLLADA>".to_vec(),
                },
                MeshFile {
                    relative_path: PathBuf::from("visual/head.glb"),
                    bytes: b"glTF\x02\x00\x00\x00".to_vec(),
                },
                MeshFile {
                    relative_path: PathBuf::from("visual/sensor.gltf"),
                    bytes: br#"{"asset":{"version":"2.0"}}"#.to_vec(),
                },
            ],
            description: Some("Sample robot".to_string()),
            thumbnail: None,
            initial_pose: Some(InitialPose {
                position: [0.0, 0.0, 0.0],
                rotation: [0.0, 0.0, 0.0, 1.0],
            }),
        })
        .expect("failed to save sample model")
}

#[tokio::test]
async fn list_models_returns_empty_array_when_storage_is_empty() {
    let data_dir = TempDir::new("campo_models_empty");
    let base_url = spawn_server_with_config(AppConfig {
        static_dir: None,
        data_dir: data_dir.path.clone(),
    })
    .await;

    let resp = reqwest::get(format!("{base_url}/api/models"))
        .await
        .expect("GET /api/models failed");
    assert_eq!(resp.status(), StatusCode::OK);

    let models: Vec<Value> = resp.json().await.expect("expected JSON array");
    assert!(models.is_empty());
}

#[tokio::test]
async fn list_get_urdf_and_delete_models_rest_api() {
    let data_dir = TempDir::new("campo_models_crud");
    let storage = ModelStorage::new(&data_dir.path);
    let meta_1 = seed_sample_model(&storage, "arm-01", "Arm 01");
    let meta_2 = seed_sample_model(&storage, "rover-02", "Rover 02");

    let base_url = spawn_server_with_config(AppConfig {
        static_dir: None,
        data_dir: data_dir.path.clone(),
    })
    .await;
    let client = reqwest::Client::new();

    // GET /api/models
    let list_resp = client
        .get(format!("{base_url}/api/models"))
        .send()
        .await
        .expect("GET /api/models failed");
    assert_eq!(list_resp.status(), StatusCode::OK);
    let list_body: Vec<ModelMetadata> = list_resp.json().await.expect("invalid list JSON");
    assert_eq!(list_body, vec![meta_1.clone(), meta_2.clone()]);

    // GET /api/models/:id
    let get_resp = client
        .get(format!("{base_url}/api/models/arm-01"))
        .send()
        .await
        .expect("GET /api/models/arm-01 failed");
    assert_eq!(get_resp.status(), StatusCode::OK);
    let got_meta: ModelMetadata = get_resp.json().await.expect("invalid model JSON");
    assert_eq!(got_meta, meta_1);

    // GET /api/models/:id (404)
    let missing_resp = client
        .get(format!("{base_url}/api/models/does-not-exist"))
        .send()
        .await
        .expect("GET missing model failed");
    assert_eq!(missing_resp.status(), StatusCode::NOT_FOUND);

    // GET /api/models/:id/urdf
    let urdf_resp = client
        .get(format!("{base_url}/api/models/arm-01/urdf"))
        .send()
        .await
        .expect("GET /api/models/arm-01/urdf failed");
    assert_eq!(urdf_resp.status(), StatusCode::OK);
    let ct = urdf_resp
        .headers()
        .get(reqwest::header::CONTENT_TYPE)
        .and_then(|v| v.to_str().ok())
        .unwrap_or("");
    assert!(
        ct.contains("xml"),
        "expected XML content-type for URDF, got: {ct}"
    );
    let urdf_body = urdf_resp.text().await.expect("failed to read urdf body");
    assert!(urdf_body.contains(r#"<robot name="Arm 01">"#));

    // GET /api/models/:id/urdf (404)
    let missing_urdf = client
        .get(format!("{base_url}/api/models/does-not-exist/urdf"))
        .send()
        .await
        .expect("GET missing urdf failed");
    assert_eq!(missing_urdf.status(), StatusCode::NOT_FOUND);

    // DELETE /api/models/:id -> 204 No Content
    let del_resp = client
        .delete(format!("{base_url}/api/models/arm-01"))
        .send()
        .await
        .expect("DELETE /api/models/arm-01 failed");
    assert_eq!(del_resp.status(), StatusCode::NO_CONTENT);

    // Subsequent GET returns 404
    let after_del = client
        .get(format!("{base_url}/api/models/arm-01"))
        .send()
        .await
        .expect("GET after delete failed");
    assert_eq!(after_del.status(), StatusCode::NOT_FOUND);

    // Deleting again returns 404
    let del_again = client
        .delete(format!("{base_url}/api/models/arm-01"))
        .send()
        .await
        .expect("second DELETE failed");
    assert_eq!(del_again.status(), StatusCode::NOT_FOUND);
}

#[tokio::test]
async fn serves_model_meshes_with_appropriate_content_types_and_blocks_traversal() {
    let data_dir = TempDir::new("campo_models_meshes");
    let storage = ModelStorage::new(&data_dir.path);
    seed_sample_model(&storage, "bot-1", "Bot 1");

    let base_url = spawn_server_with_config(AppConfig {
        static_dir: None,
        data_dir: data_dir.path.clone(),
    })
    .await;
    let client = reqwest::Client::new();

    let cases = [
        (
            "arm.stl",
            "model/stl",
            b"solid arm\nendsolid arm\n".as_slice(),
        ),
        ("visual/hand.obj", "model/obj", b"v 0 0 0\n".as_slice()),
        (
            "visual/body.dae",
            "model/vnd.collada+xml",
            b"<COLLADA></COLLADA>".as_slice(),
        ),
        (
            "visual/head.glb",
            "model/gltf-binary",
            b"glTF\x02\x00\x00\x00".as_slice(),
        ),
        (
            "visual/sensor.gltf",
            "model/gltf+json",
            br#"{"asset":{"version":"2.0"}}"#.as_slice(),
        ),
    ];

    for (mesh_path, expected_ct, expected_bytes) in cases {
        let resp = client
            .get(format!("{base_url}/api/models/bot-1/meshes/{mesh_path}"))
            .send()
            .await
            .expect("GET mesh failed");
        assert_eq!(
            resp.status(),
            StatusCode::OK,
            "mesh {mesh_path} should return 200"
        );
        let ct = resp
            .headers()
            .get(reqwest::header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok())
            .unwrap_or("");
        assert_eq!(ct, expected_ct, "unexpected content-type for {mesh_path}");
        let body = resp.bytes().await.expect("read mesh bytes");
        assert_eq!(body.as_ref(), expected_bytes);
    }

    // Nonexistent mesh -> 404
    let missing_mesh = client
        .get(format!("{base_url}/api/models/bot-1/meshes/missing.stl"))
        .send()
        .await
        .expect("GET missing mesh failed");
    assert_eq!(missing_mesh.status(), StatusCode::NOT_FOUND);

    // Path traversal attempts via percent-encoded sequences -> 400 or 404
    for bad in [
        "..%2Fmodel.urdf",
        "..%2F..%2Fetc%2Fpasswd",
        "visual%2F..%2F..%2Fmodel.urdf",
        "%2Fetc%2Fpasswd",
    ] {
        let resp = client
            .get(format!("{base_url}/api/models/bot-1/meshes/{bad}"))
            .send()
            .await
            .expect("GET traversal attempt failed");
        assert!(
            resp.status() == StatusCode::BAD_REQUEST || resp.status() == StatusCode::NOT_FOUND,
            "traversal path {bad} must be rejected with 400 or 404, got {}",
            resp.status()
        );
    }
}

#[tokio::test]
async fn models_api_coexists_with_spa_static_dir_and_reads_campo_data_dir_env() {
    let data_dir = TempDir::new("campo_models_env_data");
    let static_dir = TempDir::new("campo_models_env_static");
    fs::write(
        static_dir.path.join("index.html"),
        "<!doctype html><html><body>SPA</body></html>",
    )
    .expect("write index.html");

    let storage = ModelStorage::new(&data_dir.path);
    seed_sample_model(&storage, "env-bot", "Env Bot");

    std::env::set_var("CAMPO_DATA_DIR", &data_dir.path);
    std::env::set_var("CAMPO_STATIC_DIR", &static_dir.path);
    let app = campo_server::create_app().expect("create_app failed");
    std::env::remove_var("CAMPO_DATA_DIR");
    std::env::remove_var("CAMPO_STATIC_DIR");

    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind failed");
    let addr = listener.local_addr().expect("local_addr failed");
    tokio::spawn(async move {
        axum::serve(listener, app).await.expect("serve failed");
    });

    let base_url = format!("http://{addr}");

    // API works with CAMPO_DATA_DIR
    let resp = reqwest::get(format!("{base_url}/api/models/env-bot"))
        .await
        .expect("GET env-bot failed");
    assert_eq!(resp.status(), StatusCode::OK);
    let meta: ModelMetadata = resp.json().await.expect("parse meta");
    assert_eq!(meta.id, "env-bot");

    // Missing model returns 404 (not SPA index.html)
    let missing = reqwest::get(format!("{base_url}/api/models/missing"))
        .await
        .expect("GET missing failed");
    assert_eq!(missing.status(), StatusCode::NOT_FOUND);

    // SPA still works on root
    let root = reqwest::get(format!("{base_url}/"))
        .await
        .expect("GET / failed");
    assert_eq!(root.status(), StatusCode::OK);
    let html = root.text().await.expect("read html");
    assert!(html.contains("SPA"));
}
