use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use sim_urdf::{
    resolve_mesh_url, sanitize_relative_mesh_path, validate_model_id, InitialPose, MeshFile,
    ModelStorage, ModelStorageError, NewModel,
};

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDataDir {
    path: PathBuf,
}

impl TempDataDir {
    fn new() -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let path =
            std::env::temp_dir().join(format!("campo_sim_urdf_test_{}_{}", std::process::id(), n));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("failed to create temp data dir");
        Self { path }
    }
}

impl Drop for TempDataDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn sample_model(id: &str, name: &str) -> NewModel {
    NewModel {
        id: id.to_string(),
        name: name.to_string(),
        urdf: format!(r#"<robot name="{name}"><link name="base_link"/></robot>"#),
        meshes: vec![
            MeshFile {
                relative_path: PathBuf::from("arm.stl"),
                bytes: b"solid arm\nendsolid arm\n".to_vec(),
            },
            MeshFile {
                relative_path: PathBuf::from("visual/gripper.obj"),
                bytes: b"v 0 0 0\n".to_vec(),
            },
        ],
        description: Some("Test robot".to_string()),
        thumbnail: None,
        initial_pose: Some(InitialPose {
            position: [0.0, 0.5, 0.0],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }),
    }
}

#[test]
fn save_get_list_and_delete_model_lifecycle() {
    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);

    // Empty storage returns an empty list (even before models/ directory exists)
    let empty = storage.list_models().expect("list on empty should succeed");
    assert!(empty.is_empty());

    // Save two models
    let meta_b = storage
        .save_model(&sample_model("robot-b", "Robot B"))
        .expect("save robot-b failed");
    let meta_a = storage
        .save_model(&sample_model("robot-a", "Robot A"))
        .expect("save robot-a failed");

    assert_eq!(meta_a.id, "robot-a");
    assert_eq!(meta_a.name, "Robot A");
    assert!(
        meta_a.created_at.ends_with('Z') && meta_a.created_at.contains('T'),
        "created_at should be RFC3339 UTC: {}",
        meta_a.created_at
    );

    // Verify expected directory layout: <data_dir>/models/<id>/{model.urdf, meta.json, meshes/...}
    let model_a_dir = dir.path.join("models").join("robot-a");
    assert!(model_a_dir.join("model.urdf").is_file());
    assert!(model_a_dir.join("meta.json").is_file());
    assert!(model_a_dir.join("meshes").join("arm.stl").is_file());
    assert!(model_a_dir
        .join("meshes")
        .join("visual")
        .join("gripper.obj")
        .is_file());

    // Get metadata and URDF
    let fetched = storage
        .get_model("robot-a")
        .expect("get_model robot-a failed");
    assert_eq!(fetched, meta_a);

    let urdf = storage.get_urdf("robot-a").expect("get_urdf failed");
    assert!(urdf.contains(r#"<robot name="Robot A">"#));

    // List models sorted deterministically by id
    let listed = storage.list_models().expect("list_models failed");
    assert_eq!(listed, vec![meta_a.clone(), meta_b.clone()]);

    // Delete robot-a
    storage.delete_model("robot-a").expect("delete failed");
    assert!(!model_a_dir.exists());

    // Subsequent get / urdf / delete returns NotFound
    assert!(matches!(
        storage.get_model("robot-a"),
        Err(ModelStorageError::NotFound(_))
    ));
    assert!(matches!(
        storage.get_urdf("robot-a"),
        Err(ModelStorageError::NotFound(_))
    ));
    assert!(matches!(
        storage.delete_model("robot-a"),
        Err(ModelStorageError::NotFound(_))
    ));

    // Only robot-b remains
    let listed_after = storage.list_models().expect("list_models after delete");
    assert_eq!(listed_after, vec![meta_b]);
}

#[test]
fn save_model_rejects_invalid_id_name_or_mesh_path_without_partial_writes() {
    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);

    let mut bad_id = sample_model("../escape", "Bad");
    assert!(matches!(
        storage.save_model(&bad_id),
        Err(ModelStorageError::InvalidModelId(_))
    ));

    bad_id.id = "valid-id".to_string();
    bad_id.name = "   ".to_string();
    assert!(matches!(
        storage.save_model(&bad_id),
        Err(ModelStorageError::InvalidModelName(_))
    ));

    let bad_mesh = NewModel {
        id: "unsafe-mesh-model".to_string(),
        name: "Unsafe".to_string(),
        urdf: "<robot name=\"x\"/>".to_string(),
        meshes: vec![MeshFile {
            relative_path: PathBuf::from("../model.urdf"),
            bytes: b"pwn".to_vec(),
        }],
        description: None,
        thumbnail: None,
        initial_pose: None,
    };
    assert!(matches!(
        storage.save_model(&bad_mesh),
        Err(ModelStorageError::InvalidPath(_))
    ));
    assert!(
        !dir.path.join("models").join("unsafe-mesh-model").exists(),
        "partial directory should not be created when mesh validation fails"
    );
}

#[test]
fn resolve_mesh_path_returns_existing_file_and_rejects_traversal() {
    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);
    storage
        .save_model(&sample_model("arm_1", "Arm 1"))
        .expect("save failed");

    let arm_path = storage
        .resolve_mesh_path("arm_1", "arm.stl")
        .expect("should resolve arm.stl");
    assert_eq!(
        fs::read(&arm_path).expect("read arm.stl"),
        b"solid arm\nendsolid arm\n"
    );

    let nested_path = storage
        .resolve_mesh_path("arm_1", "visual/gripper.obj")
        .expect("should resolve nested mesh");
    assert_eq!(
        fs::read(&nested_path).expect("read gripper.obj"),
        b"v 0 0 0\n"
    );

    // Nonexistent mesh returns NotFound
    assert!(matches!(
        storage.resolve_mesh_path("arm_1", "missing.stl"),
        Err(ModelStorageError::NotFound(_))
    ));

    // Directory path (not a file) returns NotFound or InvalidPath
    assert!(storage.resolve_mesh_path("arm_1", "visual").is_err());

    // Traversal attempts are rejected with InvalidPath
    for bad in [
        "../model.urdf",
        "../../etc/passwd",
        "visual/../../model.urdf",
        "/etc/passwd",
        "..\\model.urdf",
        "arm.stl\0.txt",
        "",
        ".",
        "visual/",
    ] {
        assert!(
            matches!(
                storage.resolve_mesh_path("arm_1", bad),
                Err(ModelStorageError::InvalidPath(_))
            ),
            "expected InvalidPath for {bad:?}"
        );
    }

    // Invalid model_id is rejected
    assert!(matches!(
        storage.resolve_mesh_path("../arm_1", "arm.stl"),
        Err(ModelStorageError::InvalidModelId(_))
    ));
}

#[cfg(unix)]
#[test]
fn resolve_mesh_path_rejects_symlink_escaping_meshes_dir() {
    use std::os::unix::fs::symlink;

    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);
    storage
        .save_model(&sample_model("sym_model", "Sym"))
        .expect("save failed");

    let secret = dir.path.join("secret.txt");
    fs::write(&secret, b"top-secret").expect("write secret");

    let link_path = dir
        .path
        .join("models")
        .join("sym_model")
        .join("meshes")
        .join("escape.stl");
    symlink(&secret, &link_path).expect("create symlink");

    let err = storage.resolve_mesh_path("sym_model", "escape.stl");
    assert!(
        matches!(err, Err(ModelStorageError::InvalidPath(_))),
        "expected InvalidPath for escaping symlink, got: {err:?}"
    );
}

#[test]
fn resolve_mesh_url_handles_package_and_relative_paths() {
    assert_eq!(
        resolve_mesh_url("robot-1", "package://my_robot/meshes/arm.stl").unwrap(),
        "/api/models/robot-1/meshes/arm.stl"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "package://my_robot/meshes/visual/arm.dae").unwrap(),
        "/api/models/robot-1/meshes/visual/arm.dae"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "package://my_robot/visual/arm.obj").unwrap(),
        "/api/models/robot-1/meshes/visual/arm.obj"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "package://my_robot/arm.glb").unwrap(),
        "/api/models/robot-1/meshes/arm.glb"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "meshes/arm.stl").unwrap(),
        "/api/models/robot-1/meshes/arm.stl"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "./meshes/arm.stl").unwrap(),
        "/api/models/robot-1/meshes/arm.stl"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "./meshes/visual/link1.gltf").unwrap(),
        "/api/models/robot-1/meshes/visual/link1.gltf"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "arm.stl").unwrap(),
        "/api/models/robot-1/meshes/arm.stl"
    );
    assert_eq!(
        resolve_mesh_url("robot-1", "./visual/arm.stl").unwrap(),
        "/api/models/robot-1/meshes/visual/arm.stl"
    );
}

#[test]
fn resolve_mesh_url_rejects_unsafe_and_malformed_inputs() {
    let invalid_paths = [
        "",
        ".",
        "./",
        "..",
        "../secret.stl",
        "meshes/../secret.stl",
        "meshes/../../etc/passwd",
        "/etc/passwd",
        "file:///etc/passwd",
        "http://example.com/arm.stl",
        "https://example.com/arm.stl",
        "package://",
        "package://pkg",
        "package://pkg/",
        "package:///arm.stl",
        "package://../arm.stl",
        "package://pkg/../secret.stl",
        "package://pkg/meshes/../../secret.stl",
        "package://pkg/meshes/",
        "meshes/",
        "meshes\\arm.stl",
        "arm.stl\0.png",
        "meshes//arm.stl",
    ];

    for raw in invalid_paths {
        assert!(
            matches!(
                resolve_mesh_url("robot-1", raw),
                Err(ModelStorageError::InvalidPath(_))
            ),
            "expected InvalidPath for {raw:?}"
        );
    }

    assert!(matches!(
        resolve_mesh_url("../evil", "meshes/arm.stl"),
        Err(ModelStorageError::InvalidModelId(_))
    ));
}

#[test]
fn validate_model_id_and_sanitize_relative_mesh_path_behave_correctly() {
    assert!(validate_model_id("robot_01-alpha").is_ok());
    assert!(validate_model_id("").is_err());
    assert!(validate_model_id(".").is_err());
    assert!(validate_model_id("..").is_err());
    assert!(validate_model_id("a/b").is_err());
    assert!(validate_model_id("a\\b").is_err());
    assert!(validate_model_id("has space").is_err());

    assert_eq!(
        sanitize_relative_mesh_path("./visual/arm.stl").unwrap(),
        PathBuf::from("visual/arm.stl")
    );
    assert!(sanitize_relative_mesh_path("../arm.stl").is_err());
}
