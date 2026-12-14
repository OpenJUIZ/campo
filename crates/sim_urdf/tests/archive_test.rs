use std::fs;
use std::io::{Cursor, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use sim_urdf::{
    extract_model_zip, extract_model_zip_with_limits, GeometryInfo, ModelStorage,
    ModelStorageError, NewModel, ZipExtractLimits,
};
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipWriter};

static COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDataDir {
    path: PathBuf,
}

impl TempDataDir {
    fn new() -> Self {
        let n = COUNTER.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "campo_sim_urdf_archive_test_{}_{}",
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

const SIMPLE_MESH_URDF: &str = r#"<?xml version="1.0"?>
<robot name="zip_bot">
  <link name="base">
    <visual>
      <geometry>
        <mesh filename="package://zip_bot/meshes/arm.stl"/>
      </geometry>
    </visual>
    <visual>
      <geometry>
        <mesh filename="meshes/visual/hand.obj"/>
      </geometry>
    </visual>
  </link>
</robot>
"#;

#[test]
fn extracts_flat_zip_with_urdf_and_meshes() {
    let zip_bytes = build_zip(&[
        ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("meshes/arm.stl", b"solid arm\nendsolid arm\n"),
        ("meshes/visual/hand.obj", b"v 0 0 0\n"),
    ]);

    let extracted = extract_model_zip(&zip_bytes).expect("extract_model_zip should succeed");
    assert_eq!(extracted.urdf_filename, "robot.urdf");
    assert!(extracted.urdf.contains(r#"<robot name="zip_bot">"#));
    assert_eq!(extracted.meshes.len(), 2);

    let mesh_paths: Vec<PathBuf> = extracted
        .meshes
        .iter()
        .map(|m| m.relative_path.clone())
        .collect();
    assert!(mesh_paths.contains(&PathBuf::from("arm.stl")));
    assert!(mesh_paths.contains(&PathBuf::from("visual/hand.obj")));
}

#[test]
fn strips_common_root_folder_and_ignores_macos_metadata() {
    let zip_bytes = build_zip(&[
        ("my_robot/urdf/robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("my_robot/meshes/arm.stl", b"solid arm\nendsolid arm\n"),
        ("my_robot/meshes/visual/hand.obj", b"v 0 0 0\n"),
        ("__MACOSX/my_robot/urdf/._robot.urdf", b"apple double"),
        ("__MACOSX/my_robot/meshes/._arm.stl", b"apple double"),
        ("my_robot/.DS_Store", b"ds store"),
        ("my_robot/meshes/Thumbs.db", b"thumbs"),
    ]);

    let extracted = extract_model_zip(&zip_bytes).expect("extract should ignore macOS artifacts");
    assert_eq!(extracted.urdf_filename, "robot.urdf");
    assert_eq!(extracted.meshes.len(), 2);

    // Save extracted archive to storage and verify resolved URLs match saved mesh files
    let dir = TempDataDir::new();
    let storage = ModelStorage::new(&dir.path);
    storage
        .save_model(&NewModel {
            id: "zip-bot-1".to_string(),
            name: "Zip Bot".to_string(),
            urdf: extracted.urdf,
            meshes: extracted.meshes,
            description: None,
            thumbnail: None,
            initial_pose: None,
        })
        .expect("save_model failed");

    let structure = storage
        .get_model_structure("zip-bot-1")
        .expect("get_model_structure failed");
    for vis in &structure.links[0].visuals {
        if let GeometryInfo::Mesh { url, .. } = &vis.geometry {
            let rel = url
                .strip_prefix("/api/models/zip-bot-1/meshes/")
                .expect("url prefix should match");
            let resolved = storage
                .resolve_mesh_path("zip-bot-1", rel)
                .expect("mesh should exist in storage");
            assert!(resolved.is_file());
        } else {
            panic!("expected mesh geometry");
        }
    }
}

#[test]
fn rejects_corrupt_zip_missing_urdf_multiple_urdf_and_non_utf8_urdf() {
    // Not a zip
    assert!(matches!(
        extract_model_zip(b"definitely not a zip"),
        Err(ModelStorageError::InvalidArchive(_))
    ));

    // No .urdf file
    let no_urdf = build_zip(&[("meshes/arm.stl", b"solid arm")]);
    assert!(matches!(
        extract_model_zip(&no_urdf),
        Err(ModelStorageError::InvalidArchive(_))
    ));

    // Multiple .urdf files
    let two_urdfs = build_zip(&[
        ("a.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("b.urdf", SIMPLE_MESH_URDF.as_bytes()),
    ]);
    assert!(matches!(
        extract_model_zip(&two_urdfs),
        Err(ModelStorageError::InvalidArchive(_))
    ));

    // Non-UTF8 .urdf
    let bad_utf8 = build_zip(&[("robot.urdf", &[0xff, 0xfe, 0x00, 0x80])]);
    assert!(matches!(
        extract_model_zip(&bad_utf8),
        Err(ModelStorageError::InvalidArchive(_))
    ));
}

#[test]
fn rejects_path_traversal_absolute_paths_and_backslashes_in_zip() {
    type ZipEntry<'a> = (&'a str, &'a [u8]);
    let cases: &[(&str, &[ZipEntry<'_>])] = &[
        (
            "dot-dot traversal",
            &[
                ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
                ("../escape.stl", b"evil"),
            ],
        ),
        (
            "nested dot-dot traversal",
            &[
                ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
                ("meshes/../../escape.stl", b"evil"),
            ],
        ),
        (
            "absolute path",
            &[
                ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
                ("/etc/passwd", b"evil"),
            ],
        ),
        (
            "backslash path",
            &[
                ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
                ("meshes\\..\\escape.stl", b"evil"),
            ],
        ),
    ];

    for (label, entries) in cases {
        let zip_bytes = build_zip(entries);
        let res = extract_model_zip(&zip_bytes);
        assert!(
            matches!(res, Err(ModelStorageError::InvalidArchive(_))),
            "expected InvalidArchive for {label}, got: {res:?}"
        );
    }
}

#[test]
fn enforces_zip_bomb_entry_count_and_size_limits() {
    // Entry count limit exceeded
    let many_entries = build_zip(&[
        ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("meshes/a.stl", b"a"),
        ("meshes/b.stl", b"b"),
        ("meshes/c.stl", b"c"),
    ]);
    let res = extract_model_zip_with_limits(
        &many_entries,
        ZipExtractLimits {
            max_entries: 3,
            max_single_file_bytes: 1024 * 1024,
            max_total_bytes: 1024 * 1024,
        },
    );
    assert!(matches!(res, Err(ModelStorageError::InvalidArchive(_))));

    // Single file decompressed size exceeded (highly compressible zero payload)
    let big_zero_file = vec![0u8; 64 * 1024];
    let single_bomb = build_zip(&[
        ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("meshes/bomb.stl", &big_zero_file),
    ]);
    let res = extract_model_zip_with_limits(
        &single_bomb,
        ZipExtractLimits {
            max_entries: 16,
            max_single_file_bytes: 8 * 1024,
            max_total_bytes: 1024 * 1024,
        },
    );
    assert!(matches!(res, Err(ModelStorageError::InvalidArchive(_))));

    // Total decompressed size exceeded across multiple files
    let chunk = vec![b'A'; 4096];
    let total_bomb = build_zip(&[
        ("robot.urdf", SIMPLE_MESH_URDF.as_bytes()),
        ("meshes/p1.stl", &chunk),
        ("meshes/p2.stl", &chunk),
        ("meshes/p3.stl", &chunk),
    ]);
    let res = extract_model_zip_with_limits(
        &total_bomb,
        ZipExtractLimits {
            max_entries: 16,
            max_single_file_bytes: 8 * 1024,
            max_total_bytes: 10 * 1024,
        },
    );
    assert!(matches!(res, Err(ModelStorageError::InvalidArchive(_))));
}
