use std::collections::HashSet;
use std::io::{Cursor, Read};
use std::path::PathBuf;

use zip::ZipArchive;

use crate::path::sanitize_relative_mesh_path;
use crate::{MeshFile, ModelStorageError};

/// Resource limits for safely extracting uploaded ZIP archives (Zip Bomb protection).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ZipExtractLimits {
    /// Maximum number of entries allowed inside the archive.
    pub max_entries: usize,
    /// Maximum decompressed size (in bytes) of any single file entry.
    pub max_single_file_bytes: u64,
    /// Maximum total decompressed size (in bytes) across all extracted files.
    pub max_total_bytes: u64,
}

impl Default for ZipExtractLimits {
    fn default() -> Self {
        Self {
            max_entries: 512,
            max_single_file_bytes: 50 * 1024 * 1024, // 50 MiB
            max_total_bytes: 100 * 1024 * 1024,      // 100 MiB
        }
    }
}

/// Validated contents extracted from a model ZIP archive.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExtractedModelArchive {
    /// Basename of the detected `.urdf` file (e.g., `robot.urdf`).
    pub urdf_filename: String,
    /// UTF-8 XML content of the detected `.urdf` file.
    pub urdf: String,
    /// Extracted mesh and asset files normalized relative to the model's `meshes/` directory.
    pub meshes: Vec<MeshFile>,
}

/// Extracts and validates a URDF + meshes ZIP archive using [`ZipExtractLimits::default`].
pub fn extract_model_zip(bytes: &[u8]) -> Result<ExtractedModelArchive, ModelStorageError> {
    extract_model_zip_with_limits(bytes, ZipExtractLimits::default())
}

/// Extracts and validates a URDF + meshes ZIP archive with explicit resource limits.
pub fn extract_model_zip_with_limits(
    bytes: &[u8],
    limits: ZipExtractLimits,
) -> Result<ExtractedModelArchive, ModelStorageError> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))
        .map_err(|e| ModelStorageError::InvalidArchive(format!("invalid ZIP archive: {e}")))?;

    if archive.len() > limits.max_entries {
        return Err(ModelStorageError::InvalidArchive(format!(
            "archive contains too many entries ({}, max {})",
            archive.len(),
            limits.max_entries
        )));
    }

    let mut raw_files: Vec<(Vec<String>, Vec<u8>)> = Vec::new();
    let mut total_bytes: u64 = 0;

    for idx in 0..archive.len() {
        let entry = archive.by_index(idx).map_err(|e| {
            ModelStorageError::InvalidArchive(format!("failed to read zip entry {idx}: {e}"))
        })?;

        let raw_name = entry
            .name()
            .map_err(|e| {
                ModelStorageError::InvalidArchive(format!(
                    "invalid zip entry name at index {idx}: {e}"
                ))
            })?
            .into_owned();
        let is_dir = entry.is_dir() || raw_name.ends_with('/');

        // Reject symbolic links (Unix mode S_IFLNK = 0o120000)
        if let Some(mode) = entry.unix_mode() {
            if (mode & 0o170_000) == 0o120_000 {
                return Err(ModelStorageError::InvalidArchive(format!(
                    "symbolic links are not allowed in archive: {raw_name}"
                )));
            }
        }

        let segments = validate_zip_entry_path(&raw_name, is_dir)?;

        if is_dir || should_ignore_entry(&segments) {
            continue;
        }

        let remaining_total = limits.max_total_bytes.saturating_sub(total_bytes);
        let allowed_for_file = limits.max_single_file_bytes.min(remaining_total);

        if entry.size() > allowed_for_file {
            return Err(ModelStorageError::InvalidArchive(format!(
                "archive entry exceeds decompressed size limit: {raw_name}"
            )));
        }

        let mut buf = Vec::new();
        let mut limited = entry.take(allowed_for_file.saturating_add(1));
        limited.read_to_end(&mut buf).map_err(|e| {
            ModelStorageError::InvalidArchive(format!("failed to extract entry {raw_name}: {e}"))
        })?;

        if (buf.len() as u64) > allowed_for_file {
            return Err(ModelStorageError::InvalidArchive(format!(
                "archive entry exceeds decompressed size limit: {raw_name}"
            )));
        }

        total_bytes = total_bytes.saturating_add(buf.len() as u64);
        raw_files.push((segments, buf));
    }

    // Strip a single shared top-level wrapper folder (e.g. `my_robot/...`) if all files live under it.
    strip_common_root_dir(&mut raw_files);

    let mut urdf_candidates: Vec<(String, Vec<u8>)> = Vec::new();
    let mut mesh_entries: Vec<(Vec<String>, Vec<u8>)> = Vec::new();

    for (segments, data) in raw_files {
        let filename = segments
            .last()
            .cloned()
            .ok_or_else(|| ModelStorageError::InvalidArchive("empty entry path".to_string()))?;

        if is_urdf_filename(&filename) {
            urdf_candidates.push((filename, data));
        } else {
            mesh_entries.push((segments, data));
        }
    }

    if urdf_candidates.is_empty() {
        return Err(ModelStorageError::InvalidArchive(
            "archive does not contain a .urdf file".to_string(),
        ));
    }
    if urdf_candidates.len() > 1 {
        return Err(ModelStorageError::InvalidArchive(format!(
            "archive contains multiple .urdf files ({})",
            urdf_candidates.len()
        )));
    }

    let (urdf_filename, urdf_bytes) = urdf_candidates.remove(0);
    let urdf = String::from_utf8(urdf_bytes).map_err(|e| {
        ModelStorageError::InvalidArchive(format!(
            "URDF file {urdf_filename} is not valid UTF-8: {e}"
        ))
    })?;

    let mut seen_paths: HashSet<PathBuf> = HashSet::with_capacity(mesh_entries.len());
    let mut meshes: Vec<MeshFile> = Vec::with_capacity(mesh_entries.len());

    for (mut segments, data) in mesh_entries {
        if segments.len() > 1 && segments[0] == "meshes" {
            segments.remove(0);
        }
        let joined = segments.join("/");
        let clean_rel = sanitize_relative_mesh_path(&joined).map_err(|_| {
            ModelStorageError::InvalidArchive(format!("invalid mesh path in archive: {joined}"))
        })?;
        if !seen_paths.insert(clean_rel.clone()) {
            return Err(ModelStorageError::InvalidArchive(format!(
                "duplicate mesh path in archive: {}",
                clean_rel.display()
            )));
        }
        meshes.push(MeshFile {
            relative_path: clean_rel,
            bytes: data,
        });
    }

    Ok(ExtractedModelArchive {
        urdf_filename,
        urdf,
        meshes,
    })
}

fn validate_zip_entry_path(raw: &str, is_dir: bool) -> Result<Vec<String>, ModelStorageError> {
    if raw.is_empty() || raw.contains('\0') || raw.contains('\\') || raw.starts_with('/') {
        return Err(ModelStorageError::InvalidArchive(format!(
            "unsafe entry path in archive: {raw}"
        )));
    }

    let trimmed = if is_dir {
        raw.trim_end_matches('/')
    } else {
        raw
    };

    if trimmed.is_empty() {
        if is_dir {
            return Ok(Vec::new());
        }
        return Err(ModelStorageError::InvalidArchive(format!(
            "empty entry path in archive: {raw}"
        )));
    }

    let mut segments = Vec::new();
    for part in trimmed.split('/') {
        match part {
            "" | ".." => {
                return Err(ModelStorageError::InvalidArchive(format!(
                    "unsafe entry path in archive: {raw}"
                )));
            }
            "." => continue,
            other => {
                if segments.is_empty() && other.contains(':') {
                    return Err(ModelStorageError::InvalidArchive(format!(
                        "unsafe drive prefix in archive path: {raw}"
                    )));
                }
                segments.push(other.to_string());
            }
        }
    }

    if !is_dir && segments.is_empty() {
        return Err(ModelStorageError::InvalidArchive(format!(
            "invalid file entry path in archive: {raw}"
        )));
    }

    Ok(segments)
}

fn should_ignore_entry(segments: &[String]) -> bool {
    if segments.is_empty() {
        return true;
    }
    if segments[0] == "__MACOSX" {
        return true;
    }
    if let Some(last) = segments.last() {
        if last == ".DS_Store" || last == "Thumbs.db" || last.starts_with("._") {
            return true;
        }
    }
    false
}

fn strip_common_root_dir(files: &mut [(Vec<String>, Vec<u8>)]) {
    let Some((first_segments, _)) = files.first() else {
        return;
    };
    if first_segments.len() < 2 {
        return;
    }
    let common_root = first_segments[0].clone();
    let all_share_root = files
        .iter()
        .all(|(segs, _)| segs.len() >= 2 && segs[0] == common_root);

    if all_share_root {
        for (segs, _) in files.iter_mut() {
            segs.remove(0);
        }
    }
}

fn is_urdf_filename(name: &str) -> bool {
    name.rsplit_once('.')
        .is_some_and(|(_, ext)| ext.eq_ignore_ascii_case("urdf"))
}
