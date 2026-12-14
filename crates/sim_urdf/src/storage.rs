use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::path::{sanitize_relative_mesh_path, validate_model_id};
use crate::ModelStorageError;

/// Optional initial pose stored in `meta.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct InitialPose {
    pub position: [f64; 3],
    pub rotation: [f64; 4],
}

/// Persistent metadata stored in `<data_dir>/models/<model_id>/meta.json`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelMetadata {
    pub id: String,
    pub name: String,
    pub created_at: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thumbnail: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub initial_pose: Option<InitialPose>,
}

/// A mesh file to be saved under `<data_dir>/models/<model_id>/meshes/`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MeshFile {
    pub relative_path: PathBuf,
    pub bytes: Vec<u8>,
}

/// Input payload for saving a model into storage.
#[derive(Debug, Clone)]
pub struct NewModel {
    pub id: String,
    pub name: String,
    pub urdf: String,
    pub meshes: Vec<MeshFile>,
    pub description: Option<String>,
    pub thumbnail: Option<String>,
    pub initial_pose: Option<InitialPose>,
}

/// Manages persistent URDF models under `<data_dir>/models/<model_id>/`.
#[derive(Debug, Clone)]
pub struct ModelStorage {
    data_dir: PathBuf,
}

impl ModelStorage {
    pub fn new(data_dir: impl Into<PathBuf>) -> Self {
        Self {
            data_dir: data_dir.into(),
        }
    }

    pub fn data_dir(&self) -> &Path {
        &self.data_dir
    }

    pub fn models_dir(&self) -> PathBuf {
        self.data_dir.join("models")
    }

    fn model_dir(&self, id: &str) -> PathBuf {
        self.models_dir().join(id)
    }

    /// Saves a model (`model.urdf`, `meshes/...`, `meta.json`) under `<data_dir>/models/<id>/`.
    pub fn save_model(&self, input: &NewModel) -> Result<ModelMetadata, ModelStorageError> {
        validate_model_id(&input.id)?;

        let trimmed_name = input.name.trim();
        if trimmed_name.is_empty() {
            return Err(ModelStorageError::InvalidModelName(input.name.clone()));
        }

        // Validate all mesh paths before touching the filesystem to avoid partial writes.
        let mut sanitized_meshes = Vec::with_capacity(input.meshes.len());
        for mesh in &input.meshes {
            let raw = mesh.relative_path.to_str().ok_or_else(|| {
                ModelStorageError::InvalidPath(mesh.relative_path.display().to_string())
            })?;
            let clean = sanitize_relative_mesh_path(raw)?;
            sanitized_meshes.push((clean, &mesh.bytes));
        }

        let model_dir = self.model_dir(&input.id);
        let meshes_dir = model_dir.join("meshes");
        fs::create_dir_all(&meshes_dir)?;

        fs::write(model_dir.join("model.urdf"), input.urdf.as_bytes())?;

        for (rel_path, bytes) in sanitized_meshes {
            let dest = meshes_dir.join(rel_path);
            if let Some(parent) = dest.parent() {
                fs::create_dir_all(parent)?;
            }
            fs::write(dest, bytes)?;
        }

        let metadata = ModelMetadata {
            id: input.id.clone(),
            name: trimmed_name.to_string(),
            created_at: now_rfc3339_utc(),
            description: input.description.clone(),
            thumbnail: input.thumbnail.clone(),
            initial_pose: input.initial_pose.clone(),
        };
        let meta_json = serde_json::to_string_pretty(&metadata)?;
        fs::write(model_dir.join("meta.json"), meta_json)?;

        Ok(metadata)
    }

    /// Lists all saved models sorted deterministically by `id`.
    pub fn list_models(&self) -> Result<Vec<ModelMetadata>, ModelStorageError> {
        let models_dir = self.models_dir();
        let entries = match fs::read_dir(&models_dir) {
            Ok(entries) => entries,
            Err(e) if e.kind() == ErrorKind::NotFound => return Ok(Vec::new()),
            Err(e) => return Err(ModelStorageError::Io(e)),
        };

        let mut models = Vec::new();
        for entry in entries {
            let entry = entry?;
            let path = entry.path();
            if !path.is_dir() {
                continue;
            }
            let meta_path = path.join("meta.json");
            if !meta_path.is_file() {
                continue;
            }
            let content = fs::read_to_string(meta_path)?;
            let meta: ModelMetadata = serde_json::from_str(&content)?;
            models.push(meta);
        }

        models.sort_by(|a, b| a.id.cmp(&b.id));
        Ok(models)
    }

    /// Reads `meta.json` for the specified model ID.
    pub fn get_model(&self, id: &str) -> Result<ModelMetadata, ModelStorageError> {
        validate_model_id(id)?;
        let meta_path = self.model_dir(id).join("meta.json");
        let content = fs::read_to_string(&meta_path).map_err(|e| match e.kind() {
            ErrorKind::NotFound => ModelStorageError::NotFound(id.to_string()),
            _ => ModelStorageError::Io(e),
        })?;
        let meta: ModelMetadata = serde_json::from_str(&content)?;
        Ok(meta)
    }

    /// Reads raw `model.urdf` XML for the specified model ID.
    pub fn get_urdf(&self, id: &str) -> Result<String, ModelStorageError> {
        validate_model_id(id)?;
        let urdf_path = self.model_dir(id).join("model.urdf");
        fs::read_to_string(&urdf_path).map_err(|e| match e.kind() {
            ErrorKind::NotFound => ModelStorageError::NotFound(id.to_string()),
            _ => ModelStorageError::Io(e),
        })
    }

    /// Reads and parses `model.urdf` into a [`ModelStructure`] with resolved mesh URLs.
    pub fn get_model_structure(
        &self,
        id: &str,
    ) -> Result<crate::ModelStructure, ModelStorageError> {
        let urdf = self.get_urdf(id)?;
        crate::parse_urdf(&urdf, id)
    }

    /// Deletes `<data_dir>/models/<id>/` and all its contents.
    pub fn delete_model(&self, id: &str) -> Result<(), ModelStorageError> {
        validate_model_id(id)?;
        let model_dir = self.model_dir(id);
        if !model_dir.is_dir() {
            return Err(ModelStorageError::NotFound(id.to_string()));
        }
        fs::remove_dir_all(model_dir)?;
        Ok(())
    }

    /// Safely resolves a relative path inside `<data_dir>/models/<id>/meshes/`.
    ///
    /// Rejects path traversal attempts and symlinks escaping `meshes/`.
    pub fn resolve_mesh_path(
        &self,
        id: &str,
        rel_path: &str,
    ) -> Result<PathBuf, ModelStorageError> {
        validate_model_id(id)?;
        let clean_rel = sanitize_relative_mesh_path(rel_path)?;

        let meshes_dir = self.model_dir(id).join("meshes");
        let canonical_meshes_dir = fs::canonicalize(&meshes_dir).map_err(|e| match e.kind() {
            ErrorKind::NotFound => ModelStorageError::NotFound(format!("{id}/{rel_path}")),
            _ => ModelStorageError::Io(e),
        })?;

        let candidate = meshes_dir.join(&clean_rel);
        let canonical_candidate = fs::canonicalize(&candidate).map_err(|e| match e.kind() {
            ErrorKind::NotFound => ModelStorageError::NotFound(format!("{id}/{rel_path}")),
            _ => ModelStorageError::Io(e),
        })?;

        if !canonical_candidate.starts_with(&canonical_meshes_dir) {
            return Err(ModelStorageError::InvalidPath(rel_path.to_string()));
        }

        if !canonical_candidate.is_file() {
            return Err(ModelStorageError::NotFound(format!("{id}/{rel_path}")));
        }

        Ok(canonical_candidate)
    }
}

fn now_rfc3339_utc() -> String {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_secs();
    format_unix_secs_rfc3339(secs)
}

fn format_unix_secs_rfc3339(secs: u64) -> String {
    let days = (secs / 86_400) as i64;
    let rem = secs % 86_400;
    let hour = rem / 3_600;
    let minute = (rem % 3_600) / 60;
    let second = rem % 60;

    // Howard Hinnant's civil_from_days algorithm (proleptic Gregorian calendar).
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = if m <= 2 { y + 1 } else { y };

    format!("{year:04}-{m:02}-{d:02}T{hour:02}:{minute:02}:{second:02}Z")
}

#[cfg(test)]
mod tests {
    use super::format_unix_secs_rfc3339;

    #[test]
    fn formats_known_unix_timestamps_as_rfc3339_utc() {
        assert_eq!(format_unix_secs_rfc3339(0), "1970-01-01T00:00:00Z");
        assert_eq!(
            format_unix_secs_rfc3339(1_700_000_000),
            "2023-11-14T22:13:20Z"
        );
    }
}
