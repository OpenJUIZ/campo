use std::path::PathBuf;

use crate::ModelStorageError;

const MAX_MODEL_ID_LEN: usize = 128;

/// Validates a model identifier so it cannot escape `<data_dir>/models/`.
///
/// Only non-empty ASCII `[A-Za-z0-9_-]` strings up to 128 bytes are permitted.
pub fn validate_model_id(id: &str) -> Result<(), ModelStorageError> {
    if id.is_empty()
        || id.len() > MAX_MODEL_ID_LEN
        || !id
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_')
    {
        return Err(ModelStorageError::InvalidModelId(id.to_string()));
    }
    Ok(())
}

/// Sanitizes a relative mesh path into clean normalized segments.
///
/// Rejects empty paths, absolute paths, path traversal (`..`), NUL bytes,
/// backslashes, trailing slashes, empty segments (`//`), and drive prefixes.
pub fn sanitize_relative_mesh_path(raw: &str) -> Result<PathBuf, ModelStorageError> {
    let parts = split_clean_relative_segments(raw)?;
    let mut path = PathBuf::new();
    for part in parts {
        path.push(part);
    }
    Ok(path)
}

fn split_clean_relative_segments(raw: &str) -> Result<Vec<&str>, ModelStorageError> {
    if raw.is_empty()
        || raw.contains('\0')
        || raw.contains('\\')
        || raw.starts_with('/')
        || raw.ends_with('/')
    {
        return Err(ModelStorageError::InvalidPath(raw.to_string()));
    }

    let mut parts: Vec<&str> = Vec::new();
    for segment in raw.split('/') {
        match segment {
            "" | ".." => return Err(ModelStorageError::InvalidPath(raw.to_string())),
            "." => continue,
            other => {
                if parts.is_empty() && other.contains(':') {
                    return Err(ModelStorageError::InvalidPath(raw.to_string()));
                }
                parts.push(other);
            }
        }
    }

    if parts.is_empty() {
        return Err(ModelStorageError::InvalidPath(raw.to_string()));
    }

    Ok(parts)
}

fn validate_package_name(pkg: &str) -> bool {
    !pkg.is_empty()
        && pkg != "."
        && pkg != ".."
        && !pkg.contains("..")
        && pkg
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-' || c == '.')
}

/// Resolves a URDF mesh URI (`package://<pkg>/<rel_path>`) or relative path
/// (`meshes/arm.stl`, `./meshes/arm.stl`, `arm.stl`, etc.) into a server URL
/// (`/api/models/<model_id>/meshes/<rel_path>`).
///
/// Rejects unsupported URI schemes, absolute paths, and path traversal (`..`).
pub fn resolve_mesh_url(model_id: &str, urdf_mesh_path: &str) -> Result<String, ModelStorageError> {
    validate_model_id(model_id)?;

    if urdf_mesh_path.is_empty() || urdf_mesh_path.contains('\0') || urdf_mesh_path.contains('\\') {
        return Err(ModelStorageError::InvalidPath(urdf_mesh_path.to_string()));
    }

    let relative_part = if let Some(rest) = urdf_mesh_path.strip_prefix("package://") {
        let Some((pkg, rel)) = rest.split_once('/') else {
            return Err(ModelStorageError::InvalidPath(urdf_mesh_path.to_string()));
        };
        if !validate_package_name(pkg) {
            return Err(ModelStorageError::InvalidPath(urdf_mesh_path.to_string()));
        }
        rel
    } else if urdf_mesh_path.contains("://") {
        return Err(ModelStorageError::InvalidPath(urdf_mesh_path.to_string()));
    } else {
        urdf_mesh_path
    };

    let mut segments = split_clean_relative_segments(relative_part)
        .map_err(|_| ModelStorageError::InvalidPath(urdf_mesh_path.to_string()))?;

    // Avoid redundant `/meshes/meshes/...` when URDF references `meshes/<file>`
    // or `package://<pkg>/meshes/<file>`.
    if segments.len() > 1 && segments[0] == "meshes" {
        segments.remove(0);
    }

    let joined = segments.join("/");
    Ok(format!("/api/models/{model_id}/meshes/{joined}"))
}
