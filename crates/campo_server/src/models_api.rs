use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

use axum::extract::{DefaultBodyLimit, Multipart, Path as AxumPath, State};
use axum::http::{header, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use serde::Serialize;
use sim_urdf::{
    extract_model_zip, parse_urdf, validate_model_id, validate_urdf, MeshFile, ModelMetadata,
    ModelStorageError, ModelStructure, NewModel,
};

use crate::AppState;

/// Maximum request body size for model uploads (50 MiB).
const MAX_UPLOAD_BYTES: usize = 50 * 1024 * 1024;

static AUTO_ID_COUNTER: AtomicU64 = AtomicU64::new(0);

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

struct ApiError {
    status: StatusCode,
    message: String,
}

impl ApiError {
    fn bad_request(message: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            message: message.into(),
        }
    }

    fn internal(message: impl Into<String>) -> Self {
        Self {
            status: StatusCode::INTERNAL_SERVER_ERROR,
            message: message.into(),
        }
    }
}

impl From<ModelStorageError> for ApiError {
    fn from(err: ModelStorageError) -> Self {
        let status = match err {
            ModelStorageError::InvalidModelId(_)
            | ModelStorageError::InvalidModelName(_)
            | ModelStorageError::InvalidPath(_)
            | ModelStorageError::InvalidUrdf(_)
            | ModelStorageError::InvalidArchive(_) => StatusCode::BAD_REQUEST,
            ModelStorageError::NotFound(_) => StatusCode::NOT_FOUND,
            ModelStorageError::Io(_) | ModelStorageError::Json(_) => {
                StatusCode::INTERNAL_SERVER_ERROR
            }
        };
        Self {
            status,
            message: err.to_string(),
        }
    }
}

impl IntoResponse for ApiError {
    fn into_response(self) -> Response {
        (
            self.status,
            Json(ErrorBody {
                error: self.message,
            }),
        )
            .into_response()
    }
}

pub(crate) fn router() -> Router<AppState> {
    Router::new()
        .route(
            "/api/models",
            get(list_models_handler)
                .post(upload_model_handler)
                .layer(DefaultBodyLimit::max(MAX_UPLOAD_BYTES)),
        )
        .route(
            "/api/models/:id",
            get(get_model_handler).delete(delete_model_handler),
        )
        .route("/api/models/:id/urdf", get(get_model_urdf_handler))
        .route(
            "/api/models/:id/structure",
            get(get_model_structure_handler),
        )
        .route("/api/models/:id/meshes/*path", get(get_model_mesh_handler))
}

async fn list_models_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<ModelMetadata>>, ApiError> {
    let storage = state.model_storage.clone();
    let models = tokio::task::spawn_blocking(move || storage.list_models())
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
    Ok(Json(models))
}

struct UploadedFile {
    filename: Option<String>,
    content_type: Option<String>,
    bytes: Vec<u8>,
}

async fn upload_model_handler(
    State(state): State<AppState>,
    mut multipart: Multipart,
) -> Result<(StatusCode, Json<ModelMetadata>), ApiError> {
    let mut uploaded_file: Option<UploadedFile> = None;
    let mut explicit_id: Option<String> = None;
    let mut explicit_name: Option<String> = None;
    let mut description: Option<String> = None;

    while let Some(field) = multipart
        .next_field()
        .await
        .map_err(|e| ApiError::bad_request(format!("invalid multipart payload: {e}")))?
    {
        let Some(field_name) = field.name().map(ToString::to_string) else {
            continue;
        };

        match field_name.as_str() {
            "file" => {
                let filename = field.file_name().map(ToString::to_string);
                let content_type = field.content_type().map(ToString::to_string);
                let bytes = field
                    .bytes()
                    .await
                    .map_err(|e| ApiError::bad_request(format!("failed to read file field: {e}")))?
                    .to_vec();
                uploaded_file = Some(UploadedFile {
                    filename,
                    content_type,
                    bytes,
                });
            }
            "id" => {
                let text = field
                    .text()
                    .await
                    .map_err(|e| ApiError::bad_request(format!("invalid id field: {e}")))?;
                let trimmed = text.trim().to_string();
                if !trimmed.is_empty() {
                    explicit_id = Some(trimmed);
                }
            }
            "name" => {
                let text = field
                    .text()
                    .await
                    .map_err(|e| ApiError::bad_request(format!("invalid name field: {e}")))?;
                let trimmed = text.trim().to_string();
                if !trimmed.is_empty() {
                    explicit_name = Some(trimmed);
                }
            }
            "description" => {
                let text = field.text().await.map_err(|e| {
                    ApiError::bad_request(format!("invalid description field: {e}"))
                })?;
                let trimmed = text.trim().to_string();
                if !trimmed.is_empty() {
                    description = Some(trimmed);
                }
            }
            _ => {
                // Ignore unknown form fields
            }
        }
    }

    let file = uploaded_file
        .ok_or_else(|| ApiError::bad_request("missing required multipart field 'file'"))?;
    if file.bytes.is_empty() {
        return Err(ApiError::bad_request("uploaded file is empty"));
    }

    let storage = state.model_storage.clone();
    let meta = tokio::task::spawn_blocking(move || -> Result<ModelMetadata, ModelStorageError> {
        let is_zip = is_zip_upload(
            file.filename.as_deref(),
            file.content_type.as_deref(),
            &file.bytes,
        );

        let (urdf, meshes, fallback_stem): (String, Vec<MeshFile>, Option<String>) = if is_zip {
            let extracted = extract_model_zip(&file.bytes)?;
            let stem = file_stem_str(&extracted.urdf_filename);
            (extracted.urdf, extracted.meshes, stem)
        } else {
            let urdf = String::from_utf8(file.bytes).map_err(|e| {
                ModelStorageError::InvalidUrdf(format!("URDF file must be valid UTF-8: {e}"))
            })?;
            let stem = file.filename.as_deref().and_then(file_stem_str);
            (urdf, Vec::new(), stem)
        };

        let model_id = match explicit_id {
            Some(id) => {
                validate_model_id(&id)?;
                id
            }
            None => {
                let robot_name = validate_urdf(&urdf)?;
                let seed = explicit_name
                    .as_deref()
                    .or(if robot_name.trim().is_empty() {
                        None
                    } else {
                        Some(robot_name.as_str())
                    })
                    .or(fallback_stem.as_deref())
                    .unwrap_or("model");
                generate_model_id(seed)
            }
        };

        // Parse and validate URDF syntax and mesh references with the final model_id
        let structure = parse_urdf(&urdf, &model_id)?;

        let model_name = explicit_name
            .or_else(|| {
                let trimmed = structure.name.trim();
                (!trimmed.is_empty()).then(|| trimmed.to_string())
            })
            .or(fallback_stem)
            .unwrap_or_else(|| model_id.clone());

        storage.save_model(&NewModel {
            id: model_id,
            name: model_name,
            urdf,
            meshes,
            description,
            thumbnail: None,
            initial_pose: None,
        })
    })
    .await
    .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;

    Ok((StatusCode::CREATED, Json(meta)))
}

async fn get_model_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ModelMetadata>, ApiError> {
    let storage = state.model_storage.clone();
    let meta = tokio::task::spawn_blocking(move || storage.get_model(&id))
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
    Ok(Json(meta))
}

async fn get_model_urdf_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<impl IntoResponse, ApiError> {
    let storage = state.model_storage.clone();
    let urdf = tokio::task::spawn_blocking(move || storage.get_urdf(&id))
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
    Ok((
        StatusCode::OK,
        [(header::CONTENT_TYPE, "application/xml; charset=utf-8")],
        urdf,
    ))
}

async fn get_model_structure_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ModelStructure>, ApiError> {
    let storage = state.model_storage.clone();
    let structure = tokio::task::spawn_blocking(move || storage.get_model_structure(&id))
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
    Ok(Json(structure))
}

async fn delete_model_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<StatusCode, ApiError> {
    let storage = state.model_storage.clone();
    let delete_id = id.clone();
    tokio::task::spawn_blocking(move || storage.delete_model(&delete_id))
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
    let _ = state.sim_manager.unload_if_loaded(&id).await;
    Ok(StatusCode::NO_CONTENT)
}

async fn get_model_mesh_handler(
    State(state): State<AppState>,
    AxumPath((id, rel_path)): AxumPath<(String, String)>,
) -> Result<impl IntoResponse, ApiError> {
    let storage = state.model_storage.clone();
    let resolved_path =
        tokio::task::spawn_blocking(move || storage.resolve_mesh_path(&id, &rel_path))
            .await
            .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;

    let content_type = mesh_content_type(&resolved_path);
    let bytes = tokio::fs::read(&resolved_path)
        .await
        .map_err(ModelStorageError::from)?;

    Ok((
        StatusCode::OK,
        [(header::CONTENT_TYPE, content_type)],
        bytes,
    ))
}

fn is_zip_upload(filename: Option<&str>, content_type: Option<&str>, bytes: &[u8]) -> bool {
    let has_zip_ext = filename.is_some_and(|name| {
        Path::new(name)
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|ext| ext.eq_ignore_ascii_case("zip"))
    });
    if has_zip_ext {
        return true;
    }

    let has_zip_mime = content_type.is_some_and(|ct| {
        let lower = ct.to_ascii_lowercase();
        lower.starts_with("application/zip") || lower.starts_with("application/x-zip")
    });
    if has_zip_mime {
        return true;
    }

    bytes.starts_with(b"PK\x03\x04") || bytes.starts_with(b"PK\x05\x06")
}

fn file_stem_str(filename: &str) -> Option<String> {
    Path::new(filename)
        .file_stem()
        .and_then(|s| s.to_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(ToString::to_string)
}

fn generate_model_id(seed: &str) -> String {
    let mut slug = String::new();
    let mut prev_sep = false;
    for ch in seed.chars() {
        if ch.is_ascii_alphanumeric() {
            slug.push(ch.to_ascii_lowercase());
            prev_sep = false;
        } else if (ch == '-' || ch == '_' || ch.is_whitespace()) && !slug.is_empty() && !prev_sep {
            slug.push('-');
            prev_sep = true;
        }
        if slug.len() >= 48 {
            break;
        }
    }
    let slug = slug.trim_matches('-');
    let prefix = if slug.is_empty() { "model" } else { slug };
    let ts_ms = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis();
    let seq = AUTO_ID_COUNTER.fetch_add(1, Ordering::Relaxed);
    format!("{prefix}-{ts_ms}-{seq}")
}

fn mesh_content_type(path: &Path) -> &'static str {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|e| e.to_ascii_lowercase());

    match ext.as_deref() {
        Some("stl") => "model/stl",
        Some("obj") => "model/obj",
        Some("dae") => "model/vnd.collada+xml",
        Some("glb") => "model/gltf-binary",
        Some("gltf") => "model/gltf+json",
        Some("mtl") => "model/mtl",
        Some("png") => "image/png",
        Some("jpg") | Some("jpeg") => "image/jpeg",
        _ => "application/octet-stream",
    }
}
