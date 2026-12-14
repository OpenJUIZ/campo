use std::path::Path;

use axum::extract::{Path as AxumPath, State};
use axum::http::{header, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use serde::Serialize;
use sim_urdf::{ModelMetadata, ModelStorageError};

use crate::AppState;

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

struct ApiError {
    status: StatusCode,
    message: String,
}

impl ApiError {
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
            | ModelStorageError::InvalidPath(_) => StatusCode::BAD_REQUEST,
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
        .route("/api/models", get(list_models_handler))
        .route(
            "/api/models/:id",
            get(get_model_handler).delete(delete_model_handler),
        )
        .route("/api/models/:id/urdf", get(get_model_urdf_handler))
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

async fn delete_model_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<StatusCode, ApiError> {
    let storage = state.model_storage.clone();
    tokio::task::spawn_blocking(move || storage.delete_model(&id))
        .await
        .map_err(|e| ApiError::internal(format!("storage task failed: {e}")))??;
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
