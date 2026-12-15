use axum::body::Bytes;
use axum::extract::State;
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use sim_physics::Pose;
use sim_urdf::ModelStorageError;

use crate::sim_manager::{SimError, SimLoadParams, SimStateSnapshot};
use crate::AppState;

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

struct SimApiError {
    status: StatusCode,
    message: String,
}

impl SimApiError {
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

impl From<SimError> for SimApiError {
    fn from(err: SimError) -> Self {
        match err {
            SimError::InvalidArgument(msg) => Self {
                status: StatusCode::BAD_REQUEST,
                message: msg,
            },
            SimError::NotFound(msg) => Self {
                status: StatusCode::NOT_FOUND,
                message: msg,
            },
            SimError::Internal(msg) => Self {
                status: StatusCode::INTERNAL_SERVER_ERROR,
                message: msg,
            },
        }
    }
}

impl From<ModelStorageError> for SimApiError {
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

impl IntoResponse for SimApiError {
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

#[derive(Debug, Deserialize)]
struct LoadSimRequest {
    model_id: String,
    fix_base: Option<bool>,
    add_ground_plane: Option<bool>,
    ground_height: Option<f64>,
    base_pose: Option<Pose>,
}

#[derive(Debug, Default, Deserialize)]
struct StepSimRequest {
    steps: Option<u32>,
    dt: Option<f64>,
}

pub(crate) fn router() -> Router<AppState> {
    Router::new()
        .route("/api/sim/load", post(load_sim_handler))
        .route("/api/sim/unload", post(unload_sim_handler))
        .route("/api/sim/play", post(play_sim_handler))
        .route("/api/sim/pause", post(pause_sim_handler))
        .route("/api/sim/reset", post(reset_sim_handler))
        .route("/api/sim/step", post(step_sim_handler))
        .route("/api/sim/state", get(get_sim_state_handler))
}

async fn load_sim_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    if body.is_empty() {
        return Err(SimApiError::bad_request("request body is required"));
    }

    let req: LoadSimRequest = serde_json::from_slice(&body)
        .map_err(|e| SimApiError::bad_request(format!("invalid load request payload: {e}")))?;

    let model_id = req.model_id.trim().to_string();
    if model_id.is_empty() {
        return Err(SimApiError::bad_request("model_id must not be empty"));
    }

    let defaults = SimLoadParams::default();
    let params = SimLoadParams {
        fix_base: req.fix_base.unwrap_or(defaults.fix_base),
        add_ground_plane: req.add_ground_plane.unwrap_or(defaults.add_ground_plane),
        ground_height: req.ground_height.unwrap_or(defaults.ground_height),
        base_pose: req.base_pose.unwrap_or(defaults.base_pose),
    };

    // Validate load parameters before touching storage or physics.
    if let Err(err) = params.base_pose.validate() {
        return Err(SimApiError::from(SimError::from(err)));
    }
    if !params.ground_height.is_finite() {
        return Err(SimApiError::bad_request("ground_height must be finite"));
    }

    let storage = state.model_storage.clone();
    let lookup_id = model_id.clone();
    let structure = tokio::task::spawn_blocking(move || storage.get_model_structure(&lookup_id))
        .await
        .map_err(|e| SimApiError::internal(format!("storage task failed: {e}")))??;

    let snapshot = state
        .sim_manager
        .load_model(model_id, structure, params)
        .await?;
    Ok(Json(snapshot))
}

async fn unload_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.unload_model().await?;
    Ok(Json(snapshot))
}

async fn play_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.play().await?;
    Ok(Json(snapshot))
}

async fn pause_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.pause().await?;
    Ok(Json(snapshot))
}

async fn reset_sim_handler(
    State(state): State<AppState>,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let snapshot = state.sim_manager.reset().await?;
    Ok(Json(snapshot))
}

async fn step_sim_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<SimStateSnapshot>, SimApiError> {
    let req: StepSimRequest = if body.is_empty() {
        StepSimRequest::default()
    } else {
        serde_json::from_slice(&body)
            .map_err(|e| SimApiError::bad_request(format!("invalid step request payload: {e}")))?
    };

    let steps = req.steps.unwrap_or(1);
    let snapshot = state.sim_manager.step(steps, req.dt).await?;
    Ok(Json(snapshot))
}

async fn get_sim_state_handler(State(state): State<AppState>) -> Json<SimStateSnapshot> {
    Json(state.sim_manager.snapshot())
}
