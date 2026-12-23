use axum::body::Bytes;
use axum::extract::{Path as AxumPath, State};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use juiz_core::prelude::{ContainerManifest, JuizError, ProcessManifest, Value};
use juiz_core::{ExecutionContextManifest, ExecutionContextProfile};
use serde::{Deserialize, Serialize};
use serde_json::Map;

use crate::juiz_system::{JuizPluginKind, ProcessOutputSnapshot};
use crate::sim_step_ec::SIM_STEP_EC_TYPE_NAME;
use crate::AppState;

#[derive(Serialize)]
struct ErrorBody {
    error: String,
}

struct JuizApiError {
    status: StatusCode,
    message: String,
}

impl JuizApiError {
    fn bad_request(message: impl Into<String>) -> Self {
        Self {
            status: StatusCode::BAD_REQUEST,
            message: message.into(),
        }
    }
}

fn classify_juiz_error(err: &JuizError) -> StatusCode {
    match err {
        JuizError::PluginFileNotFoundError { .. }
        | JuizError::ProcessFactoryCanNotFoundError { .. }
        | JuizError::ProcessCanNotFoundByIdError { .. }
        | JuizError::ContainerFactoryCanNotFoundError { .. }
        | JuizError::ContainerCanNotFoundByIdError { .. }
        | JuizError::ContainerProcessFactoryCanNotFoundError { .. }
        | JuizError::BrokerFactoryCanNotFoundError { .. }
        | JuizError::FactoryCanNotFoundError { .. }
        | JuizError::ObjectCanNotFoundByIdError { .. }
        | JuizError::BrokerProfileNotFoundError { .. }
        | JuizError::ArgumentCanNotFoundByNameError { .. }
        | JuizError::ConnectionCanNotBeFoundError { .. }
        | JuizError::CanNotFindError { .. }
        | JuizError::TypeNotFoundError { .. }
        | JuizError::TransformNotFoundError { .. }
        | JuizError::ContainerModelFileNotFoundError { .. }
        | JuizError::ContainerHasNoModelError { .. } => StatusCode::NOT_FOUND,

        JuizError::ProcessFactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::ContainerFactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::ContainerProcessFactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::BrokerFactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::BrokerProxyFactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::FactoryOfSameTypeNameAlreadyExistsError { .. }
        | JuizError::ObjectAlreadyRegisteredError { .. }
        | JuizError::ObjectOfSameIdentifierAlreadyExistsError { .. }
        | JuizError::ContainerInUseError { .. }
        | JuizError::CompositeInUseError { .. }
        | JuizError::TransformAlreadyExistsError { .. } => StatusCode::CONFLICT,

        JuizError::InvalidArgumentError { .. }
        | JuizError::InvalidValueError { .. }
        | JuizError::InvalidSettingError { .. }
        | JuizError::InvalidIdentifierError { .. }
        | JuizError::InvalidNameError { .. }
        | JuizError::ArgumentError { .. }
        | JuizError::ArgumentMissingWhenCallingError { .. }
        | JuizError::ArguemntTypeIsInvalidError {}
        | JuizError::ValueIsNotObjectError { .. }
        | JuizError::ValueIsNotArrayError { .. }
        | JuizError::ValueIsNotStringError {}
        | JuizError::ValueWithKeyIsNotStringError { .. }
        | JuizError::ValueWithKeyIsNotBoolError { .. }
        | JuizError::ValueWithKeyIsNotArrayError { .. }
        | JuizError::ValueWithKeyIsNotObjectError { .. }
        | JuizError::ValueWithKeyIsNotNumError { .. }
        | JuizError::ValueWithKeyNotFoundError { .. }
        | JuizError::ValueTypeError { .. }
        | JuizError::DataConversionError { .. }
        | JuizError::CapsuleMapDoesNotContainValueError { .. }
        | JuizError::ProcessManifestInvalidError { .. }
        | JuizError::ContainerManifestInvalidError { .. }
        | JuizError::ConnectionManifestInvalidError { .. }
        | JuizError::TopicManifestInvalidError { .. }
        | JuizError::CompositeManifestInvalidError { .. }
        | JuizError::PluginLoadFailedError { .. }
        | JuizError::PluginLoadSymbolFailedError { .. }
        | JuizError::PluginBuildInfoMismatchError { .. }
        | JuizError::CAbiPluginSdkVersionMismatchError { .. }
        | JuizError::RustPluginAbiVersionError { .. } => StatusCode::BAD_REQUEST,

        _ => StatusCode::INTERNAL_SERVER_ERROR,
    }
}

impl From<juiz_core::anyhow::Error> for JuizApiError {
    fn from(err: juiz_core::anyhow::Error) -> Self {
        let status = err
            .chain()
            .find_map(|cause| cause.downcast_ref::<JuizError>())
            .map(classify_juiz_error)
            .unwrap_or(StatusCode::INTERNAL_SERVER_ERROR);
        Self {
            status,
            message: err.to_string(),
        }
    }
}

impl IntoResponse for JuizApiError {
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

fn parse_json_body<T: serde::de::DeserializeOwned>(
    body: &Bytes,
    label: &str,
) -> Result<T, JuizApiError> {
    if body.is_empty() {
        return Err(JuizApiError::bad_request(format!(
            "{label} request body is required"
        )));
    }
    serde_json::from_slice(body)
        .map_err(|e| JuizApiError::bad_request(format!("invalid {label} payload: {e}")))
}

#[derive(Debug, Deserialize)]
struct LoadPluginRequest {
    kind: JuizPluginKind,
    #[serde(default = "default_plugin_language")]
    language: String,
    filepath: String,
}

fn default_plugin_language() -> String {
    "rust".to_string()
}

#[derive(Debug, Serialize)]
struct LoadPluginResponse {
    kind: JuizPluginKind,
    language: String,
    filepath: String,
    profile: Value,
}

#[derive(Debug, Deserialize)]
struct CreateProcessRequest {
    type_name: String,
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    namespace: Option<String>,
    #[serde(default)]
    use_memo: Option<bool>,
    #[serde(default)]
    args: Map<String, Value>,
}

impl CreateProcessRequest {
    fn into_manifest_and_args(self) -> Result<(ProcessManifest, Map<String, Value>), JuizApiError> {
        let type_name = self.type_name.trim().to_string();
        if type_name.is_empty() {
            return Err(JuizApiError::bad_request(
                "process type_name must not be empty",
            ));
        }
        let mut manifest = ProcessManifest::new(&type_name);
        if let Some(name) = self
            .name
            .map(|n| n.trim().to_string())
            .filter(|n| !n.is_empty())
        {
            manifest = manifest.name(&name);
        }
        if let Some(ns) = self
            .namespace
            .map(|n| n.trim().to_string())
            .filter(|n| !n.is_empty())
        {
            manifest.namespace = ns;
        }
        if let Some(use_memo) = self.use_memo {
            manifest = manifest.use_memo(use_memo);
        }
        Ok((manifest, self.args))
    }
}

#[derive(Debug, Serialize)]
struct ProcessInvocationResponse {
    identifier: String,
    output: Value,
}

#[derive(Debug, Deserialize)]
struct CreateContainerRequest {
    type_name: String,
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    namespace: Option<String>,
    #[serde(default)]
    args: Map<String, Value>,
    #[serde(default)]
    processes: Vec<CreateProcessRequest>,
}

#[derive(Debug, Deserialize)]
struct CreateEcRequest {
    #[serde(default)]
    type_name: Option<String>,
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    rate: Option<f64>,
    #[serde(default)]
    auto_start: bool,
    #[serde(flatten)]
    extra: Map<String, Value>,
}

#[derive(Debug, Deserialize)]
struct EcBindRequest {
    process_id: String,
}

pub(crate) fn router() -> Router<AppState> {
    Router::new()
        .route("/api/juiz/system", get(get_system_handler))
        .route("/api/juiz/plugins", post(load_plugin_handler))
        .route(
            "/api/juiz/processes",
            get(list_processes_handler).post(create_process_handler),
        )
        .route(
            "/api/juiz/processes/:id",
            get(get_process_handler).delete(destroy_process_handler),
        )
        .route("/api/juiz/processes/:id/call", post(call_process_handler))
        .route(
            "/api/juiz/processes/:id/execute",
            post(execute_process_handler),
        )
        .route(
            "/api/juiz/processes/:id/output",
            get(get_process_output_handler),
        )
        .route(
            "/api/juiz/containers",
            get(list_containers_handler).post(create_container_handler),
        )
        .route(
            "/api/juiz/containers/:id",
            get(get_container_handler).delete(destroy_container_handler),
        )
        .route(
            "/api/juiz/containers/:id/processes",
            post(create_container_process_handler),
        )
        .route(
            "/api/juiz/ecs",
            get(list_ecs_handler).post(create_ec_handler),
        )
        .route(
            "/api/juiz/ecs/:id",
            get(get_ec_handler).delete(destroy_ec_handler),
        )
        .route("/api/juiz/ecs/:id/bind", post(bind_ec_handler))
        .route("/api/juiz/ecs/:id/unbind", post(unbind_ec_handler))
        .route("/api/juiz/ecs/:id/start", post(start_ec_handler))
        .route("/api/juiz/ecs/:id/stop", post(stop_ec_handler))
}

async fn get_system_handler(State(state): State<AppState>) -> Result<Json<Value>, JuizApiError> {
    let profile = state.system.system_profile().await?;
    Ok(Json(profile))
}

async fn load_plugin_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<Json<LoadPluginResponse>, JuizApiError> {
    let req: LoadPluginRequest = parse_json_body(&body, "load plugin")?;
    let profile = state
        .system
        .load_plugin(req.kind, &req.language, &req.filepath)
        .await?;
    Ok(Json(LoadPluginResponse {
        kind: req.kind,
        language: req.language.trim().to_ascii_lowercase(),
        filepath: req.filepath.trim().to_string(),
        profile,
    }))
}

async fn list_processes_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<Value>>, JuizApiError> {
    let list = state.system.list_processes().await?;
    Ok(Json(list))
}

async fn create_process_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<(StatusCode, Json<Value>), JuizApiError> {
    let req: CreateProcessRequest = parse_json_body(&body, "create process")?;
    let (manifest, args) = req.into_manifest_and_args()?;
    let profile = state
        .system
        .create_process_with_args(manifest, args)
        .await?;
    Ok((StatusCode::CREATED, Json(profile)))
}

async fn get_process_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<Value>, JuizApiError> {
    let profile = state.system.get_process_profile(&id).await?;
    Ok(Json(profile))
}

async fn destroy_process_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<Value>, JuizApiError> {
    let profile = state.system.destroy_process(&id).await?;
    Ok(Json(profile))
}

fn parse_optional_call_args(body: &Bytes) -> Result<Map<String, Value>, JuizApiError> {
    if body.is_empty() {
        return Ok(Map::new());
    }
    let val: Value = serde_json::from_slice(body)
        .map_err(|e| JuizApiError::bad_request(format!("invalid call arguments payload: {e}")))?;
    let mut map = match val {
        Value::Null => Map::new(),
        Value::Object(obj) => obj,
        _ => {
            return Err(JuizApiError::bad_request(
                "call request payload must be a JSON object",
            ))
        }
    };
    if map.len() == 1 {
        if let Some(Value::Object(nested)) = map.get("args").cloned() {
            map = nested;
        }
    }
    Ok(map)
}

async fn call_process_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
    body: Bytes,
) -> Result<Json<ProcessInvocationResponse>, JuizApiError> {
    let args = parse_optional_call_args(&body)?;
    let (identifier, output) = state.system.call_process(&id, args).await?;
    Ok(Json(ProcessInvocationResponse { identifier, output }))
}

async fn execute_process_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ProcessInvocationResponse>, JuizApiError> {
    let (identifier, output) = state.system.execute_process(&id).await?;
    Ok(Json(ProcessInvocationResponse { identifier, output }))
}

async fn get_process_output_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ProcessOutputSnapshot>, JuizApiError> {
    let snapshot = state.system.get_process_output(&id).await?;
    Ok(Json(snapshot))
}

async fn list_containers_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<Value>>, JuizApiError> {
    let list = state.system.list_containers().await?;
    Ok(Json(list))
}

async fn create_container_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<(StatusCode, Json<Value>), JuizApiError> {
    let req: CreateContainerRequest = parse_json_body(&body, "create container")?;
    let type_name = req.type_name.trim().to_string();
    if type_name.is_empty() {
        return Err(JuizApiError::bad_request(
            "container type_name must not be empty",
        ));
    }

    let mut manifest = ContainerManifest::new(&type_name);
    if let Some(name) = req
        .name
        .map(|n| n.trim().to_string())
        .filter(|n| !n.is_empty())
    {
        manifest = manifest.name(&name);
    }
    if let Some(ns) = req
        .namespace
        .map(|n| n.trim().to_string())
        .filter(|n| !n.is_empty())
    {
        manifest.namespace = ns;
    }

    let mut child_specs = Vec::with_capacity(req.processes.len());
    for child in req.processes {
        child_specs.push(child.into_manifest_and_args()?);
    }

    let profile = state
        .system
        .create_container(manifest, req.args, child_specs)
        .await?;
    Ok((StatusCode::CREATED, Json(profile)))
}

async fn get_container_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<Value>, JuizApiError> {
    let profile = state.system.get_container_profile(&id).await?;
    Ok(Json(profile))
}

async fn destroy_container_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<Value>, JuizApiError> {
    let profile = state.system.destroy_container(&id).await?;
    Ok(Json(profile))
}

async fn create_container_process_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
    body: Bytes,
) -> Result<(StatusCode, Json<Value>), JuizApiError> {
    let req: CreateProcessRequest = parse_json_body(&body, "create container process")?;
    let (manifest, args) = req.into_manifest_and_args()?;
    let profile = state
        .system
        .create_container_process(&id, manifest, args)
        .await?;
    Ok((StatusCode::CREATED, Json(profile)))
}

async fn list_ecs_handler(
    State(state): State<AppState>,
) -> Result<Json<Vec<ExecutionContextProfile>>, JuizApiError> {
    let list = state.system.list_ecs().await?;
    Ok(Json(list))
}

async fn create_ec_handler(
    State(state): State<AppState>,
    body: Bytes,
) -> Result<(StatusCode, Json<ExecutionContextProfile>), JuizApiError> {
    let req: CreateEcRequest = parse_json_body(&body, "create execution context")?;
    let type_name = req
        .type_name
        .map(|t| t.trim().to_string())
        .filter(|t| !t.is_empty())
        .unwrap_or_else(|| SIM_STEP_EC_TYPE_NAME.to_string());

    let mut manifest = ExecutionContextManifest::new(&type_name);
    if let Some(name) = req.name {
        let trimmed = name.trim();
        if trimmed.is_empty() {
            return Err(JuizApiError::bad_request(
                "ExecutionContext name must not be empty",
            ));
        }
        manifest = manifest.name(trimmed);
    }
    if let Some(rate) = req.rate {
        manifest = manifest.with("rate", rate);
    }
    for (k, v) in req.extra {
        manifest.extra.insert(k, v);
    }

    let profile = state.system.create_ec(manifest, req.auto_start).await?;
    Ok((StatusCode::CREATED, Json(profile)))
}

async fn get_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let profile = state.system.get_ec_profile(&id).await?;
    Ok(Json(profile))
}

async fn destroy_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let profile = state.system.destroy_ec(&id).await?;
    Ok(Json(profile))
}

async fn bind_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
    body: Bytes,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let req: EcBindRequest = parse_json_body(&body, "bind execution context")?;
    let profile = state.system.bind_ec_profile(&id, &req.process_id).await?;
    Ok(Json(profile))
}

async fn unbind_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
    body: Bytes,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let req: EcBindRequest = parse_json_body(&body, "unbind execution context")?;
    let profile = state.system.unbind_ec_profile(&id, &req.process_id).await?;
    Ok(Json(profile))
}

async fn start_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let profile = state.system.start_ec_profile(&id).await?;
    Ok(Json(profile))
}

async fn stop_ec_handler(
    State(state): State<AppState>,
    AxumPath(id): AxumPath<String>,
) -> Result<Json<ExecutionContextProfile>, JuizApiError> {
    let profile = state.system.stop_ec_profile(&id).await?;
    Ok(Json(profile))
}
