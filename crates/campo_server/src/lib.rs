mod models_api;
mod sim_api;
pub mod sim_manager;

use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::response::IntoResponse;
use axum::routing::get;
use axum::{Json, Router};
use juiz_app as _;
use juiz_core::anyhow::{anyhow, Result};
use juiz_core::prelude::{jvalue, JuizObject, System};
use serde::Serialize;
use sim_urdf::ModelStorage;
use tokio::sync::{mpsc, oneshot};
use tower_http::services::{ServeDir, ServeFile};

use crate::sim_manager::{SimJointState, SimManager, SimObjectPose, SimStatus};

pub fn server_name() -> &'static str {
    "campo_server"
}

enum SystemCommand {
    GetProfileName(oneshot::Sender<String>),
}

/// Owns a `juiz_core::prelude::System` on a dedicated OS thread so that
/// `!Send`/`!Sync` `juiz_core` types and `System::tokio_runtime` are safely
/// isolated from the `axum` async worker threads.
struct SystemHandle {
    tx: mpsc::Sender<SystemCommand>,
}

impl SystemHandle {
    fn spawn() -> Result<Self> {
        let (init_tx, init_rx) = std::sync::mpsc::channel::<Result<()>>();
        let (cmd_tx, mut cmd_rx) = mpsc::channel::<SystemCommand>(32);

        std::thread::Builder::new()
            .name("campo-juiz-system".to_string())
            .spawn(move || {
                let system = match System::new(jvalue!({ "name": "campo" })) {
                    Ok(sys) => {
                        let _ = init_tx.send(Ok(()));
                        sys
                    }
                    Err(err) => {
                        let _ = init_tx.send(Err(err));
                        return;
                    }
                };

                while let Some(cmd) = cmd_rx.blocking_recv() {
                    match cmd {
                        SystemCommand::GetProfileName(reply) => {
                            let name = system
                                .profile_full()
                                .ok()
                                .and_then(|v| {
                                    v.get("name")
                                        .and_then(|n| n.as_str())
                                        .map(ToString::to_string)
                                })
                                .unwrap_or_else(|| "juiz_system".to_string());
                            let _ = reply.send(name);
                        }
                    }
                }
            })
            .map_err(|e| anyhow!("failed to spawn juiz system thread: {e}"))?;

        init_rx
            .recv()
            .map_err(|e| anyhow!("juiz system thread terminated during init: {e}"))??;

        Ok(Self { tx: cmd_tx })
    }

    async fn system_name(&self) -> String {
        let (reply_tx, reply_rx) = oneshot::channel();
        if self
            .tx
            .send(SystemCommand::GetProfileName(reply_tx))
            .await
            .is_err()
        {
            return "juiz_system".to_string();
        }
        reply_rx.await.unwrap_or_else(|_| "juiz_system".to_string())
    }
}

#[derive(Clone)]
pub struct AppState {
    system: Arc<SystemHandle>,
    model_storage: Arc<ModelStorage>,
    sim_manager: Arc<SimManager>,
}

#[derive(Serialize)]
struct HealthResponse {
    status: &'static str,
    service: &'static str,
    juiz_system: String,
}

#[derive(Serialize)]
struct PoseFrame {
    timestamp_ms: u64,
    sim_time: f64,
    status: SimStatus,
    model_id: Option<String>,
    objects: Vec<SimObjectPose>,
    joints: Vec<SimJointState>,
}

#[derive(Debug, Clone)]
pub struct AppConfig {
    pub static_dir: Option<PathBuf>,
    pub data_dir: PathBuf,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            static_dir: None,
            data_dir: PathBuf::from("data"),
        }
    }
}

fn data_dir_from_env() -> PathBuf {
    std::env::var_os("CAMPO_DATA_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("data"))
}

pub fn create_app() -> Result<Router> {
    let static_dir = std::env::var_os("CAMPO_STATIC_DIR")
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    create_app_with_config(AppConfig {
        static_dir,
        data_dir: data_dir_from_env(),
    })
}

pub fn create_app_with_static_dir(static_dir: Option<PathBuf>) -> Result<Router> {
    create_app_with_config(AppConfig {
        static_dir,
        data_dir: data_dir_from_env(),
    })
}

pub fn create_app_with_config(config: AppConfig) -> Result<Router> {
    let system = SystemHandle::spawn()?;
    let sim_manager = SimManager::new().map_err(|e| anyhow!("failed to start sim manager: {e}"))?;
    let state = AppState {
        system: Arc::new(system),
        model_storage: Arc::new(ModelStorage::new(config.data_dir)),
        sim_manager: Arc::new(sim_manager),
    };

    let mut router = Router::new()
        .route("/health", get(health_handler))
        .route("/ws", get(ws_handler))
        .merge(models_api::router())
        .merge(sim_api::router())
        .with_state(state);

    if let Some(dir) = config.static_dir {
        let index_file = dir.join("index.html");
        let serve_dir = ServeDir::new(dir).fallback(ServeFile::new(index_file));
        router = router.fallback_service(serve_dir);
    }

    Ok(router)
}

async fn health_handler(State(state): State<AppState>) -> Json<HealthResponse> {
    Json(HealthResponse {
        status: "ok",
        service: server_name(),
        juiz_system: state.system.system_name().await,
    })
}

async fn ws_handler(State(state): State<AppState>, ws: WebSocketUpgrade) -> impl IntoResponse {
    let sim_rx = state.sim_manager.subscribe();
    ws.on_upgrade(move |socket| handle_socket(socket, sim_rx))
}

async fn handle_socket(
    mut socket: WebSocket,
    sim_rx: tokio::sync::watch::Receiver<sim_manager::SimStateSnapshot>,
) {
    // 60Hz fixed broadcast interval (~16.667ms)
    let mut ticker = tokio::time::interval(Duration::from_micros(16_667));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    let start = Instant::now();

    loop {
        tokio::select! {
            _ = ticker.tick() => {
                let timestamp_ms = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .map(|d| d.as_millis() as u64)
                    .unwrap_or(0);

                let snapshot = sim_rx.borrow().clone();
                let frame = if snapshot.model_id.is_some() {
                    PoseFrame {
                        timestamp_ms,
                        sim_time: snapshot.sim_time,
                        status: snapshot.status,
                        model_id: snapshot.model_id,
                        objects: snapshot.objects,
                        joints: snapshot.joints,
                    }
                } else {
                    // Preserve backward-compatible dummy box animation when no URDF model is loaded.
                    let t = start.elapsed().as_secs_f64();
                    let half_angle = t * 0.5;
                    PoseFrame {
                        timestamp_ms,
                        sim_time: snapshot.sim_time,
                        status: snapshot.status,
                        model_id: None,
                        objects: vec![SimObjectPose {
                            id: "dummy_box".to_string(),
                            position: [
                                0.5 * t.cos(),
                                0.5 + 0.2 * (2.0 * t).sin(),
                                0.5 * t.sin(),
                            ],
                            rotation: [0.0, half_angle.sin(), 0.0, half_angle.cos()],
                        }],
                        joints: Vec::new(),
                    }
                };

                let payload = match serde_json::to_string(&frame) {
                    Ok(json) => json,
                    Err(_) => break,
                };

                if socket.send(Message::Text(payload)).await.is_err() {
                    break;
                }
            }
            msg = socket.recv() => {
                match msg {
                    Some(Ok(Message::Close(_))) | None | Some(Err(_)) => break,
                    Some(Ok(_)) => {}
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn returns_campo_server_name() {
        assert_eq!(server_name(), "campo_server");
    }
}
