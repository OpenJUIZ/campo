mod models_api;
mod sim_api;
pub mod sim_manager;
pub mod sim_step_ec;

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
use juiz_core::prelude::{
    jvalue, process_factory_create, Identifier, JuizObject, ProcessBodyFunctionType,
    ProcessManifest, System,
};
use juiz_core::ExecutionContextManifest;
use serde::Serialize;
use sim_urdf::ModelStorage;
use tokio::sync::{mpsc, oneshot};
use tower_http::services::{ServeDir, ServeFile};

use crate::sim_manager::{SimJointState, SimManager, SimObjectPose, SimStatus};
use crate::sim_step_ec::{
    build_system_with_sim_step_ec, PluginSimStepDriver, SIM_STEP_EC_TYPE_NAME,
};

pub fn server_name() -> &'static str {
    "campo_server"
}

enum SystemCommand {
    GetProfileName(oneshot::Sender<String>),
    ListEcFactoryTypes(oneshot::Sender<Result<Vec<String>>>),
    RegisterProcessFn {
        manifest: Box<ProcessManifest>,
        function: ProcessBodyFunctionType,
        reply: oneshot::Sender<Result<()>>,
    },
    CreateProcess {
        manifest: Box<ProcessManifest>,
        reply: oneshot::Sender<Result<Identifier>>,
    },
    CreateSimStepEc {
        name: String,
        rate: Option<f64>,
        reply: oneshot::Sender<Result<Identifier>>,
    },
    BindEc {
        ec_id: Identifier,
        process_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
    StartEc {
        ec_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
    StopEc {
        ec_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
}

fn handle_system_command(system: &System, cmd: SystemCommand) {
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
        SystemCommand::ListEcFactoryTypes(reply) => {
            let res = system.core_broker().lock().and_then(|cb| {
                let factories = cb.worker().store().ecs.factories_profile_full()?;
                let mut names: Vec<String> = factories
                    .as_object()
                    .map(|m| m.keys().cloned().collect())
                    .unwrap_or_default();
                names.sort();
                Ok(names)
            });
            let _ = reply.send(res);
        }
        SystemCommand::RegisterProcessFn {
            manifest,
            function,
            reply,
        } => {
            let res = (|| -> Result<()> {
                let type_name = manifest.type_name.clone();
                let factory = process_factory_create(*manifest, function)?;
                let mut cb = system.core_broker().lock_mut()?;
                cb.worker_mut()
                    .store_mut()
                    .processes
                    .register_factory(&type_name, factory)?;
                Ok(())
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CreateProcess { manifest, reply } => {
            let res = (|| -> Result<Identifier> {
                let mut cb = system.core_broker().lock_mut()?;
                let proc_ptr = cb.worker_mut().create_process(&manifest)?;
                Ok(proc_ptr.identifier().to_string())
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CreateSimStepEc { name, rate, reply } => {
            let res = (|| -> Result<Identifier> {
                let mut ec_manifest =
                    ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME).name(&name);
                if let Some(r) = rate {
                    ec_manifest = ec_manifest.with("rate", r);
                }
                let mut cb = system.core_broker().lock_mut()?;
                let ec = cb.worker_mut().create_ec(&ec_manifest)?;
                let id = ec
                    .lock()
                    .map_err(|_| anyhow!("failed to lock created SimStepEC"))?
                    .identifier()
                    .clone();
                Ok(id)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::BindEc {
            ec_id,
            process_id,
            reply,
        } => {
            let res = (|| -> Result<()> {
                let cb = system.core_broker().lock()?;
                let store = cb.worker().store();
                let ec = store.ecs.get(&ec_id)?;
                let proc_ptr = store
                    .processes
                    .get(&process_id)
                    .or_else(|_| store.container_processes.get(&process_id))
                    .cloned()?;
                ec.lock()
                    .map_err(|_| anyhow!("failed to lock ExecutionContext '{ec_id}'"))?
                    .bind(proc_ptr)?;
                Ok(())
            })();
            let _ = reply.send(res);
        }
        SystemCommand::StartEc { ec_id, reply } => {
            let res = system
                .core_broker()
                .lock()
                .and_then(|cb| cb.worker().store().ecs.start(&ec_id));
            let _ = reply.send(res);
        }
        SystemCommand::StopEc { ec_id, reply } => {
            let res = system
                .core_broker()
                .lock()
                .and_then(|cb| cb.worker().store().ecs.stop(&ec_id));
            let _ = reply.send(res);
        }
    }
}

/// Owns a `juiz_core::prelude::System` on a dedicated OS thread so that
/// `!Send`/`!Sync` `juiz_core` types and `System::tokio_runtime` are safely
/// isolated from the `axum` async worker threads.
pub struct SystemHandle {
    tx: mpsc::Sender<SystemCommand>,
}

impl SystemHandle {
    fn spawn() -> Result<(Self, Arc<PluginSimStepDriver>)> {
        let (init_tx, init_rx) = std::sync::mpsc::channel::<Result<Arc<PluginSimStepDriver>>>();
        let (cmd_tx, mut cmd_rx) = mpsc::channel::<SystemCommand>(32);

        std::thread::Builder::new()
            .name("campo-juiz-system".to_string())
            .spawn(move || {
                let system = match build_system_with_sim_step_ec(jvalue!({ "name": "campo" })) {
                    Ok((sys, driver)) => {
                        let _ = init_tx.send(Ok(driver));
                        sys
                    }
                    Err(err) => {
                        let _ = init_tx.send(Err(err));
                        return;
                    }
                };

                while let Some(cmd) = cmd_rx.blocking_recv() {
                    handle_system_command(&system, cmd);
                }
            })
            .map_err(|e| anyhow!("failed to spawn juiz system thread: {e}"))?;

        let driver = init_rx
            .recv()
            .map_err(|e| anyhow!("juiz system thread terminated during init: {e}"))??;

        Ok((Self { tx: cmd_tx }, driver))
    }

    async fn request<T>(
        &self,
        make_cmd: impl FnOnce(oneshot::Sender<Result<T>>) -> SystemCommand,
    ) -> Result<T> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.tx
            .send(make_cmd(reply_tx))
            .await
            .map_err(|_| anyhow!("juiz system thread has stopped"))?;
        reply_rx
            .await
            .map_err(|_| anyhow!("juiz system thread dropped reply"))?
    }

    pub async fn system_name(&self) -> String {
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

    pub async fn ec_factory_types(&self) -> Result<Vec<String>> {
        self.request(SystemCommand::ListEcFactoryTypes).await
    }

    pub async fn register_process_fn(
        &self,
        manifest: ProcessManifest,
        function: ProcessBodyFunctionType,
    ) -> Result<()> {
        self.request(|reply| SystemCommand::RegisterProcessFn {
            manifest: Box::new(manifest),
            function,
            reply,
        })
        .await
    }

    pub async fn create_process(&self, manifest: ProcessManifest) -> Result<Identifier> {
        self.request(|reply| SystemCommand::CreateProcess {
            manifest: Box::new(manifest),
            reply,
        })
        .await
    }

    pub async fn create_sim_step_ec(&self, name: &str, rate: Option<f64>) -> Result<Identifier> {
        let name = name.to_string();
        self.request(|reply| SystemCommand::CreateSimStepEc { name, rate, reply })
            .await
    }

    pub async fn bind_ec(&self, ec_id: Identifier, process_id: Identifier) -> Result<()> {
        self.request(|reply| SystemCommand::BindEc {
            ec_id,
            process_id,
            reply,
        })
        .await
    }

    pub async fn start_ec(&self, ec_id: Identifier) -> Result<()> {
        self.request(|reply| SystemCommand::StartEc { ec_id, reply })
            .await
    }

    pub async fn stop_ec(&self, ec_id: Identifier) -> Result<()> {
        self.request(|reply| SystemCommand::StopEc { ec_id, reply })
            .await
    }
}

#[derive(Clone)]
pub struct AppState {
    system: Arc<SystemHandle>,
    model_storage: Arc<ModelStorage>,
    sim_manager: Arc<SimManager>,
}

impl AppState {
    pub fn system(&self) -> &Arc<SystemHandle> {
        &self.system
    }

    pub fn model_storage(&self) -> &Arc<ModelStorage> {
        &self.model_storage
    }

    pub fn sim_manager(&self) -> &Arc<SimManager> {
        &self.sim_manager
    }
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
    let (router, _state) = create_app_with_state(config)?;
    Ok(router)
}

pub fn create_app_with_state(config: AppConfig) -> Result<(Router, AppState)> {
    let (system, step_driver) = SystemHandle::spawn()?;
    let sim_manager = SimManager::new_with_observer(step_driver)
        .map_err(|e| anyhow!("failed to start sim manager: {e}"))?;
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
        .with_state(state.clone());

    if let Some(dir) = config.static_dir {
        let index_file = dir.join("index.html");
        let serve_dir = ServeDir::new(dir).fallback(ServeFile::new(index_file));
        router = router.fallback_service(serve_dir);
    }

    Ok((router, state))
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
