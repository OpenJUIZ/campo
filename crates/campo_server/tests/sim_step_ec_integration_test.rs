use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

use campo_server::sim_manager::SimManager;
use campo_server::sim_step_ec::{build_system_with_sim_step_ec, SIM_STEP_EC_TYPE_NAME};
use campo_server::{create_app_with_state, AppConfig};
use juiz_core::prelude::*;
use juiz_core::ExecutionContextManifest;
use reqwest::StatusCode;
use serde_json::json;
use tokio::net::TcpListener;

static TEST_COUNTER_SEQ: AtomicU64 = AtomicU64::new(1);
static COUNTERS: OnceLock<Mutex<HashMap<i64, Arc<AtomicU64>>>> = OnceLock::new();

fn counter_map() -> &'static Mutex<HashMap<i64, Arc<AtomicU64>>> {
    COUNTERS.get_or_init(|| Mutex::new(HashMap::new()))
}

fn new_counter_slot() -> (i64, Arc<AtomicU64>) {
    let slot = TEST_COUNTER_SEQ.fetch_add(1, Ordering::SeqCst) as i64;
    let counter = Arc::new(AtomicU64::new(0));
    counter_map()
        .lock()
        .unwrap()
        .insert(slot, Arc::clone(&counter));
    (slot, counter)
}

fn step_counter_fn(args: CapsuleMap) -> JuizResult<Capsule> {
    let slot = args.get_int("slot")?;
    let next = counter_map()
        .lock()
        .unwrap()
        .get(&slot)
        .expect("counter slot must exist")
        .fetch_add(1, Ordering::SeqCst)
        + 1;
    Ok(jvalue!(next).into())
}

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEST_COUNTER_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!("{prefix}_{}_{}", std::process::id(), id));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(&path).expect("failed to create temp dir");
        Self { path }
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

#[test]
fn juiz_system_loads_sim_step_ec_factory_and_executes_bound_processes_on_step() {
    let (system, step_driver) = build_system_with_sim_step_ec(jvalue!({
        "name": "campo_ec_test"
    }))
    .expect("System setup with SimStepEC plugin should succeed");

    let (slot_every, count_every) = new_counter_slot();
    let (slot_20hz, count_20hz) = new_counter_slot();

    let (ec_every_id, _ec_20hz_id) = {
        let mut cb = system.core_broker().lock_mut().unwrap();
        let worker = cb.worker_mut();

        assert!(
            worker.store().ecs.has_factory(SIM_STEP_EC_TYPE_NAME),
            "System EcRegistry must register SimStepEC factory"
        );

        let factory = process_factory_create(
            ProcessManifest::new("step_counter").add_int_arg("slot", "counter slot", 0),
            step_counter_fn,
        )
        .unwrap();
        worker
            .store_mut()
            .processes
            .register_factory("step_counter", factory)
            .unwrap();

        let p_every = worker
            .create_process(
                &ProcessManifest::new("step_counter")
                    .name("p_every")
                    .add_int_arg("slot", "counter slot", slot_every),
            )
            .unwrap();
        let p_20hz = worker
            .create_process(
                &ProcessManifest::new("step_counter")
                    .name("p_20hz")
                    .add_int_arg("slot", "counter slot", slot_20hz),
            )
            .unwrap();

        let ec_every = worker
            .create_ec(&ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME).name("sim_ec_every"))
            .unwrap();
        let ec_20hz = worker
            .create_ec(
                &ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME)
                    .name("sim_ec_20hz")
                    .with("rate", 20.0),
            )
            .unwrap();

        let ec_every_id = ec_every.lock().unwrap().identifier().clone();
        let ec_20hz_id = ec_20hz.lock().unwrap().identifier().clone();

        ec_every.lock().unwrap().bind(p_every).unwrap();
        ec_20hz.lock().unwrap().bind(p_20hz).unwrap();

        worker.store().ecs.start(&ec_every_id).unwrap();
        worker.store().ecs.start(&ec_20hz_id).unwrap();

        (ec_every_id, ec_20hz_id)
    };

    // Wall-clock sleep without physics step must never fire SimStepEC.
    std::thread::sleep(Duration::from_millis(50));
    assert_eq!(count_every.load(Ordering::SeqCst), 0);
    assert_eq!(count_20hz.load(Ordering::SeqCst), 0);

    // Step 12 times at 60Hz (dt = 1/60s): every-step fires 12 times, 20Hz fires 4 times.
    let dt = 1.0 / 60.0;
    for _ in 0..12 {
        step_driver.step(dt).expect("driver step should succeed");
    }
    assert_eq!(count_every.load(Ordering::SeqCst), 12);
    assert_eq!(count_20hz.load(Ordering::SeqCst), 4);

    // Stopping sim_ec_every stops only that EC while sim_ec_20hz continues firing.
    {
        let cb = system.core_broker().lock().unwrap();
        cb.worker().store().ecs.stop(&ec_every_id).unwrap();
    }
    for _ in 0..3 {
        step_driver.step(dt).expect("driver step should succeed");
    }
    assert_eq!(count_every.load(Ordering::SeqCst), 12);
    assert_eq!(count_20hz.load(Ordering::SeqCst), 5);
}

#[tokio::test]
async fn sim_manager_step_play_pause_reset_drives_sim_step_ec_deterministically() {
    let (slot_all, count_all) = new_counter_slot();
    let (slot_sub, count_sub) = new_counter_slot();

    // `System` is `!Send` and owns its own `tokio::runtime::Runtime`, so construct and
    // hold it on a dedicated OS thread while returning the `Send + Sync` `step_driver`.
    let (driver_tx, driver_rx) = std::sync::mpsc::channel();
    let (keep_tx, keep_rx) = std::sync::mpsc::channel::<()>();
    let sys_thread = std::thread::spawn(move || {
        let (system, step_driver) = build_system_with_sim_step_ec(jvalue!({
            "name": "campo_sim_manager_sync"
        }))
        .expect("System setup should succeed");

        {
            let mut cb = system.core_broker().lock_mut().unwrap();
            let worker = cb.worker_mut();

            let factory = process_factory_create(
                ProcessManifest::new("sync_counter").add_int_arg("slot", "slot", 0),
                step_counter_fn,
            )
            .unwrap();
            worker
                .store_mut()
                .processes
                .register_factory("sync_counter", factory)
                .unwrap();

            let p_all = worker
                .create_process(
                    &ProcessManifest::new("sync_counter")
                        .name("p_all")
                        .add_int_arg("slot", "slot", slot_all),
                )
                .unwrap();
            let p_sub = worker
                .create_process(
                    &ProcessManifest::new("sync_counter")
                        .name("p_sub")
                        .add_int_arg("slot", "slot", slot_sub),
                )
                .unwrap();

            // Physics dt = 0.01s (100Hz). Sub-rate EC = 25Hz (period = 0.04s -> every 4 steps).
            let ec_all = worker
                .create_ec(&ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME).name("ec_all"))
                .unwrap();
            let ec_sub = worker
                .create_ec(
                    &ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME)
                        .name("ec_25hz")
                        .with("rate", 25.0),
                )
                .unwrap();

            ec_all.lock().unwrap().bind(p_all).unwrap();
            ec_sub.lock().unwrap().bind(p_sub).unwrap();
            ec_all.lock().unwrap().start().unwrap();
            ec_sub.lock().unwrap().start().unwrap();
        }

        driver_tx.send(step_driver).unwrap();
        let _ = keep_rx.recv();
    });

    let step_driver = driver_rx.recv().expect("System setup panicked on thread");

    let manager = SimManager::with_factory_and_observer(
        Box::new(|| Box::new(sim_physics::RapierPhysicsEngine::new())),
        0.01,
        Some(step_driver),
    )
    .expect("SimManager should initialize");

    // 1. Paused: wall-clock time passes, zero executions.
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_eq!(count_all.load(Ordering::SeqCst), 0);
    assert_eq!(count_sub.load(Ordering::SeqCst), 0);

    // 2. Step 10 steps (10 * 0.01s = 0.10s): ec_all fires 10 times, ec_25hz fires 2 times (at 4 and 8).
    manager
        .step(10, None)
        .await
        .expect("step(10) should succeed");
    assert_eq!(count_all.load(Ordering::SeqCst), 10);
    assert_eq!(count_sub.load(Ordering::SeqCst), 2);

    // 3. Reset resets the phase accumulator (2 steps of 0.01s remain discarded, not carried over!).
    manager.reset().await.expect("reset should succeed");
    manager.step(2, None).await.expect("step(2) should succeed");
    assert_eq!(count_all.load(Ordering::SeqCst), 12);
    assert_eq!(
        count_sub.load(Ordering::SeqCst),
        2,
        "reset must clear residual 0.02s phase accumulator so 2 steps do not fire 25Hz EC"
    );
    manager.step(2, None).await.expect("step(2) should succeed");
    assert_eq!(count_all.load(Ordering::SeqCst), 14);
    assert_eq!(count_sub.load(Ordering::SeqCst), 3);

    // 4. Play advances automatically, Pause freezes execution immediately.
    manager.play().await.expect("play should succeed");
    tokio::time::sleep(Duration::from_millis(55)).await;
    manager.pause().await.expect("pause should succeed");

    let count_at_pause = count_all.load(Ordering::SeqCst);
    assert!(
        count_at_pause > 14,
        "playing simulation must advance SimStepEC executions, got {count_at_pause}"
    );
    tokio::time::sleep(Duration::from_millis(40)).await;
    assert_eq!(
        count_all.load(Ordering::SeqCst),
        count_at_pause,
        "paused simulation must not fire SimStepEC"
    );

    let _ = keep_tx.send(());
    let _ = sys_thread.join();
}

#[tokio::test]
async fn campo_server_app_wires_system_sim_step_ec_to_rest_sim_endpoints() {
    let temp = TempDir::new("campo_sim_step_ec_app");
    let (app, state) = create_app_with_state(AppConfig {
        static_dir: None,
        data_dir: temp.path.clone(),
    })
    .expect("create_app_with_state should succeed");

    // Verify SimStepEC factory is registered in the server's juiz System.
    let factories = state
        .system()
        .ec_factory_types()
        .await
        .expect("ec_factory_types should succeed");
    assert!(
        factories.iter().any(|t| t == SIM_STEP_EC_TYPE_NAME),
        "expected SimStepEC in registered EC factories, got {factories:?}"
    );

    // Register & bind a test process inside the server's juiz System onto a 30Hz SimStepEC.
    let (slot, counter) = new_counter_slot();
    state
        .system()
        .register_process_fn(
            ProcessManifest::new("app_step_counter").add_int_arg("slot", "slot", 0),
            step_counter_fn,
        )
        .await
        .expect("register_process_fn failed");
    let proc_id = state
        .system()
        .create_process(
            ProcessManifest::new("app_step_counter")
                .name("app_counter0")
                .add_int_arg("slot", "slot", slot),
        )
        .await
        .expect("create_process failed");
    let ec_id = state
        .system()
        .create_sim_step_ec("app_sim_ec0", Some(30.0))
        .await
        .expect("create_sim_step_ec failed");
    state
        .system()
        .bind_ec(ec_id.clone(), proc_id)
        .await
        .expect("bind_ec failed");
    state
        .system()
        .start_ec(ec_id.clone())
        .await
        .expect("start_ec failed");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, app).await.unwrap();
    });
    let base_url = format!("http://{addr}");
    let client = reqwest::Client::new();

    // Default server dt = 1/60s. Stepping 6 steps via HTTP POST /api/sim/step should fire 30Hz EC 3 times.
    let resp = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 6 }))
        .send()
        .await
        .expect("POST /api/sim/step failed");
    assert_eq!(resp.status(), StatusCode::OK);
    assert_eq!(counter.load(Ordering::SeqCst), 3);

    // Stopping the EC via SystemHandle prevents further firing on subsequent /api/sim/step calls.
    state.system().stop_ec(ec_id).await.expect("stop_ec failed");
    let resp2 = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 6 }))
        .send()
        .await
        .expect("POST /api/sim/step failed");
    assert_eq!(resp2.status(), StatusCode::OK);
    assert_eq!(counter.load(Ordering::SeqCst), 3);
}
