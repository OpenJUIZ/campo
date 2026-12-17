use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

use juiz_core::prelude::*;
use juiz_core::{
    ExecutionContext, ExecutionContextCore, ExecutionContextFactory, ExecutionContextState,
};
use sim_step_ec::{SimStepDriver, SimStepEC, SimStepECFactory, SIM_STEP_EC_TYPE_NAME};

static NEXT_COUNTER_ID: AtomicU64 = AtomicU64::new(1);
static COUNTERS: OnceLock<Mutex<HashMap<i64, Arc<AtomicU64>>>> = OnceLock::new();

fn counter_registry() -> &'static Mutex<HashMap<i64, Arc<AtomicU64>>> {
    COUNTERS.get_or_init(|| Mutex::new(HashMap::new()))
}

fn counter_process_fn(args: CapsuleMap) -> JuizResult<Capsule> {
    let id = args.get_int("counter_id")?;
    let count = {
        let map = counter_registry().lock().unwrap();
        map.get(&id)
            .expect("counter_id not registered")
            .fetch_add(1, Ordering::SeqCst)
            + 1
    };
    Ok(jvalue!(count).into())
}

fn failing_process_fn(_args: CapsuleMap) -> JuizResult<Capsule> {
    Err(juiz_core::anyhow::Error::from(
        JuizError::InvalidValueError {
            message: "simulated process failure".to_string(),
        },
    ))
}

fn register_counter_process(
    core: &Arc<Mutex<ExecutionContextCore>>,
    proc_name: &str,
) -> Arc<AtomicU64> {
    let counter_id = NEXT_COUNTER_ID.fetch_add(1, Ordering::SeqCst) as i64;
    let counter = Arc::new(AtomicU64::new(0));
    counter_registry()
        .lock()
        .unwrap()
        .insert(counter_id, Arc::clone(&counter));

    let manifest = ProcessManifest::new("sim_step_counter")
        .name(proc_name)
        .add_int_arg("counter_id", "test counter slot", counter_id);
    let process = process_new(manifest, counter_process_fn).expect("failed to create process");
    core.lock()
        .unwrap()
        .bind(ProcessPtr::new(process))
        .expect("failed to bind process");
    counter
}

fn start_ec_core(
    ec: &Arc<std::sync::RwLock<dyn ExecutionContext>>,
) -> Arc<Mutex<ExecutionContextCore>> {
    let core = ExecutionContextCore::new();
    ec.write().unwrap().on_starting(&core).unwrap();
    core.lock()
        .unwrap()
        .state
        .store(ExecutionContextState::STARTED.to_i64(), Ordering::SeqCst);
    core
}

fn stop_ec_core(
    ec: &Arc<std::sync::RwLock<dyn ExecutionContext>>,
    core: &Arc<Mutex<ExecutionContextCore>>,
) {
    ec.write().unwrap().on_stopping(core).unwrap();
    core.lock()
        .unwrap()
        .state
        .store(ExecutionContextState::STOPPED.to_i64(), Ordering::SeqCst);
}

#[test]
fn factory_creates_sim_step_ec_with_expected_metadata() {
    let driver = SimStepDriver::new();
    let factory = SimStepECFactory::with_driver(driver.clone());
    assert_eq!(factory.type_name(), SIM_STEP_EC_TYPE_NAME);

    let ec_every_step = factory
        .create(jvalue!({ "name": "step_ec_all" }))
        .expect("factory should create SimStepEC without rate");
    {
        let guard = ec_every_step.read().unwrap();
        assert_eq!(guard.name(), "step_ec_all");
        assert_eq!(guard.type_name(), SIM_STEP_EC_TYPE_NAME);
        assert!(
            !guard.is_periodic(),
            "SimStepEC must not spawn a wall-clock periodic thread"
        );
        let prof = guard.profile().unwrap();
        assert_eq!(prof["exec_count"], jvalue!(0));
        assert!(prof.get("rate").is_none() || prof["rate"].is_null());
    }

    let ec_with_rate = factory
        .create(jvalue!({ "name": "step_ec_30hz", "rate": 30.0 }))
        .expect("factory should create SimStepEC with rate");
    {
        let guard = ec_with_rate.read().unwrap();
        assert_eq!(guard.name(), "step_ec_30hz");
        let prof = guard.profile().unwrap();
        assert_eq!(prof["rate"], jvalue!(30.0));
        assert_eq!(prof["exec_count"], jvalue!(0));
    }

    assert_eq!(driver.registered_ec_count(), 2);
}

#[test]
fn factory_and_constructor_reject_invalid_parameters() {
    let factory = SimStepECFactory::new();

    // Missing or empty name
    assert!(factory.create(jvalue!({})).is_err());
    assert!(factory.create(jvalue!({ "name": "" })).is_err());
    assert!(factory.create(jvalue!({ "name": "   " })).is_err());
    assert!(SimStepEC::new("", None).is_err());

    // Invalid rates
    for bad_rate in [
        0.0,
        -10.0,
        f64::NAN,
        f64::INFINITY,
        f64::NEG_INFINITY,
        1e308,
    ] {
        assert!(
            SimStepEC::new("bad", Some(bad_rate)).is_err(),
            "rate {bad_rate} should be rejected"
        );
    }
    assert!(factory
        .create(jvalue!({ "name": "bad0", "rate": 0.0 }))
        .is_err());
    assert!(factory
        .create(jvalue!({ "name": "bad_neg", "rate": -5.0 }))
        .is_err());
    assert!(factory
        .create(jvalue!({ "name": "bad_str", "rate": "60hz" }))
        .is_err());

    // Invalid dt on driver.step
    let driver = SimStepDriver::new();
    for bad_dt in [0.0, -0.01, f64::NAN, f64::INFINITY] {
        assert!(
            driver.step(bad_dt).is_err(),
            "dt {bad_dt} should be rejected"
        );
    }
}

#[test]
fn sim_step_ec_fires_every_step_only_while_started() {
    let driver = SimStepDriver::new();
    let factory = SimStepECFactory::with_driver(driver.clone());
    let ec = factory
        .create(jvalue!({ "name": "ec_every" }))
        .expect("create failed");

    let core = ExecutionContextCore::new();
    let counter = register_counter_process(&core, "proc_every");

    // Before starting (STOPPED): stepping physics must NOT fire the process.
    let fired = driver.step(1.0 / 60.0).expect("step failed");
    assert_eq!(fired, 0);
    assert_eq!(counter.load(Ordering::SeqCst), 0);

    // Start the EC
    ec.write().unwrap().on_starting(&core).unwrap();
    core.lock()
        .unwrap()
        .state
        .store(ExecutionContextState::STARTED.to_i64(), Ordering::SeqCst);

    // Advance 5 physics steps -> fires exactly 5 times regardless of wall-clock time
    for i in 1..=5 {
        let fired = driver.step(0.01).expect("step failed");
        assert_eq!(fired, 1);
        assert_eq!(counter.load(Ordering::SeqCst), i);
    }
    assert!((driver.sim_time() - (1.0 / 60.0 + 0.05)).abs() < 1e-12);
    assert_eq!(driver.total_steps(), 6);
    assert_eq!(
        ec.read().unwrap().profile().unwrap()["exec_count"],
        jvalue!(5)
    );

    // Stop the EC -> subsequent physics steps must NOT fire the process
    stop_ec_core(&ec, &core);
    let fired_after_stop = driver.step(0.01).expect("step failed");
    assert_eq!(fired_after_stop, 0);
    assert_eq!(counter.load(Ordering::SeqCst), 5);
}

#[test]
fn sim_step_ec_respects_rate_using_simulated_dt_without_fp_drift() {
    let driver = SimStepDriver::new();
    let factory = SimStepECFactory::with_driver(driver.clone());

    // Physics runs at 60 Hz (dt = 1/60 s).
    // EC 1 runs at 20 Hz (period = 1/20 = 0.05 s -> every 3 physics steps).
    // Note: 3 * (1.0 / 60.0) in IEEE-754 f64 is 0.049999999999999996 (< 0.05),
    // so SimStepEC must handle floating-point rounding accurately!
    // EC 2 runs at 10 Hz (period = 0.1 s -> every 6 physics steps).
    // EC 3 runs every step (no rate -> 60 times in 60 steps).
    let ec_20hz = factory
        .create(jvalue!({ "name": "ec_20hz", "rate": 20.0 }))
        .unwrap();
    let ec_10hz = factory
        .create(jvalue!({ "name": "ec_10hz", "rate": 10.0 }))
        .unwrap();
    let ec_every = factory.create(jvalue!({ "name": "ec_60hz" })).unwrap();

    let core_20 = start_ec_core(&ec_20hz);
    let core_10 = start_ec_core(&ec_10hz);
    let core_every = start_ec_core(&ec_every);

    let count_20 = register_counter_process(&core_20, "p20");
    let count_10 = register_counter_process(&core_10, "p10");
    let count_every = register_counter_process(&core_every, "p60");

    let dt = 1.0 / 60.0;
    for step_idx in 1..=60 {
        driver.step(dt).unwrap();
        assert_eq!(
            count_20.load(Ordering::SeqCst),
            step_idx / 3,
            "at step {step_idx}, 20Hz EC should have fired {} times",
            step_idx / 3
        );
        assert_eq!(
            count_10.load(Ordering::SeqCst),
            step_idx / 6,
            "at step {step_idx}, 10Hz EC should have fired {} times",
            step_idx / 6
        );
        assert_eq!(count_every.load(Ordering::SeqCst), step_idx);
    }

    // Resetting the driver clears sim_time, total_steps, and accumulated phase.
    driver.reset().unwrap();
    assert_eq!(driver.sim_time(), 0.0);
    assert_eq!(driver.total_steps(), 0);

    // Stepping 2 times (2/60 s < 0.05 s) after reset must not prematurely fire 20Hz EC.
    driver.step(dt).unwrap();
    driver.step(dt).unwrap();
    assert_eq!(count_20.load(Ordering::SeqCst), 20);
    // 3rd step after reset reaches 0.05 s -> fires once more (21).
    driver.step(dt).unwrap();
    assert_eq!(count_20.load(Ordering::SeqCst), 21);
}

#[test]
fn direct_execute_runs_bound_process_and_propagates_errors() {
    let ec = SimStepEC::new("direct_ec", None).unwrap();
    let core = ExecutionContextCore::new();
    let counter = register_counter_process(&core, "direct_proc");

    let keep_going = ec.read().unwrap().execute(&core).unwrap();
    assert!(keep_going);
    assert_eq!(counter.load(Ordering::SeqCst), 1);
    assert_eq!(ec.read().unwrap().exec_count(), 1);

    // Binding a failing process propagates the error
    let fail_core = ExecutionContextCore::new();
    let fail_proc = process_new(
        ProcessManifest::new("fail_type").name("fail_inst"),
        failing_process_fn,
    )
    .unwrap();
    fail_core
        .lock()
        .unwrap()
        .bind(ProcessPtr::new(fail_proc))
        .unwrap();

    assert!(ec.read().unwrap().execute(&fail_core).is_err());
}
