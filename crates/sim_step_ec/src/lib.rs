use std::cell::Cell;
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex, OnceLock, RwLock, Weak};

use juiz_core::anyhow;
use juiz_core::prelude::*;
use juiz_core::{
    ExecutionContext, ExecutionContextCore, ExecutionContextFactory, ExecutionContextState,
};

/// Registered `juiz` ExecutionContext type name for physics-step-synchronized execution.
pub const SIM_STEP_EC_TYPE_NAME: &str = "SimStepEC";

fn invalid_value_err(message: impl Into<String>) -> anyhow::Error {
    anyhow::Error::from(JuizError::InvalidValueError {
        message: message.into(),
    })
}

fn validate_positive_dt(dt: f64) -> JuizResult<()> {
    if !dt.is_finite() || dt <= 0.0 {
        return Err(invalid_value_err(format!(
            "SimStepEC: dt must be a finite positive number in seconds, got {dt}"
        )));
    }
    Ok(())
}

fn period_from_rate(rate: f64) -> JuizResult<f64> {
    if !rate.is_finite() || rate <= 0.0 {
        return Err(invalid_value_err(format!(
            "SimStepEC: rate must be a finite positive number in Hz, got {rate}"
        )));
    }
    let period = 1.0 / rate;
    match std::time::Duration::try_from_secs_f64(period) {
        Ok(d) if !d.is_zero() => Ok(period),
        _ => Err(invalid_value_err(format!(
            "SimStepEC: rate {rate} Hz cannot be converted to a valid positive period"
        ))),
    }
}

#[derive(Default)]
struct SimStepDriverState {
    sim_time: f64,
    total_steps: u64,
    ecs: Vec<Weak<RwLock<SimStepEC>>>,
}

/// Coordinates deterministic step execution across one or more [`SimStepEC`] instances.
#[derive(Clone, Default)]
pub struct SimStepDriver {
    inner: Arc<Mutex<SimStepDriverState>>,
}

impl SimStepDriver {
    pub fn new() -> Self {
        Self::default()
    }

    pub(crate) fn register_ec(&self, ec: &Arc<RwLock<SimStepEC>>) {
        if let Ok(mut guard) = self.inner.lock() {
            guard.ecs.retain(|w| w.strong_count() > 0);
            guard.ecs.push(Arc::downgrade(ec));
        }
    }

    /// Advances simulated time by `dt` seconds and triggers all `STARTED` [`SimStepEC`] instances
    /// whose step schedule is due. Returns the number of ECs that fired during this step.
    pub fn step(&self, dt: f64) -> JuizResult<usize> {
        validate_positive_dt(dt)?;

        let active_ecs: Vec<Arc<RwLock<SimStepEC>>> = {
            let mut guard = self.inner.lock().map_err(|_| {
                anyhow::Error::from(JuizError::ObjectLockError {
                    target: "SimStepDriver".to_string(),
                })
            })?;
            guard.sim_time += dt;
            guard.total_steps += 1;

            let mut alive = Vec::with_capacity(guard.ecs.len());
            guard.ecs.retain(|weak| match weak.upgrade() {
                Some(arc) => {
                    alive.push(arc);
                    true
                }
                None => false,
            });
            alive
        };

        let mut fired_count = 0usize;
        for ec in active_ecs {
            let guard = ec.read().map_err(|_| {
                anyhow::Error::from(JuizError::ObjectLockError {
                    target: "SimStepEC".to_string(),
                })
            })?;
            if guard.on_sim_step(dt)? {
                fired_count += 1;
            }
        }

        Ok(fired_count)
    }

    /// Resets accumulated simulation time, step count, and per-EC rate phase accumulators.
    pub fn reset(&self) -> JuizResult<()> {
        let active_ecs: Vec<Arc<RwLock<SimStepEC>>> = {
            let mut guard = self.inner.lock().map_err(|_| {
                anyhow::Error::from(JuizError::ObjectLockError {
                    target: "SimStepDriver".to_string(),
                })
            })?;
            guard.sim_time = 0.0;
            guard.total_steps = 0;

            let mut alive = Vec::with_capacity(guard.ecs.len());
            guard.ecs.retain(|weak| match weak.upgrade() {
                Some(arc) => {
                    alive.push(arc);
                    true
                }
                None => false,
            });
            alive
        };

        for ec in active_ecs {
            let guard = ec.read().map_err(|_| {
                anyhow::Error::from(JuizError::ObjectLockError {
                    target: "SimStepEC".to_string(),
                })
            })?;
            guard.reset_phase()?;
        }

        Ok(())
    }

    pub fn sim_time(&self) -> f64 {
        self.inner.lock().map(|g| g.sim_time).unwrap_or(0.0)
    }

    pub fn total_steps(&self) -> u64 {
        self.inner.lock().map(|g| g.total_steps).unwrap_or(0)
    }

    pub fn registered_ec_count(&self) -> usize {
        self.inner
            .lock()
            .map(|mut g| {
                g.ecs.retain(|w| w.strong_count() > 0);
                g.ecs.len()
            })
            .unwrap_or(0)
    }
}

#[derive(Default)]
struct SimStepRuntime {
    core: Option<Arc<Mutex<ExecutionContextCore>>>,
    accumulated_dt: f64,
}

/// Physics-step-synchronized `juiz` [`ExecutionContext`].
///
/// Unlike `TimerEC`, `SimStepEC` never spawns a wall-clock sleeping thread (`is_periodic() == false`).
/// Instead, bound `juiz` processes are triggered deterministically when the physics engine steps by `dt`.
pub struct SimStepEC {
    name: String,
    rate: Option<f64>,
    period: Option<f64>,
    runtime: Mutex<SimStepRuntime>,
    exec_count: AtomicU64,
}

impl SimStepEC {
    pub fn new(name: &str, rate: Option<f64>) -> JuizResult<Arc<RwLock<Self>>> {
        Self::with_driver(name, rate, None)
    }

    pub fn with_driver(
        name: &str,
        rate: Option<f64>,
        driver: Option<SimStepDriver>,
    ) -> JuizResult<Arc<RwLock<Self>>> {
        let trimmed = name.trim();
        if trimmed.is_empty() {
            return Err(invalid_value_err("SimStepEC: name must not be empty"));
        }
        let period = match rate {
            Some(r) => Some(period_from_rate(r)?),
            None => None,
        };

        let ec = Arc::new(RwLock::new(Self {
            name: trimmed.to_string(),
            rate,
            period,
            runtime: Mutex::new(SimStepRuntime::default()),
            exec_count: AtomicU64::new(0),
        }));

        if let Some(drv) = driver {
            drv.register_ec(&ec);
        }

        Ok(ec)
    }

    pub fn rate(&self) -> Option<f64> {
        self.rate
    }

    pub fn exec_count(&self) -> u64 {
        self.exec_count.load(Ordering::SeqCst)
    }

    pub fn reset_phase(&self) -> JuizResult<()> {
        let mut rt = self.runtime.lock().map_err(|_| {
            anyhow::Error::from(JuizError::ObjectLockError {
                target: "SimStepEC::runtime".to_string(),
            })
        })?;
        rt.accumulated_dt = 0.0;
        Ok(())
    }

    fn on_sim_step(&self, dt: f64) -> JuizResult<bool> {
        let core_to_execute = {
            let mut rt = self.runtime.lock().map_err(|_| {
                anyhow::Error::from(JuizError::ObjectLockError {
                    target: "SimStepEC::runtime".to_string(),
                })
            })?;

            let Some(core) = rt.core.clone() else {
                return Ok(false);
            };

            let is_started = core
                .lock()
                .map(|c| c.state() == ExecutionContextState::STARTED)
                .unwrap_or(false);
            if !is_started {
                return Ok(false);
            }

            match self.period {
                None => core,
                Some(period) => {
                    rt.accumulated_dt += dt;
                    // Relative tolerance avoids IEEE-754 rounding misses such as 3 * (1.0 / 60.0) < 0.05
                    // while preserving long-term phase accuracy via `accumulated_dt -= period`.
                    let eps = period * 1e-9;
                    if rt.accumulated_dt + eps < period {
                        return Ok(false);
                    }
                    rt.accumulated_dt -= period;
                    if rt.accumulated_dt + eps >= period {
                        rt.accumulated_dt %= period;
                    }
                    core
                }
            }
        };

        self.execute(&core_to_execute)
    }
}

impl ExecutionContext for SimStepEC {
    fn name(&self) -> &str {
        &self.name
    }

    fn type_name(&self) -> &str {
        SIM_STEP_EC_TYPE_NAME
    }

    fn on_starting(&mut self, core: &Arc<Mutex<ExecutionContextCore>>) -> JuizResult<()> {
        let mut rt = self.runtime.lock().map_err(|_| {
            anyhow::Error::from(JuizError::ObjectLockError {
                target: "SimStepEC::runtime".to_string(),
            })
        })?;
        rt.core = Some(Arc::clone(core));
        rt.accumulated_dt = 0.0;
        Ok(())
    }

    fn on_stopping(&mut self, _core: &Arc<Mutex<ExecutionContextCore>>) -> JuizResult<()> {
        let mut rt = self.runtime.lock().map_err(|_| {
            anyhow::Error::from(JuizError::ObjectLockError {
                target: "SimStepEC::runtime".to_string(),
            })
        })?;
        rt.core = None;
        rt.accumulated_dt = 0.0;
        Ok(())
    }

    fn profile(&self) -> JuizResult<Value> {
        let count = self.exec_count();
        match self.rate {
            Some(rate) => Ok(jvalue!({
                "rate": rate,
                "exec_count": count,
            })),
            None => Ok(jvalue!({
                "exec_count": count,
            })),
        }
    }

    fn execute(&self, core: &Arc<Mutex<ExecutionContextCore>>) -> JuizResult<bool> {
        let svc_guard = core
            .lock()
            .map_err(|_| anyhow::Error::from(JuizError::ExecutionContextCanNotLockStateError {}))?;
        svc_guard.svc()?;
        self.exec_count.fetch_add(1, Ordering::SeqCst);
        Ok(true)
    }

    fn is_periodic(&self) -> bool {
        false
    }
}

/// Factory creating [`SimStepEC`] instances bound to a [`SimStepDriver`].
pub struct SimStepECFactory {
    driver: SimStepDriver,
}

impl SimStepECFactory {
    pub fn new() -> Self {
        Self {
            driver: SimStepDriver::new(),
        }
    }

    pub fn with_driver(driver: SimStepDriver) -> Self {
        Self { driver }
    }

    pub fn driver(&self) -> &SimStepDriver {
        &self.driver
    }
}

impl Default for SimStepECFactory {
    fn default() -> Self {
        Self::new()
    }
}

impl ExecutionContextFactory for SimStepECFactory {
    fn type_name(&self) -> &str {
        SIM_STEP_EC_TYPE_NAME
    }

    fn create(&self, manifest: Value) -> JuizResult<Arc<RwLock<dyn ExecutionContext>>> {
        let name = obj_get_str(&manifest, "name")?;
        let rate = match manifest.get("rate") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let r = v.as_f64().ok_or_else(|| {
                    invalid_value_err(format!("SimStepEC: 'rate' must be a number, got {v}"))
                })?;
                Some(r)
            }
        };
        let ec = SimStepEC::with_driver(name, rate, Some(self.driver.clone()))?;
        Ok(ec)
    }
}

// ---------------------------------------------------------------------------
// C ABI bridge for coupling host `SimManager` with `SimStepECFactory` loaded
// inside `juiz_core::prelude::System::setup()` via `plugins.ec_factories`.
// Only primitive integers/floats cross the shared-library boundary.
// ---------------------------------------------------------------------------

static NEXT_DRIVER_ID: AtomicU64 = AtomicU64::new(1);
static DRIVER_REGISTRY: OnceLock<Mutex<HashMap<u64, SimStepDriver>>> = OnceLock::new();

thread_local! {
    static PENDING_DRIVER_ID: Cell<u64> = const { Cell::new(0) };
}

fn driver_registry() -> &'static Mutex<HashMap<u64, SimStepDriver>> {
    DRIVER_REGISTRY.get_or_init(|| Mutex::new(HashMap::new()))
}

#[no_mangle]
pub extern "C" fn sim_step_driver_create() -> u64 {
    let id = NEXT_DRIVER_ID.fetch_add(1, Ordering::SeqCst);
    if let Ok(mut map) = driver_registry().lock() {
        map.insert(id, SimStepDriver::new());
        id
    } else {
        0
    }
}

#[no_mangle]
pub extern "C" fn sim_step_driver_set_pending(driver_id: u64) -> i32 {
    let exists = driver_registry()
        .lock()
        .map(|map| map.contains_key(&driver_id))
        .unwrap_or(false);
    if !exists {
        return -1;
    }
    PENDING_DRIVER_ID.with(|cell| cell.set(driver_id));
    0
}

#[no_mangle]
pub extern "C" fn sim_step_driver_clear_pending() {
    PENDING_DRIVER_ID.with(|cell| cell.set(0));
}

#[no_mangle]
pub extern "C" fn sim_step_driver_step(driver_id: u64, dt: f64) -> i64 {
    let driver = driver_registry()
        .lock()
        .ok()
        .and_then(|map| map.get(&driver_id).cloned());
    let Some(driver) = driver else {
        return -1;
    };
    match driver.step(dt) {
        Ok(fired) => fired as i64,
        Err(_) => -2,
    }
}

#[no_mangle]
pub extern "C" fn sim_step_driver_reset(driver_id: u64) -> i32 {
    let driver = driver_registry()
        .lock()
        .ok()
        .and_then(|map| map.get(&driver_id).cloned());
    let Some(driver) = driver else {
        return -1;
    };
    match driver.reset() {
        Ok(()) => 0,
        Err(_) => -2,
    }
}

#[no_mangle]
pub extern "C" fn sim_step_driver_destroy(driver_id: u64) {
    if let Ok(mut map) = driver_registry().lock() {
        map.remove(&driver_id);
    }
}

/// Entry point invoked by `juiz_core` when loading `sim_step_ec` via `plugins.ec_factories`.
///
/// # Safety
///
/// The caller (`juiz_core::System::setup`) must compile against the same `rustc` toolchain and
/// `juiz_core` crate configuration so that the Rust ABI layout of [`ExecutionContextFactory`]
/// matches across the dynamic library boundary.
#[no_mangle]
pub unsafe extern "Rust" fn execution_context_factory(
) -> JuizResult<Arc<Mutex<dyn ExecutionContextFactory>>> {
    let pending_id = PENDING_DRIVER_ID.with(|cell| cell.replace(0));
    let driver = if pending_id != 0 {
        driver_registry()
            .lock()
            .ok()
            .and_then(|map| map.get(&pending_id).cloned())
            .unwrap_or_default()
    } else {
        SimStepDriver::new()
    };
    Ok(Arc::new(Mutex::new(SimStepECFactory::with_driver(driver))))
}
