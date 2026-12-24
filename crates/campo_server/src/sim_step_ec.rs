use std::fs;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::SystemTime;

use juiz_core::anyhow::{anyhow, Context, Result};
use juiz_core::prelude::{jvalue, System, Value};
use libloading::Library;

use crate::sim_manager::SimStepObserver;

pub use ::sim_step_ec::{SimStepDriver, SimStepEC, SimStepECFactory, SIM_STEP_EC_TYPE_NAME};

type CreateDriverFn = unsafe extern "C" fn() -> u64;
type SetPendingDriverFn = unsafe extern "C" fn(u64) -> i32;
type ClearPendingDriverFn = unsafe extern "C" fn();
type StepDriverFn = unsafe extern "C" fn(u64, f64) -> i64;
type ResetDriverFn = unsafe extern "C" fn(u64) -> i32;
type DestroyDriverFn = unsafe extern "C" fn(u64);

#[cfg(target_os = "macos")]
const PLUGIN_FILENAME: &str = "libsim_step_ec.dylib";
#[cfg(target_os = "linux")]
const PLUGIN_FILENAME: &str = "libsim_step_ec.so";
#[cfg(target_os = "windows")]
const PLUGIN_FILENAME: &str = "sim_step_ec.dll";

/// Handle driving `SimStepEC` instances loaded inside a `juiz_core::prelude::System`
/// via the `sim_step_ec` dynamic plugin.
pub struct PluginSimStepDriver {
    _lib: Arc<Library>,
    driver_id: u64,
    set_pending_fn: SetPendingDriverFn,
    clear_pending_fn: ClearPendingDriverFn,
    step_fn: StepDriverFn,
    reset_fn: ResetDriverFn,
    destroy_fn: DestroyDriverFn,
}

impl PluginSimStepDriver {
    fn open(plugin_dir: &Path) -> Result<Self> {
        let plugin_file = plugin_dir.join(PLUGIN_FILENAME);
        if !plugin_file.is_file() {
            return Err(anyhow!(
                "SimStepEC plugin shared library not found at {}",
                plugin_file.display()
            ));
        }

        // SAFETY: `plugin_file` is the `sim_step_ec` cdylib built in this workspace
        // exporting C-ABI driver management symbols with primitive-only signatures.
        unsafe {
            let lib = Arc::new(Library::new(&plugin_file).with_context(|| {
                format!("failed to load SimStepEC plugin {}", plugin_file.display())
            })?);
            let create_fn = *lib
                .get::<CreateDriverFn>(b"sim_step_driver_create\0")
                .context("missing symbol sim_step_driver_create")?;
            let set_pending_fn = *lib
                .get::<SetPendingDriverFn>(b"sim_step_driver_set_pending\0")
                .context("missing symbol sim_step_driver_set_pending")?;
            let clear_pending_fn = *lib
                .get::<ClearPendingDriverFn>(b"sim_step_driver_clear_pending\0")
                .context("missing symbol sim_step_driver_clear_pending")?;
            let step_fn = *lib
                .get::<StepDriverFn>(b"sim_step_driver_step\0")
                .context("missing symbol sim_step_driver_step")?;
            let reset_fn = *lib
                .get::<ResetDriverFn>(b"sim_step_driver_reset\0")
                .context("missing symbol sim_step_driver_reset")?;
            let destroy_fn = *lib
                .get::<DestroyDriverFn>(b"sim_step_driver_destroy\0")
                .context("missing symbol sim_step_driver_destroy")?;

            let driver_id = create_fn();
            if driver_id == 0 {
                return Err(anyhow!("failed to allocate SimStepDriver inside plugin"));
            }

            Ok(Self {
                _lib: lib,
                driver_id,
                set_pending_fn,
                clear_pending_fn,
                step_fn,
                reset_fn,
                destroy_fn,
            })
        }
    }

    fn arm_pending(&self) -> Result<()> {
        let rc = unsafe { (self.set_pending_fn)(self.driver_id) };
        if rc == 0 {
            Ok(())
        } else {
            Err(anyhow!(
                "failed to arm pending SimStepDriver id {} (rc={rc})",
                self.driver_id
            ))
        }
    }

    fn clear_pending(&self) {
        unsafe {
            (self.clear_pending_fn)();
        }
    }

    /// Advances the plugin's `SimStepDriver` by `dt` seconds and returns the number of
    /// `STARTED` `SimStepEC` instances that fired.
    pub fn step(&self, dt: f64) -> Result<usize> {
        let rc = unsafe { (self.step_fn)(self.driver_id, dt) };
        if rc >= 0 {
            Ok(rc as usize)
        } else {
            Err(anyhow!(
                "SimStepDriver::step({dt}) failed inside plugin (rc={rc})"
            ))
        }
    }

    /// Resets accumulated simulation time, step count, and per-EC rate phase accumulators.
    pub fn reset(&self) -> Result<()> {
        let rc = unsafe { (self.reset_fn)(self.driver_id) };
        if rc == 0 {
            Ok(())
        } else {
            Err(anyhow!(
                "SimStepDriver::reset() failed inside plugin (rc={rc})"
            ))
        }
    }
}

impl Drop for PluginSimStepDriver {
    fn drop(&mut self) {
        unsafe {
            (self.destroy_fn)(self.driver_id);
        }
    }
}

impl SimStepObserver for PluginSimStepDriver {
    fn on_step(&self, dt: f64) {
        let _ = self.step(dt);
    }

    fn on_reset(&self) {
        let _ = self.reset();
    }
}

impl SimStepObserver for SimStepDriver {
    fn on_step(&self, dt: f64) {
        let _ = self.step(dt);
    }

    fn on_reset(&self) {
        let _ = self.reset();
    }
}

fn file_mtime(path: &Path) -> SystemTime {
    fs::metadata(path)
        .and_then(|m| m.modified())
        .unwrap_or(SystemTime::UNIX_EPOCH)
}

/// Returns the platform-specific shared library filename for `crate_name`
/// (e.g. `libsim_step_ec.so` on Linux, `libsim_step_ec.dylib` on macOS, `sim_step_ec.dll` on Windows).
pub fn cdylib_filename(crate_name: &str) -> String {
    #[cfg(target_os = "macos")]
    {
        format!("lib{crate_name}.dylib")
    }
    #[cfg(target_os = "linux")]
    {
        format!("lib{crate_name}.so")
    }
    #[cfg(target_os = "windows")]
    {
        format!("{crate_name}.dll")
    }
}

fn hashed_cdylib_prefix_suffix(crate_name: &str) -> (String, &'static str) {
    #[cfg(target_os = "macos")]
    {
        (format!("lib{crate_name}-"), ".dylib")
    }
    #[cfg(target_os = "linux")]
    {
        (format!("lib{crate_name}-"), ".so")
    }
    #[cfg(target_os = "windows")]
    {
        (format!("{crate_name}-"), ".dll")
    }
}

fn find_newest_in_cargo_build_dir(
    build_dir: &Path,
    crate_name: &str,
    filename: &str,
) -> Option<PathBuf> {
    let pkg_dir = build_dir.join(crate_name);
    let entries = fs::read_dir(&pkg_dir).ok()?;
    let mut best: Option<(SystemTime, PathBuf)> = None;

    for entry in entries.flatten() {
        let out_dir = entry.path().join("out");
        let candidate = out_dir.join(filename);
        if candidate.is_file() {
            let mtime = file_mtime(&candidate);
            if best.as_ref().is_none_or(|(prev, _)| mtime >= *prev) {
                best = Some((mtime, out_dir));
            }
        }
    }

    best.map(|(_, dir)| dir)
}

fn stage_hashed_plugin_from_deps(
    deps_dir: &Path,
    crate_name: &str,
    filename: &str,
) -> Option<PathBuf> {
    let (prefix, suffix) = hashed_cdylib_prefix_suffix(crate_name);
    let entries = fs::read_dir(deps_dir).ok()?;
    let mut best: Option<(SystemTime, PathBuf)> = None;

    for entry in entries.flatten() {
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
            continue;
        };
        if name.starts_with(&prefix) && name.ends_with(suffix) {
            let mtime = file_mtime(&path);
            if best.as_ref().is_none_or(|(prev, _)| mtime >= *prev) {
                best = Some((mtime, path));
            }
        }
    }

    let (_, newest_file) = best?;
    let stage_dir = std::env::temp_dir().join(format!(
        "campo_plugin_{}_{}",
        crate_name,
        std::process::id()
    ));
    fs::create_dir_all(&stage_dir).ok()?;
    let dest = stage_dir.join(filename);
    let _ = fs::remove_file(&dest);

    #[cfg(unix)]
    if std::os::unix::fs::symlink(&newest_file, &dest).is_ok() {
        return Some(stage_dir);
    }

    fs::copy(&newest_file, &dest).ok()?;
    Some(stage_dir)
}

fn probe_profile_dir(profile_dir: &Path, crate_name: &str, filename: &str) -> Option<PathBuf> {
    if profile_dir.join(filename).is_file() {
        return Some(profile_dir.to_path_buf());
    }
    let build_dir = profile_dir.join("build");
    if build_dir.is_dir() {
        if let Some(found) = find_newest_in_cargo_build_dir(&build_dir, crate_name, filename) {
            return Some(found);
        }
    }
    let deps_dir = profile_dir.join("deps");
    if deps_dir.join(filename).is_file() {
        return Some(deps_dir);
    }
    if deps_dir.is_dir() {
        if let Some(staged) = stage_hashed_plugin_from_deps(&deps_dir, crate_name, filename) {
            return Some(staged);
        }
    }
    None
}

/// Locates the directory containing the compiled shared library for `crate_name`
/// (supporting both standard Cargo `target/<profile>` / `deps` layouts and Cargo build-dir layouts).
pub fn locate_cdylib_dir(crate_name: &str, env_var: Option<&str>) -> Result<PathBuf> {
    let filename = cdylib_filename(crate_name);

    if let Some(var_name) = env_var {
        if let Some(env_dir) = std::env::var_os(var_name).filter(|v| !v.is_empty()) {
            let dir = PathBuf::from(env_dir);
            if dir.join(&filename).is_file() {
                return Ok(dir);
            }
            return Err(anyhow!(
                "{var_name}='{}' does not contain {filename}",
                dir.display()
            ));
        }
    }

    if let Ok(exe_path) = std::env::current_exe() {
        if let Some(exe_dir) = exe_path.parent() {
            if exe_dir.join(&filename).is_file() {
                return Ok(exe_dir.to_path_buf());
            }

            // Walk ancestors to support both standard Cargo (`target/<profile>/deps/<exe>`)
            // and Cargo build-dir layouts (`target/<profile>/build/<pkg>/<hash>/out/<exe>`).
            for ancestor in exe_dir.ancestors() {
                if ancestor.file_name().and_then(|n| n.to_str()) == Some("build") {
                    if let Some(found) =
                        find_newest_in_cargo_build_dir(ancestor, crate_name, &filename)
                    {
                        return Ok(found);
                    }
                }
                if let Some(found) = probe_profile_dir(ancestor, crate_name, &filename) {
                    return Ok(found);
                }
            }
        }
    }

    let docker_default = PathBuf::from("/usr/local/lib/campo");
    if docker_default.join(&filename).is_file() {
        return Ok(docker_default);
    }

    let workspace_target = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target");
    for profile in ["debug", "release"] {
        if let Some(found) =
            probe_profile_dir(&workspace_target.join(profile), crate_name, &filename)
        {
            return Ok(found);
        }
    }

    match env_var {
        Some(var_name) => Err(anyhow!(
            "could not locate {filename} (set {var_name} or build the {crate_name} crate)"
        )),
        None => Err(anyhow!(
            "could not locate {filename} (build the {crate_name} crate)"
        )),
    }
}

/// Locates the full file path to the compiled shared library for `crate_name`.
pub fn locate_cdylib_path(crate_name: &str) -> Result<PathBuf> {
    let dir = locate_cdylib_dir(crate_name, None)?;
    Ok(dir.join(cdylib_filename(crate_name)))
}

/// Locates the directory containing the compiled `sim_step_ec` shared library (`libsim_step_ec.so` / `.dylib` / `.dll`).
pub fn locate_sim_step_ec_plugin_dir() -> Result<PathBuf> {
    locate_cdylib_dir("sim_step_ec", Some("CAMPO_EC_PLUGIN_DIR"))
}

fn enrich_manifest_for_sim_step_ec(mut manifest: Value, plugin_dir: &Path) -> Result<Value> {
    let root = manifest
        .as_object_mut()
        .ok_or_else(|| anyhow!("juiz System manifest must be a JSON object"))?;

    root.entry("name".to_string())
        .or_insert_with(|| jvalue!("campo"));

    // Default `option.http_broker.start` to `false` unless explicitly configured by the caller,
    // preventing port 8000 collisions across concurrent embedded System instances.
    let option = root
        .entry("option".to_string())
        .or_insert_with(|| jvalue!({}));
    if let Some(opt_obj) = option.as_object_mut() {
        opt_obj
            .entry("http_broker".to_string())
            .or_insert_with(|| jvalue!({ "start": false }));
    }

    let plugins = root
        .entry("plugins".to_string())
        .or_insert_with(|| jvalue!({}));
    let plugins_obj = plugins
        .as_object_mut()
        .ok_or_else(|| anyhow!("manifest 'plugins' field must be an object"))?;
    let ec_factories = plugins_obj
        .entry("ec_factories".to_string())
        .or_insert_with(|| jvalue!({}));
    let ec_factories_obj = ec_factories
        .as_object_mut()
        .ok_or_else(|| anyhow!("manifest 'plugins.ec_factories' field must be an object"))?;

    let abs_dir = fs::canonicalize(plugin_dir).unwrap_or_else(|_| plugin_dir.to_path_buf());
    ec_factories_obj.insert(
        "sim_step_ec".to_string(),
        jvalue!({
            "path": abs_dir.to_string_lossy().into_owned(),
        }),
    );

    Ok(manifest)
}

/// Builds and sets up a `juiz_core::prelude::System` with the `SimStepEC` factory registered
/// and coupled to the returned [`PluginSimStepDriver`].
pub fn build_system_with_sim_step_ec(
    manifest: Value,
) -> Result<(System, Arc<PluginSimStepDriver>)> {
    let plugin_dir = locate_sim_step_ec_plugin_dir()?;
    let driver = Arc::new(PluginSimStepDriver::open(&plugin_dir)?);
    let enriched = enrich_manifest_for_sim_step_ec(manifest, &plugin_dir)?;

    driver.arm_pending()?;
    let setup_res = System::new(enriched).and_then(System::setup);
    driver.clear_pending();

    let system = setup_res?;
    Ok((system, driver))
}
