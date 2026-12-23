use std::collections::HashMap;
use std::sync::Arc;

use juiz_core::anyhow::{self, anyhow, Context, Result};
use juiz_core::prelude::{
    jvalue, process_factory_create, CapsuleMap, CapsulePtr, ComponentManifest, ContainerIdentifier,
    ContainerManifest, ContainerProfile, ContainerPtr, CoreWorker, Identifier, JuizError,
    JuizObject, ProcessBodyFunctionType, ProcessManifest, ProcessProfile, ProcessPtr, System,
    Value,
};
use juiz_core::{ExecutionContextManifest, ExecutionContextProfile};
use serde::{Deserialize, Serialize};
use serde_json::Map;
use tokio::sync::{mpsc, oneshot};

use crate::sim_step_ec::{
    build_system_with_sim_step_ec, PluginSimStepDriver, SIM_STEP_EC_TYPE_NAME,
};

/// Dynamic `juiz` plugin entry-point categories supported by [`SystemHandle::load_plugin`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JuizPluginKind {
    ProcessFactory,
    ContainerFactory,
    ContainerProcessFactory,
    Component,
}

/// Memoized output snapshot of a `juiz` process or container process.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ProcessOutputSnapshot {
    pub identifier: String,
    pub empty: bool,
    pub output: Value,
}

type ChildProcessSpec = (ProcessManifest, Map<String, Value>);

enum SystemCommand {
    GetProfileName(oneshot::Sender<String>),
    GetSystemProfile(oneshot::Sender<Result<Value>>),
    ListEcFactoryTypes(oneshot::Sender<Result<Vec<String>>>),
    LoadPlugin {
        kind: JuizPluginKind,
        language: String,
        filepath: String,
        reply: oneshot::Sender<Result<Value>>,
    },
    LoadComponent {
        language: String,
        filepath: String,
        reply: oneshot::Sender<Result<ComponentManifest>>,
    },
    RegisterProcessFn {
        manifest: Box<ProcessManifest>,
        function: ProcessBodyFunctionType,
        reply: oneshot::Sender<Result<()>>,
    },
    CreateProcess {
        manifest: Box<ProcessManifest>,
        reply: oneshot::Sender<Result<Identifier>>,
    },
    CreateProcessWithArgs {
        manifest: Box<ProcessManifest>,
        args: Map<String, Value>,
        reply: oneshot::Sender<Result<Value>>,
    },
    ListProcesses(oneshot::Sender<Result<Vec<Value>>>),
    GetProcessProfile {
        id_or_name: String,
        reply: oneshot::Sender<Result<Value>>,
    },
    CallProcess {
        id_or_name: String,
        args: Map<String, Value>,
        reply: oneshot::Sender<Result<(String, Value)>>,
    },
    ExecuteProcess {
        id_or_name: String,
        reply: oneshot::Sender<Result<(String, Value)>>,
    },
    GetProcessOutput {
        id_or_name: String,
        reply: oneshot::Sender<Result<ProcessOutputSnapshot>>,
    },
    DestroyProcess {
        id_or_name: String,
        reply: oneshot::Sender<Result<Value>>,
    },
    CreateContainer {
        manifest: Box<ContainerManifest>,
        args: Map<String, Value>,
        child_processes: Vec<ChildProcessSpec>,
        reply: oneshot::Sender<Result<Value>>,
    },
    ListContainers(oneshot::Sender<Result<Vec<Value>>>),
    GetContainerProfile {
        id_or_name: String,
        reply: oneshot::Sender<Result<Value>>,
    },
    CreateContainerProcess {
        container_id_or_name: String,
        manifest: Box<ProcessManifest>,
        args: Map<String, Value>,
        reply: oneshot::Sender<Result<Value>>,
    },
    DestroyContainer {
        id_or_name: String,
        reply: oneshot::Sender<Result<Value>>,
    },
    CreateSimStepEc {
        name: String,
        rate: Option<f64>,
        reply: oneshot::Sender<Result<Identifier>>,
    },
    CreateEc {
        manifest: Box<ExecutionContextManifest>,
        auto_start: bool,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    ListEcs(oneshot::Sender<Result<Vec<ExecutionContextProfile>>>),
    GetEcProfile {
        ec_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    BindEc {
        ec_id: Identifier,
        process_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
    BindEcProfile {
        ec_id_or_name: String,
        process_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    UnbindEcProfile {
        ec_id_or_name: String,
        process_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    StartEc {
        ec_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
    StartEcProfile {
        ec_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    StopEc {
        ec_id: Identifier,
        reply: oneshot::Sender<Result<()>>,
    },
    StopEcProfile {
        ec_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
    DestroyEc {
        ec_id_or_name: String,
        reply: oneshot::Sender<Result<ExecutionContextProfile>>,
    },
}

fn process_profile_to_value(profile: &ProcessProfile) -> Result<Value> {
    let id = profile.identifier();
    let class_name = id.class_name.clone();
    let mut value = serde_json::to_value(profile)?;
    if let Some(obj) = value.as_object_mut() {
        obj.insert("identifier".to_string(), jvalue!(id.to_string()));
        obj.insert("class_name".to_string(), jvalue!(class_name));
    }
    Ok(value)
}

fn container_profile_to_value(profile: &ContainerProfile) -> Result<Value> {
    let id = profile.identifier();
    let class_name = id.class_name.clone();
    let processes = profile
        .processes
        .iter()
        .map(process_profile_to_value)
        .collect::<Result<Vec<Value>>>()?;
    let mut value = serde_json::to_value(profile)?;
    if let Some(obj) = value.as_object_mut() {
        obj.insert("identifier".to_string(), jvalue!(id.to_string()));
        obj.insert("class_name".to_string(), jvalue!(class_name));
        obj.insert("processes".to_string(), Value::Array(processes));
    }
    Ok(value)
}

fn capsule_to_json(capsule: CapsulePtr) -> Result<Value> {
    if capsule.is_empty()? || capsule.is_none_marked() {
        return Ok(Value::Null);
    }
    capsule.extract_value()
}

fn normalize_language(language: &str) -> Result<String> {
    let trimmed = language.trim().to_ascii_lowercase();
    if trimmed.is_empty() {
        return Ok("rust".to_string());
    }
    if trimmed == "c++" {
        return Ok("cpp".to_string());
    }
    Ok(trimmed)
}

fn validate_plugin_filepath(filepath: &str) -> Result<String> {
    let trimmed = filepath.trim();
    if trimmed.is_empty() {
        return Err(anyhow::Error::from(JuizError::InvalidArgumentError {
            message: "plugin filepath must not be empty".to_string(),
        }));
    }
    Ok(trimmed.to_string())
}

fn apply_initial_args(proc_ptr: &ProcessPtr, args: &Map<String, Value>) -> Result<()> {
    for (arg_name, value) in args {
        proc_ptr
            .lock_mut()?
            .p_apply(arg_name, value.clone().into())
            .with_context(|| format!("failed to p_apply initial argument '{arg_name}'"))?;
    }
    Ok(())
}

fn ensure_process_name(mut manifest: ProcessManifest) -> ProcessManifest {
    let needs_default = manifest
        .name
        .as_deref()
        .map(|s| s.trim().is_empty())
        .unwrap_or(true);
    if needs_default {
        manifest.name = Some(format!("{}0", manifest.type_name));
    }
    manifest
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ResolvedProcessKind {
    Process,
    ContainerProcess,
}

fn resolve_process(
    worker: &CoreWorker,
    id_or_name: &str,
) -> Result<(ResolvedProcessKind, ProcessPtr)> {
    let key = id_or_name.trim();
    if key.is_empty() {
        return Err(anyhow::Error::from(JuizError::InvalidArgumentError {
            message: "process identifier must not be empty".to_string(),
        }));
    }

    let store = worker.store();
    if let Ok(p) = store.processes.get(&key.to_string()) {
        return Ok((ResolvedProcessKind::Process, p.clone()));
    }
    if let Ok(cp) = store.container_processes.get(&key.to_string()) {
        return Ok((ResolvedProcessKind::ContainerProcess, cp.clone()));
    }

    if !key.contains("://") {
        let mut matches: Vec<(ResolvedProcessKind, ProcessPtr)> = Vec::new();
        for p in store.processes.objects().values() {
            if p.identifier().name == key {
                matches.push((ResolvedProcessKind::Process, p.clone()));
            }
        }
        for cp in store.container_processes.objects().values() {
            if cp.identifier().name == key {
                matches.push((ResolvedProcessKind::ContainerProcess, cp.clone()));
            }
        }
        match matches.len() {
            1 => return Ok(matches.remove(0)),
            n if n > 1 => {
                return Err(anyhow::Error::from(JuizError::InvalidValueError {
                    message: format!(
                        "process name '{key}' is ambiguous ({n} matches); specify full identifier"
                    ),
                }));
            }
            _ => {}
        }
    }

    Err(anyhow::Error::from(
        JuizError::ProcessCanNotFoundByIdError {
            id: key.to_string(),
        },
    ))
}

fn resolve_container(worker: &CoreWorker, id_or_name: &str) -> Result<ContainerPtr> {
    let key = id_or_name.trim();
    if key.is_empty() {
        return Err(anyhow::Error::from(JuizError::InvalidArgumentError {
            message: "container identifier must not be empty".to_string(),
        }));
    }

    let store = worker.store();
    if let Ok(c) = store.containers.get(&key.to_string()) {
        return Ok(c.clone());
    }

    if !key.contains("://") {
        let matches: Vec<ContainerPtr> = store
            .containers
            .objects()
            .values()
            .filter(|c| c.identifier().name == key)
            .cloned()
            .collect();
        match matches.len() {
            1 => return Ok(matches[0].clone()),
            n if n > 1 => {
                return Err(anyhow::Error::from(JuizError::InvalidValueError {
                    message: format!(
                        "container name '{key}' is ambiguous ({n} matches); specify full identifier"
                    ),
                }));
            }
            _ => {}
        }
    }

    Err(anyhow::Error::from(
        JuizError::ContainerCanNotFoundByIdError {
            id: key.to_string(),
        },
    ))
}

fn resolve_ec_id(worker: &CoreWorker, id_or_name: &str) -> Result<Identifier> {
    let key = id_or_name.trim();
    if key.is_empty() {
        return Err(anyhow::Error::from(JuizError::InvalidArgumentError {
            message: "ExecutionContext identifier must not be empty".to_string(),
        }));
    }

    let ecs = &worker.store().ecs;
    let key_id = key.to_string();
    if ecs.objects().contains_key(&key_id) {
        return Ok(key_id);
    }

    if !key.contains("://") {
        let mut matches = Vec::new();
        for (id, ec) in ecs.objects() {
            let name_matches = ec.lock().ok().is_some_and(|guard| guard.name() == key);
            if name_matches {
                matches.push(id.clone());
            }
        }
        match matches.len() {
            1 => return Ok(matches.remove(0)),
            n if n > 1 => {
                return Err(anyhow::Error::from(JuizError::InvalidValueError {
                    message: format!(
                        "ExecutionContext name '{key}' is ambiguous ({n} matches); specify full identifier"
                    ),
                }));
            }
            _ => {}
        }
    }

    Err(anyhow::Error::from(JuizError::ObjectCanNotFoundByIdError {
        id: key_id,
    }))
}

fn unbind_process_from_all_ecs(worker: &CoreWorker, proc_ptr: &ProcessPtr) {
    let proc_id = proc_ptr.identifier();
    for ec in worker.store().ecs.objects().values() {
        if let Ok(mut guard) = ec.lock() {
            let _ = guard.unbind(proc_id.clone());
        }
    }
}

fn bind_ec_inner(
    worker: &CoreWorker,
    ec_id_or_name: &str,
    process_id_or_name: &str,
) -> Result<ExecutionContextProfile> {
    let ec_id = resolve_ec_id(worker, ec_id_or_name)?;
    let (_, proc_ptr) = resolve_process(worker, process_id_or_name)?;
    let proc_identifier = proc_ptr.identifier();

    let current_profile = worker.store().ecs.profile(&ec_id)?;
    if current_profile.targets.contains(&proc_identifier) {
        return Err(anyhow::Error::from(
            JuizError::ObjectAlreadyRegisteredError {
                message: format!(
                    "process '{}' is already bound to ExecutionContext '{ec_id}'",
                    proc_identifier
                ),
            },
        ));
    }

    let ec = worker.store().ecs.get(&ec_id)?;
    ec.lock()
        .map_err(|_| anyhow!("failed to lock ExecutionContext '{ec_id}'"))?
        .bind(proc_ptr)?;

    worker.store().ecs.profile(&ec_id)
}

fn create_container_process_inner(
    worker: &mut CoreWorker,
    container: ContainerPtr,
    manifest: ProcessManifest,
    args: Map<String, Value>,
) -> Result<ProcessPtr> {
    let manifest = ensure_process_name(manifest);
    let proc_ptr = worker.create_container_process(container, &manifest)?;
    if let Err(err) = apply_initial_args(&proc_ptr, &args) {
        let pid = proc_ptr.identifier();
        let _ = worker.destroy_container_process(&pid);
        return Err(err);
    }
    Ok(proc_ptr)
}

fn handle_system_command(
    system: &System,
    cmd: SystemCommand,
    last_outputs: &mut HashMap<String, Value>,
) {
    match cmd {
        SystemCommand::GetProfileName(reply) => {
            let name = system
                .core_broker()
                .lock()
                .ok()
                .and_then(|cb| {
                    cb.worker()
                        .store()
                        .manifest_ref()
                        .get("name")
                        .and_then(|n| n.as_str())
                        .map(ToString::to_string)
                })
                .or_else(|| {
                    system.profile_full().ok().and_then(|v| {
                        v.get("name")
                            .and_then(|n| n.as_str())
                            .map(ToString::to_string)
                    })
                })
                .unwrap_or_else(|| "juiz_system".to_string());
            let _ = reply.send(name);
        }
        SystemCommand::GetSystemProfile(reply) => {
            let res = (|| -> Result<Value> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let store = worker.store();
                let name = store
                    .manifest_ref()
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("campo")
                    .to_string();
                let mut store_profile = store.profile_full()?;
                if let Some(obj) = store_profile.as_object_mut() {
                    obj.insert("name".to_string(), jvalue!(name));
                    obj.insert(
                        "uuid".to_string(),
                        jvalue!(worker.system_uuid().to_string()),
                    );
                }
                Ok(store_profile)
            })();
            let _ = reply.send(res);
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
        SystemCommand::LoadPlugin {
            kind,
            language,
            filepath,
            reply,
        } => {
            let res = (|| -> Result<Value> {
                let lang = normalize_language(&language)?;
                let path = validate_plugin_filepath(&filepath)?;
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                match kind {
                    JuizPluginKind::ProcessFactory => worker.load_process_factory(lang, path),
                    JuizPluginKind::ContainerFactory => worker.load_container_factory(lang, path),
                    JuizPluginKind::ContainerProcessFactory => {
                        worker.load_container_process_factory(lang, path)
                    }
                    JuizPluginKind::Component => {
                        let manifest = worker.load_component(lang, path)?;
                        Ok(serde_json::to_value(manifest)?)
                    }
                }
            })();
            let _ = reply.send(res);
        }
        SystemCommand::LoadComponent {
            language,
            filepath,
            reply,
        } => {
            let res = (|| -> Result<ComponentManifest> {
                let lang = normalize_language(&language)?;
                let path = validate_plugin_filepath(&filepath)?;
                let mut cb = system.core_broker().lock_mut()?;
                cb.worker_mut().load_component(lang, path)
            })();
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
                let manifest = ensure_process_name(*manifest);
                let mut cb = system.core_broker().lock_mut()?;
                let proc_ptr = cb.worker_mut().create_process(&manifest)?;
                Ok(proc_ptr.identifier().to_string())
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CreateProcessWithArgs {
            manifest,
            args,
            reply,
        } => {
            let res = (|| -> Result<Value> {
                let manifest = ensure_process_name(*manifest);
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let proc_ptr = worker.create_process(&manifest)?;
                if let Err(err) = apply_initial_args(&proc_ptr, &args) {
                    let pid = proc_ptr.identifier();
                    let _ = worker.destroy_process(&pid);
                    return Err(err);
                }
                let profile = proc_ptr.lock()?.profile()?;
                process_profile_to_value(&profile)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::ListProcesses(reply) => {
            let res = (|| -> Result<Vec<Value>> {
                let cb = system.core_broker().lock()?;
                let store = cb.worker().store();
                let mut list = store.processes_profile_full()?;
                list.extend(store.container_processes_profile_full()?);
                list.sort_by(|a, b| {
                    let ida = a.get("identifier").and_then(|v| v.as_str()).unwrap_or("");
                    let idb = b.get("identifier").and_then(|v| v.as_str()).unwrap_or("");
                    ida.cmp(idb)
                });
                Ok(list)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::GetProcessProfile { id_or_name, reply } => {
            let res = (|| -> Result<Value> {
                let cb = system.core_broker().lock()?;
                let (_, proc_ptr) = resolve_process(cb.worker(), &id_or_name)?;
                let profile = proc_ptr.lock()?.profile()?;
                process_profile_to_value(&profile)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CallProcess {
            id_or_name,
            args,
            reply,
        } => {
            let res = (|| -> Result<(String, Value)> {
                let cb = system.core_broker().lock()?;
                let (_, proc_ptr) = resolve_process(cb.worker(), &id_or_name)?;
                let id_str = proc_ptr.identifier().to_string();
                let cmap = CapsuleMap::try_from(Value::Object(args))?;
                let out_capsule = proc_ptr.lock()?.call_partial(cmap)?;
                let output = capsule_to_json(out_capsule)?;
                last_outputs.insert(id_str.clone(), output.clone());
                Ok((id_str, output))
            })();
            let _ = reply.send(res);
        }
        SystemCommand::ExecuteProcess { id_or_name, reply } => {
            let res = (|| -> Result<(String, Value)> {
                let cb = system.core_broker().lock()?;
                let (_, proc_ptr) = resolve_process(cb.worker(), &id_or_name)?;
                let id_str = proc_ptr.identifier().to_string();
                let out_capsule = proc_ptr.lock()?.execute()?;
                let output = capsule_to_json(out_capsule)?;
                last_outputs.insert(id_str.clone(), output.clone());
                Ok((id_str, output))
            })();
            let _ = reply.send(res);
        }
        SystemCommand::GetProcessOutput { id_or_name, reply } => {
            let res = (|| -> Result<ProcessOutputSnapshot> {
                let cb = system.core_broker().lock()?;
                let (_, proc_ptr) = resolve_process(cb.worker(), &id_or_name)?;
                let id_str = proc_ptr.identifier().to_string();
                let out_capsule = proc_ptr.lock()?.get_output();
                let memo_empty = out_capsule.is_empty()? || out_capsule.is_none_marked();
                if !memo_empty {
                    let output = out_capsule.extract_value()?;
                    return Ok(ProcessOutputSnapshot {
                        identifier: id_str,
                        empty: false,
                        output,
                    });
                }
                if let Some(cached) = last_outputs.get(&id_str) {
                    return Ok(ProcessOutputSnapshot {
                        identifier: id_str,
                        empty: false,
                        output: cached.clone(),
                    });
                }
                Ok(ProcessOutputSnapshot {
                    identifier: id_str,
                    empty: true,
                    output: Value::Null,
                })
            })();
            let _ = reply.send(res);
        }
        SystemCommand::DestroyProcess { id_or_name, reply } => {
            let res = (|| -> Result<Value> {
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let (kind, proc_ptr) = resolve_process(worker, &id_or_name)?;
                let pid = proc_ptr.identifier();
                last_outputs.remove(&pid.to_string());
                unbind_process_from_all_ecs(worker, &proc_ptr);

                match kind {
                    ResolvedProcessKind::Process => {
                        let removed = worker.destroy_process(&pid)?;
                        let mut guard = removed.lock_mut()?;
                        let prof = guard.profile()?;
                        guard.purge()?;
                        process_profile_to_value(&prof)
                    }
                    ResolvedProcessKind::ContainerProcess => {
                        let prof = worker.destroy_container_process(&pid)?;
                        process_profile_to_value(&prof)
                    }
                }
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CreateContainer {
            manifest,
            args,
            child_processes,
            reply,
        } => {
            let res = (|| -> Result<Value> {
                let type_name = manifest.type_name.trim().to_string();
                if type_name.is_empty() {
                    return Err(anyhow::Error::from(JuizError::InvalidArgumentError {
                        message: "container type_name must not be empty".to_string(),
                    }));
                }
                let name = manifest
                    .name
                    .as_deref()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(ToString::to_string)
                    .unwrap_or_else(|| format!("{type_name}0"));

                let mut cmap = CapsuleMap::try_from(Value::Object(args))?;
                if !manifest.namespace.is_empty() && cmap.get("namespace").is_err() {
                    cmap.insert(
                        "namespace".to_string(),
                        jvalue!(manifest.namespace.clone()).into(),
                    );
                }
                if let (Some(rate), Err(_)) = (manifest.rate, cmap.get("rate")) {
                    cmap.insert("rate".to_string(), jvalue!(rate).into());
                }

                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let container = worker.create_container(&type_name, &name, cmap)?;
                let cid: ContainerIdentifier = container.identifier();

                for (cp_manifest, cp_args) in child_processes {
                    if let Err(err) = create_container_process_inner(
                        worker,
                        container.clone(),
                        cp_manifest,
                        cp_args,
                    ) {
                        let _ = worker.destroy_container(&cid);
                        return Err(err);
                    }
                }

                let profile = worker.store().container_profile(&container)?;
                container_profile_to_value(&profile)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::ListContainers(reply) => {
            let res = (|| -> Result<Vec<Value>> {
                let cb = system.core_broker().lock()?;
                let mut list = cb.worker().store().containers_profile_full()?;
                list.sort_by(|a, b| {
                    let ida = a.get("identifier").and_then(|v| v.as_str()).unwrap_or("");
                    let idb = b.get("identifier").and_then(|v| v.as_str()).unwrap_or("");
                    ida.cmp(idb)
                });
                Ok(list)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::GetContainerProfile { id_or_name, reply } => {
            let res = (|| -> Result<Value> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let container = resolve_container(worker, &id_or_name)?;
                let profile = worker.store().container_profile(&container)?;
                container_profile_to_value(&profile)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::CreateContainerProcess {
            container_id_or_name,
            manifest,
            args,
            reply,
        } => {
            let res = (|| -> Result<Value> {
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let container = resolve_container(worker, &container_id_or_name)?;
                let proc_ptr = create_container_process_inner(worker, container, *manifest, args)?;
                let profile = proc_ptr.lock()?.profile()?;
                process_profile_to_value(&profile)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::DestroyContainer { id_or_name, reply } => {
            let res = (|| -> Result<Value> {
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let container = resolve_container(worker, &id_or_name)?;
                let full_profile = worker.store().container_profile(&container)?;
                let response_json = container_profile_to_value(&full_profile)?;

                for cp in container.processes() {
                    let pid = cp.identifier();
                    last_outputs.remove(&pid.to_string());
                    unbind_process_from_all_ecs(worker, &cp);
                }

                let cid = container.identifier();
                worker.destroy_container(&cid)?;
                Ok(response_json)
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
        SystemCommand::CreateEc {
            manifest,
            auto_start,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let ec = worker.create_ec(&manifest)?;
                let ec_id = ec
                    .lock()
                    .map_err(|_| anyhow!("failed to lock created ExecutionContext"))?
                    .identifier()
                    .clone();
                if auto_start {
                    if let Err(err) = worker.store().ecs.start(&ec_id) {
                        let _ = worker.store_mut().ecs.destroy(&ec_id);
                        return Err(err);
                    }
                }
                worker.store().ecs.profile(&ec_id)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::ListEcs(reply) => {
            let res = (|| -> Result<Vec<ExecutionContextProfile>> {
                let cb = system.core_broker().lock()?;
                let ecs = &cb.worker().store().ecs;
                let mut ids: Vec<Identifier> = ecs.objects().keys().cloned().collect();
                ids.sort();
                ids.iter().map(|id| ecs.profile(id)).collect()
            })();
            let _ = reply.send(res);
        }
        SystemCommand::GetEcProfile {
            ec_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let ec_id = resolve_ec_id(worker, &ec_id_or_name)?;
                worker.store().ecs.profile(&ec_id)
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
                bind_ec_inner(cb.worker(), &ec_id, &process_id).map(|_| ())
            })();
            let _ = reply.send(res);
        }
        SystemCommand::BindEcProfile {
            ec_id_or_name,
            process_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let cb = system.core_broker().lock()?;
                bind_ec_inner(cb.worker(), &ec_id_or_name, &process_id_or_name)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::UnbindEcProfile {
            ec_id_or_name,
            process_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let ec_id = resolve_ec_id(worker, &ec_id_or_name)?;
                let (_, proc_ptr) = resolve_process(worker, &process_id_or_name)?;
                let ec = worker.store().ecs.get(&ec_id)?;
                ec.lock()
                    .map_err(|_| anyhow!("failed to lock ExecutionContext '{ec_id}'"))?
                    .unbind(proc_ptr.identifier())?;
                worker.store().ecs.profile(&ec_id)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::StartEc { ec_id, reply } => {
            let res = (|| -> Result<()> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let resolved = resolve_ec_id(worker, &ec_id)?;
                worker.store().ecs.start(&resolved)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::StartEcProfile {
            ec_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let ec_id = resolve_ec_id(worker, &ec_id_or_name)?;
                worker.store().ecs.start(&ec_id)?;
                worker.store().ecs.profile(&ec_id)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::StopEc { ec_id, reply } => {
            let res = (|| -> Result<()> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let resolved = resolve_ec_id(worker, &ec_id)?;
                worker.store().ecs.stop(&resolved)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::StopEcProfile {
            ec_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let cb = system.core_broker().lock()?;
                let worker = cb.worker();
                let ec_id = resolve_ec_id(worker, &ec_id_or_name)?;
                worker.store().ecs.stop(&ec_id)?;
                worker.store().ecs.profile(&ec_id)
            })();
            let _ = reply.send(res);
        }
        SystemCommand::DestroyEc {
            ec_id_or_name,
            reply,
        } => {
            let res = (|| -> Result<ExecutionContextProfile> {
                let mut cb = system.core_broker().lock_mut()?;
                let worker = cb.worker_mut();
                let ec_id = resolve_ec_id(worker, &ec_id_or_name)?;
                worker.store_mut().ecs.destroy(&ec_id)
            })();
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
    pub(crate) fn spawn() -> Result<(Self, Arc<PluginSimStepDriver>)> {
        let (init_tx, init_rx) = std::sync::mpsc::channel::<Result<Arc<PluginSimStepDriver>>>();
        let (cmd_tx, mut cmd_rx) = mpsc::channel::<SystemCommand>(64);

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

                let mut last_outputs = HashMap::new();
                while let Some(cmd) = cmd_rx.blocking_recv() {
                    handle_system_command(&system, cmd, &mut last_outputs);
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

    /// Returns the embedded `juiz` System store profile (factories, processes, containers, ECs, topics).
    pub async fn system_profile(&self) -> Result<Value> {
        self.request(SystemCommand::GetSystemProfile).await
    }

    pub async fn ec_factory_types(&self) -> Result<Vec<String>> {
        self.request(SystemCommand::ListEcFactoryTypes).await
    }

    /// Dynamically loads an external `juiz` plugin (`process_factory`, `container_factory`,
    /// `container_process_factory`, or `component`) into the embedded `System`.
    pub async fn load_plugin(
        &self,
        kind: JuizPluginKind,
        language: &str,
        filepath: &str,
    ) -> Result<Value> {
        let language = language.to_string();
        let filepath = filepath.to_string();
        self.request(|reply| SystemCommand::LoadPlugin {
            kind,
            language,
            filepath,
            reply,
        })
        .await
    }

    pub async fn load_process_factory(&self, language: &str, filepath: &str) -> Result<Value> {
        self.load_plugin(JuizPluginKind::ProcessFactory, language, filepath)
            .await
    }

    pub async fn load_container_factory(&self, language: &str, filepath: &str) -> Result<Value> {
        self.load_plugin(JuizPluginKind::ContainerFactory, language, filepath)
            .await
    }

    pub async fn load_container_process_factory(
        &self,
        language: &str,
        filepath: &str,
    ) -> Result<Value> {
        self.load_plugin(JuizPluginKind::ContainerProcessFactory, language, filepath)
            .await
    }

    pub async fn load_component(
        &self,
        language: &str,
        filepath: &str,
    ) -> Result<ComponentManifest> {
        let language = language.to_string();
        let filepath = filepath.to_string();
        self.request(|reply| SystemCommand::LoadComponent {
            language,
            filepath,
            reply,
        })
        .await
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

    /// Creates a `juiz` `Process` instance and partially applies initial `args` onto its inlets.
    pub async fn create_process_with_args(
        &self,
        manifest: ProcessManifest,
        args: Map<String, Value>,
    ) -> Result<Value> {
        self.request(|reply| SystemCommand::CreateProcessWithArgs {
            manifest: Box::new(manifest),
            args,
            reply,
        })
        .await
    }

    /// Lists all active `Process` and `ContainerProcess` profiles sorted by identifier.
    pub async fn list_processes(&self) -> Result<Vec<Value>> {
        self.request(SystemCommand::ListProcesses).await
    }

    pub async fn get_process_profile(&self, process_id: &str) -> Result<Value> {
        let id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::GetProcessProfile { id_or_name, reply })
            .await
    }

    /// Calls (`call_partial`) a `Process` or `ContainerProcess` with `args`, returning `(identifier, output)`.
    pub async fn call_process(
        &self,
        process_id: &str,
        args: Map<String, Value>,
    ) -> Result<(String, Value)> {
        let id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::CallProcess {
            id_or_name,
            args,
            reply,
        })
        .await
    }

    /// Executes (`execute()`) a `Process` or `ContainerProcess`, returning `(identifier, output)`.
    pub async fn execute_process(&self, process_id: &str) -> Result<(String, Value)> {
        let id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::ExecuteProcess { id_or_name, reply })
            .await
    }

    /// Reads the memoized `get_output()` of a `Process` or `ContainerProcess` without re-executing it.
    pub async fn get_process_output(&self, process_id: &str) -> Result<ProcessOutputSnapshot> {
        let id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::GetProcessOutput { id_or_name, reply })
            .await
    }

    /// Unbinds a `Process` or `ContainerProcess` from all ExecutionContexts and destroys it.
    pub async fn destroy_process(&self, process_id: &str) -> Result<Value> {
        let id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::DestroyProcess { id_or_name, reply })
            .await
    }

    /// Creates a `Container` instance and any requested child `ContainerProcess` instances atomically.
    pub async fn create_container(
        &self,
        manifest: ContainerManifest,
        args: Map<String, Value>,
        child_processes: Vec<(ProcessManifest, Map<String, Value>)>,
    ) -> Result<Value> {
        self.request(|reply| SystemCommand::CreateContainer {
            manifest: Box::new(manifest),
            args,
            child_processes,
            reply,
        })
        .await
    }

    pub async fn list_containers(&self) -> Result<Vec<Value>> {
        self.request(SystemCommand::ListContainers).await
    }

    pub async fn get_container_profile(&self, container_id: &str) -> Result<Value> {
        let id_or_name = container_id.to_string();
        self.request(|reply| SystemCommand::GetContainerProfile { id_or_name, reply })
            .await
    }

    pub async fn create_container_process(
        &self,
        container_id: &str,
        manifest: ProcessManifest,
        args: Map<String, Value>,
    ) -> Result<Value> {
        let container_id_or_name = container_id.to_string();
        self.request(|reply| SystemCommand::CreateContainerProcess {
            container_id_or_name,
            manifest: Box::new(manifest),
            args,
            reply,
        })
        .await
    }

    pub async fn destroy_container(&self, container_id: &str) -> Result<Value> {
        let id_or_name = container_id.to_string();
        self.request(|reply| SystemCommand::DestroyContainer { id_or_name, reply })
            .await
    }

    pub async fn create_sim_step_ec(&self, name: &str, rate: Option<f64>) -> Result<Identifier> {
        let name = name.to_string();
        self.request(|reply| SystemCommand::CreateSimStepEc { name, rate, reply })
            .await
    }

    pub async fn create_ec(
        &self,
        manifest: ExecutionContextManifest,
        auto_start: bool,
    ) -> Result<ExecutionContextProfile> {
        self.request(|reply| SystemCommand::CreateEc {
            manifest: Box::new(manifest),
            auto_start,
            reply,
        })
        .await
    }

    pub async fn list_ecs(&self) -> Result<Vec<ExecutionContextProfile>> {
        self.request(SystemCommand::ListEcs).await
    }

    pub async fn get_ec_profile(&self, ec_id: &str) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        self.request(|reply| SystemCommand::GetEcProfile {
            ec_id_or_name,
            reply,
        })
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

    pub async fn bind_ec_profile(
        &self,
        ec_id: &str,
        process_id: &str,
    ) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        let process_id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::BindEcProfile {
            ec_id_or_name,
            process_id_or_name,
            reply,
        })
        .await
    }

    pub async fn unbind_ec_profile(
        &self,
        ec_id: &str,
        process_id: &str,
    ) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        let process_id_or_name = process_id.to_string();
        self.request(|reply| SystemCommand::UnbindEcProfile {
            ec_id_or_name,
            process_id_or_name,
            reply,
        })
        .await
    }

    pub async fn start_ec(&self, ec_id: Identifier) -> Result<()> {
        self.request(|reply| SystemCommand::StartEc { ec_id, reply })
            .await
    }

    pub async fn start_ec_profile(&self, ec_id: &str) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        self.request(|reply| SystemCommand::StartEcProfile {
            ec_id_or_name,
            reply,
        })
        .await
    }

    pub async fn stop_ec(&self, ec_id: Identifier) -> Result<()> {
        self.request(|reply| SystemCommand::StopEc { ec_id, reply })
            .await
    }

    pub async fn stop_ec_profile(&self, ec_id: &str) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        self.request(|reply| SystemCommand::StopEcProfile {
            ec_id_or_name,
            reply,
        })
        .await
    }

    pub async fn destroy_ec(&self, ec_id: &str) -> Result<ExecutionContextProfile> {
        let ec_id_or_name = ec_id.to_string();
        self.request(|reply| SystemCommand::DestroyEc {
            ec_id_or_name,
            reply,
        })
        .await
    }
}
