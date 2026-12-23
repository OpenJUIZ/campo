use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicI64, Ordering};
use std::time::Duration;

use campo_server::sim_step_ec::{locate_cdylib_path, SIM_STEP_EC_TYPE_NAME};
use campo_server::{create_app_with_state, AppConfig, JuizPluginKind};
use juiz_core::prelude::{jvalue, ContainerManifest, ProcessManifest};
use juiz_core::{ExecutionContextManifest, ExecutionContextState};
use reqwest::StatusCode;
use serde_json::{json, Map, Value};
use tokio::net::TcpListener;

static NEXT_TEST_SEQ: AtomicI64 = AtomicI64::new(100);

fn next_slot() -> i64 {
    NEXT_TEST_SEQ.fetch_add(1, Ordering::SeqCst)
}

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = next_slot();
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

fn percent_encode_path_segment(raw: &str) -> String {
    let mut encoded = String::with_capacity(raw.len() * 2);
    for b in raw.bytes() {
        if b.is_ascii_alphanumeric() || matches!(b, b'-' | b'_' | b'.' | b'~') {
            encoded.push(b as char);
        } else {
            encoded.push_str(&format!("%{b:02X}"));
        }
    }
    encoded
}

fn test_plugin_path_string() -> String {
    let path = locate_cdylib_path("test_juiz_plugin")
        .expect("test_juiz_plugin shared library should be built by cargo test");
    assert!(
        path.is_file(),
        "expected test plugin file at {}",
        path.display()
    );
    path.to_string_lossy().into_owned()
}

#[tokio::test]
async fn system_handle_dynamically_loads_process_container_and_component_plugins_and_syncs_with_sim_steps(
) {
    let _ = test_juiz_plugin::standalone_process::process_factory as *const ();
    let temp = TempDir::new("campo_juiz_handle");
    let (_app, state) = create_app_with_state(AppConfig {
        static_dir: None,
        data_dir: temp.path.clone(),
    })
    .expect("create_app_with_state should succeed");

    let plugin_path = test_plugin_path_string();
    let system = state.system();
    let sim = state.sim_manager();

    // 1. Dynamically load standalone `process_factory` from external cdylib.
    let pf_profile = system
        .load_process_factory("rust", &plugin_path)
        .await
        .expect("load_process_factory should succeed");
    assert_eq!(pf_profile["type_name"], "test_plugin_step_process");

    let slot = next_slot();
    let mut proc_args = Map::new();
    proc_args.insert("slot".to_string(), jvalue!(slot));
    proc_args.insert("delta".to_string(), jvalue!(3));

    let proc_profile = system
        .create_process_with_args(
            ProcessManifest::new("test_plugin_step_process").name("ext_step_proc0"),
            proc_args,
        )
        .await
        .expect("create_process_with_args should succeed");
    let proc_id = proc_profile["identifier"]
        .as_str()
        .expect("process profile must contain identifier")
        .to_string();
    assert_eq!(proc_profile["class_name"], "process");

    let ec_profile = system
        .create_ec(
            ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME).name("ec_every_step"),
            false,
        )
        .await
        .expect("create_ec should succeed");
    assert_eq!(ec_profile.state, ExecutionContextState::STOPPED);
    let ec_id = ec_profile.identifier.clone();

    let bound_profile = system
        .bind_ec_profile(&ec_id, &proc_id)
        .await
        .expect("bind_ec_profile should succeed");
    assert_eq!(bound_profile.targets.len(), 1);

    let started_profile = system
        .start_ec_profile(&ec_id)
        .await
        .expect("start_ec_profile should succeed");
    assert_eq!(started_profile.state, ExecutionContextState::STARTED);

    // Step 5 physics steps -> external process increments slot counter by 3 * 5 = 15.
    sim.step(5, None).await.expect("sim.step(5) should succeed");

    let mut read_args = Map::new();
    read_args.insert("slot".to_string(), jvalue!(slot));
    read_args.insert("delta".to_string(), jvalue!(0));
    let (_, val) = system
        .call_process(&proc_id, read_args.clone())
        .await
        .expect("call_process should succeed");
    assert_eq!(val["count"], 15);

    // Destroying a bound process automatically unbinds it from the EC so further steps do not fire it.
    system
        .destroy_process(&proc_id)
        .await
        .expect("destroy_process should succeed");
    sim.step(4, None).await.expect("sim.step(4) should succeed");

    // Recreate a reader on the same slot to confirm count stayed at 15 after destroy.
    let reader_profile = system
        .create_process_with_args(
            ProcessManifest::new("test_plugin_step_process").name("ext_step_reader"),
            read_args.clone(),
        )
        .await
        .expect("recreating reader process should succeed");
    let reader_id = reader_profile["identifier"].as_str().unwrap().to_string();
    let (_, val_after_destroy) = system
        .execute_process(&reader_id)
        .await
        .expect("execute_process should succeed");
    assert_eq!(val_after_destroy["count"], 15);

    // 2. Dynamically load standalone `container_factory` + `container_process_factory`.
    let cf_profile = system
        .load_container_factory("rust", &plugin_path)
        .await
        .expect("load_container_factory should succeed");
    assert_eq!(cf_profile["type_name"], "test_standalone_container");

    let cpf_profile = system
        .load_container_process_factory("rust", &plugin_path)
        .await
        .expect("load_container_process_factory should succeed");
    assert_eq!(cpf_profile["type_name"], "test_standalone_container_step");

    let mut cont_args = Map::new();
    cont_args.insert("initial_value".to_string(), jvalue!(100));
    let cont_profile = system
        .create_container(
            ContainerManifest::new("test_standalone_container").name("standalone_cont0"),
            cont_args,
            Vec::new(),
        )
        .await
        .expect("create_container should succeed");
    let cont_id = cont_profile["identifier"].as_str().unwrap().to_string();

    let mut cp_args = Map::new();
    cp_args.insert("step".to_string(), jvalue!(5));
    let cp_profile = system
        .create_container_process(
            &cont_id,
            ProcessManifest::new("test_standalone_container_step").name("cstep0"),
            cp_args,
        )
        .await
        .expect("create_container_process should succeed");
    let cp_id = cp_profile["identifier"].as_str().unwrap().to_string();
    assert_eq!(cp_profile["class_name"], "container_process");

    // Bind container process to a 30Hz SimStepEC (fires every 2 steps at 60Hz default dt).
    let ec_30hz = system
        .create_ec(
            ExecutionContextManifest::new(SIM_STEP_EC_TYPE_NAME)
                .name("ec_30hz")
                .with("rate", 30.0),
            true,
        )
        .await
        .expect("create_ec with auto_start=true should succeed");
    assert_eq!(ec_30hz.state, ExecutionContextState::STARTED);
    system
        .bind_ec_profile(&ec_30hz.identifier, &cp_id)
        .await
        .expect("bind container process should succeed");

    sim.step(6, None).await.expect("sim.step(6) should succeed");

    let mut query_cp = Map::new();
    query_cp.insert("step".to_string(), jvalue!(0));
    let (_, cont_state) = system
        .call_process(&cp_id, query_cp)
        .await
        .expect("call container process should succeed");
    assert_eq!(cont_state["ticks"], 3);
    assert_eq!(cont_state["accum"], 115);

    // 3. Dynamically load `component` and verify memoized process output & system_profile.
    let comp_manifest = system
        .load_component("rust", &plugin_path)
        .await
        .expect("load_component should succeed");
    assert_eq!(comp_manifest.type_name, "test_sim_component");

    let mut scale_args = Map::new();
    scale_args.insert("input".to_string(), jvalue!(3.5));
    scale_args.insert("gain".to_string(), jvalue!(4.0));
    let scale_profile = system
        .create_process_with_args(
            ProcessManifest::new("test_component_scale")
                .name("scale0")
                .use_memo(true),
            scale_args,
        )
        .await
        .expect("create component process should succeed");
    let scale_id = scale_profile["identifier"].as_str().unwrap().to_string();

    let before_exec = system
        .get_process_output(&scale_id)
        .await
        .expect("get_process_output before execute should succeed");
    assert!(before_exec.empty);
    assert_eq!(before_exec.output, Value::Null);

    let (_, exec_out) = system
        .execute_process(&scale_id)
        .await
        .expect("execute scale0 should succeed");
    assert_eq!(exec_out, jvalue!(14.0));

    let after_exec = system
        .get_process_output(&scale_id)
        .await
        .expect("get_process_output after execute should succeed");
    assert!(!after_exec.empty);
    assert_eq!(after_exec.output, jvalue!(14.0));

    // Destroying standalone_cont0 also unbinds & destroys its child container process cstep0.
    system
        .destroy_container(&cont_id)
        .await
        .expect("destroy_container should succeed");
    let ec_30hz_after = system
        .get_ec_profile(&ec_30hz.identifier)
        .await
        .expect("get_ec_profile should succeed");
    assert!(
        ec_30hz_after.targets.is_empty(),
        "destroying container must unbind its container processes from ECs"
    );

    let sys_prof = system
        .system_profile()
        .await
        .expect("system_profile should succeed");
    assert_eq!(sys_prof["name"], "campo");
}

#[tokio::test]
async fn rest_juiz_api_loads_external_component_binds_sim_step_ec_and_syncs_with_step_and_play() {
    let _ = test_juiz_plugin::standalone_process::process_factory as *const ();
    let temp = TempDir::new("campo_juiz_rest");
    let app = campo_server::create_app_with_config(AppConfig {
        static_dir: None,
        data_dir: temp.path.clone(),
    })
    .expect("create_app_with_config should succeed");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, app).await.unwrap();
    });
    let base_url = format!("http://{addr}");
    let client = reqwest::Client::new();
    let plugin_path = test_plugin_path_string();

    // 1. GET /api/juiz/system
    let sys_resp = client
        .get(format!("{base_url}/api/juiz/system"))
        .send()
        .await
        .unwrap();
    assert_eq!(sys_resp.status(), StatusCode::OK);
    let sys_json: Value = sys_resp.json().await.unwrap();
    assert_eq!(sys_json["name"], "campo");
    assert!(
        sys_json["ec_factories"]
            .get(SIM_STEP_EC_TYPE_NAME)
            .is_some(),
        "SimStepEC must appear in /api/juiz/system ec_factories: {sys_json}"
    );

    // 2. POST /api/juiz/plugins (dynamically load external component .so)
    let load_resp = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": JuizPluginKind::Component,
            "language": "rust",
            "filepath": plugin_path,
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(load_resp.status(), StatusCode::OK);
    let load_json: Value = load_resp.json().await.unwrap();
    assert_eq!(load_json["kind"], "component");
    assert_eq!(load_json["profile"]["type_name"], "test_sim_component");

    // 3. POST /api/juiz/containers (create integrator container + step0 & get0 child processes)
    let create_cont_resp = client
        .post(format!("{base_url}/api/juiz/containers"))
        .json(&json!({
            "type_name": "test_component_integrator",
            "name": "int0",
            "args": { "initial": 10.0 },
            "processes": [
                {
                    "type_name": "test_component_integrator_step",
                    "name": "step0",
                    "args": { "rate_per_step": 0.5 }
                },
                {
                    "type_name": "test_component_integrator_get",
                    "name": "get0"
                }
            ]
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(create_cont_resp.status(), StatusCode::CREATED);
    let cont_json: Value = create_cont_resp.json().await.unwrap();
    assert_eq!(cont_json["name"], "int0");
    assert_eq!(cont_json["class_name"], "container");
    let cont_processes = cont_json["processes"].as_array().unwrap();
    assert_eq!(cont_processes.len(), 2);

    let step_id = cont_processes
        .iter()
        .find(|p| p["name"] == "step0")
        .and_then(|p| p["identifier"].as_str())
        .expect("step0 identifier must exist")
        .to_string();
    let get_id = cont_processes
        .iter()
        .find(|p| p["name"] == "get0")
        .and_then(|p| p["identifier"].as_str())
        .expect("get0 identifier must exist")
        .to_string();

    // 4. GET /api/juiz/containers & GET /api/juiz/processes
    let containers_list: Vec<Value> = client
        .get(format!("{base_url}/api/juiz/containers"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(containers_list.len(), 1);

    let processes_list: Vec<Value> = client
        .get(format!("{base_url}/api/juiz/processes"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(processes_list.len(), 2);

    // 5. POST /api/juiz/ecs (create 30Hz SimStepEC)
    let create_ec_resp = client
        .post(format!("{base_url}/api/juiz/ecs"))
        .json(&json!({
            "name": "ctrl_ec",
            "rate": 30.0
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(create_ec_resp.status(), StatusCode::CREATED);
    let ec_json: Value = create_ec_resp.json().await.unwrap();
    let ec_id = ec_json["identifier"].as_str().unwrap().to_string();
    assert_eq!(ec_json["state"], "STOPPED");

    // 6. POST /api/juiz/ecs/:id/bind using percent-encoded full juiz identifier
    let encoded_ec_id = percent_encode_path_segment(&ec_id);
    let bind_resp = client
        .post(format!("{base_url}/api/juiz/ecs/{encoded_ec_id}/bind"))
        .json(&json!({ "process_id": step_id }))
        .send()
        .await
        .unwrap();
    assert_eq!(bind_resp.status(), StatusCode::OK);
    let bound_ec_json: Value = bind_resp.json().await.unwrap();
    assert_eq!(bound_ec_json["targets"].as_array().unwrap().len(), 1);

    // Duplicate bind of the same process to the same EC is rejected with 409 Conflict.
    let dup_bind_resp = client
        .post(format!("{base_url}/api/juiz/ecs/{encoded_ec_id}/bind"))
        .json(&json!({ "process_id": step_id }))
        .send()
        .await
        .unwrap();
    assert_eq!(dup_bind_resp.status(), StatusCode::CONFLICT);

    // 7. Start EC via short name `/api/juiz/ecs/ctrl_ec/start`
    let start_resp = client
        .post(format!("{base_url}/api/juiz/ecs/ctrl_ec/start"))
        .send()
        .await
        .unwrap();
    assert_eq!(start_resp.status(), StatusCode::OK);
    let started_json: Value = start_resp.json().await.unwrap();
    assert_eq!(started_json["state"], "STARTED");

    // 8. Step simulation 6 steps at 60Hz -> 30Hz SimStepEC fires 3 times -> value = 10.0 + 3 * 0.5 = 11.5
    let step_sim_resp = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 6 }))
        .send()
        .await
        .unwrap();
    assert_eq!(step_sim_resp.status(), StatusCode::OK);

    let encoded_get_id = percent_encode_path_segment(&get_id);
    let get_exec_resp = client
        .post(format!(
            "{base_url}/api/juiz/processes/{encoded_get_id}/execute"
        ))
        .send()
        .await
        .unwrap();
    assert_eq!(get_exec_resp.status(), StatusCode::OK);
    let get_exec_json: Value = get_exec_resp.json().await.unwrap();
    assert_eq!(get_exec_json["output"]["steps"], 3);
    assert!((get_exec_json["output"]["value"].as_f64().unwrap() - 11.5).abs() < 1e-9);

    // 9. Play simulation briefly, then pause -> steps increase during play and freeze after pause!
    let play_resp = client
        .post(format!("{base_url}/api/sim/play"))
        .send()
        .await
        .unwrap();
    assert_eq!(play_resp.status(), StatusCode::OK);
    tokio::time::sleep(Duration::from_millis(85)).await;
    let pause_resp = client
        .post(format!("{base_url}/api/sim/pause"))
        .send()
        .await
        .unwrap();
    assert_eq!(pause_resp.status(), StatusCode::OK);

    let after_play: Value = client
        .post(format!("{base_url}/api/juiz/processes/get0/call"))
        .json(&json!({}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let steps_at_pause = after_play["output"]["steps"].as_i64().unwrap();
    assert!(
        steps_at_pause > 3,
        "expected play to advance SimStepEC steps beyond 3, got {steps_at_pause}"
    );

    tokio::time::sleep(Duration::from_millis(45)).await;
    let still_paused: Value = client
        .post(format!("{base_url}/api/juiz/processes/get0/call"))
        .json(&json!({}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(still_paused["output"]["steps"], steps_at_pause);

    // 10. Stop EC -> stepping simulation no longer fires step0; unbind & delete EC + container.
    let stop_ec_resp = client
        .post(format!("{base_url}/api/juiz/ecs/ctrl_ec/stop"))
        .send()
        .await
        .unwrap();
    assert_eq!(stop_ec_resp.status(), StatusCode::OK);

    client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 6 }))
        .send()
        .await
        .unwrap();
    let after_stop: Value = client
        .post(format!("{base_url}/api/juiz/processes/get0/call"))
        .json(&json!({}))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(after_stop["output"]["steps"], steps_at_pause);

    let unbind_resp = client
        .post(format!("{base_url}/api/juiz/ecs/ctrl_ec/unbind"))
        .json(&json!({ "process_id": "step0" }))
        .send()
        .await
        .unwrap();
    assert_eq!(unbind_resp.status(), StatusCode::OK);
    let unbound_json: Value = unbind_resp.json().await.unwrap();
    assert!(unbound_json["targets"].as_array().unwrap().is_empty());

    let del_ec_resp = client
        .delete(format!("{base_url}/api/juiz/ecs/ctrl_ec"))
        .send()
        .await
        .unwrap();
    assert_eq!(del_ec_resp.status(), StatusCode::OK);

    let del_cont_resp = client
        .delete(format!("{base_url}/api/juiz/containers/int0"))
        .send()
        .await
        .unwrap();
    assert_eq!(del_cont_resp.status(), StatusCode::OK);

    let ecs_after: Vec<Value> = client
        .get(format!("{base_url}/api/juiz/ecs"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert!(ecs_after.is_empty());

    let containers_after: Vec<Value> = client
        .get(format!("{base_url}/api/juiz/containers"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert!(containers_after.is_empty());
}

#[tokio::test]
async fn rest_juiz_api_returns_appropriate_400_404_and_409_error_responses() {
    let _ = test_juiz_plugin::standalone_process::process_factory as *const ();
    let temp = TempDir::new("campo_juiz_errors");
    let app = campo_server::create_app_with_config(AppConfig {
        static_dir: None,
        data_dir: temp.path.clone(),
    })
    .expect("create_app_with_config should succeed");

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    tokio::spawn(async move {
        axum::serve(listener, app).await.unwrap();
    });
    let base_url = format!("http://{addr}");
    let client = reqwest::Client::new();
    let plugin_path = test_plugin_path_string();

    // Empty filepath -> 400 Bad Request
    let empty_path_resp = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": "process_factory",
            "filepath": "   "
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(empty_path_resp.status(), StatusCode::BAD_REQUEST);

    // Unsupported language -> 400 Bad Request
    let bad_lang_resp = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": "process_factory",
            "language": "cobol",
            "filepath": plugin_path
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(bad_lang_resp.status(), StatusCode::BAD_REQUEST);

    // Missing plugin file -> 404 Not Found
    let missing_file_resp = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": "process_factory",
            "filepath": "/nonexistent/path/libmissing_juiz_plugin.so"
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(missing_file_resp.status(), StatusCode::NOT_FOUND);

    // Creating process with unregistered factory -> 404 Not Found
    let missing_factory_resp = client
        .post(format!("{base_url}/api/juiz/processes"))
        .json(&json!({
            "type_name": "no_such_factory",
            "name": "p0"
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(missing_factory_resp.status(), StatusCode::NOT_FOUND);

    // Unknown EC / process -> 404 Not Found
    let missing_ec_resp = client
        .get(format!("{base_url}/api/juiz/ecs/no_such_ec"))
        .send()
        .await
        .unwrap();
    assert_eq!(missing_ec_resp.status(), StatusCode::NOT_FOUND);

    // Load process_factory once -> 200 OK; loading same factory type_name again -> 409 Conflict
    let ok_load = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": "process_factory",
            "filepath": plugin_path
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(ok_load.status(), StatusCode::OK);

    let dup_load = client
        .post(format!("{base_url}/api/juiz/plugins"))
        .json(&json!({
            "kind": "process_factory",
            "filepath": plugin_path
        }))
        .send()
        .await
        .unwrap();
    assert_eq!(dup_load.status(), StatusCode::CONFLICT);

    // Duplicate EC name -> 409 Conflict
    let ec1 = client
        .post(format!("{base_url}/api/juiz/ecs"))
        .json(&json!({ "name": "dup_ec" }))
        .send()
        .await
        .unwrap();
    assert_eq!(ec1.status(), StatusCode::CREATED);

    let ec2 = client
        .post(format!("{base_url}/api/juiz/ecs"))
        .json(&json!({ "name": "dup_ec" }))
        .send()
        .await
        .unwrap();
    assert_eq!(ec2.status(), StatusCode::CONFLICT);
}
