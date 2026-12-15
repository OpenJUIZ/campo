use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use campo_server::AppConfig;
use futures_util::StreamExt;
use reqwest::StatusCode;
use serde_json::{json, Value};
use sim_urdf::{ModelStorage, NewModel};
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;

static TEST_DIR_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempDir {
    path: PathBuf,
}

impl TempDir {
    fn new(prefix: &str) -> Self {
        let id = TEST_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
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

async fn spawn_server_with_data_dir(data_dir: PathBuf) -> String {
    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app_with_config(AppConfig {
        static_dir: None,
        data_dir,
    })
    .expect("failed to create app");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    format!("http://{addr}")
}

fn seed_pendulum_model(storage: &ModelStorage, id: &str) {
    // A fixed base link with a horizontal arm connected by a revolute joint along Y.
    // Under gravity (-Z), the arm swings downward once stepped.
    let urdf = r#"<?xml version="1.0"?>
<robot name="pendulum_bot">
  <link name="base_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.01" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <geometry><box size="0.2 0.2 0.2"/></geometry>
    </collision>
  </link>
  <link name="arm_link">
    <inertial>
      <origin xyz="0.5 0 0" rpy="0 0 0"/>
      <mass value="1.0"/>
      <inertia ixx="0.01" ixy="0" ixz="0" iyy="0.05" iyz="0" izz="0.05"/>
    </inertial>
    <collision>
      <origin xyz="0.5 0 0" rpy="0 0 0"/>
      <geometry><box size="1.0 0.1 0.1"/></geometry>
    </collision>
  </link>
  <joint name="shoulder_joint" type="revolute">
    <parent link="base_link"/>
    <child link="arm_link"/>
    <origin xyz="0 0 1.0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="10.0" velocity="10.0"/>
  </joint>
</robot>"#;

    storage
        .save_model(&NewModel {
            id: id.to_string(),
            name: "Pendulum Bot".to_string(),
            urdf: urdf.to_string(),
            meshes: vec![],
            description: Some("Pendulum test robot".to_string()),
            thumbnail: None,
            initial_pose: None,
        })
        .expect("failed to seed pendulum model");
}

fn seed_falling_box_model(storage: &ModelStorage, id: &str) {
    let urdf = r#"<?xml version="1.0"?>
<robot name="box_bot">
  <link name="box_link">
    <inertial>
      <mass value="1.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
    <collision>
      <geometry><box size="0.4 0.4 0.4"/></geometry>
    </collision>
  </link>
</robot>"#;

    storage
        .save_model(&NewModel {
            id: id.to_string(),
            name: "Box Bot".to_string(),
            urdf: urdf.to_string(),
            meshes: vec![],
            description: None,
            thumbnail: None,
            initial_pose: None,
        })
        .expect("failed to seed box model");
}

fn find_object<'a>(state: &'a Value, id: &str) -> &'a Value {
    state["objects"]
        .as_array()
        .expect("objects should be an array")
        .iter()
        .find(|obj| obj["id"].as_str() == Some(id))
        .unwrap_or_else(|| panic!("object '{id}' not found in {state}"))
}

#[tokio::test]
async fn sim_initial_state_is_paused_without_model() {
    let dir = TempDir::new("campo_sim_init");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;

    let resp = reqwest::get(format!("{base_url}/api/sim/state"))
        .await
        .expect("GET /api/sim/state failed");
    assert_eq!(resp.status(), StatusCode::OK);

    let body: Value = resp.json().await.expect("invalid JSON");
    assert_eq!(body["status"], "paused");
    assert_eq!(body["sim_time"], 0.0);
    assert!(body["dt"].as_f64().is_some_and(|dt| dt > 0.0));
    assert!(body["model_id"].is_null());
    assert_eq!(body["objects"].as_array().map(Vec::len), Some(0));
    assert_eq!(body["joints"].as_array().map(Vec::len), Some(0));
}

#[tokio::test]
async fn sim_load_returns_404_for_missing_model_and_400_for_invalid_params() {
    let dir = TempDir::new("campo_sim_load_err");
    let storage = ModelStorage::new(&dir.path);
    seed_pendulum_model(&storage, "pendulum");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    let missing_resp = client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "does-not-exist" }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(missing_resp.status(), StatusCode::NOT_FOUND);

    let empty_id_resp = client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "" }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(empty_id_resp.status(), StatusCode::BAD_REQUEST);

    // Invalid quaternion (zero norm) in base_pose
    let bad_pose_resp = client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({
            "model_id": "pendulum",
            "base_pose": {
                "position": [0.0, 0.0, 1.0],
                "rotation": [0.0, 0.0, 0.0, 0.0]
            }
        }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(bad_pose_resp.status(), StatusCode::BAD_REQUEST);
}

#[tokio::test]
async fn sim_load_step_reset_and_options_work_with_physics() {
    let dir = TempDir::new("campo_sim_step_reset");
    let storage = ModelStorage::new(&dir.path);
    seed_falling_box_model(&storage, "falling-box");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    // Load box at z = 2.0 with fix_base = false and ground plane at z = 0.0
    let load_resp = client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({
            "model_id": "falling-box",
            "fix_base": false,
            "add_ground_plane": true,
            "base_pose": {
                "position": [0.0, 0.0, 2.0],
                "rotation": [0.0, 0.0, 0.0, 1.0]
            }
        }))
        .send()
        .await
        .expect("POST /api/sim/load failed");
    assert_eq!(load_resp.status(), StatusCode::OK);
    let loaded: Value = load_resp.json().await.expect("invalid JSON");
    assert_eq!(loaded["status"], "paused");
    assert_eq!(loaded["sim_time"], 0.0);
    assert_eq!(loaded["model_id"], "falling-box");

    // Only robot link bodies should be reported (internal ground plane excluded).
    let objects = loaded["objects"].as_array().expect("objects array");
    assert_eq!(objects.len(), 1);
    let box_init = find_object(&loaded, "box_link");
    assert!((box_init["position"][2].as_f64().unwrap() - 2.0).abs() < 1e-6);

    // Step with invalid parameters -> 400
    let zero_steps = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 0 }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(zero_steps.status(), StatusCode::BAD_REQUEST);

    let neg_dt = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 1, "dt": -0.01 }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(neg_dt.status(), StatusCode::BAD_REQUEST);

    // Step without body (default 1 step) while paused
    let step1_resp = client
        .post(format!("{base_url}/api/sim/step"))
        .send()
        .await
        .expect("POST /api/sim/step failed");
    assert_eq!(step1_resp.status(), StatusCode::OK);
    let step1: Value = step1_resp.json().await.expect("invalid JSON");
    assert_eq!(step1["status"], "paused");
    assert!(step1["sim_time"].as_f64().unwrap() > 0.0);

    // Step 20 steps with custom dt = 0.01 -> box should fall under gravity
    let step20_resp = client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 20, "dt": 0.01 }))
        .send()
        .await
        .expect("POST /api/sim/step failed");
    assert_eq!(step20_resp.status(), StatusCode::OK);
    let step20: Value = step20_resp.json().await.expect("invalid JSON");
    let z_after_fall = find_object(&step20, "box_link")["position"][2]
        .as_f64()
        .unwrap();
    assert!(
        z_after_fall < 1.9,
        "expected box_link to fall under gravity, got z={z_after_fall}"
    );

    // Reset should restore initial pose and sim_time = 0.0
    let reset_resp = client
        .post(format!("{base_url}/api/sim/reset"))
        .send()
        .await
        .expect("POST /api/sim/reset failed");
    assert_eq!(reset_resp.status(), StatusCode::OK);
    let reset_state: Value = reset_resp.json().await.expect("invalid JSON");
    assert_eq!(reset_state["status"], "paused");
    assert_eq!(reset_state["sim_time"], 0.0);
    assert_eq!(reset_state["model_id"], "falling-box");
    let z_reset = find_object(&reset_state, "box_link")["position"][2]
        .as_f64()
        .unwrap();
    assert!(
        (z_reset - 2.0).abs() < 1e-6,
        "expected box_link z to reset to 2.0, got {z_reset}"
    );
}

#[tokio::test]
async fn sim_play_advances_time_and_pause_stops_it() {
    let dir = TempDir::new("campo_sim_play_pause");
    let storage = ModelStorage::new(&dir.path);
    seed_pendulum_model(&storage, "pendulum");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "pendulum", "fix_base": true }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load returned error");

    let play_resp = client
        .post(format!("{base_url}/api/sim/play"))
        .send()
        .await
        .expect("play failed");
    assert_eq!(play_resp.status(), StatusCode::OK);
    let play_body: Value = play_resp.json().await.expect("invalid JSON");
    assert_eq!(play_body["status"], "running");

    tokio::time::sleep(Duration::from_millis(120)).await;

    let running_state: Value = reqwest::get(format!("{base_url}/api/sim/state"))
        .await
        .expect("state failed")
        .json()
        .await
        .expect("invalid JSON");
    assert_eq!(running_state["status"], "running");
    let t_running = running_state["sim_time"].as_f64().unwrap();
    assert!(
        t_running > 0.04,
        "expected sim_time to advance during play, got {t_running}"
    );
    let joints = running_state["joints"].as_array().expect("joints array");
    assert_eq!(joints.len(), 1);
    assert_eq!(joints[0]["name"], "shoulder_joint");
    assert!(
        joints[0]["position"].as_f64().unwrap().abs() > 1e-3,
        "expected pendulum joint to move under gravity, got {:?}",
        joints[0]
    );

    let pause_resp = client
        .post(format!("{base_url}/api/sim/pause"))
        .send()
        .await
        .expect("pause failed");
    assert_eq!(pause_resp.status(), StatusCode::OK);
    let paused_body: Value = pause_resp.json().await.expect("invalid JSON");
    assert_eq!(paused_body["status"], "paused");
    let t_paused = paused_body["sim_time"].as_f64().unwrap();

    tokio::time::sleep(Duration::from_millis(80)).await;

    let after_wait: Value = reqwest::get(format!("{base_url}/api/sim/state"))
        .await
        .expect("state failed")
        .json()
        .await
        .expect("invalid JSON");
    assert_eq!(after_wait["status"], "paused");
    assert!(
        (after_wait["sim_time"].as_f64().unwrap() - t_paused).abs() < 1e-12,
        "sim_time should not advance while paused"
    );
}

#[tokio::test]
async fn ws_streams_physics_links_and_joints_at_60hz_when_model_loaded() {
    let dir = TempDir::new("campo_sim_ws");
    let storage = ModelStorage::new(&dir.path);
    seed_pendulum_model(&storage, "pendulum");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "pendulum", "fix_base": true }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load status error");

    client
        .post(format!("{base_url}/api/sim/play"))
        .send()
        .await
        .expect("play failed")
        .error_for_status()
        .expect("play status error");

    let ws_url = format!("{}/ws", base_url.replace("http://", "ws://"));
    let (mut ws_stream, _) = connect_async(&ws_url).await.expect("ws connect failed");

    let mut frames = Vec::new();
    let deadline = tokio::time::sleep(Duration::from_millis(250));
    tokio::pin!(deadline);

    loop {
        tokio::select! {
            _ = &mut deadline => break,
            msg = ws_stream.next() => {
                match msg {
                    Some(Ok(tokio_tungstenite::tungstenite::Message::Text(text))) => {
                        let v: Value = serde_json::from_str(&text).expect("valid JSON");
                        frames.push(v);
                        if frames.len() >= 10 {
                            break;
                        }
                    }
                    Some(Ok(_)) => {}
                    Some(Err(e)) => panic!("WS error: {e}"),
                    None => break,
                }
            }
        }
    }

    assert!(
        frames.len() >= 8,
        "expected >= 8 WS frames in 250ms at ~60Hz, got {}",
        frames.len()
    );

    let first = &frames[0];
    let last = frames.last().unwrap();
    assert_eq!(first["model_id"], "pendulum");
    assert_eq!(first["status"], "running");
    assert!(first["timestamp_ms"].as_u64().is_some());
    assert!(first["sim_time"].as_f64().is_some());

    let objects = first["objects"].as_array().expect("objects array");
    let ids: Vec<&str> = objects.iter().filter_map(|o| o["id"].as_str()).collect();
    assert!(ids.contains(&"base_link"), "missing base_link in {ids:?}");
    assert!(ids.contains(&"arm_link"), "missing arm_link in {ids:?}");

    let joints = first["joints"].as_array().expect("joints array");
    assert_eq!(joints.len(), 1);
    assert_eq!(joints[0]["name"], "shoulder_joint");

    assert!(
        last["sim_time"].as_f64().unwrap() > first["sim_time"].as_f64().unwrap(),
        "expected sim_time to increase across WS frames during play"
    );

    // Unloading should reset to paused without a model and restore dummy_box WS stream.
    let unload_resp = client
        .post(format!("{base_url}/api/sim/unload"))
        .send()
        .await
        .expect("unload failed");
    assert_eq!(unload_resp.status(), StatusCode::OK);
    let unloaded: Value = unload_resp.json().await.expect("invalid JSON");
    assert_eq!(unloaded["status"], "paused");
    assert_eq!(unloaded["sim_time"], 0.0);
    assert!(unloaded["model_id"].is_null());

    // Wait briefly and read a fresh WS frame showing dummy_box compatibility again.
    let mut saw_dummy = false;
    let dummy_deadline = tokio::time::sleep(Duration::from_millis(200));
    tokio::pin!(dummy_deadline);
    loop {
        tokio::select! {
            _ = &mut dummy_deadline => break,
            msg = ws_stream.next() => {
                if let Some(Ok(tokio_tungstenite::tungstenite::Message::Text(text))) = msg {
                    let v: Value = serde_json::from_str(&text).expect("valid JSON");
                    if v["model_id"].is_null()
                        && v["objects"]
                            .as_array()
                            .is_some_and(|arr| arr.iter().any(|o| o["id"] == "dummy_box"))
                    {
                        saw_dummy = true;
                        break;
                    }
                }
            }
        }
    }
    assert!(saw_dummy, "expected dummy_box WS frame after unload");
}

#[tokio::test]
async fn deleting_loaded_model_automatically_unloads_simulation() {
    let dir = TempDir::new("campo_sim_delete_unload");
    let storage = ModelStorage::new(&dir.path);
    seed_falling_box_model(&storage, "temp-box");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "temp-box" }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load returned error");

    let del_resp = client
        .delete(format!("{base_url}/api/models/temp-box"))
        .send()
        .await
        .expect("delete failed");
    assert_eq!(del_resp.status(), StatusCode::NO_CONTENT);

    let state: Value = reqwest::get(format!("{base_url}/api/sim/state"))
        .await
        .expect("state failed")
        .json()
        .await
        .expect("invalid JSON");
    assert!(state["model_id"].is_null());
    assert_eq!(state["status"], "paused");
    assert_eq!(state["objects"].as_array().map(Vec::len), Some(0));
}

fn seed_multi_joint_arm_model(storage: &ModelStorage, id: &str) {
    // 2-DoF arm (revolute + prismatic) + 1 fixed sensor mount joint
    let urdf = r#"<?xml version="1.0"?>
<robot name="multi_joint_arm">
  <link name="base_link">
    <inertial>
      <mass value="2.0"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.02"/>
    </inertial>
    <collision>
      <geometry><box size="0.3 0.3 0.2"/></geometry>
    </collision>
  </link>
  <link name="upper_arm">
    <inertial>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <mass value="0.8"/>
      <inertia ixx="0.02" ixy="0" ixz="0" iyy="0.02" iyz="0" izz="0.01"/>
    </inertial>
    <collision>
      <origin xyz="0 0 0.25" rpy="0 0 0"/>
      <geometry><box size="0.1 0.1 0.5"/></geometry>
    </collision>
  </link>
  <link name="slider_tip">
    <inertial>
      <mass value="0.4"/>
      <inertia ixx="0.005" ixy="0" ixz="0" iyy="0.005" iyz="0" izz="0.005"/>
    </inertial>
    <collision>
      <geometry><box size="0.1 0.1 0.1"/></geometry>
    </collision>
  </link>
  <link name="sensor_link">
    <inertial>
      <mass value="0.1"/>
      <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
    </inertial>
  </link>
  <joint name="shoulder_joint" type="revolute">
    <parent link="base_link"/>
    <child link="upper_arm"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.57" upper="1.57" effort="50.0" velocity="5.0"/>
  </joint>
  <joint name="slider_joint" type="prismatic">
    <parent link="upper_arm"/>
    <child link="slider_tip"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="-0.4" upper="0.4" effort="50.0" velocity="2.0"/>
  </joint>
  <joint name="sensor_mount" type="fixed">
    <parent link="slider_tip"/>
    <child link="sensor_link"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
  </joint>
</robot>"#;

    storage
        .save_model(&NewModel {
            id: id.to_string(),
            name: "Multi Joint Arm".to_string(),
            urdf: urdf.to_string(),
            meshes: vec![],
            description: Some("2-DoF arm with fixed sensor".to_string()),
            thumbnail: None,
            initial_pose: None,
        })
        .expect("failed to seed multi joint arm");
}

fn find_joint<'a>(joints_payload: &'a Value, name: &str) -> &'a Value {
    joints_payload["joints"]
        .as_array()
        .expect("joints should be an array")
        .iter()
        .find(|j| j["name"].as_str() == Some(name))
        .unwrap_or_else(|| panic!("joint '{name}' not found in {joints_payload}"))
}

#[tokio::test]
async fn sim_joints_api_tracks_pd_position_targets_and_resets_targets() {
    let dir = TempDir::new("campo_sim_joints_pd");
    let storage = ModelStorage::new(&dir.path);
    seed_multi_joint_arm_model(&storage, "arm-2dof");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    // Unloaded state: GET /api/sim/joints returns empty list; target commands return 400
    let unloaded_joints: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .error_for_status()
        .expect("expected 200 for unloaded joints")
        .json()
        .await
        .expect("invalid JSON");
    assert!(unloaded_joints["model_id"].is_null());
    assert_eq!(unloaded_joints["joints"].as_array().map(Vec::len), Some(0));

    let unloaded_put = client
        .put(format!("{base_url}/api/sim/joints/shoulder_joint/target"))
        .json(&json!({ "mode": "position", "target": 0.5 }))
        .send()
        .await
        .expect("PUT request failed");
    assert_eq!(unloaded_put.status(), StatusCode::BAD_REQUEST);

    let unloaded_batch = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({
            "targets": [{ "name": "shoulder_joint", "mode": "position", "target": 0.5 }]
        }))
        .send()
        .await
        .expect("POST batch request failed");
    assert_eq!(unloaded_batch.status(), StatusCode::BAD_REQUEST);

    // Load 2-DoF arm
    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "arm-2dof", "fix_base": true, "add_ground_plane": false }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load returned error");

    let initial_joints: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .error_for_status()
        .expect("expected 200")
        .json()
        .await
        .expect("invalid JSON");
    assert_eq!(initial_joints["model_id"], "arm-2dof");
    assert_eq!(initial_joints["joints"].as_array().map(Vec::len), Some(3));

    let shoulder = find_joint(&initial_joints, "shoulder_joint");
    assert_eq!(shoulder["joint_type"], "revolute");
    assert_eq!(shoulder["actuated"], true);
    assert_eq!(shoulder["target"]["mode"], "free");
    assert_eq!(shoulder["limit"]["lower"], -1.57);
    assert_eq!(shoulder["limit"]["upper"], 1.57);
    assert_eq!(shoulder["limit"]["max_effort"], 50.0);

    let fixed_joint = find_joint(&initial_joints, "sensor_mount");
    assert_eq!(fixed_joint["joint_type"], "fixed");
    assert_eq!(fixed_joint["actuated"], false);

    // Single joint PD position target with omitted stiffness/damping (defaults filled)
    let put_resp = client
        .put(format!("{base_url}/api/sim/joints/shoulder_joint/target"))
        .json(&json!({ "mode": "position", "target": 0.6 }))
        .send()
        .await
        .expect("PUT target failed");
    assert_eq!(put_resp.status(), StatusCode::OK);

    // Step 120 frames (2.0s at 60Hz) and verify convergence via both /api/sim/joints and /api/sim/state
    client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 120, "dt": 1.0 / 120.0 }))
        .send()
        .await
        .expect("step failed")
        .error_for_status()
        .expect("step error");

    let after_single_joints: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .json()
        .await
        .expect("invalid JSON");
    let shoulder_after = find_joint(&after_single_joints, "shoulder_joint");
    let pos1 = shoulder_after["position"].as_f64().unwrap();
    assert!(
        (pos1 - 0.6).abs() < 0.06,
        "shoulder_joint should converge near 0.6 rad, got {pos1}"
    );
    assert_eq!(shoulder_after["target"]["mode"], "position");
    assert_eq!(shoulder_after["target"]["target"], 0.6);
    assert!(shoulder_after["target"]["stiffness"].as_f64().unwrap() > 0.0);
    assert!(shoulder_after["target"]["damping"].as_f64().unwrap() > 0.0);

    let state_after: Value = client
        .get(format!("{base_url}/api/sim/state"))
        .send()
        .await
        .expect("GET /api/sim/state failed")
        .json()
        .await
        .expect("invalid JSON");
    let state_shoulder = find_joint(&state_after, "shoulder_joint");
    assert!((state_shoulder["position"].as_f64().unwrap() - pos1).abs() < 1e-9);

    // Batch command both revolute and prismatic joints simultaneously
    let batch_resp = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({
            "targets": [
                { "name": "shoulder_joint", "mode": "position", "target": -0.4, "stiffness": 80.0, "damping": 10.0 },
                { "name": "slider_joint", "mode": "position", "target": 0.25, "stiffness": 120.0, "damping": 16.0 }
            ]
        }))
        .send()
        .await
        .expect("POST /api/sim/joints/targets failed");
    assert_eq!(batch_resp.status(), StatusCode::OK);

    client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 240, "dt": 1.0 / 120.0 }))
        .send()
        .await
        .expect("step failed")
        .error_for_status()
        .expect("step error");

    let after_batch: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .json()
        .await
        .expect("invalid JSON");
    let shoulder_batch = find_joint(&after_batch, "shoulder_joint");
    let slider_batch = find_joint(&after_batch, "slider_joint");
    assert!(
        (shoulder_batch["position"].as_f64().unwrap() - (-0.4)).abs() < 0.06,
        "shoulder_joint should converge near -0.4 rad, got {}",
        shoulder_batch["position"]
    );
    assert!(
        (slider_batch["position"].as_f64().unwrap() - 0.25).abs() < 0.04,
        "slider_joint should converge near 0.25 m, got {}",
        slider_batch["position"]
    );

    // Reset must clear all joint targets back to free and reset joint positions
    client
        .post(format!("{base_url}/api/sim/reset"))
        .send()
        .await
        .expect("reset failed")
        .error_for_status()
        .expect("reset error");

    let after_reset: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .json()
        .await
        .expect("invalid JSON");
    assert_eq!(after_reset["sim_time"], 0.0);
    for joint in after_reset["joints"].as_array().unwrap() {
        assert_eq!(joint["target"]["mode"], "free");
        assert!(joint["position"].as_f64().unwrap().abs() < 1e-6);
    }
}

#[tokio::test]
async fn sim_joints_api_validates_errors_and_avoids_partial_batch_application() {
    let dir = TempDir::new("campo_sim_joints_err");
    let storage = ModelStorage::new(&dir.path);
    seed_multi_joint_arm_model(&storage, "arm-2dof");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "arm-2dof", "fix_base": true }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load error");

    // 404 for unknown joint
    let missing_resp = client
        .put(format!("{base_url}/api/sim/joints/does_not_exist/target"))
        .json(&json!({ "mode": "position", "target": 0.2 }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(missing_resp.status(), StatusCode::NOT_FOUND);

    // 400 for invalid parameters (negative stiffness, negative max_force, unknown mode, empty body)
    for payload in [
        json!({ "mode": "position", "target": 0.2, "stiffness": -5.0 }),
        json!({ "mode": "position", "target": 0.2, "damping": -1.0 }),
        json!({ "mode": "position", "target": 0.2, "max_force": -10.0 }),
        json!({ "mode": "velocity", "target": 1.0, "damping": -2.0 }),
        json!({ "mode": "unknown_mode", "target": 0.0 }),
    ] {
        let resp = client
            .put(format!("{base_url}/api/sim/joints/shoulder_joint/target"))
            .json(&payload)
            .send()
            .await
            .expect("request failed");
        assert_eq!(
            resp.status(),
            StatusCode::BAD_REQUEST,
            "expected 400 for payload {payload}"
        );
    }

    let empty_resp = client
        .put(format!("{base_url}/api/sim/joints/shoulder_joint/target"))
        .send()
        .await
        .expect("request failed");
    assert_eq!(empty_resp.status(), StatusCode::BAD_REQUEST);

    // Non-actuated fixed joint rejects position/velocity/torque with 400, allows free
    let fixed_pos = client
        .put(format!("{base_url}/api/sim/joints/sensor_mount/target"))
        .json(&json!({ "mode": "position", "target": 0.1 }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(fixed_pos.status(), StatusCode::BAD_REQUEST);

    let fixed_free = client
        .put(format!("{base_url}/api/sim/joints/sensor_mount/target"))
        .json(&json!({ "mode": "free" }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(fixed_free.status(), StatusCode::OK);

    // Batch empty targets -> 400
    let empty_batch = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({ "targets": [] }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(empty_batch.status(), StatusCode::BAD_REQUEST);

    // Batch duplicate joint name -> 400
    let dup_batch = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({
            "targets": [
                { "name": "shoulder_joint", "mode": "position", "target": 0.3 },
                { "name": "shoulder_joint", "mode": "position", "target": 0.5 }
            ]
        }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(dup_batch.status(), StatusCode::BAD_REQUEST);

    // Batch with valid first + missing second -> 404 and NO partial application
    let missing_batch = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({
            "targets": [
                { "name": "shoulder_joint", "mode": "position", "target": 0.8 },
                { "name": "missing_joint", "mode": "position", "target": 0.1 }
            ]
        }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(missing_batch.status(), StatusCode::NOT_FOUND);

    // Batch with valid first + fixed joint second -> 400 and NO partial application
    let fixed_batch = client
        .post(format!("{base_url}/api/sim/joints/targets"))
        .json(&json!({
            "targets": [
                { "name": "shoulder_joint", "mode": "position", "target": 0.8 },
                { "name": "sensor_mount", "mode": "torque", "effort": 1.0 }
            ]
        }))
        .send()
        .await
        .expect("request failed");
    assert_eq!(fixed_batch.status(), StatusCode::BAD_REQUEST);

    // Verify shoulder_joint is still "free" (no partial application occurred)
    let joints_now: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET /api/sim/joints failed")
        .json()
        .await
        .expect("invalid JSON");
    assert_eq!(
        find_joint(&joints_now, "shoulder_joint")["target"]["mode"],
        "free"
    );
}

#[tokio::test]
async fn sim_joints_api_supports_velocity_and_torque_modes() {
    let dir = TempDir::new("campo_sim_joints_vel_torque");
    let storage = ModelStorage::new(&dir.path);
    seed_multi_joint_arm_model(&storage, "arm-2dof");
    let base_url = spawn_server_with_data_dir(dir.path.clone()).await;
    let client = reqwest::Client::new();

    client
        .post(format!("{base_url}/api/sim/load"))
        .json(&json!({ "model_id": "arm-2dof", "fix_base": true, "add_ground_plane": false }))
        .send()
        .await
        .expect("load failed")
        .error_for_status()
        .expect("load error");

    // Velocity mode with default damping
    let vel_resp = client
        .put(format!("{base_url}/api/sim/joints/shoulder_joint/target"))
        .json(&json!({ "mode": "velocity", "target": 1.5 }))
        .send()
        .await
        .expect("PUT velocity failed");
    assert_eq!(vel_resp.status(), StatusCode::OK);

    client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 60, "dt": 1.0 / 120.0 }))
        .send()
        .await
        .expect("step failed")
        .error_for_status()
        .expect("step error");

    let after_vel: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET joints failed")
        .json()
        .await
        .expect("invalid JSON");
    let shoulder_vel = find_joint(&after_vel, "shoulder_joint");
    assert_eq!(shoulder_vel["target"]["mode"], "velocity");
    assert!(
        shoulder_vel["velocity"].as_f64().unwrap() > 0.5,
        "expected positive angular velocity, got {}",
        shoulder_vel["velocity"]
    );

    // Torque mode on prismatic slider
    let torque_resp = client
        .put(format!("{base_url}/api/sim/joints/slider_joint/target"))
        .json(&json!({ "mode": "torque", "effort": 2.0 }))
        .send()
        .await
        .expect("PUT torque failed");
    assert_eq!(torque_resp.status(), StatusCode::OK);

    client
        .post(format!("{base_url}/api/sim/step"))
        .json(&json!({ "steps": 30, "dt": 1.0 / 120.0 }))
        .send()
        .await
        .expect("step failed")
        .error_for_status()
        .expect("step error");

    let after_torque: Value = client
        .get(format!("{base_url}/api/sim/joints"))
        .send()
        .await
        .expect("GET joints failed")
        .json()
        .await
        .expect("invalid JSON");
    let slider_torque = find_joint(&after_torque, "slider_joint");
    assert_eq!(slider_torque["target"]["mode"], "torque");
    assert!((slider_torque["effort"].as_f64().unwrap() - 2.0).abs() < 1e-6);
    assert!(slider_torque["position"].as_f64().unwrap() > 0.01);
}
