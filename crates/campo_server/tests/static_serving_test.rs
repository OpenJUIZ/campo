use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

use futures_util::StreamExt;
use serde_json::Value;
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;

static TEST_DIR_COUNTER: AtomicU64 = AtomicU64::new(0);

struct TempStaticDir {
    path: PathBuf,
}

impl TempStaticDir {
    fn new() -> Self {
        let id = TEST_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "campo_server_static_test_{}_{}",
            std::process::id(),
            id
        ));
        let _ = fs::remove_dir_all(&path);
        fs::create_dir_all(path.join("assets")).expect("failed to create temp static dir");
        fs::write(
            path.join("index.html"),
            "<!doctype html><html><body><h1>Campo App</h1></body></html>",
        )
        .expect("failed to write index.html");
        fs::write(path.join("assets/app.js"), "console.log('campo');")
            .expect("failed to write app.js");
        Self { path }
    }
}

impl Drop for TempStaticDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

async fn spawn_server_with_static_dir(static_dir: PathBuf) -> String {
    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app_with_static_dir(Some(static_dir))
        .expect("failed to create app with static dir");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    format!("http://{addr}")
}

#[tokio::test]
async fn serves_index_html_at_root() {
    let static_dir = TempStaticDir::new();
    let base_url = spawn_server_with_static_dir(static_dir.path.clone()).await;

    let resp = reqwest::get(format!("{base_url}/"))
        .await
        .expect("GET / failed");
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body = resp.text().await.expect("failed to read body");
    assert!(body.contains("Campo App"), "unexpected body: {body}");
}

#[tokio::test]
async fn serves_static_asset_files() {
    let static_dir = TempStaticDir::new();
    let base_url = spawn_server_with_static_dir(static_dir.path.clone()).await;

    let resp = reqwest::get(format!("{base_url}/assets/app.js"))
        .await
        .expect("GET /assets/app.js failed");
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body = resp.text().await.expect("failed to read body");
    assert!(
        body.contains("console.log('campo');"),
        "unexpected asset body: {body}"
    );
}

#[tokio::test]
async fn spa_fallback_serves_index_html_for_unknown_routes() {
    let static_dir = TempStaticDir::new();
    let base_url = spawn_server_with_static_dir(static_dir.path.clone()).await;

    let resp = reqwest::get(format!("{base_url}/viewer/scene/123"))
        .await
        .expect("GET /viewer/scene/123 failed");
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body = resp.text().await.expect("failed to read body");
    assert!(body.contains("Campo App"), "unexpected SPA body: {body}");
}

#[tokio::test]
async fn health_and_ws_coexist_with_static_serving() {
    let static_dir = TempStaticDir::new();
    let base_url = spawn_server_with_static_dir(static_dir.path.clone()).await;

    let health_resp = reqwest::get(format!("{base_url}/health"))
        .await
        .expect("GET /health failed");
    assert_eq!(health_resp.status(), reqwest::StatusCode::OK);
    let health_json: Value = health_resp
        .json()
        .await
        .expect("/health should return JSON");
    assert_eq!(health_json["status"], "ok");
    assert_eq!(health_json["service"], "campo_server");

    let ws_url = format!("{}/ws", base_url.replace("http://", "ws://"));
    let (mut ws_stream, ws_resp) = connect_async(&ws_url)
        .await
        .expect("failed to connect to /ws");
    assert_eq!(ws_resp.status(), reqwest::StatusCode::SWITCHING_PROTOCOLS);

    let msg = tokio::time::timeout(Duration::from_millis(500), ws_stream.next())
        .await
        .expect("timed out waiting for ws message")
        .expect("ws stream ended")
        .expect("ws message error");
    assert!(msg.is_text(), "expected text frame from /ws");
}

#[tokio::test]
async fn create_app_reads_campo_static_dir_env_var() {
    let static_dir = TempStaticDir::new();
    std::env::set_var("CAMPO_STATIC_DIR", &static_dir.path);

    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app().expect("failed to create app");
    std::env::remove_var("CAMPO_STATIC_DIR");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    let resp = reqwest::get(format!("http://{addr}/"))
        .await
        .expect("GET / failed");
    assert_eq!(resp.status(), reqwest::StatusCode::OK);
    let body = resp.text().await.expect("failed to read body");
    assert!(body.contains("Campo App"), "unexpected body: {body}");
}
