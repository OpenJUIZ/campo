use std::time::Duration;

use futures_util::StreamExt;
use serde_json::Value;
use tokio::net::TcpListener;
use tokio_tungstenite::connect_async;

async fn spawn_test_server() -> String {
    let listener = TcpListener::bind("127.0.0.1:0")
        .await
        .expect("failed to bind ephemeral port");
    let addr = listener.local_addr().expect("failed to get local addr");
    let app = campo_server::create_app().expect("failed to create app");

    tokio::spawn(async move {
        axum::serve(listener, app)
            .await
            .expect("test server failed");
    });

    format!("http://{addr}")
}

#[tokio::test]
async fn health_endpoint_returns_200_ok_json() {
    let base_url = spawn_test_server().await;
    let resp = reqwest::get(format!("{base_url}/health"))
        .await
        .expect("GET /health request failed");

    assert_eq!(resp.status(), reqwest::StatusCode::OK);

    let body: Value = resp.json().await.expect("response is not valid JSON");
    assert_eq!(body["status"], "ok");
    assert_eq!(body["service"], "campo_server");
    assert!(
        body.get("juiz_system").is_some(),
        "health response should include juiz_system info: {body}"
    );
}

#[tokio::test]
async fn ws_endpoint_streams_dummy_pose_at_30_to_60_hz() {
    let base_url = spawn_test_server().await;
    let ws_url = format!("{}/ws", base_url.replace("http://", "ws://"));

    let (mut ws_stream, response) = connect_async(&ws_url)
        .await
        .expect("failed to connect to /ws");
    assert_eq!(response.status(), reqwest::StatusCode::SWITCHING_PROTOCOLS);

    // Collect messages over ~250ms; at 30-60Hz we expect at least 5 frames
    let mut frames = Vec::new();
    let deadline = tokio::time::sleep(Duration::from_millis(250));
    tokio::pin!(deadline);

    loop {
        tokio::select! {
            _ = &mut deadline => break,
            msg = ws_stream.next() => {
                match msg {
                    Some(Ok(tokio_tungstenite::tungstenite::Message::Text(text))) => {
                        let v: Value = serde_json::from_str(&text)
                            .expect("WS message should be valid JSON");
                        frames.push(v);
                        if frames.len() >= 10 {
                            break;
                        }
                    }
                    Some(Ok(_)) => {}
                    Some(Err(e)) => panic!("WebSocket error: {e}"),
                    None => break,
                }
            }
        }
    }

    assert!(
        frames.len() >= 5,
        "expected at least 5 pose frames within 250ms (30-60Hz), got {}",
        frames.len()
    );

    let first = &frames[0];
    assert!(first.get("timestamp_ms").and_then(|v| v.as_u64()).is_some());
    let objects = first
        .get("objects")
        .and_then(|v| v.as_array())
        .expect("pose frame should have objects array");
    assert!(!objects.is_empty(), "objects array should not be empty");

    let obj = &objects[0];
    assert!(obj.get("id").and_then(|v| v.as_str()).is_some());
    let pos = obj
        .get("position")
        .and_then(|v| v.as_array())
        .expect("object should have position [x, y, z]");
    assert_eq!(pos.len(), 3);
    let rot = obj
        .get("rotation")
        .and_then(|v| v.as_array())
        .expect("object should have rotation [x, y, z, w]");
    assert_eq!(rot.len(), 4);
}
