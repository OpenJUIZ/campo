use std::net::SocketAddr;

use tokio::net::TcpListener;

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let port: u16 = std::env::var("PORT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(3000);
    let addr = SocketAddr::from(([0, 0, 0, 0], port));

    let app = campo_server::create_app()?;
    let listener = TcpListener::bind(addr).await?;
    println!("{} listening on http://{addr}", campo_server::server_name());

    axum::serve(listener, app).await?;
    Ok(())
}
