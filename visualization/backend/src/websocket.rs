use axum::Router;
use axum::extract::State;
use axum::extract::ws::{Message, WebSocket, WebSocketUpgrade};
use axum::response::IntoResponse;
use axum::routing::get;

use serde::Serialize;
use std::error::Error;
use std::net::SocketAddr;
use tokio::net::TcpListener;
use tokio::sync::broadcast;

#[derive(Clone, Debug, Serialize)]
pub struct Position {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

#[derive(Clone, Debug, Serialize)]
pub struct SensorEvent {
    pub event: &'static str,
    pub device_id: String,
    pub service_uuid: String,
    pub characteristic_uuid: String,
    /// Raw GATT notification bytes; the client decodes them using the sensor protocol.
    pub data: Vec<u8>,
    /// Populated once localization is connected to the incoming sensor measurements.
    pub position: Option<Position>,
}

pub async fn serve(
    events: broadcast::Sender<SensorEvent>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let app = Router::new()
        .route("/ws", get(websocket_handler))
        .with_state(events);
    let address = SocketAddr::from(([127, 0, 0, 1], 3000));
    let listener = TcpListener::bind(address).await?;
    eprintln!("WebSocket listening on ws://{address}/ws");
    axum::serve(listener, app).await?;
    Ok(())
}

async fn websocket_handler(
    State(events): State<broadcast::Sender<SensorEvent>>,
    upgrade: WebSocketUpgrade,
) -> impl IntoResponse {
    upgrade.on_upgrade(move |socket| handle_socket(socket, events.subscribe()))
}

async fn handle_socket(mut socket: WebSocket, mut events: broadcast::Receiver<SensorEvent>) {
    loop {
        tokio::select! {
            incoming = socket.recv() => {
                match incoming {
                    Some(Ok(Message::Close(_))) | None | Some(Err(_)) => break,
                    Some(Ok(_)) => {}
                }
            }
            event = events.recv() => {
                match event {
                    Ok(event) => {
                        let Ok(json) = serde_json::to_string(&event) else {
                            continue;
                        };
                        if socket.send(Message::Text(json.into())).await.is_err() {
                            break;
                        }
                    }
                    Err(broadcast::error::RecvError::Lagged(_)) => continue,
                    Err(broadcast::error::RecvError::Closed) => break,
                }
            }
        }
    }
}
