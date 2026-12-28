mod calculations;
mod connect;
mod websocket;

use std::error::Error;
use tokio::sync::broadcast;
use websocket::SensorEvent;

#[tokio::main]
async fn main() -> Result<(), Box<dyn Error + Send + Sync>> {
    let (events, _) = broadcast::channel::<SensorEvent>(256);
    let connector_events = events.clone();

    tokio::spawn(async move {
        if let Err(error) = connect::run(connector_events).await {
            eprintln!("BLE connector stopped: {error}");
        }
    });

    websocket::serve(events).await
}
