use btleplug::api::CharPropFlags;
use btleplug::api::{Central, Manager as _, Peripheral as _, ScanFilter};
use btleplug::platform::Manager;
use futures::StreamExt;
use std::error::Error;
use std::time::Duration;
use uuid::Uuid;

const RECEIVER_SENSOR: Uuid = Uuid::from_u128(0x00001521_1212_efde_1523_785feabcd123);
const RECEIVER_TEMP_UUID: Uuid = Uuid::from_u128(0x00001522_1212_efde_1523_785feabcd123);
const RECEIVER_CLUSTER_UUID: Uuid = Uuid::from_u128(0x00001523_1212_efde_1523_785feabcd123);

#[tokio::main]
async fn main() -> Result<(), Box<dyn Error>> {
    let manager = Manager::new().await?;
    let central = manager
        .adapters()
        .await?
        .into_iter()
        .next()
        .expect("No Bluetooth adapter found");

    // 1. Scan filtered by Service UUID
    let filter = ScanFilter {
        services: vec![RECEIVER_SENSOR],
    };
    central.start_scan(filter).await?;
    tokio::time::sleep(Duration::from_secs(3)).await;

    // 2. Grab the matching peripheral and connect
    let peripheral = central
        .peripherals()
        .await?
        .into_iter()
        .next()
        .expect("Peripheral with matching Service UUID not found");

    peripheral.connect().await?;
    central.stop_scan().await?;

    // 3. Discover GATT services and characteristics
    peripheral.discover_services().await?;

    let notify_char = peripheral
        .characteristics()
        .into_iter()
        .find(|c| c.uuid == RECEIVER_CLUSTER_UUID && c.properties.contains(CharPropFlags::NOTIFY))
        .expect("Notify characteristic not found");

    // 4. Subscribe and listen to the incoming data stream
    peripheral.subscribe(&notify_char).await?;
    let mut notification_stream = peripheral.notifications().await?;

    println!("Subscribed! Waiting for notifications...");
    while let Some(data) = notification_stream.next().await {
        println!("Received from [{}]: {:?}", data.uuid, data.value);
    }

    Ok(())
}
