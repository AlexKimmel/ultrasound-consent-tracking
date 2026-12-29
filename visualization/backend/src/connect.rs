use crate::websocket::SensorEvent;
use btleplug::api::{Central, CharPropFlags, Manager as _, Peripheral as _, ScanFilter};
use btleplug::platform::{Manager, Peripheral};
use futures::StreamExt;
use std::collections::HashSet;
use std::error::Error;
use std::io;
use std::sync::Arc;
use std::time::Duration;
use tokio::sync::broadcast;
use uuid::Uuid;

#[derive(Clone, Copy)]
struct SensorSubscription {
    service_uuid: Uuid,
    characteristic_uuid: Uuid,
}

// Add one entry for each service/characteristic pair the backend should subscribe to.
const RECEIVER_TEMP_UUID: Uuid = Uuid::from_u128(0x00001522_1212_efde_1523_785feabcd123);

const SENSOR_SUBSCRIPTIONS: [SensorSubscription; 2] = [
    SensorSubscription {
        service_uuid: Uuid::from_u128(0x00001521_1212_efde_1523_785feabcd123),
        characteristic_uuid: RECEIVER_TEMP_UUID,
    },
    SensorSubscription {
        service_uuid: Uuid::from_u128(0x00001521_1212_efde_1523_785feabcd123),
        characteristic_uuid: Uuid::from_u128(0x00001523_1212_efde_1523_785feabcd123),
    },
];

pub async fn run(
    events: broadcast::Sender<SensorEvent>,
) -> Result<(), Box<dyn Error + Send + Sync>> {
    let manager = Manager::new().await?;
    let central = manager
        .adapters()
        .await?
        .into_iter()
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::NotFound, "No Bluetooth adapter found"))?;

    let services = SENSOR_SUBSCRIPTIONS
        .iter()
        .map(|subscription| subscription.service_uuid)
        .collect();
    central.start_scan(ScanFilter { services }).await?;
    eprintln!("BLE scan started");

    let subscriptions = Arc::new(SENSOR_SUBSCRIPTIONS.to_vec());
    let mut workers_started = HashSet::new();

    loop {
        for peripheral in central.peripherals().await? {
            let device_id = peripheral.id().to_string();
            if workers_started.insert(device_id.clone()) {
                eprintln!("Discovered BLE device {device_id}; starting connection worker");
                tokio::spawn(monitor_peripheral(
                    peripheral,
                    device_id,
                    Arc::clone(&subscriptions),
                    events.clone(),
                ));
            }
        }

        tokio::time::sleep(Duration::from_secs(1)).await;
    }
}

async fn monitor_peripheral(
    peripheral: Peripheral,
    device_id: String,
    subscriptions: Arc<Vec<SensorSubscription>>,
    events: broadcast::Sender<SensorEvent>,
) {
    loop {
        match peripheral.connect().await {
            Ok(()) => eprintln!("Connected to {device_id}"),
            Err(error) => {
                eprintln!("Could not connect to {device_id}: {error}; retrying shortly");
                tokio::time::sleep(Duration::from_secs(3)).await;
                continue;
            }
        }

        if let Err(error) = peripheral.discover_services().await {
            eprintln!("GATT discovery failed for {device_id}: {error}");
            let _ = peripheral.disconnect().await;
            tokio::time::sleep(Duration::from_secs(3)).await;
            continue;
        }

        let characteristics = peripheral.characteristics();
        let matching: Vec<_> = subscriptions
            .iter()
            .filter_map(|subscription| {
                characteristics
                    .iter()
                    .find(|characteristic| {
                        characteristic.service_uuid == subscription.service_uuid
                            && characteristic.uuid == subscription.characteristic_uuid
                            && (characteristic.properties.contains(CharPropFlags::NOTIFY)
                                || characteristic.properties.contains(CharPropFlags::INDICATE))
                    })
                    .cloned()
            })
            .collect();

        if matching.is_empty() {
            eprintln!("No configured notify characteristics found on {device_id}");
            let _ = peripheral.disconnect().await;
            tokio::time::sleep(Duration::from_secs(5)).await;
            continue;
        }

        let mut subscribed = Vec::new();
        for characteristic in matching {
            match peripheral.subscribe(&characteristic).await {
                Ok(()) => {
                    eprintln!("Subscribed to {} on {device_id}", characteristic.uuid);
                    subscribed.push(characteristic);
                }
                Err(error) => eprintln!(
                    "Could not subscribe to {} on {device_id}: {error}",
                    characteristic.uuid
                ),
            }
        }

        if subscribed.is_empty() {
            let _ = peripheral.disconnect().await;
            tokio::time::sleep(Duration::from_secs(5)).await;
            continue;
        }

        let mut notifications = match peripheral.notifications().await {
            Ok(stream) => stream,
            Err(error) => {
                eprintln!("Could not open notification stream for {device_id}: {error}");
                let _ = peripheral.disconnect().await;
                tokio::time::sleep(Duration::from_secs(3)).await;
                continue;
            }
        };

        let mut connection_check = tokio::time::interval(Duration::from_secs(2));
        loop {
            tokio::select! {
                notification = notifications.next() => {
                    let Some(notification) = notification else {
                        break;
                    };

                    let service_uuid = notification.service_uuid;
                    let characteristic_uuid = notification.uuid;
                    let data = notification.value;

                    if characteristic_uuid == RECEIVER_TEMP_UUID && data.len() == 4 {
                        let value = f32::from_le_bytes(data.as_slice().try_into().unwrap());
                        println!(
                            "BLE notification: device={device_id}, service={service_uuid}, characteristic={characteristic_uuid}, temperature={value} °C, bytes={data:?}"
                        );
                    } else {
                        println!(
                            "BLE notification: device={device_id}, service={service_uuid}, characteristic={characteristic_uuid}, value_bytes={data:?}"
                        );
                    }

                    let event = SensorEvent {
                        event: "sensor_notification",
                        device_id: device_id.clone(),
                        service_uuid: service_uuid.to_string(),
                        characteristic_uuid: characteristic_uuid.to_string(),
                        data,
                        position: None,
                    };
                    let _ = events.send(event);
                }
                _ = connection_check.tick() => {
                    if !peripheral.is_connected().await.unwrap_or(false) {
                        break;
                    }
                }
            }
        }

        eprintln!("Connection to {device_id} ended; reconnecting");
        let _ = peripheral.disconnect().await;
        tokio::time::sleep(Duration::from_secs(3)).await;
    }
}
