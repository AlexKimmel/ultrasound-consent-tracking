#pragma once
#include <stdint.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/bluetooth/bluetooth.h>

#define BT_UUID_SENSOR_SVC_VAL \
	BT_UUID_128_ENCODE(0x00001521, 0x1212, 0xefde, 0x1523, 0x785feabcd123)

#define BT_UUID_SENSOR_SVC BT_UUID_DECLARE_128(BT_UUID_SENSOR_SVC_VAL)

//// Receiver UUIDs
// Temperature Service UUID
#define BT_UUID_RECEIVER_TEMP_SVC_VAL \
	BT_UUID_128_ENCODE(0x00001522, 0x1212, 0xefde, 0x1523, 0x785feabcd123)
#define BT_UUID_RECEIVER_TEMP_SVC    BT_UUID_DECLARE_128(BT_UUID_RECEIVER_TEMP_SVC_VAL)



// Receiver Cluster UUID
#define BT_UUID_RECEIVER_CLUSTER_VAL \
	BT_UUID_128_ENCODE(0x00001523, 0x1212, 0xefde, 0x1523, 0x785feabcd123)
#define BT_UUID_RECEIVER_CLUSTER_SVC    BT_UUID_DECLARE_128(BT_UUID_RECEIVER_CLUSTER_VAL)


// Transmitter UUIDs
