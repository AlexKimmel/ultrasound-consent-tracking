#ifndef GATT_PERIPHERAL_H
#define GATT_PERIPHERAL_H

#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <app/drivers/blink.h>
#include <app_version.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>



void on_connected(struct bt_conn *conn, uint8_t err);

void on_disconnected(struct bt_conn *conn, uint8_t reason);

void on_recycled(void);

uint8_t adv_start(void);

int send_notification(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *data, uint16_t len);

extern struct bt_conn_cb connection_callbacks;


#endif /* GATT_PERIPHERAL_H */
