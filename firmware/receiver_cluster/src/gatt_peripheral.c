#include "gatt_peripheral.h"
#include "../../common/gatt_link.h"

bool notify_temp_enabled = false;

static void temp_ccc_cfg_changed (const struct bt_gatt_attr * attr, uint16_t value){
    notify_temp_enabled = (value == BT_GATT_CCC_NOTIFY);
}

bool notify_ultrasound_enabled = false;

static void ultrasound_ccc_cfg_changed (const struct bt_gatt_attr * attr, uint16_t value) {
    notify_ultrasound_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(sensor_svc,
	BT_GATT_PRIMARY_SERVICE(BT_UUID_SENSOR_SVC),
	BT_GATT_CHARACTERISTIC(BT_UUID_RECEIVER_TEMP_SVC,
			       BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ,
			       NULL, NULL, NULL),
	BT_GATT_CCC(temp_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
	BT_GATT_CHARACTERISTIC(BT_UUID_RECEIVER_CLUSTER_SVC,
			       BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_READ,
			       BT_GATT_PERM_READ,
			       NULL, NULL, NULL),
	BT_GATT_CCC(ultrasound_ccc_cfg_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);


LOG_MODULE_REGISTER(gatt_peripheral, CONFIG_APP_LOG_LEVEL);

static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR),
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_SENSOR_SVC_VAL),
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

struct bt_conn *my_conn;

static void adv_work_handler(struct k_work *work);

struct bt_conn_cb connection_callbacks = {
    .connected = on_connected,
    .disconnected = on_disconnected,
    .recycled = on_recycled,
};

K_WORK_DEFINE(adv_work, adv_work_handler);

static void adv_work_handler(struct k_work *work) {
    int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad),
                  ad, ARRAY_SIZE(ad));
    if (err) {
        printk("Advertising failed to start (err %d)\n", err);
        return;
    }
    LOG_INF("Advertising started");
}

void on_connected(struct bt_conn *conn, uint8_t err) {
    if (err){
        LOG_ERR("Connection error %d", err);
        return;
    }

    LOG_INF("Connected");
    my_conn = bt_conn_ref(conn);
}

void on_disconnected(struct bt_conn *conn, uint8_t reason) {
    LOG_INF("Disconnected. Reason %d", reason);
    notify_ultrasound_enabled = false;
    notify_temp_enabled = false;
    if (my_conn) {
        bt_conn_unref(my_conn);
        my_conn = NULL;
    }

}

void on_recycled(void) {
   adv_start();
}

int send_notification(struct bt_conn *conn, const struct bt_gatt_attr *attr, const void *data, uint16_t len) {
    int err = 0;

    if (conn == NULL || attr == NULL || data == NULL) {
        LOG_ERR("Invalid parameters");
        return -EINVAL;
    }

    err = bt_gatt_notify(conn, attr, data, len);
    if (err) {
        LOG_ERR("Failed to send notification (err %d)", err);
    }

    return err;
}


uint8_t adv_start(void) {
    int err = k_work_submit(&adv_work);

    if (err < 0) {
        LOG_ERR("Woker failed. (%d)", err);
    }

    notify_ultrasound_enabled = false;
    notify_temp_enabled = false;
    return 0;
}
