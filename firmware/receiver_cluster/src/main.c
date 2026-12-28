#include <zephyr/device.h>
#include <zephyr/sys/util.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <app/drivers/blink.h>
#include <app_version.h>

#include "gatt_peripheral.h"
#include "zephyr/bluetooth/conn.h"

LOG_MODULE_REGISTER(main, CONFIG_APP_LOG_LEVEL);

int main(void) {

    int err = 0;

    err = bt_enable(NULL);
    if (err) {
        LOG_ERR("Failed to enable Bluetooth (err %d)", err);
        return err;
    }

    printk("Bluetooth enabled \n");

    err = bt_conn_cb_register(&connection_callbacks);
    if (err) {
        LOG_ERR("Failed to register connection callback (err %d)", err);
        return err;
    }

    printk("Connection callback registered \n");

    err = adv_start();
    if (err) {
        LOG_ERR("Failed to start advertising (err %d)", err);
        return err;
    }

    printk("Advertising started \n");

    while (1) {
        printk("Loop iteration \n");

        k_sleep(K_MSEC(1000));
    }

    return err;
}
