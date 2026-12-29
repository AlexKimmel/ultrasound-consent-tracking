/*
 * Board B: Transmitter Beacon (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO 2 Mbps 2-way responder: CMD_FIRE -> trigger P0 -> CMD_OK
 */

#include "radio.h"

#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>

/* Delay before replying so Board A finishes TX disable + RX ramp-up. */
#define TURNAROUND_DELAY_US 60U
#define TRIG_PULSE_US       10U

#define REMAINING_DELAY_US \
	((TURNAROUND_DELAY_US > TRIG_PULSE_US) ? \
	 (TURNAROUND_DELAY_US - TRIG_PULSE_US) : 0U)

enum radio_state { STATE_RX, STATE_TX_OK };

static const struct gpio_dt_spec tx_trig =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), trig_gpios);

/* Static DMA buffers for NRF_RADIO->PACKETPTR (must stay valid during TX/RX). */
static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static K_SEM_DEFINE(rx_sem, 0, 1);

static volatile enum radio_state radio_state = STATE_RX;
static volatile uint32_t fire_count;
static volatile uint8_t last_fire_seq;
static volatile int8_t last_fire_rssi;

static void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	uint32_t crc_ok = NRF_RADIO->EVENTS_CRCOK;
	int8_t rssi = radio_read_rssi();

	clear_radio_events();

	/* Finished sending CMD_OK: go straight back to listening. */
	if (radio_state == STATE_TX_OK) {
		radio_state = STATE_RX;
		radio_start_rx(rx_buf);
		return;
	}

	if (crc_ok && rx_buf[0] == CMD_FIRE &&
	    rx_buf[2] == NODE_A && rx_buf[3] == NODE_B) {
		uint8_t seq = rx_buf[1];

		/* Fire the single ultrasonic transmitter (10 us HIGH on P0) */
		gpio_pin_set_dt(&tx_trig, 1);
		k_busy_wait(TRIG_PULSE_US);
		gpio_pin_set_dt(&tx_trig, 0);

		fire_count++;
		last_fire_seq = seq;
		last_fire_rssi = rssi;
		k_sem_give(&rx_sem);

		/* Wait remaining turnaround window before sending CMD_OK */
		if (REMAINING_DELAY_US > 0U) {
			k_busy_wait(REMAINING_DELAY_US);
		}
		radio_state = STATE_TX_OK;
		radio_start_tx(tx_buf, CMD_OK, seq, NODE_B, NODE_A);
		return;
	}

	/* Bad CRC or unrelated frame: keep listening. */
	radio_start_rx(rx_buf);
}

int main(void)
{
	printk("Board B booting (2-way FIRE -> P0 TRIG -> OK)...\n");

	if (!gpio_is_ready_dt(&tx_trig)) {
		printk("GPIO device not ready\n");
		return 0;
	}

	int err = gpio_pin_configure_dt(&tx_trig, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		printk("Failed to configure tx_trig: %d\n", err);
		return 0;
	}

	err = radio_init(radio_isr);
	if (err != 0) {
		printk("Radio init failed: %d\n", err);
		return 0;
	}

	radio_state = STATE_RX;
	radio_start_rx(rx_buf);

	printk("Listening (2 Mbps NRF_RADIO): ch=%u (%u MHz), TRIG=P0\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL);

	while (1) {
		k_sem_take(&rx_sem, K_FOREVER);

		/* Take an atomic snapshot so another CMD_FIRE cannot tear values. */
		irq_disable(RADIO_IRQn);
		uint8_t seq = last_fire_seq;
		int8_t rssi = last_fire_rssi;
		uint32_t count = fire_count;
		irq_enable(RADIO_IRQn);

		printk("seq=%u rx_fire=OK rssi=%d count=%u\n",
		       seq, rssi, count);
	}
}