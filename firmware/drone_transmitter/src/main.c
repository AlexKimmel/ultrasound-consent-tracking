/*
 * Board B: Transmitter Beacon (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO 2 Mbps 2-way responder: CMD_FIRE -> CMD_OK
 */

#include "radio.h"

#include <stdint.h>
#include <zephyr/sys/printk.h>

/* Delay before replying so Board A finishes TX disable + RX ramp-up. */
#define TURNAROUND_DELAY_US 60U

enum radio_state { STATE_RX, STATE_TX_OK };

/* Static DMA buffers for NRF_RADIO->PACKETPTR (must stay valid during TX/RX). */
static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static K_SEM_DEFINE(rx_sem, 0, 1);

static volatile enum radio_state radio_state = STATE_RX;
static volatile uint32_t fire_count;
static volatile uint8_t last_fire_seq;
static volatile int8_t last_fire_rssi;

/*
 * Fires whenever NRF_RADIO reaches DISABLED (via END_DISABLE short).
 * After replying with CMD_OK it re-arms RX; after receiving a valid CMD_FIRE
 * it records telemetry, waits for Board A's turnaround window, and replies.
 */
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

		/* TODO: Replace with PPI + GPIOTE trigger for P0 ultrasound pulse */
		fire_count++;
		last_fire_seq = seq;
		last_fire_rssi = rssi;
		k_sem_give(&rx_sem);

		/* TODO: Move TURNAROUND_DELAY_US to a hardware timer when adding P0 */
		k_busy_wait(TURNAROUND_DELAY_US);
		radio_state = STATE_TX_OK;
		radio_start_tx(tx_buf, CMD_OK, seq, NODE_B, NODE_A);
		return;
	}

	/* Bad CRC or unrelated frame: keep listening. */
	radio_start_rx(rx_buf);
}

int main(void)
{
	printk("Board B booting (2-way FIRE -> OK)...\n");

	int err = radio_init(radio_isr);
	if (err != 0) {
		printk("Radio init failed: %d\n", err);
		return 0;
	}

	radio_state = STATE_RX;
	radio_start_rx(rx_buf);

	printk("Listening (2 Mbps NRF_RADIO): ch=%u (%u MHz)\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL);

	/* Block until radio_isr signals a valid CMD_FIRE, then log outside ISR. */
	while (1) {
		k_sem_take(&rx_sem, K_FOREVER);
		printk("seq=%u rx_fire=OK rssi=%d count=%u\n",
		       last_fire_seq, last_fire_rssi, fire_count);
	}
}
