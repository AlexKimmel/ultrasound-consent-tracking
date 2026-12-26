/*
 * Board A: Receiver Cluster (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO 2 Mbps 2-way handshake: CMD_FIRE -> CMD_OK
 */

#include "radio.h"

#include <stdint.h>
#include <zephyr/sys/printk.h>

#define PING_INTERVAL_MS     50
#define HANDSHAKE_TIMEOUT_MS 15

enum radio_state { STATE_IDLE, STATE_TX_FIRE, STATE_WAIT_OK };

/* Static DMA buffers for NRF_RADIO->PACKETPTR (must stay valid during TX/RX). */
static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static K_SEM_DEFINE(handshake_sem, 0, 1);

static volatile enum radio_state radio_state = STATE_IDLE;
static volatile uint8_t active_seq;
static volatile int8_t last_ok_rssi;
static volatile uint32_t t_start_us;
static volatile uint32_t t_fire_done_us;
static volatile uint32_t t_end_us;

/*
 * Snapshots the free-running 32-bit NRF_TIMER1 counter (1 us/tick).
 * Unsigned subtraction (t_end - t_start) handles rollover cleanly.
 */
static inline uint32_t timer_now_us(void)
{
	NRF_TIMER1->TASKS_CAPTURE[0] = 1U;
	return NRF_TIMER1->CC[0];
}

/*
 * Fires whenever NRF_RADIO reaches DISABLED (via END_DISABLE short), so
 * starting the next TXEN or RXEN inside this ISR is always safe.
 */
static void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	uint32_t now_us = timer_now_us();
	uint32_t crc_ok = NRF_RADIO->EVENTS_CRCOK;
	int8_t rssi = radio_read_rssi();

	clear_radio_events();

	switch (radio_state) {
	case STATE_TX_FIRE:
		/* CMD_FIRE finished sending; switch straight to RX for CMD_OK. */
		t_fire_done_us = now_us;
		/* Prefer PPI + GPIOTE over a blocking pulse inside this ISR. */
		radio_state = STATE_WAIT_OK;
		radio_start_rx(rx_buf);
		break;

	case STATE_WAIT_OK:
		if (crc_ok && rx_buf[0] == CMD_OK &&
		    rx_buf[1] == active_seq && rx_buf[2] == NODE_B &&
		    rx_buf[3] == NODE_A) {
			/* Valid reply: record timing/RSSI and wake main loop. */
			t_end_us = now_us;
			last_ok_rssi = rssi;
			radio_state = STATE_IDLE;
			k_sem_give(&handshake_sem);
		} else {
			/* Bad CRC or wrong packet: keep listening until timeout. */
			radio_start_rx(rx_buf);
		}
		break;

	default:
		break;
	}
}

int main(void)
{
	printk("Board A booting (2-way FIRE -> OK)...\n");

	int err = radio_init(radio_isr);
	if (err != 0) {
		printk("Radio init failed: %d\n", err);
		return 0;
	}

	/* Configure NRF_TIMER1 as a 32-bit 1 MHz (1 us/tick) timestamp counter. */
	NRF_TIMER1->TASKS_STOP = 1U;
	NRF_TIMER1->MODE = TIMER_MODE_MODE_Timer;
	NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	NRF_TIMER1->PRESCALER = 4U; /* 16 MHz / 2^4 = 1 MHz */
	NRF_TIMER1->TASKS_CLEAR = 1U;
	NRF_TIMER1->TASKS_START = 1U;

	printk("Ready (2 Mbps NRF_RADIO): ch=%u (%u MHz)\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL);

	uint8_t seq = 0U;
	uint32_t min_us = UINT32_MAX, max_us = 0U, ok_count = 0U;
	uint64_t sum_us = 0U;

	while (1) {
		k_sem_reset(&handshake_sem);
		active_seq = seq;
		t_start_us = timer_now_us();

		radio_state = STATE_TX_FIRE;
		radio_start_tx(tx_buf, CMD_FIRE, seq, NODE_A, NODE_B);

		if (k_sem_take(&handshake_sem, K_MSEC(HANDSHAKE_TIMEOUT_MS)) == 0) {
			uint32_t dt = t_end_us - t_start_us;
			if (dt < min_us) min_us = dt;
			if (dt > max_us) max_us = dt;
			sum_us += dt;
			ok_count++;

			printk("seq=%u dt=%u us [fire=%u ok=%u] "
			       "(min=%u max=%u avg=%u) rssi=%d\n",
			       seq, dt, t_fire_done_us - t_start_us,
			       t_end_us - t_fire_done_us, min_us, max_us,
			       (uint32_t)(sum_us / ok_count), last_ok_rssi);
		} else {
			/* Force radio back to DISABLED cleanly so no stale IRQ fires. */
			irq_disable(RADIO_IRQn);
			NRF_RADIO->TASKS_DISABLE = 1U;
			while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {
			}
			clear_radio_events();
			NVIC_ClearPendingIRQ(RADIO_IRQn);
			radio_state = STATE_IDLE;
			irq_enable(RADIO_IRQn);

			printk("seq=%u handshake=TIMEOUT\n", seq);
		}

		seq++;
		k_msleep(PING_INTERVAL_MS);
	}
}
