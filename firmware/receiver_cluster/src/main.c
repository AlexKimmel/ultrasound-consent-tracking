/*
 * Board A: Receiver Cluster (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO 2 Mbps 2-way handshake: CMD_FIRE -> CMD_OK
 * Starts listening for ECHO only after receiving CMD_OK, using an edge IRQ.
 * Logs raw timing fields so linear scale vs. fixed offset can be verified.
 */

#include "radio.h"

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/printk.h>

#define PING_INTERVAL_MS     100
#define HANDSHAKE_TIMEOUT_MS 15
#define ECHO_TIMEOUT_MS      30      /* ~10.3 m one-way in air */

#define TRIG_PULSE_US        10U
/*
 * Test with 1 first (if module needs TRIG to arm ECHO), then try 0 if your
 * receiver dish is listen-only and shouldn't fire its own acoustic ping.
 */
#define RX_SEND_TRIG         1

/*
 * Two-point linear calibration (disabled by default: scale=1000, offset=0).
 * After logging a 3rd distance, you can fit:
 *   calibrated_us = (echo_width_us * CALIB_SCALE_NUM) / 1000 + CALIB_OFFSET_US
 */
#define CALIB_SCALE_NUM      1077U
#define CALIB_OFFSET_US      183

enum radio_state { STATE_IDLE, STATE_TX_FIRE, STATE_WAIT_OK };

static const struct gpio_dt_spec rx_trig =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), trig_gpios);
static const struct gpio_dt_spec rx_echo =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), echo_gpios);

static struct gpio_callback echo_cb_data;

/* Static DMA buffers for NRF_RADIO->PACKETPTR (must stay valid during TX/RX). */
static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static K_SEM_DEFINE(handshake_sem, 0, 1);
static K_SEM_DEFINE(echo_sem, 0, 1);

static volatile enum radio_state radio_state = STATE_IDLE;
static volatile uint8_t active_seq;
static volatile int8_t last_ok_rssi;
static volatile uint32_t t_start_us;
static volatile uint32_t t_fire_done_us;
static volatile uint32_t t_end_us;

static volatile bool echo_armed;
static volatile bool echo_got_rise;
static volatile uint32_t t_echo_rise_us;
static volatile uint32_t t_echo_fall_us;

static inline uint32_t timer_now_us(void)
{
	NRF_TIMER1->TASKS_CAPTURE[0] = 1U;
	return NRF_TIMER1->CC[0];
}

static void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	uint32_t now_us = timer_now_us();
	uint32_t crc_ok = NRF_RADIO->EVENTS_CRCOK;
	int8_t rssi = radio_read_rssi();

	clear_radio_events();

	switch (radio_state) {
	case STATE_TX_FIRE:
		t_fire_done_us = now_us;
		radio_state = STATE_WAIT_OK;
		radio_start_rx(rx_buf);
		break;

	case STATE_WAIT_OK:
		if (crc_ok && rx_buf[0] == CMD_OK &&
		    rx_buf[1] == active_seq && rx_buf[2] == NODE_B &&
		    rx_buf[3] == NODE_A) {
			t_end_us = now_us;
			last_ok_rssi = rssi;
			radio_state = STATE_IDLE;
			k_sem_give(&handshake_sem);
		} else {
			radio_start_rx(rx_buf);
		}
		break;

	default:
		break;
	}
}

/*
 * Captures ECHO rising and falling edges with NRF_TIMER1 when armed.
 * Signals echo_sem once the falling edge completes.
 */
static void echo_isr(const struct device *dev, struct gpio_callback *cb,
		     uint32_t pins)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	ARG_UNUSED(pins);

	if (!echo_armed) {
		return;
	}

	uint32_t now_us = timer_now_us();

	if (gpio_pin_get_dt(&rx_echo) != 0) {
		if (!echo_got_rise) {
			t_echo_rise_us = now_us;
			echo_got_rise = true;
		}
	} else if (echo_got_rise) {
		t_echo_fall_us = now_us;
		echo_armed = false;
		k_sem_give(&echo_sem);
	}
}

/*
 * Arms the ECHO edge interrupt (and optionally pulses rx_trig), then waits for
 * the echo pulse to finish. Outputs both rise latency (from t0_us) and width.
 */
static int listen_ultrasound(uint32_t t0_us, uint32_t *out_rise_us,
			     uint32_t *out_width_us)
{
	k_sem_reset(&echo_sem);
	echo_got_rise = false;
	echo_armed = true;

#if RX_SEND_TRIG
	gpio_pin_set_dt(&rx_trig, 1);
	k_busy_wait(TRIG_PULSE_US);
	gpio_pin_set_dt(&rx_trig, 0);
#endif

	if (k_sem_take(&echo_sem, K_MSEC(ECHO_TIMEOUT_MS)) != 0) {
		echo_armed = false;
		return -1;
	}

	*out_rise_us = t_echo_rise_us - t0_us;
	*out_width_us = t_echo_fall_us - t_echo_rise_us;
	return 0;
}

int main(void)
{
	printk("Board A booting (2-way FIRE -> OK -> ultrasound RX)...\n");

	if (!gpio_is_ready_dt(&rx_trig) || !gpio_is_ready_dt(&rx_echo)) {
		printk("GPIO device not ready\n");
		return 0;
	}

	int err = gpio_pin_configure_dt(&rx_trig, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		printk("Failed to configure rx_trig: %d\n", err);
		return 0;
	}

	err = gpio_pin_configure_dt(&rx_echo, GPIO_INPUT);
	if (err != 0) {
		printk("Failed to configure rx_echo: %d\n", err);
		return 0;
	}

	err = gpio_pin_interrupt_configure_dt(&rx_echo, GPIO_INT_EDGE_BOTH);
	if (err != 0) {
		printk("Failed to configure ECHO IRQ: %d\n", err);
		return 0;
	}

	gpio_init_callback(&echo_cb_data, echo_isr, BIT(rx_echo.pin));
	gpio_add_callback(rx_echo.port, &echo_cb_data);

	err = radio_init(radio_isr);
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

	printk("Ready (2 Mbps NRF_RADIO): ch=%u (%u MHz), TRIG=P0 (en=%d), ECHO=P1\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL, RX_SEND_TRIG);

	uint8_t seq = 0U;

	while (1) {
		k_sem_reset(&handshake_sem);
		active_seq = seq;
		t_start_us = timer_now_us();

		/* Step 1: Send CMD_FIRE to Board B (Transmitter Beacon) */
		radio_state = STATE_TX_FIRE;
		radio_start_tx(tx_buf, CMD_FIRE, seq, NODE_A, NODE_B);

		/* Step 2: Wait for CMD_OK response before listening */
		if (k_sem_take(&handshake_sem, K_MSEC(HANDSHAKE_TIMEOUT_MS)) == 0) {
			uint32_t rf_dt = t_end_us - t_start_us;
			uint32_t t0_us = t_fire_done_us;
			uint32_t rise_us = 0U;
			uint32_t echo_width_us = 0U;

			/* Step 3: Listen on the single ultrasonic receiver */
			if (listen_ultrasound(t0_us, &rise_us, &echo_width_us) == 0) {
				int32_t cal_us = (int32_t)((echo_width_us * CALIB_SCALE_NUM) / 1000U)
						 + CALIB_OFFSET_US;
				if (cal_us < 0) {
					cal_us = 0;
				}
				/* One-way distance from ECHO width (~0.343 mm/us) */
				uint32_t dist_mm = ((uint32_t)cal_us * 343U) / 1000U;

				printk("seq=%u rf=%u us rssi=%d | rise=%u us width=%u us dist=%u mm\n",
				       seq, rf_dt, last_ok_rssi, rise_us, echo_width_us, dist_mm);
			} else {
				printk("seq=%u rf=%u us rssi=%d | ultrasound=TIMEOUT\n",
				       seq, rf_dt, last_ok_rssi);
			}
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