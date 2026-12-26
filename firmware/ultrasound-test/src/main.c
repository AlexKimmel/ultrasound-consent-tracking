/*
 * Standalone Ultrasonic Sensor Test (BBC micro:bit V2, nRF52833)
 * TRIG: P0 (P0.02)  |  ECHO: P1 (P0.03)
 * Uses NRF_TIMER1 at 1 us/tick to measure ECHO high-pulse width.
 */

#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#define TRIG_PULSE_US        10U
#define ECHO_TIMEOUT_US      30000U   /* ~5.1 m max round-trip in air */
#define PING_INTERVAL_MS     100      /* 10 Hz, allows echoes to ring down */

static const struct gpio_dt_spec trig =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), trig_gpios);
static const struct gpio_dt_spec echo =
	GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), echo_gpios);

static inline uint32_t timer_now_us(void)
{
	NRF_TIMER1->TASKS_CAPTURE[0] = 1U;
	return NRF_TIMER1->CC[0];
}

static void timer1_init(void)
{
	NRF_TIMER1->TASKS_STOP = 1U;
	NRF_TIMER1->MODE = TIMER_MODE_MODE_Timer;
	NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
	NRF_TIMER1->PRESCALER = 4U; /* 16 MHz / 2^4 = 1 MHz (1 us/tick) */
	NRF_TIMER1->TASKS_CLEAR = 1U;
	NRF_TIMER1->TASKS_START = 1U;
}

/*
 * Sends a 10 us TRIG pulse and measures the ECHO HIGH duration in microseconds.
 * Returns 0 on success, or -1 if ECHO timed out waiting to go HIGH or LOW.
 */
static int measure_echo_us(uint32_t *out_us)
{
	/* Ensure clean LOW before pulsing */
	gpio_pin_set_dt(&trig, 0);
	k_busy_wait(2);

	/* 10 us trigger pulse */
	gpio_pin_set_dt(&trig, 1);
	k_busy_wait(TRIG_PULSE_US);
	gpio_pin_set_dt(&trig, 0);

	/* Wait for ECHO rising edge */
	uint32_t t_wait = timer_now_us();
	while (gpio_pin_get_dt(&echo) == 0) {
		if ((timer_now_us() - t_wait) > ECHO_TIMEOUT_US) {
			return -1;
		}
	}

	uint32_t t_rise = timer_now_us();

	/* Wait for ECHO falling edge */
	while (gpio_pin_get_dt(&echo) != 0) {
		if ((timer_now_us() - t_rise) > ECHO_TIMEOUT_US) {
			return -1;
		}
	}

	*out_us = timer_now_us() - t_rise;
	return 0;
}

int main(void)
{
	printk("Ultrasound sensor test booting...\n");

	if (!gpio_is_ready_dt(&trig) || !gpio_is_ready_dt(&echo)) {
		printk("GPIO device not ready\n");
		return 0;
	}

	int err = gpio_pin_configure_dt(&trig, GPIO_OUTPUT_INACTIVE);
	if (err != 0) {
		printk("Failed to configure TRIG: %d\n", err);
		return 0;
	}

	err = gpio_pin_configure_dt(&echo, GPIO_INPUT);
	if (err != 0) {
		printk("Failed to configure ECHO: %d\n", err);
		return 0;
	}

	timer1_init();
	printk("Ready: TRIG=P0 (P0.02), ECHO=P1 (P0.03)\n");

	while (1) {
		uint32_t echo_us = 0U;

		if (measure_echo_us(&echo_us) == 0) {
			/* Distance in mm: (echo_us * 0.343 mm/us) / 2 ≈ echo_us * 343 / 2000 */
			uint32_t dist_mm = (echo_us * 343U) / 2000U;
			printk("echo=%u us  dist=%u mm\n", echo_us, dist_mm);
		} else {
			printk("echo=TIMEOUT\n");
		}

		k_msleep(PING_INTERVAL_MS);
	}
}