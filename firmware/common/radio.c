/*
 * Shared NRF_RADIO initialization for BBC micro:bit V2 (nRF52833).
 */

#include "radio.h"

#include <errno.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/sys/onoff.h>

/* Must be static: Zephyr's onoff manager retains a pointer to this client. */
static struct onoff_client hfclk_cli;

/* Runtime callback pointer; IRQ_CONNECT requires a compile-time symbol. */
static void (*radio_user_isr)(const void *arg);

static void radio_irq_trampoline(const void *arg)
{
	if (radio_user_isr) {
		radio_user_isr(arg);
	}
}

/*
 * Requests the high-frequency crystal oscillator (HFXO) and busy-waits until
 * stable. Returns -ETIMEDOUT if the crystal fails to start.
 */
static int start_hfclk(void)
{
	struct onoff_manager *mgr =
		z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
	if (!mgr) {
		return -ENODEV;
	}

	sys_notify_init_spinwait(&hfclk_cli.notify);
	int err = onoff_request(mgr, &hfclk_cli);
	if (err < 0) {
		return err;
	}

	int res = 0;
	for (uint32_t i = 0U; i < HFCLK_TIMEOUT_TRIES; i++) {
		err = sys_notify_fetch_result(&hfclk_cli.notify, &res);
		if (err != -EAGAIN) {
			return (err < 0) ? err : res;
		}
		k_busy_wait(10);
	}

	return -ETIMEDOUT;
}

int radio_init(void (*isr)(const void *arg))
{
	int err = start_hfclk();
	if (err != 0) {
		return err;
	}

	NRF_RADIO->POWER = 1U;
	NRF_RADIO->MODE = RADIO_MODE_MODE_Nrf_2Mbit;
	NRF_RADIO->FREQUENCY = RADIO_CHANNEL;           /* 2400 + ch MHz */
	NRF_RADIO->TXPOWER = RADIO_TXPOWER_TXPOWER_Pos4dBm;

	/* 5-byte pipe 0 address: 4-byte BASE0 (BALEN=4) + 1-byte PREFIX0 */
	NRF_RADIO->BASE0 = RADIO_BASE0;
	NRF_RADIO->PREFIX0 = RADIO_PREFIX0;
	NRF_RADIO->TXADDRESS = 0UL;
	NRF_RADIO->RXADDRESSES = RADIO_RXADDRESSES_ADDR0_Enabled;

	/* Fixed 4-byte whitened payload with 16-bit preamble (bit 6 of IV = 1) */
	NRF_RADIO->PCNF0 = (RADIO_PCNF0_PLEN_16bit << RADIO_PCNF0_PLEN_Pos);
	NRF_RADIO->PCNF1 = (PKT_LEN << RADIO_PCNF1_MAXLEN_Pos) |
			   (PKT_LEN << RADIO_PCNF1_STATLEN_Pos) |
			   (4UL << RADIO_PCNF1_BALEN_Pos) |
			   (RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos);
	NRF_RADIO->DATAWHITEIV = 0x40U | (RADIO_CHANNEL & 0x3FU);

	/* 2-byte CRC-16-CCITT, excluding the address field */
	NRF_RADIO->CRCCNF = RADIO_CRCCNF_LEN_Two |
			    (RADIO_CRCCNF_SKIPADDR_Skip << RADIO_CRCCNF_SKIPADDR_Pos);
	NRF_RADIO->CRCPOLY = 0x11021UL;
	NRF_RADIO->CRCINIT = 0xFFFFUL;

	/* Fast ramp-up (40 us) and center frequency TX */
	NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos) |
			      (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);

	/* Only interrupt when the radio finishes and returns to DISABLED */
	clear_radio_events();
	NVIC_ClearPendingIRQ(RADIO_IRQn);
	NRF_RADIO->INTENCLR = 0xFFFFFFFFUL;
	NRF_RADIO->INTENSET = RADIO_INTENSET_DISABLED_Msk;

	radio_user_isr = isr;
	IRQ_CONNECT(RADIO_IRQn, 1, radio_irq_trampoline, NULL, 0);
	irq_enable(RADIO_IRQn);
	return 0;
}