/*
 * Board B: Transmitter Beacon Firmware (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO in proprietary 2 Mbps mode (zero Zephyr/Nordic changes).
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

/* Shared RF settings (must match Board A) */
#define RADIO_CHANNEL       76U     /* 2476 MHz (above Wi-Fi Ch 11) */
#define RADIO_TXPOWER       RADIO_TXPOWER_TXPOWER_Pos4dBm
#define RADIO_BASE0         0xA7C35E19UL
#define RADIO_PREFIX0       0xC2UL
#define PKT_LEN             4U      /* [0]=cmd, [1]=seq, [2]=src, [3]=dst */

#define NODE_BOARD_A        0x01U
#define NODE_BOARD_B        0x02U

#define CMD_SYNC_REQ        0x10U
#define CMD_ACK_READY       0x11U
#define CMD_FIRE            0x20U

/* Wait after RX before replying so Board A finishes TXDISABLE + RXRU */
#define TURNAROUND_DELAY_US 60U

enum radio_state {
	STATE_RX = 0,
	STATE_TX_ACK,
};

static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static volatile enum radio_state radio_state = STATE_RX;
static int primed_seq = -1;

/* Telemetry passed from radio_isr() to main loop */
static volatile bool rx_event_pending;
static volatile uint32_t fire_count;
static volatile uint8_t last_fire_seq;
static volatile int8_t last_fire_rssi;

static inline void clear_radio_events(void)
{
	NRF_RADIO->EVENTS_END = 0U;
	NRF_RADIO->EVENTS_CRCOK = 0U;
	NRF_RADIO->EVENTS_CRCERROR = 0U;
	NRF_RADIO->EVENTS_RSSIEND = 0U;
	NRF_RADIO->EVENTS_DISABLED = 0U;
	(void)NRF_RADIO->EVENTS_DISABLED;
}

static void start_rx(void)
{
	radio_state = STATE_RX;
	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk |
			    RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)rx_buf;
	NRF_RADIO->TASKS_RXEN = 1U;
}

static void start_tx_ack(uint8_t seq)
{
	tx_buf[0] = CMD_ACK_READY;
	tx_buf[1] = seq;
	tx_buf[2] = NODE_BOARD_B;
	tx_buf[3] = NODE_BOARD_A;

	radio_state = STATE_TX_ACK;
	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)tx_buf;
	NRF_RADIO->TASKS_TXEN = 1U;
}

static void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if (NRF_RADIO->EVENTS_DISABLED == 0U) {
		return;
	}

	uint32_t end_ev = NRF_RADIO->EVENTS_END;
	uint32_t crc_ok = NRF_RADIO->EVENTS_CRCOK;
	uint32_t rssi_done = NRF_RADIO->EVENTS_RSSIEND;
	int8_t rssi = (rssi_done != 0U) ?
		      -(int8_t)(NRF_RADIO->RSSISAMPLE & 0x7FU) : 0;

	clear_radio_events();

	if (end_ev == 0U) {
		return;
	}

	if (radio_state == STATE_TX_ACK) {
		start_rx();
		return;
	}

	if ((crc_ok != 0U) &&
	    (rx_buf[2] == NODE_BOARD_A) &&
	    (rx_buf[3] == NODE_BOARD_B)) {
		uint8_t cmd = rx_buf[0];
		uint8_t seq = rx_buf[1];

		if (cmd == CMD_SYNC_REQ) {
			primed_seq = seq;
			k_busy_wait(TURNAROUND_DELAY_US);
			start_tx_ack(seq);
			return;
		} else if ((cmd == CMD_FIRE) && (seq == primed_seq)) {
			primed_seq = -1;
			/* TODO: Pulse P0 TRIG HIGH for 10 us here to fire ultrasound */
			fire_count++;
			last_fire_seq = seq;
			last_fire_rssi = rssi;
			rx_event_pending = true;
		}
	}

	start_rx();
}

#include <zephyr/sys/onoff.h>

static struct onoff_client hfclk_cli;

static int start_hfclk(void)
{
	struct onoff_manager *mgr =
		z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);

	if (mgr == NULL) {
		printk("HFCLK onoff manager unavailable\n");
		return -ENODEV;
	}

	sys_notify_init_spinwait(&hfclk_cli.notify);

	int err = onoff_request(mgr, &hfclk_cli);

	if (err < 0) {
		printk("onoff_request failed: %d\n", err);
		return err;
	}

	int ret;
	int res = 0;

	do {
		ret = sys_notify_fetch_result(&hfclk_cli.notify, &res);
		if (ret == -EAGAIN) {
			k_busy_wait(10);
		}
	} while (ret == -EAGAIN);

	if (ret < 0) {
		printk("HFCLK notify failed: %d\n", ret);
		return ret;
	}

	if (res != 0) {
		printk("HFCLK start failed: %d\n", res);
	}

	return res;
}

static int init_radio(void)
{
	int err = start_hfclk();

	if (err != 0) {
		return err;
	}

	NRF_RADIO->POWER = 1U;
	if (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {
		NRF_RADIO->TASKS_DISABLE = 1U;
		while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {
		}
	}

	NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_2Mbit << RADIO_MODE_MODE_Pos);
	NRF_RADIO->FREQUENCY = RADIO_CHANNEL;
	NRF_RADIO->TXPOWER = (RADIO_TXPOWER << RADIO_TXPOWER_TXPOWER_Pos);

	NRF_RADIO->BASE0 = RADIO_BASE0;
	NRF_RADIO->PREFIX0 = RADIO_PREFIX0;
	NRF_RADIO->TXADDRESS = 0UL;
	NRF_RADIO->RXADDRESSES =
		(RADIO_RXADDRESSES_ADDR0_Enabled << RADIO_RXADDRESSES_ADDR0_Pos);

	/* Fixed 4-byte payload, 16-bit preamble (recommended at 2 Mbps), 5-byte addr */
	NRF_RADIO->PCNF0 =
		(0UL << RADIO_PCNF0_LFLEN_Pos) |
		(0UL << RADIO_PCNF0_S0LEN_Pos) |
		(0UL << RADIO_PCNF0_S1LEN_Pos) |
		(RADIO_PCNF0_PLEN_16bit << RADIO_PCNF0_PLEN_Pos);
	NRF_RADIO->PCNF1 =
		((uint32_t)PKT_LEN << RADIO_PCNF1_MAXLEN_Pos) |
		((uint32_t)PKT_LEN << RADIO_PCNF1_STATLEN_Pos) |
		(4UL << RADIO_PCNF1_BALEN_Pos) |
		(RADIO_PCNF1_ENDIAN_Little << RADIO_PCNF1_ENDIAN_Pos) |
		(RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos);
	NRF_RADIO->DATAWHITEIV = 0x40U | (RADIO_CHANNEL & 0x3FU);

	/* 16-bit CCITT CRC over payload */
	NRF_RADIO->CRCCNF =
		(RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos) |
		(RADIO_CRCCNF_SKIPADDR_Skip << RADIO_CRCCNF_SKIPADDR_Pos);
	NRF_RADIO->CRCPOLY = 0x11021UL;
	NRF_RADIO->CRCINIT = 0xFFFFUL;

	/* Fast 40 us ramp-up */
	NRF_RADIO->MODECNF0 =
		(RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos) |
		(RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);

	clear_radio_events();
	NVIC_ClearPendingIRQ(RADIO_IRQn);
	NRF_RADIO->INTENCLR = 0xFFFFFFFFUL;
	NRF_RADIO->INTENSET = RADIO_INTENSET_DISABLED_Msk;

	IRQ_CONNECT(RADIO_IRQn, 1, radio_isr, NULL, 0);
	irq_enable(RADIO_IRQn);

	start_rx();
	return 0;
}

int main(void)
{
	printk("Board B booting...\n");

	int err = init_radio();

	if (err != 0) {
		printk("Radio init failed: %d\n", err);
		return 0;
	}

	printk("Listening (2 Mbps NRF_RADIO): ch=%u (%u MHz)\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL);

	while (1) {
		if (rx_event_pending) {
			rx_event_pending = false;
			uint8_t seq = last_fire_seq;
			int8_t rssi = last_fire_rssi;
			uint32_t count = fire_count;

			printk("seq=%u rx_fire=OK rssi=%d count=%u\n",
			       seq, (int)rssi, (unsigned int)count);
		}
		k_msleep(1);
	}

	return 0;
}