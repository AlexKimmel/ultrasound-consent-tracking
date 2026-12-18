/*
 * Board A: Receiver Cluster Firmware (BBC micro:bit V2, nRF52833)
 * Direct NRF_RADIO in proprietary 2 Mbps mode (zero Zephyr/Nordic changes).
 *
 * 3-step handshake every 50 ms:
 *   1. Board A -> Board B: CMD_SYNC_REQ  (seq)
 *   2. Board B -> Board A: CMD_ACK_READY (seq)
 *   3. Board A -> Board B: CMD_FIRE      (seq) -> trigger ultrasound
 */

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/onoff.h>
#include <zephyr/sys/printk.h>

/* Shared RF settings (must match Board B) */
#define RADIO_CHANNEL        76U     /* 2476 MHz (above Wi-Fi Ch 11) */
#define RADIO_TXPOWER        RADIO_TXPOWER_TXPOWER_Pos4dBm
#define RADIO_BASE0          0xA7C35E19UL
#define RADIO_PREFIX0        0xC2UL
#define PKT_LEN              4U      /* [0]=cmd, [1]=seq, [2]=src, [3]=dst */

#define NODE_BOARD_A         0x01U
#define NODE_BOARD_B         0x02U

#define CMD_SYNC_REQ         0x10U
#define CMD_ACK_READY        0x11U
#define CMD_FIRE             0x20U

/* Wait after RX before replying so peer finishes TXDISABLE (~6 us) + RXRU (40 us) */
#define TURNAROUND_DELAY_US  60U

#define PING_INTERVAL_MS     50
#define HANDSHAKE_TIMEOUT_MS 15

enum radio_state {
	STATE_IDLE = 0,
	STATE_TX_SYNC,
	STATE_WAIT_ACK,
	STATE_TX_FIRE,
};

static uint8_t tx_buf[PKT_LEN];
static uint8_t rx_buf[PKT_LEN];

static volatile enum radio_state radio_state = STATE_IDLE;
static volatile uint8_t active_seq;
static volatile bool handshake_done;
static volatile bool handshake_ok;
static volatile int8_t last_ack_rssi;

/* Handshake timestamps captured with NRF_TIMER1 (1 us ticks) */
static volatile uint32_t t_start_us;
static volatile uint32_t t_sync_done_us;
static volatile uint32_t t_ack_rx_us;
static volatile uint32_t t_end_us;

static struct onoff_client hfclk_cli;

static void init_timer_us(void)
{
	NRF_TIMER1->TASKS_STOP = 1U;
	NRF_TIMER1->MODE = (TIMER_MODE_MODE_Timer << TIMER_MODE_MODE_Pos);
	NRF_TIMER1->BITMODE = (TIMER_BITMODE_BITMODE_32Bit << TIMER_BITMODE_BITMODE_Pos);
	NRF_TIMER1->PRESCALER = 4U; /* 16 MHz / 2^4 = 1 MHz -> 1 us per tick */
	NRF_TIMER1->TASKS_CLEAR = 1U;
	NRF_TIMER1->TASKS_START = 1U;
}

static inline uint32_t timer_now_us(void)
{
	NRF_TIMER1->TASKS_CAPTURE[0] = 1U;
	return NRF_TIMER1->CC[0];
}

static inline void clear_radio_events(void)
{
	NRF_RADIO->EVENTS_END = 0U;
	NRF_RADIO->EVENTS_CRCOK = 0U;
	NRF_RADIO->EVENTS_CRCERROR = 0U;
	NRF_RADIO->EVENTS_RSSIEND = 0U;
	NRF_RADIO->EVENTS_DISABLED = 0U;
	(void)NRF_RADIO->EVENTS_DISABLED;
}

static void start_tx(enum radio_state next_state, uint8_t cmd, uint8_t seq)
{
	tx_buf[0] = cmd;
	tx_buf[1] = seq;
	tx_buf[2] = NODE_BOARD_A;
	tx_buf[3] = NODE_BOARD_B;

	radio_state = next_state;
	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)tx_buf;
	NRF_RADIO->TASKS_TXEN = 1U;
}

static void start_rx(enum radio_state next_state)
{
	radio_state = next_state;
	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk |
			    RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)rx_buf;
	NRF_RADIO->TASKS_RXEN = 1U;
}

static void radio_isr(const void *arg)
{
	ARG_UNUSED(arg);

	if (NRF_RADIO->EVENTS_DISABLED == 0U) {
		return;
	}

	uint32_t now_us = timer_now_us();

	uint32_t end_ev = NRF_RADIO->EVENTS_END;
	uint32_t crc_ok = NRF_RADIO->EVENTS_CRCOK;
	uint32_t rssi_done = NRF_RADIO->EVENTS_RSSIEND;
	int8_t rssi = (rssi_done != 0U) ?
		      -(int8_t)(NRF_RADIO->RSSISAMPLE & 0x7FU) : 0;

	clear_radio_events();

	if (end_ev == 0U) {
		return;
	}

	switch (radio_state) {
	case STATE_TX_SYNC:
		t_sync_done_us = now_us;
		start_rx(STATE_WAIT_ACK);
		break;

	case STATE_WAIT_ACK:
		if ((crc_ok != 0U) &&
		    (rx_buf[0] == CMD_ACK_READY) &&
		    (rx_buf[1] == active_seq) &&
		    (rx_buf[2] == NODE_BOARD_B) &&
		    (rx_buf[3] == NODE_BOARD_A)) {
			t_ack_rx_us = now_us;
			last_ack_rssi = rssi;
			k_busy_wait(TURNAROUND_DELAY_US);
			start_tx(STATE_TX_FIRE, CMD_FIRE, active_seq);
		} else {
			/* Ignore stray/corrupt packets and keep listening */
			start_rx(STATE_WAIT_ACK);
		}
		break;

	case STATE_TX_FIRE:
		t_end_us = now_us;
		/* TODO: Pulse shared P0 TRIG HIGH for 10 us here to arm receivers */
		radio_state = STATE_IDLE;
		handshake_ok = true;
		handshake_done = true;
		break;

	default:
		break;
	}
}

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

	return 0;
}

int main(void)
{
	printk("Board A booting...\n");

	int err = init_radio();

	if (err != 0) {
		printk("Radio init failed: %d\n", err);
		return 0;
	}

	init_timer_us();

	printk("Ready (2 Mbps NRF_RADIO): ch=%u (%u MHz)\n",
	       RADIO_CHANNEL, 2400U + RADIO_CHANNEL);

	uint8_t seq_id = 0U;
	uint32_t min_us = UINT32_MAX;
	uint32_t max_us = 0U;
	uint64_t sum_us = 0U;
	uint32_t ok_count = 0U;

	while (1) {
		uint8_t seq = seq_id++;

		active_seq = seq;
		handshake_ok = false;
		handshake_done = false;

		t_start_us = timer_now_us();
		start_tx(STATE_TX_SYNC, CMD_SYNC_REQ, seq);

		int64_t deadline = k_uptime_get() + HANDSHAKE_TIMEOUT_MS;

		while (!handshake_done && (k_uptime_get() < deadline)) {
			k_msleep(1);
		}

		irq_disable(RADIO_IRQn);
		if (!handshake_done) {
			if (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {
				NRF_RADIO->TASKS_DISABLE = 1U;
				while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled) {
				}
			}
			clear_radio_events();
			NVIC_ClearPendingIRQ(RADIO_IRQn);
			radio_state = STATE_IDLE;
		}
		irq_enable(RADIO_IRQn);

		if (handshake_ok) {
			uint32_t dt_us = t_end_us - t_start_us;
			uint32_t sync_us = t_sync_done_us - t_start_us;
			uint32_t ack_us = t_ack_rx_us - t_sync_done_us;
			uint32_t fire_us = t_end_us - t_ack_rx_us;

			if (dt_us < min_us) {
				min_us = dt_us;
			}
			if (dt_us > max_us) {
				max_us = dt_us;
			}
			sum_us += dt_us;
			ok_count++;

			printk("seq=%u dt=%u us [sync=%u ack=%u fire=%u] "
			       "(min=%u max=%u avg=%u) rssi=%d\n",
			       seq,
			       (unsigned int)dt_us,
			       (unsigned int)sync_us,
			       (unsigned int)ack_us,
			       (unsigned int)fire_us,
			       (unsigned int)min_us,
			       (unsigned int)max_us,
			       (unsigned int)(sum_us / ok_count),
			       (int)last_ack_rssi);
		} else {
			printk("seq=%u handshake=TIMEOUT\n", seq);
		}

		k_msleep(PING_INTERVAL_MS);
	}

	return 0;
}