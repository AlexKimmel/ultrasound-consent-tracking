/*
 * Shared NRF_RADIO 2 Mbps configuration and helpers for
 * Board A (Receiver Cluster) and Board B (Transmitter Beacon).
 */

#ifndef RADIO_H
#define RADIO_H

#include <stdint.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>

/* RF & framing constants (must match on both boards) */
#define RADIO_CHANNEL       76U             /* 2476 MHz */
#define RADIO_BASE0         0xA7C35E19UL    /* 4-byte base address */
#define RADIO_PREFIX0       0xC2UL          /* 1-byte address prefix (pipe 0) */
#define PKT_LEN             4U              /* [0]=cmd, [1]=seq, [2]=src, [3]=dst */

/* Node & command IDs */
#define NODE_A              0x01U
#define NODE_B              0x02U
#define CMD_FIRE            0x20U
#define CMD_OK              0x21U

#define HFCLK_TIMEOUT_TRIES 5000U           /* ~50 ms max wait at 10 us/iter */

/*
 * Clears latched radio events relevant to the state machine.
 * The trailing dummy read flushes the Cortex-M4 posted-write buffer before
 * ISR exit, preventing spurious RADIO_IRQn re-entry.
 */
static inline void clear_radio_events(void)
{
	NRF_RADIO->EVENTS_CRCOK = 0U;
	NRF_RADIO->EVENTS_RSSIEND = 0U;
	NRF_RADIO->EVENTS_DISABLED = 0U;
	(void)NRF_RADIO->EVENTS_DISABLED;
}

/*
 * Returns the captured RSSI in dBm if hardware sampling finished, else 0.
 * On nRF52833, RSSISAMPLE holds the unsigned magnitude (-dBm) in bits 6:0.
 */
static inline int8_t radio_read_rssi(void)
{
	return NRF_RADIO->EVENTS_RSSIEND ?
	       -(int8_t)(NRF_RADIO->RSSISAMPLE & 0x7FU) : 0;
}

/*
 * Packs a 4-byte command frame into buf and starts TX ramp-up.
 * Hardware shorts auto-start TX when READY and auto-disable when END fires.
 */
static inline void radio_start_tx(uint8_t *buf, uint8_t cmd, uint8_t seq,
				  uint8_t src, uint8_t dst)
{
	buf[0] = cmd;
	buf[1] = seq;
	buf[2] = src;
	buf[3] = dst;

	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)buf;
	NRF_RADIO->TASKS_TXEN = 1U;
}

/*
 * Starts RX ramp-up into buf with hardware RSSI capture on ADDRESS match.
 * Hardware shorts auto-start RX when READY and auto-disable when END fires.
 */
static inline void radio_start_rx(uint8_t *buf)
{
	clear_radio_events();
	NRF_RADIO->SHORTS = RADIO_SHORTS_READY_START_Msk |
			    RADIO_SHORTS_END_DISABLE_Msk |
			    RADIO_SHORTS_ADDRESS_RSSISTART_Msk;
	NRF_RADIO->PACKETPTR = (uint32_t)buf;
	NRF_RADIO->TASKS_RXEN = 1U;
}

/*
 * Starts HFXO, configures NRF_RADIO for 2 Mbps proprietary mode on channel 76,
 * enables only the DISABLED interrupt, and registers the caller's ISR.
 */
int radio_init(void (*isr)(const void *arg));

#endif /* RADIO_H */