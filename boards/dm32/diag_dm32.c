// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// DM-32UV diagnostics page lines: raw readings for bench checks (cached values only, no bus traffic)
#include <stddef.h>
#include "dm32.h"
#include "config.h"
#include "platform.h"
#include "dmr_rfburst.h"

#if CONFIG_DIAG

typedef struct {
	char *p, *end;
} out_t;

static void put(out_t *o, const char *s)
{
	while (*s && o->p < o->end) {
		*o->p++ = *s++;
	}
}

static void put_u(out_t *o, uint32_t v)
{
	char t[11];
	int n = 0;
	do {
		t[n++] = (char)('0' + v % 10);
		v /= 10;
	} while (v && n < 10);
	while (n && o->p < o->end) {
		*o->p++ = t[--n];
	}
}

static void put_x(out_t *o, uint32_t v, int digits)
{
	for (int i = digits - 1; i >= 0 && o->p < o->end; i--) {
		*o->p++ = "0123456789ABCDEF"[(v >> (4 * i)) & 0xF];
	}
}

#if CONFIG_GPS
static const char *gpst_state_str(uint8_t s)
{
	switch (s) {
	case HRC_GPST_RX_WAIT: return "RXWAIT";
	case HRC_GPST_TALK:    return "TALK";
	case HRC_GPST_BAUD:    return "BAUD";
	case HRC_GPST_EPH:     return "EPH";
	case HRC_GPST_DONE:    return "DONE";
	case HRC_GPST_NO_GPS:  return "NOGPS";
	default:               return "IDLE";
	}
}

static const char *gpst_res_str(uint8_t r)
{
	switch (r) {
	case HRC_GPST_RES_OK:   return "OK";
	case HRC_GPST_RES_NAK:  return "NAK";
	case HRC_GPST_RES_FAIL: return "FAIL";
	case HRC_GPST_RES_SKIP: return "SKIP";
	default:                return "...";
	}
}
#endif

bool dm32_diag_line(uint8_t i, char *buf, uint8_t len)
{
	if (len == 0) {
		return false;
	}
	out_t o = { buf, buf + len - 1 };
#if CONFIG_GPS
	// Put the GPS TX / baud / ephemeris probe lines first so page 1 of Settings > Diagnostics shows them at once
	if (i < 5u) {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		switch (i) {
		case 0:
			put(&o, "gpst ");
			put(&o, gpst_state_str(g.state));
			put(&o, " @");
			put_u(&o, g.active_baud);
			break;
		case 1:
			put(&o, "talk ");
			put(&o, gpst_res_str(g.talk_res));
			put(&o, " txt:");
			put_u(&o, g.txt_seen);
			put(&o, " prt:");
			put_u(&o, g.cfg_prt_seen);
			put(&o, " t");
			put_u(&o, g.tx_bytes);
			break;
		case 2:
			put(&o, "baud ");
			put(&o, gpst_res_str(g.baud_res));
			put(&o, " ");
			put_u(&o, g.active_baud);
			put(&o, " n");
			put_u(&o, g.baud_nmea);
			break;
		case 3:
			put(&o, "aid ");
			put(&o, gpst_res_str(g.aid_res));
			put(&o, " eph ");
			put(&o, gpst_res_str(g.eph_res));
			put(&o, g.rtc_ok ? " rtc:Y" : " rtc:N");
			break;
		default:
			put(&o, "cas ");
			put_u(&o, g.casic_rx);
			put(&o, " a");
			put_u(&o, g.casic_ack);
			put(&o, " n");
			put_u(&o, g.casic_nak);
			if (g.sw[0] != '\0') {
				put(&o, " ");
				put(&o, g.sw);
			} else if (g.hw[0] != '\0') {
				put(&o, " ");
				put(&o, g.hw);
			} else if (g.last_txt[0] != '\0') {
				put(&o, " ");
				put(&o, g.last_txt);
			}
			break;
		}
		*o.p = '\0';
		return true;
	}
	i = (uint8_t)(i - 5u);
#endif
#if CONFIG_DMR
	// The DMR modem counters first (bring-up), then the board readings
	if (i < HRC_DMR_DIAG_LINES) {
		return hrc_dmr_stats_line(i, buf, len);
	}
	i -= HRC_DMR_DIAG_LINES;
#endif
	dm32_radio_diag_t d;
	switch (i) {
	case 0:
		put(&o, "bat ");
		put_u(&o, hrc_adc_last(2));
		put(&o, " ");
		put_u(&o, board.power->battery_mv());
		put(&o, "mV");
		break;
	case 1:
		dm32_radio_diag(&d);
		put(&o, "rssi ");
		put_u(&o, d.rssi_raw);
		put(&o, " nz ");
		put_u(&o, d.noise_raw);
		put(&o, " fm ");
		put_u(&o, d.fm_noise);
		break;
	case 2:
		dm32_radio_diag(&d);
		put(&o, "fd wr ");
		put_u(&o, d.fd_writes);
		put(&o, " uo ");
		put_u(&o, hrc_host_uart_overruns());
		put(&o, " ue ");
		put_u(&o, hrc_host_uart_line_errors());
		break;
	case 3: {	// host port traffic: which side stopped when the link goes quiet
		hrc_uart_traffic_t t;
		hrc_host_uart_traffic(&t);
		put(&o, "ur ");
		put_u(&o, t.rx_bytes);
		put(&o, " ut ");
		put_u(&o, t.tx_bytes);
		put(&o, " ts ");
		put_u(&o, t.tx_stalls);
		break;
	}
	case 4: {
		hrc_uart_traffic_t t;
		uint32_t ms;
		hrc_host_uart_traffic(&t);
		put(&o, "hb ");
		put_u(&o, t.waits);
		put(&o, " ie ");
		put_x(&o, t.ier, 2);
		put(&o, " fl ");
		put(&o, hrc_flash_spi0_holder(&ms));
		put(&o, " ");
		put_u(&o, ms);
		break;
	}
	case 5:
		put(&o, "flash ");
		put_x(&o, hrc_flash_spi0_jedec(), 6);
		put(&o, " cal ");
		put(&o, bf_cal_source());
		dm32_radio_diag(&d);
		put(&o, " rf ");
		put(&o, (char[]){ d.rf_setup, '\0' });
		break;
	case 6:
		put(&o, "txc ");
		put_u(&o, bf_cal_tx_center());
		put(&o, " mod ");
		put_x(&o, bf_cal_modcal(145000000u), 4);
		put(&o, " ");
		put_x(&o, bf_cal_modcal(435000000u), 4);
		break;
	case 7:	// PA drive, power level 1 (low) and 8 (high) at 145 / 435 MHz
		put(&o, "pa ");
		put_u(&o, bf_cal_power_level(145000000u, 1));
		put(&o, "/");
		put_u(&o, bf_cal_power_level(145000000u, 8));
		put(&o, " ");
		put_u(&o, bf_cal_power_level(435000000u, 1));
		put(&o, "/");
		put_u(&o, bf_cal_power_level(435000000u, 8));
		break;
	case 8: {	// GPS (platform/hrc7000/gps_hrc.c): module heard, valid / bad sentences, bytes received
#if CONFIG_GPS
		uint32_t good, bad, n, baud;
		board_gps_counts(&good, &bad, &n, &baud);
		put(&o, board_has_gps() ? "gps yes " : "gps no ");
		put_u(&o, good);
		put(&o, "/");
		put_u(&o, bad);
		put(&o, " b");
		put_u(&o, n);
		put(&o, board_gps_running() ? " on" : " off");
#else
		put(&o, "gps not built");
#endif
		break;
	}
	case 9:	// key scans with the PTT pin low taken for host serial data (hardware-dm32.md 6.2)
		put(&o, "ptt ign ");
		put_u(&o, dm32_input_ptt_ignored());
		break;
#if CONFIG_DMR
	case 10: {
		uint32_t b, ov, un;
		hrc_audio_pcm_stats(&b, &ov, &un);
		put(&o, "aud ");
		put_u(&o, b);
		put(&o, " ov ");
		put_u(&o, ov);
		put(&o, " un ");
		put_u(&o, un);
		break;
	}
	case 11:
		put(&o, "codec ");
		if (hrc_vocoder_tag() != 0) {
			put(&o, hrc_vocoder_tag() < 100 ? "0" : "");
			put_u(&o, hrc_vocoder_tag());
		} else {
			put(&o, "none");
		}
		break;
	case 12: {	// DMR TX bursts (dmr_rfburst.h): TX-on / TX-off sequences run, RF RX interrupts, what woke the
			// last TX-off (R RF RX interrupt, T slot tick, A abort, B end of a continuous outbound), ramp downs
			// started late and the last by how much
		hrc_rfburst_stats_t t;
		hrc_rfburst_stats(&t);
		put(&o, "b");
		put_u(&o, t.bursts);
		put(&o, "/");
		put_u(&o, t.ends);
		put(&o, " rx");
		put_u(&o, t.rfrx_ints);
		char by[3] = { ' ', t.last_by != 0 ? t.last_by : '-', '\0' };
		put(&o, by);
		put(&o, " L");
		put_u(&o, t.late);
		put(&o, "/");
		put_u(&o, t.last_late_us);
		break;
	}
	case 13: {	// The TX-on timing since the key-up, in us: the RF task's wake (largest), the PA up after the RF TX
			// interrupt (smallest..largest), an interrupt off its 60 ms grid (largest / count retimed), how much
			// earlier the first burst was timed than its interrupt
		hrc_rfburst_stats_t t;
		hrc_rfburst_stats(&t);
		put(&o, "up w");
		put_u(&o, t.wake_max_us);
		put(&o, " u");
		put_u(&o, t.up_min_us);
		put(&o, "..");
		put_u(&o, t.up_max_us);
		put(&o, " g");
		put_u(&o, t.grid_max_us);
		put(&o, "/");
		put_u(&o, t.regridded);
		put(&o, " f");
		put_u(&o, t.first_retimed_us);
		break;
	}
#endif
	default:
		return false;
	}
	*o.p = '\0';
	return true;
}

void dm32_diag_reset(void)
{
#if CONFIG_DMR
	hrc_dmr_stats_reset();
	hrc_audio_pcm_reset_stats();
#endif
}

#endif
