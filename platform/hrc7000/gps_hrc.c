// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// An HR_C7000 radio's GPS: NMEA on a UART at 9600 8N1 (docs/spec/hardware-dm32.md 12, hardware-db25d.md 3.1).
// When the board sets hrc_gps_cfg_t.txd_mux_clear, the driver also muxes UART TXD and runs a 3-step probe once the
// module answers at 9600:
//   1. Talk: query $PCAS06,0 / $PCAS06,1 (SW/HW) and CASIC CFG-PRT (0x06 0x00)
//   2. Baud: try raising baud rate to 115200 (fallback 38400), never saving to flash ($PCAS00 not sent)
//   3. Ephemeris: upload CASIC AID-INI (0x0B 0x01) and a test MSG-GPSEPH (0x08 0x07), checking ACK/NAK
// Results are exposed via hrc_gps_probe_report() (LCD Diagnostics + debuglink view), dlog(), and UART0 when idle.
#include "platform.h"
#include "board.h"
#include "config.h"
#include "hal_time.h"
#include "gps/gps_rx/gps_rx.h"
#include "gps/gps_rx/gps_power.h"
#include "gps/gps_rx/casic_probe.h"
#include "debuglink/dlog.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#if CONFIG_GPS
#include "position/position.h"
#endif

#define GPS_BAUD		9600u
#define GPS_BAUD_HI		115200u
#define GPS_BAUD_MID		38400u
#define LISTEN_MS		5000u	// the module sends a sentence a second from about 1 s after power-up, fix or not
#define GPS_TASK_STACK		384	// words: the position service's NMEA parser runs on it
#define GPS_TASK_PRIORITY	1
#define GPS_POLL_MS		20u
#define GPS_POLL_FAST_MS	5u
#define GPS_WEEK_NOMINAL	2448u	// December 2026 nominal GPS week for AID-INI / test ephemeris probe

static gps_rx_t rx;
static const hrc_gps_cfg_t *cfg;
static volatile bool present;
static gps_power_t power;		// the probe, then the setting (gps_enable)
static TaskHandle_t task;
static uint32_t active_baud;

// Cold task-side probe state in modem SRAM (zero main RAM cost; NOLOAD, initialized in hrc_gps_init)
static hrc_gps_probe_report_t probe RFOUNDRY_COLD_RAM;
static casic_rx_t casic_rx RFOUNDRY_COLD_RAM;
static uint8_t tx_buf[96] RFOUNDRY_COLD_RAM;
static char uart_buf[128] RFOUNDRY_COLD_RAM;
static uint32_t nmea_window RFOUNDRY_COLD_RAM;
static uint8_t want_ack_cls RFOUNDRY_COLD_RAM;
static uint8_t want_ack_id RFOUNDRY_COLD_RAM;
static int8_t got_ack RFOUNDRY_COLD_RAM;	// 0 none, +1 ACK, -1 NAK
static bool probe_pending RFOUNDRY_COLD_RAM;

static void copy_str(char *dst, size_t cap, const char *src)
{
	if (cap == 0u) {
		return;
	}
	size_t i = 0;
	while (src[i] != '\0' && i + 1u < cap) {
		dst[i] = src[i];
		i++;
	}
	dst[i] = '\0';
}

static const char *res_name(uint8_t r)
{
	switch (r) {
	case HRC_GPST_RES_OK:   return "OK";
	case HRC_GPST_RES_NAK:  return "NAK";
	case HRC_GPST_RES_FAIL: return "FAIL";
	case HRC_GPST_RES_SKIP: return "SKIP";
	default:                return "...";
	}
}

static void rx_char(uint8_t c, bool flagged)
{
	if (flagged) {
		gps_rx_error(&rx);
	} else {
		gps_rx_byte(&rx, c);
	}
}

static void uart_isr(void)
{
	(void)hrc_uart_rx_isr(cfg->uart_base, rx_char);
}

static bool set_gps_baud(uint32_t baud)
{
	hrc_irq_enable(cfg->irq, false);
	hrc_uart_rx_irq(cfg->uart_base, false);
	bool ok = false;
	for (uint32_t attempt = 0; attempt < 5u && !ok; attempt++) {
		ok = hrc_uart_try_setup(cfg->uart_base, baud);
		if (!ok) {
			vTaskDelay(pdMS_TO_TICKS(25));
		}
	}
	hrc_uart_rx_clear(cfg->uart_base);
	rx.head = rx.tail = 0;
	rx.line.in = false;
	rx.line.len = 0;
	casic_rx.state = CASIC_RX_IDLE;
	if (ok) {
		active_baud = baud;
		probe.active_baud = baud;
	}
	hrc_uart_rx_irq(cfg->uart_base, true);
	hrc_irq_enable(cfg->irq, true);
	return ok;
}

// The UART is set up once (hrc_gps_init). Switching the module on again only clears the UART and enables its
// interrupt: while the module is off its line is held low, a break the UART is still receiving, and this UART ignores
// a line control write while it is busy, so setting the baud rate again then would fail
static void gps_on(bool on)
{
	if (on) {
		hrc_pin_write(cfg->power_pin, cfg->power_on_level);
		// Cutting GPS power resets the module back to 9600 baud; wait briefly for its TX line to idle high
		// before writing the divisor (the UART drops LCR/DLL writes while its RX line is held low)
		if (active_baud != GPS_BAUD) {
			vTaskDelay(pdMS_TO_TICKS(20));
			(void)set_gps_baud(GPS_BAUD);
		} else {
			hrc_uart_rx_clear(cfg->uart_base);
			hrc_uart_rx_irq(cfg->uart_base, true);
			hrc_irq_enable(cfg->irq, true);
		}
		if (cfg->txd_mux_clear != 0u) {
			probe_pending = true;
		}
	} else {
		hrc_irq_enable(cfg->irq, false);
		hrc_uart_rx_irq(cfg->uart_base, false);
		hrc_pin_write(cfg->power_pin, !cfg->power_on_level);
	}
}

static void sentence(const char *s, uint8_t len, uint32_t now_ms)
{
	nmea_window++;
	if (cfg->txd_mux_clear != 0u) {
		char txt[28];
		if (casic_extract_txt(s, len, txt, sizeof(txt))) {
			if (probe.txt_seen < 255u) {
				probe.txt_seen++;
			}
			copy_str(probe.last_txt, sizeof(probe.last_txt), txt);
			if (strncmp(txt, "SW=", 3) == 0) {
				copy_str(probe.sw, sizeof(probe.sw), txt + 3);
			} else if (strncmp(txt, "HW=", 3) == 0) {
				copy_str(probe.hw, sizeof(probe.hw), txt + 3);
			}
		}
	}
#if CONFIG_GPS
	position_nmea(s, len, true, now_ms);
#else
	(void)s;
	(void)len;
	(void)now_ms;
#endif
}

static void raw_tap(uint8_t c)
{
	casic_frame_t f;
	if (!casic_rx_byte(&casic_rx, c, &f)) {
		probe.casic_bad_ck = casic_rx.bad_ck;
		return;
	}
	probe.casic_rx = casic_rx.good_frames;
	probe.casic_bad_ck = casic_rx.bad_ck;

	bool is_ack = false;
	uint8_t acls = 0, aid = 0;
	if (casic_decode_ack(&f, &is_ack, &acls, &aid)) {
		if (is_ack) {
			probe.casic_ack++;
		} else {
			probe.casic_nak++;
		}
		if (want_ack_cls != 0u && acls == want_ack_cls && aid == want_ack_id) {
			got_ack = is_ack ? 1 : -1;
		}
		return;
	}
	casic_cfg_prt_t prt;
	if (casic_decode_cfg_prt(&f, &prt)) {
		if (probe.cfg_prt_seen < 255u) {
			probe.cfg_prt_seen++;
		}
		probe.cfg_prt_baud = prt.baud;
		probe.cfg_prt_proto = prt.proto_mask;
	}
}

static void gps_tx(const uint8_t *buf, size_t len)
{
	volatile uint32_t stalls = 0;
	size_t n = hrc_uart_write(cfg->uart_base, buf, len, &stalls);
	probe.tx_bytes += (uint32_t)n;
	probe.tx_stalls += stalls;
}

static void gps_tx_str(const char *s)
{
	gps_tx((const uint8_t *)s, strlen(s));
}

static void drain_ms(uint32_t ms, bool stop_on_ack)
{
	uint32_t t0 = hal_millis();
	while ((uint32_t)(hal_millis() - t0) < ms) {
		(void)gps_rx_poll_tap(&rx, hal_millis(), sentence, raw_tap);
		if (stop_on_ack && got_ack != 0) {
			return;
		}
		vTaskDelay(pdMS_TO_TICKS(GPS_POLL_FAST_MS));
	}
}

static uint8_t send_and_wait_ack(const uint8_t *frame, size_t len, uint8_t cls, uint8_t id, uint32_t timeout_ms)
{
	want_ack_cls = cls;
	want_ack_id = id;
	got_ack = 0;
	gps_tx(frame, len);
	drain_ms(timeout_ms, true);
	want_ack_cls = 0;
	want_ack_id = 0;
	if (got_ack > 0) {
		return HRC_GPST_RES_OK;
	}
	if (got_ack < 0) {
		return HRC_GPST_RES_NAK;
	}
	return HRC_GPST_RES_FAIL;
}

static bool try_baud_step(const char *pcas_cmd, uint32_t target_baud)
{
	gps_tx_str(pcas_cmd);
	hrc_uart_drain_tx(cfg->uart_base);
	vTaskDelay(pdMS_TO_TICKS(60));
	(void)set_gps_baud(target_baud);

	nmea_window = 0;
	drain_ms(400u, false);
	// Also test TX at the higher baud rate
	gps_tx_str(CASIC_PCAS_SW);
	drain_ms(1400u, false);
	if (nmea_window > 0u) {
		probe.baud_nmea = nmea_window;
		return true;
	}
	return false;
}

// Tiny append helpers for plain UART0 report (no libc printf, works even with CONFIG_DEBUGLINK=n)
typedef struct {
	char *p, *end;
} uout_t;

static void u_str(uout_t *o, const char *s)
{
	while (*s != '\0' && o->p < o->end) {
		*o->p++ = *s++;
	}
}

static void u_u32(uout_t *o, uint32_t v)
{
	char t[11];
	int n = 0;
	do {
		t[n++] = (char)('0' + (v % 10u));
		v /= 10u;
	} while (v != 0u && n < 10);
	while (n > 0 && o->p < o->end) {
		*o->p++ = t[--n];
	}
}

static void u_hex2(uout_t *o, uint8_t v)
{
	static const char hx[] = "0123456789ABCDEF";
	if (o->p + 2 <= o->end) {
		*o->p++ = hx[(v >> 4) & 0xFu];
		*o->p++ = hx[v & 0xFu];
	}
}

static void u_flush(uout_t *o)
{
	*o->p = '\0';
	hrc_host_uart_print_if_idle(uart_buf);
}

static void emit_uart_report(void)
{
	uout_t o = { uart_buf, uart_buf + sizeof(uart_buf) - 1u };
	u_str(&o, "\r\n=== GPS TX / BAUD / EPHEMERIS TEST ===\r\n");
	u_flush(&o);

	o.p = uart_buf;
	u_str(&o, "1. TALK: ");
	u_str(&o, res_name(probe.talk_res));
	u_str(&o, " (txt=");
	u_u32(&o, probe.txt_seen);
	u_str(&o, " cfg_prt=");
	u_u32(&o, probe.cfg_prt_seen);
	if (probe.cfg_prt_seen != 0u) {
		u_str(&o, " baud=");
		u_u32(&o, probe.cfg_prt_baud);
		u_str(&o, " proto=0x");
		u_hex2(&o, probe.cfg_prt_proto);
	}
	u_str(&o, " tx=");
	u_u32(&o, probe.tx_bytes);
	u_str(&o, " stall=");
	u_u32(&o, probe.tx_stalls);
	u_str(&o, ")\r\n");
	u_flush(&o);

	if (probe.sw[0] != '\0' || probe.hw[0] != '\0' || probe.last_txt[0] != '\0') {
		o.p = uart_buf;
		u_str(&o, "   INFO: sw=");
		u_str(&o, probe.sw[0] != '\0' ? probe.sw : "-");
		u_str(&o, " hw=");
		u_str(&o, probe.hw[0] != '\0' ? probe.hw : "-");
		u_str(&o, " txt=");
		u_str(&o, probe.last_txt[0] != '\0' ? probe.last_txt : "-");
		u_str(&o, "\r\n");
		u_flush(&o);
	}

	o.p = uart_buf;
	u_str(&o, "2. BAUD: ");
	u_str(&o, res_name(probe.baud_res));
	u_str(&o, " (active=");
	u_u32(&o, probe.active_baud);
	u_str(&o, " hi_nmea=");
	u_u32(&o, probe.baud_nmea);
	u_str(&o, ")\r\n");
	u_flush(&o);

	o.p = uart_buf;
	u_str(&o, "3. EPHEMERIS: rtc=");
	u_str(&o, probe.rtc_ok ? "OK" : "NONE");
	u_str(&o, " w=");
	u_u32(&o, probe.gps_week);
	u_str(&o, " tow=");
	u_u32(&o, probe.gps_tow);
	u_str(&o, " pos=");
	u_str(&o, probe.pos_ok ? "Y" : "N");
	u_str(&o, " aid_ini=");
	u_str(&o, res_name(probe.aid_res));
	u_str(&o, " gpseph=");
	u_str(&o, res_name(probe.eph_res));
	u_str(&o, "\r\n");
	u_flush(&o);

	o.p = uart_buf;
	u_str(&o, "   CASIC: rx=");
	u_u32(&o, probe.casic_rx);
	u_str(&o, " ack=");
	u_u32(&o, probe.casic_ack);
	u_str(&o, " nak=");
	u_u32(&o, probe.casic_nak);
	u_str(&o, " badck=");
	u_u32(&o, probe.casic_bad_ck);
	u_str(&o, "\r\n========================================\r\n");
	u_flush(&o);
}

static void run_tx_probe(void)
{
	memset(&probe, 0, sizeof(probe));
	casic_rx_init(&casic_rx);
	probe.active_baud = active_baud;

	// Step 1: Talk to GPS at 9600 ($PCAS06 SW/HW + CASIC CFG-PRT query)
	probe.state = HRC_GPST_TALK;
	dlog("gpstest: step 1 talk at %u baud", (unsigned)active_baud);
	for (uint32_t tries = 0; tries < 2u; tries++) {
		gps_tx_str(CASIC_PCAS_SW);
		drain_ms(100u, false);
		gps_tx_str(CASIC_PCAS_HW);
		drain_ms(100u, false);
		size_t qlen = casic_build_cfg_prt_query(tx_buf, sizeof(tx_buf));
		if (qlen != 0u) {
			gps_tx(tx_buf, qlen);
		}
		drain_ms(1300u, false);
		if (probe.txt_seen != 0u || probe.cfg_prt_seen != 0u || probe.casic_rx != 0u) {
			break;
		}
	}
	probe.talk_res = (probe.txt_seen != 0u || probe.cfg_prt_seen != 0u || probe.casic_rx != 0u)
		? HRC_GPST_RES_OK : HRC_GPST_RES_FAIL;
	dlog("gpstest: talk=%s txt=%u prt=%u sw=%s hw=%s", res_name(probe.talk_res), (unsigned)probe.txt_seen,
		(unsigned)probe.cfg_prt_seen, probe.sw[0] ? probe.sw : "-", probe.hw[0] ? probe.hw : "-");

	// Step 2: Try switching baud rate higher (115200, then fallback 38400); never save to flash
	probe.state = HRC_GPST_BAUD;
	dlog("gpstest: step 2 baud -> %u", (unsigned)GPS_BAUD_HI);
	if (try_baud_step(CASIC_PCAS_115200, GPS_BAUD_HI)) {
		probe.baud_res = HRC_GPST_RES_OK;
	} else {
		// Revert to 9600 briefly, verify module is still alive at 9600, then try 38400
		(void)set_gps_baud(GPS_BAUD);
		drain_ms(1100u, false);
		dlog("gpstest: 115200 failed, trying %u", (unsigned)GPS_BAUD_MID);
		if (try_baud_step(CASIC_PCAS_38400, GPS_BAUD_MID)) {
			probe.baud_res = HRC_GPST_RES_OK;
		} else {
			(void)set_gps_baud(GPS_BAUD);
			drain_ms(400u, false);
			probe.baud_res = HRC_GPST_RES_FAIL;
		}
	}
	dlog("gpstest: baud=%s active=%u hi_nmea=%u", res_name(probe.baud_res), (unsigned)probe.active_baud,
		(unsigned)probe.baud_nmea);

	// Step 3: Upload A-GNSS assistance (AID-INI with RTC time hint) + test GPS ephemeris (MSG-GPSEPH)
	probe.state = HRC_GPST_EPH;
	bool pos_valid = false;
	double lat = 0.0, lon = 0.0, alt = 0.0;
#if CONFIG_GPS
	position_fix_t fx;
	if (position_fix(&fx, hal_millis()) != POSITION_SRC_NONE) {
		pos_valid = true;
		lat = (double)fx.lat * 1e-7;
		lon = (double)fx.lon * 1e-7;
		alt = (fx.alt_m != POSITION_ALT_NONE) ? (double)fx.alt_m : 0.0;
	}
#endif
	uint16_t gps_week = GPS_WEEK_NOMINAL;
	double tow_d = (double)((hal_millis() / 1000u) % 604800u);
	float time_acc_s = 10.0f;
	bool rtc_valid = false;
#if CONFIG_RTC
	int64_t unix_s = 0;
	if (board.rtc != NULL && board.rtc->read(&unix_s) && casic_unix_to_gps_time(unix_s, &gps_week, &tow_d)) {
		rtc_valid = true;
		time_acc_s = 2.0f;	// RTC is accurate within ~1-2 s (hardware-dm32.md 3.3)
	}
#endif
	probe.rtc_ok = rtc_valid ? 1u : 0u;
	probe.pos_ok = pos_valid ? 1u : 0u;
	probe.gps_week = gps_week;
	probe.gps_tow = (uint32_t)tow_d;
	dlog("gpstest: time=%s week=%u tow=%u pos=%u", rtc_valid ? "rtc" : "fallback", (unsigned)gps_week,
		(unsigned)probe.gps_tow, (unsigned)probe.pos_ok);

	size_t alen = casic_build_aid_ini(tx_buf, sizeof(tx_buf), pos_valid, lat, lon, alt, gps_week, tow_d, time_acc_s);
	if (alen != 0u) {
		probe.aid_res = send_and_wait_ack(tx_buf, alen, CASIC_CLS_AID, CASIC_ID_AID_INI, 1200u);
	} else {
		probe.aid_res = HRC_GPST_RES_FAIL;
	}

	size_t elen = casic_build_gpseph_test(tx_buf, sizeof(tx_buf), 1u, gps_week, probe.gps_tow);
	if (elen != 0u) {
		probe.eph_res = send_and_wait_ack(tx_buf, elen, CASIC_CLS_MSG, CASIC_ID_MSG_GPSEPH, 1200u);
	} else {
		probe.eph_res = HRC_GPST_RES_FAIL;
	}

	probe.state = HRC_GPST_DONE;
	dlog("gpstest: aid=%s eph=%s casic=%u ack=%u nak=%u badck=%u", res_name(probe.aid_res),
		res_name(probe.eph_res), (unsigned)probe.casic_rx, (unsigned)probe.casic_ack,
		(unsigned)probe.casic_nak, (unsigned)probe.casic_bad_ck);
	emit_uart_report();
}

static void gps_task(void *arg)
{
	(void)arg;
	for (;;) {
		uint32_t poll_ms = (active_baud > GPS_BAUD) ? 10u : GPS_POLL_MS;
		vTaskDelay(pdMS_TO_TICKS(poll_ms));
		if (power.on) {
			gps_rx_byte_fn tap = (cfg->txd_mux_clear != 0u) ? raw_tap : NULL;
			switch (gps_rx_poll_tap(&rx, hal_millis(), sentence, tap)) {
			case GPS_RX_FOUND:
				present = true;
				gps_power_found(&power);
				if (cfg->txd_mux_clear != 0u && probe_pending) {
					probe_pending = false;
					run_tx_probe();
				}
				break;
			case GPS_RX_PRESENT:
				if (cfg->txd_mux_clear != 0u && probe_pending && nmea_window > 0u) {
					probe_pending = false;
					run_tx_probe();
				}
				break;
			case GPS_RX_ABSENT:
				if (cfg->txd_mux_clear != 0u) {
					probe.state = HRC_GPST_NO_GPS;
					probe.talk_res = HRC_GPST_RES_SKIP;
					probe.baud_res = HRC_GPST_RES_SKIP;
					probe.aid_res = HRC_GPST_RES_SKIP;
					probe.eph_res = HRC_GPST_RES_SKIP;
					dlog("gpstest: no GPS heard at %u baud", (unsigned)GPS_BAUD);
					emit_uart_report();
				}
				gps_on(false);		// no module answered: don't keep its supply on
				gps_power_absent(&power);
				task = NULL;
				vTaskDelete(NULL);
				break;
			default:
				break;
			}
		}
		if (gps_power_step(&power)) {
			nmea_window = 0;
			gps_on(power.on);
		}
	}
}

void hrc_gps_init(const hrc_gps_cfg_t *c)
{
	cfg = c;
	gps_rx_init(&rx, hal_millis(), LISTEN_MS);
	present = false;
	active_baud = GPS_BAUD;
	memset(&probe, 0, sizeof(probe));
	casic_rx_init(&casic_rx);
	nmea_window = 0;
	want_ack_cls = want_ack_id = 0;
	got_ack = 0;
	probe_pending = (cfg->txd_mux_clear != 0u);
	if (probe_pending) {
		probe.state = HRC_GPST_RX_WAIT;
		probe.active_baud = GPS_BAUD;
	}
	IO_DIPLEX0 &= ~(cfg->rxd_mux_clear | cfg->txd_mux_clear);
	hrc_uart_setup(cfg->uart_base, GPS_BAUD);	// before the module is powered: its line is idle, the UART not busy
	hrc_irq_register(cfg->irq, uart_isr);
	gps_on(true);
	gps_power_init(&power);
	if (task == NULL) {
		xTaskCreate(gps_task, "gps", GPS_TASK_STACK, NULL, GPS_TASK_PRIORITY, &task);
	}
}

void hrc_gps_probe_report(hrc_gps_probe_report_t *out)
{
	if (out == NULL) {
		return;
	}
	if (cfg == NULL || cfg->txd_mux_clear == 0u) {
		memset(out, 0, sizeof(*out));
		return;
	}
	*out = probe;
}

static void gps_enable(bool on)
{
	gps_power_set(&power, on);
}

static bool gps_running(void)
{
	return power.on;
}

static bool gps_present(void)
{
	return present;
}

static void gps_counts(uint32_t *good, uint32_t *bad, uint32_t *bytes)
{
	gps_rx_counts(&rx, good, bad, bytes);
}

static uint32_t gps_baud(void)
{
	return power.on ? active_baud : 0u;	// 0 while off or once given up, as on the STM32 boards
}

const hal_gps_t hrc_gps = {
	.present = gps_present,
	.enable = gps_enable,
	.running = gps_running,
	.counts = gps_counts,
	.baud = gps_baud,
};
