// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// CASIC / ATGM336H probe protocol unit tests: $PCAS checksums, CASIC binary framing & 32-bit word-sum checksum,
// CFG-PRT / AID-INI / MSG-GPSEPH encoding, ACK/NAK & CFG-PRT decoding, $xxTXT extraction, and gps_rx_poll_tap.
#include <stdio.h>
#include <string.h>
#include "gps/gps_rx/casic_probe.h"
#include "gps/gps_rx/gps_rx.h"
#include "gps/nmea_line/nmea_line.h"

static int failures;

#define CHECK(cond) do { if (!(cond)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); failures++; } } while (0)

static bool check_pcas_cmd(const char *cmd)
{
	size_t n = strlen(cmd);
	if (n < 6u || cmd[n - 2u] != '\r' || cmd[n - 1u] != '\n') {
		return false;
	}
	return nmea_line_checksum_ok(cmd, (uint32_t)(n - 2u));
}

static casic_rx_t tap_casic;
static int tap_frames;
static int tap_sentences;

static void on_tap_byte(uint8_t c)
{
	casic_frame_t f;
	if (casic_rx_byte(&tap_casic, c, &f)) {
		tap_frames++;
	}
}

static void on_tap_sentence(const char *s, uint8_t len, uint32_t now_ms)
{
	(void)s;
	(void)len;
	(void)now_ms;
	tap_sentences++;
}

int main(void)
{
	// 1. Verify every $PCAS command string carries a valid NMEA checksum
	CHECK(check_pcas_cmd(CASIC_PCAS_SW));
	CHECK(check_pcas_cmd(CASIC_PCAS_HW));
	CHECK(check_pcas_cmd(CASIC_PCAS_115200));
	CHECK(check_pcas_cmd(CASIC_PCAS_38400));
	CHECK(check_pcas_cmd(CASIC_PCAS_9600));

	// 2. CFG-PRT query (0-byte payload): exact wire bytes and checksum
	uint8_t buf[128];
	size_t n = casic_build_cfg_prt_query(buf, sizeof(buf));
	CHECK(n == 10u);
	static const uint8_t expect_prt_q[10] = { 0xBA, 0xCE, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 0x06, 0x00 };
	CHECK(memcmp(buf, expect_prt_q, sizeof(expect_prt_q)) == 0);

	// 3. Unix UTC -> GPS week / TOW conversion (with +18 s leap-second offset)
	uint16_t wk = 0;
	double tow = 0.0;
	CHECK(!casic_unix_to_gps_time(0, &wk, &tow));
	CHECK(!casic_unix_to_gps_time(315964781LL, &wk, &tow));
	CHECK(casic_unix_to_gps_time(315964800LL, &wk, &tow) && wk == 0u && tow == 18.0);
	// 2026-12-06 00:00:00 UTC = 315964800 + 2448 * 604800 = 1796515200
	CHECK(casic_unix_to_gps_time(1796515200LL - 18LL, &wk, &tow) && wk == 2448u && tow == 0.0);
	CHECK(casic_unix_to_gps_time(1796515200LL + 12345LL, &wk, &tow) && wk == 2448u && tow == 12363.0);

	// 4. Round-trip AID-INI (56-byte payload) both with position and time-only (RTC hint without position)
	n = casic_build_aid_ini(buf, sizeof(buf), true, 52.2297, 21.0122, 110.0, wk, tow, 2.0f);
	CHECK(n == 66u);
	CHECK(buf[0] == 0xBAu && buf[1] == 0xCEu);
	CHECK(buf[2] == 56u && buf[3] == 0u);
	CHECK(buf[4] == CASIC_CLS_AID && buf[5] == CASIC_ID_AID_INI);
	CHECK(buf[6 + 55] == 0x23u);	// pos + time + LLA flags

	casic_rx_t rx;
	casic_rx_init(&rx);
	casic_frame_t f;
	bool got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	CHECK(got && f.cls == CASIC_CLS_AID && f.id == CASIC_ID_AID_INI && f.len == 56u && rx.good_frames == 1u);

	n = casic_build_aid_ini(buf, sizeof(buf), false, 0.0, 0.0, 0.0, wk, tow, 2.0f);
	CHECK(n == 66u && buf[6 + 55] == 0x02u);	// time-only flag (no fake Null Island position)
	got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	CHECK(got && f.cls == CASIC_CLS_AID && f.id == CASIC_ID_AID_INI && rx.good_frames == 2u);

	// 4. Round-trip MSG-GPSEPH test frame (72-byte payload) and verify word[0] check word
	n = casic_build_gpseph_test(buf, sizeof(buf), 1u, 2448u, 14400u);
	CHECK(n == 82u);
	CHECK(buf[2] == 72u && buf[3] == 0u && buf[4] == CASIC_CLS_MSG && buf[5] == CASIC_ID_MSG_GPSEPH);
	uint32_t sum = 0;
	for (size_t w = 1; w < 18u; w++) {
		const uint8_t *p = buf + 6u + w * 4u;
		sum += (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
	}
	uint32_t w0 = (uint32_t)buf[6] | ((uint32_t)buf[7] << 8) | ((uint32_t)buf[8] << 16) | ((uint32_t)buf[9] << 24);
	CHECK(w0 == sum);
	got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	CHECK(got && f.cls == CASIC_CLS_MSG && f.id == CASIC_ID_MSG_GPSEPH && f.len == 72u && rx.good_frames == 3u);

	// 5. Decode ACK-ACK, ACK-NAK, CFG-PRT, and reject corrupted checksum
	uint8_t ack_p[4] = { CASIC_CLS_AID, CASIC_ID_AID_INI, 0, 0 };
	n = casic_build_frame(buf, sizeof(buf), CASIC_CLS_ACK, CASIC_ID_ACK_ACK, ack_p, sizeof(ack_p));
	CHECK(n == 14u);
	got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	bool is_ack = false;
	uint8_t acls = 0, aid = 0;
	CHECK(got && casic_decode_ack(&f, &is_ack, &acls, &aid));
	CHECK(is_ack && acls == CASIC_CLS_AID && aid == CASIC_ID_AID_INI);

	// Corrupt last checksum byte
	buf[n - 1u] ^= 0x01u;
	got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	CHECK(!got && rx.bad_ck == 1u);

	// CFG-PRT reply (port 0, proto 0x33, mode 0x08C0, baud 9600 = 0x00002580)
	uint8_t prt_p[8] = { 0x00, 0x33, 0xC0, 0x08, 0x80, 0x25, 0x00, 0x00 };
	n = casic_build_frame(buf, sizeof(buf), CASIC_CLS_CFG, CASIC_ID_CFG_PRT, prt_p, sizeof(prt_p));
	CHECK(n == 18u);
	got = false;
	for (size_t i = 0; i < n; i++) {
		if (casic_rx_byte(&rx, buf[i], &f)) {
			got = true;
		}
	}
	casic_cfg_prt_t prt;
	CHECK(got && casic_decode_cfg_prt(&f, &prt));
	CHECK(prt.port_id == 0u && prt.proto_mask == 0x33u && prt.mode == 0x08C0u && prt.baud == 9600u);

	// 6. $GPTXT / $GNTXT extraction
	char txt[32];
	const char *sw_line = "$GPTXT,01,01,02,SW=URANUS5,V5.3.0.0*1E";
	CHECK(casic_extract_txt(sw_line, (uint8_t)strlen(sw_line), txt, sizeof(txt)));
	CHECK(strcmp(txt, "SW=URANUS5,V5.3.0.0") == 0);
	const char *gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
	CHECK(!casic_extract_txt(gga, (uint8_t)strlen(gga), txt, sizeof(txt)));

	// 7. gps_rx_poll_tap delivers both NMEA and interleaved CASIC binary frames
	static gps_rx_t grx;
	gps_rx_init(&grx, 0, 5000);
	casic_rx_init(&tap_casic);
	tap_frames = tap_sentences = 0;
	for (size_t i = 0; gga[i] != '\0'; i++) {
		gps_rx_byte(&grx, (uint8_t)gga[i]);
	}
	gps_rx_byte(&grx, '\r');
	gps_rx_byte(&grx, '\n');
	for (size_t i = 0; i < n; i++) {
		gps_rx_byte(&grx, buf[i]);
	}
	CHECK(gps_rx_poll_tap(&grx, 50, on_tap_sentence, on_tap_byte) == GPS_RX_FOUND);
	CHECK(tap_sentences == 1 && tap_frames == 1);

	printf("casicProbeTest: %s (%d failures)\n", failures ? "FAILED" : "passed", failures);
	return failures ? 1 : 0;
}
