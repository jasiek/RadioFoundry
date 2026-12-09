// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// CASIC / ATGM336H (AT6558) probe protocol helpers (casic_probe.h)
#include "casic_probe.h"
#include <string.h>

static uint16_t rd_le16(const uint8_t *p)
{
	return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_le16(uint8_t *p, uint16_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void wr_le32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

uint32_t casic_checksum(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
	uint32_t ck = ((uint32_t)id << 24) | ((uint32_t)cls << 16) | (uint32_t)len;
	for (uint16_t i = 0; (uint16_t)(i + 4u) <= len; i = (uint16_t)(i + 4u)) {
		ck += rd_le32(payload + i);
	}
	return ck;
}

size_t casic_build_frame(uint8_t *out, size_t cap, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
	if ((len & 3u) != 0u || cap < (size_t)len + CASIC_FRAME_OVERHEAD) {
		return 0;
	}
	if (len != 0u && payload == NULL) {
		return 0;
	}
	out[0] = CASIC_SYNC0;
	out[1] = CASIC_SYNC1;
	wr_le16(out + 2, len);
	out[4] = cls;
	out[5] = id;
	if (len != 0u) {
		memcpy(out + 6, payload, len);
	}
	uint32_t ck = casic_checksum(cls, id, payload, len);
	wr_le32(out + 6 + len, ck);
	return (size_t)len + CASIC_FRAME_OVERHEAD;
}

size_t casic_build_cfg_prt_query(uint8_t *out, size_t cap)
{
	return casic_build_frame(out, cap, CASIC_CLS_CFG, CASIC_ID_CFG_PRT, NULL, 0);
}

#define GPS_EPOCH_UNIX		315964800LL	// 1980-01-06 00:00:00 UTC
#define GPS_LEAP_SECONDS	18LL		// GPS - UTC leap seconds (current since 2017-01-01)
#define GPS_WEEK_SECONDS	604800LL

bool casic_unix_to_gps_time(int64_t unix_s, uint16_t *gps_week, double *tow_s)
{
	int64_t gps_s = unix_s - GPS_EPOCH_UNIX + GPS_LEAP_SECONDS;
	if (gps_s < 0) {
		return false;
	}
	int64_t week = gps_s / GPS_WEEK_SECONDS;
	if (week > 0xFFFFLL) {
		return false;
	}
	if (gps_week != NULL) {
		*gps_week = (uint16_t)week;
	}
	if (tow_s != NULL) {
		*tow_s = (double)(gps_s % GPS_WEEK_SECONDS);
	}
	return true;
}

size_t casic_build_aid_ini(uint8_t *out, size_t cap, bool pos_valid, double lat_deg, double lon_deg, double alt_m,
	uint16_t gps_week, double tow_s, float time_acc_s)
{
	uint8_t p[CASIC_AID_INI_LEN];
	memset(p, 0, sizeof(p));
	float clk_drift = 0.0f;
	float pos_acc_m = pos_valid ? 1000.0f : 0.0f;
	float drift_acc = 0.0f;

	if (pos_valid) {
		memcpy(p + 0, &lat_deg, 8);
		memcpy(p + 8, &lon_deg, 8);
		memcpy(p + 16, &alt_m, 8);
	}
	memcpy(p + 24, &tow_s, 8);
	memcpy(p + 32, &clk_drift, 4);
	memcpy(p + 36, &pos_acc_m, 4);
	memcpy(p + 40, &time_acc_s, 4);
	memcpy(p + 44, &drift_acc, 4);
	// p[48..51] reserved = 0
	wr_le16(p + 52, gps_week);
	p[54] = 0u;	// time source: GPS
	// bit 0: pos valid, bit 1: time valid, bit 5: LLA coordinates
	p[55] = pos_valid ? 0x23u : 0x02u;
	return casic_build_frame(out, cap, CASIC_CLS_AID, CASIC_ID_AID_INI, p, sizeof(p));
}

size_t casic_build_gpseph_test(uint8_t *out, size_t cap, uint8_t svid, uint16_t gps_week, uint32_t toe_s)
{
	// 18 x 32-bit little-endian words: word[0] = check word (sum of words[1..17]), words[1..17] = nominal GPS
	// ephemeris parameters for testing CASIC MSG-GPSEPH (0x08 0x07) injection acceptance on AT6558 / ATGM336H.
	uint32_t w[18];
	memset(w, 0, sizeof(w));
	uint32_t toe_scaled = (toe_s / 16u) & 0xFFFFu;
	uint32_t wn_mod = (uint32_t)(gps_week & 0x3FFu);

	w[1] = 0xA10D3C00u;	// nominal GPS sqrt(A) (~5153.6 m^1/2 * 2^19)
	w[2] = 0x00100000u;	// small eccentricity
	w[3] = 0x10000000u;	// argument of perigee (semicircles)
	w[4] = 0x00000000u;	// mean anomaly M0
	w[5] = 0x27000000u;	// inclination i0 (~55 deg in semicircles)
	w[6] = 0x00000000u;	// Omega0
	w[7] = 0xFFFFF800u;	// OmegaDot (small negative rate)
	w[8] = 0x00001200u;	// delta-n / IDOT
	w[12] = (wn_mod << 16) | toe_scaled;
	w[13] = toe_scaled;	// toc
	w[16] = 0x00020101u;	// iode=1, iodc=1, ura=2, health=0
	w[17] = ((uint32_t)svid & 0xFFu) | (3u << 8);	// svid (PRN), valid = 3

	uint32_t check = 0;
	for (size_t i = 1; i < 18u; i++) {
		check += w[i];
	}
	w[0] = check;

	uint8_t p[CASIC_GPSEPH_LEN];
	for (size_t i = 0; i < 18u; i++) {
		wr_le32(p + i * 4u, w[i]);
	}
	return casic_build_frame(out, cap, CASIC_CLS_MSG, CASIC_ID_MSG_GPSEPH, p, sizeof(p));
}

void casic_rx_init(casic_rx_t *rx)
{
	memset(rx, 0, sizeof(*rx));
}

bool casic_rx_byte(casic_rx_t *rx, uint8_t c, casic_frame_t *out)
{
	switch (rx->state) {
	case CASIC_RX_IDLE:
		if (c == CASIC_SYNC0) {
			rx->state = CASIC_RX_SYNC1;
		}
		return false;

	case CASIC_RX_SYNC1:
		if (c == CASIC_SYNC1) {
			rx->state = CASIC_RX_LEN0;
		} else if (c != CASIC_SYNC0) {
			rx->state = CASIC_RX_IDLE;
		}
		return false;

	case CASIC_RX_LEN0:
		rx->len = c;
		rx->state = CASIC_RX_LEN1;
		return false;

	case CASIC_RX_LEN1:
		rx->len |= (uint16_t)((uint16_t)c << 8);
		if ((rx->len & 3u) != 0u || rx->len > CASIC_RX_LEN_MAX) {
			rx->state = (c == CASIC_SYNC0) ? CASIC_RX_SYNC1 : CASIC_RX_IDLE;
			return false;
		}
		rx->state = CASIC_RX_CLS;
		return false;

	case CASIC_RX_CLS:
		rx->cls = c;
		rx->state = CASIC_RX_ID;
		return false;

	case CASIC_RX_ID:
		rx->id = c;
		rx->pos = 0;
		rx->kept = 0;
		rx->word_acc = 0;
		rx->ck_calc = ((uint32_t)rx->id << 24) | ((uint32_t)rx->cls << 16) | (uint32_t)rx->len;
		rx->ck_rx = 0;
		rx->state = (rx->len == 0u) ? CASIC_RX_CK : CASIC_RX_PAYLOAD;
		return false;

	case CASIC_RX_PAYLOAD: {
		if (rx->kept < CASIC_RX_KEEP_MAX) {
			rx->buf[rx->kept++] = c;
		}
		uint32_t shift = (uint32_t)(rx->pos & 3u) * 8u;
		rx->word_acc |= (uint32_t)c << shift;
		rx->pos++;
		if ((rx->pos & 3u) == 0u) {
			rx->ck_calc += rx->word_acc;
			rx->word_acc = 0;
		}
		if (rx->pos >= rx->len) {
			rx->pos = 0;
			rx->state = CASIC_RX_CK;
		}
		return false;
	}

	case CASIC_RX_CK:
		rx->ck_rx |= (uint32_t)c << ((uint32_t)rx->pos * 8u);
		rx->pos++;
		if (rx->pos < 4u) {
			return false;
		}
		rx->state = CASIC_RX_IDLE;
		if (rx->ck_rx != rx->ck_calc) {
			rx->bad_ck++;
			return false;
		}
		rx->good_frames++;
		if (out != NULL) {
			out->cls = rx->cls;
			out->id = rx->id;
			out->len = rx->len;
			out->kept = rx->kept;
			out->payload = rx->buf;
		}
		return true;
	}
	rx->state = CASIC_RX_IDLE;
	return false;
}

bool casic_decode_ack(const casic_frame_t *f, bool *is_ack, uint8_t *ack_cls, uint8_t *ack_id)
{
	if (f == NULL || f->cls != CASIC_CLS_ACK || f->kept < 2u) {
		return false;
	}
	if (f->id != CASIC_ID_ACK_ACK && f->id != CASIC_ID_ACK_NAK) {
		return false;
	}
	if (is_ack != NULL) {
		*is_ack = (f->id == CASIC_ID_ACK_ACK);
	}
	if (ack_cls != NULL) {
		*ack_cls = f->payload[0];
	}
	if (ack_id != NULL) {
		*ack_id = f->payload[1];
	}
	return true;
}

bool casic_decode_cfg_prt(const casic_frame_t *f, casic_cfg_prt_t *prt)
{
	if (f == NULL || prt == NULL || f->cls != CASIC_CLS_CFG || f->id != CASIC_ID_CFG_PRT || f->kept < 8u) {
		return false;
	}
	prt->port_id = f->payload[0];
	prt->proto_mask = f->payload[1];
	prt->mode = rd_le16(f->payload + 2);
	prt->baud = rd_le32(f->payload + 4);
	return true;
}

bool casic_extract_txt(const char *nmea, uint8_t len, char *out, size_t cap)
{
	// Expect "$xxTXT,..,..,..,<text>*hh"
	if (nmea == NULL || out == NULL || cap == 0u || len < 10u) {
		return false;
	}
	if (nmea[0] != '$' || nmea[3] != 'T' || nmea[4] != 'X' || nmea[5] != 'T' || nmea[6] != ',') {
		return false;
	}
	uint8_t commas = 0;
	uint8_t start = 0;
	for (uint8_t i = 0; i < len; i++) {
		if (nmea[i] == ',') {
			commas++;
			if (commas == 4u) {
				start = (uint8_t)(i + 1u);
				break;
			}
		}
	}
	if (commas < 4u || start >= len) {
		return false;
	}
	uint8_t end = len;
	if (end >= 3u && nmea[end - 3u] == '*') {
		end = (uint8_t)(end - 3u);
	}
	if (end < start) {
		return false;
	}
	size_t n = (size_t)(end - start);
	if (n >= cap) {
		n = cap - 1u;
	}
	memcpy(out, nmea + start, n);
	out[n] = '\0';
	return true;
}
