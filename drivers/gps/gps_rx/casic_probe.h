// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// CASIC / ATGM336H (AT6558) probe protocol helpers: NMEA $PCAS commands, CASIC binary framing (0xBA 0xCE),
// ACK/CFG-PRT decoding, AID-INI and test MSG-GPSEPH builders. Pure C, no UART or RTOS.
#ifndef CASIC_PROBE_H
#define CASIC_PROBE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CASIC_SYNC0		0xBAu
#define CASIC_SYNC1		0xCEu

#define CASIC_CLS_ACK		0x05u
#define CASIC_ID_ACK_NAK	0x00u
#define CASIC_ID_ACK_ACK	0x01u

#define CASIC_CLS_CFG		0x06u
#define CASIC_ID_CFG_PRT	0x00u

#define CASIC_CLS_MSG		0x08u
#define CASIC_ID_MSG_GPSEPH	0x07u

#define CASIC_CLS_AID		0x0Bu
#define CASIC_ID_AID_INI	0x01u

#define CASIC_AID_INI_LEN	56u
#define CASIC_GPSEPH_LEN	72u
#define CASIC_FRAME_OVERHEAD	10u	// 2 sync + 2 len + 1 cls + 1 id + 4 ckSum
#define CASIC_RX_KEEP_MAX	16u	// enough for ACK (4 B) and CFG-PRT (8 B)
#define CASIC_RX_LEN_MAX	512u

// NMEA-style $PCAS commands for ATGM336H / AT6558 (volatile: never sends $PCAS00 save-to-flash)
#define CASIC_PCAS_SW		"$PCAS06,0*1B\r\n"
#define CASIC_PCAS_HW		"$PCAS06,1*1A\r\n"
#define CASIC_PCAS_115200	"$PCAS01,5*19\r\n"
#define CASIC_PCAS_38400	"$PCAS01,3*1F\r\n"
#define CASIC_PCAS_9600		"$PCAS01,1*1D\r\n"

typedef enum {
	CASIC_RX_IDLE = 0,
	CASIC_RX_SYNC1,
	CASIC_RX_LEN0,
	CASIC_RX_LEN1,
	CASIC_RX_CLS,
	CASIC_RX_ID,
	CASIC_RX_PAYLOAD,
	CASIC_RX_CK,
} casic_rx_state_t;

typedef struct {
	casic_rx_state_t state;
	uint16_t len;
	uint16_t pos;
	uint8_t cls;
	uint8_t id;
	uint8_t kept;
	uint8_t buf[CASIC_RX_KEEP_MAX];
	uint32_t ck_calc;
	uint32_t word_acc;
	uint32_t ck_rx;
	uint32_t good_frames;
	uint32_t bad_ck;
} casic_rx_t;

typedef struct {
	uint8_t cls;
	uint8_t id;
	uint16_t len;
	uint8_t kept;
	const uint8_t *payload;
} casic_frame_t;

typedef struct {
	uint8_t port_id;
	uint8_t proto_mask;
	uint16_t mode;
	uint32_t baud;
} casic_cfg_prt_t;

uint32_t casic_checksum(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);
size_t casic_build_frame(uint8_t *out, size_t cap, uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len);
size_t casic_build_cfg_prt_query(uint8_t *out, size_t cap);
// Convert UTC Unix seconds to GPS week and time-of-week (adds GPS-UTC leap seconds); false if before GPS epoch
bool casic_unix_to_gps_time(int64_t unix_s, uint16_t *gps_week, double *tow_s);
// Build CASIC AID-INI (0x0B 0x01, 56-byte payload); sets pos+LLA flags only when pos_valid is true
size_t casic_build_aid_ini(uint8_t *out, size_t cap, bool pos_valid, double lat_deg, double lon_deg, double alt_m,
	uint16_t gps_week, double tow_s, float time_acc_s);
size_t casic_build_gpseph_test(uint8_t *out, size_t cap, uint8_t svid, uint16_t gps_week, uint32_t toe_s);

void casic_rx_init(casic_rx_t *rx);
// Feed one received byte; returns true when a checksum-valid CASIC frame completes and fills *out
bool casic_rx_byte(casic_rx_t *rx, uint8_t c, casic_frame_t *out);

// Decode ACK-ACK / ACK-NAK payload (returns true if frame is ACK/NAK, sets *is_ack, *ack_cls, *ack_id)
bool casic_decode_ack(const casic_frame_t *f, bool *is_ack, uint8_t *ack_cls, uint8_t *ack_id);
// Decode CFG-PRT reply (8-byte payload)
bool casic_decode_cfg_prt(const casic_frame_t *f, casic_cfg_prt_t *prt);

// Extract text payload from a checksum-valid $GPTXT / $GNTXT sentence into out (stripped of *hh); returns true if TXT
bool casic_extract_txt(const char *nmea, uint8_t len, char *out, size_t cap);

#endif
