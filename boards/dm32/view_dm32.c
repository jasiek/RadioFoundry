// SPDX-License-Identifier: MIT
// Copyright (c) 2026 The RadioFoundry Authors
// DM-32UV debug link view keys (the `board` section, docs/spec/debuglink.md 3.7; key list in
// docs/spec/hardware-dm32.md 9): what a HIL test needs to see of the speaker path
#include "config.h"
#if CONFIG_DEBUGLINK	// the whole file
#include "dm32.h"
#include "platform.h"
#include "debuglink/dl_fmt.h"

#if CONFIG_GPS
static const char *gpst_state_name(uint8_t s)
{
	switch (s) {
	case HRC_GPST_RX_WAIT: return "rx_wait";
	case HRC_GPST_TALK:    return "talk";
	case HRC_GPST_BAUD:    return "baud";
	case HRC_GPST_EPH:     return "eph";
	case HRC_GPST_DONE:    return "done";
	case HRC_GPST_NO_GPS:  return "no_gps";
	default:               return "idle";
	}
}

static const char *gpst_res_name(uint8_t r)
{
	switch (r) {
	case HRC_GPST_RES_OK:   return "ok";
	case HRC_GPST_RES_NAK:  return "nak";
	case HRC_GPST_RES_FAIL: return "fail";
	case HRC_GPST_RES_SKIP: return "skip";
	default:                return "pending";
	}
}
#endif

bool dm32_view_line(uint8_t i, char *buf, uint8_t len)
{
	switch (i) {
	case 0:		// who keeps the speaker amplifier on (dm32_amp_users): 0 while nothing plays
		dl_fmt(buf, len, "amp_users=0x%02x", (unsigned)dm32_amp_users());
		return true;
#if CONFIG_GPS
	case 1: {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		dl_fmt(buf, len, "gps_test_state=%s", gpst_state_name(g.state));
		return true;
	}
	case 2: {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		dl_fmt(buf, len, "gps_test_talk=%s,txt=%u,prt=%u,tx=%u,stalls=%u", gpst_res_name(g.talk_res),
			(unsigned)g.txt_seen, (unsigned)g.cfg_prt_seen, (unsigned)g.tx_bytes, (unsigned)g.tx_stalls);
		return true;
	}
	case 3: {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		dl_fmt(buf, len, "gps_test_baud=%s,active=%u,hi_nmea=%u,prt_baud=%u,proto=0x%02x",
			gpst_res_name(g.baud_res), (unsigned)g.active_baud, (unsigned)g.baud_nmea,
			(unsigned)g.cfg_prt_baud, (unsigned)g.cfg_prt_proto);
		return true;
	}
	case 4: {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		dl_fmt(buf, len, "gps_test_eph=aid:%s,gpseph:%s,rtc:%u,week:%u,tow:%u,pos:%u",
			gpst_res_name(g.aid_res), gpst_res_name(g.eph_res), (unsigned)g.rtc_ok,
			(unsigned)g.gps_week, (unsigned)g.gps_tow, (unsigned)g.pos_ok);
		return true;
	}
	case 5: {
		hrc_gps_probe_report_t g;
		hrc_gps_probe_report(&g);
		dl_fmt(buf, len, "gps_test_casic=rx:%u,ack:%u,nak:%u,badck:%u,sw:%s,hw:%s",
			(unsigned)g.casic_rx, (unsigned)g.casic_ack, (unsigned)g.casic_nak, (unsigned)g.casic_bad_ck,
			g.sw[0] ? g.sw : "-", g.hw[0] ? g.hw : "-");
		return true;
	}
#endif
	default:
		return false;
	}
}

#endif
