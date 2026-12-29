// SPDX-License-Identifier: GPL-2.0
/*
 * TCP ROCCET v2.1: delivery-rate and relative RTT congestion control
 *
 * Use separate pacing and window targets for clean links, random wireless
 * loss and sustained contention. Preserve bandwidth and min RTT across RTO.
 */

#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/printk.h>
#include <linux/time.h>
#include <net/tcp.h>
#include <vdso/time64.h>

#ifndef ICSK_CA_PRIV_SIZE
#define ICSK_CA_PRIV_SIZE sizeof(((struct inet_connection_sock *)0)->icsk_ca_priv)
#endif

static inline u32 roccet_v2_snd_cwnd(const struct tcp_sock *tp)
{
	return READ_ONCE(tp->snd_cwnd);
}

static inline void roccet_v2_snd_cwnd_set(struct tcp_sock *tp, u32 cwnd)
{
	WRITE_ONCE(tp->snd_cwnd, cwnd);
}

#define ROCCET_V2_BETA_SCALE 1024
#define ROCCET_V2_BW_SCALE 20
#define ROCCET_V2_BW_UNIT (1ULL << ROCCET_V2_BW_SCALE)
#define ROCCET_V2_ALPHA_TIMES_100 25
#define ROCCET_V2_MAX_PROBE_INTERVAL_MS 10000
#define ROCCET_V2_MIN_TSO_RATE 1200000

enum roccet_v2_state {
	LAUNCH,
	ORBITER,
	DRAIN,
	RTT_PROBE_ENTER,
	RTT_PROBE,
	RTT_PROBE_REFILL
};

enum roccet_v2_cycle_phase {
	CYCLE_PROBE_UP,
	CYCLE_PROBE_DOWN,
	CYCLE_CRUISE
};

struct roccetv2tcp {
	/* Delivery-rate & loss-bound model */
	u32 bw_win[2];		/* 2-window max delivery rate filter */
	u32 bw_latest;		/* Max delivery rate in current RTT */
	u32 bw_lo;		/* Loss/policer-bounded bw ceiling (0 = unbounded) */
	u32 full_bw;		/* LAUNCH plateau detector */
	u32 inflight_hi;	/* Loss-bounded inflight cap (0 = unbounded) */
	u32 prior_cwnd;		/* Saved cwnd across Recovery / RTT_PROBE */
	u32 next_rtt_delivered;	/* tp->delivered marker for RTT round boundary */
	u32 round_delivered;	/* Delivered packets accumulated in current RTT */
	u32 round_losses;	/* Lost packets accumulated in current RTT */

	/* ROCCET RTT / srRTT queue telemetry */
	u32 curr_rtt;
	u32 last_rtt;
	u32 curr_min_rtt;
	u32 curr_srrtt;
	u32 roccet_last_event_time_us;
	u32 next_min_rtt_probe;
	u32 probe_min_rtt_until;
	u32 refill_until;

	u16 extra_acked;	/* Wi-Fi/cellular ACK aggregation burst allowance */
	u16 state : 3,
	    cycle_phase : 2,
	    cycle_rounds : 4,
	    full_bw_cnt : 3,
	    in_recovery : 1,
	    full_bw_reached : 1,
	    round_start : 1,
	    has_seen_rtt : 1;
	u8  rtt_probe_timers_set : 1,
	    loss_in_round : 1,
	    probe_up_extended : 1,
	    launch_loss_cnt : 2,
	    bw_win_cycles : 1,
	    contended : 2;	/* 0: solo, 1: wireless, 2-3: contention */
	u8  high_srrtt_rounds;
	bool initialized;
};

/* Live-tunable ROCCET v2.1 module parameters */
static uint fairness_mode __read_mostly;
static uint launch_pacing_pct __read_mostly = 185;
static uint launch_srrtt_thresh __read_mostly = 220;
static uint probe_up_pct __read_mostly = 140;
static uint probe_down_pct __read_mostly = 88;
static uint cruise_pacing_pct __read_mostly = 110;
static uint drain_pacing_pct __read_mostly = 75;
static uint drain_ms __read_mostly = 25;
static uint queue_guard_srrtt __read_mostly = 15;
static uint sr_rtt_upper_bound __read_mostly = 140;
static uint bdp_cwnd_cap_pct __read_mostly = 260;
static uint solo_cwnd_cap_pct __read_mostly = 112;
static uint wireless_cwnd_cap_pct __read_mostly = 130;
static uint loss_thresh_pct __read_mostly = 3;
static uint wireless_loss_srrtt_thresh __read_mostly = 75;
static int  wireless_beta __read_mostly = 1024;
static int  beta __read_mostly = 1024;
static uint probe_interval_ms __read_mostly = 12000;
static uint probe_min_ms __read_mostly = 35;
static uint cruise_rounds __read_mostly = 3;

module_param(fairness_mode, uint, 0644);
MODULE_PARM_DESC(fairness_mode, "0 = zero-yield dominance, 1 = loss/delay-fair mode");
module_param(solo_cwnd_cap_pct, uint, 0644);
MODULE_PARM_DESC(solo_cwnd_cap_pct, "Tight cwnd cap (% BDP) on clean solo links for low ping");
module_param(wireless_cwnd_cap_pct, uint, 0644);
MODULE_PARM_DESC(wireless_cwnd_cap_pct, "Bounded cwnd cap (% BDP) on lossy 1-bar/hotspot links");

module_param(launch_pacing_pct, uint, 0644);
MODULE_PARM_DESC(launch_pacing_pct, "Pacing gain (%) during LAUNCH");
module_param(launch_srrtt_thresh, uint, 0644);
MODULE_PARM_DESC(launch_srrtt_thresh, "srRTT threshold (%) to exit LAUNCH early");
module_param(probe_up_pct, uint, 0644);
MODULE_PARM_DESC(probe_up_pct, "Pacing gain (%) during ORBITER PROBE_UP");
module_param(probe_down_pct, uint, 0644);
MODULE_PARM_DESC(probe_down_pct, "Pacing gain (%) during ORBITER PROBE_DOWN");
module_param(cruise_pacing_pct, uint, 0644);
MODULE_PARM_DESC(cruise_pacing_pct, "Pacing gain (%) during ORBITER CRUISE");
module_param(drain_pacing_pct, uint, 0644);
MODULE_PARM_DESC(drain_pacing_pct, "Pacing gain (%) during DRAIN/RTT_PROBE");
module_param(drain_ms, uint, 0644);
MODULE_PARM_DESC(drain_ms, "Maximum DRAIN hold duration in ms");
module_param(queue_guard_srrtt, uint, 0644);
MODULE_PARM_DESC(queue_guard_srrtt, "srRTT (%) above which solo CRUISE drops to 97%");
module_param(sr_rtt_upper_bound, uint, 0644);
MODULE_PARM_DESC(sr_rtt_upper_bound, "srRTT (%) ceiling triggering queue drain");
module_param(bdp_cwnd_cap_pct, uint, 0644);
MODULE_PARM_DESC(bdp_cwnd_cap_pct, "Target/cap cwnd as percentage of BDP in ORBITER");
module_param(loss_thresh_pct, uint, 0644);
MODULE_PARM_DESC(loss_thresh_pct, "Per-RTT loss (%) threshold for policer/congestion guard");
module_param(wireless_loss_srrtt_thresh, uint, 0644);
MODULE_PARM_DESC(wireless_loss_srrtt_thresh, "srRTT (%) below which light loss is wireless");
module_param(wireless_beta, int, 0644);
MODULE_PARM_DESC(wireless_beta, "beta (out of 1024) retained on random wireless loss");
module_param(beta, int, 0644);
MODULE_PARM_DESC(beta, "beta (out of 1024) on true congestion");
module_param(probe_interval_ms, uint, 0644);
MODULE_PARM_DESC(probe_interval_ms, "Interval in ms between periodic min_rtt probes");
module_param(probe_min_ms, uint, 0644);
MODULE_PARM_DESC(probe_min_ms, "Minimum duration in ms of min_rtt probe");
module_param(cruise_rounds, uint, 0644);
MODULE_PARM_DESC(cruise_rounds, "Number of CRUISE RTT rounds between PROBE_UPs");

static inline u32 roccet_v2_max_bw(const struct roccetv2tcp *ca)
{
	return max(ca->bw_win[0], ca->bw_win[1]);
}

static inline u32 roccet_v2_eff_bw(const struct roccetv2tcp *ca)
{
	u32 mbw = roccet_v2_max_bw(ca);

	if (ca->bw_lo && mbw)
		return min(mbw, ca->bw_lo);
	return mbw;
}

static inline void roccet_v2_advance_bw_window(struct roccetv2tcp *ca)
{
	if (!ca->bw_win[1])
		return;
	ca->bw_win[0] = ca->bw_win[1];
	ca->bw_win[1] = 0;
}

static inline u32 roccet_v2_probe_interval_us(void)
{
	return clamp_t(u32, READ_ONCE(probe_interval_ms), 2000U, 30000U) * USEC_PER_MSEC;
}

static inline u32 roccet_v2_probe_min_us(void)
{
	return clamp_t(u32, READ_ONCE(probe_min_ms), 20U, 500U) * USEC_PER_MSEC;
}

static inline u32 roccet_v2_drain_us(void)
{
	return clamp_t(u32, READ_ONCE(drain_ms), 15U, 500U) * USEC_PER_MSEC;
}

static inline bool roccet_v2_is_wireless_loss(const struct roccetv2tcp *ca)
{
	return ca->curr_min_rtt != U32_MAX &&
	       ca->curr_srrtt < READ_ONCE(wireless_loss_srrtt_thresh) &&
	       !ca->loss_in_round;
}

/* Compute BDP in packets scaled by gain_pct (e.g. 100 = 1.0x BDP) */
static u32 roccet_v2_bdp_bw(u32 bw, u32 min_rtt, u32 gain_pct, u32 floor_pkts)
{
	u64 w;

	if (!bw || min_rtt == U32_MAX || !min_rtt)
		return floor_pkts;

	w = (u64)bw * (u64)min_rtt;
	w = (w * gain_pct) / 100;
	w = (w + ROCCET_V2_BW_UNIT - 1) >> ROCCET_V2_BW_SCALE;
	return max_t(u32, (u32)min_t(u64, w, U32_MAX), floor_pkts);
}

static inline u32 roccet_v2_bdp(const struct roccetv2tcp *ca, u32 gain_pct, u32 floor_pkts)
{
	return roccet_v2_bdp_bw(roccet_v2_eff_bw(ca), ca->curr_min_rtt, gain_pct, floor_pkts);
}

static u32 roccet_v2_tso_segs_goal(struct sock *sk)
{
	struct tcp_sock *tp = tcp_sk(sk);
	u32 min_segs, bytes, segs;

	min_segs = READ_ONCE(sk->sk_pacing_rate) < (ROCCET_V2_MIN_TSO_RATE >> 3) ? 1 : 2;
	bytes = min_t(unsigned long,
		      READ_ONCE(sk->sk_pacing_rate) >> READ_ONCE(sk->sk_pacing_shift),
		      sk->sk_gso_max_size - 1 - MAX_TCP_HEADER);
	segs = max_t(u32, bytes / max_t(u32, tp->mss_cache, 1U), min_segs);
	return min_t(u32, segs, 0x7FU);
}

static u32 roccet_v2_min_tso_segs(struct sock *sk)
{
	return roccet_v2_tso_segs_goal(sk);
}

static u32 roccet_v2_sndbuf_expand(struct sock *sk)
{
	return 3;
}

static void roccet_v2_set_next_min_rtt_probe_ts(struct roccetv2tcp *ca)
{
	if (ca->state == RTT_PROBE || ca->state == RTT_PROBE_REFILL)
		return;

	ca->next_min_rtt_probe = jiffies_to_usecs(tcp_jiffies32) +
				 roccet_v2_probe_interval_us();
}

static void roccet_v2_init_pacing_from_rtt(struct sock *sk)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 rtt_us;
	u64 rate;

	if (tp->srtt_us) {
		rtt_us = max(tp->srtt_us >> 3, 1U);
		ca->has_seen_rtt = 1;
	} else {
		rtt_us = USEC_PER_MSEC;
	}

	rate = (u64)roccet_v2_snd_cwnd(tp) * tp->mss_cache * USEC_PER_SEC;
	rate = (rate * clamp_t(u32, READ_ONCE(launch_pacing_pct), 125U, 300U)) / 100;
	do_div(rate, rtt_us);
	rate = max_t(u64, rate, 12000ULL);
	WRITE_ONCE(sk->sk_pacing_rate,
		   min_t(u64, rate, READ_ONCE(sk->sk_max_pacing_rate)));
}

static void roccet_v2_reset(struct sock *sk, struct roccetv2tcp *ca, bool preserve_model)
{
	u32 prev_bw0 = ca->bw_win[0];
	u32 prev_bw1 = ca->bw_win[1];
	u32 prev_bw_lo = ca->bw_lo;
	u32 prev_min_rtt = ca->curr_min_rtt;
	u16 prev_extra = ca->extra_acked;

	memset(ca, 0, sizeof(struct roccetv2tcp));

	ca->curr_min_rtt = (preserve_model && prev_min_rtt != 0 && prev_min_rtt != U32_MAX) ?
			   prev_min_rtt : U32_MAX;
	ca->curr_rtt = U32_MAX;
	ca->last_rtt = U32_MAX;

	if (preserve_model) {
		ca->bw_win[0] = prev_bw0;
		ca->bw_win[1] = prev_bw1;
		ca->bw_lo = prev_bw_lo;
		ca->extra_acked = prev_extra;
	}

	ca->roccet_last_event_time_us = jiffies_to_usecs(tcp_jiffies32);
	ca->next_rtt_delivered = tcp_sk(sk)->delivered;
	ca->state = LAUNCH;
	ca->cycle_phase = CYCLE_CRUISE;
	roccet_v2_set_next_min_rtt_probe_ts(ca);
	ca->initialized = true;
}

static void roccet_v2_init(struct sock *sk)
{
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	roccet_v2_reset(sk, ca, false);
	cmpxchg(&sk->sk_pacing_status, SK_PACING_NONE, SK_PACING_NEEDED);
	roccet_v2_init_pacing_from_rtt(sk);
}

static bool roccet_v2_loss_rate_high(u32 delivered, u32 losses)
{
	u32 thresh = clamp_t(u32, READ_ONCE(loss_thresh_pct), 1U, 20U);

	/* Require >= 4 lost packets in an RTT so random 0-bar Wi-Fi drops never trigger */
	if (losses < 4)
		return false;

	return (u64)losses * 100ULL > (u64)(delivered + losses) * thresh;
}

static void roccet_v2_enter_orbiter(struct roccetv2tcp *ca, enum roccet_v2_cycle_phase phase)
{
	ca->state = ORBITER;
	ca->cycle_phase = phase;
	ca->cycle_rounds = 0;
	ca->probe_up_extended = 0;
}

static bool roccet_v2_ack_spike(const struct roccetv2tcp *ca,
				const struct rate_sample *rs)
{
	u32 rtt = ca->curr_min_rtt;
	u32 limit = 250;

	if (rs->interval_us < 250 && rs->delivered < 4)
		return true;

	/* Filter short cellular ACK bursts and longer wireless aggregates. */
	if (!ca->contended && rs->delivered < 8) {
		if (rtt != U32_MAX && rtt >= 15000)
			limit = rtt / 4;
	} else if (ca->contended == 1) {
		if (rtt != U32_MAX && rtt > 4000)
			limit = rtt / 2;
	} else {
		return false;
	}
	return rs->interval_us < limit;
}

static void roccet_v2_update_contention(struct roccetv2tcp *ca, u32 max_bw,
					bool app_limited)
{
	bool stable = ca->state == ORBITER && ca->curr_min_rtt != U32_MAX;
	bool contended = false;

	/* Loss with RTT jitter above 20% suggests a wireless link. */
	if (stable && ca->round_losses && ca->curr_rtt != U32_MAX &&
	    ca->last_rtt != U32_MAX) {
		u32 jitter = abs((s32)ca->curr_rtt - (s32)ca->last_rtt);

		if (jitter > ca->curr_min_rtt / 5)
			stable = false;
	}

	if (stable && ca->curr_srrtt >= READ_ONCE(wireless_loss_srrtt_thresh) &&
	    ca->round_losses < 4) {
		if (ca->high_srrtt_rounds < 15)
			ca->high_srrtt_rounds++;
	} else {
		ca->high_srrtt_rounds = 0;
	}

	if (ca->contended == 1) {
		/* Require an extra round before escalating wireless loss. */
		contended = ca->high_srrtt_rounds >= 3 && ca->round_losses < 3;
	} else if (stable) {
		contended = ca->high_srrtt_rounds >= 2 ||
			(ca->curr_srrtt >= 45 && !app_limited &&
			 ca->bw_latest &&
			 (u64)ca->bw_latest * 100 < (u64)max_bw * 78);
	}

	if (contended)
		ca->contended = 3;
	else if (!ca->round_losses && ca->curr_srrtt < 30 && ca->contended)
		ca->contended--;
}

static void roccet_v2_update_model(struct sock *sk, const struct rate_sample *rs)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 cur_max_bw = roccet_v2_max_bw(ca);
	u64 bw64;
	u32 bw = 0;

	ca->round_start = 0;
	if (rs->delivered < 0 || rs->interval_us <= 0)
		return;

	/* Accumulate per-RTT delivered & lost counts */
	ca->round_delivered += rs->delivered;
	if (rs->losses > 0)
		ca->round_losses += rs->losses;

	/* Detect RTT round boundary */
	if (!before(rs->prior_delivered, ca->next_rtt_delivered)) {
		ca->next_rtt_delivered = tp->delivered;
		ca->round_start = 1;
	}

	/* Limit ACK aggregation headroom to eight packets. */
	if (rs->acked_sacked > 1) {
		u32 cap = min_t(u32, max(roccet_v2_snd_cwnd(tp) >> 3, 2U), 8U);
		u16 sample_extra = min_t(u32, rs->acked_sacked, cap);

		if (sample_extra > ca->extra_acked)
			ca->extra_acked = sample_extra;
	}

	if (!cur_max_bw || !roccet_v2_ack_spike(ca, rs)) {
		bw64 = div64_u64((u64)rs->delivered << ROCCET_V2_BW_SCALE,
				 (u64)rs->interval_us);
		bw = (u32)min_t(u64, bw64, U32_MAX);
	}

	if (bw > 0) {
		if (bw > ca->bw_latest)
			ca->bw_latest = bw;

		if (!rs->is_app_limited || bw >= cur_max_bw) {
			if (bw > ca->bw_win[1])
				ca->bw_win[1] = bw;
		}
	}

	if (rs->losses > 0) {
		if (ca->contended < 1)
			ca->contended = 1;
		if (ca->state == LAUNCH && ca->launch_loss_cnt < 3)
			ca->launch_loss_cnt++;
	}

	/* Apply loss ceilings at most once per RTT in fair mode. */
	if (READ_ONCE(fairness_mode) && rs->losses > 0 && !ca->loss_in_round &&
	    roccet_v2_loss_rate_high(ca->round_delivered, ca->round_losses)) {
		u32 eff = roccet_v2_eff_bw(ca);
		u32 mbw = roccet_v2_max_bw(ca);
		u32 inflight = max_t(u32, rs->prior_in_flight, tcp_packets_in_flight(tp));

		ca->loss_in_round = 1;
		if (ca->state != LAUNCH && eff > 0) {
			u32 floor_bw = (mbw * 85) / 100;
			u32 clamped = max_t(u32, max(ca->bw_latest, floor_bw),
					    (eff * 95) / 100);

			if (!ca->bw_lo || clamped < ca->bw_lo)
				ca->bw_lo = clamped;
		}
		if (ca->state != LAUNCH && inflight > TCP_INIT_CWND) {
			u32 cap_in = max(roccet_v2_bdp_bw(mbw, ca->curr_min_rtt, 115, TCP_INIT_CWND),
					 (inflight * 92) / 100);

			if (!ca->inflight_hi || cap_in < ca->inflight_hi)
				ca->inflight_hi = cap_in;
		}
	}

	if (ca->round_start) {
		u32 mbw = roccet_v2_max_bw(ca);

		roccet_v2_update_contention(ca, mbw, rs->is_app_limited);
		if (!ca->loss_in_round && !rs->is_app_limited) {
			if (ca->bw_lo > 0) {
				u32 grown = (u32)min_t(u64,
						       ((u64)ca->bw_lo * 104) / 100,
						       U32_MAX);
				if (grown >= mbw)
					ca->bw_lo = 0;
				else
					ca->bw_lo = max(grown, ca->bw_latest);
			}
		}
		if (ca->extra_acked > 4)
			ca->extra_acked = (ca->extra_acked * 7) >> 3;

		ca->round_delivered = 0;
		ca->round_losses = 0;
		ca->bw_latest = 0;
		ca->loss_in_round = 0;
	}
}

static void roccet_v2_update_min_rtt(struct roccetv2tcp *ca)
{
	if (ca->curr_rtt < ca->curr_min_rtt) {
		ca->curr_min_rtt = max(ca->curr_rtt, 1U);
		roccet_v2_set_next_min_rtt_probe_ts(ca);
	}
}

static void roccet_v2_update_srrtt(struct roccetv2tcp *ca)
{
	u64 rrtt;

	if (ca->curr_rtt < ca->curr_min_rtt) {
		ca->curr_rtt = max(ca->curr_rtt, 1U);
		ca->curr_min_rtt = ca->curr_rtt;
	}
	if (ca->curr_min_rtt == 0 || ca->curr_min_rtt == U32_MAX)
		return;

	rrtt = div_u64(100 * (u64)(ca->curr_rtt - ca->curr_min_rtt),
		       ca->curr_min_rtt);
	ca->curr_srrtt = div_u64((100 - ROCCET_V2_ALPHA_TIMES_100) *
				 (u64)ca->curr_srrtt +
				 ROCCET_V2_ALPHA_TIMES_100 * rrtt, 100);
}

static u32 roccet_v2_target_cwnd(struct sock *sk, u32 gain_pct)
{
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 tso_budget = 3 * roccet_v2_tso_segs_goal(sk);
	u32 cwnd = roccet_v2_bdp_bw(roccet_v2_max_bw(ca), ca->curr_min_rtt,
				    gain_pct, TCP_INIT_CWND) +
		   ca->extra_acked + tso_budget;

	if (ca->inflight_hi && ca->state == ORBITER && ca->cycle_phase != CYCLE_PROBE_UP)
		cwnd = min(cwnd, ca->inflight_hi + tso_budget);

	return clamp_t(u32, cwnd, TCP_INIT_CWND, tcp_sk(sk)->snd_cwnd_clamp);
}

static void roccet_v2_launch_update(struct sock *sk, const struct rate_sample *rs, u32 now)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 eff_bw = roccet_v2_eff_bw(ca);
	bool bw_plateau = false;
	bool delay_exit = false;
	bool loss_exit = false;

	if (ca->round_start && !rs->is_app_limited && eff_bw > 0) {
		u64 thresh = ((u64)ca->full_bw * 115) / 100;

		if ((u64)eff_bw >= thresh) {
			ca->full_bw = eff_bw;
			ca->full_bw_cnt = 0;
		} else {
			if (ca->full_bw_cnt < 7)
				ca->full_bw_cnt++;
			if (ca->full_bw_cnt >= 3) {
				ca->full_bw_reached = 1;
				bw_plateau = true;
			}
		}
	}

	/* By default only a bandwidth plateau ends LAUNCH. */
	if (READ_ONCE(fairness_mode)) {
		u64 total = (u64)ca->round_delivered + ca->round_losses;

		delay_exit = ca->curr_min_rtt != U32_MAX && eff_bw &&
			ca->curr_srrtt > READ_ONCE(launch_srrtt_thresh);
		loss_exit = ca->launch_loss_cnt >= 2 ||
			(ca->round_losses >= 12 &&
			 (u64)ca->round_losses * 100 > total * 8);
	}

	if (bw_plateau || delay_exit || loss_exit) {
		bool solo_clean = (ca->contended == 0 && ca->round_losses == 0);
		u32 gain = solo_clean ? READ_ONCE(solo_cwnd_cap_pct) :
					READ_ONCE(wireless_cwnd_cap_pct);
		u32 target = roccet_v2_target_cwnd(sk, gain);

		ca->full_bw_reached = 1;
		roccet_v2_snd_cwnd_set(tp, min(roccet_v2_snd_cwnd(tp), target));
		WRITE_ONCE(tp->snd_ssthresh, roccet_v2_snd_cwnd(tp));
		ca->roccet_last_event_time_us = now;
		if (solo_clean || loss_exit)
			ca->state = DRAIN;
		else
			roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
		return;
	}

	if (rs->acked_sacked > 0) {
		u32 curr_cwnd = roccet_v2_snd_cwnd(tp);
		u32 target = roccet_v2_target_cwnd(sk, 165U);

		if (curr_cwnd < target || curr_cwnd < 2 * TCP_INIT_CWND) {
			curr_cwnd += rs->acked_sacked;
			roccet_v2_snd_cwnd_set(tp, min(curr_cwnd, tp->snd_cwnd_clamp));
		}
	}
}

static bool roccet_v2_cellular(const struct roccetv2tcp *ca)
{
	return ca->curr_min_rtt != U32_MAX && ca->curr_min_rtt >= 20000;
}

static u32 roccet_v2_orbiter_target(struct sock *sk, bool takeover)
{
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	bool probe = ca->cycle_phase == CYCLE_PROBE_UP;
	u32 gain, target;

	if (takeover) {
		/* Use less headroom on likely cellular paths. */
		bool cell = roccet_v2_cellular(ca);

		gain = clamp_t(u32, READ_ONCE(bdp_cwnd_cap_pct), 120, 450);
		if (cell)
			gain = min(gain, 220U);
		if (probe)
			gain = clamp_t(u32, gain + (cell ? 60 : 80),
				       260, cell ? 280 : 360);

		target = roccet_v2_target_cwnd(sk, gain);
		return min(max(target, 2U * TCP_INIT_CWND),
			   tcp_sk(sk)->snd_cwnd_clamp);
	}

	if (ca->contended == 1)
		gain = clamp_t(u32, READ_ONCE(wireless_cwnd_cap_pct), 115, 220);
	else
		gain = clamp_t(u32, READ_ONCE(solo_cwnd_cap_pct), 110, 250);
	return roccet_v2_target_cwnd(sk, gain + (probe ? 10 : 0));
}

static bool roccet_v2_probe_grew(const struct roccetv2tcp *ca)
{
	return !ca->loss_in_round && ca->bw_win[0] &&
	       ca->curr_srrtt <= READ_ONCE(queue_guard_srrtt) &&
	       ca->bw_win[1] >= (u64)ca->bw_win[0] * 104 / 100;
}

static void roccet_v2_orbiter_update(struct sock *sk, const struct rate_sample *rs, u32 now)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 c_rounds = clamp_t(u32, READ_ONCE(cruise_rounds), 1U, 12U);
	bool fair = READ_ONCE(fairness_mode);
	bool takeover = !fair && ca->contended >= 2;
	bool wireless = ca->contended == 1;
	u32 target, curr_cwnd;

	/* Periodic min_rtt probe every probe_interval_ms */
	if (!time_between32(now, ca->next_min_rtt_probe - 2 * roccet_v2_probe_interval_us(),
				 ca->next_min_rtt_probe) &&
	    ca->curr_rtt != U32_MAX) {
		ca->state = RTT_PROBE_ENTER;
		return;
	}

	if (!takeover && !wireless && ca->curr_min_rtt != U32_MAX &&
	    ca->curr_srrtt > READ_ONCE(sr_rtt_upper_bound) &&
	    ca->cycle_phase != CYCLE_PROBE_DOWN) {
		ca->roccet_last_event_time_us = now;
		ca->state = DRAIN;
		return;
	}

	if (fair && ca->cycle_phase == CYCLE_PROBE_UP && ca->loss_in_round) {
		ca->cycle_phase = CYCLE_PROBE_DOWN;
		ca->cycle_rounds = 0;
	}

	/* Advance ProbeBW micro-cycle on RTT boundaries */
	if (ca->round_start) {
		switch (ca->cycle_phase) {
		case CYCLE_PROBE_UP:
			if (!ca->probe_up_extended &&
			    (takeover || roccet_v2_probe_grew(ca))) {
				ca->probe_up_extended = 1;
				break;
			}
			/* Age wireless spikes every cycle, others every two. */
			if (!wireless)
				ca->bw_win_cycles ^= 1;
			if (wireless || !ca->bw_win_cycles)
				roccet_v2_advance_bw_window(ca);
			ca->cycle_phase = takeover ? CYCLE_CRUISE :
						     CYCLE_PROBE_DOWN;
			ca->cycle_rounds = 0;
			ca->probe_up_extended = 0;
			break;
		case CYCLE_PROBE_DOWN:
			ca->cycle_phase = CYCLE_CRUISE;
			ca->cycle_rounds = 0;
			break;
		case CYCLE_CRUISE:
		default:
			if (ca->cycle_rounds < 15)
				ca->cycle_rounds++;
			if (ca->cycle_rounds >= c_rounds) {
				ca->bw_lo = 0;
				ca->inflight_hi = 0;
				ca->cycle_phase = CYCLE_PROBE_UP;
				ca->cycle_rounds = 0;
				ca->probe_up_extended = 0;
			}
			break;
		}
	}

	target = roccet_v2_orbiter_target(sk, takeover);
	curr_cwnd = roccet_v2_snd_cwnd(tp);
	if (curr_cwnd < target) {
		u32 add = takeover ? (rs->acked_sacked * 2U) : rs->acked_sacked;

		curr_cwnd = min(curr_cwnd + add, target);
		roccet_v2_snd_cwnd_set(tp, curr_cwnd);
	} else if (curr_cwnd > target && !takeover &&
		   ca->cycle_phase != CYCLE_PROBE_UP) {
		roccet_v2_snd_cwnd_set(tp, target);
	}
}

static void roccet_v2_drain_update(struct sock *sk, u32 now)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	if (!time_between32(now, ca->roccet_last_event_time_us - roccet_v2_drain_us(),
				 ca->roccet_last_event_time_us + roccet_v2_drain_us()) ||
	    (roccet_v2_eff_bw(ca) > 0 &&
	     tcp_packets_in_flight(tp) <= roccet_v2_bdp(ca, 100, TCP_INIT_CWND))) {
		roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
	}
}

static void roccet_v2_enter_min_rtt_probe(struct sock *sk, u32 now)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 interval, probe_cwnd;

	if (ca->curr_rtt == U32_MAX) {
		roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
		return;
	}

	interval = max(roccet_v2_probe_min_us(),
		       min_t(u32, ca->curr_rtt,
			     ROCCET_V2_MAX_PROBE_INTERVAL_MS * USEC_PER_MSEC));

	probe_cwnd = min(roccet_v2_bdp(ca, 75, 4U),
			 max((roccet_v2_snd_cwnd(tp) * 3) / 4, 4U));

	ca->probe_min_rtt_until = now + interval;
	ca->prior_cwnd = roccet_v2_snd_cwnd(tp);
	roccet_v2_snd_cwnd_set(tp, min(probe_cwnd, tp->snd_cwnd_clamp));
	ca->curr_min_rtt = U32_MAX;

	ca->refill_until = ca->probe_min_rtt_until + interval;
	ca->rtt_probe_timers_set = 1;
	ca->state = RTT_PROBE;
}

static void roccet_v2_min_rtt_probe(struct sock *sk, u32 now)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	if (ca->rtt_probe_timers_set &&
	    time_between32(now, ca->probe_min_rtt_until -
				ROCCET_V2_MAX_PROBE_INTERVAL_MS * USEC_PER_MSEC,
				ca->probe_min_rtt_until))
		return;

	if (ca->prior_cwnd) {
		roccet_v2_snd_cwnd_set(tp, min(ca->prior_cwnd, tp->snd_cwnd_clamp));
		ca->prior_cwnd = 0;
	}
	ca->state = RTT_PROBE_REFILL;
}

static void roccet_v2_rtt_probe_refill(struct roccetv2tcp *ca, u32 now)
{
	if (!time_between32(now, ca->refill_until -
				 ROCCET_V2_MAX_PROBE_INTERVAL_MS * USEC_PER_MSEC,
				 ca->refill_until)) {
		ca->probe_min_rtt_until = 0;
		ca->refill_until = 0;
		ca->rtt_probe_timers_set = 0;
		roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
		roccet_v2_set_next_min_rtt_probe_ts(ca);
	}
}

static void roccet_v2_update_pacing_rate(struct sock *sk)
{
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	struct tcp_sock *tp = tcp_sk(sk);
	u32 bw = roccet_v2_eff_bw(ca);
	u64 rate;
	u32 pct;

	if (unlikely(!ca->has_seen_rtt && tp->srtt_us))
		roccet_v2_init_pacing_from_rtt(sk);

	if (bw > 0) {
		bool takeover = !READ_ONCE(fairness_mode) && ca->contended >= 2;
		bool guard = roccet_v2_cellular(ca) && ca->curr_srrtt > 180;
		u64 base_rate;

		if (ca->state == DRAIN || ca->state == RTT_PROBE) {
			pct = clamp_t(u32, READ_ONCE(drain_pacing_pct), 50U, 100U);
		} else if (ca->state == LAUNCH) {
			pct = clamp_t(u32, READ_ONCE(launch_pacing_pct), 125U, 300U);
		} else if (takeover) {
			/* Suppress both gains when the cellular queue grows. */
			if (guard)
				pct = 100U;
			else if (ca->cycle_phase == CYCLE_PROBE_UP)
				pct = clamp_t(u32, READ_ONCE(probe_up_pct),
					      125, 200);
			else
				pct = clamp_t(u32, READ_ONCE(cruise_pacing_pct),
					      105, 140);
		} else if (ca->contended == 1) {
			if (ca->bw_win[0] && ca->bw_win[1] &&
			    ca->curr_srrtt > 30)
				bw = min(ca->bw_win[0], ca->bw_win[1]);
			if (ca->cycle_phase == CYCLE_PROBE_UP)
				pct = 110U;
			else if (ca->cycle_phase == CYCLE_PROBE_DOWN)
				pct = 88U;
			else
				pct = (ca->curr_srrtt > 25) ? 96U : 100U;
		} else if (ca->cycle_phase == CYCLE_PROBE_DOWN) {
			pct = clamp_t(u32, READ_ONCE(probe_down_pct), 75U, 100U);
		} else {
			bool queued = ca->curr_min_rtt != U32_MAX &&
				ca->curr_srrtt > READ_ONCE(queue_guard_srrtt);

			if (ca->cycle_phase == CYCLE_PROBE_UP)
				pct = queued ? 100 : 106;
			else
				pct = queued ? 97 : 100;
		}

		base_rate = ((u64)bw * tp->mss_cache * USEC_PER_SEC) >>
			    ROCCET_V2_BW_SCALE;
		rate = (base_rate * pct) / 100;
		if (takeover && !guard && ca->curr_min_rtt != U32_MAX &&
		    ca->curr_min_rtt) {
			u64 cwnd_rate = (u64)roccet_v2_snd_cwnd(tp) *
					tp->mss_cache * USEC_PER_SEC;

			do_div(cwnd_rate, max(ca->curr_min_rtt, 1000U));
			rate = max(rate, (cwnd_rate * 115ULL) / 100ULL);
		}
		rate = max_t(u64, rate, 12000ULL);
		rate = min_t(u64, rate, READ_ONCE(sk->sk_max_pacing_rate));

		/* Monotonic ramp during LAUNCH before full_bw_reached (like BBRv3) */
		if (ca->full_bw_reached || rate > READ_ONCE(sk->sk_pacing_rate))
			WRITE_ONCE(sk->sk_pacing_rate, rate);
	}
}

static u32 roccet_v2_recalc_ssthresh(struct sock *sk)
{
	const struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u32 cwnd = roccet_v2_snd_cwnd(tp);

	if (!READ_ONCE(fairness_mode))
		return max_t(u32, cwnd, TCP_INIT_CWND);

	if (ca->state == LAUNCH && !ca->full_bw_reached)
		return TCP_INFINITE_SSTHRESH;

	if (roccet_v2_is_wireless_loss(ca)) {
		u32 wbeta = clamp_t(u32, READ_ONCE(wireless_beta), 512U, ROCCET_V2_BETA_SCALE);

		return max_t(u32, (cwnd * wbeta) / ROCCET_V2_BETA_SCALE, TCP_INIT_CWND);
	}
	return max_t(u32, (cwnd * clamp_t(u32, READ_ONCE(beta), 512U, ROCCET_V2_BETA_SCALE)) /
		     ROCCET_V2_BETA_SCALE, TCP_INIT_CWND);
}

static u32 roccet_v2_undo_cwnd(struct sock *sk)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	/* Spurious loss: clear loss clamps & snap back immediately */
	ca->bw_lo = 0;
	ca->inflight_hi = 0;
	return max(roccet_v2_snd_cwnd(tp), ca->prior_cwnd);
}

static void roccet_v2_cwnd_event(struct sock *sk, enum tcp_ca_event event)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	if (event == CA_EVENT_TX_START && tp->app_limited) {
		/* Restart smoothly from idle without slashing cwnd on short idle */
		ca->bw_lo = 0;
		ca->inflight_hi = 0;
		if (ca->state == DRAIN)
			roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
	}
}

static void roccet_v2_state(struct sock *sk, u8 new_state)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	if (unlikely(!ca->initialized))
		return;

	if (new_state == TCP_CA_Loss) {
		/* An RTO alone is not evidence of competing traffic. */
		bool fair = READ_ONCE(fairness_mode);
		bool was_takeover = !fair && ca->contended >= 2;
		u32 floor = (fair ? 1U : 2U) * TCP_INIT_CWND;
		u32 resume_cwnd = roccet_v2_bdp(ca, fair ? 50 : 100, floor);

		resume_cwnd = clamp_t(u32, resume_cwnd, TCP_INIT_CWND, tp->snd_cwnd_clamp);
		roccet_v2_reset(sk, ca, true);
		ca->contended = was_takeover ? 2 : 1;
		roccet_v2_snd_cwnd_set(tp, resume_cwnd);
		WRITE_ONCE(tp->snd_ssthresh, max(tp->snd_ssthresh, resume_cwnd));
	}
}

static void roccet_v2_acked(struct sock *sk, const struct ack_sample *sample)
{
	struct roccetv2tcp *ca = inet_csk_ca(sk);

	if (sample->rtt_us <= 0)
		return;

	ca->last_rtt = ca->curr_rtt;
	ca->curr_rtt = sample->rtt_us;
}

static u32 roccet_v2_recovery_target(struct sock *sk, bool takeover)
{
	u32 gain;

	if (takeover)
		gain = clamp_t(u32, READ_ONCE(bdp_cwnd_cap_pct), 120, 450);
	else
		gain = clamp_t(u32, READ_ONCE(wireless_cwnd_cap_pct), 110, 220);
	return roccet_v2_target_cwnd(sk, gain);
}

static void roccet_v2_control(struct sock *sk, const struct rate_sample *rs)
{
	struct tcp_sock *tp = tcp_sk(sk);
	struct roccetv2tcp *ca = inet_csk_ca(sk);
	u8 ca_state = inet_csk(sk)->icsk_ca_state;
	u32 now = jiffies_to_usecs(tcp_jiffies32);

	/* tcp_ack() can process the SYN-ACK before tcp_init_transfer(). */
	if (unlikely(!ca->initialized))
		return;

	roccet_v2_update_model(sk, rs);

	if (rs->acked_sacked > 0) {
		roccet_v2_update_min_rtt(ca);
		roccet_v2_update_srrtt(ca);
	}

	/* The recovery target is a floor in takeover and a cap otherwise. */
	if (ca_state == TCP_CA_Recovery) {
		bool fair = READ_ONCE(fairness_mode);
		bool takeover = !fair && ca->contended >= 2;
		u32 cap = roccet_v2_recovery_target(sk, takeover);
		u32 cwnd = roccet_v2_snd_cwnd(tp);
		u32 inflight = tcp_packets_in_flight(tp);

		if (!ca->in_recovery) {
			u32 needed = inflight + max(rs->acked_sacked, 1U);

			ca->in_recovery = 1;
			ca->prior_cwnd = max(ca->prior_cwnd, cwnd);
			if (fair && ca->state == LAUNCH &&
			    ca->launch_loss_cnt >= 2) {
				ca->full_bw_reached = 1;
				ca->roccet_last_event_time_us = now;
				ca->state = DRAIN;
			}
			if (fair) {
				cwnd -= min_t(u32, cwnd, rs->losses);
				cwnd = max(cwnd, needed);
			} else {
				cwnd = max(ca->prior_cwnd, needed);
				cwnd = takeover ? max(cwnd, cap) :
						  min(cwnd, cap);
			}
		} else {
			cwnd = max(cwnd, inflight + rs->acked_sacked);
			if (!takeover && ca->full_bw_reached)
				cwnd = min(cwnd, cap);
		}
		cwnd = clamp_t(u32, cwnd, TCP_INIT_CWND, tp->snd_cwnd_clamp);
		roccet_v2_snd_cwnd_set(tp, cwnd);
		roccet_v2_update_pacing_rate(sk);
		return;
	} else if (ca->in_recovery) {
		bool takeover = !READ_ONCE(fairness_mode) && ca->contended >= 2;
		u32 restore = ca->prior_cwnd;

		ca->in_recovery = 0;
		ca->prior_cwnd = 0;
		if (restore > 0) {
			u32 cap = roccet_v2_recovery_target(sk, takeover);
			u32 cwnd = max(roccet_v2_snd_cwnd(tp), restore);

			cwnd = takeover ? max(cwnd, cap) : min(cwnd, cap);
			roccet_v2_snd_cwnd_set(tp, min(cwnd,
						       tp->snd_cwnd_clamp));
		}
	}

	switch (ca->state) {
	case LAUNCH:
		roccet_v2_launch_update(sk, rs, now);
		break;
	case ORBITER:
		roccet_v2_orbiter_update(sk, rs, now);
		break;
	case DRAIN:
		roccet_v2_drain_update(sk, now);
		break;
	case RTT_PROBE_ENTER:
		roccet_v2_enter_min_rtt_probe(sk, now);
		break;
	case RTT_PROBE:
		roccet_v2_min_rtt_probe(sk, now);
		break;
	case RTT_PROBE_REFILL:
		roccet_v2_rtt_probe_refill(ca, now);
		break;
	default:
		roccet_v2_enter_orbiter(ca, CYCLE_CRUISE);
		break;
	}

	roccet_v2_update_pacing_rate(sk);
}

static struct tcp_congestion_ops roccet_v2_tcp __read_mostly = {
	.flags		= TCP_CONG_NON_RESTRICTED,
	.init		= roccet_v2_init,
	.ssthresh	= roccet_v2_recalc_ssthresh,
	.set_state	= roccet_v2_state,
	.undo_cwnd	= roccet_v2_undo_cwnd,
	.cwnd_event	= roccet_v2_cwnd_event,
	.pkts_acked	= roccet_v2_acked,
	.cong_control	= roccet_v2_control,
	.sndbuf_expand	= roccet_v2_sndbuf_expand,
	.min_tso_segs	= roccet_v2_min_tso_segs,
	.owner		= THIS_MODULE,
	.name		= "roccet_v2.1",
};

static int __init roccet_v2_register(void)
{
	BUILD_BUG_ON(sizeof(struct roccetv2tcp) > ICSK_CA_PRIV_SIZE);
	return tcp_register_congestion_control(&roccet_v2_tcp);
}

static void __exit roccet_v2_unregister(void)
{
	tcp_unregister_congestion_control(&roccet_v2_tcp);
}

module_init(roccet_v2_register);
module_exit(roccet_v2_unregister);

MODULE_AUTHOR("Hafidz Muzakky <ais.muzakky@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_ALIAS("tcp_roccet_v2.1");
MODULE_DESCRIPTION("ROCCET v2.1 TCP (3-Regime Mobile/4G/5G Zero-Yield Hybrid)");
