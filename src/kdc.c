/*
 * kdc controller: frame mailbox, display thread, scan pipeline, cleans.
 *
 * Pipeline per scan (one display thread, so the blocking EPDC waits, which
 * hold the global fb_info lock in this kernel, never stall a submit):
 *
 *   ingest newest frame -> build plane N+1      (CPU, while scan N runs)
 *   wait scan N complete -> copy plane -> submit bands of N+1 -> commit
 *
 * The fb outside planned tiles always holds HOLD values, so whatever region
 * the driver ends up processing (alignment, queue merging) never drives a
 * pixel the planner did not ask for.
 */
#define _GNU_SOURCE
#include "kdc.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "kdc_dev.h"
#include "kdc_plan.h"
#include "kdc_stream.h"
#include "kdc_wfm.h"
#include "mxcfb_pw4.h"

#define WFM_PROC "/proc/eink/waveform/data"
#define CMD_HOLD 0x88
#define RING 64

struct kdc {
	kdc_config_t cfg;
	kdc_dev_t dev;
	kdc_plan_t plan;
	int w, h;

	/* pulse waveform */
	int slot, du_slot;
	kdc_pulse_info_t pulse;
	kdc_wfm_info_t wfm;         /* only trt/temps used after open */
	uint8_t trt[KDC_PULSE_MAX_TEMPS];

	/* frame mailbox: back (producer), mail, front (display thread) */
	uint8_t *buf[3];
	uint32_t (*bits[3])[KDC_TILE]; /* KDC_MODE_STREAM: the same as targets, see kdc_rows_begin */
	int is_bits[3];             /* which of the two holds the frame */
	uint8_t *dmg[3];            /* per-tile damage flags of each buffer */
	kdc_rect_t rows;            /* area of the frame being drawn by rows */
	int rows_video;
	int back, mail, front, latest, mail_fresh;
	double mail_t, front_t;     /* when published */
	uint8_t *thread_dmg;

	pthread_mutex_t mu;
	pthread_cond_t wake, idle_cv;
	pthread_t thread;
	int thread_started, stop, clean_req, idle, failed;
	/* scan-completion waiter (blocks in the driver so the display thread can
	 * plan the next scan while the panel runs) */
	pthread_t waiter;
	pthread_cond_t wcv;
	uint32_t wait_markers[KDC_MAX_BANDS];
	int wait_n, scan_done, waiter_stop, waiter_started;
	char err[256];

	/* KDC_MODE_STREAM: steps are numbered from 1. sub_seq = last one sent,
	 * acked_seq = last one merged into the working buffer, done_seq = last
	 * one fully driven. All under mu. */
	kdc_stream_t stream;
	uint32_t sub_seq, acked_seq, done_seq;
	double open_t, open_ms;     /* current frame, no step yet: as in steps[]; display thread only */
	double show_sum, part_sum[5];
	double plan_from, plan_to;  /* of the planned step; display thread only */
	double done_wait_sum;
	uint64_t done_waits;
	double worst_accept;        /* since the last kdc_busy() */
	struct {
		uint32_t m[KDC_MAX_BANDS];
		int n, kind;                /* kdc_step_t */
		double sent, due;
		double frame_t, frame_ms;   /* frame it shows first: when due, how long; ms 0 = none */
		double part[4];         /* show_part_ms without the last */
	} steps[64];                /* by step & 63 */
	uint8_t piece_fpt[KDC_PULSE_MAX_TEMPS]; /* frames of a piece, with its tail */
	int piece_frames;           /* at the current temperature */
	uint8_t du_fpt[KDC_PULSE_MAX_TEMPS];
	int du_frames;
	int warm_c;                 /* temperature override in use, 0 = none */
	int repaint;                /* black repaint in use */
	int queue;                  /* frames are queued without it (PW5) */
	int skip_req;
	int inflight;               /* updates (LUTs) not completed yet */

	uint8_t *scratch;           /* w*h, clean images */
	kdc_stats_t st;             /* written by the display thread only */
	kdc_stats_t pub;            /* snapshot for kdc_get_stats, under mu */
	uint64_t frames_dropped;    /* under mu */
	double scan_ms[RING], plan_ms[RING];
	int scan_i, plan_i, scan_n, plan_n;
	struct timespec last_submit, last_env_check;
};

static double now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void set_err(kdc_t *k, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(k->err, sizeof k->err, fmt, ap);
	va_end(ap);
	if (k->cfg.verbose)
		fprintf(stderr, "kdc: %s\n", k->err);
}

void kdc_config_default(kdc_config_t *c)
{
	/* InkBoy's default grayscale doses; a starting point, tune per panel. */
	static const uint8_t dose[4][4] = {
		{ 0, 2, 4, 7 },
		{ 4, 0, 1, 6 },
		{ 4, 1, 0, 5 },
		{ 7, 3, 2, 0 },
	};
	memset(c, 0, sizeof *c);
	c->fb_path = "/dev/fb0";
	c->mode = KDC_MODE_DITHER;
	c->budget_black = 0;        /* automatic, from the installed pulse length */
	c->budget_white = 0;
	memcpy(c->dose, dose, sizeof dose);
	c->retarget_pct = 100;
	c->settle_tol = 0.1;
	c->long_ratio = 3.0;
	c->long_short_max = 0.05;
	c->gray_dither = 0;
	c->max_bands = 4;
	c->min_scan_interval_us = 0;
	c->keep_power_ms = 1000;
	c->clean_on_open = 1;
	c->clean_on_close = 1;
	c->min_battery_pct = 25;
}

int kdc_config_load_doses(kdc_config_t *c, const char *path, char *err, size_t errlen)
{
	FILE *f = fopen(path, "r");
	if (!f) {
		snprintf(err, errlen, "%s: %s", path, strerror(errno));
		return -1;
	}
	char line[256];
	int install = 0, install_long = 0, row = 0, lineno = 0;
	uint8_t d[4][4];
	while (fgets(line, sizeof line, f)) {
		lineno++;
		char *p = line;
		while (*p == ' ' || *p == '\t') p++;
		if (*p == '#' || *p == '\n' || *p == '\0') continue;
		if (!strncmp(p, "install", 7)) {
			if (sscanf(p + 7, "%d %d", &install, &install_long) < 1) install = 0;
			continue;
		}
		int is_long = !strncmp(p, "dark_long_steps", 15) || !strncmp(p, "light_long_steps", 16);
		if (is_long || !strncmp(p, "dark_steps", 10) || !strncmp(p, "light_steps", 11)) {
			int dark = p[0] == 'd';
			double *dst = is_long ? (dark ? c->dark_long_steps : c->light_long_steps)
			                      : (dark ? c->dark_steps : c->light_steps), v[7];
			int skip = is_long ? (dark ? 15 : 16) : (dark ? 10 : 11);
			if (sscanf(p + skip, "%lf %lf %lf %lf %lf %lf %lf",
			           &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6]) != 7) {
				snprintf(err, errlen, "%s:%d: expected 7 step values (levels 0, .5, .. 3)", path, lineno);
				fclose(f);
				return -1;
			}
			for (int i = 0; i < 7; i++) {
				if (v[i] < 0 || v[i] > 3) {
					snprintf(err, errlen, "%s:%d: steps must be 0..3 levels", path, lineno);
					fclose(f);
					return -1;
				}
				dst[i] = v[i];
			}
			if (is_long) c->have_long_steps |= dark ? 1 : 2;
			else c->have_steps |= dark ? 1 : 2;
			continue;
		}
		if (!strncmp(p, "settle_tol", 10) || !strncmp(p, "rail_tol", 8)) {
			int rail = p[0] == 'r';
			double v;
			if (sscanf(p + (rail ? 8 : 10), "%lf", &v) != 1 || v <= 0 || v > 1) {
				snprintf(err, errlen, "%s:%d: expected '%s X' (levels, 0 < X <= 1)", path, lineno,
				         rail ? "rail_tol" : "settle_tol");
				fclose(f);
				return -1;
			}
			if (rail) c->rail_tol = v;
			else c->settle_tol = v;
			continue;
		}
		if (!strncmp(p, "long_ratio", 10) || !strncmp(p, "long_short_max", 14)) {
			int ratio = p[5] == 'r';
			double v;
			if (sscanf(p + (ratio ? 10 : 14), "%lf", &v) != 1 || v <= 0 || v > (ratio ? 16 : 3)) {
				snprintf(err, errlen, "%s:%d: expected '%s X' (%s)", path, lineno,
				         ratio ? "long_ratio" : "long_short_max", ratio ? "0 < X <= 16" : "levels, 0 < X <= 3");
				fclose(f);
				return -1;
			}
			if (ratio) c->long_ratio = v;
			else c->long_short_max = v;
			continue;
		}
		if (!strncmp(p, "route", 5) && (p[5] == ' ' || p[5] == '\t')) {
			char a, b;
			double v;
			const char *sh = "KDLW", *pa, *pb;
			if (sscanf(p + 5, " %c %c %lf", &a, &b, &v) != 3 || !(pa = strchr(sh, a)) ||
			    !(pb = strchr(sh, b)) || !a || !b || a == b || v < -1.5 || v > 1.5) {
				snprintf(err, errlen, "%s:%d: expected 'route O V BIAS' (shades K D L W, O != V, "
				         "BIAS -1.5..1.5 levels)", path, lineno);
				fclose(f);
				return -1;
			}
			c->route[pa - sh][pb - sh] = v;
			c->have_routes = 1;
			continue;
		}
		if (!strncmp(p, "dark", 4) || !strncmp(p, "light", 5)) {
			int dark = p[0] == 'd';
			double tau, pw;
			if (sscanf(p + (dark ? 4 : 5), "%lf %lf", &tau, &pw) != 2 ||
			    tau < 0.5 || tau > 500 || pw < 0.3 || pw > 4) {
				snprintf(err, errlen, "%s:%d: expected '%s TAU P' (TAU 0.5..500, P 0.3..4)",
				         path, lineno, dark ? "dark" : "light");
				fclose(f);
				return -1;
			}
			if (dark) { c->dark_tau = tau; c->dark_p = pw; }
			else { c->light_tau = tau; c->light_p = pw; }
			continue;
		}
		if (strchr("KDLW", *p) && (p[1] == ' ' || p[1] == '\t')) p++;   /* optional row label */
		int v[4];
		if (row >= 4 || sscanf(p, "%d %d %d %d", &v[0], &v[1], &v[2], &v[3]) != 4) {
			snprintf(err, errlen, "%s:%d: expected 4 numbers", path, lineno);
			fclose(f);
			return -1;
		}
		for (int i = 0; i < 4; i++) {
			if ((i == row && v[i] != 0) || (i != row && (v[i] < 1 || v[i] > 60))) {
				snprintf(err, errlen, "%s:%d: doses must be 1..60 off the diagonal, 0 on it", path, lineno);
				fclose(f);
				return -1;
			}
			d[row][i] = (uint8_t)v[i];
		}
		row++;
	}
	fclose(f);
	if (row != 4 || install < 1 || install > 8) {
		snprintf(err, errlen, "%s: need an 'install N' line (1..8) and 4 rows", path);
		return -1;
	}
	if (c->have_long_steps && (c->have_long_steps != 3 || c->have_steps != 3 || install_long <= install)) {
		snprintf(err, errlen, "%s: long steps need both long lines, the short step lines and 'install N L' (L > N)", path);
		return -1;
	}
	c->long_pulse_frames = c->have_long_steps ? install_long : 0;
	if (c->have_steps && c->have_steps != 3) {
		snprintf(err, errlen, "%s: 'dark_steps' and 'light_steps' go together", path);
		return -1;
	}
	if ((c->dark_tau > 0) != (c->light_tau > 0)) {
		snprintf(err, errlen, "%s: 'dark' and 'light' curves go together", path);
		return -1;
	}
	memcpy(c->dose, d, sizeof d);
	c->dose_pulse_frames = install;
	return 0;
}

int kdc_width(const kdc_t *k) { return k->w; }
int kdc_height(const kdc_t *k) { return k->h; }
const char *kdc_last_error(kdc_t *k) { return k->err; }
const uint8_t *kdc_sim_optical(kdc_t *k) { return k->dev.sim ? k->dev.opt8 : NULL; }
uint64_t kdc_sim_pulses(kdc_t *k) { return k->dev.sim_pulses; }
uint64_t kdc_sim_repaints(kdc_t *k) { return k->dev.sim_repaints; }
uint64_t kdc_sim_violations(kdc_t *k) { return k->dev.sim_violations; }

/* Lab126 enables a pixel pre-processing pass ("SW mitigation") at low battery
 * and low temperature, which would alter the command plane. Same thresholds
 * as is_SW_mitigation_needed(), with a margin, using the panel temperature. */
static int env_unsafe(kdc_t *k, char *why, size_t n)
{
	if (k->dev.sim)
		return 0;
	int temp = 25;
	if (k->warm_c)              /* the driver would report the override */
		temp = k->st.temperature_c;
	else if (kdc_dev_temperature(&k->dev, &temp) == 0)
		k->st.temperature_c = temp;     /* the drive times depend on it, too */
	int batt = k->cfg.min_battery_pct < 0 ? -1 : kdc_battery_pct();
	if (batt < 0)
		return 0;
	if (batt < k->cfg.min_battery_pct) {
		snprintf(why, n, "battery %d%% is below %d%%", batt, k->cfg.min_battery_pct);
		return 1;
	}
	if (temp <= 18 && batt <= 55) {
		snprintf(why, n, "battery %d%% at %d C is in the driver's mitigation range", batt, temp);
		return 1;
	}
	return 0;
}

static void update_pulse_frames(kdc_t *k)
{
	const int c = k->st.drive_temperature_c = k->warm_c ? k->warm_c : k->st.temperature_c;
	if (k->dev.sim) { k->st.pulse_frames = 3; return; }
	int idx = 0;
	for (int t = 0; t < k->wfm.temps; t++)
		if (c >= k->trt[t]) idx = t;
	k->st.pulse_frames = k->pulse.frames_per_temp[idx];
	k->piece_frames = k->piece_fpt[idx];
	k->du_frames = k->du_fpt[idx];
}

/* ---- clean sequence -------------------------------------------------- */

static void write_full(kdc_t *k, const uint8_t *img)
{
	for (int y = 0; y < k->h; y++) {
		uint8_t *dst = k->dev.fb + (size_t)y * k->dev.stride;
		const uint8_t *src = img + (size_t)y * k->w;
		if (k->dev.inverted)
			for (int x = 0; x < k->w; x++) dst[x] = (uint8_t)~src[x];
		else
			memcpy(dst, src, (size_t)k->w);
	}
}

static int submit_wait(kdc_t *k, int waveform, int full)
{
	uint32_t m;
	kdc_rect_t all = { 0, 0, k->w, k->h };
	if (kdc_dev_update(&k->dev, all, waveform, full, &m, NULL) < 0)
		return -1;
	return kdc_dev_wait(&k->dev, m);
}

/* Sync the EPDC working buffer to the estimated panel state without driving
 * (all values are HOLD under the pulse waveform), then GC16 to the targets. */
static int do_clean(kdc_t *k, int sync)
{
	if (sync) {
		kdc_plan_render(&k->plan, 1, k->scratch, k->w);
		write_full(k, k->scratch);
		if (submit_wait(k, WAVEFORM_MODE_DU4, 1) < 0)
			return -1;
	}
	kdc_plan_render(&k->plan, 0, k->scratch, k->w);
	write_full(k, k->scratch);
	if (submit_wait(k, WAVEFORM_MODE_GC16, 1) < 0)
		return -1;
	kdc_plan_reset(&k->plan, k->plan.prev);
	k->st.cleans++;
	return 0;
}

/* ---- display thread -------------------------------------------------- */

static void set_failed(kdc_t *k)
{
	pthread_mutex_lock(&k->mu);
	k->failed = 1;
	pthread_mutex_unlock(&k->mu);
}

static void ring_add(double *ring, int *i, int *n, double v)
{
	ring[*i] = v;
	*i = (*i + 1) % RING;
	if (*n < RING) (*n)++;
}

static double ring_avg(const double *ring, int n)
{
	double s = 0;
	for (int i = 0; i < n; i++) s += ring[i];
	return n ? s / n : 0;
}

/* Takes the mailbox frame into front. Caller holds k->mu. */
static int take_frame(kdc_t *k)
{
	if (!k->mail_fresh)
		return 0;
	int t = k->front; k->front = k->mail; k->mail = t;
	k->mail_fresh = 0;
	k->front_t = k->mail_t;
	memcpy(k->thread_dmg, k->dmg[k->front], (size_t)k->plan.ntiles);
	memset(k->dmg[k->front], 0, (size_t)k->plan.ntiles);
	return 1;
}

static void publish_stats(kdc_t *k)   /* caller holds mu */
{
	k->pub = k->st;
	k->pub.avg_scan_ms = ring_avg(k->scan_ms, k->scan_n);
	k->pub.avg_plan_ms = ring_avg(k->plan_ms, k->plan_n);
	k->pub.active_tiles = k->plan.n_active;
	for (int i = 0; i < 5; i++)
		k->pub.show_part_ms[i] = k->st.frames_shown ? k->part_sum[i] / (double)k->st.frames_shown : 0;
	k->pub.avg_done_wait_ms = k->done_waits ? k->done_wait_sum / (double)k->done_waits : 0;
	k->pub.avg_show_ms = k->st.frames_shown ? k->show_sum / (double)k->st.frames_shown : 0;
}

/* Waits for submitted scans to complete. MXCFB_WAIT_FOR_UPDATE_COMPLETE
 * blocks holding the fb core's fb_info lock, so it runs here; the display
 * thread does no fb ioctls while a scan is in flight. */
static void *waiter_thread(void *arg)
{
	kdc_t *k = arg;
	uint32_t m[KDC_MAX_BANDS];
	pthread_mutex_lock(&k->mu);
	for (;;) {
		while (!k->wait_n && !k->waiter_stop)
			pthread_cond_wait(&k->wcv, &k->mu);
		if (!k->wait_n)
			break;                      /* stop, nothing in flight */
		int n = k->wait_n;
		memcpy(m, k->wait_markers, sizeof m[0] * (size_t)n);
		pthread_mutex_unlock(&k->mu);
		for (int i = 0; i < n; i++)
			kdc_dev_wait(&k->dev, m[i]);
		pthread_mutex_lock(&k->mu);
		k->wait_n = 0;
		k->scan_done = 1;
		pthread_cond_broadcast(&k->wake);
	}
	pthread_mutex_unlock(&k->mu);
	return NULL;
}

/* ---- overlapped updates (KDC_MODE_STREAM) ----------------------------- */

#define EPDC_FRAME_MS 11.8          /* 85 Hz panel scan */
#define STREAM_MAX_LUTS 48          /* of 63; the driver recycles in batches */
#define STREAM_BEHIND_MS 100        /* further behind than this, overdue frames are merged */
#define STREAM_QUEUE_MS 150         /* PW5: queue without a repaint */
#define STREAM_CLEAR_MS 40          /* a full-screen update until accepted */

/* GC16 to the targets. Nothing may be in flight. The working buffer holds
 * the same 0x00/0xFF values as the fb throughout, so no sync pass is needed. */
#define STREAM_WARM_FROM_C 12       /* colder: untested */

static int stream_clean(kdc_t *k)
{
	kdc_stream_settle(&k->stream, k->sub_seq, k->dev.fb, k->dev.stride);
	/* A flash needs its full length. Nothing else is being driven now. */
	if (k->warm_c && kdc_dev_set_temperature(&k->dev, TEMP_USE_AMBIENT) < 0)
		return -1;
	int r = submit_wait(k, WAVEFORM_MODE_GC16, 1);
	if (k->warm_c && kdc_dev_set_temperature(&k->dev, k->warm_c) < 0)
		return -1;
	if (r < 0)
		return -1;
	k->st.cleans++;
	return 0;
}

static double step_drive_ms(const kdc_t *k, kdc_step_t kind)
{
	const int pulse = kind == KDC_STEP_PIECE || kind == KDC_STEP_MIDS;
	if (k->dev.sim)
		return kind == KDC_STEP_PUSH ? 2 * k->dev.sim_drive_ms : k->dev.sim_drive_ms / (pulse ? k->stream.pieces : 1);
	return (kind == KDC_STEP_PUSH ? k->du_frames : pulse ? k->piece_frames : k->st.pulse_frames) * EPDC_FRAME_MS;
}

/* How long frames are queued so that a repaint, from planning to its last
 * drive frame, fits in: both steps may have to wait for a submission. */
static double stream_ahead_ms(const kdc_t *k)
{
	if (!k->repaint) return k->queue ? STREAM_QUEUE_MS : 0;
	return step_drive_ms(k, KDC_STEP_ARM) + step_drive_ms(k, KDC_STEP_PUSH) +
	       (k->dev.sim ? 4 * k->dev.sim_submit_ms + 20 : 170);
}

/* Tracks submissions and completions. Both waits hold the fb core's lock,
 * which would stall the next submit, so a completion is only waited for once
 * it is due by the waveform's length; the wait then just confirms it. */
static void *stream_waiter(void *arg)
{
	kdc_t *k = arg;
	uint32_t m[KDC_MAX_BANDS];
	pthread_mutex_lock(&k->mu);
	for (;;) {
		if (k->acked_seq != k->sub_seq) {
			uint32_t q = k->acked_seq + 1;
			int n = k->steps[q & 63].n;
			memcpy(m, k->steps[q & 63].m, sizeof m);
			pthread_mutex_unlock(&k->mu);
			for (int i = 0; i < n; i++) kdc_dev_wait_submitted(&k->dev, m[i]);
			double t = now_ms();
			pthread_mutex_lock(&k->mu);
			k->acked_seq = q;
			k->steps[q & 63].due = t + step_drive_ms(k, (kdc_step_t)k->steps[q & 63].kind) +
			                       (k->dev.sim ? 0 : EPDC_FRAME_MS);
			ring_add(k->scan_ms, &k->scan_i, &k->scan_n, t - k->steps[q & 63].sent);
			if (k->steps[q & 63].frame_ms > 0) {
				double l = t - k->steps[q & 63].frame_t;
				k->st.frames_shown++;
				k->st.frames_late += l > k->steps[q & 63].frame_ms;
				k->show_sum += l;
				for (int i = 0; i < 4; i++) k->part_sum[i] += k->steps[q & 63].part[i];
				k->part_sum[4] += t - k->steps[q & 63].sent - k->steps[q & 63].part[3];
				if (l > k->st.max_show_ms) k->st.max_show_ms = l;
			}
			if (t - k->steps[q & 63].sent > k->worst_accept) k->worst_accept = t - k->steps[q & 63].sent;
			pthread_cond_broadcast(&k->wake);
		} else if (k->done_seq != k->acked_seq) {
			uint32_t q = k->done_seq + 1;
			double due = k->steps[q & 63].due;
			if (now_ms() < due) {
				struct timespec ts = { (time_t)(due / 1e3), 0 };
				ts.tv_nsec = (long)((due - 1e3 * (double)ts.tv_sec) * 1e6);
				pthread_cond_timedwait(&k->wcv, &k->mu, &ts);
				continue;               /* a new submission goes first */
			}
			int n = k->steps[q & 63].n;
			memcpy(m, k->steps[q & 63].m, sizeof m);
			pthread_mutex_unlock(&k->mu);
			double w = now_ms();
			for (int i = 0; i < n; i++) kdc_dev_wait(&k->dev, m[i]);
			w = now_ms() - w;
			pthread_mutex_lock(&k->mu);
			k->done_wait_sum += w;
			k->done_waits++;
			if (w > k->st.max_done_wait_ms) k->st.max_done_wait_ms = w;
			k->done_seq = q;
			k->inflight -= n;
			pthread_cond_broadcast(&k->wake);
		} else if (k->waiter_stop) {
			break;
		} else {
			pthread_cond_wait(&k->wcv, &k->mu);
		}
	}
	pthread_mutex_unlock(&k->mu);
	return NULL;
}

/* Copies and sends one planned step. The planner already counts these pixels
 * as flipped, so a failed ioctl is retried rather than dropped. */
static int stream_send(kdc_t *k, const kdc_rect_t *b, int n, kdc_step_t kind)
{
	const int pulse = kind == KDC_STEP_PIECE || kind == KDC_STEP_MIDS;
	const int wfm = pulse ? WAVEFORM_MODE_DU4
	              : kind == KDC_STEP_PUSH || k->cfg.stream_wfm == KDC_STREAM_DU ? WAVEFORM_MODE_DU : WAVEFORM_MODE_A2;
	uint32_t m[KDC_MAX_BANDS] = { 0 };
	kdc_stream_copy(&k->stream, k->dev.fb, k->dev.stride);
	double t = now_ms();
	for (int i = 0, fails = 0; i < n; ) {
		if (kdc_dev_update(&k->dev, b[i], wfm, 0, &m[i], NULL) == 0) {
			k->st.updates++;
			i++;
			continue;
		}
		int e = errno;
		k->st.submit_errors++;
		if (++fails >= 50) {
			set_err(k, "stopped: update ioctl keeps failing: %s%s", strerror(e),
			        e == EPERM ? " (EPDC paused or blanked?)" : "");
			for (int j = 0; j < i; j++) kdc_dev_wait(&k->dev, m[j]);
			return -1;
		}
		struct timespec ts = { 0, 20 * 1000000L };
		nanosleep(&ts, NULL);
	}
	k->st.scans++;
	k->st.piece_scans += (uint64_t)pulse;
	k->st.repaints += kind == KDC_STEP_PUSH;
	double sent = now_ms();
	pthread_mutex_lock(&k->mu);
	uint32_t q = k->sub_seq + 1;
	k->steps[q & 63].part[0] = k->plan_from - k->open_t;
	k->steps[q & 63].part[1] = k->plan_to - k->plan_from;
	k->steps[q & 63].part[2] = t - k->plan_to;
	k->steps[q & 63].part[3] = sent - t;
	k->st.steps_rest += kind != KDC_STEP_PUSH && kind != KDC_STEP_ARM && k->open_ms <= 0;
	memcpy(k->steps[q & 63].m, m, sizeof m);
	k->steps[q & 63].n = n;
	k->steps[q & 63].kind = kind;
	k->steps[q & 63].sent = t;
	k->steps[q & 63].frame_t = k->open_t;
	k->steps[q & 63].frame_ms = kind == KDC_STEP_PUSH ? 0 : k->open_ms;
	if (kind != KDC_STEP_PUSH) k->open_ms = 0;
	k->sub_seq = q;
	k->inflight += n;
	if (k->inflight > k->st.max_inflight) k->st.max_inflight = k->inflight;
	pthread_cond_signal(&k->wcv);
	pthread_mutex_unlock(&k->mu);
	return 0;
}

/* Pieces shorten trails, but each one costs an update, and updates of much of
 * the screen are slow: the gaps between pieces would then outweigh the gain.
 * So pieces are for small motion only. Pixels left partway when the motion
 * grows are finished by extra steps in between (MIDS). */
static kdc_step_t stream_kind(const kdc_t *k, kdc_step_t last)
{
	const kdc_stream_t *s = &k->stream;
	if (s->pieces == 1)
		return KDC_STEP_WHOLE;
	/* A piece must outlast the submission wait (see kdc_dev_wait_submitted):
	 * below 3 frames (hot panel) stay with whole flips. */
	int piece_ok = k->dev.sim || k->piece_frames >= 3;
	if (piece_ok && kdc_stream_work(s) * 4 <= s->ntiles)
		return KDC_STEP_PIECE;
	return s->n_mid && last != KDC_STEP_MIDS ? KDC_STEP_MIDS : KDC_STEP_WHOLE;
}

static double stream_drive_ms(const kdc_t *k)
{
	return k->dev.sim ? k->dev.sim_drive_ms : k->st.pulse_frames * EPDC_FRAME_MS;
}

/* Replaying video on a PC: both this and the lead work best around 170 ms for
 * the 21-frame change at 13 C. */
static double stream_hold_ms(const kdc_t *k)
{
	return k->cfg.stream_hold_ms >= 0 ? k->cfg.stream_hold_ms : 0.68 * stream_drive_ms(k);
}

double kdc_lead_ms(kdc_t *k, double frame_ms)
{
	if (k->cfg.mode != KDC_MODE_STREAM) return 0;
	pthread_mutex_lock(&k->mu);
	double ahead = stream_ahead_ms(k);
	if (!k->cfg.stream_hold_ms) {
		pthread_mutex_unlock(&k->mu);
		return ahead;
	}
	double hold = stream_hold_ms(k), lead = 0.68 * stream_drive_ms(k);
	pthread_mutex_unlock(&k->mu);
	/* The filter decides when the last frame before the change leaves the
	 * window: hold rounded up to frames, minus that one. */
	if (hold > frame_ms && frame_ms > 0) lead += (ceil((hold - 8) / frame_ms) - 1) * frame_ms;
	return lead + ahead;
}

/* Waits for a frame, a completion or a request; not beyond t (ms) if t > 0. */
static void stream_wait(kdc_t *k, double t)
{
	if (t <= 0) {
		pthread_cond_wait(&k->wake, &k->mu);
		return;
	}
	struct timespec ts = { (time_t)(t / 1e3), 0 };
	ts.tv_nsec = (long)((t - 1e3 * (double)ts.tv_sec) * 1e6);
	pthread_cond_timedwait(&k->wake, &k->mu, &ts);
}

/* Frames became current: m of them, the newest one is what is shown next. */
static void count_frames(kdc_t *k, unsigned m, int skip)
{
	const kdc_stream_t *s = &k->stream;
	if (!m) return;                     /* also if there is no queue at all */
	double t = s->past_t[s->past_new], prev = s->past_t[(s->past_new + s->nslots - 1) % s->nslots];
	int waiting = k->open_ms > 0;
	k->open_ms = 0;
	if (skip) {
		k->st.frames_due -= (uint64_t)waiting;
		return;
	}
	k->st.frames_due += m;
	k->st.frames_merged += m - 1 + (unsigned)waiting;
	k->st.frames_blocked += (unsigned)waiting;
	if (!s->changed) {
		k->st.frames_same++;
		return;
	}
	k->open_t = t;
	k->open_ms = t - prev > 1 && t - prev < 1000 ? t - prev : 1000;
}

/*
 * Display loop for overlapped updates. One step is planned ahead while the
 * driver merges the previous one (that is the bottleneck, not the drive), and
 * goes out as soon as the driver is ready. Pixels still being driven wait in
 * the planner and are retried whenever a step completes or a frame arrives.
 */
static void *stream_thread(void *arg)
{
	kdc_t *k = arg;
	kdc_rect_t b[KDC_MAX_BANDS];
	int n = 0, planned = 0, unsafe = 0;
	kdc_step_t kind = KDC_STEP_WHOLE;
	uint32_t plan_done = 0;             /* done_seq the last plan saw */
	int release = 0;                    /* no newer frame came: stop holding back */
	uint32_t arm_step = 0;              /* step of the last ARM, then of its PUSH */
	int owed = 0;                       /* a PUSH went out before the current frame */
	double repaint_t = now_ms();        /* when the last repaint began */
	enum { NONE, CLEAN, SEND, PLAN } what;

	for (;;) {
		pthread_mutex_lock(&k->mu);
		for (;;) {
			int running = k->sub_seq != k->done_seq;
			int retry = k->stream.n_ready || (k->stream.n_want && k->done_seq != plan_done);
			/* Before a clean or the end, changes under way are finished
			 * (no new frames): GC16 must start from settled pixels. */
			int drain = k->stop || k->clean_req || unsafe;
			int held = k->stream.held;
			int queued = k->stream.ahead_n;
			double t = now_ms(), wake_t = 0;    /* wake_t: next thing due by the clock */
			double held_until = held ? k->stream.past_t[k->stream.past_new] + stream_hold_ms(k) + 1 : 0;
			release = held && (drain || (!k->mail_fresh && !queued && t >= held_until));
			if (queued) wake_t = kdc_stream_next(&k->stream);
			else if (held) wake_t = held_until;
			/* Waiting pixels go out with the next queued frame if that is
			 * near: a step of their own would keep the driver busy past it,
			 * and the frame after that would find no room. */
			if (queued && !drain && !owed && wake_t - t < STREAM_CLEAR_MS) retry = 0;
			/* On stop or skip the queue is dropped except for its last frame. */
			int skip = queued && !k->mail_fresh && (k->stop || k->skip_req);
			int due = queued && (skip || t >= wake_t);
			if (!queued && !k->mail_fresh) k->skip_req = 0;
			/* An armed pixel can't flip, so the push goes out in any case. */
			int push = k->stream.armed && (int32_t)(k->done_seq - arm_step) >= 0;
			int arm = 0;
			if (k->repaint && !drain && !k->stream.armed && k->stream.n_dirty &&
			    (int32_t)(k->done_seq - arm_step) >= 0) {
				double at = repaint_t + k->cfg.stream_repaint_ms / (double)KDC_STREAM_PHASES;
				arm = t >= at;
				if (wake_t <= 0 || at < wake_t) wake_t = at;
			}
			what = NONE;
			if (k->stop && (k->failed || (!planned && !k->stream.n_want && !held && !queued && !k->stream.armed))) {
				if (!running) break;
			} else if (k->failed) {
				/* Keep consuming frames so producers never block. */
				take_frame(k);
				k->clean_req = 0;
				planned = 0;
			} else if (planned) {
				if (k->acked_seq == k->sub_seq && k->inflight + n <= STREAM_MAX_LUTS &&
				    k->sub_seq - k->done_seq < KDC_STREAM_MAX_STEPS)
					what = SEND;
			} else if (drain) {
				if (retry || held || push || due) what = PLAN;
				else if (!running && !k->stream.n_want && !k->stream.armed) what = CLEAN;
			} else if (k->mail_fresh || retry || release || due || push || arm) {
				what = PLAN;
			}
			if (what != NONE) break;
			if (!running && !planned && !k->clean_req && !k->mail_fresh &&
			    ((!held && !queued && !k->stream.armed) || k->failed)) {
				k->idle = 1;
				publish_stats(k);
				pthread_cond_broadcast(&k->idle_cv);
			}
			stream_wait(k, planned || k->failed ? 0 : wake_t);
		}
		k->idle = 0;
		k->plan.n_active = k->stream.n_want;
		publish_stats(k);
		if (what == NONE) {                 /* stopping, nothing running */
			pthread_mutex_unlock(&k->mu);
			return NULL;
		}
		int drain = k->stop || k->clean_req || unsafe;
		int fresh = what == CLEAN || (what == PLAN && !drain) ? take_frame(k) : 0;
		uint32_t step = k->sub_seq + 1, done = k->done_seq;
		if (what == CLEAN) k->clean_req = 0;
		int skip = k->stop || k->skip_req;
		double hold = k->cfg.stream_hold_ms ? stream_hold_ms(k) : 0, ahead = stream_ahead_ms(k);
		pthread_mutex_unlock(&k->mu);

		if (what == PLAN || (what == CLEAN && fresh)) {
			double t0 = now_ms();
			if (fresh && k->is_bits[k->front])
				kdc_stream_push_bits(&k->stream, k->bits[k->front], k->thread_dmg, k->front_t + ahead);
			else if (fresh && k->stream.past)
				kdc_stream_push(&k->stream, k->buf[k->front], k->thread_dmg, k->front_t + ahead);
			else if (fresh)
				kdc_stream_take(&k->stream, k->buf[k->front], k->thread_dmg);
			unsigned moved = k->stream.moved;
			int queued_only = k->stream.ahead_n && !skip && ahead > 0 && t0 < kdc_stream_next(&k->stream);
			if (k->stream.ahead_n) {
				/* Overdue frames go one at a time, each with its own update:
				 * the driver is a little faster than the video and catches up. */
				double upto = skip ? 1e300 : ahead > 0 ? t0 : k->front_t, next = kdc_stream_next(&k->stream);
				if (!drain && ahead > 0 && next <= t0 && t0 - next < STREAM_BEHIND_MS)
					upto = owed ? next - 1 : next;
				kdc_stream_advance(&k->stream, upto, hold);
			}
			pthread_mutex_lock(&k->mu);
			count_frames(k, k->stream.moved - moved, skip);
			pthread_mutex_unlock(&k->mu);
			if ((release && !fresh) || what == CLEAN)
				kdc_stream_release(&k->stream);
			n = 0;
			if (k->stream.armed) {
				if ((int32_t)(done - arm_step) >= 0) {
					arm_step = step;
					n = kdc_stream_step(&k->stream, step, done, kind = KDC_STEP_PUSH, b, k->cfg.max_bands);
				}
			} else if (k->repaint && !drain && k->stream.n_dirty && (int32_t)(done - arm_step) >= 0 && t0 >= repaint_t + k->cfg.stream_repaint_ms / (double)KDC_STREAM_PHASES) {
				repaint_t = t0;
				n = kdc_stream_step(&k->stream, step, done, kind = KDC_STEP_ARM, b, k->cfg.max_bands);
				if (k->stream.armed) arm_step = step;
			}
			/* Same as for retries above: a frame that was only queued now
			 * is no reason for a step shortly before the next one is due. */
			int wait = !n && !owed && queued_only && !drain && k->stream.ahead_n &&
			           kdc_stream_next(&k->stream) - now_ms() < STREAM_CLEAR_MS;
			if (!n && !wait) {
				kind = stream_kind(k, kind);
				n = kdc_stream_step(&k->stream, step, done, kind, b, k->cfg.max_bands);
			}
			owed = n > 0 && kind == KDC_STEP_PUSH && k->open_ms > 0;
			planned = n > 0;
			k->plan_from = t0;
			k->plan_to = now_ms();
			if (!wait) plan_done = done;
			k->st.frames_in += (uint64_t)fresh;
			ring_add(k->plan_ms, &k->plan_i, &k->plan_n, now_ms() - t0);
		}
		if (what == CLEAN) {
			planned = 0;
			if (stream_clean(k) < 0) {
				set_err(k, "clean failed: %s", strerror(errno));
				set_failed(k);
			} else if (unsafe) {
				set_failed(k);
			}
		}
		if (what != SEND)
			continue;

		double t = now_ms();
		if (t - (k->last_env_check.tv_sec * 1e3 + k->last_env_check.tv_nsec / 1e6) > 30000) {
			char why[128];
			clock_gettime(CLOCK_MONOTONIC, &k->last_env_check);
			if (env_unsafe(k, why, sizeof why)) {
				set_err(k, "stopped: %s", why);
				unsafe = 1;             /* let the panel finish, clean, stop */
				continue;
			}
			pthread_mutex_lock(&k->mu);
			update_pulse_frames(k);
			pthread_mutex_unlock(&k->mu);
		}
		if (k->cfg.min_scan_interval_us > 0) {
			double wait = k->last_submit.tv_sec * 1e3 + k->last_submit.tv_nsec / 1e6 +
			              k->cfg.min_scan_interval_us / 1e3 - t;
			if (wait > 0) {
				struct timespec ts = { (time_t)(wait / 1e3), 0 };
				ts.tv_nsec = (long)((wait - 1e3 * (double)ts.tv_sec) * 1e6);
				nanosleep(&ts, NULL);
			}
		}
		clock_gettime(CLOCK_MONOTONIC, &k->last_submit);
		planned = 0;
		if (stream_send(k, b, n, kind) < 0)
			set_failed(k);
	}
}

/* Pulses that add up to one stock A2 change: 9 drive frames at 25 C. */
static int stream_pieces(int install) { return (9 + install / 2) / install; }

/* The repaint relies on two transitions of the stock waveform. Checks them for
 * every temperature: 0 -> 1 must not drive at all in the slot of the whole
 * flips, 1 -> 0 must drive, and only black, in the DU slot. */
static int probe_repaint(kdc_t *k, const uint8_t *f, size_t len, int slot, int du)
{
	for (int t = 0; t < k->wfm.temps; t++) {
		int b, w;
		uint64_t nf;
		size_t off;
		if (kdc_wfm_drive_split(f, len, &k->wfm, slot, t, 0, 1, &b, &w) < 0 || b || w ||
		    kdc_wfm_drive_split(f, len, &k->wfm, du, t, 1, 0, &b, &w) < 0 || !b || w ||
		    kdc_wfm_phase(f, len, &k->wfm, du, t, &nf, &off) < 0 || nf < 4 || nf > 255)
			return 0;
		k->du_fpt[t] = (uint8_t)nf;
	}
	return 1;
}

/* The same for the PW5. It has no per-pixel pulses (DU4 has no waveform there),
 * and its waveform has another format. */
static int probe_stream_pw5(kdc_t *k)
{
	const int mode = k->cfg.stream_wfm == KDC_STREAM_DU ? WAVEFORM_MODE_DU : WAVEFORM_MODE_A2;
	char err[300];
	kdc_wfm5_info_t w;
	uint8_t *f;
	size_t len;
	if (k->cfg.stream_split) {
		set_err(k, "split changes are not available on the PW5");
		return KDC_ERR_NO_PULSE;
	}
	if (mode == WAVEFORM_MODE_DU && k->dev.inverted) {
		set_err(k, "DU changes are not available in the PW5's night mode; use A2");
		return KDC_ERR_ARG;     /* the driver picks one of two others */
	}
	if (kdc_dev_pw5_waveform(&f, &len, err, sizeof err) < 0) {
		set_err(k, "loaded waveform: %s", err);
		return KDC_ERR_IO;
	}
	int bad = kdc_wfm5_parse(f, len, &w, err, sizeof err);
	free(f);
	if (bad) {
		set_err(k, "loaded waveform: %s", err);
		return KDC_ERR_IO;
	}
	for (int t = 0; t < w.temps; t++) {
		if (w.frames[t][mode] < 4) {
			set_err(k, "unexpected length of waveform mode %d", mode);
			return KDC_ERR_NO_PULSE;
		}
		k->pulse.frames_per_temp[t] = w.frames[t][mode];
	}
	memcpy(k->trt, w.trt, (size_t)w.temps);
	k->wfm.temps = w.temps;
	k->wfm.trt = k->trt;
	k->st.stream_pieces = 1;
	/* An update takes about 20 ms there, whatever its size: at 30 fps there is
	 * time for one per frame. */
	k->cfg.max_bands = 1;
	/* Knowing when the next frame is due keeps leftover pixels from holding up
	 * the driver then, as with the repaint on the PW4 (see stream_thread). */
	k->queue = k->cfg.stream_repaint_ms > 0;
	k->pulse.slot = k->slot = k->st.pulse_slot = mode;
	/* Looks possible (see docs/pw5-port.md), but isn't written yet. */
	if (k->cfg.stream_repaint_ms > 0 && k->cfg.verbose)
		fprintf(stderr, "kdc: no black repaint on the PW5 yet\n");
	return KDC_OK;
}

/* Finds the slot the chosen stock waveform resolves to and its drive times,
 * and refuses if a kdc pulse waveform sits in that slot. */
static int probe_stream(kdc_t *k)
{
	const int wfm = k->cfg.stream_wfm == KDC_STREAM_DU ? WAVEFORM_MODE_DU : WAVEFORM_MODE_A2;
	const kdc_rect_t px = { 0, 0, 1, 1 };   /* unchanged pixel, PARTIAL: no drive */
	uint32_t m;
	int slot = -1, du4 = -1, du = -1;
	if (kdc_dev_update(&k->dev, px, wfm, 0, &m, &slot) < 0 || kdc_dev_wait(&k->dev, m) < 0 ||
	    kdc_dev_update(&k->dev, px, WAVEFORM_MODE_DU4, 0, &m, &du4) < 0 || kdc_dev_wait(&k->dev, m) < 0 ||
	    (k->cfg.stream_repaint_ms > 0 &&
	     (kdc_dev_update(&k->dev, px, WAVEFORM_MODE_DU, 0, &m, &du) < 0 || kdc_dev_wait(&k->dev, m) < 0))) {
		set_err(k, "probe update failed: %s", strerror(errno));
		return KDC_ERR_IO;
	}
	uint8_t *f;
	size_t len;
	char err[128];
	if (kdc_read_file(WFM_PROC, &f, &len) < 0) {
		set_err(k, "cannot read %s: %s", WFM_PROC, strerror(errno));
		return KDC_ERR_IO;
	}
	int r = KDC_ERR_NO_PULSE;
	kdc_pulse_info_t pi;
	if (kdc_wfm_parse(f, len, &k->wfm, err, sizeof err) < 0) {
		set_err(k, "loaded waveform: %s", err);
	} else if (slot <= 0 || slot >= k->wfm.modes || k->wfm.temps > KDC_PULSE_MAX_TEMPS) {
		set_err(k, "no usable %s waveform (slot %d)", wfm == WAVEFORM_MODE_DU ? "DU" : "A2", slot);
	} else if (kdc_wfm_find_pulse(f, len, du4, &pi) == 1 && (slot == du4 || slot == pi.long_slot)) {
		set_err(k, "slot %d holds a kdc pulse waveform; run scripts/kdc-pulse.sh restore", slot);
	} else if (k->cfg.stream_split && (kdc_wfm_find_pulse(f, len, du4, &pi) != 1 || pi.frames < 2 || pi.frames > 4)) {
		set_err(k, "split changes need the pulse waveform; run scripts/kdc-pulse.sh install 2 (or 3)");
	} else {
		r = KDC_OK;
		for (int t = 0; t < k->wfm.temps && r == KDC_OK; t++) {
			uint64_t nf;
			size_t off;
			if (kdc_wfm_phase(f, len, &k->wfm, slot, t, &nf, &off) < 0 || nf < 4 || nf > 255) {
				set_err(k, "unexpected waveform length in slot %d", slot);
				r = KDC_ERR_NO_PULSE;
			} else {
				k->pulse.frames_per_temp[t] = (uint8_t)nf;
			}
		}
		memcpy(k->trt, k->wfm.trt, (size_t)k->wfm.temps);
		k->wfm.trt = k->trt;
		if (k->cfg.stream_split) {
			k->st.stream_pieces = stream_pieces(pi.frames);
			for (int t = 0; t < k->wfm.temps; t++)
				k->piece_fpt[t] = (uint8_t)(pi.frames_per_temp[t] + 1);
		}
		k->pulse.slot = k->slot = k->st.pulse_slot = slot;
		if (r == KDC_OK && k->cfg.stream_repaint_ms > 0) {
			k->repaint = du > 0 && du < k->wfm.modes && probe_repaint(k, f, len, slot, du);
			if (!k->repaint && k->cfg.verbose)
				fprintf(stderr, "kdc: no black repaint: the stock waveform has no black-only push\n");
		}
	}
	free(f);
	return r;
}

/*
 * Display loop. While scan N runs on the panel, the thread waits for either
 * the scan to finish or a new frame; a new frame is ingested and scan N+1
 * planned right away, overlapping the panel. When scan N completes, the
 * planned scan is copied and submitted at once. One ingest and one build per
 * scan; a frame arriving mid-scan is planned immediately (no stutter).
 */
static void *display_thread(void *arg)
{
	kdc_t *k = arg;
	int inflight = 0, planned = 0, n = 0, fails = 0;
	double submit_t = 0;
	kdc_rect_t bands[KDC_MAX_BANDS];
	int band_long[KDC_MAX_BANDS] = { 0 };
	uint32_t markers[KDC_MAX_BANDS];

	for (;;) {
		pthread_mutex_lock(&k->mu);
		for (;;) {
			if (inflight && k->scan_done) {
				inflight = 0;
				ring_add(k->scan_ms, &k->scan_i, &k->scan_n, now_ms() - submit_t);
			}
			if (k->stop)
				break;
			if (inflight) {
				if (k->mail_fresh && !planned)
					break;              /* plan the next scan now */
			} else if (k->clean_req || k->mail_fresh || planned ||
			           (k->plan.n_active && !k->failed)) {
				break;
			} else {
				k->idle = 1;
				publish_stats(k);
				pthread_cond_broadcast(&k->idle_cv);
			}
			pthread_cond_wait(&k->wake, &k->mu);
		}
		k->idle = 0;
		publish_stats(k);
		if (k->stop) {
			/* Finish the scan in flight before the caller touches the fb. */
			while (inflight && !k->scan_done)
				pthread_cond_wait(&k->wake, &k->mu);
			pthread_mutex_unlock(&k->mu);
			break;
		}
		int have_frame = planned ? 0 : take_frame(k);
		int clean = 0;
		if (!inflight) {
			clean = k->clean_req;
			k->clean_req = 0;
		}
		pthread_mutex_unlock(&k->mu);

		double t0 = now_ms();
		if (have_frame) {
			kdc_plan_ingest(&k->plan, k->buf[k->front], k->thread_dmg);
			k->st.frames_in++;
		}

		if (!inflight) {
			/* Periodic environment check: ioctls, so only between scans. */
			if (t0 - (k->last_env_check.tv_sec * 1e3 + k->last_env_check.tv_nsec / 1e6) > 30000) {
				char why[128];
				clock_gettime(CLOCK_MONOTONIC, &k->last_env_check);
				if (env_unsafe(k, why, sizeof why) && !k->failed) {
					set_err(k, "stopped: %s", why);
					do_clean(k, 1);
					set_failed(k);
				}
				update_pulse_frames(k);
			}
			if (k->failed) {
				/* Keep consuming frames so producers never block; drive nothing. */
				planned = 0;
				continue;
			}
			if (clean) {
				planned = 0;
				if (do_clean(k, 1) < 0) {
					set_err(k, "clean failed: %s", strerror(errno));
					set_failed(k);
				}
				continue;
			}
		}

		if (!planned) {
			n = kdc_plan_build(&k->plan, bands, band_long, k->cfg.max_bands);
			planned = 1;
			ring_add(k->plan_ms, &k->plan_i, &k->plan_n, now_ms() - t0);
		}
		if (inflight)
			continue;                   /* submit when the panel is done */

		kdc_plan_copy(&k->plan, k->dev.fb, k->dev.stride);
		planned = 0;
		if (!n)
			continue;

		if (k->cfg.min_scan_interval_us > 0) {
			struct timespec now;
			clock_gettime(CLOCK_MONOTONIC, &now);
			long long el = (now.tv_sec - k->last_submit.tv_sec) * 1000000LL +
			               (now.tv_nsec - k->last_submit.tv_nsec) / 1000;
			if (el < k->cfg.min_scan_interval_us) {
				long long us = k->cfg.min_scan_interval_us - el;
				struct timespec ts = { (time_t)(us / 1000000), (long)(us % 1000000) * 1000 };
				nanosleep(&ts, NULL);
			}
		}
		clock_gettime(CLOCK_MONOTONIC, &k->last_submit);
		submit_t = now_ms();
		int ok = 1, sent = 0;
		/* One waveform per scan. The driver merges touching pending updates
		 * and turns differing waveforms into WAVEFORM_MODE_AUTO, which would
		 * draw the command plane as an image with a stock waveform. The dual
		 * slot also does short pulses, so a scan with any long pulse goes out
		 * entirely with it. */
		int scan_long = 0;
		for (int i = 0; i < n; i++) scan_long |= band_long[i];
		for (int i = 0; i < n; i++) {
			int wfm = scan_long ? WAVEFORM_MODE_DU : WAVEFORM_MODE_DU4;
			if (kdc_dev_update(&k->dev, bands[i], wfm, 1, &markers[sent], NULL) < 0) {
				ok = 0;
				break;
			}
			sent++;
			k->st.updates++;
			if (scan_long) k->st.long_updates++;
		}
		if (ok) {
			kdc_plan_commit(&k->plan);
			k->st.scans++;
			fails = 0;
			pthread_mutex_lock(&k->mu);
			memcpy(k->wait_markers, markers, sizeof markers[0] * (size_t)sent);
			k->wait_n = sent;
			k->scan_done = 0;
			inflight = 1;
			pthread_cond_signal(&k->wcv);
			pthread_mutex_unlock(&k->mu);
		} else {
			/* Not committed: the pixels are planned again next scan. */
			k->st.submit_errors++;
			int e = errno;
			for (int i = 0; i < sent; i++) kdc_dev_wait(&k->dev, markers[i]);
			if (++fails >= 50) {
				set_err(k, "stopped: update ioctl keeps failing: %s%s", strerror(e),
				        e == EPERM ? " (EPDC paused or blanked?)" : "");
				set_failed(k);
			} else {
				struct timespec ts = { 0, 20 * 1000000L };
				nanosleep(&ts, NULL);
			}
		}
	}
	return NULL;
}

/* ---- public API ------------------------------------------------------ */

static int probe_pulse(kdc_t *k)
{
	/* A 1x1 partial update of an unchanged pixel drives nothing under any
	 * waveform; the driver writes back the slot DU4 resolves to. */
	uint32_t m;
	int resolved = -1;
	if (kdc_dev_update(&k->dev, (kdc_rect_t){ 0, 0, 1, 1 }, WAVEFORM_MODE_DU4, 0, &m, &resolved) < 0) {
		set_err(k, "probe update failed: %s", strerror(errno));
		return KDC_ERR_IO;
	}
	kdc_dev_wait(&k->dev, m);
	k->slot = resolved;
	k->st.pulse_slot = resolved;
	k->du_slot = -1;
	if (kdc_dev_update(&k->dev, (kdc_rect_t){ 0, 0, 1, 1 }, WAVEFORM_MODE_DU, 0, &m, &k->du_slot) == 0)
		kdc_dev_wait(&k->dev, m);

	uint8_t *f;
	size_t len;
	if (kdc_read_file(WFM_PROC, &f, &len) < 0) {
		set_err(k, "cannot read %s: %s", WFM_PROC, strerror(errno));
		return KDC_ERR_IO;
	}
	char err[128];
	int r = KDC_OK;
	if (kdc_wfm_parse(f, len, &k->wfm, err, sizeof err) < 0) {
		set_err(k, "loaded waveform: %s", err);
		r = KDC_ERR_NO_PULSE;
	} else if (kdc_wfm_find_pulse(f, len, resolved, &k->pulse) != 1) {
		set_err(k, "pulse waveform not installed in slot %d (DU4); run scripts/kdc-pulse.sh install", resolved);
		r = KDC_ERR_NO_PULSE;
	} else {
		memcpy(k->trt, k->wfm.trt, (size_t)k->wfm.temps);
		k->wfm.trt = k->trt;
	}
	free(f);
	return r;
}

int kdc_open(kdc_t **out, const kdc_config_t *cfg)
{
	*out = NULL;
	kdc_t *k = calloc(1, sizeof *k);
	if (!k) return KDC_ERR_NOMEM;
	k->cfg = *cfg;
	if (k->cfg.budget_black > 60 || k->cfg.budget_white > 60 ||
	    (k->cfg.mode != KDC_MODE_DITHER && k->cfg.mode != KDC_MODE_GRAY4 &&
	     k->cfg.mode != KDC_MODE_STREAM)) {
		free(k);
		return KDC_ERR_ARG;
	}
	for (int a = 0; a < 4; a++)
		for (int b = 0; b < 4; b++)
			if (a != b && (k->cfg.dose[a][b] < 1 || k->cfg.dose[a][b] > 60)) {
				free(k);
				return KDC_ERR_ARG;
			}
	pthread_mutex_init(&k->mu, NULL);
	pthread_cond_init(&k->idle_cv, NULL);
	pthread_condattr_t ca;              /* the stream waiter uses timed waits */
	pthread_condattr_init(&ca);
	pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
	pthread_cond_init(&k->wcv, &ca);
	pthread_cond_init(&k->wake, &ca);
	pthread_condattr_destroy(&ca);
	*out = k;   /* so kdc_last_error works on failure; freed by kdc_close */

	char err[200];
	if (kdc_dev_open(&k->dev, cfg, err, sizeof err) < 0) {
		set_err(k, "%s", err);
		return strstr(err, "bpp") ? KDC_ERR_FORMAT : KDC_ERR_IO;
	}
	k->w = k->dev.w;
	k->h = k->dev.h;

	/* Ends an override that a crash left behind, so that this reads the panel. */
	int warm = k->cfg.mode == KDC_MODE_STREAM && k->cfg.stream_warm_c > 0 &&
	           kdc_dev_set_temperature(&k->dev, TEMP_USE_AMBIENT) == 0;
	char why[128];
	if (env_unsafe(k, why, sizeof why)) {
		set_err(k, "refusing to start: %s (set min_battery_pct = -1 to override)", why);
		return KDC_ERR_BATTERY;
	}
	const int stream = k->cfg.mode == KDC_MODE_STREAM;
	if (stream && !(k->cfg.stream_tone >= 0 && k->cfg.stream_tone <= 3)) {
		set_err(k, "stream_tone must be 0 to 3");
		return KDC_ERR_ARG;
	}
	if (!stream && k->dev.hw == KDC_HW_PW5) {
		set_err(k, "the PW5 only has the overlapped mode (KDC_MODE_STREAM) so far");
		return KDC_ERR_NO_PULSE;
	}
	if (!k->dev.sim) {
		int r = !stream ? probe_pulse(k) : k->dev.hw == KDC_HW_PW5 ? probe_stream_pw5(k) : probe_stream(k);
		if (r) return r;
	} else {
		k->slot = k->st.pulse_slot = WAVEFORM_MODE_DU4;
		kdc_dev_temperature(&k->dev, &k->st.temperature_c);
	}
	if (warm && k->st.temperature_c >= STREAM_WARM_FROM_C && k->st.temperature_c < k->cfg.stream_warm_c)
		k->warm_c = k->cfg.stream_warm_c;   /* stream_clean() below switches it on */
	update_pulse_frames(k);
	clock_gettime(CLOCK_MONOTONIC, &k->last_env_check);

	if (stream) {
		if (!k->cfg.stream_split) k->st.stream_pieces = 1;
		else if (k->dev.sim) k->st.stream_pieces = stream_pieces(k->cfg.sim_install > 0 ? k->cfg.sim_install : 3);
		k->dev.sim_pieces = k->st.stream_pieces;
		if (k->dev.sim) k->repaint = k->cfg.stream_repaint_ms > 0;
		if (kdc_stream_init(&k->stream, k->w, k->h, k->dev.inverted, k->st.stream_pieces) < 0 ||
		    ((k->cfg.stream_hold_ms || k->repaint || k->queue) &&
		     kdc_stream_ahead(&k->stream, k->repaint || k->queue ? KDC_STREAM_AHEAD : 0) < 0)) {
			set_err(k, "out of memory");
			return KDC_ERR_NOMEM;
		}
		kdc_stream_dither(&k->stream, k->cfg.stream_fine_dither, k->cfg.stream_tone);
		/* The mailbox tracks damage per tile; no per-pixel plan is needed. */
		k->plan.w = k->w;
		k->plan.h = k->h;
		k->plan.tcols = k->stream.tcols;
		k->plan.trows = k->stream.trows;
		k->plan.ntiles = k->stream.ntiles;
		goto buffers;
	}

	/* Match drive to the installed pulse length (kdc-pulse.sh install N). */
	int ref = k->dev.sim ? 3 : k->pulse.frames;
	if (ref < 1) ref = 3;
	k->st.pulse_frames_ref = ref;
	if (k->cfg.dose_pulse_frames && k->cfg.dose_pulse_frames != ref) {
		set_err(k, "dose table is calibrated for 'install %d' but 'install %d' is loaded",
		        k->cfg.dose_pulse_frames, ref);
		return KDC_ERR_ARG;
	}
	if (k->cfg.dose_pulse_frames) {
		/* Calibrated: the panel is much slower toward black than toward
		 * white under short pulses, so use the measured full swings. */
		if (!k->cfg.budget_black) k->cfg.budget_black = k->cfg.dose[3][0];
		if (!k->cfg.budget_white) k->cfg.budget_white = k->cfg.dose[0][3];
	} else {
		int auto_budget = (18 + ref / 2) / ref;
		if (!k->cfg.budget_black) k->cfg.budget_black = (uint8_t)auto_budget;
		if (!k->cfg.budget_white) k->cfg.budget_white = (uint8_t)auto_budget;
	}
	k->st.budget_black = k->cfg.budget_black;
	k->st.budget_white = k->cfg.budget_white;

	kdc_plan_cfg_t pc;
	memset(&pc, 0, sizeof pc);
	if (k->cfg.mode == KDC_MODE_DITHER) {
		pc.levels = 2;
		pc.dose[1][0] = k->cfg.budget_black;   /* white -> black */
		pc.dose[0][1] = k->cfg.budget_white;
	} else {
		pc.levels = 4;
		/* Doses are pulses of the installed length: calibrate them with
		 * kdc-cal for the install setting in use. */
		memcpy(pc.dose, k->cfg.dose, sizeof pc.dose);
	}
	if (k->cfg.have_steps == 3 || (k->cfg.dark_tau > 0 && k->cfg.light_tau > 0)) {
		pc.model = 1;
		if (k->cfg.have_steps == 3)
			kdc_model_tables_steps(k->cfg.dark_steps, k->cfg.light_steps, pc.next_dark, pc.next_light);
		else
			kdc_model_tables(k->cfg.dark_tau, k->cfg.dark_p, k->cfg.light_tau, k->cfg.light_p,
			                 pc.next_dark, pc.next_light);
		double tol = k->cfg.settle_tol > 0 ? k->cfg.settle_tol : 0.1;
		pc.tol = (uint16_t)(tol / 3.0 * KDC_LV_MAX + 0.5);
		double rtol = k->cfg.rail_tol > 0 ? k->cfg.rail_tol : tol / 3;
		pc.rail_tol = (uint16_t)(rtol / 3.0 * KDC_LV_MAX + 0.5);
		k->st.model = 1;
		if (k->cfg.have_routes && pc.levels == 4) {
			pc.history = 1;
			for (int o = 0; o < 4; o++)
				for (int v = 0; v < 4; v++)
					pc.route[o][v] = (int16_t)lround(k->cfg.route[o][v] / 3.0 * KDC_LV_MAX);
			k->st.history = 1;
		}
	}
	pc.retarget_pct = k->cfg.retarget_pct ? k->cfg.retarget_pct : 100;
	pc.gray_dither = k->cfg.gray_dither;
	pc.cmd_black = k->dev.inverted ? 0xFF : 0x00;
	pc.cmd_white = k->dev.inverted ? 0x00 : 0xFF;
	pc.cmd_hold = CMD_HOLD;
	if (k->cfg.have_long_steps == 3) {
		if (!pc.model) {
			set_err(k, "long pulse steps need the state model (dark_steps/light_steps)");
			return KDC_ERR_ARG;
		}
		if (!k->dev.sim) {
			if (k->pulse.long_slot <= 0 || k->du_slot != k->pulse.long_slot) {
				set_err(k, "calibration uses long pulses but the dual waveform is not installed "
				        "(kdc-pulse.sh install %d %d)", ref, k->cfg.long_pulse_frames);
				return KDC_ERR_NO_PULSE;
			}
			if (k->cfg.long_pulse_frames && k->cfg.long_pulse_frames != k->pulse.long_frames) {
				set_err(k, "long steps are calibrated for long pulses of %d frames but %d are installed",
				        k->cfg.long_pulse_frames, k->pulse.long_frames);
				return KDC_ERR_ARG;
			}
		}
		pc.dual = 1;
		kdc_model_tables_steps(k->cfg.dark_long_steps, k->cfg.light_long_steps,
		                       pc.next_dark_long, pc.next_light_long);
		/* Codes: short 1 / 14, long 0 / 15 (inverted in night mode). */
		pc.cmd_black = k->dev.inverted ? 0xEE : 0x11;
		pc.cmd_white = k->dev.inverted ? 0x11 : 0xEE;
		pc.cmd_black_long = k->dev.inverted ? 0xFF : 0x00;
		pc.cmd_white_long = k->dev.inverted ? 0x00 : 0xFF;
		double r = k->cfg.long_ratio > 0 ? k->cfg.long_ratio : 3.0;
		pc.long_ratio_x16 = (uint16_t)(r * 16 + 0.5);
		double gm = k->cfg.long_short_max > 0 ? k->cfg.long_short_max : 0.05;
		pc.long_short_max = (uint16_t)(gm / 3.0 * KDC_LV_MAX + 0.5);
		k->st.dual = 1;
	}
	if (kdc_plan_init(&k->plan, k->w, k->h, &pc) < 0) {
		set_err(k, "out of memory");
		return KDC_ERR_NOMEM;
	}
	if (pc.model && k->dev.sim) {
		/* The simulated panel follows the same curves: tests then check the
		 * control logic exactly. */
		k->dev.sim_next_dark = k->plan.cfg.next_dark;
		k->dev.sim_next_light = k->plan.cfg.next_light;
		if (pc.dual) {
			k->dev.sim_next_dark_long = k->plan.cfg.next_dark_long;
			k->dev.sim_next_light_long = k->plan.cfg.next_light_long;
		}
	}
buffers:;
	size_t n = (size_t)k->w * k->h;
	for (int i = 0; i < 3; i++) {
		k->buf[i] = malloc(n);
		k->dmg[i] = calloc(1, (size_t)k->plan.ntiles);
		if (!k->buf[i] || !k->dmg[i]) { set_err(k, "out of memory"); return KDC_ERR_NOMEM; }
		memset(k->buf[i], 0xFF, n);
	}
	k->thread_dmg = calloc(1, (size_t)k->plan.ntiles);
	k->scratch = malloc(n);
	if (!k->thread_dmg || !k->scratch) { set_err(k, "out of memory"); return KDC_ERR_NOMEM; }
	k->back = 0; k->mail = 1; k->front = 2; k->latest = 2;

	kdc_dev_set_pwrdown(&k->dev, k->cfg.keep_power_ms);

	/* Reference: white screen, model = white. */
	if (!stream)
		kdc_plan_reset(&k->plan, k->buf[2]);
	/* Stream mode needs the refresh: the working buffer must hold what the
	 * planner thinks it holds, or updates would touch pixels in flight. */
	if (stream ? stream_clean(k) < 0 : k->cfg.clean_on_open && do_clean(k, 0) < 0) {
		set_err(k, "initial GC16 refresh failed: %s", strerror(errno));
		return KDC_ERR_IO;
	}
	k->pub = k->st;   /* valid stats before the thread's first snapshot */
	if (pthread_create(&k->waiter, NULL, stream ? stream_waiter : waiter_thread, k)) {
		set_err(k, "pthread_create failed");
		return KDC_ERR_NOMEM;
	}
	k->waiter_started = 1;
	if (pthread_create(&k->thread, NULL, stream ? stream_thread : display_thread, k)) {
		set_err(k, "pthread_create failed");
		return KDC_ERR_NOMEM;
	}
	k->thread_started = 1;
	if (k->cfg.verbose && stream)
		fprintf(stderr, "kdc: %dx%d, overlapped %s updates, slot %d, %d frames per change at %d C (panel %d C)\n",
		        k->w, k->h, k->cfg.stream_wfm == KDC_STREAM_DU ? "DU" : "A2",
		        k->slot, k->st.pulse_frames, k->st.drive_temperature_c, k->st.temperature_c);
	else if (k->cfg.verbose)
		fprintf(stderr, "kdc: %dx%d stride %d%s, pulse slot %d, %d frames/scan at %d C\n",
		        k->w, k->h, k->dev.stride, k->dev.inverted ? " (inverted)" : "",
		        k->slot, k->st.pulse_frames, k->st.temperature_c);
	return KDC_OK;
}

void kdc_close(kdc_t *k)
{
	if (!k) return;
	if (k->thread_started) {
		pthread_mutex_lock(&k->mu);
		k->stop = 1;
		pthread_cond_signal(&k->wake);
		pthread_mutex_unlock(&k->mu);
		pthread_join(k->thread, NULL);   /* returns after its last scan completed */
		/* Leave the working buffer and the panel consistent for whatever
		 * draws next (the Kindle UI computes partial updates from it). */
		if (k->cfg.clean_on_close && !k->failed) {
			if (k->cfg.mode == KDC_MODE_STREAM) stream_clean(k);
			else do_clean(k, 1);
		}
	}
	if (k->waiter_started) {
		pthread_mutex_lock(&k->mu);
		k->waiter_stop = 1;
		pthread_cond_signal(&k->wcv);
		pthread_mutex_unlock(&k->mu);
		pthread_join(k->waiter, NULL);
	}
	if (k->warm_c)
		kdc_dev_set_temperature(&k->dev, TEMP_USE_AMBIENT);
	if (k->dev.map || k->dev.sim)
		kdc_dev_restore_pwrdown(&k->dev);
	kdc_plan_free(&k->plan);
	kdc_stream_free(&k->stream);
	kdc_dev_close(&k->dev);
	for (int i = 0; i < 3; i++) { free(k->buf[i]); free(k->bits[i]); free(k->dmg[i]); }
	free(k->thread_dmg);
	free(k->scratch);
	pthread_cond_destroy(&k->wake);
	pthread_cond_destroy(&k->idle_cv);
	pthread_cond_destroy(&k->wcv);
	pthread_mutex_destroy(&k->mu);
	free(k);
}

uint8_t *kdc_frame_begin(kdc_t *k, int keep)
{
	k->is_bits[k->back] = 0;
	if (keep && k->latest != k->back)
		memcpy(k->buf[k->back], k->buf[k->latest], (size_t)k->w * k->h);
	return k->buf[k->back];
}

int kdc_rows_begin(kdc_t *k, const kdc_rect_t *r, int video_range)
{
	const int b = k->back;
	if (!k->stream.past || r->x < 0 || r->y < 0 || r->w <= 0 || r->h <= 0 ||
	    r->x + r->w > k->w || r->y + r->h > k->h)
		return KDC_ERR_ARG;
	if (!k->bits[b] && !(k->bits[b] = calloc((size_t)k->plan.ntiles, sizeof *k->bits[b])))
		return KDC_ERR_NOMEM;
	k->is_bits[b] = 1;
	k->rows = *r;
	k->rows_video = video_range;
	/* Tiles the area only partly fills: rows above and below it are white. */
	kdc_stream_white(&k->stream, k->bits[b], r->y, r->x, r->w);
	kdc_stream_white(&k->stream, k->bits[b], r->y + r->h - 1, r->x, r->w);
	return KDC_OK;
}

void kdc_rows_put(kdc_t *k, int y, int n, const uint8_t *a, const uint8_t *b, const uint8_t *weight)
{
	const kdc_rect_t *r = &k->rows;
	if (n > 0 && y >= r->y && y + n <= r->y + r->h)
		kdc_stream_mix(&k->stream, k->bits[k->back], y, n, r->x, r->w, a, b, weight, k->rows_video);
}

int kdc_frame_publish(kdc_t *k, const kdc_rect_t *damage, int ndamage)
{
	return kdc_frame_publish_late(k, damage, ndamage, 0);
}

double kdc_slack_ms(kdc_t *k)
{
	if (k->cfg.mode != KDC_MODE_STREAM) return 0;
	pthread_mutex_lock(&k->mu);
	double r = stream_ahead_ms(k) / 3;
	pthread_mutex_unlock(&k->mu);
	return r;
}

#define PUBLISH_EARLY_MS 50.0       /* more is taken for a mistake */

int kdc_frame_publish_late(kdc_t *k, const kdc_rect_t *damage, int ndamage, double late_ms)
{
	int tc = k->plan.tcols, tr = k->plan.trows;
	uint8_t *d = k->dmg[k->back];
	if (!damage || ndamage <= 0) {
		memset(d, 1, (size_t)k->plan.ntiles);
	} else {
		for (int i = 0; i < ndamage; i++) {
			kdc_rect_t r = damage[i];
			if (r.x < 0) { r.w += r.x; r.x = 0; }
			if (r.y < 0) { r.h += r.y; r.y = 0; }
			if (r.x + r.w > k->w) r.w = k->w - r.x;
			if (r.y + r.h > k->h) r.h = k->h - r.y;
			if (r.w <= 0 || r.h <= 0) continue;
			int c0 = r.x / KDC_TILE, c1 = (r.x + r.w - 1) / KDC_TILE;
			int r0 = r.y / KDC_TILE, r1 = (r.y + r.h - 1) / KDC_TILE;
			for (int ty = r0; ty <= r1 && ty < tr; ty++)
				memset(d + ty * tc + c0, 1, (size_t)(c1 - c0 + 1));
		}
	}
	pthread_mutex_lock(&k->mu);
	if (k->mail_fresh) {
		k->frames_dropped++;
		const uint8_t *old = k->dmg[k->mail];
		for (int i = 0; i < k->plan.ntiles; i++) d[i] |= old[i];
	}
	int t = k->back; k->back = k->mail; k->mail = t;
	memset(k->dmg[k->back], 0, (size_t)k->plan.ntiles);
	k->mail_fresh = 1;
	/* The queue is sorted by time: never before the previous frame. */
	double ahead = k->cfg.mode == KDC_MODE_STREAM ? stream_ahead_ms(k) : 0, prev = k->mail_t;
	k->mail_t = now_ms() - (ahead <= 0 ? 0 : late_ms < -PUBLISH_EARLY_MS ? -PUBLISH_EARLY_MS : late_ms < ahead ? late_ms : ahead);
	if (k->mail_t < prev) k->mail_t = prev;
	k->latest = k->mail;
	int failed = k->failed;
	pthread_cond_signal(&k->wake);
	pthread_mutex_unlock(&k->mu);
	return failed ? KDC_ERR_STOPPED : KDC_OK;
}

int kdc_frame_pending(kdc_t *k)
{
	pthread_mutex_lock(&k->mu);
	int r = k->mail_fresh;
	pthread_mutex_unlock(&k->mu);
	return r;
}

void kdc_busy(kdc_t *k, double *busy_ms, double *worst_ms, int *updates)
{
	pthread_mutex_lock(&k->mu);
	*busy_ms = k->acked_seq != k->sub_seq ? now_ms() - k->steps[k->sub_seq & 63].sent : 0;
	*worst_ms = k->worst_accept;
	*updates = k->inflight;
	k->worst_accept = 0;
	pthread_mutex_unlock(&k->mu);
}

void kdc_skip(kdc_t *k)
{
	pthread_mutex_lock(&k->mu);
	k->skip_req = 1;
	pthread_cond_signal(&k->wake);
	pthread_mutex_unlock(&k->mu);
}

int kdc_clean(kdc_t *k)
{
	pthread_mutex_lock(&k->mu);
	k->clean_req = 1;
	int failed = k->failed;
	pthread_cond_signal(&k->wake);
	pthread_mutex_unlock(&k->mu);
	return failed ? KDC_ERR_STOPPED : KDC_OK;
}

int kdc_flush(kdc_t *k, int timeout_ms)
{
	struct timespec dl;
	clock_gettime(CLOCK_REALTIME, &dl);
	if (timeout_ms >= 0) {
		dl.tv_sec += timeout_ms / 1000;
		dl.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
		if (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }
	}
	int r = 0;
	pthread_mutex_lock(&k->mu);
	/* idle is only set while the thread sleeps with nothing left to drive. */
	while (!(k->idle && !k->mail_fresh && !k->clean_req)) {
		if (timeout_ms < 0) {
			pthread_cond_wait(&k->idle_cv, &k->mu);
		} else if (pthread_cond_timedwait(&k->idle_cv, &k->mu, &dl) == ETIMEDOUT) {
			r = 1;
			break;
		}
	}
	pthread_mutex_unlock(&k->mu);
	return r;
}

void kdc_get_stats(kdc_t *k, kdc_stats_t *s)
{
	pthread_mutex_lock(&k->mu);
	*s = k->thread_started ? k->pub : k->st;
	s->frames_dropped = k->frames_dropped;
	pthread_mutex_unlock(&k->mu);
}
