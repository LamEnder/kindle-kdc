/*
 * kdc - fast display updates for Kindle e-ink (Paperwhite 4 and 5).
 *
 * The app draws 8-bit grayscale frames. A display thread turns each frame
 * into per-pixel targets and drives only the pixels that have to change:
 *
 * - KDC_MODE_STREAM, the overlapped mode, for video: black and white with the
 *   Kindle's own waveform. New updates start while earlier ones still run.
 *   Nothing to install.
 * - KDC_MODE_DITHER and KDC_MODE_GRAY4, the pulse modes, PW4 only: a few EPDC
 *   frames at a time with a custom "pulse" waveform, installed with
 *   scripts/kdc-pulse.sh.
 *
 * kdc_config_default() selects KDC_MODE_DITHER. See README.md for the design
 * and the safety notes.
 *
 * Thread safety: kdc_frame_begin/kdc_frame_publish are for one producer
 * thread. The other calls may come from any thread.
 */
#ifndef KDC_H
#define KDC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct kdc kdc_t;

typedef struct {
	int x, y, w, h;
} kdc_rect_t;

typedef enum {
	KDC_MODE_DITHER = 0, /* 1-bit ordered dither, pulse budgets (InkBoy "dithered") */
	KDC_MODE_GRAY4 = 1,  /* 4 shades by partial doses (InkBoy "grayscale") */
	KDC_MODE_STREAM = 2, /* 1-bit ordered dither, overlapped stock-waveform updates:
	                      * the highest frame rate. Needs the STOCK waveform. */
} kdc_mode_t;

typedef enum {
	KDC_STREAM_A2 = 0,   /* shortest change (10 frames at 25 C) */
	KDC_STREAM_DU = 1,   /* about twice as long, deeper black */
} kdc_stream_wfm_t;

typedef struct {
	const char *fb_path;        /* "/dev/fb0" */
	kdc_mode_t mode;
	kdc_stream_wfm_t stream_wfm; /* KDC_MODE_STREAM only */
	/* KDC_MODE_STREAM: while little of the screen changes, make each change of
	 * short pulses so pixels can turn back partway (shorter trails). Needs
	 * the pulse waveform, kdc-pulse.sh install 2 (5 pieces, the
	 * shortest trail by eye) or 3 (3 pieces).
	 * Large changes still use whole stock flips. Not for video: pixels that
	 * turn back partway get no full push and leave marks. */
	int stream_split;
	/* KDC_MODE_STREAM, for video: a change only counts once it has lasted
	 * this many ms (0 = off, < 0 = matched to the waveform). Briefer ones are
	 * skipped; shown, they would leave slivers behind. Publish frames early
	 * by kdc_lead_ms() to make up for the delay. */
	int stream_hold_ms;
	/* KDC_MODE_STREAM, for video: evens out black areas, which otherwise keep
	 * pale outlines of earlier shapes, at most this often (ms, 0 = off), a
	 * quarter of the pixels at a time so that it doesn't show. Needs
	 * about a second of look-ahead: frames are shown that much later, which
	 * kdc_lead_ms() includes, so that only pixels that stay black are used.
	 * Adds a little black-only drive. Left out if the stock waveform has no
	 * suitable transition. On the PW5 there is no repaint yet; this only makes
	 * frames queue, which keeps the driver free for the next one. */
	int stream_repaint_ms;
	int stream_fine_dither;     /* KDC_MODE_STREAM: 1 = blue noise dots, no visible grid */
	/* KDC_MODE_STREAM: tone curve, exponent 1 to 3 (0 or 1 = off). Video values
	 * aren't linear in light but the share of white dots is, so without a
	 * curve midtones come out too bright. 2.2 would be the full correction;
	 * 1.25 looked best for video on a PW4 (1.5 in a still picture, but too dark
	 * in motion). Costs nothing per frame. */
	double stream_tone;
	/* KDC_MODE_STREAM, for video: overrides the controller's temperature
	 * compensation, which makes drives longer as the panel temperature drops.
	 * From 12 C to below this, black/white changes are driven as at this
	 * temperature (0 = off). Shorter drives smear less, but the ink may not
	 * finish: tested at 21 C (0.14 s) on a PW4 at 14 C. Uses the driver's global temperature override, so white
	 * flashes and kdc_close() go back to the measured temperature. */
	int stream_warm_c;

	/* KDC_MODE_DITHER: scans a pixel is driven after it changes, 1..60.
	 * 0 (default) = automatic: 18 reference-temperature frames of drive,
	 * divided by the installed pulse length (install 3 -> 6, 2 -> 9, 1 -> 18). */
	uint8_t budget_black, budget_white;

	/* KDC_MODE_GRAY4: pulses per transition, [from][to], 0=black .. 3=white,
	 * for the installed pulse length (calibrate with kdc-cal). The default is
	 * InkBoy's table, a starting point only. */
	uint8_t dose[4][4];
	uint8_t retarget_pct;       /* dose scale when a pixel changes target mid-way */
	/* State model (preferred when calibrated): measured response curves, in
	 * levels 0 (K) .. 3 (W), n = pulses of the installed length:
	 *   dark(n)  = 3 exp(-(n/dark_tau)^dark_p)        from white
	 *   light(n) = 3 (1 - exp(-(n/light_tau)^light_p)) from black
	 * Every pixel tracks an estimated level; it is pulsed only while a pulse
	 * brings it closer to its target. Set by kdc_config_load_doses ("dark",
	 * "light" lines). 0 = off (dose counting). Applies to both modes. */
	double dark_tau, dark_p, light_tau, light_p;
	/* Alternative, preferred when set: per-level pulse steps (levels moved by
	 * one pulse) at levels 0, 0.5, ..., 3, linearly interpolated; fitted
	 * jointly to all calibration ladders ("dark_steps"/"light_steps" lines). */
	double dark_steps[7], light_steps[7];
	int have_steps;
	/* Dual pulses ("install N L": long pulses in the DU slot). Per-level steps
	 * of one LONG pulse ("dark_long_steps"/"light_long_steps" lines). When set,
	 * the planner may pick a long pulse where it beats long_ratio short ones
	 * (default 3; a long scan costs ~4 short scans). Needs the state model. */
	double dark_long_steps[7], light_long_steps[7];
	int have_long_steps;
	int long_pulse_frames;      /* L of "install N L" the steps were calibrated for */
	double long_ratio;          /* "long_ratio X" in a .doses file */
	double long_short_max;      /* levels; long only where a short pulse gains less (0.05);
	                             * "long_short_max X". 3 = anywhere a long pulse wins
	                             * (video: fewer scans per change) */
	double settle_tol;          /* levels; stop driving when this close (0.1);
	                             * "settle_tol X" */
	double rail_tol;            /* same for black and white targets; 0 = settle_tol / 3
	                             * (overdrive). "rail_tol X". Video presets loosen
	                             * both: far fewer scans per change. */
	/* History compensation (KDC_MODE_GRAY4 with the state model): a pixel
	 * that left shade o for shade v and is sent back to o comes back wrong by
	 * a repeatable amount (it has a history). route[o][v], in levels, is
	 * added to its estimated level at that moment, scaled by how far it had
	 * got toward v: negative = it comes back too dark, so drive it lighter.
	 * "route O V BIAS" lines (shades K D L W); tools/cal/route_fit.py fits
	 * them from transition-test photos. have_routes = any set. */
	double route[4][4];
	int have_routes;

	int dose_pulse_frames;      /* install setting dose[] was calibrated for
	                             * (kdc-pulse.sh install N); 0 = uncalibrated.
	                             * kdc_open refuses a mismatch. When it matches,
	                             * automatic dither budgets use dose[W][K] and
	                             * dose[K][W]. */
	int gray_dither;            /* ordered dither between the 4 shades */

	int max_bands;              /* update rectangles per scan, 1..8 */
	int min_scan_interval_us;   /* 0 = as fast as the panel allows */
	int keep_power_ms;          /* EPDC power-down delay during the session */
	int clean_on_open;          /* full GC16 refresh to establish a reference */
	int clean_on_close;
	int min_battery_pct;        /* refuse below this (Lab126 SW-mitigation guard) */
	int verbose;

	/* Host testing: no /dev/fb0, a simulated panel instead. */
	int sim;
	int sim_width, sim_height;
	int sim_install;            /* KDC_MODE_STREAM split: N of "install N" (3) */
	double sim_submit_ms, sim_drive_ms; /* KDC_MODE_STREAM panel timing */
	int sim_temperature_c;      /* 0 = 25 */
} kdc_config_t;

typedef struct {
	uint64_t scans;             /* pulse updates submitted (one per scan) */
	uint64_t updates;           /* ioctl updates (bands) submitted */
	uint64_t frames_in;         /* frames ingested by the display thread */
	uint64_t frames_dropped;    /* published but replaced before ingest */
	uint64_t cleans;
	uint64_t submit_errors;
	double avg_scan_ms;         /* submit -> complete, last 64 scans */
	double avg_plan_ms;         /* ingest + build, last 64 scans */
	int active_tiles;
	int pulse_slot;             /* waveform slot that DU4 requests resolve to */
	int pulse_frames;           /* drive frames per scan at current temperature */
	int pulse_frames_ref;       /* installed pulse length (frames at ~25 C) */
	int budget_black, budget_white; /* effective dither budgets (dose counting) */
	int model;                  /* 1 = state model with response curves */
	int dual;                   /* 1 = long pulses in use */
	int history;                /* 1 = route (history) corrections in use */
	uint64_t long_updates;      /* updates sent with the long slot */
	int temperature_c;          /* measured */
	int drive_temperature_c;    /* what the drive is chosen for, see stream_warm_c */
	uint64_t repaints;          /* KDC_MODE_STREAM: black repaints, quarters */
	int stream_pieces;          /* KDC_MODE_STREAM: pulses per split change, 1 = no split */
	uint64_t piece_scans;       /* KDC_MODE_STREAM: scans made of pieces */
	int max_inflight;           /* KDC_MODE_STREAM: most updates running at once;
	                             * avg_scan_ms is then submit -> accepted */
	/* KDC_MODE_STREAM with stream_hold_ms: what became of the frames whose
	 * time came (the rest of a queue dropped by stop or skip isn't counted).
	 * due = shown + same + merged, plus at most one still waiting. */
	uint64_t frames_due;
	uint64_t frames_shown;      /* got an update of their own */
	uint64_t frames_same;       /* changed no pixel after the hold filter */
	uint64_t frames_merged;     /* overtaken: went out with a later frame */
	uint64_t frames_late;       /* of the shown: only after the next was due */
	double avg_show_ms, max_show_ms; /* due -> the panel starts changing */
	uint64_t frames_blocked;    /* of the merged: planned, but every changed pixel
	                             * was still being driven; the others came due
	                             * together, as the loop was busy */
	uint64_t steps_rest;        /* steps with no frame of their own: left-over pixels */
	/* avg_show_ms in parts: until planning starts, planning, waiting for the
	 * driver (and copying), the update call, until the driver accepted it */
	double show_part_ms[5];
	double avg_done_wait_ms, max_done_wait_ms; /* completion waits; they block the update call */
} kdc_stats_t;

enum {
	KDC_OK = 0,
	KDC_ERR_IO = -1,            /* framebuffer open/mmap/ioctl failed */
	KDC_ERR_FORMAT = -2,        /* framebuffer is not 8 bpp grayscale */
	KDC_ERR_NO_PULSE = -3,      /* pulse waveform not installed */
	KDC_ERR_BATTERY = -4,       /* battery/temperature would trigger Lab126 mitigation */
	KDC_ERR_ARG = -5,
	KDC_ERR_NOMEM = -6,
	KDC_ERR_STOPPED = -7,       /* controller hit a fatal error, see kdc_last_error */
};

void kdc_config_default(kdc_config_t *c);

/* Loads a dose file (see presets/): an "install N" line and a 4x4 matrix,
 * rows = from K D L W, columns = to K D L W, diagonal 0. Sets dose[] and
 * dose_pulse_frames. Returns 0, or -1 with a message in err. */
int kdc_config_load_doses(kdc_config_t *c, const char *path, char *err, size_t errlen);

/* Opens the framebuffer, checks that the pulse waveform is installed, does
 * the reference refresh and starts the display thread. Returns KDC_OK or a
 * KDC_ERR_*. On failure *out may still be set so kdc_last_error() can explain;
 * always pass it to kdc_close(). */
int kdc_open(kdc_t **out, const kdc_config_t *c);
void kdc_close(kdc_t *k);
/* For crash handlers (async-signal-safe): ends stream_warm_c's override. */
void kdc_crash_restore(void);

int kdc_width(const kdc_t *k);
int kdc_height(const kdc_t *k);

/* Buffer to draw the next frame into (width*height bytes, stride = width,
 * 0 = black, 255 = white). With keep != 0 it starts as a copy of the last
 * published frame; otherwise its content is undefined. */
uint8_t *kdc_frame_begin(kdc_t *k, int keep);

/* Draws the next frame row by row instead, for scaled video (KDC_MODE_STREAM
 * with a hold filter or repaint only; anything else returns KDC_ERR_ARG, use
 * kdc_frame_begin then). The last step of a bilinear scaler and the dither are
 * done together, without a full gray frame in between.
 * r is the area to draw. kdc_rows_put sets rows y..y+n-1 of it, all blends of
 * the same two lines of r->w gray pixels: (a * (256 - weight[i]) +
 * b * weight[i] + 128) >> 8. More rows per call are cheaper than single ones.
 * With video_range the levels are 16..235. Once all rows are set,
 * kdc_frame_publish(_late) with damage r shows the frame. Pixels outside r come
 * out white where they share a 32x32 tile with it. Afterwards kdc_frame_begin
 * with keep has no such frame to start from. */
int kdc_rows_begin(kdc_t *k, const kdc_rect_t *r, int video_range);
void kdc_rows_put(kdc_t *k, int y, int n, const uint8_t *a, const uint8_t *b, const uint8_t *weight);

/* Hands the frame to the display thread. damage lists the changed areas
 * (NULL/0 = whole frame). Never blocks: an unconsumed older frame is
 * replaced and its damage is merged. */
int kdc_frame_publish(kdc_t *k, const kdc_rect_t *damage, int ndamage);

/* The same for a frame that comes late_ms after its time. If frames are queued
 * (overlapped mode with the repaint) it is still shown when it should have
 * been, as long as it is less late than the queue is long. Producers should
 * accept up to kdc_slack_ms (0 = no queue): the later frames come, the less
 * the repaint knows about what follows. Negative = early, up to 50 ms. Evenly
 * spaced frames matter: two that come due together share one update. */
int kdc_frame_publish_late(kdc_t *k, const kdc_rect_t *damage, int ndamage, double late_ms);
double kdc_slack_ms(kdc_t *k);

/* 1 while a published frame has not been taken by the display thread yet.
 * Producers that are CPU-bound (e.g. video on the PW4's single core) can skip
 * preparing frames while this is set instead of preparing frames that would
 * only be replaced. */
int kdc_frame_pending(kdc_t *k);

/* For diagnosing dropped frames (KDC_MODE_STREAM): how long the driver has
 * been working on the newest update so far (0 = accepted), the longest it took
 * for one since the last call, and how many updates are running. */
void kdc_busy(kdc_t *k, double *busy_ms, double *worst_ms, int *updates);

/* Shows the newest frame at once instead of when it is due (stream_repaint_ms),
 * dropping the ones queued before it. For pausing. */
void kdc_skip(kdc_t *k);

/* Full GC16 refresh of the current targets (removes accumulated ghosting).
 * Asynchronous; the display thread runs it before the next scan. */
int kdc_clean(kdc_t *k);

/* Waits until every pixel has received its full drive. timeout_ms < 0 waits
 * forever. Returns 0, or 1 on timeout. */
int kdc_flush(kdc_t *k, int timeout_ms);

/* How long before its due time a frame should be published so that changes are
 * about half done when due (KDC_MODE_STREAM with stream_hold_ms, else 0).
 * frame_ms = time between frames. Follows the panel temperature. */
double kdc_lead_ms(kdc_t *k, double frame_ms);

void kdc_get_stats(kdc_t *k, kdc_stats_t *s);
const char *kdc_last_error(kdc_t *k);

/* Simulator only: estimated reflectance per pixel, 0..255 (NULL on device). */
const uint8_t *kdc_sim_optical(kdc_t *k);
/* Simulator only: pixels repainted black (stream_repaint_ms). */
uint64_t kdc_sim_repaints(kdc_t *k);
/* Simulator only: total pixel-pulses the simulated panel received. */
uint64_t kdc_sim_pulses(kdc_t *k);
/* Simulator only, KDC_MODE_STREAM: pixels re-driven while in flight, plus
 * framebuffer writes under a running submission. Must stay 0. */
uint64_t kdc_sim_violations(kdc_t *k);

#ifdef __cplusplus
}
#endif
#endif
