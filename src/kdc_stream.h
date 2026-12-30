/*
 * Planner for overlapped black/white updates (KDC_MODE_STREAM).
 *
 * The EPDC runs up to 63 updates at once, each on its own LUT. A PARTIAL
 * update only claims pixels whose value changes, so a new update can go out
 * while earlier ones still run, as long as it leaves their pixels alone.
 * The planner guarantees that: a flipped pixel is marked busy and cannot flip
 * again until the step (update) that flipped it has completed.
 * A pixel whose target changed meanwhile stays pending and flips afterwards.
 *
 * A whole flip runs one complete stock black<->white waveform between plain
 * 0x00 and 0xFF.
 *
 * With pieces > 1 a change can also be made of that many short pulses (the kdc
 * pulse waveform), so a pixel can turn back partway instead of finishing
 * first. The planner then tracks each pixel's level, 0 (black) .. pieces
 * (white), and moves it one level per step. The pulse waveform drives black
 * for codes 0/1 and white for 14/15 whatever the old value, but a PARTIAL
 * update skips unchanged values, so the codes alternate along a change. They
 * depend on level and direction such that a settled pixel always holds plain
 * 0x00/0xFF, from where a whole flip is valid again.
 *
 * Black repaint: whole flips leave black slightly uneven, with pale outlines
 * where shapes ended. Two steps even it out with stock waveforms: ARM writes
 * 0x11 over black pixels (0x00 -> 0x11 drives nothing), PUSH takes them back to
 * 0x00 with DU, which only drives black. Armed pixels cannot flip in between.
 * Doing a whole area at once shows as a pulse, so each ARM takes one pixel of
 * every 2x2 block and four of them make a complete repaint.
 */
#ifndef KDC_STREAM_H
#define KDC_STREAM_H

#include <stdint.h>
#include "kdc.h"
#include "kdc_plan.h"

#define KDC_STREAM_MAX_STEPS 48   /* steps in flight; must stay below 64 */

#define KDC_STREAM_PAST 8         /* frames the hold filter can look back */
#define KDC_STREAM_PHASES 4
#define KDC_STREAM_AHEAD 48       /* frames that can wait for their time */

typedef enum {
	KDC_STEP_WHOLE,             /* settled pixels only, stock waveform */
	KDC_STEP_PIECE,             /* any pixel, one level, pulse waveform */
	KDC_STEP_MIDS,              /* the same, only pixels already partway */
	KDC_STEP_ARM,               /* black that stays black: 0x00 -> 0x11, stock waveform */
	KDC_STEP_PUSH,              /* all armed pixels: 0x11 -> 0x00, DU */
} kdc_step_t;

/* Per-pixel state is kept as bits, one word per tile row and pixel column in
 * bit order (bit 0 = leftmost), grouped by tile. A full-screen step then
 * streams the frame once and little else; memory traffic is what it costs. */
typedef struct {
	uint32_t tgt[KDC_TILE];     /* wanted: 1 = white */
	uint32_t val[KDC_TILE];     /* last planned value = working buffer: 1 = white */
	uint32_t busy[KDC_TILE];    /* in flight, must not change */
	uint32_t arm[KDC_TILE];     /* armed (subset of busy): value is 0x11 */
} kdc_stile_t;

/* Pixels partway. Only valid while the tile's t_mid is set; otherwise every
 * pixel is settled, its level follows from val and odd is 0. */
typedef struct {
	uint32_t odd[KDC_TILE];     /* value is 0x11 / 0xEE instead of 0x00 / 0xFF */
	uint32_t lvl[3][KDC_TILE];  /* level 0..pieces, bit-sliced */
} kdc_slevel_t;

typedef struct {
	int w, h, tcols, trows, ntiles;
	uint8_t inv;                /* xor for the fb copy (night mode) */
	int pieces;                 /* pulses per change, 1..7; 1 = whole flips only */
	kdc_stile_t *tile;
	kdc_slevel_t *level;        /* pieces > 1 only */
	uint8_t *t_want;            /* tile has pending pixels or new targets */
	uint8_t *t_flip;            /* tile has flips in the planned step */
	uint8_t *t_mid;             /* tile has pixels partway */
	uint8_t thr[64][64];        /* dither thresholds, by row and column & 63 */
	uint8_t thr_video[64][64];  /* the same for 16..235 video levels */
	int n_want;

	/* Hold filter: targets of the last few frames, see kdc_stream_hold. */
	uint32_t (*past)[KDC_TILE]; /* [copy * ntiles + tile], NULL = off */
	/* A tile that a frame leaves alone needs no new copy: past_at[slot *
	 * ntiles + tile] says which one the frame of a slot uses. */
	uint8_t *past_at;
	uint8_t *t_copy;            /* newest copy */
	uint8_t *t_stir;            /* targets may differ from the current frame */
	double *past_t;             /* [slot], when due */
	int past_n, past_new;       /* valid slots, slot of the current frame */
	int nslots, ahead_n;        /* all slots; frames after the current one */
	unsigned moved;             /* frames that became current so far */
	int changed;                /* the current one brought new targets */
	int held;                   /* some target still differs from the newest frame */
	int n_ready;                /* tiles with pixels only this kind of step left out */
	int n_mid;                  /* tiles with unsettled pixels */
	uint8_t *t_dirty;           /* bit p: tile changed since phase p was repainted */
	int phase;                  /* of the next ARM, 0..KDC_STREAM_PHASES-1 */
	int n_dirty;
	int armed;                  /* an ARM step awaits its PUSH */

	/* Which pixels each unfinished step flipped, to release them later. */
	uint32_t done;              /* steps up to here are released */
	uint32_t (*mask)[KDC_TILE]; /* [buffer * ntiles + tile] */
	uint8_t *m_tile;            /* same index: tile has flips */
	int8_t buf_of[64];          /* step & 63 -> buffer, -1 = none */
	int8_t spare[KDC_STREAM_MAX_STEPS + 2];
	int n_spare;
} kdc_stream_t;

int kdc_stream_init(kdc_stream_t *s, int w, int h, int inverted, int pieces);
void kdc_stream_free(kdc_stream_t *s);

/* Blue noise instead of the 8x8 pattern. Before the first frame. */
void kdc_stream_fine(kdc_stream_t *s);
/* Dots and tone curve (see stream_tone). Before the first frame. */
void kdc_stream_dither(kdc_stream_t *s, int fine, double tone);

/* Takes new targets from frame for the tiles flagged (1) in damage. Tiles where
 * no pixel's target changes stay as they were, so generous damage is cheap. */
void kdc_stream_take(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage);

/* Switches the hold filter on: a change only counts once it has lasted. A
 * pixel that turns back before its change is over would otherwise finish the
 * wrong one first and stand out for up to twice that long. -1 = no memory. */
int kdc_stream_hold(kdc_stream_t *s);

/* As kdc_stream_hold, and up to n frames can be queued ahead of their time. */
int kdc_stream_ahead(kdc_stream_t *s, int n);

/* Queues a frame that is due at t (ms, not before the previous one's). */
void kdc_stream_push(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage, double t);

/* The same for a frame already turned into targets, laid out as [tile][row]. */
void kdc_stream_push_bits(kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], const uint8_t *damage, double t);

/* Makes the tiles that x..x+w-1 touches in the tile row of y white. */
void kdc_stream_white(const kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], int y, int x, int w);

/* Targets for n rows of such a frame from y on: w pixels from x on, each
 * (a * (256 - weight[row]) + b * weight[row] + 128) >> 8. video: values are
 * 16..235 instead of 0..255. The tiles at both ends are filled up with white. */
void kdc_stream_mix(const kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], int y, int n, int x, int w,
                    const uint8_t *a, const uint8_t *b, const uint8_t *weight, int video);

/* Moves on to the last frame due by now; targets follow as described for
 * kdc_stream_take_held. */
void kdc_stream_advance(kdc_stream_t *s, double now, double hold);

/* When the next queued frame is due; only valid while ahead_n > 0. */
double kdc_stream_next(const kdc_stream_t *s);

/* As kdc_stream_take, for a frame of time t (ms): a pixel takes a new target
 * when all frames of the last hold ms agree on it. */
void kdc_stream_take_held(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage, double t, double hold);

/* No newer frame is coming: everything takes the newest frame's targets. */
void kdc_stream_release(kdc_stream_t *s);

/* Tiles the next step has to look at. */
int kdc_stream_work(const kdc_stream_t *s);

/* ARM needs the last PUSH completed (its pixels would count as new changes),
 * PUSH the ARM step before it. ARM includes whole flips
 * if pieces == 1; otherwise neither changes what is pending.
 * Plans step number `step`; steps up to `done` have completed. Returns the
 * number of update rects; 0 = nothing to send, and `step` may be reused. */
int kdc_stream_step(kdc_stream_t *s, uint32_t step, uint32_t done, kdc_step_t kind,
                    kdc_rect_t *rects, int max_rects);

/* Copies the tiles the last step flipped into the framebuffer. */
void kdc_stream_copy(const kdc_stream_t *s, uint8_t *fb, int stride);

/* Everything is about to be redrawn (GC16) to the targets, with nothing in
 * flight: plane = targets, nothing pending. Writes the whole framebuffer. */
void kdc_stream_settle(kdc_stream_t *s, uint32_t step, uint8_t *fb, int stride);

#endif
