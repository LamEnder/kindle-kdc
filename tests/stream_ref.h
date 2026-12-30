/* Checks kdc_stream against a plain per-pixel model of its rules. Shared by
 * the host tests and kdc-bench, which runs it on the Kindle's NEON code. */
#ifndef KDC_STREAM_REF_H
#define KDC_STREAM_REF_H

#include <stdlib.h>
#include <string.h>
#include "kdc_stream.h"

static uint32_t ref_rnd(uint32_t *s) { *s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5; return *s; }

/* Returns the number of steps whose framebuffer or result was wrong. */
static int stream_ref_check(int w, int h, int pieces, int inverted, int hold, int steps, uint32_t seed)
{
	kdc_stream_t s;
	const int stride = w + 5, P = pieces;
	size_t n = (size_t)w * h;
	uint8_t *frame = malloc(n), *fb = malloc((size_t)stride * h), *want = malloc((size_t)stride * h);
	uint8_t *tgt = malloc(n), *lvl = malloc(n), *val = malloc(n);
	uint32_t *ep = calloc(n, sizeof *ep);       /* step that last flipped it */
	uint8_t *arm = calloc(1, n), *cand = malloc(n);
	uint32_t arm_step = 0;
	int armed = 0, repaints = 0, phase = 0;
	if (!frame || !fb || !want || !tgt || !lvl || !val || !ep ||
	    kdc_stream_init(&s, w, h, inverted, pieces) < 0) return -1;
	uint8_t *dirty = calloc(1, (size_t)s.ntiles), *near = calloc(1, (size_t)s.ntiles);
	uint8_t *dmg = calloc(1, (size_t)s.ntiles), *flip = calloc(1, (size_t)s.ntiles);
	memset(frame, 255, n);
	memset(tgt, 255, n);
	memset(val, 255, n);
	memset(lvl, P, n);
	memset(want, 7, (size_t)stride * h);        /* padding must survive */
	for (int y = 0; y < h; y++) memset(want + (size_t)y * stride, inverted ? 0 : 255, (size_t)w);
	memcpy(fb, want, (size_t)stride * h);
	uint32_t step = 1, done = 0;
	/* hold filter: per pixel, since when the raw target has been what it is */
	uint8_t *raw = malloc(n);
	double *before = malloc(n * sizeof *before), t = 1000, tprev = -1e12;  /* last frame that disagreed */
	memset(raw, 255, n);
	for (size_t i = 0; i < n; i++) before[i] = -1e12;
	if (hold && kdc_stream_hold(&s) < 0) return -1;
	int bad = 0;
	for (int it = 0; it < steps; it++) {
		int fresh = ref_rnd(&seed) % 4 != 0, big = ref_rnd(&seed) % 8 == 0;
		memset(dmg, 0, (size_t)s.ntiles);
		for (int ti = 0; fresh && ti < s.ntiles; ti++) {
			if (!big && ref_rnd(&seed) % 6) continue;
			dmg[ti] = 1;
			int x0 = ti % s.tcols * KDC_TILE, y0 = ti / s.tcols * KDC_TILE, mode = (int)(ref_rnd(&seed) % 3);
			for (int y = y0; y < y0 + KDC_TILE && y < h; y++)
				for (int x = x0; x < x0 + KDC_TILE && x < w; x++)
					frame[(size_t)y * w + x] = mode == 0 ? 0 : mode == 1 ? 255 : (uint8_t)(ref_rnd(&seed) >> 11);
		}
		t += 15 + ref_rnd(&seed) % 40;
		int release = hold && !fresh && ref_rnd(&seed) % 3 == 0;
		uint32_t back = 1 + ref_rnd(&seed) % (it % 100 < 50 ? 6 : 40);
		if (step > back && step - back > done) done = step - back;
		if (ref_rnd(&seed) % 40 == 0) done = step - 1;
		kdc_step_t kind = P == 1 ? KDC_STEP_WHOLE : (kdc_step_t)(ref_rnd(&seed) % 3);
		if (armed && done >= arm_step) kind = KDC_STEP_PUSH;
		else if (!armed && ref_rnd(&seed) % 5 == 0) kind = KDC_STEP_ARM;
		const int arming = kind == KDC_STEP_ARM, paint = kind == KDC_STEP_PUSH || (arming && P > 1);
		if (arming && !paint) kind = KDC_STEP_WHOLE;    /* flips go along */
		int arms = 0;
		int nw = 0, nr = 0, nm = 0, flips = 0;
		memset(flip, 0, (size_t)s.ntiles);
		for (int ti = 0; ti < s.ntiles; ti++) {
			int x0 = ti % s.tcols * KDC_TILE, y0 = ti / s.tcols * KDC_TILE, tw = 0, tr = 0, tm = 0;
			for (int y = y0; y < y0 + KDC_TILE && y < h; y++)
				for (int x = x0; x < x0 + KDC_TILE && x < w; x++) {
					size_t i = (size_t)y * w + x;
					if (!hold) {
						if (dmg[ti]) tgt[i] = frame[i] > kdc_dither_threshold(x, y) ? 255 : 0;
					} else if (fresh) {
						uint8_t v = !dmg[ti] ? raw[i] : frame[i] > kdc_dither_threshold(x, y) ? 255 : 0;
						if (v != raw[i]) before[i] = tprev;
						raw[i] = v;
						if (t - before[i] > hold - 8) tgt[i] = v;
					} else if (release) {
						tgt[i] = raw[i];
						before[i] = -1e12;
					}
					int goal = tgt[i] ? P : 0, mid = lvl[i] != 0 && lvl[i] != P, busy = ep[i] > done;
					busy |= arm[i];
					if (paint) {
						/* below, once all targets are known */
					} else if (lvl[i] != goal && !busy) {
						if (kind == KDC_STEP_WHOLE ? mid : kind == KDC_STEP_MIDS && !mid) {
							tr = 1;
						} else {
							lvl[i] = (uint8_t)(kind == KDC_STEP_WHOLE ? goal : lvl[i] + (tgt[i] ? 1 : -1));
							val[i] = (lvl[i] ^ goal) & 1 ? tgt[i] ^ 0x11 : tgt[i];
							ep[i] = step;
							flip[ti] = 1;
							dirty[ti] = 15;
						}
					}
					tw |= lvl[i] != goal;
					tm |= lvl[i] != 0 && lvl[i] != P;
					want[(size_t)y * stride + x] = inverted ? (uint8_t)~val[i] : val[i];
				}
			nw += tw; nr += tr; nm += tm; flips += flip[ti];
		}
		if (arming) {
			memset(near, 0, (size_t)s.ntiles);
			for (int ti = 0; ti < s.ntiles; ti++)
				for (int tj = 0; tj < s.ntiles; tj++)
					near[ti] |= (dirty[tj] >> phase & 1) && abs(ti % s.tcols - tj % s.tcols) <= 1 && abs(ti / s.tcols - tj / s.tcols) <= 1;
			for (int y = 0; y < h; y++)
				for (int x = 0; x < w; x++) {
					size_t i = (size_t)y * w + x;
					int ti = y / KDC_TILE * s.tcols + x / KDC_TILE;
#define REF_BLACK(i) (!tgt[i] && (lvl[i] == 0 || (val[i] | 0x11) == 0x11))
					cand[i] = near[ti] && (x & 1) == (phase == 1 || phase == 2) && (y & 1) == (phase & 1) && !s.t_mid[ti] && REF_BLACK(i) && ep[i] <= done && !(hold && raw[i]) &&
					          (x == 0 || REF_BLACK(i - 1)) && (x == w - 1 || REF_BLACK(i + 1)) &&
					          (y == 0 || REF_BLACK(i - (size_t)w)) && (y == h - 1 || REF_BLACK(i + (size_t)w));
				}
			for (size_t i = 0; i < n; i++)
				if (cand[i]) {
					int ti = (int)(i / (size_t)w) / KDC_TILE * s.tcols + (int)(i % (size_t)w) / KDC_TILE;
					arm[i] = 1; val[i] = 0x11; ep[i] = step; flip[ti] = 1; arms++;
				}
			memset(near, 0, (size_t)s.ntiles);      /* now: still being driven */
			for (size_t i = 0; i < n; i++) {
				if (ep[i] > done && !arm[i])
					near[(int)(i / (size_t)w) / KDC_TILE * s.tcols + (int)(i % (size_t)w) / KDC_TILE] = 1;
			}
			for (int ti = 0; ti < s.ntiles; ti++) if (!near[ti]) dirty[ti] &= (uint8_t)~(1 << phase);
			phase = (phase + 1) % 4;
		} else if (kind == KDC_STEP_PUSH) {
			for (size_t i = 0; i < n; i++)
				if (arm[i]) {
					arm[i] = 0; val[i] = 0; ep[i] = step;
					flip[(int)(i / (size_t)w) / KDC_TILE * s.tcols + (int)(i % (size_t)w) / KDC_TILE] = 1;
				}
			armed = 0;
			repaints++;
		}
		if (paint || arming) {
			flips = 0;
			for (int ti = 0; ti < s.ntiles; ti++) flips += flip[ti];
			if (arms) { armed = 1; arm_step = step; }
			for (size_t i = 0; i < n; i++)
				want[i / (size_t)w * (size_t)stride + i % (size_t)w] = inverted ? (uint8_t)~val[i] : val[i];
		}
		kdc_rect_t b[KDC_MAX_BANDS];
		if (fresh && hold) kdc_stream_take_held(&s, frame, dmg, t, hold);
		else if (fresh) kdc_stream_take(&s, frame, dmg);
		if (release) kdc_stream_release(&s);
		if (fresh) tprev = t;
		if (release) tprev = -1e12;
		if (hold) bad += s.held != (memcmp(raw, tgt, n) != 0);
		int nb = kdc_stream_step(&s, step, done, arming ? KDC_STEP_ARM : kind, b, 4);
		if (nb) kdc_stream_copy(&s, fb, stride);
		bad += (nb > 0) != (flips > 0) || memcmp(flip, s.t_flip, (size_t)s.ntiles) ||
		       (paint ? nw > s.n_want || s.n_ready != s.n_want : nw != s.n_want || nr != s.n_ready) ||
		       nm != s.n_mid || s.armed != armed || memcmp(dirty, s.t_dirty, (size_t)s.ntiles) ||
		       memcmp(fb, want, (size_t)stride * h);
		if (nb) step++;
		if (it % 97 == 96) {                    /* clean: everything completes */
			done = step - 1;
			kdc_stream_settle(&s, done, fb, stride);
			memset(arm, 0, n);
			memset(dirty, 0, (size_t)s.ntiles);
			armed = 0;
			for (size_t i = 0; i < n; i++) {
				val[i] = tgt[i];
				lvl[i] = tgt[i] ? (uint8_t)P : 0;
				want[i / w * stride + i % w] = inverted ? (uint8_t)~val[i] : val[i];
			}
			bad += memcmp(fb, want, (size_t)stride * h) != 0;
		}
	}
	if (P == 1 && repaints < steps / 60) bad += 1000;     /* the test itself must bite */
	free(arm); free(cand); free(dirty); free(near);
	free(frame); free(fb); free(want); free(tgt); free(lvl); free(val); free(ep); free(dmg); free(flip); free(raw); free(before);
	kdc_stream_free(&s);
	return bad;
}

/* Frames queued ahead must give the same targets as frames taken when due. */
static int stream_queue_check(int w, int h, int steps, uint32_t seed)
{
	kdc_stream_t a, b;
	size_t n = (size_t)w * h;
	uint8_t *f = calloc(8, n);
	if (!f || kdc_stream_init(&a, w, h, 0, 1) < 0 || kdc_stream_init(&b, w, h, 0, 1) < 0 ||
	    kdc_stream_ahead(&a, KDC_STREAM_AHEAD) < 0 || kdc_stream_hold(&b) < 0) return -1;
	uint8_t *dmg = calloc(8, (size_t)a.ntiles);
	double due[8], t = 1000;
	int bad = 0, in = 0, out = 0;
	for (int it = 0; it < steps; it++) {
		int s = in % 8, p = (in + 7) % 8;
		memcpy(f + s * n, f + p * n, n);
		for (int ti = 0; ti < a.ntiles; ti++) {
			uint8_t *d = dmg + s * a.ntiles;
			if (!(d[ti] = in == 0 || ref_rnd(&seed) % 4 == 0)) continue;
			for (int y = ti / a.tcols * KDC_TILE; y < h && y < (ti / a.tcols + 1) * KDC_TILE; y++)
				for (int x = ti % a.tcols * KDC_TILE; x < w && x < (ti % a.tcols + 1) * KDC_TILE; x++)
					f[s * n + (size_t)y * w + x] = (uint8_t)(ref_rnd(&seed) >> 11);
		}
		due[s] = t += 15 + ref_rnd(&seed) % 40;
		kdc_stream_push(&a, f + s * n, dmg + s * a.ntiles, t);
		in++;
		if (in - out < 6) continue;
		s = out++ % 8;
		if (kdc_stream_next(&a) != due[s]) bad++;
		kdc_stream_advance(&a, due[s], 100);
		kdc_stream_take_held(&b, f + s * n, dmg + s * a.ntiles, due[s], 100);
		for (int ti = 0; ti < a.ntiles; ti++) bad += memcmp(a.tile[ti].tgt, b.tile[ti].tgt, sizeof a.tile[ti].tgt) != 0;
		bad += a.held != b.held;
	}
	for (int i = 0; i < 3 * KDC_STREAM_AHEAD; i++)          /* overfull: must not corrupt anything */
		kdc_stream_push(&a, f, dmg, t += 20);
	bad += a.ahead_n > KDC_STREAM_AHEAD + 1;
	free(f); free(dmg);
	kdc_stream_free(&a);
	kdc_stream_free(&b);
	return bad;
}

#endif
