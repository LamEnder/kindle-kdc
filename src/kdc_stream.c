#include "kdc_stream.h"
#include "kdc_noise.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define NBUF (KDC_STREAM_MAX_STEPS + 2)

/* The curve moves the thresholds, not the pixels: white where curve(v) > t. */
void kdc_stream_dither(kdc_stream_t *s, int fine, double tone)
{
	uint8_t curve[256];
	for (int v = 0; v < 256; v++)
		curve[v] = (uint8_t)(tone > 1 ? 255 * pow(v / 255.0, tone) + 0.5 : v);
	for (int y = 0; y < 64; y++)
		for (int x = 0; x < 64; x++) {
			const int t = fine ? kdc_noise[y][x] : kdc_dither_threshold(x, y);
			int v = 0;
			while (v < 255 && curve[v] <= t) v++;
			s->thr[y][x] = (uint8_t)(v ? v - 1 : 0);
			/* v > thr_video is the same as (v - 16) * 255 / 219 > thr */
			v = 16;
			while (((v - 16) * 255 + 109) / 219 <= s->thr[y][x]) v++;
			s->thr_video[y][x] = (uint8_t)(v - 1);
		}
}

void kdc_stream_fine(kdc_stream_t *s) { kdc_stream_dither(s, 1, 1); }

int kdc_stream_init(kdc_stream_t *s, int w, int h, int inverted, int pieces)
{
	memset(s, 0, sizeof *s);
	if (w <= 0 || h <= 0 || pieces < 1 || pieces > 7)
		return -1;
	s->w = w;
	s->h = h;
	s->pieces = pieces;
	s->inv = inverted ? 0xFF : 0;
	s->tcols = (w + KDC_TILE - 1) / KDC_TILE;
	s->trows = (h + KDC_TILE - 1) / KDC_TILE;
	s->ntiles = s->tcols * s->trows;
	size_t n = (size_t)s->ntiles;
	s->tile = calloc(n, sizeof *s->tile);
	if (pieces > 1) s->level = calloc(n, sizeof *s->level);
	s->t_want = calloc(1, n);
	s->t_flip = calloc(1, n);
	s->t_mid = calloc(1, n);
	s->t_dirty = calloc(1, n);
	/* Buffers are reused last in, first out, so only as many as are really
	 * in flight ever take up memory. */
	s->mask = malloc(NBUF * n * sizeof *s->mask);
	s->m_tile = malloc(NBUF * n);
	if (!s->tile || (pieces > 1 && !s->level) || !s->t_want || !s->t_flip || !s->t_mid || !s->t_dirty ||
	    !s->mask || !s->m_tile) {
		kdc_stream_free(s);
		return -1;
	}
	kdc_stream_dither(s, 0, 1);
	/* All white. Bits beyond the right and bottom edge stay 0 for good. */
	for (int y = 0; y < h; y++)
		for (int tx = 0; tx < s->tcols; tx++) {
			int left = w - tx * KDC_TILE;
			kdc_stile_t *t = &s->tile[y / KDC_TILE * s->tcols + tx];
			t->tgt[y % KDC_TILE] = t->val[y % KDC_TILE] =
				left >= KDC_TILE ? 0xFFFFFFFFu : (1u << left) - 1;
		}
	memset(s->buf_of, -1, sizeof s->buf_of);
	for (int i = 0; i < NBUF; i++) s->spare[s->n_spare++] = (int8_t)(NBUF - 1 - i);
	return 0;
}

void kdc_stream_free(kdc_stream_t *s)
{
	free(s->tile);
	free(s->level);
	free(s->t_want);
	free(s->t_flip);
	free(s->t_mid);
	free(s->t_dirty);
	free(s->mask);
	free(s->m_tile);
	free(s->past);
	free(s->past_t);
	free(s->past_at);
	free(s->t_copy);
	free(s->t_stir);
	memset(s, 0, sizeof *s);
}

/* ---- bytes <-> bits --------------------------------------------------- */

/* n <= 32 pixels: bit i = src[i] > threshold */
static uint32_t dither_bits(const uint8_t *src, const uint8_t *thr, int n)
{
	uint32_t b = 0;
	for (int i = 0; i < n; i++) b |= (uint32_t)(src[i] > thr[i]) << i;
	return b;
}

static void put_bits(uint8_t *dst, uint32_t val, uint32_t odd, uint8_t inv, int n)
{
	for (int i = 0; i < n; i++)
		dst[i] = (uint8_t)(-(val >> i & 1) ^ ((odd >> i & 1) * 0x11) ^ inv);
}

#ifdef __ARM_NEON
static const uint8_t BIT[8] = { 1, 2, 4, 8, 16, 32, 64, 128 };

static inline uint32_t dither32(const uint8_t *src, const uint8_t *thr)
{
	uint8x8_t bit = vld1_u8(BIT);
	uint8x16_t m = vcombine_u8(bit, bit);
	uint8x16_t a = vandq_u8(vcgtq_u8(vld1q_u8(src), vld1q_u8(thr)), m);
	uint8x16_t b = vandq_u8(vcgtq_u8(vld1q_u8(src + 16), vld1q_u8(thr + 16)), m);
	uint8x8_t p = vpadd_u8(vget_low_u8(a), vget_high_u8(a));
	uint8x8_t q = vpadd_u8(vget_low_u8(b), vget_high_u8(b));
	p = vpadd_u8(p, q);
	p = vpadd_u8(p, p);
	return vget_lane_u32(vreinterpret_u32_u8(p), 0);
}

static inline uint8x16_t spread(uint32_t two_bytes)
{
	uint8x8_t bit = vld1_u8(BIT);
	return vtstq_u8(vcombine_u8(vdup_n_u8((uint8_t)two_bytes), vdup_n_u8((uint8_t)(two_bytes >> 8))),
	                vcombine_u8(bit, bit));
}

static inline void put32(uint8_t *dst, uint32_t val, uint32_t odd, uint8_t inv)
{
	uint8x16_t x = vdupq_n_u8(inv), lsb = vdupq_n_u8(0x11);
	uint8x16_t a = veorq_u8(spread(val), x), b = veorq_u8(spread(val >> 16), x);
	if (odd) {
		a = veorq_u8(a, vandq_u8(spread(odd), lsb));
		b = veorq_u8(b, vandq_u8(spread(odd >> 16), lsb));
	}
	vst1q_u8(dst, a);
	vst1q_u8(dst + 16, b);
}
#else
#define dither32(src, thr) dither_bits(src, thr, 32)
#define put32(dst, val, odd, inv) put_bits(dst, val, odd, inv, 32)
#endif

/* One tile row, in raster order: that is the order memory delivers fastest. */
static void take_targets(kdc_stream_t *s, int ty, const uint8_t *frame, const uint8_t *fresh, uint8_t *want)
{
	int y0 = ty * KDC_TILE, rows = s->h - y0 < KDC_TILE ? s->h - y0 : KDC_TILE;
	kdc_stile_t *t = s->tile + ty * s->tcols;
	int full = s->w / KDC_TILE, rest = s->w % KDC_TILE;
	for (int r = 0; r < rows; r++) {
		const uint8_t *src = frame + (size_t)(y0 + r) * s->w;
		const uint8_t *thr = s->thr[(y0 + r) & 63];
		for (int tx = 0; tx < full; tx++) {
			if (!fresh[tx]) continue;
			__builtin_prefetch(src + tx * KDC_TILE + 256);
			uint32_t b = dither32(src + tx * KDC_TILE, thr + (tx & 1) * KDC_TILE);
			want[tx] |= b != t[tx].tgt[r];
			t[tx].tgt[r] = b;
		}
		if (rest && fresh[full]) {
			uint32_t b = dither_bits(src + full * KDC_TILE, thr + (full & 1) * KDC_TILE, rest);
			want[full] |= b != t[full].tgt[r];
			t[full].tgt[r] = b;
		}
	}
}

void kdc_stream_take(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage)
{
	for (int ty = 0; ty < s->trows; ty++) {
		const int row = ty * s->tcols;
		if (memchr(damage + row, 1, (size_t)s->tcols))
			take_targets(s, ty, frame, damage + row, s->t_want + row);
	}
}

int kdc_stream_ahead(kdc_stream_t *s, int n)
{
	s->nslots = KDC_STREAM_PAST + n;
	s->past = malloc((size_t)s->nslots * (size_t)s->ntiles * sizeof *s->past);
	s->past_t = calloc((size_t)s->nslots, sizeof *s->past_t);
	s->past_at = calloc((size_t)s->nslots, (size_t)s->ntiles);
	s->t_copy = calloc(1, (size_t)s->ntiles);
	s->t_stir = malloc((size_t)s->ntiles);
	if (!s->past || !s->past_t || !s->past_at || !s->t_copy || !s->t_stir) return -1;
	memset(s->t_stir, 1, (size_t)s->ntiles);
	return 0;
}

int kdc_stream_hold(kdc_stream_t *s) { return kdc_stream_ahead(s, 0); }

/* One tile row of the frame as raw targets. */
static void frame_bits(const kdc_stream_t *s, int ty, const uint8_t *frame, const uint8_t *fresh,
                       uint32_t *const *out)
{
	int y0 = ty * KDC_TILE, rows = s->h - y0 < KDC_TILE ? s->h - y0 : KDC_TILE;
	int full = s->w / KDC_TILE, rest = s->w % KDC_TILE;
	for (int r = 0; r < rows; r++) {
		const uint8_t *src = frame + (size_t)(y0 + r) * s->w;
		const uint8_t *thr = s->thr[(y0 + r) & 63];
		for (int tx = 0; tx < full; tx++) {
			if (!fresh[tx]) continue;
			__builtin_prefetch(src + tx * KDC_TILE + 256);
			out[tx][r] = dither32(src + tx * KDC_TILE, thr + (tx & 1) * KDC_TILE);
		}
		if (rest && fresh[full])
			out[full][r] = dither_bits(src + full * KDC_TILE, thr + (full & 1) * KDC_TILE, rest);
	}
}

static inline uint32_t *past_tile(const kdc_stream_t *s, int slot, int ti)
{
	return s->past[(size_t)s->past_at[(size_t)slot * (size_t)s->ntiles + (size_t)ti] * (size_t)s->ntiles + (size_t)ti];
}

/* tgt = where all n frames agree, their value; p[0] is the current one.
 * Returns bit 0: a target changed, bit 1: some pixel is held back. */
static inline __attribute__((always_inline))
int settle(uint32_t *restrict tgt, const uint32_t *const *p, int n)
{
#ifdef __ARM_NEON
	uint32x4_t ch = vdupq_n_u32(0), held = ch;
	for (int i = 0; i < KDC_TILE; i += 4) {
		uint32x4_t now = vld1q_u32(p[0] + i), all = now, any = now, old = vld1q_u32(tgt + i);
		for (int j = 1; j < n; j++) {
			uint32x4_t x = vld1q_u32(p[j] + i);
			all = vandq_u32(all, x);
			any = vorrq_u32(any, x);
		}
		uint32x4_t t = vorrq_u32(vandq_u32(old, any), all);
		ch = vorrq_u32(ch, veorq_u32(t, old));
		held = vorrq_u32(held, veorq_u32(t, now));
		vst1q_u32(tgt + i, t);
	}
	uint32x2_t c = vorr_u32(vget_low_u32(ch), vget_high_u32(ch)), h = vorr_u32(vget_low_u32(held), vget_high_u32(held));
	c = vpmax_u32(c, h);
	return (vget_lane_u32(c, 0) != 0) | (vget_lane_u32(c, 1) != 0) << 1;
#else
	uint32_t ch = 0, held = 0;
	for (int i = 0; i < KDC_TILE; i++) {
		uint32_t all = p[0][i], any = all;
		for (int j = 1; j < n; j++) { all &= p[j][i]; any |= p[j][i]; }
		uint32_t t = (tgt[i] & any) | all;
		ch |= t ^ tgt[i];
		held |= t ^ p[0][i];
		tgt[i] = t;
	}
	return (ch != 0) | (held != 0) << 1;
#endif
}

static int settle_targets(kdc_stream_t *s, int ti, const int *slot, int n)
{
	const uint32_t *p[KDC_STREAM_PAST];
	int m = 1;
	p[0] = past_tile(s, slot[0], ti);
	for (int j = 1; j < n; j++) {       /* frames that share a copy count once */
		p[m] = past_tile(s, slot[j], ti);
		m += p[m] != p[m - 1];
	}
	uint32_t *tgt = s->tile[ti].tgt;
	switch (m) {                        /* constant counts unroll */
	case 1: return settle(tgt, p, 1);
	case 2: return settle(tgt, p, 2);
	case 3: return settle(tgt, p, 3);
	case 4: return settle(tgt, p, 4);
	default: return settle(tgt, p, m);
	}
}

/* Moves one frame on, without looking at targets yet. */
static void next_slot(kdc_stream_t *s)
{
	const uint8_t *restrict old = s->past_at + (size_t)s->past_new * (size_t)s->ntiles;
	const int first = s->past_n == 0;
	s->past_new = (s->past_new + 1) % s->nslots;
	const uint8_t *restrict now = s->past_at + (size_t)s->past_new * (size_t)s->ntiles;
	uint8_t *restrict stir = s->t_stir;
	for (int ti = 0; ti < s->ntiles; ti++) stir[ti] |= first | (now[ti] != old[ti]);
	s->ahead_n--;
	s->moved++;
	if (s->past_n < KDC_STREAM_PAST) s->past_n++;
}

/* The frame comes as bytes or, if frame is NULL, as bits. */
static void push(kdc_stream_t *s, const uint8_t *frame, uint32_t (*bits)[KDC_TILE], const uint8_t *damage, double t)
{
	const size_t nt = (size_t)s->ntiles;
	if (s->ahead_n > s->nslots - KDC_STREAM_PAST)
		next_slot(s);                       /* full: the oldest one goes early */
	const int any = s->past_n + s->ahead_n > 0;
	const int prev = (s->past_new + s->ahead_n) % s->nslots, cur = (prev + 1) % s->nslots;
	s->ahead_n++;
	if (s->past_n > s->nslots - s->ahead_n) s->past_n = s->nslots - s->ahead_n;
	s->past_t[cur] = t;
	const uint8_t *was = s->past_at + (size_t)prev * nt;
	uint8_t *at = s->past_at + (size_t)cur * nt;
	uint32_t *out[s->tcols];
	for (int ty = 0; ty < s->trows; ty++) {
		const int row = ty * s->tcols;
		for (int tx = 0; tx < s->tcols; tx++) {
			const int ti = row + tx;
			if (any && !damage[ti]) { at[ti] = was[ti]; continue; }
			/* The other nslots - 1 frames use at most that many copies, the
			 * newest ones, so the one after them is free. */
			at[ti] = s->t_copy[ti] = (uint8_t)((s->t_copy[ti] + 1) % s->nslots);
			out[tx] = s->past[(size_t)at[ti] * nt + (size_t)ti];
			if (!damage[ti]) memcpy(out[tx], s->tile[ti].tgt, sizeof *s->past);
			else if (!frame) memcpy(out[tx], bits[ti], sizeof *s->past);
			else if (s->h - ty * KDC_TILE < KDC_TILE)
				memset(out[tx], 0, sizeof *s->past);    /* rows below the edge */
		}
		if (frame) frame_bits(s, ty, frame, damage + row, out);
	}
}

void kdc_stream_push(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage, double t)
{
	push(s, frame, NULL, damage, t);
}

void kdc_stream_push_bits(kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], const uint8_t *damage, double t)
{
	push(s, NULL, bits, damage, t);
}

/* 32 pixels of n rows: (a * (256 - w) + b * w + 128) >> 8, then the dither. */
#ifdef __ARM_NEON
static inline __attribute__((always_inline))
void mix32(const uint8_t *a, const uint8_t *b, int n, const uint8_t *w, const uint8_t *const *thr,
           int odd, uint32_t *const *out, size_t at)
{
	uint8x16_t a0 = vld1q_u8(a), a1 = vld1q_u8(a + 16), b0 = vld1q_u8(b), b1 = vld1q_u8(b + 16);
	uint8x8_t bit8 = vld1_u8(BIT);
	uint8x16_t bit = vcombine_u8(bit8, bit8);
	for (int i = 0; i < n; i++) {
		uint8x16_t v0 = a0, v1 = a1;
		uint8x16_t t0 = vld1q_u8(thr[i] + odd * KDC_TILE), t1 = vld1q_u8(thr[i] + odd * KDC_TILE + 16);
		if (w[i]) {                         /* else 256 - w doesn't fit a byte */
			uint8x8_t x = vdup_n_u8((uint8_t)(256 - w[i])), y = vdup_n_u8(w[i]);
			uint16x8_t p = vmull_u8(vget_low_u8(a0), x), q = vmull_u8(vget_high_u8(a0), x);
			uint16x8_t r = vmull_u8(vget_low_u8(a1), x), s = vmull_u8(vget_high_u8(a1), x);
			p = vmlal_u8(p, vget_low_u8(b0), y);
			q = vmlal_u8(q, vget_high_u8(b0), y);
			r = vmlal_u8(r, vget_low_u8(b1), y);
			s = vmlal_u8(s, vget_high_u8(b1), y);
			v0 = vcombine_u8(vrshrn_n_u16(p, 8), vrshrn_n_u16(q, 8));
			v1 = vcombine_u8(vrshrn_n_u16(r, 8), vrshrn_n_u16(s, 8));
		}
		v0 = vandq_u8(vcgtq_u8(v0, t0), bit);
		v1 = vandq_u8(vcgtq_u8(v1, t1), bit);
		uint8x8_t g = vpadd_u8(vget_low_u8(v0), vget_high_u8(v0));
		uint8x8_t h = vpadd_u8(vget_low_u8(v1), vget_high_u8(v1));
		g = vpadd_u8(g, h);
		g = vpadd_u8(g, g);
		vst1_lane_u32(out[i] + at, vreinterpret_u32_u8(g), 0);
	}
}
#else
static inline void mix32(const uint8_t *a, const uint8_t *b, int n, const uint8_t *w, const uint8_t *const *thr,
                         int odd, uint32_t *const *out, size_t at)
{
	uint8_t v[KDC_TILE];
	for (int i = 0; i < n; i++) {
		for (int x = 0; x < KDC_TILE; x++)
			v[x] = (uint8_t)((a[x] * (256 - w[i]) + b[x] * w[i] + 128) >> 8);
		out[i][at] = dither_bits(v, thr[i] + odd * KDC_TILE, KDC_TILE);
	}
}
#endif

static inline __attribute__((always_inline))
void mix_rows(const uint8_t *a, const uint8_t *b, int n, const uint8_t *w, const uint8_t *const *thr,
              uint32_t *const *out, int x, int end, int width)
{
	int tx = x / KDC_TILE, at = tx * KDC_TILE;
	for (; at < end; tx++, at += KDC_TILE) {
		if (at >= x && at + KDC_TILE <= end) {
			mix32(a + (at - x), b + (at - x), n, w, thr, tx & 1, out, (size_t)tx * KDC_TILE);
		} else {                            /* white outside x..end, 0 beyond the panel */
			uint8_t ea[KDC_TILE] = { 0 }, eb[KDC_TILE] = { 0 };
			int l = at < x ? x : at, r = at + KDC_TILE < end ? at + KDC_TILE : end;
			int in = width - at < KDC_TILE ? width - at : KDC_TILE;
			memset(ea, 255, (size_t)in);
			memset(eb, 255, (size_t)in);
			memcpy(ea + (l - at), a + (l - x), (size_t)(r - l));
			memcpy(eb + (l - at), b + (l - x), (size_t)(r - l));
			mix32(ea, eb, n, w, thr, tx & 1, out, (size_t)tx * KDC_TILE);
		}
	}
}

void kdc_stream_white(const kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], int y, int x, int w)
{
	uint32_t (*out)[KDC_TILE] = bits + y / KDC_TILE * s->tcols;
	for (int tx = x / KDC_TILE; tx <= (x + w - 1) / KDC_TILE; tx++) {
		int in = s->w - tx * KDC_TILE;
		uint32_t row = in < KDC_TILE ? (1u << in) - 1 : ~0u;
		for (int r = 0; r < KDC_TILE; r++)
			out[tx][r] = y / KDC_TILE * KDC_TILE + r < s->h ? row : 0;
	}
}

void kdc_stream_mix(const kdc_stream_t *s, uint32_t (*bits)[KDC_TILE], int y, int n, int x, int w,
                    const uint8_t *a, const uint8_t *b, const uint8_t *weight, int video)
{
	while (n > 0) {
		const uint8_t *thr[4];
		uint32_t *out[4];
		int m = n < 4 ? n : 4;
		for (int i = 0; i < m; i++) {
			thr[i] = (video ? s->thr_video : s->thr)[(y + i) & 63];
			out[i] = bits[(y + i) / KDC_TILE * s->tcols] + (y + i) % KDC_TILE;
		}
		switch (m) {                        /* constant row counts unroll */
		case 1: mix_rows(a, b, 1, weight, thr, out, x, x + w, s->w); break;
		case 2: mix_rows(a, b, 2, weight, thr, out, x, x + w, s->w); break;
		case 3: mix_rows(a, b, 3, weight, thr, out, x, x + w, s->w); break;
		default: mix_rows(a, b, 4, weight, thr, out, x, x + w, s->w); break;
		}
		y += m; n -= m; weight += m;
	}
}

double kdc_stream_next(const kdc_stream_t *s)
{
	return s->past_t[(s->past_new + 1) % s->nslots];
}

void kdc_stream_advance(kdc_stream_t *s, double now, double hold)
{
	int slot[KDC_STREAM_PAST], n = 0, moved = 0;
	while (s->ahead_n && kdc_stream_next(s) <= now) {
		next_slot(s);
		moved = 1;
	}
	if (!moved) return;
	/* Frames come a few ms early or late; that must not make the window one
	 * frame longer now and then. */
	for (int j = 0; j < s->past_n; j++) {
		int k = (s->past_new + s->nslots - j) % s->nslots;
		if (j && s->past_t[s->past_new] - s->past_t[k] > hold - 8) break;
		slot[n++] = k;
	}
	s->held = s->changed = 0;
	for (int ti = 0; ti < s->ntiles; ti++) {
		/* Not stirred: the targets were the last frame's, and this one is
		 * the same. They stay then, whatever the frames before it say. */
		if (!s->t_stir[ti]) continue;
		int r = settle_targets(s, ti, slot, n);
		s->t_stir[ti] = r >> 1 & 1;
		s->t_want[ti] |= r & 1;
		s->changed |= r & 1;
		s->held |= r >> 1;
	}
}

void kdc_stream_take_held(kdc_stream_t *s, const uint8_t *frame, const uint8_t *damage, double t, double hold)
{
	kdc_stream_push(s, frame, damage, t);
	kdc_stream_advance(s, t, hold);
}

void kdc_stream_release(kdc_stream_t *s)
{
	if (!s->past || !s->past_n) return;
	for (int ti = 0; ti < s->ntiles; ti++)
		if (s->t_stir[ti]) {
			s->t_want[ti] |= settle_targets(s, ti, &s->past_new, 1) & 1;
			s->t_stir[ti] = 0;
		}
	s->past_n = 1;
	s->past_t[s->past_new] = -1e12;     /* the next frame starts a new window */
	s->held = 0;
}

int kdc_stream_work(const kdc_stream_t *s)
{
	int n = 0;
	for (int i = 0; i < s->ntiles; i++) n += s->t_want[i];
	return n;
}

/* ---- one tile, one step ------------------------------------------------ */
/* All return bit 0: flipped something, bit 1: something is still pending,
 * bit 2: a free pixel was left out because of the step kind, bit 3: some
 * pixel is partway. `out` gets the flipped pixels. */

/* Every pixel settled: flip all that differ from the target and are free. */
static int flip_tile(kdc_stile_t *restrict t, uint32_t *restrict out)
{
	uint32_t any = 0, pend = 0;
	for (int i = 0; i < KDC_TILE; i++) {
		uint32_t d = t->tgt[i] ^ t->val[i], b = t->busy[i], f = d & ~b;
		t->val[i] ^= f;
		t->busy[i] = b | f;
		out[i] = f;
		any |= f;
		pend |= d & b;
	}
	return (any != 0) | (pend != 0) << 1;
}

/* Whole flips of the settled pixels in a tile that also has others. */
static int whole_tile(kdc_stile_t *restrict t, kdc_slevel_t *restrict v, uint32_t *restrict out, int pieces)
{
	const uint32_t p0 = -(uint32_t)(pieces & 1), p1 = -(uint32_t)(pieces >> 1 & 1), p2 = -(uint32_t)(pieces >> 2 & 1);
	uint32_t any = 0, pend = 0, left = 0, part = 0;
	for (int i = 0; i < KDC_TILE; i++) {
		uint32_t l0 = v->lvl[0][i], l1 = v->lvl[1][i], l2 = v->lvl[2][i], w = t->tgt[i], b = t->busy[i];
		uint32_t not0 = l0 | l1 | l2, notp = (l0 ^ p0) | (l1 ^ p1) | (l2 ^ p2);
		uint32_t need = (w & notp) | (~w & not0), mid = not0 & notp;
		uint32_t f = need & ~(b | mid);
		t->val[i] ^= f;                     /* settled: val is the level */
		v->lvl[0][i] = l0 ^ (f & p0);
		v->lvl[1][i] = l1 ^ (f & p1);
		v->lvl[2][i] = l2 ^ (f & p2);
		t->busy[i] = b | f;
		out[i] = f;
		any |= f;
		pend |= need & ~f;
		left |= need & mid & ~b;
		part |= mid;
	}
	return (any != 0) | (pend != 0) << 1 | (left != 0) << 2 | (part != 0) << 3;
}

/* One level toward the target. mids_only = ~0 skips settled pixels. */
static int piece_tile(kdc_stile_t *restrict t, kdc_slevel_t *restrict v, uint32_t *restrict out, int pieces,
                      uint32_t mids_only)
{
	const uint32_t p0 = -(uint32_t)(pieces & 1), p1 = -(uint32_t)(pieces >> 1 & 1), p2 = -(uint32_t)(pieces >> 2 & 1);
	uint32_t any = 0, pend = 0, left = 0, part = 0;
	for (int i = 0; i < KDC_TILE; i++) {
		uint32_t l0 = v->lvl[0][i], l1 = v->lvl[1][i], l2 = v->lvl[2][i], w = t->tgt[i], b = t->busy[i];
		uint32_t not0 = l0 | l1 | l2, notp = (l0 ^ p0) | (l1 ^ p1) | (l2 ^ p2);
		uint32_t need = (w & notp) | (~w & not0), skip = ~(not0 & notp) & mids_only;
		uint32_t f = need & ~(b | skip);
		/* +1 where w, -1 elsewhere: carry (borrow) out of bits that are
		 * 1 (0), i.e. equal to w */
		uint32_t c0 = f & ~(l0 ^ w), c1 = c0 & ~(l1 ^ w);
		l0 ^= f;
		l1 ^= c0;
		l2 ^= c1;
		v->lvl[0][i] = l0;
		v->lvl[1][i] = l1;
		v->lvl[2][i] = l2;
		uint32_t odd = l0 ^ (w & p0);       /* steps to go */
		t->val[i] = (t->val[i] & ~f) | (w & f);
		v->odd[i] = (v->odd[i] & ~f) | (odd & f);
		t->busy[i] = b | f;
		out[i] = f;
		not0 = l0 | l1 | l2;
		notp = (l0 ^ p0) | (l1 ^ p1) | (l2 ^ p2);
		any |= f;
		pend |= (w & notp) | (~w & not0);
		left |= need & skip & ~b;
		part |= not0 & notp;
	}
	return (any != 0) | (pend != 0) << 1 | (left != 0) << 2 | (part != 0) << 3;
}

/* A settled tile starts moving in pieces: spell out its levels. */
static void open_levels(const kdc_stile_t *restrict t, kdc_slevel_t *restrict v, int pieces)
{
	for (int b = 0; b < 3; b++)
		for (int i = 0; i < KDC_TILE; i++) v->lvl[b][i] = pieces >> b & 1 ? t->val[i] : 0;
	memset(v->odd, 0, sizeof v->odd);
}

static int step_tile(kdc_stream_t *s, int ti, uint32_t *out, kdc_step_t kind)
{
	kdc_stile_t *t = &s->tile[ti];
	if (!s->t_mid[ti]) {
		if (kind == KDC_STEP_WHOLE || s->pieces == 1)
			return flip_tile(t, out);
		open_levels(t, &s->level[ti], s->pieces);
	}
	int r = kind == KDC_STEP_WHOLE
	      ? whole_tile(t, &s->level[ti], out, s->pieces)
	      : piece_tile(t, &s->level[ti], out, s->pieces, kind == KDC_STEP_MIDS ? 0xFFFFFFFFu : 0);
	s->t_mid[ti] = r >> 3 & 1;
	return r;
}

/* Row i (-1..32) of a tile: 1 = not black. Off screen counts as black. */
static inline uint32_t white_row(const kdc_stream_t *s, int tx, int ty, int i)
{
	if (i < 0) { ty--; i = KDC_TILE - 1; }
	if (i >= KDC_TILE) { ty++; i = 0; }
	if (tx < 0 || ty < 0 || tx >= s->tcols || ty >= s->trows) return 0;
	const kdc_stile_t *t = &s->tile[ty * s->tcols + tx];
	return t->tgt[i] | t->val[i];
}

/* Pixels of a repaint phase in row y: diagonal neighbours follow each other. */
static inline uint32_t phase_row(int phase, int y)
{
	static const uint8_t px[KDC_STREAM_PHASES] = { 0, 1, 1, 0 }, py[KDC_STREAM_PHASES] = { 0, 1, 0, 1 };
	return (y & 1) == py[phase] ? 0x55555555u << px[phase] : 0;
}

/* Arms this phase's black pixels of a tile that stay black in all queued frames. Single
 * dots of a dither pattern are left out: pushing them would darken the gray. */
static int arm_tile(kdc_stream_t *s, int ti, uint32_t *restrict out, int flipped)
{
	kdc_stile_t *restrict t = &s->tile[ti];
	const int tx = ti % s->tcols, ty = ti / s->tcols;
	uint32_t soon[KDC_TILE] = { 0 }, any = 0;
	int left = s->w - tx * KDC_TILE, rows = s->h - ty * KDC_TILE;
	const uint32_t in = left >= KDC_TILE ? 0xFFFFFFFFu : (1u << left) - 1;
	for (int j = 0; s->past && s->past_n + s->ahead_n > 0 && j <= s->ahead_n; j++) {
		const uint32_t *restrict p = past_tile(s, (s->past_new + j) % s->nslots, ti);
		for (int i = 0; i < KDC_TILE; i++) soon[i] |= p[i];
	}
	for (int i = 0; i < KDC_TILE; i++) {
		uint32_t w = white_row(s, tx, ty, i);
		w |= w << 1 | w >> 1 | white_row(s, tx - 1, ty, i) >> 31 | white_row(s, tx + 1, ty, i) << 31 |
		     white_row(s, tx, ty, i - 1) | white_row(s, tx, ty, i + 1);
		uint32_t f = i < rows ? in & phase_row(s->phase, i) & ~(w | t->busy[i] | soon[i]) : 0;
		t->arm[i] = f;                      /* was 0: one ARM at a time */
		any |= f;
	}
	if (!any) return 0;
	for (int i = 0; i < KDC_TILE; i++) {
		out[i] = (flipped ? out[i] : 0) | t->arm[i];
		t->busy[i] |= t->arm[i];
	}
	return 1;
}

static int push_tile(kdc_stile_t *restrict t, uint32_t *restrict out)
{
	uint32_t any = 0;
	for (int i = 0; i < KDC_TILE; i++) {
		any |= out[i] = t->arm[i];
		t->arm[i] = 0;                      /* stays busy until this step is done */
	}
	return any != 0;
}

/* A tile dirty in this phase or one next to it: pale marks reach across tile borders. */
static int near_dirty(const kdc_stream_t *s, int ti)
{
	int tx = ti % s->tcols, ty = ti / s->tcols;
	for (int y = ty > 0 ? ty - 1 : 0; y <= ty + 1 && y < s->trows; y++)
		for (int x = tx > 0 ? tx - 1 : 0; x <= tx + 1 && x < s->tcols; x++)
			if (s->t_dirty[y * s->tcols + x] >> s->phase & 1) return 1;
	return 0;
}

/* ---- steps ------------------------------------------------------------- */

static void drop_step(kdc_stream_t *s, uint32_t q)
{
	int8_t *b = &s->buf_of[q & 63];
	if (*b >= 0) s->spare[s->n_spare++] = *b;
	*b = -1;
}

int kdc_stream_step(kdc_stream_t *s, uint32_t step, uint32_t done, kdc_step_t kind,
                    kdc_rect_t *rects, int max_rects)
{
	/* Steps that completed since the last call; their pixels are free again. */
	int rel[64], nrel = 0;
	for (uint32_t q = s->done + 1; (int32_t)(done - q) >= 0 && nrel < 64; q++)
		if (s->buf_of[q & 63] >= 0) rel[nrel++] = s->buf_of[q & 63];
	if (s->n_spare == 0)
		return 0;                           /* caller exceeded KDC_STREAM_MAX_STEPS */
	const int mine = s->spare[--s->n_spare];
	uint32_t (*out)[KDC_TILE] = s->mask + (size_t)mine * (size_t)s->ntiles;
	uint8_t *out_tile = s->m_tile + (size_t)mine * (size_t)s->ntiles;

	/* ARM uses the waveform of whole flips, so those go out with it. */
	const int both = kind == KDC_STEP_ARM && s->pieces == 1;
	const int paint = kind == KDC_STEP_PUSH || (kind == KDC_STEP_ARM && !both);
	int flips = 0;
	s->n_want = s->n_ready = s->n_mid = s->n_dirty = 0;
	for (int ty = 0; ty < s->trows; ty++) {
		const int row = ty * s->tcols;
		for (int ti = row; ti < row + s->tcols; ti++) {
			for (int i = 0; i < nrel; i++) {
				size_t o = (size_t)rel[i] * (size_t)s->ntiles + (size_t)ti;
				if (!s->m_tile[o]) continue;
				uint32_t *restrict b = s->tile[ti].busy;
				const uint32_t *restrict m = s->mask[o];
				const uint32_t *restrict a = s->tile[ti].arm;
				for (int j = 0; j < KDC_TILE; j++) b[j] &= ~m[j] | a[j];
			}
			int r = 0;
			if (paint) {
				/* pending pixels stay pending: plan a normal step next */
				if (kind == KDC_STEP_PUSH) r = push_tile(&s->tile[ti], out[ti]);
				r |= s->t_want[ti] ? 6 : 0;
			} else if (s->t_want[ti]) {
				r = step_tile(s, ti, out[ti], both ? KDC_STEP_WHOLE : kind);
				if (r & 1) s->t_dirty[ti] = (1 << KDC_STREAM_PHASES) - 1;
			}
			s->t_flip[ti] = out_tile[ti] = r & 1;
			s->t_want[ti] = r >> 1 & 1;
			flips += r & 1;
			s->n_want += r >> 1 & 1;
			s->n_ready += r >> 2 & 1;
			s->n_mid += s->t_mid[ti];
		}
	}
	if (kind == KDC_STEP_PUSH) s->armed = 0;
	for (int ti = 0; kind == KDC_STEP_ARM && ti < s->ntiles; ti++)
		if (!s->t_mid[ti] && near_dirty(s, ti) && arm_tile(s, ti, out[ti], out_tile[ti])) {
			flips += !out_tile[ti];
			s->t_flip[ti] = out_tile[ti] = 1;
			s->armed = 1;
		}
	for (int ti = 0; ti < s->ntiles; ti++) {
		if (kind == KDC_STEP_ARM && s->t_dirty[ti]) {
			/* Pixels still being driven leave their marks after this. */
			uint32_t late = 0;
			for (int i = 0; i < KDC_TILE; i++) late |= s->tile[ti].busy[i] & ~s->tile[ti].arm[i];
			if (!late) s->t_dirty[ti] &= (uint8_t)~(1u << s->phase);
		}
		s->n_dirty += s->t_dirty[ti] != 0;
	}
	if (kind == KDC_STEP_ARM) s->phase = (s->phase + 1) % KDC_STREAM_PHASES;
	for (uint32_t q = s->done + 1; (int32_t)(done - q) >= 0 && nrel > 0; q++)
		if (s->buf_of[q & 63] >= 0) { drop_step(s, q); nrel--; }
	s->done = done;
	if (!flips) {
		s->spare[s->n_spare++] = (int8_t)mine;
		return 0;
	}
	s->buf_of[step & 63] = (int8_t)mine;
	/* The driver takes about 6 ms per update plus 34 ms x its share of the
	 * screen, so one larger update is often quicker than two small ones. */
	return kdc_tile_bands(s->t_flip, s->tcols, s->trows, s->w, s->h, rects, max_rects, s->ntiles * 6L / 34);
}

/* Writes the tiles flagged in t (NULL = all) of the whole screen. */
static void copy_tiles(const kdc_stream_t *s, const uint8_t *t, uint8_t *fb, int stride)
{
	int full = s->w / KDC_TILE, rest = s->w % KDC_TILE;
	for (int ty = 0; ty < s->trows; ty++) {
		const int row = ty * s->tcols;
		if (t && !memchr(t + row, 1, (size_t)s->tcols)) continue;
		int y0 = ty * KDC_TILE, rows = s->h - y0 < KDC_TILE ? s->h - y0 : KDC_TILE;
		for (int r = 0; r < rows; r++) {
			uint8_t *dst = fb + (size_t)(y0 + r) * stride;
			for (int tx = 0; tx < s->tcols; tx++) {
				int ti = row + tx;
				if (t && !t[ti]) continue;
				uint32_t odd = s->t_mid[ti] ? s->level[ti].odd[r] : 0;
				odd |= s->tile[ti].arm[r];
				if (tx < full) put32(dst + tx * KDC_TILE, s->tile[ti].val[r], odd, s->inv);
				else put_bits(dst + tx * KDC_TILE, s->tile[ti].val[r], odd, s->inv, rest);
			}
		}
	}
}

void kdc_stream_copy(const kdc_stream_t *s, uint8_t *fb, int stride)
{
	copy_tiles(s, s->t_flip, fb, stride);
}

void kdc_stream_settle(kdc_stream_t *s, uint32_t step, uint8_t *fb, int stride)
{
	for (int ti = 0; ti < s->ntiles; ti++) {
		memcpy(s->tile[ti].val, s->tile[ti].tgt, sizeof s->tile[ti].val);
		memset(s->tile[ti].busy, 0, sizeof s->tile[ti].busy);
		memset(s->tile[ti].arm, 0, sizeof s->tile[ti].arm);
	}
	memset(s->t_mid, 0, (size_t)s->ntiles);
	memset(s->t_want, 0, (size_t)s->ntiles);
	memset(s->t_flip, 0, (size_t)s->ntiles);
	memset(s->t_dirty, 0, (size_t)s->ntiles);
	s->n_want = s->n_ready = s->n_mid = s->n_dirty = s->armed = 0;
	for (uint32_t q = 0; q < 64; q++) drop_step(s, q);
	s->done = step;
	copy_tiles(s, NULL, fb, stride);
}
