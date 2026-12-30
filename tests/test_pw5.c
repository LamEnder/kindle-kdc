/*
 * Tests of the Paperwhite 5 path. kdc runs its real device code here; only
 * ioctl() is replaced, by a stand-in for hwtcon_v2 written after its source
 * (Kindle_src_5.19.2): updates queue, each takes one of 63 LUTs, a pixel that is
 * still being driven and should change again is a collision, which the driver
 * retries with a waveform of its own choice once the LUT is free.
 *
 * What the source does not tell is whether the hardware also reports a
 * collision for a pixel that is being driven and does NOT change. `strict`
 * makes the stand-in do that.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <math.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "kdc.h"
#include "kdc_dev.h"
#include "kdc_wfm.h"
#include "mxcfb_pw5.h"
#include "../tools/probe_pw5.h"

static int failures;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

#define W 309
#define H 412
#define STRIDE 320
#define LUTS 63
#define FRAME_MS 11.76
#define TASKS 512
#define MARKS 65536

typedef struct {
	struct mxcfb_rect r;
	int mode, full, converted;
	uint64_t after;             /* waits for these LUTs */
	uint32_t m[64];
	int nm;
} task_t;

static struct {
	pthread_mutex_t mu;
	pthread_cond_t cv;
	pthread_t th;
	int stop, strict, paused;
	const char *id;
	double prep_ms;
	uint8_t *fb;
	uint8_t img[W * H], wb[W * H], lut[W * H];  /* 4-bit values; lut 0 = idle */
	double free_at[LUTS + 1];
	task_t q[TASKS], lut_task[LUTS + 1];
	int nq;
	uint8_t state[MARKS];       /* 0 unknown, 1 queued, 2 submitted; back to 0 when shown */
	int temp, pwrdown, grayscale;
	long updates, collisions, bad, most, void_updates;
	int gc16_temp;              /* temperature of the last GC16 */
	int a2_frames;
} D = { .mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER };

static double now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void nap(double ms)
{
	struct timespec ts = { (time_t)(ms / 1e3), (long)((ms - 1e3 * (long)(ms / 1e3)) * 1e6) };
	nanosleep(&ts, NULL);
}

static uint32_t seed = 1;
static uint32_t rnd(void) { seed = seed * 1664525u + 1013904223u; return seed >> 8; }

static uint64_t running(void)
{
	uint64_t u = 0;
	for (int l = 1; l <= LUTS; l++) if (D.free_at[l] > 0) u |= 1ull << l;
	return u;
}

static void reap(void)
{
	double t = now_ms();
	for (int l = 1; l <= LUTS; l++) {
		if (D.free_at[l] <= 0 || D.free_at[l] > t) continue;
		D.free_at[l] = 0;
		for (int i = 0; i < W * H; i++) if (D.lut[i] == l) D.lut[i] = 0;
		for (int i = 0; i < D.lut_task[l].nm; i++) D.state[D.lut_task[l].m[i]] = 0;
		for (int i = 0; i < D.nq; i++) D.q[i].after &= ~(1ull << l);
		pthread_cond_broadcast(&D.cv);
	}
}

static void pipeline(task_t *t)
{
	int l = 0, used = 0, col = 0, x0 = W, y0 = H, x1 = 0, y1 = 0;
	uint64_t dep = 0;
	for (;; ) {
		for (l = 1; l <= LUTS && D.free_at[l] > 0; l++) { }
		if (l <= LUTS) break;
		pthread_mutex_unlock(&D.mu); nap(1); pthread_mutex_lock(&D.mu);
		reap();
	}
	for (int y = (int)t->r.top; y < (int)(t->r.top + t->r.height); y++)
		for (int x = (int)t->r.left; x < (int)(t->r.left + t->r.width); x++) {
			int i = y * W + x, v = D.img[i], change = t->full || v != D.wb[i];
			if (D.lut[i] && (change || D.strict)) {
				dep |= 1ull << D.lut[i];
				col++;
				if (x < x0) x0 = x;
				if (y < y0) y0 = y;
				if (x >= x1) x1 = x + 1;
				if (y >= y1) y1 = y + 1;
			} else if (change) {
				if (t->mode == HWTCON_MODE_A2 && ((v != 0 && v != 15) || (D.wb[i] != 0 && D.wb[i] != 15)))
					D.bad++;
				D.wb[i] = (uint8_t)v;
				D.lut[i] = (uint8_t)l;
				used = 1;
			}
		}
	D.collisions += col;
	task_t rest = *t;
	if (used) {
		int frames = t->mode == HWTCON_MODE_A2 ? D.a2_frames : t->mode == WAVEFORM_MODE_GC16 ? 20 : 2 * D.a2_frames;
		D.free_at[l] = now_ms() + frames * FRAME_MS;
		D.lut_task[l] = *t;
		if (col) D.lut_task[l].nm = 0;      /* the markers move to the retry */
		long n = __builtin_popcountll(running());
		if (n > D.most) D.most = n;
	}
	if (col) {
		rest.r = (struct mxcfb_rect){ (uint32_t)y0, (uint32_t)x0, (uint32_t)(x1 - x0), (uint32_t)(y1 - y0) };
		rest.mode = WAVEFORM_MODE_DU;       /* what AUTO makes of black and white */
		rest.full = 0;
		rest.converted = 1;
		rest.after = dep;
		if (D.nq < TASKS) D.q[D.nq++] = rest; else D.bad++;
	} else {
		for (int i = 0; i < t->nm; i++) D.state[t->m[i]] = used ? 2 : 0;
		D.void_updates += !used;
	}
	pthread_cond_broadcast(&D.cv);
}

static void *driver(void *arg)
{
	(void)arg;
	pthread_mutex_lock(&D.mu);
	while (!D.stop) {
		reap();
		int i = 0;
		while (i < D.nq && D.q[i].after) i++;
		if (i == D.nq) {
			struct timespec ts;
			clock_gettime(CLOCK_REALTIME, &ts);
			ts.tv_nsec += 1000000;
			if (ts.tv_nsec >= 1000000000) { ts.tv_nsec -= 1000000000; ts.tv_sec++; }
			pthread_cond_timedwait(&D.cv, &D.mu, &ts);
			continue;
		}
		task_t t = D.q[i];
		memmove(&D.q[i], &D.q[i + 1], (size_t)(--D.nq - i) * sizeof t);
		pthread_mutex_unlock(&D.mu);
		nap(D.prep_ms / 2);
		if (!t.converted)
			for (uint32_t y = t.r.top; y < t.r.top + t.r.height; y++)
				for (uint32_t x = t.r.left; x < t.r.left + t.r.width; x++) {
					int v = D.fb[y * STRIDE + x];
					if (D.grayscale == GRAYSCALE_8BIT_INVERTED) v = 255 - v;
					D.img[y * W + x] = (uint8_t)((v + 8) / 17);
				}
		nap(D.prep_ms / 2);
		pthread_mutex_lock(&D.mu);
		reap();
		pipeline(&t);
	}
	pthread_mutex_unlock(&D.mu);
	return NULL;
}

/* Until the marker's state is not below `s` any more, or it is gone. */
static void wait_mark(uint32_t m, int s)
{
	double end = now_ms() + 5000;
	while (D.state[m] && D.state[m] < s && now_ms() < end)
		pthread_cond_wait(&D.cv, &D.mu);
	CHECK(now_ms() < end);
}

static int fake(int fd, unsigned long req, void *arg)
{
	(void)fd;
	int r = 0;
	int32_t *v = arg;
	pthread_mutex_lock(&D.mu);
	if (req == FBIOGET_VSCREENINFO) {
		struct fb_var_screeninfo s = { .xres = W, .yres = H, .xres_virtual = STRIDE, .yres_virtual = 2 * H,
		                               .yoffset = 7, .bits_per_pixel = 8, .grayscale = (uint32_t)D.grayscale, .rotate = 3 };
		memcpy(arg, &s, sizeof s);
	} else if (req == FBIOGET_FSCREENINFO) {
		struct fb_fix_screeninfo s = { .line_length = STRIDE, .smem_len = 2 * H * STRIDE };
		memcpy(s.id, D.id, strlen(D.id));
		memcpy(arg, &s, sizeof s);
	} else if (req == HWTCON_GET_PAUSE) {
		*v = D.paused;
	} else if (req == HWTCON_SEND_UPDATE) {
		const struct hwtcon_update_data *u = arg;
		task_t t = { .r = u->update_region, .mode = (int)u->waveform_mode, .full = u->update_mode == UPDATE_MODE_FULL,
		             .m = { u->update_marker }, .nm = 1 };
		if (u->flags || u->dither_mode || u->swipe_steps || !u->update_marker || u->update_marker >= MARKS ||
		    (t.mode != HWTCON_MODE_A2 && t.mode != HWTCON_MODE_DU && t.mode != WAVEFORM_MODE_GC16))
			D.bad++;
		if (!t.r.width || !t.r.height || t.r.left + t.r.width > W || t.r.top + t.r.height > H || D.nq >= TASKS) {
			D.bad++;
			errno = EBADF;
			r = -1;
		} else {
			if (t.mode == WAVEFORM_MODE_GC16) D.gc16_temp = D.temp;
			D.updates++;
			D.state[u->update_marker] = 1;
			D.q[D.nq++] = t;
			pthread_cond_broadcast(&D.cv);
		}
	} else if (req == MXCFB_WAIT_FOR_UPDATE_SUBMISSION) {
		wait_mark((uint32_t)*v, 2);
	} else if (req == MXCFB_WAIT_FOR_UPDATE_COMPLETE) {
		wait_mark(((struct mxcfb_update_marker_data *)arg)->update_marker, 3);
	} else if (req == MXCFB_SET_TEMPERATURE) {
		D.temp = *v;
		D.bad += *v > 60 || running();      /* taken literally; and a change waits for every LUT */
	} else if (req == MXCFB_GET_TEMPERATURE) {
		*v = D.temp;
	} else if (req == MXCFB_SET_PWRDOWN_DELAY) {
		if (*v < 0) { errno = EBADF; r = -1; }
		else D.pwrdown = *v;
	} else if (req == MXCFB_GET_PWRDOWN_DELAY) {
		*v = D.pwrdown;
	} else {
		D.bad++;                            /* e.g. the PW4's 80-byte update */
		errno = ENOTTY;
		r = -1;
	}
	pthread_mutex_unlock(&D.mu);
	return r;
}

/* ---- files ------------------------------------------------------------ */

static char dir[] = "/tmp/kdc-pw5-XXXXXX", p_fb[64], p_wfm[64], p_param[64], p_note[64], p_mem[64], p_res[64], p_ver[64], cmd[300];

static int load(kdc_wfm5_info_t *w)
{
	uint8_t *b;
	size_t n;
	char err[300];
	if (kdc_dev_pw5_waveform(&b, &n, err, sizeof err) < 0) return -1;
	int r = kdc_wfm5_parse(b, n, w, err, sizeof err);
	free(b);
	return r;
}

static void wbe(uint8_t *p, uint32_t v) { p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v; }

/* 10 ranges like the driver expects; A2 takes 14 - z frames, DU twice that. */
static size_t make_wfm(uint8_t *f)
{
	static const uint8_t below[10] = { 5, 8, 12, 16, 20, 24, 28, 33, 38, 50 };
	size_t pos = 0x10C0;
	memset(f, 0, 1 << 20);
	strcpy((char *)f, "TEST_WAVEFORM_PW5");
	memcpy(f + 0x80, below, 10);
	f[0xA2] = 10;
	for (int z = 0; z < 10; z++)
		for (int m = 0; m < 14; m++) {
			const uint32_t n = (uint32_t)(14 - z) * (m == 6 ? 1 : 2) * 0x100;
			if (m == 5 || m == 7) continue;
			wbe(f + 0xC0 + z * 0x40 + 4 * m, (uint32_t)pos);
			wbe(f + 0x8C0 + z * 0x40 + 4 * m, n);
			pos += n;
		}
	return pos;
}

static void put(const char *path, const void *b, size_t n)
{
	FILE *f = fopen(path, "w");
	CHECK(f && fwrite(b, 1, n, f) == n);
	if (f) fclose(f);
}

static kdc_config_t config(void)
{
	kdc_config_t c;
	kdc_config_default(&c);
	c.fb_path = p_fb;
	c.mode = KDC_MODE_STREAM;
	c.min_battery_pct = -1;
	return c;
}

static void refused(const char *what, kdc_config_t c, const char *msg)
{
	kdc_t *k = NULL;
	long before = D.updates;
	int r = kdc_open(&k, &c);
	CHECK(r != KDC_OK && k);
	if (k && (!strstr(kdc_last_error(k), msg) || D.updates != before)) {
		fprintf(stderr, "FAIL %s: %s\n", what, kdc_last_error(k));
		failures++;
	}
	kdc_close(k);
}

/* ---- tests ------------------------------------------------------------ */

static void test_wfm(uint8_t *f, size_t n)
{
	kdc_wfm5_info_t w;
	char err[200];
	CHECK(load(&w) == 0);
	CHECK(!strcmp(w.name, "TEST_WAVEFORM_PW5") && w.temps == 11);
	/* "below 5" is range 0, "below 8" range 1, ...; 50 and up is range 9 */
	CHECK(w.trt[0] == 0 && w.trt[1] == 5 && w.trt[9] == 38 && w.trt[10] == 50);
	CHECK(w.frames[0][6] == 14 && w.frames[3][6] == 11 && w.frames[3][1] == 22 && w.frames[10][6] == 5);
	CHECK(w.frames[0][7] == 0 && w.frames[0][15] == 0);
	uint8_t *g = malloc(n);
	for (int i = 0; i < 20000; i++) {           /* damaged files: no crash, no overrun */
		size_t len = i & 1 ? n : rnd() % (n + 1);
		memcpy(g, f, len);
		for (int j = 0; j < 8; j++) if (len) g[0x80 + rnd() % 0x1040 < len ? 0x80 + rnd() % 0x1040 % (len > 0x80 ? len - 0x80 : 1) : 0] = (uint8_t)rnd();
		if (kdc_wfm5_parse(g, len, &w, err, sizeof err) == 0)
			CHECK(w.temps >= 2 && w.temps <= 33);
	}
	free(g);
}

/* As on a real one: the file is gone, the driver's memory has the waveform. */
#define MEM_AT 0x44600000L
static void hide_file(const uint8_t *f, size_t n, const char *name)
{
	char a[64];
	int fd = open(p_mem, O_RDWR | O_CREAT, 0600);
	CHECK(fd >= 0 && ftruncate(fd, MEM_AT + KDC_WFM5_SIZE) == 0 && pwrite(fd, f, n, MEM_AT) == (ssize_t)n);
	close(fd);
	unlink(p_wfm);
	put(p_res, a, (size_t)snprintf(a, sizeof a, "0x%08lx 0x%08lx\n", MEM_AT, MEM_AT + KDC_WFM5_SIZE));
	put(p_ver, a, (size_t)snprintf(a, sizeof a, "%s\n", name));
}

static void test_memory(const uint8_t *f, size_t n)
{
	kdc_wfm5_info_t w;
	uint8_t *b;
	size_t len;
	char err[300];
	hide_file(f, n, "TEST_WAVEFORM_PW5");
	CHECK(load(&w) == 0 && w.temps == 11 && w.frames[3][6] == 11);
	CHECK(kdc_dev_pw5_waveform(&b, &len, err, sizeof err) == 0 && len == n && !memcmp(b, f, n));
	free(b);
	hide_file(f, n, "ANOTHER_ONE");             /* memory holds something else */
	CHECK(load(&w) < 0);
	hide_file(f, n, "TEST_WAVEFORM_PW5");
	put(p_res, "(null)\n", 7);                  /* what the driver prints without one */
	CHECK(load(&w) < 0);
}

static void start(int strict, double prep_ms)
{
	D.stop = 0; D.strict = strict; D.prep_ms = prep_ms;
	D.updates = D.collisions = D.bad = D.most = D.void_updates = 0;
	pthread_create(&D.th, NULL, driver, NULL);
}

static void finish(void)
{
	pthread_mutex_lock(&D.mu);
	CHECK(D.nq == 0 && !running());
	D.stop = 1;
	pthread_cond_broadcast(&D.cv);
	pthread_mutex_unlock(&D.mu);
	pthread_join(D.th, NULL);
}

/* A moving box and noise in black and white; the end picture must be exact. */
static void test_draw(const char *name, int strict, int bands, int inverted, double prep_ms)
{
	kdc_config_t c = config();
	kdc_t *k = NULL;
	kdc_stats_t st;
	c.max_bands = bands;
	c.stream_warm_c = 21;
	D.temp = 14; D.pwrdown = 0;
	D.grayscale = inverted ? GRAYSCALE_8BIT_INVERTED : GRAYSCALE_8BIT;
	D.a2_frames = 9;                            /* 21 C is range 5 */
	memset(D.wb, 5, sizeof D.wb);               /* whatever the UI had shown */
	start(strict, prep_ms);
	CHECK(kdc_open(&k, &c) == KDC_OK);
	if (!k || *kdc_last_error(k)) { printf("  %s\n", k ? kdc_last_error(k) : "?"); kdc_close(k); finish(); return; }
	CHECK(D.gc16_temp == 14 && D.temp == 21);   /* flash as measured, then the override */
	uint8_t *want = malloc(W * H);
	double t0 = now_ms();
	const int N = 90;
	for (int i = 0; i < N; i++) {
		uint8_t *f = kdc_frame_begin(k, 1);
		if (i % 30 == 0) for (int j = 0; j < W * H; j++) f[j] = rnd() & 1 ? 255 : 0;
		int x = (i * 9) % (W - 80), y = (i * 13) % (H - 80);
		for (int j = 0; j < 80; j++) memset(f + (y + j) * W + x, i & 1 ? 0 : 255, 80);
		memcpy(want, f, W * H);
		CHECK(kdc_frame_publish(k, NULL, 0) == KDC_OK);
		if (i == 50) kdc_clean(k);
		nap(33.3);
	}
	CHECK(kdc_flush(k, 5000) == 0);
	double t = now_ms() - t0;
	int wrong = 0;          /* night mode: the driver inverts and so does kdc */
	for (int i = 0; i < W * H; i++) wrong += D.wb[i] != (want[i] ? 15 : 0);
	kdc_get_stats(k, &st);
	printf("  %-22s %3llu steps in %.1f s, %ld at once, %ld collided pixels, %d wrong, %d frames per change\n", name,
	       (unsigned long long)st.scans, t / 1e3, D.most, D.collisions, wrong, st.pulse_frames);
	CHECK(wrong == 0);
	CHECK(st.pulse_frames == 9 && st.temperature_c == 14 && st.drive_temperature_c == 21);
	CHECK(st.submit_errors == 0);
	CHECK(st.updates <= st.scans + 4);          /* one per step, plus full-screen ones */
	if (!strict) CHECK(D.collisions == 0 && D.most >= 3);
	kdc_close(k);
	CHECK(D.bad == 0);
	CHECK(D.gc16_temp == 14 && D.temp == 14 && D.pwrdown == 0);
	CHECK(access(p_note, F_OK) != 0);
	free(want);
	finish();
}

/* The override must also end if kdc is killed or crashes, but never undo what
 * somebody else has set since. */
static void test_temperature(void)
{
	kdc_config_t c = config();
	kdc_dev_t d;
	char err[200];
	int32_t t = 0;
	CHECK(kdc_dev_open(&d, &c, err, sizeof err) == 0);
	CHECK(d.hw == KDC_HW_PW5 && d.fb == d.map);
	D.temp = 14; D.bad = 0;
	CHECK(kdc_dev_set_temperature(&d, TEMP_USE_AMBIENT) == 0 && D.temp == 14);  /* nothing to end */
	CHECK(kdc_dev_set_temperature(&d, 21) == 0 && D.temp == 21);
	CHECK(kdc_dev_set_temperature(&d, 23) == 0 && D.temp == 23);
	kdc_dev_close(&d);                                                          /* "killed" */
	CHECK(kdc_dev_open(&d, &c, err, sizeof err) == 0);
	CHECK(kdc_dev_set_temperature(&d, TEMP_USE_AMBIENT) == 0 && D.temp == 14);
	CHECK(kdc_dev_set_temperature(&d, 21) == 0);
	D.temp = 17;                                                                /* the system */
	CHECK(kdc_dev_set_temperature(&d, TEMP_USE_AMBIENT) == 0 && D.temp == 17);
	CHECK(kdc_dev_set_temperature(&d, 21) == 0);
	kdc_crash_restore();
	CHECK(D.temp == 17);
	put(p_note, "another-boot 3 17\n", 18);                                     /* an old note */
	CHECK(kdc_dev_set_temperature(&d, TEMP_USE_AMBIENT) == 0 && D.temp == 17);
	uint32_t m;
	errno = 0;
	CHECK(kdc_dev_update(&d, (kdc_rect_t){ 0, 0, 8, 8 }, WAVEFORM_MODE_DU4, 0, &m, NULL) < 0 && errno == ENOTSUP);
	D.pwrdown = -1;                                                             /* "never" stays */
	kdc_dev_set_pwrdown(&d, 1000);
	kdc_dev_restore_pwrdown(&d);
	CHECK(D.pwrdown == -1);
	CHECK(kdc_dev_temperature(&d, &t) == 0 && t == 17);
	CHECK(D.bad == 0);
	kdc_dev_close(&d);
}

static void test_refusals(const uint8_t *f, size_t n)
{
	kdc_config_t c = config();
	D.temp = 25;
	c.mode = KDC_MODE_DITHER;
	refused("dither", c, "overlapped");
	c = config();
	c.stream_split = 1;
	refused("split", c, "PW5");
	c = config();
	D.id = "hwtcon";
	refused("old driver", c, "older");
	D.id = "hwtcon_v2";
	D.paused = 1;
	refused("paused", c, "paused");
	D.paused = 0;
	char gz[80];
	snprintf(gz, sizeof gz, "%s", p_wfm);
	struct { uint8_t *b; size_t n; } z;
	CHECK(kdc_read_file(gz, &z.b, &z.n) == 0);
	put(gz, z.b, z.n / 2);
	refused("half a file", c, "waveform");
	put(gz, f, n);                                                              /* not compressed */
	kdc_wfm5_info_t w;
	CHECK(load(&w) == 0 && w.temps == 11);
	put(gz, z.b, z.n);
	free(z.b);
	unlink(p_param);
	refused("no path", c, "waveform");
	snprintf(cmd, sizeof cmd, "%s\n", p_wfm);
	put(p_param, cmd, strlen(cmd));
}

/* The probe has to tell the two kinds of hardware apart. */
static void test_probe(int strict, int wfm)
{
	char copy[80];
	uint8_t *b;
	size_t n;
	snprintf(copy, sizeof copy, "%s/copy", dir);
	static volatile sig_atomic_t stop;
	kdc_config_t c = config();
	kdc_dev_t d;
	pw5_result_t o;
	char err[200];
	D.temp = 21; D.a2_frames = 9;
	memset(D.wb, 15, sizeof D.wb);
	start(strict, 6);
	CHECK(kdc_dev_open(&d, &c, err, sizeof err) == 0);
	CHECK(pw5_probe(&d, &o, &stop, copy) == 0);
	CHECK(o.strict == strict && o.frames == (wfm ? 9 : 0));
	CHECK(o.drive_ms > 95 && o.drive_ms < 125);
	CHECK(strict || (D.collisions == 0 && o.full_rate > 60 && o.full_rate < 170));
	CHECK(D.bad == 0);
	kdc_dev_close(&d);
	CHECK((kdc_read_file(copy, &b, &n) == 0) == wfm);
	if (wfm) free(b);
	unlink(copy);
	finish();
}

/* Like gmplay: a frame that is due while the one before still waits for the
 * driver is dropped, after waiting for kdc_slack_ms. */
static void test_video(const char *name, int queue)
{
	kdc_config_t c = config();
	kdc_t *k = NULL;
	kdc_stats_t st;
	c.stream_hold_ms = -1;
	c.stream_repaint_ms = queue ? 2500 : 0;
	D.temp = 25; D.a2_frames = 7;
	memset(D.wb, 5, sizeof D.wb);
	start(0, 28);     /* 22 ms on a real one, but planning takes 6 more there */
	CHECK(kdc_open(&k, &c) == KDC_OK);
	if (!k || *kdc_last_error(k)) { kdc_close(k); finish(); return; }
	CHECK((kdc_slack_ms(k) > 33) == queue);
	const int N = 150;
	int dropped = 0, wrong = 0;
	double t0 = now_ms() + 20;
	for (int i = 0; i < N; i++) {
		const double due = t0 + i * 1e3 / 30;
		if (due > now_ms()) nap(due - now_ms());
		while (kdc_frame_pending(k) && now_ms() < due + kdc_slack_ms(k)) nap(2);
		if (kdc_frame_pending(k)) { dropped++; continue; }
		uint8_t *f = kdc_frame_begin(k, 0);
		for (int y = 0; y < H; y++)
			for (int x = 0; x < W; x++)     /* waves over a gray: many pixels change back soon */
				f[y * W + x] = (uint8_t)(128 + 90 * sin(x * .05 + i * .35) * cos(y * .04 - i * .21));
		if (now_ms() < due + 9) nap(due + 9 - now_ms());    /* drawing takes that long there */
		CHECK(kdc_frame_publish_late(k, NULL, 0, now_ms() - due) == KDC_OK);
	}
	CHECK(kdc_flush(k, 5000) == 0);
	kdc_get_stats(k, &st);
	printf("  %-22s %d frames, %d dropped, %llu merged, %llu updates, %llu left-over, %ld collided pixels\n", name, N, dropped,
	       (unsigned long long)st.frames_merged, (unsigned long long)st.updates, (unsigned long long)st.steps_rest, D.collisions);
	for (int i = 0; i < W * H; i++) wrong += D.wb[i] != 0 && D.wb[i] != 15;
	CHECK(wrong == 0 && D.collisions == 0 && st.submit_errors == 0);
	if (queue) CHECK(dropped + (int)st.frames_merged <= N / 50);
	kdc_close(k);
	CHECK(D.bad == 0);
	finish();
}

static int part(int which)
{
	CHECK(mkdtemp(dir) != NULL);
	snprintf(p_fb, sizeof p_fb, "%s/fb", dir);
	snprintf(p_wfm, sizeof p_wfm, "%s/wf_lut.gz", dir);
	snprintf(p_param, sizeof p_param, "%s/param", dir);
	snprintf(p_note, sizeof p_note, "%s/note", dir);
	snprintf(p_mem, sizeof p_mem, "%s/mem", dir);
	snprintf(p_res, sizeof p_res, "%s/reserved", dir);
	snprintf(p_ver, sizeof p_ver, "%s/version", dir);
	kdc_dev_mem = p_mem; kdc_dev_pw5_reserved = p_res; kdc_dev_pw5_version = p_ver;
	uint8_t *f = malloc(1 << 20);
	size_t n = make_wfm(f);
	char raw[64];
	snprintf(raw, sizeof raw, "%s/wf_lut", dir);
	put(raw, f, n);
	snprintf(cmd, sizeof cmd, "gzip %s", raw);
	CHECK(system(cmd) == 0);
	snprintf(cmd, sizeof cmd, "%s\n", p_wfm);
	put(p_param, cmd, strlen(cmd));
	int fd = open(p_fb, O_RDWR | O_CREAT, 0600);
	CHECK(fd >= 0 && ftruncate(fd, 2 * H * STRIDE) == 0);
	D.fb = mmap(NULL, 2 * H * STRIDE, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	CHECK(D.fb != MAP_FAILED);
	D.id = "hwtcon_v2";
	D.grayscale = GRAYSCALE_8BIT;
	kdc_dev_ioctl = fake;
	kdc_dev_pw5_wfm_param = p_param;
	kdc_dev_pw5_note = p_note;

	if (which == 0) {
		test_wfm(f, n);
		test_temperature();
		test_refusals(f, n);
		test_memory(f, n);
	} else {
		hide_file(f, n, which == 6 ? "NOT_THIS" : "TEST_WAVEFORM_PW5");
	}
	if (which == 1) test_draw("as measured, 20 ms", 0, 4, 0, 20);
	if (which == 2) test_draw("slow driver, 25 ms", 0, 4, 0, 25);
	if (which == 3) test_draw("night mode", 0, 4, 1, 4);
	if (which == 4) test_draw("strict collisions", 1, 4, 0, 4);
	if (which == 5 || which == 6) test_probe(which == 6, which != 6);
	if (which == 7) test_video("video, no queue", 0);
	if (which == 8) test_video("video, queue", 1);

	free(f);
	unlink(p_fb); unlink(p_wfm); unlink(p_param); unlink(p_note);
	unlink(p_mem); unlink(p_res); unlink(p_ver);
	CHECK(rmdir(dir) == 0);
	return failures != 0;
}

/* Mostly waiting in real time, so each part gets a process of its own. */
int main(void)
{
	int st, bad = 0;
	setvbuf(stdout, NULL, _IOLBF, 0);
	printf("paperwhite 5:\n");
	for (int i = 0; i < 9; i++) {
		pid_t p = fork();
		if (p == 0) return part(i);
		bad += p < 0;
	}
	while (wait(&st) > 0) bad += st != 0;
	printf(bad ? "%d part(s) FAILED\n" : "all PW5 tests passed\n", bad);
	return bad != 0;
}
