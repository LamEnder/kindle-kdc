/*
 * "kdc-probe pw5": what the overlapped mode needs to know about a real
 * Paperwhite 5 and the driver source does not tell. Black/white test patterns
 * with the stock A2 waveform only. Also run by tests/test_pw5.c.
 */
#ifndef PROBE_PW5_H
#define PROBE_PW5_H

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "kdc_dev.h"
#include "kdc_wfm.h"
#include "mxcfb_pw5.h"

typedef struct {
	int frames;                 /* A2, at the driver's temperature */
	double drive_ms;            /* accepted -> shown */
	double alone_ms, busy_ms;   /* until accepted: nothing else / driven pixels in the area */
	int strict;                 /* 1 = driven pixels collide even if they don't change */
	double full_rate, part_rate; /* updates per second */
} pw5_result_t;

static double pw5_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void pw5_fill(kdc_dev_t *d, kdc_rect_t r, int v)
{
	for (int y = r.y; y < r.y + r.h; y++)
		memset(d->fb + (size_t)y * d->stride + r.x, v, (size_t)r.w);
}

/* Returns ms until accepted, or -1. */
static double pw5_send(kdc_dev_t *d, kdc_rect_t r, int mode, int full, uint32_t *m)
{
	double t = pw5_ms();
	if (kdc_dev_update(d, r, mode, full, m, NULL) < 0 || kdc_dev_wait_submitted(d, *m) < 0) {
		perror("update");
		return -1;
	}
	return pw5_ms() - t;
}

/* Each update flips every 16th column of r; 16 updates make a round. An update
 * waits for the one a round before, so no pixel is touched while driven. */
static double pw5_rate(kdc_dev_t *d, kdc_rect_t r, int n, volatile sig_atomic_t *stop)
{
	uint32_t m[16] = { 0 };
	double t0 = pw5_ms(), held = 0, t;
	for (int i = 0; i < n; i++) {
		if (*stop) return -1;
		if (i >= 16) {
			t = pw5_ms();
			if (kdc_dev_wait(d, m[i & 15]) < 0) return -1;
			held += pw5_ms() - t;
		}
		for (int y = r.y; y < r.y + r.h; y++)
			for (int x = r.x + (i & 15); x < r.x + r.w; x += 16)
				d->fb[(size_t)y * d->stride + x] = i & 16 ? 0xFF : 0;
		if (pw5_send(d, r, WAVEFORM_MODE_A2, 0, &m[i & 15]) < 0) return -1;
	}
	t = pw5_ms() - t0;
	for (int i = 0; i < 16; i++) if (m[i] && kdc_dev_wait(d, m[i]) < 0) return -1;
	printf("  %4dx%-4d %5.1f ms per update = %.0f per second (%.0f ms of it waiting for the panel)\n",
	       r.w, r.h, t / n, 1e3 * n / t, held / n);
	fflush(stdout);
	return 1e3 * n / t;
}

/* save: file for a copy of the waveform, or NULL */
static int pw5_probe(kdc_dev_t *d, pw5_result_t *o, volatile sig_atomic_t *stop, const char *save)
{
	char err[300];
	kdc_wfm5_info_t w;
	const kdc_rect_t all = { 0, 0, d->w, d->h };
	const kdc_rect_t top = { 0, 0, d->w, d->h / 2 }, bottom = { 0, d->h / 2, d->w, d->h / 8 };
	int temp = 0, at = 0;
	uint32_t m, m2;
	memset(o, 0, sizeof *o);
	if (kdc_dev_temperature(d, &temp) < 0) { perror("temperature"); return -1; }
	printf("screen %dx%d, stride %d; the driver uses %d C\n", d->w, d->h, d->stride, temp);
	/* Only for the report: the timings below work without it. */
	uint8_t *f = NULL;
	size_t len = 0;
	if (kdc_dev_pw5_waveform(&f, &len, err, sizeof err) < 0 || kdc_wfm5_parse(f, len, &w, err, sizeof err) < 0) {
		printf("NO WAVEFORM: %s\n", err);
	} else {
		printf("waveform %s, %zu bytes\n  from C:   ", w.name, len);
		for (int t = 0; t < w.temps; t++) { printf(" %3d", w.trt[t]); if (temp >= w.trt[t]) at = t; }
		printf("\n  A2 frames:");
		for (int t = 0; t < w.temps; t++) printf(" %3d", w.frames[t][HWTCON_MODE_A2]);
		printf("\n  DU frames:");
		for (int t = 0; t < w.temps; t++) printf(" %3d", w.frames[t][HWTCON_MODE_DU]);
		printf("\n");
		o->frames = w.frames[at][HWTCON_MODE_A2];
		FILE *c = save ? fopen(save, "w") : NULL;
		if (save) {
			int bad = !c || fwrite(f, 1, len, c) != len;
			if (c) bad |= fclose(c) != 0;
			printf(bad ? "waveform NOT saved\n" : "waveform saved\n");
		}
	}
	free(f);
	fflush(stdout);

	pw5_fill(d, all, 0xFF);
	if (pw5_send(d, all, WAVEFORM_MODE_GC16, 1, &m) < 0 || kdc_dev_wait(d, m) < 0) return -1;

	/* 1. How long a change takes. */
	pw5_fill(d, top, 0);
	if ((o->alone_ms = pw5_send(d, top, WAVEFORM_MODE_A2, 0, &m)) < 0) return -1;
	double t = pw5_ms();
	if (kdc_dev_wait(d, m) < 0) return -1;
	o->drive_ms = pw5_ms() - t;
	printf("a change: accepted after %.0f ms, then %.0f ms = %d frames of %.2f ms (expected about 11.8)\n",
	       o->alone_ms, o->drive_ms, o->frames, o->frames ? o->drive_ms / o->frames : 0);

	/* 2. While the top half is driven, change the strip below it with an area
	 * that covers both. If the driven, unchanged pixels collide, the driver only
	 * accepts it once they are done. */
	pw5_fill(d, top, 0xFF);
	if (pw5_send(d, top, WAVEFORM_MODE_A2, 0, &m) < 0) return -1;
	pw5_fill(d, bottom, 0);
	if ((o->busy_ms = pw5_send(d, all, WAVEFORM_MODE_A2, 0, &m2)) < 0) return -1;
	if (kdc_dev_wait(d, m) < 0 || kdc_dev_wait(d, m2) < 0) return -1;
	o->strict = o->busy_ms > o->alone_ms + 0.6 * o->drive_ms;
	printf("overlap: accepted after %.0f ms: driven pixels that don't change %s\n", o->busy_ms,
	       o->strict ? "COLLIDE (kdc must keep areas apart)" : "are left alone, as on the PW4");
	pw5_fill(d, bottom, 0xFF);
	if (pw5_send(d, bottom, WAVEFORM_MODE_A2, 0, &m) < 0 || kdc_dev_wait(d, m) < 0) return -1;

	/* 3. Updates per second, which bounds the frame rate. */
	const int pw = d->w, ph = d->w * 9 / 16;
	printf("rate:\n");
	if ((o->full_rate = pw5_rate(d, all, 64, stop)) < 0) return -1;
	if ((o->part_rate = pw5_rate(d, (kdc_rect_t){ 0, (d->h - ph) / 2, pw, ph }, 64, stop)) < 0) return -1;
	return 0;
}

#endif
