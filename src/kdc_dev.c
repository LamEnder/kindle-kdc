#define _FILE_OFFSET_BITS 64    /* physical addresses as mmap offsets */
#include "kdc_dev.h"

#include <errno.h>
#include <fcntl.h>
#include <glob.h>
#include <linux/fb.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

#include "kdc_wfm.h"
#include "mxcfb_pw4.h"
#include "mxcfb_pw5.h"

int kdc_dev_sim_override, kdc_dev_sim_warm_flash;
int (*kdc_dev_ioctl)(int fd, unsigned long req, void *arg);
const char *kdc_dev_pw5_wfm_param = "/sys/module/hwtcon_v2/parameters/waveform_path";
const char *kdc_dev_pw5_reserved = "/proc/hwtcon/reserved_buf";
const char *kdc_dev_pw5_version = "/proc/eink/waveform/human_version";
const char *kdc_dev_mem = "/dev/mem";
const char *kdc_dev_pw5_note = "/tmp/kdc-pw5-temperature";

static int fail(char *err, size_t errlen, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(err, errlen, fmt, ap);
	va_end(ap);
	return -1;
}

static int xioctl(int fd, unsigned long req, void *arg)
{
	int r;
	do r = kdc_dev_ioctl ? kdc_dev_ioctl(fd, req, arg) : ioctl(fd, req, arg); while (r < 0 && errno == EINTR);
	return r;
}

int kdc_dev_open(kdc_dev_t *d, const kdc_config_t *c, char *err, size_t errlen)
{
	memset(d, 0, sizeof *d);
	d->fd = -1;
	if (c->sim) {
		d->sim = 1;
		d->sim_temperature = c->sim_temperature_c;
		d->w = c->sim_width > 0 ? c->sim_width : 1072;
		d->h = c->sim_height > 0 ? c->sim_height : 1448;
		d->stride = d->w + 16;          /* like the real fb: stride > width */
		d->map_len = (size_t)d->stride * d->h;
		d->map = malloc(d->map_len);
		d->opt = malloc(sizeof(float) * (size_t)d->w * d->h);
		d->opt8 = malloc((size_t)d->w * d->h);
		if (!d->map || !d->opt || !d->opt8)
			return fail(err, errlen, "out of memory");
		memset(d->map, 0xFF, d->map_len);
		for (size_t i = 0; i < (size_t)d->w * d->h; i++) d->opt[i] = 1.0f;
		memset(d->opt8, 0xFF, (size_t)d->w * d->h);
		d->fb = d->map;
		d->pulse_step = 1.0f / 6;
		if (c->mode == KDC_MODE_STREAM) {
			size_t n = (size_t)d->w * d->h;
			d->sim_async = 1;
			d->sim_submit_ms = c->sim_submit_ms > 0 ? c->sim_submit_ms : 2;
			d->sim_drive_ms = c->sim_drive_ms > 0 ? c->sim_drive_ms : 12;
			d->sim_wb = malloc(n);
			d->sim_busy = calloc(n, sizeof *d->sim_busy);
			if (!d->sim_wb || !d->sim_busy)
				return fail(err, errlen, "out of memory");
			memset(d->sim_wb, 0xFF, n);
		}
		return 0;
	}

	const char *path = c->fb_path ? c->fb_path : "/dev/fb0";
	d->fd = open(path, O_RDWR | O_CLOEXEC);
	if (d->fd < 0)
		return fail(err, errlen, "open %s: %s", path, strerror(errno));
	struct fb_var_screeninfo var;
	struct fb_fix_screeninfo fix;
	if (xioctl(d->fd, FBIOGET_VSCREENINFO, &var) || xioctl(d->fd, FBIOGET_FSCREENINFO, &fix))
		return fail(err, errlen, "FBIOGET_*SCREENINFO: %s", strerror(errno));
	if (!strncmp(fix.id, HWTCON_FB_ID, sizeof fix.id))
		d->hw = KDC_HW_PW5;
	else if (!strncmp(fix.id, HWTCON_FB_ID_OLD, sizeof fix.id))
		return fail(err, errlen, "this Kindle runs the older hwtcon driver; kdc only knows hwtcon_v2");
	if (d->hw == KDC_HW_PW5) {
		/* While paused the driver drops updates and reports success. */
		uint32_t paused = 0;
		if (xioctl(d->fd, HWTCON_GET_PAUSE, &paused) == 0 && paused)
			return fail(err, errlen, "the display driver is paused");
	}
	if (var.bits_per_pixel != 8)
		return fail(err, errlen, "framebuffer is %u bpp; kdc needs 8 bpp grayscale", var.bits_per_pixel);
	d->w = (int)var.xres;
	d->h = (int)var.yres;
	d->stride = (int)fix.line_length;
	d->inverted = var.grayscale == GRAYSCALE_8BIT_INVERTED;
	d->map_len = fix.smem_len ? fix.smem_len : (size_t)fix.line_length * var.yres_virtual;
	d->map = mmap(NULL, d->map_len, PROT_READ | PROT_WRITE, MAP_SHARED, d->fd, 0);
	if (d->map == MAP_FAILED) {
		d->map = NULL;
		return fail(err, errlen, "mmap: %s", strerror(errno));
	}
	/* hwtcon always shows the start of its buffer, whatever yoffset says. */
	d->fb = d->hw == KDC_HW_PW5 ? d->map
	      : d->map + (size_t)var.yoffset * fix.line_length + var.xoffset;
	return 0;
}

void kdc_dev_close(kdc_dev_t *d)
{
	if (d->sim) {
		free(d->map);
		free(d->opt);
		free(d->opt8);
		free(d->sim_wb);
		free(d->sim_busy);
	} else {
		if (d->map) munmap(d->map, d->map_len);
		if (d->fd >= 0) close(d->fd);
	}
	memset(d, 0, sizeof *d);
	d->fd = -1;
}

static double sim_now(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void sim_sleep_until(double t)
{
	double ms = t - sim_now();
	if (ms <= 0) return;
	struct timespec ts = { (time_t)(ms / 1e3), (long)((ms - 1e3 * (long)(ms / 1e3)) * 1e6) };
	nanosleep(&ts, NULL);
}

/* A black repaint (see kdc_stream.h) may also go 0x00 -> 0x11 and, with DU,
 * back, which takes twice as long as an A2 change.
 * Like the driver: a PARTIAL update claims the pixels that change, a FULL one
 * all of them, and claiming a pixel that is still being driven is a collision.
 * Pulses (DU4) move a pixel by one piece; whole flips are only defined between
 * plain black and white; driving past black or white is an error too. */
static void sim_apply_async(kdc_dev_t *d, kdc_rect_t r, int waveform, int full)
{
	const int pulse = waveform == WAVEFORM_MODE_DU4, P = d->sim_pieces > 1 ? d->sim_pieces : 1;
	double now = sim_now(), end = now + d->sim_submit_ms + d->sim_drive_ms / (pulse ? P : 1), paint_end = 0;
	for (int y = r.y; y < r.y + r.h; y++)
		for (int x = r.x; x < r.x + r.w; x++) {
			size_t i = (size_t)y * d->w + x;
			uint8_t v = d->fb[(size_t)y * d->stride + x];
			if (!full && v == d->sim_wb[i])
				continue;
			if (d->sim_busy[i] > now)
				d->sim_violations++;
			if (!full && ((v == 0x11 && d->sim_wb[i] == 0 && !pulse) ||
			              (v == 0 && d->sim_wb[i] == 0x11 && waveform == WAVEFORM_MODE_DU))) {
				if (d->opt[i] > 0.01f) d->sim_violations++;     /* black only */
				d->sim_repaints += v == 0;
				d->sim_wb[i] = v;
				d->sim_busy[i] = v ? end : end + d->sim_drive_ms;
				paint_end = d->sim_busy[i];
				continue;
			}
			if (pulse) {
				int code = v >> 4, dir = code <= 1 ? -1 : code >= 14 ? 1 : 0;
				d->opt[i] += (float)dir / P;
				if (!dir || d->opt[i] < -0.01f || d->opt[i] > 1.01f) d->sim_violations++;
			} else {
				if (!full && ((v != 0 && v != 0xFF) || (d->sim_wb[i] != 0 && d->sim_wb[i] != 0xFF)))
					d->sim_violations++;
				d->opt[i] = v / 255.0f;
			}
			d->sim_busy[i] = end;
			d->sim_wb[i] = v;
			d->opt8[i] = (uint8_t)(d->opt[i] * 255 + 0.5f);
			if (!full) d->sim_pulses++;
		}
	d->sim_upd[d->marker & 63].accepted = now + d->sim_submit_ms;
	d->sim_upd[d->marker & 63].done = paint_end > end ? paint_end : end;
}

static void sim_apply(kdc_dev_t *d, kdc_rect_t r, int waveform, int full)
{
	for (int y = r.y; y < r.y + r.h; y++) {
		const uint8_t *src = d->fb + (size_t)y * d->stride;
		for (int x = r.x; x < r.x + r.w; x++) {
			size_t i = (size_t)y * d->w + x;
			int v4 = src[x] >> 4;
			float o = d->opt[i];
			if (waveform == WAVEFORM_MODE_DU4 || waveform == WAVEFORM_MODE_DU) {
				/* Pulse codes (see kdc_wfm.h): short slot DU4: 0,1 black, 14,15
				 * white; dual slot DU: 0 / 15 long, 1 / 14 short. */
				if (!full)
					continue;           /* kdc only uses FULL pulse updates */
				int dir = (v4 == 0 || v4 == 1) ? -1 : (v4 == 14 || v4 == 15) ? 1 : 0;
				int lng = waveform == WAVEFORM_MODE_DU && (v4 == 0 || v4 == 15);
				if (dir) {
					const uint16_t *tab = dir < 0 ? (lng ? d->sim_next_dark_long : d->sim_next_dark)
					                              : (lng ? d->sim_next_light_long : d->sim_next_light);
					if (tab) {
						int l = (int)(o * 1023 + 0.5);
						o = tab[l] / 1023.0f;
					} else {
						o += dir * d->pulse_step * (lng ? 3 : 1);
					}
					d->sim_pulses++;
				}
			} else {
				o = src[x] / 255.0f;
			}
			o = o < 0 ? 0 : o > 1 ? 1 : o;
			d->opt[i] = o;
			d->opt8[i] = (uint8_t)(o * 255 + 0.5f);
		}
	}
}

int kdc_dev_update(kdc_dev_t *d, kdc_rect_t r, int waveform, int full,
                   uint32_t *marker, int *resolved)
{
	if (r.w <= 0 || r.h <= 0 || r.x < 0 || r.y < 0 || r.x + r.w > d->w || r.y + r.h > d->h) {
		errno = EINVAL;
		return -1;
	}
	if (d->hw == KDC_HW_PW5 && waveform == WAVEFORM_MODE_DU4) {
		errno = ENOTSUP;        /* the driver would run INIT instead */
		return -1;
	}
	if (++d->marker == 0)
		d->marker = 1;
	if (marker) *marker = d->marker;
	if (d->sim) {
		if (d->sim_async) sim_apply_async(d, r, waveform, full);
		else sim_apply(d, r, waveform, full);
		if (resolved) *resolved = waveform;
		if (kdc_dev_sim_override && waveform == WAVEFORM_MODE_GC16) kdc_dev_sim_warm_flash++;
		return 0;
	}
	if (d->hw == KDC_HW_PW5) {
		struct hwtcon_update_data h;
		memset(&h, 0, sizeof h);        /* no flags: dithering would change values */
		h.update_region.top = (uint32_t)r.y;
		h.update_region.left = (uint32_t)r.x;
		h.update_region.width = (uint32_t)r.w;
		h.update_region.height = (uint32_t)r.h;
		h.waveform_mode = (uint32_t)waveform;
		h.update_mode = full ? UPDATE_MODE_FULL : UPDATE_MODE_PARTIAL;
		h.update_marker = d->marker;
		h.hist_bw_waveform_mode = WAVEFORM_MODE_DU;
		h.hist_gray_waveform_mode = WAVEFORM_MODE_GC16;
		if (resolved) *resolved = waveform;
		return xioctl(d->fd, HWTCON_SEND_UPDATE, &h) < 0 ? -1 : 0;
	}
	struct mxcfb_update_data u;
	memset(&u, 0, sizeof u);
	u.update_region.top = (uint32_t)r.y;
	u.update_region.left = (uint32_t)r.x;
	u.update_region.width = (uint32_t)r.w;
	u.update_region.height = (uint32_t)r.h;
	u.waveform_mode = (uint32_t)waveform;
	u.update_mode = full ? UPDATE_MODE_FULL : UPDATE_MODE_PARTIAL;
	u.update_marker = d->marker;
	u.temp = TEMP_USE_AMBIENT;
	u.hist_bw_waveform_mode = WAVEFORM_MODE_DU;
	u.hist_gray_waveform_mode = WAVEFORM_MODE_GC16;
	if (xioctl(d->fd, MXCFB_SEND_UPDATE, &u) < 0)
		return -1;
	/* The Lab126 driver writes the resolved slot back (queue scheme). */
	if (resolved) *resolved = (int)u.waveform_mode;
	return 0;
}

int kdc_dev_wait(kdc_dev_t *d, uint32_t marker)
{
	if (d->sim) {
		if (d->sim_async) sim_sleep_until(d->sim_upd[marker & 63].done);
		return 0;
	}
	struct mxcfb_update_marker_data m = { marker, 0 };
	/* Note: the fb core holds fb_info->lock for the whole wait, so only the
	 * display thread may call this. */
	return xioctl(d->fd, MXCFB_WAIT_FOR_UPDATE_COMPLETE, &m) < 0 ? -1 : 0;
}

int kdc_dev_wait_submitted(kdc_dev_t *d, uint32_t marker)
{
	if (d->sim) {
		if (!d->sim_async) return 0;
		sim_sleep_until(d->sim_upd[marker & 63].accepted);
		/* The fb must not have changed while the driver was reading it. */
		for (int y = 0; y < d->h; y++)
			for (int x = 0; x < d->w; x++)
				d->sim_violations += d->fb[(size_t)y * d->stride + x] != d->sim_wb[(size_t)y * d->w + x];
		return 0;
	}
	return xioctl(d->fd, MXCFB_WAIT_FOR_UPDATE_SUBMISSION, &marker) < 0 ? -1 : 0;
}

static volatile int warm_fd = -1;
static volatile int32_t warm_back = TEMP_USE_AMBIENT;   /* what ends the override */

/*
 * hwtcon has no "measured temperature" setting: it takes TEMP_USE_AMBIENT for
 * 4096 C. So the value from before is kept and put back, unless something else
 * has set the temperature meanwhile. A note in /tmp covers a killed process.
 */
static void boot_id(char *b, size_t n)
{
	FILE *f = fopen("/proc/sys/kernel/random/boot_id", "r");
	if (!f || !fgets(b, (int)n, f)) snprintf(b, n, "unknown");
	b[strcspn(b, "\n")] = 0;
	if (f) fclose(f);
}

static int pw5_set_temperature(kdc_dev_t *d, int celsius)
{
	int32_t now, t = celsius;
	char id[64], was[64];
	int back = 0, set = 0;
	if (xioctl(d->fd, MXCFB_GET_TEMPERATURE, &now) < 0)
		return -1;
	boot_id(id, sizeof id);
	FILE *f = fopen(kdc_dev_pw5_note, "r");
	int have = f && fscanf(f, "%63s %d %d", was, &back, &set) == 3 && !strcmp(was, id) && set == now;
	if (f) fclose(f);
	if (celsius == TEMP_USE_AMBIENT) {
		t = back;
		if (have && xioctl(d->fd, MXCFB_SET_TEMPERATURE, &t) < 0)
			return -1;
		warm_fd = -1;
		unlink(kdc_dev_pw5_note);
		return 0;
	}
	if (!have) back = now;
	f = fopen(kdc_dev_pw5_note, "w");
	if (!f) return -1;              /* no way back after a kill: leave it alone */
	int bad = fprintf(f, "%s %d %d\n", id, back, celsius) < 0;
	if ((fclose(f) != 0) | bad) return -1;
	warm_back = back;
	warm_fd = d->fd;
	return xioctl(d->fd, MXCFB_SET_TEMPERATURE, &t) < 0 ? -1 : 0;
}

int kdc_dev_set_temperature(kdc_dev_t *d, int celsius)
{
	const int ambient = celsius == TEMP_USE_AMBIENT;
	if (d->sim) { kdc_dev_sim_override = ambient ? 0 : celsius; return 0; }
	if (d->hw == KDC_HW_PW5) return pw5_set_temperature(d, celsius);
	int32_t t = celsius;
	if (!ambient) { warm_back = TEMP_USE_AMBIENT; warm_fd = d->fd; }
	if (xioctl(d->fd, MXCFB_SET_TEMPERATURE, &t) < 0 && !(ambient && errno == EINVAL))
		return -1;
	if (ambient) warm_fd = -1;
	return 0;
}

void kdc_crash_restore(void)
{
	int32_t t = warm_back;
	if (warm_fd >= 0) xioctl(warm_fd, MXCFB_SET_TEMPERATURE, &t);
}

/* The driver unpacks the waveform to the start of its reserved memory, which
 * isn't system RAM, so the kernel lets it be mapped. Read-only. */
static int pw5_waveform_mem(uint8_t **buf, size_t *len, char *err, size_t errlen)
{
	unsigned at = 0, end = 0;
	char name[128] = "";
	kdc_wfm5_info_t w;
	FILE *f = fopen(kdc_dev_pw5_reserved, "r");
	int n = f ? fscanf(f, "%x %x", &at, &end) : 0;
	if (f) fclose(f);
	if (n != 2 || !at || (at & 4095) || end - at != KDC_WFM5_SIZE)
		return fail(err, errlen, "%s: no address", kdc_dev_pw5_reserved);
	f = fopen(kdc_dev_pw5_version, "r");
	if (f && !fgets(name, sizeof name, f)) name[0] = 0;
	if (f) fclose(f);
	int fd = open(kdc_dev_mem, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return fail(err, errlen, "%s: %s", kdc_dev_mem, strerror(errno));
	const volatile uint32_t *m = mmap(NULL, KDC_WFM5_SIZE, PROT_READ, MAP_SHARED, fd, (off_t)at);
	int e = errno;
	close(fd);
	if (m == MAP_FAILED)
		return fail(err, errlen, "%s at 0x%x: %s", kdc_dev_mem, at, strerror(e));
	uint32_t *b = malloc(KDC_WFM5_SIZE);
	/* Mapped like device registers: whole aligned words only, no memcpy. */
	for (size_t i = 0; b && i < KDC_WFM5_SIZE / 4; i++) b[i] = m[i];
	munmap((void *)m, KDC_WFM5_SIZE);
	if (!b)
		return fail(err, errlen, "out of memory");
	if (kdc_wfm5_parse((uint8_t *)b, KDC_WFM5_SIZE, &w, err, errlen) < 0) {
		free(b);
		return -1;
	}
	if (!w.name[0] || strncmp(name, w.name, strlen(w.name))) {
		free(b);
		return fail(err, errlen, "the waveform in memory is not the one the driver names");
	}
	*buf = (uint8_t *)b;
	*len = kdc_wfm5_length(*buf, KDC_WFM5_SIZE);
	return 0;
}

int kdc_dev_pw5_waveform(uint8_t **buf, size_t *len, char *err, size_t errlen)
{
	char a[160], b[300];
	if (pw5_waveform_mem(buf, len, a, sizeof a) == 0 ||
	    kdc_wfm5_read(kdc_dev_pw5_wfm_param, buf, len, b, sizeof b) == 0)
		return 0;
	return fail(err, errlen, "%s; %s", a, b);
}

int kdc_dev_temperature(kdc_dev_t *d, int *celsius)
{
	if (d->sim) {
		*celsius = kdc_dev_sim_override ? kdc_dev_sim_override : d->sim_temperature ? d->sim_temperature : 25;
		return 0;
	}
	int32_t t = 0;
	if (xioctl(d->fd, MXCFB_GET_TEMPERATURE, &t) < 0)
		return -1;
	*celsius = t;
	return 0;
}

int kdc_dev_set_pwrdown(kdc_dev_t *d, int ms)
{
	if (d->sim) return 0;
	if (!d->have_saved_pwrdown) {
		int32_t cur = 0;
		if (xioctl(d->fd, MXCFB_GET_PWRDOWN_DELAY, &cur) == 0) {
			/* "never", which hwtcon could not be set back to */
			if (d->hw == KDC_HW_PW5 && cur < 0) return 0;
			d->saved_pwrdown = cur;
			d->have_saved_pwrdown = 1;
		}
	}
	int32_t v = ms;
	return xioctl(d->fd, MXCFB_SET_PWRDOWN_DELAY, &v);
}

int kdc_dev_restore_pwrdown(kdc_dev_t *d)
{
	if (d->sim || !d->have_saved_pwrdown) return 0;
	int32_t v = d->saved_pwrdown;
	d->have_saved_pwrdown = 0;
	return xioctl(d->fd, MXCFB_SET_PWRDOWN_DELAY, &v);
}

int kdc_battery_pct(void)
{
	glob_t g;
	int pct = -1;
	if (glob("/sys/class/power_supply/*/capacity", 0, NULL, &g) == 0) {
		for (size_t i = 0; i < g.gl_pathc && pct < 0; i++) {
			FILE *f = fopen(g.gl_pathv[i], "r");
			if (!f) continue;
			int v;
			if (fscanf(f, "%d", &v) == 1 && v >= 0 && v <= 100) pct = v;
			fclose(f);
		}
		globfree(&g);
	}
	return pct;
}
