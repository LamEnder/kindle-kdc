/*
 * kdc-probe: where does the time of an EPDC update go on this Kindle?
 *
 *   kdc-probe info     read-only: kernel, module loading, /dev/mem, fb mode
 *   kdc-probe time     drives the panel with the STOCK DU waveform (plain
 *                      black/white stripes) and times it, in the current
 *                      rotation and in the panel's native one
 *
 *   kdc-probe edges    a still test picture: do pale outlines in black go away
 *                      with an extra stock DU push, and how wide must it be
 *
 *   kdc-probe grays A.pgm B.pgm   a still picture in black/white dots and in
 *                      the stock waveform's 4 gray shades, tap by tap
 *
 *   kdc-probe queue    update rate of a video-sized area with one picture
 *                      buffer (each update waits for the one before) and with
 *                      two (the next one is queued already)
 *
 *   kdc-probe load     the same with one buffer while the processor is as busy
 *                      as in playback (nice -10), with the kernel's copy worker
 *                      pxp_dispatch at its own priority and at -15; its
 *                      priority is put back afterwards
 *
 *   kdc-probe warm     the same moving shapes with the driver told that the panel
 *                      is warmer than it is, which shortens the drive: less
 *                      smear, but does the ink still finish? Tap by tap
 *   kdc-probe pw5      Paperwhite 5 only, the one test there besides "info":
 *                      length of a change, whether updates really overlap, and
 *                      updates per second (about 15 s). "pw5 FILE" also
 *                      saves a copy of the loaded waveform
 *
 *   kdc-probe ambient  back to the measured temperature ("warm" does so too)
 *
 * "time", "edges", "grays", "warm", "queue" and "load" need the UI paused (kdc-session.sh pause) and the stock waveform
 * loaded (kdc-pulse.sh restore). It puts the fb mode and contents back.
 *
 * What it answers:
 *  - submit: SEND_UPDATE until the driver has merged the update into the
 *    working buffer (PXP passes + locks + I2C temperature reads). This bounds
 *    the update rate if updates may overlap.
 *  - serial vs overlap: the same N stripe flips, waiting for each to complete
 *    or only for each to be submitted. In PARTIAL mode only changed pixels
 *    should claim a LUT, so overlapped flips run in parallel; if they
 *    collided instead, the overlapped run would take as long as the serial one.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/fb.h>
#include <linux/input.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <dirent.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>

#include "kdc.h"
#include "kdc_dev.h"
#include "kdc_plan.h"
#include "font.h"
#include "mxcfb_pw4.h"
#include "probe_pw5.h"

#define STRIPES 8

static volatile sig_atomic_t stop;
static void on_sig(int s) { (void)s; stop = 1; }

static double now_ms(void)
{
	struct timespec t;
	clock_gettime(CLOCK_MONOTONIC, &t);
	return t.tv_sec * 1e3 + t.tv_nsec / 1e6;
}

static void show_file(const char *name, const char *path)
{
	char b[256] = "";
	int fd = open(path, O_RDONLY);
	ssize_t n = fd < 0 ? -1 : read(fd, b, sizeof b - 1);
	if (n < 0) snprintf(b, sizeof b, "(%s)", strerror(errno));
	b[strcspn(b, "\n")] = 0;
	if (fd >= 0) close(fd);
	printf("%-18s %s\n", name, b);
}

static int info(void)
{
	struct utsname u;
	if (uname(&u) == 0)
		printf("%-18s %s %s\n", "kernel", u.release, u.version);
	show_file("modules_disabled", "/proc/sys/kernel/modules_disabled");
	show_file("kptr_restrict", "/proc/sys/kernel/kptr_restrict");
	show_file("governor", "/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor");
	show_file("cpu kHz", "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq");
	show_file("cpu max kHz", "/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq");
	printf("%-18s %s\n", "config.gz", access("/proc/config.gz", R_OK) ? "no" : "yes");
	int fd = open("/dev/mem", O_RDONLY);   /* opened only, never read */
	printf("%-18s %s\n", "/dev/mem", fd < 0 ? strerror(errno) : "opens");
	if (fd >= 0) close(fd);

	FILE *f = fopen("/proc/kallsyms", "r");
	char line[512];
	while (f && fgets(line, sizeof line, f))
		if (strstr(line, " use_cmap\n") || strstr(line, " epdc_submit_work_func\n"))
			printf("%-18s %s", "kallsyms", line);
	if (f) fclose(f);

	fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
	struct fb_var_screeninfo v;
	struct fb_fix_screeninfo x;
	if (fd < 0 || ioctl(fd, FBIOGET_VSCREENINFO, &v) || ioctl(fd, FBIOGET_FSCREENINFO, &x)) {
		perror("/dev/fb0");
		return 1;
	}
	printf("%-18s %ux%u rotate %u, %u bpp, grayscale %u, stride %u, yoffset %u, visual %u\n",
	       "fb", v.xres, v.yres, v.rotate, v.bits_per_pixel, v.grayscale,
	       x.line_length, v.yoffset, x.visual);
	printf("%-18s %.16s\n", "driver", x.id);
	if (!strncmp(x.id, "hwtcon", 6)) {
		show_file("waveform file", kdc_dev_pw5_wfm_param);
		show_file("waveform name", kdc_dev_pw5_version);
		show_file("driver memory", kdc_dev_pw5_reserved);
		show_file("driver temp", "/proc/hwtcon/temp");
	}
	printf("%-18s %d%%\n", "battery", kdc_battery_pct());
	close(fd);
	return 0;
}

static int submit(kdc_dev_t *d, kdc_rect_t r, int wfm, int full, uint32_t *m)
{
	if (kdc_dev_update(d, r, wfm, full, m, NULL) < 0) {
		perror("SEND_UPDATE");
		return -1;
	}
	return 0;
}

static int wait_submitted(kdc_dev_t *d, uint32_t m)
{
	if (kdc_dev_wait_submitted(d, m) < 0) {
		perror("WAIT_FOR_UPDATE_SUBMISSION");
		return -1;
	}
	return 0;
}

static void stripe(kdc_dev_t *d, int i, int v)
{
	int y0 = d->h * i / STRIPES, y1 = d->h * (i + 1) / STRIPES;
	for (int y = y0; y < y1; y++)
		memset(d->fb + (size_t)y * d->stride, v, (size_t)d->w);
}

/* Flips all stripes to v one after the other. Returns total ms, or -1. */
static double flip(kdc_dev_t *d, int v, int overlap, int full_area, double *sub, double *submax)
{
	uint32_t m[STRIPES];
	double t0 = now_ms(), s = 0, mx = 0;
	for (int i = 0; i < STRIPES; i++) {
		int y0 = d->h * i / STRIPES, y1 = d->h * (i + 1) / STRIPES;
		kdc_rect_t r = full_area ? (kdc_rect_t){ 0, 0, d->w, d->h }
		                         : (kdc_rect_t){ 0, y0, d->w, y1 - y0 };
		stripe(d, i, v);
		double a = now_ms();
		if (submit(d, r, WAVEFORM_MODE_DU, 0, &m[i]) || wait_submitted(d, m[i]))
			return -1;
		a = now_ms() - a;
		s += a;
		if (a > mx) mx = a;
		if (!overlap && kdc_dev_wait(d, m[i]))
			return -1;
	}
	for (int i = 0; overlap && i < STRIPES; i++)
		if (kdc_dev_wait(d, m[i]))
			return -1;
	*sub = s / STRIPES;
	*submax = mx;
	return now_ms() - t0;
}

static int run(kdc_dev_t *d, const char *name)
{
	uint32_t m;
	double sub, mx, t;
	printf("\n%s: %dx%d, stride %d\n", name, d->w, d->h, d->stride);
	for (int i = 0; i < STRIPES; i++) stripe(d, i, 0xFF);
	if (submit(d, (kdc_rect_t){ 0, 0, d->w, d->h }, WAVEFORM_MODE_GC16, 1, &m) || kdc_dev_wait(d, m))
		return -1;
	int v = 0;
	for (int area = 1; area >= 0; area--)
		for (int overlap = 0; overlap <= 1; overlap++)
			for (int rep = 0; rep < 2; rep++, v ^= 0xFF) {
				if (stop) return -1;
				t = flip(d, v, overlap, area, &sub, &mx);
				if (t < 0) return -1;
				printf("  %-13s %-8s to %s: submit avg %5.1f max %5.1f ms, %d flips in %6.1f ms\n",
				       area ? "full screen" : "stripe only", overlap ? "overlap" : "serial",
				       v ? "white" : "black", sub, mx, STRIPES, t);
				fflush(stdout);
			}
	return 0;
}

static int open_dev(kdc_dev_t *d)
{
	kdc_config_t c;
	char err[200];
	kdc_config_default(&c);
	if (kdc_dev_open(d, &c, err, sizeof err) < 0) {
		fprintf(stderr, "%s\n", err);
		return -1;
	}
	if (d->inverted) {
		fprintf(stderr, "night mode is on; turn it off first\n");
		return -1;
	}
	return 0;
}

static int timing(void)
{
	kdc_dev_t d;
	struct fb_var_screeninfo old, v;
	int r = 1, changed = 0, temp = 0;
	if (open_dev(&d)) return 1;
	int bat = kdc_battery_pct();
	kdc_dev_temperature(&d, &temp);
	printf("battery %d%%, panel %d C\n", bat, temp);
	if (bat >= 0 && bat <= 50) {
		fprintf(stderr, "charge above 50%% first: the driver adds a slow pass at low battery\n");
		goto out_close;
	}
	uint8_t *save = malloc(d.map_len);
	if (!save || ioctl(d.fd, FBIOGET_VSCREENINFO, &old)) { perror("setup"); free(save); goto out_close; }
	memcpy(save, d.map, d.map_len);
	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);
	signal(SIGHUP, on_sig);
	kdc_dev_set_pwrdown(&d, 1000);

	char name[48];
	snprintf(name, sizeof name, "current rotation (%u)", old.rotate);
	int bad = run(&d, name);
	if (!bad && old.rotate != FB_ROTATE_UR) {
		v = old;
		v.rotate = FB_ROTATE_UR;
		v.xoffset = v.yoffset = 0;
		v.activate = FB_ACTIVATE_NOW;
		if (ioctl(d.fd, FBIOPUT_VSCREENINFO, &v)) {
			perror("FBIOPUT_VSCREENINFO");
			bad = 1;
		} else {
			kdc_dev_t n;
			changed = 1;
			bad = open_dev(&n) ? 1 : run(&n, "native rotation (0)");
			if (n.fd >= 0) kdc_dev_close(&n);
		}
	}
	r = bad ? 1 : 0;

	if (changed) {
		old.activate = FB_ACTIVATE_NOW;
		if (ioctl(d.fd, FBIOPUT_VSCREENINFO, &old)) { perror("restoring the fb mode"); r = 1; }
	}
	memcpy(d.map, save, d.map_len);
	uint32_t m;
	if (submit(&d, (kdc_rect_t){ 0, 0, d.w, d.h }, WAVEFORM_MODE_GC16, 1, &m) == 0)
		kdc_dev_wait(&d, m);
	kdc_dev_restore_pwrdown(&d);
	free(save);
out_close:
	kdc_dev_close(&d);
	return r;
}

/* The other tests talk to the PW4's driver directly. */
static int is_hwtcon(void)
{
	struct fb_fix_screeninfo x;
	int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
	int r = fd >= 0 && ioctl(fd, FBIOGET_FSCREENINFO, &x) == 0 && !strncmp(x.id, "hwtcon", 6);
	if (fd >= 0) close(fd);
	return r;
}

static int pw5(const char *copy)
{
	kdc_dev_t d;
	pw5_result_t o;
	uint32_t m;
	if (open_dev(&d)) return 1;
	int bat = kdc_battery_pct();
	printf("battery %d%%\n", bat);
	if (d.hw != KDC_HW_PW5 || (bat >= 0 && bat <= 50)) {
		fprintf(stderr, d.hw != KDC_HW_PW5 ? "this is not a Paperwhite 5\n"
		        : "charge above 50%% first: the driver adds a slow pass at low battery\n");
		kdc_dev_close(&d);
		return 1;
	}
	size_t n = (size_t)d.stride * d.h;
	uint8_t *save = malloc(n);
	if (!save) { kdc_dev_close(&d); return 1; }
	memcpy(save, d.fb, n);
	signal(SIGINT, on_sig);
	signal(SIGTERM, on_sig);
	signal(SIGHUP, on_sig);
	kdc_dev_set_pwrdown(&d, 1000);
	int r = pw5_probe(&d, &o, &stop, copy) < 0;
	memcpy(d.fb, save, n);
	if (submit(&d, (kdc_rect_t){ 0, 0, d.w, d.h }, WAVEFORM_MODE_GC16, 1, &m) == 0)
		kdc_dev_wait(&d, m);
	kdc_dev_restore_pwrdown(&d);
	free(save);
	kdc_dev_close(&d);
	return r;
}

/* Update n flips every 12th pixel, so none is touched again while it is still
 * driven. After 24 updates all are white again. */
static void dots(uint8_t *fb, int stride, kdc_rect_t r, int n)
{
	uint8_t row[2048];
	for (int i = 0; i < r.w + 12; i++) {
		int p = i % 12;                     /* flips so far: updates p, p + 12, ... <= n */
		row[i] = (n >= p && ((n - p) / 12 + 1) & 1) ? 0x00 : 0xFF;
	}
	for (int y = 0; y < r.h; y++)
		memcpy(fb + (size_t)(r.y + y) * stride + r.x, row + y * 5 % 12, (size_t)r.w);
}

static int rate(kdc_dev_t *d, uint32_t phys, int two, int steps)
{
	const kdc_rect_t r = { 128, 0, 815, d->h };
	uint32_t m[2] = { 0 }, last = 0;
	double t0 = now_ms(), prev = t0, draw = 0, send = 0, worst = 0;
	for (int n = 0; n < steps && !stop; n++) {
		size_t at = two ? (size_t)(1 + (n & 1)) * 1536 * (size_t)d->stride : 0;
		double a = now_ms();
		dots(two ? d->map + at : d->fb, d->stride, r, n);
		double b = now_ms();
		struct mxcfb_update_data u = {
			.update_region = { (uint32_t)r.y, (uint32_t)r.x, (uint32_t)r.w, (uint32_t)r.h },
			.waveform_mode = WAVEFORM_MODE_A2, .update_mode = UPDATE_MODE_PARTIAL,
			.update_marker = ++d->marker, .temp = TEMP_USE_AMBIENT,
			.hist_bw_waveform_mode = WAVEFORM_MODE_DU, .hist_gray_waveform_mode = WAVEFORM_MODE_GC16,
		};
		if (two) {
			u.flags = 0x100;                /* EPDC_FLAG_USE_ALT_BUFFER */
			u.alt_buffer_data = (struct mxcfb_alt_buffer_data){ phys + (uint32_t)at, (uint32_t)d->stride,
			                                                    (uint32_t)d->h, u.update_region };
		}
		if (ioctl(d->fd, MXCFB_SEND_UPDATE, &u) < 0) { perror("SEND_UPDATE"); return -1; }
		last = m[n & 1] = d->marker;
		double c = now_ms();
		/* two: the older one is done, its buffer is free for the next frame */
		if ((!two || n) && wait_submitted(d, m[two ? ~n & 1 : n & 1])) return -1;
		double e = now_ms();
		draw += b - a;
		send += c - b;
		if (n > 1 && e - prev > worst) worst = e - prev;
		prev = e;
	}
	if (wait_submitted(d, last)) return -1;
	double t = now_ms() - t0;
	printf("  %-12s %5.1f ms per update = %4.1f per second (longest %.0f ms; drawing %.1f, sending %.1f ms)\n",
	       two ? "two buffers" : "one buffer", t / steps, 1000 * steps / t, worst, draw / steps, send / steps);
	fflush(stdout);
	return kdc_dev_wait(d, last) < 0 ? -1 : 0;
}

/* Kernel thread by name (it has no command line), or 0. */
static pid_t kthread_pid(const char *name)
{
	DIR *dir = opendir("/proc");
	struct dirent *e;
	pid_t pid = 0;
	while (dir && !pid && (e = readdir(dir))) {
		char p[300], c[32] = "";
		if (e->d_name[0] < '1' || e->d_name[0] > '9') continue;
		snprintf(p, sizeof p, "/proc/%s/comm", e->d_name);
		FILE *f = fopen(p, "r");
		if (!f) continue;
		if (fgets(c, sizeof c, f)) c[strcspn(c, "\n")] = 0;
		fclose(f);
		if (!strcmp(c, name)) pid = (pid_t)atoi(e->d_name);
	}
	if (dir) closedir(dir);
	return pid;
}

/* A child that uses 27 ms of processor time per 33.3 ms, like 640x360 video. */
static pid_t busy_start(void)
{
	pid_t parent = getpid(), p = fork();
	if (p) return p;
	signal(SIGINT, SIG_DFL);
	signal(SIGTERM, SIG_DFL);
	signal(SIGHUP, SIG_DFL);
	prctl(PR_SET_PDEATHSIG, SIGKILL);
	if (getppid() != parent) _exit(0);
	static uint8_t a[1 << 19], b[1 << 19];
	double next = now_ms();
	for (;;) {
		struct timespec c;
		clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &c);
		double end = c.tv_sec * 1e3 + c.tv_nsec / 1e6 + 27, t;
		do {
			for (int i = 0; i < (1 << 16); i++) a[i * 8] = (uint8_t)(b[i * 8 + 1] * 3 + a[i * 8]);
			clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &c);
		} while (c.tv_sec * 1e3 + c.tv_nsec / 1e6 < end);
		next += 1000 / 30.0;
		t = now_ms();
		if (next > t) {
			struct timespec ts = { 0, (long)((next - t) * 1e6) };
			nanosleep(&ts, NULL);
		} else {
			next = t;
		}
	}
}

static int queue_test(int load)
{
	kdc_dev_t d;
	struct fb_fix_screeninfo x;
	struct fb_var_screeninfo v;
	uint32_t m;
	int bad = 0, temp = 0;
	if (open_dev(&d)) return 1;
	uint8_t *save = malloc(d.map_len);
	if (!save || ioctl(d.fd, FBIOGET_FSCREENINFO, &x) || ioctl(d.fd, FBIOGET_VSCREENINFO, &v) ||
	    v.yoffset || v.xoffset || d.w < 943 || d.map_len < (size_t)3 * 1536 * (size_t)d.stride) {
		fprintf(stderr, "unexpected framebuffer layout; nothing done\n");
		free(save);
		kdc_dev_close(&d);
		return 1;
	}
	memcpy(save, d.map, d.map_len);
	kdc_dev_temperature(&d, &temp);
	kdc_dev_set_pwrdown(&d, 1000);
	printf("panel %d C, battery %d%%\n", temp, kdc_battery_pct());
	pid_t worker = load ? kthread_pid("pxp_dispatch") : 0, child = 0;
	int was = worker ? getpriority(PRIO_PROCESS, (id_t)worker) : 0;
	if (load && (!worker || setpriority(PRIO_PROCESS, 0, -10))) {
		fprintf(stderr, "no pxp_dispatch, or no right to set priorities\n");
		bad = 1;
	}
	for (int rep = 0; rep < (load ? 5 : 4) && !bad && !stop; rep++) {
		if (load) {
			int prio = rep && !(rep & 1) ? -15 : was;
			if (setpriority(PRIO_PROCESS, (id_t)worker, prio)) { perror("setpriority"); bad = 1; break; }
			if (rep == 1 && (child = busy_start()) < 0) { perror("fork"); child = 0; bad = 1; break; }
			printf("%s, worker at %d:\n", child ? "busy" : "idle", prio);
		}
		memset(d.fb, 0xFF, (size_t)d.h * d.stride);
		bad = submit(&d, (kdc_rect_t){ 0, 0, d.w, d.h }, WAVEFORM_MODE_GC16, 1, &m) || kdc_dev_wait(&d, m) ||
		      rate(&d, (uint32_t)x.smem_start, !load && rep & 1, 96);
		struct timespec ts = { 2, 0 };      /* time to look for dots left behind */
		nanosleep(&ts, NULL);
	}
	if (child) { kill(child, SIGKILL); waitpid(child, NULL, 0); }
	if (worker) {
		setpriority(PRIO_PROCESS, (id_t)worker, was);
		printf("worker's priority is back at %d\n", getpriority(PRIO_PROCESS, (id_t)worker));
	}
	memcpy(d.map, save, d.map_len);
	if (submit(&d, (kdc_rect_t){ 0, 0, d.w, d.h }, WAVEFORM_MODE_GC16, 1, &m) == 0) kdc_dev_wait(&d, m);
	kdc_dev_restore_pwrdown(&d);
	free(save);
	kdc_dev_close(&d);
	return bad || stop;
}

/* Four quarters get the same history: a black disc that grows and shrinks as
 * in video, with A2, and leaves its old edges behind as pale rings. Then
 *   A nothing   B the pixels right at old edges   C two pixels wider   D all black
 * are pushed toward black: 0x00 -> 0x11 with A2 drives nothing, 0x11 -> 0x00
 * with DU drives black only (both seen in the stock PW4 waveform). */
static int whole(kdc_dev_t *d, int wfm, int full)
{
	uint32_t m;
	return submit(d, (kdc_rect_t){ 0, 0, d->w, d->h }, wfm, full, &m) || kdc_dev_wait(d, m) ? -1 : 0;
}

/* The touchscreen, grabbed so that the paused UI doesn't get the taps later. */
static int touch_open(void)
{
	for (int i = 0; i < 16; i++) {
		char path[40];
		unsigned long bits[(ABS_MAX + 1) / (8 * sizeof(long)) + 1] = { 0 };
		snprintf(path, sizeof path, "/dev/input/event%d", i);
		int fd = open(path, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
		if (fd < 0) continue;
		if (ioctl(fd, EVIOCGBIT(EV_ABS, sizeof bits), bits) >= 0 &&
		    (bits[ABS_MT_POSITION_X / (8 * sizeof(long))] >> (ABS_MT_POSITION_X % (8 * sizeof(long))) & 1)) {
			ioctl(fd, EVIOCGRAB, 1);
			return fd;
		}
		close(fd);
	}
	return -1;
}

/* Waits for a new tap to end; 0 = tapped, -1 = stopped or timed out. */
static int wait_tap(int fd, int secs)
{
	struct input_event ev;
	double end = now_ms() + secs * 1e3;
	int down = 0;
	usleep(400 * 1000);
	while (read(fd, &ev, sizeof ev) == (ssize_t)sizeof ev) { }   /* earlier touches */
	while (!stop && now_ms() < end) {
		struct pollfd p = { fd, POLLIN, 0 };
		if (poll(&p, 1, 200) <= 0) continue;
		while (read(fd, &ev, sizeof ev) == (ssize_t)sizeof ev) {
			if (ev.type != EV_ABS || ev.code != ABS_MT_TRACKING_ID) continue;
			if (ev.value >= 0) down = 1;
			else if (down) return 0;
		}
	}
	return -1;
}

static int edges(int sim)
{
	static const int radius[] = { 70, 120, 100, 160, 140, 190, 170, 225 };
	const int steps = (int)(sizeof radius / sizeof *radius), label_h = 90;
	kdc_config_t c;
	kdc_config_default(&c);
	c.sim = sim;
	char err[256];
	kdc_dev_t d;
	if (kdc_dev_open(&d, &c, err, sizeof err) < 0) { fprintf(stderr, "%s\n", err); return 1; }
	int batt = kdc_battery_pct(), temp = 25;
	kdc_dev_temperature(&d, &temp);
	if (!sim && batt >= 0 && batt <= 55 && temp <= 18) {
		fprintf(stderr, "battery %d%% at %d C: charge first\n", batt, temp);
		kdc_dev_close(&d);
		return 1;
	}
	const int w = d.w, h = d.h, qw = w / 2, qh = h / 2;
	const uint8_t K = d.inverted ? 0xFF : 0, W = (uint8_t)~K;
	size_t n = (size_t)w * h;
	uint8_t *img = malloc(n), *edge = calloc(1, n);
	if (!img || !edge) return 1;
	int scale = qw < qh ? qw : qh - label_h, bad = 0;
	int touch = sim ? -1 : touch_open();
	if (!sim && touch < 0) { fprintf(stderr, "no touchscreen found\n"); kdc_dev_close(&d); return 1; }
	memset(img, 1, n);                          /* 1 = white */
	if (!sim) {
		text(img, w, w / 2 - 22 * (w / 40), h / 2 - 5 * (w / 40), w / 40 * 4, "TAP", 0);
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++)
				d.fb[(size_t)y * d.stride + x] = img[(size_t)y * w + x] ? W : K;
		bad = whole(&d, WAVEFORM_MODE_GC16, 1);
		printf("waiting for a tap\n");
		fflush(stdout);
		if (bad || wait_tap(touch, 2700)) {
			printf("no tap, stopping\n");
			stop = 1;
		}
		memset(img, 1, n);
	}
	text(img, w, qw - 13 * 20, 15, 10, "1 TAP", 0);
	static const char *name[4] = { "A", "B", "C", "D" };
	for (int q = 0; q < 4; q++)
		text(img, w, (q & 1) * qw + 20, (q >> 1) * qh + 15, 12, name[q], 0);
	for (int i = -1; i < steps && !stop && !bad; i++) {
		for (int y = 0; i >= 0 && y < h; y++)
			for (int x = 0; x < w; x++) {
				int cx = x % qw - qw / 2, cy = y % qh - (qh + label_h) / 2;
				if (y % qh < label_h || x >= 2 * qw || y >= 2 * qh) continue;
				int rr = radius[i] * scale / 536;
				img[(size_t)y * w + x] = cx * cx + cy * cy >= rr * rr;
			}
		for (int y = 1; y < h - 1; y++)
			for (int x = 1; x < w - 1; x++) {
				size_t o = (size_t)y * w + x;
				if (img[o] != img[o - 1] || img[o] != img[o + 1] ||
				    img[o] != img[o - w] || img[o] != img[o + w]) edge[o] = 1;
			}
		for (int y = 0; y < h; y++)
			for (int x = 0; x < w; x++)
				d.fb[(size_t)y * d.stride + x] = img[(size_t)y * w + x] ? W : K;
		bad = whole(&d, i < 0 ? WAVEFORM_MODE_GC16 : WAVEFORM_MODE_A2, i < 0);
	}
	printf("picture 1 drawn at %d C\n", temp);
	fflush(stdout);
	if (!sim && !stop && wait_tap(touch, 2700)) stop = 1;
	long pushed[4] = { 0 };
	double t0 = now_ms();
	for (int y = 0; y < h && !bad && !stop; y++)
		for (int x = 0; x < w; x++) {
			size_t o = (size_t)y * w + x;
			int q = (y >= qh) * 2 + (x >= qw), reach = q == 2 ? 2 : 0, hit = q == 3;
			if (img[o] || q == 0 || y % qh < label_h) continue;
			for (int dy = -reach; dy <= reach && !hit; dy++)
				for (int dx = -reach; dx <= reach && !hit; dx++) {
					int yy = y + dy, xx = x + dx;
					if (yy >= 0 && yy < h && xx >= 0 && xx < w) hit = edge[(size_t)yy * w + xx];
				}
			if (!hit) continue;
			d.fb[(size_t)y * d.stride + x] = K ^ 0x11;
			pushed[q]++;
		}
	if (sim) {                                  /* for checking the masks on a PC */
		FILE *f = fopen("edges.pgm", "wb");
		if (f) {
			fprintf(f, "P5 %d %d 255\n", w, h);
			for (int y = 0; y < h; y++)
				for (int x = 0; x < w; x++) {
					uint8_t v = d.fb[(size_t)y * d.stride + x];
					fputc(v == 0x11 ? 128 : v, f);
				}
			fclose(f);
		}
	}
	/* From here on finish even when stopped: 0x11 must not stay behind. */
	if (!bad) bad = whole(&d, WAVEFORM_MODE_A2, 0);
	double t1 = now_ms();
	for (int y = 15; y < 65; y++) memset(img + (size_t)y * w + qw - 13 * 20, 1, 30);
	text(img, w, qw - 13 * 20, 15, 10, "2", 0);
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++)
			d.fb[(size_t)y * d.stride + x] = img[(size_t)y * w + x] ? W : K;
	if (!bad) bad = whole(&d, WAVEFORM_MODE_DU, 0);
	printf("pushed B %ld, C %ld, D %ld pixels; prepare %.0f ms, push %.0f ms\n",
	       pushed[1], pushed[2], pushed[3], t1 - t0, now_ms() - t1);
	fflush(stdout);
	if (!sim && !stop) wait_tap(touch, 2700);
	printf("done\n");
	for (int y = 0; y < h; y++) memset(d.fb + (size_t)y * d.stride, W, (size_t)w);
	whole(&d, WAVEFORM_MODE_GC16, 1);
	free(img); free(edge);
	if (touch >= 0) close(touch);
	kdc_dev_close(&d);
	return bad ? 1 : 0;
}

static int set_temp(int32_t t)
{
	int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC), r = fd < 0 ? -1 : 0;
	if (!r && ioctl(fd, MXCFB_SET_TEMPERATURE, &t) < 0 && !(t == TEMP_USE_AMBIENT && errno == EINVAL)) r = -1;
	if (r) perror("temperature");
	if (fd >= 0) close(fd);
	return r;
}

static int panel_temp(void)
{
	int32_t t = -1;
	int fd = open("/dev/fb0", O_RDWR | O_CLOEXEC);
	if (fd >= 0) {
		if (ioctl(fd, MXCFB_GET_TEMPERATURE, &t) < 0) t = -1;
		close(fd);
	}
	return t;
}

/* A white flash at the measured temperature. */
static int fresh(void)
{
	kdc_dev_t d;
	if (open_dev(&d)) return -1;
	for (int y = 0; y < d.h; y++) memset(d.fb + (size_t)y * d.stride, 0xFF, (size_t)d.w);
	int r = whole(&d, WAVEFORM_MODE_GC16, 1);
	kdc_dev_close(&d);
	return r;
}

static void disc(uint8_t *f, int w, int cx, int cy, int r, int y0, int y1, uint8_t v)
{
	for (int y = cy - r; y <= cy + r; y++) {
		int dx = 0;
		if (y < y0 || y >= y1) continue;
		while ((dx + 1) * (dx + 1) + (y - cy) * (y - cy) <= r * r) dx++;
		int a = cx - dx < 0 ? 0 : cx - dx, b = cx + dx >= w ? w - 1 : cx + dx;
		if (b >= a) memset(f + (size_t)y * w + a, v, (size_t)(b - a + 1));
	}
}

static int bounce(int t, int range) { t %= 2 * range; return t < range ? t : 2 * range - t; }

/* Balls over white, black and gray, and a square that changes every 2 s. */
static void shapes(uint8_t *f, int w, int h, int i, const char *label)
{
	const int top = 150, third = (h - top) / 3, r = 90;
	memset(f, 0xFF, (size_t)w * top);
	text(f, w, 30, 15, 20, label, 0);
	for (int y = 20; y < top - 20; y++) memset(f + (size_t)y * w + w - 240, i / 48 & 1 ? 0xFF : 0, 200);
	static const uint8_t back[3] = { 0xFF, 0x00, 0x80 }, ball[3] = { 0x00, 0xFF, 0x00 };
	for (int b = 0; b < 3; b++) {
		int y0 = top + b * third, y1 = b == 2 ? h : y0 + third;
		memset(f + (size_t)y0 * w, back[b], (size_t)w * (size_t)(y1 - y0));
		disc(f, w, r + bounce(i * (10 + 8 * b), w - 2 * r), y0 + r + bounce(i * 7, third - 2 * r), r, y0, y1, ball[b]);
	}
}

static int tapped(int fd, int *down)
{
	struct input_event ev;
	while (fd >= 0 && read(fd, &ev, sizeof ev) == (ssize_t)sizeof ev) {
		if (ev.type != EV_ABS || ev.code != ABS_MT_TRACKING_ID) continue;
		if (ev.value >= 0) *down = 1;
		else if (*down) return 1;
	}
	return 0;
}

static int warm(int sim)
{
	static const int32_t set[3] = { TEMP_USE_AMBIENT, 18, 21 };
	static const char *name[3] = { "1", "2", "3" };
	int bad = 0, touch = sim ? -1 : touch_open(), real = sim ? 15 : panel_temp();
	if (!sim && (touch < 0 || real < 12 || real >= 18)) {
		fprintf(stderr, "no touchscreen, or the panel (%d C) isn't at 12 to 17 C; nothing done\n", real);
		return 1;
	}
	int batt = kdc_battery_pct();
	/* kdc checks this too, but by the temperature the driver reports. */
	if (!sim && batt >= 0 && batt <= 60) { fprintf(stderr, "battery %d%%: charge first\n", batt); return 1; }
	printf("panel %d C, battery %d%%\n", real, batt);
	if (!sim) {
		kdc_dev_t d;
		if (open_dev(&d)) return 1;
		uint8_t *img = malloc((size_t)d.w * d.h);
		if (!img) return 1;
		memset(img, 0xFF, (size_t)d.w * d.h);
		text(img, d.w, d.w / 2 - 22 * (d.w / 40), d.h / 2 - 5 * (d.w / 40), d.w / 40 * 4, "TAP", 0);
		for (int y = 0; y < d.h; y++) memcpy(d.fb + (size_t)y * d.stride, img + (size_t)y * d.w, (size_t)d.w);
		free(img);
		bad = whole(&d, WAVEFORM_MODE_GC16, 1);
		kdc_dev_close(&d);
		printf("waiting for a tap\n");
		fflush(stdout);
		if (bad || wait_tap(touch, 2700)) { printf("no tap, stopping\n"); stop = 1; }
	}
	for (int run = 0; run < 6 && !bad && !stop; run++) {     /* 1 2 3, and once more */
		int n = run % 3, down = 0, i = 0;
		kdc_config_t c;
		kdc_stats_t st;
		kdc_t *k = NULL;
		kdc_config_default(&c);
		c.sim = sim;
		c.mode = KDC_MODE_STREAM;
		c.stream_hold_ms = -1;
		c.stream_repaint_ms = 2500;
		c.stream_fine_dither = 1;
		if (!sim && (set_temp(TEMP_USE_AMBIENT) || fresh() || set_temp(set[n]))) { bad = 1; break; }
		if (kdc_open(&k, &c) != KDC_OK) {
			fprintf(stderr, "kdc: %s\n", k ? kdc_last_error(k) : "no memory");
			bad = 1;
		}
		if (!bad) { printf("now showing %s (%d of 6)\n", name[n], run + 1); fflush(stdout); }
		double t0 = now_ms(), end = t0 + (sim ? 1500 : 600000);
		tapped(touch, &down);
		down = 0;
		for (; !bad && !stop && now_ms() < end; i++) {
			if (i > 24 && tapped(touch, &down)) break;
			uint8_t *f = kdc_frame_begin(k, 0);
			shapes(f, kdc_width(k), kdc_height(k), i, name[n]);
			if (kdc_frame_publish(k, NULL, 0) != KDC_OK) { fprintf(stderr, "kdc: %s\n", kdc_last_error(k)); bad = 1; }
			double left = t0 + (i + 1) * 1000 / 24.0 - now_ms();
			if (left > 0) usleep((useconds_t)(left * 1000));
			if (sim && run == 2 && i == 20) {
				FILE *o = fopen("warm.pgm", "wb");
				if (o) { fprintf(o, "P5 %d %d 255\n", kdc_width(k), kdc_height(k)); }
				uint8_t *g = malloc((size_t)kdc_width(k) * kdc_height(k));
				if (o && g) { shapes(g, kdc_width(k), kdc_height(k), i, name[n]); fwrite(g, 1, (size_t)kdc_width(k) * kdc_height(k), o); }
				free(g);
				if (o) fclose(o);
			}
		}
		if (k) {
			kdc_flush(k, 5000);
			kdc_get_stats(k, &st);
			printf("%s: %d drive frames at \"%d C\", %.0f s, %d frames, %d shown, %d merged\n", name[n], st.pulse_frames,
			       st.temperature_c, (now_ms() - t0) / 1e3, i, (int)st.frames_shown, (int)st.frames_merged);
			fflush(stdout);
			kdc_close(k);
		}
	}
	if (!sim) {
		if (set_temp(TEMP_USE_AMBIENT)) bad = 1;
		fresh();
		printf("panel temperature is measured again: %d C\n", panel_temp());
		close(touch);
	}
	return bad;
}

/* Binary 8-bit PGM of exactly w x h, NULL if it isn't one. */
static uint8_t *read_pgm(const char *path, int w, int h)
{
	int pw = 0, ph = 0, max = 0;
	size_t n = (size_t)w * h;
	uint8_t *p = malloc(n);
	FILE *f = fopen(path, "rb");
	int ok = p && f && fscanf(f, "P5 %d %d %d", &pw, &ph, &max) == 3 && fgetc(f) != EOF &&
	         pw == w && ph == h && max == 255 && fread(p, 1, n, f) == n;
	if (f) fclose(f);
	if (!ok) {
		fprintf(stderr, "%s: need a P5 PGM of %dx%d\n", path, w, h);
		free(p);
		return NULL;
	}
	return p;
}

/* Would stills look better in the 4 shades of the stock DU4 waveform than in
 * dots, and do they leave marks when the picture moves again? Shown the way
 * gmplay shows landscape video: a w x h canvas turned onto the screen. */
enum { DOTS, HALF };

/* Brightness of the 4 shades, 0..255, measured on a PW4 at 13 C from a photo.
 * Shades are mixed by these, so an area comes out as bright as it should. */
static const int shade_lum[4] = { 0, 82, 204, 255 };

static uint8_t mix(int v, int t)
{
	int i = v >= shade_lum[2] ? 2 : v >= shade_lum[1] ? 1 : 0;
	return (uint8_t)(i + ((v - shade_lum[i]) * 255 > t * (shade_lum[i + 1] - shade_lum[i])));
}

static void shades(uint8_t *out, const uint8_t *img, int w, int h, int how, const char *label, const char *right)
{
	for (int y = 0; y < h; y++)
		for (int x = 0; x < w; x++) {
			size_t o = (size_t)y * w + x;
			int v = y >= h - 100 ? x * 255 / (w - 1) : img[o], t = kdc_dither_threshold(x, y);
			out[o] = how == HALF && x >= w / 2 ? mix(v, t) : v > t ? 3 : 0;
		}
	for (int y = 0; y < 90; y++) memset(out + (size_t)y * w, 3, (size_t)w);
	text(out, w, 20, 15, 12, label, 0);
	text(out, w, w / 2 + 20, 15, 12, right, 0);
}

/* wfm2: waveform of the canvas' right half, 0 = the same as the left. */
static int show(kdc_dev_t *d, const uint8_t *s, int wfm, int wfm2, int full, const char *what)
{
	const int cw = d->h, ch = d->w;
	for (int y = 0; y < d->h; y++)
		for (int x = 0; x < d->w; x++) {
			uint8_t v = (uint8_t)(s[(size_t)(ch - 1 - x) * cw + y] * 0x55);
			d->fb[(size_t)y * d->stride + x] = d->inverted ? (uint8_t)~v : v;
		}
	double t = now_ms();
	int r;
	if (wfm2) {
		uint32_t m1, m2;
		kdc_rect_t left = { 0, 0, d->w, d->h / 2 }, right = { 0, d->h / 2, d->w, d->h - d->h / 2 };
		r = submit(d, left, wfm, full, &m1) || submit(d, right, wfm2, full, &m2) ||
		    kdc_dev_wait(d, m1) || kdc_dev_wait(d, m2) ? -1 : 0;
	} else {
		r = whole(d, wfm, full);
	}
	printf("%s: %.0f ms\n", what, now_ms() - t);
	fflush(stdout);
	return r;
}

static int grays(int sim, const char *pa, const char *pb)
{
	kdc_config_t c;
	kdc_config_default(&c);
	c.sim = sim;
	char err[256];
	kdc_dev_t d;
	if (kdc_dev_open(&d, &c, err, sizeof err) < 0) { fprintf(stderr, "%s\n", err); return 1; }
	int batt = kdc_battery_pct(), temp = 25, bad = 1;
	const int cw = d.h, ch = d.w;
	uint8_t *a = read_pgm(pa, cw, ch), *b = read_pgm(pb, cw, ch), *s = malloc((size_t)cw * ch);
	int touch = sim ? -1 : touch_open();
	kdc_dev_temperature(&d, &temp);
	if (!a || !b || !s) goto out;
	if (!sim && touch < 0) { fprintf(stderr, "no touchscreen found\n"); goto out; }
	if (!sim && batt >= 0 && batt <= 55 && temp <= 18) {
		fprintf(stderr, "battery %d%% at %d C: charge first\n", batt, temp);
		goto out;
	}
	printf("panel at %d C\n", temp);
	/* Only what gmplay does or could do: A2 between dots, DU4 to settle into
	 * grays, DU to leave them (A2 can't). Step 3 changes both halves to the
	 * same scene, so marks that only the grays leave show on the right. */
	const struct { const uint8_t *img; int how; const char *label, *right; int wfm, wfm2, full; } step[] = {
		{ a, DOTS, "1 DOTS", "", WAVEFORM_MODE_A2, 0, 0 },
		{ a, HALF, "2 DOTS", "GRAY", WAVEFORM_MODE_DU4, 0, 0 },
		{ b, DOTS, "3 CUT DOTS", "CUT GRAY", WAVEFORM_MODE_A2, WAVEFORM_MODE_DU, 0 },
		{ b, DOTS, "4 CLEAR", "", WAVEFORM_MODE_GC16, 0, 1 },
	};
	const int steps = (int)(sizeof step / sizeof *step);
	memset(s, 3, (size_t)cw * ch);
	text(s, cw, cw / 2 - 11 * (ch / 40) * 2, ch / 2 - 5 * (ch / 40) * 2, ch / 40 * 4, "TAP", 0);
	bad = show(&d, s, WAVEFORM_MODE_GC16, 0, 1, "waiting for a tap");
	if (!bad && !sim && wait_tap(touch, 2700)) stop = 1;
	memset(s, 3, (size_t)cw * ch);
	if (!bad && !stop) bad = show(&d, s, WAVEFORM_MODE_GC16, 0, 1, "white");
	for (int i = 0; i < steps && !bad && !stop; i++) {
		shades(s, step[i].img, cw, ch, step[i].how, step[i].label, step[i].right);
		bad = show(&d, s, step[i].wfm, step[i].wfm2, step[i].full, step[i].label);
		if (sim) {
			char name[32];
			snprintf(name, sizeof name, "grays%d.pgm", i + 1);
			FILE *f = fopen(name, "wb");
			if (!f) { bad = 1; break; }
			fprintf(f, "P5 %d %d 255\n", d.w, d.h);
			for (int y = 0; y < d.h; y++) fwrite(d.fb + (size_t)y * d.stride, 1, (size_t)d.w, f);
			fclose(f);
		} else if (wait_tap(touch, 2700)) {
			stop = 1;
		}
	}
	/* Also when stopped: gray must not stay behind in the working buffer. */
	memset(s, 3, (size_t)cw * ch);
	show(&d, s, WAVEFORM_MODE_GC16, 0, 1, "done");
out:
	free(a); free(b); free(s);
	if (touch >= 0) close(touch);
	kdc_dev_close(&d);
	return bad ? 1 : 0;
}

int main(int argc, char **argv)
{
	if (argc == 2 && !strcmp(argv[1], "info")) return info();
	if ((argc == 2 || argc == 3) && !strcmp(argv[1], "pw5")) return pw5(argc == 3 ? argv[2] : NULL);
	if (argc > 1 && !strstr(argv[1], "-sim") && is_hwtcon()) {
		fprintf(stderr, "on a Paperwhite 5 only \"info\" and \"pw5\" work\n");
		return 1;
	}
	if (argc == 2 && !strcmp(argv[1], "time")) return timing();
	if (argc == 2 && (!strcmp(argv[1], "queue") || !strcmp(argv[1], "load"))) {
		signal(SIGINT, on_sig);
		signal(SIGTERM, on_sig);
		signal(SIGHUP, on_sig);
		return queue_test(argv[1][0] == 'l');
	}
	if (argc == 2 && !strcmp(argv[1], "edges")) {
		signal(SIGINT, on_sig);
		signal(SIGTERM, on_sig);
		signal(SIGHUP, on_sig);
		return edges(0);
	}
	if (argc == 4 && !strcmp(argv[1], "grays")) {
		signal(SIGINT, on_sig);
		signal(SIGTERM, on_sig);
		signal(SIGHUP, on_sig);
		return grays(0, argv[2], argv[3]);
	}
	if (argc == 2 && !strcmp(argv[1], "ambient")) return set_temp(TEMP_USE_AMBIENT) ? 1 : 0;
	if (argc == 2 && (!strcmp(argv[1], "warm") || !strcmp(argv[1], "warm-sim"))) {
		signal(SIGINT, on_sig);
		signal(SIGTERM, on_sig);
		signal(SIGHUP, on_sig);
		return warm(argv[1][4] != 0);
	}
	if (argc == 4 && !strcmp(argv[1], "grays-sim")) return grays(1, argv[2], argv[3]);
	if (argc == 2 && !strcmp(argv[1], "edges-sim")) return edges(1);
	fprintf(stderr, "usage: %s info | pw5 | time | queue | load | warm | ambient | edges | grays A.pgm B.pgm\n", argv[0]);
	return 2;
}
