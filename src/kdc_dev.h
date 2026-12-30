/* Framebuffer/EPDC access: the real PW4 or PW5 driver, or a simulated panel. */
#ifndef KDC_DEV_H
#define KDC_DEV_H

#include <stddef.h>
#include <stdint.h>
#include "kdc.h"

typedef enum { KDC_HW_PW4, KDC_HW_PW5 } kdc_hw_t;

typedef struct {
	int sim;
	kdc_hw_t hw;
	int sim_temperature;
	int fd;
	uint8_t *map;
	size_t map_len;
	uint8_t *fb;                /* first visible pixel */
	int w, h, stride;
	int inverted;               /* night mode: PXP inverts gray */
	uint32_t marker;
	int saved_pwrdown, have_saved_pwrdown;

	/* simulator */
	float *opt;                 /* reflectance 0..1 */
	uint8_t *opt8;
	float pulse_step;           /* reflectance change per pulse scan (linear sim) */
	const uint16_t *sim_next_dark, *sim_next_light; /* curve sim (0..1023 levels) */
	const uint16_t *sim_next_dark_long, *sim_next_light_long;
	uint64_t sim_pulses;        /* pixel-pulses applied */
	/* overlapped-update sim (KDC_MODE_STREAM), real time */
	int sim_async;
	int sim_pieces;             /* DU4 pulses per full swing */
	double sim_submit_ms, sim_drive_ms;
	uint8_t *sim_wb;            /* working buffer: last accepted value */
	double *sim_busy;           /* time each pixel's drive ends */
	struct { double accepted, done; } sim_upd[64];  /* by marker & 63 */
	uint64_t sim_violations;
	uint64_t sim_repaints;      /* pixels pushed 0x11 -> 0x00 */
} kdc_dev_t;

int kdc_dev_open(kdc_dev_t *d, const kdc_config_t *c, char *err, size_t errlen);
void kdc_dev_close(kdc_dev_t *d);

/* waveform: WAVEFORM_MODE_*; full: UPDATE_MODE_FULL. *resolved receives the
 * waveform slot the driver mapped the request to. */
int kdc_dev_update(kdc_dev_t *d, kdc_rect_t r, int waveform, int full,
                   uint32_t *marker, int *resolved);
int kdc_dev_wait(kdc_dev_t *d, uint32_t marker);
/* Waits until the driver has merged the update into its working buffer; the
 * framebuffer may change again after that. Only for updates that change
 * pixels and drive several frames: the driver frees a marker when its update
 * completes, and this wait still reads the marker when it wakes up. */
int kdc_dev_wait_submitted(kdc_dev_t *d, uint32_t marker);
int kdc_dev_temperature(kdc_dev_t *d, int *celsius);
/* Overrides the temperature for all updates; TEMP_USE_AMBIENT ends that, also
 * an override that a killed kdc left behind. */
int kdc_dev_set_temperature(kdc_dev_t *d, int celsius);
extern int kdc_dev_sim_override;    /* simulator: 0 = ambient */
extern int kdc_dev_sim_warm_flash;  /* simulator: GC16 updates sent while overridden */

/* For tests: stands in for ioctl(); the PW5 files kdc reads and writes. */
extern int (*kdc_dev_ioctl)(int fd, unsigned long req, void *arg);
extern const char *kdc_dev_pw5_wfm_param; /* holds the path of the loaded waveform */
extern const char *kdc_dev_pw5_reserved;  /* where the driver keeps it in memory */
extern const char *kdc_dev_pw5_version;   /* its name, to check what was read */
extern const char *kdc_dev_mem;
extern const char *kdc_dev_pw5_note;      /* temperature to go back to */

/* The PW5's loaded waveform: from the driver's memory or, failing that, from
 * its file, which is usually hidden once the Kindle has started. malloc'd. */
int kdc_dev_pw5_waveform(uint8_t **buf, size_t *len, char *err, size_t errlen);

int kdc_dev_set_pwrdown(kdc_dev_t *d, int ms);
int kdc_dev_restore_pwrdown(kdc_dev_t *d);

/* Battery percentage from /sys/class/power_supply, -1 if unknown. */
int kdc_battery_pct(void);

#endif
