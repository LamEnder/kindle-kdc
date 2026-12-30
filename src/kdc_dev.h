/* Framebuffer/EPDC access: the real PW4 driver, or a simulated panel. */
#ifndef KDC_DEV_H
#define KDC_DEV_H

#include <stddef.h>
#include <stdint.h>
#include "kdc.h"

typedef struct {
	int sim;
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
/* Overrides the temperature for all updates; TEMP_USE_AMBIENT ends that. */
int kdc_dev_set_temperature(kdc_dev_t *d, int celsius);
extern int kdc_dev_sim_override;    /* simulator: 0 = ambient */
extern int kdc_dev_sim_warm_flash;  /* simulator: GC16 updates sent while overridden */
int kdc_dev_set_pwrdown(kdc_dev_t *d, int ms);
int kdc_dev_restore_pwrdown(kdc_dev_t *d);

/* Battery percentage from /sys/class/power_supply, -1 if unknown. */
int kdc_battery_pct(void);

#endif
