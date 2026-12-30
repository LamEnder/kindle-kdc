# Porting kdc to the Kindle Paperwhite 5 (11th gen)

**State (2026-12-30): the overlapped mode (`KDC_MODE_STREAM`) is ported and
passes its tests against a stand-in for the driver. It has played video on one PW5.**
Measurements are below.
The pulse modes (dither, gray, split) are not ported; `kdc_open` refuses them.

## Overlapped mode

It fits the PW5 well: it needs only the stock A2 waveform, so nothing has to be
patched or reloaded. From `hwtcon_v2`:

| | PW5 | What kdc does |
| --- | --- | --- |
| Updates at once | 63 LUTs, freed ones recycled in batches (as on the PW4) | same limit of 48 |
| Which pixels an update claims | PARTIAL: decided in hardware against the working buffer | same planner; see the open question below |
| Collision | the colliding area is retried after the LUT is free, waveform AUTO (DU for black and white) | never cause one |
| `WAIT_FOR_UPDATE_SUBMISSION` | returns once the working buffer is written, with a collision only after the retry | the fb may change after it, as on the PW4 |
| The two waits | release the fb lock while waiting (the PW4 holds it) | nothing; sending can't stall there |
| Scan rate | 85 Hz (panel timing in `mt8110-malbec.dts`, 1236x1648) | same 11.8 ms per frame |
| Temperature | taken literally: there is **no** "measured" setting, `TEMP_USE_AMBIENT` (0x1000) would mean 4096 C. v2 reads its sensor but only stores the value in one fallback case, so what it uses is 25 C or whatever userspace sets | keeps the earlier value and puts it back, with a note in `/tmp` in case kdc is killed |
| Temperature ranges | the first range whose threshold is above the temperature; range 9 if none | the same rule in `kdc_wfm5_parse` |
| DU4 | falls back to slot 0, INIT | the device layer refuses it |
| Paused driver | drops updates and reports success | checked when opening |
| `yoffset` | ignored | so does kdc |
| Loaded waveform | its file is hidden after startup; the unpacked copy sits in the first 3 MB of the driver's reserved memory (`/proc/hwtcon/reserved_buf`) | maps that read-only through `/dev/mem` and checks the name against `/proc/eink/waveform/human_version`; falls back to the file |

The older `hwtcon` driver is built, too, and works differently (its submission
wait, for one). kdc tells them apart by the framebuffer's name and refuses it.

Left out so far: the black repaint (`stream_repaint_ms`); see the waveform notes below.

### First run on a PW5

With the UI paused and above 50 % battery:

    kdc-probe info
    kdc-probe pw5 waveform.bin

It shows black/white patterns for about 15 seconds and answers what the source
does not:

1. **Do pixels that are being driven, but don't change, collide?** kdc's areas
   often cover some. If they do, the picture stays right (tested), but the rate
   in the test drops to a quarter; areas would then have to avoid busy tiles.
2. **Updates per second**: each one passes MDP (rotation) and the pipeline.
   The kernel source gives no times.
3. Whether a frame really takes 11.8 ms, and how many frames A2 has.

The second command also saves the waveform; the repaint and the pulse modes need it.

### Measured on one PW5 (2026-12-30)

Kernel 4.9.77, `hwtcon_v2`, waveform `400_B051_HL8101_ED068KC5C1_TC`, driver at 25 C:

- Pixels that are being driven but don't change do **not** collide (an area
  covering them was accepted after 17 ms). kdc's planner can stay as it is there.
- An A2 change: accepted after 25 ms, then 103 ms (8 frames).
- Sent one after the other, waiting for each submission: 19.6 ms per update for
  the full screen, 21.5 ms for 1236x695. That includes the probe's own drawing.
  So the cost doesn't depend on the size, unlike on the PW4 (6 ms + 34 ms x
  share of the screen). At 30 fps
  only one fits into a frame, so kdc sends one update per step on the PW5
  (`max_bands` = 1) instead of several small ones.
- Reading the waveform through `/dev/mem` works.

Waveform bytes: 32 x 32 entries of 2 bits, `[from][to]`, `byte = from * 8 + to / 4`,
lowest bits first; 1 drives black, 2 white. States are 5 bits (black 0x00, white
0x1E). In DU, 0x02 -> 0x00 ends with 4 black frames, and A2 doesn't drive it, so the black
repaint looks possible here, too (not tried).

### First video on that PW5 (2026-12-30)

gmplay, 640x360 at 30 fps, 90 % size, `-K a2 -p clear`, no sound, 25 C, the
first 59 s of the clip: 26.7 fps, 123 of 1759 frames dropped, no failed updates, 22 ms per
update, 62 ms from due to the start on the panel, decoding 3.7 ms, drawing 8.7 ms.

- To the eye it looked smooth, even with those drops (the user's report).
- All drops had one cause: 656 extra steps for pixels that were still being driven
  when their frame was due. Each kept the driver busy for 22 ms, into the next
  frame. kdc now queues frames on the PW5 (150 ms, with `stream_repaint_ms` set) and
  lets such pixels go out with the next frame, as on the PW4. In the stand-in
  (`test_video`) that takes the drops from about 10 % to none; confirmed below.
- The kernel log fills with `Marker Store overflow`: the driver's list of finished
  updates, which the paused UI would read. Harmless.
- `com.lab126.audiomgrd audioOutputConnected` came back empty, so gmplay wouldn't
  use Bluetooth there. Cause unknown.

### With the queue, same PW5 (2026-12-30)

`-K a2 -p clear` (tone 1.25, sharpness 200), the first 51 s in one piece plus 13 s
before a pause: 1920 frames at 30 fps, none dropped by the player, 2 merged by
kdc. 19 left-over steps instead of 656; 33 ms from due to the start on the panel
instead of 62; 23 to 26 ms per update. The CPU governor was at `performance` in this run
(`ondemand` before), so part of the shorter decoding time (1.9 ms) comes from that.
The queue works through a pause and resume.

Sound: `com.lab126.audiomgrd` didn't exist on lipc (`lipcErrNoSuchSource`) and Bluetooth
was off, so the sound service wasn't running. gmplay's sink (`gst-launch-0.10` with
`mixersink`) is there. Untested.

### Independent notes from another PW5

[kindle-pw5-mod, section 13](https://github.com/Plantra-Website/kindle-pw5-mod/blob/main/docs/13-eink-panel-and-waveform.md)
(panel ED068KC5C6; its measurements, not repeated here):

- Same A2 lengths as ours (8 frames at 24-25 C, 10 at 22-23 C). Changing a pixel that is
  still being driven isn't pre-empted: the second change finishes after about
  366 ms instead of 143, the retry described above. kdc never does that.
- The driver's temperature moved between 21 and 26 C, so something outside the
  driver does set it. It may therefore overwrite an override (`stream_warm_c`)
  while a video plays: to check.
- `echo "reload FILE" > /proc/hwtcon/cmd` loads another waveform at runtime. That
  is what the pulse modes would need. kdc doesn't use it.
- A2 with one or two active frames fewer is faster but left temporary retention;
  extra GC16 passes cleared it.

## All modes: findings and the pulse port

Findings from Amazon's GPL release `Kindle_src_5.19.2_4670760040` (linux-4.9,
`arch/arm/configs/mt8110-bellatrix_defconfig`). Nothing here has been tried on
a PW5 yet.

**Verdict: the userspace approach carries over.** The PW5 has the same
building blocks that made kdc possible on the PW4: a runtime waveform reload
from userspace, a per-pixel old/new lookup per frame, mxcfb-style ioctls with
a waveform mode per update, and framebuffer values that reach the lookup
unchanged if they are multiples of 0x11. The waveform format and the ioctl
struct differ, so a port is a new backend, not a recompile.

## What's different

| | PW4 (i.MX6SLL, `mxc_epdc_v2_fb`) | PW5 (MT8110, `hwtcon` / `hwtcon_v2`) |
| --- | --- | --- |
| Driver | `drivers/video/fbdev/mxc` | `drivers/misc/mediatek/hwtcon_v2` (and `hwtcon`); both built as modules, so check `lsmod` on the device for the one in use |
| Reload | `echo reload > /proc/eink/waveform/source`; file from `/mnt/wfm/waveform_to_use/` (kdc mounts a tmpfs over it) | `echo reload PATH > /proc/hwtcon/cmd`: any path, no mount needed. The loaded path is the module parameter `waveform_path` (default `/data/init_bin/wf_lut.gz`) |
| Size rule | never change the size (grow-after-shrink froze the device) | the file is read into a fixed reserved buffer. A `.gz` is bounded by it; a raw `.bin` is copied with **no bounds check**. Keep the patched file exactly the decompressed size |
| Format | E Ink `.wrf`: 5-bit, 512-byte frames, CRC32 | MediaTek `wf_lut`: header (name at 0x00, versions at 0x50/0x53/0x56, temperature thresholds at 0x80, count at 0xA2), then per temperature (32) × mode (16) a 32-bit frame-data offset at `0xC0 + t*0x40 + 4*m` and a byte length at `0x8C0 + t*0x40 + 4*m` (frames = len / 0x100), byte order per `wf_lut_convert_order`. A frame is 256 bytes = 16 old × 16 new (4-bit) |
| PMIC | VCOM etc. not in the file | `fiti_setting_get_from_waveform` reads PMIC settings from the header: **patch frame data and length fields only** |
| `mxcfb_update_data` | 80 bytes | 96 bytes (Lab126 `swipe_data`, `hist_*`, `ts_pxp`, `ts_epdc`) |
| Pulse slot | DU4 (7) | DU4 has **no hardware slot** (it falls back to slot 0, INIT). Use a mode the UI rarely sends: A2 (6), GC16_PARTIAL (10) or P2SW (13); DU (1) for the long pulses |
| Pixel path | fb Y8 → EPDC | fb Y8 → MDP (rotation, color map, optional dither) → Y4 → WF_LUT. The default color map rounds to 16 levels (`round(v/17)`), so kdc's commands (0x00, 0x11 … 0x88 … 0xFF) arrive unchanged. Never set the dither flags |
| Merges | different waveforms merge into AUTO | same, and a **collision** is resubmitted as PARTIAL + AUTO: the pulse modes keep one scan in flight; the overlapped mode never touches a driven pixel |

## Port plan

1. On a PW5: `lsmod | grep hwtcon`, `cat /sys/module/hwtcon*/parameters/waveform_path`,
   copy the `wf_lut.gz` off the device and decompress it.
2. Work out the frame entry encoding from a known mode (GC16/DU frames:
   which bits mean none/black/white for each old/new byte).
3. `kdc-wfm`: a `wf_lut` backend. In place, for one mode slot: write pulse
   frames (every old row the same; new 0/1 → black, 14/15 → white, else
   none), set its per-temperature length to the scaled pulse length, keep
   everything else byte-identical. Long pulses go into a second mode the same
   way.
4. (Done: `src/mxcfb_pw5.h` and the device switch in `kdc_dev.c`.)
   `kdc-pulse.sh`: write the raw `.bin` to a tmpfs, `reload PATH`, and restore
   with `reload <original waveform_path>`.
5. Recalibrate gray presets (different panel and controller).

Unknowns to check on hardware: whether the WF_LUT engine skips pixels with
old == new in FULL updates (it shouldn't: `rg_partial_up_en` is 0 in all
configs), the per-scan overhead of the MDP + cmdq pipeline (it bounds the scan
rate), and whether `reload` while the UI is paused is as safe as on the PW4.
