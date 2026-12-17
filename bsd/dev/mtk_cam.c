/*
 * The realme 8i's cameras, behind the boot-arg mp_cam_steps: steps 0 to N-1 run (default 0, nothing; 0 on a safe
 * boot, whose line has mp_bootrec=0). Facts from realme's kernel and device tree, and Android's log of this phone.
 *
 * 0  read only, at boot and on the USB link's "cam status": the camera pins (mode, direction, driven and read
 *    level); the LDO chip's registers 0x00-0x0F on I2C2 (it may not answer while its enable, GPIO122, is low); the
 *    S5K JN1's chip ID (I2C4 0x2d, register 0x0000) only when the LDO chip says its rails are on; the SoC side
 *    (osfmk/arm64/mt6781_cam.c: power domains, clock muxes, and CAMSYS/SENINF/CAMSV only when powered and clocked).
 * 1  only on the USB link's "cam power": the JN1 powered up in realme's sequence (mtk_cam_ldo.h) at Android's
 *    voltages, its chip ID read, and all of it off again in reverse. Only LDO7/2/3/5's output registers and their
 *    enable bits, GPIO20 (RST) and GPIO141 (MCLK) are written, each read back; the LDO chip's enable pin, GPIO122,
 *    is left alone, as Android leaves it (an input, pulled down, with the camera open). Nothing is powered up unless
 *    the four outputs read back Android's codes, the JN1's rails read off and the MCLK source is at 24 MHz. Off
 *    always runs, whatever failed; power-up gives up after UP_MS, and every I2C transfer ends within 100 ms
 *    (MTKI2C), so all is off within 5 s of the first step.
 * 2  only on the USB link's "cam init": step 1's power-up, then, 12 ms after MCLK, the JN1 set up for its preview
 *    mode (or with mp_cam_mode=hs its hs_video mode, 1920x1080) as realme's driver sets it (mtk_cam_jn1.h;
 *    streaming stays off) and its registers read back; then step 1's off. Nothing is written to the sensor unless
 *    its ID reads 38 e1, and nothing more after the first write it doesn't answer or that comes past UP_MS.
 * 3  only on the USB link's "cam stream FNV": steps 1 and 2, then the CSI-2 receiver powered (CAM and CSI domains,
 *    SENINF's gate: osfmk/arm64/mt6781_cam.c) and set up from the table in CAM_RX_TABLE (mtk_cam_rx.h) if it hashes
 *    to FNV; the JN1 streams for 200 ms while the receiver's counters are read; then stream off, the receiver's
 *    enables put back, its power off, and step 1's off. Nothing is powered unless the table checks out.
 * 4  only on the USB link's "cam frame RXFNV SVFNV": step 3, and before the stream, camsv3's path (CAMSYS gates, SMI,
 *    larb13's camsv ports physical: osfmk/arm64/mt6781_cam.c) and camsv3 itself from the table in CAM_SV_TABLE
 *    (mtk_cam_sv.h), its DMA into CAM_BUF_SIZE bytes allocated at boot; the stream starts only if the DMA's address
 *    and sizes read back as set. One frame, then all of it off; the frame's shape is logged (never its content) and
 *    the frame written to CAM_FRAME_FILE.
 * 5  /dev/mapple-camera (mobile's: cameracaptured opens it), in hs_video only: its first open runs step 4 with the
 *    tables in mp_cam_rx and mp_cam_sv (their FNVs), or the built-in one (mtk_cam_tables.h) for a file that is missing
 *    or doesn't check out, the DMA sized by mp_cam_dma=LINExLINES if given (its lines then 8-bit samples, handed out
 *    repacked as RAW10), and camsv3 then keeps writing frames into a ring of
 *    CAM_RING_SLOTS in the same buffer, each slot enqueued after a SOF as Android does; a read gives the newest
 *    frame not read yet (struct cam_frame_head, then its bytes), a write an exposure command within realme's limits
 *    (mtk_cam_jn1.h), applied after the next SOF and read back. The last close, no read for RING_IDLE_MS or no frame
 *    for RING_DONE_MS ends it, and then all of it goes off as after step 4's frame; the last two are faults, after
 *    which reads and opens fail with EIO until reboot. While it streams, the link's camera commands do nothing.
 * The USB link's "cam macro" (from step 1, mp_cam_steps >= 2): the GC02M1 macro powered up in realme's sequence on
 *    the JN1's LDO7 and LDO3 (mtk_cam_ldo.h), its MCLK (GPIO142) and RST (GPIO22) as step 1's, its chip ID read on
 *    I2C8 (registers 0xF0 and 0xF1, expect 02 e0), and all of it off again in reverse. Nothing is written to the
 *    sensor; the same checks before power-up as step 1's.
 */
#if defined(ARM64_BOARD_CONFIG_MT6781)
#include <stdbool.h>
#include <stdint.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <miscfs/devfs/devfs.h>
#include <sys/conf.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include <arm/caches_internal.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include "mtk_cam_ldo.h"
#include "mtk_cam_jn1.h"
#include "mtk_cam_rx.h"
#include "mtk_cam_sv.h"
#include "mtk_cam_tables.h"

extern kern_return_t thread_terminate(thread_t thread);
extern int mapple_i2c_xfer_bus(uint32_t bus, uint8_t addr, const uint8_t *wbuf, uint32_t wlen, uint8_t *rbuf, uint32_t rlen);
extern int mapple_gpio_get(uint32_t pin, int *high);                                    /* iokit/Kernel/arm/MTKIO.cpp */
extern void mt6781_gpio_pin(uint32_t pin, uint32_t *mode, bool *output, bool *high);   /* osfmk/arm64/mt6781_afe.c */
extern size_t mt6781_cam_status(char *out, size_t len);                                 /* osfmk/arm64/mt6781_cam.c */
extern size_t mt6781_cam_mclk_src(char *out, size_t len, bool *ok);
extern size_t mt6781_cam_pin(int op, char *out, size_t len, bool *ok);
extern size_t mt6781_cam_rx_power(bool on, char *out, size_t len, bool *ok);
extern bool mt6781_cam_rx_allowed_pa(uint32_t pa);
extern size_t mt6781_cam_sv_dump(char *out, size_t len);
extern bool mt6781_cam_rx_rw(bool write, uint32_t pa, uint32_t *v);
extern size_t mt6781_cam_sv_power(bool on, char *out, size_t len, bool *ok);
extern bool mt6781_cam_sv_rw(bool write, uint32_t off, uint32_t *v);
extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);
extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern unsigned long gPhysBase, gPhysSize;
extern bool mapple_pa_in_hole(uint64_t pa);                                             /* osfmk/arm64/arm_vm_init.c */
void mtk_cam_start(void);                                                               /* MTKPwrap::start */
void mtk_cam_link(const char *args, char *out, size_t outLen);                          /* bsd/dev/usb_link.c */

#define JN1_BUS         4
#define JN1_ADDR        0x2d
#define JN1_CHIP_ID     0x38e1
#define UP_MS           2000
#define CAM_RX_TABLE    "/private/var/root/cam-seninf.txt"
#define STREAM_SAMPLES  7       /* 200 ms of a 30 fps stream, 33 ms apart */
#define CAM_SV_TABLE    "/private/var/root/cam-camsv.txt"
#define CAM_FRAME_FILE  "/private/var/root/cam-frame.raw"
#define FRAME_WAIT_MS   100     /* for camsv3's first PASS1_DONE once its TG is on (a frame is 33 ms) */
#define SENINF1_CSI2_IRQ 0x1a004ac8u    /* SENINF1's CSI-2 and mux interrupt status, write 1 to clear (seninf.c) */
#define SENINF1_MUX_IRQ  0x1a004d18u
#define FRAME_END_MS    40
#define MACRO_BUS       8
#define CAM_NODE_UID    501     /* mobile: cameracaptured's user */
#define RING_READ_MS    1000    /* a read waits this long for a new frame, then EAGAIN */
#define RING_IDLE_MS    2000
#define RING_DONE_MS    1000    /* a frame is 33 ms; the longest exposure command makes it 0xffff lines, 465 ms */
#define RING_ERRS       ((1u << 4) | (1u << 5) | (1u << 16) | (1u << 17))      /* TG_ERR, GBERR, IMGO_ERR, OVERRUN */
#define GC02M1_ID       0x02e0  /* kd_imgsensor.h GC02M1_SENSOR_ID, at 0xF0 (high) and 0xF1 */
#define JN1_BOOT_MS     10      /* on top of MCLK's 2 ms: Android reads the ID ~6 ms after MCLK, the Hot 20 ~13 ms */
#define MT6781_CAM_RST_LOW      0       /* mt6781_cam.h */
#define MT6781_CAM_RST_HIGH     1
#define MT6781_CAM_MCLK_OFF     2
#define MT6781_CAM_MCLK_ON      3
#define MT6781_CAM_MACRO_RST_LOW 4
#define MT6781_CAM_MACRO_RST_HIGH 5
#define MT6781_CAM_MACRO_MCLK_OFF 6
#define MT6781_CAM_MACRO_MCLK_ON 7

static LCK_GRP_DECLARE(cam_grp, "mp_cam");
static LCK_MTX_DECLARE(cam_lock, &cam_grp);
static uint32_t steps, jn1_mode = JN1_PREVIEW;
static char boot_line[2048];
static vm_offset_t cam_buf;     /* step 4's DMA buffer, allocated at boot with mp_cam_steps >= 5, never freed */
static uint64_t cam_buf_pa;
static bool frame_taken;

enum { RING_OFF, RING_UP, RING_STOPPING };
static LCK_MTX_DECLARE(ring_lock, &cam_grp);
static struct {
	int state;
	bool stop, fault, ae_new;
	uint32_t slot;
	uint64_t seq, read_seq, time, last_read;
	struct cam_jn1_ae ae, frame_ae, pending;
	struct cam_sv_geom g;
} ring;                         /* under ring_lock; step 5's thread owns everything else, under cam_lock */
static bool ring_mode;          /* rx_stream streams into the ring instead of taking one frame */
static uint32_t ring_dma_line, ring_dma_lines;  /* mp_cam_dma: the DMA's size, its lines 8-bit samples */
static bool ring_ran;
static struct cam_rx_tbl ring_tb, ring_sv;
static uint32_t trim[CAM_TRIMS];         /* this phone's lane trims: never printed */
static bool trim_ok;

/* RST of the four sensors, the LDO chip's enable, their MCLK pins (CMMCLKn: mode 1, GPIO60 mode 3), I2C2 and I2C4 */
static const struct {
	uint16_t pin;
	const char *name;
} pins[] = {
	{ 20, "rst-main" }, { 18, "rst-front" }, { 22, "rst-macro" }, { 26, "rst-depth" }, { 122, "ldo-en" },
	{ 141, "mclk-main" }, { 140, "mclk-front" }, { 142, "mclk-macro" }, { 60, "mclk-depth" },
	{ 148, "scl2" }, { 149, "sda2" }, { 152, "scl4" }, { 153, "sda4" }, { 160, "scl8" }, { 161, "sda8" },
};

#define say(...) do { if (o < len) o += (size_t)snprintf(out + o, len - o, __VA_ARGS__); } while (0)

/* Step 0. Under cam_lock. */
/*
 * The JN1's chip ID as realme reads it (return_sensor_id: 0x0000 and 0x0001 a byte each, the first the high byte),
 * and the same two registers in one 2-byte read beside it.
 */
static int
jn1_id(const char *step, char *out, size_t len, size_t *op)
{
	static const uint8_t r0[2] = { 0x00, 0x00 }, r1[2] = { 0x00, 0x01 };
	uint8_t hi, lo, both[2];
	size_t o = *op;
	int err;

	if ((err = mapple_i2c_xfer_bus(JN1_BUS, JN1_ADDR, r0, 2, &hi, 1)) != 0 ||
	    (err = mapple_i2c_xfer_bus(JN1_BUS, JN1_ADDR, r1, 2, &lo, 1)) != 0 ||
	    (err = mapple_i2c_xfer_bus(JN1_BUS, JN1_ADDR, r0, 2, both, 2)) != 0) {
		say("cam: %s: JN1 (I2C%u 0x%02x): %s\n", step, JN1_BUS, JN1_ADDR, err == -1 ? "no bus" : "no answer");
	} else {
		say("cam: %s: JN1 chip ID %#x (%s): 0x0000 = %02x, 0x0001 = %02x; one 2-byte read gives %02x %02x\n", step,
		    (uint32_t)hi << 8 | lo, ((uint32_t)hi << 8 | lo) == JN1_CHIP_ID ? "S5K JN1" : "not the JN1", hi, lo,
		    both[0], both[1]);
	}
	*op = o;
	return err;
}

static size_t
status(char *out, size_t len)
{
	uint8_t ldo[CAM_LDO_REGS] = { 0 }, reg;
	size_t o = 0;
	uint32_t n;
	int err = 0;

	say("cam: step 0: pins (mode, out/in, driven, read):");
	for (n = 0; n < sizeof(pins) / sizeof(pins[0]); n++) {
		uint32_t mode = 0;
		bool output = false, high = false;
		int level = -1;

		mt6781_gpio_pin(pins[n].pin, &mode, &output, &high);
		(void)mapple_gpio_get(pins[n].pin, &level);
		say(" %u %s %u %s %d %d;", (uint32_t)pins[n].pin, pins[n].name, mode, output ? "out" : "in", high, level);
	}
	say("\n");
	for (n = 0; n < CAM_LDO_REGS; n++) {
		reg = (uint8_t)n;
		if ((err = mapple_i2c_xfer_bus(CAM_LDO_BUS, CAM_LDO_ADDR, &reg, 1, &ldo[n], 1)) != 0) {
			break;
		}
	}
	if (n < CAM_LDO_REGS) {
		say("cam: step 0: LDO chip (I2C%u 0x%02x): %s at register %#x\n", CAM_LDO_BUS, CAM_LDO_ADDR,
		    err == -1 ? "no bus (the device tree's i2c2)" : "no answer", n);
	} else {
		say("cam: step 0: LDO chip:");
		for (n = 0; n < CAM_LDO_REGS; n++) {
			say(" %02x", ldo[n]);
		}
		say("; enables %#x: LDO7 %u mV, LDO2 %u mV, LDO3 %u mV, LDO5 %u mV (JN1 rails %s)\n", ldo[CAM_LDO_EN],
		    cam_ldo_mv(7, ldo[CAM_LDO_OUT(7)]), cam_ldo_mv(2, ldo[CAM_LDO_OUT(2)]), cam_ldo_mv(3, ldo[CAM_LDO_OUT(3)]),
		    cam_ldo_mv(5, ldo[CAM_LDO_OUT(5)]), cam_ldo_jn1_on(ldo[CAM_LDO_EN]) ? "on" : "off");
	}
	if (n < CAM_LDO_REGS || !cam_ldo_jn1_on(ldo[CAM_LDO_EN])) {
		say("cam: step 0: JN1 chip ID not read: its rails are not known to be on\n");
	} else {
		(void)jn1_id("step 0", out, len, &o);
	}
	if (o < len) {
		o += mt6781_cam_status(out + o, len - o);
	}
	return o;
}

static bool
ldo_rd(uint8_t reg, uint8_t *v)
{
	return mapple_i2c_xfer_bus(CAM_LDO_BUS, CAM_LDO_ADDR, &reg, 1, v, 1) == 0;
}

/* The only LDO chip writes: a JN1 LDO's output at its sequence's code, or the enables, no other LDO's bit changed. */
static bool
ldo_wr(uint8_t reg, uint8_t v, uint8_t en0, uint8_t *now)
{
	bool allowed = reg == CAM_LDO_EN && (v & ~CAM_LDO_JN1_ALL) == (en0 & ~CAM_LDO_JN1_ALL);
	uint8_t w[2] = { reg, v };

	for (uint32_t k = 0; k < CAM_JN1_SEQ_N && !allowed; k++) {
		allowed = cam_jn1_seq[k].kind == CAM_SEQ_LDO && reg == CAM_LDO_OUT(cam_jn1_seq[k].n) &&
		    v == cam_ldo_code(cam_jn1_seq[k].n, cam_jn1_seq[k].mv);
	}
	*now = (uint8_t)~v;
	return allowed && mapple_i2c_xfer_bus(CAM_LDO_BUS, CAM_LDO_ADDR, w, 2, NULL, 0) == 0 && ldo_rd(reg, now) && *now == v;
}

/* mt6781_cam_pin's line at o; the pin is written whether or not its line fits. */
static size_t
pin(int op, char *out, size_t len, size_t o, bool *ok)
{
	size_t at = o < len ? o : len;

	return at + mt6781_cam_pin(op, out + at, len - at, ok);
}

static uint64_t
ms_since(uint64_t t0)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	return ns / NSEC_PER_MSEC;
}

/* The JN1's register access for step 2 (mtk_cam_jn1.h): its 16-bit address big-endian, then the bytes. */
static bool
jn1_wr(__unused void *c, uint16_t reg, uint16_t val, uint32_t bytes)
{
	uint8_t w[4] = { (uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(val >> 8), (uint8_t)val };

	if (bytes == 1) {
		w[2] = (uint8_t)val;
	}
	return mapple_i2c_xfer_bus(JN1_BUS, JN1_ADDR, w, 2 + bytes, NULL, 0) == 0;
}

static bool
jn1_rd(__unused void *c, uint16_t reg, uint8_t *v, uint32_t bytes)
{
	const uint8_t a[2] = { (uint8_t)(reg >> 8), (uint8_t)reg };

	return mapple_i2c_xfer_bus(JN1_BUS, JN1_ADDR, a, 2, v, bytes) == 0;
}

static void
jn1_wait(__unused void *c, uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static bool
jn1_late(void *c)
{
	return ms_since(*(const uint64_t *)c) > UP_MS;
}

static bool
rx_rw(__unused void *c, bool write, uint32_t pa, uint32_t *v)
{
	return mt6781_cam_rx_rw(write, pa, v);
}

/* The R line at pa, or -1. */
static int
rx_find(const struct cam_rx_tbl *tb, uint32_t pa)
{
	for (uint32_t i = tb->nw; i < tb->n; i++) {
		if (tb->addr[i] == pa) {
			return (int)i;
		}
	}
	return -1;
}

/*
 * Step 3, once step 2 has set the JN1 up: the receiver powered and written, the JN1 streaming for 200 ms, then all
 * of it undone, whatever failed. The checks: the JN1's frame count (0x0005) moves; the receiver's size words read
 * Android's 4080x3072; its packet counter moves; its CSI-2 status shows no bit Android's didn't.
 */
static bool
sv_rw(__unused void *c, bool write, uint32_t off, uint32_t *v)
{
	return mt6781_cam_sv_rw(write, off, v);
}

static void
sv_wait(__unused void *c, uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static const struct cam_sv_io sv_io = { NULL, sv_rw, rx_rw, sv_wait };
static struct cam_sv_state sv_st;

/*
 * Step 4 before the stream: the buffer filled, cleaned and invalidated, camsv3's path, camsv3. True: the JN1 may
 * stream.
 */
static bool
frame_setup(const struct cam_rx_tbl *sv, char *out, size_t len, size_t *op)
{
	size_t o = *op;
	bool ok = false;

	memset((void *)cam_buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	flush_dcache64((addr64_t)cam_buf_pa, CAM_BUF_SIZE, TRUE);
	sv_st.stage = SV_NOTHING;
	o += mt6781_cam_sv_power(true, out + (o < len ? o : len), o < len ? len - o : 0, &ok);
	ok = ok && cam_sv_setup(sv, &sv_io, cam_buf_pa, &sv_st, out, len, &o);
	*op = o;
	return ok;
}

/*
 * One frame: camsv3's TG on since before stream-on (frame_arm), and off at its first PASS1_DONE, in the vertical blank
 * before the next frame, so nothing overwrites the frame; off at FRAME_WAIT_MS if PASS1_DONE never comes. camsv3's
 * interrupt status (read-clear, the kernel's on XNU) and the JN1's frame count are collected throughout.
 */
/*
 * At the TG's end (after TG off at PASS1_DONE, before it at the timeout), read only: camsv3's whole page (as
 * Android's own snapshots read it; not its read-clear interrupt status) and its path's SMI blocks
 * (mt6781_cam_sv_dump), their non-zero words, to set beside Android's.
 */
static void
frame_dump(uint32_t at, char *out, size_t len, size_t *op)
{
	size_t o = *op;
	uint32_t off, v, k = 0;

	say("cam: step 4: dump at %u ms\n", at);
	for (off = 0; off < 0x1000; off += 4) {
		if (off != SV_INT_STATUS && sv_rw(NULL, false, off, &v) && v != 0) {
			if (k % 8 == 0) {
				say("%scam: step 4: camsv3:", k == 0 ? "" : "\n");
			}
			say(" %03x:%08x", off, v);
			k++;
		}
	}
	say("\n");
	o += mt6781_cam_sv_dump(out + (o < len ? o : len), o < len ? len - o : 0);
	*op = o;
}

/*
 * Before the JN1's stream-on, so camsv3 sees the first frame from its start: SENINF1's CSI-2 and mux interrupt
 * status cleared as seninf.c:223/234 does (read after the frame), camsv3's interrupt status read (which clears it),
 * camsv3's state logged, its TG on.
 */
static void
frame_arm(const struct cam_jn1_io *jio, uint8_t *fc0, uint32_t *fbc0, char *out, size_t len, size_t *op)
{
	uint32_t v, w[4] = { 0 };
	size_t o = *op;

	v = 0xffffffffu;
	(void)rx_rw(NULL, true, SENINF1_CSI2_IRQ, &v);
	v = 0xffffffffu;
	(void)rx_rw(NULL, true, SENINF1_MUX_IRQ, &v);
	(void)jio->rd(jio->ctx, 0x0005, fc0, 1);
	(void)sv_rw(NULL, false, SV_FBC_CTL2, fbc0);
	(void)sv_rw(NULL, false, SV_SW_CTL, &w[0]);
	(void)sv_rw(NULL, false, SV_DMA_SOF_RSTSTAT, &w[1]);
	(void)sv_rw(NULL, false, SV_FBC_CTL1, &w[2]);
	(void)sv_rw(NULL, false, SV_INT_STATUS, &w[3]);
	say("cam: step 4: before TG on: SW_CTL %#x, DMA status %#x, FBC %08x %08x, interrupt status %#x (cleared)\n", w[0],
	    w[1], w[2], *fbc0, w[3]);
	v = 1;
	(void)sv_rw(NULL, true, SV_TG_VF_CON, &v);
	*op = o;
}

static void
frame_capture(const struct cam_jn1_io *jio, uint8_t fc0, uint32_t fbc0, char *out, size_t len, size_t *op)
{
	uint32_t v, ints = 0, nint[32] = { 0 }, t, moved = 0, done = 0, off_at = 0, size = 0, fbc = 0, sof = 0, b,
	    mux = 0, csi_irq = 0, mux_irq = 0, at_off[5] = { 0 };
	uint8_t fc = 0xff;
	size_t o = *op;

	for (t = 1; t <= FRAME_WAIT_MS + FRAME_END_MS; t++) {
		delay_for_interval(1, NSEC_PER_MSEC);
		if (sv_rw(NULL, false, SV_INT_STATUS, &v)) {
			ints |= v;
			for (b = 0; b < 32; b++) {
				nint[b] += (v >> b) & 1;
			}
			done = !done && (v & SV_PASS1_DONE) ? t : done;
		}
		if (!moved && jio->rd(jio->ctx, 0x0005, &fc, 1) && fc != fc0) {
			moved = t;
		}
		if (!off_at && (done || t == FRAME_WAIT_MS)) {
			(void)sv_rw(NULL, false, SV_TG_VF_CON, &at_off[0]);
			(void)sv_rw(NULL, false, SV_SW_CTL, &at_off[1]);
			(void)sv_rw(NULL, false, SV_DMA_SOF_RSTSTAT, &at_off[2]);
			(void)sv_rw(NULL, false, SV_FBC_CTL2, &at_off[3]);
			(void)sv_rw(NULL, false, SV_TG_SIZE, &at_off[4]);
			if (!done) {
				frame_dump(t, out, len, &o);    /* nothing written to tear: read with the TG still on */
			}
			v = 0;
			(void)sv_rw(NULL, true, SV_TG_VF_CON, &v);
			off_at = t;
			if (done) {
				frame_dump(t, out, len, &o);
			}
		}
		if (off_at && t >= off_at + FRAME_END_MS) {
			break;
		}
	}
	(void)sv_rw(NULL, false, SV_TG_SIZE, &size);
	(void)sv_rw(NULL, false, SV_FBC_CTL2, &fbc);
	(void)sv_rw(NULL, false, SV_DMA_SOF_RSTSTAT, &sof);
	(void)rx_rw(NULL, false, CAM_MUX0_SIZE + 5 * 0x10, &mux);
	(void)rx_rw(NULL, false, SENINF1_CSI2_IRQ, &csi_irq);
	(void)rx_rw(NULL, false, SENINF1_MUX_IRQ, &mux_irq);
	frame_taken = true;
	say("cam: step 4: just before TG off: VF_CON %#x, SW_CTL %#x, DMA status %#x, FBC %08x, TG size %#x; SENINF1 "
	    "after: CSI-2 interrupt status %#x, mux interrupt status %#x\n", at_off[0], at_off[1], at_off[2], at_off[3],
	    at_off[4], csi_irq, mux_irq);
	say("cam: step 4: TG on before stream-on; the JN1's frame count moved at %u ms%s, PASS1_DONE at %u ms%s, TG off "
	    "at %u ms; TG size %#x (%u x %u); FBC %08x -> %08x; DMA status %#x; cam mux 5 measured %08x\n", moved,
	    moved ? "" : " (NEVER)", done, done ? "" : " (NEVER)", off_at, size, size >> 16, size & 0xffff, fbc0, fbc, sof,
	    mux);
	say("cam: step 4: camsv3 interrupt bits seen %#x:", ints);
	for (b = 0; b < 32; b++) {
		if (nint[b]) {
			say(" %u x%u", b, nint[b]);
		}
	}
	say("\n");
	*op = o;
}

static void
frame_teardown(char *out, size_t len, size_t *op)
{
	size_t o = *op;
	bool ok;

	cam_sv_teardown(&sv_io, &sv_st, out, len, &o);
	o += mt6781_cam_sv_power(false, out + (o < len ? o : len), o < len ? len - o : 0, &ok);
	*op = o;
}

/* A long output to the kernel log, a line at a time. */
static void
log_lines(const char *full)
{
	const char *line, *nl;

	for (line = full; *line != 0; line = nl + 1) {
		if ((nl = strchr(line, '\n')) == NULL) {
			printf("%s\n", line);
			break;
		}
		printf("%.*s\n", (int)(nl - line), line);
	}
}

/* A JN1 register of two bytes written and read back. */
static bool
jn1_wr16(const struct cam_jn1_io *jio, uint16_t reg, uint32_t val)
{
	uint8_t b[2];

	return jio->wr(jio->ctx, reg, (uint16_t)val, 2) && jio->rd(jio->ctx, reg, b, 2) && ((uint32_t)b[0] << 8 | b[1]) == val;
}

static uint32_t
jn1_rd16(const struct cam_jn1_io *jio, uint16_t reg)
{
	uint8_t b[2] = { 0, 0 };

	(void)jio->rd(jio->ctx, reg, b, 2);
	return (uint32_t)b[0] << 8 | b[1];
}

/*
 * Step 5, with camsv3's TG on and the JN1 streaming: every millisecond camsv3's interrupt status; after a SOF the next
 * slot enqueued and a pending exposure command written; at PASS1_DONE the slot invalidated and handed to readers.
 * Until the last close, a fault or no read; then the TG off and rx_stream undoes the rest.
 */
static void
ring_run(const struct cam_jn1_io *jio, const struct cam_rx_tbl *sv, char *out, size_t len, size_t *op)
{
	struct cam_sv_geom g;
	struct cam_jn1_ae ae, cmd;
	uint32_t v, slot, bytes, ints = 0, errs = 0, frames = 0, enqueued = 0, cmds = 0, unread = 0;
	uint64_t last_done = mach_absolute_time();
	const char *why = NULL;
	size_t o = *op;
	bool stop, idle, have;
	int r;

	ring_ran = true;
	log_lines(out);         /* steps 1-4 so far, before a stream of unknown length; the rest of the output follows */
	o = 0;
	out[0] = 0;
	lck_mtx_lock(&ring_lock);
	g = ring.g;
	lck_mtx_unlock(&ring_lock);
	bytes = cam_ring_slot_bytes(&g);
	ae.frame_lines = jn1_rd16(jio, 0x0340);
	ae.lines = jn1_rd16(jio, 0x0202);
	ae.gain = jn1_rd16(jio, 0x0204);
	lck_mtx_lock(&ring_lock);
	ring.ae = ring.frame_ae = ae;
	ring.last_read = last_done;
	lck_mtx_unlock(&ring_lock);
	printf("cam: step 5: streaming %u x %u into %u slots of %u bytes; frame %u lines, exposure %u, gain %#x\n",
	    ring_dma_line != 0 ? g.line : g.line * 8 / 10, g.lines, CAM_RING_SLOTS, bytes, ae.frame_lines, ae.lines, ae.gain);
	for (;;) {
		delay_for_interval(1, NSEC_PER_MSEC);
		if (!sv_rw(NULL, false, SV_INT_STATUS, &v)) {
			why = "camsv3 not readable";
			break;
		}
		ints |= v;
		errs += (v & RING_ERRS) != 0;
		if (v & SV_SOF) {
			if ((r = cam_ring_sof(&sv_io, &sv_st, cam_buf_pa, &g, &slot)) < 0) {
				why = "an enqueue failed";
				break;
			}
			enqueued += (uint32_t)r;
			lck_mtx_lock(&ring_lock);
			have = ring.ae_new;
			cmd = ring.pending;
			ring.ae_new = false;
			lck_mtx_unlock(&ring_lock);
			if (have) {
				cmds++;
				if (!jn1_wr16(jio, 0x0340, cmd.frame_lines) || !jn1_wr16(jio, 0x0202, cmd.lines) ||
				    !jn1_wr16(jio, 0x0204, cmd.gain)) {
					why = "an exposure command didn't read back";
					break;
				}
				lck_mtx_lock(&ring_lock);
				ring.ae = cmd;
				lck_mtx_unlock(&ring_lock);
			}
		}
		if (v & SV_PASS1_DONE) {
			if (!cam_ring_done(&sv_io, &slot)) {
				why = "camsv3 not readable";
				break;
			}
			flush_dcache64((addr64_t)(cam_buf_pa + (uint64_t)slot * bytes), bytes, TRUE);
			frames++;
			last_done = mach_absolute_time();
			lck_mtx_lock(&ring_lock);
			unread += ring.seq != ring.read_seq;
			ring.slot = slot;
			ring.seq++;
			ring.time = last_done;
			ring.frame_ae = ring.ae;
			ring.g = g;
			wakeup(&ring.seq);
			lck_mtx_unlock(&ring_lock);
		}
		lck_mtx_lock(&ring_lock);
		stop = ring.stop;
		idle = ms_since(ring.last_read) > RING_IDLE_MS;
		lck_mtx_unlock(&ring_lock);
		if (stop) {
			break;
		}
		why = idle ? "no read for 2 s" : ms_since(last_done) > RING_DONE_MS ? "no frame for 1 s" : NULL;
		if (why != NULL) {
			break;
		}
	}
	v = 0;
	(void)sv_rw(NULL, true, SV_TG_VF_CON, &v);
	(void)sv_rw(NULL, false, SV_FBC_CTL2, &v);
	lck_mtx_lock(&ring_lock);
	ring.fault = why != NULL;
	wakeup(&ring.seq);
	lck_mtx_unlock(&ring_lock);
	say("cam: step 5: %u frames, %u enqueues, %u not read before the next; %u exposure commands; interrupt bits seen "
	    "%#x, %u polls with an error bit; FBC %08x at the end; %s%s\n", frames, enqueued, unread, cmds, ints, errs, v,
	    why != NULL ? "FAULT: " : "stopped by the last close", why != NULL ? why : "");
	*op = o;
}

static void
rx_stream(const struct cam_rx_tbl *tb, const struct cam_rx_tbl *sv, const struct cam_jn1_io *jio, char *out,
    size_t len, size_t *op)
{
	static uint32_t pre[CAM_RX_MAX], first[CAM_RX_MAX], last[CAM_RX_MAX];
	static const uint32_t key[4] = { 0x1a004d30, 0x1a004508, 0x1a004adc, 0x1a004ac8 };    /* sizes, packets, status */
	const struct cam_rx_io io = { NULL, rx_rw };
	uint32_t done = 0, i, k, sv_fbc0 = 0;
	uint8_t fc0 = 0xff, fc = 0xff, sv_fc0 = 0xff;
	size_t o = *op;
	bool pwr = false, streamed = false, sent = false;
	int at;

	sv_st.stage = SV_NOTHING;

	o += mt6781_cam_rx_power(true, out + (o < len ? o : len), o < len ? len - o : 0, &pwr);
	if (pwr) {
		cam_trim_write(trim_ok ? trim : NULL, &io, out, len, &o);
		done = cam_rx_write(tb, &io, pre, out, len, &o);
	}
	if (pwr && done == tb->nw && jio->late(jio->ctx)) {
		say("cam: step 3: past %u ms since power-up began: no stream\n", UP_MS);
	} else if (pwr && done == tb->nw && sv != NULL && !frame_setup(sv, out, len, &o)) {
		say("cam: step 4: no stream\n");
	} else if (pwr && done == tb->nw) {
		if (sv != NULL) {
			frame_arm(jio, &sv_fc0, &sv_fbc0, out, len, &o);
		}
		jio->wait_ms(jio->ctx, 5);
		sent = jio->wr(jio->ctx, 0x0100, 0x01, 1);
		jio->wait_ms(jio->ctx, 5);
		say("cam: step 3: stream on: %s\n", sent ? "0x0100 <- 01" : "0x0100 <- 01 not answered");
		streamed = true;
		if (sent && sv != NULL && ring_mode) {
			ring_run(jio, sv, out, len, &o);
		} else if (sent && sv != NULL) {
			frame_capture(jio, sv_fc0, sv_fbc0, out, len, &o);
		}
		for (k = 0; sent && sv == NULL && k < STREAM_SAMPLES; k++) {
			if (k > 0) {
				jio->wait_ms(jio->ctx, 33);
			}
			(void)jio->rd(jio->ctx, 0x0005, &fc, 1);
			fc0 = k == 0 ? fc : fc0;
			for (i = tb->nw; i < tb->n; i++) {
				if (!mt6781_cam_rx_rw(false, tb->addr[i], &last[i])) {
					last[i] = 0xdeadbeef;
				}
				first[i] = k == 0 ? last[i] : first[i];
			}
			say("cam: step 3: %3u ms: frame count %02x", k * 33, fc);
			for (i = 0; i < 4; i++) {
				at = rx_find(tb, key[i]);
				say(" %08x", at >= 0 ? last[at] : 0);
			}
			say("\n");
		}
		for (i = tb->nw; sent && sv == NULL && i < tb->n; i++) {
			say("cam: step 3: r %08x %08x -> %08x (Android %08x)%s\n", tb->addr[i], first[i], last[i], tb->val[i],
			    first[i] != last[i] ? " moves" : "");
		}
		if (sent && sv == NULL) {
			int sz0 = rx_find(tb, key[0]), sz1 = rx_find(tb, key[1]), pk = rx_find(tb, key[2]), st = rx_find(tb, key[3]);

			say("cam: step 3: frame count %s, sizes %s, packets %s, CSI-2 status bits Android didn't have %#x\n",
			    fc != fc0 && fc != 0xff ? "moves" : "STILL", sz0 >= 0 && sz1 >= 0 && last[sz0] == tb->val[sz0] &&
			    last[sz1] == tb->val[sz1] ? "as Android" : "NOT AS ANDROID", pk >= 0 && first[pk] != last[pk] ?
			    "counted" : "NOT COUNTED", st >= 0 ? last[st] & ~tb->val[st] : 0xffffffffu);
		}
	}
	if (pwr && sv != NULL) {
		frame_teardown(out, len, &o);
	}
	if (streamed) {
		(void)jio->wr(jio->ctx, 0x0100, 0x00, 1);
		jio->wait_ms(jio->ctx, 3);
		for (k = 0, fc = 0; k < 34 && jio->rd(jio->ctx, 0x0005, &fc, 1) && fc != 0xff; k++) {
			jio->wait_ms(jio->ctx, 1);
		}
		say("cam: step 3: stream off: frame count %02x after %u ms\n", fc, 3 + k);
	}
	if (pwr) {
		cam_rx_put_back(tb, &io, pre, done, out, len, &o);
		o += mt6781_cam_rx_power(false, out + (o < len ? o : len), o < len ? len - o : 0, &pwr);
	}
	*op = o;
}

/* Steps 1, 2 (init) and 3 (tb). Under cam_lock. */
static size_t
power(char *out, size_t len, bool init, const struct cam_rx_tbl *tb, const struct cam_rx_tbl *sv)
{
	const struct cam_seq *q;
	uint8_t en0, en, now;
	uint64_t t0;
	size_t o = 0;
	uint32_t k;
	bool ok = false;
	int level = -1;
	const struct cam_jn1_io io = { &t0, jn1_wr, jn1_rd, jn1_wait, jn1_late };

	if (!ldo_rd(CAM_LDO_EN, &en0)) {
		say("cam: step 1: the LDO chip (I2C%u 0x%02x) does not answer: nothing done\n", CAM_LDO_BUS, CAM_LDO_ADDR);
		return o;
	}
	if (en0 & CAM_LDO_JN1_ALL) {
		say("cam: step 1: LDO enables %#x: a JN1 rail is on already: nothing done\n", en0);
		return o;
	}
	o += mt6781_cam_mclk_src(out, len, &ok);
	if (!ok) {
		say("cam: step 1: nothing done\n");
		return o;
	}
	(void)mapple_gpio_get(122, &level);
	say("cam: step 1: LDO enables %#x, GPIO122 reads %d (left alone)\n", en0, level);
	for (k = 0; k < CAM_JN1_SEQ_N; k++) {
		q = &cam_jn1_seq[k];
		if (q->kind != CAM_SEQ_LDO) {
			continue;
		}
		if (!ldo_wr((uint8_t)CAM_LDO_OUT(q->n), (uint8_t)cam_ldo_code(q->n, q->mv), en0, &now)) {
			say("cam: step 1: LDO%u out %#x <- %#x (%u mV) reads back %#x: nothing powered up\n", q->n,
			    CAM_LDO_OUT(q->n), cam_ldo_code(q->n, q->mv), q->mv, now);
			return o;
		}
		say("cam: step 1: LDO%u out %#x = %u mV, read back ok\n", q->n, now, cam_ldo_mv(q->n, now));
	}

	t0 = mach_absolute_time();
	en = en0;
	o = pin(MT6781_CAM_MCLK_OFF, out, len, o, &ok);
	for (k = 0; k < CAM_JN1_SEQ_N && ok; k++) {
		q = &cam_jn1_seq[k];
		if (ms_since(t0) > UP_MS) {
			say("cam: step 1: power-up past %u ms\n", UP_MS);
			ok = false;
			break;
		}
		if (q->kind == CAM_SEQ_LDO) {
			en |= CAM_LDO_BIT(q->n);
			ok = ldo_wr(CAM_LDO_EN, en, en0, &now);
			say("cam: step 1: LDO%u on: enables %#x%s\n", q->n, now, ok ? "" : ": NOT AS WRITTEN");
		} else {
			o = pin(q->kind == CAM_SEQ_MCLK ? MT6781_CAM_MCLK_ON : q->n ? MT6781_CAM_RST_HIGH : MT6781_CAM_RST_LOW,
			    out, len, o, &ok);
		}
		delay_for_interval(q->ms, NSEC_PER_MSEC);
	}
	if (ok && ms_since(t0) > UP_MS) {
		say("cam: step 1: power-up past %u ms: chip ID not read\n", UP_MS);
	} else if (ok) {
		(void)jn1_id("step 1, 2 ms after MCLK", out, len, &o);
		delay_for_interval(JN1_BOOT_MS, NSEC_PER_MSEC);
		(void)jn1_id("step 1, 12 ms after MCLK", out, len, &o);
		if ((init || tb != NULL) && cam_jn1_setup(&io, jn1_mode, out, len, &o) && tb != NULL) {
			rx_stream(tb, sv, &io, out, len, &o);
		}
	}

	/* Off: every step undone in reverse, whether it ran or not; an enable bit is only ever cleared. */
	for (k = CAM_JN1_SEQ_N; k-- > 0;) {
		q = &cam_jn1_seq[k];
		if (q->kind == CAM_SEQ_LDO) {
			if (en & CAM_LDO_BIT(q->n)) {
				en &= ~CAM_LDO_BIT(q->n);
				ok = ldo_wr(CAM_LDO_EN, en, en0, &now);
				say("cam: step 1: LDO%u off: enables %#x%s\n", q->n, now, ok ? "" : ": NOT AS WRITTEN");
			}
		} else {
			o = pin(q->kind == CAM_SEQ_MCLK ? MT6781_CAM_MCLK_OFF : MT6781_CAM_RST_LOW, out, len, o, &ok);
		}
		delay_for_interval(q->ms, NSEC_PER_MSEC);
	}
	for (k = 0; k < 3 && !(ldo_rd(CAM_LDO_EN, &now) && now == en0); k++) {
		(void)ldo_wr(CAM_LDO_EN, en0, en0, &now);
	}
	say("cam: step 1: off %llu ms after power-up began: LDO enables %#x%s\n", ms_since(t0), now,
	    now == en0 ? " (as before)" : ": NOT AS BEFORE");
	return o;
}

/*
 * "cam macro": the GC02M1 up, its chip ID read at realme's two addresses (i2c_addr_table 0x20 and 0x6e, 8-bit), and
 * off. Under cam_lock.
 */
static size_t
macro(char *out, size_t len)
{
	static const uint8_t addr[2] = { 0x10, 0x37 }, reg[2] = { 0xf0, 0xf1 };
	const struct cam_seq *q;
	uint8_t en0, en, now = 0, id[2];
	uint64_t t0;
	size_t o = 0;
	uint32_t k, a;
	bool ok = false;

	if (!ldo_rd(CAM_LDO_EN, &en0)) {
		say("cam: macro: the LDO chip (I2C%u 0x%02x) does not answer: nothing done\n", CAM_LDO_BUS, CAM_LDO_ADDR);
		return o;
	}
	if (en0 & CAM_LDO_JN1_ALL) {
		say("cam: macro: LDO enables %#x: a camera rail is on already: nothing done\n", en0);
		return o;
	}
	o += mt6781_cam_mclk_src(out, len, &ok);
	if (!ok) {
		say("cam: macro: nothing done\n");
		return o;
	}
	for (k = 0; k < CAM_MACRO_SEQ_N; k++) {
		q = &cam_macro_seq[k];
		if (q->kind == CAM_SEQ_LDO &&
		    !ldo_wr((uint8_t)CAM_LDO_OUT(q->n), (uint8_t)cam_ldo_code(q->n, q->mv), en0, &now)) {
			say("cam: macro: LDO%u out %#x <- %#x (%u mV) reads back %#x: nothing powered up\n", q->n,
			    CAM_LDO_OUT(q->n), cam_ldo_code(q->n, q->mv), q->mv, now);
			return o;
		}
	}

	t0 = mach_absolute_time();
	en = en0;
	o = pin(MT6781_CAM_MACRO_MCLK_OFF, out, len, o, &ok);
	for (k = 0; k < CAM_MACRO_SEQ_N && ok; k++) {
		q = &cam_macro_seq[k];
		if (q->kind == CAM_SEQ_LDO) {
			en |= CAM_LDO_BIT(q->n);
			ok = ldo_wr(CAM_LDO_EN, en, en0, &now);
			say("cam: macro: LDO%u on (%u mV): enables %#x%s\n", q->n, q->mv, now, ok ? "" : ": NOT AS WRITTEN");
		} else {
			o = pin(q->kind == CAM_SEQ_MCLK ? MT6781_CAM_MACRO_MCLK_ON : q->n ? MT6781_CAM_MACRO_RST_HIGH :
			    MT6781_CAM_MACRO_RST_LOW, out, len, o, &ok);
		}
		delay_for_interval(q->ms, NSEC_PER_MSEC);
	}
	for (a = 0; ok && a < 2; a++) {
		if (mapple_i2c_xfer_bus(MACRO_BUS, addr[a], &reg[0], 1, &id[0], 1) == 0 &&
		    mapple_i2c_xfer_bus(MACRO_BUS, addr[a], &reg[1], 1, &id[1], 1) == 0) {
			say("cam: macro: chip ID at I2C%u 0x%02x: %02x %02x (%s)\n", MACRO_BUS, addr[a], id[0], id[1],
			    ((uint32_t)id[0] << 8 | id[1]) == GC02M1_ID ? "GC02M1" : "not the GC02M1");
			break;
		}
		say("cam: macro: I2C%u 0x%02x: no answer\n", MACRO_BUS, addr[a]);
	}

	for (k = CAM_MACRO_SEQ_N; k-- > 0;) {
		q = &cam_macro_seq[k];
		if (q->kind == CAM_SEQ_LDO) {
			if (en & CAM_LDO_BIT(q->n)) {
				en &= ~CAM_LDO_BIT(q->n);
				ok = ldo_wr(CAM_LDO_EN, en, en0, &now);
				say("cam: macro: LDO%u off: enables %#x%s\n", q->n, now, ok ? "" : ": NOT AS WRITTEN");
			}
		} else {
			o = pin(q->kind == CAM_SEQ_MCLK ? MT6781_CAM_MACRO_MCLK_OFF : MT6781_CAM_MACRO_RST_LOW, out, len, o, &ok);
		}
		delay_for_interval(q->ms, NSEC_PER_MSEC);
	}
	for (k = 0; k < 3 && !(ldo_rd(CAM_LDO_EN, &now) && now == en0); k++) {
		(void)ldo_wr(CAM_LDO_EN, en0, en0, &now);
	}
	say("cam: macro: off %llu ms after power-up began: LDO enables %#x%s\n", ms_since(t0), now,
	    now == en0 ? " (as before)" : ": NOT AS BEFORE");
	return o;
}

/* 8 lower-case hex digits at *arg (after spaces) into *v; false otherwise. */
static bool
fnv_arg(const char **arg, uint32_t *v)
{
	const char *a = *arg;
	size_t n = 0;

	while (*a == ' ') {
		a++;
	}
	for (*v = 0; (*a >= '0' && *a <= '9') || (*a >= 'a' && *a <= 'f'); a++, n++) {
		*v = *v << 4 | (uint32_t)(*a <= '9' ? *a - '0' : *a - 'a' + 10);
	}
	*arg = a;
	return n == 8;
}

static const char no_file[] = "no file";

/* A table file read, its FNV-1a checked against want and its form by parse; NULL when it checks out. */
static const char *
load_table(const char *path, uint32_t want, struct cam_rx_tbl *tb,
    const char *(*parse)(const char *t, size_t len, struct cam_rx_tbl *tb), char *text, size_t max)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int resid = 0, err;
	size_t n;

	if ((err = vnode_open(path, FREAD, 0, 0, &vp, ctx)) == 0) {
		err = vn_rdwr(UIO_READ, vp, (caddr_t)text, (int)max, 0, UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx),
		    &resid, vfs_context_proc(ctx));
		vnode_close(vp, FREAD, ctx);
	}
	n = max - (size_t)resid;
	if (err != 0) {
		return err == ENOENT ? no_file : "not readable";
	}
	if (n == max) {
		return "longer than a table can be";
	}
	if (cam_rx_fnv(text, n) != want) {
		return "its FNV isn't the one given";
	}
	return parse(text, n, tb);
}

/* load_table, or the built-in table when the file is missing or doesn't check out. */
static const char *
load_or_builtin(const char *path, uint32_t want, struct cam_rx_tbl *tb,
    const char *(*parse)(const char *t, size_t len, struct cam_rx_tbl *tb), const char *builtin, char *text, size_t max)
{
	const char *why = load_table(path, want, tb, parse, text, max);

	if (why == NULL) {
		return NULL;
	}
	if (why != no_file) {
		printf("cam: step 5: %s: %s: the built-in table instead\n", path, why);
	}
	return parse(builtin, strlen(builtin), tb);
}

/* The frame, written for `pull`: lines x stride bytes, each line's first line bytes the image. */
static int
frame_write(const struct cam_sv_geom *g)
{
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	int resid = 0, err;

	if ((err = vnode_open(CAM_FRAME_FILE, O_CREAT | O_TRUNC | FWRITE | O_NOFOLLOW, 0600, VNODE_LOOKUP_NOFOLLOW, &vp,
	    ctx)) != 0) {
		return err;
	}
	err = vn_rdwr(UIO_WRITE, vp, (caddr_t)cam_buf, (int)(g->stride * g->lines), 0, UIO_SYSSPACE, IO_NOAUTH | IO_UNIT,
	    vfs_context_ucred(ctx), &resid, vfs_context_proc(ctx));
	vnode_close(vp, FWRITE, ctx);
	return err ? err : resid ? EIO : 0;
}

/*
 * "cam stream RXFNV" (step 3) and "cam frame RXFNV SVFNV" (step 4): the tables read and checked, then the steps; for
 * a frame, once all is off, its shape and the file. The whole output goes to the kernel log, a line at a time; the
 * link gets its end.
 */
static void
stream_cmd(const char *arg, bool frame, char *out, size_t outLen)
{
	static char text[CAM_RX_MAX * 20 + 1], full[32768];
	static struct cam_rx_tbl tb, sv;
	struct cam_sv_shape sh;
	struct cam_sv_geom g = { 0, 0, 0 };
	const char *why, *line, *nl;
	uint32_t want = 0, want_sv = 0, dma_line = 0, dma_lines = 0, i;
	size_t n, o;
	int err;

	if (!fnv_arg(&arg, &want) || (frame && !fnv_arg(&arg, &want_sv)) ||
	    (frame && !cam_sv_size_arg(arg, &dma_line, &dma_lines))) {
		snprintf(out, outLen, "cam: usage: cam stream RXFNV | cam frame RXFNV SVFNV [LINExLINES] (each table's "
		    "FNV-1a, 8 lower-case hex digits; a smaller DMA size, bytes a line and lines)\n");
		return;
	}
	if (frame && cam_buf == 0) {
		snprintf(out, outLen, "cam: step 4: no buffer (allocated at boot with mp_cam_steps >= 5): nothing done\n");
		return;
	}
	why = load_table(CAM_RX_TABLE, want, &tb, cam_rx_parse, text, sizeof(text));
	for (i = 0; why == NULL && i < tb.n; i++) {
		if (!mt6781_cam_rx_allowed_pa(tb.addr[i])) {
			why = "an address outside the receiver's";
		}
	}
	if (why != NULL) {
		snprintf(out, outLen, "cam: step 3: %s: %s: nothing done\n", CAM_RX_TABLE, why);
		return;
	}
	if (frame && (why = load_table(CAM_SV_TABLE, want_sv, &sv, cam_sv_parse, text, sizeof(text))) != NULL) {
		snprintf(out, outLen, "cam: step 4: %s: %s: nothing done\n", CAM_SV_TABLE, why);
		return;
	}
	o = (size_t)snprintf(full, sizeof(full), "cam: step 3: table %s: %u writes, %u reads, FNV %08x\n", CAM_RX_TABLE,
	    tb.nw, tb.n - tb.nw, want);
	if (frame) {
		(void)cam_sv_geom(&sv, &g);
		if (!cam_sv_shrink(&g, dma_line, dma_lines)) {
			snprintf(out, outLen, "cam: step 4: DMA size %u x %u: not within the table's grab window: nothing done\n",
			    dma_line, dma_lines);
			return;
		}
		sv_st.dma_line = dma_line;
		sv_st.dma_lines = dma_lines;
		o += (size_t)snprintf(full + o, sizeof(full) - o, "cam: step 4: table %s: %u writes, FNV %08x; frame %u lines "
		    "of %u bytes, stride %u%s; buffer %#llx, %u bytes\n", CAM_SV_TABLE, sv.nw, want_sv, g.lines, g.line,
		    g.stride, dma_line || dma_lines ? " (asked for)" : "", (unsigned long long)cam_buf_pa, CAM_BUF_SIZE);
	}
	frame_taken = false;
	o += power(full + o, sizeof(full) - o, true, &tb, frame ? &sv : NULL);
	if (frame && frame_taken && o < sizeof(full)) {
		flush_dcache64((addr64_t)cam_buf_pa, CAM_BUF_SIZE, TRUE);
		cam_sv_analyse((const uint8_t *)cam_buf, &g, &sh);
		err = frame_write(&g);
		o += (size_t)snprintf(full + o, sizeof(full) - o, "cam: step 4: frame: %u lines with data (%u to %u), %u to %u "
		    "bytes a line (a RAW10 line is %u); %u bytes changed past the frame, %u in the second DMA's slot, %u in "
		    "the guard%s; %s: %s\n", sh.lines, sh.first, sh.last, sh.min, sh.max, g.line, sh.beyond, sh.slot,
		    sh.guard, sh.guard ? " (WRITTEN PAST THE SLOT)" : "", CAM_FRAME_FILE, err ? "NOT WRITTEN" : "written");
	}
	log_lines(full);
	n = strlen(full);
	line = full;
	if (n + 100 > outLen) {
		line = full + n - (outLen - 100);
		line = (nl = strchr(line, '\n')) != NULL ? nl + 1 : line;
	}
	snprintf(out, outLen, "%s%s", line == full ? "" : "cam: (the whole output is in the kernel log; its end:)\n", line);
}

/* Step 5's thread: steps 1-4 with the ring, under cam_lock, then off. */
static void
ring_thread(__unused void *arg, __unused wait_result_t w)
{
	static char full[32768];

	lck_mtx_lock(&cam_lock);
	ring_mode = true;
	ring_ran = false;
	sv_st.dma_line = ring_dma_line;
	sv_st.dma_lines = ring_dma_lines;
	full[0] = 0;
	(void)power(full, sizeof(full), true, &ring_tb, &ring_sv);
	ring_mode = false;
	lck_mtx_unlock(&cam_lock);
	log_lines(full);
	lck_mtx_lock(&ring_lock);
	ring.fault = ring.fault || (!ring_ran && !ring.stop);
	ring.state = RING_OFF;
	wakeup(&ring.state);
	wakeup(&ring.seq);
	lck_mtx_unlock(&ring_lock);
	thread_terminate(current_thread());
}

/* The tables named by mp_cam_rx and mp_cam_sv, or the built-in ones; NULL when both are good. */
static const char *
ring_tables(void)
{
	static char text[CAM_RX_MAX * 20 + 1];
	char arg[16] = "";
	const char *a = arg, *why;
	uint32_t want = 0, i;

	if (!PE_parse_boot_argn("mp_cam_rx", arg, sizeof(arg)) || !fnv_arg(&a, &want)) {
		return "no mp_cam_rx";
	}
	if ((why = load_or_builtin(CAM_RX_TABLE, want, &ring_tb, cam_rx_parse, cam_rx_builtin, text,
	    sizeof(text))) != NULL) {
		return why;
	}
	for (i = 0; i < ring_tb.n; i++) {
		if (!mt6781_cam_rx_allowed_pa(ring_tb.addr[i])) {
			return "an address outside the receiver's";
		}
	}
	a = arg;
	if (!PE_parse_boot_argn("mp_cam_sv", arg, sizeof(arg)) || !fnv_arg(&a, &want)) {
		return "no mp_cam_sv";
	}
	if ((why = load_or_builtin(CAM_SV_TABLE, want, &ring_sv, cam_sv_parse, cam_sv_builtin, text,
	    sizeof(text))) != NULL) {
		return why;
	}
	if (!cam_sv_geom(&ring_sv, &ring.g)) {
		return "no grab window";
	}
	arg[0] = 0;
	ring_dma_line = ring_dma_lines = 0;
	if (PE_parse_boot_argn("mp_cam_dma", arg, sizeof(arg)) && (!cam_sv_size_arg(arg, &ring_dma_line,
	    &ring_dma_lines) || !cam_sv_shrink(&ring.g, ring_dma_line, ring_dma_lines))) {
		return "mp_cam_dma isn't LINExLINES within the grab window";
	}
	return cam_ring_fits(&ring.g) ? NULL : "its frame doesn't fit the ring";
}

/* The first open starts step 5 (after a stopping one has ended); a fault keeps it off until reboot. */
static int
cam_node_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	struct timespec ts = { 0, 100 * NSEC_PER_MSEC };
	const char *why;
	thread_t t;
	int err = 0;

	if (steps < 6 || jn1_mode != JN1_HS_VIDEO || cam_buf == 0) {
		return ENODEV;
	}
	lck_mtx_lock(&ring_lock);
	for (int k = 0; k < 50 && ring.state == RING_STOPPING; k++) {
		(void)msleep(&ring.state, &ring_lock, PZERO, "camoff", &ts);
	}
	if (ring.fault) {
		err = EIO;
	} else if (ring.state == RING_STOPPING) {
		err = EBUSY;
	} else if (ring.state == RING_OFF) {
		if ((why = ring_tables()) != NULL) {
			printf("cam: step 5: %s: not started\n", why);
			err = ENXIO;
		} else {
			ring.stop = ring.ae_new = false;
			ring.seq = ring.read_seq = 0;
			/* until the stream reads them back: what step 2 leaves (0x0340, 0x0202) and the gain it reads (0x20) */
			ring.ae.frame_lines = JN1_HS_FRAME_LINES;
			ring.ae.lines = 0x100;
			ring.ae.gain = JN1_GAIN_UNITY;
			ring.last_read = mach_absolute_time();
			ring.state = RING_UP;
			if (kernel_thread_start(ring_thread, NULL, &t) == KERN_SUCCESS) {
				thread_deallocate(t);
			} else {
				ring.state = RING_OFF;
				err = ENOMEM;
			}
		}
	}
	lck_mtx_unlock(&ring_lock);
	return err;
}

/* The last close. */
static int
cam_node_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(&ring_lock);
	if (ring.state == RING_UP) {
		ring.stop = true;
		ring.state = RING_STOPPING;
		wakeup(&ring.seq);
	}
	lck_mtx_unlock(&ring_lock);
	return 0;
}

static void
ring_head(struct cam_frame_head *h, uint64_t seq, uint64_t time, const struct cam_jn1_ae *ae,
    const struct cam_sv_geom *g)
{
	memset(h, 0, sizeof(*h));
	memcpy(h->magic, CAM_FRAME_MAGIC, sizeof(h->magic));
	h->header_bytes = sizeof(*h);
	h->width = ring_dma_line != 0 ? g->line : g->line * 8 / 10;
	h->height = g->lines;
	h->stride = ring_dma_line != 0 ? cam_raw10_bytes(g->line) : g->stride;
	h->format = CAM_FRAME_RAW10;
	h->bayer = CAM_FRAME_GRBG;
	h->black = 64;
	h->sequence = seq;
	h->time = time;
	h->exposure_lines = ae->lines;
	h->line_ns = JN1_HS_LINE_NS;
	h->gain = ae->gain;
	h->gain_unity = JN1_GAIN_UNITY;
	h->gain_max = JN1_GAIN_MAX;
	h->frame_lines = ae->frame_lines;
	h->frame_lines_min = JN1_HS_FRAME_LINES;
	h->frame_lines_max = JN1_FRAME_LINES_MAX;
	h->margin = JN1_MARGIN;
	h->sensor = CAM_FRAME_WIDE;
	h->focus = CAM_FRAME_NO_FOCUS;
}

/*
 * A buffer of the header's size: the header, at once. Otherwise the newest frame not read yet, waited for up to
 * RING_READ_MS (EAGAIN): its header, then as many of its bytes as fit.
 */
static int
cam_node_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct cam_frame_head h;
	struct cam_jn1_ae ae;
	struct cam_sv_geom g;
	const uint8_t *src;
	uint8_t line10[3000];   /* a repacked line: 2400 samples, the widest 8-bit DMA line hs_video's window allows */
	uint64_t seq, time, t0 = mach_absolute_time(), ns;
	uint32_t slot;
	struct timespec ts;
	int err = 0;

	if (uio_resid(uio) < (user_ssize_t)sizeof(h)) {
		return EINVAL;
	}
	lck_mtx_lock(&ring_lock);
	if (ring.fault) {
		lck_mtx_unlock(&ring_lock);
		return EIO;
	}
	if (uio_resid(uio) == (user_ssize_t)sizeof(h)) {
		ring_head(&h, ring.seq, ring.time, &ring.ae, &ring.g);
		lck_mtx_unlock(&ring_lock);
		return uiomove((caddr_t)&h, sizeof(h), uio);
	}
	ring.last_read = t0;
	while (err == 0 && ring.state == RING_UP && !ring.fault && ring.seq == ring.read_seq) {
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (ns >= RING_READ_MS * NSEC_PER_MSEC) {
			err = EAGAIN;
			break;
		}
		ns = RING_READ_MS * NSEC_PER_MSEC - ns;
		ts.tv_sec = (long)(ns / NSEC_PER_SEC);
		ts.tv_nsec = (long)(ns % NSEC_PER_SEC);
		err = msleep(&ring.seq, &ring_lock, PCATCH | PZERO, "camrd", &ts);
		err = err == EWOULDBLOCK ? EAGAIN : err;
	}
	if (err == 0 && ring.fault) {
		err = EIO;
	} else if (err == 0 && ring.seq == ring.read_seq) {
		err = EAGAIN;
	}
	seq = ring.read_seq = ring.seq;
	slot = ring.slot;
	time = ring.time;
	ae = ring.frame_ae;
	g = ring.g;
	ring.last_read = mach_absolute_time();
	lck_mtx_unlock(&ring_lock);
	if (err != 0) {
		return err;
	}
	ring_head(&h, seq, time, &ae, &g);
	if ((err = uiomove((caddr_t)&h, sizeof(h), uio)) != 0) {
		return err;
	}
	src = (const uint8_t *)(cam_buf + (vm_offset_t)slot * cam_ring_slot_bytes(&g));
	if (ring_dma_line != 0 && cam_raw10_bytes(g.line) > sizeof(line10)) {
		return EIO;
	}
	if (ring_dma_line == 0) {
		return uiomove((caddr_t)src, (int)MIN((user_ssize_t)(g.stride * g.lines), uio_resid(uio)), uio);
	}
	for (uint32_t y = 0; err == 0 && y < g.lines && uio_resid(uio) > 0; y++) {
		cam_pack8to10(src + (size_t)y * g.stride, g.line, line10);
		err = uiomove((caddr_t)line10, (int)MIN((user_ssize_t)cam_raw10_bytes(g.line), uio_resid(uio)), uio);
	}
	return err;
}

/* An exposure command, kept for after the next SOF; other commands aren't there. */
static int
cam_node_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct cam_cmd c;
	struct cam_jn1_ae ae;
	int err;

	if (uio_resid(uio) < (user_ssize_t)sizeof(c)) {
		return EINVAL;
	}
	if ((err = uiomove((caddr_t)&c, sizeof(c), uio)) != 0) {
		return err;
	}
	if (c.command != CAM_CMD_EXPOSURE) {
		return ENOTSUP;
	}
	ae = cam_jn1_ae_clamp(c.a, c.b, c.c);
	lck_mtx_lock(&ring_lock);
	ring.pending = ae;
	ring.ae_new = true;
	lck_mtx_unlock(&ring_lock);
	return 0;
}

static const struct cdevsw cam_cdevsw = {
	.d_open = cam_node_open, .d_close = cam_node_close, .d_read = cam_node_read, .d_write = cam_node_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select, .d_mmap = eno_mmap,
	.d_strategy = eno_strat, .d_type = 0
};

void
mtk_cam_link(const char *args, char *out, size_t outLen)
{
	bool pwr, init, stream, frame, mac;

	while (*args == ' ') {
		args++;
	}
	pwr = strncmp(args, "power", 5) == 0;
	init = strncmp(args, "init", 4) == 0;
	stream = strncmp(args, "stream", 6) == 0;
	frame = strncmp(args, "frame", 5) == 0;
	mac = strncmp(args, "macro", 5) == 0;
	if (steps < (frame ? 5u : stream ? 4u : init ? 3u : pwr || mac ? 2u : 1u)) {
		snprintf(out, outLen, "cam: mp_cam_steps=%u: nothing %s\n", steps,
		    pwr || init || stream || frame || mac ? "powered" : "read");
		return;
	}
	lck_mtx_lock(&ring_lock);
	if (ring.state != RING_OFF) {
		lck_mtx_unlock(&ring_lock);
		snprintf(out, outLen, "cam: step 5 is streaming to /dev/mapple-camera: nothing done\n");
		return;
	}
	lck_mtx_unlock(&ring_lock);
	lck_mtx_lock(&cam_lock);
	if (stream || frame) {
		stream_cmd(args + (frame ? 5 : 6), frame, out, outLen);
	} else if (pwr || init) {
		power(out, outLen, init, NULL, NULL);
	} else if (mac) {
		macro(out, outLen);
	} else {
		status(out, outLen);
	}
	lck_mtx_unlock(&cam_lock);
}

/*
 * Step 0 at boot, once the GPIO and I2C2 drivers are there (a transfer of no bytes is refused without bus traffic).
 */
static void
boot_status(__unused void *arg, __unused wait_result_t w)
{
	int level;

	for (int i = 0; i < 40 && (mapple_gpio_get(122, &level) != 0 ||
	    mapple_i2c_xfer_bus(CAM_LDO_BUS, CAM_LDO_ADDR, NULL, 0, NULL, 0) == -1); i++) {
		delay_for_interval(250, NSEC_PER_MSEC);
	}
	lck_mtx_lock(&cam_lock);
	status(boot_line, sizeof(boot_line));
	printf("%s", boot_line);
	lck_mtx_unlock(&cam_lock);
	thread_terminate(current_thread());
}

/*
 * /dev/mapple-camera once the root is mounted (devfs takes no node before, devfs_tree.c devfs_make_node), as
 * usb_link.c makes /dev/mapplelink; its major searched from 24 up, as bsd_stubs.c's cdevsw_add advises.
 */
static void
node_thread(__unused void *arg, __unused wait_result_t w)
{
	int k, major = -1;

	for (k = 0; k < 240 && rootvnode == NULLVP; k++) {
		delay_for_interval(250, NSEC_PER_MSEC);
	}
	if (rootvnode != NULLVP) {
		major = cdevsw_add(-24, &cam_cdevsw);
	}
	printf("cam: step 5: /dev/mapple-camera %s (major %d, %d ms after start)\n", major >= 0 &&
	    devfs_make_node(makedev(major, 0), DEVFS_CHAR, CAM_NODE_UID, CAM_NODE_UID, 0600, "mapple-camera") != NULL ?
	    "made" : "NOT MADE", major, k * 250);
	thread_terminate(current_thread());
}

/* This phone's lane trims from the loader's block, if it is there and not in memory XNU uses. */
static void
trim_load(void)
{
	uint64_t pa = 0;

	if (PE_parse_boot_argn("mp_dvfs_tbl", &pa, sizeof(pa)) && pa > CAM_TRIM_BEFORE && (pa & 15) == 0) {
		pa -= CAM_TRIM_BEFORE;
		if (pa < gPhysBase || pa >= gPhysBase + gPhysSize || mapple_pa_in_hole(pa)) {
			trim_ok = cam_trim_decode((const volatile uint32_t *)ml_io_map(pa, CAM_TRIM_BEFORE), trim);
		}
	}
	printf("cam: this phone's lane trims: %s\n", trim_ok ? "from its fuses" : "not passed, or not usable");
}

void
mtk_cam_start(void)
{
	thread_t t;
	uint32_t record = 1;
	char mode[16] = "";

	(void)PE_parse_boot_argn("mp_bootrec", &record, sizeof(record));
	(void)PE_parse_boot_argn("mp_cam_steps", &steps, sizeof(steps));
	(void)PE_parse_boot_argn("mp_cam_mode", mode, sizeof(mode));
	jn1_mode = strcmp(mode, "hs") == 0 ? JN1_HS_VIDEO : JN1_PREVIEW;
	if (record == 0) {
		steps = 0;
	}
	if (steps > 6) {
		printf("cam: mp_cam_steps=%u: only steps 0 to 5 are there, taken as 6\n", steps);
		steps = 6;
	}
	printf("cam: mp_cam_steps=%u%s, JN1 mode %s\n", steps, record == 0 ? " (safe boot)" : "",
	    cam_jn1_modes[jn1_mode].name);
	if (steps >= 4) {
		trim_load();
	}
	if (steps >= 5) {
		/* below 4 GB: camsv3's DMA gets physical addresses with ADDR_BIT32 cleared */
		if (kmem_alloc_contig(kernel_map, &cam_buf, CAM_BUF_SIZE, PAGE_MASK, (ppnum_t)(atop_64(1ULL << 32) - 1), 0,
		    KMA_DATA | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			cam_buf = 0;
		} else {
			cam_buf_pa = ptoa_64(pmap_find_phys(kernel_pmap, (addr64_t)cam_buf));
		}
		printf("cam: step 4: buffer %u bytes at %#llx%s\n", CAM_BUF_SIZE, (unsigned long long)cam_buf_pa,
		    cam_buf ? "" : ": NOT ALLOCATED");
	}
	if (steps >= 6 && cam_buf != 0 && kernel_thread_start(node_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
	if (steps >= 1 && kernel_thread_start(boot_status, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}
#endif /* ARM64_BOARD_CONFIG_MT6781 */
