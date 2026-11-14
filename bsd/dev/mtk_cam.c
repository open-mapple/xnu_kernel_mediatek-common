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
 *    mode as realme's driver sets it (mtk_cam_jn1.h; streaming stays off) and its registers read back; then step
 *    1's off. Nothing is written to the sensor unless its ID reads 38 e1, and nothing more after the first write it
 *    doesn't answer or that comes past UP_MS.
 * 3  only on the USB link's "cam stream FNV": steps 1 and 2, then the CSI-2 receiver powered (CAM and CSI domains,
 *    SENINF's gate: osfmk/arm64/mt6781_cam.c) and set up from the table in CAM_RX_TABLE (mtk_cam_rx.h) if it hashes
 *    to FNV; the JN1 streams for 200 ms while the receiver's counters are read; then stream off, the receiver's
 *    enables put back, its power off, and step 1's off. Nothing is powered unless the table checks out.
 */
#if defined(ARM64_BOARD_CONFIG_MT6781)
#include <stdbool.h>
#include <stdint.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/vnode_internal.h>
#include "mtk_cam_ldo.h"
#include "mtk_cam_jn1.h"
#include "mtk_cam_rx.h"

extern kern_return_t thread_terminate(thread_t thread);
extern int mapple_i2c_xfer_bus(uint32_t bus, uint8_t addr, const uint8_t *wbuf, uint32_t wlen, uint8_t *rbuf, uint32_t rlen);
extern int mapple_gpio_get(uint32_t pin, int *high);                                    /* iokit/Kernel/arm/MTKIO.cpp */
extern void mt6781_gpio_pin(uint32_t pin, uint32_t *mode, bool *output, bool *high);   /* osfmk/arm64/mt6781_afe.c */
extern size_t mt6781_cam_status(char *out, size_t len);                                 /* osfmk/arm64/mt6781_cam.c */
extern size_t mt6781_cam_mclk_src(char *out, size_t len, bool *ok);
extern size_t mt6781_cam_pin(int op, char *out, size_t len, bool *ok);
extern size_t mt6781_cam_rx_power(bool on, char *out, size_t len, bool *ok);
extern bool mt6781_cam_rx_allowed_pa(uint32_t pa);
extern bool mt6781_cam_rx_rw(bool write, uint32_t pa, uint32_t *v);
void mtk_cam_start(void);                                                               /* MTKPwrap::start */
void mtk_cam_link(const char *args, char *out, size_t outLen);                          /* bsd/dev/usb_link.c */

#define JN1_BUS         4
#define JN1_ADDR        0x2d
#define JN1_CHIP_ID     0x38e1
#define UP_MS           2000
#define CAM_RX_TABLE    "/private/var/root/cam-seninf.txt"
#define STREAM_SAMPLES  7       /* 200 ms of a 30 fps stream, 33 ms apart */
#define JN1_BOOT_MS     10      /* on top of MCLK's 2 ms: Android reads the ID ~6 ms after MCLK, the Hot 20 ~13 ms */
#define MT6781_CAM_RST_LOW      0       /* mt6781_cam.h */
#define MT6781_CAM_RST_HIGH     1
#define MT6781_CAM_MCLK_OFF     2
#define MT6781_CAM_MCLK_ON      3

static LCK_GRP_DECLARE(cam_grp, "mp_cam");
static LCK_MTX_DECLARE(cam_lock, &cam_grp);
static uint32_t steps;
static char boot_line[2048];

/* RST of the four sensors, the LDO chip's enable, their MCLK pins (CMMCLKn: mode 1, GPIO60 mode 3), I2C2 and I2C4 */
static const struct {
	uint16_t pin;
	const char *name;
} pins[] = {
	{ 20, "rst-main" }, { 18, "rst-front" }, { 22, "rst-macro" }, { 26, "rst-depth" }, { 122, "ldo-en" },
	{ 141, "mclk-main" }, { 140, "mclk-front" }, { 142, "mclk-macro" }, { 60, "mclk-depth" },
	{ 148, "scl2" }, { 149, "sda2" }, { 152, "scl4" }, { 153, "sda4" },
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
static void
rx_stream(const struct cam_rx_tbl *tb, const struct cam_jn1_io *jio, char *out, size_t len, size_t *op)
{
	static uint32_t pre[CAM_RX_MAX], first[CAM_RX_MAX], last[CAM_RX_MAX];
	static const uint32_t key[4] = { 0x1a004d30, 0x1a004508, 0x1a004adc, 0x1a004ac8 };    /* sizes, packets, status */
	const struct cam_rx_io io = { NULL, rx_rw };
	uint32_t done = 0, i, k;
	uint8_t fc0 = 0xff, fc = 0xff;
	size_t o = *op;
	bool pwr = false, streamed = false, sent = false;
	int at;

	o += mt6781_cam_rx_power(true, out + (o < len ? o : len), o < len ? len - o : 0, &pwr);
	if (pwr) {
		done = cam_rx_write(tb, &io, pre, out, len, &o);
	}
	if (pwr && done == tb->nw && jio->late(jio->ctx)) {
		say("cam: step 3: past %u ms since power-up began: no stream\n", UP_MS);
	} else if (pwr && done == tb->nw) {
		jio->wait_ms(jio->ctx, 5);
		sent = jio->wr(jio->ctx, 0x0100, 0x01, 1);
		jio->wait_ms(jio->ctx, 5);
		say("cam: step 3: stream on: %s\n", sent ? "0x0100 <- 01" : "0x0100 <- 01 not answered");
		streamed = true;
		for (k = 0; sent && k < STREAM_SAMPLES; k++) {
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
		for (i = tb->nw; sent && i < tb->n; i++) {
			say("cam: step 3: r %08x %08x -> %08x (Android %08x)%s\n", tb->addr[i], first[i], last[i], tb->val[i],
			    first[i] != last[i] ? " moves" : "");
		}
		if (sent) {
			int sz0 = rx_find(tb, key[0]), sz1 = rx_find(tb, key[1]), pk = rx_find(tb, key[2]), st = rx_find(tb, key[3]);

			say("cam: step 3: frame count %s, sizes %s, packets %s, CSI-2 status bits Android didn't have %#x\n",
			    fc != fc0 && fc != 0xff ? "moves" : "STILL", sz0 >= 0 && sz1 >= 0 && last[sz0] == tb->val[sz0] &&
			    last[sz1] == tb->val[sz1] ? "as Android" : "NOT AS ANDROID", pk >= 0 && first[pk] != last[pk] ?
			    "counted" : "NOT COUNTED", st >= 0 ? last[st] & ~tb->val[st] : 0xffffffffu);
		}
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
power(char *out, size_t len, bool init, const struct cam_rx_tbl *tb)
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
		if ((init || tb != NULL) && cam_jn1_setup(&io, out, len, &o) && tb != NULL) {
			rx_stream(tb, &io, out, len, &o);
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
 * "cam stream FNV": the table read and checked (form, FNV, every address the receiver's), then steps 1-3. The whole
 * output goes to the kernel log, a line at a time; the link gets its end.
 */
static void
stream_cmd(const char *arg, char *out, size_t outLen)
{
	static char text[CAM_RX_MAX * 20 + 1], full[12288];
	static struct cam_rx_tbl tb;
	vfs_context_t ctx = vfs_context_kernel();
	vnode_t vp = NULLVP;
	const char *why = NULL, *line, *nl;
	uint32_t want = 0, i;
	int resid = 0, err;
	size_t n = 0, o;

	while (*arg == ' ') {
		arg++;
	}
	for (; (*arg >= '0' && *arg <= '9') || (*arg >= 'a' && *arg <= 'f'); arg++, n++) {
		want = want << 4 | (uint32_t)(*arg <= '9' ? *arg - '0' : *arg - 'a' + 10);
	}
	if (n != 8) {
		snprintf(out, outLen, "cam: usage: cam stream FNV (the table's FNV-1a, 8 lower-case hex digits)\n");
		return;
	}
	if ((err = vnode_open(CAM_RX_TABLE, FREAD, 0, 0, &vp, ctx)) == 0) {
		err = vn_rdwr(UIO_READ, vp, (caddr_t)text, sizeof(text), 0, UIO_SYSSPACE, IO_NOAUTH, vfs_context_ucred(ctx),
		    &resid, vfs_context_proc(ctx));
		vnode_close(vp, FREAD, ctx);
	}
	n = sizeof(text) - (size_t)resid;
	if (err != 0) {
		snprintf(out, outLen, "cam: step 3: %s: error %d: nothing done\n", CAM_RX_TABLE, err);
		return;
	}
	if (n == sizeof(text)) {
		why = "longer than a table can be";
	} else if (cam_rx_fnv(text, n) != want) {
		snprintf(out, outLen, "cam: step 3: %s: FNV %08x, not %08x: nothing done\n", CAM_RX_TABLE, cam_rx_fnv(text, n),
		    want);
		return;
	} else {
		why = cam_rx_parse(text, n, &tb);
	}
	for (i = 0; why == NULL && i < tb.n; i++) {
		if (!mt6781_cam_rx_allowed_pa(tb.addr[i])) {
			why = "an address outside the receiver's";
		}
	}
	if (why != NULL) {
		snprintf(out, outLen, "cam: step 3: %s: %s: nothing done\n", CAM_RX_TABLE, why);
		return;
	}
	o = (size_t)snprintf(full, sizeof(full), "cam: step 3: table %s: %u writes, %u reads, FNV %08x\n", CAM_RX_TABLE,
	    tb.nw, tb.n - tb.nw, want);
	o += power(full + o, sizeof(full) - o, true, &tb);
	for (line = full; *line != 0; line = nl + 1) {
		if ((nl = strchr(line, '\n')) == NULL) {
			printf("%s\n", line);
			break;
		}
		printf("%.*s\n", (int)(nl - line), line);
	}
	n = strlen(full);
	line = full;
	if (n + 100 > outLen) {
		line = full + n - (outLen - 100);
		line = (nl = strchr(line, '\n')) != NULL ? nl + 1 : line;
	}
	snprintf(out, outLen, "%s%s", line == full ? "" : "cam: (the whole output is in the kernel log; its end:)\n", line);
}

void
mtk_cam_link(const char *args, char *out, size_t outLen)
{
	bool pwr, init, stream;

	while (*args == ' ') {
		args++;
	}
	pwr = strncmp(args, "power", 5) == 0;
	init = strncmp(args, "init", 4) == 0;
	stream = strncmp(args, "stream", 6) == 0;
	if (steps < (stream ? 4u : init ? 3u : pwr ? 2u : 1u)) {
		snprintf(out, outLen, "cam: mp_cam_steps=%u: nothing %s\n", steps, pwr || init || stream ? "powered" : "read");
		return;
	}
	lck_mtx_lock(&cam_lock);
	if (stream) {
		stream_cmd(args + 6, out, outLen);
	} else if (pwr || init) {
		power(out, outLen, init, NULL);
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

void
mtk_cam_start(void)
{
	thread_t t;
	uint32_t record = 1;

	(void)PE_parse_boot_argn("mp_bootrec", &record, sizeof(record));
	(void)PE_parse_boot_argn("mp_cam_steps", &steps, sizeof(steps));
	if (record == 0) {
		steps = 0;
	}
	if (steps > 4) {
		printf("cam: mp_cam_steps=%u: only steps 0 to 3 are there, taken as 4\n", steps);
		steps = 4;
	}
	printf("cam: mp_cam_steps=%u%s\n", steps, record == 0 ? " (safe boot)" : "");
	if (steps >= 1 && kernel_thread_start(boot_status, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}
#endif /* ARM64_BOARD_CONFIG_MT6781 */
