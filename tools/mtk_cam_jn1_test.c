/*
 * bsd/dev/mtk_cam_jn1.h against a fake JN1: the writes in realme's order and nothing else, the ID checks, the
 * stop at every failure (no I2C after it, so the caller's power-off follows at once) and the read-backs.
 *   cc -Wall tools/mtk_cam_jn1_test.c -o cam_jn1_test && ./cam_jn1_test
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../bsd/dev/mtk_cam_jn1.h"

enum { EV_WR, EV_RD, EV_WAIT };

static struct fake {
	uint8_t reg[0x10000];
	struct {
		int kind;
		uint16_t reg, val;
		uint32_t bytes;
	} ev[1024];
	uint32_t nev, writes;
	uint32_t nack_at, late_at;      /* the write that is not answered / that comes past the limit; 0 = none */
	bool id_lost;                   /* the ID reads 00 00 after the soft reset */
	uint16_t skew;                  /* a register that reads back one more than written */
} f;

static void
reset(void)
{
	memset(&f, 0, sizeof(f));
	f.reg[0x0000] = 0x38;
	f.reg[0x0001] = 0xe1;
	f.reg[0x0005] = 0xff;
	f.reg[0x0101] = 0x03;
}

static bool
wr(void *c, uint16_t reg, uint16_t val, uint32_t bytes)
{
	(void)c;
	assert(f.nev < 1024);
	f.ev[f.nev].kind = EV_WR, f.ev[f.nev].reg = reg, f.ev[f.nev].val = val, f.ev[f.nev++].bytes = bytes;
	if (++f.writes == f.nack_at) {
		return false;
	}
	if (reg == 0x6010 && f.id_lost) {
		f.reg[0x0000] = f.reg[0x0001] = 0;
	}
	if (reg >= 0x0100 && reg < 0x6000) {    /* the ID registers keep their value, as the sensor's do */
		if (bytes == 2) {
			f.reg[reg] = (uint8_t)(val >> 8);
			f.reg[reg + 1] = (uint8_t)val;
		} else {
			f.reg[reg] = (uint8_t)val;
		}
		if (reg == f.skew) {
			f.reg[reg + 1]++;
		}
	}
	return true;
}

static bool
rd(void *c, uint16_t reg, uint8_t *v, uint32_t bytes)
{
	(void)c;
	assert(f.nev < 1024);
	f.ev[f.nev].kind = EV_RD, f.ev[f.nev].reg = reg, f.ev[f.nev++].bytes = bytes;
	for (uint32_t i = 0; i < bytes; i++) {
		v[i] = f.reg[(uint16_t)(reg + i)];
	}
	return true;
}

static void
wait_ms(void *c, uint32_t ms)
{
	(void)c;
	f.ev[f.nev].kind = EV_WAIT, f.ev[f.nev++].val = (uint16_t)ms;
}

static bool
late(void *c)
{
	(void)c;
	return f.late_at != 0 && f.writes + 1 >= f.late_at;
}

static const struct cam_jn1_io io = { NULL, wr, rd, wait_ms, late };
static char out[4096];
static uint32_t mode = JN1_PREVIEW;

static bool
run(void)
{
	size_t o = 0;

	out[0] = 0;
	return cam_jn1_setup(&io, mode, out, sizeof(out), &o);
}

/* index of the n-th write (1-based) in the event list */
static uint32_t
at_write(uint32_t n)
{
	for (uint32_t i = 0, w = 0; i < f.nev; i++) {
		if (f.ev[i].kind == EV_WR && ++w == n) {
			return i;
		}
	}
	assert(0);
	return 0;
}

int
main(void)
{
	uint32_t i, w, h = 0x811c9dc5u;

	/* all of it: 315 writes, the 314 of the tables hashing to the listed sequence */
	reset();
	assert(run() && strstr(out, "315 of 315 writes") && strstr(out, "as listed") && strstr(out, "as expected"));
	assert(f.writes == JN1_WRITES);
	for (i = 0, w = 0; i < f.nev; i++) {
		if (f.ev[i].kind != EV_WR) {
			continue;
		}
		w++;
		assert(f.ev[i].bytes == (w == JN1_WRITES ? 1u : 2u));
		assert(f.ev[i].reg != 0x0100);                          /* never streaming */
		assert(f.ev[i].reg < 0x0a00 || f.ev[i].reg > 0x0a1f);   /* nothing to the OTP's controls */
		if (w < JN1_WRITES) {
			h = cam_jn1_fnv(h, f.ev[i].reg, f.ev[i].val);
		}
	}
	assert(h == 0x1cb28325u && strstr(out, "preview:"));

	/* sensor_init's order: the ID read first, write 6 the soft reset, 5 ms, write 7, 10 ms, the ID again, write 8 */
	assert(f.ev[0].kind == EV_RD && f.ev[0].reg == 0x0000 && f.ev[1].reg == 0x0001 && f.ev[2].reg == 0x0002);
	{
		static const uint16_t r[7][2] = { { 0x6028, 0x4000 }, { 0x0000, 0x0003 }, { 0x0000, 0x38e1 },
			{ 0x001e, 0x0007 }, { 0x6028, 0x4000 }, { 0x6010, 0x0001 }, { 0x6226, 0x0001 } };
		for (w = 1; w <= 7; w++) {
			i = at_write(w);
			assert(f.ev[i].reg == r[w - 1][0] && f.ev[i].val == r[w - 1][1]);
		}
	}
	i = at_write(6);
	assert(f.ev[i + 1].kind == EV_WAIT && f.ev[i + 1].val == 5 && at_write(7) == i + 2);
	i = at_write(7);
	assert(f.ev[i + 1].kind == EV_WAIT && f.ev[i + 1].val == 10);
	assert(f.ev[i + 2].kind == EV_RD && f.ev[i + 2].reg == 0x0000 && f.ev[i + 3].reg == 0x0001);
	assert(at_write(8) == i + 4);

	/* the tables' joins and ends (writes 8, 32, 37, 38, 275, 309, 314) */
	assert(f.ev[at_write(8)].reg == 0x6028 && f.ev[at_write(8)].val == 0x2400);
	assert(f.ev[at_write(9)].reg == 0x602a && f.ev[at_write(9)].val == 0x1354);
	assert(f.ev[at_write(32)].reg == 0x6028 && f.ev[at_write(32)].val == 0x4000);
	assert(f.ev[at_write(37)].reg == 0x011a && f.ev[at_write(37)].val == 0x0001);
	assert(f.ev[at_write(38)].reg == 0x6028 && f.ev[at_write(38)].val == 0x2400);
	assert(f.ev[at_write(275)].reg == 0x6028 && f.ev[at_write(275)].val == 0x4000);
	assert(f.ev[at_write(306)].reg == 0x0340 && f.ev[at_write(306)].val == 0x0fd6);
	assert(f.ev[at_write(309)].reg == 0x0202 && f.ev[at_write(309)].val == 0x0100);
	assert(f.ev[at_write(314)].reg == 0x6226 && f.ev[at_write(314)].val == 0x0000);

	/* write 315: 0x0101 read, then written with its two flip bits cleared, nothing else of it changed */
	i = at_write(315);
	assert(f.ev[i - 1].kind == EV_RD && f.ev[i - 1].reg == 0x0101 && f.ev[i].reg == 0x0101 && f.ev[i].val == 0);
	reset();
	f.reg[0x0101] = 0x83;
	assert(run() && f.ev[at_write(315)].val == 0x80);

	/* only reads after write 315; waits 5 and 10 ms in all */
	for (i = at_write(315) + 1, w = 0; i < f.nev; i++) {
		assert(f.ev[i].kind == EV_RD);
	}
	for (i = 0, w = 0; i < f.nev; i++) {
		w += f.ev[i].kind == EV_WAIT ? f.ev[i].val : 0;
	}
	assert(w == 15);

	/* gate: the ID as it reads 2 ms after MCLK (e1 38): nothing written */
	reset();
	f.reg[0x0000] = 0xe1;
	f.reg[0x0001] = 0x38;
	assert(!run() && f.writes == 0 && strstr(out, "e1 38, not 38 e1"));

	/* gate after the soft reset: the sensor gone: stops after write 7, no I2C after the failed ID read */
	reset();
	f.id_lost = true;
	assert(!run() && f.writes == 7 && strstr(out, "after the soft reset"));
	assert(f.ev[f.nev - 1].kind == EV_RD && f.ev[f.nev - 1].reg == 0x0001);

	/* no answer at write n: nothing after it */
	{
		static const uint32_t n[] = { 1, 6, 7, 8, 100, 274, 314, 315 };
		for (i = 0; i < sizeof(n) / sizeof(n[0]); i++) {
			reset();
			f.nack_at = n[i];
			assert(!run() && f.writes == n[i]);
			assert(f.ev[f.nev - 1].kind == EV_WR);
		}
	}

	/* past the time limit before write n: n - 1 writes, nothing after */
	{
		static const uint32_t n[] = { 1, 8, 200, 315 };
		for (i = 0; i < sizeof(n) / sizeof(n[0]); i++) {
			reset();
			f.late_at = n[i];
			assert(!run() && f.writes == n[i] - 1);
			assert(f.nev == 0 || f.ev[f.nev - 1].kind != EV_WR || f.writes == n[i] - 1);
		}
	}

	/* a register that reads back otherwise: every write done, the mismatch named */
	reset();
	f.skew = 0x0340;
	assert(!run() && f.writes == JN1_WRITES && strstr(out, "0x0340 reads 0fd7") && strstr(out, "MISMATCH"));

	/* a frame count that moved: named */
	reset();
	f.reg[0x0005] = 0x00;
	assert(!run() && strstr(out, "frame count 0x0005 reads 00"));

	/*
	 * hs_video: the same 315 writes in the same frame (writes 8-37 global, 38 the mode's RAM, 275 its registers),
	 * then 30 fps: 0x0340 4699 and 0x0342 4256 after the mirror write
	 */
	mode = JN1_HS_VIDEO;
	reset();
	assert(run() && strstr(out, "hs_video: 317 of 317 writes") && strstr(out, "as listed") && strstr(out, "as expected"));
	assert(f.ev[at_write(316)].reg == 0x0340 && f.ev[at_write(316)].val == 4699 && f.ev[at_write(316)].bytes == 2);
	assert(f.ev[at_write(317)].reg == 0x0342 && f.ev[at_write(317)].val == 4256 && f.ev[at_write(317)].bytes == 2);
	assert(at_write(316) > at_write(315));
	for (i = 0, w = 0, h = 0x811c9dc5u; i < f.nev; i++) {
		if (f.ev[i].kind == EV_WR && ++w < JN1_WRITES) {
			assert(f.ev[i].reg != 0x0100 && (f.ev[i].reg < 0x0a00 || f.ev[i].reg > 0x0a1f));
			h = cam_jn1_fnv(h, f.ev[i].reg, f.ev[i].val);
		}
	}
	assert(h == 0xd31cbc57u);
	assert(f.ev[at_write(38)].reg == 0x6028 && f.ev[at_write(38)].val == 0x2400);
	assert(f.ev[at_write(275)].reg == 0x6028 && f.ev[at_write(275)].val == 0x4000);
	assert(f.ev[at_write(281)].reg == 0x034c && f.ev[at_write(281)].val == 0x0780);
	assert(f.ev[at_write(282)].reg == 0x034e && f.ev[at_write(282)].val == 0x0438);
	assert(f.ev[at_write(306)].reg == 0x0340 && f.ev[at_write(306)].val == 0x0496);
	assert(f.ev[at_write(314)].reg == 0x6226 && f.ev[at_write(314)].val == 0x0000);
	reset();
	f.skew = 0x0114;
	assert(!run() && strstr(out, "0x0114 reads 0301") && strstr(out, "MISMATCH"));
	/* a mode that isn't there: preview */
	mode = 7;
	reset();
	assert(run() && strstr(out, "preview: 315 of 315"));

	/* step 5's exposure commands */
	{
		struct cam_jn1_ae ae = cam_jn1_ae_clamp(1, 5, 100);

		assert(ae.frame_lines == 4699 && ae.lines == 4 && ae.gain == 0x20);
		ae = cam_jn1_ae_clamp(99999, 0xffff, 0);
		assert(ae.frame_lines == 0xffff && ae.lines == 0xffff - 8 && ae.gain == 0x800);
		ae = cam_jn1_ae_clamp(6000, 0x40, 0);   /* longer than the mode's frame: the frame grows to hold it */
		assert(ae.frame_lines == 6008 && ae.lines == 6000 && ae.gain == 0x40);
		ae = cam_jn1_ae_clamp(5000, 0x40, 4699);        /* a frame given: the exposure fits it */
		assert(ae.frame_lines == 4699 && ae.lines == 4691);
		assert(JN1_HS_FRAME_LINES == 4699 && JN1_HS_LINE_NS * 4699ull / 1000 == 33330);
	}
	printf("mtk_cam_jn1: ok\n");
	return 0;
}
