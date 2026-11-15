/*
 * bsd/dev/mtk_cam_sv.h on a fake camsv3: the table's rules, the order before the stream (cam mux, reset, the table,
 * ours, MODULE_EN last), the read-backs the stream waits on, teardown, and the frame's shape from the fill pattern.
 *   cc -Wall tools/mtk_cam_sv_test.c -o cam_sv_test && ./cam_sv_test [CAMSV_TABLE]
 */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../bsd/dev/mtk_cam_sv.h"

static struct {
	uint32_t reg[0x400], mux;
	struct {
		int write;
		uint32_t off, v;
	} ev[256];
	uint32_t nev, drop_base, reset_stuck, mux_fail, clobber;    /* clobber: MODULE_EN zeroes this register */
} f;

static bool
sv(void *c, bool write, uint32_t off, uint32_t *v)
{
	(void)c;
	assert(off < 0x1000 && !(off & 3) && f.nev < 256);
	f.ev[f.nev].write = write, f.ev[f.nev].off = off, f.ev[f.nev++].v = write ? *v : 0;
	if (write) {
		f.reg[off / 4] = *v;
		if (off == SV_IMGO_BASE && f.drop_base) {
			f.reg[off / 4] &= ~0x1000u;   /* an address bit that doesn't stick */
		}
		if (off == SV_MODULE_EN && f.clobber) {
			f.reg[f.clobber / 4] = 0;
		}
		if (off == SV_SW_CTL) {
			f.reg[off / 4] = *v == 1 && !f.reset_stuck ? 3 : *v;
		}
	}
	*v = f.reg[off / 4];
	return true;
}

static bool
rx(void *c, bool write, uint32_t pa, uint32_t *v)
{
	(void)c;
	assert(pa == CAM_MUX_CTRL1);
	if (write && !f.mux_fail) {
		f.mux = *v;
	}
	*v = f.mux;
	return true;
}

static void
wait_ms(void *c, uint32_t ms)
{
	(void)c;
	(void)ms;
}

static const struct cam_sv_io io = { NULL, sv, rx, wait_ms };
static char text[CAM_RX_MAX * 20 + 1], out[16384];

/* a made-up camsv3 table: two settings, the stride's line, MODULE_EN last */
static size_t
made_up(const char *extra)
{
	return (size_t)snprintf(text, sizeof(text), "W 00000018 00000011\nW 00000130 00000003\nW 00000438 08070280\n%s"
	           "W 00000010 40000015\n", extra);
}

static uint32_t
at(uint32_t off, int write, uint32_t from)
{
	for (uint32_t i = from; i < f.nev; i++) {
		if (f.ev[i].off == off && f.ev[i].write == write) {
			return i;
		}
	}
	assert(0);
	return 0;
}

static void
reset_fake(void)
{
	memset(&f, 0, sizeof(f));
	f.mux = 0x07060104;
	f.reg[SV_MODULE_EN / 4] = 0x40000000;
	f.reg[SV_FBC_CTL1 / 4] = 0x8c00;
}

int
main(int argc, char **argv)
{
	struct cam_rx_tbl tb;
	struct cam_sv_state st;
	struct cam_sv_shape sh;
	const uint64_t pa = 0x80000000;
	uint8_t *buf = malloc(CAM_BUF_SIZE);
	size_t n, o;
	uint32_t i, y;

	assert(buf != NULL);
	/* the table's rules */
	n = made_up("");
	assert(cam_sv_parse(text, n, &tb) == NULL && tb.n == 4);
	n = made_up("W 00000420 12345000\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "a register this code sets itself") == 0);
	n = made_up("W 00000a00 00008c00\n");
	assert(cam_sv_parse(text, n, &tb) != NULL);
	n = made_up("W 00001000 00000000\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "an offset outside camsv3") == 0);
	n = made_up("R 00000168 00000000\n");
	assert(cam_sv_parse(text, n, &tb) != NULL);
	n = (size_t)snprintf(text, sizeof(text), "W 00000018 00000011\nW 00000438 08070280\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "no MODULE_EN or stride line") == 0);

	/* before the stream: mux, reset, the table (MODULE_EN held back), ours, MODULE_EN; then the read-backs */
	n = made_up("");
	assert(cam_sv_parse(text, n, &tb) == NULL);
	reset_fake();
	o = 0;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && strstr(out, "as set: the sensor may stream"));
	assert(f.mux == 0x07060004 && st.mux == 0x07060104 && st.module_en == 0x40000000 && st.fbc == 0x8c00);
	{
		uint32_t r = at(SV_SW_CTL, 1, 0), t1 = at(0x018, 1, 0), t2 = at(0x130, 1, 0), base = at(SV_IMGO_BASE, 1, 0);
		uint32_t me = at(SV_MODULE_EN, 1, 0);

		assert(f.ev[r].v == 1 && r < t1 && t1 < t2 && t2 < base && base < me && me == at(SV_FBC_CTL1, 1, 0) + 1);
		assert(at(SV_SW_CTL, 1, r + 1) < t1);   /* SW_RST and back to 0 before the table */
	}
	assert(f.reg[SV_IMGO_BASE / 4] == 0x80000000 && f.reg[SV_DMA2_BASE / 4] == 0x80000000 + CAM_BUF_SLOT);
	assert(f.reg[SV_IMGO_XSIZE / 4] == CAM_SV_LINE - 1 && f.reg[SV_IMGO_YSIZE / 4] == CAM_SV_LINES - 1);
	assert(f.reg[SV_IMGO_STRIDE / 4] == 0x080713f0 && f.reg[SV_FBC_CTL1 / 4] == 0 && f.reg[0x018 / 4] == 0x11);
	assert(f.reg[SV_MODULE_EN / 4] == 0x40000015 && f.reg[SV_TG_VF_CON / 4] == 0);
	assert((uint64_t)CAM_SV_LINES * CAM_SV_STRIDE <= CAM_BUF_FRAME_AREA && 8160u * CAM_SV_LINES <= CAM_BUF_FRAME_AREA);
	assert(CAM_BUF_SLOT + CAM_BUF_SLOT_LEN < CAM_BUF_SIZE);

	/* teardown: TG off, MODULE_EN and FBC back, reset, the mux back */
	f.nev = 0;
	f.reg[SV_TG_VF_CON / 4] = 1;
	o = 0;
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	assert(f.reg[SV_TG_VF_CON / 4] == 0 && f.reg[SV_MODULE_EN / 4] == 0x40000000 && f.reg[SV_FBC_CTL1 / 4] == 0x8c00);
	assert(f.mux == 0x07060104 && f.ev[0].off == SV_TG_VF_CON && strstr(out, "reset after: done"));

	/* a DMA base that doesn't read back: no stream; teardown puts it all back */
	reset_fake();
	f.drop_base = 1;
	o = 0;
	assert(!cam_sv_setup(&tb, &io, pa + 0x800, &st, out, sizeof(out), &o));
	assert(strstr(out, "not page-aligned"));
	o = 0;
	assert(!cam_sv_setup(&tb, &io, pa + 0x1000, &st, out, sizeof(out), &o) && strstr(out, "NOT AS SET: no stream"));
	assert(st.stage == SV_WRITTEN);
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	assert(f.mux == 0x07060104 && f.reg[SV_FBC_CTL1 / 4] == 0x8c00);

	/* enabling camsv3 changes the base, the line size or the stride after they read back: still no stream */
	{
		static const uint32_t victim[] = { SV_IMGO_BASE, SV_IMGO_XSIZE, SV_IMGO_YSIZE, SV_IMGO_STRIDE, SV_DMA2_BASE };

		for (i = 0; i < sizeof(victim) / sizeof(victim[0]); i++) {
			reset_fake();
			f.clobber = victim[i];
			o = 0;
			assert(!cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && strstr(out, "NOT AS SET: no stream"));
		}
	}

	/* a buffer reaching past 4 GB, a reset that never finishes, a mux that doesn't take: no stream */
	reset_fake();
	o = 0;
	assert(!cam_sv_setup(&tb, &io, (1ull << 32) - CAM_BUF_SIZE + 0x1000, &st, out, sizeof(out), &o) && f.nev == 0);
	reset_fake();
	f.reset_stuck = 1;
	o = 0;
	assert(!cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && st.stage == SV_MUX && strstr(out, "reset"));
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	assert(f.mux == 0x07060104);
	reset_fake();
	f.mux_fail = 1;
	o = 0;
	assert(!cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && st.stage == SV_MUX);

	/* the frame's shape: a RAW10 frame */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	for (y = 0; y < CAM_SV_LINES; y++) {
		memset(buf + (size_t)y * CAM_SV_STRIDE, 0x10, CAM_SV_LINE);
	}
	cam_sv_analyse(buf, &sh);
	assert(sh.lines == 3072 && sh.first == 0 && sh.last == 3071 && sh.min == 5100 && sh.max == 5100);
	assert(sh.beyond == 0 && sh.slot == 0 && sh.guard == 0);
	/* 8-bit lines, half a frame, a header in the slot */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	for (y = 0; y < 1536; y++) {
		memset(buf + (size_t)y * CAM_SV_STRIDE, 0x20, 4080);
	}
	memset(buf + CAM_BUF_SLOT, 0, 64);
	cam_sv_analyse(buf, &sh);
	assert(sh.lines == 1536 && sh.last == 1535 && sh.min == 4080 && sh.max == 4080 && sh.slot == 64 && sh.guard == 0);
	/* 16-bit lines packed back to back: past the frame, inside the frame area */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	memset(buf, 0x30, 8160u * CAM_SV_LINES);
	cam_sv_analyse(buf, &sh);
	assert(sh.lines == 3072 && sh.max == CAM_SV_STRIDE && sh.beyond == 8160u * CAM_SV_LINES - CAM_SV_FRAME);
	assert(sh.guard == 0);
	/* something past the slot */
	buf[CAM_BUF_SIZE - 1] = 0;
	cam_sv_analyse(buf, &sh);
	assert(sh.guard == 1);
	free(buf);

	printf("mtk_cam_sv: ok\n");
	if (argc > 1) {
		FILE *fp = fopen(argv[1], "rb");
		const char *why;

		assert(fp != NULL);
		n = fread(text, 1, sizeof(text) - 1, fp);
		fclose(fp);
		why = cam_sv_parse(text, n, &tb);
		printf("%s: %zu bytes, FNV %08x, %s", argv[1], n, cam_rx_fnv(text, n), why ? why : "camsv3's table");
		if (why == NULL) {
			for (i = 0; i < tb.n; i++) {
				printf("%s+%03x", i ? " " : ": ", tb.addr[i]);
			}
		}
		printf("\n");
		return why != NULL;
	}
	return 0;
}
