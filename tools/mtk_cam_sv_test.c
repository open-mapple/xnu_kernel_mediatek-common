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
#include "../bsd/dev/mtk_cam_tables.h"

static struct {
	uint32_t reg[0x400], seninf[0x400];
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

#define SENINF(pa)      f.seninf[((pa) - 0x1a004000u) / 4]
#define MUX             SENINF(CAM_MUX_CTRL1)

static bool
rx(void *c, bool write, uint32_t pa, uint32_t *v)
{
	(void)c;
	assert(pa >= 0x1a004400u && pa < 0x1a004600u && !(pa & 3));
	if (write) {
		assert(pa == CAM_MUX_CTRL1 || pa == 0x1a004434u || pa == 0x1a004550u || pa == 0x1a004554u);
		f.ev[f.nev].write = 2, f.ev[f.nev].off = pa, f.ev[f.nev++].v = *v;
		if (!(pa == CAM_MUX_CTRL1 && f.mux_fail)) {
			SENINF(pa) = *v;
		}
	}
	*v = SENINF(pa);
	return true;
}

/* cam mux 5 as Android leaves it (PDAF) and as setup must leave it (cam mux 0's words, SENINF1's mux) */
static const uint32_t mux5_addr[] = { 0x1a004434u, 0x1a004550u, 0x1a004554u, CAM_MUX_CTRL1 };
static const uint32_t mux5_android[] = { 0x00300103u, 0x2u, 0x0bf0027cu, 0x07060104u };
static const uint32_t mux5_image[] = { 0x002b0003u, 0x3u, 0x0c000ff0u, 0x07060004u };

static int
mux5_is(const uint32_t *want)
{
	for (int i = 0; i < 4; i++) {
		if (SENINF(mux5_addr[i]) != want[i]) {
			return 0;
		}
	}
	return 1;
}

static void
wait_ms(void *c, uint32_t ms)
{
	(void)c;
	(void)ms;
}

static const struct cam_sv_io io = { NULL, sv, rx, wait_ms };
static char text[CAM_RX_MAX * 20 + 1], out[16384];

/* a made-up camsv3 table: two settings, the grab window (4080 x 3072), the stride's line, MODULE_EN last */
static size_t
made_up(const char *extra)
{
	return (size_t)snprintf(text, sizeof(text), "W 00000018 00000011\nW 00000130 00000003\nW 00000138 0ff00000\n"
	           "W 0000013c 0c000000\nW 00000438 08070280\n%s" "W 00000010 40000015\n", extra);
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
	for (int i = 0; i < 4; i++) {
		SENINF(mux5_addr[i]) = mux5_android[i];
	}
	SENINF(0x1a004420u) = 0x002b0003u;
	SENINF(0x1a004500u) = 0x3u;
	SENINF(0x1a004504u) = 0x0c000ff0u;
	f.reg[SV_MODULE_EN / 4] = 0x40000000;
	f.reg[SV_FBC_CTL1 / 4] = 0x8c00;
}

int
main(int argc, char **argv)
{
	struct cam_rx_tbl tb;
	struct cam_sv_state st = { 0 };
	struct cam_sv_shape sh;
	struct cam_sv_geom g;
	const uint64_t pa = 0x80000000;
	uint8_t *buf = malloc(CAM_BUF_SIZE);
	size_t n, o;
	uint32_t i, y;

	assert(buf != NULL);
	/* the table's rules */
	n = made_up("");
	assert(cam_sv_parse(text, n, &tb) == NULL && tb.n == 6);
	assert(cam_sv_geom(&tb, &g) && g.line == 5100 && g.stride == 5104 && g.lines == 3072);
	n = made_up("W 00000420 12345000\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "a register this code sets itself") == 0);
	n = made_up("W 00000a00 00008c00\n");          /* a table's FBC: written in our place, before MODULE_EN */
	assert(cam_sv_parse(text, n, &tb) == NULL);
	reset_fake();
	o = 0;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && f.reg[SV_FBC_CTL1 / 4] == 0x8c00);
	assert(at(SV_FBC_CTL1, 1, 0) + 1 == at(SV_MODULE_EN, 1, 0));
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	n = made_up("W 0000002c 00000011\nW 00000a00 00008c00\n");    /* the enqueue: once, after MODULE_EN */
	assert(cam_sv_parse(text, n, &tb) == NULL);
	reset_fake();
	o = 0;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o));
	assert(at(SV_IMGO_FBC, 1, 0) > at(SV_MODULE_EN, 1, 0) && at(SV_IMGO_FBC, 1, 0) > at(SV_IMGO_BASE, 1, 0));
	for (i = 0, y = 0; i < f.nev; i++) {
		y += f.ev[i].off == SV_IMGO_FBC && f.ev[i].write;
	}
	assert(y == 1 && strstr(out, "cam: step 4: enqueue: sv +02c <- 00000011") != NULL);
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	n = made_up("W 00001000 00000000\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "an offset outside camsv3") == 0);
	n = made_up("R 00000168 00000000\n");
	assert(cam_sv_parse(text, n, &tb) != NULL);
	n = (size_t)snprintf(text, sizeof(text), "W 00000018 00000011\nW 00000438 08070280\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "no MODULE_EN or stride line") == 0);
	n = (size_t)snprintf(text, sizeof(text), "W 00000138 0ff00000\nW 00000438 08070280\nW 00000010 40000015\n");
	assert(strcmp(cam_sv_parse(text, n, &tb), "no grab window of whole RAW10 groups within 4080 x 3072") == 0);
	n = (size_t)snprintf(text, sizeof(text), "W 00000138 0ff20000\nW 0000013c 0c000000\nW 00000438 08070280\n"
	    "W 00000010 40000015\n");
	assert(cam_sv_parse(text, n, &tb) != NULL);         /* 4082 pixels: past 4080, not whole groups */
	/* hs_video's window: 1920 x 1080 */
	n = (size_t)snprintf(text, sizeof(text), "W 00000138 07800000\nW 0000013c 04380000\nW 00000438 08070280\n"
	    "W 00000010 40000015\n");
	assert(cam_sv_parse(text, n, &tb) == NULL && cam_sv_geom(&tb, &g) && g.line == 2400 && g.stride == 2400 &&
	    g.lines == 1080);
	reset_fake();
	o = 0;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && strstr(out, "as set: the sensor may stream"));
	assert(f.reg[SV_IMGO_XSIZE / 4] == 2399 && f.reg[SV_IMGO_YSIZE / 4] == 1079);
	assert(f.reg[SV_IMGO_STRIDE / 4] == 0x08070960);
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	/* a smaller DMA asked for: 1200 bytes x 1080, 2400 x 540; never larger, whole words only */
	{
		struct cam_sv_geom h = g;

		assert(cam_sv_shrink(&h, 1200, 0) && h.line == 1200 && h.stride == 1200 && h.lines == 1080);
		h = g;
		assert(cam_sv_shrink(&h, 0, 540) && h.line == 2400 && h.lines == 540);
		h = g;
		assert(!cam_sv_shrink(&h, 2408, 0) && !cam_sv_shrink(&h, 0, 1081) && !cam_sv_shrink(&h, 1204, 0));
		h = g;
		assert(cam_sv_shrink(&h, 0, 0) && h.line == 2400 && h.lines == 1080);
	}
	reset_fake();
	o = 0;
	st.dma_line = 1200;
	st.dma_lines = 1080;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o));
	assert(f.reg[SV_IMGO_XSIZE / 4] == 1199 && f.reg[SV_IMGO_YSIZE / 4] == 1079 &&
	    f.reg[SV_IMGO_STRIDE / 4] == 0x080704b0);
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	st.dma_line = 4800;
	assert(!cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o));
	st.dma_line = st.dma_lines = 0;
	{
		uint32_t l, n2;

		assert(cam_sv_size_arg("", &l, &n2) && l == 0 && n2 == 0 && cam_sv_size_arg(" 2400x540", &l, &n2) &&
		    l == 2400 && n2 == 540);
		assert(!cam_sv_size_arg(" 2400", &l, &n2) && !cam_sv_size_arg(" x540", &l, &n2) &&
		    !cam_sv_size_arg(" 1200x", &l, &n2) && !cam_sv_size_arg(" 12a0x5", &l, &n2));
	}

	/* before the stream: mux, reset, the table (MODULE_EN held back), ours, MODULE_EN; then the read-backs */
	n = made_up("");
	assert(cam_sv_parse(text, n, &tb) == NULL && cam_sv_geom(&tb, &g));
	reset_fake();
	o = 0;
	assert(cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && strstr(out, "as set: the sensor may stream"));
	assert(mux5_is(mux5_image) && st.mux[3] == 0x07060104 && st.module_en == 0x40000000 && st.fbc == 0x8c00);
	assert(SENINF(0x1a004420u) == 0x002b0003u && SENINF(0x1a004500u) == 0x3u && SENINF(0x1a004504u) == 0x0c000ff0u);
	{
		uint32_t w[4];      /* MediaTek's order: OPT, CHK0, CHK1, then the source; all before the reset */

		for (i = 0; i < 4; i++) {
			w[i] = at(mux5_addr[i], 2, 0);
			assert(i == 0 || w[i - 1] < w[i]);
		}
		assert(w[3] < at(SV_SW_CTL, 1, 0));
	}
	{
		uint32_t r = at(SV_SW_CTL, 1, 0), t1 = at(0x018, 1, 0), t2 = at(0x130, 1, 0), base = at(SV_IMGO_BASE, 1, 0);
		uint32_t me = at(SV_MODULE_EN, 1, 0);

		assert(f.ev[r].v == 0 && f.ev[at(SV_SW_CTL, 1, r + 1)].v == 1);       /* 0, then IMGO_RST_TRIG */
		r = at(SV_SW_CTL, 1, r + 1);
		assert(r < t1 && t1 < t2 && t2 < base && base < me && me == at(SV_FBC_CTL1, 1, 0) + 1);
		assert(at(SV_SW_CTL, 1, r + 1) < t1);   /* SW_RST and back to 0 before the table */
	}
	assert(f.reg[SV_IMGO_BASE / 4] == 0x80000000 && f.reg[SV_DMA2_BASE / 4] == 0x80000000 + CAM_BUF_SLOT);
	assert(f.reg[SV_IMGO_XSIZE / 4] == g.line - 1 && f.reg[SV_IMGO_YSIZE / 4] == g.lines - 1);
	assert(f.reg[SV_IMGO_STRIDE / 4] == 0x080713f0 && f.reg[SV_FBC_CTL1 / 4] == 0x8001 && f.reg[0x018 / 4] == 0x11);
	assert(f.reg[SV_MODULE_EN / 4] == 0x40000015 && f.reg[SV_TG_VF_CON / 4] == 0);
	assert((uint64_t)3072 * 5104 <= CAM_BUF_FRAME_AREA && 8160u * 3072 <= CAM_BUF_FRAME_AREA);
	assert(CAM_BUF_SLOT + CAM_BUF_SLOT_LEN < CAM_BUF_SIZE);

	/* teardown: TG off, MODULE_EN and FBC back, reset, the mux back */
	f.nev = 0;
	f.reg[SV_TG_VF_CON / 4] = 1;
	o = 0;
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	assert(f.reg[SV_TG_VF_CON / 4] == 0 && f.reg[SV_MODULE_EN / 4] == 0x40000000 && f.reg[SV_FBC_CTL1 / 4] == 0x8c00);
	assert(mux5_is(mux5_android) && f.ev[0].off == SV_TG_VF_CON && strstr(out, "reset after: done"));
	assert(at(CAM_MUX_CTRL1, 2, 0) < at(0x1a004434u, 2, 0));    /* the source back first */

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
	assert(mux5_is(mux5_android) && f.reg[SV_FBC_CTL1 / 4] == 0x8c00);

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
	assert(mux5_is(mux5_android));
	reset_fake();
	f.mux_fail = 1;
	o = 0;
	assert(!cam_sv_setup(&tb, &io, pa, &st, out, sizeof(out), &o) && st.stage == SV_MUX && strstr(out, "NOT AS WRITTEN"));
	assert(f.nev == 4 && f.ev[3].write == 2);     /* stopped before camsv3 */
	cam_sv_teardown(&io, &st, out, sizeof(out), &o);
	assert(mux5_is(mux5_android));

	/* the frame's shape: a RAW10 frame */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	for (y = 0; y < g.lines; y++) {
		memset(buf + (size_t)y * g.stride, 0x10, g.line);
	}
	cam_sv_analyse(buf, &g, &sh);
	assert(sh.lines == 3072 && sh.first == 0 && sh.last == 3071 && sh.min == 5100 && sh.max == 5100);
	assert(sh.beyond == 0 && sh.slot == 0 && sh.guard == 0);
	/* 8-bit lines, half a frame, a header in the slot */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	for (y = 0; y < 1536; y++) {
		memset(buf + (size_t)y * g.stride, 0x20, 4080);
	}
	memset(buf + CAM_BUF_SLOT, 0, 64);
	cam_sv_analyse(buf, &g, &sh);
	assert(sh.lines == 1536 && sh.last == 1535 && sh.min == 4080 && sh.max == 4080 && sh.slot == 64 && sh.guard == 0);
	/* 16-bit lines packed back to back: past the frame, inside the frame area */
	memset(buf, CAM_BUF_FILL, CAM_BUF_SIZE);
	memset(buf, 0x30, 8160u * g.lines);
	cam_sv_analyse(buf, &g, &sh);
	assert(sh.lines == 3072 && sh.max == g.stride && sh.beyond == 8160u * g.lines - g.stride * g.lines);
	assert(sh.guard == 0);
	/* something past the slot */
	buf[CAM_BUF_SIZE - 1] = 0;
	cam_sv_analyse(buf, &g, &sh);
	assert(sh.guard == 1);
	free(buf);

	/* step 5's ring: hs_video's 1920 x 1080 RAW10 four times; the slot to enqueue from RCNT, the one done from WCNT */
	{
		const struct cam_sv_geom hs = { 2400, 2400, 1080 };
		struct cam_sv_state rs = { .enq = 0x11 };
		uint32_t slot = 9;

		assert(cam_ring_slot_bytes(&hs) == 0x279000 && cam_ring_fits(&hs) && !cam_ring_fits(&g));
		reset_fake();
		f.reg[SV_FBC_CTL2 / 4] = 0x00010001;    /* after setup's enqueue of slot 0, as at Android's first SOF */
		assert(cam_ring_sof(&io, &rs, pa, &hs, &slot) == 1 && slot == 1);
		assert(f.reg[SV_IMGO_BASE / 4] == (uint32_t)pa + 0x279000 && f.reg[SV_IMGO_FBC / 4] == 0x11);
		assert(at(SV_IMGO_BASE, 1, 0) < at(SV_IMGO_FBC, 1, 0));
		reset_fake();
		f.reg[SV_FBC_CTL2 / 4] = 0x00020002;    /* two held: nothing */
		assert(cam_ring_sof(&io, &rs, pa, &hs, &slot) == 0 && f.nev == 1);
		f.reg[SV_FBC_CTL2 / 4] = 0x00010203;    /* WCNT 2: slot 1 just written */
		assert(cam_ring_done(&io, &slot) && slot == 1);
		f.reg[SV_FBC_CTL2 / 4] = 0x00010001;    /* WCNT wrapped to 0: slot 255 % 4 */
		assert(cam_ring_done(&io, &slot) && slot == 3);
		f.reg[SV_FBC_CTL2 / 4] = 0x000101ff;    /* RCNT 255: slot 3 */
		assert(cam_ring_sof(&io, &rs, pa, &hs, &slot) == 1 && slot == 3);
	}
	{
		const uint8_t in[8] = { 0x10, 0x11, 0x12, 0x13, 0x20, 0x21, 0x22, 0x23 };
		uint8_t out10[10];
		struct cam_sv_geom q = { 2400, 2400, 1080 };

		memset(out10, 0xee, sizeof(out10));
		cam_pack8to10(in, 8, out10);
		assert(out10[0] == 0x10 && out10[3] == 0x13 && out10[4] == 0 && out10[5] == 0x20 && out10[9] == 0);
		assert(cam_raw10_bytes(1200) == 1500 && cam_raw10_bytes(2400) == 3000);
		assert(cam_sv_shrink(&q, 1200, 1080) && cam_ring_slot_bytes(&q) == 0x13d000 && cam_ring_fits(&q));
	}
	assert(sizeof(struct cam_frame_head) == 120 && offsetof(struct cam_frame_head, sequence) == 40 &&
	    offsetof(struct cam_frame_head, focus) == 96 && sizeof(struct cam_cmd) == 24);

	{
		/* the built-in table: the FNV on the boot line (mp_cam_sv), 1920 x 1080, fits the ring at mp_cam_dma's size */
		struct cam_rx_tbl b;
		struct cam_sv_geom bg;

		n = strlen(cam_sv_builtin);
		assert(cam_rx_fnv(cam_sv_builtin, n) == 0x8c750f68u && cam_sv_parse(cam_sv_builtin, n, &b) == NULL);
		assert(cam_sv_geom(&b, &bg) && bg.line == 2400 && bg.lines == 1080);
		assert(cam_sv_shrink(&bg, 1200, 1080) && cam_ring_fits(&bg));
	}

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
