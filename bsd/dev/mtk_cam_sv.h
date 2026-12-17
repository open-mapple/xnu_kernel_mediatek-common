/*
 * Step 4's capture (bsd/dev/mtk_cam.c, tools/mtk_cam_sv_test.c): camsv3 (MT6781's 0x1a092000) takes the JN1's image
 * from cam mux 5 and writes one RAW10 frame into a buffer of ours. camsv3's own settings come from a table, built in
 * (mtk_cam_tables.h) or pushed to the phone (the values Android's camera HAL leaves there, adjusted); the DMA's address,
 * size and line length, FBC (one buffer unless the table says) and cam mux 5 are set here and read back before the
 * sensor streams. The frame's size is the table's TG grab window (the sensor mode's), RAW10. The buffer holds the
 * worst case: 4080 pixels at 2 bytes for 3072 lines, then a 4 KiB slot for camsv3's second DMA address, then a
 * guard. Nothing of the frame's content is logged.
 */
#ifndef MTK_CAM_SV_H
#define MTK_CAM_SV_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "mtk_cam_rx.h"

#define CAM_BUF_FRAME_AREA      (24u << 20)     /* >= 8160 x 3072, the longest line the TG can pass at 2 bytes a pixel */
#define CAM_BUF_SLOT            CAM_BUF_FRAME_AREA
#define CAM_BUF_SLOT_LEN        4096u
#define CAM_BUF_SIZE            (26u << 20)
#define CAM_BUF_FILL            0xa5

#define SV_MODULE_EN            0x010u
#define SV_INT_STATUS           0x01cu
#define SV_PASS1_DONE           (1u << 11)      /* SV_HW_PASS1_DON_ST, realme's cameraisp mt6853 cam_regs.h:172 */
#define SV_SW_CTL               0x020u
/*
 * IMGO_FBC (MediaTek's name in realme's cameraisp mt6765 camera_isp.c:2174, the same camsv top as mt6853's): bit 0
 * reads back 0. MediaTek's ISP3.0 camsv driver enqueues a buffer by writing its address, then 1 to its IMGO_FBC
 * (mtk_camsv30_hw.c mtk_camsv30_update_buffers_add). A table's line for it is held back and written last, as the
 * one enqueue before the stream; Android's first SOF shows FBC_CTL2 0x00010001 (RCNT 1, FBC_CNT 1).
 */
#define SV_IMGO_FBC             0x02cu
#define SV_TG_VF_CON            0x134u
#define SV_TG_GRAB_PXL          0x138u          /* end << 16 | start, end exclusive */
#define SV_TG_GRAB_LIN          0x13cu
#define SV_TG_SIZE              0x168u
#define SV_DMA_SOF_RSTSTAT      0x400u
#define SV_IMGO_BASE            0x420u
#define SV_IMGO_XSIZE           0x430u
#define SV_IMGO_YSIZE           0x434u
#define SV_IMGO_STRIDE          0x438u
#define SV_DMA2_BASE            0x804u          /* moves with the image's address in every snapshot of Android's */
#define SV_FBC_CTL1             0xa00u
/*
 * FBC_EN with FBC_NUM 1, FBC_MODE 0 (realme's cameraisp mt6853 inc/cam_regs.h:759-770): camera_isp.c:9127-9146
 * counts a frame as dropped while CTL1 is 0, and in this mode while FBC_NUM - FBC_CNT is 0: one frame written, the
 * rest dropped. Android runs queue mode (0x8c00), a buffer enqueued through IMGO_FBC (below) each time.
 * A table's FBC_CTL1 line takes its place, written with ours just before MODULE_EN.
 */
#define SV_FBC_ONE              0x8001u
#define SV_FBC_CTL2             0xa04u
#define CAM_MUX_CTRL1           0x1a004404u     /* cam muxes 4-7, a source a byte: byte 1 is cam mux 5's */
/*
 * Each cam mux also has an OPT word (the virtual channel and data type it passes) and two size-check words.
 * MediaTek's cam mux switch (imgsensor mt6893 seninf_impl.c __do_swap, the same offsets) moves all three with the
 * source; Android's values on MT6781 put the image on cam mux 0 (DT 0x2b) and the PDAF on cam mux 5 (DT 0x30).
 */
#define CAM_MUX0_OPT            0x1a004420u     /* a word a cam mux */
#define CAM_MUX0_CHK0           0x1a004500u     /* 0x10 a cam mux */
#define CAM_MUX0_CHK1           0x1a004504u
#define CAM_MUX0_SIZE           0x1a004508u     /* the size it measured (read only) */
#define CAM_MUX_WORDS           4

struct cam_sv_io {
	void *ctx;
	bool (*sv)(void *ctx, bool write, uint32_t off, uint32_t *v);           /* camsv3 */
	bool (*rx)(void *ctx, bool write, uint32_t pa, uint32_t *v);            /* the receiver (the cam mux) */
	void (*wait_ms)(void *ctx, uint32_t ms);
};

/* What setup changed, for teardown to put back. */
struct cam_sv_state {
	uint32_t stage, mux[CAM_MUX_WORDS], module_en, fbc;     /* mux: cam mux 5's OPT, CHK0, CHK1, then CTRL1 */
	uint32_t enq;                                           /* the table's IMGO_FBC enqueue word, 0 without one */
	uint32_t dma_line, dma_lines;                           /* a smaller DMA size asked for, 0: the grab window's */
};

enum { SV_NOTHING, SV_MUX, SV_RESET, SV_WRITTEN };

static const uint32_t cam_mux5[CAM_MUX_WORDS] = {
	CAM_MUX0_OPT + 5 * 4, CAM_MUX0_CHK0 + 5 * 0x10, CAM_MUX0_CHK1 + 5 * 0x10, CAM_MUX_CTRL1,
};

static inline bool
cam_sv_ours(uint32_t off)
{
	return off == SV_IMGO_BASE || off == SV_IMGO_XSIZE || off == SV_IMGO_YSIZE || off == SV_DMA2_BASE ||
	       off == SV_TG_VF_CON || off == SV_SW_CTL;
}

/* The frame in the buffer: bytes a line (RAW10), the DMA's stride (16-byte aligned), lines. */
struct cam_sv_geom {
	uint32_t line, stride, lines;
};

/*
 * A DMA size smaller than the grab window's (bytes a line, whole 8-byte words; lines), 0 keeping either; false if
 * either is larger. The DMA then writes no further than it would for the whole window.
 */
static inline bool
cam_sv_shrink(struct cam_sv_geom *g, uint32_t line, uint32_t lines)
{
	if (line > g->line || lines > g->lines || line % 8 != 0) {
		return false;
	}
	if (line != 0) {
		g->line = line;
		g->stride = (line + 15) & ~15u;
	}
	g->lines = lines != 0 ? lines : g->lines;
	return true;
}

/* An optional " LINExLINES" (decimal) at arg; true without one (both 0) or with a well-formed one. */
static inline bool
cam_sv_size_arg(const char *a, uint32_t *line, uint32_t *lines)
{
	uint32_t *v = line;

	*line = *lines = 0;
	while (*a == ' ') {
		a++;
	}
	if (*a == 0) {
		return true;
	}
	for (; *a != 0; a++) {
		if (*a >= '0' && *a <= '9' && *v < 100000) {
			*v = *v * 10 + (uint32_t)(*a - '0');
		} else if (*a == 'x' && v == line && *line != 0) {
			v = lines;
		} else {
			return false;
		}
	}
	return v == lines && *lines != 0;
}

/*
 * With a DMA line smaller than the grab window's RAW10 line, camsv3 has written 8-bit samples (seen with v8-nodb:
 * the full width in DMA-line samples, black 16): repacked as MIPI RAW10 for readers, each sample << 2, four in five
 * bytes.
 */
static inline uint32_t
cam_raw10_bytes(uint32_t px)
{
	return px / 4 * 5;
}

static inline void
cam_pack8to10(const uint8_t *in, uint32_t px, uint8_t *out)
{
	for (uint32_t i = 0; i + 4 <= px; i += 4, out += 5) {
		out[0] = in[i];
		out[1] = in[i + 1];
		out[2] = in[i + 2];
		out[3] = in[i + 3];
		out[4] = 0;
	}
}

/* From the table's grab window; false without one, or one that isn't whole RAW10 groups or doesn't fit 4080 x 3072. */
static inline bool
cam_sv_geom(const struct cam_rx_tbl *tb, struct cam_sv_geom *g)
{
	uint32_t px = 0, ln = 0;

	for (uint32_t i = 0; i < tb->nw; i++) {
		uint32_t end = tb->val[i] >> 16, start = tb->val[i] & 0xffff;

		if (tb->addr[i] == SV_TG_GRAB_PXL) {
			px = end > start ? end - start : 0;
		} else if (tb->addr[i] == SV_TG_GRAB_LIN) {
			ln = end > start ? end - start : 0;
		}
	}
	g->line = px * 10 / 8;
	g->stride = (g->line + 15) & ~15u;
	g->lines = ln;
	return px != 0 && px % 4 == 0 && px <= 4080 && ln != 0 && ln <= 3072;
}

/*
 * NULL when t is camsv3's table: W lines only, offsets inside camsv3, MODULE_EN, the stride's line and a grab window
 * (cam_sv_geom) among them, none of ours.
 */
static inline const char *
cam_sv_parse(const char *t, size_t len, struct cam_rx_tbl *tb)
{
	const char *why = cam_tbl_parse(t, len, tb);
	bool module_en = false, stride = false;

	if (why == NULL && tb->nw != tb->n) {
		why = "an R line";
	}
	for (uint32_t i = 0; why == NULL && i < tb->n; i++) {
		if ((tb->addr[i] & 3) || tb->addr[i] >= 0x1000) {
			why = "an offset outside camsv3";
		} else if (cam_sv_ours(tb->addr[i])) {
			why = "a register this code sets itself";
		}
		module_en |= tb->addr[i] == SV_MODULE_EN;
		stride |= tb->addr[i] == SV_IMGO_STRIDE;
	}
	if (why == NULL && (!module_en || !stride)) {
		why = "no MODULE_EN or stride line";
	}
	if (why == NULL) {
		struct cam_sv_geom g;

		why = cam_sv_geom(tb, &g) ? NULL : "no grab window of whole RAW10 groups within 4080 x 3072";
	}
	return why;
}

#define CAM_SV_SAY(...) do { if (*op < len) *op += (size_t)snprintf(out + *op, len - *op, __VA_ARGS__); } while (0)

static inline bool
cam_sv_wr(const struct cam_sv_io *io, uint32_t off, uint32_t v, uint32_t *back)
{
	*back = v;
	return io->sv(io->ctx, true, off, back);
}

/* camera_isp.c's CAMSV reset (:4544-4563): 0, IMGO_RST_TRIG, its status (bits 1:0 = 3) within 10 ms, SW_RST, 0. */
static inline bool
cam_sv_reset(const struct cam_sv_io *io)
{
	uint32_t v = 0;

	if (!cam_sv_wr(io, SV_SW_CTL, 0x0, &v) || !cam_sv_wr(io, SV_SW_CTL, 0x1, &v)) {
		return false;
	}
	for (int k = 0; k <= 10 && (v & 0x3) != 0x3; k++) {
		if (k > 0) {
			io->wait_ms(io->ctx, 1);
		}
		if (!io->sv(io->ctx, false, SV_SW_CTL, &v)) {
			return false;
		}
	}
	if ((v & 0x3) != 0x3) {
		return false;
	}
	return cam_sv_wr(io, SV_SW_CTL, 0x4, &v) && cam_sv_wr(io, SV_SW_CTL, 0x0, &v);
}

/*
 * Before the sensor streams: cam mux 5 takes cam mux 0's OPT and size-check words, then SENINF1's mux; camsv3 reset,
 * the table's lines (MODULE_EN last), then ours: DMA base, second DMA address (the slot), line length, lines,
 * stride, FBC (the table's FBC_CTL1 if it has one). True only if everything reads back as written and the frame
 * fits: then and only then may the sensor stream.
 */
static inline bool
cam_sv_setup(const struct cam_rx_tbl *tb, const struct cam_sv_io *io, uint64_t buf_pa, struct cam_sv_state *st,
    char *out, size_t len, size_t *op)
{
	uint32_t v, back, module_en = 0, stride = 0, fbc = SV_FBC_ONE, enq = 0, i, bad = 0;
	bool has_enq = false;
	uint64_t slot = buf_pa + CAM_BUF_SLOT;
	struct cam_sv_geom g;

	st->stage = SV_NOTHING;
	if (!cam_sv_geom(tb, &g)) {
		CAM_SV_SAY("cam: step 4: the table has no usable grab window\n");
		return false;
	}
	if (!cam_sv_shrink(&g, st->dma_line, st->dma_lines)) {
		CAM_SV_SAY("cam: step 4: DMA size %u x %u: not within the grab window's\n", st->dma_line, st->dma_lines);
		return false;
	}
	if ((buf_pa & 0xfff) || buf_pa + CAM_BUF_SIZE > (1ull << 32)) {
		CAM_SV_SAY("cam: step 4: buffer at %#llx: not page-aligned below 4 GB\n", (unsigned long long)buf_pa);
		return false;
	}
	{
		static const uint32_t mux0[CAM_MUX_WORDS - 1] = { CAM_MUX0_OPT, CAM_MUX0_CHK0, CAM_MUX0_CHK1 };
		uint32_t want[CAM_MUX_WORDS];
		bool took;

		for (i = 0; i < CAM_MUX_WORDS; i++) {
			if (!io->rx(io->ctx, false, cam_mux5[i], &st->mux[i]) ||
			    (i < CAM_MUX_WORDS - 1 && !io->rx(io->ctx, false, mux0[i], &want[i]))) {
				CAM_SV_SAY("cam: step 4: cam mux not readable\n");
				return false;
			}
		}
		want[CAM_MUX_WORDS - 1] = st->mux[CAM_MUX_WORDS - 1] & ~0xff00u;
		st->stage = SV_MUX;
		for (i = 0; i < CAM_MUX_WORDS; i++) {
			v = want[i];
			took = io->rx(io->ctx, true, cam_mux5[i], &v);
			CAM_SV_SAY("cam: step 4: cam mux 5 %08x %08x -> %08x reads %08x%s\n", cam_mux5[i], st->mux[i], want[i],
			    v, took && v == want[i] ? "" : " NOT AS WRITTEN");
			if (!took || v != want[i]) {
				return false;
			}
		}
	}
	if (!io->sv(io->ctx, false, SV_MODULE_EN, &st->module_en) || !io->sv(io->ctx, false, SV_FBC_CTL1, &st->fbc) ||
	    !cam_sv_reset(io)) {
		CAM_SV_SAY("cam: step 4: camsv3 not readable or its reset didn't finish in 10 ms\n");
		return false;
	}
	st->stage = SV_RESET;
	for (i = 0; i < tb->nw; i++) {
		if (tb->addr[i] == SV_MODULE_EN || tb->addr[i] == SV_FBC_CTL1) {
			*(tb->addr[i] == SV_MODULE_EN ? &module_en : &fbc) = tb->val[i];
			continue;
		}
		if (tb->addr[i] == SV_IMGO_FBC) {
			enq = tb->val[i];
			has_enq = true;
			continue;
		}
		stride = tb->addr[i] == SV_IMGO_STRIDE ? tb->val[i] : stride;
		if (!io->sv(io->ctx, false, tb->addr[i], &v) || !cam_sv_wr(io, tb->addr[i], tb->val[i], &back)) {
			return false;
		}
		st->stage = SV_WRITTEN;
		bad += back != tb->val[i];
		CAM_SV_SAY("cam: step 4: sv +%03x %08x -> %08x reads %08x%s\n", tb->addr[i], v, tb->val[i], back,
		    back == tb->val[i] ? "" : " NOT AS WRITTEN");
	}
	{
		const struct {
			uint32_t off, val;
		} ours[] = {
			{ SV_IMGO_BASE, (uint32_t)buf_pa }, { SV_DMA2_BASE, (uint32_t)slot },
			{ SV_IMGO_XSIZE, g.line - 1 }, { SV_IMGO_YSIZE, g.lines - 1 },
			{ SV_IMGO_STRIDE, (stride & 0xffff0000u) | g.stride }, { SV_FBC_CTL1, fbc },
			{ SV_MODULE_EN, module_en },
		};

		for (i = 0; i < CAM_RX_N(ours); i++) {
			if (!cam_sv_wr(io, ours[i].off, ours[i].val, &back)) {
				return false;
			}
			bad += back != ours[i].val;
			CAM_SV_SAY("cam: step 4: sv +%03x <- %08x reads %08x%s\n", ours[i].off, ours[i].val, back,
			    back == ours[i].val ? "" : " NOT AS WRITTEN");
		}
	}
	st->enq = has_enq ? enq : 0;
	if (has_enq) {
		uint32_t c2 = 0;

		if (!cam_sv_wr(io, SV_IMGO_FBC, enq, &back) || !io->sv(io->ctx, false, SV_FBC_CTL2, &c2)) {
			return false;
		}
		CAM_SV_SAY("cam: step 4: enqueue: sv +%03x <- %08x reads %08x; FBC_CTL2 %08x (RCNT %u, FBC_CNT %u)\n",
		    SV_IMGO_FBC, enq, back, c2, c2 & 0xff, (c2 >> 16) & 0x1ff);
	}
	/* the readbacks the stream waits on: where and how much the DMA may write */
	{
		uint32_t base = 0, dma2 = 0, x = 0, y = 0, s = 0;
		bool ok = io->sv(io->ctx, false, SV_IMGO_BASE, &base) && io->sv(io->ctx, false, SV_DMA2_BASE, &dma2) &&
		    io->sv(io->ctx, false, SV_IMGO_XSIZE, &x) && io->sv(io->ctx, false, SV_IMGO_YSIZE, &y) &&
		    io->sv(io->ctx, false, SV_IMGO_STRIDE, &s);

		ok = ok && base == (uint32_t)buf_pa && dma2 == (uint32_t)slot && x + 1 == g.line &&
		    y + 1 == g.lines && (s & 0xffff) == g.stride && bad == 0;
		ok = ok && (uint64_t)(y + 1) * (s & 0xffff) <= CAM_BUF_FRAME_AREA && (s & 0xffff) >= x + 1;
		CAM_SV_SAY("cam: step 4: DMA base %#x (buffer %#llx), line %u bytes, stride %u, %u lines = %u bytes in a "
		    "%u-byte frame area; second address %#x (slot %#llx, %u bytes): %s\n", base, (unsigned long long)buf_pa,
		    x + 1, s & 0xffff, y + 1, (y + 1) * (s & 0xffff), CAM_BUF_FRAME_AREA, dma2, (unsigned long long)slot,
		    CAM_BUF_SLOT_LEN, ok ? "as set: the sensor may stream" : "NOT AS SET: no stream");
		return ok;
	}
}

/*
 * Step 6's ring: CAM_RING_SLOTS frames one after another from the buffer's start, each page-aligned. Setup enqueued
 * slot 0. As Android runs it (run 118's watch of camsv2): after each SOF the next slot's address goes to IMGO_BASE
 * (double-buffered, taken at the next SOF) and is enqueued, keeping FBC at most two buffers; each PASS1_DONE leaves
 * one. FBC_CTL2 counts both: RCNT the enqueues, WCNT the frames written, so slots follow from them.
 */
#define SV_SOF                  (1u << 6)       /* SV_SOF_INT_ST, realme's cameraisp mt6853 cam_regs.h:171 */
#define CAM_RING_SLOTS          4u

static inline uint32_t
cam_ring_slot_bytes(const struct cam_sv_geom *g)
{
	return (g->stride * g->lines + 0xfffu) & ~0xfffu;
}

static inline bool
cam_ring_fits(const struct cam_sv_geom *g)
{
	return g->lines != 0 && CAM_RING_SLOTS * (uint64_t)cam_ring_slot_bytes(g) <= CAM_BUF_FRAME_AREA;
}

/* At SOF: the next slot (RCNT's) enqueued if FBC holds fewer than two. 1 enqueued, 0 not needed, -1 a failed access. */
static inline int
cam_ring_sof(const struct cam_sv_io *io, const struct cam_sv_state *st, uint64_t buf_pa, const struct cam_sv_geom *g,
    uint32_t *slot)
{
	uint32_t c2, v;

	if (!io->sv(io->ctx, false, SV_FBC_CTL2, &c2)) {
		return -1;
	}
	if (((c2 >> 16) & 0x1ff) >= 2) {
		return 0;
	}
	*slot = (c2 & 0xff) % CAM_RING_SLOTS;
	return cam_sv_wr(io, SV_IMGO_BASE, (uint32_t)(buf_pa + (uint64_t)*slot * cam_ring_slot_bytes(g)), &v) &&
	       cam_sv_wr(io, SV_IMGO_FBC, st->enq, &v) ? 1 : -1;
}

/* At PASS1_DONE: the slot just written (WCNT's last; 256 is a multiple of CAM_RING_SLOTS). */
static inline bool
cam_ring_done(const struct cam_sv_io *io, uint32_t *slot)
{
	uint32_t c2;

	if (!io->sv(io->ctx, false, SV_FBC_CTL2, &c2)) {
		return false;
	}
	*slot = (((c2 >> 8) & 0xff) + 0xff) % CAM_RING_SLOTS;
	return true;
}

/*
 * What a read of /dev/mapple-camera gives before the frame's bytes, and what a write gives: the layout of
 * mapple_userland's camera/redwood_camera.h (capture.dylib's), which must stay the same.
 */
#define CAM_FRAME_MAGIC         "RWFRAME1"
#define CAM_FRAME_RAW10         1u
#define CAM_FRAME_GRBG          1u              /* SENSOR_OUTPUT_FORMAT_RAW_4CELL_BAYER_Gr, realme's driver :318 */
#define CAM_FRAME_WIDE          1u
#define CAM_FRAME_NO_FOCUS      0xffffffffu
#define CAM_CMD_EXPOSURE        1u

struct cam_frame_head {
	char magic[8];
	uint32_t header_bytes, width, height, stride, format, bayer, black;
	uint64_t sequence, time;
	uint32_t exposure_lines, line_ns, gain, gain_unity, gain_max, frame_lines, frame_lines_min, frame_lines_max;
	uint32_t margin, sensor, focus, reserved[5];
};
_Static_assert(sizeof(struct cam_frame_head) == 120, "capture.dylib's struct redwood_camera_frame");

struct cam_cmd {
	uint32_t command, bytes, a, b, c, d;
};

/* Back to how setup found it, as far as setup got: TG off, MODULE_EN and FBC back, camsv3 reset, cam mux 5 back. */
static inline void
cam_sv_teardown(const struct cam_sv_io *io, const struct cam_sv_state *st, char *out, size_t len, size_t *op)
{
	uint32_t v, i;

	if (st->stage >= SV_RESET) {
		(void)cam_sv_wr(io, SV_TG_VF_CON, 0, &v);
		(void)cam_sv_wr(io, SV_MODULE_EN, st->module_en, &v);
		(void)cam_sv_wr(io, SV_FBC_CTL1, st->fbc, &v);
		CAM_SV_SAY("cam: step 4: camsv3 reset after: %s\n", cam_sv_reset(io) ? "done" : "NOT DONE in 10 ms");
	}
	for (i = CAM_MUX_WORDS; st->stage >= SV_MUX && i-- > 0;) {
		v = st->mux[i];
		(void)io->rx(io->ctx, true, cam_mux5[i], &v);
		CAM_SV_SAY("cam: step 4: cam mux 5 %08x back: %08x\n", cam_mux5[i], v);
	}
}

/* The frame's shape from the fill pattern: no content. */
struct cam_sv_shape {
	uint32_t lines, first, last, min, max;          /* lines with data; bytes written per such line */
	uint32_t beyond, slot, guard;                   /* bytes changed past the frame, in the slot, in the guard */
};

static inline void
cam_sv_analyse(const uint8_t *b, const struct cam_sv_geom *g, struct cam_sv_shape *s)
{
	uint32_t y, x, n;

	*s = (struct cam_sv_shape){ 0, 0, 0, 0xffffffffu, 0, 0, 0, 0 };
	for (y = 0; y < g->lines; y++) {
		for (x = g->stride; x > 0 && b[(size_t)y * g->stride + x - 1] == CAM_BUF_FILL; x--) {
		}
		if (x == 0) {
			continue;
		}
		s->first = s->lines ? s->first : y;
		s->last = y;
		s->lines++;
		s->min = x < s->min ? x : s->min;
		s->max = x > s->max ? x : s->max;
	}
	s->min = s->lines ? s->min : 0;
	for (n = g->stride * g->lines; n < CAM_BUF_FRAME_AREA; n++) {
		s->beyond += b[n] != CAM_BUF_FILL;
	}
	for (n = CAM_BUF_SLOT; n < CAM_BUF_SLOT + CAM_BUF_SLOT_LEN; n++) {
		s->slot += b[n] != CAM_BUF_FILL;
	}
	for (n = CAM_BUF_SLOT + CAM_BUF_SLOT_LEN; n < CAM_BUF_SIZE; n++) {
		s->guard += b[n] != CAM_BUF_FILL;
	}
}
#endif
