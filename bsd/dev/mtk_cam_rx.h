/*
 * Step 3's receiver table, for bsd/dev/mtk_cam.c and tools/mtk_cam_rx_test.c. The values are the CSI-2 receiver's
 * (MIPI RX port 0 and SENINF1) as Android's camera HAL leaves them while the JN1 streams, read off the phone. A table
 * is lines "W aaaaaaaa vvvvvvvv" (written in the table's order) then "R aaaaaaaa vvvvvvvv" (only read, compared with
 * Android's value): the built-in one (mtk_cam_tables.h) or a file pushed to the phone, which is checked against an
 * FNV-1a given with the command before anything is powered. The lane trims are never in a table (cam_trim_addr).
 */
#ifndef MTK_CAM_RX_H
#define MTK_CAM_RX_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAM_RX_MAX              128

struct cam_rx_tbl {
	uint32_t n, nw;                 /* all lines; the W lines, which come first */
	uint32_t addr[CAM_RX_MAX], val[CAM_RX_MAX];
};

/*
 * The off path puts these W lines (1-based) back to what was read before they were written, in this order: the
 * enables (SENINF1_CTRL, CSI2_CTRL, CSI2_EN, MUX_CTRL_0, the cam mux enables) from the last back, then the PHY's
 * enable and the two analog pages' first words. A table whose lines there aren't these registers is refused.
 */
static const struct {
	uint16_t line;
	uint32_t addr;
} cam_rx_restore[] = {
	{ 64, 0x1a004410 }, { 63, 0x1a004d00 }, { 62, 0x1a004a00 }, { 61, 0x1a004210 }, { 60, 0x1a004200 },
	{ 19, 0x11c12000 }, { 17, 0x11c11000 }, { 16, 0x11c10000 },
};

/*
 * Port 0's lane trims (HSRT codes, two words for each half of the port): each phone's own, from one fuse word, 5 bits a
 * lane, the same code for the lane's P and N side, as MediaTek's MT8168 and MT6789 seninf drivers do it. The loader
 * leaves that word CAM_TRIM_BEFORE bytes before its DVFS table: "CAMTRIM1", the word, its complement. Without a good
 * one the registers keep their reset values. No value of these is ever printed.
 */
#define CAM_TRIM_BEFORE         16
#define CAM_TRIMS               4

static const uint32_t cam_trim_addr[CAM_TRIMS] = { 0x11c10008, 0x11c1000c, 0x11c11008, 0x11c1100c };

/* The four registers' values from the loader's block; false if it isn't one or a lane's code is 0. */
static inline bool
cam_trim_decode(const volatile uint32_t *b, uint32_t *val)
{
	static const uint8_t shift[6] = { 27, 22, 17, 12, 7, 2 };
	uint32_t w = b[2], c[6];

	if (b[0] != 0x544d4143u || b[1] != 0x314d4952u || b[3] != ~w) {
		return false;
	}
	for (int i = 0; i < 6; i++) {
		c[i] = (w >> shift[i] & 0x1f) * 0x0101;
		if (c[i] == 0) {
			return false;
		}
	}
	val[0] = c[0] | c[1] << 16;
	val[1] = c[2];
	val[2] = c[3] | c[4] << 16;
	val[3] = c[5];
	return true;
}

#define CAM_RX_N(a)             (sizeof(a) / sizeof((a)[0]))

static inline uint32_t
cam_rx_fnv(const char *b, size_t n)
{
	uint32_t h = 0x811c9dc5u;

	for (size_t i = 0; i < n; i++) {
		h = (h ^ (uint8_t)b[i]) * 0x01000193u;
	}
	return h;
}

static inline bool
cam_rx_hex8(const char *s, uint32_t *v)
{
	*v = 0;
	for (int i = 0; i < 8; i++) {
		char c = s[i];
		uint32_t d = c >= '0' && c <= '9' ? (uint32_t)(c - '0') : c >= 'a' && c <= 'f' ? (uint32_t)(c - 'a' + 10) : 16;

		if (d == 16) {
			return false;
		}
		*v = *v << 4 | d;
	}
	return true;
}

/* NULL when t is a table: well-formed lines, W before R, at most CAM_RX_MAX. */
static inline const char *
cam_tbl_parse(const char *t, size_t len, struct cam_rx_tbl *tb)
{
	tb->n = tb->nw = 0;
	for (size_t i = 0; i < len; i += 20) {
		const char *l = t + i;

		if (len - i < 20 || (l[0] != 'W' && l[0] != 'R') || l[1] != ' ' || l[10] != ' ' || l[19] != '\n') {
			return "a line is not \"W|R aaaaaaaa vvvvvvvv\"";
		}
		if (tb->n == CAM_RX_MAX) {
			return "more lines than the table holds";
		}
		if (l[0] == 'W' && tb->nw != tb->n) {
			return "a W line after an R line";
		}
		if (!cam_rx_hex8(l + 2, &tb->addr[tb->n]) || !cam_rx_hex8(l + 11, &tb->val[tb->n])) {
			return "not lower-case hex";
		}
		for (int k = 0; k < CAM_TRIMS; k++) {
			if (tb->addr[tb->n] == cam_trim_addr[k]) {
				return "a lane trim, which is each phone's own";
			}
		}
		tb->nw += l[0] == 'W';
		tb->n++;
	}
	return NULL;
}

/* The receiver's table: a table whose put-back lines are where the off path expects them. */
static inline const char *
cam_rx_parse(const char *t, size_t len, struct cam_rx_tbl *tb)
{
	const char *why = cam_tbl_parse(t, len, tb);

	for (size_t i = 0; why == NULL && i < CAM_RX_N(cam_rx_restore); i++) {
		if (cam_rx_restore[i].line > tb->nw || tb->addr[cam_rx_restore[i].line - 1] != cam_rx_restore[i].addr) {
			why = "the enables are not on the lines the off path puts back";
		}
	}
	return why;
}

/* rw: read pa into *v, or write *v then read it back into *v; false = refused (not powered, not allowed). */
struct cam_rx_io {
	void *ctx;
	bool (*rw)(void *ctx, bool write, uint32_t pa, uint32_t *v);
};

#define CAM_RX_SAY(...) do { if (*op < len) *op += (size_t)snprintf(out + *op, len - *op, __VA_ARGS__); } while (0)

/* The lane trims, before the table; NULL: none. */
static inline void
cam_trim_write(const uint32_t *val, const struct cam_rx_io *io, char *out, size_t len, size_t *op)
{
	uint32_t n = 0;

	if (val == NULL) {
		CAM_RX_SAY("cam: step 3: no lane trims from this phone's fuses: left as they are at reset\n");
		return;
	}
	for (int i = 0; i < CAM_TRIMS; i++) {
		uint32_t v = val[i];

		n += io->rw(io->ctx, true, cam_trim_addr[i], &v) && v == val[i];
	}
	CAM_RX_SAY("cam: step 3: lane trims from this phone's fuses: %u of %u read back as written\n", n, CAM_TRIMS);
}

/*
 * The W lines in order, each read before (into pre[]) and after; a read-back that differs is logged, not retried.
 * Stops at the first refused access. Returns the lines written.
 */
static inline uint32_t
cam_rx_write(const struct cam_rx_tbl *tb, const struct cam_rx_io *io, uint32_t *pre, char *out, size_t len,
    size_t *op)
{
	uint32_t i, v, bad = 0;

	for (i = 0; i < tb->nw; i++) {
		if (!io->rw(io->ctx, false, tb->addr[i], &pre[i])) {
			CAM_RX_SAY("cam: step 3: w%u %08x: refused\n", i + 1, tb->addr[i]);
			break;
		}
		v = tb->val[i];
		if (!io->rw(io->ctx, true, tb->addr[i], &v)) {
			CAM_RX_SAY("cam: step 3: w%u %08x: refused\n", i + 1, tb->addr[i]);
			break;
		}
		bad += v != tb->val[i];
		CAM_RX_SAY("cam: step 3: w%u %08x %08x -> %08x reads %08x%s\n", i + 1, tb->addr[i], pre[i], tb->val[i], v,
		    v == tb->val[i] ? "" : " NOT AS WRITTEN");
	}
	CAM_RX_SAY("cam: step 3: %u of %u receiver writes, %u read back otherwise\n", i, tb->nw, bad);
	return i;
}

/* The off path's restore: only lines that were written. */
static inline void
cam_rx_put_back(const struct cam_rx_tbl *tb, const struct cam_rx_io *io, const uint32_t *pre, uint32_t done,
    char *out, size_t len, size_t *op)
{
	uint32_t n = 0;

	for (size_t i = 0; i < CAM_RX_N(cam_rx_restore); i++) {
		uint32_t line = cam_rx_restore[i].line, v = pre[line - 1];

		if (line <= done && io->rw(io->ctx, true, tb->addr[line - 1], &v)) {
			n++;
		}
	}
	CAM_RX_SAY("cam: step 3: %u enables put back\n", n);
}
#endif
