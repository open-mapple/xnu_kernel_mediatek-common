/*
 * Step 3's receiver table, for bsd/dev/mtk_cam.c and tools/mtk_cam_rx_test.c. The values are the CSI-2 receiver's
 * (MIPI RX port 0 and SENINF1) as Android's camera HAL leaves them while the JN1 streams, read off the phone: they
 * are not in these sources. The table is a file pushed to the phone, lines "W aaaaaaaa vvvvvvvv" (written in the
 * file's order) then "R aaaaaaaa vvvvvvvv" (only read, compared with Android's value), checked against an FNV-1a
 * given with the command before anything is powered.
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
	{ 70, 0x1a004410 }, { 69, 0x1a004d00 }, { 68, 0x1a004a00 }, { 67, 0x1a004210 }, { 66, 0x1a004200 },
	{ 25, 0x11c12000 }, { 23, 0x11c11000 }, { 22, 0x11c10000 },
};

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
