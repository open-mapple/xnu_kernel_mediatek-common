/*
 * bsd/dev/mtk_cam_rx.h on a made-up table: the form it accepts, the writes in the table's order with a read before and
 * after each, the stop at a refused access, the off path's put-back; the lane trims from made-up fuse words. Then the
 * built-in table (mtk_cam_tables.h), and a table file if given: form, FNV, every address the receiver's.
 *   cc -Wall tools/mtk_cam_rx_test.c -o cam_rx_test && ./cam_rx_test [TABLE]
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../bsd/dev/mtk_cam_rx.h"
#include "../bsd/dev/mtk_cam_tables.h"

static char text[CAM_RX_MAX * 20 + 64];

/* 72 W lines (the put-back registers on their lines, the rest made up) and 4 R lines */
static size_t
made_up(void)
{
	size_t o = 0;

	for (uint32_t line = 1; line <= 72; line++) {
		uint32_t a = 0x1a004800 + 4 * line;

		for (size_t i = 0; i < CAM_RX_N(cam_rx_restore); i++) {
			a = cam_rx_restore[i].line == line ? cam_rx_restore[i].addr : a;
		}
		o += (size_t)snprintf(text + o, sizeof(text) - o, "W %08x %08x\n", a, 0x100u + line);
	}
	for (uint32_t i = 0; i < 4; i++) {
		o += (size_t)snprintf(text + o, sizeof(text) - o, "R %08x %08x\n", 0x1a004d30 + 4 * i, 0x0c000ff0u);
	}
	return o;
}

static struct {
	uint32_t mem[0x10000];          /* the words the made-up table touches, by (pa & 0x3ffff) / 4 */
	struct {
		int write;
		uint32_t pa, v;
	} ev[512];
	uint32_t nev, refuse_at, skew;
} f;

static bool
rw(void *c, bool write, uint32_t pa, uint32_t *v)
{
	uint32_t *m = &f.mem[(pa & 0x3ffff) / 4];

	(void)c;
	assert(f.nev < 512);
	if (++f.nev == f.refuse_at) {
		return false;
	}
	f.ev[f.nev - 1].write = write, f.ev[f.nev - 1].pa = pa, f.ev[f.nev - 1].v = write ? *v : *m;
	if (write) {
		*m = *v + (pa == f.skew);
	}
	*v = *m;
	return true;
}

static int
check_table(const char *name, const char *t, size_t n)
{
	struct cam_rx_tbl tb;
	const char *why = cam_rx_parse(t, n, &tb);

	printf("%s: %zu bytes, FNV %08x, %s", name, n, cam_rx_fnv(t, n), why ? why : "a table");
	if (why != NULL) {
		printf("\n");
		return 1;
	}
	for (uint32_t i = 0; i < tb.n; i++) {
		uint32_t a = tb.addr[i];

		/* mt6781_cam_rx_allowed (osfmk/arm64/mt6781_cam.h in the SoC tree) */
		if ((a & 3) || !((a >= 0x11c10000 && a < 0x11c14000) || (a >= 0x1a004000 && a < 0x1a005000))) {
			printf(", line %u outside the receiver\n", i + 1);
			return 1;
		}
	}
	printf(": %u writes, %u reads, every address the receiver's\n", tb.nw, tb.n - tb.nw);
	return 0;
}

static int
check_file(const char *path)
{
	FILE *fp = fopen(path, "rb");
	size_t n;

	if (fp == NULL) {
		perror(path);
		return 1;
	}
	n = fread(text, 1, sizeof(text), fp);
	fclose(fp);
	assert(n < sizeof(text));
	return check_table(path, text, n);
}

/* The loader's block (mtkcamtrim.h) with a word. */
static const uint32_t *
block(uint32_t w)
{
	static uint32_t b[4];

	memcpy(b, "CAMTRIM1", 8);
	b[2] = w;
	b[3] = ~w;
	return b;
}

static void
trims(void)
{
	static const uint8_t shift[6] = { 27, 22, 17, 12, 7, 2 };
	const struct cam_rx_io io = { NULL, rw };
	const uint32_t w = 1u << 27 | 2u << 22 | 3u << 17 | 4u << 12 | 5u << 7 | 6u << 2;
	uint32_t val[CAM_TRIMS], bad[4];
	struct cam_rx_tbl tb;
	char out[512], hex[9];
	size_t o = 0, n;

	assert(cam_trim_decode(block(w), val));
	assert(val[0] == 0x02020101 && val[1] == 0x0303 && val[2] == 0x05050404 && val[3] == 0x0606);
	assert(cam_trim_decode(block(0xffffffff), val) && val[0] == 0x1f1f1f1f && val[3] == 0x1f1f);
	assert(cam_trim_decode(block(w | 3), val) && val[0] == 0x02020101);      /* the two bits under the codes */
	assert(!cam_trim_decode(block(0), val));
	for (int i = 0; i < 6; i++) {
		assert(!cam_trim_decode(block(w & ~(0x1fu << shift[i])), val));  /* one lane without a code */
	}
	memset(bad, 0, sizeof(bad));
	assert(!cam_trim_decode(bad, val));                                      /* an older loader: no mark */
	for (int i = 0; i < 4; i++) {
		memcpy(bad, block(w), sizeof(bad));
		bad[i] ^= 1u << 9;
		assert(!cam_trim_decode(bad, val));                              /* any word of it spoiled */
	}

	/* written as decoded, in order, and no value in the log, even when they don't read back or are refused */
	assert(cam_trim_decode(block(w), val));
	for (int k = 0; k < 3; k++) {
		memset(&f, 0, sizeof(f));
		f.skew = k == 1 ? cam_trim_addr[2] : 0;
		f.refuse_at = k == 2 ? 2 : 0;
		o = 0;
		cam_trim_write(val, &io, out, sizeof(out), &o);
		assert(f.nev == CAM_TRIMS && strstr(out, k == 0 ? ": 4 of 4" : ": 3 of 4"));
		for (int i = 0; i < CAM_TRIMS; i++) {
			assert((k == 2 && i == 1) || (f.ev[i].write && f.ev[i].pa == cam_trim_addr[i] && f.ev[i].v == val[i]));
			snprintf(hex, sizeof(hex), "%08x", val[i]);
			assert(strstr(out, hex) == NULL && strstr(out, hex + 4) == NULL);
		}
	}
	memset(&f, 0, sizeof(f));
	o = 0;
	cam_trim_write(NULL, &io, out, sizeof(out), &o);
	assert(f.nev == 0 && strstr(out, "left as they are"));

	/* a table that carries one is refused */
	for (int i = 0; i < CAM_TRIMS; i++) {
		n = made_up();
		snprintf(hex, sizeof(hex), "%08x", cam_trim_addr[i]);
		memcpy(text + 2, hex, 8);
		assert(strcmp(cam_rx_parse(text, n, &tb), "a lane trim, which is each phone's own") == 0);
	}
}

int
main(int argc, char **argv)
{
	static uint32_t pre[CAM_RX_MAX];
	static char out[16384];
	const struct cam_rx_io io = { NULL, rw };
	struct cam_rx_tbl tb;
	size_t n = made_up(), o;
	uint32_t done, i;

	/* the form */
	assert(cam_rx_parse(text, n, &tb) == NULL && tb.n == 76 && tb.nw == 72);
	assert(tb.addr[0] == 0x1a004804 && tb.val[0] == 0x101 && tb.addr[72] == 0x1a004d30 && tb.val[75] == 0x0c000ff0);
	assert(cam_rx_parse(text, n - 1, &tb) != NULL);                          /* a cut line */
	text[2] = 'A';
	assert(cam_rx_parse(text, n, &tb) != NULL);                              /* upper case */
	n = made_up();
	text[20 * 72] = 'W';
	text[20 * 71] = 'R';
	assert(cam_rx_parse(text, n, &tb) != NULL);                              /* W after R */
	n = made_up();
	text[20 * 63 + 8] = '0';                                                 /* line 64 isn't the cam mux enables */
	assert(strcmp(cam_rx_parse(text, n, &tb), "the enables are not on the lines the off path puts back") == 0);
	n = made_up();
	assert(cam_rx_parse(text, 20 * 63, &tb) != NULL);                         /* too short for the put-back lines */
	assert(cam_rx_fnv("", 0) == 0x811c9dc5u && cam_rx_fnv("a", 1) == 0xe40c292cu);

	/* the writes: each line read, then written (rw reads it back), in the table's order; put back: 64..60, 19, 17, 16 */
	n = made_up();
	assert(cam_rx_parse(text, n, &tb) == NULL);
	memset(&f, 0, sizeof(f));
	for (i = 0; i < tb.nw; i++) {
		f.mem[(tb.addr[i] & 0x3ffff) / 4] = 0x5000 + i;
	}
	o = 0;
	done = cam_rx_write(&tb, &io, pre, out, sizeof(out), &o);
	assert(done == 72 && f.nev == 2 * 72 && strstr(out, "72 of 72 receiver writes, 0 read back otherwise"));
	for (i = 0; i < 72; i++) {
		assert(!f.ev[2 * i].write && f.ev[2 * i].pa == tb.addr[i] && pre[i] == 0x5000 + i);
		assert(f.ev[2 * i + 1].write && f.ev[2 * i + 1].pa == tb.addr[i] && f.ev[2 * i + 1].v == tb.val[i]);
	}
	f.nev = 0;
	cam_rx_put_back(&tb, &io, pre, done, out, sizeof(out), &o);
	assert(strstr(out, "8 enables put back"));
	for (i = 0; i < CAM_RX_N(cam_rx_restore); i++) {
		uint32_t line = cam_rx_restore[i].line;

		assert(f.ev[i].write && f.ev[i].pa == cam_rx_restore[i].addr && f.ev[i].v == 0x5000 + line - 1);
	}

	/* a read-back that differs: named, the writes go on */
	memset(&f, 0, sizeof(f));
	f.skew = tb.addr[9];
	o = 0;
	assert(cam_rx_write(&tb, &io, pre, out, sizeof(out), &o) == 72 && strstr(out, "NOT AS WRITTEN") &&
	    strstr(out, "1 read back otherwise"));

	/* refused at the read of line 30 (event 59) or the write of line 62 (event 124): nothing after it; only the
	 * lines written are put back */
	memset(&f, 0, sizeof(f));
	f.refuse_at = 2 * 29 + 1;
	o = 0;
	done = cam_rx_write(&tb, &io, pre, out, sizeof(out), &o);
	assert(done == 29 && f.nev == 2 * 29 + 1 && strstr(out, "w30") && strstr(out, "29 of 72"));
	f.nev = 0;
	f.refuse_at = 0;
	cam_rx_put_back(&tb, &io, pre, done, out, sizeof(out), &o);
	assert(strstr(out, "3 enables put back") && f.nev == 3 && f.ev[0].pa == 0x11c12000 && f.ev[2].pa == 0x11c10000);
	memset(&f, 0, sizeof(f));
	f.refuse_at = 2 * 61 + 2;
	o = 0;
	done = cam_rx_write(&tb, &io, pre, out, sizeof(out), &o);
	assert(done == 61 && f.nev == 2 * 61 + 2);
	f.nev = 0;
	f.refuse_at = 0;
	cam_rx_put_back(&tb, &io, pre, done, out, sizeof(out), &o);
	assert(strstr(out, "5 enables put back") && f.ev[0].pa == 0x1a004210);

	trims();

	/* the built-in table: the FNV on the boot line (mp_cam_rx), 65 writes, 15 reads */
	n = strlen(cam_rx_builtin);
	assert(cam_rx_fnv(cam_rx_builtin, n) == 0xd75156acu && check_table("built in", cam_rx_builtin, n) == 0);
	assert(cam_rx_parse(cam_rx_builtin, n, &tb) == NULL && tb.nw == 65 && tb.n == 80);

	printf("mtk_cam_rx: ok\n");
	return argc > 1 ? check_file(argv[1]) : 0;
}
