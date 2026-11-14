/*
 * bsd/dev/mtk_cam_rx.h on a made-up table (the real one is not in these sources): the form it accepts, the writes in
 * the table's order with a read before and after each, the stop at a refused access, the off path's put-back.
 * Given the real table file, it also checks that one: form, FNV, the put-back lines, every address the receiver's.
 *   cc -Wall tools/mtk_cam_rx_test.c -o cam_rx_test && ./cam_rx_test [TABLE]
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../bsd/dev/mtk_cam_rx.h"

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
check_file(const char *path)
{
	FILE *fp = fopen(path, "rb");
	struct cam_rx_tbl tb;
	const char *why;
	size_t n;

	if (fp == NULL) {
		perror(path);
		return 1;
	}
	n = fread(text, 1, sizeof(text), fp);
	fclose(fp);
	assert(n < sizeof(text));
	why = cam_rx_parse(text, n, &tb);
	printf("%s: %zu bytes, FNV %08x, %s", path, n, cam_rx_fnv(text, n), why ? why : "a table");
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
	text[20 * 69 + 8] = '0';                                                 /* line 70 isn't the cam mux enables */
	assert(strcmp(cam_rx_parse(text, n, &tb), "the enables are not on the lines the off path puts back") == 0);
	n = made_up();
	assert(cam_rx_parse(text, 20 * 69, &tb) != NULL);                         /* too short for the put-back lines */
	assert(cam_rx_fnv("", 0) == 0x811c9dc5u && cam_rx_fnv("a", 1) == 0xe40c292cu);

	/* the writes: each line read, then written (rw reads it back), in the table's order; put back: 70..66, 25, 23, 22 */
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

	/* refused at the read of line 30 (event 59) or the write of line 68 (event 136): nothing after it; only the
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
	f.refuse_at = 2 * 67 + 2;
	o = 0;
	done = cam_rx_write(&tb, &io, pre, out, sizeof(out), &o);
	assert(done == 67 && f.nev == 2 * 67 + 2);
	f.nev = 0;
	f.refuse_at = 0;
	cam_rx_put_back(&tb, &io, pre, done, out, sizeof(out), &o);
	assert(strstr(out, "5 enables put back") && f.ev[0].pa == 0x1a004210);

	printf("mtk_cam_rx: ok\n");
	return argc > 1 ? check_file(argv[1]) : 0;
}
