/*
 * The S5K JN1 set up as realme's driver for this phone sets it (s5kjn1_mipi_raw_21690: sensor_init, then the mode's
 * setting and set_mirror_flip), in its order and with its delays; streaming stays off. Two of its modes, both RAW10
 * on four lanes: preview (4080x3072, 30 fps; preview_setting) and hs_video (1920x1080; hs_video_setting, then
 * held to 30 fps by the driver's own frame-length path).
 * For bsd/dev/mtk_cam.c and tools/mtk_cam_jn1_test.c.
 *
 * 0x6028, 0x602A and 0x6F12 are the sensor's indirect access (page, address, data with auto-increment): each RAM
 * run is written through page 0x2400, the registers after it through page 0x4000. Every write is the register's
 * address big-endian, then the value: two bytes, one for 0x0101.
 */
#ifndef MTK_CAM_JN1_H
#define MTK_CAM_JN1_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define JN1_PAGE                0x6028
#define JN1_ADDR_REG            0x602a
#define JN1_DATA                0x6f12
#define JN1_PAGE_RAM            0x2400
#define JN1_PAGE_REGS           0x4000
#define JN1_WRITES              315             /* either mode, before its frame length */

struct cam_jn1_reg {
	uint16_t reg, val;
};

struct cam_jn1_run {
	uint16_t at;
	uint16_t n;
	const uint16_t *v;
};

#define RUN(at, ...)    { at, sizeof((const uint16_t[]){ __VA_ARGS__ }) / 2, (const uint16_t[]){ __VA_ARGS__ } }

/* sensor_init: a 5 ms wait after the soft reset (0x6010), 10 ms after 0x6226 */
static const struct cam_jn1_reg cam_jn1_init[] = {
	{ 0x6028, 0x4000 }, { 0x0000, 0x0003 }, { 0x0000, 0x38e1 }, { 0x001e, 0x0007 }, { 0x6028, 0x4000 },
	{ 0x6010, 0x0001 }, { 0x6226, 0x0001 },
};

static const struct cam_jn1_run cam_jn1_global_ram[] = {
	RUN(0x1354, 0x0100, 0x7017),
	RUN(0x13b2, 0x0000),
	RUN(0x1236, 0x0000),
	RUN(0x1a0a, 0x4c0a),
	RUN(0x2210, 0x3401),
	RUN(0x2176, 0x6400),
	RUN(0x222e, 0x0001),
	RUN(0x06b6, 0x0a00),
	RUN(0x06bc, 0x1001),
	RUN(0x2140, 0x0101),
	RUN(0x1a0e, 0x9600),
};
static const struct cam_jn1_reg cam_jn1_global_reg[] = {
	{ 0xf44e, 0x0011 }, { 0xf44c, 0x0b0b }, { 0xf44a, 0x0006 }, { 0x0118, 0x0002 }, { 0x011a, 0x0001 },
};
static const struct cam_jn1_run cam_jn1_preview_ram[] = {
	RUN(0x1a28, 0x4c00),
	RUN(0x065a, 0x0000),
	RUN(0x139e, 0x0100),
	RUN(0x139c, 0x0000),
	RUN(0x13a0, 0x0a00, 0x0120),
	RUN(0x2072, 0x0000),
	RUN(0x1a64, 0x0301, 0xff00),
	RUN(0x19e6, 0x0200),
	RUN(0x1a30, 0x3401),
	RUN(0x19fc, 0x0b00),
	RUN(0x19f4, 0x0606),
	RUN(0x19f8, 0x1010),
	RUN(0x1b26, 0x6f80, 0xa060),
	RUN(0x1a3c, 0x6207),
	RUN(0x1a48, 0x6207),
	RUN(0x1444, 0x2000, 0x2000),
	RUN(0x144c, 0x3f00, 0x3f00),
	RUN(0x7f6c, 0x0100, 0x2f00, 0xfa00, 0x2400, 0xe500),
	RUN(0x0650, 0x0600),
	RUN(0x0654, 0x0000),
	RUN(0x1a46, 0x8a00),
	RUN(0x1a52, 0xbf00),
	RUN(0x0674, 0x0500, 0x0500, 0x0500, 0x0500),
	RUN(0x0668, 0x0800, 0x0800, 0x0800, 0x0800),
	RUN(0x0684, 0x4001),
	RUN(0x0688, 0x4001),
	RUN(0x147c, 0x1000),
	RUN(0x1480, 0x1000),
	RUN(0x19f6, 0x0904),
	RUN(0x0812, 0x0000),
	RUN(0x1a02, 0x1800),
	RUN(0x2148, 0x0100),
	RUN(0x2042, 0x1a00),
	RUN(0x0874, 0x0100),
	RUN(0x09c0, 0x2008),
	RUN(0x09c4, 0x2000),
	RUN(0x19fe, 0x0e1c),
	RUN(0x4d92, 0x0100),
	RUN(0x84c8, 0x0100),
	RUN(0x4d94, 0x0005, 0x000a, 0x0010, 0x0810, 0x000a, 0x0040, 0x0810, 0x0810, 0x8002, 0xfd03, 0x0010, 0x1510),
	RUN(0x3570, 0x0000),
	RUN(0x3574, 0x1201),
	RUN(0x21e4, 0x0400),
	RUN(0x21ec, 0x1f04),
	RUN(0x2080, 0x0101, 0xff00, 0x7f01, 0x0001, 0x8001, 0xd244, 0xd244, 0x14f4, 0x0000, 0x0000, 0x0000),
	RUN(0x20ba, 0x121c, 0x111c, 0x54f4),
	RUN(0x120e, 0x1000),
	RUN(0x212e, 0x0200),
	RUN(0x13ae, 0x0101),
	RUN(0x0718, 0x0001),
	RUN(0x0710, 0x0002, 0x0804, 0x0100),
	RUN(0x1b5c, 0x0000),
	RUN(0x0786, 0x7701),
	RUN(0x2022, 0x0500, 0x0500),
	RUN(0x1360, 0x0100),
	RUN(0x1376, 0x0100, 0x6038, 0x7038, 0x8038),
	RUN(0x1386, 0x0b00),
	RUN(0x06fa, 0x1000),
	RUN(0x4a94, 0x0900, 0x0000, 0x0300, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0300, 0x0000, 0x0900, 0x0000,
	    0x0000, 0x0000, 0x0000, 0x0000),
	RUN(0x0a76, 0x1000),
	RUN(0x0aee, 0x1000),
	RUN(0x0b66, 0x1000),
	RUN(0x0bde, 0x1000),
	RUN(0x0be8, 0x3000, 0x3000),
	RUN(0x0c56, 0x1000),
	RUN(0x0c60, 0x3000, 0x3000),
	RUN(0x0cb6, 0x0100),
	RUN(0x0cf2, 0x0001),
	RUN(0x0cf0, 0x0101),
	RUN(0x11b8, 0x0100),
	RUN(0x11f6, 0x0020),
	RUN(0x4a74, 0x0000, 0x0000, 0xd8ff, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0xd8ff, 0x0000, 0x0000, 0x0000,
	    0x0000, 0x0000, 0x0000, 0x0000),
	RUN(0x218e, 0x0000),
	RUN(0x2268, 0xf279),
	RUN(0x5006, 0x0000),
	RUN(0x500e, 0x0100),
	RUN(0x4e70, 0x2062, 0x5501),
	RUN(0x06dc, 0x0000, 0x0000, 0x0000, 0x0000),
};
static const struct cam_jn1_reg cam_jn1_preview_reg[] = {
	{ 0xf46a, 0xae80 }, { 0x0344, 0x0000 }, { 0x0346, 0x0000 }, { 0x0348, 0x1fff }, { 0x034a, 0x181f },
	{ 0x034c, 0x0ff0 }, { 0x034e, 0x0c00 }, { 0x0350, 0x0008 }, { 0x0352, 0x0008 }, { 0x0900, 0x0122 },
	{ 0x0380, 0x0002 }, { 0x0382, 0x0002 }, { 0x0384, 0x0002 }, { 0x0386, 0x0002 }, { 0x0110, 0x1002 },
	{ 0x0114, 0x0301 }, { 0x0116, 0x3000 }, { 0x0136, 0x1800 }, { 0x013e, 0x0000 }, { 0x0300, 0x0006 },
	{ 0x0302, 0x0001 }, { 0x0304, 0x0004 }, { 0x0306, 0x008c }, { 0x0308, 0x0008 }, { 0x030a, 0x0001 },
	{ 0x030c, 0x0000 }, { 0x030e, 0x0004 }, { 0x0310, 0x008a }, { 0x0312, 0x0000 }, { 0x080e, 0x0000 },
	{ 0x0340, 0x0fd6 }, { 0x0342, 0x11e8 }, { 0x0702, 0x0000 }, { 0x0202, 0x0100 }, { 0x0200, 0x0100 },
	{ 0x0d00, 0x0101 }, { 0x0d02, 0x0101 }, { 0x0d04, 0x0102 }, { 0x6226, 0x0000 },
};

static const struct cam_jn1_run cam_jn1_hs_ram[] = {
	RUN(0x1a28, 0x4c00),
	RUN(0x065a, 0x0000),
	RUN(0x139e, 0x0300),
	RUN(0x139c, 0x0000),
	RUN(0x13a0, 0x0a00, 0x0020),
	RUN(0x2072, 0x0000),
	RUN(0x1a64, 0x0301, 0x3f00),
	RUN(0x19e6, 0x0201),
	RUN(0x1a30, 0x3401),
	RUN(0x19fc, 0x0b00),
	RUN(0x19f4, 0x0606),
	RUN(0x19f8, 0x1010),
	RUN(0x1b26, 0x6f80, 0xa020),
	RUN(0x1a3c, 0x5207),
	RUN(0x1a48, 0x5207),
	RUN(0x1444, 0x2100, 0x2100),
	RUN(0x144c, 0x4200, 0x4200),
	RUN(0x7f6c, 0x0100, 0x3100, 0xf700, 0x2600, 0xe100),
	RUN(0x0650, 0x0600),
	RUN(0x0654, 0x0000),
	RUN(0x1a46, 0x8600),
	RUN(0x1a52, 0xbf00),
	RUN(0x0674, 0x0500, 0x0500, 0x0500, 0x0500),
	RUN(0x0668, 0x0800, 0x0800, 0x0800, 0x0800),
	RUN(0x0684, 0x4001),
	RUN(0x0688, 0x4001),
	RUN(0x147c, 0x1000),
	RUN(0x1480, 0x1000),
	RUN(0x19f6, 0x0904),
	RUN(0x0812, 0x0000),
	RUN(0x1a02, 0x0800),
	RUN(0x2148, 0x0100),
	RUN(0x2042, 0x1a00),
	RUN(0x0874, 0x1100),
	RUN(0x09c0, 0x9800),
	RUN(0x09c4, 0x9800),
	RUN(0x19fe, 0x0e1c),
	RUN(0x4d92, 0x0100),
	RUN(0x84c8, 0x0100),
	RUN(0x4d94, 0x4001, 0x0004, 0x0010, 0x0810, 0x0004, 0x0010, 0x0810, 0x0810, 0x0000, 0x0000, 0x0010, 0x0010),
	RUN(0x3570, 0x0000),
	RUN(0x3574, 0x9400),
	RUN(0x21e4, 0x0400),
	RUN(0x21ec, 0x4f01),
	RUN(0x2080, 0x0100, 0x7f00),
	RUN(0x2086, 0x8000, 0x0002, 0xc244, 0xd244, 0x14f4, 0x141c),
	RUN(0x208e, 0x14f4),
	RUN(0x208a, 0xc244, 0xd244, 0x0000),
	RUN(0x120e, 0x1000),
	RUN(0x212e, 0x0a00),
	RUN(0x13ae, 0x0102),
	RUN(0x0718, 0x0005),
	RUN(0x0710, 0x0004, 0x0401, 0x0100),
	RUN(0x1b5c, 0x0300),
	RUN(0x0786, 0x7701),
	RUN(0x2022, 0x0101, 0x0101),
	RUN(0x1360, 0x0000),
	RUN(0x1376, 0x0200, 0x6038, 0x7038, 0x8038),
	RUN(0x1386, 0x0b00),
	RUN(0x06fa, 0x1000),
	RUN(0x4a94, 0x0c00, 0x0000, 0x0600, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0600, 0x0000, 0x0c00, 0x0000,
	    0x0000, 0x0000, 0x0000, 0x0000),
	RUN(0x0a76, 0x1000),
	RUN(0x0aee, 0x1000),
	RUN(0x0b66, 0x1000),
	RUN(0x0bde, 0x1000),
	RUN(0x0be8, 0x3000, 0x3000),
	RUN(0x0c56, 0x1000),
	RUN(0x0c60, 0x3000, 0x3000),
	RUN(0x0cb6, 0x0000),
	RUN(0x0cf2, 0x0001),
	RUN(0x0cf0, 0x0101),
	RUN(0x11b8, 0x0000),
	RUN(0x11f6, 0x0010),
	RUN(0x4a74, 0x0000, 0x0000, 0xd8ff, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0xd8ff, 0x0000, 0x0000, 0x0000,
	    0x0000, 0x0000, 0x0000, 0x0000),
	RUN(0x218e, 0x0000),
	RUN(0x2268, 0xf279),
	RUN(0x5006, 0x0000),
	RUN(0x500e, 0x0100),
	RUN(0x4e70, 0x2062, 0x5501),
	RUN(0x06dc, 0x0000, 0x0000, 0x0000, 0x0000),
};
static const struct cam_jn1_reg cam_jn1_hs_reg[] = {
	{ 0xf46a, 0xae80 }, { 0x0344, 0x00f0 }, { 0x0346, 0x0390 }, { 0x0348, 0x1f0f }, { 0x034a, 0x148f },
	{ 0x034c, 0x0780 }, { 0x034e, 0x0438 }, { 0x0350, 0x0004 }, { 0x0352, 0x0004 }, { 0x0900, 0x0144 },
	{ 0x0380, 0x0002 }, { 0x0382, 0x0006 }, { 0x0384, 0x0002 }, { 0x0386, 0x0006 }, { 0x0110, 0x1002 },
	{ 0x0114, 0x0300 }, { 0x0116, 0x3000 }, { 0x0136, 0x1800 }, { 0x013e, 0x0000 }, { 0x0300, 0x0006 },
	{ 0x0302, 0x0001 }, { 0x0304, 0x0004 }, { 0x0306, 0x0096 }, { 0x0308, 0x0008 }, { 0x030a, 0x0001 },
	{ 0x030c, 0x0000 }, { 0x030e, 0x0003 }, { 0x0310, 0x0064 }, { 0x0312, 0x0000 }, { 0x080e, 0x0000 },
	{ 0x0340, 0x0496 }, { 0x0342, 0x10a0 }, { 0x0702, 0x0000 }, { 0x0202, 0x0100 }, { 0x0200, 0x0100 },
	{ 0x0d00, 0x0101 }, { 0x0d02, 0x0001 }, { 0x0d04, 0x0002 }, { 0x6226, 0x0000 },
};

#undef RUN

#define JN1_N(a)        (sizeof(a) / sizeof((a)[0]))
#define JN1_CHECKS      10

enum { JN1_PREVIEW, JN1_HS_VIDEO, JN1_MODES };

static const struct cam_jn1_mode {
	const char *name;
	const struct cam_jn1_run *ram;
	size_t nram;
	const struct cam_jn1_reg *reg;
	size_t nreg;
	uint32_t fnv;                                   /* writes 1-314 as sent: address and value bytes, FNV-1a */
	struct cam_jn1_reg check[JN1_CHECKS];           /* read back after the set-up: size, timing, clock, lanes */
	uint32_t nlate;
	struct cam_jn1_reg late[2];                     /* after set_mirror_flip */
} cam_jn1_modes[JN1_MODES] = {
	{ "preview", cam_jn1_preview_ram, JN1_N(cam_jn1_preview_ram), cam_jn1_preview_reg, JN1_N(cam_jn1_preview_reg),
	  0x1cb28325u, {
		{ 0x0340, 0x0fd6 }, { 0x0342, 0x11e8 }, { 0x034c, 0x0ff0 }, { 0x034e, 0x0c00 }, { 0x0136, 0x1800 },
		{ 0x0114, 0x0301 }, { 0x0306, 0x008c }, { 0x0310, 0x008a }, { 0x0900, 0x0122 }, { 0x0202, 0x0100 },
	  }, 0, { { 0, 0 } } },
	{ "hs_video", cam_jn1_hs_ram, JN1_N(cam_jn1_hs_ram), cam_jn1_hs_reg, JN1_N(cam_jn1_hs_reg),
	  0xd31cbc57u, {
		{ 0x0340, 0x125b }, { 0x0342, 0x10a0 }, { 0x034c, 0x0780 }, { 0x034e, 0x0438 }, { 0x0136, 0x1800 },
		{ 0x0114, 0x0300 }, { 0x0306, 0x0096 }, { 0x0310, 0x0064 }, { 0x0900, 0x0144 }, { 0x0202, 0x0100 },
	  },
	  /*
	   * 30 fps: set_max_framerate_by_scenario(HIGH_SPEED_VIDEO, 300) gives 600000000 / 300 * 10 / 4256 = 4699
	   * lines, written by set_dummy (realme's driver :7149-7168, :559-567); the table's own 0x0340 is 1174 (120 fps)
	   */
	  2, { { 0x0340, 0x125b }, { 0x0342, 0x10a0 } } },
};

enum { CAM_JN1_WRITE, CAM_JN1_WAIT, CAM_JN1_CHECK_ID };

/*
 * Writes 1-314 in order, with sensor_init's waits and an ID check once the sensor is back from its soft reset;
 * stops at the first step() that says false.
 */
static inline bool
cam_jn1_walk(bool (*step)(void *c, int kind, uint16_t reg, uint16_t val), void *c, const struct cam_jn1_mode *m)
{
	const struct {
		const struct cam_jn1_run *ram;
		size_t nram;
		const struct cam_jn1_reg *reg;
		size_t nreg;
	} part[] = {
		{ cam_jn1_global_ram, JN1_N(cam_jn1_global_ram), cam_jn1_global_reg, JN1_N(cam_jn1_global_reg) },
		{ m->ram, m->nram, m->reg, m->nreg },
	};
	size_t i, j, k;

	for (i = 0; i < JN1_N(cam_jn1_init); i++) {
		if (!step(c, CAM_JN1_WRITE, cam_jn1_init[i].reg, cam_jn1_init[i].val) ||
		    (cam_jn1_init[i].reg == 0x6010 && !step(c, CAM_JN1_WAIT, 0, 5))) {
			return false;
		}
	}
	if (!step(c, CAM_JN1_WAIT, 0, 10) || !step(c, CAM_JN1_CHECK_ID, 0, 0)) {
		return false;
	}
	for (i = 0; i < JN1_N(part); i++) {
		if (!step(c, CAM_JN1_WRITE, JN1_PAGE, JN1_PAGE_RAM)) {
			return false;
		}
		for (j = 0; j < part[i].nram; j++) {
			if (!step(c, CAM_JN1_WRITE, JN1_ADDR_REG, part[i].ram[j].at)) {
				return false;
			}
			for (k = 0; k < part[i].ram[j].n; k++) {
				if (!step(c, CAM_JN1_WRITE, JN1_DATA, part[i].ram[j].v[k])) {
					return false;
				}
			}
		}
		if (!step(c, CAM_JN1_WRITE, JN1_PAGE, JN1_PAGE_REGS)) {
			return false;
		}
		for (j = 0; j < part[i].nreg; j++) {
			if (!step(c, CAM_JN1_WRITE, part[i].reg[j].reg, part[i].reg[j].val)) {
				return false;
			}
		}
	}
	return true;
}

static inline uint32_t
cam_jn1_fnv(uint32_t h, uint16_t reg, uint16_t val)
{
	const uint8_t b[4] = { (uint8_t)(reg >> 8), (uint8_t)reg, (uint8_t)(val >> 8), (uint8_t)val };

	for (int i = 0; i < 4; i++) {
		h = (h ^ b[i]) * 0x01000193u;
	}
	return h;
}

/* The sensor's I2C: wr sends bytes (1 or 2) of val after reg, rd reads bytes from reg on; false = no answer. */
struct cam_jn1_io {
	void *ctx;
	bool (*wr)(void *ctx, uint16_t reg, uint16_t val, uint32_t bytes);
	bool (*rd)(void *ctx, uint16_t reg, uint8_t *v, uint32_t bytes);
	void (*wait_ms)(void *ctx, uint32_t ms);
	bool (*late)(void *ctx);                /* past the power-up's time limit */
};

struct cam_jn1_run_state {
	const struct cam_jn1_io *io;
	char *out;
	size_t len, o;
	uint32_t writes, fnv;
};

#define JN1_SAY(s, ...) do { \
	if ((s)->o < (s)->len) { \
	        (s)->o += (size_t)snprintf((s)->out + (s)->o, (s)->len - (s)->o, __VA_ARGS__); \
	} \
} while (0)

static inline bool
cam_jn1_hash(void *c, int kind, uint16_t reg, uint16_t val)
{
	struct cam_jn1_run_state *s = c;

	if (kind == CAM_JN1_WRITE) {
		s->writes++;
		s->fnv = cam_jn1_fnv(s->fnv, reg, val);
	}
	return true;
}

/* 0x0000 and 0x0001 a byte each, as realme reads the ID */
static inline bool
cam_jn1_id(struct cam_jn1_run_state *s, const char *when)
{
	uint8_t hi = 0, lo = 0;

	if (!s->io->rd(s->io->ctx, 0x0000, &hi, 1) || !s->io->rd(s->io->ctx, 0x0001, &lo, 1)) {
		JN1_SAY(s, "cam: step 2: chip ID %s: no answer\n", when);
		return false;
	}
	if (hi != 0x38 || lo != 0xe1) {
		JN1_SAY(s, "cam: step 2: chip ID %s %02x %02x, not 38 e1\n", when, hi, lo);
		return false;
	}
	return true;
}

static inline bool
cam_jn1_send(void *c, int kind, uint16_t reg, uint16_t val)
{
	struct cam_jn1_run_state *s = c;

	if (kind == CAM_JN1_WAIT) {
		s->io->wait_ms(s->io->ctx, val);
		return true;
	}
	if (kind == CAM_JN1_CHECK_ID) {
		return cam_jn1_id(s, "after the soft reset");
	}
	if (s->io->late(s->io->ctx)) {
		JN1_SAY(s, "cam: step 2: past the time limit before write %u\n", s->writes + 1);
		return false;
	}
	if (!s->io->wr(s->io->ctx, reg, val, 2)) {
		JN1_SAY(s, "cam: step 2: write %u (%#06x <- %#06x): no answer\n", s->writes + 1, reg, val);
		return false;
	}
	s->writes++;
	s->fnv = cam_jn1_fnv(s->fnv, reg, val);
	return true;
}

/*
 * The set-up in mode (JN1_PREVIEW, JN1_HS_VIDEO), once the JN1 is powered and its ID reads 38 e1: nothing is
 * written unless the mode's table hashes to its fnv, and nothing more after the first failure (the caller then
 * powers off). Then reads only: the ID, the mode registers, standby (0x0100 = 0) and the frame count (0x0005 =
 * 0xff: never streamed). True when all its writes went out and everything read back as expected.
 */
static inline bool
cam_jn1_setup(const struct cam_jn1_io *io, uint32_t mode, char *out, size_t len, size_t *op)
{
	struct cam_jn1_run_state s = { io, out, len, *op, 0, 0x811c9dc5u };
	const struct cam_jn1_mode *m = &cam_jn1_modes[mode < JN1_MODES ? mode : JN1_PREVIEW];
	uint8_t rev = 0, v = 0, b[2] = { 0, 0 };
	uint32_t bad = 0;
	size_t i;
	bool ok;

	(void)cam_jn1_walk(cam_jn1_hash, &s, m);
	if (s.writes != JN1_WRITES - 1 || s.fnv != m->fnv) {
		JN1_SAY(&s, "cam: step 2: %s: the table gives %u writes, fnv %#x: nothing written\n", m->name, s.writes,
		    s.fnv);
		*op = s.o;
		return false;
	}
	s.writes = 0;
	s.fnv = 0x811c9dc5u;
	ok = cam_jn1_id(&s, "before the set-up") && io->rd(io->ctx, 0x0002, &rev, 1) && cam_jn1_walk(cam_jn1_send, &s, m);
	if (ok && s.writes == JN1_WRITES - 1) {
		/* set_mirror_flip(IMAGE_NORMAL): 0x0101's two flip bits cleared */
		ok = !io->late(io->ctx) && io->rd(io->ctx, 0x0101, &v, 1) && io->wr(io->ctx, 0x0101, (uint16_t)(v & ~3u), 1);
		s.writes += ok;
		if (!ok) {
			JN1_SAY(&s, "cam: step 2: write 315 (0x0101, read %02x): no answer or past the time limit\n", v);
		}
		for (i = 0; ok && i < m->nlate; i++) {
			ok = !io->late(io->ctx) && io->wr(io->ctx, m->late[i].reg, m->late[i].val, 2);
			s.writes += ok;
			if (!ok) {
				JN1_SAY(&s, "cam: step 2: write %u (%#06x <- %#06x): no answer or past the time limit\n",
				    s.writes + 1, m->late[i].reg, m->late[i].val);
			}
		}
	}
	JN1_SAY(&s, "cam: step 2: %s: %u of %u writes, fnv of 1-314 %#x (%s), 0x0002 = %02x\n", m->name, s.writes,
	    JN1_WRITES + m->nlate, s.fnv, s.writes >= JN1_WRITES - 1 && s.fnv == m->fnv ? "as listed" : "partial", rev);
	if (!ok) {
		*op = s.o;
		return false;
	}
	if (!cam_jn1_id(&s, "after the set-up")) {
		bad++;
	}
	for (i = 0; i < JN1_CHECKS; i++) {
		if (!io->rd(io->ctx, m->check[i].reg, b, 2) || (b[0] << 8 | b[1]) != m->check[i].val) {
			JN1_SAY(&s, "cam: step 2: %#06x reads %02x%02x, written %#06x: NOT AS WRITTEN\n", m->check[i].reg,
			    b[0], b[1], m->check[i].val);
			bad++;
		}
	}
	if (!io->rd(io->ctx, 0x0100, &b[0], 1) || b[0] != 0) {
		JN1_SAY(&s, "cam: step 2: 0x0100 reads %02x, not 00 (standby)\n", b[0]);
		bad++;
	}
	if (!io->rd(io->ctx, 0x0101, &b[0], 1) || (b[0] & 3) != 0) {
		JN1_SAY(&s, "cam: step 2: 0x0101 reads %02x, flip bits not 0\n", b[0]);
		bad++;
	}
	if (!io->rd(io->ctx, 0x0005, &b[0], 1) || b[0] != 0xff) {
		JN1_SAY(&s, "cam: step 2: frame count 0x0005 reads %02x, not ff\n", b[0]);
		bad++;
	}
	JN1_SAY(&s, "cam: step 2: read back: ID, %u mode registers, standby, flip, frame count: %s\n",
	    JN1_CHECKS, bad ? "MISMATCH" : "as expected");
	*op = s.o;
	return bad == 0;
}

/*
 * Step 6's exposure commands, in hs_video at 30 fps (realme's s5kjn1mipiraw_Sensor.c): lines of 4256 / 600 MHz
 * (:187-188), the frame never shorter than the 4699 lines step 2 sets (one pixel a clock through camsv3 holds no more
 * than 30 fps), at most 0xffff (:276); exposure 4 (:273) to frame - 8 (:267); gain register = MediaTek gain / 2
 * (:822-826), 1x to 64x of BASEGAIN 0x40 (:268-269): 0x20 to 0x800. Written as set_shutter_frame_length and set_gain
 * write them: 0x0340, 0x0202, then 0x0204.
 */
#define JN1_HS_LINE_NS          7093u
#define JN1_HS_FRAME_LINES      0x125bu
#define JN1_FRAME_LINES_MAX     0xffffu
#define JN1_MARGIN              8u
#define JN1_MIN_SHUTTER         4u
#define JN1_GAIN_UNITY          0x20u
#define JN1_GAIN_MAX            0x800u

struct cam_jn1_ae {
	uint32_t lines, gain, frame_lines;
};

/* A command's a (lines), b (gain), c (frame lines, 0: the shortest that holds the exposure), within the limits. */
static inline struct cam_jn1_ae
cam_jn1_ae_clamp(uint32_t lines, uint32_t gain, uint32_t frame_lines)
{
	struct cam_jn1_ae ae;
	uint32_t want = frame_lines != 0 ? frame_lines : lines > JN1_FRAME_LINES_MAX - JN1_MARGIN ? JN1_FRAME_LINES_MAX :
	    lines + JN1_MARGIN;

	ae.frame_lines = want < JN1_HS_FRAME_LINES ? JN1_HS_FRAME_LINES : want > JN1_FRAME_LINES_MAX ?
	    JN1_FRAME_LINES_MAX : want;
	ae.lines = lines < JN1_MIN_SHUTTER ? JN1_MIN_SHUTTER : lines > ae.frame_lines - JN1_MARGIN ?
	    ae.frame_lines - JN1_MARGIN : lines;
	ae.lines &= ~3u;        /* hs_video bins 4sumA2A2 (:197): whole groups of 4 lines (:726-727) */
	ae.gain = gain < JN1_GAIN_UNITY ? JN1_GAIN_UNITY : gain > JN1_GAIN_MAX ? JN1_GAIN_MAX : gain;
	return ae;
}
#endif
