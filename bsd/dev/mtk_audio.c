/*
 * The realme 8i's speaker and vibration motor, behind the audio plug-in's /dev nodes (bsd/dev/mapple_audio.c).
 *
 * Speaker: AFE memif DL1 -> ADDA DL (osfmk/arm64/mt6781_afe.c) -> the MT6366 codec's line-out (left, from DAC R) ->
 * an analog amplifier on GPIO164: an SIA8109 (one-wire, mode 6) or an AW87319 (I2C3 0x58). Which one this phone has
 * comes from Android (PA_FITTED), and the run checks it.
 * Facts from the realme kernel (mt6358.c, mt6781-mt6366.c, sia81xx.c) and the AW87319 datasheet. Android's levels
 * are the ceiling, and the writes enforce it: MTKPwrap::writeAudio (codec, VIBR), mt6781_afe.c (clocks, AFE),
 * pa_write() here (the amplifier). The samples go through the speaker guard (bsd/dev/speaker_guard.c) last.
 *
 * Boot-arg mp_audio_steps (default 0), each with the ones before it:
 *   0  status, read only: the codec's rails and IDs, the AFE's clocks and pins, the amplifier's pin, the motor's rail
 *   1  clocks, AFE, ADDA DL and the codec's supplies and digital path up; held mp_audio_secs, then all down
 *   2  the codec's line-out up and a 1 kHz tone through DL1, the amplifier off; held, then down
 *   3  the amplifier checked and on, the tone through the guard; held, then down
 *   4  iOS plays: /dev/mapple-audio through the guard; the amplifier on while there is sound, off after 3 s without
 *   5  the mic too: AIN0 through the codec's UL and VUL12 to /dev/mapple-mic, up only while that is open
 * Steps 3 and 4 are refused (taken as 2) while PA_FITTED is not set, and for an AW87319 while AW_ANDROID is not.
 * mp_audio_below (default 160 = 20 dB, at most 90 dB) how far under Android's level the speaker stays (Darwin's volume
 * is under that); mp_audio_gain (default 0, at most 12 dB) the guard's gain; mp_audio_secs (default 5) for steps 1-3.
 *
 * Boot-arg mp_audio_rcv (default 2), bits: 1 first, the tone 5 s on the earpiece (the codec's handset driver from DAC L,
 * no amplifier) at RCV_FIRST, 10 dB under Android's handset gain; the speaker's steps after it. 2 with step 4, iOS's
 * earpiece route: what the plug-in says plays on the earpiece (MAPPLE_AUDIO_SET_ROUTE) does, at RCV_FIRST, Darwin's
 * volume in the samples; without it, it plays on the speaker.
 *
 * Boot-arg mp_audio_call (default 0), bits: 1 lets mtk_audio_call_start() bring up a call's voice path, the modem's
 * PCM 2 through the AFE to the earpiece or the speaker and back from the mic, no CPU in it; 2 a self-test 90 s after
 * iOS's audio starts: the path's every change twice, first with PCM 2 itself left off, then on, no modem speech; 4 the
 * peaks of the mic and of what the modem sends logged once a second while the path is up; 8 the earpiece at Android's
 * handset gain while a call has it (else 10 dB under); 16 lets a call ask for Android's settings of the AFE's output
 * ports (mtk_audio_call_ports()).
 * Needs mp_audio_steps 4 or 5: this thread owns the hardware, and while a call has it DL1, the mic and the amplifier's
 * idle switching wait; after the call they come back as they were.
 *
 * Boot-arg mp_vib_steps (default 0): 0 status; 1 one 100 ms buzz at Android's VIBR voltage;
 * 2 /dev/mapple-haptic runs the motor while iOS's haptic waveform is loud enough: at least mp_vib_ms (default 80; at
 * Android's 30 ms vib_timer the motor barely spins up and iOS's taps were faint) once the waveform peaks above
 * mp_vib_floor (default 256 of 32768),
 * at most 1 s at a time, then 1 s off. Only Android's full-strength VIBR code (VIBR_VOSEL, MTKPwrap's whitelist).
 */
#if defined(ARM64_BOARD_CONFIG_MT6781)
#include <stdbool.h>
#include <stdint.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_time.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <sys/systm.h>
#include <sys/mapple_audio.h>
#include "mtk_audio_level.h"

extern kern_return_t thread_terminate(thread_t thread);
void mtk_audio_start(void);                                                            /* MTKPwrap::start */
extern void mtk_torch_start(void);                                                     /* bsd/dev/mtk_torch.c */
extern int mtk_pwrap_read(uint32_t addr, uint32_t *value);                             /* MTKPwrap.cpp */
extern int mtk_pwrap_write_audio(uint32_t addr, uint32_t mask, uint32_t value);
extern int mapple_gpio_set(uint32_t pin, int high);                                    /* MTKIO.cpp */
extern int mapple_i2c_xfer_bus(uint32_t bus, uint8_t addr, const uint8_t *wbuf, uint32_t wlen, uint8_t *rbuf, uint32_t rlen);
extern void mt6781_afe_status(void);                                                   /* osfmk/arm64/mt6781_afe.c */
extern void mt6781_gpio_pin(uint32_t pin, uint32_t *mode, bool *output, bool *high);
extern bool mt6781_afe_up(void);
extern bool mt6781_afe_dl1_start(volatile uint32_t **ring, uint32_t *bytes);
extern uint32_t mt6781_afe_dl1_position(void);
extern void mt6781_afe_dl1_stop(void);
extern bool mt6781_afe_ul_start(volatile uint32_t **ring, uint32_t *bytes);
extern uint32_t mt6781_afe_ul_position(void);
extern void mt6781_afe_ul_stop(void);
extern bool mt6781_afe_call_start(uint32_t rate, bool enable, bool wide, bool second_mic);
extern void mt6781_afe_call_mute(bool mute);
extern bool mt6781_afe_call_meter_start(uint32_t rate);
extern void mt6781_afe_call_meter(uint32_t peak[3], uint32_t frames[2]);
extern void mt6781_afe_call_links(const char *when, uint32_t ms);
extern void mt6781_afe_call_stop(void);
extern void mt6781_afe_down(void);
bool mtk_audio_call_start(bool speaker, uint32_t rate_hz);
bool mtk_audio_call_ports(bool wide, bool second_mic);
void mtk_audio_call_mute(bool mute);
void mtk_audio_call_stop(void);
uint32_t mtk_audio_call_state(void);
bool mtk_audio_call_peaks(uint32_t *mic, uint32_t *modem);

#define PA_PIN          164
#define PA_BUS          3
#define AW87319         0x58
#define SIA8109         0x28
#define SIA_MODE        6               /* the phone's owi_mode: the only one sent */
#define VIBR_VOSEL      9               /* 2.8 V: Android's VIBR_ANA_CON0 [11:8] at full strength (its vmax_max), as in
                                         * MTKPwrap.cpp's whitelist */

static uint32_t steps, vib_steps, vib_ms = 80, vib_floor = 256, below_base = 160, gain, secs = 5, rcv = 2;

static void
ms(uint32_t n)
{
	delay_for_interval(n, NSEC_PER_MSEC);
}

static uint32_t
pmic(uint32_t addr)
{
	uint32_t v = 0;

	(void)mtk_pwrap_read(addr, &v);
	return v;
}

/* A codec write; after the first failure the rest of a bring-up is skipped (failed stays set until checked). */
static bool failed;

static void
cw(uint32_t addr, uint32_t mask, uint32_t value)
{
	if (!failed && mtk_pwrap_write_audio(addr, mask, value) != 0) {
		failed = true;
		printf("audio: codec write %#06x mask %#x <- %#x FAILED: the rest is not done\n", addr, mask, value);
	}
}

/* A write of a power-down: always tried. */
static void
cwd(uint32_t addr, uint32_t mask, uint32_t value)
{
	(void)mtk_pwrap_write_audio(addr, mask, value);
}

/* ---- status ---- */

static void
status(void)
{
	uint32_t mode;
	bool out, high;

	printf("audio: pmic hwcid %04x swcid %04x; VAUD28 %s, VA12 %s; codec ids top %04x dig %04x enc %04x dec %04x zcd %04x\n",
	    pmic(0x0008), pmic(0x000a), pmic(0x1ad2) & 0x8000 ? "on" : "OFF", pmic(0x1aaa) & 0x8000 ? "on" : "OFF", pmic(0x2200),
	    pmic(0x2280), pmic(0x2380), pmic(0x2400), pmic(0x2480));
	printf("audio: codec ckpdn %04x top %04x afe %04x lo %04x dac %04x zcd gain %04x dcxo_cw14 %04x\n", pmic(0x220c),
	    pmic(0x2292), pmic(0x2288), pmic(0x2416), pmic(0x2408), pmic(0x248a), pmic(0x07ac));
	printf("audio: vibr en %04x op %04x status %04x vosel %u\n", pmic(0x1d08), pmic(0x1d0a), pmic(0x1d16), (pmic(0x1e44) >> 8) & 0xf);
	mt6781_gpio_pin(PA_PIN, &mode, &out, &high);
	printf("audio: amplifier pin %u: mode %u (0 = GPIO), %s, %s\n", PA_PIN, mode, out ? "output" : "input", high ? "high" : "low");
	mt6781_afe_status();
}

/* ---- the codec (mt6358.c's order) ---- */

static uint32_t dcxo_audio;     /* DCXO_CW14 bit 13 as found: put back at the end (the clock buffer driver's register) */

static void
lol_gain(uint32_t code)
{
	cw(0x248a, 0x001f, code);
	cw(0x248a, 0x0f80, code << 7);
}

/* Supplies, clocks and the digital path from the AFE (DAPM supplies, AIF_RX). */
static bool
codec_up(void)
{
	if (!(pmic(0x1ad2) & 0x8000) || !(pmic(0x1aaa) & 0x8000)) {
		printf("audio: codec: VAUD28 or VA12 is off: not started\n");
		return false;
	}
	failed = false;
	dcxo_audio = pmic(0x07ac) & 0x2000;
	cw(0x07ac, 0x2000, 0x2000);
	cw(0x2416, 0x0100, 0x0100);
	cw(0x2422, 0x0010, 0);
	cw(0x2394, 0x0002, 0);
	cw(0x2394, 0x0001, 0x0001);
	cw(0x220c, 0x0064, 0);
	cw(0x220c, 0x0002, 0);
	delay_for_interval(250, NSEC_PER_USEC);
	cw(0x2292, 0x0044, 0);
	cw(0x2292, 0x0080, 0);
	delay_for_interval(250, NSEC_PER_USEC);
	cw(0x2288, 0x0001, 0x0001);
	cw(0x00d8, 0x0fff, 0x0249);
	cw(0x0030, 0x0ff0, 0x0ff0);
	cw(0x229a, 0x000f, 0x0006);
	cw(0x2296, 0xffff, 0xcba1);
	cw(0x229a, 0x000f, 0x0003);
	cw(0x229a, 0x000f, 0x000b);
	cw(0x228a, 0x0001, 0x0001);
	printf("audio: codec: supplies and digital path %s\n", failed ? "FAILED" : "up");
	return !failed;
}

static void
codec_down(void)
{
	cwd(0x228a, 0x0001, 0);
	cwd(0x229a, 0x000f, 0);
	cwd(0x2296, 0xffff, 0xcba0);
	cwd(0x00d8, 0x01f8, 0);
	cwd(0x0088, 0x0f00, 0);
	cwd(0x0030, 0x0ff0, 0);
	cwd(0x2288, 0x0001, 0);
	delay_for_interval(250, NSEC_PER_USEC);
	cwd(0x2292, 0x0080, 0x0080);
	cwd(0x2292, 0x0044, 0x0044);
	delay_for_interval(250, NSEC_PER_USEC);
	cwd(0x220c, 0x0002, 0x0002);
	cwd(0x220c, 0x0064, 0x0064);
	cwd(0x2394, 0x0001, 0);
	cwd(0x2422, 0x0010, 0x0010);
	cwd(0x07ac, 0x2000, dcxo_audio);
	cwd(0x2416, 0x0100, 0);
	printf("audio: codec: down\n");
}

/* The line-out (mt_lo_event): charge pump, LDOs, zero-cross detector, at -10 dB, then to `code', DAC R into it. */
static bool
lineout_up(uint32_t code)
{
	failed = false;
	cw(0x240c, 0xffff, 0x4000);
	cw(0x223c, 0x0001, 0x0001);
	cw(0x223e, 0x003f, 0x002c);
	cw(0x223a, 0x0001, 0x0001);
	cw(0x2242, 0x0003, 0x0003);
	cw(0x2240, 0x0001, 0);
	delay_for_interval(250, NSEC_PER_USEC);
	cw(0x2424, 0x1055, 0x1055);
	cw(0x2426, 0x0001, 0x0001);
	delay_for_interval(100, NSEC_PER_USEC);
	cw(0x241e, 0x0007, 0);
	cw(0x2488, 0x07ff, 0x000b);         /* ZCD_CON0 as Android has it while it plays */
	cw(0x2416, 0x0010, 0x0010);
	lol_gain(LOL_QUIETEST);
	cw(0x2420, 0xffff, 0x0055);
	cw(0x241e, 0xff80, 0x4900);
	cw(0x2416, 0x0100, 0x0100);
	cw(0x241a, 0xff01, 0);
	cw(0x241c, 0xffff, 0);
	cw(0x2416, 0x0002, 0x0002);
	cw(0x2416, 0x0001, 0x0001);
	lol_gain(code);
	cw(0x2422, 0x0001, 0x0001);
	cw(0x2408, 0x0006, 0x0006);
	cw(0x241a, 0xff01, 0x0001);
	cw(0x2416, 0x000c, 0x0004);
	printf("audio: codec: line-out %s, gain code %u (%d dB)\n", failed ? "FAILED" : "up", code, 8 - (int)code);
	return !failed;
}

static void
lineout_down(void)
{
	cwd(0x2416, 0x000c, 0);
	cwd(0x2408, 0x0006, 0);
	cwd(0x2422, 0x0001, 0);
	cwd(0x248a, 0x001f, LOL_MUTE);
	cwd(0x248a, 0x0f80, LOL_MUTE << 7);
	cwd(0x2416, 0x0001, 0);
	cwd(0x2416, 0x0002, 0);
	cwd(0x241a, 0xff00, 0);
	cwd(0x241a, 0xff00, 0x0200);
	cwd(0x2420, 0x0100, 0x0100);
	cwd(0x241e, 0x0007, 0x0004);
	cwd(0x2488, 0x07ff, 0);
	cwd(0x2426, 0x0001, 0);
	cwd(0x2424, 0x1055, 0);
	cwd(0x2240, 0x0001, 0x0001);
	printf("audio: codec: line-out down\n");
}

/* The earpiece (mt_rcv_event): the line-out's supplies, the handset driver from DAC L, at gain `code'. */
#define RCV_ANDROID     0x01            /* ZCD_CON3: Android's handset gain at full call volume (+7 dB) */
#define RCV_FIRST       0x0b            /* -3 dB: 10 dB under it */

static bool
receiver_up(uint32_t code)
{
	failed = false;
	cw(0x2296, 0xffff, 0xcfa1);
	cw(0x240c, 0xffff, 0x4000);
	cw(0x223c, 0x0001, 0x0001);
	cw(0x223e, 0x003f, 0x002c);
	cw(0x223a, 0x0001, 0x0001);
	cw(0x2242, 0x0003, 0x0003);
	cw(0x2240, 0x0001, 0);
	delay_for_interval(250, NSEC_PER_USEC);
	cw(0x2424, 0x1055, 0x1055);
	cw(0x2426, 0x0001, 0x0001);
	delay_for_interval(100, NSEC_PER_USEC);
	cw(0x241e, 0x0007, 0x0002);
	cw(0x2488, 0x07ff, 0x000b);
	cw(0x2414, 0x00ff, 0x0010);
	cw(0x2420, 0xffff, 0x0055);
	cw(0x241e, 0xff80, 0x4900);
	cw(0x2414, 0x00ff, 0x0090);
	cw(0x241a, 0xff01, 0);
	cw(0x241c, 0xffff, 0);
	cw(0x2414, 0x00ff, 0x0092);
	cw(0x2414, 0x00ff, 0x0093);
	cw(0x248e, 0x001f, code);
	cw(0x2422, 0x0001, 0x0001);
	cw(0x2408, 0x0009, 0x0009);
	cw(0x241a, 0xff01, 0x0001);
	cw(0x2414, 0x00ff, 0x009b);
	printf("audio: codec: earpiece %s, gain code %u (%d dB; Android %d dB)\n", failed ? "FAILED" : "up", code,
	    8 - (int)code, 8 - RCV_ANDROID);
	return !failed;
}

static void
receiver_down(void)
{
	cwd(0x2414, 0x000c, 0);
	cwd(0x2408, 0x0009, 0);
	cwd(0x2422, 0x0001, 0);
	cwd(0x248e, 0x001f, 0x1f);
	cwd(0x2414, 0x0001, 0);
	cwd(0x2414, 0x0002, 0);
	cwd(0x241a, 0xff00, 0);
	cwd(0x241a, 0xff00, 0x0200);
	cwd(0x2420, 0x0100, 0x0100);
	cwd(0x241e, 0x0007, 0x0004);
	cwd(0x2488, 0x07ff, 0);
	cwd(0x2426, 0x0001, 0);
	cwd(0x2424, 0x1055, 0);
	cwd(0x2240, 0x0001, 0x0001);
	cwd(0x2296, 0xffff, 0xcba1);
	printf("audio: codec: earpiece down\n");
}

/* ---- the amplifier ---- */

enum { PA_NONE, PA_AW87319, PA_SIA8109 };
#define PA_FITTED       PA_AW87319      /* Android drives only the AW87319 (mt6781-mt6366.c); its ID is read before any write */
static int pa_kind;
static bool pa_on;
static bool sia_i2c;            /* the SIA8109 answers on I2C (0x41 reads 0x09): Android's registers are written */

/*
 * AW87319: registers 0x01-0x09 as Android sets them for the speaker (its aw87319_spk.bin: the ID, then 0x01-0x09), the
 * only values written, in this order, SYSCTRL (0x01) last; switched off as Android does: SYSCTRL 0, then the pin low.
 */
#define AW_ANDROID      1
#define AW_UNLOCK       0x64            /* Android writes 0x2c here before it reads the ID and before its registers; */
#define AW_UNLOCK_VALUE 0x2c            /* not read back, as Android doesn't (nor SYSCTRL 0: it reads 0x01 after it) */
static const uint8_t aw_android[10] = { 0x9b, 0x07, 0x28, 0x05, 0x04, 0x09, 0x05, 0x52, 0xa8, 0x03 };

/* SIA8109: Android's register values (sia8109_regs.c), the only ones written; 0x02 = 0xcc is its boost, 8.5 V. */
static const uint8_t sia_regs[14] = { 0x07, 0x80, 0xcc, 0x19, 0x26, 0x0a, 0x02, 0x28, 0x05, 0x8a, 0x00, 0x00, 0x00, 0x00 };

static bool
pa_read(uint8_t addr, uint8_t reg, uint8_t *value)
{
	return mapple_i2c_xfer_bus(PA_BUS, addr, &reg, 1, value, 1) == 0;
}

static bool
pa_write(uint8_t addr, uint8_t reg, uint8_t value)
{
	uint8_t w[2] = { reg, value }, now = 0;
	bool allowed = false;

	if (addr == AW87319) {
		allowed = AW_ANDROID && ((reg == AW_UNLOCK && value == AW_UNLOCK_VALUE) || (reg >= 0x01 && reg <= 0x09 &&
		    (value == aw_android[reg] || (reg == 0x01 && (value == (aw_android[0x01] & ~0x04) || value == 0)))));
	} else if (addr == SIA8109) {
		allowed = reg < sizeof(sia_regs) && value == sia_regs[reg];
	}
	if (!allowed) {
		printf("audio: amplifier: refused write %#x reg %#x <- %#x\n", addr, reg, value);
		return false;
	}
	if (mapple_i2c_xfer_bus(PA_BUS, addr, w, 2, NULL, 0) != 0 ||
	    (!(addr == AW87319 && (reg == AW_UNLOCK || (reg == 0x01 && value == 0))) &&
	    (!pa_read(addr, reg, &now) || now != value))) {
		printf("audio: amplifier: %#x reg %#x <- %#x FAILED (reads %#x)\n", addr, reg, value, now);
		return false;
	}
	return true;
}

static bool
pin(int high)
{
	return mapple_gpio_set(PA_PIN, high) == 0;
}

/*
 * SIA8109 one-wire: the pin low 1 ms, then `mode' rising edges 1 us apart (sia81xx.c), the last one held high for as
 * long as it plays. Sent with interrupts off; a phase longer than 10 us (the chip's limit) and it is sent again.
 */
static bool
sia_mode(unsigned mode)
{
	uint64_t us, t, last, worst;

	nanoseconds_to_absolutetime(NSEC_PER_USEC, &us);
	for (int attempt = 0; attempt < 10; attempt++) {
		boolean_t was;

		if (!pin(0)) {
			return false;
		}
		ms(1);
		was = ml_set_interrupts_enabled(FALSE);
		worst = 0;
		last = mach_absolute_time();
		for (unsigned edge = 0; edge < 2 * mode - 1; edge++) {
			(void)pin(!(edge & 1));
			t = mach_absolute_time();
			worst = t - last > worst ? t - last : worst;
			last = t;
			if (edge < 2 * mode - 2) {
				while (mach_absolute_time() < last + us) {
				}
			}
		}
		ml_set_interrupts_enabled(was);
		if (worst <= 10 * us) {
			return true;
		}
		printf("audio: amplifier: one-wire phase of %llu ticks (over 10 us): sent again\n", worst);
	}
	(void)pin(0);
	return false;
}

/* The AW87319's ID as Android reads it: 0x64 <- 0x2c, then 0x00, up to 5 tries 2 ms apart; values logged on a miss. */
static bool
aw_id(uint8_t *last)
{
	char seen[5 * 5 + 1] = "";

	for (int i = 0; i < 5; i++) {
		bool ok = pa_write(AW87319, AW_UNLOCK, AW_UNLOCK_VALUE) && pa_read(AW87319, 0x00, last);

		if (ok && *last == 0x9b) {
			if (i > 0) {
				printf("audio: amplifier: AW87319 id 0x9b at try %d (before:%s)\n", i + 1, seen);
			}
			return true;
		}
		snprintf(seen + strlen(seen), sizeof(seen) - strlen(seen), ok ? " %02x" : " --", *last);
		ms(2);
	}
	printf("audio: amplifier: AW87319 id reads:%s\n", seen);
	return false;
}

/* Which amplifier: with its pin high, the AW87319 answers 0x9b at 0x58; an SIA8109 may answer 0x09 at 0x28 (0x41). */
static bool
pa_detect(void)
{
	uint32_t mode;
	bool out, high;
	uint8_t aw = 0, sia = 0;

	mt6781_gpio_pin(PA_PIN, &mode, &out, &high);
	if (mode != 0) {
		printf("audio: amplifier: pin %u is in mode %u, not GPIO: left alone\n", PA_PIN, mode);
		return false;
	}
	for (int i = 0; i < 40 && !pin(0); i++) {
		ms(250);
	}
	ms(2);
	if (!pin(1)) {
		printf("audio: amplifier: pin %u cannot be driven (the device tree's output-pins)\n", PA_PIN);
		return false;
	}
	ms(2);
	{
		uint8_t reg = 0;
		int i;

		for (i = 0; i < 40 && mapple_i2c_xfer_bus(PA_BUS, AW87319, &reg, 1, &aw, 1) == -1; i++) {
			ms(250);
		}
		if (i == 40) {
			(void)pin(0);
			printf("audio: amplifier: no I2C3 driver (the device tree's i2c3): not started\n");
			return false;
		}
	}
	if (aw_id(&aw)) {
		pa_kind = PA_AW87319;
	} else {
		pa_kind = PA_SIA8109;
		sia_i2c = pa_read(SIA8109, 0x41, &sia) && sia == 0x09;
	}
	(void)pin(0);
	ms(2);
	printf("audio: amplifier: %s (AW87319 id %#x, SIA8109 id %#x)\n", pa_kind == PA_AW87319 ? "AW87319" :
	    sia_i2c ? "SIA8109, on I2C too" : "taken for an SIA8109 on one-wire only", aw, sia);
	if (pa_kind != PA_FITTED) {
		printf("audio: amplifier: not the one Android has (PA_FITTED): left off\n");
		pa_kind = PA_NONE;
		return false;
	}
	return true;
}

/* Off: whatever the I2C says, the pin goes low (shutdown for both); on stays true until the pin is known low. */
static void
pa_off(void)
{
	if (pa_kind == PA_AW87319) {
		(void)pa_write(AW87319, 0x01, 0);
	}
	if (pin(0)) {
		pa_on = false;
	} else {
		printf("audio: amplifier: its pin could NOT be set low\n");
	}
	ms(2);
	speaker_guard_attenuation(SPEAKER_GUARD_SILENT);
}

static void pa_wait(uint32_t n);

/* On, after the line-out (Android: the amplifier last, off first). */
static bool
pa_start(void)
{
	bool ok = true;

	if (pa_kind == PA_AW87319) {
		uint8_t id = 0;

		ok = pin(0);
		pa_wait(2);
		ok = ok && pin(1);
		pa_wait(2);
		ok = ok && aw_id(&id) && pa_write(AW87319, 0x01, aw_android[0x01] & ~0x04);
		for (uint8_t r = 0x02; ok && r <= 0x09; r++) {
			ok = pa_write(AW87319, r, aw_android[r]);
		}
		ok = ok && pa_write(AW87319, 0x01, aw_android[0x01]);
		pa_wait(40);
	} else if (pa_kind == PA_SIA8109) {
		ok = sia_mode(SIA_MODE);
		pa_wait(45);
		for (uint8_t r = 0; ok && sia_i2c && r < sizeof(sia_regs); r++) {
			ok = pa_write(SIA8109, r, sia_regs[r]);
		}
	} else {
		ok = false;
	}
	pa_on = true;           /* (until pa_off() has its pin low) */
	if (!ok) {
		printf("audio: amplifier: did NOT start: off again\n");
		pa_off();
	}
	return ok;
}

/* ---- the feeder: frames into DL1's ring ahead of the hardware, through the volume and the guard ---- */

#define RING_FRAMES     8192
#define AHEAD           8192    /* bytes kept queued in DL1's ring: 43 ms */
#define CHUNK           512

static int16_t ring[2 * RING_FRAMES];
static uint32_t ring_head, ring_tail;   /* frames; head: the sink's, tail: the feeder's */
static volatile uint32_t *dl;
static uint32_t dl_bytes, dl_write, underruns;
static uint64_t last_sound, last_feed, gap_max;
static bool fed_tone, primed;   /* what the amplifier's waits feed; DL1's write position set from its own once */

/* /dev/mapple-audio's sink (the writer's thread, must not wait): into the ring, what fits. */
static uint32_t
sink(const int16_t *frames, uint32_t count)
{
	uint32_t head = ring_head, room = RING_FRAMES - (head - __atomic_load_n(&ring_tail, __ATOMIC_ACQUIRE));
	uint32_t n = count < room ? count : room;

	for (uint32_t i = 0; i < n; i++) {
		uint32_t at = (head + i) % RING_FRAMES;

		ring[2 * at] = frames[2 * i];
		ring[2 * at + 1] = frames[2 * i + 1];
	}
	__atomic_store_n(&ring_head, head + n, __ATOMIC_RELEASE);
	return n;
}

static const int16_t sine[48] = {       /* 1 kHz at 48 kHz, 6 dB under full scale */
	0, 2139, 4240, 6270, 8192, 9974, 11585, 12998, 14189, 15137, 15826, 16244, 16384, 16244, 15826, 15137,
	14189, 12998, 11585, 9974, 8192, 6270, 4240, 2139, 0, -2139, -4240, -6270, -8192, -9974, -11585, -12998,
	-14189, -15137, -15826, -16244, -16384, -16244, -15826, -15137, -14189, -12998, -11585, -9974, -8192, -6270, -4240, -2139,
};
static uint32_t sine_at;

/* `n' frames from the tone or from iOS (silence where there is none); true if any is not silence */
static bool
take(int16_t *frames, uint32_t n, bool tone)
{
	bool sound = false;

	if (tone) {
		for (uint32_t i = 0; i < n; i++, sine_at = (sine_at + 1) % 48) {
			frames[2 * i] = frames[2 * i + 1] = sine[sine_at];
		}
		return true;
	}
	uint32_t tail = ring_tail, have = __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE) - tail, got = have < n ? have : n;

	for (uint32_t i = 0; i < got; i++) {
		uint32_t at = (tail + i) % RING_FRAMES;

		frames[2 * i] = ring[2 * at];
		frames[2 * i + 1] = ring[2 * at + 1];
		sound |= frames[2 * i] != 0 || frames[2 * i + 1] != 0;
	}
	__atomic_store_n(&ring_tail, tail + got, __ATOMIC_RELEASE);
	for (uint32_t i = 2 * got; i < 2 * n; i++) {
		frames[i] = 0;
	}
	return sound;
}

static uint32_t lol_now = LOL_QUIETEST;
static bool on_receiver;        /* iOS plays on the earpiece: the line-out and the amplifier are down */

/* One round: DL1's ring topped up to AHEAD bytes; the volume set where it changed. */
static void
feed(bool tone)
{
	static int16_t frames[2 * CHUNK];
	uint32_t pos = mt6781_afe_dl1_position(), queued = (dl_write - pos + dl_bytes) % dl_bytes, darwin = 0, gen;
	bool muted = false;
	uint64_t factor;
	int32_t digital;

	uint64_t now = mach_absolute_time();

	if (last_feed != 0 && now - last_feed > gap_max) {
		gap_max = now - last_feed;
	}
	last_feed = now;
	if (!primed) {
		dl_write = (pos + 1024) % dl_bytes;
		queued = 1024;
		primed = true;
	} else if (queued > AHEAD + 4096) {    /* the hardware has passed what was written */
		underruns++;
		dl_write = (pos + 1024) % dl_bytes;
		queued = 1024;
	}
	(void)mapple_audio_volume(&darwin, &muted, &gen);
	uint32_t below = below_base + (tone ? 0 : darwin), code = mtk_audio_lol_code(below);
	if (code != lol_now && !on_receiver) {
		if (mtk_pwrap_write_audio(0x248a, 0x001f, code) == 0) {      /* LOL: the speaker's */
			lol_now = code;
		}
		(void)mtk_pwrap_write_audio(0x248a, 0x0f80, code << 7);
	}
	digital = (int32_t)below - (int32_t)(lol_now - LOL_ANDROID) * 8;   /* (the line-out as it is, if a change failed) */
	factor = on_receiver ? (uint64_t)1 << 30 : speaker_guard_amplitude(digital > 0 ? (uint32_t)digital : 0);
	if (pa_on) {
		speaker_guard_attenuation((lol_now - LOL_ANDROID) * 8);
	}
	for (uint32_t left = (AHEAD - queued) / 4; left > 0;) {
		uint32_t n = left < CHUNK ? left : CHUNK;

		if (take(frames, n, tone) && !muted) {
			last_sound = mach_absolute_time();
		}
		for (uint32_t i = 0; i < 2 * n; i++) {
			frames[i] = muted ? 0 : (int16_t)((int64_t)frames[i] * (int64_t)factor >> 30);
		}
		if (!on_receiver) {
			speaker_guard_process(frames, n);
		}
		for (uint32_t i = 0; i < n; i++) {
			dl[dl_write / 4] = (uint16_t)frames[2 * i] | (uint32_t)(uint16_t)frames[2 * i + 1] << 16;
			dl_write = (dl_write + 4) % dl_bytes;
		}
		left -= n;
	}
}

/* a Q30 amplitude gain in dB, "-3.5" */
static const char *
db(uint64_t g, char *text)
{
	int t = speaker_guard_decibels(g * g >> 30);

	snprintf(text, 8, "%s%d.%d", t < 0 ? "-" : "", (t < 0 ? -t : t) / 10, (t < 0 ? -t : t) % 10);
	return text;
}

static void
report(const char *when)
{
	struct speaker_guard_report r;
	char a[8], b[8];

	uint64_t gap_ns;

	speaker_guard_take_report(&r);
	absolutetime_to_nanoseconds(gap_max, &gap_ns);
	gap_max = 0;
	printf("audio: %s: DL1 at %u, %u underruns, longest refill gap %llu ms; guard: peak in %u out %u, gain %s dB (least %s), "
	    "%u frames limited\n", when, mt6781_afe_dl1_position(), underruns, gap_ns / NSEC_PER_MSEC, r.peak_in, r.peak_out,
	    db(r.gain, a), db(r.least_gain, b), r.limited_frames);
}

/* ---- the mic ---- */

#define PGA_ANDROID     2               /* the mic's PGA while Android records (AUDENC_ANA_CON0/1 [10:8]): 12 dB */
#define MICBIAS_VREF    2               /* mic bias 0 at 1.9 V, Android's (AUDENC_ANA_CON9 [6:4]) */
#define MIC_FRAMES      8192            /* 170 ms between VUL12 and /dev/mapple-mic */

static volatile uint32_t *ul;
static uint32_t ul_bytes, ul_read, mic_peak, mic_overruns;
static int16_t mic_ring[MIC_FRAMES];
static uint32_t mic_head, mic_tail;     /* samples; head: the poller's, tail: the reader's */
static bool mic_on, mic_failed;
static uint64_t mic_second;

/* The mic (AIN0 into ADC L and R, mic bias 0) up: mt6358.c's DAPM order, the values Android has while it records. */
static bool
mic_codec_up(void)
{
	uint32_t rc;

	failed = false;
	if (pmic(0x003c) != 0x8888) {
		cw(0x003c, 0xffff, 0x8888);
	}
	cw(0x2422, 0x0020, 0x0020);
	cw(0x238e, 0xffff, 0);
	cw(0x2424, 0x2500, 0x0100);
	cw(0x2424, 0x2500, 0x2500);
	cw(0x2292, 0x0029, 0);
	cw(0x2292, 0x0004, 0);
	cw(0x239a, 0xff00, 0);
	cw(0x239a, 0x0070, MICBIAS_VREF << 4);
	cw(0x239a, 0x0001, 0x0001);
	for (uint32_t r = 0x2388; r <= 0x238a; r += 2) {
		cw(r, 0x0700, PGA_ANDROID << 8);
		cw(r, 0xf8ff, 0);
		cw(r, 0x00c0, 0x0040);
		cw(r, 0x0001, 0x0001);
		ms(1);
		cw(r, 0x6000, 0x4000);
		cw(r, 0x1000, 0x1000);
	}
	ms(1);
	rc = pmic(0x23a0);
	if ((rc & 0x1f) == 0 || (rc & 0x1f) == 0x1f || (rc & 0x1f00) == 0 || (rc & 0x1f00) == 0x1f00) {
		/* the ADCs' RC tune did not settle: their power-up again, as Android does */
		cw(0x2388, 0x1000, 0);
		cw(0x238a, 0x1000, 0);
		cw(0x2388, 0x1000, 0x1000);
		cw(0x238a, 0x1000, 0x1000);
	}
	cw(0x22b4, 0xffff, 0);
	cw(0x22cc, 0xff00, 0x3100);
	cw(0x228c, 0xffff, 0);
	cw(0x228e, 0x0001, 0x0001);
	cw(0x00de, 0x0fff, 0x0249);
	printf("audio: codec: mic %s (PGA 12 dB, mic bias 1.9 V, RC tune %04x)\n", failed ? "FAILED" : "up", rc);
	return !failed;
}

/* Android's order down; mic bias 0's voltage code stays (its enable is what turns it off). */
static void
mic_codec_down(void)
{
	cwd(0x228e, 0x0001, 0);
	cwd(0x22cc, 0xff00, 0x3000);
	for (uint32_t r = 0x2388; r <= 0x238a; r += 2) {
		cwd(r, 0xf000, 0);
		cwd(r, 0x08fb, 0);
		cwd(r, 0x0004, 0);
	}
	cwd(0x239a, 0x0001, 0);
	cwd(0x00de, 0x0fff, 0);
	cwd(0x0088, 0xf000, 0);
	cwd(0x2424, 0x2500, 0x0100);
	cwd(0x2424, 0x2500, 0);
	cwd(0x238e, 0xffff, 0);
	cwd(0x2422, 0x0020, 0);
	printf("audio: codec: mic down\n");
}

/* /dev/mapple-mic's source (the reader's thread): what the poller has, never waiting. */
static uint32_t
mic_source(int16_t *samples, uint32_t count)
{
	uint32_t tail = mic_tail, have = __atomic_load_n(&mic_head, __ATOMIC_ACQUIRE) - tail, n = have < count ? have : count;

	for (uint32_t i = 0; i < n; i++) {
		samples[i] = mic_ring[(tail + i) % MIC_FRAMES];
	}
	__atomic_store_n(&mic_tail, tail + n, __ATOMIC_RELEASE);
	return n;
}

/* Step 5, each round: the mic up while /dev/mapple-mic is open, down when it closes; VUL12's new frames (left: AIN0) on. */
static void
mic_poll(void)
{
	bool want = mapple_audio_mic_open();
	uint64_t second, now = mach_absolute_time();
	uint32_t pos;

	if (want && !mic_on && !mic_failed) {
		mic_on = mic_codec_up() && mt6781_afe_ul_start(&ul, &ul_bytes);
		if (!mic_on) {
			mt6781_afe_ul_stop();
			mic_codec_down();
			mic_failed = true;
			printf("audio: the mic did not come up: it stays off\n");
			return;
		}
		ul_read = mt6781_afe_ul_position();
		__atomic_store_n(&mic_head, __atomic_load_n(&mic_tail, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);
		mic_overruns = 0;
		mic_second = now;
	} else if (!want && mic_on) {
		mt6781_afe_ul_stop();
		mic_codec_down();
		mic_on = false;
		printf("audio: the mic off: %u samples lost to a full ring\n", mic_overruns);
	}
	if (!mic_on) {
		return;
	}
	for (pos = mt6781_afe_ul_position(); ul_read != pos; ul_read = (ul_read + 4) % ul_bytes) {
		int16_t left = (int16_t)(ul[ul_read / 4] & 0xffff);
		uint32_t head = mic_head, v = left < 0 ? (uint32_t)-left : (uint32_t)left;

		mic_peak = v > mic_peak ? v : mic_peak;
		if (head - __atomic_load_n(&mic_tail, __ATOMIC_ACQUIRE) < MIC_FRAMES) {
			mic_ring[head % MIC_FRAMES] = left;
			__atomic_store_n(&mic_head, head + 1, __ATOMIC_RELEASE);
		} else {
			mic_overruns++;
		}
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	if (now - mic_second >= second) {
		mic_second = now;
		printf("audio: the mic: peak %u of 32768 in the last second\n", mic_peak);
		mic_peak = 0;
	}
}

/* The amplifier's waits, DL1 kept topped up meanwhile: a start takes longer than the 43 ms queued ahead. */
static void
pa_wait(uint32_t n)
{
	for (uint32_t t = 0; t < n; t += 5) {
		if (dl != NULL) {
			feed(fed_tone);
		}
		ms(n - t < 5 ? n - t : 5);
	}
}

/* ---- the steps ---- */

/* The earpiece (the amplifier and the line-out down first) or the line-out at lol_now (the earpiece down first). */
static bool
route_set(bool receiver)
{
	if (receiver) {
		if (pa_on) {
			pa_off();
		}
		lineout_down();
		on_receiver = receiver_up(RCV_FIRST);
		printf("audio: earpiece: pmic 0x2414 %04x 0x248e %04x 0x2408 %04x 0x2416 %04x (Android: 009b, 0001, xxx9, 0010)\n",
		    pmic(0x2414), pmic(0x248e), pmic(0x2408), pmic(0x2416));
		return on_receiver;
	}
	receiver_down();
	on_receiver = false;
	return lineout_up(lol_now);
}

/*
 * iOS's earpiece route: speaker and earpiece are exclusive (Android's LOL and RCV muxes), so the amplifier and the
 * line-out go down before the earpiece comes up, and the earpiece before the line-out (the amplifier then follows the
 * sound as before). An earpiece that does not come up leaves the speaker for the rest of the boot.
 */
static void
route_poll(void)
{
	static bool failed_rcv, said_off;
	bool want = mapple_audio_route() == MAPPLE_AUDIO_ROUTE_RECEIVER;

	if (want && !(rcv & 2)) {
		if (!said_off) {
			said_off = true;
			printf("audio: iOS asks for the earpiece; mp_audio_rcv has no 2: the speaker plays it\n");
		}
		return;
	}
	if (want == on_receiver || (want && failed_rcv)) {
		return;
	}
	if (!route_set(want) && want) {
		failed_rcv = true;
		printf("audio: the earpiece did not come up: the speaker for the rest of this boot\n");
		(void)route_set(false);
	}
	printf("audio: iOS plays on the %s\n", on_receiver ? "earpiece" : "speaker");
}

/* mp_audio_rcv: the tone on the earpiece, everything else down, then all down again for the speaker's steps. */
static void
receiver_test(void)
{
	uint64_t second, end;
	bool afe = mt6781_afe_up(), codec = afe && codec_up(), up;

	if (codec) {
		lineout_down();         /* the line-out can be found on from before: the earpiece wants its mux closed */
	}
	up = codec && receiver_up(RCV_FIRST);
	bool dl1 = up && mt6781_afe_dl1_start(&dl, &dl_bytes);

	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	dl_write = 0;
	printf("audio: earpiece: pmic 0x2414 %04x 0x248e %04x 0x2408 %04x 0x2416 %04x (Android: 009b, 0001, xxx9, 0010)\n",
	    pmic(0x2414), pmic(0x248e), pmic(0x2408), pmic(0x2416));
	for (end = mach_absolute_time() + 5 * second; dl1 && mach_absolute_time() < end; ms(5)) {
		feed(true);
	}
	printf("audio: earpiece: %s\n", dl1 ? "5 s of the tone played" : "not started");
	if (up) {
		receiver_down();
	}
	if (codec) {
		codec_down();
	}
	if (afe) {
		mt6781_afe_down();
	}
}

/* ---- the call ---- */

#define CALL_ROUTE      3u              /* call_want/call_have: 0 none, then the earpiece or the speaker */
#define CALL_EARPIECE   1u
#define CALL_SPEAKER    2u
#define CALL_16K        4u
#define CALL_MUTE       8u
#define CALL_NO_PCM2    16u             /* the self-test's first pass: the routes without PCM 2 itself */
#define CALL_48K        32u
#define CALL_WIDE       64u             /* the AFE's output ports at 24 bits */
#define CALL_MIC2       128u            /* the modem's second channel from the mic's second */
#define CALL_RATE(w)    ((w) & CALL_48K ? 48000u : (w) & CALL_16K ? 16000u : 8000u)
#define CALL_FAILED     (1u << 31)      /* call_have: this want did not come up; the hardware is iOS's again */
static uint32_t call_have;

static bool
call_active(void)
{
	uint32_t h = __atomic_load_n(&call_have, __ATOMIC_ACQUIRE);

	return (h & CALL_ROUTE) != 0 && !(h & CALL_FAILED);
}

/*
 * What a call wants (mtk_audio_call_*, any thread) and what the audio thread has made of it (call_poll, each round).
 * A request only ever changes call_want; the thread converges, so a stop before the thread has seen the start, a
 * second stop, or a route or rate change while up all end where the last request says.
 */
static uint32_t call_arg, call_want;
static uint64_t call_second;
static uint32_t call_peak[3], call_frames[2];
static uint32_t call_top[2];           /* the mic's and the modem's (PCM 2) since the path came up */
static bool call_owner;         /* the audio thread runs its iOS loop: it takes requests */

uint32_t
mtk_audio_call_state(void)
{
	return __atomic_load_n(&call_have, __ATOMIC_ACQUIRE);
}

/* false: no meter (bit 4) */
bool
mtk_audio_call_peaks(uint32_t *mic, uint32_t *modem)
{
	*mic = __atomic_load_n(&call_top[0], __ATOMIC_RELAXED);
	*modem = __atomic_load_n(&call_top[1], __ATOMIC_RELAXED);
	return call_arg & 4;
}

static bool
call_post(uint32_t clear, uint32_t set)
{
	uint32_t w = __atomic_load_n(&call_want, __ATOMIC_RELAXED);

	if (!(call_arg & 1) || !__atomic_load_n(&call_owner, __ATOMIC_ACQUIRE)) {
		printf("audio: call request refused (mp_audio_call bit 1 %s, the audio thread's iOS loop %s)\n",
		    call_arg & 1 ? "set" : "unset", call_owner ? "runs" : "not running: mp_audio_steps 4 or 5");
		return false;
	}
	while (!__atomic_compare_exchange_n(&call_want, &w, (w & ~clear) | set, false, __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
	}
	return true;
}

/* The earpiece (speaker false) or the speaker, and the mic, on the modem's speech at 8000, 16000 or 48000 Hz. */
bool
mtk_audio_call_start(bool speaker, uint32_t rate_hz)
{
	if (rate_hz != 8000 && rate_hz != 16000 && rate_hz != 48000) {
		return false;
	}
	return call_post(CALL_ROUTE | CALL_16K | CALL_48K, (speaker ? CALL_SPEAKER : CALL_EARPIECE) |
	    (rate_hz == 48000 ? CALL_48K : rate_hz == 16000 ? CALL_16K : 0));
}

void
mtk_audio_call_mute(bool mute)
{
	(void)call_post(CALL_MUTE, mute ? CALL_MUTE : 0);
}

/* For the next start, or the path as it is restarted: Android's port widths, its second channel. Needs mp_audio_call bit 16. */
bool
mtk_audio_call_ports(bool wide, bool second_mic)
{
	if ((wide || second_mic) && !(call_arg & 16)) {
		return false;
	}
	return call_post(CALL_WIDE | CALL_MIC2, (wide ? CALL_WIDE : 0) | (second_mic ? CALL_MIC2 : 0));
}

void
mtk_audio_call_stop(void)
{
	(void)call_post(CALL_ROUTE, 0);
}

/* mp_audio_call bit 4: the PCM links' registers, at the machine's uptime. */
static void
call_links(const char *when)
{
	uint64_t ns;

	if (call_arg & 4) {
		absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
		mt6781_afe_call_links(when, (uint32_t)(ns / NSEC_PER_MSEC));
	}
}

/* The path down, the mic and the amplifier off; the earpiece or line-out stay for route_poll, DL1 runs again. */
static void
call_down(void)
{
	call_links("before the stop");
	mt6781_afe_call_stop();
	call_links("off");
	mic_codec_down();
	if (on_receiver && (call_arg & 8)) {
		cwd(0x248e, 0x001f, RCV_FIRST);
	}
	if (pa_on) {
		pa_off();
	}
	if (!mt6781_afe_dl1_start(&dl, &dl_bytes)) {
		printf("audio: call: DL1 did NOT start again\n");
	}
	primed = false;
	__atomic_store_n(&ring_tail, __atomic_load_n(&ring_head, __ATOMIC_ACQUIRE), __ATOMIC_RELEASE);   /* what came meanwhile */
	__atomic_store_n(&call_have, 0, __ATOMIC_RELEASE);
	printf("audio: call down: DL1 back, the mic and the amplifier to iOS\n");
}

/* DL1 and the mic stopped, the codec's output switched (the amplifier on for the speaker), the mic, the path. */
static bool
call_up(uint32_t want)
{
	bool speaker = (want & CALL_ROUTE) == CALL_SPEAKER, ok;

	if (mic_on) {
		mt6781_afe_ul_stop();
		mic_codec_down();
		mic_on = false;
	}
	mt6781_afe_dl1_stop();
	dl = NULL;              /* the amplifier's waits feed nothing */
	if (pa_on) {
		pa_off();
	}
	ok = (speaker == !on_receiver) || route_set(!speaker);
	if (ok && speaker) {
		lol_now = mtk_audio_lol_code(below_base);
		failed = false;
		lol_gain(lol_now);
		speaker_guard_attenuation((lol_now - LOL_ANDROID) * 8);
		ok = !failed && pa_start();
	}
	if (ok && !speaker && (call_arg & 8)) {
		failed = false;
		cw(0x248e, 0x001f, RCV_ANDROID);
		ok = !failed;
		printf("audio: call: the earpiece at gain code %u\n", RCV_ANDROID);
	}
	call_links("before the start");
	ok = ok && mic_codec_up() && mt6781_afe_call_start(CALL_RATE(want), !(want & CALL_NO_PCM2), want & CALL_WIDE, want & CALL_MIC2);
	if (ok) {
		mt6781_afe_call_mute(want & CALL_MUTE);
		__atomic_store_n(&call_have, want, __ATOMIC_RELEASE);
		call_links(want & CALL_MUTE ? "up, muted" : "up");
		call_second = mach_absolute_time();
		memset(call_peak, 0, sizeof(call_peak));
		memset(call_frames, 0, sizeof(call_frames));
		memset(call_top, 0, sizeof(call_top));
		if ((call_arg & 4) && !mt6781_afe_call_meter_start(CALL_RATE(want))) {
			printf("audio: call: no peaks: the meter did not start\n");
		}
	}
	printf("audio: call %s on the %s at %u Hz%s%s\n", ok ? "up" : "NOT up", speaker ? "speaker" : "earpiece",
	    CALL_RATE(want), want & CALL_MUTE ? ", muted" : "", want & CALL_NO_PCM2 ? ", PCM 2 left off" : "");
	return ok;
}

/* mp_audio_call bit 4, each round of a call: levels only, never a sample. */
static void
call_meter(void)
{
	uint32_t *peak = call_peak, *frames = call_frames;
	uint64_t second, ns, now = mach_absolute_time();

	mt6781_afe_call_meter(peak, frames);
	call_top[0] = MAX(call_top[0], peak[0]);
	call_top[1] = MAX(call_top[1], peak[1]);
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	if (now - call_second >= second) {
		absolutetime_to_nanoseconds(now - call_second, &ns);
		call_second = now;
		printf("audio: call: the mic's peak %u, the modem's %u on PCM 2, %u on PCM 1, of 32768 (%u and %u frames in %u ms)\n", peak[0],
		    peak[1], peak[2], frames[0], frames[1], (uint32_t)(ns / NSEC_PER_MSEC));
		call_links("running");
		peak[0] = peak[1] = peak[2] = frames[0] = frames[1] = 0;
	}
}

static void
call_poll(void)
{
	uint32_t want = __atomic_load_n(&call_want, __ATOMIC_ACQUIRE), have = call_have;

	if (want == (have & ~CALL_FAILED)) {
		return;
	}
	if (call_active() && (want & ~CALL_MUTE) != (have & ~CALL_MUTE)) {
		call_down();
		have = 0;
	}
	if ((want & CALL_ROUTE) == 0) {
		__atomic_store_n(&call_have, want, __ATOMIC_RELEASE);
	} else if (call_active()) {
		mt6781_afe_call_mute(want & CALL_MUTE);
		__atomic_store_n(&call_have, want, __ATOMIC_RELEASE);
		printf("audio: call %s\n", want & CALL_MUTE ? "muted" : "unmuted");
		call_links(want & CALL_MUTE ? "muted" : "unmuted");
	} else if (!call_up(want)) {
		call_down();
		__atomic_store_n(&call_have, want | CALL_FAILED, __ATOMIC_RELEASE);
	}
}

/* ---- the call's self-test (mp_audio_call bit 2): every change, with what the registers say, no modem speech ---- */

static const uint32_t call_pmic_regs[] = { 0x2414, 0x248e, 0x2408, 0x2416, 0x248a, 0x2296, 0x2388, 0x238a, 0x239a, 0x228e };
/* settings the first earpiece or mic use writes and the power-downs keep, as Android's do: not compared */
static const uint32_t call_pmic_kept[] = { 0x0090, 0, 0, 0, 0, 0, 0x0700, 0x0700, 0x0070, 0 };
static int call_test_failures;

static void
call_snapshot(uint32_t *v)
{
	for (unsigned i = 0; i < sizeof(call_pmic_regs) / sizeof(call_pmic_regs[0]); i++) {
		v[i] = pmic(call_pmic_regs[i]);
	}
}

/* Wait (2 s at most) for the thread to have `want'; the PMIC route registers logged. */
static bool
call_settle(const char *what, uint32_t want)
{
	uint32_t v[sizeof(call_pmic_regs) / sizeof(call_pmic_regs[0])], have = 0;
	bool ok = false;

	for (int i = 0; i < 400 && !ok; i++) {
		ms(5);
		have = mtk_audio_call_state();
		ok = have == want;
	}
	call_snapshot(v);
	printf("audio: call test: %s: %s (have %#x want %#x); rcv %04x/%04x dac %04x lo %04x/%04x hp %04x adc %04x/%04x "
	    "bias %04x ul %04x pa %s\n", what, ok ? "ok" : "FAILED", have, want, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
	    v[8], v[9], pa_on ? "on" : "off");
	call_test_failures += !ok;
	return ok;
}

static void
call_test_thread(__unused void *arg, __unused wait_result_t w)
{
	uint32_t before[sizeof(call_pmic_regs) / sizeof(call_pmic_regs[0])], after[sizeof(before) / sizeof(before[0])];

	while (!__atomic_load_n(&call_owner, __ATOMIC_ACQUIRE)) {
		ms(100);
	}
	ms(90 * 1000);
	printf("audio: call test: start (no modem speech: silence expected on both outputs)\n");
	for (uint32_t pass = 0; pass < 2; pass++) {
		uint32_t no = pass == 0 ? CALL_NO_PCM2 : 0;

		call_snapshot(before);
		(void)call_post(~0u, no);
		/* cancel: stopped before the thread has looked, then stopped just after */
		(void)mtk_audio_call_start(false, 8000);
		mtk_audio_call_stop();
		(void)call_settle("cancelled before it started", no);
		(void)mtk_audio_call_start(false, 8000);
		ms(1);
		mtk_audio_call_stop();
		(void)call_settle("cancelled while starting", no);
		(void)mtk_audio_call_start(false, 8000);
		(void)call_settle("earpiece 8 kHz", no | CALL_EARPIECE);
		ms(2000);
		mtk_audio_call_mute(true);
		(void)call_settle("muted", no | CALL_EARPIECE | CALL_MUTE);
		mtk_audio_call_mute(false);
		(void)call_settle("unmuted", no | CALL_EARPIECE);
		(void)mtk_audio_call_start(true, 8000);
		(void)call_settle("speaker 8 kHz", no | CALL_SPEAKER);
		ms(2000);
		(void)mtk_audio_call_start(false, 16000);
		(void)call_settle("earpiece 16 kHz", no | CALL_EARPIECE | CALL_16K);
		mtk_audio_call_mute(true);
		mtk_audio_call_stop();
		(void)call_settle("released while muted", no | CALL_16K | CALL_MUTE);
		mtk_audio_call_stop();
		(void)call_settle("released again", no | CALL_16K | CALL_MUTE);
		for (int i = 0; i < 3; i++) {
			mtk_audio_call_mute(false);
			(void)mtk_audio_call_start(i & 1, 16000);
			(void)call_settle("up again", no | (i & 1 ? CALL_SPEAKER : CALL_EARPIECE) | CALL_16K);
			mtk_audio_call_stop();
			(void)call_settle("down again", no | CALL_16K);
		}
		(void)call_post(~0u, 0);
		(void)call_settle("idle", 0);
		ms(500);
		call_snapshot(after);
		for (unsigned i = 0; i < sizeof(before) / sizeof(before[0]); i++) {
			if ((before[i] ^ after[i]) & ~call_pmic_kept[i]) {
				call_test_failures++;
				printf("audio: call test: pmic %#06x was %04x, now %04x\n", call_pmic_regs[i], before[i], after[i]);
			}
		}
		printf("audio: call test: pass %u (PCM 2 %s) done\n", pass + 1, no ? "left off" : "on");
	}
	printf("audio: call test: %s, %d failures; iOS's sound, mic and amplifier are back\n",
	    call_test_failures ? "FAILED" : "ok", call_test_failures);
	thread_terminate(current_thread());
}

/* iOS's loop, one round: a call first; while one has the hardware, nothing of iOS's runs. */
static void
ios_round(void)
{
	static uint64_t retry;
	static unsigned pa_failures;
	uint64_t second;

	call_poll();
	if (call_active()) {
		if (call_arg & 4) {
			call_meter();
		}
		return;
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	route_poll();
	feed(false);
	if (!pa_on && last_sound != 0 && mach_absolute_time() - last_sound < second && mach_absolute_time() >= retry &&
	    pa_failures < 3 && !on_receiver) {
		speaker_guard_attenuation((lol_now - LOL_ANDROID) * 8);
		if (pa_start()) {
			printf("audio: playing\n");
		} else if (++pa_failures < 3) {
			retry = mach_absolute_time() + 10 * second;
		} else {
			printf("audio: amplifier: three failed starts: the speaker stays off\n");
		}
	} else if (pa_on && mach_absolute_time() - last_sound > 3 * second) {
		pa_off();
		report("3 s of silence, the amplifier off");
	}
	if (steps == 5) {
		mic_poll();
	}
}

static void
audio_thread(__unused void *arg, __unused wait_result_t w)
{
	bool afe = false, codec = false, lineout = false, dl1 = false;
	uint64_t second, end;

	status();
	if (steps < 1) {
		goto out;
	}
	speaker_guard_configure(true, gain);
	if ((rcv & 1) && steps >= 2) {
		receiver_test();
	}
	afe = mt6781_afe_up();
	codec = afe && codec_up();
	if (codec && steps >= 3 && !pa_detect()) {
		printf("audio: amplifier not confirmed: no line-out, no tone\n");
	} else if (codec && steps >= 2) {
		lineout = lineout_up(mtk_audio_lol_code(below_base));
		lol_now = mtk_audio_lol_code(below_base);
		dl1 = lineout && mt6781_afe_dl1_start(&dl, &dl_bytes);
		dl_write = 0;
		fed_tone = steps == 3;
	}
	if (dl1 && steps == 3) {
		speaker_guard_attenuation((lol_now - LOL_ANDROID) * 8);
		(void)pa_start();
	}
	status();
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	if (steps >= 4 && dl1 && pa_kind != PA_NONE) {
		if (steps == 5) {
			mapple_audio_set_source("the mic", mic_source);
		}
		/* iOS: for good. The amplifier on with the first sound, off after 3 s without. */
		mapple_audio_set_sink("the speaker", sink);
		__atomic_store_n(&call_owner, true, __ATOMIC_RELEASE);
		for (;;) {
			ios_round();
			ms(5);
		}
	}
	/* steps 1-3: held, then all down */
	end = mach_absolute_time() + secs * second;
	for (uint64_t next = mach_absolute_time() + second; mach_absolute_time() < end; ms(5)) {
		if (dl1) {
			if (pa_on) {
				speaker_guard_attenuation((lol_now - LOL_ANDROID) * 8);
			}
			feed(true);
		}
		if (mach_absolute_time() >= next) {
			next += second;
			if (dl1) {
				report(pa_on ? "the tone, the amplifier on" : "the tone, the amplifier off");
			}
		}
	}
	if (pa_on || pa_kind != PA_NONE) {
		pa_off();
	}
	if (lineout) {
		lineout_down();
	}
	if (codec) {
		codec_down();
	}
	if (afe) {
		mt6781_afe_down();
	}
	status();
out:
	printf("audio: mp_audio_steps=%u done\n", steps);
	thread_terminate(current_thread());
}

/* ---- the motor ---- */

static uint64_t vib_until;      /* mach time the motor may run to: /dev/mapple-haptic's sink sets it */
static uint32_t vib_writes, vib_loudest, vib_edges;     /* said once a second while taps come, and the first edges */

static void
vib_haptic(uint32_t peak, uint32_t frames)
{
	uint64_t now = mach_absolute_time(), length, least;

	__atomic_fetch_add(&vib_writes, 1, __ATOMIC_RELAXED);
	if (peak > vib_loudest) {
		vib_loudest = peak;
	}
	if (peak < vib_floor) {         /* iOS's taps peak at 350..7200 of 32768 here; 2048 dropped most of them */
		return;
	}
	nanoseconds_to_absolutetime((uint64_t)frames * NSEC_PER_SEC / 48000, &length);
	nanoseconds_to_absolutetime((uint64_t)vib_ms * NSEC_PER_MSEC, &least);
	length = length > least ? length : least;
	if (now + length > __atomic_load_n(&vib_until, __ATOMIC_RELAXED)) {
		__atomic_store_n(&vib_until, now + length, __ATOMIC_RELAXED);
	}
}

static bool
vib(bool on)
{
	return mtk_pwrap_write_audio(0x1d08, 0x0001, on ? 0x0001 : 0) == 0;
}

static void
vib_thread(__unused void *arg, __unused wait_result_t w)
{
	uint64_t second, since = 0, rest = 0, said = 0;
	bool on = false;

	if (VIBR_VOSEL > 15) {
		printf("audio: vibr: mp_vib_steps=%u refused: Android's VIBR voltage is not known yet\n", vib_steps);
		thread_terminate(current_thread());
	}
	if (mtk_pwrap_write_audio(0x1e44, 0x0f00, VIBR_VOSEL << 8) != 0 || mtk_pwrap_write_audio(0x1d0a, 0x0001, 0x0001) != 0) {
		printf("audio: vibr: could not be set up\n");
		thread_terminate(current_thread());
	}
	if (vib_steps == 1) {
		printf("audio: vibr: one 100 ms buzz at vosel %u: %s\n", VIBR_VOSEL, vib(true) ? "on" : "FAILED");
		ms(100);
		vib(false);
		printf("audio: vibr: off; en %04x status %04x\n", pmic(0x1d08), pmic(0x1d16));
		thread_terminate(current_thread());
	}
	nanoseconds_to_absolutetime(NSEC_PER_SEC, &second);
	mapple_audio_set_haptic(vib_haptic);
	printf("audio: vibr: iOS's haptics run the motor\n");
	for (;; ms(5)) {
		uint64_t now = mach_absolute_time();
		bool want = now < __atomic_load_n(&vib_until, __ATOMIC_RELAXED) && now >= rest;

		if (on && now - since > second) {       /* at most 1 s at a time, then 1 s off */
			want = false;
			rest = now + second;
		}
		if (want != on) {
			bool ok = vib(want);
			on = ok ? want : false;
			since = now;
			if (want && vib_edges < 20) {
				vib_edges++;
				printf("audio: vibr: on %s, en %04x status %04x\n", ok ? "written" : "REFUSED", pmic(0x1d08), pmic(0x1d16));
			}
		}
		if (now - said > second) {
			uint32_t n = __atomic_exchange_n(&vib_writes, 0, __ATOMIC_RELAXED);
			if (n != 0) {
				printf("audio: haptic: %u writes in the last second, loudest %u of 32768\n", n, vib_loudest);
			}
			vib_loudest = 0;
			said = now;
		}
	}
}

void
mtk_audio_start(void)
{
	thread_t t;
	(void)PE_parse_boot_argn("mp_audio_steps", &steps, sizeof(steps));
	(void)PE_parse_boot_argn("mp_audio_below", &below_base, sizeof(below_base));
	(void)PE_parse_boot_argn("mp_audio_gain", &gain, sizeof(gain));
	(void)PE_parse_boot_argn("mp_audio_secs", &secs, sizeof(secs));
	(void)PE_parse_boot_argn("mp_vib_steps", &vib_steps, sizeof(vib_steps));
	(void)PE_parse_boot_argn("mp_vib_ms", &vib_ms, sizeof(vib_ms));
	vib_ms = MIN(MAX(vib_ms, 30), 500);
	(void)PE_parse_boot_argn("mp_vib_floor", &vib_floor, sizeof(vib_floor));
	(void)PE_parse_boot_argn("mp_audio_rcv", &rcv, sizeof(rcv));
	(void)PE_parse_boot_argn("mp_audio_call", &call_arg, sizeof(call_arg));
	steps = steps > 5 ? 5 : steps;
	if (steps >= 3 && (PA_FITTED == PA_NONE || (PA_FITTED == PA_AW87319 && !AW_ANDROID))) {
		printf("audio: mp_audio_steps=%u refused: the amplifier (and an AW87319's registers) not known from Android yet; "
		    "taken as 2\n", steps);
		steps = 2;
	}
	below_base = below_base > 90 * 8 ? 90 * 8 : below_base;
	gain = gain > SPEAKER_GUARD_MAX_GAIN ? SPEAKER_GUARD_MAX_GAIN : gain;
	secs = secs < 1 ? 1 : secs > 60 ? 60 : secs;
	printf("audio: mp_audio_steps=%u (below %u.%u dB, gain %u.%u dB, %u s), mp_vib_steps=%u\n", steps, below_base / 8,
	    below_base % 8 * 10 / 8, gain / 8, gain % 8 * 10 / 8, secs, vib_steps);
	if (kernel_thread_start(audio_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
	if ((call_arg & 2) && kernel_thread_start(call_test_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
	if (vib_steps >= 1 && kernel_thread_start(vib_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
	mtk_torch_start();
}
#endif /* ARM64_BOARD_CONFIG_MT6781 */
