/*
 * Weak stand-ins for the drivers a kernel without them leaves out (Wi-Fi, Bluetooth, GPU, camera, torch,
 * modem, audio, sensor hub, fuel gauge, CPU frequency). A static kernel link cannot leave a weak reference
 * undefined, so the callers get these; a driver's own definition replaces them.
 */
#include <IOKit/IORegistryEntry.h>
#include <IOKit/IOReturn.h>
#include <stdint.h>
#include <string.h>
#include "MappleSurface.h"

#define WEAK __attribute__((weak))

extern "C" {
void bq27z561_link(const char *, char *, size_t);
void mt6631_wifi_link(const char *, char *, size_t);
void mtk_bt_link(const char *, char *, size_t);
void mtk_torch_link(const char *, char *, size_t);
void mtk_cam_link(const char *, char *, size_t);
void mtk_ccci_link(const char *, char *, size_t);
void mapple_gpu_link(const char *, char *, size_t);
void mtk_gpu_probe_link(const char *, char *, size_t);
void mt6781_cpufreq_link(const char *, char *, size_t);
void bq27z561_usb_changed(void);
void mt6631_wifi_reserve(void);
void mt6781_cpufreq_start(void);
void mt6781_cpufreq_ui_activity(void);
void mt6781_cpufreq_gpu_activity(void);
void mt6781_cpufreq_swap(void);
void mt6781_cpufreq_touch(unsigned, unsigned);
void mt6781_cpufreq_gpu_signal(unsigned);
void mt6781_cpufreq_vsync_wait(void);
void mt6781_cpufreq_display(int);
void mt6781_cpufreq_external(int);
unsigned mt6781_fmeter_mhz(int, unsigned);
void mapple_gpu_set_thermal_cap(uint32_t);
void mapple_gpu_load(uint32_t *, uint32_t *);
void mtk_audio_start(void);
void mtk_scp_start(void);
void mtk_cam_start(void);
void mtk_ccci_start(void);
uint64_t mapple_gpu_surface_pa(MappleSurface *);
void mapple_gpu_property_read(IORegistryEntry *, const char *, bool);
}

static void
absent_reply(char *out, size_t len)
{
	strlcpy(out, "not in this kernel\n", len);
}

extern "C" {
WEAK void
bq27z561_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mt6631_wifi_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mtk_bt_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mtk_torch_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mtk_cam_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mtk_ccci_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mapple_gpu_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mtk_gpu_probe_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}
WEAK void
mt6781_cpufreq_link(const char *, char *out, size_t len)
{
	absent_reply(out, len);
}

WEAK void
bq27z561_usb_changed(void)
{
}
WEAK void
mt6631_wifi_reserve(void)
{
}
WEAK void
mt6781_cpufreq_start(void)
{
}
WEAK void
mt6781_cpufreq_ui_activity(void)
{
}
WEAK void
mt6781_cpufreq_gpu_activity(void)
{
}
WEAK void
mt6781_cpufreq_swap(void)
{
}
WEAK void
mt6781_cpufreq_touch(unsigned, unsigned)
{
}
WEAK void
mt6781_cpufreq_gpu_signal(unsigned)
{
}
WEAK void
mt6781_cpufreq_vsync_wait(void)
{
}
WEAK void
mt6781_cpufreq_display(int)
{
}
WEAK void
mt6781_cpufreq_external(int)
{
}
WEAK unsigned
mt6781_fmeter_mhz(int, unsigned)
{
	return 0;
}
WEAK void
mapple_gpu_set_thermal_cap(uint32_t)
{
}
WEAK void
mapple_gpu_load(uint32_t *busy_pct, uint32_t *mhz)
{
	*busy_pct = 0;
	*mhz = 0;
}
WEAK void
mtk_audio_start(void)
{
}
WEAK void
mtk_scp_start(void)
{
}
WEAK void
mtk_cam_start(void)
{
}
WEAK void
mtk_ccci_start(void)
{
}

WEAK uint64_t
mapple_gpu_surface_pa(MappleSurface *)
{
	return 0;
}

WEAK void
mapple_gpu_property_read(IORegistryEntry *, const char *, bool)
{
}
}

/* no GPU: no job is ever pending on a surface */
WEAK bool
mapple_gpu_surface_idle(MappleSurface *, uint64_t *jobs)
{
	if (jobs) {
		*jobs = 0;
	}
	return true;
}

WEAK IOReturn
mapple_gpu_surface_wait(MappleSurface *, uint32_t)
{
	return kIOReturnSuccess;
}
