/*
 * MT6781: memory for CONNSYS (bsd/dev/mt6631_wifi.c does the rest, in C).
 *
 * The CONNSYS MCU sees a 5 MiB DRAM window ("EMI", consys-reserve-memory on Android) at 0xF0000000 through the
 * remap register infracfg_ao 0x10001380[19:0] = PA >> 16: one physically contiguous range, below 4 GiB (the DT's
 * alloc-ranges keep it 32-bit), 16 MiB aligned like the DT asks (64 KiB, the remap granularity, as a fallback).
 * Cacheable; mt6631_wifi_emi_flush() pushes the CPU's writes out before the MCU reads them.
 */
#include <pexpert/arm64/board_config.h>

#if defined(MT6781)
#include <IOKit/IOLib.h>
#include <IOKit/IOBufferMemoryDescriptor.h>

static IOBufferMemoryDescriptor *gMappleWiFiEMI;

extern "C" void *
mt6631_wifi_emi_alloc(uint32_t size, uint64_t *pa)
{
	if (gMappleWiFiEMI == NULL) {
		static const uint64_t masks[] = { 0x00000000ff000000ull, 0x00000000ffff0000ull };
		for (unsigned i = 0; i < 2 && gMappleWiFiEMI == NULL; i++) {
			gMappleWiFiEMI = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
			    kIODirectionInOut | kIOMemoryPhysicallyContiguous, size, masks[i]);
		}
		if (gMappleWiFiEMI == NULL) {
			return NULL;
		}
		bzero(gMappleWiFiEMI->getBytesNoCopy(), size);
		gMappleWiFiEMI->performOperation(kIOMemoryIncoherentIOFlush, 0, size);
	}
	if (gMappleWiFiEMI->getLength() < size) {
		return NULL;
	}
	*pa = gMappleWiFiEMI->getPhysicalSegment(0, NULL, kIOMemoryMapperNone);
	return gMappleWiFiEMI->getBytesNoCopy();
}

/* CPU writes out to DRAM (clean + invalidate) before CONNSYS reads; also before the CPU reads what it wrote. */
extern "C" void
mt6631_wifi_emi_flush(uint32_t offset, uint32_t len)
{
	if (gMappleWiFiEMI != NULL) {
		gMappleWiFiEMI->performOperation(kIOMemoryIncoherentIOFlush, offset, len);
	}
}
#endif /* MT6781 */
