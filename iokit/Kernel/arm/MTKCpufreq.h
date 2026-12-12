/*
 * The CPU governor's signal entry points (osfmk/arm64/mt6781_cpufreq.c), included by it and by its callers here.
 * MTK_CPUFREQ_SIGNALS changes with them; the SoC overlay states the version its governor implements
 * (MT6781_CPUFREQ_SIGNALS in makedefs/MakeInc.boards), so a governor and callers from different versions do not build.
 */
#ifndef _MTK_CPUFREQ_H_
#define _MTK_CPUFREQ_H_

#define MTK_CPUFREQ_SIGNALS 2

#if defined(ARM64_BOARD_CONFIG_MT6781) && MT6781_CPUFREQ_SIGNALS != MTK_CPUFREQ_SIGNALS
#error "mt6781_cpufreq.c and its callers are from different versions: build mtk-common and mtk-mt6781 together"
#endif

/* mt6781_cpufreq_gpu_signal's src */
enum { MTK_GPU_KICK_OTHER, MTK_GPU_KICK_SUBMIT, MTK_GPU_KICK_IRQ, MTK_GPU_KICK_PROMISE, MTK_GPU_KICK_TIMEOUT };

#ifdef __cplusplus
extern "C" {
#endif
void mt6781_cpufreq_ui_activity(void);
void mt6781_cpufreq_gpu_activity(void);
void mt6781_cpufreq_swap(void);
void mt6781_cpufreq_touch(unsigned held, unsigned contacts);
void mt6781_cpufreq_gpu_signal(unsigned src);
void mt6781_cpufreq_vsync_wait(void);
void mt6781_cpufreq_display(int on);
void mt6781_cpufreq_external(int on);
#ifdef __cplusplus
}
#endif

#endif
