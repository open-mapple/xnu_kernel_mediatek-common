/*
 * mp_gpu_sched: which connection's queued job a free job slot takes. Shared by MappleGPU.cpp and
 * tools/gpu_sched_test.c.
 *
 * The compositor's processes come first: backboardd composites every frame, and SpringBoard and PosterBoard draw
 * what it waits for (a poster snapshot waited seconds behind two hidden live posters, which kept 64 jobs each
 * queued ahead of it). Among connections of one class, the one served least recently: a client that keeps its
 * queue full no longer takes the slot each time it frees up. A connection's own jobs still start in order.
 */
#ifndef MAPPLE_GPU_SCHED_H
#define MAPPLE_GPU_SCHED_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

enum {
	MAPPLE_GPU_CLIENT = 0,
	MAPPLE_GPU_COMPOSITOR = 1,
};

static inline int
mapple_gpu_sched_class(const char *proc)
{
	return strcmp(proc, "backboardd") == 0 || strcmp(proc, "SpringBoard") == 0 || strcmp(proc, "PosterBoard") == 0 ?
	       MAPPLE_GPU_COMPOSITOR : MAPPLE_GPU_CLIENT;
}

/* cls: the connection's class (a job a compositor job waits for counts as compositor); served: when the
 * connection last had a job started (a counter, 0 = never). */
struct mapple_gpu_cand {
	int      cls;
	uint64_t served;
};

static inline bool
mapple_gpu_sched_better(const struct mapple_gpu_cand *a, const struct mapple_gpu_cand *b)
{
	if (a->cls != b->cls) {
		return a->cls > b->cls;
	}
	return a->served < b->served;
}

#endif
