/*
 * iokit/Kernel/arm/MappleGPUSched.h on this machine: one job slot in 1 ms steps, the run 117 gallery load (two live
 * posters with 9 and 13 ms jobs each keeping their queue full, backboardd's frame a chain of four 2 ms jobs every
 * 16 ms, a PosterBoard snapshot job that waits for backboardd's latest). Submit order with 64 queued per poster (the
 * kernel without mp_gpu_sched) against mapple_gpu_sched_better with 2. Run by tools/gpu-sched-test.sh.
 */
#include <stdio.h>
#include "../iokit/Kernel/arm/MappleGPUSched.h"

static int failures;

#define CHECK(c) do { if (!(c)) { failures++; printf("FAILED line %d: %s\n", __LINE__, #c); } } while (0)

#define MAXJ 8192

struct job {
	int      client;
	uint32_t ms, submit, start, done;
	int      dep;           /* job index it waits for, -1 none */
	uint64_t seq;           /* submit order */
};

struct client {
	const char *name;
	uint32_t    job_ms, cap;
	int         last;       /* its latest job */
	uint32_t    unfinished, maxq, maxwait, completed;
	uint64_t    served;
};

static struct job jobs[MAXJ];
static int njobs;

static int
submit(struct client *c, int ci, uint32_t t, int dep)
{
	struct job *j = &jobs[njobs];
	j->client = ci;
	j->ms = c->job_ms;
	j->submit = t;
	j->start = j->done = 0;
	j->dep = dep;
	j->seq = (uint64_t)njobs;
	c->last = njobs;
	c->unfinished++;
	if (c->unfinished > c->maxq) {
		c->maxq = c->unfinished;
	}
	return njobs++;
}

static int
ready(int i, uint32_t t)
{
	const struct job *j = &jobs[i];
	return j->start == 0 && (j->dep < 0 || (jobs[j->dep].done != 0 && jobs[j->dep].done <= t));
}

/* sched: 0 submit order (the oldest ready queued job), 1 mapple_gpu_sched_better over each client's oldest */
static void
run(int sched, struct client *cs, int n, uint32_t *pb_ms)
{
	uint32_t cap = sched ? 2 : 64, busy_until = 0, pb_submit = 0;
	int pb = -1;
	uint64_t served = 0;
	njobs = 0;
	for (int i = 0; i < n; i++) {
		cs[i].last = -1;
		cs[i].unfinished = cs[i].maxq = cs[i].maxwait = cs[i].completed = 0;
		cs[i].served = 0;
		cs[i].cap = mapple_gpu_sched_class(cs[i].name) == MAPPLE_GPU_COMPOSITOR ? 4096 : cap;
	}
	*pb_ms = 0;
	for (uint32_t t = 1; t <= 6000 && njobs < MAXJ - 16; t++) {
		for (int i = 0; i < njobs; i++) {
			if (jobs[i].start != 0 && jobs[i].done == t) {
				cs[jobs[i].client].unfinished--;
				cs[jobs[i].client].completed++;
			}
		}
		for (int i = 0; i < n; i++) {
			struct client *c = &cs[i];
			if (strcmp(c->name, "backboardd") == 0) {
				if (t % 16 == 0) {
					for (int k = 0; k < 4; k++) {
						submit(c, i, t, c->last);
					}
				}
			} else if (strcmp(c->name, "PosterBoard") == 0) {
				if (t == 2000) {
					pb = submit(c, i, t, cs[0].last);    /* cs[0] is backboardd */
					pb_submit = t;
				}
			} else {
				while (c->unfinished < c->cap) {
					submit(c, i, t, c->last);
				}
			}
		}
		if (t < busy_until) {
			continue;
		}
		int pick = -1;
		struct mapple_gpu_cand best = { 0, 0 };
		for (int ci = 0; ci < n; ci++) {
			int oldest = -1;
			for (int i = 0; i < njobs; i++) {
				if (jobs[i].client == ci && jobs[i].start == 0) {
					oldest = i;
					break;
				}
			}
			if (oldest < 0 || !ready(oldest, t)) {
				continue;
			}
			struct mapple_gpu_cand c = { mapple_gpu_sched_class(cs[ci].name), cs[ci].served };
			if (pick < 0 || (sched ? mapple_gpu_sched_better(&c, &best) : jobs[oldest].seq < jobs[pick].seq)) {
				pick = oldest;
				best = c;
			}
		}
		if (pick < 0) {
			continue;
		}
		struct job *j = &jobs[pick];
		struct client *c = &cs[j->client];
		j->start = t;
		j->done = t + j->ms;
		busy_until = j->done;
		c->served = ++served;
		uint32_t readyAt = j->dep >= 0 && jobs[j->dep].done > j->submit ? jobs[j->dep].done : j->submit;
		if (t - readyAt > c->maxwait) {
			c->maxwait = t - readyAt;
		}
		if (pick == pb) {
			*pb_ms = j->done - pb_submit;
		}
	}
}

int
main(void)
{
	struct client cs[4] = {
		{ "backboardd", 2, 0, -1, 0, 0, 0, 0, 0 },
		{ "MercuryPosterExtens", 9, 0, -1, 0, 0, 0, 0, 0 },
		{ "MercuryPosterExtens", 13, 0, -1, 0, 0, 0, 0, 0 },
		{ "PosterBoard", 2, 0, -1, 0, 0, 0, 0, 0 },
	};
	uint32_t pb;

	CHECK(mapple_gpu_sched_class("backboardd") == MAPPLE_GPU_COMPOSITOR);
	CHECK(mapple_gpu_sched_class("SpringBoard") == MAPPLE_GPU_COMPOSITOR);
	CHECK(mapple_gpu_sched_class("PosterBoard") == MAPPLE_GPU_COMPOSITOR);
	CHECK(mapple_gpu_sched_class("MercuryPosterExtens") == MAPPLE_GPU_CLIENT);
	struct mapple_gpu_cand comp = { MAPPLE_GPU_COMPOSITOR, 9 }, old = { MAPPLE_GPU_CLIENT, 1 }, recent = { MAPPLE_GPU_CLIENT, 5 };
	CHECK(mapple_gpu_sched_better(&comp, &old) && !mapple_gpu_sched_better(&old, &comp));
	CHECK(mapple_gpu_sched_better(&old, &recent) && !mapple_gpu_sched_better(&recent, &old));

	run(0, cs, 4, &pb);
	printf("submit order, 64 queued: backboardd max queue %u, max wait %u ms; posters %u + %u jobs; snapshot %s %u ms\n",
	    cs[0].maxq, cs[0].maxwait, cs[1].completed, cs[2].completed, pb ? "done in" : "not done after", pb ? pb : 4000);
	CHECK(cs[0].maxwait > 1000);
	CHECK(pb == 0 || pb > 1000);

	run(1, cs, 4, &pb);
	printf("mp_gpu_sched, 2 queued: backboardd max queue %u, max wait %u ms; posters %u + %u jobs; snapshot %s %u ms\n",
	    cs[0].maxq, cs[0].maxwait, cs[1].completed, cs[2].completed, pb ? "done in" : "not done after", pb ? pb : 4000);
	CHECK(cs[0].maxwait <= 13);         /* at most the longest poster job already on the slot */
	CHECK(pb != 0 && pb <= 40);
	CHECK(cs[1].completed > 100 && cs[2].completed > 100);   /* the posters still run (half the slot is free) */

	printf("%s\n", failures ? "gpu_sched_test: FAILED" : "gpu_sched_test: all passed");
	return failures ? 1 : 0;
}
