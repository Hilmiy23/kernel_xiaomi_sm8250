/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_FIE_H
#define _LINUX_FIE_H

#include <linux/types.h>

struct cpumask;
struct rq;

#ifdef CONFIG_SCHED_FIE
void fie_init_cpu_domain(const struct cpumask *cpus, unsigned int max_freq);
void fie_update_rq_clock(struct rq *rq);
void fie_idle_enter(void);
void fie_idle_exit(void);
#else
static inline void fie_init_cpu_domain(const struct cpumask *cpus,
				      unsigned int max_freq) {}
static inline void fie_update_rq_clock(struct rq *rq) {}
static inline void fie_idle_enter(void) {}
static inline void fie_idle_exit(void) {}
#endif

#endif /* _LINUX_FIE_H */
