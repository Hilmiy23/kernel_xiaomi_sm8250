// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/err.h>
#include <linux/slab.h>
#include <linux/wait.h>
#include <linux/sched.h>
#include <linux/cpuhotplug.h>
#include <linux/vmalloc.h>

#include "zcomp.h"

#include "backend_lzo.h"
#include "backend_lzorle.h"
#include "backend_lz4.h"
#include "backend_lz4hc.h"
#include "backend_zstd.h"
#include "backend_deflate.h"
#include "backend_842.h"

static const struct zcomp_ops *backends[] = {
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_LZO)
	&backend_lzorle,
	&backend_lzo,
#endif
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_LZ4)
	&backend_lz4,
#endif
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_LZ4HC)
	&backend_lz4hc,
#endif
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_ZSTD)
	&backend_zstd,
#endif
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_DEFLATE)
	&backend_deflate,
#endif
#if IS_ENABLED(CONFIG_ZRAM_BACKEND_842)
	&backend_842,
#endif
	NULL
};

static void zcomp_strm_free(struct zcomp_strm *zstrm,
			    void (*destroy)(struct zcomp_ctx *))
{
	mutex_lock(&zstrm->lock);
	if (zstrm->buffer && destroy)
		destroy(&zstrm->ctx);
	vfree(zstrm->buffer);
	zstrm->ctx.context = NULL;
	zstrm->buffer = NULL;
	mutex_unlock(&zstrm->lock);
}

static void zcomp_strm_publish(struct zcomp_strm *zstrm,
			       struct zcomp_ctx ctx, void *buffer)
{
	/* A migrated task can still hold a pointer from before CPU offline. */
	mutex_lock(&zstrm->lock);
	zstrm->ctx = ctx;
	zstrm->buffer = buffer;
	mutex_unlock(&zstrm->lock);
}

static const struct zcomp_ops *lookup_backend_ops(const char *comp)
{
	int i = 0;

	while (backends[i]) {
		if (sysfs_streq(comp, backends[i]->name))
			break;
		i++;
	}
	return backends[i];
}

const char *zcomp_lookup_backend_name(const char *comp)
{
	const struct zcomp_ops *backend = lookup_backend_ops(comp);

	if (backend)
		return backend->name;

	return NULL;
}

/* show available compressors */
ssize_t zcomp_available_show(const char *comp, char *buf)
{
	ssize_t sz = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(backends) - 1; i++) {
		if (!strcmp(comp, backends[i]->name)) {
			sz += scnprintf(buf + sz, PAGE_SIZE - sz - 2,
					"[%s] ", backends[i]->name);
		} else {
			sz += scnprintf(buf + sz, PAGE_SIZE - sz - 2,
					"%s ", backends[i]->name);
		}
	}

	sz += scnprintf(buf + sz, PAGE_SIZE - sz, "\n");
	return sz;
}

struct zcomp_strm *zcomp_stream_get(struct zcomp *comp,
				    enum zcomp_direction dir)
{
	for (;;) {
		struct zcomp_streams *streams = raw_cpu_ptr(comp->streams);
		struct zcomp_strm *zstrm = dir == ZCOMP_COMPRESS ?
			&streams->compr : &streams->decompr;

		/* Migration can race CPU teardown between lookup and lock. */
		mutex_lock(&zstrm->lock);
		if (likely(zstrm->buffer))
			return zstrm;
		mutex_unlock(&zstrm->lock);
	}
}

void zcomp_stream_put(struct zcomp_strm *zstrm)
{
	mutex_unlock(&zstrm->lock);
}

int zcomp_compress(struct zcomp *comp, struct zcomp_strm *zstrm,
		   const void *src, unsigned int *dst_len)
{
	struct zcomp_req req = {
		.src = src,
		.dst = zstrm->buffer,
		.src_len = PAGE_SIZE,
		.dst_len = 2 * PAGE_SIZE,
	};
	int ret;

	might_sleep();
	ret = comp->ops->compress(comp->params, &zstrm->ctx, &req);
	if (!ret)
		*dst_len = req.dst_len;
	return ret;
}

int zcomp_decompress(struct zcomp *comp, struct zcomp_strm *zstrm,
		     const void *src, unsigned int src_len, void *dst)
{
	struct zcomp_req req = {
		.src = src,
		.dst = dst,
		.src_len = src_len,
		.dst_len = PAGE_SIZE,
	};

	might_sleep();
	return comp->ops->decompress(comp->params, zstrm ? &zstrm->ctx : NULL,
				     &req);
}

int zcomp_cpu_up_prepare(unsigned int cpu, struct hlist_node *node)
{
	struct zcomp *comp = hlist_entry(node, struct zcomp, node);
	struct zcomp_streams *streams = per_cpu_ptr(comp->streams, cpu);
	struct zcomp_ctx cctx = {}, dctx = {};
	void *buffer, *local_copy;
	int ret;

	/* Allocate outside both locks because reclaim can use either stream. */
	ret = comp->ops->create_ctx(comp->params, &cctx);
	if (ret)
		return ret;
	if (comp->ops->create_dctx) {
		ret = comp->ops->create_dctx(comp->params, &dctx);
		if (ret)
			goto free_cctx;
	}

	/* Compressed output can exceed the input page size. */
	buffer = vzalloc(2 * PAGE_SIZE);
	local_copy = vzalloc(PAGE_SIZE);
	if (!buffer || !local_copy) {
		vfree(buffer);
		vfree(local_copy);
		if (comp->ops->destroy_dctx)
			comp->ops->destroy_dctx(&dctx);
		ret = -ENOMEM;
		goto free_cctx;
	}

	zcomp_strm_publish(&streams->compr, cctx, buffer);
	zcomp_strm_publish(&streams->decompr, dctx, local_copy);
	return 0;

free_cctx:
	comp->ops->destroy_ctx(&cctx);
	return ret;
}

int zcomp_cpu_dead(unsigned int cpu, struct hlist_node *node)
{
	struct zcomp *comp = hlist_entry(node, struct zcomp, node);
	struct zcomp_streams *streams = per_cpu_ptr(comp->streams, cpu);

	zcomp_strm_free(&streams->decompr, comp->ops->destroy_dctx);
	zcomp_strm_free(&streams->compr, comp->ops->destroy_ctx);
	return 0;
}

static int zcomp_init(struct zcomp *comp, struct zcomp_params *params)
{
	int ret, cpu;

	comp->streams = alloc_percpu(struct zcomp_streams);
	if (!comp->streams)
		return -ENOMEM;

	comp->params = params;
	ret = comp->ops->setup_params(comp->params);
	if (ret)
		goto cleanup;

	for_each_possible_cpu(cpu) {
		struct zcomp_streams *streams = per_cpu_ptr(comp->streams, cpu);

		mutex_init(&streams->compr.lock);
		mutex_init(&streams->decompr.lock);
	}

	ret = cpuhp_state_add_instance(CPUHP_ZCOMP_PREPARE, &comp->node);
	if (ret < 0)
		goto cleanup;

	return 0;

cleanup:
	comp->ops->release_params(comp->params);
	free_percpu(comp->streams);
	return ret;
}

void zcomp_destroy(struct zcomp *comp)
{
	cpuhp_state_remove_instance(CPUHP_ZCOMP_PREPARE, &comp->node);
	comp->ops->release_params(comp->params);
	free_percpu(comp->streams);
	kfree(comp);
}

struct zcomp *zcomp_create(const char *alg, struct zcomp_params *params)
{
	struct zcomp *comp;
	int error;

	/*
	 * The backends array has a sentinel NULL value, so the minimum
	 * size is 1. In order to be valid the array, apart from the
	 * sentinel NULL element, should have at least one compression
	 * backend selected.
	 */
	BUILD_BUG_ON(ARRAY_SIZE(backends) <= 1);

	comp = kzalloc(sizeof(struct zcomp), GFP_KERNEL);
	if (!comp)
		return ERR_PTR(-ENOMEM);

	comp->ops = lookup_backend_ops(alg);
	if (!comp->ops) {
		kfree(comp);
		return ERR_PTR(-EINVAL);
	}

	error = zcomp_init(comp, params);
	if (error) {
		kfree(comp);
		return ERR_PTR(error);
	}
	return comp;
}
