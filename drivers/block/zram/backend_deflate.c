// SPDX-License-Identifier: GPL-2.0-or-later

#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/zlib.h>

#include "backend_deflate.h"

/* Use the same value as crypto API */
#define DEFLATE_DEF_WINBITS		11
#define DEFLATE_DEF_MEMLEVEL		MAX_MEM_LEVEL

static void deflate_release_params(struct zcomp_params *params)
{
}

static int deflate_setup_params(struct zcomp_params *params)
{
	if (params->level == ZCOMP_PARAM_NO_LEVEL)
		params->level = Z_DEFAULT_COMPRESSION;

	return 0;
}

static void deflate_free_stream(struct z_stream_s *stream)
{
	vfree(stream->workspace);
	kfree(stream);
}

static void deflate_destroy(struct zcomp_ctx *ctx)
{
	zlib_deflateEnd(ctx->context);
	deflate_free_stream(ctx->context);
}

static void deflate_destroy_dctx(struct zcomp_ctx *ctx)
{
	zlib_inflateEnd(ctx->context);
	deflate_free_stream(ctx->context);
}

static struct z_stream_s *deflate_alloc_stream(size_t size)
{
	struct z_stream_s *stream = kzalloc(sizeof(*stream), GFP_KERNEL);

	if (!stream)
		return NULL;
	stream->workspace = vzalloc(size);
	if (!stream->workspace) {
		kfree(stream);
		return NULL;
	}
	return stream;
}

static int deflate_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	struct z_stream_s *stream;
	size_t sz;
	int ret;

	sz = zlib_deflate_workspacesize(-DEFLATE_DEF_WINBITS, MAX_MEM_LEVEL);
	stream = deflate_alloc_stream(sz);
	if (!stream)
		return -ENOMEM;

	ret = zlib_deflateInit2(stream, params->level, Z_DEFLATED,
				-DEFLATE_DEF_WINBITS, DEFLATE_DEF_MEMLEVEL,
				Z_DEFAULT_STRATEGY);
	if (ret != Z_OK) {
		deflate_free_stream(stream);
		return -EINVAL;
	}
	ctx->context = stream;
	return 0;
}

static int deflate_create_dctx(struct zcomp_params *params,
			       struct zcomp_ctx *ctx)
{
	struct z_stream_s *stream;

	stream = deflate_alloc_stream(zlib_inflate_workspacesize());
	if (!stream)
		return -ENOMEM;
	if (zlib_inflateInit2(stream, -DEFLATE_DEF_WINBITS) != Z_OK) {
		deflate_free_stream(stream);
		return -EINVAL;
	}
	ctx->context = stream;
	return 0;
}

static int deflate_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			    struct zcomp_req *req)
{
	struct z_stream_s *deflate = ctx->context;
	int ret;

	ret = zlib_deflateReset(deflate);
	if (ret != Z_OK)
		return -EINVAL;

	deflate->next_in = (u8 *)req->src;
	deflate->avail_in = req->src_len;
	deflate->next_out = (u8 *)req->dst;
	deflate->avail_out = req->dst_len;

	ret = zlib_deflate(deflate, Z_FINISH);
	if (ret != Z_STREAM_END)
		return -EINVAL;

	req->dst_len = deflate->total_out;
	return 0;
}

static int deflate_decompress(struct zcomp_params *params,
			      struct zcomp_ctx *ctx,
			      struct zcomp_req *req)
{
	struct z_stream_s *inflate = ctx->context;
	int ret;

	ret = zlib_inflateReset(inflate);
	if (ret != Z_OK)
		return -EINVAL;

	inflate->next_in = (u8 *)req->src;
	inflate->avail_in = req->src_len;
	inflate->next_out = (u8 *)req->dst;
	inflate->avail_out = req->dst_len;

	ret = zlib_inflate(inflate, Z_SYNC_FLUSH);
	if (ret != Z_STREAM_END)
		return -EINVAL;

	return 0;
}

const struct zcomp_ops backend_deflate = {
	.compress	= deflate_compress,
	.decompress	= deflate_decompress,
	.create_ctx	= deflate_create,
	.destroy_ctx	= deflate_destroy,
	.create_dctx	= deflate_create_dctx,
	.destroy_dctx	= deflate_destroy_dctx,
	.setup_params	= deflate_setup_params,
	.release_params	= deflate_release_params,
	.name		= "deflate",
};
