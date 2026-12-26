#include <linux/kernel.h>
#include <linux/lz4.h>
#include <linux/sizes.h>
#include <linux/vmalloc.h>

#include "backend_lz4hc.h"

static void lz4hc_release_params(struct zcomp_params *params)
{
	vfree(params->drv_data);
	params->drv_data = NULL;
}

static int lz4hc_setup_params(struct zcomp_params *params)
{
	LZ4_streamHC_t *dict_stream;
	int ret;

	if (params->level == ZCOMP_PARAM_NO_LEVEL) {
		params->level = LZ4HC_DEFAULT_CLEVEL;
	} else if (params->level < 1 || params->level > LZ4HC_MAX_CLEVEL) {
		pr_err("invalid compression level %d\n", params->level);
		return -EINVAL;
	}

	if (!params->dict || !params->dict_sz)
		return 0;

	/* The copied stream must retain the workspace flag for levels 10-12. */
	dict_stream = vzalloc(LZ4HC_MEM_COMPRESS);
	if (!dict_stream)
		return -ENOMEM;

	LZ4_initStreamHC(dict_stream, LZ4HC_MEM_COMPRESS);
	LZ4_resetStreamHC_fast(dict_stream, params->level);
	ret = LZ4_loadDictHC(dict_stream, params->dict, params->dict_sz);
	if (ret != min_t(size_t, params->dict_sz, SZ_64K)) {
		vfree(dict_stream);
		return -EINVAL;
	}
	params->drv_data = dict_stream;

	return 0;
}

static void lz4hc_destroy(struct zcomp_ctx *ctx)
{
	vfree(ctx->context);
}

static int lz4hc_create(struct zcomp_params *params, struct zcomp_ctx *ctx)
{
	BUILD_BUG_ON(LZ4HC_MEM_COMPRESS < LZ4_STREAMHC_EXTSIZE);

	ctx->context = vmalloc(LZ4HC_MEM_COMPRESS);
	if (!ctx->context)
		return -ENOMEM;

	return 0;
}

static int lz4hc_compress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			  struct zcomp_req *req)
{
	int ret;

	if (!params->drv_data) {
		ret = LZ4_compress_HC(req->src, req->dst, req->src_len,
				      req->dst_len, params->level,
				      ctx->context);
	} else {
		/* Only copy the stream, leaving the parser workspace untouched. */
		memcpy(ctx->context, params->drv_data, sizeof(LZ4_streamHC_t));
		ret = LZ4_compress_HC_continue(ctx->context, req->src, req->dst,
					       req->src_len, req->dst_len);
	}
	if (!ret)
		return -EINVAL;
	req->dst_len = ret;
	return 0;
}

static int lz4hc_decompress(struct zcomp_params *params, struct zcomp_ctx *ctx,
			    struct zcomp_req *req)
{
	int ret;

#if defined(CONFIG_ARM64) && defined(CONFIG_KERNEL_MODE_NEON)
	if (!params->dict_sz)
		ret = LZ4_arm64_decompress_safe(req->src, req->dst, req->src_len,
					       req->dst_len, false);
	else
#endif
		ret = LZ4_decompress_safe_usingDict(req->src, req->dst,
						   req->src_len, req->dst_len,
						   params->dict,
						   params->dict_sz);
	if (ret != req->dst_len)
		return -EINVAL;
	return 0;
}

const struct zcomp_ops backend_lz4hc = {
	.compress	= lz4hc_compress,
	.decompress	= lz4hc_decompress,
	.create_ctx	= lz4hc_create,
	.destroy_ctx	= lz4hc_destroy,
	.setup_params	= lz4hc_setup_params,
	.release_params	= lz4hc_release_params,
	.name		= "lz4hc",
};
