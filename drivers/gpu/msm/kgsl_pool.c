// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
 */

#include <asm/cacheflush.h>
#include <linux/highmem.h>
#include <linux/of.h>
#include <linux/rcupdate.h>
#include <linux/scatterlist.h>
#include <linux/swap.h>

#include "kgsl_device.h"
#include "kgsl_pool.h"
#include "kgsl_sharedmem.h"
#include "kgsl_trace.h"

#define KGSL_MAX_POOLS 4
#define KGSL_MAX_POOL_ORDER 8
#define KGSL_MAX_RESERVED_PAGES 4096

/**
 * struct kgsl_page_pool - Structure to hold information for the pool
 * @pool_order: Page order describing the size of the page
 * @page_count: Number of pages currently present in the pool
 * @reserved_pages: Number of pages reserved at init for the pool
 * @allocation_allowed: Tells if reserved pool gets exhausted, can we allocate
 * from system memory
 * @max_pages: Limit on number of pages this pool can hold
 * @list_lock: Spinlock for page list in the pool
 * @page_list: List of pages held/reserved in this pool
 */
struct kgsl_page_pool {
	unsigned int pool_order;
	atomic_t page_count;
	unsigned int reserved_pages;
	bool allocation_allowed;
	unsigned int max_pages;
	spinlock_t list_lock;
	struct llist_head page_list;
};

static struct kgsl_page_pool kgsl_pools[KGSL_MAX_POOLS];
static int kgsl_num_pools;
static unsigned int kgsl_pool_max_pages;
static bool kgsl_pools_online;

static bool kgsl_pool_is_online(void)
{
	/* Pool configuration is published before opening the access gate. */
	return smp_load_acquire(&kgsl_pools_online);
}

static enum node_stat_item kgsl_pool_page_stat(struct kgsl_page_pool *pool)
{
	if (pool->allocation_allowed)
		return NR_KERNEL_MISC_RECLAIMABLE;

	return NR_UNRECLAIMABLE_PAGES;
}

/* Returns KGSL pool corresponding to input page order*/
static struct kgsl_page_pool *
_kgsl_get_pool_from_order(unsigned int order)
{
	int i;

	for (i = 0; i < kgsl_num_pools; i++) {
		if (kgsl_pools[i].pool_order == order)
			return &kgsl_pools[i];
	}

	return NULL;
}

/* Add a page to specified pool */
static void
_kgsl_pool_add_page(struct kgsl_page_pool *pool, struct page *p)
{
	/*
	 * Sanity check to make sure we don't re-pool a page that
	 * somebody else has a reference to.
	 */
	if (WARN_ON_ONCE(unlikely(page_count(p) > 1))) {
		__free_pages(p, pool->pool_order);
		return;
	}

	atomic_inc(&pool->page_count);
	mod_node_page_state(page_pgdat(p), kgsl_pool_page_stat(pool),
			    1L << pool->pool_order);
	llist_add((struct llist_node *)&p->lru, &pool->page_list);
}

/* Returns a page from specified pool */
static struct page *
_kgsl_pool_get_page(struct kgsl_page_pool *pool)
{
	struct llist_node *node;
	struct page *p = NULL;

	spin_lock(&pool->list_lock);
	node = llist_del_first(&pool->page_list);
	spin_unlock(&pool->list_lock);

	if (node) {
		atomic_dec(&pool->page_count);
		p = container_of((struct list_head *)node, typeof(*p), lru);
		mod_node_page_state(page_pgdat(p),
				    kgsl_pool_page_stat(pool),
				    -(1L << pool->pool_order));
	}
	return p;
}

/* Return the number of base pages held by this pool. */
static unsigned long kgsl_pool_size(struct kgsl_page_pool *pool)
{
	unsigned long count = atomic_read(&pool->page_count);

	return count << pool->pool_order;
}

static unsigned long kgsl_pool_size_total(bool reclaimable)
{
	unsigned long total = 0;
	int i;

	for (i = 0; i < kgsl_num_pools; i++) {
		struct kgsl_page_pool *pool = &kgsl_pools[i];

		if (!reclaimable || pool->allocation_allowed)
			total += kgsl_pool_size(pool);
	}

	return total;
}

static struct page *_kgsl_alloc_pages(int order)
{
	gfp_t gfp_mask = kgsl_gfp_mask(order);
	struct page *page = alloc_pages(gfp_mask, order);

	if (page)
		mod_node_page_state(page_pgdat(page), NR_GPU_HEAP, 1 << order);

	return page;
}

static void _kgsl_free_pages(struct page *page, int order)
{
	mod_node_page_state(page_pgdat(page), NR_GPU_HEAP, -(1 << order));
	__free_pages(page, order);
}

/* Reclaim a budget in base pages, starting at the highest order. */
static unsigned long kgsl_pool_reduce(unsigned long nr_to_scan, bool exit)
{
	unsigned long freed = 0;
	int i;

	for (i = kgsl_num_pools - 1; i >= 0 && freed < nr_to_scan; i--) {
		struct kgsl_page_pool *pool = &kgsl_pools[i];
		struct page *page;

		if (!pool->allocation_allowed && !exit)
			continue;

		while (freed < nr_to_scan) {
			page = _kgsl_pool_get_page(pool);
			if (!page)
				break;

			_kgsl_free_pages(page, pool->pool_order);
			freed += 1UL << pool->pool_order;
		}
	}

	return freed;
}

/**
 * kgsl_pool_free_pages() - Free pages in the pages array
 * @pages: pointer of the pages array
 *
 * Free the pages by collapsing any physical adjacent pages.
 * Pages are added back to the pool, if pool has sufficient space
 * otherwise they are given back to system.
 */
void kgsl_pool_free_pages(struct page **pages, unsigned int pcount)
{
	int i;

	if (pages == NULL || pcount == 0)
		return;

	if (WARN(!kern_addr_valid((unsigned long)pages),
		"Address of pages=%pK is not valid\n", pages))
		return;

	for (i = 0; i < pcount;) {
		/*
		 * Free each page or compound page group individually.
		 */
		struct page *p = pages[i];

		if (WARN(!kern_addr_valid((unsigned long)p),
			"Address of page=%pK is not valid\n", p))
			return;

		i += 1 << compound_order(p);
		kgsl_pool_free_page(p);
	}
}

static unsigned int kgsl_pool_get_retry_order(unsigned int order)
{
	unsigned int lower = 0;
	int i;

	for (i = 0; i < kgsl_num_pools; i++) {
		unsigned int pool_order = kgsl_pools[i].pool_order;

		if (pool_order < order)
			lower = max(lower, pool_order);
	}

	return lower;
}

static struct page *kgsl_pool_take_page(unsigned int order,
					unsigned int *retry_order,
					bool *allocate)
{
	struct kgsl_page_pool *pool;
	struct page *page = NULL;

	rcu_read_lock();
	if (!kgsl_pool_is_online())
		goto out;

	pool = _kgsl_get_pool_from_order(order);
	if (pool)
		page = _kgsl_pool_get_page(pool);

	if (!page && order) {
		*retry_order = kgsl_pool_get_retry_order(order);
		*allocate = pool && pool->allocation_allowed;
	}

out:
	rcu_read_unlock();
	return page;
}

/**
 * kgsl_pool_alloc_page() - Allocate a page of requested size
 * @page_size: Size of the page to be allocated
 * @pages: pointer to hold list of pages, should be big enough to hold
 * requested page
 * @len: Length of array pages.
 *
 * Return total page count on success and negative value on failure
 */
int kgsl_pool_alloc_page(int *page_size, struct page **pages,
			unsigned int pages_len, unsigned int *align,
			struct device *dev)
{
	unsigned int order = get_order(*page_size);
	unsigned int retry_order = order ? order - 1 : 0;
	bool allocate = true;
	unsigned int i, count = *page_size >> PAGE_SHIFT;
	struct page *page, *pooled_page;

	if (!pages || pages_len < count)
		return -EINVAL;

	pooled_page = kgsl_pool_take_page(order, &retry_order, &allocate);
	page = pooled_page;
	if (!page && allocate)
		page = _kgsl_alloc_pages(order);

	if (!page) {
		if (!order) {
			trace_kgsl_pool_alloc(order, order, false, -ENOMEM);
			return -ENOMEM;
		}

		*page_size = kgsl_get_page_size(PAGE_SIZE << retry_order,
					       PAGE_SHIFT + retry_order);
		*align = ilog2(*page_size);
		trace_kgsl_pool_alloc(order, get_order(*page_size), false,
				      -EAGAIN);
		return -EAGAIN;
	}

	kgsl_zero_page(page, order, dev);
	for (i = 0; i < count; i++)
		pages[i] = nth_page(page, i);

	mod_node_page_state(page_pgdat(page), NR_UNRECLAIMABLE_PAGES,
			    1L << order);
	trace_kgsl_pool_alloc(order, order, !!pooled_page, 0);
	return count;
}

void kgsl_pool_free_page(struct page *page)
{
	struct kgsl_page_pool *pool = NULL;
	unsigned int order;

	if (!page)
		return;

	order = compound_order(page);
	mod_node_page_state(page_pgdat(page), NR_UNRECLAIMABLE_PAGES,
			    -(1L << order));

	rcu_read_lock();
	if (kgsl_pool_is_online())
		pool = _kgsl_get_pool_from_order(order);

	if (pool && atomic_read(&pool->page_count) < pool->max_pages &&
	    (!kgsl_pool_max_pages || kgsl_pool_size_total(false) +
	     (1UL << order) <= kgsl_pool_max_pages)) {
		_kgsl_pool_add_page(pool, page);
		page = NULL;
	}
	rcu_read_unlock();

	if (page)
		_kgsl_free_pages(page, order);
}

/*
 * Return true if the pool of specified page size is supported
 * or no pools are supported otherwise return false.
 */
bool kgsl_pool_avaialable(int page_size)
{
	bool available;

	rcu_read_lock();
	available = !kgsl_pool_is_online() ||
		    _kgsl_get_pool_from_order(get_order(page_size));
	rcu_read_unlock();

	return available;
}

static void kgsl_pool_reserve_pages(void)
{
	int i, j;
	unsigned int page_count;

	for (i = 0; i < kgsl_num_pools; i++) {
		struct page *page;

		page_count = min_t(unsigned int, kgsl_pools[i].max_pages,
				kgsl_pools[i].reserved_pages);
		for (j = 0; j < page_count; j++) {
			int order = kgsl_pools[i].pool_order;
			page = _kgsl_alloc_pages(order);
			if (page != NULL)
				_kgsl_pool_add_page(&kgsl_pools[i], page);
		}
	}
}

/* Functions for the shrinker */

static unsigned long
kgsl_pool_shrink_scan_objects(struct shrinker *shrinker,
			      struct shrink_control *sc)
{
	unsigned long freed = kgsl_pool_reduce(sc->nr_to_scan, false);

	sc->nr_scanned = min(freed, sc->nr_to_scan);
	trace_kgsl_pool_reclaim(sc->nr_to_scan, freed);
	return freed ? freed : SHRINK_STOP;
}

static unsigned long
kgsl_pool_shrink_count_objects(struct shrinker *shrinker,
					struct shrink_control *sc)
{
	/* Trigger mem_workqueue flush to free memory */
	kgsl_schedule_work(&kgsl_driver.mem_work);

	return kgsl_pool_size_total(true);
}

/* Shrinker callback data*/
static struct shrinker kgsl_pool_shrinker = {
	.count_objects = kgsl_pool_shrink_count_objects,
	.scan_objects = kgsl_pool_shrink_scan_objects,
	.seeks = DEFAULT_SEEKS,
	.batch = 0,
};

static void kgsl_pool_config(unsigned int order, unsigned int reserved_pages,
		bool allocation_allowed, unsigned int max_pages)
{
#ifdef CONFIG_ALLOC_BUFFERS_IN_4K_CHUNKS
	if (order > 0) {
		pr_err("kgsl: pool order:%d not supprted\n", order);
		return;
	}
#endif
	if (kgsl_num_pools >= KGSL_MAX_POOLS || order > KGSL_MAX_POOL_ORDER ||
	    reserved_pages > KGSL_MAX_RESERVED_PAGES ||
	    _kgsl_get_pool_from_order(order))
		return;

	kgsl_pools[kgsl_num_pools].pool_order = order;
	atomic_set(&kgsl_pools[kgsl_num_pools].page_count, 0);
	kgsl_pools[kgsl_num_pools].reserved_pages = reserved_pages;
	kgsl_pools[kgsl_num_pools].allocation_allowed = allocation_allowed;
	kgsl_pools[kgsl_num_pools].max_pages = max_pages;
	spin_lock_init(&kgsl_pools[kgsl_num_pools].list_lock);
	init_llist_head(&kgsl_pools[kgsl_num_pools].page_list);
	kgsl_num_pools++;
}

static void kgsl_of_parse_mempools(struct device_node *node)
{
	struct device_node *child;

	for_each_available_child_of_node(node, child) {
		unsigned int reserved_pages = 0, max_pages = UINT_MAX;
		unsigned int index, page_size;
		bool allocation_allowed;

		if (of_property_read_u32(child, "reg", &index) ||
		    index >= KGSL_MAX_POOLS ||
		    of_property_read_u32(child, "qcom,mempool-page-size",
					 &page_size) ||
		    page_size < PAGE_SIZE || !is_power_of_2(page_size))
			continue;

		of_property_read_u32(child, "qcom,mempool-reserved",
				&reserved_pages);

		allocation_allowed = of_property_read_bool(child,
				"qcom,mempool-allocate");

		of_property_read_u32(child, "qcom,mempool-max-pages",
				&max_pages);

		kgsl_pool_config(get_order(page_size), reserved_pages,
				allocation_allowed, max_pages);
	}
}

static void kgsl_of_get_mempools(struct device_node *parent)
{
	struct device_node *node = NULL;

	/*
	 * If available memory is less than 2GB first
	 * check for low memory pool configuration. If
	 * low memory configuration is not specified
	 * then fallback to default pool configuration.
	 */
	if (totalram_pages < (SZ_2G >> PAGE_SHIFT))
		node = of_get_compatible_child(parent,
					       "qcom,gpu-mempools-lowmem");

	if (node == NULL)
		node = of_get_compatible_child(parent, "qcom,gpu-mempools");

	if (node != NULL) {
		/* Get Max pages limit for mempool */
		of_property_read_u32(node, "qcom,mempool-max-pages",
				&kgsl_pool_max_pages);
		kgsl_of_parse_mempools(node);
		of_node_put(node);
	}
}

void kgsl_init_page_pools(struct platform_device *pdev)
{
	int ret;

	kgsl_pool_max_pages = 0;
	kgsl_of_get_mempools(pdev->dev.of_node);
	if (!kgsl_num_pools)
		return;

	ret = register_shrinker(&kgsl_pool_shrinker);
	if (ret) {
		dev_warn(&pdev->dev, "GPU page pools unavailable: %d\n", ret);
		kgsl_num_pools = 0;
		return;
	}

	kgsl_pool_reserve_pages();
	/* Readers can use the pool or return pages to it after publication. */
	smp_store_release(&kgsl_pools_online, true);
}

void kgsl_exit_page_pools(void)
{
	if (!kgsl_pool_is_online())
		return;

	/* Deferred frees after this point return pages to the allocator. */
	WRITE_ONCE(kgsl_pools_online, false);
	synchronize_rcu();
	unregister_shrinker(&kgsl_pool_shrinker);

	kgsl_pool_reduce(ULONG_MAX, true);
	kgsl_num_pools = 0;
}
