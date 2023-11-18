#include <asm/atomic.h>

/* Modules built with alternatives can call these exported helpers. */
#if !defined(ARM64_LSE_ATOMICS_ALWAYS) || defined(CONFIG_MODULES)
#define __ARM64_IN_ATOMIC_IMPL
#include <asm/atomic_ll_sc.h>
#endif
