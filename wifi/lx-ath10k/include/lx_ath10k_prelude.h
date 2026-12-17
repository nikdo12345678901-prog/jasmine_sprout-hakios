/*
 * Prelude for compiling unmodified Linux 7.0.14 ath10k against FreeBSD 15.1 LinuxKPI + wifi/lx.
 */
#include <lx_prelude.h>
#include <linux/delay.h>
#include <linux/cleanup.h>
#include <linux/spinlock.h>

/* FreeBSD 15.1 LinuxKPI defines spinlock_irqsave guard but not spinlock_bh */
#ifndef cleanup_spinlock_bh_t
DEFINE_LOCK_GUARD_1(spinlock_bh, spinlock_t, spin_lock_bh(_T->lock), spin_unlock_bh(_T->lock));
#endif

static inline int
of_property_read_u8(const struct device_node *np, const char *propname, u8 *out_value)
{
	return -EINVAL;
}

static inline int
of_property_read_u8_array(const struct device_node *np, const char *propname, u8 *out_values, size_t sz)
{
	return -EINVAL;
}

static inline int
of_property_read_string_index(const struct device_node *np, const char *propname, int index, const char **output)
{
	return -EINVAL;
}
