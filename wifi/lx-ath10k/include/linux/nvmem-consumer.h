/* Dummy nvmem-consumer header for ath10k on XNU */
#ifndef _LX_ATH10K_NVMEM_CONSUMER_H_
#define _LX_ATH10K_NVMEM_CONSUMER_H_

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct nvmem_cell;

static inline struct nvmem_cell *
devm_nvmem_cell_get(struct device *dev, const char *id)
{
	return ERR_PTR(-ENOENT);
}

static inline void *
nvmem_cell_read(struct nvmem_cell *cell, size_t *len)
{
	return ERR_PTR(-ENOENT);
}

#endif
