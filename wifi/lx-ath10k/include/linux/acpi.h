/* Minimal ACPI stub header for non-ACPI ARM64 Qualcomm SNOC ath10k */
#ifndef _LX_ATH10K_ACPI_H_
#define _LX_ATH10K_ACPI_H_

#include <linux/types.h>

typedef void *acpi_handle;
typedef u32 acpi_status;
typedef char *acpi_string;
#define AE_OK 0
#define AE_ERROR 1
#define ACPI_FAILURE(s) ((s) != AE_OK)
#define ACPI_ALLOCATE_BUFFER ((size_t)-1)
#define ACPI_HANDLE(dev) ((acpi_handle)NULL)

#define ACPI_TYPE_INTEGER 1
#define ACPI_TYPE_PACKAGE 4

union acpi_object {
	u32 type;
	struct {
		u32 type;
		u64 value;
	} integer;
	struct {
		u32 type;
		u32 count;
		union acpi_object *elements;
	} package;
};

struct acpi_buffer {
	size_t length;
	void *pointer;
};

static inline acpi_status acpi_get_handle(acpi_handle p, const char *path, acpi_handle *ret) { return AE_ERROR; }
static inline acpi_status acpi_evaluate_object(acpi_handle h, const char *path, void *args, struct acpi_buffer *buf) { return AE_ERROR; }

#endif
