#ifndef TEST_TI_DRIVERS_NVS_H
#define TEST_TI_DRIVERS_NVS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NVS_STATUS_SUCCESS         (0)
#define NVS_STATUS_ERROR           (-1)
#define NVS_STATUS_UNDEFINEDCMD    (-2)
#define NVS_STATUS_TIMEOUT         (-3)
#define NVS_STATUS_INV_OFFSET      (-4)
#define NVS_STATUS_INV_ALIGNMENT   (-5)
#define NVS_STATUS_INV_SIZE        (-6)
#define NVS_STATUS_INV_WRITE       (-7)

#define NVS_WRITE_ERASE            (0x1)
#define NVS_WRITE_PRE_VERIFY       (0x2)
#define NVS_WRITE_POST_VERIFY      (0x4)

#define NVS_REGION_NOT_ADDRESSABLE ((void *)(~(0U)))

typedef struct
{
    void *custom;
} NVS_Params;

typedef struct
{
    void *regionBase;
    size_t regionSize;
    size_t sectorSize;
} NVS_Attrs;

struct NVS_Config_
{
    unsigned int id;
};

typedef struct NVS_Config_ *NVS_Handle;

void NVS_init(void);
void NVS_Params_init(NVS_Params *params);
NVS_Handle NVS_open(uint_least8_t index, NVS_Params *params);
void NVS_close(NVS_Handle handle);
void NVS_getAttrs(NVS_Handle handle, NVS_Attrs *attrs);
int_fast16_t NVS_read(NVS_Handle handle,
                      size_t offset,
                      void *buffer,
                      size_t bufferSize);
int_fast16_t NVS_write(NVS_Handle handle,
                       size_t offset,
                       void *buffer,
                       size_t bufferSize,
                       uint_fast16_t flags);
int_fast16_t NVS_erase(NVS_Handle handle, size_t offset, size_t size);

#endif                                                                         /* TEST_TI_DRIVERS_NVS_H */
