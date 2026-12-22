#ifndef TEST_RFQUEUE_H
#define TEST_RFQUEUE_H

#include <stdint.h>
#include <ti/drivers/rf/RF.h>

#define RF_QUEUE_DATA_ENTRY_HEADER_SIZE  8U

#define RF_QUEUE_QUEUE_ALIGN_PADDING(length) \
    (4U - (((length) + RF_QUEUE_DATA_ENTRY_HEADER_SIZE) % 4U))

#define RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(numEntries, dataSize, appendedBytes) \
    ((numEntries) * (RF_QUEUE_DATA_ENTRY_HEADER_SIZE + \
                     (dataSize) + (appendedBytes) + \
                     RF_QUEUE_QUEUE_ALIGN_PADDING((dataSize) + \
                                                  (appendedBytes))))

uint8_t RFQueue_nextEntry(void);
rfc_dataEntryGeneral_t *RFQueue_getDataEntry(void);
uint8_t RFQueue_defineQueue(dataQueue_t *queue,
                            uint8_t *buf,
                            uint16_t buf_len,
                            uint8_t numEntries,
                            uint16_t length);

#endif                                                                         /* TEST_RFQUEUE_H */
