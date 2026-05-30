#ifndef USBH_CH340_H
#define USBH_CH340_H

#include <stdint.h>

#define CH340_DEFAULT_BAUDRATE 115200U

typedef enum {
    CH340_STATE_IDLE = 0,
    CH340_STATE_ATTACHED,
    CH340_STATE_READY,
    CH340_STATE_ERROR
} ch340_state_t;

void ch340_host_init(uint32_t baudrate);
void ch340_host_process(void);
ch340_state_t ch340_host_state(void);
void ch340_on_endpoints_found(uint8_t bulk_in_ep, uint16_t bulk_in_mps,
                              uint8_t bulk_out_ep, uint16_t bulk_out_mps);
int ch340_read(uint8_t *buffer, uint32_t buffer_len, uint32_t *read_len);
int ch340_write(const uint8_t *data, uint32_t len);
void ch340_usbfs_irqhandler(void);
uint8_t ch340_get_req_state(void);

#endif
