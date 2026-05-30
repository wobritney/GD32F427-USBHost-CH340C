#ifndef BSP_UART0_H
#define BSP_UART0_H

#include <stdint.h>

void uart0_init(uint32_t baudrate);
int uart0_get_byte(uint8_t *byte);
void uart0_put_byte(uint8_t byte);
void uart0_write(const uint8_t *data, uint32_t len);
void uart0_write_text(const char *text);

#endif
