#include "bsp_uart0.h"

#include "gd32f4xx.h"
#include <stddef.h>

#define UART0_RX_BUFFER_SIZE 512U

static volatile uint8_t uart0_rx_buffer[UART0_RX_BUFFER_SIZE];
static volatile uint16_t uart0_rx_head;
static volatile uint16_t uart0_rx_tail;

static uint16_t next_index(uint16_t index)
{
    index++;
    if (index >= UART0_RX_BUFFER_SIZE) {
        index = 0U;
    }
    return index;
}

void uart0_init(uint32_t baudrate)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_USART0);

    gpio_af_set(GPIOA, GPIO_AF_7, GPIO_PIN_9 | GPIO_PIN_10);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_9 | GPIO_PIN_10);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_9 | GPIO_PIN_10);

    usart_deinit(USART0);
    usart_baudrate_set(USART0, baudrate);
    usart_word_length_set(USART0, USART_WL_8BIT);
    usart_stop_bit_set(USART0, USART_STB_1BIT);
    usart_parity_config(USART0, USART_PM_NONE);
    usart_hardware_flow_rts_config(USART0, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART0, USART_CTS_DISABLE);
    usart_receive_config(USART0, USART_RECEIVE_ENABLE);
    usart_transmit_config(USART0, USART_TRANSMIT_ENABLE);

    nvic_irq_enable(USART0_IRQn, 2U, 0U);
    usart_interrupt_enable(USART0, USART_INT_RBNE);
    usart_enable(USART0);
}

int uart0_get_byte(uint8_t *byte)
{
    if (byte == NULL || uart0_rx_head == uart0_rx_tail) {
        return 0;
    }

    *byte = uart0_rx_buffer[uart0_rx_tail];
    uart0_rx_tail = next_index(uart0_rx_tail);
    return 1;
}

void uart0_put_byte(uint8_t byte)
{
    usart_data_transmit(USART0, byte);
    while (RESET == usart_flag_get(USART0, USART_FLAG_TBE)) {
    }
}

void uart0_write(const uint8_t *data, uint32_t len)
{
    if (data == NULL) {
        return;
    }

    while (len-- > 0U) {
        uart0_put_byte(*data++);
    }
}

void uart0_write_text(const char *text)
{
    if (text == NULL) {
        return;
    }

    while (*text != '\0') {
        uart0_put_byte((uint8_t)*text++);
    }
}

void USART0_IRQHandler(void)
{
    if (RESET != usart_interrupt_flag_get(USART0, USART_INT_FLAG_RBNE)) {
        uint16_t next;
        uint8_t data = (uint8_t)usart_data_receive(USART0);

        next = next_index(uart0_rx_head);
        if (next != uart0_rx_tail) {
            uart0_rx_buffer[uart0_rx_head] = data;
            uart0_rx_head = next;
        }
    }
}
