#include "bsp_uart0.h"
#include "usbh_ch340.h"

#include "gd32f4xx.h"

#define UART0_BAUDRATE 115200U

extern volatile uint32_t systick_ms;

static void nvic_config(void)
{
    nvic_priority_group_set(NVIC_PRIGROUP_PRE2_SUB2);
}

static void systick_1ms_config(void)
{
    SysTick_Config(SystemCoreClock / 1000U);
}

int main(void)
{
    uint8_t byte;
    uint8_t usb_rx[1024];
    uint32_t usb_rx_len;
    uint32_t last_report = 0;

    uint32_t last_send = 0;

    nvic_config();
    systick_1ms_config();

    uart0_init(UART0_BAUDRATE);
    uart0_write_text("\r\nGD32F427 Start\r\n");

    ch340_host_init(UART0_BAUDRATE);

    while (1) {
        ch340_host_process();

        if (ch340_read(usb_rx, sizeof(usb_rx), &usb_rx_len) == 0 && usb_rx_len > 0U) {
            uart0_write(usb_rx, usb_rx_len);
        }

        while (uart0_get_byte(&byte) != 0) {
            (void)ch340_write(&byte, 1U);
        }

        /*if ((systick_ms - last_report) >= 5000) {
            last_report = systick_ms;
            ch340_state_t state = ch340_host_state();
            if (state == CH340_STATE_READY) {
                uart0_write_text("[CH340] READY\r\n");
            } else if (state == CH340_STATE_ATTACHED) {
                uart0_write_text("[CH340] ATTACHED\r\n");
            } else if (state == CH340_STATE_ERROR) {
                uart0_write_text("[CH340] ERROR\r\n");
            } else {
                uart0_write_text("[CH340] IDLE\r\n");
            }
        }

        if ((systick_ms - last_send) >= 5000) {
            last_send = systick_ms;
            if (ch340_host_state() == CH340_STATE_READY) {
                ch340_write((const uint8_t *)"1234", 4U);
                uart0_write_text("[SEND] 1234\r\n");
            }
        }*/
    }
}

void USBFS_IRQHandler(void)
{
    ch340_usbfs_irqhandler();
}
