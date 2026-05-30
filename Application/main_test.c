#include "bsp_uart0.h"
#include "usbh_ch340.h"

#include "gd32f4xx.h"

#define UART0_BAUDRATE 115200U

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
    uint8_t usb_rx[64];
    uint32_t usb_rx_len;
    uint32_t loop_count = 0;

    nvic_config();
    systick_1ms_config();

    uart0_init(UART0_BAUDRATE);
    uart0_write_text("\r\n[1] GD32F427 Start\r\n");

    ch340_host_init(UART0_BAUDRATE);
    
    uart0_write_text("[2] USB Init Done\r\n");

    while (1) {
        loop_count++;
        
        uart0_write_text("[3] Main Loop\r\n");
        
        ch340_host_process();
        
        if (loop_count % 1000 == 0) {
            uart0_write_text("[LOOP] count=1000\r\n");
        }

        if (ch340_read(usb_rx, sizeof(usb_rx), &usb_rx_len) == 0 && usb_rx_len > 0U) {
            uart0_write_text("[4] USB->UART\r\n");
            uart0_write(usb_rx, usb_rx_len);
        }

        while (uart0_get_byte(&byte) != 0) {
            uart0_write_text("[5] UART->USB\r\n");
            (void)ch340_write(&byte, 1U);
        }
    }
}

void USBFS_IRQHandler(void)
{
    uart0_write_text("[USB ISR]\r\n");
    ch340_usbfs_irqhandler();
}
