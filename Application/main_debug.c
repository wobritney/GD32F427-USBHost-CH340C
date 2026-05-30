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

    nvic_config();
    systick_1ms_config();

    uart0_init(UART0_BAUDRATE);
    uart0_write_text("\r\n[DEBUG] Step 0: System Init OK\r\n");

    uart0_write_text("[DEBUG] Step 1: Calling ch340_host_init()...\r\n");
    uart0_write_text("[DEBUG] Step 2: memset ch340...\r\n");
    
    extern void test_ch340_init(void);
    test_ch340_init();
    
    uart0_write_text("[DEBUG] Step 3: USB Init Complete\r\n");

    while (1) {
        ch340_host_process();

        if (ch340_read(usb_rx, sizeof(usb_rx), &usb_rx_len) == 0 && usb_rx_len > 0U) {
            uart0_write(usb_rx, usb_rx_len);
        }

        while (uart0_get_byte(&byte) != 0) {
            (void)ch340_write(&byte, 1U);
        }
    }
}

void USBFS_IRQHandler(void)
{
    ch340_usbfs_irqhandler();
}
