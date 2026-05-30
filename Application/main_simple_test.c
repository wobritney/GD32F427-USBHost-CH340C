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
    uint32_t loop_count = 0;

    nvic_config();
    systick_1ms_config();

    uart0_init(UART0_BAUDRATE);
    uart0_write_text("\r\n[TEST 1] System Init OK\r\n");
    
    uart0_write_text("[TEST 2] UART0 working\r\n");

    uart0_write_text("[TEST 3] Calling ch340_host_init()...\r\n");
    ch340_host_init(UART0_BAUDRATE);
    uart0_write_text("[TEST 4] ch340_host_init() returned\r\n");

    uart0_write_text("[TEST 5] Entering main loop...\r\n");

    while (1) {
        loop_count++;
        
        if (loop_count == 1) {
            uart0_write_text("[TEST 6] First loop iteration\r\n");
        }
        
        if (loop_count % 1000 == 0) {
            uart0_write_text("[TEST 7] Loop count=1000\r\n");
        }
        
        ch340_host_process();
        
        if (loop_count % 2000 == 0) {
            uart0_write_text("[TEST 8] ch340_host_process() called\r\n");
        }

        if (loop_count == 10) {
            uart0_write_text("[TEST 9] 10 loops completed\r\n");
        }
        
        if (loop_count == 100) {
            uart0_write_text("[TEST 10] 100 loops completed\r\n");
        }
    }
}

void USBFS_IRQHandler(void)
{
    uart0_write_text("[USB ISR]\r\n");
    ch340_usbfs_irqhandler();
}
