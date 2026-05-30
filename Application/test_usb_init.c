#include "usbh_ch340.h"
#include "gd32f4xx.h"
#include "drv_usbh_int.h"
#include "usbh_core.h"
#include "usbh_enum.h"
#include "usbh_pipe.h"
#include "usbh_transc.h"
#include <string.h>

extern void uart0_write_text(const char *text);

void test_ch340_init(void)
{
    uart0_write_text("[DEBUG] Step 3: Inside test_ch340_init()\r\n");
    
    uart0_write_text("[DEBUG] Step 4: USB GPIO Config...\r\n");
    
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_11 | GPIO_PIN_12);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_11 | GPIO_PIN_12);
    gpio_af_set(GPIOA, GPIO_AF_10, GPIO_PIN_11 | GPIO_PIN_12);
    
    uart0_write_text("[DEBUG] Step 5: USB RCU Config...\r\n");
    
    rcu_pll48m_clock_config(RCU_PLL48MSRC_PLLQ);
    rcu_ck48m_clock_config(RCU_CK48MSRC_PLL48M);
    rcu_periph_clock_enable(RCU_USBFS);
    
    uart0_write_text("[DEBUG] Step 6: USB Intr Config...\r\n");
    
    nvic_irq_enable((uint8_t)USBFS_IRQn, 0U, 3U);
    
    uart0_write_text("[DEBUG] Step 7: Calling usbh_init()...\r\n");
    
    extern usb_core_driver usb_core;
    extern usbh_host usb_host;
    extern usbh_user_cb usb_user;
    
    usbh_init(&usb_host, &usb_core, USB_CORE_ENUM_FS, &usb_user);
    
    uart0_write_text("[DEBUG] Step 8: usbh_init() returned\r\n");
    
    extern usbh_class ch340_class;
    extern ch340_host_t ch340;
    
    memset(&ch340, 0, sizeof(ch340));
    ch340.baudrate = 115200;
    ch340.state = 0;
    
    (void)usbh_class_register(&usb_host, &ch340_class);
    
    uart0_write_text("[DEBUG] Step 9: All USB Init Complete\r\n");
}
