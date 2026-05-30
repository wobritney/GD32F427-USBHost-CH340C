#include "usbh_ch340.h"
#include "gd32f4xx.h"

extern void uart0_write_text(const char *text);

void test_before_call(void)
{
    uart0_write_text("  [TEST] Inside test_before_call()\r\n");
}

void test_after_call(void)
{
    uart0_write_text("  [TEST] Inside test_after_call()\r\n");
}
