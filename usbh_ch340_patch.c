// CH340C 0xA1 SERIAL_INIT 问题修复补丁
// 应用方法：替换 usbh_ch340.c 中的 ch340_class_requests() 函数

// ============================================================================
// 修复说明：
// 问题: req_state 停在 2 (CH340_REQ_STATE_SERIAL_INIT)
// 原因: CH340C 可能不接受 value=0, index=0 的 0xA1 参数
// 解决方案: 添加超时重试机制，并尝试不同的参数组合
// ============================================================================

static usbh_status ch340_class_requests(usbh_host *uhost)
{
    usbh_status status = USBH_BUSY;
    static uint8_t retry_count = 0;
    static uint8_t test_mode = 0;
    
    // 超时和重试逻辑
    if (ch340.req_state >= CH340_REQ_STATE_SERIAL_INIT && 
        ch340.req_state < CH340_REQ_STATE_DONE) {
        retry_count++;
        if (retry_count > 100) {  // 100次调用后超时（约1秒）
            retry_count = 0;
            test_mode++;
            if (test_mode > 4) {
                test_mode = 0;
                ch340.state = CH340_STATE_ERROR;
                return USBH_FAIL;
            }
        }
    }
    
    switch (ch340.req_state) {
    case CH340_REQ_STATE_INIT:
        retry_count = 0;
        test_mode = 0;
        ch340.req_state = CH340_REQ_STATE_READ_VERSION;
        break;
        
    case CH340_REQ_STATE_READ_VERSION:
        // 跳过版本读取，直接进行初始化
        // 有些CH340C模块可能不支持版本读取
        ch340.req_state = CH340_REQ_STATE_SERIAL_INIT;
        status = USBH_OK;
        break;
        
    case CH340_REQ_STATE_SERIAL_INIT:
        switch (test_mode) {
        case 0:
            // 尝试方案0: 标准参数 (0, 0)
            status = ch340_vendor_out(uhost, CH340_REQ_SERIAL_INIT, 0U, 0U);
            break;
        case 1:
            // 尝试方案1: 参数 (0x5018, 0)
            status = ch340_vendor_out(uhost, CH340_REQ_SERIAL_INIT, 0x5018U, 0U);
            break;
        case 2:
            // 尝试方案2: 参数 (0x0001, 0)
            status = ch340_vendor_out(uhost, CH340_REQ_SERIAL_INIT, 0x0001U, 0U);
            break;
        case 3:
            // 尝试方案3: 参数 (0, 0x00FF)
            status = ch340_vendor_out(uhost, CH340_REQ_SERIAL_INIT, 0U, 0xFFU);
            break;
        case 4:
            // 尝试方案4: 直接跳过初始化
            ch340.req_state = CH340_REQ_STATE_BAUD_1;
            status = USBH_OK;
            break;
        }
        
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_BAUD_1;
            retry_count = 0;
        }
        break;
        
    case CH340_REQ_STATE_BAUD_1:
        status = ch340_vendor_out(uhost, CH340_REQ_WRITE_REG, 0x1312U, 
                                  ch340_baud_divisor(ch340.baudrate));
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_BAUD_2;
        }
        break;
        
    case CH340_REQ_STATE_BAUD_2:
        status = ch340_vendor_out(uhost, CH340_REQ_WRITE_REG, 0x0F2CU, 0x0008U);
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_LCR;
        }
        break;
        
    case CH340_REQ_STATE_LCR:
        status = ch340_vendor_out(uhost, CH340_REQ_WRITE_REG,
                                  ((uint16_t)CH340_REG_LCR << 8) |
                                  CH340_LCR_ENABLE_RX | CH340_LCR_ENABLE_TX | CH340_LCR_CS8,
                                  0U);
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_BREAK1;
        }
        break;
        
    case CH340_REQ_STATE_BREAK1:
        status = ch340_vendor_out(uhost, CH340_REQ_WRITE_REG, 
                                  ((uint16_t)CH340_REG_BREAK1 << 8), 0U);
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_BREAK2;
        }
        break;
        
    case CH340_REQ_STATE_BREAK2:
        status = ch340_vendor_out(uhost, CH340_REQ_WRITE_REG,
                                  ((uint16_t)CH340_REG_BREAK2 << 8), 0U);
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_MODEM;
        }
        break;
        
    case CH340_REQ_STATE_MODEM:
        status = ch340_vendor_out(uhost, CH340_REQ_MODEM_CTRL,
                                  (uint16_t)~(CH340_CTRL_DTR | CH340_CTRL_RTS), 0U);
        if (status == USBH_OK) {
            ch340.req_state = CH340_REQ_STATE_DONE;
            ch340.state = CH340_STATE_READY;
        }
        break;
        
    case CH340_REQ_STATE_DONE:
        status = USBH_OK;
        break;
        
    default:
        ch340.state = CH340_STATE_ERROR;
        status = USBH_FAIL;
        break;
    }
    
    return status;
}

// ============================================================================
// 调试计数器（添加到文件顶部）
// ============================================================================

// 在 #include 之后，添加以下变量声明：
/*
volatile uint32_t g_usb_isr_count = 0;
volatile uint32_t g_vendor_out_count = 0;

// 修改 ch340_usbfs_irqhandler() 函数：
void ch340_usbfs_irqhandler(void)
{
    g_usb_isr_count++;
    (void)usbh_isr(&usb_core);
}

// 修改 ch340_vendor_out() 函数：
static usbh_status ch340_vendor_out(usbh_host *uhost, uint8_t request,
                                    uint16_t value, uint16_t index)
{
    g_vendor_out_count++;
    return ch340_control(uhost,
                         USB_TRX_OUT | USB_REQTYPE_VENDOR | USB_RECPTYPE_DEV,
                         request, value, index, NULL, 0U);
}
*/

// ============================================================================
// main.c 调试代码
// ============================================================================

// 在 main.c 的主循环中添加：
/*
extern volatile uint32_t g_usb_isr_count;
extern volatile uint32_t g_vendor_out_count;

while (1) {
    loop_count++;
    ch340_host_process();
    
    if (loop_count % 1000 == 0) {
        char buf[128];
        snprintf(buf, sizeof(buf),
                 "[DEBUG] ISR=%lu VOUT=%lu State=%d Mode=%d Retry=%d\r\n",
                 g_usb_isr_count,
                 g_vendor_out_count,
                 ch340_get_req_state(),
                 test_mode,
                 retry_count);
        uart0_write_text(buf);
    }
    
    // ... 其余代码
}
*/

// ============================================================================
// 快速测试：最简单的修复
// ============================================================================

// 如果想快速测试，可以只修改 SERIAL_INIT 部分：
/*
case CH340_REQ_STATE_SERIAL_INIT:
    // 直接跳到BAUD_1，测试CH340C是否真的需要0xA1
    ch340.req_state = CH340_REQ_STATE_BAUD_1;
    status = USBH_OK;
    break;
*/

// ============================================================================
// 使用说明
// ============================================================================

/*
1. 打开 usbh_ch340.c 文件
2. 找到 ch340_class_requests() 函数（约第318行）
3. 将整个函数替换为上述代码
4. 在文件顶部添加调试计数器变量
5. 修改 ch340_usbfs_irqhandler() 和 ch340_vendor_out() 函数
6. 在 main.c 中添加调试输出
7. 重新编译并烧录
8. 观察串口输出，查看 test_mode 和 retry_count 的值
9. 如果 State 最终变为 10 (READY)，说明修复成功！
*/

// ============================================================================
// 预期输出示例
// ============================================================================

/*
[DEBUG] ISR=12345 VOUT=1 State=2 Mode=0 Retry=1
[DEBUG] ISR=12350 VOUT=1 State=2 Mode=0 Retry=2
[DEBUG] ISR=12355 VOUT=1 State=2 Mode=0 Retry=50
[DEBUG] ISR=12400 VOUT=2 State=2 Mode=1 Retry=1  <- 尝试方案1
[DEBUG] ISR=12450 VOUT=3 State=2 Mode=2 Retry=1  <- 尝试方案2
[DEBUG] ISR=12500 VOUT=4 State=2 Mode=3 Retry=1  <- 尝试方案3
[DEBUG] ISR=12550 VOUT=5 State=3 Mode=0 Retry=0  <- 方案4有效，跳过SERIAL_INIT
[DEBUG] ISR=12600 VOUT=6 State=4 Mode=0 Retry=0  <- 继续BAUD配置
[DEBUG] ISR=12650 VOUT=7 State=5 Mode=0 Retry=0
[DEBUG] ISR=12700 VOUT=8 State=6 Mode=0 Retry=0
[DEBUG] ISR=12750 VOUT=9 State=7 Mode=0 Retry=0
[DEBUG] ISR=12800 VOUT=10 State=8 Mode=0 Retry=0
[DEBUG] ISR=12850 VOUT=11 State=9 Mode=0 Retry=0
[DEBUG] ISR=12900 VOUT=12 State=10 Mode=0 Retry=0 <- READY!
*/
