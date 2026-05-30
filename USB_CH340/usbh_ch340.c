#include "usbh_ch340.h"
#include "bsp_uart0.h"

#include "gd32f4xx.h"
#include "drv_usbh_int.h"
#include "usbh_core.h"
#include "usbh_enum.h"
#include "usbh_pipe.h"
#include "usbh_transc.h"
#include <stddef.h>
#include <string.h>

#define CH340_VID                 0x1A86U
#define CH340_PID                 0x7523U
#define CH340_VENDOR_CLASS        0xFFU

#define CMD_R                     0x95U
#define CMD_W                     0x9AU
#define CMD_C1                    0xA1U
#define CMD_C2                    0xA4U
#define CMD_C3                    0x5FU

#define CH341_CTO_D               0x20U
#define CH341_CTO_R               0x40U

#define CH341_L_D8                0x03U

#define CH340_RX_PACKET_SIZE      64U
#define CH340_TX_PACKET_SIZE      64U
#define CH340_RX_RING_SIZE        512U
#define CH340_TX_RING_SIZE        512U
#define CH340_DEFAULT_BAUDRATE    115200U

static void uint8_to_hex(uint8_t value, char *buf)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    buf[0] = hex_chars[(value >> 4) & 0xF];
    buf[1] = hex_chars[value & 0xF];
    buf[2] = '\0';
}

static void uint16_to_hex(uint16_t value, char *buf)
{
    static const char hex_chars[] = "0123456789ABCDEF";
    buf[0] = hex_chars[(value >> 12) & 0xF];
    buf[1] = hex_chars[(value >> 8) & 0xF];
    buf[2] = hex_chars[(value >> 4) & 0xF];
    buf[3] = hex_chars[value & 0xF];
    buf[4] = '\0';
}

static void uart0_debug_hex(const char *prefix, uint16_t value)
{
    char hex_buf[8];
    uart0_write_text(prefix);
    uint16_to_hex(value, hex_buf);
    uart0_write_text(hex_buf);
}

static void uart0_debug_hex8(const char *prefix, uint8_t value)
{
    char hex_buf[4];
    uart0_write_text(prefix);
    uint8_to_hex(value, hex_buf);
    uart0_write_text(hex_buf);
}

typedef enum {
    CH340_REQ_STATE_INIT = 0,
    CH340_REQ_STATE_CMD_C3_READ,
    CH340_REQ_STATE_SERIAL_INIT,
    CH340_REQ_STATE_DEFAULT_BAUD,
    CH340_REQ_STATE_DEFAULT_TIMEOUT,
    CH340_REQ_STATE_READ_REG,
    CH340_REQ_STATE_GET_STATUS,
    CH340_REQ_STATE_FLOW_CTRL1,
    CH340_REQ_STATE_SET_BAUD,
    CH340_REQ_STATE_SET_TIMEOUT,
    CH340_REQ_STATE_FLOW_CTRL2,
    CH340_REQ_STATE_MODEM,
    CH340_REQ_STATE_DONE,
    CH340_REQ_STATE_ERROR
} ch340_req_state_t;

typedef enum {
    CH340_XFER_IDLE = 0,
    CH340_XFER_RX_WAIT,
    CH340_XFER_TX_WAIT
} ch340_xfer_state_t;

typedef struct {
    uint8_t in_ep;
    uint8_t out_ep;
    uint8_t in_pipe;
    uint8_t out_pipe;
    uint16_t in_mps;
    uint16_t out_mps;
    uint32_t baudrate;
    uint8_t factor;
    uint8_t divisor;
    ch340_state_t state;
    ch340_req_state_t req_state;
    ch340_xfer_state_t rx_state;
    ch340_xfer_state_t tx_state;
    uint8_t setup_buf[2];
    uint8_t rx_packet[CH340_RX_PACKET_SIZE];
    uint8_t tx_packet[CH340_TX_PACKET_SIZE];
    uint16_t tx_len;
} ch340_host_t;

static usb_core_driver usb_core;
static usbh_host usb_host;
static ch340_host_t ch340;

static volatile uint8_t rx_ring[CH340_RX_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;
static volatile uint8_t tx_ring[CH340_TX_RING_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;

extern volatile uint32_t systick_ms;

static usbh_status ch340_class_init(usbh_host *uhost);
static void ch340_class_deinit(usbh_host *uhost);
static usbh_status ch340_class_requests(usbh_host *uhost);
static usbh_status ch340_class_machine(usbh_host *uhost);
static usbh_status ch340_class_sof(usbh_host *uhost);

static void usb_user_dev_init(void);
static void usb_user_dev_deinit(void);
static void usb_user_dev_attach(void);
static void usb_user_dev_reset(void);
static void usb_user_dev_detach(void);
static void usb_user_dev_over_currented(void);
static void usb_user_dev_speed_detected(uint32_t dev_speed);
static void usb_user_dev_devdesc_assigned(void *dev_desc);
static void usb_user_dev_address_set(void);
static void usb_user_dev_cfgdesc_assigned(usb_desc_config *cfg_desc, usb_desc_itf *itf_desc, usb_desc_ep *ep_desc);
static void usb_user_dev_mfc_str(void *mfc_str);
static void usb_user_dev_prod_str(void *prod_str);
static void usb_user_dev_seral_str(void *serial_str);
static void usb_user_dev_enumerated(void);
static usbh_user_status usb_user_dev_user_input(void);
static int usb_user_dev_user_app(void);
static void usb_user_dev_not_supported(void);
static void usb_user_dev_error(void);

static usbh_class ch340_class = {
    CH340_VENDOR_CLASS,
    ch340_class_init,
    ch340_class_deinit,
    ch340_class_requests,
    ch340_class_machine,
    ch340_class_sof,
    &ch340
};

static usbh_user_cb usb_user = {
    usb_user_dev_init,
    usb_user_dev_deinit,
    usb_user_dev_attach,
    usb_user_dev_reset,
    usb_user_dev_detach,
    usb_user_dev_over_currented,
    usb_user_dev_speed_detected,
    usb_user_dev_devdesc_assigned,
    usb_user_dev_address_set,
    usb_user_dev_cfgdesc_assigned,
    usb_user_dev_mfc_str,
    usb_user_dev_prod_str,
    usb_user_dev_seral_str,
    usb_user_dev_enumerated,
    usb_user_dev_user_input,
    usb_user_dev_user_app,
    usb_user_dev_not_supported,
    usb_user_dev_error
};

static uint16_t ring_next(uint16_t index, uint16_t size)
{
    index++;
    if (index >= size) {
        index = 0U;
    }
    return index;
}

static void rx_ring_put(uint8_t data)
{
    uint16_t next = ring_next(rx_head, CH340_RX_RING_SIZE);
    if (next != rx_tail) {
        rx_ring[rx_head] = data;
        rx_head = next;
    }
}

static int tx_ring_get(uint8_t *data)
{
    if (tx_head == tx_tail || data == NULL) {
        return 0;
    }

    *data = tx_ring[tx_tail];
    tx_tail = ring_next(tx_tail, CH340_TX_RING_SIZE);
    return 1;
}

static int tx_ring_put(uint8_t data)
{
    uint16_t next = ring_next(tx_head, CH340_TX_RING_SIZE);
    if (next == tx_tail) {
        return 0;
    }

    tx_ring[tx_head] = data;
    tx_head = next;
    return 1;
}

static usbh_status ch340_control(usbh_host *uhost, uint8_t request_type,
                                 uint8_t request, uint16_t value,
                                 uint16_t index, uint8_t *buffer,
                                 uint16_t length)
{
    if (CTL_IDLE == uhost->control.ctl_state) {
        uhost->control.setup.req = (usb_req) {
            .bmRequestType = request_type,
            .bRequest      = request,
            .wValue        = value,
            .wIndex        = index,
            .wLength       = length
        };

        usbh_ctlstate_config(uhost, buffer, length);
    }

    return usbh_ctl_handler(uhost);
}

static usbh_status ch340_vendor_out(usbh_host *uhost, uint8_t request,
                                    uint16_t value, uint16_t index)
{
    return ch340_control(uhost,
                         USB_TRX_OUT | USB_REQTYPE_VENDOR | USB_RECPTYPE_DEV,
                         request, value, index, NULL, 0U);
}

static usbh_status ch340_vendor_in(usbh_host *uhost, uint8_t request,
                                   uint16_t value, uint16_t index,
                                   uint8_t *buffer, uint16_t length)
{
    return ch340_control(uhost,
                         USB_TRX_IN | USB_REQTYPE_VENDOR | USB_RECPTYPE_DEV,
                         request, value, index, buffer, length);
}

static int ch340_calc_factor_divisor(uint32_t baudrate, uint8_t *factor, uint8_t *divisor)
{
    uint8_t a;
    uint8_t b;
    uint32_t c;

    switch (baudrate) {
    case 921600U:
        a = 0xF3U;
        b = 7U;
        break;
    case 307200U:
        a = 0xD9U;
        b = 7U;
        break;
    default:
        if (baudrate > 6000000U / 255U) {
            b = 3U;
            c = 6000000U;
        } else if (baudrate > 750000U / 255U) {
            b = 2U;
            c = 750000U;
        } else if (baudrate > 93750U / 255U) {
            b = 1U;
            c = 93750U;
        } else {
            b = 0U;
            c = 11719U;
        }
        a = (uint8_t)(c / baudrate);
        if (a == 0U || a == 0xFFU) {
            return -1;
        }
        if ((c / a - baudrate) > (baudrate - c / (a + 1U))) {
            a++;
        }
        a = (uint8_t)(256U - a);
        break;
    }

    *factor = a;
    *divisor = b;

    uart0_write_text("[CH340_DEBUG] baudrate=");
    char baud_buf[8];
    uint32_t bv = baudrate;
    for (int i = 5; i >= 0; i--) {
        baud_buf[i] = '0' + (bv % 10);
        bv /= 10;
    }
    baud_buf[6] = '\0';
    uart0_write_text(baud_buf);
    uart0_write_text(" factor=");
    uart0_debug_hex8("", *factor);
    uart0_write_text(" divisor=");
    uart0_debug_hex8("", *divisor);
    uart0_write_text("\r\n");

    return 0;
}

static void usb_gpio_config_local(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_11 | GPIO_PIN_12);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_MAX, GPIO_PIN_11 | GPIO_PIN_12);
    gpio_af_set(GPIOA, GPIO_AF_10, GPIO_PIN_11 | GPIO_PIN_12);
}

static void usb_rcu_config_local(void)
{
    rcu_pll48m_clock_config(RCU_PLL48MSRC_PLLQ);
    rcu_ck48m_clock_config(RCU_CK48MSRC_PLL48M);
    rcu_periph_clock_enable(RCU_USBFS);
}

static void usb_intr_config_local(void)
{
    nvic_irq_enable((uint8_t)USBFS_IRQn, 0U, 3U);
}

static usbh_status ch340_class_init(usbh_host *uhost)
{
    uint8_t interface;
    uint8_t ep_num;

    if ((uhost->dev_prop.dev_desc.idVendor != CH340_VID) ||
        (uhost->dev_prop.dev_desc.idProduct != CH340_PID)) {
        ch340.state = CH340_STATE_ERROR;
        return USBH_NOT_SUPPORTED;
    }

    interface = usbh_interface_find(&uhost->dev_prop, CH340_VENDOR_CLASS, 0xFFU, 0xFFU);
    if (interface == 0xFFU) {
        ch340.state = CH340_STATE_ERROR;
        return USBH_NOT_SUPPORTED;
    }

    usbh_interface_select(&uhost->dev_prop, interface);
    {
        uint32_t saved_baud = ch340.baudrate;
        uint8_t saved_factor = ch340.factor;
        uint8_t saved_divisor = ch340.divisor;
        memset(&ch340, 0, sizeof(ch340));
        ch340.baudrate = saved_baud;
        ch340.factor = saved_factor;
        ch340.divisor = saved_divisor;
    }
    ch340.state = CH340_STATE_ATTACHED;
    ch340.req_state = CH340_REQ_STATE_INIT;

    ep_num = USB_MIN(uhost->dev_prop.cfg_desc_set.itf_desc_set[uhost->dev_prop.cur_itf][0].itf_desc.bNumEndpoints,
                     USBH_MAX_EP_NUM);

    for (uint8_t i = 0U; i < ep_num; i++) {
        usb_desc_ep *ep = &uhost->dev_prop.cfg_desc_set.itf_desc_set[uhost->dev_prop.cur_itf][0].ep_desc[i];
        if ((ep->bmAttributes & USB_EPTYPE_MASK) != USB_EP_ATTR_BULK) {
            continue;
        }

        if ((ep->bEndpointAddress & 0x80U) != 0U) {
            ch340.in_ep = ep->bEndpointAddress;
            ch340.in_mps = ep->wMaxPacketSize;
            ch340.in_pipe = usbh_pipe_allocate(uhost->data, ch340.in_ep);
            usbh_pipe_create(uhost->data, &uhost->dev_prop, ch340.in_pipe, USB_EPTYPE_BULK, ch340.in_mps);
            usbh_pipe_toggle_set(uhost->data, ch340.in_pipe, 0U);
        } else {
            ch340.out_ep = ep->bEndpointAddress;
            ch340.out_mps = ep->wMaxPacketSize;
            ch340.out_pipe = usbh_pipe_allocate(uhost->data, ch340.out_ep);
            usbh_pipe_create(uhost->data, &uhost->dev_prop, ch340.out_pipe, USB_EPTYPE_BULK, ch340.out_mps);
            usbh_pipe_toggle_set(uhost->data, ch340.out_pipe, 0U);
        }
    }

    if (ch340.in_ep == 0U || ch340.out_ep == 0U) {
        ch340.state = CH340_STATE_ERROR;
        return USBH_FAIL;
    }

    return USBH_OK;
}

static void ch340_class_deinit(usbh_host *uhost)
{
    if (ch340.in_pipe != 0U) {
        usb_pipe_halt(uhost->data, ch340.in_pipe);
        usbh_pipe_free(uhost->data, ch340.in_pipe);
    }

    if (ch340.out_pipe != 0U) {
        usb_pipe_halt(uhost->data, ch340.out_pipe);
        usbh_pipe_free(uhost->data, ch340.out_pipe);
    }

    ch340.state = CH340_STATE_IDLE;
}

static usbh_status ch340_class_requests(usbh_host *uhost)
{
    usbh_status status = USBH_BUSY;

    switch (ch340.req_state) {

    case CH340_REQ_STATE_INIT:
        uart0_write_text("[CH340_DEBUG] INIT -> CMD_C3_READ\r\n");
        ch340.req_state = CH340_REQ_STATE_CMD_C3_READ;
        break;

    case CH340_REQ_STATE_CMD_C3_READ:
        uart0_write_text("[CH340_DEBUG] CMD_C3(0x5F) IN value=0 index=0\r\n");
        status = ch340_vendor_in(uhost, CMD_C3, 0x0000U, 0x0000U, ch340.setup_buf, 2U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] CMD_C3_READ OK data=");
            uart0_debug_hex8("", ch340.setup_buf[0]);
            uart0_write_text(" ");
            uart0_debug_hex8("", ch340.setup_buf[1]);
            uart0_write_text("\r\n");
            ch340.req_state = CH340_REQ_STATE_SERIAL_INIT;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_SERIAL_INIT:
        uart0_write_text("[CH340_DEBUG] CMD_C1(0xA1) value=0 index=0\r\n");
        status = ch340_vendor_out(uhost, CMD_C1, 0x0000U, 0x0000U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] SERIAL_INIT OK\r\n");
            ch340.req_state = CH340_REQ_STATE_DEFAULT_BAUD;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_DEFAULT_BAUD:
        uart0_write_text("[CH340_DEBUG] CMD_W 0x1312=0xD982\r\n");
        status = ch340_vendor_out(uhost, CMD_W, 0x1312U, 0xD982U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] DEFAULT_BAUD OK\r\n");
            ch340.req_state = CH340_REQ_STATE_DEFAULT_TIMEOUT;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_DEFAULT_TIMEOUT:
        uart0_write_text("[CH340_DEBUG] CMD_W 0x0F2C=0x0007\r\n");
        status = ch340_vendor_out(uhost, CMD_W, 0x0F2CU, 0x0007U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] DEFAULT_TIMEOUT OK\r\n");
            ch340.req_state = CH340_REQ_STATE_READ_REG;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_READ_REG:
        uart0_write_text("[CH340_DEBUG] CMD_R(0x95) 0x2518 IN\r\n");
        status = ch340_vendor_in(uhost, CMD_R, 0x2518U, 0x0000U, ch340.setup_buf, 2U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] READ_REG OK data=");
            uart0_debug_hex8("", ch340.setup_buf[0]);
            uart0_write_text(" ");
            uart0_debug_hex8("", ch340.setup_buf[1]);
            uart0_write_text("\r\n");
            ch340.req_state = CH340_REQ_STATE_GET_STATUS;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_GET_STATUS:
        uart0_write_text("[CH340_DEBUG] CMD_R(0x95) 0x0706 IN (get_status)\r\n");
        status = ch340_vendor_in(uhost, CMD_R, 0x0706U, 0x0000U, ch340.setup_buf, 2U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] GET_STATUS OK data=");
            uart0_debug_hex8("", ch340.setup_buf[0]);
            uart0_write_text(" ");
            uart0_debug_hex8("", ch340.setup_buf[1]);
            uart0_write_text("\r\n");
            ch340.req_state = CH340_REQ_STATE_FLOW_CTRL1;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_FLOW_CTRL1:
        uart0_write_text("[CH340_DEBUG] CMD_W 0x2727=0x0000\r\n");
        status = ch340_vendor_out(uhost, CMD_W, 0x2727U, 0x0000U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] FLOW_CTRL1 OK\r\n");
            ch340.req_state = CH340_REQ_STATE_SET_BAUD;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_SET_BAUD:
    {
        uint8_t reg_value = CH341_L_D8 | 0xC0U;
        uint8_t reg_count = 0x9CU;
        uint16_t value = (uint16_t)reg_count | ((uint16_t)reg_value << 8);
        uint16_t index = 0x0080U | (uint16_t)ch340.divisor | ((uint16_t)ch340.factor << 8);

        uart0_write_text("[CH340_DEBUG] CMD_C1(0xA1) SET_BAUD value=");
        uart0_debug_hex("", value);
        uart0_write_text(" index=");
        uart0_debug_hex("", index);
        uart0_write_text("\r\n");

        status = ch340_vendor_out(uhost, CMD_C1, value, index);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] SET_BAUD OK\r\n");
            ch340.req_state = CH340_REQ_STATE_SET_TIMEOUT;
            status = USBH_BUSY;
        }
        break;
    }

    case CH340_REQ_STATE_SET_TIMEOUT:
    {
        uint16_t timeout = 76800U / ch340.baudrate;
        if (timeout < 0x07U) {
            timeout = 0x07U;
        }
        uart0_write_text("[CH340_DEBUG] CMD_W 0x0F2C timeout=");
        uart0_debug_hex("", timeout);
        uart0_write_text("\r\n");

        status = ch340_vendor_out(uhost, CMD_W, 0x0F2CU, timeout);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] SET_TIMEOUT OK\r\n");
            ch340.req_state = CH340_REQ_STATE_FLOW_CTRL2;
            status = USBH_BUSY;
        }
        break;
    }

    case CH340_REQ_STATE_FLOW_CTRL2:
        uart0_write_text("[CH340_DEBUG] CMD_W 0x2727=0x0000\r\n");
        status = ch340_vendor_out(uhost, CMD_W, 0x2727U, 0x0000U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] FLOW_CTRL2 OK\r\n");
            ch340.req_state = CH340_REQ_STATE_MODEM;
            status = USBH_BUSY;
        }
        break;

    case CH340_REQ_STATE_MODEM:
    {
        uint16_t modem_val = (uint16_t)(uint8_t)(~(CH341_CTO_D | CH341_CTO_R));
        uart0_write_text("[CH340_DEBUG] CMD_C2(0xA4) MODEM val=");
        uart0_debug_hex("", modem_val);
        uart0_write_text("\r\n");

        status = ch340_vendor_out(uhost, CMD_C2, modem_val, 0x0000U);
        if (status == USBH_OK) {
            uart0_write_text("[CH340_DEBUG] MODEM OK -> READY\r\n");
            ch340.req_state = CH340_REQ_STATE_DONE;
            ch340.state = CH340_STATE_READY;
            status = USBH_BUSY;
        }
        break;
    }

    case CH340_REQ_STATE_DONE:
        uart0_write_text("[CH340_DEBUG] DONE\r\n");
        status = USBH_OK;
        break;

    default:
        ch340.state = CH340_STATE_ERROR;
        status = USBH_FAIL;
        break;
    }

    return status;
}

static void ch340_rx_push_packet(uint32_t len)
{
    if (len > sizeof(ch340.rx_packet)) {
        len = sizeof(ch340.rx_packet);
    }

    for (uint32_t i = 0U; i < len; i++) {
        rx_ring_put(ch340.rx_packet[i]);
    }
}

static void ch340_tx_fill_packet(void)
{
    ch340.tx_len = 0U;
    while (ch340.tx_len < ch340.out_mps && ch340.tx_len < sizeof(ch340.tx_packet)) {
        if (!tx_ring_get(&ch340.tx_packet[ch340.tx_len])) {
            break;
        }
        ch340.tx_len++;
    }
}

static usbh_status ch340_class_machine(usbh_host *uhost)
{
    usb_core_driver *udev = (usb_core_driver *)uhost->data;

    if (ch340.state != CH340_STATE_READY) {
        return USBH_OK;
    }

    switch (ch340.rx_state) {
    case CH340_XFER_IDLE:
        usbh_data_recev(udev, ch340.rx_packet, ch340.in_pipe, ch340.in_mps);
        ch340.rx_state = CH340_XFER_RX_WAIT;
        break;

    case CH340_XFER_RX_WAIT:
        if (usbh_urbstate_get(udev, ch340.in_pipe) == URB_DONE) {
            uint32_t rx_len = usbh_xfercount_get(udev, ch340.in_pipe);
            ch340_rx_push_packet(rx_len);
            ch340.rx_state = CH340_XFER_IDLE;
        } else if (usbh_urbstate_get(udev, ch340.in_pipe) == URB_STALL) {
            (void)usbh_clrfeature(uhost, ch340.in_ep, ch340.in_pipe);
            ch340.rx_state = CH340_XFER_IDLE;
        } else if (usbh_urbstate_get(udev, ch340.in_pipe) == URB_ERROR) {
            ch340.rx_state = CH340_XFER_IDLE;
        }
        break;

    default:
        ch340.rx_state = CH340_XFER_IDLE;
        break;
    }

    switch (ch340.tx_state) {
    case CH340_XFER_IDLE:
        ch340_tx_fill_packet();
        if (ch340.tx_len > 0U) {
            uart0_write_text("[CH340_DEBUG] TX len=");
            char len_buf[3];
            len_buf[0] = '0' + (ch340.tx_len / 10);
            len_buf[1] = '0' + (ch340.tx_len % 10);
            len_buf[2] = '\0';
            uart0_write_text(len_buf);
            uart0_write_text(" data=");
            for (uint16_t i = 0; i < ch340.tx_len; i++) {
                uart0_debug_hex8("", ch340.tx_packet[i]);
                uart0_write_text(" ");
            }
            uart0_write_text("\r\n");
            usbh_data_send(udev, ch340.tx_packet, ch340.out_pipe, ch340.tx_len);
            ch340.tx_state = CH340_XFER_TX_WAIT;
        }
        break;

    case CH340_XFER_TX_WAIT:
        if (usbh_urbstate_get(udev, ch340.out_pipe) == URB_DONE) {
            uart0_write_text("[CH340_DEBUG] TX DONE\r\n");
            ch340.tx_state = CH340_XFER_IDLE;
        } else if (usbh_urbstate_get(udev, ch340.out_pipe) == URB_STALL) {
            (void)usbh_clrfeature(uhost, ch340.out_ep, ch340.out_pipe);
            ch340.tx_state = CH340_XFER_IDLE;
        } else if (usbh_urbstate_get(udev, ch340.out_pipe) == URB_ERROR) {
            ch340.tx_state = CH340_XFER_IDLE;
        }
        break;

    default:
        ch340.tx_state = CH340_XFER_IDLE;
        break;
    }

    return USBH_OK;
}

static usbh_status ch340_class_sof(usbh_host *uhost)
{
    (void)uhost;
    return USBH_OK;
}

void ch340_host_init(uint32_t baudrate)
{
    memset(&ch340, 0, sizeof(ch340));
    memset(&usb_core, 0, sizeof(usb_core));
    memset(&usb_host, 0, sizeof(usb_host));

    ch340.baudrate = baudrate;
    ch340_calc_factor_divisor(baudrate, &ch340.factor, &ch340.divisor);
    ch340.state = CH340_STATE_IDLE;
    rx_head = rx_tail = tx_head = tx_tail = 0U;

    usb_gpio_config_local();
    usb_rcu_config_local();
    usb_intr_config_local();

    usbh_init(&usb_host, &usb_core, USB_CORE_ENUM_FS, &usb_user);
    (void)usbh_class_register(&usb_host, &ch340_class);
}

void ch340_host_process(void)
{
    usbh_core_task(&usb_host);
}

ch340_state_t ch340_host_state(void)
{
    return ch340.state;
}

void ch340_on_endpoints_found(uint8_t bulk_in_ep, uint16_t bulk_in_mps,
                              uint8_t bulk_out_ep, uint16_t bulk_out_mps)
{
    (void)bulk_in_ep;
    (void)bulk_in_mps;
    (void)bulk_out_ep;
    (void)bulk_out_mps;
}

int ch340_read(uint8_t *buffer, uint32_t buffer_len, uint32_t *read_len)
{
    uint32_t count = 0U;

    if (read_len != NULL) {
        *read_len = 0U;
    }

    if (buffer == NULL || buffer_len == 0U) {
        return -1;
    }

    while (count < buffer_len && rx_tail != rx_head) {
        buffer[count++] = rx_ring[rx_tail];
        rx_tail = ring_next(rx_tail, CH340_RX_RING_SIZE);
    }

    if (read_len != NULL) {
        *read_len = count;
    }

    return 0;
}

int ch340_write(const uint8_t *data, uint32_t len)
{
    uint32_t queued = 0U;

    if (data == NULL || ch340.state != CH340_STATE_READY) {
        return -1;
    }

    while (queued < len) {
        if (!tx_ring_put(data[queued])) {
            break;
        }
        queued++;
    }

    return (queued == len) ? 0 : -1;
}

void ch340_usbfs_irqhandler(void)
{
    (void)usbh_isr(&usb_core);
}

void usb_vbus_drive(uint8_t state)
{
    (void)state;
}

void usb_udelay(const uint32_t usec)
{
    volatile uint32_t ticks = (SystemCoreClock / 8000000U) * usec;
    while (ticks-- > 0U) {
    }
}

void usb_mdelay(const uint32_t msec)
{
    for (uint32_t i = 0U; i < msec; i++) {
        usb_udelay(1000U);
    }
}

static void usb_user_dev_init(void) {}
static void usb_user_dev_deinit(void) {}
static void usb_user_dev_attach(void) {}
static void usb_user_dev_reset(void) {}
static void usb_user_dev_detach(void) { ch340.state = CH340_STATE_IDLE; }
static void usb_user_dev_over_currented(void) {}
static void usb_user_dev_speed_detected(uint32_t dev_speed) { (void)dev_speed; }
static void usb_user_dev_devdesc_assigned(void *dev_desc) { (void)dev_desc; }
static void usb_user_dev_address_set(void) {}
static void usb_user_dev_cfgdesc_assigned(usb_desc_config *cfg_desc, usb_desc_itf *itf_desc, usb_desc_ep *ep_desc)
{
    (void)cfg_desc;
    (void)itf_desc;
    (void)ep_desc;
}
static void usb_user_dev_mfc_str(void *mfc_str) { (void)mfc_str; }
static void usb_user_dev_prod_str(void *prod_str) { (void)prod_str; }
static void usb_user_dev_seral_str(void *serial_str) { (void)serial_str; }
static void usb_user_dev_enumerated(void) {}
static usbh_user_status usb_user_dev_user_input(void) { return USR_IN_RESP_OK; }
static int usb_user_dev_user_app(void) { return 0; }
static void usb_user_dev_not_supported(void) { ch340.state = CH340_STATE_ERROR; }
static void usb_user_dev_error(void) { ch340.state = CH340_STATE_ERROR; }

uint8_t ch340_get_req_state(void)
{
    return (uint8_t)ch340.req_state;
}
