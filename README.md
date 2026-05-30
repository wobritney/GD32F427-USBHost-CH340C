# GD32F427VET6 USB Host CH340 UART Bridge

Keil 5 project skeleton for GD32F427VET6.

Function:

- USBFS on PA11/PA12 works as USB host.
- External CH340 USB-to-UART adapter is enumerated as a vendor-specific USB device.
- Bytes received from CH340 USB bulk IN are printed to UART0.
- Bytes received from UART0 PA10 are sent to CH340 USB bulk OUT.
- UART0 uses PA9 TX and PA10 RX, default `115200 8N1`.

## Directory

- `Application/main.c`: bridge task and system entry.
- `BSP/bsp_uart0.c`: UART0 init, IRQ receive ring, blocking transmit helper.
- `USB_CH340/usbh_ch340.c`: CH340 USB Host class driver, vendor init sequence, and bulk IN/OUT bridge rings.
- `MDK-ARM/GD32F427_USB_CH340_UART0.uvprojx`: Keil 5 project file.
- `Libraries/`: put GigaDevice libraries here.

## Library mapping

The Keil project now uses:

- GigaDevice DFP Pack: `C:/Users/chenchuanjiang/AppData/Local/Arm/Packs/GigaDevice/GD32F4xx_DFP/3.2.0`
- USB Host library reference: `D:/实验27 USB 鼠标键盘(Host)实验/Middlewares/USB/GD32F4xx_usb_library`

The local `Application/usb_conf.h` and `Application/usbh_conf.h` replace the demo application's config headers so this project does not depend on the demo `SYSTEM/delay` tree.

## Hardware notes

- PA11 = USBFS DM
- PA12 = USBFS DP
- PA9 = UART0 TX
- PA10 = UART0 RX
- USB host mode must provide VBUS 5 V to the CH340 module. If your board does not drive VBUS automatically, add a 5 V switch or enable pin in `main.c`.
- CH340 modules normally enumerate as vendor ID `0x1A86`, product ID `0x7523`.

## Build notes

Open:

```text
MDK-ARM/GD32F427_USB_CH340_UART0.uvprojx
```

Select target `GD32F427VET6`, confirm the device pack path, then build.

Current build verification:

```text
.\Objects\GD32F427_USB_CH340_UART0.axf - 0 Error(s), 0 Warning(s).
```
