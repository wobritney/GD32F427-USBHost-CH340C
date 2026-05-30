#ifndef __USB_CONF_H
#define __USB_CONF_H

#include "gd32f4xx.h"
#include <stddef.h>

#ifndef USE_USB_FS
#define USE_USB_FS
#endif
#define USB_FS_CORE
#define USE_HOST_MODE

#define USB_RX_FIFO_FS_SIZE       128
#define USB_HTX_NPFIFO_FS_SIZE    96
#define USB_HTX_PFIFO_FS_SIZE     96

#define USBFS_SOF_OUTPUT          0
#define USBFS_LOW_POWER           0

#define __ALIGN_BEGIN
#define __ALIGN_END

#endif
