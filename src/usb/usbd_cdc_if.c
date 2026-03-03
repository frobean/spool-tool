/**
 * USB CDC Interface Implementation
 * Provides circular RX buffer for terminal input
 */

#include "usbd_cdc_if.h"
#include <string.h>

#define APP_RX_DATA_SIZE  2048
#define APP_TX_DATA_SIZE  2048

uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

extern USBD_HandleTypeDef hUsbDeviceFS;

// Circular buffer for USB RX (terminal commands)
#define USB_RX_BUFFER_SIZE 256
static uint8_t usb_rx_buffer[USB_RX_BUFFER_SIZE];
static volatile uint16_t usb_rx_head = 0;  // Write index (ISR/callback)
static volatile uint16_t usb_rx_tail = 0;  // Read index (main loop)

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t* pbuf, uint32_t *Len);

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS =
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS
};

static int8_t CDC_Init_FS(void)
{
  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
  return (USBD_OK);
}

static int8_t CDC_DeInit_FS(void)
{
  return (USBD_OK);
}

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  switch(cmd)
  {
    case CDC_SEND_ENCAPSULATED_COMMAND:
      break;

    case CDC_GET_ENCAPSULATED_RESPONSE:
      break;

    case CDC_SET_COMM_FEATURE:
      break;

    case CDC_GET_COMM_FEATURE:
      break;

    case CDC_CLEAR_COMM_FEATURE:
      break;

    case CDC_SET_LINE_CODING:
      break;

    case CDC_GET_LINE_CODING:
      break;

    case CDC_SET_CONTROL_LINE_STATE:
      break;

    case CDC_SEND_BREAK:
      break;

    default:
      break;
  }

  return (USBD_OK);
}

static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  // Copy received data into circular buffer
  // IMPORTANT: ISR only writes usb_rx_head, never usb_rx_tail (avoid race)
  for (uint32_t i = 0; i < *Len; i++) {
    uint16_t next_head = (usb_rx_head + 1) % USB_RX_BUFFER_SIZE;

    // If buffer full, drop new byte (not old)
    // This avoids race condition with main loop reading tail
    if (next_head == usb_rx_tail) {
      // Buffer full - drop this byte and remaining bytes
      break;
    }

    usb_rx_buffer[usb_rx_head] = Buf[i];
    usb_rx_head = next_head;
  }

  // Re-arm USB RX for next packet
  USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
  USBD_CDC_ReceivePacket(&hUsbDeviceFS);
  return (USBD_OK);
}

uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;

  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
  if (hcdc->TxState != 0){
    return USBD_BUSY;
  }

  USBD_CDC_SetTxBuffer(&hUsbDeviceFS, Buf, Len);
  result = USBD_CDC_TransmitPacket(&hUsbDeviceFS);

  return result;
}

/**
 * Check if USB RX buffer has data available
 * @return Number of bytes available
 */
uint16_t CDC_RxAvailable(void)
{
  if (usb_rx_head >= usb_rx_tail) {
    return usb_rx_head - usb_rx_tail;
  } else {
    return USB_RX_BUFFER_SIZE - usb_rx_tail + usb_rx_head;
  }
}

/**
 * Read one byte from USB RX buffer
 * @return Byte read, or 0 if buffer empty
 */
uint8_t CDC_RxRead(void)
{
  if (usb_rx_tail == usb_rx_head) {
    return 0;  // Buffer empty
  }

  uint8_t data = usb_rx_buffer[usb_rx_tail];
  usb_rx_tail = (usb_rx_tail + 1) % USB_RX_BUFFER_SIZE;
  return data;
}
