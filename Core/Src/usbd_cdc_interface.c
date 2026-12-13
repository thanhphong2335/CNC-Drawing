#include "usbd_cdc_interface.h"
#include "uart.h"

extern USBD_HandleTypeDef USBD_Device;

#define APP_RX_DATA_SIZE  512
#define APP_TX_DATA_SIZE  512

static uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
static uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

static int8_t CDC_Init_FS(void)
{
  USBD_CDC_SetTxBuffer(&USBD_Device, UserTxBufferFS, 0);
  USBD_CDC_SetRxBuffer(&USBD_Device, UserRxBufferFS);
  return (USBD_OK);
}

static int8_t CDC_DeInit_FS(void)
{
  return (USBD_OK);
}

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t* pbuf, uint16_t length)
{
  return (USBD_OK);
}

static int8_t CDC_Receive_FS(uint8_t* Buf, uint32_t *Len)
{
  for (uint32_t i = 0; i < *Len; i++) {
    Comm_Receive_Char((char)Buf[i]);
  }
  USBD_CDC_SetRxBuffer(&USBD_Device, &Buf[0]);
  USBD_CDC_ReceivePacket(&USBD_Device);
  return (USBD_OK);
}

#include <string.h>

uint8_t CDC_Transmit_FS(uint8_t* Buf, uint16_t Len)
{
  uint8_t result = USBD_OK;
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)(USBD_Device.pClassData);
  if (hcdc == NULL) return USBD_FAIL;
  if (hcdc->TxState != 0) {
    return USBD_BUSY;
  }
  if (Len > APP_TX_DATA_SIZE) Len = APP_TX_DATA_SIZE;
  memcpy(UserTxBufferFS, Buf, Len);
  USBD_CDC_SetTxBuffer(&USBD_Device, UserTxBufferFS, Len);
  result = USBD_CDC_TransmitPacket(&USBD_Device);
  return result;
}

USBD_CDC_ItfTypeDef USBD_CDC_fops = 
{
  CDC_Init_FS,
  CDC_DeInit_FS,
  CDC_Control_FS,
  CDC_Receive_FS
};
