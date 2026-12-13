#ifndef INC_UART_H_
#define INC_UART_H_

#include "main.h"

#define UART_BUFFER_SIZE 128

extern UART_HandleTypeDef huart1;
extern volatile uint8_t gcode_line_ready;
extern char gcode_line_buffer[UART_BUFFER_SIZE];

void MX_USART1_UART_Init(void);
void MX_USB_DEVICE_Init(void);

void Comm_Init(void);
void Comm_Receive_Char(char c);
uint8_t Comm_Get_Line(char *out_line, uint16_t max_len);
void Comm_Send_String(const char *str);
void Comm_Send_OK(void);
void Comm_Send_Error(const char *msg);

#define UART_Init_Communication Comm_Init
#define UART_Send_String Comm_Send_String
#define UART_Send_OK Comm_Send_OK
#define UART_Send_Error Comm_Send_Error

#endif /* INC_UART_H_ */
