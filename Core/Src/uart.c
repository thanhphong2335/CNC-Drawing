#include "uart.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_interface.h"
#include <string.h>
#include <stdio.h>

UART_HandleTypeDef huart1;
USBD_HandleTypeDef USBD_Device;

static uint8_t rx_byte = 0;

#define RX_FIFO_SIZE 512
static char rx_fifo[RX_FIFO_SIZE];
static volatile uint16_t rx_fifo_head = 0;
static volatile uint16_t rx_fifo_tail = 0;

volatile uint8_t gcode_line_ready = 0;
char gcode_line_buffer[UART_BUFFER_SIZE];

void MX_USART1_UART_Init(void) {
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 115200;
    huart1.Init.WordLength = UART_WORDLENGTH_8B;
    huart1.Init.StopBits = UART_STOPBITS_1;
    huart1.Init.Parity = UART_PARITY_NONE;
    huart1.Init.Mode = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

void MX_USB_DEVICE_Init(void) {
    USBD_Init(&USBD_Device, &VCP_Desc, 0);
    USBD_RegisterClass(&USBD_Device, USBD_CDC_CLASS);
    USBD_CDC_RegisterInterface(&USBD_Device, &USBD_CDC_fops);
    USBD_Start(&USBD_Device);
}

void Comm_Init(void) {
    rx_fifo_head = 0;
    rx_fifo_tail = 0;
    gcode_line_ready = 0;

    // Khởi tạo UART1 dự phòng
    HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

    // Khởi tạo USB Device Virtual COM Port (Type-C)
    MX_USB_DEVICE_Init();

    // Gửi thông báo sẵn sàng
    Comm_Send_String("\r\nMini CNC Plotter Ready (Type-C & UART)\r\nok\r\n");
}

void Comm_Receive_Char(char c) {
    uint16_t next_head = (rx_fifo_head + 1) % RX_FIFO_SIZE;
    if (next_head != rx_fifo_tail) {
        rx_fifo[rx_fifo_head] = c;
        rx_fifo_head = next_head;
    }
}

uint8_t Comm_Get_Line(char *out_line, uint16_t max_len) {
    // 1. Kiểm tra xem trong FIFO có ký tự kết thúc dòng (\n hoặc \r) chưa
    uint16_t cur = rx_fifo_tail;
    uint8_t found = 0;
    while (cur != rx_fifo_head) {
        if (rx_fifo[cur] == '\n' || rx_fifo[cur] == '\r') {
            found = 1;
            break;
        }
        cur = (cur + 1) % RX_FIFO_SIZE;
    }
    if (!found) return 0;

    // 2. Trích xuất dòng hoàn chỉnh
    uint16_t idx = 0;
    while (rx_fifo_tail != rx_fifo_head) {
        char c = rx_fifo[rx_fifo_tail];
        rx_fifo_tail = (rx_fifo_tail + 1) % RX_FIFO_SIZE;
        if (c == '\n' || c == '\r') {
            if (idx > 0) {
                out_line[idx] = '\0';
                return 1;
            }
        } else {
            if (idx < max_len - 1) {
                out_line[idx++] = c;
            }
        }
    }
    if (idx > 0) {
        out_line[idx] = '\0';
        return 1;
    }
    return 0;
}

void Comm_Send_String(const char *str) {
    uint16_t len = (uint16_t)strlen(str);

    // 1. Gửi qua USB Type-C (Virtual COM Port)
    uint32_t retry = 200;
    while (CDC_Transmit_FS((uint8_t *)str, len) == USBD_BUSY && retry--) {
        HAL_Delay(1);
    }

    // 2. Gửi qua UART1
    HAL_UART_Transmit(&huart1, (uint8_t *)str, len, 100);
}

void Comm_Send_OK(void) {
    Comm_Send_String("ok\r\n");
}

void Comm_Send_Error(const char *msg) {
    char err_buf[64];
    snprintf(err_buf, sizeof(err_buf), "error: %s\r\n", msg);
    Comm_Send_String(err_buf);
    Comm_Send_OK();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) {
        Comm_Receive_Char((char)rx_byte);
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
    }
}
