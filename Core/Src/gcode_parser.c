#include "gcode_parser.h"
#include "uart.h"
#include "Move_to.h"
#include "Pen_up_down.h"
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

void Gcode_Parser_Init(void) {
    Stepper_Enable(1);       // Bật nguồn driver động cơ bước
    Pen_up_down(PEN_UP);     // Nhấc bút lên
    Set_Home_Position();     // Reset tọa độ về (0,0)
}

void Gcode_Parse_Line(char *line) {
    // 1. Bỏ qua khoảng trắng đầu dòng
    while (*line && isspace((unsigned char)*line)) line++;

    // 2. Bỏ qua dòng rỗng hoặc comment (; hoặc ( hoặc #)
    if (*line == '\0' || *line == ';' || *line == '(' || *line == '#') {
        UART_Send_OK();
        return;
    }

    // Cắt bỏ phần comment phía sau dấu ';' nếu có
    char *semicolon = strchr(line, ';');
    if (semicolon) *semicolon = '\0';

    int g_code = -1;
    int m_code = -1;
    float new_x = current_X_mm;
    float new_y = current_Y_mm;
    uint8_t has_x = 0;
    uint8_t has_y = 0;
    uint8_t has_z = 0;
    float z_val = 0.0f;

    char *p = line;
    while (*p) {
        while (*p && isspace((unsigned char)*p)) p++;
        if (!*p) break;

        char c = (char)toupper((unsigned char)*p);
        p++;

        if (c == 'G') {
            g_code = (int)strtol(p, &p, 10);
        } else if (c == 'M') {
            m_code = (int)strtol(p, &p, 10);
        } else if (c == 'X') {
            new_x = strtof(p, &p);
            has_x = 1;
        } else if (c == 'Y') {
            new_y = strtof(p, &p);
            has_y = 1;
        } else if (c == 'Z') {
            z_val = strtof(p, &p);
            has_z = 1;
        } else if (c == 'F' || c == 'S' || c == 'P') {
            // Bỏ qua tham số tốc độ/thời gian chờ
            strtof(p, &p);
        } else {
            p++;
        }
    }

    // --- Xử lý các lệnh M ---
    if (m_code == 2 || m_code == 30) {
        // Kết thúc bản vẽ: Nhấc bút, về gốc (0,0), ngắt điện động cơ để hạ nhiệt
        Pen_up_down(PEN_UP);
        Move_To_MM(0.0f, 0.0f);
        Stepper_Enable(0);
        UART_Send_OK();
        return;
    } else if (m_code == 17) {
        Stepper_Enable(1); // Bật động cơ
        UART_Send_OK();
        return;
    } else if (m_code == 18 || m_code == 84) {
        Stepper_Enable(0); // Tắt động cơ
        UART_Send_OK();
        return;
    }

    // --- Xử lý các lệnh G ---
    if (g_code == 92) {
        // G92: Thiết lập vị trí hiện tại là gốc tọa độ (0, 0)
        Set_Home_Position();
        UART_Send_OK();
        return;
    } else if (g_code == 21 || g_code == 90) {
        // G21 (đơn vị mm), G90 (tọa độ tuyệt đối)
        UART_Send_OK();
        return;
    }

    // Đảm bảo động cơ bật khi di chuyển
    Stepper_Enable(1);

    // Nếu dòng có lệnh Z -> Nâng/Hạ bút trước
    if (has_z) {
        if (z_val > 0.1f) {
            Pen_up_down(PEN_UP);
        } else {
            Pen_up_down(PEN_DOWN);
        }
    }

    // Nếu dòng có tọa độ X hoặc Y -> Di chuyển bàn/bút
    if (has_x || has_y) {
        Move_To_MM(new_x, new_y);
    }

    // Gửi tín hiệu OK về máy tính để nhận dòng tiếp theo
    UART_Send_OK();
}
