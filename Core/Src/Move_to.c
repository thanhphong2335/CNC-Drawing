/*
 * Move_to.c
 *
 *  Created on: 9 thg 5, 2026
 *      Author: Thanh Phong
 */

#include "Move_to.h"
#include "main.h"
#include <stdlib.h>
#include <math.h>

// Vị trí hiện tại theo số bước (step)
int current_step_X = 0;
int current_step_Y = 0;

// Vị trí hiện tại theo đơn vị milimet (mm)
float current_X_mm = 0.0f;
float current_Y_mm = 0.0f;

// Bật/tắt động cơ bước qua chân Enable (PA4)
// CNC Shield / A4988 Enable là Active LOW (0: Bật, 1: Tắt để tản nhiệt)
void Stepper_Enable(uint8_t enable) {
    if (enable) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET); // LOW: Kích hoạt driver
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);   // HIGH: Ngắt cấp điện
    }
}

// Reset vị trí hiện tại về gốc tọa độ (0, 0)
void Set_Home_Position(void) {
    current_step_X = 0;
    current_step_Y = 0;
    current_X_mm = 0.0f;
    current_Y_mm = 0.0f;
}

// ===========================================
// Di chuyển TRỤC X (Step: PA0 | Dir: PA1)
// ===========================================
void Move_X_To(int target_step) {
    if (target_step > MAX_X_STEPS) target_step = MAX_X_STEPS;
    if (target_step < 0) target_step = 0;

    int steps_to_move = target_step - current_step_X;
    if (steps_to_move == 0) return;

    if (steps_to_move > 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET); // Tiến
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET); // Lùi
        steps_to_move = -steps_to_move;
    }

    for (int i = 0; i < steps_to_move; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
        for (volatile int j = 0; j < 8000; j++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        for (volatile int j = 0; j < 8000; j++) { __NOP(); }
    }

    current_step_X = target_step;
    current_X_mm = (float)current_step_X / STEPS_PER_MM;
}

// ===========================================
// Di chuyển TRỤC Y (Step: PA2 | Dir: PA3)
// ===========================================
void Move_Y_To(int target_step) {
    if (target_step > MAX_Y_STEPS) target_step = MAX_Y_STEPS;
    if (target_step < 0) target_step = 0;

    int steps_to_move = target_step - current_step_Y;
    if (steps_to_move == 0) return;

    if (steps_to_move > 0) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET); // Tiến
    } else {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET); // Lùi
        steps_to_move = -steps_to_move;
    }

    for (int i = 0; i < steps_to_move; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        for (volatile int j = 0; j < 8000; j++) { __NOP(); }
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        for (volatile int j = 0; j < 8000; j++) { __NOP(); }
    }

    current_step_Y = target_step;
    current_Y_mm = (float)current_step_Y / STEPS_PER_MM;
}

// =======================================================
// Di chuyển phối hợp 2 trục X-Y dùng thuật toán Bresenham
// =======================================================
void Move_to(int target_X, int target_Y) {
    if (target_X > MAX_X_STEPS) target_X = MAX_X_STEPS;
    if (target_X < 0) target_X = 0;

    if (target_Y > MAX_Y_STEPS) target_Y = MAX_Y_STEPS;
    if (target_Y < 0) target_Y = 0;

    int dx = abs(target_X - current_step_X);
    int dy = abs(target_Y - current_step_Y);

    if (dx == 0 && dy == 0) return;

    int sx = (current_step_X < target_X) ? 1 : -1;
    int sy = (current_step_Y < target_Y) ? 1 : -1;

    if (sx == 1) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);
    else         HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET);

    if (sy == 1) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_SET);
    else         HAL_GPIO_WritePin(GPIOA, GPIO_PIN_3, GPIO_PIN_RESET);

    int err = (dx > dy ? dx : -dy) / 2;
    int e2;

    while (1) {
        if (current_step_X == target_X && current_step_Y == target_Y) break;

        e2 = err;
        int step_x_made = 0;
        int step_y_made = 0;

        if (e2 > -dx) {
            err -= dy;
            current_step_X += sx;
            step_x_made = 1;
        }

        if (e2 < dy) {
            err += dx;
            current_step_Y += sy;
            step_y_made = 1;
        }

        if (step_x_made) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);
        if (step_y_made) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);

        for (volatile int j = 0; j < 8000; j++) { __NOP(); }

        if (step_x_made) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
        if (step_y_made) HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);

        for (volatile int j = 0; j < 8000; j++) { __NOP(); }
    }

    current_X_mm = (float)current_step_X / STEPS_PER_MM;
    current_Y_mm = (float)current_step_Y / STEPS_PER_MM;
}

// =======================================================
// Di chuyển đến tọa độ thực tế (mm)
// =======================================================
void Move_To_MM(float target_x_mm, float target_y_mm) {
    if (target_x_mm < 0.0f) target_x_mm = 0.0f;
    if (target_x_mm > BED_WIDTH_MM) target_x_mm = BED_WIDTH_MM;

    if (target_y_mm < 0.0f) target_y_mm = 0.0f;
    if (target_y_mm > BED_HEIGHT_MM) target_y_mm = BED_HEIGHT_MM;

    int target_x_steps = (int)(target_x_mm * STEPS_PER_MM + 0.5f);
    int target_y_steps = (int)(target_y_mm * STEPS_PER_MM + 0.5f);

    Move_to(target_x_steps, target_y_steps);
}
