/*
 * Move_to.h
 *
 *  Created on: 9 thg 5, 2026
 *      Author: Thanh Phong
 */

#ifndef INC_MOVE_TO_H_
#define INC_MOVE_TO_H_

#include "main.h"

// --- THÔNG SỐ VÙNG VẼ VÀ ĐỘNG CƠ ---
#define BED_WIDTH_MM       38.0f       // Hành trình tối đa X (mm)
#define BED_HEIGHT_MM      38.0f       // Hành trình tối đa Y (mm)
#define MAX_X_STEPS        4150        // Số bước tối đa trục X
#define MAX_Y_STEPS        4150        // Số bước tối đa trục Y
#define STEPS_PER_MM       (4150.0f / 38.0f) // ~109.2105 bước/mm

extern int current_step_X;
extern int current_step_Y;
extern float current_X_mm;
extern float current_Y_mm;

// --- CÁC HÀM ĐIỀU KHIỂN CHUYỂN ĐỘNG ---
void Move_X_To(int target_step);
void Move_Y_To(int target_step);
void Move_to(int target_X, int target_Y);
void Move_To_MM(float target_x_mm, float target_y_mm);
void Set_Home_Position(void);
void Stepper_Enable(uint8_t enable);

#endif /* INC_MOVE_TO_H_ */
