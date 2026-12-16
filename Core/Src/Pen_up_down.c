#include "Pen_up_down.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

// 1: UP, 0: DOWN, 255: Chưa xác định
uint8_t current_pen_state = 255;

void Pen_up_down(uint8_t lift) {
    if (lift == current_pen_state) {
        return; // Đang ở trạng thái này rồi, không cần đổi
    }

    if (lift == PEN_UP) {
        // Nâng bút (Servo góc UP)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PEN_UP_PWM);
        current_pen_state = PEN_UP;
    } else {
        // Hạ bút (Servo góc DOWN)
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PEN_DOWN_PWM);
        current_pen_state = PEN_DOWN;
    }
    HAL_Delay(180); // Đợi servo quay tới vị trí ổn định
}
