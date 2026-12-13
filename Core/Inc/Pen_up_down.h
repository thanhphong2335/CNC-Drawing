#ifndef INC_PEN_UP_DOWN_H_
#define INC_PEN_UP_DOWN_H_

#include "main.h"

#define PEN_UP   1
#define PEN_DOWN 0

extern uint8_t current_pen_state;

void Pen_up_down(uint8_t lift);

#endif /* INC_PEN_UP_DOWN_H_ */
