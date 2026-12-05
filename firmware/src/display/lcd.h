/* State display on the ST7735R LCD. */
#ifndef ROBOT_LCD_H
#define ROBOT_LCD_H

#include <robot/state.h>

void lcd_init(void);
/* Blocking full-screen redraw on state changes. Call only while motors are stopped. */
void lcd_show_state(RobotOp state);

#endif
