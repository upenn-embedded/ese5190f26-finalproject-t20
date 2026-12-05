/* USART2 link to the ESP. */
#ifndef UART_H
#define UART_H

#include <robot/path.h>
#include <robot/state.h>
#include <stdint.h>

#define UART_BAUD    115200UL
#define DATA_BITS    8
#define PARITY       0
#define STOP_BITS    1
#define FLOW_CONTROL 0
#define UART_RX_PIN  PIN5_bm
#define UART_TX_PIN  PIN4_bm

void initialise_UART(void);
uint8_t uart_receive(void);
void uart_publish_pose(const RobotState *state, uint16_t sequence, const PathPoint *goal, uint16_t goal_index);

#endif
