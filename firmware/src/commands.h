/*
 * commands.h - the serial command interface and everything the robot prints.
 *
 * main.c calls into this file from its main loop:
 *
 *   commands_poll()         reads one byte from the debug UART and runs a
 *                           command when a full line has arrived
 *   commands_poll_bridge()  does the same for object packets from the Wi-Fi bridge
 *   commands_after_tick()   prints motion events and one telemetry line,
 *                           once per 10 ms control tick
 *
 * None of these wait, so they cannot delay the control task.
 * The list of commands is in firmware/README.md and in the help text ("?").
 */
#ifndef COMMANDS_H
#define COMMANDS_H

#include <stdint.h>

#include "looptime.h"

/* timing points at the loop statistics that main.c keeps. The "t" command prints and resets them. */
void commands_init(looptime_t *timing);

void commands_poll(void);
void commands_poll_bridge(void);
void commands_after_tick(uint32_t start_ms, uint16_t period_us);

/* Print the startup lines. This one waits for the UART, so call it before the main loop starts. */
void commands_banner(uint8_t reset_flags);

/* Print one line of text on the debug UART. The line is dropped if the buffer is full. */
void commands_say(const char *text);

#endif
