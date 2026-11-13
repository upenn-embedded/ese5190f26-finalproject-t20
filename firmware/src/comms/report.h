/*
 * report.h - the text lines the firmware sends on the debug UART.
 *
 * Pure C with no hardware access. commands.c sends these lines, the unit
 * tests check them, test/sim_log.c prints them from the motor model, and
 * tools/analyze.py reads the D and T lines of a recorded log.
 *
 * Every function appends one line, without the line ending, to a fmt_t.
 * A line starts with a letter that says what it is:
 *
 *   C,<nm per count>,<counts per wheel rev>,<duty max>,<control Hz>
 *   D,<ms>,<period us>,<mode>,<set L>,<set R>,<speed L>,<speed R>,<duty L>,<duty R>,<pos L>,<pos R>
 *   T,<periods>,<min us>,<max us>,<avg us>,<out of band>,<overruns>,<max exec us>,<dropped lines>
 *   E,<count L>,<count R>,<pos L mm>,<pos R mm>,<decode errors>     all four since the last "z"
 *   G,<kp q8>,<ki q8>,<kff q8>,<ff offset>
 *   R,<left mm>,<right mm>,<ms>
 *   W,<duty>,<speed L>,<speed R>
 *   F,<k q8>,<deadband>,<points used>
 *   # free text for people
 *
 * Speeds are in 0.1 mm/s, duty in PWM counts and positions in encoder counts
 * unless the field says mm.
 */
#ifndef REPORT_H
#define REPORT_H

#include <stdbool.h>
#include <stdint.h>

#include "drive.h"
#include "fit.h"
#include "fmt.h"
#include "looptime.h"
#include "pi.h"

void report_config(fmt_t *f);
void report_telemetry(fmt_t *f, uint32_t ms, uint16_t period_us, const drive_status_t *st);
void report_timing(fmt_t *f, const looptime_t *t, uint16_t dropped_lines);
void report_encoders(fmt_t *f, const drive_status_t *st, uint16_t errors);
void report_gains(fmt_t *f, const pi_gains_t *g);

/* The line for a motion event. Returns false for events that have no line of their own. */
bool report_event(fmt_t *f, const drive_event_t *ev);

/* The two lines that follow a finished sweep: the fit, and the command that applies it. */
void report_fit(fmt_t *f, const fit_result_t *fit);
void report_fit_hint(fmt_t *f, const fit_result_t *fit);

#endif
