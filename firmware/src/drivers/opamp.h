/*
 * opamp.h - OP1 of the analog signal conditioning block (OPAMP) as a
 * unity-gain buffer for the blade force sensor (FSR).
 *
 * The FSR divider is on PD4, which is OP1's positive input. OP1 copies that
 * voltage to its output pin PD5 with a low output impedance, so charging the
 * ADC's sample capacitor no longer pulls on the high-impedance divider.
 * adc.c reads both pins: PD5 for the force, PD4 to compare.
 *
 * AVR only. main() calls opamp_init() once, before adc_init(), which sets
 * PD4 and PD5 up as analog inputs. With FSR_USE_BUFFER at 0 in config.h the
 * whole OPAMP block stays off and only PD4 is used.
 */
#ifndef OPAMP_H
#define OPAMP_H

void opamp_init(void);

#endif
