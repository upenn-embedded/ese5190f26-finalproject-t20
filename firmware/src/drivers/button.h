/*
 * button.h - the on-board button SW0 as the STOP button (SRS-12).
 *
 * A press brakes both motors from the pin interrupt, without waiting for
 * the main loop, and sets the motor lock. Only the console's guarded clear
 * command releases the lock, after the button is released and cliffs safe.
 */
#ifndef BUTTON_H
#define BUTTON_H

typedef enum {
    BUTTON_NONE = 0,
    BUTTON_STOPPED, /* this press set the lock */
} button_event_t;

void button_init(void);

/* Call once per 10 ms control tick. Debounces and reports each press once. */
button_event_t button_task(void);

#endif
