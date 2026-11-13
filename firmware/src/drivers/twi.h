/*
 * twi.h - TWI0 (I2C) host on PA2 and PA3, used for the IMU.
 *
 * A transfer is started with twi_read_register() or twi_write_register()
 * and then moved along by calling twi_task() from the main loop. Nothing
 * here waits, and a transfer that stops making progress fails after 10 ms.
 */
#ifndef TWI_H
#define TWI_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { TWI_IDLE, TWI_ACTIVE, TWI_DONE, TWI_FAILED } twi_result_t;

void twi_init(void);
/* One register write or a register read of up to six bytes. No busy waits. */
bool twi_read_register(uint8_t address, uint8_t reg, uint8_t count, uint32_t now_ms);
bool twi_write_register(uint8_t address, uint8_t reg, uint8_t value, uint32_t now_ms);
void twi_task(uint32_t now_ms);
twi_result_t twi_result(void);
uint8_t twi_data(uint8_t index);

#endif
