/*
 * mcp23s08.h
 *
 *  Created on: Dec 9, 2026
 *      Author: wiktor
 */

#ifndef MCP23S08_H
#define MCP23S08_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
	EXPANDER_OK,
	EXPANDER_ERROR_INVALID_ARGUMENT,
	EXPANDER_ERROR_TIMEOUT,
	EXPANDER_ERROR_UNKNOWN
}ExpanderStatus;

typedef enum {
	EXPANDER_GPIO_OUTPUT,
	EXPANDER_GPIO_INPUT,
}EXPANDER_GPIO_MODE;

typedef enum {
	GP0,
	GP1,
	GP2,
	GP3,
	GP4,
	GP5,
	GP6,
	GP7,
}EXPANDER_GPIO_PIN;

typedef enum {
	EXPANDER_LOW,
	EXPANDER_HIGH,
}GPIO_STATE;

void expander_init(void);
ExpanderStatus expander_set_sequential_mode(const uint8_t hardware_address, bool enabled);
ExpanderStatus expander_pin_mode(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, EXPANDER_GPIO_MODE mode);
ExpanderStatus expander_digital_write(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, GPIO_STATE state);
ExpanderStatus expander_digital_read(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, GPIO_STATE *state);
ExpanderStatus expander_write_port(const uint8_t hardware_address, const uint8_t settings);
ExpanderStatus expander_read_port(const uint8_t hardware_address, uint8_t *buffer);

#endif /* MCP23S08_H */
