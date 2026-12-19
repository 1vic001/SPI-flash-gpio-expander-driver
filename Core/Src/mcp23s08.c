/*
 * mcp23s08.c
 *
 *  Created on: Dec 9, 2026
 *      Author: wiktor
 */
#include "mcp23s08.h"
#include "spi_driver.h"
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"

void expander_init() {
	  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

	  // PA15 -> CS
	  // set CS pin to high before configuring to avoid brief CS low
	  GPIOA->BSRR = GPIO_BSRR_BS15;

	  GPIOA->MODER &= ~GPIO_MODER_MODER15_Msk;
	  GPIOA->MODER |= (0b01 << GPIO_MODER_MODER15_Pos);

	  GPIOA->OTYPER &= ~GPIO_OTYPER_OT15;

	  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED15_Msk;

}

static void CS_LOW() {
	GPIOA->BSRR = GPIO_BSRR_BR15;
}

static void CS_HIGH() {
	GPIOA->BSRR = GPIO_BSRR_BS15;
}

static ExpanderStatus Expander_convert_spi_status(SPI_Status status) {

	switch (status) {
		case SPI_OK:
			return EXPANDER_OK;
		case SPI_ERROR_TIMEOUT:
			return EXPANDER_ERROR_TIMEOUT;
		case SPI_ERROR_INVALID_ARGUMENT:
			return EXPANDER_ERROR_INVALID_ARGUMENT;
		default:
			return EXPANDER_ERROR_UNKNOWN;
	}

}

static ExpanderStatus expander_write(const uint8_t hardware_address, const uint8_t r_address, const uint8_t byte) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (r_address > 0x0A) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	uint8_t control_byte = 0b01000000;

	control_byte |= ((hardware_address & 0b11) << 1);

	CS_LOW();

	ExpanderStatus expander_status = Expander_convert_spi_status(spi_transfer(control_byte, NULL));
	if (expander_status != EXPANDER_OK) {
		CS_HIGH();
		return expander_status;
	}

	expander_status = Expander_convert_spi_status(spi_transfer(r_address, NULL));
	if (expander_status != EXPANDER_OK) {
		CS_HIGH();
		return expander_status;
	}

	expander_status = Expander_convert_spi_status(spi_transfer(byte, NULL));
	if (expander_status != EXPANDER_OK) {
		CS_HIGH();
		return expander_status;
	}

	CS_HIGH();

	return EXPANDER_OK;
}

static ExpanderStatus expander_read(const uint8_t hardware_address, const uint8_t r_address, uint8_t *buffer, const uint32_t length) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (r_address > 0x0A) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (buffer == NULL || length == 0u || length > (0x0B - r_address)) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	uint8_t control_byte = 0b01000001;

	control_byte |= ((hardware_address & 0b11) << 1);

	CS_LOW();

	ExpanderStatus expander_status = Expander_convert_spi_status(spi_transfer(control_byte, NULL));
	if (expander_status != EXPANDER_OK) {
		CS_HIGH();
		return expander_status;
	}

	expander_status = Expander_convert_spi_status(spi_transfer(r_address, NULL));
	if (expander_status != EXPANDER_OK) {
		CS_HIGH();
		return expander_status;
	}

	for (uint32_t i = 0; i < length; i++) {
		expander_status = Expander_convert_spi_status(spi_transfer(0xFF, &buffer[i]));
		if (expander_status != EXPANDER_OK) {
			CS_HIGH();
			return expander_status;
		}
	}

	CS_HIGH();

	return EXPANDER_OK;
}

ExpanderStatus expander_set_sequential_mode(const uint8_t hardware_address, bool enabled) {
	uint8_t byte = 0;
	ExpanderStatus expander_status = expander_read(hardware_address, 0x05, &byte, sizeof(byte));
	if (expander_status != EXPANDER_OK) {
		return expander_status;
	}

	if (enabled) {
		byte &= ~(0b1 << 5u);
		expander_status = expander_write(hardware_address, 0x05, byte);
	} else {
		byte |= (0b1 << 5u);
		expander_status = expander_write(hardware_address, 0x05, byte);
	}

	return expander_status;
}

ExpanderStatus expander_pin_mode(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, EXPANDER_GPIO_MODE mode) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (pin < GP0 || pin > GP7) {
	    return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (mode < EXPANDER_GPIO_OUTPUT || mode > EXPANDER_GPIO_INPUT) {
	    return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	uint8_t byte = 0;
	ExpanderStatus expander_status = expander_read(hardware_address, 0x00, &byte, sizeof(byte));
	if (expander_status != EXPANDER_OK) {
		return expander_status;
	}

	if (mode == EXPANDER_GPIO_OUTPUT) {
		byte &= ~(1u << (uint8_t)(pin));
		expander_status = expander_write(hardware_address, 0x00, byte);
	} else {
		byte |= (1u << (uint8_t)(pin));
		expander_status = expander_write(hardware_address, 0x00, byte);
	}

	return expander_status;
}

ExpanderStatus expander_digital_write(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, GPIO_STATE state) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (pin < GP0 || pin > GP7) {
	    return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (state < EXPANDER_LOW || state > EXPANDER_HIGH) {
	    return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	uint8_t byte = 0;
	ExpanderStatus expander_status = expander_read(hardware_address, 0x0A, &byte, sizeof(byte));
	if (expander_status != EXPANDER_OK) {
		return expander_status;
	}

	if (state == EXPANDER_LOW) {
		byte &= ~(1u << (uint8_t)(pin));
		expander_status = expander_write(hardware_address, 0x0A, byte);
	} else {
		byte |= (1u << (uint8_t)(pin));
		expander_status = expander_write(hardware_address, 0x0A, byte);
	}

	return expander_status;
}

ExpanderStatus expander_digital_read(const uint8_t hardware_address, EXPANDER_GPIO_PIN pin, GPIO_STATE *state) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (pin < GP0 || pin > GP7) {
	    return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (state == NULL) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	uint8_t byte = 0;
	ExpanderStatus expander_status = expander_read(hardware_address, 0x09, &byte, sizeof(byte));
	if (expander_status != EXPANDER_OK) {
		return expander_status;
	}

	if ((byte & (1u << (uint8_t)(pin))) == 0) {
		*state = EXPANDER_LOW;
	} else {
		*state = EXPANDER_HIGH;
	}

	return expander_status;
}

ExpanderStatus expander_write_port(const uint8_t hardware_address, const uint8_t value) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	ExpanderStatus expander_status = expander_write(hardware_address, 0x0A, value);

	return expander_status;
}

ExpanderStatus expander_read_port(const uint8_t hardware_address, uint8_t *buffer) {
	if (hardware_address > 3u) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	if (buffer == NULL) {
		return EXPANDER_ERROR_INVALID_ARGUMENT;
	}

	ExpanderStatus expander_status = expander_read(hardware_address, 0x09, buffer, 1u);

	return expander_status;
}
