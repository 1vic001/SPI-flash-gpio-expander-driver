/*
 * mcp23s08.c
 *
 *  Created on: Dec 9, 2026
 *      Author: wiktor
 */

#include "mcp23s08.h"
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"

void expander_init() {
	  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;

	  // PA15 -> CS

	  GPIOA->MODER &= ~GPIO_MODER_MODER15_Msk;
	  GPIOA->MODER |= (0b01 << GPIO_MODER_MODER15_Pos);

	  GPIOA->OTYPER &= ~GPIO_OTYPER_OT15;

	  GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED15_Msk;

	  // set CS pin to high
	  GPIOA->BSRR = GPIO_BSRR_BS15;
}

uint8_t hardware_address
static void CS_LOW() {
	GPIOA->BSRR = GPIO_BSRR_BR15;
}

static void CS_HIGH() {
	GPIOA->BSRR = GPIO_BSRR_BS15;
}

static void expander_write(const uint8_t hardware_address, const uint8_t r_address, const uint8_t byte) {

	uint8_t control_byte = 0b01000000;

	control_byte |= (hardware_address << 1);

	CS_LOW();

	spi_transfer(control_byte, NULL);

	spi_transfer(r_address, NULL);

	spi_transfer(byte, NULL);

	CS_HIGH();
}

static void expander_read(const uint8_t hardware_address, const uint8_t r_address, uint8_t *buffer, const uint32_t length) {

	uint8_t control_byte = 0b01000001;

	control_byte |= ((hardware_address & 0b11) << 1);

	CS_LOW();

	spi_transfer(control_byte, NULL);

	spi_transfer(r_address, NULL);

	for (uint32_t i = 0; i < length; i++) {
		spi_transfer(0xFF, &buffer[i]);
	}

	CS_HIGH();

}


