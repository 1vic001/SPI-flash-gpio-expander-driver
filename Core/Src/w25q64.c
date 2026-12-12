/*
 * w25q64.c
 *
 *  Created on: Dec 2, 2026
 *      Author: wiktor
 */

#include "w25q64.h"
#include "spi_driver.h"
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"


void flash_init() {
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	// PA4 -> CS
	GPIOA->MODER &= ~GPIO_MODER_MODER4_Msk;
	GPIOA->MODER |= (0b01 << GPIO_MODER_MODER4_Pos);

	GPIOA->OTYPER &= ~GPIO_OTYPER_OT4;

	GPIOA->OSPEEDR &= ~GPIO_OSPEEDR_OSPEED4_Msk;

	// Set CS pin to high
	GPIOA->BSRR = GPIO_BSRR_BS4;
}



static void CS_LOW() {
	GPIOA->BSRR = GPIO_BSRR_BR4;
}

static void CS_HIGH() {
	GPIOA->BSRR = GPIO_BSRR_BS4;

}

static FlashStatus Flash_convert_spi_status(SPI_Status status) {

	switch (status) {
		case SPI_OK:
			return FLASH_OK;
			break;
		case SPI_ERROR_TIMEOUT:
			return FLASH_ERROR_TIMEOUT;
			break;
		case SPI_ERROR_INVALID_ARGUMENT:
			return FLASH_ERROR_INVALID_ARGUMENT;
			break;
		default:
			return FLASH_ERROR_UNKNOWN;
			break;
	}
}

static FlashStatus flash_bsy_check() {
	uint32_t start = HAL_GetTick();
	uint8_t status = 0;
	FlashStatus flash_status = FLASH_OK;

	do {
		flash_status = flash_read_status1(&status);

		if (flash_status != FLASH_OK) {
			return flash_status;
		}

		if ((status & 0x01) == 0) {
			break;
		}

		if ((HAL_GetTick() - start) >= FLASH_TIMEOUT_MS) {
			return FLASH_ERROR_TIMEOUT;
		}
	}
	while (1);  // flash busy check (read data sheet)

	return FLASH_OK;
}

FlashStatus flash_read_status1(uint8_t *status) {
	if (status == NULL) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	CS_LOW();

	FlashStatus flash_status = Flash_convert_spi_status(spi_transfer(0x05, NULL));

	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = Flash_convert_spi_status(spi_transfer(0xFF, status));

	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = Flash_convert_spi_status(spi_bsy_check());

	CS_HIGH();

	return flash_status;
}

FlashStatus flash_jedec_id(uint8_t *jedec_id, size_t arr_size) {
	if (arr_size < 3u || jedec_id == NULL) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	CS_LOW();

	FlashStatus flash_status = Flash_convert_spi_status(spi_transfer(0x9F, NULL));
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	for (uint8_t i = 0; i < 3u; i++) {
	    flash_status = Flash_convert_spi_status(spi_transfer(0xFF, &jedec_id[i]));
		if (flash_status != FLASH_OK) {
			CS_HIGH();
			return flash_status;
		}
	}


	FlashStatus status = Flash_convert_spi_status(spi_bsy_check());

	CS_HIGH();

	return status;
}

FlashStatus flash_write_enable() {

	FlashStatus flash_status = FLASH_OK;
	uint8_t status_register1 = 0;

	CS_LOW();

	flash_status = Flash_convert_spi_status(spi_transfer(0x06, NULL));
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = Flash_convert_spi_status(spi_bsy_check());

	CS_HIGH();

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	flash_status = flash_read_status1(&status_register1);

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	if ((status_register1 & 0x02) == 0) {
		flash_status = FLASH_ERROR_WRITE_ENABLE;
	}

	return flash_status;
}

static FlashStatus flash_send_address(uint32_t address) {
	// spi_transfer() transmits only 8 bits,
	//so you need to shift the result so it doesn't get truncated
	FlashStatus flash_status = Flash_convert_spi_status(spi_transfer((uint8_t)(address >> 16), NULL));
	if (flash_status != FLASH_OK) {
		return flash_status;
	}
	flash_status = Flash_convert_spi_status(spi_transfer((uint8_t)(address >> 8), NULL));
	if (flash_status != FLASH_OK) {
		return flash_status;
	}
	flash_status = Flash_convert_spi_status(spi_transfer((uint8_t)(address), NULL));
	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	return flash_status;
}

FlashStatus flash_read(uint32_t address, uint8_t *buffer, uint32_t length) {

	if (buffer == NULL) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	if (length > (W25Q64_CAPACITY - address)) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	if (address >= W25Q64_CAPACITY) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	CS_LOW();

	FlashStatus flash_status = Flash_convert_spi_status(spi_transfer(0x03, NULL));
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = flash_send_address(address);
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	for (uint32_t i = 0; i < length; i++) {
		flash_status = Flash_convert_spi_status(spi_transfer(0xFF, &buffer[i]));
		if (flash_status != FLASH_OK) {
			CS_HIGH();
			return flash_status;
		}
	}

	flash_status = Flash_convert_spi_status(spi_bsy_check());

	CS_HIGH();

	return flash_status;

}

static FlashStatus flash_page_program(uint32_t address, const uint8_t *buffer, uint32_t length, uint32_t *position_ptr) {

	uint32_t available_length = (W25Q64_PAGE_SIZE - (address % W25Q64_PAGE_SIZE));

	uint32_t bytes_to_write = (available_length < length) ? available_length : length;

	FlashStatus flash_status = FLASH_OK;

	flash_status = flash_write_enable();

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	CS_LOW();

	flash_status = Flash_convert_spi_status(spi_transfer(0x02, NULL));
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = flash_send_address(address);
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	for (uint32_t i = 0; i < bytes_to_write; i++) {
		flash_status = Flash_convert_spi_status(spi_transfer(buffer[i], NULL));
		if (flash_status != FLASH_OK) {
			CS_HIGH();
			return flash_status;
		}
	}

	flash_status = Flash_convert_spi_status(spi_bsy_check()); // STM32 busy check

	CS_HIGH();

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	flash_status = flash_bsy_check();

	if (flash_status == FLASH_OK) {
		*position_ptr += bytes_to_write;
	}

	return flash_status;

}

FlashStatus flash_write(uint32_t address, const uint8_t *buffer, uint32_t length) {
	if (buffer == NULL) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	if (address >= W25Q64_CAPACITY) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	if (length > (W25Q64_CAPACITY - address)) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	if (length == 0u) {
		return FLASH_OK;
	}

	uint32_t position = 0;

	while (position < length) {
		uint32_t prev_pos = position;
		FlashStatus flash_status = flash_page_program(address+position, &buffer[position],
							 length-position, &position);
		if (flash_status != FLASH_OK) {
			return flash_status;
		}

		if (prev_pos == position) {
			return FLASH_ERROR_NO_PROGRESS;
		}
	}

	return FLASH_OK;
}

FlashStatus flash_sector_erase(uint32_t address) {

	if (address >= W25Q64_CAPACITY) {
		return FLASH_ERROR_INVALID_ARGUMENT;
	}

	FlashStatus flash_status = FLASH_OK;

	flash_status = flash_write_enable();

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	CS_LOW();

	flash_status = Flash_convert_spi_status(spi_transfer(0x20, NULL));
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = flash_send_address(address);
	if (flash_status != FLASH_OK) {
		CS_HIGH();
		return flash_status;
	}

	flash_status = Flash_convert_spi_status(spi_bsy_check());

	CS_HIGH();

	if (flash_status != FLASH_OK) {
		return flash_status;
	}

	flash_status = flash_bsy_check();

	return flash_status;

}

void SPI1_IRQHandler() {
	if (SPI1->SR & SPI_SR_TXE) {

	}

	if (SPI1->SR & SPI_SR_RXNE) {

	}
}

