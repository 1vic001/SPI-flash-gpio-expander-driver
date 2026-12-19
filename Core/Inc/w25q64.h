/*
 * w25q64.h
 *
 *  Created on: Dec 2, 2026
 *      Author: wiktor
 */

#ifndef W25Q64_H
#define W25Q64_H

#include <stdint.h>
#include <stddef.h>

#define W25Q64_PAGE_SIZE 256u
#define W25Q64_CAPACITY 8000000u
#define FLASH_TIMEOUT_MS 3000u

typedef enum {
    FLASH_OK,
    FLASH_ERROR_TIMEOUT,
    FLASH_ERROR_INVALID_ARGUMENT,
    FLASH_ERROR_WRITE_ENABLE,
	FLASH_ERROR_NO_PROGRESS,
	FLASH_ERROR_UNKNOWN,
} FlashStatus;

void flash_init(void);
FlashStatus flash_read_status1(uint8_t *status);
FlashStatus flash_jedec_id(uint8_t *jedec_id, size_t arr_size);
FlashStatus flash_write_enable();
FlashStatus flash_read(uint32_t address, uint8_t *buffer, uint32_t length);
FlashStatus flash_write(uint32_t address, const uint8_t *buffer, uint32_t length);
FlashStatus flash_sector_erase(uint32_t address);

#endif /* W25Q64_H */
