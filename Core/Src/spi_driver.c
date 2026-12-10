/*
 * spi_driver.c
 *
 *  Created on: Dec 6, 2026
 *      Author: wiktor
 */

#include "spi_driver.h"
#include "stm32f411xe.h"
#include "stm32f4xx_hal.h"


void spi_init(void) {
	  // PA5 - SCK | PA6 - MISO | PA7 - MOSI | PA4 - CS

	  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
	  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;

	  GPIOA->MODER &= ~(GPIO_MODER_MODER5_Msk
			  | GPIO_MODER_MODER6_Msk | GPIO_MODER_MODER7_Msk);

	  GPIOA->MODER |= ((0b10 << GPIO_MODER_MODER5_Pos)
			  | (0b10 << GPIO_MODER_MODER6_Pos) | (0b10 << GPIO_MODER_MODER7_Pos));

	  GPIOA->AFR[0] &= ~(GPIO_AFRL_AFSEL5_Msk | GPIO_AFRL_AFSEL6_Msk |
	                     GPIO_AFRL_AFSEL7_Msk);

	  GPIOA->AFR[0] |= ((0b0101 << GPIO_AFRL_AFSEL5_Pos) | (0b0101 << GPIO_AFRL_AFSEL6_Pos)
			  | (0b0101 << GPIO_AFRL_AFSEL7_Pos));

	  GPIOA->OTYPER &= ~(GPIO_OTYPER_OT5 | GPIO_OTYPER_OT7); // pins in reset state (push-pull)

	  GPIOA->OSPEEDR &= ~(
	      GPIO_OSPEEDR_OSPEED5_Msk |
	      GPIO_OSPEEDR_OSPEED6_Msk |
	      GPIO_OSPEEDR_OSPEED7_Msk
	  );

	  GPIOA->OSPEEDR |= (
	      (0b10 << GPIO_OSPEEDR_OSPEED5_Pos) |
	      (0b10 << GPIO_OSPEEDR_OSPEED6_Pos) |
	      (0b10 << GPIO_OSPEEDR_OSPEED7_Pos)
	  );

	  SPI1->CR1 &= ~(SPI_CR1_MSTR_Msk |
	                 SPI_CR1_CPOL_Msk |
	                 SPI_CR1_CPHA_Msk |
	                 SPI_CR1_SSM_Msk |
	                 SPI_CR1_SSI_Msk |
	                 SPI_CR1_BR_Msk |
	                 SPI_CR1_DFF_Msk);

	  SPI1->CR1 |= (SPI_CR1_MSTR |
					SPI_CR1_SSM |
					SPI_CR1_SSI |
					(0b111 << SPI_CR1_BR_Pos));


	  //SPI1->CR2 |= SPI_CR2_TXEIE; // Interrupts (disabled for now)
	  //SPI1->CR2 |= SPI_CR2_RXNEIE;

	  SPI1->CR1 |= SPI_CR1_SPE;
}

SPI_Status spi_transfer(const uint8_t data, uint8_t *received) {

	uint32_t start = HAL_GetTick();

	while(!(SPI1->SR & SPI_SR_TXE)) {
		if ((HAL_GetTick() - start) >= SPI_TIMEOUT_MS) {
			return	SPI_ERROR_TIMEOUT;
		}
	}

	SPI1->DR = data;

	start = HAL_GetTick();

	while(!(SPI1->SR & SPI_SR_RXNE)) {
		if ((HAL_GetTick() - start) >= SPI_TIMEOUT_MS) {
			return	SPI_ERROR_TIMEOUT;
		}
	}

	uint8_t read;

	read = SPI1->DR;

	if (received != NULL) {
		*received = read;
	}

	return SPI_OK;
}

SPI_Status spi_bsy_check(void) {
	uint32_t start = HAL_GetTick();

	while (SPI1->SR & SPI_SR_BSY) {
		if ((HAL_GetTick() - start) >= SPI_TIMEOUT_MS) {
			return SPI_ERROR_TIMEOUT;
		}
	}

	return SPI_OK;
}

