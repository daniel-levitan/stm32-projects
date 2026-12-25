/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Daniel Levitan
 * @brief          : Main program body
 ******************************************************************************
 */

#include <stdint.h>
#include "stm32f4xx.h"

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif

#define GREEN_LED  12
#define RED_LED    14
#define ORANGE_LED 13
#define BLUE_LED   15

#define LIS3DSH_SENSITIVITY 0.06f  /* mg/digit */

void hardware_init(void);

void clock_init(void);
void gpio_init(void);
void spi_init(void);
void LIS3DSH_init(void);

uint8_t spi_transfer(uint8_t data);
uint8_t request_identification(void);
void request_coordinates(uint8_t *coordinates);
void indicate_orientation(uint8_t *coordinates);

void led_on(uint32_t led_idx);
void led_off(uint32_t led_idx);

int main(void)
{
	uint8_t coordinates[6];

	hardware_init();

    /* Loop forever */
	for(;;)
	{
		request_coordinates(coordinates);
		indicate_orientation(coordinates);
	}
}

uint8_t request_identification(void)
{
	uint8_t received_char;

	GPIOE->BSRR = (1U << (3 + 16));  /* Clear PE3 at the beginning of the transmission */

	/* Write first byte */
	while ((SPI1->SR & (1U << 1)) == 0); /* Transmit buffer empty */

	/* bit 0 (RW) is set to 1
	 * bits 1 to 7 (AD(0:6)) is h0F, WHO_AM_I
	 * I need to send 0x8F
	 * */
	SPI1->DR = (1U << 7) | (15U << 0); /* This is 1000 1111 (0x8F) */

	/* Read first byte */
	while ((SPI1->SR & (1U << 0)) == 0);   /* Wait until RXNE is 1, meaning data is in the data register (DR) */
	received_char = SPI1->DR;			   /* Read character - Not WHO_AM_I */

	/* Write second byte */
	/* Transmit buffer empty and BSY is 0 */
	while ( ((SPI1->SR & (1U << 1)) == 0) || ((SPI1->SR & (1U << 7)) != 0) );
	SPI1->DR = 0;                          /* Dummy Value */

	/* Read second byte */
	while ((SPI1->SR & (1U << 0)) == 0);   /* Wait until RXNE is 1, meaning data is in the data register (DR) */
	received_char = SPI1->DR;			   /* Read character - WHO_AM_I */


	while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY to be 0 */
	GPIOE->BSRR = (1U << 3);         /* Set PE3 at the end of the transmission */

	return received_char;
}

void clock_init(void)
{
	RCC->APB2ENR |= (1U << 12);  /* SPI1 in APB2 */
	RCC->AHB1ENR |= (1U << 0);   /* GPIOA in AHB1 */
	RCC->AHB1ENR |= (1U << 3);   /* GPIOD in AHB1 */
	RCC->AHB1ENR |= (1U << 4);   /* GPIOE in AHB1 */

	RCC->CFGR &= ~(8U << 4);   /* Setting HPRE (AHB prescaler) to 0xxx. System clock not divided. */
	RCC->CFGR &= ~(4U << 13);  /* Setting PPRE2 (APB2 prescaler) to 0xx. AHB clock not divided. */
}

void gpio_init(void)
{
	/* PORT A: PA5 (SPI1_SCK), PA6 (SPI1_MISO), PA7 (SPI1_MOSI) */
	/* Set mode for each pin as entry */

	/* PA5 - SCK */
	GPIOA->MODER &= ~(3U << 10);  /* Clear bits 10:11 */
	GPIOA->MODER |= (2U << 10);   /* PA5 */

	/* PA6 - MISO */
	GPIOA->MODER &= ~(3U << 12);  /* Clear bits 12:13 */
	GPIOA->MODER |= (2U << 12);   /* PA6 */

	/* PA7 - MOSI */
	GPIOA->MODER &= ~(3U << 14);  /* Clear bits 14:15 */
	GPIOA->MODER |= (2U << 14);   /* PA7 */

	/* Mapping PA5, PA6, and PA7 to AF5 */
	GPIOA->AFR[0] &= ~( (0xFU << 20) | (0xFU << 24) | (0xFU << 28) );

	/*  PA5, PA6, and PA7 are set to 0101 (AF5) */
	GPIOA->AFR[0] |= (5U << 20) | (5U << 24) | (5U << 28);

	/* In mb997-f407vgt6-c01_schematic.pdf, we got PE3 connected to LIS3DSH's CS */
	/* PE3 - CS */
	GPIOE->MODER &= ~(3U << 6);  /* Clear bits 6:7 */
	GPIOE->MODER |= (1U << 6);   /* Output Mode */

	GPIOE->BSRR = (1U << 3);

	/* Set PD12 to output mode */
	GPIOD->MODER &= ~(3U << 24);            /* Clear bits 25:24 */
	GPIOD->MODER |= (1U << 24);             /* Set bits 25:24 to 01 */
	/* Set PD12 initial state */
	GPIOD->BSRR = (1U << (16 + 12));        /* Reset PD12 using a single write */

	/* Set PD13 to output mode */
	GPIOD->MODER &= ~(3U << 26);            /* Clear bits 26:27 */
	GPIOD->MODER |= (1U << 26);             /* Set bits 26:27 to 01 */
	/* Set PD13 initial state */
	GPIOD->BSRR = (1U << (16 + 13));        /* Reset PD13 using a single write */

	/* Set PD14 to output mode */
	GPIOD->MODER &= ~(3U << 28);            /* Clear bits 28:29 */
	GPIOD->MODER |= (1U << 28);             /* Set bits 28:29 to 01 */
	/* Set PD14 initial state */
	GPIOD->BSRR = (1U << (16 + 14));       	/* Reset PD14 using a single write */

	/* Set PD15 to output mode */
	GPIOD->MODER &= ~(3U << 30);            /* Clear bits 30:31 */
	GPIOD->MODER |= (1U << 30);             /* Set bits 30:31 to 01 */
	/* Set PD16 initial state */
	GPIOD->BSRR = (1U << (16 + 15));       	/* Reset PD14 using a single write */

}

void spi_init(void)
{
	SPI1->CR1 &= ~(1U << 6);   /* Disable SPE to start configuration */

	/* Select the BR[2:0] bits to define the serial clock baud rate */
	/* BR[3:5] - 000 -> /2 -> 111 -> /256 */
	SPI1->CR1 &= ~(7U << 3);
	SPI1->CR1 |= (3U << 3); /* 011 -> /16 */

	/* Select the CPOL and CPHA bits */
	SPI1->CR1 |= (1U << 0);   /* CPHA - The data is captured in the second edge transition */
	SPI1->CR1 |= (1U << 1);   /* CPOL - CK to 1 when idle */

	/* Set the DFF bit to define the data frame format */
	SPI1->CR1 &= ~(1U << 11);   /* 0 -> 8 bits */

	/* Configure the LSBFIRST bit to define the frame format */
	SPI1->CR1 &= ~(1U << 7);   /* 0 = MSB, 1 = LSB first. LIS3DSH sends the MSB first */

	/* Enabling Software NSS management */
	SPI1->CR1 |= (1U << 9); /* SSM = 1 is Software slave management enabled */
	SPI1->CR1 |= (1U << 8); /* When SSI = 1 the IO value of the NSS pin is ignored */

	/* Set the FRF bit to select the TI protocol for serial communications */
	SPI1->CR2 &= ~(1U << 4); /* 0: Motorola Mode, 1: SPI TI Mode */

	/* The MSTR and SPE bits must be set */
	SPI1->CR1 |= (1U << 2); /* Master selection = 1 -> master configuration */
	SPI1->CR1 |= (1U << 6); /* SPI enable = 1 -> peripheral enabled */

	/* Choose bidirectional mode */
	SPI1->CR1 &= ~(1U << 15); /* BIDIMODE 0: 2-line unidirectional data mode selected */

	/* Receive only */
	SPI1->CR1 &= ~(1U << 10); /* RXONLY 0: Full duplex (Transmit and receive)  */


	SPI1->CR1 |= (1U << 6);   /* Enable SPE at the end of configuration */
}

void hardware_init(void)
{
	clock_init();
	gpio_init();
	spi_init();
	LIS3DSH_init();
}

void led_on(uint32_t led_idx)
{
	if (led_idx != GREEN_LED &&
	    led_idx != RED_LED &&
	    led_idx != ORANGE_LED &&
	    led_idx != BLUE_LED)
	return;

	GPIOD->BSRR = (1U << led_idx);
}

void led_off(uint32_t led_idx)
{
	if (led_idx != GREEN_LED &&
	    led_idx != RED_LED &&
	    led_idx != ORANGE_LED &&
	    led_idx != BLUE_LED)
	return;

	GPIOD->BSRR = (1U << (16 + led_idx));
}

uint8_t spi_transfer(uint8_t data)
{
    while ((SPI1->SR & (1U << 1)) == 0); /* Wait for TXE */
    SPI1->DR = data;

    while ((SPI1->SR & (1U << 0)) == 0); /* Wait for RXNE */
    return SPI1->DR;
}

void LIS3DSH_init(void)
{
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */

	spi_transfer(0x20);                    /* CTRL->REG4 (0x20)*/
	spi_transfer((0x5 << 4) | 0xF);        /* Set Xen, Yen, Zen, and ODR 0101 (0x5 << 4 | 0xF). BDU = 1. */

	spi_transfer(0x25);                    /* CTRL->REG6 (0x25)*/
	spi_transfer(0x10);                    /* Set ADD_INC to 1 */

	while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY to be 0 */
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */
}

void request_coordinates(uint8_t *coordinates)
{
	GPIOE->BSRR = (1U << (3 + 16));  /* Clear PE3 at the beginning of the transmission */

	spi_transfer(0xA8);   /* 1000 | 0x28 */

	coordinates[0] = spi_transfer(0);   /* XL */
	coordinates[1] = spi_transfer(0);   /* XH */
	coordinates[2] = spi_transfer(0);   /* YL */
	coordinates[3] = spi_transfer(0);   /* YH */
	coordinates[4] = spi_transfer(0);   /* ZL */
	coordinates[5] = spi_transfer(0);   /* ZH */

	while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY to be 0 */
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */
}

void indicate_orientation(uint8_t *coordinates)
{
	int16_t x = (int16_t)(((uint16_t)coordinates[1] << 8) | coordinates[0]);
	int16_t y = (int16_t)(((uint16_t)coordinates[3] << 8) | coordinates[2]);
	int16_t z = (int16_t)(((uint16_t)coordinates[5] << 8) | coordinates[4]);


	float x_a_g = x * LIS3DSH_SENSITIVITY;
	float y_a_g = y * LIS3DSH_SENSITIVITY;
	float z_a_g = z * LIS3DSH_SENSITIVITY;

	if (x_a_g > 0.05f)
	{
		led_on(RED_LED);
		led_off(GREEN_LED);
	}
	else if (x_a_g < -0.05f)
	{
		led_on(GREEN_LED);
		led_off(RED_LED);
	}
	else
	{
		led_off(GREEN_LED);
		led_off(RED_LED);
	}

	if (y_a_g > 0.05f)
	{
		led_on(ORANGE_LED);
		led_off(BLUE_LED);
	}
	else if (y_a_g < -0.05f)
	{
		led_on(BLUE_LED);
		led_off(ORANGE_LED);
	}
	else
	{
		led_off(BLUE_LED);
		led_off(ORANGE_LED);
	}
}
