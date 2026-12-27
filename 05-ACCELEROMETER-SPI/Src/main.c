/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Daniel Levitan
 * @brief          : Main program body
 ******************************************************************************
 */

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx.h"

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif

#define GREEN_LED  12
#define RED_LED    14
#define ORANGE_LED 13
#define BLUE_LED   15

#define LIS3DSH_SENSITIVITY 0.00006f  /* g/digit */
#define THRESHOLD 0.015f

void hardware_init(void);

void clock_init(void);
void gpio_init(void);
void exti_init(void);
void nvic_init(void);
void spi_init(void);
void LIS3DSH_init(void);

uint8_t spi_transfer(uint8_t data);
uint8_t get_interrupts(void);
void indicate_orientation(uint8_t interrupts_array);

void led_on(uint32_t led_idx);
void led_off(uint32_t led_idx);

volatile bool fsm_event = false;

int main(void)
{
	hardware_init();

	for(;;)
	{
		if (fsm_event)
		{
			fsm_event = false;
			indicate_orientation(get_interrupts());
		}
	}
}

void EXTI0_IRQHandler(void)
{
    EXTI->PR = (1U << 0);

    fsm_event = true;
}

void clock_init(void)
{
	RCC->APB2ENR |= (1U << 12);  /* SPI1 in APB2 */
	RCC->APB2ENR |= (1U << 14);  /* Enable SYSCFG clock */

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

	/* Interrupt */
	GPIOE->MODER &= ~(3U << 0);             /* Configure PE0 (GPIOE, port 0) as input (b00) */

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

void exti_init(void)
{
	/* Map PE0 to EXTI0 */
	SYSCFG->EXTICR[0] &= ~(0xFU << 0);      /* Clear bits [0:3] */
	SYSCFG->EXTICR[0] |= (0x4U << 0);       /* Sets 0100 to EXTI0, PE0 */

	/* Defining which signal to catch */
	EXTI->RTSR |= (1U << 0);                /* Enable rising-edge detection for EXTI0 */
	EXTI->FTSR &= ~(1U << 0);               /* Disable falling-edge detection for EXTI0 */

	EXTI->PR = (1U << 0);                   /* Clear the pending flag for EXTI0 (write 1 to clear) */

	EXTI->IMR |= (1U << 0);                 /* Unmask EXTI0 */
}

void nvic_init(void)
{
	NVIC->ISER[0] |= (1U << 6);             /* Enable EXTI0 interrupt in the NVIC */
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
	exti_init();
	spi_init();
	LIS3DSH_init();
	nvic_init();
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
    /* CTRL_REG4 (0x20): enable X, Y, Z; ODR = 50 Hz; BDU = 1 */
    GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
    spi_transfer(0x20);
    spi_transfer((0x5U << 4) | 0x0FU);
    while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY = 0 */
    GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

    /* CTRL_REG5 (0x24): BW = 50 Hz */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x24);
	spi_transfer(0xC0);                    /* BW = 11 (50 Hz) */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* CTRL_REG6 (0x25): enable address auto-increment */
    GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
    spi_transfer(0x25);
    spi_transfer(0x10);
    while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY = 0 */
    GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

    /* CTRL_REG3 (0x23): enable data-ready interrupt on INT1 */
    GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
    spi_transfer(0x23);
    spi_transfer((1U << 6) | (1U << 3));   /* INT1_EN (bit 3), IEA (bit 6) */
    while ((SPI1->SR & (1U << 7)) != 0);
    GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

   	/* THRS1 (0x57): Set the threshold */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x57);
	spi_transfer(0x01);                    /* According to the formula, the sensibility is 1 unit */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* ST1_1 (0x40): Set the first state */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x40);
	spi_transfer(0x05);                    /* RESET: NOP. NEXT: GNTH1. Triggers when above THRS1 */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* ST1_2 (0x41): Command CONT */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x41);
	spi_transfer(0x11);                    /* Command: CONT */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* SETTI (0x5B): Setting of threshold, peak detection and flags for SM1 */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x5B);
	spi_transfer(0x23);                    /* SITR = 1, program flow can be modified by STOP and CONT commands */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* CTRL_REG1 (0x21): Enable the state machine */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x21);
	spi_transfer(0x01);                    /* SM1_EN = 1. Enable the state machine. */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	/* MASK1A (0x5A) */
	GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
	spi_transfer(0x5A);
	spi_transfer(0xFF);                    /* Get all info */
	while ((SPI1->SR & (1U << 7)) != 0);
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */
}

uint8_t get_interrupts(void)
{
	GPIOE->BSRR = (1U << (3 + 16));  /* Clear PE3 at the beginning of the transmission */

	spi_transfer((1U << 7) | 0x5F);        /* Send OUTS1 address. Bit 7 indicates read. */
	uint8_t result = spi_transfer(0x00);   /* Receive OUTS1 */

	while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY to be 0 */
	GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

	return result;
}

void indicate_orientation(uint8_t interrupts_array)
{
	bool red_on    = ((interrupts_array & (1U << 7)) != 0);
	bool green_on  = ((interrupts_array & (1U << 6)) != 0);
	bool orange_on = ((interrupts_array & (1U << 5)) != 0);
	bool blue_on   = ((interrupts_array & (1U << 4)) != 0);

	if (red_on)    led_on(RED_LED);     else led_off(RED_LED);
	if (green_on)  led_on(GREEN_LED);   else led_off(GREEN_LED);
	if (orange_on) led_on(ORANGE_LED);  else led_off(ORANGE_LED);
	if (blue_on)   led_on(BLUE_LED);    else led_off(BLUE_LED);
}
