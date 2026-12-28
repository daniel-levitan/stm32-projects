/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Daniel Levitan
 * @brief          : Main program body
 ******************************************************************************
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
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

#define F_TIM4 16000U

void hardware_init(void);

void clock_init(void);
void gpio_init(void);
void exti_init(void);
void nvic_init(void);
void spi_init(void);
void LIS3DSH_init(void);

uint8_t spi_transfer(uint8_t data);
void request_coordinates(uint8_t *coordinates);
void get_acceleration(uint8_t *coordinates, float *x_acc, float *y_acc);
void indicate_orientation(uint8_t *coordinates);

void pwm_init(void);
void pwm_set_frequency(uint8_t *coordinates);
void led_on(uint32_t led_idx);
void led_off(uint32_t led_idx);

volatile bool data_ready = false;

int main(void)
{
	uint8_t coordinates[6];

	hardware_init();

    /* Loop forever */
	for(;;)
	{
		if (data_ready)
		{
			data_ready = false;

			request_coordinates(coordinates);
			pwm_set_frequency(coordinates);
			indicate_orientation(coordinates);
		}
	}
}

void EXTI0_IRQHandler(void)
{
    EXTI->PR = (1U << 0);

    data_ready = true;
}

void clock_init(void)
{
	RCC->APB1ENR |= (1U << 2);   /* TIM4 */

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
	GPIOD->MODER |= (2U << 24);   			/* Alternative Function Mode */
    /* Mapping PD12 to AF2 */
	GPIOD->AFR[1] &= ~(0xFU << 16);
	GPIOD->AFR[1] |= (0x2 << 16);

	/* Set PD13 to output mode */
	GPIOD->MODER &= ~(3U << 26);            /* Clear bits 26:27 */
	GPIOD->MODER |= (2U << 26);   			/* Alternative Function Mode */
	/* Mapping PD13 to AF2 */
	GPIOD->AFR[1] &= ~(0xFU << 20);
	GPIOD->AFR[1] |= (0x2 << 20);

	/* Set PD14 to output mode */
	GPIOD->MODER &= ~(3U << 28);            /* Clear bits 28:29 */
	GPIOD->MODER |= (2U << 28);   			/* Alternative Function Mode */
	/* Mapping PD14 to AF2 */
	GPIOD->AFR[1] &= ~(0xFU << 24);
	GPIOD->AFR[1] |= (0x2 << 24);

	/* Set PD15 to output mode */
	GPIOD->MODER &= ~(3U << 30);            /* Clear bits 30:31 */
	GPIOD->MODER |= (2U << 30);   			/* Alternative Function Mode */
	/* Mapping PD15 to AF2 */
	GPIOD->AFR[1] &= ~(0xFU << 28);
	GPIOD->AFR[1] |= (0x2 << 28);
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
	pwm_init();
	nvic_init();
}

void led_on(uint32_t led_idx)
{
	if (led_idx != GREEN_LED &&
	    led_idx != RED_LED &&
	    led_idx != ORANGE_LED &&
	    led_idx != BLUE_LED)
	return;

	switch (led_idx) {
	case GREEN_LED:
		TIM4->CCER |= (1U << 0);  /* CC1E: Enable CH1 */
		break;
	case ORANGE_LED:
		TIM4->CCER |= (1U << 4);  /* CC2E: Enable CH2 */
		break;
	case RED_LED:
		TIM4->CCER |= (1U << 8);  /* CC3E: Enable CH3 */
		break;
	case BLUE_LED:
		TIM4->CCER |= (1U << 12); /* CC4E: Enable CH4 */
		break;
	}
}

void led_off(uint32_t led_idx)
{
	if (led_idx != GREEN_LED &&
	    led_idx != RED_LED &&
	    led_idx != ORANGE_LED &&
	    led_idx != BLUE_LED)
	return;

	switch (led_idx) {
	case GREEN_LED:
		TIM4->CCER &= ~(1U << 0);  /* CC1E: Enable CH1 */
		break;
	case ORANGE_LED:
		TIM4->CCER &= ~(1U << 4);  /* CC2E: Enable CH2 */
		break;
	case RED_LED:
		TIM4->CCER &= ~(1U << 8);  /* CC3E: Enable CH3 */
		break;
	case BLUE_LED:
		TIM4->CCER &= ~(1U << 12); /* CC4E: Enable CH4 */
		break;
	}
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

    /* CTRL_REG6 (0x25): enable address auto-increment */
    GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
    spi_transfer(0x25);
    spi_transfer(0x10);
    while ((SPI1->SR & (1U << 7)) != 0);   /* Wait for BSY = 0 */
    GPIOE->BSRR = (1U << 3);               /* Set PE3 at the end of the transmission */

    /* CTRL_REG3 (0x23): enable data-ready interrupt on INT1 */
    GPIOE->BSRR = (1U << (3 + 16));        /* Clear PE3 at the beginning of the transmission */
    spi_transfer(0x23);
    spi_transfer((1U << 7) | (1U << 6) | (1U << 3));  /* INT1_EN (bit 3), IEA (bit 6), DR_EN (bit 7) */
    while ((SPI1->SR & (1U << 7)) != 0);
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

void get_acceleration(uint8_t *coordinates, float *x_acc, float *y_acc)
{
    int16_t x = (int16_t)(((uint16_t)coordinates[1] << 8) | coordinates[0]);
    int16_t y = (int16_t)(((uint16_t)coordinates[3] << 8) | coordinates[2]);

    *x_acc = x * LIS3DSH_SENSITIVITY;
    *y_acc = y * LIS3DSH_SENSITIVITY;
}

void indicate_orientation(uint8_t *coordinates)
{
	float x_acceleration_g;
	float y_acceleration_g;

	get_acceleration(coordinates, &x_acceleration_g, &y_acceleration_g);

	bool red_on    = x_acceleration_g > THRESHOLD;
	bool green_on  = x_acceleration_g < -THRESHOLD;
	bool orange_on = y_acceleration_g > THRESHOLD;
	bool blue_on   = y_acceleration_g < -THRESHOLD;

	if (red_on)    led_on(RED_LED);     else led_off(RED_LED);
	if (green_on)  led_on(GREEN_LED);   else led_off(GREEN_LED);
	if (orange_on) led_on(ORANGE_LED);  else led_off(ORANGE_LED);
	if (blue_on)   led_on(BLUE_LED);    else led_off(BLUE_LED);
}

void pwm_init(void)
{

	TIM4->CNT = 0U;              /* Cleaning the counter count */
	TIM4->PSC = 999U;            /* Pre-scale is 1000. 16,000,000 / 1000 = 16,000 */

	TIM4->ARR = 7999U;           /* 16,000 / 8,000 = 2 Hz, or T = 1/2 sec */

	TIM4->CCR1 = 4000U;			 /* 50% duty cycle.  */
	TIM4->CCR2 = 4000U;
	TIM4->CCR3 = 4000U;
	TIM4->CCR4 = 4000U;

	TIM4->CCMR1 |= (1U << 3);    /* OC1PE - Output compare 1 preload enable */
	TIM4->CCMR1 |= (0x6U << 4);  /* OC1M - Output compare 1 mode */

	TIM4->CCMR1 |= (1U << 11);
	TIM4->CCMR1 |= (0x6U << 12);

	TIM4->CCMR2 |= (1U << 3);
	TIM4->CCMR2 |= (0x6U << 4);

	TIM4->CCMR2 |= (1U << 11);
	TIM4->CCMR2 |= (0x6U << 12);

	TIM4->CR1 |= (1U << 7);      /* ARPE - Should I choose buffered? Why? */

	TIM4->EGR |= (1U << 0);      /* UG */

	TIM4->CCER &= ~(1U << 1);    /* CC1P - Capture/Compare 1 output Polarity. */
//	TIM4->CCER |= (1U << 0);     /* CC1E - Capture/Compare 1 output enable. */

	TIM4->CCER &= ~(1U << 5);    /* CC2P */
//	TIM4->CCER |= (1U << 4);     /* CC2E */

	TIM4->CCER &= ~(1U << 9);    /* CC3P */
//	TIM4->CCER |= (1U << 8);     /* CC3E */

	TIM4->CCER &= ~(1U << 13);   /* CC4P */
//	TIM4->CCER |= (1U << 12);    /* CC4E */


	TIM4->CR1 |= (1U << 0);      /* CEN */
}

void pwm_set_frequency(uint8_t *coordinates)
{
	float x_acceleration_g;
	float y_acceleration_g;

	get_acceleration(coordinates, &x_acceleration_g, &y_acceleration_g);

	/* Calculate magnitude and update ARR/CCR here. */
	float magnitude = sqrtf(x_acceleration_g * x_acceleration_g +
                           y_acceleration_g * y_acceleration_g);


	/* Normalize magnitude to the range [0, 1]. */
	if (magnitude > 1.0f)
		magnitude = 1.0f;

	/* Map magnitude to frequency: 1–8 Hz. */
	float frequency = 1.0f + magnitude * 7.0f;

	/* Calculate ARR. */
	uint32_t arr = (uint32_t)(F_TIM4 / frequency) - 1U;

	TIM4->ARR = arr;

	/* Maintain 50% duty cycle. */
	uint32_t ccr = (arr + 1U) / 2U;

	TIM4->CCR1 = ccr;
	TIM4->CCR2 = ccr;
	TIM4->CCR3 = ccr;
	TIM4->CCR4 = ccr;
}
