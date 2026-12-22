/**
 ******************************************************************************
 * @file           : main.c
 * @author         : Daniel Levitan
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "stm32f4xx.h"

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif

#define MAX_CMD_SZ 64    /* Arbitrary command size */


void uart4_init(void);
void led_gpio_init(void);


char get_one_char(void);
bool receive_command(char *command_storage);

void uart4_write_char(const char c);
void uart4_write(const char *buffer);

void process_command(const char *command);
void led_on(void);
void led_off(void);



int main(void)
{
	char command_storage[MAX_CMD_SZ + 1];  /* Accounting for the null character */

	uart4_init();
	led_gpio_init();


	while (1)
	{
		uart4_write("> ");

	    if (receive_command(command_storage))
	        process_command(command_storage);
	    else
	    	uart4_write("ERROR: Maximum command size exceeded.\r\n");
	}
}


void uart4_init(void)
{
	/* Enabling clocks */
	RCC->APB1ENR |= (1U << 19);     /* UART4 */
	RCC->AHB1ENR |= (1U << 2);  	/* GPIOC */

	/* Selecting PC10 and PC11 operation mode (alternate function) */
	/* PC10 is TX, PC11 is RX */
	GPIOC->MODER &= ~(3U << 20); /* Clear bits 20:21 */
	GPIOC->MODER |= (2U << 20);  /* PC10 */

	GPIOC->MODER &= ~(3U << 22); /* Clear bits 22:23 */
	GPIOC->MODER |= (2U << 22);  /* PC11 */

	/* Mapping PC10 and PC11 to AF8 */
	GPIOC->AFR[1] &= ~(0xFFU << 8);
	GPIOC->AFR[1] |=  (8U << 8) | (8U << 12);  /* PC10 and PC11 are respectively set to 1000 (AF8) */

	UART4->CR1 |= (1U << 13);		/* Enable UART4. UE = 1 */

	/* UART frame format */
	UART4->CR1 &= ~(1U << 12); 	    /* Choose word to 8 bits. M. */
	UART4->CR2 &= ~(3U << 12);      /* Choose 1 stop bit.  */

	UART4->BRR = (139U << 0);       /* Baud rate. */

	UART4->CR1 |= (1U << 2);		/* Enable the receiver. RE */
	UART4->CR1 |= (1U << 3);		/* Enable the transmitter. TE */
}


void led_gpio_init(void)
{
	/* 1. Enabling GPIOD clock */
	RCC->AHB1ENR |= (1U << 3);

	/* 2. Setting PD12 to output mode via MODER register */
	GPIOD->MODER &= ~(3U << 24);    /* Clear bits 25 and 24 */
	GPIOD->MODER |= (1U << 24);     /* Set bits 25:24 to 01 */

	/* 3. Reseting PD12, turning the green LED off */
	GPIOD->BSRR = (1U << 28);       /* Reset PD12 */
}


char get_one_char(void)
{
	char received_char;

	while ((UART4->SR & (1U << 5)) == 0);   /* Wait until RXNE is 1, meaning data is in the data register (DR) */
	received_char = UART4->DR;				/* Read character */

	return received_char;
}


void process_command(const char *command)
{
	if (command[0] == '\0')
	{
		return;
	}
	else if (strcmp(command, "led on") == 0)
	{
		led_on();
		uart4_write("OK: LED turned on\r\n");

	}
	else if (strcmp(command, "led off") == 0)
	{
		led_off();
		uart4_write("OK: LED turned off\r\n");
	}
	else
	{
		uart4_write("ERROR: Command not recognized\r\n");
	}
}


bool receive_command(char *command_storage)
{
	uint32_t count = 0;
	bool discarding = false;
	char temp;


	while (1)
	{
		temp = get_one_char();
		if (temp != '\r' && temp != '\n')
		{
			uart4_write_char(temp);
		}

		if (temp == '\r' || temp == '\n')
		{
			uart4_write("\r\n");
			if (discarding)
			{
				return false;
			}
			else
			{
				command_storage[count] = '\0';
				return true;
			}
		}
		else
		{
			if (!discarding)
			{
				if (count >= MAX_CMD_SZ)
				{
					discarding = true;
					count = 0;
					continue;
				}
				command_storage[count] = temp;
				count++;
			}
		}
	}

	return false;
}

void uart4_write_char(const char c)
{
	while ((UART4->SR & (1U << 7)) == 0);
	UART4->DR = c;				/* Writes one character to DR */
}

void uart4_write(const char *buffer)
{
	size_t size = strlen(buffer);

	for (size_t i = 0; i < size; i++)
	{
		uart4_write_char(buffer[i]);
	}

	while ( (UART4->SR & (1U << 6)) != (1U << 6) ); /* Wait for TC == 1. 2^6*/
}


void led_on(void)
{
	GPIOD->BSRR = (1U << 12);       /* Set PD12 */
}


void led_off(void)
{
	GPIOD->BSRR = (1U << 28);       /* Reset PD12 */
}

