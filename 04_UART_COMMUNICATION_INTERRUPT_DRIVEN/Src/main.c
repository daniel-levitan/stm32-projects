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
#include <string.h>
#include <stdbool.h>
#include "stm32f4xx.h"

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif


#define MAX_CMD_SZ 64    			/* Arbitrary command size */
#define RING_SZ (4 * MAX_CMD_SZ)

/* Ring buffer structure */
typedef struct {
	volatile uint32_t head;
	volatile uint32_t tail;
	char buffer[RING_SZ];
} RingBuffer;

/* Reception buffer structure */
typedef struct {
    char buffer[MAX_CMD_SZ + 1];
    volatile size_t position;
    volatile bool discarding;
    volatile bool overflow;
    volatile bool command_ready;
} RxBuffer;


/* These variables are used throughout the program */
static RxBuffer rx_buffer;
static RingBuffer ring_buffer;


/* Interrupt handler */
void UART4_IRQHandler(void);

/* Hardware initialization */
void uart4_init(void);
void led_gpio_init(void);

/* Reception buffer functions */
void rx_buff_init(void);
void rx_acquisition(char c);
void process_command(void);

/* Led functions */
void led_on(void);
void led_off(void);

/* Ring buffer functions */
void reset_ring_buffer(void);
bool buffer_push(char c);
bool buffer_pop(char *c);
size_t get_ring_buffer_free_space(void);
bool ring_buffer_write(const char *s, size_t len);


static bool tx_send(const char *s, size_t len);
bool tx_write_main(const char *str);
bool tx_write_char(char c);
bool tx_write(const char *str);


int main(void)
{
	reset_ring_buffer();
	rx_buff_init();
	led_gpio_init();
	uart4_init();

	tx_write_main("> ");

	for(;;)
	{
		if (rx_buffer.command_ready)
		{
			process_command();
			tx_write_main("> ");
			rx_buff_init();
		}
		else if (rx_buffer.overflow && !rx_buffer.discarding)
		{
			tx_write_main("ERROR: Maximum command size exceeded.\r\n> ");
			rx_buffer.overflow = false;
		}
	}
}

/* Interrupt handler */
void UART4_IRQHandler(void)
{
	/* Transmission side */
	if ((UART4->SR & (1U << 7)) && (UART4->CR1 & (1U << 7)))  /* TXE is 1 and TXEIE is enabled */
	{
		char c;
		if (buffer_pop(&c))
		{
			UART4->DR = c;    /* Send one char */
		}
		else
		{
			UART4->CR1 &= ~(1U << 7);		   /* Disable the TXEIE interrupt */
		}
	}

	/* Reception side */
	if ((UART4->SR & (1U << 5)) && (UART4->CR1 & (1U << 5)))  /* RXNE is 1 and RXNEIE is enabled */
	{
		rx_acquisition(UART4->DR);  /* Read one char */
	}
}

/* Hardware initialization */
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

void uart4_init(void)
{
	/* Enabling clocks */
	RCC->APB1ENR |= (1U << 19);     /* UART4 */
	RCC->AHB1ENR |= (1U << 2);  	/* GPIOC */

	/* Selecting PC10 and PC11 operating mode (alternate function) */
	/* PC10 is TX, PC11 is RX */
	GPIOC->MODER &= ~(3U << 20); /* Clear bits 20:21 */
	GPIOC->MODER |= (2U << 20);  /* PC10 */

	GPIOC->MODER &= ~(3U << 22); /* Clear bits 22:23 */
	GPIOC->MODER |= (2U << 22);  /* PC11 */

	/* Mapping PC10 and PC11 to AF8 */
	GPIOC->AFR[1] &= ~((0xFU << 8) | (0xFU << 12));
	GPIOC->AFR[1] |= (8U << 8) | (8U << 12); /* PC10 and PC11 are respectively set to 1000 (AF8) */

	UART4->CR1 |= (1U << 13);		/* Enable UART4. UE = 1 */

	/* UART frame format */
	UART4->CR1 &= ~(1U << 12); 	    /* Select 8-bit word length (M = 0) */
	UART4->CR2 &= ~(3U << 12);      /* Select 1 stop bit (STOP = 00) */

	UART4->BRR = (139U << 0);       /* Set baud rate to 115200 */

	NVIC->ISER[1] = (1U << 20);     /* Enable NVIC entry. 52 mod 32 is 20 */

	UART4->CR1 |= (1U << 2);		/* Enable the receiver (RE) */
	UART4->CR1 |= (1U << 3);		/* Enable the transmitter (TE) */

	UART4->CR1 |= (1U << 5);		/* Enable the RXNEIE interrupt */
}

/* The only place that copies data into the ring and starts transmission */
static bool tx_send(const char *s, size_t len)
{
    if (!ring_buffer_write(s, len))
        return false;

    UART4->CR1 |= (1U << 7);        /* Enable the TXEIE interrupt */
    return true;
}

/* For main only: the UART4 IRQ is masked while writing */
bool tx_write_main(const char *str)
{
    NVIC->ICER[1] = (1U << 20);     /* Disable UART4 IRQ */
    __asm volatile ("dsb" ::: "memory");
    __asm volatile ("isb" ::: "memory");

    bool ok = tx_send(str, strlen(str));

    NVIC->ISER[1] = (1U << 20);     /* Enable UART4 IRQ */
    return ok;
}

/* For the ISR (and anything already running with UART4 IRQ masked) */
bool tx_write_char(char c)
{
    return tx_send(&c, 1);
}

bool tx_write(const char *str)
{
    return tx_send(str, strlen(str));
}

void rx_buff_init(void)
{
	memset(rx_buffer.buffer, 0, MAX_CMD_SZ + 1);
	rx_buffer.position = 0;
	rx_buffer.discarding = false;
	rx_buffer.overflow = false;

	__asm volatile ("" ::: "memory");
	rx_buffer.command_ready = false;
}

void rx_acquisition(char c)
{
	/* The condition after the OR (||) protects against a race condition when
	 * we get a end of command character but haven't dealt with the overflow yet. */
	if (rx_buffer.command_ready || (rx_buffer.overflow && !rx_buffer.discarding))
	{
		return;  			/* Do nothing with this character */
	}
	else if (c == '\r' || c == '\n')
	{
		tx_write("\r\n");
		if (rx_buffer.discarding)
		{
			/* Finished discarding. Overflow still need to be treated.  */
			rx_buffer.discarding = false;
		}
		else
		{
			rx_buffer.buffer[rx_buffer.position] = '\0';
			rx_buffer.command_ready = true;
		}
	}
	else
	{
		if (!rx_buffer.discarding)
		{
			if (rx_buffer.position >= MAX_CMD_SZ)
			{
				rx_buffer.discarding = true;
				rx_buffer.overflow = true;
				rx_buffer.position = 0;

				return;
			}
			rx_buffer.buffer[rx_buffer.position] = c;
			rx_buffer.position++;

			tx_write_char(c);    /* Echo character */
		}
	}
}

void process_command(void)
{
	if (rx_buffer.buffer[0] == '\0')
	{
		return;
	}
	else if (strcmp(rx_buffer.buffer, "led on") == 0)
	{
		led_on();
		tx_write_main("OK: Led turned on\r\n");

	}
	else if (strcmp(rx_buffer.buffer, "led off") == 0)
	{
		led_off();
		tx_write_main("OK: Led turned off\r\n");
	}
	else
	{
		tx_write_main("ERROR: Command not recognized\r\n");
	}
}


/* Ring buffer functions */
bool ring_buffer_write(const char *s, size_t len)
{
	if (len > get_ring_buffer_free_space())
		return false;

	for (size_t i = 0; i < len; i++)
	{
		buffer_push(s[i]);
	}

	return true;
}

void reset_ring_buffer(void)
{
	memset(ring_buffer.buffer, 0, RING_SZ);
	ring_buffer.head = ring_buffer.tail	= 0;
}

bool buffer_push(char c)
{
	uint32_t h = ring_buffer.head;
	uint32_t t = ring_buffer.tail;

	uint32_t next = h + 1;

	if (next == RING_SZ)
		next = 0;

	if (next == t)
	{
		return false;
	}

	ring_buffer.buffer[h] = c;
	__asm volatile ("" ::: "memory");  /* Compiler barrier: the buffer write must not be moved */
	ring_buffer.head = next;           /* after the head update */

	return true;
}

bool buffer_pop(char *c)
{
	uint32_t h = ring_buffer.head;
	uint32_t t = ring_buffer.tail;

	if (t == h)
		return false;

	*c = ring_buffer.buffer[t];

	uint32_t next = t + 1;
	if (next == RING_SZ)
		next = 0;
	__asm volatile ("" ::: "memory");  /* Compiler barrier: the buffer read must not be moved */
	ring_buffer.tail = next;           /* after the tail update */

	return true;
}

size_t get_ring_buffer_free_space(void)
{
	size_t used = 0;
	uint32_t h = ring_buffer.head;
	uint32_t t = ring_buffer.tail;

	if (h > t)
		used = h - t;
	else if (h < t)
		used = RING_SZ - t + h;

	return RING_SZ - used - 1;
}

void led_on(void)
{
	GPIOD->BSRR = (1U << 12);       /* Set PD12 */
}

void led_off(void)
{
	GPIOD->BSRR = (1U << 28);       /* Reset PD12 */
}

