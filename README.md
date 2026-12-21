# STM32 Embedded Development

A hands-on learning journey into embedded systems development using the STM32 microcontroller family.

This repository contains a series of projects developed to explore microcontroller architecture, low-level programming, and embedded software development.

## Hardware

- STM32F407G-DISC1 Discovery board

## Projects

| # | Project | Concepts |
|---|---------|----------|
| 01 | LED GPIO | GPIO configuration, registers, clock enable |
| 02 | EXTI Button LED | External interrupts, GPIO input/output, SYSCFG, NVIC |
|03a | Timer LED Polling | General-purpose timers, prescaler (PSC), auto-reload register (ARR), counter (CNT), update events, polling |
| 03b | Timer LED Interrupt | General-purpose timers, prescaler (PSC), auto-reload register (ARR), counter (CNT), update events, timer interrupts, NVIC |
| 04a | UART Polling          | UART configuration, GPIO alternate functions, baud rate, polling, transmission and reception |
| 04b | UART TX Driver        | UART transmission, polling, string transmission, driver abstraction                          |
| 04c | UART RX               | UART reception, polling, command input, input buffering                                      |
| 04d | UART Interrupt-Driven | UART interrupts, TXEIE, RXNEIE, circular buffer, producer-consumer architecture              |


## Learning Goals

- Understand microcontroller architecture and memory-mapped registers.
- Develop a solid foundation in C and low-level programming.
- Explore interrupts, timers, communication peripherals, and other MCU features.
- Progress toward more advanced embedded systems development.