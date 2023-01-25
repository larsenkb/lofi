//-------------------------------------------------------------
// uart.c
//-------------------------------------------------------------
// Simple uart for ATtiny804
//
//
//
//
//
//---------------------------------------------------------

#include <avr/io.h>
#include <util/delay.h>

#include "uart.h"
#include "xprintf.h"


#define USART_BAUD_RATE(BAUD_RATE) ((float)(F_CPU * 50 / (16 * (float)BAUD_RATE)) + 0.5)

extern void (*xfunc_out)(char);	/* Pointer to the output stream */

void uart_putchar(char val)
{
	while (!(USART0.STATUS & USART_DREIF_bm)) ;
	USART0.TXDATAL = val;
}

void uart_init(void)
{
	// set baud rate
	USART0.BAUD = (uint16_t)USART_BAUD_RATE(UART_BAUD_RATE);
	USART0.CTRLA = 0;
	USART0.CTRLC = 0x03;

	// enable TX only
	USART0.CTRLB = USART_TXEN_bm;

	xfunc_out = uart_putchar;
}

void uart_disable(void)
{
	USART0.CTRLB &= ~USART_TXEN_bm;
}
