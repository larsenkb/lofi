//-------------------------------------------------------------
// uart.c
//-------------------------------------------------------------
// Simple uart for ATtiny804
//
//---------------------------------------------------------

#include <avr/io.h>
#include <util/delay.h>

#include "uart.h"
#include "xprintf.h"


#define USART0_BAUD_RATE(BAUD_RATE) ((float)(F_CPU * 64 / (16 * (float)BAUD_RATE)) + 0.5)


void uart_putchar(char val)
{
	while (!(USART0.STATUS & USART_DREIF_bm));
	USART0.TXDATAL = val;
}

void uart_init(void)
{

	PORTB.OUTSET = (1<<2);
	PORTB.DIRSET = (1<<2);
	// set baud rate
	USART0.BAUD = (uint16_t)USART0_BAUD_RATE(38400);
	USART0.CTRLB |= USART_TXEN_bm;

	xfunc_out = uart_putchar;
}

void uart_disable(void)
{
	USART0.CTRLB = 0;
	USART0.BAUD = (uint16_t)0;
}
