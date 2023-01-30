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


//#define USART_BAUD_RATE(BAUD_RATE) ((float)(F_CPU * 64 / (16 * (float)BAUD_RATE)) + 0.5)
#define USART_BAUD_RATE(BAUD_RATE) (uint16_t)(((float)(F_CPU * 52.0) / (16.0 * (float)BAUD_RATE)) + 0.5)

extern void (*xfunc_out)(char);	/* Pointer to the output stream */

void uart_putchar(char val)
{
	while (!(USART0.STATUS & USART_DREIF_bm)) ;
	USART0.TXDATAL = val;
	while (!(USART0.STATUS & USART_DREIF_bm)) ;
}

void uart_init(void)
{
	// set baud rate
	USART0.BAUD = (uint16_t)USART_BAUD_RATE(9600);
///	USART0.CTRLA = 0;
///	USART0.CTRLC = 0x03;

	// enable TX only
	USART0.CTRLB |= USART_TXEN_bm;
	PORTB.DIRSET = (1<<2);

	xfunc_out = uart_putchar;
}

void uart_disable(void)
{
	USART0.CTRLB &= ~USART_TXEN_bm;
}
