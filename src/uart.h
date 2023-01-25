#ifndef __UART_H__
#define __UART_H__


#define UART_BAUD_RATE		9600


void uart_init(void);
void uart_disable(void);
void uart_putchar(char val);

#endif  /* __UART_H__ */
