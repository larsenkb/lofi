#ifndef __I2C_H__
#define __I2C_H__

#include <avr/io.h>
#include <util/delay_basic.h>
#include <avr/cpufunc.h>
#include <stdbool.h>


extern void I2C_Init(void);
extern void initAHT10(void);
extern uint32_t readAHT10Temp(void);
extern uint32_t readAHT10Humd(bool humdDone);


#endif // __I2C_H__ 
