/*
* ----------------------------------------------------------------------------
* THE COFFEEWARE LICENSE (Revision 1):
* <ihsan@kehribar.me> wrote this file. As long as you retain this notice you
* can do whatever you want with this stuff. If we meet some day, and you think
* this stuff is worth it, you can buy me a coffee in return.
* -----------------------------------------------------------------------------
* This library is based on this library: 
*   https://github.com/aaronds/arduino-nrf24l01
* Which is based on this library: 
*   http://www.tinkerer.eu/AVRLib/nRF24L01
* -----------------------------------------------------------------------------
*  Modified by: Kent B. Larsen
*/
#ifndef __NRF24_H__
#define __NRF24_H__

#include "nRF24L01.h"
#include <stdint.h>
#include "lofi.h"

#define LOW 0
#define HIGH 1

#define nrf24_ADDR_LEN 5

void    nrfInit(config_t *config);
void    nrfConfig(config_t *config, uint8_t pay_length);
uint8_t nrfIsSending(void);
uint8_t nrfGetStatus(void);
void	nrfFlushTx(void);
void    nrfFillTxFifo(config_t *config, uint8_t *buf, uint8_t buf_length);
void    nrfPulseCE(void);
void    nrfPowerUpTx(void);
void    nrfPowerDown(void);
void    spi_init(void);
void    nrfReadRegs(uint8_t reg, uint8_t* value, uint8_t len);
uint8_t nrfWriteRegs(uint8_t reg, uint8_t* value, uint8_t len);
uint8_t nrfWriteReg(uint8_t reg, uint8_t value);
uint8_t nrfReadReg(uint8_t reg);
uint8_t nrfRetransmit(void);

#endif /* __NRF24_H__ */
