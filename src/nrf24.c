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
#include <avr/io.h>
#include <avr/cpufunc.h>
#include <util/delay_basic.h>
#include "nrf24.h"

#define EN_SPI_HW	1

static uint8_t nrf24_CONFIG;

static uint8_t gstatus;

static uint8_t (*spi_xfer)(uint8_t tx);

#if EN_SPI_HW
uint8_t spi_transfer_HW(uint8_t tx)
{

	SPI0.DATA = tx;

	while ((SPI0.INTFLAGS & 0x80) == 0)
		_NOP();
	return SPI0.DATA;

}

#else

uint8_t spi_transfer_BB(uint8_t tx)
{
	register uint8_t i;
    register uint8_t rx = 0;    

	//USIDR = (uint8_t)tx;
    for (i = 0x80; i; i >>= 1) {

        if (tx & i) {
			ASSERT_MOSI();
        } else {
			DEASSERT_MOSI();
        }

		ASSERT_SCK();

		if (PORTA.IN & MISO) {
            rx |= i;
        }

		DEASSERT_SCK();

    }
    return rx;
}
#endif

void spi_init(void)
{
	PORTA.DIRSET = CSN;		// OUTPUT
    PORTA.DIRSET = CE;		// OUTPUT
	DEASSERT_CE();
	DEASSERT_CSN();
#if EN_SPI_HW
    PORTA.DIRSET = SCK;		// OUTPUT
	DEASSERT_SCK();
	PORTA.DIRSET = MOSI;	// OUTPUT
///	PORTA.DIRCLR = MISO;	// INPUT
	spi_xfer = spi_transfer_HW;
	SPI0.CTRLB = /*SPI_BUFWR_bm |*/ SPI_SSD_bm;
	SPI0.CTRLA = SPI_MASTER_bm | SPI_ENABLE_bm | SPI_CLK2X_bm; // | (0x01<<1);
#else
    PORTA.DIRSET = SCK;		// OUTPUT
	DEASSERT_SCK();
	PORTA.DIRSET = MOSI;	// OUTPUT
	PORTA.DIRCLR = MISO;	// INPUT
	SPI0.CTRLA = 0;			// disable HW SPI
	spi_xfer = spi_transfer_BB;
#endif
}

void nrfInit(config_t *config) 
{
    spi_init();

	if (config->en_irq) {
		nrf24_CONFIG = ((1<<MASK_RX_DR) | (0<<MASK_TX_DS) | (0<<MASK_MAX_RT) | (1<<EN_CRC) | (1<<CRCO));
	} else {
		nrf24_CONFIG = ((1<<MASK_RX_DR) | (1<<MASK_TX_DS) | (1<<MASK_MAX_RT) | (1<<EN_CRC) | (1<<CRCO));
	}
}


/* configure the module */
void nrfConfig(config_t *config, uint8_t pay_length)
{
	uint8_t tval;
	uint8_t pipe;

	// calculate pipe number this node is...
	pipe = config->nodeId % 6;  // remainder 0-5

	// initialize pipe addresses in config if not done already
	// remember p0Addr[0] is LSByte
	if (config->p0Addr[0] == 0xFF) {
		config->p0Addr[0] = 0xE7;
		config->p0Addr[1] = 0xE7;
		config->p0Addr[2] = 0xE7;
		config->p0Addr[3] = 0xE7;
		config->p0Addr[4] = 0xE7;
	}

	// remember p15Addr[0] is LSByte
	if (config->p15Addr[0] == 0xFF) {
		config->p15Addr[0] = 0xC2;
		config->p15Addr[1] = 0xC2;
		config->p15Addr[2] = 0xC2;
		config->p15Addr[3] = 0xC2;
		config->p15Addr[4] = 0xC2;
		config->pxAddr[0] = 0xC3;
		config->pxAddr[1] = 0xC4;
		config->pxAddr[2] = 0xC5;
		config->pxAddr[3] = 0xC6;
	}

	nrfWriteRegs(RX_ADDR_P1, config->p15Addr, 5); 
    nrfWriteReg(RX_ADDR_P2, config->pxAddr[0]);
    nrfWriteReg(RX_ADDR_P3, config->pxAddr[1]);
    nrfWriteReg(RX_ADDR_P4, config->pxAddr[2]);
    nrfWriteReg(RX_ADDR_P5, config->pxAddr[3]);

	if (pipe > 1)
		config->p15Addr[0] = config->pxAddr[pipe-2];

	if (pipe == 0) {
		nrfWriteRegs(TX_ADDR, config->p0Addr, 5); 
		nrfWriteRegs(RX_ADDR_P0, config->p0Addr, 5); 
	} else {
		nrfWriteRegs(TX_ADDR, config->p15Addr, 5); 
		nrfWriteRegs(RX_ADDR_P0, config->p15Addr, 5); 
	}

    // Set RF channel
    nrfWriteReg(RF_CH, config->rf_chan);

	// Set length of incoming payload 
    // Use static payload length ...
	///KBL TODO: only write next reg if en_aa set???
	nrfWriteReg(RX_PW_P0, 0); //pay_length); // Auto-ACK pipe ...
	nrfWriteReg(RX_PW_P1, 0); // Auto-ACK pipe ...
	nrfWriteReg(RX_PW_P2, 0); // Auto-ACK pipe ...
	nrfWriteReg(RX_PW_P3, 0); // Auto-ACK pipe ...
	nrfWriteReg(RX_PW_P4, 0); // Auto-ACK pipe ...
	nrfWriteReg(RX_PW_P5, 0); // Auto-ACK pipe ...

    // configure RF speed and power gain
	tval = (config->rf_gain & 0x3) << 1;
	if (config->spd_1M) {
		// do nothing
	} else if (config->spd_250K) {
		tval |= 0x20;
	} else {
		tval |= 0x08;
	}
	nrfWriteReg(RF_SETUP, tval | 0);

    // Auto Acknowledgment
	if (config->en_aa) {
		nrfWriteReg(EN_AA, 1);
		nrfWriteReg(SETUP_RETR,config->setup_retr);
	} else {
		nrfWriteReg(EN_AA, 0);
		nrfWriteReg(SETUP_RETR, 0);
	}

    // Enable RX addresses
    nrfWriteReg(EN_RXADDR, 1);

	// Dynamic NO ACK feature
	if (config->en_aa && config->en_dyn_ack) {
		nrfWriteReg(FEATURE, 0x01);
	} else {
		nrfWriteReg(FEATURE, 0x00);
	}
}

/* Clocks only one byte into the given nrf24 register */
uint8_t nrfWriteReg(uint8_t reg, uint8_t value)
{
	ASSERT_CSN();
	gstatus = (*spi_xfer)(W_REGISTER | (REGISTER_MASK & reg));
	(*spi_xfer)(value);
	DEASSERT_CSN();
	return gstatus;
}

// Write to a multi-byte register
uint8_t nrfWriteRegs(uint8_t reg, uint8_t *buf, uint8_t buf_length)
{
	uint8_t i;

	ASSERT_CSN();
	gstatus = (*spi_xfer)(W_REGISTER | (REGISTER_MASK & reg));
	for (i = 0; i < buf_length; i++) 
		(*spi_xfer)(buf[i]);
	DEASSERT_CSN();
	return gstatus;
}

// Write cmd to flush transmit FIFO
void nrfFlushTx(void)
{
	ASSERT_CSN();
	gstatus = (*spi_xfer)(FLUSH_TX);     
	DEASSERT_CSN();
}

// Sends a data package to the default address. Be sure to send the correct
// amount of bytes as configured as payload on the receiver.
void nrfFillTxFifo(config_t *config, uint8_t *buf, uint8_t buf_length) 
{    
	uint8_t i;

	// Write payload cmd and write payload
	ASSERT_CSN();
	if (config->en_aa && config->en_dyn_ack) {
	    gstatus = (*spi_xfer)(W_TX_PAYLOAD_NOACK);
	} else {
		gstatus = (*spi_xfer)(W_TX_PAYLOAD);
	}
	(*spi_xfer)(config->nodeId);
	for (i=0; i<buf_length; i++) {
		(*spi_xfer)(buf[i]);
	}
	DEASSERT_CSN();
}


// Start the transmission
void nrfPulseCE(void)
{
	ASSERT_CE();
	_delay_loop_1(20);
	DEASSERT_CE();
}

// returns 1 (true) if still sending; i.e. TX_DS nor MAX_RT has been asserted
// or IRQn has not been asserted, if polling
uint8_t nrfIsSending()
{
	// read the current status
	gstatus = nrfGetStatus();
	return (0 == (gstatus & ((1<<TX_DS) | (1<<MAX_RT))));
}


uint8_t nrfGetStatus(void)
{
	ASSERT_CSN();
	gstatus = (*spi_xfer)(NOP);
	DEASSERT_CSN();
	return gstatus;
}

uint8_t nrfRetransmit(void)
{
	ASSERT_CSN();
	gstatus = (*spi_xfer)(REUSE_TX_PL);
	DEASSERT_CSN();
	return gstatus;
}

void nrfPowerUpTx(void)
{
	nrfWriteReg(CONFIG, nrf24_CONFIG | ((1<<PWR_UP) | (0<<PRIM_RX)));
}

/* Read single register from nrf24 */
uint8_t nrfReadReg(uint8_t reg)
{
	uint8_t rv = 0;

	ASSERT_CSN();
	gstatus = (*spi_xfer)(reg & REGISTER_MASK);
	rv = (*spi_xfer)(rv);
	DEASSERT_CSN();
	return rv;
}

// Read multiple register(s) from nrf24
// Reads LSByte first into lowest buffer location
void nrfReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
	uint8_t i;

	ASSERT_CSN();
	gstatus = (*spi_xfer)(R_REGISTER | (REGISTER_MASK & reg));
	for (i=0; i<len; i++) {
		buf[i] = (*spi_xfer)(buf[i]);
	}
	DEASSERT_CSN();
}

void nrfPowerDown()
{
	nrfWriteReg(CONFIG, nrf24_CONFIG);
}
