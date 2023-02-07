#include "i2c.h"

#define SCL 0	// PB0 pin 9
#define SDA 1	// PB1 pin 8

#define AHT10_Addr  0x38

static uint32_t const FREQUENCY = 400000L;  // Hardware I2C clock in Hz
static uint32_t const T_RISE = 300L;        // Rise time
static int I2Ccount;


void I2C_Init(void)
{
  PORTB.DIRCLR = (1<<SCL);
  PORTB.DIRCLR = (1<<SDA);
//  uint32_t baud = ((F_CPU/FREQUENCY) - (((F_CPU*T_RISE)/1000)/1000)/100 - 10)/2;
  TWI0.MBAUD = (uint8_t)1;
  TWI0.MCTRLA = TWI_ENABLE_bm;           // Enable as master, no interrupts
  TWI0.MSTATUS = TWI_BUSSTATE_IDLE_gc;
}

static bool I2C_Start(uint8_t address, int readcount)
{
  bool read;
  if (readcount == 0) read = 0;                           // Write
  else { I2Ccount = readcount; read = 1; }                // Read
  TWI0.MADDR = address<<1 | read;                         // Send START condition
  while (!(TWI0.MSTATUS & (TWI_WIF_bm | TWI_RIF_bm)));    // Wait for write or read interrupt flag
  if (TWI0.MSTATUS & TWI_ARBLOST_bm) {                    // Arbitration lost or bus error
    while (!(TWI0.MSTATUS & TWI_BUSSTATE_IDLE_gc));       // Wait for bus to return to idle state
    return false;
  } else if (TWI0.MSTATUS & TWI_RXACK_bm) {               // Address not acknowledged by client
    TWI0.MCTRLB |= TWI_MCMD_STOP_gc;                      // Send stop condition
    while (!(TWI0.MSTATUS & TWI_BUSSTATE_IDLE_gc));       // Wait for bus to return to idle state
    return false;
  }
  return true;                                 // Return true if slave gave an ACK

}

static void I2C_Stop(void)
{
  TWI0.MCTRLB |= TWI_MCMD_STOP_gc;                   // Send STOP
  while (!(TWI0.MSTATUS & TWI_BUSSTATE_IDLE_gc));   // Wait for bus to return to idle state
}

static bool I2C_Write(uint8_t dat)
{
  TWI0.MCTRLB = TWI_MCMD_RECVTRANS_gc;                            // Prime transaction
  TWI0.MDATA = dat;                                              // Send data
  while (!(TWI0.MSTATUS & TWI_WIF_bm));                           // Wait for write to complete
  if (TWI0.MSTATUS & (TWI_ARBLOST_bm | TWI_BUSERR_bm)) return false; // Fails if bus error or arblost
  return !(TWI0.MSTATUS & TWI_RXACK_bm);                          // Returns true if slave gave an ACK
}

static uint8_t I2C_Read(void)
{
  if (I2Ccount != 0) I2Ccount--;
  while (!(TWI0.MSTATUS & TWI_RIF_bm));                           // Wait for read interrupt flag
  uint8_t data = TWI0.MDATA;
  // Check slave sent ACK?
  if (I2Ccount != 0) TWI0.MCTRLB = TWI_MCMD_RECVTRANS_gc;         // ACK = more bytes to read
  else TWI0.MCTRLB = TWI_ACKACT_NACK_gc;                          // Send NAK
  return data;
}

uint8_t I2C_ReadLast(void)
{
  I2Ccount = 0;
  return I2C_Read();
}


static uint8_t raw[6];
static uint32_t rawTemp;
static uint32_t rawHumd;

static void readAHT10(void)
{
	// initiate a sensor reading
	I2C_Start(AHT10_Addr, 0);
	I2C_Write( 0xac );
	I2C_Write( 0x33 );
	I2C_Write( 0x00 );
	I2C_Stop();

	// loop/wait until reading done
	uint8_t stat;
	do {
		_delay_loop_2(1000);
		I2C_Start(0x70>>1, 1);
		stat = I2C_Read();
		I2C_Stop();
	} while ((stat & 0x80) == 0x80);

	// read Temperature and Humidity
	I2C_Start(0x70>>1, 6);
	raw[0] = I2C_Read();
	raw[1] = I2C_Read();
	raw[2] = I2C_Read();
	raw[3] = I2C_Read();
	raw[4] = I2C_Read();
	raw[5] = I2C_Read();
	I2C_Stop();
	
#if 0
	// go into low power mode
	_delay_loop_2(5);
	I2C_Start();
	I2C_Write( 0x70 );
	I2C_Write( 0xe1 );
	I2C_Write( 0x08 );
	I2C_Write( 0x00 );
	I2C_Stop();
#endif

	rawHumd = raw[1];
	rawHumd = (rawHumd<<8) + raw[2];
	rawHumd = (rawHumd<<4) + ((raw[3]>>4) & 0xF);

	rawTemp = raw[3] & 0xF;
	rawTemp = (rawTemp<<8) + raw[4];
	rawTemp = (rawTemp<<8) + raw[5];
}

uint32_t readAHT10Temp(void)
{
	readAHT10();
	return rawTemp;
}

uint32_t readAHT10Humd(bool humdDone)
{
	if (!humdDone) {
		readAHT10();
	}
	return rawHumd;
}

void initAHT10(void)
{
	I2C_Start(0x70>>1, 0);
	I2C_Write( 0xe1 );
	I2C_Write( 0x08 );
	I2C_Write( 0x00 );
	I2C_Stop();
}
