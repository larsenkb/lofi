//-------------------------------------------------------------
// lofi + nrf24
//-------------------------------------------------------------
// This project was influenced by a LoFi board designed by
// David Cook and entered in a hackaday contest.
// See https://hackaday.io/project/1552-lofi
//
// At the beginning, I used OshPark to make some of his
// boards and hacked them to work with an NRF24l01+.
//
// I have mated the lofi board with a nrf24l01+ instead of using
// the 433 MHz transmitter described at the above link.
//
// I'm using the nrf24 in its very basic form, using minimal
// features.
//
// I am using parts of xprintf.[ch] by ChaN (see xprintf.c for copyright)
// I am using parts of nrf24.[ch] by <ihsan@ehribar.me>
// (see nrf24.c for license)
//
// The lofi+nrf24 combo draws ~2 uA in the idle mode.
// It can monitor one reed switch, Vcc and internal temperature.
// It uses the internal RC oscillator so timing is not very accurate.
// The switch can be configured to generate an interrupt on Pin Change
// which will trigger a transmission. Otherwise, it is only polled
// and switch state will be transmitted at the polling frequency.
// The polling period is configured in eeprom, to be a multiple
// of the TPL5111 period.
//
// A 10-bit incrementing count can also be enabled and will be
// sent at a frequency determined by eeprom and TPL5111.
//
// I am making my own board now that uses a TPL5111 to periodically
// wake the ATtiny84. I do not power down the t84 but instead,
// use a Pin Change function to monitor the TPL5111 DRVn pin.
// So, I continuously draw about 2uA.
// I chose this method, so that my original code did not have
// to change much. I can still use SRAM between sleeps.
// If I powered down the t84 between DRVn assertions, I would
// have to send all messages each time. I don't think there
// would be a method of only sending Vcc messages every n
// DRV assertions.
//
// I'm using spin loop delays. See util/delay_basic.h.
// _delay_loop_1 loop is three cycles and takes an 8-bit
// loop counter:
//		 3 * 1us * 256 is max delay at F_CPU = 1MHz
//		 3 * 4us * 256 is max delay at F_CPU = 250KHz
// _delay_loop_2 loop is four cycles and takes a 16-bit
// loop counter:
//		 4 * 1us * 65536 is max delay at F_CPU = 1MHz
//		 4 * 4us * 65536 is max delay at F_CPU = 250KHz
//
// Configuration is stored in the eeprom starting at addr 0.
// See config_t structure for details.
//
//---------------------------------------------------------

#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <string.h>

#include "lofi.h"
#include "nrf24.h"
#include "i2c.h"
#include "uart.h"
#include "xprintf.h"

#undef F_CPU
#define F_CPU 1000000UL
#include <util/delay_basic.h>
#include <util/delay.h>

const uint16_t revision = 1;	// increment this for each release

int spin_cnt;


// GLOBAL VARIABLES --------------------------------------------
sensor_t		sens_sw1;
sensor_t		sens_ctr;
sensor_t		sens_rev;
sensor_t		sens_vcc;
sensor_t		sens_temp;
sensor_t		sens_atemp;
sensor_t		sens_ahumd;
config_t		config;

// these hold how many TPL5111 periods to bypass before xmitting
uint16_t		swCnts;
uint16_t		vccCnts;
uint16_t		tempCnts;
uint16_t		ctrCnts;
uint16_t		atempCnts;
uint16_t		ahumdCnts;
uint16_t		atempCalibCnts;

#define	RF_MSGBUF_SIZE	8
uint8_t			rfMsgBuf[RF_MSGBUF_SIZE][NRF24_PAYLOAD_LEN-1];
uint8_t			rfMsgBufWr, rfMsgBufRd;


//****************************************************************
// pinChange_isr
//   for PA0..PA7
//   DRVn -> PA4
//ISR(PCINT0_vect)
ISR(PORTA_PORT_vect)
{
	if (TPL_DRV_INTERRUPT) {
		if (TPL_DRV_HI()) {	// only care about the rising edge
			FLAGS |= TPL_FLAG;
		}
		TPL_DRV_CLEAR_INTERRUPT;
	}
}

//****************************************************************
// pinChange_isr
//   for PB0..PB3
//   SW1  -> PB3
//ISR(PCINT1_vect)
ISR(PORTB_PORT_vect)
{
	if (SW_INTERRUPT) {
		FLAGS |= SW_FLAG;
		SW_CLEAR_INTERRUPT_FLAG;
	}
}

//****************************************************************
// main
//
int main(void)
{
	bool mcusr;

    FLAGS = 0;
	PWB_REV = 0xff;		// until it can get properly initialized from eeprom

	// read reason for reset
	mcusr = (RSTCTRL.RSTFR & RSTCTRL_PORF_bm) == RSTCTRL_PORF_bm;
	RSTCTRL.RSTFR = RSTCTRL.RSTFR;

	// read the config params from eeprom
	eeprom_read_block(&config, 0, sizeof(config));
	PWB_REV = config.pwbRev;

	// initialize RF msg buf indices
	rfMsgBufRd = 0;
	rfMsgBufWr = 0;

	// disable brownout
	CCP = CCP_IOREG_gc;
	BOD.CTRLA = 0;

	// disable watchdog
	CCP = CCP_IOREG_gc;
	WDT.CTRLA = 0;
	
	// disable Timer/Counter A
	TCA0.SINGLE.CTRLA = 0;

	// disable Timer/Counter B
	TCB0.CTRLA = 0;

	// Set Divide by 8 for 8MHz RC oscillator 
	// to get a 1MHz F_CPU
	CCP = CCP_IOREG_gc;
	CLKCTRL.MCLKCTRLA = 0;

	FAST_CLOCK();

	// disable Pullups

	// set unused pins to output low
	init_unused_pins();

	// turn off analog comparator
	AC0.CTRLA = 0;

	// turn off RTC
	RTC.CTRLA = 0;

	// initialze pin to reset TPL5111
	tpl_done_init();

    // init LED pin as OUTPUT
	// LED pin is a shared resource with txDbg
///	ledg_init();		// set as output/high even if not used

	// initialize SPI
	nrfInit(&config);
   
    // initialize uart if eeprom configured
	///config.en_txDbg = 1;
///	if (!config.en_txDbg) {
///		USART0.CTRLB = 0;	// disable USART RX and TX
///		ledg_init();
///	}

	// Initialize message structs
	msg_init(&sens_rev, SENID_REV);
	msg_init(&sens_ctr, SENID_CTR);
	msg_init(&sens_vcc, SENID_VCC);
	msg_init(&sens_temp, SENID_TEMP);
	msg_init(&sens_sw1, SENID_SW1);
	msg_init(&sens_atemp, SENID_ATEMP);
	msg_init(&sens_ahumd, SENID_AHUMD);

	// Enable TPL5111 DVRn pin change
	tpl_drv_init();

	// Delay 100ms if this is a POR; as per sec 5.6 in nrf doc
	if (mcusr) {
		dlyMS(100);
	}

	// switch to a lower clock rate while reading/writing NRF. For some
	// reason I can't get anywhere near 10MHz SPI CLK rate.
	//SLOW_CLOCK();

	// Initialize radio channel and payload length
	nrfConfig(&config, NRF24_PAYLOAD_LEN);
	nrfFlushTx();
	// clear IRQ causes
	nrfWriteReg(STATUS, ((1<<RX_DR) | (1<<TX_DS) | (1<<MAX_RT))); 

	// Power off radio as we go into our first sleep
	nrfPowerDown();            

	//FAST_CLOCK();

    // initialize msg delay counts so that first time through loop
	// all enabled messages will be transmitted
    swCnts = config.swCntsMax - 1;
	ctrCnts = config.ctrCntsMax - 1;
	vccCnts = config.vccCntsMax - 1;
	tempCnts = config.tempCntsMax - 1;
	atempCnts = config.atempCntsMax - 1;
	ahumdCnts = config.ahumdCntsMax - 1;
	atempCalibCnts = 0;

	if (config.en_atemp  || config.en_ahumd) {
		I2C_Init();					// Enable as master, no interrupts
		initAHT10();
	} else {
		TWI0.MCTRLA = 0;           // Disable peripheral
	}

	// calculate nbr of cycles to wait for nrf to receive ACK
	// _delay_loop_1 takes 3clks/loop * 4us/clk * 4 loops (3*4*4)
	spin_cnt = (config.setup_retr >> 4) & 0xF;
	spin_cnt++;
	spin_cnt *= 250;
	spin_cnt /= (3 * 4 * 4);
	spin_cnt += 2;

	// set sleep mode one time here
    set_sleep_mode(SLEEP_MODE_PWR_DOWN); // sleep mode is set here

	// Enable interrupts
    sei();

	// must be called after global interrupts are enabled
    // initialize uart if eeprom configured
	///config.en_txDbg = 1;
	if (config.en_txDbg) {
///		int ack = config.en_led_ack;
///		int nack = config.en_led_nack;
///		config.en_led_ack = 0;
///		config.en_led_nack = 0;
		uart_init();
		printConfig();
		dlyMS(100);
		uart_disable();
///		config.en_led_ack = ack;
///		config.en_led_nack = nack;
		config.en_txDbg = 0;
	} else {
		ledg_init();
	}


	// fake a TPL interrupt
	FLAGS = TPL_FLAG;

	//
	// Start of main loop
	//
	while (1) {
		uint8_t ledStatus;

#if 1
		if (FLAGS == 0) {
			SLOW_CLOCK();
			sleep_mode();
///			FAST_CLOCK();
		}
#else
	    set_sleep_mode(SLEEP_MODE_PWR_DOWN); // sleep mode is set here
		cli();
		if (FLAGS == 0) {
			// go to sleep and wait for interrupt (tpl5111 DRVn or switch pin change)
			SLOW_CLOCK();
			_NOP();
			_NOP();
			_NOP();
			_NOP();
			sleep_enable();
			sei();
			sleep_cpu();
			sleep_disable();
			sleep_mode();
			_NOP();
			_NOP();
			_NOP();
			_NOP();
			FAST_CLOCK();
		}
		sei();
#endif

		// initialize RF msg buf indices
		rfMsgBufRd = 0;
		rfMsgBufWr = 0;

		// can only execute this code if TPL5111 DRVn asserted
		// check to see if it is time to xmit a pkt...
		if (FLAGS & TPL_FLAG) {
			tpl_done_pulse();
			flags_update();
			// build messages to xmit
			msgs_build(0);
			FLAGS &= ~TPL_FLAG;
		} else {
			// build sw1 msg to xmit
			sw1_msg_build();
			//msgs_build(1);
		}

		// it is possible that there are no msgs to xmit...
		if (rfMsgBufRd == rfMsgBufWr) {
			continue;
		}

		// Set Divide by 8 for 8MHz RC oscillator 
		//SLOW_CLOCK();
		FAST_CLOCK();

		nrfPowerUpTx();
		_delay_loop_2(50 * 1);

		do {
			volatile int i;
			uint8_t retry;
			bool retransmit;

			nrfFlushTx();

			// clear IRQ causes
			nrfWriteReg(STATUS, ((1<<RX_DR) | (1<<TX_DS) | (1<<MAX_RT))); 

			// Automatically goes to TX mode
			nrfFillTxFifo(&config, &rfMsgBuf[rfMsgBufRd][0], NRF24_PAYLOAD_LEN-1);        

			retry = 1;

			do {
				// Start the transmission
				nrfPulseCE();

				// spin waiting for xmit to complete with good or max retries set
				// TBD calculate a proper wait time/count...
				i = spin_cnt;
				do {
					_delay_loop_2(70 * 1); // 3 * 4us * 4
					ledStatus = nrfGetStatus();
				} while (((ledStatus & ((1<<TX_DS) | (1<<MAX_RT))) == 0) && i--);

				// if we fell out of the wait loop something is wrong - retransmit
				if (i <= 0)
					ledStatus |= (1<<MAX_RT);

				// we tried to xmit the maximum nbr of times to no avail - try again...
				if (retry-- && (ledStatus & (1<<MAX_RT))) {
					// clear IRQ causes
					nrfWriteReg(STATUS, ((1<<RX_DR) | (1<<TX_DS) | (1<<MAX_RT))); 
					nrfRetransmit();
					retransmit = true;
				} else {
					retransmit = false;
				}
			} while (retransmit);

			// Bump the read index
			rfMsgBufRd = (rfMsgBufRd + 1) & (RF_MSGBUF_SIZE - 1);

#if 1
			// do I really need a delay here?
			if (rfMsgBufRd != rfMsgBufWr) {
				dlyMS(1);
			}
#endif

		} while (rfMsgBufRd != rfMsgBufWr);

		nrfPowerDown();            
	
		blinkLed(ledStatus);

    } //endof: while (1) {

    return 0;
}

//
// Blink LED(s) after a msg transmission to report status (ACK/NACK)
//
void blinkLed(uint8_t status)
{
	if (config.en_led_ack) {
		if (status & (1<<TX_DS)) {
			LEDG_ASSERT();
			dlyMS(2 * 1);
//			_delay_loop_1(50); // ~100us at 1MHz F_CPU
			LEDG_DEASSERT();
		}
	}
	if (config.en_led_nack) {
		if (status & (1<<MAX_RT)) {
			LEDG_ASSERT();
			dlyMS(2 * 1);
//			_delay_loop_1(50); // ~100us at 1MHz F_CPU
			LEDG_DEASSERT();
		}
	}
}

//
// print nrf24l01+ configuration out serial port
//
uint8_t  ta[10];
void printConfig(void)
{
#if 0
	SLOW_CLOCK();
	ta[0] = nrfReadReg(CONFIG);
    ta[1] = nrfReadReg(EN_AA);
    ta[2] = nrfReadReg(EN_RXADDR);
    ta[3] = nrfReadReg(SETUP_AW);
	ta[4] = nrfReadReg(SETUP_RETR);
    ta[5] = nrfReadReg(RF_CH);
    ta[6] = nrfReadReg(RF_SETUP);
    ta[7] = nrfReadReg(STATUS);
    ta[8] = nrfReadReg(OBSERVE_TX);
    ta[9] = nrfReadReg(CD);
	FAST_CLOCK();
    xprintf("\nnrf config:\n");
	xprintf("00:%02x\n", ta[0]);
    xprintf(" %02x", ta[1]);
    xprintf(" %02x", ta[2]);
    xprintf(" %02X", ta[3]);
	xprintf(" %02X", ta[4]);
    xprintf(" %02X", ta[5]);
    xprintf(" %02X", ta[6]);
    xprintf(" %02X", ta[7]);
    xprintf(" %02X\n", ta[8]);
    xprintf("09:%02X\n", ta[9]);
	_delay_loop_2(8000);
#endif
#if 0
	int i;
	xprintf("config.p0Addr[]:  ");
	for (i = 0; i < 5; i++)
		xprintf("%02X", config.p0Addr[4-i]);
	xprintf("\nconfig.p15Addr[]: ");
	for (i = 0; i < 5; i++)
		xprintf("%02X", config.p15Addr[4-i]);
	xprintf("\n");
	// read TX_ADDR
	SLOW_CLOCK();
	nrfReadRegs(0x10, ta, 5);
	FAST_CLOCK();
	xprintf("TX_ADDR:   %02X%02X%02X%02X%02X\n", ta[4], ta[3], ta[2], ta[1], ta[0]);
	_delay_loop_2(8000);
	// read RX_ADDR_P0
	SLOW_CLOCK();
	nrfReadRegs(RX_ADDR_P0, ta, 5);
	FAST_CLOCK();
	xprintf("RX_ADDR_P0:%02X%02X%02X%02X%02X\n", ta[4], ta[3], ta[2], ta[1], ta[0]);
	_delay_loop_2(8000);
	SLOW_CLOCK();
	// read RX_ADDR_P1
	nrfReadRegs(0x0b, ta, 5);
    ta[5] = nrfReadReg(0x0c);
    ta[6] = nrfReadReg(0x0d);
    ta[7] = nrfReadReg(0x0e);
    ta[8] = nrfReadReg(0x0f);
	FAST_CLOCK();
	xprintf("RX_ADDR_P1:%02X%02X%02X%02X%02X", ta[4], ta[3], ta[2], ta[1], ta[0]);
    xprintf("  _P2:%02X", ta[5]);
    xprintf(" _P3:%02X", ta[6]);
    xprintf(" _P4:%02X", ta[7]);
    xprintf(" _P5:%02X\n", ta[8]);
	_delay_loop_2(8000);
    ta[1] = nrfReadReg(EN_AA);
    ta[2] = nrfReadReg(EN_RXADDR);
	xprintf("EN_AA: %02X   EN_RXADDR: %02X\n", ta[1], ta[2]);
#endif
#if 0
	SLOW_CLOCK();
    ta[0] = nrfReadReg(0x11);
    ta[1] = nrfReadReg(0x12);
    ta[2] = nrfReadReg(0x13);
    ta[3] = nrfReadReg(0x14);
    ta[4] = nrfReadReg(0x15);
    ta[5] = nrfReadReg(0x16);
    ta[6] = nrfReadReg(0x17);
    ta[7] = nrfReadReg(0x1c);
    ta[8] = nrfReadReg(0x1d);
	FAST_CLOCK();
    xprintf("11:%02X", ta[0]);
    xprintf("  12:%02X", ta[1]);
    xprintf("  13:%02X", ta[2]);
    xprintf("  14:%02X", ta[3]);
    xprintf("  15:%02X", ta[4]);
    xprintf("  16:%02X", ta[5]);
    xprintf("  17:%02X\n", ta[6]);
    xprintf("1C:%02X", ta[7]);
    xprintf("  1D:%02X\n", ta[8]);
	_delay_loop_2(4000);
#endif
	return;
}


//------------------------------------------------------------------
// readVccTemp - read Vcc (indirectly) or Temp through ADC subsystem
//
// Returns the 10-bit ADC value.
// On each reading we: enable the ADC, take the measurement,
// and then disable the ADC for power savings.
// This takes >1ms because the internal reference voltage must
// stabilize each time the ADC is enabled.
// For faster readings, you could initialize once, and then take
// multiple fast readings, just make sure to disable the ADC
// before going to sleep so you don't waste power. 
// I got this technique from:
//   http://wp.josh.com/2014/11/06/battery-fuel-guage-with-zero-
//   parts-and-zero-pins-on-avr/
//
uint16_t readVccTemp(uint8_t mux_select)
{
	uint16_t adc;

	VREF.CTRLA = VREF_ADC0REFSEL_1V1_gc;
	ADC0.CTRLC = ADC_REFSEL_VDDREF_gc | ADC_PRESC_DIV256_gc; // 78kHz clock
	if (mux_select == VCC_MUX)
		ADC0.MUXPOS = ADC_MUXPOS_INTREF_gc;              // Measure INTREF   
	else
		ADC0.MUXPOS = ADC_MUXPOS_TEMPSENSE_gc;           // Measure INTREF   
	ADC0.CTRLA = ADC_ENABLE_bm;                          // Single, 10-bit
	
	ADC0.COMMAND = ADC_STCONV_bm;			// Start conversion
											//
	while (ADC0.COMMAND & ADC_STCONV_bm) ;

	adc = ADC0.RES;
	ADC0.CTRLA = 0;                          // Disable ADC

	return (adc);
}

void msg_init(sensor_t *s, int id)
{
	memset((void*)s, 0, sizeof(sensor_t));
    s->sensorId = id;

	switch(id) {
	case SENID_REV:
		s->hi = ((revision >> 8) & 0xf);
		s->mid = (revision & 0xff);
		s->low = PWB_REV;
		break;
	case SENID_SW1:
		// Initialize switch 1 capability/structure if eeprom configured
		if (config.en_sw1) {
			init_switch();
			s->seq = 2; // init to 2 because it is called 2 times before first xmit
			getSw1(0);
			if (config.sw1_pc) {
				init_switch_PC();
			}
		} else {
			// if we leave pin as input, it will draw more current if it oscillates
			// but if we pgm pin as output and there REALLY is a switch connected
			// we are would do damage. That is why there is a series resistor on
			// switch pin.
			safe_switch();
		}
		break;
	}
}

//
// Update flags to know what packets to build for xmission
//
void flags_update(void)
{
	// inc count and set flag if time to xmit a message
	if (config.en_sw1) {
		if (++swCnts >= config.swCntsMax) {
			swCnts = 0;
			FLAGS |= SW_FLAG;
		}
	}
	// inc count and set flag if time to xmit a message
	if (config.en_ctr) {
		if (++ctrCnts >= config.ctrCntsMax) {
			ctrCnts = 0;
			FLAGS |= CTR_FLAG;
		}
	}
	// inc count and set flag if time to xmit a message
	if (config.en_vcc) {
		if (++vccCnts >= config.vccCntsMax) {
			vccCnts = 0;
			FLAGS |= VCC_FLAG;
		}
	}
	// inc count and set flag if time to xmit a message
	if (config.en_temp) {
		if (++tempCnts >= config.tempCntsMax) {
			tempCnts = 0;
			FLAGS |= TEMP_FLAG;
		}
	}
	// inc count and set flag if time to xmit a message
	if (config.en_atemp) {
		if (++atempCnts >= config.atempCntsMax) {
			atempCnts = 0;
			FLAGS |= ATEMP_FLAG;
		}
	}
	// inc count and set flag if time to xmit a message
	if (config.en_ahumd) {
		if (++ahumdCnts >= config.ahumdCntsMax) {
			ahumdCnts = 0;
			FLAGS |= AHUMD_FLAG;
		}
	}
}

//
// read switch one and update state
//
uint8_t  getSw1(uint8_t pc_triggered)
{
	register uint8_t pin_debounce = 0xaa;

	// debounce read switch
	do {
		pin_debounce <<= 1;
		_delay_loop_1(2); // ~20us at 1MHz F_CPU
		pin_debounce |= read_switch();
	} while ((pin_debounce != 0) && (pin_debounce != 0xff));

	pin_debounce &= 1;
	sens_sw1.trig = pc_triggered;
	sens_sw1.closed = config.sw1_rev ^ pin_debounce;
	sens_sw1.seq++;
	return (*(uint8_t *)&sens_sw1);
}

void sw1_msg_build(void)
{
	// build a Switch message if flag set
	if (FLAGS & SW_FLAG) {
		FLAGS &= ~SW_FLAG;
		rfMsgBuf[rfMsgBufWr][0] = getSw1(1);
		rfMsgBuf[rfMsgBufWr][1] = 0;
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
	}
}

//
// Build and queue packets for xmission
//
void msgs_build(int pc_triggered)
{

	// build a Switch message if flag set
	if (FLAGS & SW_FLAG) {
		FLAGS &= ~SW_FLAG;
		rfMsgBuf[rfMsgBufWr][0] = getSw1(pc_triggered);
		rfMsgBuf[rfMsgBufWr][1] = 0;
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
	}

	// build a Vcc message if flag set and a rev msg
	if (FLAGS & VCC_FLAG) {
		int16_t vcc = readVccTemp(VCC_MUX);

		vcc += config.vccFudge;
		FLAGS &= ~VCC_FLAG;
		sens_vcc.low = vcc & 0xFF;
		sens_vcc.hi = (vcc>>8) & 0xF;
		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_vcc, sizeof(sens_vcc));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		sens_vcc.seq++;

		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_rev, sizeof(sens_rev));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		sens_rev.seq++;
	}

	// build a Temperature message if flag set
	if (FLAGS & TEMP_FLAG) {
		int16_t temp = readVccTemp(TEMP_MUX);
		temp += config.tempFudge;
		FLAGS &= ~TEMP_FLAG;
		sens_temp.low = temp & 0xFF;
		sens_temp.hi = (temp>>8) & 0x3;
		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_temp, sizeof(sens_temp));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		sens_temp.seq++;
	}

	// build a counter message if flag set
	if (FLAGS & CTR_FLAG) {
		FLAGS &= ~CTR_FLAG;
		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_ctr, sizeof(sens_ctr));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		if (++sens_ctr.low == 0)
			sens_ctr.hi++;
		sens_ctr.seq++;
	}
	
	bool humdDone = false;

	// calibrate AHT10 after n atemp or ahumd msgs
	if (FLAGS & (ATEMP_FLAG | AHUMD_FLAG)) {
		if (++atempCalibCnts >= config.atempCalibCntsMax) {
			atempCalibCnts = 0;
			initAHT10();
			dlyMS(100);
		}
	}

	// build an AHT10 Temperature message if flag set
	if (FLAGS & ATEMP_FLAG) {
		uint32_t atemp = readAHT10Temp();
		humdDone = true;
		atemp += config.atempFudge;
		FLAGS &= ~ATEMP_FLAG;
		sens_atemp.low = atemp & 0xFF;
		sens_atemp.mid = (atemp>>8) & 0xff;
		sens_atemp.hi = (atemp>>16) & 0xf;
		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_atemp, sizeof(sensor_t));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		sens_atemp.seq++;
	}

	// build an AHT10 Humidity message if flag set
	if (FLAGS & AHUMD_FLAG) {
		uint32_t ahumd = readAHT10Humd(humdDone);
		ahumd += config.ahumdFudge;
		FLAGS &= ~AHUMD_FLAG;
		sens_ahumd.low = ahumd & 0xFF;
		sens_ahumd.mid = (ahumd>>8) & 0xff;
		sens_ahumd.hi = (ahumd>>16) & 0xf;
		memcpy(&rfMsgBuf[rfMsgBufWr][0], &sens_ahumd, sizeof(sensor_t));
		rfMsgBufWr = (rfMsgBufWr + 1) & (RF_MSGBUF_SIZE - 1);
		sens_ahumd.seq++;
	}

}

//
// a milli-second delay routine (spin loop)
//
void dlyMS(uint16_t ms)
{
	while(ms--) {
		_delay_loop_2(250);
	}
}

//
// define TPL_DONE pin and macro; must be at least 0.1us wide
// and rising edge must be at least 0.1us later that rising edge of DRV
//
void tpl_done_init(void)
{
	TPL_DONE_INIT();
}

//
// define TPL_DONE pin and macro; must be at least 0.1us wide
// and rising edge must be at least 0.1us later that rising edge of DRV
//
void tpl_done_pulse(void)
{
	TPL_DONE_PULSE();
}

//
// Initialize pin to recieve TPL5111 DRV interrupt
//
void tpl_drv_init(void)
{
	TPL_DRV_INIT();
}

//
// Initialize LED control pin
//
void ledg_init(void)
{
///	if (config.en_led_ack || config.en_led_nack) {
		LEDG_INIT();
///	}
}

//
// Read reed switch input
//
uint8_t read_switch(void)
{
	return (SW_READ());
}

//
// Put the reed switch input pin in safe state; it won't be used
// We will be in polling mode
//
void safe_switch(void)
{
	SW_SAFE();
}

//
// Initialize input pin to be controlled by reed switch
//
void init_switch(void)
{
	SW_INIT();
}

//
// Initialize input pin so that reed switch can generate an interrupt
//
void init_switch_PC(void)
{
	SW_INIT_PC();
}

//
// Put the unused pins in safe mode
//
void init_unused_pins(void)
{
}
