//-------------------------------------------------------------
// lofi.h
//-------------------------------------------------------------
//
// Configuration is stored in the eeprom starting at addr 0.
// See config_t structure for details.
//
//---------------------------------------------------------

#ifndef __LOFI_H__
#define __LOFI_H__

#define EEPROM_NODEID_ADR		((uint8_t *)0)
#define NRF24_PAYLOAD_LEN		(sizeof(sensor_t) + 1)
///#define TXBUF_SIZE				8	// must be a power of 2!!!

// PORTA                    physical pkg pin  arduino pin#
#define DONE_PORT	PORTA
#define DONE_PIN	6	//		4				2
#define DRV_PORT	PORTA
#define DRV_PIN		7	//		5				3

// PORTB
#define CE_PORT		PORTB
#define CE_PIN		3	//		8				6
#define CSN_PORT	PORTB
#define CSN_PIN		4	//		7				5

// PORTA
#define SCK_PORT	PORTA
#define SCK_PIN		3	//		19				16
#define MISO_PORT	PORTA
#define MISO_PIN	2	//		18				15
#define MOSI_PORT	PORTA
#define MOSI_PIN	1	//		17				14
#define IRQ_PORT	PORTA
#define IRQ_PIN		5	//		3				1

// PORTB
#define SCL_PORT	PORTB
#define SCL_PIN		0	//		11				9
#define SDA_PORT	PORTB
#define SDA_PIN		1	//		10				8

// PORTB
#define SW_PORT		PORTB
#define SW_PIN		5	//		6				4

// PORTB shares pin with USART TX
#define LEDG_PORT	PORTB
#define LEDG_PIN	2	//		9				7

// PORTB shares pin with LEDG
#define TX_PORT		PORTB
#define TX_PIN	    2	//		9				7

#define INIT_SCL() (SCL_PORT.DIRCLR = (1<<SCL_PIN))
#define INIT_SDA() (SDA_PORT.DIRCLR = (1<<SDA_PIN))

#define ASSERT_CE()		(CE_PORT.OUTSET = (1<<CE_PIN))
#define DEASSERT_CE()	(CE_PORT.OUTCLR = (1<<CE_PIN))
#define ASSERT_CSN()	(CSN_PORT.OUTCLR = (1<<CSN_PIN))
#define DEASSERT_CSN()	(CSN_PORT.OUTSET = (1<<CSN_PIN))
#define ASSERT_SCK()	(SCK_PORT.OUTSET = (1<<SCK_PIN))
#define DEASSERT_SCK()	(SCK_PORT.OUTCLR = (1<<SCK_PIN))
#define ASSERT_MOSI()	(MOSI_PORT.OUTSET = (1<<MOSI_PIN))
#define DEASSERT_MOSI()	(MOSI_PORT.OUTCLR = (1<<MOSI_PIN))
#define	INIT_CSN() do { CSN_PORT.DIRSET = (1<<CSN_PIN); DEASSERT_CSN(); } while(0)	// OUTPUT
#define	INIT_CE() do { CE_PORT.DIRSET = (1<<CE_PIN); DEASSERT_CE(); } while(0)		// OUTPUT
#define INIT_SCK() do { SCK_PORT.DIRSET = (1<<SCK_PIN); DEASSERT_SCK(); } while(0)		// OUTPUT
#define INIT_MOSI() do { MOSI_PORT.DIRSET = (1<<MOSI_PIN); } while(0)	// OUTPUT
#define INIT_MISO() do { MISO_PORT.DIRCLR = (1<<MISO_PIN); } while(0)	// INPUT
#define INIT_IRQ() do { IRQ_PORT.DIRCLR = (1<<IRQ_PIN); } while(0)	// INPUT
#define READ_MISO() (MISO_PORT.IN & (1<<MISO_PIN))

// PORTA PIN6
#define TPL_DONE_INIT() do { DONE_PORT.DIRSET = (1<<DONE_PIN); DONE_PORT.OUTCLR = (1<<DONE_PIN); } while(0)
#define TPL_DONE_PULSE() do { DONE_PORT.OUTSET = (1<<DONE_PIN); DONE_PORT.OUTCLR = (1<<DONE_PIN); } while(0)

// PORTA PIN7
#define TPL_DRV_INIT() do { DRV_PORT.DIRCLR = (1<<DRV_PIN); DRV_PORT.PIN7CTRL = 1; } while(0)
#define TPL_DRV_INTERRUPT() (DRV_PORT.INTFLAGS & (1<<DRV_PIN))
#define TPL_DRV_CLEAR_INTERRUPT() (DRV_PORT.INTFLAGS = (1<<DRV_PIN))
#define TPL_DRV_HI() (DRV_PORT.IN & (1<<DRV_PIN))

// PORTB PIN2 for LEDG
//#define LEDG_INIT() do { PORTB.DIRSET = (1<<LEDG_PIN); PORTB.OUTSET = (1<<LEDG_PIN); } while(0)
#if 1
#define LEDG_DEASSERT() (LEDG_PORT.OUTSET = (1<<LEDG_PIN))
#define LEDG_ASSERT()   (LEDG_PORT.OUTCLR = (1<<LEDG_PIN))
#define LEDG_INIT() do { LEDG_PORT.DIRSET = (1<<LEDG_PIN); LEDG_DEASSERT(); } while(0)
#else
#define LEDG_INIT() do { LEDG_PORT.OUTSET = (1<<LEDG_PIN); LEDG_PORT.DIRSET = (1<<LEDG_PIN); } while(0)
#define LEDG_DEASSERT() (LEDG_PORT.OUTSET = (1<<LEDG_PIN))
#define LEDG_ASSERT()   (LEDG_PORT.OUTCLR = (1<<LEDG_PIN))
#endif

// PORTB PIN2 for USART
#define UART_TX_INIT() do { TX_PORT.DIRSET = (1<<TX_PIN); TX_PORT.OUTSET = (1<<TX_PIN); } while(0)

// PORTB PIN5
#define SW_READ() ((PORTB.IN >> SW_PIN) & 1)
#define SW_SAFE() do { PORTB.DIRSET = (1<<SW_PIN); PORTB.OUTCLR = (1<<SW_PIN); } while(0)
#define SW_INIT() (PORTB.DIRCLR = (1<<SW_PIN))
#define SW_INIT_PC() do { PORTB.DIRCLR = (1<<SW_PIN); PORTB.PIN5CTRL |= PORT_ISC_BOTHEDGES_gc; } while(0)
#define SW_INTERRUPT (PORTB.INTFLAGS & (1<<SW_PIN))
#define SW_CLEAR_INTERRUPT_FLAG (PORTB.INTFLAGS = (1<<SW_PIN))

// define macros to slow clock even more than fuse setting
// 16MHz internal oscillator / 16 == 1MHz
#define FAST_CLOCK() do {       \
		CCP = CCP_IOREG_gc;		\
		CLKCTRL.MCLKCTRLB = (1<<1) | 1; \
	} while (0)

// 16MHz internal oscillator / 64 == 250KHz
#define SLOW_CLOCK() do {       \
		CCP = CCP_IOREG_gc;		\
		CLKCTRL.MCLKCTRLB = (5<<1) | 1; \
	} while (0)

#define PWB_REV       GPIOR1

// use one of the unused internal I/O registers as a 1-clock access register
#define FLAGS        GPIOR0
#define TPL_FLAG     (1<<0)
#define SW_FLAG      (1<<1)
#define CTR_FLAG     (1<<2)
#define VCC_FLAG     (1<<3)
#define TEMP_FLAG    (1<<4)
#define ATEMP_FLAG   (1<<5)
#define AHUMD_FLAG   (1<<6)

#define VCC_MUX		0
#define TEMP_MUX	1

// define message IDs
typedef enum {
	SENID_NONE = 0,
	SENID_SW1,
	SENID_SW2,
	SENID_VCC,
	SENID_TEMP,
	SENID_CTR,
	SENID_REV,
	SENID_ATEMP,
	SENID_AHUMD
} senId_t;

// define message format; used by all sensor types
typedef struct {
    uint8_t     trig	        :1;
    uint8_t     closed          :1;
    uint8_t     seq             :2;
    uint8_t     sensorId        :4;
	uint8_t		hi				:4;
	uint8_t		rsvd			:4;
    uint8_t     mid;
    uint8_t     low;
} sensor_t;



// define eeprom configuration format
typedef struct {	// fills up bit fields LSB to MSB
	// byte 0
	uint8_t		nodeId;				// associated pipe nbr is (nodeId mod 6), i.e. 0-5

	// byte 1
	uint8_t		sw1_rev			:1;	// LSB
	uint8_t		sw1_pc			:1;
	uint8_t		en_sw1			:1;
	uint8_t		en_irq			:1;	
	uint8_t		rsvd_1			:2;	
	uint8_t		spd_1M			:1;
	uint8_t		spd_250K		:1;	// MSB

	// byte 2
    uint8_t     en_ctr			:1;
    uint8_t     en_vcc			:1;
	uint8_t		en_temp			:1;
	uint8_t		en_txDbg		:1;
	uint8_t		en_led_ack		:1;
	uint8_t		en_led_nack		:1;
	uint8_t		en_atemp		:1;
	uint8_t		en_ahumd		:1;

	// byte 3
	uint8_t		rf_chan			:7;		// use only even chan #s at 2Mbps
	uint8_t		rsvd_3			:1;

	// byte 4
	uint8_t		rf_gain			:2;
	uint8_t		rsvd_4			:2;
	uint8_t		en_dyn_ack		:1;		// 0: tell receiver to NOT send an ACK
	uint8_t		en_aa			:1;
	uint8_t		rsvd_5			:2;

	// byte 5
	uint8_t		setup_retr;				// nrf SETUP_RETR register contents

	// bytes 6 & 7
	uint8_t		pwbRev;					// 0=original PWB; 1=0.1 PWB; 2=0.2 PWB; 3 = 0.3/0.4 PWB
										// 5 = 0.5 PWB; 6 = I2C
	uint8_t		rsvd_6;

	// bytes 8 & 9
	uint16_t	swCntsMax;				// LE 0x01c2 for ~1 hr 
	
	// bytes 10 & 11
	uint16_t	ctrCntsMax;				// little-endian

	// bytes 12 & 13
	uint16_t	vccCntsMax;				// LE 0x2a30 for ~1 day

	// bytes 14 & 15
	uint16_t	tempCntsMax;			// LE 0x00e1 for ~0.5 hr

	// bytes 16 & 17
	int16_t		vccFudge;				// signed little-endian

	// bytes 18 & 19
	int16_t		tempFudge;				// signed little-endian

	// bytes 20 & 21					// LE xmit atemp every n watchdog interrupts
	uint16_t	atempCntsMax;

	// bytes 22 & 23					// LE xmit ahumd every m watchdog interrupts
	uint16_t	ahumdCntsMax;

	// bytes 24 & 25
	int16_t		atempCalibCntsMax;		// LE, calibrate AHT10 every 'n' msgs

	// bytes 26 & 27
	int16_t		atempFudge;				// signed little-endian

	// bytes 28 & 29
	int16_t		ahumdFudge;				// signed little-endian

	// bytes 30 & 31
	int16_t		rsvd_7;

	// bytes 32 to 36
	uint8_t		p0Addr[5];				// p0Addr[0] is LSByte

	// bytes 37 to 41
	uint8_t		p15Addr[5];				// p15Addr[0] is LSByte

	// bytes 42 to 45
	uint8_t		pxAddr[4];

	// bytes 46 & 47
	int16_t		rsvd_8;

} config_t;

// FORWARD DECLARATIONS ----------------------------------------
uint16_t readVccTemp(uint8_t mux_select);
void printConfig(void);
uint8_t getSw1(uint8_t pc_triggered);
uint8_t read_switch(void);
void safe_switch(void);
//uint8_t getSw2(void);
void msg_init(sensor_t *s, int id);
void ctr_msg_init(void);
void rev_msg_init(void);
void temp_msg_init(void);
void vcc_msg_init(void);
void sw1_msg_init(void);
void sw2_msg_init(void);
void atemp_msg_init(void);
void ahumd_msg_init(void);
void flags_update(void);
void msgs_build(int pc_triggered);
void tpl_done_init(void);
void tpl_drv_init(void);
void tpl_done_pulse(void);
void ledg_init(void);
void ledr_assert(void);
void ledr_deassert(void);
void ledg_assert(void);
void ledg_deassert(void);
void init_switch_PC(void);
void init_switch(void);
void init_unused_pins(void);
void blinkLed(uint8_t status);
void sw1_msg_build(void);

#endif  /* __LOFI_H__ */
