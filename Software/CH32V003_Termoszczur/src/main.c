/*
 * CH32V003 Termoszczur
 *  - PD2 : analog input (ADC channel A3)
 *  - PD5 : LED, PWM duty proportional to PD2 voltage (TIM2 CH4, full remap)
 *  - PC3 : digital input (PC3 has no ADC channel on the CH32V003)
 *  - PD6 : LED, on/off following the PC3 logic level
 *  - PC1/PC2 : I2C slave (SDA/SCL) exposing the measured values
 */

#include "ch32fun.h"
#include "i2c_slave.h"
#include <stdint.h>
#include <string.h>

#define PIN_ADC     PD2
#define ADC_CH_PD2  ANALOG_3      // PD2 = A3

#define PIN_PWM     PD5           // TIM2 CH4 with AFIO full remap
#define PIN_IN      PC3
#define PIN_LED     PD6

#define PWM_TOP     1023          // matches 10-bit ADC -> duty = adc / 1023

// ch32fun has no timer/PWM helper, so TIM2 is set up here using ch32fun's
// register definitions. TIM2 CH4 is mapped to PD5 via AFIO full remap.
static void pwm_init( void )
{
	RCC->APB1PCENR |= RCC_APB1Periph_TIM2;
	AFIO->PCFR1 = ( AFIO->PCFR1 & ~AFIO_PCFR1_TIM2_REMAP ) | AFIO_PCFR1_TIM2_REMAP_FULLREMAP;

	// Reset TIM2
	RCC->APB1PRSTR |= RCC_APB1Periph_TIM2;
	RCC->APB1PRSTR &= ~RCC_APB1Periph_TIM2;

	TIM2->PSC    = 0;            // 48 MHz / 1024 ≈ 46.9 kHz PWM
	TIM2->ATRLR  = PWM_TOP;
	TIM2->CHCTLR2 |= TIM_OC4M_2 | TIM_OC4M_1 | TIM_OC4PE;  // CH4: PWM mode 1, preload
	TIM2->CTLR1  |= TIM_ARPE;
	TIM2->CCER   |= TIM_CC4E;    // CH4 output enable, active high
	TIM2->CH4CVR  = 0;
	TIM2->SWEVGR |= TIM_UG;
	TIM2->CTLR1  |= TIM_CEN;
}

/* ==========================================================================
 * I2C Slave Interface (read-only)
 *
 * Register map, multi-byte values are little-endian:
 *   0x00  PD2_V    float32  R  PD2 voltage [V] (ADC raw * VDD / 1023)
 *   0x04  PD2_RAW  uint16   R  PD2 raw 10-bit ADC value (0..1023)
 *                              = PWM compare value on PD5
 *   0x06  PC3      uint8    R  bit0 = PC3 logic level (= PD6 LED state)
 *
 * Writes are ignored: after every write the registers are restored.
 * ========================================================================== */
#define I2C_SLAVE_ADDRESS   0x43

#define VDD_V               3.3f

#define REG_PD2_V           0x00
#define REG_PD2_RAW         0x04
#define REG_PC3             0x06
#define REG_COUNT           7

static volatile uint8_t i2c_regs[REG_COUNT];

static uint16_t pd2_raw = 0;   // last values published
static uint8_t  pc3     = 0;

static void write_registers( void )
{
	float v = pd2_raw * ( VDD_V / PWM_TOP );
	uint8_t raw[4];
	memcpy( raw, &v, sizeof( v ) );

	for( int i = 0; i < 4; i++ ) i2c_regs[REG_PD2_V + i] = raw[i];
	i2c_regs[REG_PD2_RAW]     = pd2_raw & 0xff;
	i2c_regs[REG_PD2_RAW + 1] = pd2_raw >> 8;
	i2c_regs[REG_PC3]         = pc3;
}

// From main: keep the I2C interrupt from reading a half-updated value
static void publish_registers( void )
{
	__disable_irq();
	write_registers();
	__enable_irq();
}

// Called from the I2C interrupt on STOP: undo anything the master wrote
static void on_i2c_write( uint8_t reg, uint8_t length )
{
	(void)reg;
	if( i2c_slave_state.writing && length )
		write_registers();
}

static void i2c_slave_init( void )
{
	funPinMode( PC1, GPIO_CFGLR_OUT_10Mhz_AF_OD );   // SDA
	funPinMode( PC2, GPIO_CFGLR_OUT_10Mhz_AF_OD );   // SCL

	publish_registers();
	SetupI2CSlave( I2C_SLAVE_ADDRESS, i2c_regs, sizeof( i2c_regs ), on_i2c_write, NULL, false );
}

int main( void )
{
	SystemInit();
	funGpioInitAll();            // enables AFIO + GPIOA/C/D clocks

	funPinMode( PIN_ADC, GPIO_CFGLR_IN_ANALOG );
	funPinMode( PIN_IN,  GPIO_CFGLR_IN_FLOAT );
	funPinMode( PIN_PWM, GPIO_CFGLR_OUT_10Mhz_AF_PP );
	funPinMode( PIN_LED, GPIO_CFGLR_OUT_2Mhz_PP );

	funAnalogInit();
	pwm_init();
	i2c_slave_init();

	while( 1 )
	{
		// PD2 analog -> PD5 PWM duty (preload: takes effect next period)
		pd2_raw = funAnalogRead( ADC_CH_PD2 );   // 0..1023
		TIM2->CH4CVR = pd2_raw;

		// PC3 digital -> PD6 LED
		pc3 = funDigitalRead( PIN_IN ) ? 1 : 0;
		funDigitalWrite( PIN_LED, pc3 ? FUN_HIGH : FUN_LOW );

		publish_registers();

		Delay_Ms( 1 );
	}
}
