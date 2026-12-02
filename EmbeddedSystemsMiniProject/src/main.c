/*Define the clock frequency of 16MHz*/
#define F_CPU 16000000UL
 
/*Imports*/
#include <avr/io.h>
#include <stdint.h>
#include <avr/interrupt.h>
 
/*Define functions*/
uint32_t millis(void);
void delayMS(uint16_t ms);
 
/*Define LCD pins in usage*/
#define D4 eS_PORTD4   // Arduino D4
#define D5 eS_PORTD5   // Arduino D5
#define D6 eS_PORTD6   // Arduino D6
#define D7 eS_PORTD7   // Arduino D7
#define RS eS_PORTB0   // Arduino D8
#define EN eS_PORTB4   // Arduino D12
 
/*Duds: unused in 4-bit mode, all parked on the one free pin (A5)*/
#define D0 eS_PORTC5
#define D1 eS_PORTC5
#define D2 eS_PORTC5
#define D3 eS_PORTC5
 
/*File import required after defining pins*/
#include "lcd.h"
 
/*Define servo parameters (Timer1 tick = 0.5 us)*/
#define yawServoMin 1200 // 0.6 ms pulse width for 0 degrees
#define yawServoMax 4000 // 2.0 ms pulse width for 180 degrees
#define yawServoCentre 2600 // 1.3 ms pulse width for 90 degrees
#define pitchServoMin 2200 // 1.1 ms pulse width, lower pitch limit
#define pitchServoMax 3200 // 1.6 ms pulse width, upper pitch limit (~90 degree range)
#define pitchServoCentre 2700 // 1.35 ms pulse width, middle of pitch range
 
/*Define safe delay time for message clearing */
#define messageDelay 2 //2ms delay 
 
/*Define timing parameters*/
#define fireTime 500 //how long the laser stays on when firing (ms)
#define debounceTime 300 //debounce time for buttons (ms)
#define switchSettle 20 //delay to allow switch bounce settling (ms)

/*Mode switch on A3 (PC3): open = HIGH = manual, closed to GND = LOW = auto*/
#define MODE_IS_AUTO() (!(PINC & (1 << PC3)))

/*Define status names*/
typedef enum {
	STATE_MANUAL,
	STATE_FIRING,
	STATE_AUTO,
	STATUS_COUNT
} status_t;
 
/*Text for each status to be displayed on the LCD*/ 
const char *status_text[STATUS_COUNT][2] = {
	[STATE_MANUAL] = {"Mode: Manual", "Ready"},
	[STATE_AUTO]   = {"Mode: Auto", "Scanning..."},
	[STATE_FIRING] = {"Mode: Manual", "Firing"},
};
 
/*Flags and counters shared between ISRs and main: must be volatile*/
volatile uint32_t ms_ticks       = 0; // incremented every 1 ms by Timer0
volatile uint8_t  button_pressed = 0; // set by INT0 (fire button)
volatile uint8_t  mode_changed   = 0; // set by PCINT1 (mode switch)

/*LCD function definitions, done after defining the enum*/
void lcd_setup(void);
void show_status(status_t s);
 
/*LED states On/Off*/
typedef enum {
		off = 0,
		on  = 1
} led_state_t;
 
/*Laser On/Off Pin13*/
void laser(led_state_t state)
{
	DDRB |= (1 << PB5); //Set PB5(D13)            
 
	if (state == on)
	PORTB |=  (1 << PB5); // Laser ON PB5/D13 High
	else
	PORTB &= ~(1 << PB5); //Laser OFF PB5/D13 LOW
}
 
/*LCD Pins defined and initialized*/
void lcd_setup(void)
{
	DDRD |= 0xF0; // PD4-PD7 outputs (D4-D7); PD2/PD3 left as inputs for fire button and echo
	DDRB |= (1 << PB0) | (1 << PB4); // PB0 (RS) and PB4 (EN) outputs
	Lcd4_Init();
}
 
/*Display text to the LCD*/
void show_status(status_t s)
{
	Lcd4_Clear(); //Clear previous message
	delayMS(messageDelay); // clear takes 1.6 ms
	Lcd4_Set_Cursor(1, 0); //Set Cursor to the Start of the First Line
	Lcd4_Write_String(status_text[s][0]);  //Write Status:
	Lcd4_Set_Cursor(2, 0); //Set cursor to the Start of the Second Line
	Lcd4_Write_String(status_text[s][1]); //Write whatever current status
}
 
/*Read one ADC channel (0-7) we are using 0, 1 and return a value of 0-1023*/ 
uint16_t adc_read(uint8_t channel)
{
	ADMUX = (1 << REFS0) | (channel & 0x07);   // AVcc ref + select channel
	ADCSRA |= (1 << ADSC);                     // start one conversion
	while (ADCSRA & (1 << ADSC)) { }           // wait until it finishes
	return ADC;
}
 
/*Manual aiming function*/
void manual_aiming(void) {
	OCR1A = yawServoMin + ((uint32_t)adc_read(0) * (yawServoMax - yawServoMin)) / 1023;  // Pot A0 determines servo D9 position
	OCR1B = pitchServoMin + ((uint32_t)adc_read(1) * (pitchServoMax - pitchServoMin)) / 1023;  // Pot A1 determines servo D10 position
}

/*Interrupt service routines*/
ISR(TIMER0_COMPA_vect)
{
	ms_ticks++;
}

ISR(INT0_vect)
{
	button_pressed = 1; //Set the button pressed flag
}

ISR(PCINT1_vect)
{
	mode_changed = 1; //Set the mode changed flag
}

int main(void)
{
	/*Pin configuration for servo output*/
	DDRB |= (1 << PB1) | (1 << PB2); //D9-D10 High
 
	/*ADC Enable, 128 Prescaler and auto enable not on*/
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
	
	/*Timer1, Mode14(fast PWM, TOP = ICR1), prescaler 8*/
	ICR1 = 39999; // 40000 ticks x 0.5 us = 20 ms
	OCR1A = yawServoCentre; //Yaw Servo on D9
	OCR1B = pitchServoCentre; //Pitch Servo on D10
	TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);  // OC1A + OC1B on
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); //Mode 14, prescaler 8
	
	/*Timer0: CTC mode, 1 ms tick (16 MHz / 64 = 250 kHz -> 250 counts = 1 ms)*/
	TCCR0A = (1 << WGM01); //CTC mode
	TCCR0B = (1 << CS01) | (1 << CS00); //prescaler 64
	OCR0A = 249; //1 ms tick
	TIMSK0 = (1 << OCIE0A); //enable Timer0 compare interrupt

	/*Fire Button Setup*/
	DDRD &= ~(1 << PD2); //Set PD2 as input for Fire Button
	PORTD |= (1 << PD2); //Enable Pull-up resistor for Fire Button
	EICRA  =  (1 << ISC01);               // falling edge
	EIMSK  =  (1 << INT0);

	/*Mode Switch Setup*/
	DDRC &= ~(1 << PC3); //Set PC3 as input for Mode Switch
	PORTC |= (1 << PC3); //Enable Pull-up resistor for Mode Switch
	PCICR  |=  (1 << PCIE1);              // enable port C pin change interrupts
	PCMSK1 |=  (1 << PCINT11);            // only A3 for now

	laser(off); //Turn off the laser initially

	sei(); //Enable global interrupts

	/*LCD setup*/
	lcd_setup();
	
	/*Start in whatever mode is selected*/	
	status_t state = MODE_IS_AUTO() ? STATE_AUTO : STATE_MANUAL;
	status_t shown = state;
	show_status(state);

	uint32_t fire_start = 0;
	uint32_t last_press = 0;

	while (1) {
		uint32_t now = millis();

		/*Mode switch moved: settle, then pick manual or auto*/
		if (mode_changed) {
			delayMS(switchSettle);
			mode_changed = 0;
			laser(off);
			button_pressed = 0;
			state = MODE_IS_AUTO() ? STATE_AUTO : STATE_MANUAL;
		}

		switch (state) {

		case STATE_MANUAL:
			manual_aiming();
			if (button_pressed) {
				button_pressed = 0;
				if (now - last_press > debounceTime) {
					last_press = now;
					laser(on);
					fire_start = now;
					state = STATE_FIRING;
				}
			}
			break;

		case STATE_FIRING:
			manual_aiming();
			button_pressed = 0; // ignore button presses while firing
			if (now - fire_start > fireTime) {
				laser(off);
				last_press = now;
				state = STATE_MANUAL;
			}
			break;

		case STATE_AUTO:
			/*TODO*/
			break;

		default:
			state = STATE_MANUAL;
			break;
		}

		/*Update the LCD if the state has changed*/
		if (state != shown) {
			show_status(state);
			shown = state;
		}
	}
}
 
/*Delay*/
/*Read the 1 ms counter safely: a 32-bit read takes several instructions,
  so block interrupts briefly or the ISR could change it halfway through*/
uint32_t millis(void)
{
	uint32_t m;
	uint8_t sreg = SREG;  // remember whether interrupts were on
	cli();
	m = ms_ticks;
	SREG = sreg;          // restore previous interrupt state
	return m;
}
 
void delayMS(uint16_t ms)
{
	uint32_t start = millis();
	while (millis() - start < ms) { }
}