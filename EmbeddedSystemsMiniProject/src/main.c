/*Define the clock frequency of 16MHz*/
#define F_CPU 16000000UL

/*Imports*/
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>   // only used for the 10 us trigger pulse
#include <util/atomic.h>  // safe reads of multi-byte values shared with ISRs
#include <stdint.h>
#include <stdlib.h>       // utoa() for printing numbers on the LCD

/*Define functions*/
void delayMS(uint16_t ms);
uint32_t millis(void);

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
#define yawServoMin 1200      // 0.6 ms pulse width for 0 degrees
#define yawServoMax 4000      // 2.0 ms pulse width for 180 degrees
#define yawServoCentre 2600   // 1.3 ms pulse width for 90 degrees
#define pitchServoMin 2200    // 1.1 ms pulse width, lower pitch limit
#define pitchServoMax 3200    // 1.6 ms pulse width, upper pitch limit (~90 degree range)
#define pitchServoCentre 2700 // 1.35 ms pulse width, middle of pitch range
#define TIMER1_TOP 40000      // ICR1 + 1: Timer1 counts 0..39999 then wraps (20 ms)

/*Define safe delay time for message clearing */
#define messageDelay 2 //2ms delay

/*Timing parameters (ms)*/
#define fireTime     500  // how long the laser stays on per shot
#define debounceTime 300  // ignore extra button presses within this window
#define switchSettle 20   // let the mode switch stop bouncing before reading it

/*Auto mode tuning*/
#define PING_PERIOD     60    // ms between pings (HC-SR04 needs ~60 ms)
#define LOCK_RANGE_CM   50    // closer than this = target
#define LOCK_CONFIRM    3     // in-range pings in a row needed to lock on
#define SCAN_STEP       50    // pan step per ping while scanning (~3 degrees)
#define LOCK_FIRE_TIME  1000  // laser on for 1 s once locked on
#define HIT_SHOW_TIME   2000  //show "Target down" / "Missed!" for 2 s
#define SKIP_AFTER_HIT  300   // move ~20 degrees past a hit target before scanning again
#define DIST_SHOW_TIME  250   // ms between distance updates on the LCD

/*Ultrasonic pins: trigger on D11 (PB3), echo on D3 (PD3 / INT1)*/
#define TRIG_PIN PB3
#define ECHO_PIN PD3

/*Mode switch on A3 (PC3): open = HIGH = manual, closed to GND = LOW = auto*/
#define MODE_IS_AUTO() (!(PINC & (1 << PC3)))

/*Serial (USART0 on D0/D1): 9600 baud, 8 data bits, no parity, 1 stop bit*/
#define BAUD        9600
#define UBRR_VALUE  ((F_CPU / (16UL * BAUD)) - 1)   // = 103 at 16 MHz
#define PAN_STEP    100   // serial aim step, ~6 degrees
#define TILT_STEP   100   // serial aim step

/*Turret states (also used to pick the LCD message)*/
typedef enum {
	STATE_MANUAL,
	STATE_AUTO,      // scanning
	STATE_FIRING,
	STATE_LOCKED,    // target found, laser firing
	STATE_HIT,       // shot finished, showing score
	STATE_SERIAL,	 // serial control mode 
	STATE_SERIAL_FIRING, // serial control mode, laser firing
	STATE_COUNT
} state_t;

/*Text for each state to be displayed on the LCD (max 16 characters per line)*/
const char *status_text[STATE_COUNT][2] = {
	[STATE_MANUAL]  = {"Mode: Manual", "Ready"},
	[STATE_AUTO]    = {"Mode: Auto",   "Scanning..."},
	[STATE_FIRING]  = {"Mode: Manual", "FIRING!"},
	[STATE_LOCKED]  = {"Target found!",  "FIRING!"},
	[STATE_HIT]     = {"Target down!", "Score: "},
	[STATE_SERIAL]  = {"Mode: Serial", "Ready"},
	[STATE_SERIAL_FIRING] = {"Mode: Serial", "FIRING!"}
};

/*Flags and counters shared between ISRs and main: must be volatile*/
volatile uint32_t ms_ticks       = 0;      // incremented every 1 ms by Timer0
volatile uint8_t  button_pressed = 0;      // set by INT0 (fire button)
volatile uint8_t  mode_changed   = 0;      // set by PCINT1 (mode switch)
volatile uint8_t  echo_done      = 0;      // set by INT1 when an echo pulse ends
volatile uint16_t echo_ticks     = 0;      // echo pulse length in 0.5 us ticks
volatile uint16_t echo_start     = 0;      // TCNT1 at the rising edge
volatile uint32_t echo_start_ms  = 0;      // ms_ticks at the rising edge
volatile char     rx_char        = 0;      // last character received over serial
volatile uint8_t  rx_ready       = 0;      // set by USART_RX when a character arrives

#define ECHO_TOO_LONG 0xFFFF   // marker: pulse longer than one Timer1 cycle = nothing in range

/*LCD function definitions, done after defining the enum*/
void lcd_setup(void);
void show_status(state_t s);

/*Laser states On/Off*/
typedef enum {
	off = 0,
	on  = 1
} laser_state_t;

/*Laser On/Off Pin13*/
void laser(laser_state_t state)
{
	DDRB |= (1 << PB5); //Set PB5(D13) as output

	if (state == on)
		PORTB |=  (1 << PB5); // Laser ON PB5/D13 High
	else
		PORTB &= ~(1 << PB5); // Laser OFF PB5/D13 LOW
}

/*LCD Pins defined and initialized*/
void lcd_setup(void)
{
	DDRD |= 0xF0; // PD4-PD7 outputs (D4-D7); PD2/PD3 left as inputs for fire button and echo
	DDRB |= (1 << PB0) | (1 << PB4); // PB0 (RS) and PB4 (EN) outputs
	Lcd4_Init();
}

/*Display text to the LCD*/
void show_status(state_t s)
{
	Lcd4_Clear(); //Clear previous message
	delayMS(messageDelay); // clear takes 1.6 ms
	Lcd4_Set_Cursor(1, 0); //Set Cursor to the Start of the First Line
	Lcd4_Write_String((char *)status_text[s][0]);  //Write mode
	Lcd4_Set_Cursor(2, 0); //Set cursor to the Start of the Second Line
	Lcd4_Write_String((char *)status_text[s][1]); //Write current status
}

/*Write a number at the current cursor position*/
void lcd_number(uint16_t n)
{
	char buf[6];          // up to 65535 + end of string
	utoa(n, buf, 10);
	Lcd4_Write_String(buf);
}

/*Overwrite line 2 with the live distance while scanning*/
void show_distance(int16_t cm)
{
	Lcd4_Set_Cursor(2, 0);
	Lcd4_Write_String("Scan dist:");
	if (cm < 0)
		Lcd4_Write_String("---");
	else
		lcd_number(cm);
	Lcd4_Write_String("cm   ");  // trailing spaces wipe old digits
}

/*Read one ADC channel (0-7) we are using 0, 1 and return a value of 0-1023*/
uint16_t adc_read(uint8_t channel)
{
	ADMUX = (1 << REFS0) | (channel & 0x07);   // AVcc ref + select channel
	ADCSRA |= (1 << ADSC);                     // start one conversion
	while (ADCSRA & (1 << ADSC)) { }           // wait until it finishes
	return ADC;
}

/*Manual aiming: pots set servo positions*/
void aim_from_pots(void)
{
	OCR1A = yawServoMin + ((uint32_t)adc_read(0) * (yawServoMax - yawServoMin)) / 1023;  // Pot A0 determines servo D9 position
	OCR1B = pitchServoMin + ((uint32_t)adc_read(1) * (pitchServoMax - pitchServoMin)) / 1023;  // Pot A1 determines servo D10 position
}

/*---------------- Ultrasonic sensor (HC-SR04) ----------------*/

/*Send a 10 us trigger pulse; INT1 measures the echo that comes back*/
void ping_start(void)
{
	echo_done = 0;
	PORTB |=  (1 << TRIG_PIN);
	_delay_us(10);
	PORTB &= ~(1 << TRIG_PIN);
}

/*Distance from the last ping in cm, or -1 if nothing came back in range*/
int16_t get_distance(void)
{
	uint16_t ticks;
	uint8_t  done;

	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {   // 16-bit value shared with the ISR
		ticks = echo_ticks;
		done  = echo_done;
	}

	if (!done || ticks == ECHO_TOO_LONG)
		return -1;

	/*Sound: 58 us per cm there and back. 1 tick = 0.5 us, so 116 ticks per cm*/
	return ticks / 116;
}
/*9600 baud, 8N1, receive interrupt on so typing never blocks the main loop*/
void uart_init(void)
{
	UBRR0H = (uint8_t)(UBRR_VALUE >> 8);    // baud register is 12 bits: high part
	UBRR0L = (uint8_t)UBRR_VALUE;           // low part
	UCSR0B = (1 << RXEN0) | (1 << TXEN0) | (1 << RXCIE0);  // RX, TX, RX interrupt
	UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 data bits, no parity, 1 stop bit
}

/*Send one character (waits ~1 ms at 9600 baud for the buffer to empty)*/
void uart_tx(char c)
{
	while (!(UCSR0A & (1 << UDRE0))) { }
	UDR0 = c;
}
 
/*Send a string*/
void uart_print(const char *s)
{
	while (*s)
		uart_tx(*s++);
}
 
/*Send a signed number*/
void uart_number(int16_t n)
{
	char buf[7];          // -32768 + end of string
	itoa(n, buf, 10);
	uart_print(buf);
}
 
/*Servo position (Timer1 ticks) to degrees, for readable serial messages*/
int16_t pan_degrees(uint16_t ticks)
{
	return ((int32_t)(ticks - yawServoMin) * 180) / (yawServoMax - yawServoMin);
}
 
int16_t tilt_degrees(uint16_t ticks)
{
	return ((int32_t)ticks - pitchServoCentre) * 90 / (pitchServoMax - pitchServoMin);
}
 
/*List of keyboard commands*/
void uart_help(void)
{
	uart_print("\r\n--- Turret serial control ---\r\n");
	uart_print(" p   : switch manual aiming between pots and keyboard\r\n");
	uart_print(" a/d : pan left/right   (keyboard aiming)\r\n");
	uart_print(" w/s : tilt up/down     (keyboard aiming)\r\n");
	uart_print(" c   : centre turret    (keyboard aiming)\r\n");
	uart_print(" f   : fire             (manual modes)\r\n");
	uart_print(" i   : status report\r\n");
	uart_print(" r   : reset score\r\n");
	uart_print(" h   : this help\r\n");
	uart_print("Mode switch on the turret chooses manual or auto.\r\n\r\n");
}

/*---------------- Interrupt service routines: only set flags ----------------*/

/*Timer0 compare match A: fires every 1 ms*/
ISR(TIMER0_COMPA_vect)
{
	ms_ticks++;
}

/*Fire button on D2*/
ISR(INT0_vect)
{
	button_pressed = 1;
}

/*Echo pin on D3: fires on both edges. Timer1 is the stopwatch (0.5 us per tick)*/
ISR(INT1_vect)
{
	uint16_t t = TCNT1;

	if (PIND & (1 << ECHO_PIN)) {         // rising edge: pulse started
		echo_start    = t;
		echo_start_ms = ms_ticks;
	} else {                              // falling edge: pulse ended
		if (ms_ticks - echo_start_ms >= 19) {
			echo_ticks = ECHO_TOO_LONG;   // longer than one Timer1 cycle: can't measure, and far away anyway
		} else if (t >= echo_start) {
			echo_ticks = t - echo_start;
		} else {
			echo_ticks = t + TIMER1_TOP - echo_start;  // Timer1 wrapped at 39999 mid-pulse
		}
		echo_done = 1;
	}
}

/*Pin change on port C (only A3, the mode switch, is enabled)*/
ISR(PCINT1_vect)
{
	mode_changed = 1;
}

/*Serial character received: store it for the main loop*/
ISR(USART_RX_vect)
{
	rx_char  = UDR0;      // reading UDR0 also clears the interrupt
	rx_ready = 1;
}

int main(void)
{
	/*Pin configuration for servo output*/
	DDRB |= (1 << PB1) | (1 << PB2); //D9-D10 outputs

	/*Ultrasonic: trigger D11 output (low), echo D3 input*/
	DDRB  |=  (1 << TRIG_PIN);
	PORTB &= ~(1 << TRIG_PIN);
	DDRD  &= ~(1 << ECHO_PIN);

	/*ADC Enable, 128 Prescaler and auto enable not on*/
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);

	/*Timer1, Mode14(fast PWM, TOP = ICR1), prescaler 8*/
	ICR1 = TIMER1_TOP - 1;  // 40000 ticks x 0.5 us = 20 ms
	OCR1A = yawServoCentre; //Yaw Servo on D9
	OCR1B = pitchServoCentre; //Pitch Servo on D10

	TCCR1A = (1 << COM1A1) | (1 << COM1B1) | (1 << WGM11);  // OC1A + OC1B on
	TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11); //Mode 14, prescaler 8

	/*Timer0: CTC mode, 1 ms tick (16 MHz / 64 = 250 kHz -> 250 counts = 1 ms)*/
	TCCR0A = (1 << WGM01);                // CTC, TOP = OCR0A
	OCR0A  = 249;                         // count 0..249 = 250 ticks
	TCCR0B = (1 << CS01) | (1 << CS00);   // prescaler 64
	TIMSK0 = (1 << OCIE0A);               // interrupt on compare match A

	/*Fire button on D2 (INT0): input with pull-up, falling edge = press.
	  Echo on D3 (INT1): any edge, so we catch the start and end of the pulse*/
	DDRD  &= ~(1 << PD2);
	PORTD |=  (1 << PD2);
	EICRA  =  (1 << ISC01) | (1 << ISC10); // INT0 falling edge, INT1 any change
	EIMSK  =  (1 << INT0) | (1 << INT1);

	/*Mode switch on A3 (PC3 / PCINT11): input with pull-up, pin change interrupt*/
	DDRC   &= ~(1 << PC3);
	PORTC  |=  (1 << PC3);
	PCICR  |=  (1 << PCIE1);               // enable port C pin change interrupts
	PCMSK1 |=  (1 << PCINT11);             // only A3

	/*Laser off at startup*/
	laser(off);

	uart_init(); // initialize the USART for serial control

	sei(); // enable interrupts globally (needed before delayMS works)

	/*LCD setup*/
	lcd_setup();

	uart_print("\r\nAuto turret ready.");
	uart_help();

	/*Start in whichever mode the switch is set to*/
	state_t state = MODE_IS_AUTO() ? STATE_AUTO : STATE_MANUAL;
	state_t shown = state;
	show_status(state);

	/*Manual mode timing*/
	uint32_t fire_start = 0;
	uint32_t last_press = 0;

	/*Auto mode variables*/
	uint32_t last_ping  = 0;
	uint32_t last_dist  = 0;
	uint32_t lock_start = 0;
	uint32_t hit_start  = 0;
	int16_t  pan_pos    = yawServoCentre;  // where the scan is
	int8_t   pan_dir    = +1;
	int16_t  distance   = -1;
	uint8_t  hit_count  = 0;
	uint16_t score      = 0;

	/*Serial control variables*/
	uint8_t  keyboard_aim = 0;               // 0 = pots aim in manual, 1 = keyboard aims
	int16_t  serial_pan   = yawServoCentre;  // keyboard aim positions
	int16_t  serial_tilt  = pitchServoCentre;

	while (1) {
		uint32_t now = millis();

		/*Mode switch moved: settle, then pick manual or auto*/
		if (mode_changed) {
			delayMS(switchSettle);
			mode_changed = 0;
			laser(off);
			button_pressed = 0;
			hit_count = 0;
			OCR1B = pitchServoCentre;      // level the tilt for scanning
			OCR1B = pitchServoCentre;      // level the tilt for scanning
			if (MODE_IS_AUTO()) {
				state = STATE_AUTO;
				uart_print("Mode: AUTO (scanning)\r\n");
			} else {
				state = keyboard_aim ? STATE_SERIAL : STATE_MANUAL;
				uart_print(keyboard_aim ? "Mode: MANUAL (keyboard aim)\r\n"
				                        : "Mode: MANUAL (pot aim)\r\n");
			}
		}

		/*Serial command received: second way to control the turret*/
		if (rx_ready) {
			char c = rx_char;
			rx_ready = 0;
			if (c >= 'A' && c <= 'Z') c += 'a' - 'A';   // accept capitals too
 
			uint8_t manual_mode = (state == STATE_MANUAL || state == STATE_SERIAL);
			uint8_t keyboard    = (state == STATE_SERIAL || state == STATE_SERIAL_FIRING);
 
			switch (c) {
			case 'p':                                   // toggle pots / keyboard aiming
				if (!manual_mode) {
					uart_print("Switch to manual first\r\n");
				} else if (state == STATE_MANUAL) {
					keyboard_aim = 1;
					serial_pan   = OCR1A;               // start from where it is now
					serial_tilt  = OCR1B;
					state = STATE_SERIAL;
					uart_print("Keyboard aiming ON\r\n");
				} else {
					keyboard_aim = 0;
					state = STATE_MANUAL;
					uart_print("Keyboard aiming OFF (pots)\r\n");
				}
				break;
 
			case 'a': case 'd': case 'w': case 's': case 'c':  // keyboard aiming
				if (!keyboard) {
					uart_print("Press p in manual mode for keyboard aiming\r\n");
					break;
				}
				if (c == 'a') serial_pan  -= PAN_STEP;
				if (c == 'd') serial_pan  += PAN_STEP;
				if (c == 'w') serial_tilt += TILT_STEP;
				if (c == 's') serial_tilt -= TILT_STEP;
				if (c == 'c') { serial_pan = yawServoCentre; serial_tilt = pitchServoCentre; }
 
				if (serial_pan  < yawServoMin)   serial_pan  = yawServoMin;   // keep in range
				if (serial_pan  > yawServoMax)   serial_pan  = yawServoMax;
				if (serial_tilt < pitchServoMin) serial_tilt = pitchServoMin;
				if (serial_tilt > pitchServoMax) serial_tilt = pitchServoMax;
 
				uart_print("Pan ");   uart_number(pan_degrees(serial_pan));
				uart_print(" deg, tilt "); uart_number(tilt_degrees(serial_tilt));
				uart_print(" deg\r\n");
				break;
 
			case 'f':                                   // fire, same as the button
				if (manual_mode)
					button_pressed = 1;
				else
					uart_print("Can't fire now\r\n");
				break;
 
			case 'i':                                   // status report
				uart_print("State: ");
				uart_print(status_text[state][0]);
				uart_print(" | pan ");  uart_number(pan_degrees(OCR1A));
				uart_print(" deg | tilt "); uart_number(tilt_degrees(OCR1B));
				uart_print(" deg | dist ");
				if (distance < 0) uart_print("---"); else uart_number(distance);
				uart_print(" cm | score "); uart_number(score);
				uart_print("\r\n");
				break;
 
			case 'r':
				score = 0;
				uart_print("Score reset\r\n");
				break;
 
			case 'h': case '?':
				uart_help();
				break;
 
			case '\r': case '\n':                     // terminals send these after keys
				break;
 
			default:
				uart_print("Unknown command, press h for help\r\n");
				break;
			}
		}

		switch (state) {

		case STATE_MANUAL:
			aim_from_pots();
			if (button_pressed) {
				button_pressed = 0;
				if (now - last_press > debounceTime) { // ignore bounce
					last_press = now;
					laser(on);
					fire_start = now;
					state = STATE_FIRING;
					uart_print("FIRE (pot aim)\r\n");
				}
			}
			break;
		
		/*Manual, aimed from the keyboard: same as above but servos follow serial_pan/tilt*/
		case STATE_SERIAL:
			OCR1A = serial_pan;
			OCR1B = serial_tilt;
			if (button_pressed) {             // 'f' key or the real button
				button_pressed = 0;
				if (now - last_press > debounceTime) {
					last_press = now;
					laser(on);
					fire_start = now;
					state = STATE_SERIAL_FIRING;
					uart_print("FIRE (keyboard aim)\r\n");
				}
			}
			break;

		case STATE_FIRING:
		case STATE_SERIAL_FIRING:
			if (state == STATE_FIRING) {
				aim_from_pots();          // can still aim while firing
			} else {
				OCR1A = serial_pan;
				OCR1B = serial_tilt;
			}
			button_pressed = 0;           // ignore presses mid-shot
			if (now - fire_start >= fireTime) {
				laser(off);
				last_press = now;         // debounce the release too
				state = (state == STATE_FIRING) ? STATE_MANUAL : STATE_SERIAL;
			}
			break;

		/*----- AUTO stage 1-3: sweep, ping, lock on -----*/
		case STATE_AUTO:
			button_pressed = 0;           // fire button unused in auto

			if (now - last_ping >= PING_PERIOD) {
				last_ping = now;
				distance = get_distance();   // result of the PREVIOUS ping

				if (distance > 0 && distance <= LOCK_RANGE_CM) {
					/*Something in range: hold still and confirm it*/
					if (++hit_count >= LOCK_CONFIRM) {
						lock_start = now;
						laser(on);
						state = STATE_LOCKED;
						uart_print("Target locked: ");
						uart_number(distance);
						uart_print(" cm at pan ");
						uart_number(pan_degrees(pan_pos));
						uart_print(" deg\r\n");
						break;               // leave the switch: no new ping needed
					}
				} else {
					/*Nothing there: keep sweeping, bounce off the ends*/
					hit_count = 0;
					pan_pos += pan_dir * SCAN_STEP;
					if (pan_pos >= yawServoMax) { pan_pos = yawServoMax; pan_dir = -1; }
					if (pan_pos <= yawServoMin) { pan_pos = yawServoMin; pan_dir = +1; }
					OCR1A = pan_pos;
				}

				ping_start();                // next reading, collected next time round
			}

			/*Live distance on line 2 (not every ping: LCD writes are slow)*/
			if (state == STATE_AUTO && shown == STATE_AUTO && now - last_dist >= DIST_SHOW_TIME) {
				last_dist = now;
				show_distance(distance);
			}
			break;

			case STATE_LOCKED:
				button_pressed = 0;
				if (now - lock_start >= LOCK_FIRE_TIME) {
					laser(off);
					score++;
					hit_start = now;
					state = STATE_HIT;
					uart_print("Target down. Score: ");
					uart_number(score);
					uart_print("\r\n");
			}
			break;

		case STATE_HIT:
			button_pressed = 0;
			if (now - hit_start < HIT_SHOW_TIME)
				break;

			if (!MODE_IS_AUTO()) {
				last_press = now;
				state = STATE_MANUAL;
				state = keyboard_aim ? STATE_SERIAL : STATE_MANUAL;
			} else {
				/*Move past this target so the scan doesn't lock straight back on*/
				pan_pos += pan_dir * SKIP_AFTER_HIT;
				if (pan_pos > yawServoMax) pan_pos = yawServoMax;
				if (pan_pos < yawServoMin) pan_pos = yawServoMin;
				OCR1A = pan_pos;
				OCR1B = pitchServoCentre;
				hit_count = 0;
				state = STATE_AUTO;
			}
			break;

		default:
			state = STATE_MANUAL;
			break;
		}

		/*Only redraw the LCD when the state actually changes*/
		if (state != shown) {
			show_status(state);
			if (state == STATE_HIT)
				lcd_number(score);           // "Score: " is already on line 2
			shown = state;
		}
	}   // end while
}       // end main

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

/*Delay using the 1 ms tick (Timer0 is no longer reconfigured)*/
void delayMS(uint16_t ms)
{
	uint32_t start = millis();
	while (millis() - start < ms) { }
}
