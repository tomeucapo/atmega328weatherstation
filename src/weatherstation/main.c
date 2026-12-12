#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <stdlib.h>
#include <stdint.h>
#include <util/delay.h>
#include "ds18b20.h"
#include "mcp23017.h"
#include "uart.h"
#include "twi.h"
#include "datalogger.h"
#include "bme280.h"
#include "prediction.h"
#include "lora.h"
#include "scheduler.h"
#include "sx127x_pins.h"
#include "serial_commands.h"
#include "display.h"
#include "task.h"

// ======================================================
// CONFIG
// ======================================================

#define FACTOR_KMH 3.2f
#define MIN_PERIOD 100
#define MAX_OVERFLOWS_NO_SIGNAL 5
#define RAIN_DEBOUNCE_MS 100
#define BTN_MCP_PIN 7

// Estado del MCP23017, consultado por las tareas del scheduler.
volatile uint8_t mcp_led_state = 0;
uint8_t mcp_present = 0;

// ======================================================
// ANEMOMETRO
// ======================================================

volatile uint16_t last_capture = 0;
volatile uint16_t period = 0;

volatile uint8_t new_data = 0;
volatile uint8_t overflow_counter = 0;

float velocidad = 0;
float current_temp = DS18B20_ERROR_TEMP;
float bme_temp = 0;
float bme_hum = 0;
float bme_press = 0;
uint8_t bme_present = 0;
uint8_t bme_data_valid = 0;

// Estado del pluviometro.

volatile uint32_t rain_count = 0;
volatile uint32_t rain_last_pulse = 0;
float rain_rate_mm_h = 0.0f;
void io_init(void)
{
    // Salidas locales; PD3/PD4/PD5 quedan para DIO0/RESET/NSS de LoRa.
    DDRD |= (1<<DDD6) | (1<<DDD7);
}

// ======================================================
// TIMER1 INPUT CAPTURE (ANEMOMETRO)
// ======================================================

void timer1_init(void)
{
    DDRB &= ~(1<<DDB0);

    TCCR1A = 0;

    TCCR1B =
        (1<<ICNC1) |
        (1<<ICES1) |
        (1<<CS11);

    TIMSK1 =
        (1<<ICIE1) |
        (1<<TOIE1);
}

ISR(TIMER1_CAPT_vect)
{
    uint16_t capture = ICR1;
    uint16_t diff = capture - last_capture;

    last_capture = capture;

    if(diff > MIN_PERIOD)
    {
        period = diff;
        new_data = 1;
        overflow_counter = 0;
    }
}

ISR(TIMER1_OVF_vect)
{
    if(overflow_counter <= MAX_OVERFLOWS_NO_SIGNAL)
        overflow_counter++;
}

// ======================================================
// TIMER0 1 ms
// ======================================================

void timer0_init(void)
{
    TCCR0A = (1<<WGM01);

    OCR0A = 124;

    TCCR0B =
        (1<<CS01) |
        (1<<CS00);

    TIMSK0 = (1<<OCIE0A);
}

ISR(TIMER0_COMPA_vect)
{
    static uint16_t blink_counter = 0;
    static uint8_t led6_state = 0;

    sched_tick();

    if(++blink_counter >= 500)
    {
        led6_state ^= 1;
        if(led6_state)
            PORTD |= (1 << PORTD6);
        else
            PORTD &= (uint8_t)~(1 << PORTD6);
        mcp_led_state = led6_state;
        blink_counter = 0;
    }
}

// ======================================================
// PLUVIOMETRO
// PB1 = PCINT1
// CONTACTO NC
// ======================================================

void rain_init(void)
{
    DDRB &= ~(1<<DDB1);
    PORTB |= (1<<PORTB1);
    PCICR |= (1<<PCIE0);
    PCMSK0 |= (1<<PCINT1);
}

ISR(PCINT0_vect)
{
    static uint8_t old_state = 0;

    uint8_t new_state = (PINB & (1<<PINB1)) ? 1 : 0;

    // NC -> contar apertura

    if(!old_state && new_state)
    {
        uint32_t now = sched_get_tick_isr();

        if((now - rain_last_pulse) > RAIN_DEBOUNCE_MS)
        {
            rain_count++;
            rain_last_pulse = now;
        }
    }

    old_state = new_state;
}

void calculate_anemo_velocity(void)
{
    if(overflow_counter > MAX_OVERFLOWS_NO_SIGNAL)
        velocidad = 0;

    if(!new_data)
        return;

    uint16_t local_period;

    cli();
    local_period = period;
    new_data = 0;
    sei();

    if(local_period != 0)
        velocidad = (100000.0f * FACTOR_KMH) / local_period;
}

// ======================================================
// MAIN
// ======================================================

int main(void)
{
    // Tras un reset por watchdog hay que desactivarlo cuanto antes; se
    // guarda el motivo para informarlo por UART una vez inicializada.
    uint8_t reset_flags = MCUSR;
    MCUSR = 0;
    wdt_disable();

    io_init();
    uart_init();
    timer1_init();
    timer0_init();
    rain_init();
    ds18b20_init();

    // Los esclavos I2C pueden arrancar despues que el MCU. Recupera el bus
    // antes de inicializar el MCP y los demas dispositivos.
    twi_bus_recover();
    _delay_ms(150);

    // MCP23017 (PC4=SDA, PC5=SCL). mcp23017_init() ya deja GPA7 como
    // entrada (pulsador a masa) y el resto como salidas.
    mcp23017_init();
    mcp23017_pullup(MCP23017_PORTA, (1 << 7)); // pull-up en GPA7
    mcp23017_direction(MCP23017_PORTB, 0x00); // LEDs: salidas

    // Detecta el MCP23017 en el bus I2C (ACK en su direccion)
    mcp_present = mcp23017_detect();

    // EEPROM 24AA515 en el mismo bus I2C
    datalogger_init();

    // BME280 interior
    bme_present = bme280_init();
    pred_init();

    // OLED SSD1306 en el mismo bus I2C
    display_init();

    // Radio local LoRa: DIO0=PD3, RESET=PD4, CS/NSS=PD5; SPI por hardware.
    lora_init();

    display_show_welcome();

    sei();

    task_init();

    uart_tx_string_P(PSTR("*** ATMEGA328P WEATHER 1.0\r\n"));

    if(reset_flags & (1 << WDRF))
        uart_tx_string_P(PSTR("RESET=WATCHDOG\r\n"));

    if(mcp_present)
    {
        uart_tx_string_P(PSTR("MCP23017 DETECTED I2C ADDR=0x"));
        uart_tx_hex(MCP23017_I2C_ADDR);
        uart_tx_string_P(PSTR("\r\n"));
    }
    else
    {
        uart_tx_string_P(PSTR("MCP23017 NOT DETECTED\r\n"));
    }
    
    if(bme_present)
    {
        uart_tx_string_P(PSTR("BME280 DETECTED\r\n"));
    }
    else
    {
        uart_tx_string_P(PSTR("BME280 NOT DETECTED\r\n"));
    }

    if(lora_present)
    {
        uart_tx_string_P(PSTR("SX127X DETECTED\r\n"));
    }
    else
    {
        uart_tx_string_P(PSTR("SX127X NOT DETECTED\r\n"));
        uart_tx_string_P(PSTR("SX127X VERSION REG=0x"));
        lora_probe();
    }

    // Red de seguridad: si una tarea vuelve a bloquearse, el watchdog
    // reinicia la estacion en lugar de dejarla muerta. El refresco se hace
    // en el bucle principal; las tareas que pueden durar mas (volcado de la
    // EEPROM) lo refrescan tambien en su interior.
    wdt_enable(WDTO_8S);

    while(1)
    {
        wdt_reset();
        sched_manage();
    }
}
