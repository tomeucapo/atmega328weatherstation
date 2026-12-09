#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/power.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <util/delay.h>
#include <stdlib.h>
#include <avr/pgmspace.h>
#include "twi.h"
#include "spi.h"
#include "bme280.h"
#include "sx127x.h"
#include "lora_proto.h"

#ifndef LORA_DEBUG_UART
#define LORA_DEBUG_UART 0
#endif

// ======================================================
// NODO REMOTO LORA: BME280 (temperatura/humedad/presion)
// ATmega328P a 3.3 V / 8 MHz (RC interno o cristal de 8 MHz).
// Duerme entre transmisiones para ahorrar bateria.
// ======================================================

#define TX_PERIOD_S 60
#define WDT_PERIOD_S 8

// Divisor de VIN: 330 kOhm desde VIN a PC0 y 10 kOhm desde PC0 a GND.
// Con VIN=6 V, PC0 queda en unos 0.18 V (seguro para AVCC=3.3 V).
#define VIN_DIVIDER_TOP_KOHM 330UL
#define VIN_DIVIDER_BOTTOM_KOHM 10UL
#define ADC_REFERENCE_MV 3300UL

#ifndef LORA_NODE_ID
#define LORA_NODE_ID 1
#endif

#if LORA_NODE_ID < 1 || LORA_NODE_ID > 8
#error "LORA_NODE_ID debe estar entre 1 y 8"
#endif

// DIP switch de 3 bits en PD5 (bit 0), PD6 (bit 1) y PD7 (bit 2) hacia GND.
#define NODE_SW_MASK ((uint8_t)((1 << PD5) | (1 << PD6) | (1 << PD7)))

#define LED_DDR  DDRB
#define LED_PORT PORTB
#define STATUS_LED_BIT PB1
#define TX_ACTIV_LED_BIT PB0

#if LORA_DEBUG_UART
#define DEBUG_UART_BAUD 9600UL
#define DEBUG_UART_UBRR ((F_CPU / (16UL * DEBUG_UART_BAUD)) - 1UL)

static void debug_uart_init(void)
{
    // PD1/TXD es la salida hardware UART: dejar que el periférico la gobierne.
    UCSR0A = 0;
    UBRR0H = (uint8_t)(DEBUG_UART_UBRR >> 8);
    UBRR0L = (uint8_t)DEBUG_UART_UBRR; // Modo normal: ~9615 baud a 8 MHz.
    UCSR0B = (1 << TXEN0); // Solo transmision; no se usa RX
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8N1
}

static void debug_uart_char(char c)
{
    while(!(UCSR0A & (1 << UDRE0)))
        ;
    UDR0 = c;
}

static void debug_uart_string(const char *s)
{
    while(*s)
        debug_uart_char(*s++);
}

static void debug_uart_string_P(const char *s)
{
    char c;

    while((c = (char)pgm_read_byte(s++)) != '\0')
        debug_uart_char(c);
}

static void debug_uart_u16(uint16_t value)
{
    char buf[6];
    utoa(value, buf, 10);
    debug_uart_string(buf);
}

void debug_uart_hex8(uint8_t value)
{
    static const char hex[] = "0123456789ABCDEF";
    debug_uart_char(hex[(value >> 4) & 0x0F]);
    debug_uart_char(hex[value & 0x0F]);
}

static void debug_uart_x10(int16_t value)
{
    uint16_t u;
    if(value < 0)
    {
        debug_uart_char('-');
        u = (uint16_t)(-value);
    }
    else
        u = (uint16_t)value;
    debug_uart_u16(u / 10);
    debug_uart_char('.');
    debug_uart_char((char)('0' + (u % 10)));
}
#endif

ISR(WDT_vect)
{
    // Solo despierta del power-down.
}

static void led_blink(uint8_t n)
{
    LED_DDR |= (1 << STATUS_LED_BIT);

    while(n--)
    {
        LED_PORT |= (1 << STATUS_LED_BIT);
        _delay_ms(40);
        LED_PORT &= (uint8_t)~(1 << STATUS_LED_BIT);
        _delay_ms(160);
    }
}

static void sleep_8s(void)
{
    cli();
    wdt_reset();

    // Secuencia temporizada: WDIE solo (interrupcion, sin reset).
    WDTCSR = (1 << WDCE) | (1 << WDE);
    WDTCSR = (1 << WDIE) | (1 << WDP3) | (1 << WDP0);

    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    sleep_bod_disable();
    sei();
    sleep_cpu();
    sleep_disable();
    wdt_disable();
}

static void sleep_period(void)
{
    power_spi_disable();
    power_twi_disable();
    for(uint8_t i = 0; i < (TX_PERIOD_S + WDT_PERIOD_S - 1) / WDT_PERIOD_S; i++)
        sleep_8s();
    power_spi_enable();
    power_twi_enable();
}

// Mide VIN antes del regulador usando PC0/ADC0 y AVCC como referencia.
static uint16_t read_battery_mv(void)
{
    uint16_t adc;
    uint32_t scale_numerator;
    uint32_t scale_denominator;

    power_adc_enable();

    // ADC0, referencia AVCC (3.3 V regulados).
    ADMUX = (1 << REFS0);
    DIDR0 |= (1 << ADC0D);
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    _delay_ms(2);

    // Descarta la primera conversion despues de habilitar el ADC.
    ADCSRA |= (1 << ADSC);
    while(ADCSRA & (1 << ADSC))
        ;
    (void)ADC;

    ADCSRA |= (1 << ADSC);
    while(ADCSRA & (1 << ADSC))
        ;
    adc = ADC;
    ADCSRA = 0;

    power_adc_disable();

    // VIN = ADC * Vref * (Rtop + Rbottom) / (1023 * Rbottom).
    scale_numerator = ADC_REFERENCE_MV *
                      (uint32_t)(VIN_DIVIDER_TOP_KOHM + VIN_DIVIDER_BOTTOM_KOHM);
    scale_denominator = 1023UL * VIN_DIVIDER_BOTTOM_KOHM;

    return (uint16_t)(((uint32_t)adc * scale_numerator +
                       scale_denominator / 2) / scale_denominator);
}

// Lee el DIP switch en PD5..PD7 (activo a nivel bajo hacia GND) y apaga
// los pull-ups internos de los contactos cerrados para no consumir en sleep.
// Debe llamarse antes de activar DIDR1 (AIN0D/AIN1D comparten PD6/PD7).
static uint8_t read_node_id(void)
{
    uint8_t pins;
    uint8_t offset = 0;

    DDRD &= (uint8_t)~NODE_SW_MASK;
    PORTD |= NODE_SW_MASK;
    _delay_us(10);

    pins = PIND & NODE_SW_MASK;

    // Conserva el pull-up solo en los pines abiertos (nivel 1); en los
    // cerrados a GND (nivel 0) lo desconecta para evitar ~95 uA por switch.
    PORTD = (PORTD & (uint8_t)~NODE_SW_MASK) | pins;

    if(!(pins & (1 << PD5)))
        offset |= 0x01;
    if(!(pins & (1 << PD6)))
        offset |= 0x02;
    if(!(pins & (1 << PD7)))
        offset |= 0x04;

    return (uint8_t)(LORA_NODE_ID + offset);
}

int main(void)
{
    uint16_t seq = 0;
    uint8_t node_id;

    // Leer el DIP switch (PD5..PD7) antes de deshabilitar buffers digitales
    // en DIDR1 (AIN0/AIN1 comparten PD6/PD7).
    node_id = read_node_id();

    // El nodo usa SPI, TWI, UART (solo debug) y ADC; apagar comparador
    // analogico, buffers digitales en pines ADC/AIN y timers no usados.
    ACSR = (1 << ACD);
    DIDR0 = 0x3F;
    DIDR1 = (1 << AIN1D) | (1 << AIN0D);
    // Activar pull-up en pines GPIO no usados (PC1..PC3, PD0); PD5..PD7 ya
    // quedaron configurados por read_node_id() segun el estado del DIP switch.
    PORTC |= (1 << PC1) | (1 << PC2) | (1 << PC3);
    PORTD |= (1 << PD0);
#if !LORA_DEBUG_UART
    PORTD |= (1 << PD1);
#endif
    power_timer0_disable();
    power_timer1_disable();
    power_timer2_disable();
#if LORA_DEBUG_UART
    power_usart0_enable();
    debug_uart_init();
    debug_uart_string_P(PSTR("LoRa remote boot, node="));
    debug_uart_u16(node_id);
    debug_uart_string_P(PSTR("\r\n"));
#else
    power_usart0_disable();
#endif
    power_spi_enable();
    power_twi_enable();
    power_adc_disable();

    LED_DDR |= (1 << STATUS_LED_BIT) | (1 << TX_ACTIV_LED_BIT);
    // STATUS se mantiene encendido hasta inicializar correctamente el SX127x.
    LED_PORT |= (1 << STATUS_LED_BIT);
    LED_PORT &= (uint8_t)~(1 << TX_ACTIV_LED_BIT);

    twi_bus_recover();
    _delay_ms(50);
    twi_init();

    // BME280: si no responde, reintenta (el sensor puede arrancar
    // despues que el MCU).
    while(!bme280_init())
    {
#if LORA_DEBUG_UART
        debug_uart_string_P(PSTR("ERROR: BME280 init; retry\r\n"));
#endif
        led_blink(2);
        _delay_ms(500);
    }
#if LORA_DEBUG_UART
    debug_uart_string_P(PSTR("BME280 OK\r\n"));
#endif
    bme280_sleep();

    // SX127x: idem.
    while(!sx127x_init())
    {
#if LORA_DEBUG_UART
        debug_uart_string_P(PSTR("ERROR: SX127x init; retry\r\n"));
#endif
        // Indica fallo de radio de forma continua mientras se reintenta.
        LED_PORT |= (1 << STATUS_LED_BIT);
        _delay_ms(500);
    }
    LED_PORT &= (uint8_t)~(1 << STATUS_LED_BIT);
#if LORA_DEBUG_UART
    debug_uart_string_P(PSTR("SX127x OK\r\n"));
    {
        uint8_t spcr = SPCR;
        uint8_t spsr = SPSR;
        uint8_t ddrb = DDRB;
        uint8_t portb = PORTB;

        debug_uart_string_P(PSTR("SPI SPCR=0x"));
        debug_uart_hex8(spcr);
        debug_uart_string_P(PSTR(" SPSR=0x"));
        debug_uart_hex8(spsr);
        debug_uart_string_P(PSTR(" DDRB=0x"));
        debug_uart_hex8(ddrb);
        debug_uart_string_P(PSTR(" PORTB=0x"));
        debug_uart_hex8(portb);
        debug_uart_string_P(PSTR("\r\n"));
    }
#endif

    sei();

    // Desfase inicial para nodos > 1 con el fin de reducir colisiones.
    if(node_id > 1)
    {
        uint8_t slots = (node_id == 2) ? 4 : (uint8_t)(node_id - 1);
#if LORA_DEBUG_UART
        debug_uart_string_P(PSTR("Initial TX offset (s): "));
        debug_uart_u16((uint16_t)slots * WDT_PERIOD_S);
        debug_uart_string_P(PSTR("\r\n"));
#endif
        for(uint8_t i = 0; i < slots; i++)
            sleep_8s();
    }

    while(1)
    {
        int16_t temp_x10;
        uint16_t hum_x10;
        uint16_t press_hpa;
        lora_weather_t frame;

        if(bme280_forced_read_x10(&temp_x10, &hum_x10, &press_hpa) == 0)
        {
            uint16_t battery_mv;
            uint8_t tx_ok;

            battery_mv = read_battery_mv();
            lora_build_weather(&frame, node_id, seq, temp_x10, hum_x10,
                               press_hpa, battery_mv);

#if LORA_DEBUG_UART
            debug_uart_string_P(PSTR("DATA seq="));
            debug_uart_u16(seq);
            debug_uart_string_P(PSTR(" T="));
            debug_uart_x10(temp_x10);
            debug_uart_string_P(PSTR("C H="));
            debug_uart_x10((int16_t)hum_x10);
            debug_uart_string_P(PSTR("% P="));
            debug_uart_u16(press_hpa);
            debug_uart_string_P(PSTR("hPa VIN="));
            debug_uart_u16(battery_mv);
            debug_uart_string_P(PSTR("mV\r\nTX FIFO... A"));
#endif

            LED_PORT |= (1 << TX_ACTIV_LED_BIT);
#if LORA_DEBUG_UART
            debug_uart_string_P(PSTR("TX start\r\n"));
#endif
            tx_ok = sx127x_send((const uint8_t *)&frame, sizeof(frame));
            LED_PORT &= (uint8_t)~(1 << TX_ACTIV_LED_BIT);

#if LORA_DEBUG_UART
            debug_uart_string_P(PSTR("TX result="));
            debug_uart_string_P(tx_ok ? PSTR("OK\r\n") : PSTR("TIMEOUT\r\n"));
#else
            (void)tx_ok;
#endif

            seq++;
        }
        else
        {
#if LORA_DEBUG_UART
            debug_uart_string_P(PSTR("ERROR: BME280 read\r\n"));
#endif
            led_blink(1);
        }

#if LORA_DEBUG_UART
        debug_uart_string_P(PSTR("Loop continues\r\n"));
#endif
        sx127x_sleep();
        sleep_period();
    }
}
