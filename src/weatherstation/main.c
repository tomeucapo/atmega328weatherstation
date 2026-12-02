#ifndef F_CPU
#define F_CPU 8000000UL
#endif

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <compat/deprecated.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <util/delay.h>
#include "ds18b20.h"
#include "mcp23017.h"
#include "ssd1306.h"
#include "scheduler.h"
#include "uart.h"
#include "datalogger.h"
#include "twi.h"
#include "bme280.h"
#include "prediction.h"
#include "sx127x.h"
#include "sx127x_pins.h"
#include "lora_proto.h"
#include "serial_commands.h"

// ======================================================
// CONFIG
// ======================================================

#define FACTOR_KMH 3.2f
#define MIN_PERIOD 100
#define MAX_OVERFLOWS_NO_SIGNAL 5
#define RAIN_DEBOUNCE_MS 100
#define RAIN_MM_PER_TIP 0.3f

// Historial de temperatura para la grafica del OLED
#define TEMP_HISTORY_LEN 64               // potencia de 2 (2 px por muestra)
#define TEMP_HIST_EMPTY ((int8_t)-128)    // marca de "sin dato"
#define TEMP_SAMPLE_MS 15000              // una muestra cada 15 s

// Boton en el MCP23017 (GPA7, pull-up interno, activo a GND)
#define BTN_MCP_PORT MCP23017_PORTA
#define BTN_MCP_PIN 7

// LED GPB0 del MCP23017: replica el parpadeo de PD6
static volatile uint8_t mcp_led_state = 0;
static uint8_t mcp_present = 0;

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
static uint8_t bme_data_valid = 0;

// ======================================================
// NODOS REMOTOS LORA (BME280 en dos ubicaciones)
// ======================================================

#define LORA_TIMEOUT_MS 180000UL   // 3 minutos sin tramas

typedef struct {
    float temp;
    float hum;
    float press;
    uint32_t last;
    uint16_t seq;
    uint16_t battery_mv;
    uint8_t ok;
} lora_remote_data_t;

static lora_remote_data_t ext_nodes[LORA_NODE_COUNT];
uint8_t lora_present = 0;
uint16_t lora_bad = 0;

// Para funciones existentes que requieren un solo sensor, se prioriza
// el nodo 1 y se usa el nodo 2 como respaldo.
static int8_t preferred_ext_node(void)
{
    if(ext_nodes[0].ok)
        return 0;
    if(ext_nodes[1].ok)
        return 1;
    return -1;
}

// ======================================================
// PLUVIOMETRO
// ======================================================

volatile uint32_t rain_count = 0;
volatile uint32_t rain_last_pulse = 0;
static uint32_t rain_rate_last_tick = 0;
static uint32_t rain_rate_last_count = 0;
static float rain_rate_mm_h = 0.0f;
static uint8_t rain_rate_initialized = 0;
static void update_rain_rate(void);

static uint32_t rain_rate_get_count(void)
{
    uint32_t count;
    uint8_t saved_sreg = SREG;

    cli();
    count = rain_count;
    SREG = saved_sreg;
    return count;
}

static void update_rain_rate(void)
{
    uint32_t count;
    uint32_t now;
    uint32_t elapsed_ms;

    // Copiar el contador de pulsos de forma atomica: se actualiza en la ISR.
    count = rain_rate_get_count();

    now = sched_get_tick();
    if(!rain_rate_initialized)
    {
        rain_rate_last_count = count;
        rain_rate_last_tick = now;
        rain_rate_initialized = 1;
        return;
    }

    elapsed_ms = now - rain_rate_last_tick;
    // Actualizar cada segundo evita amplificar el error de cuantizacion
    // cuando la pantalla se refresca con mucha frecuencia.
    if(elapsed_ms >= 1000)
    {
        uint32_t tips = count - rain_rate_last_count;
        if(tips > 0)
        {
            rain_rate_mm_h = tips * RAIN_MM_PER_TIP * 3600000.0f /
                             elapsed_ms;
        }
        else
        {
            rain_rate_mm_h = 0.0f;
        }
        rain_rate_last_count = count;
        rain_rate_last_tick = now;
    }
}

// ======================================================
// VISTA OLED Y HISTORIAL DE TEMPERATURA
// ======================================================

static int8_t temp_history[TEMP_HISTORY_LEN];
static uint8_t temp_hist_head = 0;
static uint8_t view_mode = 0;   // 0 = principal, 1 = nodo remoto 1, 2 = grafica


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
        uint32_t now = sched_get_tick();

        if((now - rain_last_pulse) > RAIN_DEBOUNCE_MS)
        {
            rain_count++;
            rain_last_pulse = now;
        }
    }

    old_state = new_state;
}

void calculate_anemo_velocity()
{
        if(overflow_counter > MAX_OVERFLOWS_NO_SIGNAL)
            velocidad = 0;
        
        if(!new_data)
            return;
        
        float frequency = 0;
        uint16_t local_period;

        cli();
        local_period = period;
        new_data = 0;
        sei();

        if(local_period != 0)
        {
           frequency = 100000.0f / local_period;
           velocidad = frequency * FACTOR_KMH;
        }
}


// Reintenta la inicializacion del radio local desde el puerto serie.
static void serial_lora_init(const char *command)
{
    uint8_t version = 0;
    uint8_t detailed = strstr(command, "DETAIL") != NULL;
    static const char hex[] = "0123456789ABCDEF";

    if(strstr(command, "PROBE") != NULL)
    {
        version = sx127x_probe_version();
        lora_present = (version == 0x12);
        uart_tx_string_P(PSTR("LORA_PROBE_VERSION=0x"));
        uart_tx_char(hex[(version >> 4) & 0x0F]);
        uart_tx_char(hex[version & 0x0F]);
        uart_tx_string_P(lora_present ? PSTR(" STATUS=OK\r\n") :
                                       PSTR(" STATUS=FAIL\r\n"));
        return;
    }

    lora_present = sx127x_init();
    version = sx127x_get_version();

    uart_tx_string_P(PSTR("LORA_INIT_STATUS="));
    if(lora_present)
        uart_tx_string_P(PSTR("OK\r\n"));
    else
        uart_tx_string_P(PSTR("FAIL\r\n"));

    uart_tx_string_P(PSTR("SX127X_VERSION=0x"));
    uart_tx_char(hex[(version >> 4) & 0x0F]);
    uart_tx_char(hex[version & 0x0F]);
    uart_tx_string_P(PSTR("\r\n"));

    if(detailed)
    {
        char frequency[12];
        uint8_t op_mode = sx127x_read_register(0x01);
        uint8_t modem1 = sx127x_read_register(0x1D);
        uint8_t modem2 = sx127x_read_register(0x1E);
        uint8_t modem3 = sx127x_read_register(0x26);
        uint8_t sync = sx127x_read_register(0x39);
        uint8_t irq = sx127x_read_register(0x12);

        uart_tx_string_P(PSTR("SX127X_FREQ_HZ="));
        ultoa(SX127X_FREQ_HZ, frequency, 10);
        uart_tx_string(frequency);
        uart_tx_string_P(PSTR("\r\nSPI=MODE0,MSB,F_CPU/16\r\n"));
        uart_tx_string_P(PSTR("PINS: CS=PD5 RESET=PD4 DIO0=PD3 MOSI=PB3 MISO=PB4 SCK=PB5\r\n"));
        uart_tx_string_P(PSTR("REG_OP_MODE=0x"));
        uart_tx_char(hex[(op_mode >> 4) & 0x0F]);
        uart_tx_char(hex[op_mode & 0x0F]);
        uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG1=0x"));
        uart_tx_char(hex[(modem1 >> 4) & 0x0F]);
        uart_tx_char(hex[modem1 & 0x0F]);
        uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG2=0x"));
        uart_tx_char(hex[(modem2 >> 4) & 0x0F]);
        uart_tx_char(hex[modem2 & 0x0F]);
        uart_tx_string_P(PSTR("\r\nREG_MODEM_CONFIG3=0x"));
        uart_tx_char(hex[(modem3 >> 4) & 0x0F]);
        uart_tx_char(hex[modem3 & 0x0F]);
        uart_tx_string_P(PSTR("\r\nREG_SYNC_WORD=0x"));
        uart_tx_char(hex[(sync >> 4) & 0x0F]);
        uart_tx_char(hex[sync & 0x0F]);
        uart_tx_string_P(PSTR("\r\nREG_IRQ_FLAGS=0x"));
        uart_tx_char(hex[(irq >> 4) & 0x0F]);
        uart_tx_char(hex[irq & 0x0F]);
        uart_tx_string_P(PSTR("\r\n"));
        uart_tx_string_P(PSTR("LORA_INIT_DONE="));
        uart_tx_string_P(lora_present ? PSTR("OK\r\n") : PSTR("FAIL\r\n"));
    }
}

// ======================================================
// OLED SSD1306
// ======================================================

void print_time(uint32_t seconds)
{
    char line[16];
    uint8_t pos;
    uint8_t minutes = (uint8_t)((seconds / 60UL) % 60UL);
    uint8_t secs = (uint8_t)(seconds % 60UL);

    // Es uptime, no hora del dia: las horas siguen acumulandose despues de 24.
    ultoa(seconds / 3600UL, line, 10);
    pos = (uint8_t)strlen(line);
    line[pos++] = ':';
    line[pos++] = (char)('0' + minutes / 10);
    line[pos++] = (char)('0' + minutes % 10);
    line[pos++] = ':';
    line[pos++] = (char)('0' + secs / 10);
    line[pos++] = (char)('0' + secs % 10);
    line[pos] = '\0';

    ssd1306_draw_string(7, 1, line);
}

// Temperatura a mostrar: DS18B20, nodo LoRa disponible y BME280 interior.
static float oled_temp(void)
{
    int8_t remote;

    if(current_temp != DS18B20_ERROR_TEMP)
        return current_temp;

    remote = preferred_ext_node();
    if(remote >= 0)
        return ext_nodes[(uint8_t)remote].temp;

    if(bme_present && bme_temp > -50.0f)
        return bme_temp;

    return DS18B20_ERROR_TEMP;
}

// Grafica de temperatura: 128 muestras (1 px por columna), rango
// automatico min/max, lineas verticales conectando muestras seguidas.
void update_oled_graph(void)
{
    char line[24] = {0};
    char tmin[8], tmax[8];
    int8_t vmin = 127, vmax = -128;
    uint8_t i, x;
    uint8_t prev_y = 0, have_prev = 0;
    float tdisp = oled_temp();

    ssd1306_clear();

    strcpy_P(line, PSTR("TEMP "));
    if(tdisp == DS18B20_ERROR_TEMP)
    {
        strcat_P(line, PSTR("--.- C"));
    }
    else
    {
        char t[8];
        dtostrf(tdisp, 4, 1, t);
        strcat(line, t);
        strcat_P(line, PSTR(" C"));
    }
    ssd1306_draw_string_centered(0, line);

    for(i = 0; i < TEMP_HISTORY_LEN; i++)
    {
        int8_t v = temp_history[i];

        if(v == TEMP_HIST_EMPTY)
            continue;

        if(v < vmin) vmin = v;
        if(v > vmax) vmax = v;
    }

    if(vmax < vmin)
    {
        ssd1306_draw_string_centered_P(3, PSTR("SIN DATOS"));
        ssd1306_update();
        return;
    }

    if(vmax == vmin)
        vmax = vmin + 1;

    // Grafica en y = 8..55 (48 px de alto); pagina 0 y 7 para texto.
    // Cada muestra ocupa 2 px de ancho.
    for(x = 0; x < TEMP_HISTORY_LEN; x++)
    {
        uint8_t idx = (uint8_t)((temp_hist_head + x) & (TEMP_HISTORY_LEN - 1));
        int8_t v = temp_history[idx];
        uint8_t px = (uint8_t)(x * 2);
        uint8_t y;

        if(v == TEMP_HIST_EMPTY)
        {
            have_prev = 0;
            continue;
        }

        y = (uint8_t)(8 + (uint16_t)(vmax - v) * 47 / (vmax - vmin));

        if(have_prev)
        {
            uint8_t y0 = prev_y, y1 = y, yy;

            if(y0 > y1)
            {
                uint8_t swap = y0;
                y0 = y1;
                y1 = swap;
            }

            for(yy = y0; yy <= y1; yy++)
            {
                ssd1306_draw_pixel(px, yy);
                ssd1306_draw_pixel((uint8_t)(px + 1), yy);
            }
        }
        else
        {
            ssd1306_draw_pixel(px, y);
            ssd1306_draw_pixel((uint8_t)(px + 1), y);
        }

        prev_y = y;
        have_prev = 1;
    }

    // Pie: min..max del rango mostrado
    dtostrf(vmin, 3, 0, tmin);
    dtostrf(vmax, 3, 0, tmax);
    strcpy(line, tmin);
    strcat_P(line, PSTR(".."));
    strcat(line, tmax);
    strcat_P(line, PSTR(" C"));
    ssd1306_draw_string(7, 34, line);

    ssd1306_update();
}

static void update_oled_remote(void)
{
    char label[16];
    char value[16];
    lora_remote_data_t *node = &ext_nodes[0];

    ssd1306_clear();
    ssd1306_draw_string_centered_P(0, PSTR("NODO REMOTO 1"));

    if(!node->ok)
    {
        ssd1306_draw_string_centered_P(3, PSTR("SIN ENLACE"));
        ssd1306_update();
        return;
    }

    // Dejar la pagina 1 vacia bajo el titulo. Labels y valores separados.
    strcpy_P(label, PSTR("TEMP"));
    dtostrf(node->temp, 5, 1, value);
    strcat_P(value, PSTR(" C"));
    ssd1306_draw_string(2, 0, label);
    ssd1306_draw_string(2, 76, value);

    strcpy_P(label, PSTR("HUM"));
    dtostrf(node->hum, 5, 1, value);
    strcat_P(value, PSTR(" %"));
    ssd1306_draw_string(3, 0, label);
    ssd1306_draw_string(3, 76, value);

    strcpy_P(label, PSTR("PRES"));
    dtostrf(node->press, 6, 1, value);
    strcat_P(value, PSTR(" hPa"));
    ssd1306_draw_string(4, 0, label);
    ssd1306_draw_string(4, 64, value);

    if(node->battery_mv)
    {
        strcpy_P(label, PSTR("BATT"));
        value[0] = (node->battery_mv / 1000) + '0';
        value[1] = '.';
        value[2] = ((node->battery_mv % 1000) / 100) + '0';
        value[3] = (((node->battery_mv % 100) / 10) + '0');
        value[4] = ' ';
        value[5] = 'V';
        value[6] = '\0';
        ssd1306_draw_string(5, 0, label);
        ssd1306_draw_string(5, 76, value);
    }
    else
    {
        ssd1306_draw_string(5, 0, PSTR("BATT"));
        ssd1306_draw_string(5, 76, PSTR("--"));
    }

    strcpy_P(label, PSTR("EDAD"));
    ultoa((sched_get_tick() - node->last) / 1000, value, 10);
    strcat_P(value, PSTR(" s"));
    ssd1306_draw_string(6, 0, label);
    ssd1306_draw_string(6, 76, value);

    ssd1306_update();
}

static void draw_oled_temp_line(uint8_t page, const char *label,
                                float temp, uint8_t valid)
{
    char line[24];
    char value[8];

    strcpy_P(line, label);
    if(valid)
    {
        dtostrf(temp, 4, 1, value);
        strcat(line, value);
    }
    else
    {
        strcat_P(line, PSTR("--.-"));
    }
    strcat_P(line, PSTR(" C"));
    ssd1306_draw_string_centered(page, line);
}

void update_oled(void)
{
    if(view_mode == 1)
    {
        update_oled_remote();
        return;
    }
    if(view_mode == 2)
    {
        update_oled_graph();
        return;
    }

    char line[24] = {0};
    float rain_mm_h;

    ssd1306_clear();

    ssd1306_draw_string_centered_P(0, PSTR("WIND SPEED"));

    dtostrf(velocidad, 5, 1, line);
    strcat_P(line, PSTR(" km/h"));
    ssd1306_draw_string_centered(1, line);

    ssd1306_draw_string_centered_P(2, PSTR("RAIN RATE"));

    rain_mm_h = rain_rate_mm_h;

    dtostrf(rain_mm_h, 4, 2, line);
    strcat_P(line, PSTR(" mm/h"));
    ssd1306_draw_string_centered(3, line);

    draw_oled_temp_line(4, PSTR("OUT TEMP: "), current_temp,
                        current_temp != DS18B20_ERROR_TEMP);
    draw_oled_temp_line(5, PSTR("IN TEMP: "), bme_temp,
                        bme_present && bme_data_valid);

    print_time(sched_get_tick() / 1000);
    ssd1306_update();
}

// ======================================================
// TAREAS DEL SCHEDULER
// ======================================================

// Anemometro: recalcula la velocidad desde la ISR de ICP1
// (muy rapido, por eso periodo corto).
static void task_anemo(void)
{
    calculate_anemo_velocity();
}

// Calcula la intensidad de lluvia independientemente de la pantalla
// y de las lecturas lentas de los sensores.
static void task_rain_rate(void)
{
    update_rain_rate();
}

// Sensores: la lectura del DS18B20 bloquea ~100 ms; se evita
// si hay bytes de UART pendientes.
static void push_temp_sample(float t)
{
    int8_t v;

    if(t == DS18B20_ERROR_TEMP)
    {
        v = TEMP_HIST_EMPTY;
    }
    else
    {
        int16_t r = (t >= 0.0f) ? (int16_t)(t + 0.5f) : (int16_t)(t - 0.5f);

        if(r > 127) r = 127;
        if(r < -127) r = -127;

        v = (int8_t)r;
    }

    temp_history[temp_hist_head] = v;
    temp_hist_head = (uint8_t)((temp_hist_head + 1) & (TEMP_HISTORY_LEN - 1));
}

static void task_sensors(void)
{
    static uint32_t last_sample = 0;
    uint32_t now;
    bme280_data_t bd;

    if(!uart_rx_available())
    {
        current_temp = ds18b20_get_temp();
        if(bme_present)
        {
            if(bme280_read(&bd) == 0)
            {
                bme_temp = bd.temperature;
                bme_hum = bd.humidity;
                bme_press = bd.pressure;
                bme_data_valid = 1;
            }
            else
                bme_data_valid = 0;
        }
    }

    now = sched_get_tick();

    if((now - last_sample) >= TEMP_SAMPLE_MS)
    {
        float tshow = current_temp;
        int8_t remote = preferred_ext_node();

        last_sample = now;

        // Prioridad: DS18B20, nodo LoRa disponible, BME280 interior.
        if(tshow == DS18B20_ERROR_TEMP && remote >= 0)
            tshow = ext_nodes[(uint8_t)remote].temp;
        if(tshow == DS18B20_ERROR_TEMP && bme_present && bme_temp > -50.0f)
            tshow = bme_temp;

        push_temp_sample(tshow);
    }
}

// Log: guarda una lectura periodica en la EEPROM I2C. La
// escritura bloquea ~5 ms mientras el chip se programa.
static void task_log(void)
{
    uint32_t rain;
    float tlog = current_temp;
    float hlog = 0.0f;
    float plog = 0.0f;
    int8_t remote = preferred_ext_node();
    datalogger_record_t record;

    // Humedad/presion exterior del primer nodo LoRa disponible; si no hay enlace,
    // se usan las del BME280 interior como respaldo.
    if(remote >= 0)
    {
        lora_remote_data_t *node = &ext_nodes[(uint8_t)remote];
        hlog = node->hum;
        plog = node->press;

        if(tlog == DS18B20_ERROR_TEMP)
            tlog = node->temp;
    }
    else if(bme_present)
    {
        hlog = bme_hum;
        plog = bme_press;

        if(tlog == DS18B20_ERROR_TEMP && bme_temp > -50.0f)
            tlog = bme_temp;
    }

    cli();
    rain = rain_count;
    sei();

    datalogger_write(sched_get_tick() / 1000,
                     velocidad,
                     tlog,
                     hlog,
                     plog,
                     rain,
                     &record);
    pred_add_sample(record.temp_x10 / 10.0f,
                    record.hum_x10 / 10.0f,
                    record.press_x10 / 10.0f,
                    record.wind_x10 / 10.0f,
                    rain * RAIN_MM_PER_TIP);
}

// OLED: envio del framebuffer por I2C; se omite si hay bytes
// de UART pendientes para no robarles tiempo al puerto serie.
static void task_display(void)
{
    if(uart_rx_available())
        return;

    update_oled();
}

// Boton MCP23017 (GPA7): con pull-up interno, reposo en alto y
// pulsado a GND. Se exigen 3 lecturas seguidas distintas (~150 ms)
// para confirmar el cambio de estado.
static void task_button(void)
{
    static uint8_t stable = 1;
    static uint8_t counter = 0;

    if(!mcp_present)
        return;

    uint8_t raw = mcp23017_read_pin(BTN_MCP_PORT, BTN_MCP_PIN);

    if(raw == stable)
    {
        counter = 0;
        return;
    }

    if(++counter >= 3)
    {
        stable = raw;
        counter = 0;

        if(stable == 0)
            view_mode = (uint8_t)((view_mode + 1) % 3);
    }
}

// LED GPB0 del MCP23017: se actualiza desde el estado que togglea
// la ISR de TIMER0 junto con PD6 (1 Hz).
static void task_mcp_led(void)
{
    static uint8_t last_state = 0;

    if(!mcp_present)
        return;

    if(mcp_led_state == last_state)
        return;

    last_state = mcp_led_state;
    mcp23017_write_pin(MCP23017_PORTB, 0, last_state);
}

// LoRa: recoge tramas de los nodos remotos (temperatura, humedad,
// presion y bateria) y marca el enlace como caido si dejan de
// llegar durante LORA_TIMEOUT_MS.
static void task_lora(void)
{
    uint8_t buf[LORA_WEATHER_SIZE];
    uint8_t len = sizeof(buf);
    uint32_t now;

    if(!lora_present)
        return;

    if(sx127x_poll_rx(buf, &len))
    {
        lora_weather_t w;

        if(lora_parse_weather(buf, len, &w))
        {
            if(w.node_id >= 1 && w.node_id <= LORA_NODE_COUNT)
            {
                lora_remote_data_t *node = &ext_nodes[w.node_id - 1];
                node->temp = w.temp_x10 / 10.0f;
                node->hum = w.hum_x10 / 10.0f;
                node->press = w.press_hpa;
                node->last = sched_get_tick();
                node->ok = 1;
                node->seq = w.seq;
                // Solo v3 mide VIN; v1/v2 reportaban Vcc del microcontrolador.
                node->battery_mv = (w.version == LORA_VERSION) ? w.battery_mv : 0;
            }
            else
            {
                lora_bad++;
            }
        }
        else
        {
            lora_bad++;
        }
    }

    now = sched_get_tick();

    for(uint8_t i = 0; i < LORA_NODE_COUNT; i++)
    {
        if(ext_nodes[i].ok && (now - ext_nodes[i].last) > LORA_TIMEOUT_MS)
            ext_nodes[i].ok = 0;
    }
}

static void print_ext_status(uint8_t index, uint8_t numbered)
{
    lora_remote_data_t *node = &ext_nodes[index];
    char buffer[16];
    char suffix = (char)('1' + index);

    if(!lora_present)
    {
        uart_tx_string_P(PSTR("LORA_NOT_FOUND\r\n"));
        return;
    }

    uart_tx_string_P(PSTR("EXT"));
    if(numbered)
        uart_tx_char(suffix);
    if(!node->ok)
    {
        uart_tx_string_P(PSTR("_LINK=NO\r\n"));
        return;
    }

    uart_tx_string_P(PSTR("_LINK=OK\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_AGE="));
    ultoa((sched_get_tick() - node->last) / 1000, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" s\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_TEMP="));
    dtostrf(node->temp, 6, 2, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" C\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_HUM="));
    dtostrf(node->hum, 5, 1, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" %RH\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_PRESS="));
    dtostrf(node->press, 7, 2, buffer);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR(" hPa\r\nEXT"));
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_BATTERY="));
    if(node->battery_mv)
    {
        buffer[0] = (node->battery_mv / 1000) + '0';
        buffer[1] = '.';
        buffer[2] = ((node->battery_mv % 1000) / 100) + '0';
        buffer[3] = (((node->battery_mv % 100) / 10) + '0');
        buffer[4] = '\0';
        uart_tx_string(buffer);
        uart_tx_string_P(PSTR(" V\r\nEXT"));
    }
    else
    {
        uart_tx_string_P(PSTR("NO_DATA\r\nEXT"));
    }
    if(numbered)
        uart_tx_char(suffix);
    uart_tx_string_P(PSTR("_SEQ="));
    ultoa(node->seq, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR("\r\nEXT_BAD="));
    ultoa(lora_bad, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR("\r\n"));
}

// Tabla de tareas: { funcion, periodo_ms, desfase_ms }. El desfase
// de task_sensors evita que su lectura bloqueante coincida con el
// refresco de la pantalla.
sched_task_t task_list[] = {
    { task_anemo,    50,      0 },
    { task_rain_rate, 250,    0 },
    { task_button,   50,      0 },
    { task_mcp_led, 100,      0 },
    { task_serial,    5,      0 },
    { task_lora,    100,      0 },
    { task_display, 500,      0 },
    { task_sensors, 2000,   100 },
    { task_log,    60000,  3000 },
};

void welcome(void)
{
    ssd1306_clear();
    ssd1306_draw_string_centered_P(3, PSTR("Weather Station 1.0"));
    ssd1306_draw_string_centered_P(4, PSTR("TCC 2026(C)"));
    ssd1306_update();

    _delay_ms(2500);

    ssd1306_clear();
    ssd1306_update();
}


// ======================================================
// MAIN
// ======================================================

int main(void)
{
    uint8_t i;
    static serial_command_context_t serial_context;

    serial_context.rain_count = &rain_count;
    serial_context.rain_rate_mm_h = &rain_rate_mm_h;
    serial_context.wind_speed = &velocidad;
    serial_context.current_temp = &current_temp;
    serial_context.bme_temp = &bme_temp;
    serial_context.bme_hum = &bme_hum;
    serial_context.bme_press = &bme_press;
    serial_context.bme_present = &bme_present;
    serial_context.view_mode = &view_mode;
    serial_context.mcp_reserved_pin = BTN_MCP_PIN;
    serial_context.print_ext_status = print_ext_status;
    serial_context.lora_init = serial_lora_init;
    serial_commands_init(&serial_context);

    uart_init();
    timer1_init();
    timer0_init();
    rain_init();
    ds18b20_init();

    // Los esclavos I2C pueden arrancar despues que el MCU (o dejar
    // el bus en bajo al cortar la alimentacion): libera el bus y da
    // tiempo a que la OLED/EEPROM/MCP estabilicen su alimentacion.
    twi_bus_recover();
    _delay_ms(150);

    // MCP23017 (PC4=SDA, PC5=SCL). mcp23017_init() ya deja GPA7 como
    // entrada (pulsador a masa) y el resto como salidas.
    mcp23017_init();
    mcp23017_pullup(MCP23017_PORTA, (1 << BTN_MCP_PIN)); // pull-up en GPA7
    mcp23017_direction(MCP23017_PORTB, 0x00); // LEDs: salidas

    // Detecta el MCP23017 en el bus I2C (ACK en su direccion)
    mcp_present = mcp23017_detect();

    // Historial de temperatura vacio
    for(i = 0; i < TEMP_HISTORY_LEN; i++)
        temp_history[i] = TEMP_HIST_EMPTY;

    // OLED SSD1306 en el mismo bus I2C
    ssd1306_init();

    // EEPROM 24AA515 en el mismo bus I2C
    datalogger_init();

    // BME280 interior
    bme_present = bme280_init();
    pred_init();

    // Radio local LoRa: DIO0=PD3, RESET=PD4, CS/NSS=PD5; SPI por hardware.
    lora_present = sx127x_init();

    welcome();

    sei();

    sched_init(task_list, (uint8_t)(sizeof(task_list) / sizeof(task_list[0])));

    uart_tx_string_P(PSTR("*** ATMEGA328P WEATHER 1.0\r\n"));

    if(mcp_present)
    {
        char addr[5] = "0x";

        utoa(MCP23017_I2C_ADDR, addr + 2, 16);

        uart_tx_string_P(PSTR("MCP23017 DETECTED I2C ADDR="));
        uart_tx_string(addr);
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
        uart_tx_hex(sx127x_get_version());          
        uart_tx_string_P(PSTR("\r\n"));
    }

    while(1)
    {
        sched_manage();
    }
}
