#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "ds18b20.h"
#include "datalogger.h"
#include "mcp23017.h"
#include "prediction.h"
#include "serial_commands.h"
#include "uart.h"

#define RAIN_MM_PER_TIP 0.3f
#define RX_BUFFER_SIZE 64

static const serial_command_context_t *command_context;

static char *next_token(char **input)
{
    char *token;

    while(**input == ' ')
        (*input)++;
    if(**input == '\0')
        return NULL;

    token = *input;
    while(**input != '\0' && **input != ' ')
        (*input)++;
    if(**input != '\0')
        *(*input)++ = '\0';
    return token;
}

static uint8_t token_is(const char *token, const char *expected)
{
    return token && strcmp(token, expected) == 0;
}

static void print_help(void)
{
    uart_tx_string_P(PSTR(
        "Comandos disponibles:\r\n"
        "  HELP\r\n"
        "  GET LOCAL WIND\r\n"
        "  GET LOCAL RAIN\r\n"
        "  GET LOCAL DS18B20\r\n"
        "  GET LOCAL BME\r\n"
        "  GET LOCAL FORECAST\r\n"
        "  GET REMOTE <1|2> BME\r\n"
        "  RESET RAIN\r\n"
        "  DUMP\r\n"
        "  VIEW\r\n"
        "  SET MCP ON <pin> | SET MCP OFF <pin>\r\n"
        "  LORA INIT [DETAIL] | LORA PROBE\r\n"
        "Pin MCP: A0-A7 o B0-B7; puerto A por defecto.\r\n"));
}

void serial_commands_init(const serial_command_context_t *context)
{
    command_context = context;
}

static uint8_t parse_mcp_pin(const char *s, uint8_t *pin)
{
    uint8_t value = 0;

    while(*s == ' ')
        s++;

    if(*s < '0' || *s > '9')
        return 0;

    while(*s >= '0' && *s <= '9')
    {
        value = value * 10 + (*s - '0');

        if(value > 7)
            return 0;

        s++;
    }

    if(*s != '\0')
        return 0;

    *pin = value;
    return 1;
}

// @MCP_ON / @MCP_OFF <pin> | A<pin> | B<pin>
// Puerto por defecto A; el pin del pulsador esta reservado.
static void handle_mcp_cmd(const char *arg, uint8_t value)
{
    char buffer[8];
    char port;
    uint8_t pin;

    while(*arg == ' ')
        arg++;

    if(*arg == 'B' || *arg == 'b')
    {
        port = 'B';
        arg++;
    }
    else
    {
        port = 'A';

        if(*arg == 'A' || *arg == 'a')
            arg++;
    }

    if(!parse_mcp_pin(arg, &pin) ||
       (port == 'A' && pin == command_context->mcp_reserved_pin))
    {
        uart_tx_string_P(PSTR("ERR\r\n"));
        return;
    }

    mcp23017_write_pin(port == 'B' ? MCP23017_PORTB : MCP23017_PORTA,
                       pin, value);

    if(value)
        uart_tx_string_P(PSTR("MCP_ON="));
    else
        uart_tx_string_P(PSTR("MCP_OFF="));

    buffer[0] = port;
    buffer[1] = 0;
    uart_tx_string(buffer);

    utoa(pin, buffer, 10);
    uart_tx_string(buffer);
    uart_tx_string_P(PSTR("\r\n"));
}

static void handle_command(char *command)
{
    // Mantenerlo estatico evita sumar 32 B al pico de uso de pila en AVR.
    static char buffer[32];
    char *cursor = command;
    char *verb = next_token(&cursor);
    char *scope;
    char *param;

    if(token_is(verb, "HELP") && next_token(&cursor) == NULL)
    {
        print_help();
    }
    else if(token_is(verb, "GET"))
    {
        scope = next_token(&cursor);
        if(token_is(scope, "LOCAL"))
        {
            param = next_token(&cursor);
            if(token_is(param, "WIND"))
            {
                if(next_token(&cursor) == NULL)
                {
                    dtostrf(*command_context->wind_speed, 6, 3, buffer);
                    uart_tx_string_P(PSTR("WIND SPEED="));
                    uart_tx_string(buffer);
                    uart_tx_string_P(PSTR(" km/h\r\n"));
                }
                else
                    uart_tx_string_P(PSTR("ERR\r\n"));
            }
            else if(token_is(param, "RAIN"))
            {
                uint32_t count;
                float mm;
                uint8_t saved_sreg = SREG;
                if(next_token(&cursor) != NULL)
                {
                    uart_tx_string_P(PSTR("ERR\r\n"));
                    return;
                }
                cli();
                count = *command_context->rain_count;
                SREG = saved_sreg;
                mm = count * RAIN_MM_PER_TIP;

                uart_tx_string_P(PSTR("RAIN_COUNT="));
                ultoa(count, buffer, 10);
                uart_tx_string(buffer);
                uart_tx_string_P(PSTR("\r\nRAIN_MM="));
                dtostrf(mm, 6, 2, buffer);
                uart_tx_string(buffer);
                uart_tx_string_P(PSTR("\r\nRAIN_RATE="));
                dtostrf(*command_context->rain_rate_mm_h, 6, 2, buffer);
                uart_tx_string(buffer);
                uart_tx_string_P(PSTR(" mm/h\r\n"));
            }
            else if(token_is(param, "DS18B20"))
            {
                if(next_token(&cursor) != NULL)
                {
                    uart_tx_string_P(PSTR("ERR\r\n"));
                    return;
                }
                float temp = ds18b20_get_temp();
                if(temp == DS18B20_ERROR_TEMP)
                    uart_tx_string_P(PSTR("TEMP_ERR\r\n"));
                else
                {
                    uart_tx_string_P(PSTR("TEMP="));
                    dtostrf(temp, 6, 3, buffer);
                    uart_tx_string(buffer);
                    uart_tx_string_P(PSTR(" C\r\n"));
                }
            }
            else if(token_is(param, "BME"))
            {
                if(next_token(&cursor) != NULL)
                {
                    uart_tx_string_P(PSTR("ERR\r\n"));
                    return;
                }
                if(!*command_context->bme_present)
                    uart_tx_string_P(PSTR("BME280_NOT_FOUND\r\n"));
                else
                {
                    char pb[16];
                    float dp;
                    uart_tx_string_P(PSTR("BME_TEMP="));
                    dtostrf(*command_context->bme_temp, 6, 2, pb);
                    uart_tx_string(pb);
                    uart_tx_string_P(PSTR(" C\r\nBME_HUM="));
                    dtostrf(*command_context->bme_hum, 5, 1, pb);
                    uart_tx_string(pb);
                    uart_tx_string_P(PSTR(" %RH\r\nBME_PRESS="));
                    dtostrf(*command_context->bme_press, 7, 2, pb);
                    uart_tx_string(pb);
                    uart_tx_string_P(PSTR(" hPa\r\n"));
                    dp = pred_dewpoint(*command_context->bme_temp > -50 ?
                                       *command_context->bme_temp :
                                       *command_context->current_temp,
                                       *command_context->bme_hum);
                    uart_tx_string_P(PSTR("DEWPOINT="));
                    dtostrf(dp, 6, 2, pb);
                    uart_tx_string(pb);
                    uart_tx_string_P(PSTR(" C\r\n"));
                }
            }
            else if(token_is(param, "FORECAST"))
            {
                if(next_token(&cursor) != NULL)
                {
                    uart_tx_string_P(PSTR("ERR\r\n"));
                    return;
                }
                char fbuf[48];
                pred_forecast(fbuf, sizeof(fbuf));
                uart_tx_string(fbuf);
                uart_tx_string_P(PSTR("\r\n"));
            }
            else
                uart_tx_string_P(PSTR("ERR\r\n"));
        }
        else if(token_is(scope, "REMOTE"))
        {
            char *node = next_token(&cursor);
            param = next_token(&cursor);
            if(token_is(node, "1") && token_is(param, "BME"))
            {
                if(next_token(&cursor) == NULL)
                    command_context->print_ext_status(0, 1);
                else
                    uart_tx_string_P(PSTR("ERR\r\n"));
            }
            else if(token_is(node, "2") && token_is(param, "BME"))
            {
                if(next_token(&cursor) == NULL)
                    command_context->print_ext_status(1, 1);
                else
                    uart_tx_string_P(PSTR("ERR\r\n"));
            }
            else
                uart_tx_string_P(PSTR("ERR\r\n"));
        }
        else
        {
            uart_tx_string_P(PSTR("ERR\r\n"));
        }
    }
    else if(token_is(verb, "RESET"))
    {
        param = next_token(&cursor);
        if(token_is(param, "RAIN") && next_token(&cursor) == NULL)
        {
            uint8_t saved_sreg = SREG;
            cli();
            *command_context->rain_count = 0;
            SREG = saved_sreg;
            uart_tx_string_P(PSTR("RAIN RESET OK\r\n"));
        }
        else
            uart_tx_string_P(PSTR("ERR\r\n"));
    }
    else if(token_is(verb, "DUMP") && next_token(&cursor) == NULL)
    {
        datalogger_dump();
    }
    else if(token_is(verb, "VIEW") && next_token(&cursor) == NULL)
    {
        *command_context->view_mode =
            (uint8_t)((*command_context->view_mode + 1) % 3);
        if(*command_context->view_mode == 0)
            uart_tx_string_P(PSTR("VIEW=TEXT\r\n"));
        else if(*command_context->view_mode == 1)
            uart_tx_string_P(PSTR("VIEW=EXT1\r\n"));
        else
            uart_tx_string_P(PSTR("VIEW=GRAPH\r\n"));
    }
    else if(token_is(verb, "LORA"))
    {
        char *action = next_token(&cursor);
        if(token_is(action, "INIT"))
        {
            char *detail = next_token(&cursor);
            if(detail == NULL)
                command_context->lora_init("LORA INIT");
            else if(token_is(detail, "DETAIL") && next_token(&cursor) == NULL)
                command_context->lora_init("LORA INIT DETAIL");
            else
                uart_tx_string_P(PSTR("ERR\r\n"));
        }
        else if(token_is(action, "PROBE") && next_token(&cursor) == NULL)
            command_context->lora_init("LORA PROBE");
        else
            uart_tx_string_P(PSTR("ERR\r\n"));
    }
    else if(token_is(verb, "SET"))
    {
        char *target = next_token(&cursor);
        if(token_is(target, "MCP"))
        {
            char *action = next_token(&cursor);
            char *pin = next_token(&cursor);
            if(!pin || next_token(&cursor) != NULL)
            {
                uart_tx_string_P(PSTR("ERR\r\n"));
                return;
            }
            if(token_is(action, "ON"))
                handle_mcp_cmd(pin, 1);
            else if(token_is(action, "OFF"))
                handle_mcp_cmd(pin, 0);
            else
                uart_tx_string_P(PSTR("ERR\r\n"));
        }
        else
            uart_tx_string_P(PSTR("ERR\r\n"));
    }
    else
    {
        uart_tx_string_P(PSTR("ERR\r\n"));
    }
}

// Lee el UART y procesa los comandos terminados en CR/LF.
void task_serial(void)
{
    static char rx_buffer[RX_BUFFER_SIZE];
    static uint8_t rx_index = 0;
    static uint8_t prompt_pending = 1;

    if(prompt_pending)
    {
        uart_tx_string_P(PSTR("> "));
        prompt_pending = 0;
    }

    while(uart_rx_available())
    {
        char c = uart_rx_read();

        if(c == '\r' || c == '\n')
        {
            uart_tx_string_P(PSTR("\r\n"));

            if(rx_index == 0)
            {
                uart_tx_string_P(PSTR("> "));
                continue;
            }

            rx_buffer[rx_index] = 0;
            rx_index = 0;
            handle_command(rx_buffer);
            uart_tx_string_P(PSTR("> "));
        }
        else if(rx_index < sizeof(rx_buffer) - 1)
        {
            uart_tx_char(c);
            rx_buffer[rx_index++] = c;
        }
        else
        {
            // Eco del carácter aunque el comando exceda el buffer.
            uart_tx_char(c);
        }
    }
}
