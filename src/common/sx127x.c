#include <avr/io.h>
#include <util/delay.h>
#include <avr/power.h>
#include "spi.h"
#include "sx127x_pins.h"
#include "sx127x.h"
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
extern void debug_uart_string_P(const char *s);
extern void debug_uart_hex8(uint8_t value);
#endif

// Registros SX127x
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_OCP                  0x0B
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_MODEM_CONFIG1        0x1D
#define REG_MODEM_CONFIG2        0x1E
#define REG_PREAMBLE_MSB         0x20
#define REG_PREAMBLE_LSB         0x21
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MAX_PAYLOAD_LENGTH   0x23
#define REG_MODEM_CONFIG3        0x26
#define REG_DETECTION_OPTIMIZE   0x31
#define REG_INVERT_IQ            0x33
#define REG_SYNC_WORD            0x39
#define REG_DIO_MAPPING1         0x40
#define REG_VERSION              0x42

#define MODE_SLEEP               0x00
#define MODE_STDBY               0x01
#define MODE_TX                  0x03
#define MODE_RX_CONT             0x05
#define MODE_LORA                0x80

#define IRQ_RX_DONE              0x40
#define IRQ_CRC_ERROR            0x20
#define IRQ_TX_DONE              0x08

#define SX127X_VERSION           0x12

static uint8_t sx127x_version;
static uint8_t sx127x_rf_enabled;

// FRF = freq * 2^19 / 32 MHz
#define SX127X_FRF ((uint32_t)(((uint64_t)SX127X_FREQ_HZ * 524288ULL) / 32000000ULL))

#define CS_LOW()   (SX127X_CS_PORT &= (uint8_t)~(1 << SX127X_CS_BIT))
#define CS_HIGH()  (SX127X_CS_PORT |= (uint8_t)(1 << SX127X_CS_BIT))

static uint8_t sx127x_write_reg(uint8_t reg, uint8_t val)
{
    CS_LOW();
    spi_transfer((uint8_t)(reg | 0x80));
    spi_transfer(val);
    CS_HIGH();
    return val;
}

static uint8_t sx127x_read_reg(uint8_t reg)
{
    uint8_t val;

    CS_LOW();
    _delay_us(2);
    spi_transfer((uint8_t)(reg & 0x7F));
    val = spi_transfer(0x00);
    _delay_us(2);
    CS_HIGH();

    return val;
}

static void sx127x_write_burst(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    CS_LOW();
    spi_transfer((uint8_t)(reg | 0x80));

    for(uint8_t i = 0; i < len; i++)
        spi_transfer(buf[i]);

    CS_HIGH();
}

uint8_t sx127x_read_register(uint8_t reg)
{
    return sx127x_read_reg(reg);
}

static void sx127x_read_burst(uint8_t reg, uint8_t *buf, uint8_t len)
{
    CS_LOW();
    spi_transfer((uint8_t)(reg & 0x7F));

    for(uint8_t i = 0; i < len; i++)
    {
        buf[i] = spi_transfer(0x00);
    }

    CS_HIGH();
}

static void sx127x_standby(void)
{
    sx127x_write_reg(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_STDBY));
}

void sx127x_reset(void)
{
    SX127X_RST_PORT &= (uint8_t)~(1 << SX127X_RST_BIT); // RESET en bajo para resetear el modulo
    _delay_ms(1);
    SX127X_RST_PORT |= (uint8_t)(1 << SX127X_RST_BIT); 
    _delay_ms(5);
}

uint8_t sx127x_init(void)
{
    uint8_t version = 0;
    uint8_t attempt;

    sx127x_rf_enabled = 1;

    // El nodo remoto apaga periféricos al inicio; SPI debe estar reactivado.
    power_spi_enable();

    // NSS alto antes de habilitar la salida para evitar seleccionar el radio.
    SX127X_CS_PORT |= (uint8_t)(1 << SX127X_CS_BIT);
    SX127X_CS_DDR |= (uint8_t)(1 << SX127X_CS_BIT);

    SX127X_RST_DDR |= (uint8_t)(1 << SX127X_RST_BIT);               
    SX127X_RST_PORT &= (uint8_t)~(1 << SX127X_RST_BIT);         

    // DIO0 es entrada; desactivar pull-up para que lo controle el modulo.
    SX127X_DIO0_DDR &= (uint8_t)~(1 << SX127X_DIO0_BIT);
    SX127X_DIO0_PORT &= (uint8_t)~(1 << SX127X_DIO0_BIT);

    // Configurar SPI modo 0 antes de liberar el reset del transceptor.
    spi_init();

    sx127x_reset();

    // Reintentar lecturas iniciales para absorber el tiempo de arranque del radio.
    for(attempt = 0; attempt < 10; attempt++)
    {
        version = sx127x_read_reg(REG_VERSION);
        if(version == SX127X_VERSION)
            break;

        _delay_ms(10);
    }

    sx127x_version = version;
    if(version != SX127X_VERSION)
        return 0;

    sx127x_write_reg(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_SLEEP));
    _delay_ms(2);
    sx127x_standby();

    // Frecuencia
    sx127x_write_reg(REG_FRF_MSB, (uint8_t)(SX127X_FRF >> 16));
    sx127x_write_reg(REG_FRF_MID, (uint8_t)(SX127X_FRF >> 8));
    sx127x_write_reg(REG_FRF_LSB, (uint8_t)(SX127X_FRF));

    // FIFO
    sx127x_write_reg(REG_FIFO_TX_BASE_ADDR, 0x00);
    sx127x_write_reg(REG_FIFO_RX_BASE_ADDR, 0x00);
    sx127x_write_reg(REG_FIFO_ADDR_PTR, 0x00);

    // Modulacion: BW 125 kHz, CR 4/5, cabecera explicita, SF9, CRC on
    sx127x_write_reg(REG_MODEM_CONFIG1, 0x72);
    sx127x_write_reg(REG_MODEM_CONFIG2, 0x94);
    sx127x_write_reg(REG_MODEM_CONFIG3, 0x04);
    sx127x_write_reg(REG_PREAMBLE_MSB, 0x00);
    sx127x_write_reg(REG_PREAMBLE_LSB, 0x08);
    sx127x_write_reg(REG_SYNC_WORD, 0x12);
    sx127x_write_reg(REG_MAX_PAYLOAD_LENGTH, SX127X_MAX_PAYLOAD);
    sx127x_write_reg(REG_DETECTION_OPTIMIZE, 0xC3);
    sx127x_write_reg(REG_INVERT_IQ, 0x27);

    // Ganancia LNA maxima y PA_BOOST ~14 dBm
    sx127x_write_reg(REG_LNA, 0x23);
    sx127x_write_reg(REG_PA_CONFIG, 0xFC);
    sx127x_write_reg(REG_OCP, 0x2B);

    sx127x_write_reg(REG_IRQ_FLAGS, 0xFF);
    sx127x_set_rx();

    return 1;
}

uint8_t sx127x_get_version(void)
{
    return sx127x_version;
}

uint8_t sx127x_probe_version(void)
{
    sx127x_version = sx127x_read_reg(REG_VERSION);
    return sx127x_version;
}

void sx127x_set_rx(void)
{
    sx127x_standby();
    sx127x_write_reg(REG_DIO_MAPPING1, 0x00);   // DIO0 = RxDone
    sx127x_write_reg(REG_IRQ_FLAGS, 0xFF);
    sx127x_write_reg(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_RX_CONT));
}

void sx127x_sleep(void)
{
    sx127x_write_reg(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_SLEEP));
}

void sx127x_set_rf_enabled(uint8_t enabled)
{
    sx127x_rf_enabled = enabled ? 1 : 0;
}

uint8_t sx127x_send(const uint8_t *data, uint8_t len)
{
    uint8_t irq_flags;

    if(!sx127x_rf_enabled || len > SX127X_MAX_PAYLOAD)
        return 0;

#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S1"));
#endif
    sx127x_standby();
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S2"));
#endif
    sx127x_write_reg(REG_FIFO_ADDR_PTR, 0x00);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S3"));
#endif
    sx127x_write_reg(REG_PAYLOAD_LENGTH, len);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S4"));
#endif
    sx127x_write_burst(REG_FIFO, data, len);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S5"));
#endif

    sx127x_write_reg(REG_DIO_MAPPING1, 0x40);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S6"));
#endif
    sx127x_write_reg(REG_IRQ_FLAGS, 0xFF);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S7"));
#endif
    sx127x_write_reg(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_TX));
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
    debug_uart_string_P(PSTR("S8"));
#endif

    for(uint16_t timeout = 0; timeout < 3000; timeout++)
    {
        irq_flags = sx127x_read_reg(REG_IRQ_FLAGS);
#if defined(LORA_DEBUG_UART) && LORA_DEBUG_UART
        if(timeout == 0)
        {
            debug_uart_string_P(PSTR(" IRQ="));
            debug_uart_hex8(irq_flags);
        }
#endif
        if(irq_flags & IRQ_TX_DONE)
        {
            sx127x_write_reg(REG_IRQ_FLAGS, 0xFF);
            sx127x_set_rx();
            return 1;
        }
        _delay_ms(1);
    }

    return 0;
}

uint8_t sx127x_poll_rx(uint8_t *buf, uint8_t *len)
{
    uint8_t flags = sx127x_read_reg(REG_IRQ_FLAGS);
    uint8_t n;
    uint8_t addr;

    if(!(flags & IRQ_RX_DONE))
        return 0;

    if(flags & IRQ_CRC_ERROR)
    {
        sx127x_set_rx();
        return 0;
    }

    n = sx127x_read_reg(REG_RX_NB_BYTES);

    if(n > *len)
        n = *len;

    addr = sx127x_read_reg(REG_FIFO_RX_CURRENT_ADDR);
    sx127x_write_reg(REG_FIFO_ADDR_PTR, addr);
    sx127x_read_burst(REG_FIFO, buf, n);

    *len = n;

    sx127x_set_rx();
    return 1;
}
