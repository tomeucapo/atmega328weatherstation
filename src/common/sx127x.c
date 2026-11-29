#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include "spi.h"
#include "sx127x_pins.h"
#include "sx127x.h"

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
static uint8_t sx127x_send_error;

#define SX127X_SEND_ERR_NONE       0
#define SX127X_SEND_ERR_SPI        1
#define SX127X_SEND_ERR_TXDONE     2

#define SX127X_SPI_TIMEOUT         60000U

static void sx127x_spi_write_control(uint8_t value)
{
    uint8_t saved_sreg = SREG;
    cli();
    SPCR = value;
    SREG = saved_sreg;
}

static void sx127x_spi_configure(void)
{
    PRR &= (uint8_t)~(1 << PRSPI);
    DDRB |= (1 << DDB3) | (1 << DDB5);
    DDRB &= (uint8_t)~(1 << DDB4);
    sx127x_spi_write_control((1 << SPE) | (1 << MSTR) | (1 << SPR0));
    SPSR &= (uint8_t)~(1 << SPI2X);
}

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

static uint8_t sx127x_write_reg_bounded(uint8_t reg, uint8_t val)
{
    uint8_t ok = 1;

    CS_LOW();
    spi_transfer_bounded((uint8_t)(reg | 0x80), SX127X_SPI_TIMEOUT, &ok);
    if(ok)
        spi_transfer_bounded(val, SX127X_SPI_TIMEOUT, &ok);
    CS_HIGH();

    return ok;
}

static uint8_t sx127x_read_reg_bounded(uint8_t reg, uint8_t *value)
{
    uint8_t ok = 1;

    CS_LOW();
    spi_transfer_bounded((uint8_t)(reg & 0x7F), SX127X_SPI_TIMEOUT, &ok);
    if(ok)
        *value = spi_transfer_bounded(0x00, SX127X_SPI_TIMEOUT, &ok);
    CS_HIGH();

    return ok;
}

static uint8_t sx127x_write_burst_bounded(uint8_t reg,
                                         const uint8_t *buf,
                                         uint8_t len)
{
    uint8_t ok = 1;

    CS_LOW();
    spi_transfer_bounded((uint8_t)(reg | 0x80), SX127X_SPI_TIMEOUT, &ok);

    for(uint8_t i = 0; ok && i < len; i++)
        spi_transfer_bounded(buf[i], SX127X_SPI_TIMEOUT, &ok);

    CS_HIGH();
    return ok;
}

static uint8_t sx127x_read_reg_debug(uint8_t reg, uint8_t *value)
{
    uint8_t ok = 1;

    CS_LOW();
    (void)spi_transfer_bounded((uint8_t)(reg & 0x7F),
                               SX127X_SPI_TIMEOUT, &ok);
    if(ok)
        *value = spi_transfer_bounded(0x00, SX127X_SPI_TIMEOUT, &ok);
    CS_HIGH();

    return ok;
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

    // El nodo remoto deshabilita periféricos con PRR al arrancar; habilitar SPI.
    sx127x_spi_configure();

    // NSS alto antes de habilitar la salida para evitar seleccionar el radio.
    SX127X_CS_PORT |= (uint8_t)(1 << SX127X_CS_BIT);
    SX127X_CS_DDR |= (uint8_t)(1 << SX127X_CS_BIT);

    SX127X_RST_DDR |= (uint8_t)(1 << SX127X_RST_BIT);               
    SX127X_RST_PORT &= (uint8_t)~(1 << SX127X_RST_BIT);         

    // DIO0 es entrada; desactivar pull-up para que lo controle el modulo.
    SX127X_DIO0_DDR &= (uint8_t)~(1 << SX127X_DIO0_BIT);
    SX127X_DIO0_PORT &= (uint8_t)~(1 << SX127X_DIO0_BIT);

    // Mantener la configuración forzada: spi_init() se sobrescribe por un
    // segundo consumidor del periférico en algunas revisiones del firmware.
    sx127x_spi_configure();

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
    uint8_t irq_flags = 0;

    sx127x_send_error = SX127X_SEND_ERR_NONE;
    if(!sx127x_rf_enabled || len > SX127X_MAX_PAYLOAD)
    {
        sx127x_send_error = SX127X_SEND_ERR_SPI;
        return 0;
    }

    if(!sx127x_write_reg_bounded(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_STDBY)) ||
       !sx127x_write_reg_bounded(REG_FIFO_ADDR_PTR, 0x00) ||
       !sx127x_write_reg_bounded(REG_PAYLOAD_LENGTH, len) ||
       !sx127x_write_burst_bounded(REG_FIFO, data, len) ||
       !sx127x_write_reg_bounded(REG_DIO_MAPPING1, 0x40) ||
       !sx127x_write_reg_bounded(REG_IRQ_FLAGS, 0xFF) ||
       !sx127x_write_reg_bounded(REG_OP_MODE, (uint8_t)(MODE_LORA | MODE_TX)))
    {
        sx127x_send_error = SX127X_SEND_ERR_SPI;
        return 0;
    }

    for(uint16_t timeout = 0; timeout < 3000; timeout++)
    {
        if(!sx127x_read_reg_bounded(REG_IRQ_FLAGS, &irq_flags))
        {
            sx127x_send_error = SX127X_SEND_ERR_SPI;
            return 0;
        }

        if(irq_flags & IRQ_TX_DONE)
        {
            sx127x_write_reg(REG_IRQ_FLAGS, 0xFF);
            sx127x_set_rx();
            return 1;
        }

        _delay_ms(1);
    }

    sx127x_send_error = SX127X_SEND_ERR_TXDONE;
    return 0;
}

uint8_t sx127x_get_send_error(void)
{
    return sx127x_send_error;
}

uint8_t sx127x_debug_spi_probe(uint8_t *spcr, uint8_t *spsr,
                               uint8_t *ddrb, uint8_t *portb,
                               uint8_t *version)
{
    uint8_t ok;

    sx127x_spi_configure();
    *spcr = SPCR;
    *spsr = SPSR;
    *ddrb = DDRB;
    *portb = PORTB;
    ok = sx127x_read_reg_debug(REG_VERSION, version);
    return ok;
}

void sx127x_debug_spi_clock_test(void)
{
    uint8_t ok = 1;

    sx127x_spi_configure();
    CS_HIGH();
    spi_transfer_bounded(0x55, SX127X_SPI_TIMEOUT, &ok);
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
