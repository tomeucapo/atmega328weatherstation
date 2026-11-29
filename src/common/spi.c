#include <avr/io.h>
#include "spi.h"

// ======================================================
// SPI maestro. Los pines PB3/PB4/PB5 son tambien los del ISP:
// al programar, el SX127x debe tener CS en alto (pull-up externo
// recomendado) para no cargar el bus.
// SPI modo 0, MSB primero. Con F_CPU=8 MHz y SPR0=1: SCK=F_CPU/16=500 kHz.
// ======================================================

void spi_init(void)
{
    DDRB |= (1 << DDB3) | (1 << DDB5);  // MOSI y SCK como salida
    DDRB &= ~(1 << DDB4);               // MISO como entrada

    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
    SPSR &= (uint8_t)~(1 << SPI2X);     // SCK = F_CPU/16 = 500 kHz a 8 MHz.
}

uint8_t spi_transfer(uint8_t data)
{
    SPDR = data;

    while(!(SPSR & (1 << SPIF)))
        ;

    return SPDR;
}

uint8_t spi_transfer_bounded(uint8_t data, uint16_t timeout, uint8_t *ok)
{
    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
    SPSR &= (uint8_t)~(1 << SPI2X);
    SPCR |= (1 << SPE) | (1 << MSTR);
    SPDR = data;

    while(!(SPSR & (1 << SPIF)) && timeout)
        timeout--;

    if(!(SPSR & (1 << SPIF)))
    {
        *ok = 0;
        return 0xFF;
    }

    *ok = 1;
    return SPDR;
}
