#ifndef LORA_REMOTE_SX127X_PINS_H
#define LORA_REMOTE_SX127X_PINS_H

// Mapeo del SX127x en la placa remota LoRa.
#define SX127X_CS_DDR     DDRD
#define SX127X_CS_PORT    PORTD
#define SX127X_CS_BIT     PD2

#define SX127X_RST_DDR    DDRD
#define SX127X_RST_PORT   PORTD
#define SX127X_RST_BIT    PD3

#define SX127X_DIO0_DDR   DDRD
#define SX127X_DIO0_PORT  PORTD
#define SX127X_DIO0_PIN   PIND
#define SX127X_DIO0_BIT   PD4

#endif
