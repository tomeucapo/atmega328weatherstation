#ifndef LORA_H
#define LORA_H

#include <stdint.h>
#include "lora_proto.h"

typedef struct {
    float temp;
    float hum;
    float press;
    uint32_t last;
    uint16_t seq;
    uint16_t battery_mv;
    uint8_t ok;
} lora_remote_data_t;

extern uint8_t lora_present;
extern uint16_t lora_bad;

void lora_init(void);
void lora_probe(void);
void lora_show_config(void);
void lora_task(void);
const lora_remote_data_t *lora_get_node(uint8_t index);
void lora_print_ext_status(uint8_t index, uint8_t numbered);

#endif
