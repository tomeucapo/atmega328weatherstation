#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>

typedef struct {
    void (*fn)(void);    // funcion de la tarea
    uint16_t interval;   // periodo en ms
    uint16_t phase;      // retardo inicial en ms (escalona las tareas)
} sched_task_t;

#include <avr/pgmspace.h>

// Inicializa la tabla de tareas (almacenada en PROGMEM). El tick y
// el acceso al contador los gestiona el scheduler; sched_tick() debe
// llamarse desde una ISR de 1 ms.
void sched_init(const sched_task_t *tasks, uint32_t *next_run, uint8_t count);

// Incrementa el contador de ticks (llamar desde la ISR de TIMER0).
void sched_tick(void);

// Devuelve el contador de ticks (ms transcurridos).
uint32_t sched_get_tick(void);

// Devuelve el contador de ticks sin bloquear interrupciones (solo desde ISR).
uint32_t sched_get_tick_isr(void);

// Ejecuta las tareas que les toque (llamar desde el bucle principal).
void sched_manage(void);
void sched_manage_tasks(const sched_task_t *tasks, uint32_t *next_run, uint8_t count);

#endif