#include "scheduler.h"
#include <stddef.h>
#include <util/atomic.h>

// ======================================================
// SCHEDULER COOPERATIVO
// sched_tick() lo invoca la ISR de TIMER0 (1 ms). El bucle
// principal llama a sched_manage() para ejecutar cada tarea
// cuando le toca. Las tareas se ejecutan hasta que terminan:
// ninguna debe bloquearse indefinidamente.
// ======================================================

static volatile uint32_t tick_count = 0;
static volatile uint8_t tick_pending = 0;

void sched_tick(void)
{
    tick_count++;
    tick_pending = 1;
}

uint32_t sched_get_tick(void)
{
    uint32_t now;

    // tick_count es de 32 bits y la ISR lo incrementa: una lectura
    // normal puede partirse entre bytes y dar un valor corrupto.
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        now = tick_count;
    }

    return now;
}

uint32_t sched_get_tick_isr(void)
{
    return tick_count;
}

void sched_init(const sched_task_t *task_list, uint32_t *next_run, uint8_t count)
{
    uint8_t i;
    uint32_t now = sched_get_tick();

    for(i = 0; i < count; i++)
    {
        uint16_t phase = pgm_read_word(&task_list[i].phase);
        uint16_t interval = pgm_read_word(&task_list[i].interval);
        next_run[i] = now + phase + interval;
    }
}

void sched_manage_tasks(const sched_task_t *task_list, uint32_t *next_run, uint8_t count)
{
    uint8_t i;
    uint32_t now;

    // Evita deshabilitar interrupciones (ATOMIC_BLOCK) y barrer la tabla
    // miles de veces dentro del mismo milisegundo si el tick no ha cambiado.
    if(!tick_pending)
        return;

    tick_pending = 0;
    now = sched_get_tick();

    for(i = 0; i < count; i++)
    {
        // Si la tarea llega tarde, se re-programa desde ahora:
        // no se acumulan ejecuciones perdidas.
        if((int32_t)(now - next_run[i]) >= 0)
        {
            uint16_t interval = pgm_read_word(&task_list[i].interval);
            void (*fn)(void) = (void (*)(void))pgm_read_word(&task_list[i].fn);
            next_run[i] = now + interval;
            fn();
            now = sched_get_tick();
        }
    }
}