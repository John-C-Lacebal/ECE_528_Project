/**
 * @file Telemetry.c
 *
 * @brief Ring buffer between the control ISR (producer) and main loop (consumer).
 *
 * @note Only the ISR writes Head and only the main loop writes Tail, so no locking
 * is needed.
 *
 * @author John Lacebal
 */

#include "../inc/Telemetry.h"

#define TELEMETRY_MASK  (TELEMETRY_SIZE - 1u)

static Telemetry_Sample Buffer[TELEMETRY_SIZE];
static volatile uint32_t Head = 0;      // next slot the ISR writes
static volatile uint32_t Tail = 0;      // next slot the main loop reads
static volatile uint32_t Dropped = 0;

void Telemetry_Clear(void)
{
    // The ISR only moves Head, so moving Tail up to Head is safe
    Tail = Head;
    Dropped = 0;
}

int Telemetry_Push(const Telemetry_Sample *sample)
{
    uint32_t next = (Head + 1u) & TELEMETRY_MASK;

    if (next == Tail)
    {
        Dropped++;
        return 0;
    }

    Buffer[Head] = *sample;
    Head = next;
    return 1;
}

int Telemetry_Pop(Telemetry_Sample *sample)
{
    if (Tail == Head)
    {
        return 0;
    }

    *sample = Buffer[Tail];
    Tail = (Tail + 1u) & TELEMETRY_MASK;
    return 1;
}

uint32_t Telemetry_Dropped(void)
{
    return Dropped;
}
