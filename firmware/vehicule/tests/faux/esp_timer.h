/* Faux <esp_timer.h> pour banc natif — horloge monotone de banc.
 * `journal.cpp` s'en sert pour MESURER la duree d'une ecriture SD ; sur PC la
 * valeur n'a pas de sens physique, seule compte l'existence d'une horloge
 * monotone qui n'invente pas de duree negative. */
#ifndef AIRC_FAUX_ESP_TIMER_H
#define AIRC_FAUX_ESP_TIMER_H

#include <stdint.h>
#include <time.h>

static inline int64_t esp_timer_get_time(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000 + (int64_t)(t.tv_nsec / 1000);
}

#endif /* AIRC_FAUX_ESP_TIMER_H */
