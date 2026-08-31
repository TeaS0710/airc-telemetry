/* Faux <esp_heap_caps.h> pour banc natif — `tampon.cpp` alloue sa memoire par
 * heap_caps_malloc(MALLOC_CAP_SPIRAM). Sur PC il n'y a pas de PSRAM ; on rend
 * de la memoire ordinaire.
 * ⚠️ Ceci ne vaut QUE pour un banc : sur la carte, un repli sur la DRAM
 * interne donnerait un tampon vingt fois trop petit et perdrait le debut de
 * chaque run. C'est pourquoi tampon.cpp n'a aucun repli, et pourquoi ce
 * fichier n'est jamais compile pour la cible. */
#ifndef AIRC_FAUX_ESP_HEAP_CAPS_H
#define AIRC_FAUX_ESP_HEAP_CAPS_H

#include <stdlib.h>

#define MALLOC_CAP_8BIT   (1u << 2)
#define MALLOC_CAP_SPIRAM (1u << 10)

static inline void* heap_caps_malloc(size_t taille, unsigned capacites)
{
    (void)capacites;
    return malloc(taille);
}

static inline void heap_caps_free(void* p) { free(p); }

#endif
