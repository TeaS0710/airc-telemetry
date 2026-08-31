/* Faux <freertos/task.h> pour banc natif.
 * ⚠️ `xPortGetCoreID()` rend 0 : le banc se declare donc sur le COEUR 0, le
 * seul ou CDC ENF-102 autorise une ecriture SD. Un banc qui rendrait 1 ferait
 * refuser toute ecriture avec APPEL_HORS_COEUR_0 et prouverait autre chose que
 * ce qu'il croit prouver. La valeur est ici, visible, et non enfouie. */
#ifndef AIRC_FAUX_TASK_H
#define AIRC_FAUX_TASK_H

static inline int xPortGetCoreID(void) { return 0; }

#endif
