#include "ecran_bord.h"

#include <cstdarg>
#include <cstdint>
#include <cstdio>

namespace airc {

void ecran_champ(char* dest, size_t taille, const char* format, ...)
{
    if (dest == NULL || taille == 0u) { return; }

    va_list args;
    va_start(args, format);
    const int voulu = vsnprintf(dest, taille, format, args);
    va_end(args);

    /* ⚠️ `vsnprintf` rend, PAR DEFINITION POSIX, la longueur QU'AURAIT EUE la
     * chaine SANS la troncature — jamais un `strlen()` relu apres coup, qui
     * ne peut pas distinguer une coupe d'une chaine qui tombait juste sur la
     * derniere case. C'est ce retour, et rien d'autre, qui revele la coupe. */
    if (voulu >= (int)taille && taille >= 2u) {
        dest[taille - 2u] = '>';   /* le dernier caractere visible le dit */
    }
}

const char* compteur_court(unsigned* affiche, unsigned long valeur)
{
    if (affiche == NULL) { return ""; }
    if (valeur > 999ul) { *affiche = 999u; return "+"; }
    *affiche = (unsigned)valeur;
    return "";
}

void construire_ecran_stand(
    const EcranStandEntrees& e,
    char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u])
{
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) { lignes[i][0] = '\0'; }

    ecran_champ(lignes[0], AUTOTEST_OLED_COLONNES + 1u, "AI_RC %s",
                (e.nom_etat != NULL) ? e.nom_etat : "?");

    /* ⚠️ SIX LIGNES DISPONIBLES, PAS HUIT (AUTOTEST_OLED_LIGNES). Les
       grandeurs sont donc appariees par affinite de lecture : ce qu'on
       regarde ensemble tient sur la meme ligne. */
    ecran_champ(lignes[1], AUTOTEST_OLED_COLONNES + 1u, "v=%ld km/h fix=%u/%u",
                e.vitesse_kmh, e.type_fix, e.nb_satellites);

    if (e.energie_valide) {
        ecran_champ(lignes[2], AUTOTEST_OLED_COLONNES + 1u, "bat %umV %u%%",
                    e.tension_mv, e.charge_pct);
    } else {
        /* ⚠️ Aucun pourcentage invente : le motif est affiche a la place —
           et desormais MARQUE s'il ne tient pas (voir ecran_champ). */
        ecran_champ(lignes[2], AUTOTEST_OLED_COLONNES + 1u, "bat %umV ?%s",
                    e.tension_mv,
                    (e.motif_energie != NULL) ? e.motif_energie : "");
    }

    ecran_champ(lignes[3], AUTOTEST_OLED_COLONNES + 1u, "sd %s tampon %u%%",
                (e.etat_sd != NULL) ? e.etat_sd : "?", e.tampon_pct);

    if (e.blocage_actif) {
        ecran_champ(lignes[4], AUTOTEST_OLED_COLONNES + 1u, "%s %s",
                    (e.code_blocage != NULL) ? e.code_blocage : "",
                    (e.libelle_blocage != NULL) ? e.libelle_blocage : "");
    } else if (e.refus_actif) {
        ecran_champ(lignes[4], AUTOTEST_OLED_COLONNES + 1u, "%s",
                    (e.nom_refus != NULL) ? e.nom_refus : "");
    }

    /* --- ligne radio — defauts D2 et D15 ---------------------------------
     * Les compteurs sont ecretes a 999 avec un « + » explicite : tronquer
     * silencieusement « 1234 » en « 123 » sur l'ecran serait exactement le
     * genre de faux que ce projet combat. */
    unsigned evt = 0u, rej = 0u;
    const char* evt_ecrete = compteur_court(&evt, e.radio_evenements);
    if (e.radio_connue) {
        const char* rej_ecrete = compteur_court(&rej, e.radio_rejets);
        /* Une occupation ne peut pas depasser 100 % : c'est une duree
           rapportee a la meme duree. La borne n'est donc pas un filtre sur
           une mesure, c'est une garde de mise en forme — appliquee ici en
           plus de l'appelant, en defense en profondeur. */
        unsigned pct = e.radio_occupation_pct;
        if (pct > 100u) { pct = 100u; }
        ecran_champ(lignes[5], AUTOTEST_OLED_COLONNES + 1u,
                    "rf %u%% rj%u%s ev%u%s", pct, rej, rej_ecrete, evt, evt_ecrete);
    } else {
        /* Aucun instantane publie : on ne fabrique pas un 0 %. */
        ecran_champ(lignes[5], AUTOTEST_OLED_COLONNES + 1u,
                    "rf --%% ev%u%s", evt, evt_ecrete);
    }
}

void construire_ecran_blocage(
    const char* code, const char* libelle,
    char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u])
{
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) { lignes[i][0] = '\0'; }

    ecran_champ(lignes[0], AUTOTEST_OLED_COLONNES + 1u, "ARMEMENT REFUSE");
    ecran_champ(lignes[1], AUTOTEST_OLED_COLONNES + 1u, "%s",
                (code != NULL) ? code : "");
    ecran_champ(lignes[2], AUTOTEST_OLED_COLONNES + 1u, "%s",
                (libelle != NULL) ? libelle : "");
    ecran_champ(lignes[3], AUTOTEST_OLED_COLONNES + 1u, "corriger au stand");
}

} /* namespace airc */
