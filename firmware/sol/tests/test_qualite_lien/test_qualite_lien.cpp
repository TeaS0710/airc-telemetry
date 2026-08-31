/* ===========================================================================
 *  AI_RC — banc de la qualite du lien radio (qualite_lien.cpp)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.7, lot S1 — priorite 3.
 *  CDC EF-309 (RSSI/SNR/pertes par paquet), EF-310 (silence radio),
 *  EF-255 (un endormissement ANNONCE ne leve PAS l'alerte de silence).
 *
 *  ⚠️ CE QUE CE BANC VERIFIE EN PRIORITE, litteralement demande par
 *  inventaire.md : « EF-310 : un endormissement ANNONCE ne doit PAS lever
 *  d'alerte de silence radio. » — section 3 ci-dessous.
 *
 *  COMPILATION :
 *    cd firmware/sol && ../../.venv-pio/bin/pio test -e native -f test_qualite_lien
 *  ========================================================================= */

#include "qualite_lien.h"

#include <cstdio>
#include <cstring>

static unsigned g_verifs = 0;
static unsigned g_echecs = 0;

static void verifier(bool condition, const char *libelle)
{
    g_verifs++;
    if (!condition) {
        g_echecs++;
        printf("  ECHEC : %s\n", libelle);
    }
}

static void verifier_egal(unsigned long obtenu, unsigned long attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %lu, obtenu %lu\n", libelle, attendu, obtenu);
    }
}

int main()
{
    printf("=== banc de qualite de lien (qualite_lien.cpp) ===\n");

    /* -----------------------------------------------------------------
     *  1. FENETRE GLISSANTE DE SEQUENCE — trous, doublons, sauts ignores
     * ----------------------------------------------------------------- */
    printf("\n1. suivi de sequence : pertes, doublons, sauts hors fenetre\n");
    {
        AircSuiviLien s;
        airc_suivi_init(&s);

        verifier_egal(airc_suivi_note_trame(&s, 100, 50), 0,
                      "premiere trame -> aucune perte deduite (pas de reference)");
        verifier(s.sequence_connue, "sequence_connue devient vrai apres la premiere trame");

        verifier_egal(airc_suivi_note_trame(&s, 101, 50), 0,
                      "sequence consecutive -> 0 perte");
        verifier_egal(s.cumul_pertes_sequence, 0, "cumul_pertes_sequence reste a 0");

        verifier_egal(airc_suivi_note_trame(&s, 105, 50), 3,
                      "saut de 101 a 105 -> 3 trames manquantes (102,103,104)");
        verifier_egal(s.cumul_pertes_sequence, 3, "cumul_pertes_sequence cumule les pertes");

        verifier_egal(airc_suivi_note_trame(&s, 105, 50), 0,
                      "meme numero rejoue -> 0 perte");
        verifier_egal(s.cumul_doublons_sequence, 1, "un doublon est compte, pas une perte");

        verifier_egal(airc_suivi_note_trame(&s, 200, 50), 0,
                      "saut > saut_max -> AUCUNE perte deduite (resynchro, pas une hecatombe)");
        verifier_egal(s.cumul_sauts_ignores, 1, "le saut hors fenetre est compte a part");
        verifier_egal(s.cumul_pertes_sequence, 3,
                      "le saut ignore n'a PAS gonfle le cumul de pertes");

        verifier_egal(s.cumul_trames, 5, "cumul_trames compte CHAQUE trame notee, sans exception");
    }
    {
        /* Le compteur de sequence boucle sur 16 bits : la difference doit se
           faire PAR le bouclage du compteur, pas par une comparaison signee
           naive qui verrait un saut enorme. */
        AircSuiviLien s;
        airc_suivi_init(&s);
        (void)airc_suivi_note_trame(&s, 65534, 50);
        const uint16_t manquantes = airc_suivi_note_trame(&s, 2, 50);
        /* 65534 -> 2 : saut = (2 - 65534) mod 2^16 = 4. 3 manquantes. */
        verifier_egal(manquantes, 3, "bouclage 16 bits : 65534 -> 2 vaut un saut de 4, pas un rejet");
    }
    {
        /* saut_max == 0 (config extreme) : tout saut non nul est ignore. */
        AircSuiviLien s;
        airc_suivi_init(&s);
        (void)airc_suivi_note_trame(&s, 10, 0);
        verifier_egal(airc_suivi_note_trame(&s, 12, 0), 0, "saut_max=0 : le moindre saut est ignore");
        verifier_egal(s.cumul_sauts_ignores, 1, "saut_max=0 : compte comme saut ignore");
    }
    {
        /* argument NULL : ne doit pas planter. */
        verifier_egal(airc_suivi_note_trame(nullptr, 1, 50), 0, "suivi NULL : ne plante pas, rend 0");
    }

    /* -----------------------------------------------------------------
     *  2. PAQUETS MUETS — lien present, rien d'exploitable dedans
     * ----------------------------------------------------------------- */
    printf("\n2. paquets muets (nb_trames == 0) : lien present, rien exploite\n");
    {
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 1000000, 0);   /* muet */
        verifier_egal(s.cumul_paquets, 1, "un paquet muet compte quand meme comme un paquet");
        verifier_egal(s.cumul_paquets_muets, 1, "et il est distingue par son propre compteur");
        verifier(!s.paquet_recu,
                "⚠️ un paquet MUET ne fait PAS avancer l'horloge de silence : bruit != lien");

        airc_suivi_note_paquet(&s, 2000000, 3);   /* exploitable */
        verifier(s.paquet_recu, "un paquet EXPLOITABLE fait avancer l'horloge de silence");
        verifier_egal(s.t_dernier_paquet_us, 2000000, "t_dernier_paquet_us suit le paquet exploitable");
    }

    /* -----------------------------------------------------------------
     *  3. ⚠️ EF-310 vs EF-255 — LE CAS EXIGE PAR inventaire.md
     *     Un endormissement ANNONCE ne doit JAMAIS lever d'alerte de
     *     silence radio, meme apres un silence tres long.
     * ----------------------------------------------------------------- */
    printf("\n3. EF-310 vs EF-255 : endormissement annonce n'alerte JAMAIS le silence\n");
    {
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 1000000, 1);        /* premier paquet, t = 1 s */
        airc_suivi_note_endormissement(&s);             /* le vehicule PREVIENT */

        verifier(s.endormissement_annonce, "l'annonce est bien enregistree");
        verifier_egal(s.cumul_endormissements, 1, "l'annonce est comptee (ENF-306)");

        /* Un silence de DIX MINUTES apres l'annonce — sans elle, ce serait
           une alerte hurlante. Avec elle, rien. */
        uint32_t silence_ms = 0xFFFFFFFFu;
        const bool alerte = airc_suivi_maj_silence(&s, 1000000ull + 600000000ull /* +600 s */,
                                                    2000, &silence_ms);
        verifier(!alerte,
                "⚠️ EF-310/EF-255 : 600 s de silence APRES une annonce -> AUCUNE alerte");
        verifier(silence_ms > 590000u,
                "le temps ecoule est quand meme rapporte — l'annonce masque l'ALERTE, pas la mesure");
    }
    {
        /* Meme scenario, SANS annonce prealable : l'alerte DOIT se lever.
           Sert de temoin — sans lui, le test ci-dessus pourrait passer pour
           une mauvaise raison (ex. maj_silence cassee et rendant toujours
           faux). */
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 1000000, 1);
        uint32_t silence_ms = 0;
        const bool alerte = airc_suivi_maj_silence(&s, 1000000ull + 5000000ull /* +5 s */,
                                                    2000, &silence_ms);
        verifier(alerte, "TEMOIN : sans annonce, un silence > seuil leve bien l'alerte");
        verifier_egal(silence_ms, 5000, "silence_ms rapporte les 5000 ms exacts");
    }
    {
        /* Une trame VALIDE recue APRES l'annonce doit lever la suspension —
           « elle ne survit pas a une preuve de vie » (qualite_lien.h). */
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 1000000, 1);
        airc_suivi_note_endormissement(&s);
        verifier(s.endormissement_annonce, "annonce active");
        airc_suivi_note_paquet(&s, 2000000, 1);   /* preuve de vie : nb_trames > 0 */
        verifier(!s.endormissement_annonce,
                "une trame valide recue efface l'annonce : le vehicule est revenu");
    }
    {
        /* Un paquet MUET (nb_trames == 0) reçu apres l'annonce ne doit PAS
           lever la suspension : du bruit n'est pas une preuve de vie. */
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 1000000, 1);
        airc_suivi_note_endormissement(&s);
        airc_suivi_note_paquet(&s, 2000000, 0);   /* muet */
        verifier(s.endormissement_annonce,
                "un paquet MUET ne prouve pas le reveil : l'annonce reste active");
    }

    /* -----------------------------------------------------------------
     *  4. DETECTION DE SILENCE — hors endormissement
     * ----------------------------------------------------------------- */
    printf("\n4. detection de silence (sans endormissement)\n");
    {
        /* Avant le tout premier paquet : « jamais rien recu » n'est pas
           « le lien est tombe ». */
        AircSuiviLien s;
        airc_suivi_init(&s);
        uint32_t silence_ms = 999;
        const bool alerte = airc_suivi_maj_silence(&s, 5000000ull, 2000, &silence_ms);
        verifier(!alerte, "avant le premier paquet : pas d'alerte de silence");
        verifier_egal(silence_ms, 0, "avant le premier paquet : silence_ms rendu a 0");
    }
    {
        /* Pile au seuil : PAS encore une alerte (comparaison stricte >). */
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 0, 1);
        uint32_t silence_ms = 0;
        const bool alerte = airc_suivi_maj_silence(&s, 2000ull * 1000ull, 2000, &silence_ms);
        verifier(!alerte, "silence == seuil pile : pas encore une alerte (comparaison stricte)");
    }
    {
        /* Un pas au-dela : l'alerte se leve, et n'est comptee QU'UNE FOIS
           par episode (ENF-306 : rien ne doit gonfler artificiellement). */
        AircSuiviLien s;
        airc_suivi_init(&s);
        airc_suivi_note_paquet(&s, 0, 1);
        uint32_t silence_ms = 0;
        verifier(airc_suivi_maj_silence(&s, 2001ull * 1000ull, 2000, &silence_ms),
                "silence > seuil : l'alerte se leve");
        verifier_egal(s.cumul_silences, 1, "premier franchissement : compte 1 episode");
        verifier(airc_suivi_maj_silence(&s, 3000ull * 1000ull, 2000, &silence_ms),
                "l'alerte reste levee tant que le silence continue");
        verifier_egal(s.cumul_silences, 1,
                      "⚠️ le MEME episode ne se recompte pas a chaque appel");

        /* Une trame revient : l'episode se termine. Un nouveau silence
           ulterieur doit re-declencher un NOUVEL episode compte. */
        airc_suivi_note_paquet(&s, 3000000, 1);
        verifier(!s.silence_en_cours, "une trame recue termine l'episode de silence");
        verifier(airc_suivi_maj_silence(&s, 3000000ull + 2001000ull, 2000, &silence_ms),
                "un nouveau silence apres une trame revenue leve de nouveau l'alerte");
        verifier_egal(s.cumul_silences, 2, "le nouvel episode est compte separement");
    }
    {
        /* argument NULL : ne doit pas planter. */
        verifier(!airc_suivi_maj_silence(nullptr, 0, 2000, nullptr),
                "suivi NULL : ne plante pas, rend faux");
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
