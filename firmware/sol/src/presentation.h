/* ===========================================================================
 *  AI_RC — mise en forme de l'affichage local (CDC EF-503)
 *
 *  « La station DOIT afficher localement au minimum : vitesse, etat systeme,
 *    alerte active, RSSI — pour permettre un essai SANS PC. »
 *
 *  Ce module produit du TEXTE, pas des pixels : il ne connait ni U8g2 ni
 *  Arduino, et se teste sur PC. C'est voulu — la partie qui peut mentir,
 *  c'est la mise en forme des nombres, pas le trace des caracteres.
 *
 *  ---------------------------------------------------------------------------
 *  LES TROIS REGLES DE CET ECRAN
 *  ---------------------------------------------------------------------------
 *  1. Une valeur jamais recue s'affiche « --- », jamais 0. Zero kilometre/heure
 *     est une mesure ; l'absence de mesure n'en est pas une.
 *  2. Une valeur PERIMEE s'affiche barree de son age. Au-dela de
 *     AIRC_SOL_AGE_MAX_VALEUR_MS, la vitesse redevient « --- » : a 300 km/h,
 *     deux secondes valent 167 metres, et un chiffre fige a l'ecran serait lu
 *     comme un chiffre courant.
 *  3. Un etat systeme s'affiche par son CODE NUMERIQUE. Le protocole gele ne
 *     definit aucune correspondance code -> nom d'etat : ecrire « ARME » en
 *     face d'un code dont la signification est supposee serait exactement le
 *     defaut que ce projet combat.
 *  ========================================================================= */

#ifndef AIRC_SOL_PRESENTATION_H
#define AIRC_SOL_PRESENTATION_H

#include <stdint.h>
#include <stdbool.h>

#include "etat_partage.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Ecran de 128 x 64 pixels — plan ECRAN.md, trois zones a position FIXE :
 *
 *   zone HAUTE   (y  0-19) : case GRANDE  — police 10x20, 12 colonnes.
 *                            Nominal : la vitesse. En cascade (§ci-dessous) :
 *                            ligne 1 de l'etat qui a pris la priorite.
 *   zone HAUTE-2 (y 20-32) : case MOYENNE — police 7x13, 18 colonnes.
 *                            Nominal : "LIEN" (+ barre graphique, tracee par
 *                            affichage_oled.cpp) et "E<code>" (etat_txt).
 *                            En cascade : ligne 2 de l'etat prioritaire,
 *                            pleine largeur.
 *   zone BASSE   (y 33-63) : 3 x case PETITE — police 6x10, 21 colonnes.
 *                            INCHANGEE quel que soit l'etat de la zone
 *                            haute : RSSI/SNR exacts, mode+compteurs P/L/X,
 *                            numero de sequence. Le detail pour qui verifie,
 *                            pas pour le coup d'oeil.
 *
 * ⚠️ CASCADE DE PRIORITE DE LA ZONE HAUTE (ECRAN.md §2.1) : quand une
 *    condition d'alerte/decision est vraie, elle REMPLACE ENTIEREMENT les
 *    deux lignes de la zone haute (vitesse ET LIEN ET ETAT disparaissent
 *    ensemble) — c'est le prix de « inratable ». `ligne[0]` et `ligne[1]`
 *    portent alors le texte de la cascade au lieu de leur contenu nominal ;
 *    `cascade_actif` le signale a affichage_oled.cpp, qui doit alors ignorer
 *    `etat_txt` et la barre de LIEN (aucun sens dans ce mode). La zone
 *    basse, elle, ne change JAMAIS de role.
 *
 * ⚠️ LE TAMPON EST PLUS LARGE QUE L'ECRAN, ET C'EST VOULU. Les valeurs sont
 *    bornees a l'affichage de sorte que le pire cas REALISTE tienne dans la
 *    largeur de sa case ; le tampon garde de la marge pour que le FORMATAGE
 *    ne tronque jamais de lui-meme. Un texte qui deborderait serait coupe au
 *    bord de l'ecran — visible — au lieu d'etre ampute en silence par
 *    `snprintf`, ce qui pourrait transformer « 1234 » en « 123 ». Chaque
 *    format de chaque ligne est accompagne, dans presentation.cpp, du calcul
 *    de sa largeur MAXIMALE realiste : c'est ce calcul qui a manque au
 *    premier jet et qui produisait des troncatures silencieuses (audit
 *    ECRAN.md — ligne mode+compteurs a 25 caracteres pour 21 disponibles,
 *    unite de duree perdue sur la ligne d'evenement). Une donnee dont la
 *    plage n'est pas garantie par le protocole (gravite d'evenement,
 *    compteurs, coordonnees) est desormais BORNEE A L'AFFICHAGE, exactement
 *    comme RSSI/SNR l'etaient deja — jamais dans la valeur relayee au PC
 *    (ENF-301). */
#define AIRC_ECRAN_NB_LIGNES   5
#define AIRC_ECRAN_COLONNES    21   /* colonnes des 3 PETITES (128 px / 6 px) */
#define AIRC_ECRAN_LARGEUR     40   /* taille du tampon, terminateur compris */

typedef struct {
    /* ligne[0] : case GRANDE (10x20)  — vitesse en nominal, ou ligne 1 de
     *            cascade si `cascade_actif`.
     * ligne[1] : case MOYENNE (7x13)  — texte "LIEN"/"SOMMEIL"/"SIL. Xs" en
     *            nominal (l'"E<code>" d'etat est un CHAMP SEPARE, ci-dessous
     *            : sa position x est un choix de pixels, pas de texte), ou
     *            ligne 2 de cascade PLEINE LARGEUR si `cascade_actif`.
     * ligne[2..4] : les 3 PETITES (6x10), toujours les memes quel que soit
     *            l'etat de la zone haute : RSSI/SNR, mode+compteurs, SEQ. */
    char ligne[AIRC_ECRAN_NB_LIGNES][AIRC_ECRAN_LARGEUR];

    /* --- zone haute : cascade vs nominal, et mise en forme graphique --- */

    /* Vrai si la zone haute affiche un des 6 niveaux de la cascade (ECRAN.md
     * §2.1) plutot que le rendu nominal vitesse+LIEN+ETAT. */
    bool    cascade_actif;

    /* Vrai si la zone haute (les DEUX lignes) doit etre tracee en video
     * inversee. Vrai pour tous les niveaux de cascade (1 a 6), faux en
     * nominal. Calcule ici, applique par affichage_oled.cpp — meme
     * separation composer/pousser-les-pixels qu'ailleurs. */
    bool    video_inversee;

    /* Vrai UNIQUEMENT durant la phase "eteinte" du clignotement de l'alerte
     * de gravite 3 (WARNING) — la seule chose qui clignote sur cet ecran
     * (contrat : un clignotement qui crie sans raison est ignore pour
     * toujours). Quand vrai, affichage_oled.cpp ne trace RIEN de la zone
     * haute — ni texte ni video inversee — le temps de cette image. Calcule
     * a partir de `t_us`, donc reproductible/testable, jamais d'etat statique
     * dans ce module. Toujours faux hors de ce cas precis. */
    bool    eteint_actuel;

    /* Code d'etat, deja mis en forme ("E12" ou "E--" — jamais un nom, regle
     * 3), a tracer par affichage_oled.cpp a sa position fixe x=90 de la case
     * MOYENNE. Ignore si `cascade_actif`. */
    char    etat_txt[8];

    /* Barre de qualite de LIEN, 5 segments (ECRAN.md §4). `afficher_barre`
     * est faux pour SOMMEIL et SILENCE — ces deux etats n'ont pas de
     * "qualite" a montrer, tracer une barre serait une valeur inventee.
     * Sinon vrai, avec `barre_niveau` = 0 (tous les segments creux, si le
     * RSSI n'est pas connu) a 5 (tous pleins). Ignore si `cascade_actif`. */
    bool    afficher_barre;
    uint8_t barre_niveau;
} AircEcranTexte;

/* Compose les cinq lignes a partir de l'etat et de la date courante.
 * `t_us` est la base de temps de la station (microsecondes depuis le
 * demarrage), la meme que celle des horodatages de `AircInstantane`. */
void airc_presentation_composer(const AircInstantane *etat, uint64_t t_us,
                                AircEcranTexte *sortie);

/* ---------------------------------------------------------------------------
 *  Conversions — publiques parce qu'elles sont utilisees par la tache de
 *  reception au moment de ranger la vitesse, et parce qu'elles se testent.
 * ------------------------------------------------------------------------- */

/* Racine carree entiere exacte (partie entiere). Aucun flottant : le resultat
 * doit etre reproductible a l'octet pres entre la carte et le PC. */
uint32_t airc_isqrt64(uint64_t v);

/* Norme HORIZONTALE de la vitesse GNSS, en mm/s.
 *
 * ⚠️ POURQUOI PAS LA NORME 3D. `AircGnss` porte aussi `vitesse_bas_mms`. En
 *    l'incluant, un saut de 3 m/s ajouterait ~11 km/h a l'affichage : un
 *    chiffre plus grand, plausible, et faux pour ce qu'un pilote lit sur cet
 *    ecran, c'est-a-dire la vitesse sol. La composante verticale reste
 *    integralement dans la trame relayee au PC, qui l'exploite (ENF-301 :
 *    rien n'est perdu, seule la PRESENTATION choisit). */
int32_t airc_vitesse_horizontale_mms(int32_t nord_mms, int32_t est_mms);

/* Conversion en dixiemes de km/h. 1 mm/s = 0,0036 km/h, donc
 * kmh_x10 = mm/s x 36 / 1000. Calcul en 64 bits : a 100 m/s, mm/s x 36 vaut
 * 3,6e6 — ca tiendrait en 32 bits, mais l'entree n'est pas bornee et une
 * trame corrompue ayant passe le CRC ne doit pas produire de debordement. */
int32_t airc_mms_vers_kmh_x10(int32_t mms);

/* Nom court d'un evenement (AircTypeEvenement). Rend "EVT?" si le type n'est
 * pas connu de ce firmware — jamais un nom plausible. */
const char *airc_nom_evenement(uint8_t type);

/* Nom court d'un mode radio. Rend "MODE?" si le mode est hors des trois
 * definis par EF-302. */
const char *airc_nom_mode_radio(uint8_t mode);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_PRESENTATION_H */
