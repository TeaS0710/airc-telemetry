/* ===========================================================================
 *  AI_RC — construction des ecrans OLED de bord, SANS MATERIEL
 *
 *  ---------------------------------------------------------------------------
 *  POURQUOI CE FICHIER EXISTE — mandat ecran du 6 aout 2026
 *  ---------------------------------------------------------------------------
 *
 *  C'est la TROISIEME fois qu'on touche a cet ecran : « debordement, mal
 *  cadre, display bizarre des infos ». Les deux premiers passages ont corrige
 *  des symptomes (hauteur de ligne, comptage de lignes) directement dans
 *  `principal.cpp`, ou aucun banc natif ne peut les suivre — ce fichier tourne
 *  au milieu de quatre taches FreeRTOS, d'un bus SPI partage et d'un objet
 *  U8g2 lie au materiel. La construction du TEXTE des ecrans n'a, elle,
 *  besoin d'aucun de ces trois : c'est une fonction pure, entrees scalaires,
 *  buffer en sortie. En l'isolant ici, elle devient testable sur PC, comme
 *  `autotest.cpp` l'est deja pour l'ecran d'auto-test.
 *
 *  ⚠️ CE QUE CE FICHIER NE FAIT PAS : il ne lit AUCUN etat global, ne parle a
 *  AUCUN peripherique, n'inclut ni Arduino.h ni U8g2lib.h. `principal.cpp`
 *  rassemble les valeurs (etat courant, vitesse, tension...) et les passe en
 *  parametres ; ce fichier ne fait que les METTRE EN FORME, en respectant la
 *  largeur reelle de l'ecran (`autotest.h`, AUTOTEST_OLED_COLONNES).
 *
 *  ---------------------------------------------------------------------------
 *  LE DEFAUT QUE CE FICHIER FERME : LA TRONCATURE SILENCIEUSE
 *  ---------------------------------------------------------------------------
 *
 *  `snprintf` coupe sans un mot des qu'un texte depasse le tampon. Releve du
 *  6 aout, sur les DEUX ecrans de `principal.cpp`, avec l'ancienne largeur de
 *  21 colonnes :
 *    - `etats_nom(ETAT_REFROIDISSEMENT)` fait a lui seul 15 caracteres ; avec
 *      le prefixe "AI_RC ", la ligne d'etat faisait 22 caracteres pour 21
 *      disponibles — LE NOM DE L'ETAT LUI-MEME etait ampute d'une lettre.
 *    - `etats_nom_motif_energie(ENERGIE_SOC_INITIAL_INCONNU)` rend
 *      « etat de charge initial inconnu » (31 caracteres) : combine au
 *      prefixe « bat NNNNmV ? », le motif etait coupe a la moitie d'un mot.
 *    - `etats_nom_refus(REFUS_HORS_TERRAIN)` rend
 *      « position hors du terrain declare » (33 caracteres) : la SEULE ligne
 *      qui dit pourquoi l'armement est refuse pouvait perdre sa fin.
 *  Ces trois chaines viennent de `etats.{h,cpp}`, un fichier que ce lot ne
 *  detient pas (regle 1) : on ne peut ni les racourcir ni les deplacer ici.
 *  La reponse est donc de ne JAMAIS laisser une coupe illisible : `champ()`
 *  ci-dessous detecte la troncature par la valeur de retour de `vsnprintf`
 *  (qui rend la longueur QU'AURAIT EUE la chaine sans la coupe — jamais par
 *  une relecture de `strlen()`, qui ne peut pas distinguer une coupe d'une
 *  chaine qui tombait juste) et marque le dernier caractere visible par
 *  '>' : on lit alors « ...decl>» et non un mot qui se termine par hasard.
 * ========================================================================= */

#ifndef AIRC_VEHICULE_ECRAN_BORD_H
#define AIRC_VEHICULE_ECRAN_BORD_H

#include <stddef.h>

#include "autotest.h"   /* AUTOTEST_OLED_LIGNES / AUTOTEST_OLED_COLONNES */

namespace airc {

/* ---------------------------------------------------------------------------
 *  Primitive commune — remplit `dest` avec `format`, et MARQUE toute
 *  troncature au lieu de la laisser silencieuse. Utilisee par les deux
 *  ecrans ci-dessous, et testee directement par tests/test_ecran_bord.cpp.
 * ------------------------------------------------------------------------- */
void ecran_champ(char* dest, size_t taille, const char* format, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 3, 4)))
#endif
    ;

/* Ramene un compteur a trois chiffres, et rend le suffixe qui DIT qu'il a ete
 * ecrete : « 999+ » se lit « au moins mille ». Tronquer 1234 en 123 donnerait
 * cent vingt-trois — un chiffre faux presente comme juste. */
const char* compteur_court(unsigned* affiche, unsigned long valeur);

/* ---------------------------------------------------------------------------
 *  Ecran de stand (6 lignes) — voir principal.cpp: afficher_stand()
 * ------------------------------------------------------------------------- */
struct EcranStandEntrees {
    const char* nom_etat;              /* etats_nom()                        */

    long        vitesse_kmh;
    unsigned    type_fix;
    unsigned    nb_satellites;

    bool        energie_valide;
    unsigned    tension_mv;
    unsigned    charge_pct;            /* si energie_valide                  */
    const char* motif_energie;         /* si !energie_valide                 */

    const char* etat_sd;               /* "RUN" / "prete" / "DEFAUT"         */
    unsigned    tampon_pct;

    bool        blocage_actif;         /* config bloque l'armement           */
    const char* code_blocage;
    const char* libelle_blocage;
    bool        refus_actif;           /* dernier refus, si !blocage_actif   */
    const char* nom_refus;

    bool        radio_connue;          /* diagnostic_radio_publie()          */
    unsigned    radio_occupation_pct;
    unsigned long radio_rejets;
    unsigned long radio_evenements;
};

void construire_ecran_stand(
    const EcranStandEntrees& e,
    char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u]);

/* ---------------------------------------------------------------------------
 *  MAQUETTE ASCII — SORTIE REELLE de `construire_ecran_stand`, capturee en
 *  executant le code (scratchpad, 6 aout 2026), pas dessinee a la main. Les
 *  25 colonnes et les 6 lignes sont EXACTEMENT celles de l'ecran physique.
 *
 *  1) Roulage nominal :
 *      +-------------------------+
 *      |AI_RC RUN                |
 *      |v=24 km/h fix=3/11       |
 *      |bat 7620mV 64%           |
 *      |sd RUN tampon 41%        |
 *      |                         |   <- ligne 4 vide : ni blocage ni refus
 *      |rf 68% rj0 ev214         |
 *      +-------------------------+
 *
 *  2) Batterie inconnue au demarrage + hors terrain (cas volontairement
 *     pathologique, pour montrer la troncature MARQUEE plutot que subie) :
 *      +-------------------------+
 *      |AI_RC STAND              |
 *      |v=0 km/h fix=0/0         |
 *      |bat 8100mV ?etat de char>|   <- '>' = motif coupe, PAS un mot qui
 *      |sd prete tampon 0%       |      tombait juste (etats.cpp, hors jeton)
 *      |position hors du terrain>|   <- meme marque sur le motif de refus
 *      |rf --% ev0               |
 *      +-------------------------+
 *
 *  Voir `construire_ecran_blocage` ci-dessous pour le troisieme ecran.
 *  Ces trois maquettes sont regenerables a l'identique :
 *    g++ -std=gnu++17 -Isrc maquette.cpp src/ecran_bord.cpp -o /tmp/maquette
 *  (maquette.cpp : un main() qui appelle construire_ecran_stand /
 *  construire_ecran_blocage et encadre chaque ligne sur AUTOTEST_OLED_COLONNES
 *  caracteres — non versionne, ce n'est pas un banc de test, juste l'outil qui
 *  a produit le texte ci-dessus).
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------------------
 *  Ecran de blocage au stand — voir principal.cpp: bloquer_en_stand()
 *  Ecrit toujours exactement 4 lignes (indices 0..3) sur les 6 disponibles.
 *
 *  MAQUETTE ASCII — SORTIE REELLE (meme methode que ci-dessus) :
 *      +-------------------------+
 *      |ARMEMENT REFUSE          |
 *      |C15                      |
 *      |Terrain incomplet        |
 *      |corriger au stand        |
 *      |                         |   <- lignes 4 et 5 jamais touchees
 *      |                         |
 *      +-------------------------+
 * ------------------------------------------------------------------------- */
void construire_ecran_blocage(
    const char* code, const char* libelle,
    char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u]);

} /* namespace airc */

#endif /* AIRC_VEHICULE_ECRAN_BORD_H */
