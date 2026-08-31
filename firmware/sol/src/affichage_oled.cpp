/* ===========================================================================
 *  AI_RC — ecran local : implementation U8g2
 *
 *  Mode « full buffer » (suffixe _F) : une image est composee en RAM puis
 *  envoyee en une fois. 1 ko de RAM sur les 512 ko de l'ESP32-S3 — le mode
 *  page economiserait cette memoire au prix de huit transferts I2C par image,
 *  ce qui n'a aucun sens ici.
 *
 *  Plan ECRAN.md — trois zones a position FIXE, jamais permutees :
 *    HAUTE   (y  0-19) : case GRANDE,  police 10x20 — vitesse ou cascade L1.
 *    HAUTE-2 (y 20-32) : case MOYENNE, police 7x13  — LIEN+barre / ETAT en
 *                         nominal, ou cascade L2 (pleine largeur) en alerte.
 *    BASSE   (y 33-63) : 3 x PETITE,   police 6x10  — RSSI/SNR, mode+
 *                         compteurs, SEQ. INCHANGEE quel que soit l'etat de
 *                         la zone haute.
 *  ========================================================================= */

#include "affichage_oled.h"

#include <Arduino.h>
#include <U8g2lib.h>

#include "config_sol.h"

/* ⚠️ Le releve materiel ne distingue pas SSD1306 et SH1106 : les deux
 *    repondent a l'adresse 0x3C. Le choix est un parametre de configuration,
 *    et se tromper produit un decalage VISIBLE, jamais une valeur fausse. */
#if AIRC_SOL_OLED_EST_SSD1306
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C s_ecran(
    U8G2_R0, AIRC_SOL_BROCHE_OLED_RST,
    AIRC_SOL_BROCHE_OLED_SCL, AIRC_SOL_BROCHE_OLED_SDA);
#else
static U8G2_SH1106_128X64_NONAME_F_HW_I2C s_ecran(
    U8G2_R0, AIRC_SOL_BROCHE_OLED_RST,
    AIRC_SOL_BROCHE_OLED_SCL, AIRC_SOL_BROCHE_OLED_SDA);
#endif

static bool s_present = false;

/* Baselines des trois zones — voir le bandeau de commentaire en tete de
 * fichier. Un seul jeu de constantes nommees : aucune de ces valeurs ne doit
 * etre retapee ailleurs. */
/* ⚠️ TROIS ZONES, PAS SIX.
 *
 * La disposition d'origine empilait cinq lignes de texte ET une barre sur
 * 64 px : 63 utilises, 1 px de marge. Serre au point d'etre illisible, et
 * fragile — toute police un pixel plus haute debordait en silence.
 *
 * On respire maintenant. Trois zones separees par du vide, et le vide fait
 * partie de la lecture : c'est lui qui permet de trouver une information sans
 * la chercher.
 *
 * SEQ a ete retiree de l'ecran. Ce n'est pas une perte de donnee — le numero
 * de sequence part au PC dans chaque trame et sert au diagnostic de liaison,
 * pas au pilote qui regarde son ecran une demi-seconde. */
static const int k_y_grande    = 22;   /* zone 1 — 10x20 : vitesse ou cascade  */
static const int k_y_moyenne   = 44;   /* zone 2 — 7x13  : barre LIEN et RSSI  */
static const int k_x_etat      = 96;   /* "E<code>", a droite de la zone 2     */
static const int k_y_petite1   = 62;   /* zone 3 — 6x10  : mode et comptages   */

bool airc_affichage_init(void)
{
    s_present = s_ecran.begin();
    if (!s_present) { return false; }
    s_ecran.setBusClock(AIRC_SOL_OLED_I2C_HZ);
    s_ecran.setFontPosBaseline();
    s_ecran.clearBuffer();
    s_ecran.sendBuffer();
    return true;
}

/* Barre de qualite de LIEN — ECRAN.md §4, le seul element graphique de cet
 * ecran. Cinq segments de taille EGALE (6 x 8 px, 2 px d'ecart) : un segment
 * plein (`drawBox`) compte pour un niveau atteint, un segment vide dessine
 * seulement son CONTOUR (`drawFrame`) — le contour n'est pas une decoration,
 * c'est lui qui porte l'echelle (« 5 segments possibles »), sans quoi deux
 * segments pleins sans echelle visible ne voudraient rien dire. Les cinq
 * positions sont donc TOUJOURS tracees, pleines ou creuses. */
static void tracer_barre_lien(uint8_t niveau)
{
    static const int x0 = 32;
    static const int y0 = 23;
    static const int w  = 6;
    static const int h  = 8;
    static const int pas = 8;   /* 6 px de segment + 2 px d'ecart */

    for (uint8_t b = 0; b < 5u; ++b) {
        const int x = x0 + (int)b * pas;
        if (b < niveau) {
            s_ecran.drawBox(x, y0, w, h);
        } else {
            s_ecran.drawFrame(x, y0, w, h);
        }
    }
}

void airc_affichage_tracer(const AircEcranTexte *ecran)
{
    if (!s_present || ecran == NULL) { return; }

    s_ecran.clearBuffer();

    if (ecran->cascade_actif) {
        /* --- zone haute en ALERTE : remplace vitesse + LIEN + ETAT --------
         *
         * Video inversee fixe pour tous les niveaux de cascade ; l'unique
         * exception clignotante (gravite 3, EF-... WARNING) est geree par
         * `eteint_actuel`, calcule dans presentation.cpp a partir de `t_us`
         * — ce module ne fait ici que lire ce booleen et sauter le trace,
         * jamais decider QUAND clignoter. Pendant la phase eteinte, la zone
         * haute est entierement VIDE (ni texte, ni fond) : c'est le seul
         * signal clignotant de cet ecran, et il doit rester net. */
        if (!ecran->eteint_actuel) {
            if (ecran->video_inversee) {
                /* Fond noir sur toute la zone haute (les deux lignes),
                   texte trace en blanc (couleur 0) par-dessus. */
                s_ecran.drawBox(0, 0, 128, k_y_moyenne + 2);
                s_ecran.setDrawColor(0);
            }
            s_ecran.setFont(u8g2_font_10x20_tf);
            s_ecran.drawStr(0, k_y_grande, ecran->ligne[0]);
            s_ecran.setFont(u8g2_font_7x13_tf);
            s_ecran.drawStr(0, k_y_moyenne, ecran->ligne[1]);
            if (ecran->video_inversee) { s_ecran.setDrawColor(1); }
        }
    } else {
        /* --- nominal : vitesse (GRANDE) + LIEN/barre + ETAT (MOYENNE) ---- */
        s_ecran.setFont(u8g2_font_10x20_tf);
        s_ecran.drawStr(0, k_y_grande, ecran->ligne[0]);

        s_ecran.setFont(u8g2_font_7x13_tf);
        s_ecran.drawStr(0, k_y_moyenne, ecran->ligne[1]);
        s_ecran.drawStr(k_x_etat, k_y_moyenne, ecran->etat_txt);

        if (ecran->afficher_barre) { tracer_barre_lien(ecran->barre_niveau); }
    }

    /* --- zone basse : 3 PETITES, INCHANGEES quel que soit l'etat de la
           zone haute (ECRAN.md : "le detail reste consultable pendant une
           alerte"). --------------------------------------------------- */
    /* Une seule ligne basse : RSSI et SNR, les chiffres qui EXPLIQUENT la
       barre juste au-dessus. C'est ce qu'on regarde en orientant l'antenne.
       Le mode radio et les comptages partent au PC dans chaque trame ; ils
       n'ont pas leur place sur un ecran qu'on regarde une demi-seconde. */
    s_ecran.setFont(u8g2_font_6x10_tf);
    s_ecran.drawStr(0, k_y_petite1, ecran->ligne[2]);

    s_ecran.sendBuffer();
}

void airc_affichage_panne(const char *ligne1, const char *ligne2)
{
    if (!s_present) { return; }
    s_ecran.clearBuffer();
    s_ecran.setFont(u8g2_font_10x20_tf);
    s_ecran.drawStr(0, 24, (ligne1 != NULL) ? ligne1 : "");
    s_ecran.setFont(u8g2_font_6x10_tf);
    s_ecran.drawStr(0, 44, (ligne2 != NULL) ? ligne2 : "");
    /* ⚠️ AUDIT ECRAN.md — BUG REEL : « reessai toutes les 5 s » fait 22
       caracteres ; a 6 px/caractere sur un ecran de 128 px, le 22e ne tient
       pas (128 / 6 = 21,33). Le dernier caractere — un « s », l'unite —
       etait rogne de 4 px sur 6 en permanence sur cet ecran de panne, quel
       que soit le defaut. Raccourci pour tenir dans les 21 colonnes. */
    s_ecran.drawStr(0, 60, "reessai dans 5 s");
    s_ecran.sendBuffer();
}
