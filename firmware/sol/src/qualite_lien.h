/* ===========================================================================
 *  AI_RC — qualite du lien radio, vue de la station sol
 *
 *  CDC EF-309 : RSSI, SNR et compteur de pertes PAR PAQUET.
 *  CDC EF-310 : signalement d'un silence radio au-dela d'un seuil configurable.
 *  CDC EF-255 : un endormissement ANNONCE du vehicule ne leve PAS l'alerte.
 *  CDC ENF-306 : aucune substitution silencieuse — tout ce qui entre ressort
 *                dans exactement un compteur.
 *
 *  Ce module ne connait ni la radio, ni l'ecran, ni Arduino : il prend des
 *  faits horodates et tient des compteurs. Il se compile et se teste sur PC.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ CE QUE LE COMPTEUR DE PERTES MESURE EXACTEMENT
 *  ---------------------------------------------------------------------------
 *  Il mesure les TROUS DANS LA SUITE DES NUMEROS DE SEQUENCE des trames
 *  recues. C'est la seule mesure qui capte aussi les trames detruites par le
 *  canal et celles rejetees au CRC : aucune ne remonte, toutes laissent un
 *  trou. C'est la meme methode que `pc/ingest.py` (classe SuiviLien).
 *
 *  Sa validite repose sur UNE hypothese, qui doit etre tenue par le firmware
 *  vehicule : les trames EMISES PAR RADIO portent une numerotation propre et
 *  croissante. Si le vehicule numerotait avec le meme compteur ses trames SD
 *  (4 kHz) et ses trames radio (25 Hz), la station verrait des trous enormes
 *  et publierait un taux de perte faux. C'est ecrit ici parce que ce fichier
 *  est l'endroit ou le defaut apparaitrait — et parce que le firmware
 *  vehicule n'est pas encore ecrit : l'hypothese est encore arbitrable.
 *  ========================================================================= */

#ifndef AIRC_SOL_QUALITE_LIEN_H
#define AIRC_SOL_QUALITE_LIEN_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* --- suivi de sequence --- */
    bool     sequence_connue;
    uint16_t derniere_sequence;

    /* --- suivi temporel --- */
    bool     paquet_recu;             /* au moins un paquet valide depuis le boot */
    uint64_t t_dernier_paquet_us;
    bool     silence_en_cours;        /* pour ne compter qu'une fois par episode */

    /* --- EF-255 --- */
    bool     endormissement_annonce;

    /* --- compteurs cumules --- */
    uint32_t cumul_paquets;
    uint32_t cumul_paquets_muets;
    uint32_t cumul_trames;
    uint32_t cumul_pertes_sequence;
    uint32_t cumul_sauts_ignores;
    uint32_t cumul_doublons_sequence;
    uint32_t cumul_endormissements;
    uint32_t cumul_silences;
} AircSuiviLien;

void airc_suivi_init(AircSuiviLien *s);

/* Declare une trame valide recue. Rend le nombre de trames MANQUANTES
 * deduites du saut de sequence (0 si aucune, ou si le saut est trop grand
 * pour etre interprete).
 *
 * `saut_max` : au-dela, on ne conclut PAS a des pertes — c'est une
 * resynchronisation ou un redemarrage de l'emetteur. Compter des milliers de
 * pertes a partir d'une hypothese produirait un taux spectaculaire et faux. */
uint16_t airc_suivi_note_trame(AircSuiviLien *s, uint16_t sequence,
                               uint16_t saut_max);

/* Declare un paquet radio recu, avec le nombre de trames valides qui en ont
 * ete extraites. `nb_trames == 0` compte un paquet MUET : le modem a bien
 * recu quelque chose, l'analyseur n'en a rien tire. Cette distinction separe
 * « pas de lien » de « lien present mais inexploitable ». */
void airc_suivi_note_paquet(AircSuiviLien *s, uint64_t t_us, uint16_t nb_trames);

/* AIRC_EVT_ENDORMISSEMENT recu — CDC EF-255.
 *
 * ⚠️ La suspension d'alerte n'a PAS de duree : un vehicule endormi peut le
 *    rester indefiniment. Elle cesse a la premiere trame recue. Aucune duree
 *    n'est devinee dans la charge de l'evenement : `AircEvenement` ne definit
 *    pas ce que porteraient `valeur_a`/`valeur_b` pour ce type, et supposer
 *    une semantique produirait un reveil attendu a une date inventee. */
void airc_suivi_note_endormissement(AircSuiviLien *s);

/* Met a jour et rend l'etat de silence — CDC EF-310.
 *
 * `silence_ms_sortie` recoit le temps ecoule depuis le dernier paquet valide
 * (0 tant qu'aucun paquet n'a jamais ete recu).
 *
 * Rend true si le silence depasse le seuil ET qu'aucun endormissement n'a ete
 * annonce. Avant le tout premier paquet, rend false : « je n'ai jamais rien
 * recu » n'est pas « le lien est tombe », et confondre les deux ferait crier
 * l'alarme a chaque mise sous tension. Cet etat est visible autrement, par
 * `paquet_recu`. */
bool airc_suivi_maj_silence(AircSuiviLien *s, uint64_t t_us, uint32_t seuil_ms,
                            uint32_t *silence_ms_sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_QUALITE_LIEN_H */
