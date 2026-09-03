/* ===========================================================================
 *  AI_RC — trame LIEN : serialisation et deserialisation
 *
 *  Ecriture octet par octet, petit-boutiste, sans `memcpy` de structure :
 *  la disposition sur le fil ne doit rien devoir au bourrage du compilateur
 *  ni au boutisme de la cible. C'est la meme discipline que
 *  `airc_trames.c`, et pour la meme raison : ce format est ecrit par un
 *  ESP32-S3 et relu par un PC x86 — aujourd'hui par le meme code, ce qui est
 *  precisement le point (voir l'en-tete de trame_lien.h).
 *  ========================================================================= */

#include "trame_lien.h"

/* Pour AIRC_ASSERT_COMPILATION et AIRC_CHARGE_MAX. `airc_trames.h` inclut
   lui-meme `trame_lien.h` : l'ordre des deux inclusions est donc sans
   importance, les gardes d'inclusion s'en chargent. */
#include "airc_trames.h"

/* ---------------------------------------------------------------------------
 *  ⚠️ CES DEUX ASSERTIONS NE SONT PAS DECORATIVES — ET L'ANCIEN FICHIER LES
 *     ANNONCAIT SANS LES ECRIRE.
 *
 *  `firmware/sol/src/trame_lien.h` affirmait « la taille est verifiee par
 *  assertion de compilation ». Il n'y en avait aucune : le seul controle etait
 *  le `return (i == AIRC_LIEN_TAILLE_CHARGE) ? i : 0u` a la FIN de la
 *  serialisation. Or l'appelant en service (`principal.cpp`) fournit un tampon
 *  de exactement AIRC_LIEN_TAILLE_CHARGE octets : si la disposition ecrite
 *  ci-dessous et la constante divergeaient d'un champ, les octets seraient
 *  DEJA ECRITS HORS DU TAMPON quand ce controle rendrait 0. Un debordement de
 *  pile a bord de la station, decouvert au mieux par un plantage.
 *
 *  La somme ci-dessous est la disposition documentee dans trame_lien.h, terme
 *  a terme. Elle est ce qui autorise les primitives d'ecriture a ne PAS
 *  verifier leurs bornes champ par champ : la borne est prouvee ici, une fois,
 *  a la compilation, et les fonctions publiques verifient la taille du tampon
 *  une fois, a l'entree.
 * ------------------------------------------------------------------------- */
AIRC_ASSERT_COMPILATION(
    /* version + drapeaux + mode + nb_relayees */
    (1u + 1u + 1u + 1u
     /* t_reception_us + d_traitement_us */
     + 8u + 4u
     /* rssi + snr + erreur_frequence */
     + 2u + 2u + 4u
     /* longueur_paquet + sequence_reference + pertes_paquet + silence_ms */
     + 2u + 2u + 2u + 4u
     /* 18 cumuls sur 32 bits */
     + 18u * 4u) == AIRC_LIEN_TAILLE_CHARGE,
    lien_disposition_somme_a_la_taille_annoncee);

/* Une charge qui ne tient pas dans une trame ne serait jamais emise : le champ
   LONGUEUR de l'entete est un uint8_t. Mieux vaut ne pas compiler que decouvrir
   sur le terrain que la station ne publie aucune trame LIEN. */
AIRC_ASSERT_COMPILATION(AIRC_LIEN_TAILLE_CHARGE <= AIRC_CHARGE_MAX,
                        lien_tient_dans_une_charge);

/* ---------------------------------------------------------------------------
 *  Ecriture / lecture primitives
 *
 *  Aucun controle de borne ici : les deux fonctions publiques verifient la
 *  taille UNE fois, en entree, et la disposition est figee par les assertions
 *  de compilation ci-dessus. C'est la meme construction que dans airc_trames.c,
 *  ou le curseur borne joue ce role pour des charges de taille VARIABLE ; ici
 *  la taille est fixe et connue a la compilation, donc prouvee plutot que
 *  testee.
 * ------------------------------------------------------------------------- */

static size_t ecr_u8(uint8_t *p, size_t i, uint8_t v)
{
    p[i] = v;
    return i + 1u;
}

static size_t ecr_u16(uint8_t *p, size_t i, uint16_t v)
{
    p[i]      = (uint8_t)(v & 0xFFu);
    p[i + 1u] = (uint8_t)((v >> 8) & 0xFFu);
    return i + 2u;
}

static size_t ecr_u32(uint8_t *p, size_t i, uint32_t v)
{
    p[i]      = (uint8_t)(v & 0xFFu);
    p[i + 1u] = (uint8_t)((v >> 8) & 0xFFu);
    p[i + 2u] = (uint8_t)((v >> 16) & 0xFFu);
    p[i + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    return i + 4u;
}

static size_t ecr_u64(uint8_t *p, size_t i, uint64_t v)
{
    i = ecr_u32(p, i, (uint32_t)(v & 0xFFFFFFFFu));
    i = ecr_u32(p, i, (uint32_t)((v >> 32) & 0xFFFFFFFFu));
    return i;
}

static size_t lec_u8(const uint8_t *p, size_t i, uint8_t *v)
{
    *v = p[i];
    return i + 1u;
}

static size_t lec_u16(const uint8_t *p, size_t i, uint16_t *v)
{
    *v = (uint16_t)((uint16_t)p[i] | (uint16_t)((uint16_t)p[i + 1u] << 8));
    return i + 2u;
}

static size_t lec_u32(const uint8_t *p, size_t i, uint32_t *v)
{
    *v =  (uint32_t)p[i]
       | ((uint32_t)p[i + 1u] << 8)
       | ((uint32_t)p[i + 2u] << 16)
       | ((uint32_t)p[i + 3u] << 24);
    return i + 4u;
}

static size_t lec_u64(const uint8_t *p, size_t i, uint64_t *v)
{
    uint32_t bas = 0, haut = 0;
    i = lec_u32(p, i, &bas);
    i = lec_u32(p, i, &haut);
    *v = (uint64_t)bas | ((uint64_t)haut << 32);
    return i;
}

/* ---------------------------------------------------------------------------
 *  Serialisation
 * ------------------------------------------------------------------------- */

size_t airc_lien_serialiser(const AircLienEtat *etat,
                            uint8_t *charge, size_t taille_charge)
{
    if (etat == NULL || charge == NULL) { return 0; }
    if (taille_charge < AIRC_LIEN_TAILLE_CHARGE) { return 0; }

    size_t i = 0;
    i = ecr_u8 (charge, i, (uint8_t)AIRC_LIEN_VERSION_CHARGE);
    i = ecr_u8 (charge, i, etat->drapeaux);
    i = ecr_u8 (charge, i, etat->mode_radio_actif);
    i = ecr_u8 (charge, i, etat->nb_trames_relayees);
    i = ecr_u64(charge, i, etat->t_reception_us);
    i = ecr_u32(charge, i, etat->d_traitement_us);
    i = ecr_u16(charge, i, (uint16_t)etat->rssi_ddbm);
    i = ecr_u16(charge, i, (uint16_t)etat->snr_ddb);
    i = ecr_u32(charge, i, (uint32_t)etat->erreur_frequence_hz);
    i = ecr_u16(charge, i, etat->longueur_paquet);
    i = ecr_u16(charge, i, etat->sequence_reference);
    i = ecr_u16(charge, i, etat->pertes_paquet);
    i = ecr_u32(charge, i, etat->silence_ms);

    i = ecr_u32(charge, i, etat->cumul_paquets);
    i = ecr_u32(charge, i, etat->cumul_paquets_muets);
    i = ecr_u32(charge, i, etat->cumul_trames_ok);
    i = ecr_u32(charge, i, etat->cumul_type_inconnu);
    i = ecr_u32(charge, i, etat->cumul_crc_faux);
    i = ecr_u32(charge, i, etat->cumul_crc_lora);
    i = ecr_u32(charge, i, etat->cumul_malformees);
    i = ecr_u32(charge, i, etat->cumul_resync);
    i = ecr_u32(charge, i, etat->cumul_octets_rejetes);
    i = ecr_u32(charge, i, etat->cumul_pertes_sequence);
    i = ecr_u32(charge, i, etat->cumul_sauts_ignores);
    i = ecr_u32(charge, i, etat->cumul_relais_non_fideles);
    i = ecr_u32(charge, i, etat->cumul_blocs_usb_perdus);
    i = ecr_u32(charge, i, etat->cumul_erreurs_radio);
    i = ecr_u32(charge, i, etat->cumul_commandes_emises);
    i = ecr_u32(charge, i, etat->cumul_cmd_refusees);
    i = ecr_u32(charge, i, etat->cumul_pont_troncatures);
    i = ecr_u32(charge, i, etat->cumul_pont_erreurs_encodage);

    /* Si cette egalite tombait en defaut, la disposition documentee dans
       trame_lien.h et le code auraient diverge — ce que l'assertion de
       compilation en tete de fichier rend impossible. Le controle reste : il
       ne coute rien et il documente l'invariant a l'endroit ou il est atteint. */
    return (i == (size_t)AIRC_LIEN_TAILLE_CHARGE) ? i : 0u;
}

/* ---------------------------------------------------------------------------
 *  Deserialisation
 * ------------------------------------------------------------------------- */

bool airc_lien_deserialiser(const uint8_t *charge, size_t taille_charge,
                            AircLienEtat *sortie)
{
    if (charge == NULL || sortie == NULL) { return false; }
    if (taille_charge != (size_t)AIRC_LIEN_TAILLE_CHARGE) { return false; }
    if (charge[0] != (uint8_t)AIRC_LIEN_VERSION_CHARGE) {
        /* Version de charge inconnue. On REFUSE. Lire « au mieux » une
           disposition qui a change produirait un RSSI credible et faux. */
        return false;
    }

    size_t   i = 1u;
    uint16_t u16 = 0;

    i = lec_u8 (charge, i, &sortie->drapeaux);
    i = lec_u8 (charge, i, &sortie->mode_radio_actif);
    i = lec_u8 (charge, i, &sortie->nb_trames_relayees);
    i = lec_u64(charge, i, &sortie->t_reception_us);
    i = lec_u32(charge, i, &sortie->d_traitement_us);
    i = lec_u16(charge, i, &u16); sortie->rssi_ddbm = (int16_t)u16;
    i = lec_u16(charge, i, &u16); sortie->snr_ddb   = (int16_t)u16;
    {
        uint32_t u32 = 0;
        i = lec_u32(charge, i, &u32);
        sortie->erreur_frequence_hz = (int32_t)u32;
    }
    i = lec_u16(charge, i, &sortie->longueur_paquet);
    i = lec_u16(charge, i, &sortie->sequence_reference);
    i = lec_u16(charge, i, &sortie->pertes_paquet);
    i = lec_u32(charge, i, &sortie->silence_ms);

    i = lec_u32(charge, i, &sortie->cumul_paquets);
    i = lec_u32(charge, i, &sortie->cumul_paquets_muets);
    i = lec_u32(charge, i, &sortie->cumul_trames_ok);
    i = lec_u32(charge, i, &sortie->cumul_type_inconnu);
    i = lec_u32(charge, i, &sortie->cumul_crc_faux);
    i = lec_u32(charge, i, &sortie->cumul_crc_lora);
    i = lec_u32(charge, i, &sortie->cumul_malformees);
    i = lec_u32(charge, i, &sortie->cumul_resync);
    i = lec_u32(charge, i, &sortie->cumul_octets_rejetes);
    i = lec_u32(charge, i, &sortie->cumul_pertes_sequence);
    i = lec_u32(charge, i, &sortie->cumul_sauts_ignores);
    i = lec_u32(charge, i, &sortie->cumul_relais_non_fideles);
    i = lec_u32(charge, i, &sortie->cumul_blocs_usb_perdus);
    i = lec_u32(charge, i, &sortie->cumul_erreurs_radio);
    i = lec_u32(charge, i, &sortie->cumul_commandes_emises);
    i = lec_u32(charge, i, &sortie->cumul_cmd_refusees);
    i = lec_u32(charge, i, &sortie->cumul_pont_troncatures);
    i = lec_u32(charge, i, &sortie->cumul_pont_erreurs_encodage);

    return i == (size_t)AIRC_LIEN_TAILLE_CHARGE;
}
