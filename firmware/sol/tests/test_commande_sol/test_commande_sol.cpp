/* ===========================================================================
 *  AI_RC — banc de la voie montante (commande_sol.cpp)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.7, lot S1.
 *  CDC EF-308 : armer, desarmer, marquer, demander un resume — la seule voie
 *  qui part de la station vers le vehicule. `commande_sol.cpp` serialise et
 *  deserialise EXACTEMENT le meme format des deux cotes (des que le
 *  firmware vehicule l'incluera — voir commande_sol.h).
 *
 *  ⚠️ CETTE CHARGE TRAVERSE UN LIEN RADIO SANS AUTHENTIFICATION
 *  (commande_sol.h) : le deserialiseur DOIT traiter son entree comme
 *  hostile — version inconnue, taille fausse, code hors enumeration.
 *
 *  COMPILATION :
 *    cd firmware/sol && ../../.venv-pio/bin/pio test -e native -f test_commande_sol
 *  ========================================================================= */

#include "commande_sol.h"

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

static void verifier_str(const char *obtenu, const char *attendu, const char *libelle)
{
    g_verifs++;
    if (std::strcmp(obtenu, attendu) != 0) {
        g_echecs++;
        printf("  ECHEC : %s — attendu \"%s\", obtenu \"%s\"\n", libelle, attendu, obtenu);
    }
}

int main()
{
    printf("=== banc de la voie montante (commande_sol.cpp) ===\n");

    /* -----------------------------------------------------------------
     *  1. VALIDITE — AIRC_CMD_AUCUNE n'est PAS une commande emissible
     * ----------------------------------------------------------------- */
    printf("\n1. airc_cmd_valide()\n");
    verifier(airc_cmd_valide((uint8_t)AIRC_CMD_ARMER), "ARMER est valide");
    verifier(airc_cmd_valide((uint8_t)AIRC_CMD_DESARMER), "DESARMER est valide");
    verifier(airc_cmd_valide((uint8_t)AIRC_CMD_MARQUE), "MARQUE est valide");
    verifier(airc_cmd_valide((uint8_t)AIRC_CMD_RESUME), "RESUME est valide");
    verifier(!airc_cmd_valide((uint8_t)AIRC_CMD_AUCUNE),
            "AUCUNE n'est PAS emissible — c'est l'absence de commande, pas une commande");
    verifier(!airc_cmd_valide(200), "un code hors enumeration n'est pas valide");
    verifier(!airc_cmd_valide(255), "0xFF n'est pas valide");

    /* -----------------------------------------------------------------
     *  2. NOMS — jamais un nom plausible pour un code inconnu
     * ----------------------------------------------------------------- */
    printf("\n2. airc_cmd_nom()\n");
    verifier_str(airc_cmd_nom((uint8_t)AIRC_CMD_ARMER), "ARMER", "nom(ARMER)");
    verifier_str(airc_cmd_nom((uint8_t)AIRC_CMD_DESARMER), "DESARMER", "nom(DESARMER)");
    verifier_str(airc_cmd_nom((uint8_t)AIRC_CMD_MARQUE), "MARQUE", "nom(MARQUE)");
    verifier_str(airc_cmd_nom((uint8_t)AIRC_CMD_RESUME), "RESUME", "nom(RESUME)");
    verifier_str(airc_cmd_nom((uint8_t)AIRC_CMD_AUCUNE), "-", "nom(AUCUNE)");
    verifier_str(airc_cmd_nom(200), "?", "nom d'un code inconnu -> \"?\", jamais un nom invente");

    /* -----------------------------------------------------------------
     *  3. SERIALISATION — refuse plutot que d'emettre une commande fausse
     * ----------------------------------------------------------------- */
    printf("\n3. airc_cmd_serialiser()\n");
    {
        AircChargeCommande cmd = {(uint8_t)AIRC_CMD_ARMER, 42u, 123456u};
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE];
        const size_t n = airc_cmd_serialiser(&cmd, charge, sizeof charge);
        verifier(n == (size_t)AIRC_CMD_TAILLE_CHARGE, "serialisation reussie -> 8 octets");
        verifier(charge[0] == (uint8_t)AIRC_CMD_VERSION_CHARGE, "octet 0 : version de charge");
        verifier(charge[1] == (uint8_t)AIRC_CMD_ARMER, "octet 1 : code de commande");
        verifier(charge[2] == 42u && charge[3] == 0u, "octets 2-3 : id_commande petit-boutiste");
        verifier(charge[4] == 0x40u && charge[5] == 0xE2u && charge[6] == 0x01u && charge[7] == 0u,
                "octets 4-7 : t_emission_ms petit-boutiste (123456 = 0x0001E240)");
    }
    {
        /* Commande invalide : on refuse d'EMETTRE plutot que de fabriquer
           une charge que le vehicule devra rejeter — inutile de la
           traverser le lien pour rien. */
        AircChargeCommande cmd = {200u, 1u, 0u};
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE];
        verifier(airc_cmd_serialiser(&cmd, charge, sizeof charge) == 0,
                "commande invalide -> serialiser() refuse, rend 0");
    }
    {
        AircChargeCommande cmd = {(uint8_t)AIRC_CMD_MARQUE, 1u, 0u};
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE - 1];   /* un octet trop court */
        verifier(airc_cmd_serialiser(&cmd, charge, sizeof charge) == 0,
                "destination trop petite -> refuse, jamais une charge tronquee");
    }
    {
        verifier(airc_cmd_serialiser(nullptr, nullptr, 0) == 0, "arguments NULL geres sans plantage");
    }

    /* -----------------------------------------------------------------
     *  4. DESERIALISATION — c'est le point d'entree vehicule : ENTREE
     *     HOSTILE, aucune hypothese
     * ----------------------------------------------------------------- */
    printf("\n4. airc_cmd_deserialiser() — entree hostile\n");
    {
        /* Round-trip : ce qui sort de serialiser() redonne le meme contenu. */
        AircChargeCommande src = {(uint8_t)AIRC_CMD_RESUME, 999u, 4000000000u};
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE];
        (void)airc_cmd_serialiser(&src, charge, sizeof charge);

        AircChargeCommande dst;
        std::memset(&dst, 0, sizeof dst);
        verifier(airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "round-trip : deserialiser() accepte ce que serialiser() a produit");
        verifier(dst.commande == src.commande, "round-trip : commande identique");
        verifier(dst.id_commande == src.id_commande, "round-trip : id_commande identique");
        verifier(dst.t_emission_ms == src.t_emission_ms,
                "round-trip : t_emission_ms identique (y compris pres du plafond u32)");
    }
    {
        /* Version de charge inconnue : REFUSEE, jamais interpretee. */
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE] = {99, (uint8_t)AIRC_CMD_ARMER, 0, 0, 0, 0, 0, 0};
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "version de charge inconnue -> refusee");
    }
    {
        /* Code de commande hors enumeration : refuse, meme si version et
           taille sont correctes — une trame corrompue ayant passe le CRC
           radio ne doit jamais etre interpretee comme une commande. */
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE] = {(uint8_t)AIRC_CMD_VERSION_CHARGE, 200, 0, 0, 0, 0, 0, 0};
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "code de commande invalide -> refuse");
    }
    {
        /* AIRC_CMD_AUCUNE dans le champ commande : refuse aussi — ce
           n'est pas une commande emissible, elle ne doit pas non plus
           etre acceptee a la reception. */
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE] =
            {(uint8_t)AIRC_CMD_VERSION_CHARGE, (uint8_t)AIRC_CMD_AUCUNE, 0, 0, 0, 0, 0, 0};
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "AIRC_CMD_AUCUNE en entree -> refuse, ce n'est pas une commande");
    }
    {
        /* Taille FAUSSE : egalite stricte exigee, « au moins » est refuse —
           une charge plus longue vient d'une version que ce code ne
           connait pas. */
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE + 1] = {0};
        charge[0] = (uint8_t)AIRC_CMD_VERSION_CHARGE;
        charge[1] = (uint8_t)AIRC_CMD_MARQUE;
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "charge plus LONGUE que prevu -> refusee (egalite stricte)");
    }
    {
        uint8_t charge[2] = {(uint8_t)AIRC_CMD_VERSION_CHARGE, (uint8_t)AIRC_CMD_MARQUE};
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, &dst),
                "charge tronquee (2 octets) -> refusee, jamais lue partiellement");
    }
    {
        AircChargeCommande dst;
        verifier(!airc_cmd_deserialiser(nullptr, 0, &dst), "source NULL -> refusee, pas un plantage");
    }
    {
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE] = {(uint8_t)AIRC_CMD_VERSION_CHARGE,
                                                   (uint8_t)AIRC_CMD_MARQUE, 0, 0, 0, 0, 0, 0};
        verifier(!airc_cmd_deserialiser(charge, sizeof charge, nullptr),
                "destination NULL -> refusee, pas un plantage");
    }
    {
        /* id_commande pres du plafond u16 : pas de troncature silencieuse. */
        AircChargeCommande src = {(uint8_t)AIRC_CMD_ARMER, 65535u, 0u};
        uint8_t charge[AIRC_CMD_TAILLE_CHARGE];
        (void)airc_cmd_serialiser(&src, charge, sizeof charge);
        AircChargeCommande dst;
        verifier(airc_cmd_deserialiser(charge, sizeof charge, &dst)
                && dst.id_commande == 65535u,
                "id_commande = 65535 (plafond u16) : intact au round-trip");
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
