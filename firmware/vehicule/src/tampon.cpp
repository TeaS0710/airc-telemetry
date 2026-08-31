/* ===========================================================================
 *  AI_RC — tampon circulaire PSRAM, implementation
 *
 *  Lire tampon.h avant ce fichier : il porte le contrat et les justifications.
 *
 *  LE PROTOCOLE ENTRE LES DEUX COEURS, EN UNE PAGE
 *
 *    Quatre positions, toutes en octets cumules, toutes atomiques :
 *
 *      ecriture_   fin des donnees publiees            — producteur seul
 *      intention_  fin de l'ecriture EN COURS          — producteur seul
 *      rejet_      plus vieille position encore vivante— producteur seul
 *      lecture_    fin des donnees consommees          — consommateur seul
 *
 *    Aucune position n'est ecrite par les deux coeurs : c'est ce qui permet de
 *    se passer de verrou. Le debut des donnees vivantes vaut
 *    debut_vivant(ecriture_, rejet_, lecture_) — ⚠️ et surtout PAS
 *    plus_recente(rejet_, lecture_), qui s'inverse au-dela de 2^31 d'ecart :
 *    voir le pave de debut_vivant() plus bas, et test_tampon.cpp §7.
 *
 *    ⚠️ LE POINT DELICAT — et il n'y en a qu'un. En mode ECRASEMENT, le
 *    producteur ecrit par-dessus des octets que le consommateur est peut-etre
 *    en train d'envoyer a la carte SD. La protection est un ECHANGE DE DEKKER
 *    sur deux variables sequentiellement coherentes :
 *
 *      producteur   : publie `intention_`   PUIS lit `verrou_actif_`
 *      consommateur : publie `verrou_actif_` PUIS lit `intention_`
 *
 *    La coherence sequentielle garantit qu'AU MOINS L'UN DES DEUX voit
 *    l'autre. Donc : ou le producteur renonce a ecrire (et compte son refus),
 *    ou le consommateur renonce a sa reservation (et recommence). Jamais les
 *    deux ne passent. Il n'existe pas de troisieme cas.
 *
 *    C'est la seule construction de ce fichier qui ne se relit pas
 *    naivement — tout le reste en decoule.
 * ========================================================================= */

#include "tampon.h"

#include <string.h>

#include "esp_heap_caps.h"

namespace airc {

/* ---------------------------------------------------------------------------
 *  Invariants figes a la compilation — stack.md §4
 * ------------------------------------------------------------------------- */

/* Une position 32 bits ne peut arbitrer que des ecarts inferieurs a 2^31. La
 * capacite est bornee bien en deca : sans cela, avant() rendrait des reponses
 * fausses au lieu de refuser de compiler. */
static_assert(TAMPON_TAILLE_DEFAUT_O <= (1u << 30),
              "capacite par defaut trop grande pour des positions 32 bits");

/* Le tampon de passage doit pouvoir accueillir la plus grande trame possible,
 * sinon une trame a cheval sur la fin du tampon bloquerait le consommateur. */
static_assert(AIRC_TRAME_MAX == AIRC_ENTETE_TAILLE + AIRC_CHARGE_MAX + AIRC_CRC_TAILLE,
              "AIRC_TRAME_MAX incoherent avec la structure de trame");

/* La longueur d'une trame se lit dans son entete, a l'octet 3. Ce decalage est
 * fige par le protocole (airc_trames.h) : sync(2) + type(1) + longueur(1). */
static constexpr uint32_t DECALAGE_LONGUEUR = 3u;

/* Position de `nb_echantillons` dans la CHARGE d'un bloc inertiel :
 *   t0_us (4 octets) + cadence_hz (2 octets) = 6.
 * Fige par ser_bloc() dans commun/airc_trames.c. Sert uniquement a compter les
 * echantillons perdus quand une trame est ecartee — jamais a interpreter une
 * mesure. */
static constexpr uint32_t DECALAGE_NB_ECH_CHARGE = 6u;

/* Taille plancher : en dessous, la retention de pre-declenchement n'a plus de
 * sens et le moindre a-coup d'ecriture SD fait tout ecraser. */
static constexpr uint32_t TAILLE_MIN_O = 64u * 1024u;
static constexpr uint32_t TAILLE_MAX_O = 1u << 30;

/* ---------------------------------------------------------------------------
 *  ⚠️ DEBUT DES DONNEES VIVANTES — ne jamais comparer rejet_ a lecture_
 *
 *  DEFAUT MESURE PAR test_tampon.cpp, section 7, le 6 aout 2026 :
 *
 *      [EVICT-FAIL] n=00000000 nouveau=00000000 cible=7fff01fd
 *                   ecr=800000f6 rej=00000000 lec=800000f6
 *      [DESYNC]     ecr=800000f6 int=800000f6 rej=00000000 lec=800000f6
 *
 *  Le tampon s'arretait DEFINITIVEMENT d'enregistrer apres 2^31 octets
 *  publies, en se declarant desynchronise.
 *
 *  POURQUOI. `rejet_` n'avance QUE lorsqu'il y a ecrasement ; `lecture_`
 *  n'avance QUE lorsque le consommateur tourne. En marche nominale le
 *  consommateur suit, rien n'est jamais ecrase, donc `rejet_` reste a 0
 *  pendant tout le run pendant que `lecture_` monte. L'en-tete de tampon.h
 *  affirme « deux positions vivantes ne s'ecartent jamais de plus de
 *  capacite » : c'est vrai de ecriture_/lecture_, c'est FAUX du couple
 *  rejet_/lecture_. Passe 2^31 d'ecart, plus_recente() s'inverse en silence,
 *  rend l'ancienne position, et le producteur va relire comme un entete de
 *  trame des octets recouverts depuis longtemps.
 *
 *  Symetriquement, consommateur mort et producteur qui ecrase : c'est
 *  `lecture_` qui reste a 0 et `rejet_` qui monte — meme inversion, et cette
 *  fois reserver_bloc() ramenait `lecture_` en arriere et RENVOYAIT AU JOURNAL
 *  2 Gio d'octets perimes presentes comme des mesures fraiches.
 *
 *  DELAI REEL AVANT LA PANNE, au debit nominal mesure par le banc
 *  (34 304 o/s) : 2^31 / 34304 = 62 601 s, soit 17 h 23 min de roulage
 *  continu. Le CDC rev. H demande des sessions >= 4 h (EF-202) : la marge
 *  n'etait que d'un facteur 4.
 *
 *  LE CORRECTIF. On ne compare plus les deux positions ENTRE ELLES. On les
 *  compare a la position d'ECRITURE, qui est la seule reference dont on sache
 *  qu'aucune position vivante ne s'ecarte de plus de `capacite`. Le recul
 *  d'une position derriere l'ecriture est une soustraction non signee exacte,
 *  sans hypothese de demi-espace : la plus recente des deux est celle dont le
 *  recul est le plus petit. Une position perimee a un recul superieur a
 *  `capacite` et perd donc automatiquement.
 * ------------------------------------------------------------------------- */
static inline uint32_t debut_vivant(uint32_t reference, uint32_t a, uint32_t b)
{
    const uint32_t recul_a = reference - a;
    const uint32_t recul_b = reference - b;
    return reference - ((recul_a < recul_b) ? recul_a : recul_b);
}

/* ---------------------------------------------------------------------------
 *  Compteurs saturants — robustesse.md §6 : « un compteur qui repasse a zero
 *  ment ». On prefere une valeur bloquee a 2^32-1, qui se voit, a un retour a
 *  zero, qui se lit comme « rien ne s'est passe ».
 * ------------------------------------------------------------------------- */
void Tampon::ajouter_saturant(std::atomic<uint32_t>& compteur, uint32_t n)
{
    const uint32_t avant_ajout = compteur.load(std::memory_order_relaxed);
    const uint32_t apres = avant_ajout + n;
    compteur.store((apres < avant_ajout) ? 0xFFFFFFFFu : apres,
                   std::memory_order_relaxed);
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

bool Tampon::initialiser(const ConfigTampon& config)
{
    if (memoire_ != nullptr) {
        erreur_ = ErreurTampon::DEJA_INITIALISE;
        return false;
    }

    /* Puissance de deux obligatoire : l'index est un ET binaire, pas un
     * modulo. Une division sur le chemin du coeur 1 couterait un temps
     * variable (stack.md §2.1). */
    const bool puissance_de_deux =
        (config.taille_o != 0u) && ((config.taille_o & (config.taille_o - 1u)) == 0u);
    if (!puissance_de_deux ||
        config.taille_o < TAILLE_MIN_O ||
        config.taille_o > TAILLE_MAX_O) {
        erreur_ = ErreurTampon::TAILLE_INVALIDE;
        return false;
    }

    uint8_t nb_sources = 0;
    (void)airc_registre_table(&nb_sources);
    if (nb_sources > (uint8_t)AIRC_SRC_NB_MAX) {
        /* Le registre a grossi au-dela des compteurs prevus. On refuse de
         * demarrer plutot que de comptabiliser les pertes d'une source dans le
         * compteur d'une autre (CDC ENF-306). */
        erreur_ = ErreurTampon::REGISTRE_TROP_GRAND;
        return false;
    }

    /* Retention de pre-declenchement, en octets — CDC EF-203.
     * Calcul en 64 bits : le produit debit x duree deborderait un uint32 pour
     * des valeurs de configuration extravagantes, et un debordement ici
     * donnerait une retention minuscule, donc un pre-declenchement absent
     * SANS que rien ne le signale. */
    const uint64_t retention64 =
        (uint64_t)config.debit_nominal_o_s * (uint64_t)config.pre_declenchement_s;

    /* On exige que la retention laisse au moins autant de place au flux vivant
     * qu'elle n'en reserve : sinon le consommateur ne peut plus vider et tout
     * le tampon se met a s'ecraser en permanence. */
    if (retention64 * 2u > (uint64_t)config.taille_o) {
        erreur_ = ErreurTampon::RETENTION_IMPOSSIBLE;
        return false;
    }

    /* ⚠️ MALLOC_CAP_SPIRAM et rien d'autre. Si la PSRAM externe octale n'est
     * pas active (platformio.ini : memory_type = qio_opi), cette allocation
     * echoue — et c'est exactement ce qu'on veut. Un repli silencieux sur la
     * DRAM interne donnerait un tampon 20 fois trop petit, qui passerait le
     * banc et perdrait le debut de chaque run en piste. */
    memoire_ = (uint8_t*)heap_caps_malloc((size_t)config.taille_o,
                                          MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (memoire_ == nullptr) {
        erreur_ = ErreurTampon::PSRAM_INDISPONIBLE;
        return false;
    }

    capacite_           = config.taille_o;
    masque_             = config.taille_o - 1u;
    retention_o_        = (uint32_t)retention64;
    debit_nominal_o_s_  = config.debit_nominal_o_s;
    erreur_             = ErreurTampon::AUCUNE;

    /* ⚠️ Le constructeur par defaut de std::atomic n'initialise pas avant
     * C++20 : le tableau de compteurs est mis a zero explicitement. */
    for (uint8_t i = 0; i < (uint8_t)AIRC_SRC_NB_MAX; ++i) {
        ecartees_par_source_[i].store(0u, std::memory_order_relaxed);
    }

    reinitialiser();
    return true;
}

void Tampon::reinitialiser()
{
    ecriture_.store(0u, std::memory_order_relaxed);
    intention_.store(0u, std::memory_order_relaxed);
    rejet_.store(0u, std::memory_order_relaxed);
    lecture_.store(0u, std::memory_order_relaxed);
    verrou_debut_.store(0u, std::memory_order_relaxed);
    verrou_actif_.store(0u, std::memory_order_relaxed);
    desync_.store(0u, std::memory_order_relaxed);
    /* La retention est ARMEE par defaut : hors run, le pre-declenchement doit
     * exister sans que personne n'ait a y penser. */
    retention_active_.store(retention_o_, std::memory_order_release);
}

void Tampon::signaler_desynchronisation()
{
    ajouter_saturant(nb_desynchronisations_, 1u);
    desync_.store(1u, std::memory_order_release);
}

/* ===========================================================================
 *  Lecture d'entete de trame dans le tampon
 * ========================================================================= */

uint32_t Tampon::taille_trame_a(uint32_t pos, uint32_t fin) const
{
    if (!avant(pos, fin)) {
        return 0u;
    }
    const uint32_t dispo = fin - pos;
    const uint32_t minimum = (uint32_t)AIRC_ENTETE_TAILLE + (uint32_t)AIRC_CRC_TAILLE;
    if (dispo < minimum) {
        return 0u;
    }
    if (lire_octet(pos) != AIRC_SYNC0 || lire_octet(pos + 1u) != AIRC_SYNC1) {
        return TAILLE_DESYNC;
    }
    const uint32_t total = minimum + (uint32_t)lire_octet(pos + DECALAGE_LONGUEUR);
    if (total > dispo) {
        return 0u;   /* trame incomplete dans la fenetre demandee */
    }
    return total;
}

void Tampon::comptabiliser_ecart(uint32_t pos, uint32_t taille_o)
{
    const uint8_t type = lire_octet(pos + 2u);

    /* Le type de trame est ramene a une source par LE REGISTRE, jamais par un
     * switch code en dur : CDC §4.2 l'interdit, et EX-03 exige qu'ajouter une
     * source ne touche pas a ce fichier. */
    uint8_t nb = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb);
    if (nb > (uint8_t)AIRC_SRC_NB_MAX) { nb = (uint8_t)AIRC_SRC_NB_MAX; }

    int index = -1;
    for (uint8_t i = 0; i < nb; ++i) {
        if (table[i].type_trame == type) { index = (int)i; break; }
    }

    uint32_t echantillons = 1u;
    if (index >= 0) {
        ajouter_saturant(ecartees_par_source_[index], 1u);
        if ((table[index].drapeaux & AIRC_SRC_F_BLOC) != 0u) {
            /* Une trame de bloc porte plusieurs echantillons. Les compter un
             * par un est ce qui rend le manque CHIFFRABLE dans le pied de run :
             * « 12 trames perdues » ne dit rien, « 431 echantillons perdus »
             * se compare a la cadence declaree. */
            const uint32_t decalage = (uint32_t)AIRC_ENTETE_TAILLE + DECALAGE_NB_ECH_CHARGE;
            if (taille_o > decalage) {
                echantillons = (uint32_t)lire_octet(pos + decalage);
            }
        }
    } else {
        ajouter_saturant(ecartees_type_inconnu_, 1u);
    }

    ajouter_saturant(nb_trames_ecartees_, 1u);
    ajouter_saturant(nb_octets_ecartes_, taille_o);
    ajouter_saturant(nb_echantillons_perdus_, echantillons);
}

/* ===========================================================================
 *  PRODUCTEUR — coeur 1
 * ========================================================================= */

bool Tampon::publier(const uint8_t* trame_encodee, uint32_t taille_o)
{
    if (memoire_ == nullptr) {
        return false;
    }
    if (desync_.load(std::memory_order_acquire) != 0u) {
        /* Le tampon n'est plus interpretable : on arrete d'y ecrire plutot que
         * d'y ajouter des octets qui n'auront pas de sens dans le log. */
        ajouter_saturant(nb_refus_desynchronise_, 1u);
        return false;
    }

    const uint32_t minimum = (uint32_t)AIRC_ENTETE_TAILLE + (uint32_t)AIRC_CRC_TAILLE;
    if (trame_encodee == nullptr ||
        taille_o < minimum || taille_o > (uint32_t)AIRC_TRAME_MAX ||
        trame_encodee[0] != AIRC_SYNC0 || trame_encodee[1] != AIRC_SYNC1) {
        /* Le tampon ne contient QUE des trames bien formees : c'est cet
         * invariant qui permet d'ecarter les plus vieilles ENTIERES, donc de
         * compter juste. On refuse a l'entree, on ne rattrape pas apres. */
        ajouter_saturant(nb_refus_trame_invalide_, 1u);
        return false;
    }

    const uint32_t ecr          = ecriture_.load(std::memory_order_relaxed);
    const uint32_t fin_ecriture = ecr + taille_o;
    /* Position la plus ancienne qui doit survivre a cette ecriture. Tout ce
     * qui est avant sera physiquement recouvert. */
    const uint32_t cible        = fin_ecriture - capacite_;

    /* --- echange de Dekker : publier l'intention, PUIS lire le verrou ----- */
    intention_.store(fin_ecriture, std::memory_order_seq_cst);
    if (verrou_actif_.load(std::memory_order_seq_cst) != 0u) {
        const uint32_t verrou_debut = verrou_debut_.load(std::memory_order_acquire);
        if (avant(verrou_debut, cible)) {
            /* Le consommateur a un bloc en vol vers la carte SD dans la zone
             * qu'on allait recouvrir. On refuse la trame NEUVE : ecrire quand
             * meme corromprait un bloc deja parti a l'ecriture, ce qui
             * mettrait des octets faux dans le log — le pire defaut possible.
             * Le refus est compte, il n'est pas silencieux.
             *
             * ⚠️ L'intention est REMISE a la position d'ecriture avant de
             * partir : sinon elle resterait en avance sur une ecriture qui
             * n'a jamais eu lieu, et le consommateur abandonnerait
             * indefiniment des reservations parfaitement valides. */
            intention_.store(ecr, std::memory_order_seq_cst);
            ajouter_saturant(nb_refus_verrou_, 1u);
            return false;
        }
    }

    /* --- faire de la place en ECARTANT les plus vieilles trames entieres --- */
    const uint32_t rejet_courant = rejet_.load(std::memory_order_relaxed);
    const uint32_t lecture_vue   = lecture_.load(std::memory_order_acquire);
    uint32_t debut = debut_vivant(ecr, rejet_courant, lecture_vue);

    if (avant(debut, cible)) {
        uint32_t nouveau = debut;
        while (avant(nouveau, cible)) {
            const uint32_t n = taille_trame_a(nouveau, ecr);
            if (n == 0u || n == TAILLE_DESYNC) {
                /* Impossible si l'invariant « le tampon ne contient que des
                 * trames entieres » tient. Si on arrive ici, c'est un defaut
                 * de programmation : on l'annonce et on arrete d'ecrire. */
                intention_.store(ecr, std::memory_order_seq_cst);
                signaler_desynchronisation();
                return false;
            }
            comptabiliser_ecart(nouveau, n);
            nouveau += n;
        }
        debut = nouveau;
    }

    /* ⚠️ `rejet_` SUIT TOUJOURS le debut des donnees vivantes, meme quand rien
     * n'a ete ecarte. Sans cette remise a jour, `rejet_` reste a 0 pendant tout
     * un run nominal et finit par s'ecarter de `lecture_` de plus de 2^31 —
     * voir debut_vivant() en tete de ce fichier. Le pas est toujours en avant :
     * `debut` est, par construction, au moins aussi recent que `rejet_courant`.
     * `rejet_` reste ecrit par le seul producteur, et reste sur une frontiere
     * de trame (soit la fin de la derniere trame ecartee, soit `lecture_`, que
     * le consommateur n'avance que par trames entieres). */
    if (debut != rejet_courant) {
        rejet_.store(debut, std::memory_order_release);
    }

    /* --- copie, en deux morceaux si la trame franchit la fin physique ----- */
    const uint32_t index   = ecr & masque_;
    const uint32_t contigu = capacite_ - index;
    if (taille_o <= contigu) {
        memcpy(&memoire_[index], trame_encodee, (size_t)taille_o);
    } else {
        memcpy(&memoire_[index], trame_encodee, (size_t)contigu);
        memcpy(&memoire_[0], &trame_encodee[contigu], (size_t)(taille_o - contigu));
    }

    /* Publication : a partir de cet instant le consommateur peut voir la
     * trame. La barriere de liberation garantit que la copie ci-dessus est
     * visible avant la nouvelle valeur de `ecriture_`. */
    ecriture_.store(fin_ecriture, std::memory_order_release);

    ajouter_saturant(nb_trames_publiees_, 1u);
    ajouter_saturant(nb_octets_publies_, taille_o);

    const uint32_t occupe = fin_ecriture - debut;
    const uint32_t pct = (uint32_t)(((uint64_t)occupe * 100u) / (uint64_t)capacite_);
    if (pct > remplissage_max_pct_.load(std::memory_order_relaxed)) {
        remplissage_max_pct_.store(pct, std::memory_order_relaxed);
    }
    return true;
}

bool Tampon::publier_trame(const AircTrame& trame)
{
    /* Tampon d'encodage sur la pile de la tache appelante : quelques centaines
     * d'octets, taille fixe, aucune allocation (CDC ENF-101). Il est local et
     * non membre pour que `publier_trame` reste reentrante — le coeur 1 peut
     * l'appeler depuis plusieurs contextes de tache. */
    uint8_t octets[AIRC_TRAME_MAX];
    const int n = airc_encoder_trame(&trame, octets, sizeof octets);
    if (n <= 0) {
        ajouter_saturant(nb_refus_trame_invalide_, 1u);
        return false;
    }
    return publier(octets, (uint32_t)n);
}

/* ===========================================================================
 *  CONSOMMATEUR — coeur 0
 * ========================================================================= */

uint32_t Tampon::reserver_bloc(const uint8_t** debut_sortie, uint32_t taille_max_o)
{
    if (debut_sortie == nullptr) {
        return 0u;
    }
    *debut_sortie = nullptr;

    if (memoire_ == nullptr || desync_.load(std::memory_order_acquire) != 0u) {
        return 0u;
    }
    if (verrou_actif_.load(std::memory_order_relaxed) != 0u) {
        /* Un bloc est deja en vol. C'est une erreur d'usage, pas un aleas :
         * liberer_bloc() doit suivre chaque reservation. */
        return 0u;
    }
    if (taille_max_o < (uint32_t)AIRC_TRAME_MAX) {
        /* Un bloc plus petit qu'une trame maximale pourrait ne jamais pouvoir
         * contenir la trame en tete de file : le tampon se figerait. */
        return 0u;
    }

    for (uint8_t essai = 0; essai < TAMPON_ESSAIS_RESERVATION; ++essai) {
        const uint32_t ecr = ecriture_.load(std::memory_order_acquire);
        const uint32_t rej = rejet_.load(std::memory_order_acquire);
        const uint32_t lec = lecture_.load(std::memory_order_relaxed);

        const uint32_t debut = debut_vivant(ecr, rej, lec);
        if (debut != lec) {
            /* Le producteur a ecrase des octets que nous n'avions pas encore
             * lus. On saute — et on le COMPTE : c'est ce trou-la que le pied de
             * run doit pouvoir chiffrer (CDC ENF-306).
             * ⚠️ `debut != lec` et non `avant(lec, rej)` : cf. debut_vivant().
             * L'ancienne forme comparait rejet_ a lecture_, et s'inversait au
             * dela de 2^31 d'ecart — elle RECULAIT alors `lecture_` et rendait
             * au journal des octets perimes comme s'ils etaient neufs. */
            ajouter_saturant(nb_trous_consommateur_, 1u);
            lecture_.store(debut, std::memory_order_release);
        }

        /* Retention de pre-declenchement : les derniers octets ecrits ne sont
         * pas consommables tant que le run n'a pas demarre (CDC EF-203). */
        const uint32_t fin_autorisee = ecr - retention_active_.load(std::memory_order_relaxed);
        if (!avant(debut, fin_autorisee)) {
            return 0u;   /* rien de consommable : cas nominal, pas une erreur */
        }

        uint32_t limite = fin_autorisee - debut;
        if (limite > taille_max_o) { limite = taille_max_o; }

        const uint32_t index   = debut & masque_;
        const uint32_t contigu = capacite_ - index;
        if (limite > contigu) { limite = contigu; }

        /* Decoupe sur une frontiere de trame : le journal ecrit des trames
         * entieres, jamais une trame coupee en deux blocs SD — un log tronque
         * en plein milieu d'une trame coute une trame de plus a l'analyse. */
        uint32_t n = 0u;
        uint32_t nb_trames = 0u;
        bool suspect = false;
        while (n < limite) {
            const uint32_t t = taille_trame_a(debut + n, fin_autorisee);
            if (t == TAILLE_DESYNC) { suspect = true; break; }
            if (t == 0u) { break; }
            if (n + t > limite) { break; }
            n += t;
            ++nb_trames;
        }

        /* Cas particulier : la trame de tete franchit la fin physique du
         * tampon. Elle ne peut pas etre rendue en place. */
        bool par_passage = false;
        if (n == 0u && !suspect) {
            const uint32_t t = taille_trame_a(debut, fin_autorisee);
            if (t != 0u && t != TAILLE_DESYNC && t <= taille_max_o) {
                n = t;
                nb_trames = 1u;
                par_passage = true;
            }
        }

        if (n == 0u) {
            /* Rien a rendre. Avant de conclure a une desynchronisation, il faut
             * verifier que ce n'est pas le producteur qui vient d'ecraser la
             * zone qu'on parcourait — auquel cas les octets lus etaient
             * simplement en train d'etre remplaces. */
            const uint32_t intention_vue = intention_.load(std::memory_order_seq_cst);
            const uint32_t limite_basse =
                debut_vivant(intention_vue,
                             rejet_.load(std::memory_order_seq_cst),
                             intention_vue - capacite_);
            if (avant(debut, limite_basse)) {
                ajouter_saturant(nb_abandons_reservation_, 1u);
                continue;
            }
            if (suspect) {
                signaler_desynchronisation();
            }
            return 0u;
        }

        /* --- echange de Dekker : publier le verrou, PUIS lire l'intention --- */
        verrou_debut_.store(debut, std::memory_order_relaxed);
        verrou_actif_.store(1u, std::memory_order_seq_cst);

        const uint32_t intention_vue = intention_.load(std::memory_order_seq_cst);
        const uint32_t limite_basse =
            debut_vivant(intention_vue,
                         rejet_.load(std::memory_order_seq_cst),
                         intention_vue - capacite_);
        if (avant(debut, limite_basse)) {
            /* Le producteur a ecrase, ou est en train d'ecraser, le debut de
             * notre bloc. On rend le verrou et on recommence sur des donnees
             * fraiches plutot que d'envoyer a la carte SD des octets dont on
             * n'est plus sur. */
            verrou_actif_.store(0u, std::memory_order_seq_cst);
            ajouter_saturant(nb_abandons_reservation_, 1u);
            continue;
        }

        /* A partir d'ici le bloc [debut, debut + n) est protege : le producteur
         * a vu le verrou, ou verra notre intention et renoncera. */
        if (par_passage) {
            const uint32_t premiere = capacite_ - index;
            memcpy(&bloc_passage_[0], &memoire_[index], (size_t)premiere);
            memcpy(&bloc_passage_[premiere], &memoire_[0], (size_t)(n - premiere));
            *debut_sortie = bloc_passage_;
        } else {
            *debut_sortie = &memoire_[index];
        }

        /* Avancee OPTIMISTE de la lecture : les octets sont consideres consommes
         * des maintenant, la protection du bloc en vol etant assuree par le
         * verrou et non par `lecture_`. Sans cela, le producteur ne pourrait
         * rien ecarter pendant les 40 ms d'une ecriture SD, et le tampon
         * refuserait les donnees NEUVES au lieu d'ecraser les VIEILLES — soit
         * l'inverse de la politique voulue (CDC EF-202, ENF-306). */
        lecture_.store(debut + n, std::memory_order_release);
        ajouter_saturant(nb_trames_consommees_, nb_trames);
        return n;
    }

    ajouter_saturant(nb_abandons_reservation_, 1u);
    return 0u;
}

void Tampon::liberer_bloc()
{
    verrou_actif_.store(0u, std::memory_order_seq_cst);
}

uint32_t Tampon::octets_disponibles() const
{
    if (memoire_ == nullptr) {
        return 0u;
    }
    const uint32_t ecr = ecriture_.load(std::memory_order_acquire);
    const uint32_t rej = rejet_.load(std::memory_order_acquire);
    const uint32_t lec = lecture_.load(std::memory_order_relaxed);
    const uint32_t debut = debut_vivant(ecr, rej, lec);
    const uint32_t fin_autorisee = ecr - retention_active_.load(std::memory_order_relaxed);
    return avant(debut, fin_autorisee) ? (fin_autorisee - debut) : 0u;
}

/* ===========================================================================
 *  Pre-declenchement — CDC EF-203
 * ========================================================================= */

void Tampon::armer_retention()
{
    retention_active_.store(retention_o_, std::memory_order_release);
}

void Tampon::liberer_retention()
{
    retention_active_.store(0u, std::memory_order_release);
}

uint32_t Tampon::pre_declenchement_garanti_s() const
{
    if (debit_nominal_o_s_ == 0u) {
        return 0u;
    }
    /* La retention est garantie tant que le tampon lui-meme ne s'ecrase pas :
     * la duree reellement tenue est donc bornee par la retention ET par la
     * capacite. On rend la plus petite des deux — jamais la plus flatteuse. */
    const uint32_t par_retention = retention_o_ / debit_nominal_o_s_;
    const uint32_t par_capacite  = capacite_ / debit_nominal_o_s_;
    return (par_retention < par_capacite) ? par_retention : par_capacite;
}

/* ===========================================================================
 *  Supervision
 * ========================================================================= */

uint8_t Tampon::remplissage_pct() const
{
    if (memoire_ == nullptr) {
        return 0u;
    }
    const uint32_t ecr = ecriture_.load(std::memory_order_acquire);
    const uint32_t rej = rejet_.load(std::memory_order_acquire);
    const uint32_t lec = lecture_.load(std::memory_order_relaxed);
    const uint32_t debut = debut_vivant(ecr, rej, lec);
    const uint32_t occupe = avant(debut, ecr) ? (ecr - debut) : 0u;
    const uint32_t pct = (uint32_t)(((uint64_t)occupe * 100u) / (uint64_t)capacite_);
    return (pct > 100u) ? 100u : (uint8_t)pct;
}

void Tampon::lire_stats(StatsTampon& sortie) const
{
    memset(&sortie, 0, sizeof sortie);
    if (memoire_ == nullptr) {
        return;
    }

    sortie.nb_trames_publiees      = nb_trames_publiees_.load(std::memory_order_relaxed);
    sortie.nb_octets_publies       = nb_octets_publies_.load(std::memory_order_relaxed);
    sortie.nb_trames_consommees    = nb_trames_consommees_.load(std::memory_order_relaxed);
    sortie.nb_trames_ecartees      = nb_trames_ecartees_.load(std::memory_order_relaxed);
    sortie.nb_octets_ecartes       = nb_octets_ecartes_.load(std::memory_order_relaxed);
    sortie.nb_echantillons_perdus  = nb_echantillons_perdus_.load(std::memory_order_relaxed);
    sortie.nb_refus_verrou         = nb_refus_verrou_.load(std::memory_order_relaxed);
    sortie.nb_refus_trame_invalide = nb_refus_trame_invalide_.load(std::memory_order_relaxed);
    sortie.nb_refus_desynchronise  = nb_refus_desynchronise_.load(std::memory_order_relaxed);
    sortie.nb_trous_consommateur   = nb_trous_consommateur_.load(std::memory_order_relaxed);
    sortie.nb_abandons_reservation = nb_abandons_reservation_.load(std::memory_order_relaxed);
    sortie.nb_desynchronisations   = nb_desynchronisations_.load(std::memory_order_relaxed);
    sortie.ecartees_type_inconnu   = ecartees_type_inconnu_.load(std::memory_order_relaxed);

    for (uint8_t i = 0; i < (uint8_t)AIRC_SRC_NB_MAX; ++i) {
        sortie.ecartees_par_source[i] = ecartees_par_source_[i].load(std::memory_order_relaxed);
    }

    const uint32_t ecr = ecriture_.load(std::memory_order_acquire);
    const uint32_t rej = rejet_.load(std::memory_order_acquire);
    const uint32_t lec = lecture_.load(std::memory_order_relaxed);
    const uint32_t debut = debut_vivant(ecr, rej, lec);

    sortie.octets_occupes     = avant(debut, ecr) ? (ecr - debut) : 0u;
    sortie.capacite_o         = capacite_;
    sortie.retention_o        = retention_active_.load(std::memory_order_relaxed);
    sortie.remplissage_pct    = remplissage_pct();
    const uint32_t pic = remplissage_max_pct_.load(std::memory_order_relaxed);
    sortie.remplissage_max_pct = (pic > 100u) ? 100u : (uint8_t)pic;
}

/* ===========================================================================
 *  CompteursSources
 * ========================================================================= */

int CompteursSources::index_de(uint8_t id_source)
{
    uint8_t nb = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb);
    if (nb > (uint8_t)AIRC_SRC_NB_MAX) { nb = (uint8_t)AIRC_SRC_NB_MAX; }
    for (uint8_t i = 0; i < nb; ++i) {
        if (table[i].id == id_source) { return (int)i; }
    }
    return -1;
}

void CompteursSources::enregistrer(uint8_t id_source, uint32_t nb_echantillons)
{
    const int index = index_de(id_source);
    if (index < 0) {
        return;   /* source hors registre : rien a compter, rien a inventer */
    }
    const uint32_t avant_ajout = cumul_[index].load(std::memory_order_relaxed);
    const uint32_t apres = avant_ajout + nb_echantillons;
    cumul_[index].store((apres < avant_ajout) ? 0xFFFFFFFFu : apres,
                        std::memory_order_relaxed);
}

uint32_t CompteursSources::lire(uint8_t id_source) const
{
    const int index = index_de(id_source);
    if (index < 0) {
        return 0u;
    }
    return cumul_[index].load(std::memory_order_relaxed);
}

void CompteursSources::reinitialiser()
{
    for (uint8_t i = 0; i < (uint8_t)AIRC_SRC_NB_MAX; ++i) {
        cumul_[i].store(0u, std::memory_order_relaxed);
    }
}

}  /* namespace airc */
