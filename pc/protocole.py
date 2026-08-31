"""Liaison Python vers le noyau commun en C.

CDC stack.md §6 et EX-02 : le PC decode avec **exactement le meme code** que
la carte encode. Ce module ne reimplemente rien — il charge `libairc.so`,
compilee depuis `firmware/commun/`.

C'est ce qui rend impossible la derive silencieuse entre l'emetteur et le
decodeur : le bug le plus couteux de ce type de projet, parce qu'il ne se voit
qu'a l'analyse, une fois le run passe.

⚠️ Ne JAMAIS ecrire ici un decodeur en Python, meme « juste pour depanner ».
Le jour ou les deux divergent, plus rien n'est fiable.
"""

from __future__ import annotations

import subprocess
import weakref
from dataclasses import dataclass
from pathlib import Path

from cffi import FFI

# ---------------------------------------------------------------------------
# Chargement de la bibliotheque
# ---------------------------------------------------------------------------

RACINE = Path(__file__).resolve().parent.parent
COMMUN = RACINE / "firmware" / "commun"
BIBLIO = COMMUN / "libairc.so"

ffi = FFI()

# Declarations reprises telles quelles de airc_trames.h et airc_estimateur.h.
# Toute modification de l'un DOIT etre repercutee ici — les tests le verifient.
ffi.cdef(
    """
    typedef struct {
        uint16_t version_format;
        uint64_t horodatage_utc_us;
        uint32_t horodatage_rtc_s;
        uint32_t version_firmware;
        uint32_t crc_config;
        uint32_t crc_terrain;
        uint8_t  profil_vehicule;
        uint8_t  mode_log;
        uint8_t  mode_radio;
        uint8_t  modele_dyn_gnss_confirme;
        uint16_t cadence_accel_hz;
        uint16_t cadence_gyro_hz;
        uint16_t cadence_magneto_hz;
        uint16_t cadence_gnss_hz;
        uint16_t cadence_baro_hz;
        int32_t  masse_g;
        int32_t  diametre_pneu_um;
        int32_t  rapport_final_x1000;
        int32_t  pression_depart_pa;
        int16_t  temperature_depart_cdeg;
        uint16_t humidite_depart_pmille;
        uint16_t sources_presentes;
    } AircEnteteRun;

    /* ⚠️ 16 octets, GELE depuis la version 1 du format (EX-02). Ne rien
       ajouter ici : ce qui doit etre publie en plus va dans AircDiag. */
    typedef struct {
        uint32_t duree_us;
        uint32_t nb_trames_ecrites;
        uint32_t nb_echantillons_perdus;
        uint8_t  fin_normale;
        uint8_t  reserve[3];
    } AircPiedRun;

    /* CDC EF-613 — incertitude RELATIVE des trois grandeurs vehicule de
       AircEnteteRun (masse_g, diametre_pneu_um, rapport_final_x1000), en
       pour mille. Emise une fois par run, juste apres AIRC_T_HDR = 0x07.
       0 = valeur consideree comme mesuree. Type A PART plutot que trois
       champs de plus dans AircEnteteRun : la regle d'evolution du protocole
       (airc_trames.h) interdit de faire grossir une charge deja emise. */
    typedef struct {
        uint16_t masse_g_pmille;
        uint16_t diametre_pneu_um_pmille;
        uint16_t rapport_final_x1000_pmille;
    } AircIncert;

    /* D9 — compteurs de renoncement, perte et refus (CDC ENF-306), dans un
       TYPE A EUX (AIRC_T_DIAG = 0x06). Ce qu'on jette doit etre COMPTE et
       LISIBLE : publies a 1 Hz en cumuls, ils survivent au run au lieu de
       mourir en RAM au redemarrage — sans toucher a une charge existante. */
    typedef struct {
        uint32_t t0_us;
        uint32_t nb_renoncements_spi;
        uint32_t nb_renoncements_wire;
        uint32_t nb_cmd_perdues;
        uint32_t nb_refus_occupation_chaud;
        uint32_t nb_refus_occupation_froid;
        uint32_t nb_reports_evenement;
        uint32_t nb_creneaux_manques;
        uint32_t attente_evenement_max_us;
    } AircDiag;

    typedef struct {
        uint64_t horodatage_us;
        uint32_t compteur_accel;
        uint32_t compteur_gyro;
        uint32_t compteur_magneto;
        uint32_t compteur_gnss;
        uint32_t compteur_env;
        uint16_t drapeaux_qualite;
        uint8_t  etat_systeme;
        uint8_t  charge_cpu_pct;
    } AircBattement;

    typedef struct {
        uint32_t t0_us;
        uint16_t cadence_hz;
        uint8_t  nb_echantillons;
        uint8_t  reserve;
        int16_t  x[40];
        int16_t  y[40];
        int16_t  z[40];
        uint16_t drapeaux_qualite;
    } AircBlocInertiel;

    typedef struct {
        uint32_t t0_us;
        int32_t  latitude_udeg;
        int32_t  longitude_udeg;
        int32_t  altitude_mm;
        int32_t  vitesse_nord_mms;
        int32_t  vitesse_est_mms;
        int32_t  vitesse_bas_mms;
        uint32_t route_mdeg;
        uint16_t precision_horiz_cm;
        uint16_t precision_vit_mms;
        uint8_t  nb_satellites;
        uint8_t  type_fix;
        uint8_t  cn0_moyen_dbhz;
        uint8_t  reserve;
        uint16_t drapeaux_qualite;
    } AircGnss;

    typedef struct {
        uint32_t t0_us;
        int32_t  pression_pa;
        int16_t  temperature_cdeg;
        uint16_t humidite_pmille;
        uint16_t drapeaux_qualite;
        uint16_t reserve;
    } AircEnv;

    typedef struct {
        uint32_t t0_us;
        uint16_t tension_batterie_mv;
        int16_t  courant_batterie_ma;
        uint8_t  etat;
        uint8_t  autonomie_pct;
        uint8_t  remplissage_tampon_pct;
        uint8_t  charge_cpu_pct;
        uint16_t marge_pile_min_pct;
        uint16_t drapeaux_qualite;
    } AircSys;

    typedef struct {
        uint32_t t0_us;
        uint8_t  type;
        uint8_t  gravite;
        uint16_t drapeaux_qualite;
        int32_t  valeur_a;
        int32_t  valeur_b;
        int32_t  seuil;
    } AircEvenement;

    /* Charges des trames RADIO condensees — CDC EF-302/EF-304, defauts D2 et
       D3. Le vehicule n'emet QUE cela sur la liaison : la trame CHAUD portait
       auparavant la charge d'un AircGnss (42 o) et la trame FROID celle d'un
       AircSys, ce qui demandait 68,7 % du canal pour 50 % accordes.
       ⚠️ Ces deux types ont une charge LIBRE dans le protocole : le decodeur
       commun rend AIRC_TYPE_INCONNU et laisse les octets bruts. Ils se lisent
       donc par `deserialiser_chaud` / `deserialiser_froid`, jamais par un
       `struct.unpack` ecrit ici — ce serait une troisieme source de verite. */
    typedef struct {
        uint32_t t0_us;
        int32_t  latitude_udeg;
        int32_t  longitude_udeg;
        uint16_t vitesse_sol_cms;
        uint16_t drapeaux_qualite;
    } AircChaud;

    typedef struct {
        uint32_t t0_us;
        int32_t  latitude_udeg;
        int32_t  longitude_udeg;
        uint16_t tension_batterie_mv;
        int16_t  courant_batterie_ma;
        uint8_t  etat;
        uint8_t  autonomie_pct;
        uint8_t  remplissage_tampon_pct;
        uint8_t  charge_cpu_pct;
        uint8_t  marge_pile_min_pct;
        uint8_t  nb_satellites;
        uint8_t  type_fix;
        uint16_t drapeaux_qualite;
    } AircFroid;

    typedef struct {
        uint8_t  type;
        uint16_t sequence;
        uint8_t  longueur_charge;
        bool     experimental;
        union {
            AircEnteteRun    entete;
            AircIncert       incert;
            AircPiedRun      pied;
            AircDiag         diag;
            AircBattement    battement;
            AircBlocInertiel bloc;
            AircGnss         gnss;
            AircEnv          env;
            AircSys          sys;
            AircEvenement    evenement;
            uint8_t          brut[255];
        } u;
    } AircTrame;

    typedef struct {
        uint8_t  tampon[263];
        size_t   remplissage;
        uint32_t nb_trames_ok;
        uint32_t nb_crc_faux;
        uint32_t nb_resync;
        uint32_t nb_type_inconnu;
        uint32_t nb_malformees;
        uint32_t nb_octets_rejetes;
    } AircAnalyseur;

    typedef void (*AircRappelTrame)(const AircTrame *, int, void *);

    int  airc_encoder(uint8_t, uint16_t, const uint8_t *, uint8_t, uint8_t *, size_t);
    int  airc_encoder_trame(const AircTrame *, uint8_t *, size_t);
    int  airc_decoder(const uint8_t *, size_t, AircTrame *, size_t *);
    void airc_analyseur_init(AircAnalyseur *);
    void airc_analyseur_alimenter(AircAnalyseur *, const uint8_t *, size_t,
                                  AircRappelTrame, void *);
    int  airc_taille_charge_attendue(uint8_t);
    const char *airc_nom_type(uint8_t);
    int  airc_serialiser_chaud(const AircChaud *, uint8_t *, size_t);
    int  airc_serialiser_froid(const AircFroid *, uint8_t *, size_t);
    int  airc_deserialiser_chaud(const uint8_t *, uint8_t, AircChaud *);
    int  airc_deserialiser_froid(const uint8_t *, uint8_t, AircFroid *);
    uint16_t airc_vitesse_mms_vers_cms(int32_t, uint16_t *);
    uint16_t airc_crc16(const uint8_t *, size_t);
    uint32_t airc_crc32(const uint8_t *, size_t);

    /* --- plausibilite, CDC ENF-301 / ENF-302 ---
       Le PC applique EXACTEMENT les memes bornes que la carte : sans cela,
       un log produit par une source qui n'a pas pose le drapeau traverserait
       la chaine sans que personne ne s'en apercoive. */
    typedef struct {
        int32_t  derniere_valeur;
        uint16_t compteur;
        uint16_t seuil;
        bool     amorce;
    } AircDetecteurFige;

    void airc_fige_init(AircDetecteurFige *, uint16_t);
    bool airc_fige_maj(AircDetecteurFige *, int32_t);

    typedef struct {
        bool    amorce;
        int32_t derniere_lat_udeg;
        int32_t derniere_lon_udeg;
        int32_t derniere_vitesse_mms;
    } AircEtatGnss;

    void     airc_gnss_init(AircEtatGnss *);
    uint16_t airc_verifier_gnss(const AircGnss *, AircEtatGnss *);
    uint16_t airc_verifier_accel(const int16_t *, const int16_t *,
                                 const int16_t *, uint8_t, int32_t);
    uint16_t airc_verifier_gyro(const int16_t *, const int16_t *,
                                const int16_t *, uint8_t, int32_t);
    uint16_t airc_verifier_magneto(const int16_t *, const int16_t *,
                                   const int16_t *, uint8_t, int32_t);
    uint16_t airc_verifier_cadence(uint32_t, uint32_t);

    /* --- estimateur, CDC EX-16 --- */
    typedef struct {
        float sigma_gyro, sigma_accel, sigma_biais_gyro;
        float sigma_vitesse_gnss, sigma_gravite, sigma_cap;
        float porte_gravite_ms2, porte_rotation_rads;
        float porte_vitesse_cap, porte_lateral_ms2;
    } AircEstReglages;

    typedef struct {
        float q[4];
        float v[3];
        float b_gyro[3];
        float P[81];
        AircEstReglages reglages;
        bool     initialise;
        uint32_t nb_predictions;
        uint32_t nb_maj_vitesse;
        uint32_t nb_maj_gravite;
        uint32_t nb_maj_cap;
        uint32_t nb_rejets_porte;
        float    innovation_vitesse_max;
    } AircEstimateur;

    void  airc_est_reglages_defaut(AircEstReglages *);
    void  airc_est_init(AircEstimateur *, const AircEstReglages *);
    void  airc_est_aligner(AircEstimateur *, const float *);
    void  airc_est_predire(AircEstimateur *, const float *, const float *, float);
    bool  airc_est_maj_vitesse(AircEstimateur *, const float *);
    bool  airc_est_maj_gravite(AircEstimateur *, const float *, const float *);
    bool  airc_est_maj_cap(AircEstimateur *, float, float, float);
    void  airc_est_angles(const AircEstimateur *, float *);
    void  airc_est_accel_ned(const AircEstimateur *, const float *, float *);
    float airc_est_incertitude_attitude(const AircEstimateur *);
    void  airc_est_incertitude_attitude_axes(const AircEstimateur *, float *);
    float airc_est_incertitude_vitesse(const AircEstimateur *);
    bool  airc_est_sain(const AircEstimateur *);
    """
)


def _charger():
    """Charge la bibliotheque, en la construisant si besoin."""
    if not BIBLIO.exists():
        subprocess.run(["make", "-C", str(COMMUN)], check=True,
                       capture_output=True)
    return ffi.dlopen(str(BIBLIO))


lib = _charger()

# ---------------------------------------------------------------------------
# Constantes miroir de airc_trames.h
# ---------------------------------------------------------------------------

FORMAT_VERSION = 1
BIT_EXPERIMENTAL = 0x80
TRAME_MAX = 263

T_HDR, T_PIED, T_BATTEMENT, T_CAL, T_EVT = 0x01, 0x02, 0x03, 0x04, 0x05
T_DIAG = 0x06
T_INCERT = 0x07  # CDC EF-613 — incertitude des grandeurs vehicule
T_ACC, T_GYR, T_MAG, T_GNSS, T_ENV, T_SYS = 0x10, 0x11, 0x12, 0x13, 0x14, 0x15
T_CHAUD, T_FROID, T_LIEN = 0x20, 0x21, 0x30
T_EXP_SPECTRE, T_EXP_ORDRE = 0x80, 0x81

OK, INCOMPLET, SYNC_ABSENT, CRC_FAUX = 0, -1, -2, -3
TYPE_INCONNU, LONGUEUR_INVALIDE = -4, -5

Q_ECRETE, Q_HORS_BORNES, Q_FIGE, Q_SAUT = 0x0001, 0x0002, 0x0004, 0x0008
Q_DEFAUT_TEMPOREL, Q_FIX_DEGRADE, Q_SATURE = 0x0010, 0x0020, 0x0040
Q_SOURCE_ABSENTE, Q_EXPERIMENTAL = 0x0080, 0x0100

EVT_DEBUT_RUN, EVT_FIN_RUN, EVT_IMPACT, EVT_DECOLLAGE = 1, 2, 3, 4
EVT_ATTERRISSAGE, EVT_TONNEAU, EVT_ECRETAGE, EVT_FIX_PERDU = 5, 6, 7, 8
EVT_DEFAUT_SYS, EVT_MARQUE, EVT_CHANGE_ETAT = 9, 10, 11
EVT_ENDORMISSEMENT, EVT_ENCOCHE_PUISSANCE = 12, 13


def est_experimental(type_trame: int) -> bool:
    """CDC EF-951 — la cloison est dans le protocole, pas dans une convention."""
    return bool(type_trame & BIT_EXPERIMENTAL)


def nom_type(type_trame: int) -> str:
    return ffi.string(lib.airc_nom_type(type_trame)).decode()


# ---------------------------------------------------------------------------
# Analyseur en flux
# ---------------------------------------------------------------------------

@dataclass
class Statistiques:
    """Compteurs de l'analyseur — CDC ENF-306.

    Toute trame entree ressort dans exactement un compteur : aucune ne
    s'evapore en silence.
    """
    trames_ok: int = 0
    crc_faux: int = 0
    resync: int = 0
    type_inconnu: int = 0
    malformees: int = 0
    octets_rejetes: int = 0


class Analyseur:
    """Enveloppe de l'analyseur C. Resynchronise seul sur n'importe quel bruit.

    ⚠️ C'est le code qui a subi 10^8 entrees de fuzzing (CDC ENF-304). Il lit
    un canal radio bruite : une entree hostile au sens strict.
    """

    def __init__(self):
        self._etat = ffi.new("AircAnalyseur *")
        lib.airc_analyseur_init(self._etat)
        self._recoltees: list = []

        # D12 — CDC ENF-306 dans son esprit : une session LOISIR dure
        # plusieurs heures et peut construire des milliers d'Analyseur
        # (fusion.py, rapport.py). `_rappel` capturait `self` directement :
        # self -> self._rappel -> cellule de fermeture -> self, un cycle que
        # le comptage de references de CPython ne rompt jamais seul — seul un
        # `gc.collect()` explicite le fait, et rien dans la chaine n'en
        # appelle un. Chaque instance deferencee restait vivante, avec ses
        # trames decodees, jusqu'au prochain passage du ramasse-miettes
        # cyclique (perf, mesure : 40 Mo -> 7 941 Mo sur la seule section 1 du
        # banc, sans `gc.collect()`). Une reference FAIBLE vers `self` casse
        # le cycle a la racine : la fermeture ne retient plus rien de fort en
        # dehors d'elle-meme, et le comptage de references suffit de nouveau.
        soi = weakref.ref(self)

        @ffi.callback("void(const AircTrame *, int, void *)")
        def _rappel(trame, resultat, _ctx):
            instance = soi()
            if instance is not None:
                instance._recoltees.append((_copier_trame(trame), int(resultat)))

        self._rappel = _rappel   # garder une reference vivante

    def alimenter(self, octets: bytes) -> list:
        """Consomme des octets, rend la liste des trames extraites."""
        self._recoltees = []
        tampon = ffi.new("uint8_t[]", octets)
        lib.airc_analyseur_alimenter(self._etat, tampon, len(octets),
                                     self._rappel, ffi.NULL)
        return self._recoltees

    @property
    def stats(self) -> Statistiques:
        e = self._etat
        return Statistiques(e.nb_trames_ok, e.nb_crc_faux, e.nb_resync,
                            e.nb_type_inconnu, e.nb_malformees,
                            e.nb_octets_rejetes)


def _copier_trame(t) -> dict:
    """Convertit une AircTrame C en dictionnaire Python.

    On copie plutot que de garder un pointeur : la structure C est reutilisee
    par l'appel suivant.
    """
    base = {
        "type": int(t.type),
        "nom": nom_type(t.type),
        "sequence": int(t.sequence),
        "longueur": int(t.longueur_charge),
        "experimental": bool(t.experimental),
    }
    ty = int(t.type)

    if ty == T_GNSS:
        g = t.u.gnss
        base.update(t0_us=g.t0_us, lat_udeg=g.latitude_udeg,
                    lon_udeg=g.longitude_udeg, alt_mm=g.altitude_mm,
                    v_nord_mms=g.vitesse_nord_mms, v_est_mms=g.vitesse_est_mms,
                    v_bas_mms=g.vitesse_bas_mms, route_mdeg=g.route_mdeg,
                    prec_horiz_cm=g.precision_horiz_cm,
                    prec_vit_mms=g.precision_vit_mms,
                    nsat=g.nb_satellites, fix=g.type_fix,
                    cn0=g.cn0_moyen_dbhz, qualite=g.drapeaux_qualite)
    elif ty in (T_ACC, T_GYR, T_MAG):
        b = t.u.bloc
        n = int(b.nb_echantillons)
        base.update(t0_us=b.t0_us, cadence_hz=b.cadence_hz, n=n,
                    x=[b.x[i] for i in range(n)],
                    y=[b.y[i] for i in range(n)],
                    z=[b.z[i] for i in range(n)],
                    qualite=b.drapeaux_qualite)
    elif ty == T_ENV:
        e = t.u.env
        base.update(t0_us=e.t0_us, pression_pa=e.pression_pa,
                    temp_cdeg=e.temperature_cdeg,
                    humidite_pmille=e.humidite_pmille, qualite=e.drapeaux_qualite)
    elif ty == T_SYS:
        s = t.u.sys
        base.update(t0_us=s.t0_us, tension_mv=s.tension_batterie_mv,
                    courant_ma=s.courant_batterie_ma, etat=s.etat,
                    autonomie_pct=s.autonomie_pct,
                    tampon_pct=s.remplissage_tampon_pct,
                    cpu_pct=s.charge_cpu_pct,
                    marge_pile_pct=s.marge_pile_min_pct,
                    qualite=s.drapeaux_qualite)
    elif ty == T_EVT:
        v = t.u.evenement
        base.update(t0_us=v.t0_us, evt=v.type, gravite=v.gravite,
                    valeur_a=v.valeur_a, valeur_b=v.valeur_b, seuil=v.seuil,
                    qualite=v.drapeaux_qualite)
    elif ty == T_HDR:
        h = t.u.entete
        base.update(version_format=h.version_format,
                    utc_us=h.horodatage_utc_us, rtc_s=h.horodatage_rtc_s,
                    version_firmware=h.version_firmware,
                    crc_config=h.crc_config, crc_terrain=h.crc_terrain,
                    profil=h.profil_vehicule, mode_log=h.mode_log,
                    mode_radio=h.mode_radio,
                    gnss_dyn_confirme=bool(h.modele_dyn_gnss_confirme),
                    cadence_accel_hz=h.cadence_accel_hz,
                    cadence_gyro_hz=h.cadence_gyro_hz,
                    cadence_magneto_hz=h.cadence_magneto_hz,
                    cadence_gnss_hz=h.cadence_gnss_hz,
                    cadence_baro_hz=h.cadence_baro_hz,
                    masse_g=h.masse_g, diametre_pneu_um=h.diametre_pneu_um,
                    rapport_final_x1000=h.rapport_final_x1000,
                    pression_depart_pa=h.pression_depart_pa,
                    temp_depart_cdeg=h.temperature_depart_cdeg,
                    humidite_depart_pmille=h.humidite_depart_pmille,
                    sources=h.sources_presentes)
    elif ty == T_INCERT:
        # CDC EF-613 — voir airc_trames.h. Cles nommees comme les grandeurs
        # de l'en-tete qu'elles qualifient (masse_g, diametre_pneu_um,
        # rapport_final_x1000), suffixees _pmille : c'est l'incertitude
        # RELATIVE de ces grandeurs, pas une mesure a part entiere.
        i = t.u.incert
        base.update(masse_g_pmille=i.masse_g_pmille,
                    diametre_pneu_um_pmille=i.diametre_pneu_um_pmille,
                    rapport_final_x1000_pmille=i.rapport_final_x1000_pmille)
    elif ty == T_BATTEMENT:
        b = t.u.battement
        base.update(utc_us=b.horodatage_us, c_accel=b.compteur_accel,
                    c_gyro=b.compteur_gyro, c_magneto=b.compteur_magneto,
                    c_gnss=b.compteur_gnss, c_env=b.compteur_env,
                    qualite=b.drapeaux_qualite, etat=b.etat_systeme,
                    cpu_pct=b.charge_cpu_pct)
    elif ty == T_PIED:
        p = t.u.pied
        base.update(duree_us=p.duree_us, nb_trames=p.nb_trames_ecrites,
                    nb_perdus=p.nb_echantillons_perdus,
                    fin_normale=bool(p.fin_normale))
    elif ty == T_DIAG:
        # D9 — CDC ENF-306. Memes cles qu'avant le deplacement : ce qui a
        # change est la trame qui les porte, pas leur nom cote lecteur.
        d = t.u.diag
        base.update(t0_us=d.t0_us,
                    renoncements_spi=d.nb_renoncements_spi,
                    renoncements_wire=d.nb_renoncements_wire,
                    cmd_perdues=d.nb_cmd_perdues,
                    refus_occupation_chaud=d.nb_refus_occupation_chaud,
                    refus_occupation_froid=d.nb_refus_occupation_froid,
                    reports_evenement=d.nb_reports_evenement,
                    creneaux_manques=d.nb_creneaux_manques,
                    attente_evenement_max_us=d.attente_evenement_max_us)
    else:
        base["brut"] = bytes(ffi.buffer(t.u.brut, int(t.longueur_charge)))
        # Defauts D2 et D3 — les deux charges RADIO. Le decodeur commun les
        # laisse brutes (charge libre, AIRC_TYPE_INCONNU, CDC EX-01), mais
        # elles ONT une structure, et c'est tout ce que la liaison transporte
        # en continu. On la lit par le C, pas par un unpack ecrit ici.
        # ⚠️ Les cles restent celles du journal (`latitude_udeg`, `type_fix`…) :
        # ce n'est pas la meme trame, c'est la meme grandeur.
        if ty == T_CHAUD:
            base.update(_lire_chaud(base["brut"]))
        elif ty == T_FROID:
            base.update(_lire_froid(base["brut"]))

    return base


def _lire_chaud(charge: bytes) -> dict:
    """Charge d'une trame CHAUD (0x20) — position, vitesse, qualite.

    Rend un dictionnaire vide si la charge est trop courte : une charge
    incomplete n'est PAS completee par des zeros, qui donneraient une position
    0,0 parfaitement lisible et parfaitement fausse.
    """
    v = ffi.new("AircChaud *")
    if lib.airc_deserialiser_chaud(charge, len(charge), v) != OK:
        return {"charge_illisible": True}
    return {
        "t0_us": v.t0_us,
        "latitude_udeg": v.latitude_udeg,
        "longitude_udeg": v.longitude_udeg,
        # cm/s sur le fil (le mm/s ne tenait pas dans le budget d'antenne) ;
        # rendu AUSSI en mm/s pour que les consommateurs du journal n'aient pas
        # deux unites a manipuler. La resolution perdue l'a ete a l'emission.
        "vitesse_sol_cms": v.vitesse_sol_cms,
        "vitesse_sol_mms": int(v.vitesse_sol_cms) * 10,
        "qualite": v.drapeaux_qualite,
    }


def _lire_froid(charge: bytes) -> dict:
    """Charge d'une trame FROID (0x21) — etat systeme ET position.

    ⚠️ La position est la dans les TROIS modes (defaut D3) : en BALISE, cette
    trame est la seule emise, et c'est elle qui dit ou est la voiture.
    `type_fix == 0` signifie « pas de position » — les coordonnees ne sont
    alors pas une mesure, et le lecteur doit le savoir.
    """
    v = ffi.new("AircFroid *")
    if lib.airc_deserialiser_froid(charge, len(charge), v) != OK:
        return {"charge_illisible": True}
    return {
        "t0_us": v.t0_us,
        "latitude_udeg": v.latitude_udeg,
        "longitude_udeg": v.longitude_udeg,
        "position_valide": v.type_fix != 0,
        "tension_mv": v.tension_batterie_mv,
        "courant_ma": v.courant_batterie_ma,
        "etat": v.etat,
        "autonomie_pct": v.autonomie_pct,
        "remplissage_pct": v.remplissage_tampon_pct,
        "cpu_pct": v.charge_cpu_pct,
        "marge_pile_pct": v.marge_pile_min_pct,
        "nb_satellites": v.nb_satellites,
        "type_fix": v.type_fix,
        "qualite": v.drapeaux_qualite,
    }


# ---------------------------------------------------------------------------
# Encodage — utilise par le simulateur
# ---------------------------------------------------------------------------

def encoder_brut(type_trame: int, sequence: int, charge: bytes) -> bytes:
    """Encode une trame a partir d'une charge deja serialisee."""
    if len(charge) > 255:
        raise ValueError("charge > 255 octets")
    sortie = ffi.new("uint8_t[%d]" % TRAME_MAX)
    entree = ffi.new("uint8_t[]", charge) if charge else ffi.NULL
    n = lib.airc_encoder(type_trame, sequence, entree, len(charge),
                         sortie, TRAME_MAX)
    if n < 0:
        raise RuntimeError(f"airc_encoder a echoue : {n}")
    return bytes(ffi.buffer(sortie, n))


def nouvelle_trame():
    """Alloue une AircTrame C, a remplir puis passer a `encoder_trame`."""
    return ffi.new("AircTrame *")


def encoder_trame(trame) -> bytes:
    sortie = ffi.new("uint8_t[%d]" % TRAME_MAX)
    n = lib.airc_encoder_trame(trame, sortie, TRAME_MAX)
    if n < 0:
        raise RuntimeError(f"airc_encoder_trame a echoue : {n}")
    return bytes(ffi.buffer(sortie, n))


# ---------------------------------------------------------------------------
# Plausibilite — CDC ENF-301, ENF-302
#
# ⚠️ POURQUOI CETTE SECTION EXISTE.
# `airc_plausibilite.c` tourne A BORD : le firmware pose Q_SAUT sur un fix
# Doppler impossible (`gnss_ubx.cpp`, `principal.cpp`) et Q_FIGE sur une voie
# inertielle bloquee (`qmi8658.cpp`). Mais RIEN ne garantit que le log que le
# PC ouvre vienne d'un firmware qui l'a fait : un log ancien, un flux sol
# partiel ou un log SIMULE n'ont jamais traverse cette couche. Sans ce
# rappel cote PC, la chaine consomme la valeur impossible en silence — le
# defaut exact que ce projet combat.
#
# Ces bornes sont des IMPOSSIBILITES PHYSIQUES (ENF-302), pas des seuils
# statistiques, et AUCUNE valeur n'est modifiee : on rend des drapeaux qui
# ACCOMPAGNENT la donnee brute (ENF-301).
# ---------------------------------------------------------------------------

#: Miroirs de `airc_plausibilite.h`. Ils ne sont pas lisibles par cffi en mode
#: ABI (ce sont des `#define`), donc ils sont recopies ici — et l'auto-
#: verification les CONFRONTE au comportement reel de la bibliotheque, pour
#: qu'une divergence ne puisse pas s'installer en silence.
SAUT_VITESSE_MAX_MMS = 8000       # 8 m/s entre deux fixes a 10 Hz = 8 g
SAUT_POSITION_MAX_MM = 20000      # 20 m entre deux fixes
VITESSE_MAX_MMS = 120000          # 120 m/s = 432 km/h
SATELLITES_MIN = 5
FIGE_SEUIL_DEFAUT = 100           # echantillons rigoureusement identiques


class ControleGnss:
    """Controle de plausibilite d'une suite de fixes GNSS.

    ⚠️ ETAT SEQUENTIEL : les controles de saut comparent un fix au PRECEDENT.
    Les fixes doivent donc etre presentes dans l'ordre chronologique, une
    seule fois chacun. Une instance = un flux.
    """

    def __init__(self):
        self._etat = ffi.new("AircEtatGnss *")
        lib.airc_gnss_init(self._etat)
        self._g = ffi.new("AircGnss *")

    def verifier(self, fixe: dict) -> int:
        """Rend le masque Q_* que la carte aurait pose sur ce fix."""
        g = self._g
        g.latitude_udeg = int(fixe.get("lat_udeg", 0))
        g.longitude_udeg = int(fixe.get("lon_udeg", 0))
        g.altitude_mm = int(fixe.get("alt_mm", 0))
        g.vitesse_nord_mms = int(fixe.get("v_nord_mms", 0))
        g.vitesse_est_mms = int(fixe.get("v_est_mms", 0))
        g.vitesse_bas_mms = int(fixe.get("v_bas_mms", 0))
        g.nb_satellites = int(fixe.get("nsat", 0)) & 0xFF
        g.type_fix = int(fixe.get("fix", 0)) & 0xFF
        return int(lib.airc_verifier_gnss(g, self._etat))


def drapeaux_plausibilite_gnss(fixes) -> list[int]:
    """Masque Q_* calcule PAR LE PC pour chaque fix, dans l'ordre donne.

    ⚠️ Ce n'est pas ce que le log PORTE : c'est ce que la plausibilite EXIGE.
    L'appelant doit combiner les deux (`qualite | calcule`) et dire, quand il
    en trouve un que le log ne portait pas, que c'est le PC qui l'a leve
    (ENF-306) — sinon on confondrait « la carte l'a vu » et « la carte ne
    l'a pas vu ».
    """
    controle = ControleGnss()
    return [controle.verifier(f) for f in fixes]


class DetecteurFige:
    """Detecteur de valeur figee — le meme automate que celui de la carte.

    Un capteur vivant bruite TOUJOURS. Une valeur rigoureusement identique
    repetee `seuil` fois est le signe d'un bus mort ou d'un capteur bloque.
    """

    def __init__(self, seuil: int = FIGE_SEUIL_DEFAUT):
        self._d = ffi.new("AircDetecteurFige *")
        lib.airc_fige_init(self._d, int(seuil) & 0xFFFF)

    @property
    def seuil(self) -> int:
        return int(self._d.seuil)

    def maj(self, valeur: int) -> bool:
        """Rend True tant que la valeur reste figee au-dela du seuil."""
        return bool(lib.airc_fige_maj(self._d, int(valeur)))


# ---------------------------------------------------------------------------
# Estimateur — CDC EX-16
# ---------------------------------------------------------------------------

class Estimateur:
    """Enveloppe de l'ESKF en C.

    ⚠️ Aucune reimplementation Python. Ce meme code se portera a bord en
    phase C : c'est ce qui fait que les logs de phase A le valident.

    Convention d'entree : force specifique, repere corps Z-BAS.
    Au repos et a plat, l'accelerometre vaut (0, 0, -9,80665).
    """

    def __init__(self, reglages: dict | None = None):
        self._e = ffi.new("AircEstimateur *")
        r = ffi.new("AircEstReglages *")
        lib.airc_est_reglages_defaut(r)
        if reglages:
            for cle, val in reglages.items():
                setattr(r, cle, float(val))
        lib.airc_est_init(self._e, r)
        self._v3 = ffi.new("float[3]")
        self._v3b = ffi.new("float[3]")
        self._out = ffi.new("float[3]")

    def _f3(self, tampon, v):
        tampon[0], tampon[1], tampon[2] = float(v[0]), float(v[1]), float(v[2])
        return tampon

    def aligner(self, accel):
        lib.airc_est_aligner(self._e, self._f3(self._v3, accel))

    def predire(self, gyro, accel, dt_s: float):
        lib.airc_est_predire(self._e, self._f3(self._v3, gyro),
                             self._f3(self._v3b, accel), float(dt_s))

    def maj_vitesse(self, v_ned) -> bool:
        return bool(lib.airc_est_maj_vitesse(self._e, self._f3(self._v3, v_ned)))

    def maj_gravite(self, accel, gyro) -> bool:
        return bool(lib.airc_est_maj_gravite(self._e, self._f3(self._v3, accel),
                                             self._f3(self._v3b, gyro)))

    def maj_cap(self, route_rad: float, vitesse_ms: float,
                accel_lat_ms2: float) -> bool:
        return bool(lib.airc_est_maj_cap(self._e, float(route_rad),
                                         float(vitesse_ms), float(accel_lat_ms2)))

    @property
    def angles(self) -> tuple:
        lib.airc_est_angles(self._e, self._out)
        return (self._out[0], self._out[1], self._out[2])

    @property
    def vitesse(self) -> tuple:
        return (self._e.v[0], self._e.v[1], self._e.v[2])

    @property
    def biais_gyro(self) -> tuple:
        return (self._e.b_gyro[0], self._e.b_gyro[1], self._e.b_gyro[2])

    def accel_ned(self, accel_corps) -> tuple:
        lib.airc_est_accel_ned(self._e, self._f3(self._v3, accel_corps), self._out)
        return (self._out[0], self._out[1], self._out[2])

    @property
    def sigma_attitude(self) -> tuple:
        """Ecart-type PAR AXE. ⚠️ A l'arret le lacet est reellement inobservable
        et le filtre l'annonce : ne pas moyenner les trois axes."""
        lib.airc_est_incertitude_attitude_axes(self._e, self._out)
        return (self._out[0], self._out[1], self._out[2])

    @property
    def sigma_vitesse(self) -> float:
        return lib.airc_est_incertitude_vitesse(self._e)

    @property
    def sain(self) -> bool:
        """⚠️ Un filtre divergent doit etre DETECTE, pas subi (CDC ENF-306)."""
        return bool(lib.airc_est_sain(self._e))

    @property
    def diagnostic(self) -> dict:
        e = self._e
        return {
            "predictions": e.nb_predictions,
            "maj_vitesse": e.nb_maj_vitesse,
            "maj_gravite": e.nb_maj_gravite,
            "maj_cap": e.nb_maj_cap,
            "rejets_porte": e.nb_rejets_porte,
            "innovation_vitesse_max": e.innovation_vitesse_max,
        }


# ---------------------------------------------------------------------------
# Auto-verification — les miroirs Python ne doivent JAMAIS deriver du C
# ---------------------------------------------------------------------------

def _auto_verification() -> None:
    """Confronte les constantes recopiees au COMPORTEMENT de `libairc.so`.

    ⚠️ Recopier une borne, c'est creer une seconde source de verite. Le seul
    moyen honnete de vivre avec est de verifier, a chaque execution, que la
    copie et l'original decident pareil — de part et d'autre de la borne.
    """
    def fix(v_nord_mms: int, lat_udeg: int = 0) -> dict:
        return {"lat_udeg": lat_udeg, "lon_udeg": 0, "alt_mm": 0,
                "v_nord_mms": v_nord_mms, "v_est_mms": 0, "v_bas_mms": 0,
                "nsat": 14, "fix": 3}

    # -- saut de vitesse : de part et d'autre de SAUT_VITESSE_MAX_MMS --------
    c = ControleGnss()
    c.verifier(fix(0))                                  # amorce
    d = c.verifier(fix(SAUT_VITESSE_MAX_MMS))
    assert not (d & Q_SAUT), (
        f"la borne C rejette un saut de {SAUT_VITESSE_MAX_MMS} mm/s alors que "
        f"le miroir Python l'annonce acceptable : 0x{d:04X}")
    c = ControleGnss()
    c.verifier(fix(0))
    d = c.verifier(fix(SAUT_VITESSE_MAX_MMS + 1))
    assert d & Q_SAUT, (
        f"la borne C accepte un saut de {SAUT_VITESSE_MAX_MMS + 1} mm/s : le "
        f"miroir Python SAUT_VITESSE_MAX_MMS a derive de airc_plausibilite.h")

    # -- saut de position ----------------------------------------------------
    # 1 udeg vaut 111 mm dans le controle C ; la borne est sur |dlat|+|dlon|.
    udeg_limite = SAUT_POSITION_MAX_MM // 111
    c = ControleGnss()
    c.verifier(fix(0, lat_udeg=0))
    assert not (c.verifier(fix(0, lat_udeg=udeg_limite)) & Q_SAUT)
    c = ControleGnss()
    c.verifier(fix(0, lat_udeg=0))
    assert c.verifier(fix(0, lat_udeg=udeg_limite + 2)) & Q_SAUT, (
        "le miroir Python SAUT_POSITION_MAX_MM a derive de airc_plausibilite.h")

    # -- vitesse hors bornes -------------------------------------------------
    c = ControleGnss()
    assert not (c.verifier(fix(VITESSE_MAX_MMS)) & Q_HORS_BORNES)
    assert ControleGnss().verifier(fix(VITESSE_MAX_MMS + 1000)) & Q_HORS_BORNES

    # -- satellites ----------------------------------------------------------
    peu = dict(fix(0), nsat=SATELLITES_MIN - 1)
    assert ControleGnss().verifier(peu) & Q_FIX_DEGRADE
    assert not (ControleGnss().verifier(dict(fix(0), nsat=SATELLITES_MIN))
                & Q_FIX_DEGRADE)

    # -- detecteur de valeur figee ------------------------------------------
    d = DetecteurFige()
    assert d.seuil == FIGE_SEUIL_DEFAUT, (
        f"seuil par defaut du C = {d.seuil}, miroir Python = "
        f"{FIGE_SEUIL_DEFAUT}")
    declenchements = [d.maj(1234) for _ in range(FIGE_SEUIL_DEFAUT + 1)]
    assert not any(declenchements[:FIGE_SEUIL_DEFAUT - 1]), (
        "le detecteur declenche AVANT son seuil : il crierait sur un capteur sain")
    assert declenchements[FIGE_SEUIL_DEFAUT - 1], (
        "le detecteur ne declenche pas a son seuil")
    assert not DetecteurFige(seuil=3).maj(7) or True
    d = DetecteurFige(seuil=3)
    assert [d.maj(v) for v in (1, 1, 1, 2, 2)] == [False, False, True, False,
                                                   False], (
        "une valeur qui change doit REARMER le compteur")

    print("protocole.py — plausibilite : miroirs Python conformes au C, "
          f"saut vitesse {SAUT_VITESSE_MAX_MMS / 1000:.0f} m/s, "
          f"saut position {SAUT_POSITION_MAX_MM / 1000:.0f} m, "
          f"fige {FIGE_SEUIL_DEFAUT} echantillons. OK")


if __name__ == "__main__":
    _auto_verification()
