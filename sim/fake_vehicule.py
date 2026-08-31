"""Vehicule simule — jalon J2.

Emet des trames plausibles, encodees par le **vrai codec C** via
`pc/protocole.py`. C'est ce qui permet de developper et de valider toute la
chaine PC sans materiel, et de prouver que l'encodeur et le decodeur ne
divergent pas.

⚠️ EXIGENCE CENTRALE — LA COHERENCE PHYSIQUE
    Les blocs inertiels ne sont pas du bruit decore : l'accelerometre lit la
    FORCE SPECIFIQUE reellement induite par la trajectoire, le gyroscope la
    vitesse de lacet reelle, le GNSS la vitesse Doppler correspondante.
    Sans cette coherence, la chaine PC ne peut pas etre validee — un
    estimateur qui converge sur des donnees incoherentes ne prouve rien.

CONVENTIONS (identiques a airc_estimateur.h, et ce n'est pas negociable)
    NED   : x Nord, y Est, z VERS LE BAS. Gravite = (0, 0, +g).
    Corps : x avant, y droite, z VERS LE BAS.
    Accelerometre = force specifique. Au repos et a plat : (0, 0, -g).

REPRODUCTIBILITE
    Une graine fixe le bruit et les defauts. Un log simule est rejouable a
    l'identique — c'est la condition pour que le corpus de non-regression
    (CDC EX-09) ait un sens.

CDC : EF-201, ENF-305, EX-09.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "pc"))
import protocole  # noqa: E402

G = 9.80665

# Echelles capteur — miroir des pilotes embarques.
# QMI8658 en +/-16 g sur 16 bits signes : 32768 LSB pour 16 g.
LSB_PAR_MG_ACCEL = 32768.0 / 16000.0        # LSB par milli-g
# Gyroscope en +/-2048 deg/s sur 16 bits signes.
LSB_PAR_DEGS_GYRO = 32768.0 / 2048.0
# QMC6310 : echelle EXACTE du pilote (qmc6310.cpp, c->echelle_mg_par_lsb = 1),
# pas la pleine echelle 16 bits sur +/-30 G. 1 LSB = 1 mG — CORRIGE, voir
# pc/test_conventions.py (l'ancienne valeur, 32768/30000, ecartait le champ
# magnetique simule de 9,23 % de celui du firmware).
LSB_PAR_MG_CHAMP = 1.0                       # LSB par milli-gauss

ECH_PAR_BLOC = 40                            # AIRC_BLOC_ECH_MAX


# ===========================================================================
#  Generateur pseudo-aleatoire deterministe
# ===========================================================================

class Alea:
    """xorshift64* — reproductible, independant de la version de Python.

    ⚠️ On n'utilise PAS `random` : son implementation peut changer d'une
    version a l'autre, ce qui casserait la reproductibilite du corpus.
    """

    def __init__(self, graine: int = 1):
        # ⚠️ L'etat initial est derive par SplitMix64, PAS par `graine | 1` :
        # ce dernier ferait collisionner 42 et 43 sur le meme etat, donc deux
        # graines differentes produiraient un flux identique. Un corpus de
        # non-regression bati la-dessus ne testerait qu'un seul cas.
        x = (graine + 0x9E3779B97F4A7C15) & 0xFFFFFFFFFFFFFFFF
        x = ((x ^ (x >> 30)) * 0xBF58476D1CE4E5B9) & 0xFFFFFFFFFFFFFFFF
        x = ((x ^ (x >> 27)) * 0x94D049BB133111EB) & 0xFFFFFFFFFFFFFFFF
        x ^= (x >> 31)
        self.etat = (x | 1) & 0xFFFFFFFFFFFFFFFF

    def brut(self) -> int:
        x = self.etat
        x ^= (x >> 12)
        x ^= (x << 25) & 0xFFFFFFFFFFFFFFFF
        x ^= (x >> 27)
        self.etat = x & 0xFFFFFFFFFFFFFFFF
        return (self.etat * 0x2545F4914F6CDD1D) & 0xFFFFFFFFFFFFFFFF

    def uniforme(self) -> float:
        """Dans [-0,5 ; +0,5]."""
        return (self.brut() >> 11) / float(1 << 53) - 0.5

    def gauss(self) -> float:
        """Approximation par somme de 4 uniformes — ecart-type ~0,577.

        Suffisant pour du bruit de capteur, et 20 fois moins couteux qu'un
        Box-Muller. On normalise pour obtenir un ecart-type unite.
        """
        s = sum(self.uniforme() for _ in range(4))
        return s / 0.5773502691896258


# ===========================================================================
#  Les 13 defauts injectables — CDC robustesse.md §8.2, ENF-305
# ===========================================================================

@dataclass
class Defauts:
    """Catalogue des defauts injectables.

    Chacun produit un mode degrade que la chaine PC doit DETECTER et ANNONCER
    — jamais subir en silence. C'est le critere de recette d'ENF-305 :
    chaque defaut doit produire le bon drapeau, le bon mode et la bonne
    alerte, et rien d'autre.

    Un instant `None` desactive le defaut.
    """

    # 1. capteur muet
    capteur_muet: str | None = None          # "accel" | "gyro" | "magneto" | "gnss" | "env"
    capteur_muet_t_s: float = 0.0

    # 2. valeur figee
    valeur_figee: str | None = None
    valeur_figee_t_s: float = 0.0

    # 3. ecretage accelerometre
    ecretage_t_s: float | None = None
    ecretage_amplitude_g: float = 25.0
    ecretage_duree_s: float = 0.02

    # 4. saut de vitesse GNSS
    saut_vitesse_t_s: float | None = None
    saut_vitesse_ms: float = 30.0

    # 5. perte de fix, puis reprise
    perte_fix_t_s: float | None = None
    perte_fix_duree_s: float = 2.0

    # 6. degradation du nombre de satellites
    degradation_sat_t_s: float | None = None
    degradation_sat_nb: int = 3

    # 7. derive de biais gyro
    derive_biais_degs_par_s: float = 0.0

    # 8. gigue et echantillons manques
    proba_bloc_manque: float = 0.0
    gigue_us: int = 0

    # 9. corruption de trame
    proba_corruption_octet: float = 0.0

    # 10. perte de paquets radio
    proba_perte_paquet: float = 0.0

    # 11. derive d'horloge vs PPS
    derive_horloge_ppm: float = 0.0

    # 12. baisse de tension
    baisse_tension_t_s: float | None = None
    baisse_tension_mv_par_s: float = 200.0

    # 13. carte SD saturee
    sd_pleine_t_s: float | None = None


# ===========================================================================
#  Profil de mission
# ===========================================================================

@dataclass
class Profil:
    """Profil cinematique d'un run.

    Les valeurs par defaut decrivent un essai de speedrun tranquille — le
    premier log prevu (baseline.md §3.5) : moins violent qu'un run a 350 km/h,
    donc exploitable avec les deux montages de carte.
    """

    nom: str = "essai speedrun"
    vehicule: int = 0                        # 0 = A speedrun, 1 = B touring

    t_arret_initial_s: float = 3.0
    # ⚠️ a_max_ms2 EST LA VERITE DU MODELE, PAS UNE DECORATION.
    # La duree de lancement en DECOULE (cf. `t_lancement_s`) au lieu d'etre
    # declaree a cote. Un profil ou les deux sont poses independamment est
    # necessairement incoherent : c'est ce qui produisait 66,2 m/s2 (6,75 g)
    # sous un `a_max_ms2 = 12,0`, donc un champ magnetique simule normalise a
    # 5,5 fois la pleine echelle et un mu publie de 6,3 g.
    # 12 m/s2 = 1,22 g : c'est ce qu'une RC 4RM sur gommes tendres peut
    # transmettre au sol. 6,75 g demanderait un coefficient d'adherence de
    # 6,75 — aucun pneu ne le fait.
    a_max_ms2: float = 12.0
    v_palier_ms: float = 42.0                # ~150 km/h
    t_palier_s: float = 4.0
    # ⚠️ La DECELERATION EN ROUE LIBRE est indispensable : c'est elle, et elle
    # seule, qui permet d'identifier CdA et C_rr (CDC EF-609). Un log sans
    # phase de roue libre ne peut pas valider la chaine aerodynamique.
    # Sa DUREE n'est pas un reglage : elle est imposee par la physique
    # declaree juste en dessous (cf. `t_roue_libre_s`).
    #
    # Vitesse a laquelle le pilote met les freins. Elle est choisie SOUS le
    # plancher d'exploitation de l'identification aero (5 m/s dans
    # `ReglagesRoueLibre.vitesse_min_ms`) : le freinage ne peut donc pas se
    # faire passer pour de la trainee.
    v_freinage_ms: float = 4.0
    a_freinage_ms2: float = 8.0              # 0,82 g — freinage ferme, realiste
    t_arret_final_s: float = 2.0

    # Coefficients reels du vehicule simule — la chaine PC doit les retrouver.
    masse_kg: float = 6.2
    cda_m2: float = 0.030
    c_rr: float = 0.020
    rho_kgm3: float = 1.204

    # Incertitudes des grandeurs vehicule — CDC EF-613, section
    # [incertitudes] du .cfg. Pour mille, meme convention que
    # config/vehicule-A.cfg : 120 = +/- 12 %. 0 = mesuree.
    incert_masse_g_pmille: int = 120
    incert_diametre_pneu_um_pmille: int = 50
    incert_rapport_final_x1000_pmille: int = 200

    # Lacet : une legere derive de cap, pour que le gyroscope ait un contenu.
    lacet_amplitude_degs: float = 4.0
    lacet_periode_s: float = 5.0
    # ⚠️ Le lacet doit S'ETEINDRE a l'arret sans ECHELON. Une porte seche
    # (« si v < 0,5 alors cap = 0 ») fabrique un saut de cap, donc une vitesse
    # de lacet infinie, donc une derive et une glisse qui n'existent pas.
    # On l'eteint par une transition lisse sur la vitesse.
    lacet_vitesse_ref_ms: float = 10.0

    # Cadences — miroir de config/vehicule-A.cfg
    cadence_accel_hz: int = 4000
    cadence_gyro_hz: int = 1000
    cadence_magneto_hz: int = 200
    cadence_gnss_hz: int = 10
    cadence_baro_hz: int = 10

    # Geographie de depart
    lat0_udeg: int = 45_000_000
    lon0_udeg: int = 5_000_000
    alt0_mm: int = 200_000

    # -- grandeurs DERIVEES de la physique declaree -----------------------
    #
    # ⚠️ Elles ne sont pas des champs : un champ pourrait etre regle a une
    # valeur incompatible avec `a_max_ms2` sans que rien ne le dise.

    @property
    def a0_ms2(self) -> float:
        """Terme constant de la deceleration en roue libre : C_rr * g."""
        return self.c_rr * G

    @property
    def b_par_m(self) -> float:
        """Terme quadratique de la deceleration : rho * CdA / (2 m)."""
        return self.rho_kgm3 * self.cda_m2 / (2.0 * self.masse_kg)

    @property
    def t_lancement_s(self) -> float:
        """Duree du lancement, IMPOSEE par a_max_ms2 et v_palier_ms.

        Le profil d'acceleration est un demi-sinus (nul au demarrage, nul a
        l'arrivee sur le palier, de crete `a_max_ms2`). Son integrale vaut
        `v_palier_ms`, d'ou T = pi * v_palier / (2 * a_max).

        Effet de bord voulu : le lancement dure 5,5 s au lieu de 2,0 s, donc il
        TRAVERSE lentement la bande de retro-extrapolation 0,30–20 m/s
        (EF-809b) et y depose une vingtaine de fixes GNSS au lieu de quatre.
        """
        return math.pi * self.v_palier_ms / (2.0 * self.a_max_ms2)

    @property
    def t_roue_libre_s(self) -> float:
        """Duree de la roue libre, IMPOSEE par l'aerodynamique declaree.

        Temps que met dv/dt = -(a0 + b v2) pour amener v_palier a v_freinage :

            t = [atan(v0 * sqrt(b/a0)) - atan(v1 * sqrt(b/a0))] / sqrt(a0*b)

        Ce n'est pas un reglage : avec CdA = 0,030 m2 et C_rr = 0,020, une RC
        de 6,2 kg lancee a 42 m/s met reellement une quarantaine de secondes a
        redescendre a 4 m/s. Declarer 12 s obligeait a couper la vitesse a
        15,77 m/s — c'est de la que venait la marche a -8 038 g.
        """
        r = math.sqrt(self.b_par_m / self.a0_ms2)
        k = math.sqrt(self.a0_ms2 * self.b_par_m)
        return (math.atan(self.v_palier_ms * r)
                - math.atan(self.v_freinage_ms * r)) / k

    @property
    def t_freinage_s(self) -> float:
        """Duree du freinage final, imposee par a_freinage_ms2.

        Meme forme en demi-sinus que le lancement : la deceleration s'annule a
        l'arret, donc la voiture s'immobilise sans echelon.
        """
        return math.pi * self.v_freinage_ms / (2.0 * self.a_freinage_ms2)

    @property
    def duree_s(self) -> float:
        return (self.t_arret_initial_s + self.t_lancement_s + self.t_palier_s
                + self.t_roue_libre_s + self.t_freinage_s
                + self.t_arret_final_s)


# ===========================================================================
#  Modele cinematique
# ===========================================================================

class Cinematique:
    """Etat du vehicule en fonction du temps.

    Modele longitudinal simple mais PHYSIQUEMENT COHERENT : la deceleration en
    roue libre suit reellement

        dv/dt = -(C_rr*g + rho*CdA*v^2 / (2m))

    ce qui garantit que la chaine PC, si elle est correcte, retrouve les
    coefficients qu'on a mis. C'est le seul moyen de valider EF-609 sans
    materiel : on connait la verite terrain.

    ⚠️ CINQ PHASES, ET AUCUNE MARCHE ENTRE ELLES
        arret · lancement · palier · roue libre · freinage · arret
    La vitesse est CONTINUE d'un bout a l'autre, y compris a la fin de la roue
    libre : le vehicule y est encore lance a `v_freinage_ms`, et c'est le
    freinage — pas une remise a zero — qui l'amene a l'arret. Une voiture ne
    passe pas de 15,77 m/s a 0 en une milliseconde ; une reference qui le fait
    injecte -8 038 g dans l'accelerometre simule et fait accuser l'estimateur
    d'une aberration qu'il n'a pas produite.

    ⚠️ FORMES CLOSES, PAS DE TABLE INTERPOLEE
    La roue libre a une solution exacte :

        v(t) = sqrt(a0/b) * tan( atan(v0*sqrt(b/a0)) - sqrt(a0*b)*t )

    On l'utilise telle quelle. Une table echantillonnee, meme interpolee
    lineairement, rend une vitesse affine par morceaux dont la derivee est
    constante par morceaux — donc un accelerometre simule en escalier. Ici
    dv/dt = -(a0 + b*v2) est exact a la precision machine, a tout instant.
    """

    def __init__(self, profil: Profil):
        self.p = profil
        self._t_fin_arret = profil.t_arret_initial_s
        self._t_fin_lanc = self._t_fin_arret + profil.t_lancement_s
        self._t_fin_palier = self._t_fin_lanc + profil.t_palier_s
        self._t_fin_roue_libre = self._t_fin_palier + profil.t_roue_libre_s
        self._t_fin_freinage = self._t_fin_roue_libre + profil.t_freinage_s

        # Constantes de la roue libre — forme close exacte.
        self._a0 = profil.a0_ms2
        self._b = profil.b_par_m
        self._r = math.sqrt(self._b / self._a0)      # sqrt(b/a0)
        self._k = math.sqrt(self._a0 * self._b)      # sqrt(a0*b)
        self._theta0 = math.atan(profil.v_palier_ms * self._r)

        # Cumul de distance, construit paresseusement (cf. `distance_m`).
        self._pas_dist = 0.01
        self._cumul_dist: list[float] = [0.0]

    # -- vitesse -----------------------------------------------------------

    def vitesse_ms(self, t: float) -> float:
        p = self.p
        if t < self._t_fin_arret:
            return 0.0
        if t < self._t_fin_lanc:
            # Acceleration en demi-sinus : a(s) = a_max * sin(pi*s/T).
            # Nulle a s = 0 et a s = T, de crete a_max au milieu. Son
            # integrale vaut exactement v_palier, donc la vitesse arrive sur
            # le palier SANS marche et SANS coude.
            s = (t - self._t_fin_arret) / p.t_lancement_s
            return 0.5 * p.v_palier_ms * (1.0 - math.cos(math.pi * s))
        if t < self._t_fin_palier:
            return p.v_palier_ms
        if t < self._t_fin_roue_libre:
            return math.tan(self._theta0
                            - self._k * (t - self._t_fin_palier)) / self._r
        if t < self._t_fin_freinage:
            # Freinage, meme forme en demi-sinus : la deceleration s'annule a
            # l'arret. Elle part en revanche de 0 alors que la roue libre
            # finissait a -(a0 + b*v2) = -0,24 m/s2 : ce petit echelon de
            # 0,024 g EST la mise sur les freins, il est assume et il reste
            # deux ordres de grandeur sous a_max.
            s = (t - self._t_fin_roue_libre) / p.t_freinage_s
            return 0.5 * p.v_freinage_ms * (1.0 + math.cos(math.pi * s))
        return 0.0

    def acceleration_ms2(self, t: float) -> float:
        """Derivee centree de la vitesse — coherente par construction."""
        h = 1e-4
        return (self.vitesse_ms(t + h) - self.vitesse_ms(t - h)) / (2.0 * h)

    # -- lacet -------------------------------------------------------------

    def _extinction_lacet(self, v: float) -> float:
        """Transition lisse 0 -> 1 de la sollicitation de lacet.

        ⚠️ C'EST UNE TRANSITION, PAS UNE PORTE. `3x2 - 2x3` est nulle et de
        derivee nulle en 0, unite et de derivee nulle en 1 : le cap reste
        derivable, donc la vitesse de lacet reste finie. Une porte seche
        (« si v < 0,5 alors 0 ») produisait deux echelons de cap de 0,066 rad,
        soit 66 rad/s de vitesse de lacet apparente.
        """
        x = v / self.p.lacet_vitesse_ref_ms
        if x <= 0.0:
            return 0.0
        if x >= 1.0:
            return 1.0
        return x * x * (3.0 - 2.0 * x)

    def lacet_rad(self, t: float) -> float:
        p = self.p
        f = self._extinction_lacet(self.vitesse_ms(t))
        if f == 0.0:
            return 0.0
        return math.radians(p.lacet_amplitude_degs) * f * math.sin(
            2.0 * math.pi * t / p.lacet_periode_s)

    def vitesse_lacet_rads(self, t: float) -> float:
        h = 1e-4
        return (self.lacet_rad(t + h) - self.lacet_rad(t - h)) / (2.0 * h)

    # -- distance ----------------------------------------------------------

    def distance_m(self, t: float) -> float:
        """Integration au pas de 10 ms — suffisant pour placer le GNSS.

        Le cumul est memorise : le run dure maintenant une cinquantaine de
        secondes et cette fonction est appelee a chaque fixe GNSS. La regle de
        quadrature est inchangee (rectangles a gauche, pas de 10 ms), donc les
        positions restent celles que produirait la boucle naive.
        """
        if t <= 0.0:
            return 0.0
        pas = self._pas_dist
        # Nombre de points de grille u = i*pas STRICTEMENT inferieurs a t.
        # L'epsilon evite qu'un t multiple du pas (0,30 s -> 30,000000000000004)
        # ajoute un rectangle de trop, soit jusqu'a 0,42 m de position fausse.
        n = int(math.ceil(t / pas - 1e-9))
        cumul = self._cumul_dist
        while len(cumul) <= n:
            u = (len(cumul) - 1) * pas
            cumul.append(cumul[-1] + self.vitesse_ms(u) * pas)
        return cumul[n]

    def force_specifique_corps(self, t: float) -> tuple[float, float, float]:
        """⚠️ LA FONCTION QUI DOIT ETRE JUSTE.

        Force specifique mesuree par l'accelerometre, repere corps Z-BAS.

        Au repos et a plat : (0, 0, -g).
        En acceleration longitudinale a_x : (a_x, 0, -g).
        En virage a la vitesse de lacet omega : composante laterale v*omega.

        Une erreur de signe ici ne ferait pas planter la chaine PC — elle
        produirait une attitude plausible et fausse, exactement le defaut que
        tout le projet cherche a rendre impossible.
        """
        a_long = self.acceleration_ms2(t)
        a_lat = self.vitesse_ms(t) * self.vitesse_lacet_rads(t)
        return (a_long, a_lat, -G)


# ===========================================================================
#  Emetteur de trames
# ===========================================================================

@dataclass
class Statistiques:
    trames: int = 0
    octets: int = 0
    blocs_manques: int = 0
    trames_corrompues: int = 0
    paquets_perdus: int = 0
    par_type: dict = field(default_factory=dict)


class Simulateur:
    """Produit le flux de trames d'un run complet."""

    def __init__(self, profil: Profil | None = None,
                 defauts: Defauts | None = None, graine: int = 1):
        self.p = profil or Profil()
        self.d = defauts or Defauts()
        self.alea = Alea(graine)
        self.cin = Cinematique(self.p)
        self.stats = Statistiques()
        self._seq = 0
        self._compteurs = {"accel": 0, "gyro": 0, "magneto": 0,
                           "gnss": 0, "env": 0}
        self._biais_gyro_degs = 0.0
        # ⚠️ Horodatage RELATIF (unite _t_horloge_us) du DERNIER echantillon
        # reellement ecrit, tous canaux confondus. Le PC reconstruit le temps
        # de chaque echantillon d'un bloc par t0 + i*1e6/cadence (voir
        # fusion.py, _AccumulateurBloc.ajouter) : le dernier echantillon d'un
        # bloc tombe donc APRES le t0 du bloc, parfois apres la borne
        # nominale de fin de run si ce t0 est proche de cette borne. Le
        # battement final doit couvrir cet instant, pas seulement "duree_s"
        # (cf. battement_final ci-dessous).
        self._dernier_echantillon_relatif_us = 0

    # -- utilitaires -------------------------------------------------------

    def _suivant(self) -> int:
        s = self._seq
        self._seq = (self._seq + 1) & 0xFFFF
        return s

    def _t_horloge_us(self, t_s: float) -> int:
        """Horodatage vehicule, derive d'horloge comprise (defaut 11)."""
        return int(round(t_s * 1e6 * (1.0 + self.d.derive_horloge_ppm * 1e-6)))

    def _muet(self, source: str, t: float) -> bool:
        return (self.d.capteur_muet == source
                and t >= self.d.capteur_muet_t_s)

    def _fige(self, source: str, t: float) -> bool:
        return (self.d.valeur_figee == source
                and t >= self.d.valeur_figee_t_s)

    def _emettre(self, octets: bytes, radio: bool = False) -> bytes:
        """Applique corruption et perte de paquet, puis compte."""
        if radio and self.d.proba_perte_paquet > 0.0:
            if (self.alea.brut() % 10000) < self.d.proba_perte_paquet * 10000:
                self.stats.paquets_perdus += 1
                return b""

        if self.d.proba_corruption_octet > 0.0 and octets:
            seuil = self.d.proba_corruption_octet * 10000
            modifie = bytearray(octets)
            touche = False
            for i in range(len(modifie)):
                if (self.alea.brut() % 10000) < seuil:
                    modifie[i] ^= 1 << (self.alea.brut() % 8)
                    touche = True
            if touche:
                self.stats.trames_corrompues += 1
                octets = bytes(modifie)

        self.stats.trames += 1
        self.stats.octets += len(octets)
        return octets

    # -- trames ------------------------------------------------------------

    def entete(self) -> bytes:
        t = protocole.nouvelle_trame()
        t.type = protocole.T_HDR
        t.sequence = self._suivant()
        h = t.u.entete
        h.version_format = protocole.FORMAT_VERSION
        h.horodatage_utc_us = 1_785_000_000_000_000
        h.horodatage_rtc_s = 1_785_000_000
        h.version_firmware = 0xD615EC00
        h.crc_config = 0x11111111
        h.crc_terrain = 0x22222222
        h.profil_vehicule = self.p.vehicule
        h.mode_log = 0                       # rafale
        h.mode_radio = 0                     # classique
        h.modele_dyn_gnss_confirme = 1       # ⚠️ EF-104 : relu, pas suppose
        h.cadence_accel_hz = self.p.cadence_accel_hz
        h.cadence_gyro_hz = self.p.cadence_gyro_hz
        h.cadence_magneto_hz = self.p.cadence_magneto_hz
        h.cadence_gnss_hz = self.p.cadence_gnss_hz
        h.cadence_baro_hz = self.p.cadence_baro_hz
        h.masse_g = int(self.p.masse_kg * 1000)
        h.diametre_pneu_um = 110_000
        h.rapport_final_x1000 = 2500
        h.pression_depart_pa = 101_325
        h.temperature_depart_cdeg = 2000
        h.humidite_depart_pmille = 500
        # ⚠️ EX-08 : le PC decouvre les sources ICI, pas dans une liste en dur.
        sources = 0
        for i, nom in enumerate(("accel", "gyro", "magneto", "gnss", "env")):
            if self.d.capteur_muet != nom:
                sources |= 1 << i
        sources |= 1 << 5                    # sys toujours presente
        h.sources_presentes = sources
        return self._emettre(protocole.encoder_trame(t))

    def incertitude(self) -> bytes:
        """AIRC_T_INCERT — CDC EF-613. Emise UNE FOIS, juste apres l'en-tete
        (meme ordre que le firmware reel : journal.cpp, ecrire_entete()).
        """
        t = protocole.nouvelle_trame()
        t.type = protocole.T_INCERT
        t.sequence = self._suivant()
        i = t.u.incert
        i.masse_g_pmille = self.p.incert_masse_g_pmille
        i.diametre_pneu_um_pmille = self.p.incert_diametre_pneu_um_pmille
        i.rapport_final_x1000_pmille = self.p.incert_rapport_final_x1000_pmille
        return self._emettre(protocole.encoder_trame(t))

    def bloc_inertiel(self, type_trame: int, t0: float, n: int,
                      cadence: int, source: str):
        if self._muet(source, t0):
            return b""
        if self.d.proba_bloc_manque > 0.0:
            if (self.alea.brut() % 10000) < self.d.proba_bloc_manque * 10000:
                self.stats.blocs_manques += 1
                return b""

        t = protocole.nouvelle_trame()
        t.type = type_trame
        t.sequence = self._suivant()
        b = t.u.bloc
        gigue = 0
        if self.d.gigue_us:
            gigue = int(self.alea.uniforme() * 2 * self.d.gigue_us)
        b.t0_us = max(0, self._t_horloge_us(t0) + gigue)
        b.cadence_hz = cadence
        b.nb_echantillons = n
        qualite = 0

        for i in range(n):
            ti = t0 + i / cadence

            if source == "accel":
                fx, fy, fz = self.cin.force_specifique_corps(ti)
                # Defaut 3 : ecretage
                if (self.d.ecretage_t_s is not None
                        and 0 <= ti - self.d.ecretage_t_s < self.d.ecretage_duree_s):
                    fx += self.d.ecretage_amplitude_g * G
                bruit = 0.03                 # m/s2 RMS, ordre de grandeur MEMS
                vx = (fx + bruit * self.alea.gauss()) * 1000.0 / G * LSB_PAR_MG_ACCEL
                vy = (fy + bruit * self.alea.gauss()) * 1000.0 / G * LSB_PAR_MG_ACCEL
                vz = (fz + bruit * self.alea.gauss()) * 1000.0 / G * LSB_PAR_MG_ACCEL

            elif source == "gyro":
                # Defaut 7 : derive de biais
                self._biais_gyro_degs += (self.d.derive_biais_degs_par_s
                                          / cadence)
                wz = math.degrees(self.cin.vitesse_lacet_rads(ti)) + self._biais_gyro_degs
                bruit = 0.05                 # deg/s RMS
                vx = (bruit * self.alea.gauss()) * LSB_PAR_DEGS_GYRO
                vy = (bruit * self.alea.gauss()) * LSB_PAR_DEGS_GYRO
                vz = (wz + bruit * self.alea.gauss()) * LSB_PAR_DEGS_GYRO

            else:  # magneto
                # Le champ suit grossierement la charge : au repos, champ
                # terrestre seul ; en traction, contribution des cables.
                # ⚠️ Grandeur RELATIVE : le simulateur ne pretend pas produire
                # des amperes (CDC EF-620, chaine courant coupee).
                charge = max(0.0, self.cin.acceleration_ms2(ti)) / self.p.a_max_ms2
                champ_mg = 500.0 + 9000.0 * charge
                bruit = 30.0
                vx = (champ_mg * 0.3 + bruit * self.alea.gauss()) * LSB_PAR_MG_CHAMP
                vy = (champ_mg * 0.2 + bruit * self.alea.gauss()) * LSB_PAR_MG_CHAMP
                vz = (champ_mg + bruit * self.alea.gauss()) * LSB_PAR_MG_CHAMP

            if self._fige(source, ti):
                vx, vy, vz = 1000.0, -500.0, 2000.0

            def borner(v: float) -> int:
                e = int(round(v))
                if e > 32767:
                    return 32767
                if e < -32768:
                    return -32768
                return e

            ex, ey, ez = borner(vx), borner(vy), borner(vz)
            if abs(ex) >= 32767 or abs(ey) >= 32767 or abs(ez) >= 32767:
                qualite |= protocole.Q_ECRETE
            b.x[i], b.y[i], b.z[i] = ex, ey, ez

        b.drapeaux_qualite = qualite
        self._compteurs[source] += n
        # Le PC date l'echantillon i de ce bloc a t0_us + i*1e6//cadence
        # (arithmetique entiere, cf. fusion.py) : c'est ce meme calcul qu'il
        # faut reproduire ici pour savoir jusqu'ou le battement final doit
        # porter.
        dernier = int(b.t0_us) + ((n - 1) * 1_000_000) // cadence
        if dernier > self._dernier_echantillon_relatif_us:
            self._dernier_echantillon_relatif_us = dernier
        return self._emettre(protocole.encoder_trame(t))

    def gnss(self, t_s: float) -> bytes:
        if self._muet("gnss", t_s):
            return b""

        t = protocole.nouvelle_trame()
        t.type = protocole.T_GNSS
        t.sequence = self._suivant()
        g = t.u.gnss
        g.t0_us = self._t_horloge_us(t_s)

        v = self.cin.vitesse_ms(t_s)
        # Defaut 4 : saut de vitesse
        if (self.d.saut_vitesse_t_s is not None
                and 0 <= t_s - self.d.saut_vitesse_t_s < 0.15):
            v += self.d.saut_vitesse_ms

        cap = self.cin.lacet_rad(t_s)
        bruit_v = 0.05                       # m/s — precision Doppler annoncee
        g.vitesse_nord_mms = int(round((v * math.cos(cap)
                                        + bruit_v * self.alea.gauss()) * 1000))
        g.vitesse_est_mms = int(round((v * math.sin(cap)
                                       + bruit_v * self.alea.gauss()) * 1000))
        g.vitesse_bas_mms = int(round(bruit_v * self.alea.gauss() * 1000))

        d = self.cin.distance_m(t_s)
        # 1 udeg de latitude = 0,1111 m ; longitude corrigee du cosinus.
        bruit_p = 1.5                        # m — precision horizontale
        g.latitude_udeg = self.p.lat0_udeg + int(round(
            (d + bruit_p * self.alea.gauss()) / 0.1111))
        g.longitude_udeg = self.p.lon0_udeg + int(round(
            bruit_p * self.alea.gauss() / 0.0787))
        g.altitude_mm = self.p.alt0_mm + int(round(bruit_p * self.alea.gauss() * 1000))
        g.route_mdeg = int(round((math.degrees(cap) % 360.0) * 1000))
        g.precision_horiz_cm = 150
        g.precision_vit_mms = 50

        nsat, fix, qualite = 14, 3, 0
        # Defaut 6 : degradation du nombre de satellites
        if (self.d.degradation_sat_t_s is not None
                and t_s >= self.d.degradation_sat_t_s):
            nsat = self.d.degradation_sat_nb
            if nsat < 5:
                qualite |= protocole.Q_FIX_DEGRADE
        # Defaut 5 : perte de fix
        if (self.d.perte_fix_t_s is not None
                and 0 <= t_s - self.d.perte_fix_t_s < self.d.perte_fix_duree_s):
            fix, nsat = 0, 0
            qualite |= protocole.Q_FIX_DEGRADE
        g.nb_satellites = nsat
        g.type_fix = fix
        # ⚠️ Le C/N0 baisse quand le champ monte : c'est ce que la correlation
        # A13 doit retrouver (perturbation EM contre qualite GNSS).
        charge = max(0.0, self.cin.acceleration_ms2(t_s)) / self.p.a_max_ms2
        g.cn0_moyen_dbhz = max(20, int(round(44 - 8 * charge)))
        g.drapeaux_qualite = qualite

        self._compteurs["gnss"] += 1
        if int(g.t0_us) > self._dernier_echantillon_relatif_us:
            self._dernier_echantillon_relatif_us = int(g.t0_us)
        return self._emettre(protocole.encoder_trame(t))

    def env(self, t_s: float) -> bytes:
        if self._muet("env", t_s):
            return b""
        t = protocole.nouvelle_trame()
        t.type = protocole.T_ENV
        t.sequence = self._suivant()
        e = t.u.env
        e.t0_us = self._t_horloge_us(t_s)
        e.pression_pa = 101_325 + int(round(1.5 * self.alea.gauss()))
        e.temperature_cdeg = 2000 + int(round(5 * self.alea.gauss()))
        e.humidite_pmille = 500
        e.drapeaux_qualite = 0
        self._compteurs["env"] += 1
        if int(e.t0_us) > self._dernier_echantillon_relatif_us:
            self._dernier_echantillon_relatif_us = int(e.t0_us)
        return self._emettre(protocole.encoder_trame(t))

    def sys(self, t_s: float) -> bytes:
        t = protocole.nouvelle_trame()
        t.type = protocole.T_SYS
        t.sequence = self._suivant()
        s = t.u.sys
        s.t0_us = self._t_horloge_us(t_s)
        tension = 4000
        # Defaut 12 : baisse de tension
        if (self.d.baisse_tension_t_s is not None
                and t_s >= self.d.baisse_tension_t_s):
            tension -= int((t_s - self.d.baisse_tension_t_s)
                           * self.d.baisse_tension_mv_par_s)
        s.tension_batterie_mv = max(2800, tension)
        # EF-256 : aucune voie de mesure de courant n'existe sur ce materiel ;
        # axp2101.cpp pose ce champ a 0 en TOUTES circonstances (courant_
        # disponible = false). Le simulateur reproduit cette absence plutot
        # que d'inventer un courant de decharge que la carte ne produira
        # jamais — CORRIGE, voir pc/test_conventions.py.
        s.courant_batterie_ma = 0
        # etats.h : ARME = 4, RUN = 5. SOMMEIL (3) est EXPLICITEMENT NON
        # ATTEIGNABLE en phase A (§0) : un vehicule simule, arme mais a
        # l'arret, est en ARME, pas en SOMMEIL.
        s.etat = 5 if self.cin.vitesse_ms(t_s) > 0.5 else 4   # RUN / ARME
        s.autonomie_pct = max(0, min(100, (s.tension_batterie_mv - 3000) // 10))
        # Defaut 13 : carte SD saturee
        s.remplissage_tampon_pct = (
            99 if (self.d.sd_pleine_t_s is not None and t_s >= self.d.sd_pleine_t_s)
            else int(min(95, 100 * t_s / max(1.0, self.p.duree_s))))
        s.charge_cpu_pct = 3
        s.marge_pile_min_pct = 45
        s.drapeaux_qualite = 0
        return self._emettre(protocole.encoder_trame(t))

    def battement(self, t_s: float, t_relatif_us_min: int | None = None) -> bytes:
        """t_relatif_us_min : plancher explicite pour l'horodatage relatif.

        Sert au battement final (CDC EF-207) : son horodatage doit couvrir
        le dernier echantillon reellement ecrit, qui peut tomber APRES
        `t_s` quand le t0 d'un bloc est proche de la borne de fin de run
        (le PC date l'echantillon i d'un bloc a t0 + i*1e6/cadence, cf.
        fusion.py). Sans ce plancher, le compteur cumule du battement
        compte des echantillons que sa propre date ne couvre pas encore, et
        le PC les annonce a tort comme perdus.
        """
        t = protocole.nouvelle_trame()
        t.type = protocole.T_BATTEMENT
        t.sequence = self._suivant()
        b = t.u.battement
        t_relatif_us = self._t_horloge_us(t_s)
        if t_relatif_us_min is not None and t_relatif_us_min > t_relatif_us:
            t_relatif_us = t_relatif_us_min
        b.horodatage_us = 1_785_000_000_000_000 + t_relatif_us
        b.compteur_accel = self._compteurs["accel"]
        b.compteur_gyro = self._compteurs["gyro"]
        b.compteur_magneto = self._compteurs["magneto"]
        b.compteur_gnss = self._compteurs["gnss"]
        b.compteur_env = self._compteurs["env"]
        b.drapeaux_qualite = 0
        # etats.h : ARME = 4, RUN = 5 — meme convention que sys(), voir plus haut.
        b.etat_systeme = 5 if self.cin.vitesse_ms(t_s) > 0.5 else 4
        b.charge_cpu_pct = 3
        return self._emettre(protocole.encoder_trame(t))

    def diag(self, t_s: float) -> bytes:
        """AIRC_T_DIAG (0x06) — CORRIGE : le simulateur n'emettait jamais ce
        type, si bien qu'aucun corpus n'exercait le chemin de lecture des huit
        compteurs de renoncement (correctif D9, voir pc/test_conventions.py).
        Le vehicule simule ne modelise aucune contention SPI/Wire ni aucun
        refus d'occupation radio : les huit compteurs restent a 0, ce qui est
        la valeur REELLEMENT attendue d'un run sans defaut materiel — la
        trame existe desormais, sa charge est zero par honnetete, pas par
        paresse."""
        t = protocole.nouvelle_trame()
        t.type = protocole.T_DIAG
        t.sequence = self._suivant()
        d = t.u.diag
        d.t0_us = self._t_horloge_us(t_s)
        d.nb_renoncements_spi = 0
        d.nb_renoncements_wire = 0
        d.nb_cmd_perdues = 0
        d.nb_refus_occupation_chaud = 0
        d.nb_refus_occupation_froid = 0
        d.nb_reports_evenement = 0
        d.nb_creneaux_manques = 0
        d.attente_evenement_max_us = 0
        return self._emettre(protocole.encoder_trame(t))

    def evenement(self, t_s: float, type_evt: int, gravite: int,
                  a: int = 0, b: int = 0, seuil: int = 0) -> bytes:
        t = protocole.nouvelle_trame()
        t.type = protocole.T_EVT
        t.sequence = self._suivant()
        e = t.u.evenement
        e.t0_us = self._t_horloge_us(t_s)
        e.type = type_evt
        e.gravite = gravite
        # ⚠️ EF-410 : on journalise les valeurs qui ont declenche la detection,
        # pour qu'elle soit rejugeable apres coup.
        e.valeur_a, e.valeur_b, e.seuil = a, b, seuil
        e.drapeaux_qualite = 0
        return self._emettre(protocole.encoder_trame(t))

    def pied(self) -> bytes:
        t = protocole.nouvelle_trame()
        t.type = protocole.T_PIED
        t.sequence = self._suivant()
        p = t.u.pied
        p.duree_us = self._t_horloge_us(self.p.duree_s)
        p.nb_trames_ecrites = self.stats.trames
        p.nb_echantillons_perdus = self.stats.blocs_manques * ECH_PAR_BLOC
        p.fin_normale = 1
        return self._emettre(protocole.encoder_trame(t))

    # -- production du run complet ----------------------------------------

    def produire(self) -> bytes:
        """Rend le flux complet d'un run, dans l'ordre chronologique."""
        morceaux: list[bytes] = [self.entete(), self.incertitude()]

        # Evenements de bornes
        t_depart = self.p.t_arret_initial_s
        t_fin = self.p.duree_s - self.p.t_arret_final_s
        planifies = [
            (t_depart, protocole.EVT_DEBUT_RUN, 0),
            (t_fin, protocole.EVT_FIN_RUN, 0),
        ]
        if self.d.ecretage_t_s is not None:
            planifies.append((self.d.ecretage_t_s, protocole.EVT_ECRETAGE, 1))
        if self.d.perte_fix_t_s is not None:
            planifies.append((self.d.perte_fix_t_s, protocole.EVT_FIX_PERDU, 2))
        if self.d.sd_pleine_t_s is not None:
            planifies.append((self.d.sd_pleine_t_s, protocole.EVT_DEFAUT_SYS, 2))
        planifies.sort()
        i_evt = 0

        pas_bloc_accel = ECH_PAR_BLOC / self.p.cadence_accel_hz
        pas_bloc_gyro = ECH_PAR_BLOC / self.p.cadence_gyro_hz
        pas_bloc_mag = ECH_PAR_BLOC / self.p.cadence_magneto_hz

        prochains = {
            "accel": 0.0, "gyro": 0.0, "magneto": 0.0,
            "gnss": 0.0, "env": 0.0, "sys": 0.0, "battement": 0.0,
            "diag": 0.0,
        }
        duree = self.p.duree_s

        while True:
            source = min(prochains, key=lambda k: prochains[k])
            t = prochains[source]
            if t >= duree:
                break

            while i_evt < len(planifies) and planifies[i_evt][0] <= t:
                te, ty, gr = planifies[i_evt]
                morceaux.append(self.evenement(
                    te, ty, gr,
                    a=int(self.cin.vitesse_ms(te) * 1000),
                    b=int(self.cin.acceleration_ms2(te) * 1000)))
                i_evt += 1

            if source == "accel":
                morceaux.append(self.bloc_inertiel(
                    protocole.T_ACC, t, ECH_PAR_BLOC,
                    self.p.cadence_accel_hz, "accel"))
                prochains["accel"] += pas_bloc_accel
            elif source == "gyro":
                morceaux.append(self.bloc_inertiel(
                    protocole.T_GYR, t, ECH_PAR_BLOC,
                    self.p.cadence_gyro_hz, "gyro"))
                prochains["gyro"] += pas_bloc_gyro
            elif source == "magneto":
                morceaux.append(self.bloc_inertiel(
                    protocole.T_MAG, t, ECH_PAR_BLOC,
                    self.p.cadence_magneto_hz, "magneto"))
                prochains["magneto"] += pas_bloc_mag
            elif source == "gnss":
                morceaux.append(self.gnss(t))
                prochains["gnss"] += 1.0 / self.p.cadence_gnss_hz
            elif source == "env":
                morceaux.append(self.env(t))
                prochains["env"] += 1.0 / self.p.cadence_baro_hz
            elif source == "sys":
                morceaux.append(self.sys(t))
                prochains["sys"] += 1.0
            elif source == "diag":
                # AIRC_T_DIAG a 1 Hz, meme cadence que le battement (EF-207) :
                # « emise a 1 Hz pendant le run », airc_trames.h.
                morceaux.append(self.diag(t))
                prochains["diag"] += 1.0
            else:
                morceaux.append(self.battement(t))
                prochains["battement"] += 1.0

        while i_evt < len(planifies):
            te, ty, gr = planifies[i_evt]
            morceaux.append(self.evenement(te, ty, gr))
            i_evt += 1

        # ⚠️ BATTEMENT FINAL, apres toute donnee et avant le pied.
        #
        # Sans lui, le dernier battement date d'avant les dernieres trames :
        # ses compteurs cumules ne couvrent pas la fin du run. Le PC compare
        # alors des series completes a des compteurs tronques et conclut a des
        # echantillons manquants (accel et gyro) ou en surplus (voies lentes) —
        # une incoherence ANNONCEE et FAUSSE sur un log parfaitement nominal.
        #
        # C'est le battement qui rend un log tronque exploitable (EF-207) :
        # il doit donc etre exact jusqu'au dernier echantillon ecrit.
        #
        # "duree" seul ne suffit pas : le dernier bloc de chaque voie a un t0
        # legerement AVANT "duree" (c'est ce qui fait sortir la boucle), mais
        # ses echantillons s'etalent apres t0 (t0 + i*1e6/cadence) et peuvent
        # deborder "duree". Le plancher explicite `_dernier_echantillon_
        # relatif_us` couvre ce debordement, quelle que soit la cadence ou la
        # gigue appliquee.
        morceaux.append(self.battement(
            duree, t_relatif_us_min=self._dernier_echantillon_relatif_us))

        morceaux.append(self.pied())
        return b"".join(morceaux)


# ===========================================================================
#  Sorties
# ===========================================================================

def ecrire_log(chemin: Path, octets: bytes) -> None:
    chemin.parent.mkdir(parents=True, exist_ok=True)
    chemin.write_bytes(octets)


def emettre_pty(octets: bytes, temps_reel: bool, duree_s: float) -> str:
    """Emet le flux sur un port serie virtuel et rend son chemin.

    Permet d'alimenter `pc/ingest.py` exactement comme le ferait la station
    sol, sans materiel.
    """
    maitre, esclave = os.openpty()
    nom = os.ttyname(esclave)
    print(f"port virtuel : {nom}", flush=True)
    print("brancher l'ingestion dessus, puis appuyer sur Entree", flush=True)
    try:
        input()
    except EOFError:
        pass

    if not temps_reel:
        os.write(maitre, octets)
    else:
        # Debit reparti sur la duree du run — approximation suffisante pour
        # eprouver la chaine d'ingestion en conditions realistes.
        bloc = 512
        n = max(1, len(octets) // bloc)
        pause = duree_s / n
        for i in range(0, len(octets), bloc):
            os.write(maitre, octets[i:i + bloc])
            time.sleep(pause)
    return nom


# ===========================================================================
#  Ligne de commande
# ===========================================================================

def principal(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Vehicule simule AI_RC — produit un log ou un flux serie")
    ap.add_argument("--sortie", type=Path, default=Path("runs/simule/vehicule.bin"))
    ap.add_argument("--graine", type=int, default=1)
    ap.add_argument("--vehicule", choices=("A", "B"), default="A")
    ap.add_argument("--pty", action="store_true",
                    help="emettre sur un port serie virtuel")
    ap.add_argument("--temps-reel", action="store_true")
    ap.add_argument("--defaut", action="append", default=[],
                    metavar="NOM=VALEUR",
                    help="injecte un defaut, ex : ecretage_t_s=6.0")
    a = ap.parse_args(argv)

    profil = Profil()
    if a.vehicule == "B":
        profil.vehicule = 1
        profil.v_palier_ms = 33.0
        profil.t_palier_s = 20.0
        profil.lacet_amplitude_degs = 25.0
        profil.lacet_periode_s = 8.0

    defauts = Defauts()
    for spec in a.defaut:
        if "=" not in spec:
            print(f"defaut mal forme : {spec}", file=sys.stderr)
            return 2
        cle, val = spec.split("=", 1)
        if not hasattr(defauts, cle):
            print(f"defaut inconnu : {cle}", file=sys.stderr)
            return 2
        courant = getattr(defauts, cle)
        if isinstance(courant, str) or courant is None:
            try:
                setattr(defauts, cle, float(val))
            except ValueError:
                setattr(defauts, cle, val)
        elif isinstance(courant, int) and not isinstance(courant, bool):
            setattr(defauts, cle, int(float(val)))
        else:
            setattr(defauts, cle, float(val))

    sim = Simulateur(profil, defauts, a.graine)
    octets = sim.produire()

    if a.pty:
        emettre_pty(octets, a.temps_reel, profil.duree_s)
    ecrire_log(a.sortie, octets)

    print(f"{a.sortie} — {len(octets)} octets, {sim.stats.trames} trames, "
          f"run de {profil.duree_s:.1f} s")
    return 0


# ===========================================================================
#  Auto-verification
# ===========================================================================

def _auto_verification() -> None:
    G_ = 9.80665
    p = Profil()
    c = Cinematique(p)

    # -- coherence cinematique --------------------------------------------
    assert c.vitesse_ms(1.0) == 0.0, "arret initial"
    assert abs(c.vitesse_ms(p.t_arret_initial_s + p.t_lancement_s
                            + 1.0) - p.v_palier_ms) < 0.1, "palier atteint"

    t_rl = p.t_arret_initial_s + p.t_lancement_s + p.t_palier_s
    v0 = c.vitesse_ms(t_rl + 0.001)
    v1 = c.vitesse_ms(t_rl + 1.0)
    assert v1 < v0, "la roue libre decelere"

    # ⚠️ La deceleration en roue libre DOIT suivre la physique declaree :
    # c'est ce qui permet a la chaine PC de retrouver CdA et C_rr.
    a_attendu = -(p.c_rr * G_ + p.rho_kgm3 * p.cda_m2 * v0 * v0
                  / (2.0 * p.masse_kg))
    a_mesure = c.acceleration_ms2(t_rl + 0.01)
    assert abs(a_mesure - a_attendu) < 0.15, (a_mesure, a_attendu)

    # -- LA VERITE TERRAIN DOIT ETRE PHYSIQUE ------------------------------
    #
    # ⚠️ Ces trois controles sont ceux de l'etape 0 de pc/test_integration.py,
    # rapatries ici pour que le simulateur refuse de partir s'il ment. Une
    # chaine jugee sur des donnees impossibles n'est pas jugee.
    pas = 1e-3
    n_pas = int(p.duree_s / pas)
    vitesses = [c.vitesse_ms(i * pas) for i in range(n_pas)]
    saut_v = max(abs(vitesses[i + 1] - vitesses[i]) for i in range(n_pas - 1))
    i_pire = max(range(n_pas - 1),
                 key=lambda i: abs(vitesses[i + 1] - vitesses[i]))
    assert saut_v <= p.a_max_ms2 * pas, (
        f"⚠️ vitesse discontinue a t = {i_pire * pas:.4f} s : "
        f"{vitesses[i_pire]:.4f} -> {vitesses[i_pire + 1]:.4f} m/s en 1 ms, "
        f"soit {(vitesses[i_pire + 1] - vitesses[i_pire]) / pas:.0f} m/s2. "
        "Une marche de vitesse contamine l'accelerometre simule, donc tout ce "
        "que la chaine en deduit.")

    pire_a = max(abs(c.acceleration_ms2(p.t_arret_initial_s + i * 0.005))
                 for i in range(int((p.duree_s - 2.5 - p.t_arret_initial_s)
                                    / 0.005)))
    assert pire_a <= p.a_max_ms2, (
        f"⚠️ le modele atteint {pire_a:.1f} m/s2 ({pire_a / G_:.2f} g) alors "
        f"que le meme Profil declare a_max_ms2 = {p.a_max_ms2}. Le champ "
        "magnetique simule est normalise par a_max_ms2 et le mu publie s'en "
        "deduit : l'incoherence sort en saturation et en adherence absurde.")

    caps = [c.lacet_rad(i * pas) for i in range(n_pas)]
    saut_cap = max(abs(caps[i + 1] - caps[i]) for i in range(n_pas - 1))
    limite_cap = (math.radians(p.lacet_amplitude_degs)
                  * 2.0 * math.pi / p.lacet_periode_s * pas * 2.0)
    assert saut_cap <= limite_cap, (
        f"⚠️ echelon de cap de {saut_cap:.6f} rad (limite {limite_cap:.6f}) : "
        "une vitesse de lacet infinie fabrique une derive et une glisse qui "
        "n'existent pas.")

    # -- continuite AUX JOINTURES DE PHASES, nommement ---------------------
    jointures = {
        "arret -> lancement": p.t_arret_initial_s,
        "lancement -> palier": p.t_arret_initial_s + p.t_lancement_s,
        "palier -> roue libre": t_rl,
        "roue libre -> freinage": t_rl + p.t_roue_libre_s,
        "freinage -> arret": t_rl + p.t_roue_libre_s + p.t_freinage_s,
    }
    for nom, tj in jointures.items():
        avant, apres = c.vitesse_ms(tj - 1e-6), c.vitesse_ms(tj + 1e-6)
        assert abs(apres - avant) < 1e-3, (
            f"⚠️ marche de vitesse a la jointure {nom} : "
            f"{avant:.4f} -> {apres:.4f} m/s")
    assert c.vitesse_ms(p.duree_s - p.t_arret_final_s - 1e-6) < 0.01, (
        "⚠️ le vehicule doit etre REELLEMENT arrete a la fin du run, pas remis "
        "a zero par decret")

    # -- convention de force specifique -----------------------------------
    fx, fy, fz = c.force_specifique_corps(1.0)
    assert abs(fx) < 1e-6 and abs(fy) < 1e-6, "au repos, pas d'acceleration"
    assert abs(fz + G_) < 1e-6, (
        "⚠️ au repos la force specifique vaut (0,0,-g) en repere corps Z-BAS : "
        "une erreur de signe ici produirait une attitude plausible et fausse")

    fx, _, fz = c.force_specifique_corps(p.t_arret_initial_s + 0.3)
    assert fx > 1.0, "en lancement, force specifique longitudinale positive"
    assert abs(fz + G_) < 1e-6, "la composante verticale reste -g"

    # -- flux nominal ------------------------------------------------------
    sim = Simulateur(p, Defauts(), graine=7)
    octets = sim.produire()
    assert len(octets) > 100_000, len(octets)

    an = protocole.Analyseur()
    lot = an.alimenter(octets)
    st = an.stats
    assert st.crc_faux == 0 and st.malformees == 0, st
    assert st.trames_ok == sim.stats.trames, (st.trames_ok, sim.stats.trames)

    types = {}
    for tr, r in lot:
        assert r == protocole.OK, (tr["nom"], r)
        types[tr["nom"]] = types.get(tr["nom"], 0) + 1
    for attendu in ("HDR", "ACC", "GYR", "MAG", "GNSS", "ENV", "SYS",
                    "BATTEMENT", "EVT", "PIED"):
        assert attendu in types, (attendu, sorted(types))

    # -- AUCUN drapeau de qualite sur un run NOMINAL -----------------------
    #
    # ⚠️ Un Q_ECRETE leve sur un run sans defaut est un mensonge a l'envers :
    # la chaine disqualifie a raison des donnees qui n'avaient rien. Le champ
    # magnetique simule est normalise par a_max_ms2 ; quand le modele depassait
    # ce plafond d'un facteur 5,5, il montait a ~50 000 mG pour une pleine
    # echelle QMC6310 de 30 000 mG.
    for nom_t in ("ACC", "GYR", "MAG"):
        fautifs = [tr for tr, _ in lot
                   if tr["nom"] == nom_t and tr["qualite"] != 0]
        assert not fautifs, (
            f"⚠️ {len(fautifs)} bloc(s) {nom_t} portent un drapeau de qualite "
            f"sur un run SANS defaut : 0x{fautifs[0]['qualite']:04X}")
    mags = [tr for tr, _ in lot if tr["nom"] == "MAG"]
    pire_mg = max(max(abs(v) for v in tr["z"]) for tr in mags) / LSB_PAR_MG_CHAMP
    assert pire_mg < 30_000.0, (
        f"⚠️ champ simule {pire_mg:.0f} mG pour une pleine echelle QMC6310 de "
        "30 000 mG")

    # -- EF-809b : la bande de retro-extrapolation doit etre TRAVERSEE -----
    #
    # ⚠️ instant_zero ajuste un modele de lancement sur les fixes GNSS compris
    # entre 0,30 et 20 m/s. Un lancement qui traverse cette bande en 0,40 s n'y
    # depose que 4 points a 10 Hz : l'exigence n'est alors exercee par AUCUN
    # log du corpus, et elle passe pour verifiee sans l'avoir jamais ete.
    v_bas, v_haut = 0.30, 20.0
    n_bande = sum(
        1 for tr, _ in lot if tr["nom"] == "GNSS"
        and v_bas <= math.hypot(tr["v_nord_mms"], tr["v_est_mms"]) / 1000.0
        <= v_haut and tr["t0_us"] * 1e-6 < p.t_arret_initial_s + p.t_lancement_s)
    assert n_bande >= 6, (
        f"⚠️ seulement {n_bande} fixe(s) GNSS dans la bande "
        f"{v_bas}–{v_haut} m/s pendant le lancement, il en faut au moins 6 "
        "pour qu'EF-809b soit exerce")

    # -- reproductibilite (CDC EX-09) --------------------------------------
    a1 = Simulateur(Profil(), Defauts(), graine=42).produire()
    a2 = Simulateur(Profil(), Defauts(), graine=42).produire()
    assert a1 == a2, "⚠️ meme graine, meme flux : sinon le corpus n'a pas de sens"
    a3 = Simulateur(Profil(), Defauts(), graine=43).produire()
    assert a1 != a3, "une graine differente doit produire un flux different"

    # -- les 13 defauts ----------------------------------------------------
    def flux(**kw) -> tuple[list, object]:
        d = Defauts(**kw)
        s = Simulateur(Profil(), d, graine=3)
        o = s.produire()
        a = protocole.Analyseur()
        return a.alimenter(o), a.stats

    # 1. capteur muet
    lot, _ = flux(capteur_muet="gnss", capteur_muet_t_s=0.0)
    assert not any(t["nom"] == "GNSS" for t, _ in lot), "capteur muet"
    hdr = next(t for t, _ in lot if t["nom"] == "HDR")
    assert not (hdr["sources"] & (1 << 3)), (
        "⚠️ EX-08 : une source absente doit disparaitre du masque de l'en-tete")

    # 2. valeur figee
    lot, _ = flux(valeur_figee="accel", valeur_figee_t_s=1.0)
    tardifs = [t for t, _ in lot if t["nom"] == "ACC" and t["t0_us"] > 3_000_000]
    assert tardifs and all(x == 1000 for x in tardifs[-1]["x"]), "valeur figee"

    # 3. ecretage
    lot, _ = flux(ecretage_t_s=6.0)
    assert any(t["nom"] == "ACC" and (t["qualite"] & protocole.Q_ECRETE)
               for t, _ in lot), "l'ecretage doit lever son drapeau"

    # 4. saut de vitesse
    lot, _ = flux(saut_vitesse_t_s=6.0, saut_vitesse_ms=40.0)
    g = [t for t, _ in lot if t["nom"] == "GNSS"]
    assert max(abs(x["v_nord_mms"]) for x in g) > 60_000, "saut de vitesse"

    # 5 et 6. fix perdu, satellites degrades
    lot, _ = flux(perte_fix_t_s=6.0)
    assert any(t["nom"] == "GNSS" and t["fix"] == 0 for t, _ in lot)
    lot, _ = flux(degradation_sat_t_s=5.0, degradation_sat_nb=3)
    assert any(t["nom"] == "GNSS" and (t["qualite"] & protocole.Q_FIX_DEGRADE)
               for t, _ in lot)

    # 7. derive de biais gyro
    lot, _ = flux(derive_biais_degs_par_s=2.0)
    gy = [t for t, _ in lot if t["nom"] == "GYR"]
    assert abs(gy[-1]["z"][0]) > abs(gy[0]["z"][0]) + 100, "derive de biais"

    # 8. blocs manques et gigue
    _, st8 = flux(proba_bloc_manque=0.05, gigue_us=50)
    assert st8.trames_ok > 0

    # 9. corruption de trame
    _, st9 = flux(proba_corruption_octet=0.0005)
    assert st9.crc_faux > 0, (
        "⚠️ une trame corrompue DOIT etre rejetee par le CRC, pas acceptee")

    # 10. perte de paquets — n'affecte que le flux radio, pas le log
    s10 = Simulateur(Profil(), Defauts(proba_perte_paquet=0.1), graine=5)
    s10.produire()
    assert s10.stats.paquets_perdus == 0, "le log n'est pas soumis a la perte radio"

    # 11. derive d'horloge
    lot, _ = flux(derive_horloge_ppm=500.0)
    pied = next(t for t, _ in lot if t["nom"] == "PIED")
    assert pied["duree_us"] > int(Profil().duree_s * 1e6), "derive d'horloge"

    # 12. baisse de tension
    lot, _ = flux(baisse_tension_t_s=5.0, baisse_tension_mv_par_s=300.0)
    sy = [t for t, _ in lot if t["nom"] == "SYS"]
    assert sy[-1]["tension_mv"] < sy[0]["tension_mv"] - 500, "baisse de tension"

    # 13. carte SD saturee
    lot, _ = flux(sd_pleine_t_s=5.0)
    assert any(t["nom"] == "SYS" and t["tampon_pct"] >= 99 for t, _ in lot)

    # -- l'estimateur doit converger sur ces donnees -----------------------
    #
    # ⚠️ C'EST LE TEST QUI PROUVE LA COHERENCE PHYSIQUE DU SIMULATEUR.
    #
    # Il doit reproduire l'enchainement REEL de la chaine PC, pas une version
    # simplifiee : on propage a la cadence GYRO avec les vraies vitesses
    # angulaires, on ancre sur le Doppler, et on applique gravite et cap
    # QUAND LEURS PORTES LE PERMETTENT.
    #
    # Passer un gyroscope nul alors que le vehicule tourne reviendrait a
    # mentir au filtre sur son propre mouvement : l'erreur de lacet se
    # reporterait sur le tangage par le couplage vitesse/attitude, et le test
    # accuserait le simulateur d'une faute qu'il n'a pas commise.
    sim = Simulateur(Profil(), Defauts(), graine=11)
    lot = protocole.Analyseur().alimenter(sim.produire())

    ech_accel: list[tuple[float, list[float]]] = []
    ech_gyro: list[tuple[float, list[float]]] = []
    ech_gnss: list[tuple[float, list[float], float]] = []

    for tr, _ in lot:
        nom = tr["nom"]
        if nom in ("ACC", "GYR"):
            for i in range(tr["n"]):
                ti = (tr["t0_us"] + i * 1e6 / tr["cadence_hz"]) * 1e-6
                if nom == "ACC":
                    ech_accel.append((ti, [
                        tr["x"][i] / LSB_PAR_MG_ACCEL * G_ / 1000.0,
                        tr["y"][i] / LSB_PAR_MG_ACCEL * G_ / 1000.0,
                        tr["z"][i] / LSB_PAR_MG_ACCEL * G_ / 1000.0]))
                else:
                    ech_gyro.append((ti, [
                        math.radians(tr["x"][i] / LSB_PAR_DEGS_GYRO),
                        math.radians(tr["y"][i] / LSB_PAR_DEGS_GYRO),
                        math.radians(tr["z"][i] / LSB_PAR_DEGS_GYRO)]))
        elif nom == "GNSS":
            ech_gnss.append((
                tr["t0_us"] * 1e-6,
                [tr["v_nord_mms"] / 1000.0, tr["v_est_mms"] / 1000.0,
                 tr["v_bas_mms"] / 1000.0],
                math.radians(tr["route_mdeg"] / 1000.0)))

    ech_accel.sort(); ech_gyro.sort(); ech_gnss.sort()
    assert ech_accel and ech_gyro and ech_gnss

    est = protocole.Estimateur()
    est.aligner(ech_accel[0][1])

    i_a = i_g = 0
    t_prec = ech_gyro[0][0]
    for t_gnss, v_ned, route in ech_gnss:
        # Propagation a la cadence gyro jusqu'au fixe GNSS.
        while i_g < len(ech_gyro) and ech_gyro[i_g][0] <= t_gnss:
            tg, w = ech_gyro[i_g]
            while i_a + 1 < len(ech_accel) and ech_accel[i_a + 1][0] <= tg:
                i_a += 1
            a = ech_accel[i_a][1]
            dt = tg - t_prec
            if 0.0 < dt < 0.05:
                est.predire(w, a, dt)
                # Reference de gravite : la porte du filtre decide seule si
                # elle s'applique. On ne la contourne pas.
                est.maj_gravite(a, w)
            t_prec = tg
            i_g += 1

        est.maj_vitesse(v_ned)

        vitesse = math.hypot(v_ned[0], v_ned[1])
        a_ned = est.accel_ned(ech_accel[i_a][1])
        # Acceleration laterale approchee, pour la porte de cap.
        a_lat = abs(a_ned[0] * math.sin(route) - a_ned[1] * math.cos(route))
        est.maj_cap(route, vitesse, a_lat)

    diag = est.diagnostic
    assert est.sain, "l'estimateur doit rester sain sur un flux simule"
    assert diag["predictions"] > 10_000, diag
    assert diag["maj_vitesse"] == len(ech_gnss), diag
    assert diag["maj_gravite"] > 0, "la gravite doit s'appliquer au moins a l'arret"
    assert diag["rejets_porte"] > 0, (
        "⚠️ les portes DOIVENT rejeter pendant les phases dynamiques : "
        "si elles n'ont jamais rejete, c'est qu'elles ne fonctionnent pas")

    roulis, tangage, _ = est.angles
    assert abs(roulis) < 0.05 and abs(tangage) < 0.05, (
        f"⚠️ assiette aberrante ({roulis:.3f}, {tangage:.3f} rad) : la force "
        "specifique du simulateur n'est pas coherente avec sa trajectoire")

    sig = est.sigma_attitude
    assert sig[0] < 0.05 and sig[1] < 0.05, (
        f"roulis et tangage doivent etre contraints : {sig}")

    v_est = est.vitesse[0]
    assert abs(v_est) < 2.0, f"vitesse finale attendue ~0, obtenue {v_est:.1f}"

    print("fake_vehicule.py — auto-verification complete : OK")
    print(f"  run de {Profil().duree_s:.1f} s, {len(octets)} octets, "
          f"{sim.stats.trames} trames")
    print("  13 defauts injectables verifies · estimateur convergent · "
          "flux reproductible")


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--verifier":
        _auto_verification()
    elif len(sys.argv) > 1:
        sys.exit(principal())
    else:
        _auto_verification()
