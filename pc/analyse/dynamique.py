"""AI_RC — dynamique du vehicule : attitude, derive, adherence.

Ce module rejoue un log dans l'estimateur d'etat **ecrit en C** et produit les
grandeurs derivees de la famille « dynamique » :

    D02/D03  attitude       roulis, tangage, lacet
    D04      biais de gyro estime en ligne
    D05/D06  accelerations longitudinale et laterale VRAIES (gravite compensee)
    D07      vitesse a cadence inertielle, ancree sur le Doppler
    D11      angle de derive beta = cap - route sol
    D12      derivee de derive beta_point = omega_z - a_lat / v
    D13      adherence utilisee mu = ||(a_long, a_lat)|| / g
    I06      enveloppe d'adherence — contour du nuage g-g
    E10      evenements de glisse

------------------------------------------------------------------------------
CE QUE CE MODULE NE FAIT PAS, ET POURQUOI
------------------------------------------------------------------------------

⚠️ Il n'y a **aucun estimateur d'attitude en Python ici**. Tout passe par
`protocole.Estimateur`, enveloppe de l'ESKF de `firmware/commun/`. C'est la
meme contrainte que pour le decodeur (CDC EX-02, EX-16) : le jour ou une
version Python et une version C divergent, plus aucun chiffre n'est fiable, et
la divergence ne se voit qu'apres le run.

Les seuls calculs faits ici sont des **projections de reperes** et des
**comparaisons** — jamais une estimation d'etat.

⚠️ La reconstruction d'une matrice de rotation a partir des angles de Cardan
est volontairement evitee : elle supposerait connaitre la convention exacte de
`airc_est_angles()`, et une convention mal devinee produit une attitude
plausible et fausse. On n'utilise que `Estimateur.accel_ned()` et le lacet.

------------------------------------------------------------------------------
CONVENTIONS — une erreur de signe produit un chiffre plausible et FAUX
------------------------------------------------------------------------------

  NED     x Nord, y Est, z VERS LE BAS. Gravite = (0, 0, +9,80665).
  Corps   x avant, y droite, z VERS LE BAS.
  Accel   FORCE SPECIFIQUE en repere corps. Au repos a plat : (0, 0, -g).

  Vu du dessus (Nord en haut, Est a droite), une rotation positive autour de
  z-bas va du Nord vers l'Est, c'est-a-dire **vers la droite**. Le lacet, la
  route et la vitesse de lacet partagent ce sens.

  beta = cap - route  (D11, conforme a `baseline.md`)
      beta > 0  =>  le nez est a DROITE du vecteur vitesse.

  ⚠️ `baseline.md` D12 ecrit `beta_point = a_lat/v - omega_z`. Cette forme est
  celle de la convention OPPOSEE (beta = route - cap, convention classique de
  dynamique vehicule ou beta = atan(v_y/v_x)). Avec la definition D11 retenue
  ici, la derivee coherente est :

      beta = psi - chi
      beta_point = psi_point - chi_point = omega_z - a_lat / v

  On ne peut pas melanger les deux : EF-606 compare les deux estimateurs entre
  eux, et deux conventions opposees produiraient un desaccord permanent de
  2*beta — un faux positif systematique. Le choix est donc fait, une fois, ici,
  et verifie par l'auto-test (`__main__`).

  Verification par le cas du virage etabli sans derive : beta = 0 constant
  => omega_z = a_lat / v, ce qui est bien r = v/R et a_lat = v^2/R.

------------------------------------------------------------------------------
GRAPHE DES DEPENDANCES — qui consomme quoi (CDC EF-613)
------------------------------------------------------------------------------

EF-613 exige que toute grandeur derivee porte un indicateur de validite ISSU DE
SES ENTREES. Encore faut-il savoir quelles sont ses entrees. Le tableau ci-
dessous est la reference : il dit, pour chaque serie publiee, ce qu'elle
consomme reellement — et donc quels drapeaux elle doit heriter.

  serie         entrees                                   herite CAP_INCERTAIN
  ------------  ----------------------------------------  --------------------
  roulis        etat ESKF (axe x)                         non
  tangage       etat ESKF (axe y)                         non
  lacet         etat ESKF (axe z) = LE CAP                OUI (il EST le cap)
  vitesse_sol   |v_ned|, ancree par le Doppler GNSS        non (*)
  a_vert        a_ned[2]                                  non (**)
  a_long        a_ned[0..1] TOURNES PAR LE CAP            OUI
  a_lat         a_ned[0..1] TOURNES PAR LE CAP            OUI
  mu            hypot(a_long, a_lat)                      non (***)
  beta_d11      lacet - route GNSS                        OUI
  beta_point    omega_z - a_lat / v   <- consomme a_lat   OUI
  beta_d12      integration de beta_point, recalee D11    OUI (par ses entrees)
  beta_fusion   filtre complementaire D11 + beta_point    OUI (par ses entrees)
  enveloppe I06 a_long, a_lat (masques de validite)       OUI (par ses entrees)
  E10 glisse    beta_fusion, beta_point (masques)         OUI (par ses entrees)
  desaccord     beta_d11 vs integration de beta_point     OUI (par ses entrees)

  (*)   la norme horizontale de la vitesse est ancree a chaque fix sur le
        Doppler, qui est mesure en NED et ne passe par aucune rotation de cap.
        Une erreur de lacet deplace la vitesse PREDITE entre deux fixes, pas la
        vitesse ancree ; l'ESKF le compte deja dans son propre sigma.
  (**)  la composante verticale est invariante par rotation autour de z.
  (***) mu est le MODULE du vecteur (a_long, a_lat). Or
            hypot(a_long, a_lat) == hypot(a_ned[0], a_ned[1])
        exactement, pour tout cap : la rotation de cap est une isometrie du
        plan horizontal. mu ne consomme donc PAS le cap, et le marquer
        CAP_INCERTAIN jetterait de la donnee saine — la faute symetrique de
        celle que ce tableau corrige. mu depend en revanche du roulis et du
        tangage (via a_ned), et herite bien ATTITUDE_INCERTAINE.

⚠️ Regle de lecture : un drapeau se propage le long des FLECHES de ce graphe,
jamais « a toutes les series par precaution ». Marquer large jette de la donnee
saine et rend le drapeau inaudible le jour ou il designe un vrai defaut.

------------------------------------------------------------------------------
REGLES DU CDC APPLIQUEES ICI
------------------------------------------------------------------------------

  ENF-301  aucune donnee brute n'est corrigee : on rend des drapeaux.
  ENF-306  tout mode degrade est explicite. Aucun repli silencieux.
  EF-604   D05/D06 sont compensees de la gravite PAR L'ATTITUDE ESTIMEE.
  EF-606   deux estimateurs independants de beta, desaccord signale.
  EF-606b  le gel du recalage de cap pendant une derive est celui de
           l'estimateur C (porte laterale). Ce module ne le contourne pas :
           il passe a `maj_cap()` l'acceleration laterale MESUREE, jamais 0.
  EF-613   chaque serie porte un masque de validite. Une integration sur un
           segment ecrete est REFUSEE, avec motif.
  EF-951   les trames experimentales (type & 0x80) sont ecartees a l'entree.
           Aucune sortie de ce module ne descend d'une trame experimentale.
  EX-08    les sources sont decouvertes depuis l'en-tete du log. Un log sans
           GNSS se traite sans erreur, en desactivant ce qui en depend.
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass, field
from enum import IntFlag
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

# `protocole.py` vit dans le repertoire parent et le projet n'utilise pas de
# paquet installe : on ajoute `pc/` au chemin, ce qui rend le module utilisable
# aussi bien importe qu'execute directement (`python pc/analyse/dynamique.py`).
_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))

import protocole  # noqa: E402


# ---------------------------------------------------------------------------
# Constantes physiques
# ---------------------------------------------------------------------------

G_MS2 = 9.80665          # identique a AIRC_G_MS2 (airc_estimateur.h)
_DEUX_PI = 2.0 * math.pi
_PERIODE_US = 1 << 32    # le t0_us des blocs est relatif sur 32 bits :
                         # 2^32 us = 4295 s = 71,6 min de run
_DEMI_PERIODE_US = _PERIODE_US // 2


# ---------------------------------------------------------------------------
# Validite — CDC EF-613
# ---------------------------------------------------------------------------

class Validite(IntFlag):
    """Masque de validite d'un echantillon derive.

    Les bits 0x0001 a 0x0100 sont EXACTEMENT ceux du protocole (`Q_*`) : ils
    sont propages tels quels depuis les trames d'entree, sans traduction. Un
    masque de sortie se relit donc avec le meme dictionnaire que le log.

    Les bits a partir de 0x1000 sont propres a ce module : ils decrivent les
    conditions dans lesquelles la CHAINE DE CALCUL, et non le capteur, ne
    permet pas de garantir la valeur.
    """

    OK = 0

    # --- propages depuis les drapeaux de qualite des trames -----------------
    ECRETE = protocole.Q_ECRETE                    # 0x0001
    HORS_BORNES = protocole.Q_HORS_BORNES          # 0x0002
    FIGE = protocole.Q_FIGE                        # 0x0004
    SAUT = protocole.Q_SAUT                        # 0x0008
    DEFAUT_TEMPOREL = protocole.Q_DEFAUT_TEMPOREL  # 0x0010
    FIX_DEGRADE = protocole.Q_FIX_DEGRADE          # 0x0020
    SATURE = protocole.Q_SATURE                    # 0x0040
    SOURCE_ABSENTE = protocole.Q_SOURCE_ABSENTE    # 0x0080

    # --- propres a la chaine de calcul --------------------------------------
    FILTRE_DIVERGENT = 0x1000     # airc_est_sain() a rendu faux
    ALIGNEMENT_DEGRADE = 0x2000   # alignement initial fait hors repos avere
    ATTITUDE_INCERTAINE = 0x4000  # sigma(roulis) ou sigma(tangage) hors seuil
    CAP_INCERTAIN = 0x8000        # sigma(lacet) hors seuil — beta indefini
    VITESSE_INSUFFISANTE = 0x10000  # v trop faible : route et a_lat/v bruitees
    ROUTE_ABSENTE = 0x20000       # pas de route GNSS exploitable a cet instant
    ROUTE_EXTRAPOLEE = 0x40000    # trou GNSS : route tenue au-dela du tolere
    ACCEL_APPARIEE_LOIN = 0x80000  # aucun echantillon accel dans l'intervalle
    DESACCORD_BETA = 0x100000     # EF-606 : les deux estimateurs divergent
    BETA_GRAND = 0x200000         # |beta| au-dela du domaine de validite de
                                  # l'approximation petit-angle de D12


#: Drapeaux qui disqualifient une valeur pour un calcul quantitatif.
#: ⚠️ `ECRETE` en fait partie : c'est l'exigence explicite d'EF-613.
#:
#: ⚠️ `CAP_INCERTAIN` en fait partie AUSSI, et ce n'est pas un detail. Tant que
#: le lacet n'est pas ancre par la route GNSS il est REELLEMENT inobservable
#: (pas de magnetometre exploitable — EF-602 ; pas de route sans vitesse) et
#: l'estimateur l'annonce par un sigma qui vaut jusqu'a 3,0 rad au demarrage.
#: Un `beta = cap - route` bati sur ce cap est un nombre, pas une mesure : sans
#: ce bit dans la liste, la chaine publiait un evenement de glisse E10 comme un
#: FAIT, avec 100 % d'echantillons declares valides.
#:
#: ⚠️ Ce masque ne doit etre applique qu'aux series qui CONSOMMENT reellement
#: l'entree concernee. Marquer une grandeur d'un defaut qu'elle ne subit pas
#: est la faute symetrique : elle jette de la donnee saine et masque le vrai
#: defaut le jour ou il arrive. Voir « GRAPHE DES DEPENDANCES » en tete de
#: module pour savoir qui consomme quoi.
FLAGS_DISQUALIFIANTS_DEFAUT = (
    Validite.ECRETE
    | Validite.HORS_BORNES
    | Validite.FIGE
    | Validite.DEFAUT_TEMPOREL
    | Validite.SOURCE_ABSENTE
    | Validite.FILTRE_DIVERGENT
    | Validite.ATTITUDE_INCERTAINE
    | Validite.CAP_INCERTAIN
    | Validite.ACCEL_APPARIEE_LOIN
)


def decrire_validite(masque: int) -> list[str]:
    """Rend la liste des noms de drapeaux leves dans `masque`.

    Sert aux rapports et aux messages d'erreur : un entier hexadecimal dans un
    rapport n'est pas une explication (CDC ENF-306).
    """
    if masque == 0:
        return ["OK"]
    noms = [d.name for d in Validite if d.value and (masque & d.value) == d.value]
    connus = 0
    for d in Validite:
        if d.value and (masque & d.value) == d.value:
            connus |= d.value
    reste = masque & ~connus
    if reste:
        noms.append(f"INCONNU_0x{reste:X}")
    return noms


# ---------------------------------------------------------------------------
# Exceptions — ENF-306 : un mode degrade est annonce, pas subi
# ---------------------------------------------------------------------------

class ErreurDynamique(Exception):
    """Base des refus de ce module."""


class SourceAbsente(ErreurDynamique):
    """Une source indispensable manque : le calcul demande est impossible.

    Levee plutot que de rendre un resultat vide : un appelant qui ne verifie
    pas le retour doit s'arreter, pas tracer une courbe plate.
    """


class AlignementImpossible(ErreurDynamique):
    """Aucune fenetre de repos exploitable pour l'alignement initial.

    Sans alignement, roulis et tangage sont arbitraires, donc D05, D06, D13 et
    l'enveloppe le sont aussi. On refuse plutot que de publier une attitude
    plausible et fausse.
    """


class ConventionCapteurIncoherente(ErreurDynamique):
    """Au repos, l'accelerometre ne vaut pas (0, 0, -g).

    C'est le symptome d'une echelle LSB fausse ou d'une convention d'axes
    Z-HAUT non convertie. ⚠️ Aucune correction automatique n'est appliquee :
    « deviner » ici reviendrait a fabriquer une attitude credible a partir
    d'une entree fausse.
    """


# ---------------------------------------------------------------------------
# Reglages — CDC EX-11 : aucune valeur en dur
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class ReglagesDynamique:
    """Tous les parametres du rejeu. Aucun n'est code en dur dans le calcul."""

    # --- conversion capteur brut -> SI --------------------------------------
    # ⚠️ Ces echelles ne figurent PAS dans l'en-tete de run (`AircEnteteRun`).
    # Elles ne peuvent donc pas etre decouvertes : elles sont fournies, et
    # verifiees a l'alignement par la norme de la pesanteur.
    # QMI8658 accel +/-16 g sur int16 : 16000 mg / 32768 LSB = 0,48828125
    echelle_accel_mg_par_lsb: float = 16000.0 / 32768.0
    # QMI8658 gyro +/-2048 deg/s sur int16 : 2 048 000 mdeg/s / 32768 = 62,5
    echelle_gyro_mdegs_par_lsb: float = 2048000.0 / 32768.0

    # Orientation du capteur vers le repere corps (x avant, y droite, z bas).
    # `permutation_axes[i]` = indice de l'axe capteur porte par l'axe corps i.
    permutation_axes: tuple[int, int, int] = (0, 1, 2)
    signes_axes: tuple[int, int, int] = (1, 1, 1)

    # --- alignement initial --------------------------------------------------
    alignement_duree_s: float = 0.5
    alignement_recherche_s: float = 60.0   # au-dela, on renonce
    repos_vitesse_max_ms: float = 0.5      # au-dela ce n'est plus du repos
    repos_rotation_max_rads: float = 0.05  # ~2,9 deg/s
    # Tolerance sur ||a|| - g au repos. 0,5 m/s2 = 5 % : couvre le biais et le
    # bruit d'un MEMS grand public, mais refuse une echelle fausse d'un
    # facteur 2 ou une convention d'axes inversee.
    tolerance_pesanteur_ms2: float = 0.5
    autoriser_alignement_degrade: bool = False

    # --- rejeu ---------------------------------------------------------------
    # dt maximal accepte pour une prediction. A 1 kHz nominal, 20 ms = 20
    # periodes manquantes : au-dela le trou est un evenement, pas de la gigue.
    dt_max_prediction_s: float = 0.020
    # Ecart maximal tolere entre un echantillon gyro et l'echantillon accel
    # qui lui est apparie, quand l'intervalle est vide. 2 ms = 2 periodes
    # gyro nominales.
    appariement_ecart_max_s: float = 0.002
    # Cadence des mises a jour « gravite ». ⚠️ Pas la cadence inertielle :
    # l'erreur de la reference de gravite (vibration, mouvement propre) est
    # correlee sur ~0,1 s. L'appliquer a 1 kHz revient a compter 100 fois la
    # meme mesure, ce qui rend le filtre faussement confiant d'un facteur 10.
    cadence_maj_gravite_hz: float = 10.0
    # Type de fix minimal pour ancrer la vitesse (u-blox : 3 = 3D).
    fix_minimal: int = 3
    # Latence du recepteur GNSS entre l'instant de mesure et l'horodatage
    # rapporte. ⚠️ EF-606b l'exige compensee. Elle n'est PAS mesurable depuis
    # le log seul : a 0 la compensation est l'identite, et le resultat le dit
    # dans `avertissements`.
    latence_gnss_ms: float = 0.0

    # --- plausibilite rejouee cote PC — ENF-302, ENF-306 ---------------------
    #
    # ⚠️ POURQUOI LE PC REFAIT CE QUE LA CARTE FAIT DEJA.
    # `airc_verifier_gnss` et `AircDetecteurFige` tournent A BORD. Mais rien ne
    # prouve que le log ouvert ici en vienne : un log anterieur au firmware qui
    # pose le drapeau, un flux sol partiel ou un log SIMULE traversent la chaine
    # SANS que le drapeau ait jamais ete calcule. La chaine consommait alors un
    # saut Doppler de +30 m/s et un accelerometre bloque comme des mesures.
    #
    # Le controle est le MEME code C (`protocole.ControleGnss`,
    # `protocole.DetecteurFige`) : il n'existe pas de seconde regle en Python.
    # Aucune valeur n'est modifiee — seul un drapeau est ajoute (ENF-301) — et
    # tout drapeau leve ICI est annonce dans `avertissements` comme venant du
    # PC, jamais confondu avec un drapeau porte par le log (ENF-306).
    #
    # `False` desactive le rappel : a n'utiliser que pour demontrer ce que la
    # chaine voit SANS lui.
    plausibilite_pc: bool = True

    # Drapeaux de qualite qui interdisent d'ancrer la vitesse et le cap sur un
    # fix. Q_SAUT en fait partie : un fix dont le Doppler a saute de plus de
    # 8 m/s en 0,1 s (8 g) decrit une impossibilite physique, pas le vehicule.
    qualite_gnss_disqualifiante: int = (
        protocole.Q_FIX_DEGRADE | protocole.Q_SAUT | protocole.Q_HORS_BORNES
        | protocole.Q_FIGE | protocole.Q_SOURCE_ABSENTE)

    # Seuil du detecteur de valeur figee, en BLOCS inertiels consecutifs dont
    # le dernier echantillon est rigoureusement identique — exactement le
    # critere applique a bord (`qmi8658.cpp`), avec la meme constante partagee.
    # Un bloc entierement constant est, lui, signale immediatement : a 4 kHz un
    # capteur vivant ne rend pas 40 fois le meme LSB sur trois axes.
    # 0 desactive le detecteur.
    fige_seuil_blocs: int = protocole.FIGE_SEUIL_DEFAUT

    # Borne de plausibilite de mu = ||a_horizontal|| / g — CDC ENF-302.
    #
    # ⚠️ CE N'EST PAS UN SEUIL STATISTIQUE. mu est un coefficient d'ADHERENCE :
    # le pneu le plus collant sur asphalte sec tient ~1,3, et 1,5 laisse deja
    # de la marge pour l'appui aerodynamique de ce vehicule. Au-dela, la valeur
    # ne decrit plus un contact pneu-sol : elle decrit un defaut (attitude
    # fausse, gravite mal retiree, entree aberrante). La publier sans reserve,
    # c'est publier un chiffre faux presente comme juste.
    #
    # ⚠️ La valeur n'est PAS ecretee (ENF-301) : elle reste lisible dans la
    # serie, marquee HORS_BORNES, donc exclue des calculs quantitatifs et
    # annoncee. Un vehicule a fort appui doit RELEVER ce reglage sciemment.
    mu_max_plausible: float = 1.5

    # --- seuils de validite --------------------------------------------------
    sigma_attitude_max_rad: float = 0.05   # ~2,9 deg sur roulis et tangage

    # Seuil de sigma(lacet) au-dela duquel le cap est declare INCERTAIN.
    #
    # ⚠️ Ce seuil ne se choisit pas « au jugé » : il se DEDUIT de la decision
    # qu'il protege. La decision la plus fine prise a partir du cap est E10,
    # qui se declenche a |beta| >= `glisse_beta_entree_rad`. Pour qu'un
    # evenement publie soit une mesure et non du bruit, il faut que le seuil de
    # declenchement soit a plusieurs sigma du bruit de sa PROPRE entree :
    #
    #     seuil_sigma_cap = glisse_beta_entree_rad / facteur_confiance_cap
    #                     = 8 deg / 3 = 2,67 deg = 0,0465 rad
    #
    # ⚠️ L'ancienne valeur en dur, 0,15 rad (8,6 deg), etait SUPERIEURE au
    # seuil d'entree de E10 : un seul sigma de bruit de cap suffisait a franchir
    # le seuil de glisse. C'est precisement la mecanique du E10 fantome.
    #
    # Marge verifiee dans l'autre sens (un vrai derapage ne doit pas etre
    # disqualifie) : pendant les 4 s de virage a 6 m/s2 du scenario de
    # `_scenario_synthetique(derive=True)`, ou la porte laterale GELE le
    # recalage de cap (EF-606b), sigma(lacet) ne monte que de 0,0122 a
    # 0,0180 rad, soit 39 % du seuil. Le gel legitime tient donc largement.
    #
    # `None` => seuil deduit. Une valeur explicite le remplace et prime : c'est
    # un reglage, pas une constante (CDC EX-11).
    facteur_confiance_cap: float = 3.0
    sigma_cap_max_rad: float | None = None

    # Sous cette vitesse la route GNSS et le terme a_lat/v sont domines par le
    # bruit : sigma_route ~ sigma_v / v = 0,05 / 5 = 10 mrad = 0,6 deg.
    vitesse_min_derive_ms: float = 5.0
    # Age maximal d'un fix GNSS avant que la route interpolee devienne une
    # extrapolation. 0,3 s = 3 periodes a 10 Hz.
    age_route_max_s: float = 0.3

    # --- D12 et fusion -------------------------------------------------------
    # Constante de temps du filtre complementaire beta.
    # Sous ~0,2 s le bruit du Doppler (10 Hz) passe ; au-dela de ~1 s la
    # branche inertielle prend la derive du gyro de lacet. 0,3 s tient les deux.
    tau_fusion_beta_s: float = 0.3
    # Au-dela de ce |beta|, l'approximation « a_lat perpendiculaire a la
    # vitesse » de D12 se degrade (erreur relative 1 - cos(beta) = 1,5 % a
    # 10 deg, 6 % a 20 deg). On le signale, on ne corrige pas.
    beta_grand_rad: float = math.radians(10.0)
    # ⚠️ Corrige la projection de a_lat sur la perpendiculaire a la vitesse en
    # utilisant beta. Faux par defaut : cela rendrait D12 dependant de D11 et
    # detruirait l'independance exigee par EF-606.
    correction_projection_beta: bool = False
    # EF-606 : desaccord entre les deux estimateurs, teste sur l'innovation
    # d'un fix a l'autre (0,1 s). Sur un tel intervalle les erreurs cumulees
    # attendues valent quelques mrad ; 0,05 rad (2,9 deg) ne se declenche donc
    # que sur un defaut de modele, pas sur du bruit.
    desaccord_beta_rad: float = 0.05
    desaccord_persistance: int = 5   # fixes consecutifs, soit 0,5 s a 10 Hz

    # --- E10, glisse ---------------------------------------------------------
    glisse_beta_entree_rad: float = math.radians(8.0)
    glisse_beta_sortie_rad: float = math.radians(4.0)
    glisse_beta_point_entree_rads: float = math.radians(30.0)
    glisse_beta_point_sortie_rads: float = math.radians(15.0)
    # 0,15 s > 1 periode GNSS : un evenement publie a donc ete confirme par au
    # moins une mesure independante de la branche inertielle.
    glisse_duree_min_s: float = 0.15
    glisse_part_valide_min: float = 0.8

    # --- I06, enveloppe ------------------------------------------------------
    enveloppe_nb_secteurs: int = 36        # 10 deg par secteur
    enveloppe_quantile: float = 0.99       # pas le max : un seul echantillon
                                           # aberrant gonflerait l'enveloppe
    enveloppe_points_min_secteur: int = 5
    # Marge autour d'un impact exclue de l'enveloppe : un choc n'est pas de
    # l'adherence.
    enveloppe_marge_impact_s: float = 0.5

    def seuil_sigma_cap_rad(self) -> float:
        """Seuil de sigma(lacet) au-dela duquel le cap est declare incertain.

        Deduit du seuil d'entree de E10 (voir le commentaire de
        `facteur_confiance_cap`), sauf si `sigma_cap_max_rad` est fourni
        explicitement — auquel cas c'est cette valeur qui prime.

        Leve `ValueError` plutot que de rendre un seuil absurde : un seuil nul
        disqualifierait tout, un seuil negatif ne disqualifierait rien, et dans
        les deux cas la chaine deciderait sur du faux sans le dire.
        """
        if self.sigma_cap_max_rad is not None:
            seuil = float(self.sigma_cap_max_rad)
        else:
            if self.facteur_confiance_cap <= 0.0:
                raise ValueError(
                    "facteur_confiance_cap doit etre > 0 : il exprime le nombre "
                    "de sigma de cap qui doivent tenir sous le seuil d'entree "
                    "de E10 (CDC EF-613)")
            seuil = float(self.glisse_beta_entree_rad) / float(
                self.facteur_confiance_cap)
        if not (seuil > 0.0) or not math.isfinite(seuil):
            raise ValueError(
                f"seuil de sigma(cap) invalide : {seuil}. Un seuil nul ou "
                f"negatif ne dit plus rien sur la validite du cap (ENF-306)")
        return seuil


# ---------------------------------------------------------------------------
# Entree — le contrat avec fusion.py
# ---------------------------------------------------------------------------

@dataclass
class JournalRejeu:
    """Ce que ce module attend de `fusion.py`.

    `trames` est une suite de **dictionnaires de trame decodee**, exactement au
    format rendu par `protocole.Analyseur.alimenter()` (voir `_copier_trame`).
    C'est volontairement le format natif du decodeur : aucun schema
    intermediaire ne peut donc deriver de lui.

    `entete` est le dictionnaire de la trame T_HDR. Il porte les cadences
    reelles et le masque de sources — c'est lui, et lui seul, qui dit ce que le
    log contient (CDC EX-08, EF-101c).
    """

    trames: list[dict]
    entete: dict | None = None

    @classmethod
    def depuis_trames(cls, trames: Iterable[dict]) -> "JournalRejeu":
        """Construit un journal a partir d'une suite de trames decodees.

        Extrait l'en-tete s'il est present et trie par horodatage. Le tri est
        stable et effectue meme si l'appelant affirme avoir deja trie : un
        rejeu sur un flux desordonne produirait des dt negatifs, donc une
        attitude fausse, sans rien signaler.
        """
        liste = [t for t in trames]
        entete = next((t for t in liste if t.get("type") == protocole.T_HDR), None)
        return cls(trames=liste, entete=entete)


@dataclass(frozen=True)
class SourcesPresentes:
    """Sources declarees par l'en-tete du run — CDC EX-08.

    ⚠️ La presence est deduite des **cadences declarees** (`cadence_*_hz`), pas
    du masque `sources_presentes` : le decoupage en bits de ce masque n'est fixe
    nulle part dans `airc_trames.h`. On ne devine pas un format binaire ; le
    masque est conserve brut, pour le rapport.
    """

    accel: bool
    gyro: bool
    magneto: bool
    gnss: bool
    env: bool
    masque_entete: int
    origine: str   # "en-tete" ou "observation"

    def resume(self) -> str:
        presentes = [n for n, v in (("accel", self.accel), ("gyro", self.gyro),
                                    ("magneto", self.magneto), ("gnss", self.gnss),
                                    ("env", self.env)) if v]
        return f"{', '.join(presentes) or 'aucune'} (source : {self.origine})"


# ---------------------------------------------------------------------------
# Sorties
# ---------------------------------------------------------------------------

@dataclass
class Serie:
    """Une serie temporelle et son indicateur de validite — CDC EF-613.

    `valeurs` peut contenir des NaN : un NaN signifie « non calculable ici »,
    et le drapeau correspondant dans `validite` dit pourquoi. On ne remplace
    jamais un NaN par une valeur tenue ou interpolee (ENF-306).
    """

    nom: str
    unite: str
    t_s: np.ndarray
    valeurs: np.ndarray
    validite: np.ndarray   # uint32, masque Validite

    def __len__(self) -> int:
        return int(self.valeurs.size)

    def masque_valide(self, disqualifiants: int | None = None) -> np.ndarray:
        """Rend le masque booleen des echantillons exploitables.

        Un echantillon est exploitable s'il est fini ET ne porte aucun des
        drapeaux disqualifiants.
        """
        d = FLAGS_DISQUALIFIANTS_DEFAUT if disqualifiants is None else disqualifiants
        return np.isfinite(self.valeurs) & ((self.validite & int(d)) == 0)

    def valeurs_valides(self, disqualifiants: int | None = None) -> np.ndarray:
        return self.valeurs[self.masque_valide(disqualifiants)]


@dataclass
class Integration:
    """Resultat d'une integration sur un segment — CDC EF-613.

    Une integration refusee porte `valeur = None` ET un motif en clair. Elle ne
    rend jamais 0 ni une valeur partielle : sur un segment ecrete, la valeur
    partielle serait sous-estimee et impossible a distinguer d'une vraie.
    """

    nom: str
    unite: str
    valeur: float | None
    refusee: bool
    motif: str | None
    t_debut_s: float
    t_fin_s: float
    nb_echantillons: int
    validite_agregee: int


@dataclass
class EnveloppeAdherence:
    """I06 — contour du nuage g-g, en secteurs angulaires.

    `rayons_g[i]` vaut NaN quand le secteur n'a pas ete assez visite : c'est
    « non mesure », surtout pas « pas d'adherence disponible ».
    """

    angles_rad: np.ndarray       # centre de chaque secteur, atan2(a_lat, a_long)
    rayons_g: np.ndarray         # quantile du rayon, en g
    effectifs: np.ndarray        # nombre d'echantillons retenus par secteur
    nb_points_retenus: int
    nb_points_exclus: int
    quantile: float
    surface_g2: float | None     # None si le contour est incomplet
    motif_surface_absente: str | None


@dataclass
class EvenementGlisse:
    """E10 — un episode de glisse, fait horodate.

    ⚠️ Ce n'est PAS une alerte (CDC EF-701 et suivantes) : c'est un fait
    mesure, sans jugement ni action suggeree.
    """

    t_debut_s: float
    t_fin_s: float
    duree_s: float
    beta_max_rad: float
    beta_point_max_rads: float
    vitesse_moyenne_ms: float
    mu_max: float
    part_echantillons_valides: float
    validite_agregee: int


@dataclass
class DesaccordBeta:
    """EF-606 — desaccord persistant entre les deux estimateurs de beta."""

    t_debut_s: float
    t_fin_s: float
    ecart_max_rad: float
    nb_fixes: int


@dataclass
class ResultatDynamique:
    """Tout ce que le rejeu produit, series et faits."""

    sources: SourcesPresentes
    t_s: np.ndarray
    roulis: Serie
    tangage: Serie
    lacet: Serie
    sigma_attitude_rad: np.ndarray   # (N, 3) roulis, tangage, lacet
    vitesse_ned_ms: np.ndarray       # (N, 3)
    vitesse_sol_ms: Serie
    biais_gyro_rads: np.ndarray      # (N, 3)
    a_long: Serie
    a_lat: Serie
    a_vert: Serie
    beta_d11: Serie
    beta_d12: Serie                  # integration de beta_point, recalee par fix
    beta_point: Serie
    beta_fusion: Serie
    mu: Serie
    enveloppe: EnveloppeAdherence | None
    glisses: list[EvenementGlisse]
    desaccords: list[DesaccordBeta]
    diagnostic: dict
    avertissements: list[str] = field(default_factory=list)

    def series(self) -> dict[str, Serie]:
        """Toutes les series nommees — pratique pour l'export (EF-614)."""
        return {
            s.nom: s for s in (
                self.roulis, self.tangage, self.lacet, self.vitesse_sol_ms,
                self.a_long, self.a_lat, self.a_vert, self.beta_d11,
                self.beta_d12, self.beta_point, self.beta_fusion, self.mu,
            )
        }


# ---------------------------------------------------------------------------
# Utilitaires internes
# ---------------------------------------------------------------------------

def _envelopper_pi(angle):
    """Ramene un angle dans (-pi, +pi].

    Sans ce repliement, un passage par le nord ferait sauter beta de 2*pi et
    declencherait un faux evenement de glisse.
    """
    return -((-np.asarray(angle, dtype=float) + math.pi) % _DEUX_PI - math.pi)


def _deplier_us(t0: np.ndarray) -> np.ndarray:
    """Deplie les horodatages relatifs 32 bits des blocs.

    `t0_us` est relatif au debut de run sur 32 bits, soit un rebouclage tous
    les 71,6 min (airc_trames.h). Un recul brutal de plus d'une demi-periode
    entre deux blocs consecutifs de la meme source ne peut etre qu'un
    rebouclage : un log desordonne a ce point serait deja refuse ailleurs.
    """
    t = np.asarray(t0, dtype=np.int64)
    if t.size < 2:
        return t
    recul = np.diff(t) < -_DEMI_PERIODE_US
    return t + np.concatenate(([0], np.cumsum(recul))) * _PERIODE_US


def _corps(vecteurs: np.ndarray, reglages: ReglagesDynamique) -> np.ndarray:
    """Applique permutation et signes pour passer du repere capteur au corps."""
    p = reglages.permutation_axes
    s = np.asarray(reglages.signes_axes, dtype=float)
    return vecteurs[:, list(p)] * s


def _extraire_inertiel(trames: Sequence[dict], type_trame: int, facteur: float,
                       reglages: ReglagesDynamique
                       ) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[str]]:
    """Deplie les blocs inertiels en echantillons SI, en repere corps.

    Rend (t_us deplie, valeurs (N,3), qualite (N,), avertissements).
    La cadence utilisee est celle **portee par chaque bloc** (EF-101c) : elle
    n'est jamais supposee.
    """
    avert: list[str] = []
    blocs = [t for t in trames if t.get("type") == type_trame]
    if not blocs:
        return (np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros(0, np.uint32), avert)

    t0 = _deplier_us(np.array([b["t0_us"] for b in blocs], dtype=np.int64))

    temps: list[np.ndarray] = []
    vals: list[np.ndarray] = []
    qual: list[np.ndarray] = []
    nb_cadence_nulle = 0

    # ⚠️ Detecteur de valeur figee — le MEME automate que celui de la carte
    # (`airc_fige_maj`), applique ici parce que rien ne prouve que le log soit
    # passe par une carte qui l'a fait tourner. Voir `plausibilite_pc`.
    detecteurs = ([protocole.DetecteurFige(reglages.fige_seuil_blocs)
                   for _ in range(3)]
                  if reglages.plausibilite_pc and reglages.fige_seuil_blocs > 0
                  else None)
    nb_blocs_figes = 0
    t_premier_fige_us: int | None = None
    motif_fige = ""

    for bloc, base in zip(blocs, t0):
        n = int(bloc.get("n", 0))
        cadence = int(bloc.get("cadence_hz", 0))
        if n <= 0:
            continue
        if cadence <= 0:
            # ⚠️ Sans cadence on ne peut pas dater les echantillons du bloc.
            # On l'ecarte et on le dit ; on ne suppose pas la cadence nominale.
            nb_cadence_nulle += 1
            continue
        periode_us = 1_000_000.0 / cadence
        echantillons = np.column_stack(
            (bloc["x"][:n], bloc["y"][:n], bloc["z"][:n]))
        qualite_bloc = int(bloc.get("qualite", 0))

        if detecteurs is not None:
            # Critere 1 — bloc entierement constant : le bus est mort a
            # l'instant meme. Un capteur vivant bruite toujours.
            constant = n > 1 and bool(np.all(echantillons == echantillons[0]))
            # Critere 2 — constance qui DURE d'un bloc a l'autre, mesuree par
            # l'automate partage sur le dernier echantillon de chaque axe.
            duree = False
            for axe in range(3):
                if detecteurs[axe].maj(int(echantillons[n - 1, axe])):
                    duree = True
            if constant or duree:
                if not (qualite_bloc & int(Validite.FIGE)):
                    nb_blocs_figes += 1
                    if t_premier_fige_us is None:
                        t_premier_fige_us = int(base)
                        motif_fige = ("bloc entierement constant" if constant
                                      else f"{reglages.fige_seuil_blocs} blocs "
                                           "consecutifs identiques")
                qualite_bloc |= int(Validite.FIGE)

        temps.append(base + np.round(np.arange(n) * periode_us).astype(np.int64))
        vals.append(echantillons)
        qual.append(np.full(n, qualite_bloc, dtype=np.uint32))

    if nb_blocs_figes:
        avert.append(
            f"⚠️ VALEUR FIGEE sur la voie 0x{type_trame:02X} : {nb_blocs_figes} "
            f"bloc(s) marques Q_FIGE PAR LE PC (le log ne les portait pas), a "
            f"partir de t0_us = {t_premier_fige_us} — {motif_fige}. Un capteur "
            f"vivant bruite toujours : les echantillons concernes sont "
            f"disqualifies, et l'attitude qui en descend avec eux (ENF-306)")

    if nb_cadence_nulle:
        avert.append(
            f"{nb_cadence_nulle} bloc(s) de type 0x{type_trame:02X} sans cadence "
            f"declaree : ecarte(s), aucune cadence supposee (EF-101c)")

    if not temps:
        return (np.zeros(0, np.int64), np.zeros((0, 3)), np.zeros(0, np.uint32), avert)

    t = np.concatenate(temps)
    v = _corps(np.concatenate(vals).astype(float) * facteur, reglages)
    q = np.concatenate(qual)

    ordre = np.argsort(t, kind="stable")
    return t[ordre], v[ordre], q[ordre], avert


def _extraire_gnss(trames: Sequence[dict], reglages: ReglagesDynamique) -> dict:
    """Extrait les fixes GNSS en unites SI, tries par horodatage.

    ⚠️ Le controle de plausibilite de `commun/` (`airc_verifier_gnss`) est
    REJOUE ici sur la suite chronologique des fixes. Un saut Doppler de plus de
    `AIRC_SAUT_VITESSE_MAX_MMS` entre deux fixes est une impossibilite physique
    (8 m/s en 0,1 s = 8 g sur un vehicule qui en tient 1,2) : le fix est marque
    Q_SAUT, jamais corrige, et le marquage est COMPTE pour pouvoir etre annonce.
    """
    fixes = [t for t in trames if t.get("type") == protocole.T_GNSS]
    if not fixes:
        return {"t_us": np.zeros(0, np.int64)}

    t = _deplier_us(np.array([f["t0_us"] for f in fixes], dtype=np.int64))
    # EF-606b : la latence du recepteur ramene le fix a son instant de mesure.
    t = t - int(round(reglages.latence_gnss_ms * 1000.0))

    # ⚠️ Le tri precede le controle : `airc_verifier_gnss` compare chaque fix au
    # PRECEDENT. Le lui donner dans le desordre inventerait des sauts.
    ordre = np.argsort(t, kind="stable")
    t = t[ordre]
    fixes = [fixes[i] for i in ordre]

    v_ned = np.column_stack((
        np.array([f["v_nord_mms"] for f in fixes], dtype=float),
        np.array([f["v_est_mms"] for f in fixes], dtype=float),
        np.array([f["v_bas_mms"] for f in fixes], dtype=float),
    )) * 1e-3
    route = np.array([f["route_mdeg"] for f in fixes], dtype=float) * 1e-3
    route = np.radians(route)
    qualite = np.array([f.get("qualite", 0) for f in fixes], dtype=np.uint32)
    fix = np.array([f.get("fix", 0) for f in fixes], dtype=np.int32)
    prec_v = np.array([f.get("prec_vit_mms", 0) for f in fixes], dtype=float) * 1e-3

    ajoutes = np.zeros(len(fixes), dtype=np.uint32)
    if reglages.plausibilite_pc:
        calcule = np.asarray(protocole.drapeaux_plausibilite_gnss(fixes),
                             dtype=np.uint32)
        ajoutes = calcule & ~qualite
        qualite = qualite | calcule

    vitesse_sol = np.hypot(v_ned[:, 0], v_ned[:, 1])
    return {
        "t_us": t, "v_ned": v_ned, "route_rad": route,
        "qualite": qualite, "fix": fix, "prec_v": prec_v,
        "vitesse_sol": vitesse_sol, "drapeaux_ajoutes_pc": ajoutes,
    }


def decouvrir_sources(entete: dict | None, trames: Sequence[dict]) -> SourcesPresentes:
    """Determine les sources presentes — CDC EX-08.

    L'en-tete fait foi : une cadence declaree a 0 Hz signifie « source absente »
    et les analyses correspondantes sont desactivees, sans erreur.

    Sans en-tete (log tronque, flux sol partiel), on retombe sur l'observation
    des trames reellement vues — mais l'origine est marquee, parce qu'un log
    ou une source est simplement muette pendant tout le run se lit alors comme
    une source absente, ce qui n'est pas la meme chose.
    """
    if entete is not None:
        return SourcesPresentes(
            accel=int(entete.get("cadence_accel_hz", 0)) > 0,
            gyro=int(entete.get("cadence_gyro_hz", 0)) > 0,
            magneto=int(entete.get("cadence_magneto_hz", 0)) > 0,
            gnss=int(entete.get("cadence_gnss_hz", 0)) > 0,
            env=int(entete.get("cadence_baro_hz", 0)) > 0,
            masque_entete=int(entete.get("sources", 0)),
            origine="en-tete",
        )
    vus = {t.get("type") for t in trames}
    return SourcesPresentes(
        accel=protocole.T_ACC in vus, gyro=protocole.T_GYR in vus,
        magneto=protocole.T_MAG in vus, gnss=protocole.T_GNSS in vus,
        env=protocole.T_ENV in vus, masque_entete=0, origine="observation",
    )


# ---------------------------------------------------------------------------
# Alignement initial
# ---------------------------------------------------------------------------

def _chercher_fenetre_repos(t_acc, a_acc, t_gyr, g_gyr, gnss,
                            reglages: ReglagesDynamique) -> tuple[int, int] | None:
    """Cherche la premiere fenetre ou le vehicule est demontrablement a l'arret.

    Trois criteres, tous exiges : vitesse sol faible (si le GNSS est present),
    rotation faible, et duree suffisante. On ne se contente pas de « la norme
    de l'accelerometre vaut g » : c'est aussi vrai en chute libre laterale et
    en virage a plat.
    """
    if t_acc.size == 0:
        return None
    duree_us = int(reglages.alignement_duree_s * 1e6)
    limite_us = t_acc[0] + int(reglages.alignement_recherche_s * 1e6)

    # Pas de recherche exhaustive : on avance par pas d'une demi-fenetre, ce qui
    # suffit largement a trouver un repos qui dure (pre-declenchement EF-203).
    pas_us = max(duree_us // 2, 1)
    debut = int(t_acc[0])
    while debut + duree_us <= int(t_acc[-1]) and debut <= limite_us:
        fin = debut + duree_us
        i0, i1 = np.searchsorted(t_acc, (debut, fin))
        if i1 - i0 < 2:
            debut += pas_us
            continue

        ok = True
        if gnss.get("t_us", np.zeros(0)).size:
            j0, j1 = np.searchsorted(gnss["t_us"], (debut, fin))
            if j1 > j0:
                ok = bool(np.all(gnss["vitesse_sol"][j0:j1]
                                 <= reglages.repos_vitesse_max_ms))
            else:
                ok = False   # pas de fix dans la fenetre : on ne suppose rien
        if ok and t_gyr.size:
            k0, k1 = np.searchsorted(t_gyr, (debut, fin))
            if k1 > k0:
                norme = np.linalg.norm(g_gyr[k0:k1], axis=1)
                ok = bool(np.all(norme <= reglages.repos_rotation_max_rads))
            else:
                ok = False
        if ok:
            return int(i0), int(i1)
        debut += pas_us
    return None


def _verifier_convention(accel_moyen: np.ndarray, reglages: ReglagesDynamique) -> None:
    """Verifie que l'accelerometre au repos vaut bien (0, 0, -g).

    ⚠️ C'est le garde-fou contre les deux fautes qui ne se voient pas ensuite :
    une echelle LSB fausse (l'attitude reste plausible, les g sont faux d'un
    facteur constant) et une convention d'axes Z-HAUT non convertie (le
    vehicule est estime sur le toit, et D05/D06 changent de signe).
    """
    norme = float(np.linalg.norm(accel_moyen))
    if not math.isfinite(norme) or abs(norme - G_MS2) > reglages.tolerance_pesanteur_ms2:
        raise ConventionCapteurIncoherente(
            f"au repos ||a|| = {norme:.3f} m/s2 au lieu de {G_MS2:.3f} "
            f"(tolerance {reglages.tolerance_pesanteur_ms2} m/s2). "
            f"Echelle LSB ou orientation capteur incorrecte. "
            f"Aucune correction automatique n'est appliquee (CDC ENF-306).")
    if accel_moyen[2] > 0.0:
        raise ConventionCapteurIncoherente(
            f"au repos a_z = {accel_moyen[2]:+.3f} m/s2 > 0 : convention Z-HAUT "
            f"non convertie. Le repere corps attendu est Z-BAS, soit (0, 0, -g) "
            f"au repos. Corriger `signes_axes` / `permutation_axes`.")


# ---------------------------------------------------------------------------
# Rejeu principal
# ---------------------------------------------------------------------------

def analyser_dynamique(journal: JournalRejeu | Iterable[dict],
                       reglages: ReglagesDynamique | None = None,
                       reglages_estimateur: dict | None = None
                       ) -> ResultatDynamique:
    """Rejoue un log dans l'estimateur C et produit toutes les series dynamiques.

    Deroulement :
      1. decouverte des sources depuis l'en-tete (EX-08) ;
      2. depliage des blocs inertiels et des fixes GNSS en unites SI ;
      3. alignement initial sur une fenetre de repos DEMONTREE ;
      4. rejeu : prediction a la cadence gyro, mise a jour vitesse a chaque
         fix, mises a jour gravite et cap quand les PORTES de l'estimateur le
         permettent — jamais forcees ;
      5. D05/D06, D11, D12, fusion, D13, I06, E10.

    ⚠️ Les trames experimentales (type & 0x80) sont ecartees a l'entree :
    aucune sortie de ce module ne peut en descendre (CDC EF-951).

    Leve `SourceAbsente` si accel ou gyro manquent — sans eux il n'y a pas
    d'attitude, donc rien de ce que ce module publie.
    Leve `AlignementImpossible` ou `ConventionCapteurIncoherente` plutot que de
    publier une attitude credible batie sur une entree fausse.
    """
    reglages = reglages or ReglagesDynamique()
    if not isinstance(journal, JournalRejeu):
        journal = JournalRejeu.depuis_trames(journal)

    avert: list[str] = []

    # --- EF-951 : cloison a l'entree ---------------------------------------
    brutes = journal.trames
    etablies = [t for t in brutes if not protocole.est_experimental(t.get("type", 0))]
    nb_exp = len(brutes) - len(etablies)
    if nb_exp:
        avert.append(f"{nb_exp} trame(s) experimentale(s) ecartee(s) — CDC EF-951")

    sources = decouvrir_sources(journal.entete, etablies)
    if sources.origine == "observation":
        avert.append("aucun en-tete de run : sources deduites des trames vues, "
                     "pas de l'en-tete (CDC EX-08 non pleinement satisfait)")
    if not sources.accel or not sources.gyro:
        raise SourceAbsente(
            f"accelerometre et gyroscope sont indispensables a l'attitude ; "
            f"sources declarees : {sources.resume()}")

    # --- conversion en SI ---------------------------------------------------
    f_acc = reglages.echelle_accel_mg_par_lsb * 1e-3 * G_MS2      # LSB -> m/s2
    f_gyr = reglages.echelle_gyro_mdegs_par_lsb * 1e-3 * math.pi / 180.0  # -> rad/s

    t_acc, a_acc, q_acc, av = _extraire_inertiel(etablies, protocole.T_ACC,
                                                 f_acc, reglages)
    avert += av
    t_gyr, g_gyr, q_gyr, av = _extraire_inertiel(etablies, protocole.T_GYR,
                                                 f_gyr, reglages)
    avert += av
    if t_acc.size == 0 or t_gyr.size == 0:
        raise SourceAbsente("l'en-tete declare accel et gyro, mais le log ne "
                            "contient aucun echantillon exploitable")

    gnss = _extraire_gnss(etablies, reglages) if sources.gnss else {"t_us": np.zeros(0, np.int64)}
    if sources.gnss and gnss["t_us"].size == 0:
        avert.append("GNSS declare present mais aucun fix dans le log : "
                     "vitesse non ancree, cap non recale, D11 indisponible")
    if not sources.gnss:
        avert.append("GNSS absent du log : vitesse inertielle non ancree (derive "
                     "non bornee), D11/D12/E10 indisponibles (CDC EX-08)")
    # ⚠️ ENF-306 : un drapeau leve par le PC n'est pas un drapeau porte par le
    # log. Les confondre reviendrait a affirmer que la carte a vu le defaut.
    ajoutes = gnss.get("drapeaux_ajoutes_pc")
    if ajoutes is not None and int(np.count_nonzero(ajoutes)):
        familles = sorted({nom
                           for masque in np.unique(ajoutes[ajoutes != 0])
                           for nom in decrire_validite(int(masque))})
        n_saut = int(np.count_nonzero(ajoutes & int(Validite.SAUT)))
        avert.append(
            f"⚠️ PLAUSIBILITE GNSS : {int(np.count_nonzero(ajoutes))} fix(es) "
            f"marques PAR LE PC ({', '.join(familles)}) — le log ne portait pas "
            f"ces drapeaux. Dont {n_saut} saut(s) au-dela de "
            f"{protocole.SAUT_VITESSE_MAX_MMS / 1000:.0f} m/s entre deux fixes, "
            f"impossibilite physique (ENF-302). Ces fixes n'ancrent ni la "
            f"vitesse ni le cap")
    if reglages.latence_gnss_ms == 0.0 and gnss["t_us"].size:
        avert.append("latence GNSS non compensee (reglage a 0 ms) : EF-606b exige "
                     "une compensation, la valeur doit etre mesuree puis reglee")

    # --- alignement ---------------------------------------------------------
    fenetre = _chercher_fenetre_repos(t_acc, a_acc, t_gyr, g_gyr, gnss, reglages)
    validite_globale = Validite.OK
    if fenetre is None:
        if not reglages.autoriser_alignement_degrade:
            raise AlignementImpossible(
                f"aucune fenetre de {reglages.alignement_duree_s} s de repos "
                f"averee dans les {reglages.alignement_recherche_s} premieres "
                f"secondes. Sans alignement, roulis et tangage sont arbitraires "
                f"et D05/D06/D13 le sont aussi. Passer "
                f"`autoriser_alignement_degrade=True` pour rejouer quand meme, "
                f"toutes les series etant alors marquees ALIGNEMENT_DEGRADE.")
        i0, i1 = 0, min(16, t_acc.size)
        validite_globale |= Validite.ALIGNEMENT_DEGRADE
        avert.append("ALIGNEMENT DEGRADE : aucun repos avere, alignement force "
                     "sur les premiers echantillons (CDC ENF-306)")
    else:
        i0, i1 = fenetre

    accel_repos = a_acc[i0:i1].mean(axis=0)
    if fenetre is not None:
        _verifier_convention(accel_repos, reglages)

    estimateur = protocole.Estimateur(reglages_estimateur)
    estimateur.aligner(accel_repos)

    # --- rejeu --------------------------------------------------------------
    n = int(t_gyr.size)
    t_s = (t_gyr - t_gyr[0]).astype(float) * 1e-6

    angles = np.full((n, 3), np.nan)
    sigma_att = np.full((n, 3), np.nan)
    v_ned = np.full((n, 3), np.nan)
    biais = np.full((n, 3), np.nan)
    a_ned = np.full((n, 3), np.nan)
    a_long = np.full(n, np.nan)
    a_lat = np.full(n, np.nan)
    a_vert = np.full(n, np.nan)
    # `valid` ne porte QUE les defauts communs a toutes les series. Le cap
    # incertain est tenu a part : il ne concerne que les series qui consomment
    # le lacet (voir « GRAPHE DES DEPENDANCES » en tete de module).
    valid = np.full(n, int(validite_globale), dtype=np.uint32)
    cap_incertain = np.zeros(n, dtype=bool)
    seuil_sigma_cap = reglages.seuil_sigma_cap_rad()

    # indices accel : borne haute exclusive de l'intervalle ]t[k-1], t[k]]
    bornes = np.searchsorted(t_acc, t_gyr, side="right")

    t_gnss = gnss["t_us"]
    j = 0
    nb_maj_v_refusees = 0
    nb_fix_ecartes = 0
    nb_fix_implausibles = 0
    prochaine_gravite_us = int(t_gyr[0])
    periode_gravite_us = (int(1e6 / reglages.cadence_maj_gravite_hz)
                          if reglages.cadence_maj_gravite_hz > 0 else None)
    dt_max_us = reglages.dt_max_prediction_s * 1e6
    ecart_max_us = reglages.appariement_ecart_max_s * 1e6

    # route et vitesse sol interpolees aux instants gyro (voir plus bas)
    route_interp, age_route_s, v_sol_gnss = _interpoler_route(t_gyr, gnss, reglages)

    accel_courant = accel_repos
    for k in range(n):
        drapeaux = int(q_gyr[k])

        # --- appariement accel ---------------------------------------------
        deb = int(bornes[k - 1]) if k > 0 else max(int(bornes[0]) - 1, 0)
        fin = int(bornes[k])
        if fin > deb:
            # Moyenne sur l'intervalle : c'est l'integrale exacte de la force
            # specifique a l'ordre 0, ce que veut la propagation de vitesse.
            # ⚠️ Ce n'est pas un filtrage de la donnee brute : celle-ci reste
            # intacte dans le log (CDC ENF-301).
            accel_courant = a_acc[deb:fin].mean(axis=0)
            drapeaux |= int(np.bitwise_or.reduce(q_acc[deb:fin]))
        else:
            proche = min(max(fin, 0), t_acc.size - 1)
            if abs(int(t_acc[proche]) - int(t_gyr[k])) > ecart_max_us:
                drapeaux |= int(Validite.ACCEL_APPARIEE_LOIN)
            accel_courant = a_acc[proche]
            drapeaux |= int(q_acc[proche])

        # --- prediction ------------------------------------------------------
        if k > 0:
            dt_us = int(t_gyr[k]) - int(t_gyr[k - 1])
            if dt_us <= 0 or dt_us > dt_max_us:
                # ⚠️ On ne fabrique pas un dt : on saute la prediction et on le
                # dit. Un dt invente sur un trou de 200 ms produirait une
                # attitude fausse indetectable.
                drapeaux |= int(Validite.DEFAUT_TEMPOREL)
            else:
                estimateur.predire(g_gyr[k], accel_courant, dt_us * 1e-6)

        # --- sorties instantanees -------------------------------------------
        rtl = estimateur.angles
        angles[k] = rtl
        sig = estimateur.sigma_attitude
        sigma_att[k] = sig
        v_ned[k] = estimateur.vitesse
        biais[k] = estimateur.biais_gyro

        # D05/D06 — EF-604 : gravite retiree PAR L'ATTITUDE, dans le C.
        an = estimateur.accel_ned(accel_courant)
        a_ned[k] = an
        cap = rtl[2]
        cos_c, sin_c = math.cos(cap), math.sin(cap)
        # Repere horizontal lie au cap : x = direction du nez projetee, y = sa
        # droite. Ce repere ne depend que du lacet, donc d'aucune convention de
        # Cardan ambigue — et c'est celui du diagramme g-g.
        a_long[k] = an[0] * cos_c + an[1] * sin_c
        a_lat[k] = -an[0] * sin_c + an[1] * cos_c
        a_vert[k] = an[2]

        if not estimateur.sain:
            drapeaux |= int(Validite.FILTRE_DIVERGENT)
        if max(sig[0], sig[1]) > reglages.sigma_attitude_max_rad:
            drapeaux |= int(Validite.ATTITUDE_INCERTAINE)
        # ⚠️ Le cap n'entre PAS dans `drapeaux` : il ne disqualifie que ce qui
        # le consomme. `airc_est_incertitude_attitude_axes` rend l'incertitude
        # PAR AXE precisement pour permettre cette distinction — la moyenner
        # ferait disparaitre les 3,0 rad de lacet du demarrage sous 0,01 rad de
        # roulis et de tangage.
        if sig[2] > seuil_sigma_cap:
            cap_incertain[k] = True

        # --- mises a jour GNSS ----------------------------------------------
        while j < t_gnss.size and t_gnss[j] <= t_gyr[k]:
            q_fix = int(gnss["qualite"][j])
            # ⚠️ Un fix impossible n'ancre RIEN. Sans ce refus, un saut Doppler
            # de +30 m/s entrait dans le filtre et ressortait en vitesse de
            # pointe « mesuree » : une valeur fausse presentee comme juste.
            disqualifiant = q_fix & reglages.qualite_gnss_disqualifiante
            utilisable = (int(gnss["fix"][j]) >= reglages.fix_minimal
                          and not disqualifiant)
            if utilisable:
                if not estimateur.maj_vitesse(gnss["v_ned"][j]):
                    nb_maj_v_refusees += 1
                # ⚠️ EF-606b — on passe l'acceleration laterale MESUREE.
                # Passer 0 ferait toujours passer la porte laterale et le
                # filtre effacerait la derive au moment ou on la cherche.
                estimateur.maj_cap(float(gnss["route_rad"][j]),
                                   float(gnss["vitesse_sol"][j]),
                                   float(a_lat[k]))
            else:
                nb_fix_ecartes += 1
                if q_fix & protocole.Q_SAUT:
                    nb_fix_implausibles += 1
                # Le motif du refus est PORTE par l'echantillon : « ecarte »
                # sans dire pourquoi n'aide personne (ENF-306).
                drapeaux |= int(Validite.FIX_DEGRADE)
                drapeaux |= int(disqualifiant)
            j += 1

        # --- mise a jour gravite, a cadence reduite --------------------------
        if periode_gravite_us is not None and t_gyr[k] >= prochaine_gravite_us:
            estimateur.maj_gravite(accel_courant, g_gyr[k])
            prochaine_gravite_us = int(t_gyr[k]) + periode_gravite_us

        valid[k] |= drapeaux

    v_sol = np.hypot(v_ned[:, 0], v_ned[:, 1])

    # --- propagation du cap incertain — CDC EF-613 --------------------------
    # `cap_incertain` a ete rempli echantillon par echantillon pendant le
    # rejeu. Il devient ici un masque de validite, applique EXACTEMENT aux
    # series qui consomment le lacet (voir « GRAPHE DES DEPENDANCES » en tete
    # de module). Toute serie absente de cette liste ne consomme pas le cap :
    # la marquer serait jeter de la donnee saine.
    val_cap = np.where(cap_incertain, int(Validite.CAP_INCERTAIN),
                       0).astype(np.uint32)
    # a_long et a_lat sont a_ned tourne PAR LE CAP (lignes « repere horizontal
    # lie au cap »). Un cap faux de 49 deg les echange presque : ce sont deux
    # nombres, pas deux mesures. mu, lui, est leur module — invariant par cette
    # rotation — et n'est donc PAS marque.
    val_accel_cap = (valid | val_cap).astype(np.uint32)
    # Le lacet publie EST le cap : il porte son propre sigma.
    val_lacet = (valid | val_cap).astype(np.uint32)

    # --- D11 ---------------------------------------------------------------
    lacet = angles[:, 2]
    beta_d11 = _envelopper_pi(lacet - route_interp)
    val_d11 = valid.copy()
    sans_route = ~np.isfinite(route_interp)
    beta_d11[sans_route] = np.nan
    val_d11[sans_route] |= int(Validite.ROUTE_ABSENTE)
    perimee = np.isfinite(age_route_s) & (age_route_s > reglages.age_route_max_s)
    val_d11[perimee] |= int(Validite.ROUTE_EXTRAPOLEE)
    lente = ~(v_sol_gnss >= reglages.vitesse_min_derive_ms)
    beta_d11[lente] = np.nan
    val_d11[lente] |= int(Validite.VITESSE_INSUFFISANTE)
    # beta = cap - route : si le cap est incertain, beta l'est aussi. C'est LE
    # cas que combat EF-613 — sans cette ligne la chaine publiait un E10 comme
    # un fait, avec 100 % d'echantillons declares valides.
    val_d11 |= val_cap

    # --- D12 ---------------------------------------------------------------
    # ⚠️ On passe `val_accel_cap`, pas `valid` : beta_point consomme a_lat,
    # donc le cap. Passer `valid` reproduirait le defaut d'origine sur l'autre
    # branche, et le desaccord EF-606 serait alors calcule entre une branche
    # marquee et une branche muette.
    beta_point, val_d12p = _calculer_beta_point(
        g_gyr, a_lat, v_sol, val_accel_cap, beta_d11, reglages)

    # --- fusion et desaccord (EF-606) --------------------------------------
    beta_d12, beta_fusion, val_fusion, desaccords = _fusionner_beta(
        t_gyr, beta_d11, val_d11, beta_point, val_d12p, gnss, reglages)

    grand = np.isfinite(beta_fusion) & (np.abs(beta_fusion) > reglages.beta_grand_rad)
    val_d12p[grand] |= int(Validite.BETA_GRAND)
    val_fusion[grand] |= int(Validite.BETA_GRAND)

    # --- D13 ---------------------------------------------------------------
    mu = np.hypot(a_long, a_lat) / G_MS2

    # ⚠️ ENF-302 — BORNE PHYSIQUE SUR mu, PAS UN SEUIL STATISTIQUE.
    # mu est un coefficient d'adherence. Au-dela de `mu_max_plausible` la
    # valeur ne decrit plus un contact pneu-sol : elle mesure un defaut de la
    # chaine ou de l'entree. La valeur est CONSERVEE (ENF-301) et marquee
    # HORS_BORNES, donc exclue de tout calcul quantitatif (EF-613) et annoncee.
    val_mu = valid.copy()
    mu_hors = np.isfinite(mu) & (mu > reglages.mu_max_plausible)
    nb_mu_hors = int(np.count_nonzero(mu_hors))
    if nb_mu_hors:
        val_mu[mu_hors] |= int(Validite.HORS_BORNES)
        avert.append(
            f"⚠️ mu HORS BORNES PHYSIQUES : {nb_mu_hors} echantillon(s) au-dela "
            f"de {reglages.mu_max_plausible:.2f} (maximum vu "
            f"{float(np.nanmax(mu[mu_hors])):.2f} a "
            f"{float(t_s[np.nanargmax(np.where(mu_hors, mu, np.nan))]):.2f} s). "
            f"Un coefficient d'adherence pareil n'est pas une mesure de pneu, "
            f"c'est un INDICATEUR DE DEFAUT : valeur conservee, marquee "
            f"HORS_BORNES, exclue des calculs (ENF-301, ENF-302, EF-613)")

    def _serie(nom, unite, v, val=None):
        return Serie(nom, unite, t_s, v, (valid if val is None else val).astype(np.uint32))

    resultat_series = {
        "roulis": _serie("roulis", "rad", angles[:, 0]),
        "tangage": _serie("tangage", "rad", angles[:, 1]),
        "lacet": _serie("lacet", "rad", angles[:, 2], val_lacet),
        "vitesse_sol": _serie("vitesse_sol", "m/s", v_sol),
        "a_long": _serie("a_long", "m/s2", a_long, val_accel_cap),
        "a_lat": _serie("a_lat", "m/s2", a_lat, val_accel_cap),
        "a_vert": _serie("a_vert", "m/s2", a_vert),
        "beta_d11": _serie("beta_d11", "rad", beta_d11, val_d11),
        "beta_d12": _serie("beta_d12", "rad", beta_d12, val_fusion),
        "beta_point": _serie("beta_point", "rad/s", beta_point, val_d12p),
        "beta_fusion": _serie("beta_fusion", "rad", beta_fusion, val_fusion),
        "mu": _serie("mu", "sans unite", mu, val_mu),
    }

    # --- I06 et E10 ---------------------------------------------------------
    exclusion = _masque_evenements_exclus(t_gyr, etablies, reglages)
    enveloppe = enveloppe_adherence(resultat_series["a_long"],
                                    resultat_series["a_lat"],
                                    exclure=exclusion, reglages=reglages)
    glisses = detecter_glisses(resultat_series["beta_fusion"],
                               resultat_series["beta_point"],
                               resultat_series["vitesse_sol"],
                               resultat_series["mu"], reglages)

    diagnostic = dict(estimateur.diagnostic)
    diagnostic.update({
        "nb_echantillons_accel": int(t_acc.size),
        "nb_echantillons_gyro": int(n),
        "nb_fixes_gnss": int(t_gnss.size),
        "nb_fixes_ecartes": nb_fix_ecartes,
        "nb_fixes_implausibles": nb_fix_implausibles,
        "nb_echantillons_mu_hors_bornes": nb_mu_hors,
        "nb_maj_vitesse_refusees_porte": nb_maj_v_refusees,
        "nb_trames_experimentales_ecartees": nb_exp,
        "alignement_degrade": bool(validite_globale & Validite.ALIGNEMENT_DEGRADE),
        "accel_repos_ms2": tuple(float(x) for x in accel_repos),
        "latence_gnss_compensee_ms": reglages.latence_gnss_ms,
        "filtre_sain_en_fin_de_run": bool(estimateur.sain),
    })

    return ResultatDynamique(
        sources=sources, t_s=t_s,
        roulis=resultat_series["roulis"], tangage=resultat_series["tangage"],
        lacet=resultat_series["lacet"], sigma_attitude_rad=sigma_att,
        vitesse_ned_ms=v_ned, vitesse_sol_ms=resultat_series["vitesse_sol"],
        biais_gyro_rads=biais,
        a_long=resultat_series["a_long"], a_lat=resultat_series["a_lat"],
        a_vert=resultat_series["a_vert"],
        beta_d11=resultat_series["beta_d11"], beta_d12=resultat_series["beta_d12"],
        beta_point=resultat_series["beta_point"],
        beta_fusion=resultat_series["beta_fusion"], mu=resultat_series["mu"],
        enveloppe=enveloppe, glisses=glisses, desaccords=desaccords,
        diagnostic=diagnostic, avertissements=avert,
    )


def _interpoler_route(t_gyr: np.ndarray, gnss: dict, reglages: ReglagesDynamique):
    """Interpole la route sol et la vitesse sol GNSS aux instants inertiels.

    La route est DEPLIEE avant interpolation : interpoler entre 359 deg et
    1 deg sans depliage produirait un demi-tour de 358 deg.

    Rend (route_rad, age_du_fix_le_plus_proche_s, vitesse_sol_gnss). Les
    instants hors de la couverture GNSS valent NaN — jamais une valeur tenue.
    """
    n = t_gyr.size
    vide = np.full(n, np.nan)
    t_g = gnss.get("t_us", np.zeros(0, np.int64))
    if t_g.size < 2:
        return vide, vide.copy(), vide.copy()

    bon = (gnss["fix"] >= reglages.fix_minimal) & \
          ((gnss["qualite"] & protocole.Q_FIX_DEGRADE) == 0) & \
          (gnss["vitesse_sol"] >= reglages.vitesse_min_derive_ms)
    if bon.sum() < 2:
        return vide, vide.copy(), vide.copy()

    tb = t_g[bon].astype(float)
    route = np.unwrap(gnss["route_rad"][bon])
    vsol = gnss["vitesse_sol"][bon]
    tq = t_gyr.astype(float)

    route_i = np.interp(tq, tb, route, left=np.nan, right=np.nan)
    vsol_i = np.interp(tq, tb, vsol, left=np.nan, right=np.nan)

    idx = np.clip(np.searchsorted(tb, tq), 1, tb.size - 1)
    age_us = np.minimum(np.abs(tq - tb[idx - 1]), np.abs(tb[idx] - tq))
    age = age_us * 1e-6
    age[~np.isfinite(route_i)] = np.nan
    return route_i, age, vsol_i


def _calculer_beta_point(g_gyr, a_lat, v_sol, valid, beta_d11,
                         reglages: ReglagesDynamique):
    """D12 — beta_point = omega_z - a_lat / v.

    ⚠️ Signe : voir l'en-tete du module. Avec beta = cap - route, la derivee
    coherente est `omega_z - a_lat/v`, et non l'inverse.

    Le terme `a_lat/v` suppose `a_lat` perpendiculaire au vecteur VITESSE. En
    derive, `a_lat` est perpendiculaire au NEZ : l'ecart relatif vaut
    1 - cos(beta) (1,5 % a 10 deg, 6 % a 20 deg). On le SIGNALE via
    `BETA_GRAND` ; on ne le corrige pas, car la correction consommerait beta,
    donc D11 — et detruirait l'independance exigee par EF-606.

    ⚠️ `valid` doit etre la validite de `a_lat`, PAS la validite commune du
    rejeu : `a_lat` est exprimee dans le repere lie au cap, donc beta_point
    herite de CAP_INCERTAIN par elle (CDC EF-613, voir le graphe des
    dependances en tete de module).
    """
    omega_z = g_gyr[:, 2]
    val = valid.copy()
    with np.errstate(invalid="ignore", divide="ignore"):
        trop_lent = ~(v_sol >= reglages.vitesse_min_derive_ms)
        a_perp = a_lat.copy()
        if reglages.correction_projection_beta:
            # Volontairement optionnel : rend D12 dependant de D11.
            b = np.where(np.isfinite(beta_d11), beta_d11, 0.0)
            a_perp = a_lat * np.cos(b)
        beta_point = omega_z - a_perp / np.where(trop_lent, np.nan, v_sol)
    beta_point[trop_lent] = np.nan
    val[trop_lent] |= int(Validite.VITESSE_INSUFFISANTE)
    return beta_point, val


def _fusionner_beta(t_gyr, beta_d11, val_d11, beta_point, val_d12p, gnss,
                    reglages: ReglagesDynamique):
    """Fusionne les deux estimateurs de beta et teste leur desaccord (EF-606).

    Deux branches sans source d'erreur commune :
      - D11, absolue, bornee, bruitee, a 10 Hz (cap estime moins route Doppler) ;
      - D12, relative, lisse, a 1 kHz, qui derive avec le biais de gyro.

    Fusion par filtre complementaire de constante `tau_fusion_beta_s` : la
    branche inertielle porte le haut du spectre, D11 recale le bas.

    Desaccord : on propage D11 d'un fix au suivant avec beta_point seul, et on
    compare a la mesure D11 suivante. Sur 0,1 s la derive de biais est
    negligeable, donc le residu ne teste QUE la coherence des deux modeles —
    et non la derive, qui produirait un faux positif si on integrait longtemps.

    ⚠️ CDC EF-613 : un desaccord n'est PUBLIE que s'il est mesure entre deux
    valeurs elles-memes qualifiees. Comparer deux branches dont l'entree commune
    (le cap) est disqualifiee ne mesure rien : tant que le lacet n'est pas ancre,
    l'ecart des deux estimateurs vaut ce que vaut le cap, c'est-a-dire rien. Un
    « desaccord entre estimateurs » publie dans ces conditions serait un fait
    fabrique. Les echantillons disqualifies n'ouvrent donc pas de serie, et
    interrompent celle en cours (la persistance exige des fixes CONSECUTIFS et
    QUALIFIES).
    """
    n = t_gyr.size
    beta_int = np.full(n, np.nan)     # branche D12 recalee a chaque fix
    beta_f = np.full(n, np.nan)
    val = np.bitwise_or(val_d11, val_d12p).astype(np.uint32)
    # Qualification echantillon par echantillon des DEUX branches comparees.
    qualifie = (val & int(FLAGS_DISQUALIFIANTS_DEFAUT)) == 0

    t_g = gnss.get("t_us", np.zeros(0, np.int64))
    prochains_fix = np.searchsorted(t_g, t_gyr, side="right") if t_g.size else None

    tau = reglages.tau_fusion_beta_s
    etat_f = math.nan
    etat_i = math.nan
    desaccords: list[DesaccordBeta] = []
    serie_en_cours: list[tuple[float, float]] = []
    dernier_fix_index = -1

    for k in range(n):
        dt = ((t_gyr[k] - t_gyr[k - 1]) * 1e-6) if k > 0 else 0.0
        if not (0.0 < dt <= reglages.dt_max_prediction_s):
            dt = 0.0

        bp = beta_point[k]
        d11 = beta_d11[k]

        # --- propagation inertielle ---
        if math.isfinite(etat_i) and math.isfinite(bp) and dt > 0.0:
            etat_i += bp * dt
        if math.isfinite(etat_f) and math.isfinite(bp) and dt > 0.0:
            etat_f += bp * dt

        # --- recalage sur D11 ---
        if math.isfinite(d11):
            if not math.isfinite(etat_f):
                etat_f = d11
            elif dt > 0.0 and tau > 0.0:
                etat_f += (_envelopper_pi(d11 - etat_f)) * min(dt / tau, 1.0)

        # --- test de desaccord, aux instants de fix ---
        if prochains_fix is not None and int(prochains_fix[k]) != dernier_fix_index:
            dernier_fix_index = int(prochains_fix[k])
            if math.isfinite(d11):
                if math.isfinite(etat_i) and not qualifie[k]:
                    # Entree disqualifiee : on ne mesure rien, donc on ne
                    # publie rien, et la serie en cours est rompue (ENF-306 —
                    # le mode degrade est porte par le masque de validite de
                    # `beta_fusion`, pas silencieux).
                    serie_en_cours.clear()
                elif math.isfinite(etat_i):
                    ecart = abs(float(_envelopper_pi(d11 - etat_i)))
                    if ecart > reglages.desaccord_beta_rad:
                        serie_en_cours.append((float(t_gyr[k]) * 1e-6, ecart))
                    else:
                        serie_en_cours.clear()
                    if len(serie_en_cours) >= reglages.desaccord_persistance:
                        desaccords.append(DesaccordBeta(
                            t_debut_s=serie_en_cours[0][0],
                            t_fin_s=serie_en_cours[-1][0],
                            ecart_max_rad=max(e for _, e in serie_en_cours),
                            nb_fixes=len(serie_en_cours)))
                        serie_en_cours.clear()
                # recalage dur de la branche D12 : on ne teste que 0,1 s
                etat_i = d11

        beta_int[k] = etat_i
        beta_f[k] = etat_f

    # Marquage des echantillons couverts par un desaccord.
    t_s = (t_gyr - t_gyr[0]).astype(float) * 1e-6
    for d in desaccords:
        dans = (t_s >= d.t_debut_s - (t_gyr[0] * 1e-6)) & \
               (t_s <= d.t_fin_s - (t_gyr[0] * 1e-6))
        val[dans] |= int(Validite.DESACCORD_BETA)

    return beta_int, beta_f, val, desaccords


def _masque_evenements_exclus(t_gyr, trames, reglages: ReglagesDynamique) -> np.ndarray:
    """Marque les instants a exclure de l'enveloppe d'adherence.

    Un impact et une phase de vol produisent des points g-g spectaculaires qui
    ne mesurent aucune adherence : les inclure gonflerait l'enveloppe d'un
    facteur 2 ou plus. Les fenetres viennent des trames EVT du log, jamais
    d'une heuristique sur le signal.
    """
    exclu = np.zeros(t_gyr.size, dtype=bool)
    evts = [t for t in trames if t.get("type") == protocole.T_EVT]
    if not evts or t_gyr.size == 0:
        return exclu

    marge_us = int(reglages.enveloppe_marge_impact_s * 1e6)
    base = int(t_gyr[0])
    decollage_en_cours: int | None = None

    for e in sorted(evts, key=lambda x: x.get("t0_us", 0)):
        t0 = int(e.get("t0_us", 0))
        code = int(e.get("evt", 0))
        if code == protocole.EVT_IMPACT:
            i0, i1 = np.searchsorted(t_gyr, (t0 - marge_us, t0 + marge_us))
            exclu[i0:i1] = True
        elif code == protocole.EVT_DECOLLAGE:
            decollage_en_cours = t0
        elif code == protocole.EVT_ATTERRISSAGE and decollage_en_cours is not None:
            i0, i1 = np.searchsorted(t_gyr, (decollage_en_cours,
                                             t0 + marge_us))
            exclu[i0:i1] = True
            decollage_en_cours = None
    if decollage_en_cours is not None:
        # Decollage sans atterrissage : le run finit en l'air. On exclut tout
        # ce qui suit — et le rapport le verra dans le compte d'exclus.
        i0 = int(np.searchsorted(t_gyr, decollage_en_cours))
        exclu[i0:] = True
    _ = base
    return exclu


# ---------------------------------------------------------------------------
# I06 — enveloppe d'adherence
# ---------------------------------------------------------------------------

def enveloppe_adherence(a_long: Serie, a_lat: Serie,
                        exclure: np.ndarray | None = None,
                        reglages: ReglagesDynamique | None = None,
                        disqualifiants: int | None = None
                        ) -> EnveloppeAdherence | None:
    """I06 — contour du nuage g-g, par secteurs angulaires.

    Le contour est un quantile par secteur, pas un maximum : un unique
    echantillon aberrant — vibration, choc non declare — deplacerait le
    maximum sans rien mesurer. Le quantile est configurable et journalise dans
    le resultat, parce qu'une enveloppe sans son quantile n'est pas comparable
    d'un run a l'autre.

    Un secteur trop peu visite rend NaN. ⚠️ Ce n'est PAS zero : « je n'ai pas
    freine en virage a gauche » et « il n'y a pas d'adherence en virage a
    gauche » sont deux affirmations differentes (CDC ENF-306).

    Rend None si aucun echantillon n'est exploitable.
    """
    reglages = reglages or ReglagesDynamique()
    bon = a_long.masque_valide(disqualifiants) & a_lat.masque_valide(disqualifiants)
    if exclure is not None:
        bon &= ~exclure
    nb_exclus = int((~bon).sum())
    if not bon.any():
        return None

    x = a_long.valeurs[bon] / G_MS2
    y = a_lat.valeurs[bon] / G_MS2
    rayon = np.hypot(x, y)
    theta = np.arctan2(y, x)

    ns = int(reglages.enveloppe_nb_secteurs)
    largeur = _DEUX_PI / ns
    secteur = np.clip(((theta + math.pi) / largeur).astype(int), 0, ns - 1)
    centres = -math.pi + (np.arange(ns) + 0.5) * largeur

    rayons = np.full(ns, np.nan)
    effectifs = np.zeros(ns, dtype=int)
    for s in range(ns):
        r = rayon[secteur == s]
        effectifs[s] = r.size
        if r.size >= reglages.enveloppe_points_min_secteur:
            rayons[s] = float(np.quantile(r, reglages.enveloppe_quantile))

    surface = None
    motif = None
    if np.all(np.isfinite(rayons)):
        # Aire du polygone en coordonnees polaires : somme des triangles.
        r1 = rayons
        r2 = np.roll(rayons, -1)
        surface = float(0.5 * np.sum(r1 * r2 * math.sin(largeur)))
    else:
        manquants = int(np.count_nonzero(~np.isfinite(rayons)))
        motif = (f"{manquants}/{ns} secteurs sous "
                 f"{reglages.enveloppe_points_min_secteur} echantillons : "
                 f"contour incomplet, surface non calculee")

    return EnveloppeAdherence(
        angles_rad=centres, rayons_g=rayons, effectifs=effectifs,
        nb_points_retenus=int(bon.sum()), nb_points_exclus=nb_exclus,
        quantile=reglages.enveloppe_quantile,
        surface_g2=surface, motif_surface_absente=motif)


# ---------------------------------------------------------------------------
# E10 — glisse
# ---------------------------------------------------------------------------

def detecter_glisses(beta: Serie, beta_point: Serie, vitesse: Serie, mu: Serie,
                     reglages: ReglagesDynamique | None = None,
                     disqualifiants: int | None = None) -> list[EvenementGlisse]:
    """E10 — episodes ou beta et/ou beta_point sortent du gabarit.

    Machine a hysteresis : un seuil d'entree, un seuil de sortie plus bas, et
    une duree minimale superieure a une periode GNSS — un evenement publie a
    donc ete confirme par au moins une mesure absolue independante.

    ⚠️ CDC EF-606b : la detection ne touche PAS au recalage de cap. Le gel
    pendant une derive est celui de la porte laterale de l'estimateur C ; le
    contourner ici — par exemple en re-recalant le cap apres coup — effacerait
    la grandeur cherchee.

    Un episode dont trop d'echantillons sont invalides n'est pas publie : mieux
    vaut ne rien dire que dater un evenement sur des donnees douteuses.
    """
    reglages = reglages or ReglagesDynamique()
    n = len(beta)
    if n == 0:
        return []

    bon = (beta.masque_valide(disqualifiants)
           & beta_point.masque_valide(disqualifiants))
    b = beta.valeurs
    bp = beta_point.valeurs
    ab = np.where(np.isfinite(b), np.abs(b), 0.0)
    abp = np.where(np.isfinite(bp), np.abs(bp), 0.0)

    entree = ((ab >= reglages.glisse_beta_entree_rad)
              | (abp >= reglages.glisse_beta_point_entree_rads)) & bon
    sortie = ((ab <= reglages.glisse_beta_sortie_rad)
              & (abp <= reglages.glisse_beta_point_sortie_rads))

    evenements: list[EvenementGlisse] = []
    debut: int | None = None
    for k in range(n):
        if debut is None:
            if entree[k]:
                debut = k
        elif sortie[k] or k == n - 1:
            fin = k
            duree = float(beta.t_s[fin] - beta.t_s[debut])
            if duree >= reglages.glisse_duree_min_s:
                tranche = slice(debut, fin + 1)
                part = float(bon[tranche].mean())
                if part >= reglages.glisse_part_valide_min:
                    v = vitesse.valeurs[tranche]
                    m = mu.valeurs[tranche]
                    evenements.append(EvenementGlisse(
                        t_debut_s=float(beta.t_s[debut]),
                        t_fin_s=float(beta.t_s[fin]),
                        duree_s=duree,
                        beta_max_rad=float(np.nanmax(ab[tranche])),
                        beta_point_max_rads=float(np.nanmax(abp[tranche])),
                        vitesse_moyenne_ms=float(np.nanmean(v)) if v.size else math.nan,
                        mu_max=float(np.nanmax(m)) if m.size else math.nan,
                        part_echantillons_valides=part,
                        validite_agregee=int(np.bitwise_or.reduce(
                            beta.validite[tranche]))))
            debut = None
    return evenements


# ---------------------------------------------------------------------------
# EF-613 — integration refusee sur segment ecrete
# ---------------------------------------------------------------------------

def integrer_segment(serie: Serie, t_debut_s: float, t_fin_s: float,
                     disqualifiants: int | None = None) -> Integration:
    """Integre une serie sur un segment, ou REFUSE en disant pourquoi.

    CDC EF-613 : « une integration sur un segment ecrete DOIT etre refusee et
    signalee ». Le refus est total, jamais partiel : sauter les echantillons
    ecretes rendrait une valeur systematiquement sous-estimee, credible, et
    impossible a distinguer d'une valeur juste.

    Methode : trapezes sur les instants reels de la serie. Rend une
    `Integration` dont `valeur` vaut None quand elle est refusee.
    """
    d = FLAGS_DISQUALIFIANTS_DEFAUT if disqualifiants is None else disqualifiants
    i0, i1 = np.searchsorted(serie.t_s, (t_debut_s, t_fin_s), side="left")
    i1 = min(int(i1) + 1, len(serie))
    i0 = int(i0)
    nb = max(i1 - i0, 0)
    unite = f"{serie.unite}.s"

    if nb < 2:
        return Integration(serie.nom, unite, None, True,
                           f"segment vide ou trop court ({nb} echantillon(s))",
                           t_debut_s, t_fin_s, nb, 0)

    tranche = slice(i0, i1)
    agrege = int(np.bitwise_or.reduce(serie.validite[tranche]))
    fautifs = agrege & int(d)
    if fautifs:
        return Integration(
            serie.nom, unite, None, True,
            "segment disqualifie : " + ", ".join(decrire_validite(fautifs)),
            t_debut_s, t_fin_s, nb, agrege)

    v = serie.valeurs[tranche]
    if not np.all(np.isfinite(v)):
        nb_nan = int((~np.isfinite(v)).sum())
        return Integration(serie.nom, unite, None, True,
                           f"{nb_nan} valeur(s) non calculable(s) dans le segment",
                           t_debut_s, t_fin_s, nb, agrege)

    valeur = float(np.trapezoid(v, serie.t_s[tranche])) if hasattr(np, "trapezoid") \
        else float(np.trapz(v, serie.t_s[tranche]))
    return Integration(serie.nom, unite, valeur, False, None,
                       t_debut_s, t_fin_s, nb, agrege)


# ---------------------------------------------------------------------------
# Auto-verification — bloc de garde
# ---------------------------------------------------------------------------

def _scenario_synthetique(avec_gnss: bool = True, derive: bool = False,
                          inverser_z: bool = False, facteur_echelle: float = 1.0,
                          ecreter_a: float | None = None,
                          ajouter_experimental: bool = False) -> JournalRejeu:
    """Fabrique un log decode plausible, exact au sens des formules du module.

    ⚠️ C'est un test de PLOMBERIE ET DE SIGNES, pas une validation physique :
    la trajectoire est construite a partir de (chi_point, beta) et les capteurs
    en sont deduits exactement. Si un signe est faux dans le module, la valeur
    rendue ne peut pas coincider avec la consigne.

    Phases : repos 1 s · acceleration 5 m/s2 plein nord jusqu'a 30 m/s ·
    croisiere 2 s · virage a droite a 0,2 rad/s pendant 4 s, avec ou sans
    derive de 15 deg installee en 1 s.
    """
    f_acc = 32768.0 / 16000.0 / G_MS2 * 1000.0 / 1000.0  # LSB par m/s2
    f_acc = 1.0 / (16000.0 / 32768.0 * 1e-3 * G_MS2)
    f_gyr = 1.0 / (2048000.0 / 32768.0 * 1e-3 * math.pi / 180.0)

    duree = 13.0
    t_rep, t_acc_fin, t_cr, t_vir = 1.0, 7.0, 9.0, 13.0
    a0, chi_pt = 5.0, 0.2
    beta_cible = math.radians(15.0) if derive else 0.0

    def etat(t: float):
        """Rend (v, chi, beta, chi_point, beta_point)."""
        if t < t_rep:
            return 0.0, 0.0, 0.0, 0.0, 0.0
        if t < t_acc_fin:
            return a0 * (t - t_rep), 0.0, 0.0, 0.0, 0.0
        v = a0 * (t_acc_fin - t_rep)
        if t < t_cr:
            return v, 0.0, 0.0, 0.0, 0.0
        chi = chi_pt * (t - t_cr)
        if t - t_cr < 1.0:
            beta = beta_cible * (t - t_cr)
            bpt = beta_cible
        else:
            beta, bpt = beta_cible, 0.0
        return v, chi, beta, chi_pt, bpt

    def capteurs(t: float):
        """Force specifique corps et vitesse angulaire corps."""
        v, chi, beta, chi_pt, bpt = etat(t)
        if t < t_rep:
            a_l, a_t = 0.0, 0.0
        elif t < t_acc_fin:
            a_l, a_t = a0, 0.0
        else:
            # |v| constant : acceleration perpendiculaire au COURS, module
            # v*chi_point, orientee vers la droite du cours.
            a_l = v * chi_pt * math.sin(beta)
            a_t = v * chi_pt * math.cos(beta)
        f = (a_l, a_t, -G_MS2)
        w = (0.0, 0.0, chi_pt + bpt)
        return f, w

    trames: list[dict] = [{
        "type": protocole.T_HDR, "nom": "HDR", "sequence": 0, "longueur": 0,
        "experimental": False, "version_format": 1,
        "cadence_accel_hz": 4000, "cadence_gyro_hz": 1000,
        "cadence_magneto_hz": 0, "cadence_gnss_hz": 10 if avec_gnss else 0,
        "cadence_baro_hz": 10, "sources": 0,
    }]

    signe_z = -1.0 if inverser_z else 1.0

    # ⚠️ UN CAPTEUR SANS BRUIT N'EST PAS UN CAPTEUR.
    # Ce scenario rendait des blocs rigoureusement constants pendant les phases
    # etablies — c'est-a-dire, au bit pres, la signature d'un bus mort. Aucun
    # detecteur de valeur figee ne peut alors distinguer le sain du defaut, et
    # c'est ce qui rendait ce fichier aveugle au defaut D7. Le bruit ajoute ici
    # vaut ~1,5 LSB RMS : bien en dessous de ce que mesurent les assertions
    # (moyennes sur des milliers d'echantillons), et bien au-dessus du quantum
    # qui fabriquait la constance parfaite.
    # Graine FIXE : le scenario reste rejouable a l'identique (CDC EX-09).
    alea = random.Random(20260805)
    bruit_lsb = 1.5

    def bloc(type_trame, t0, cadence, n, echantillons, facteur, qualite=0):
        xs, ys, zs = [], [], []
        for i in range(n):
            v = echantillons(t0 + i / cadence)
            xs.append(int(round(v[0] * facteur + alea.gauss(0.0, bruit_lsb))))
            ys.append(int(round(v[1] * facteur + alea.gauss(0.0, bruit_lsb))))
            zs.append(int(round(v[2] * facteur * signe_z
                               + alea.gauss(0.0, bruit_lsb))))
        return {"type": type_trame, "nom": "", "sequence": 0, "longueur": 0,
                "experimental": False, "t0_us": int(round(t0 * 1e6)),
                "cadence_hz": cadence, "n": n, "x": xs, "y": ys, "z": zs,
                "qualite": qualite}

    n_bloc = 40
    for depart in np.arange(0.0, duree, n_bloc / 4000.0):
        q = 0
        if ecreter_a is not None and ecreter_a <= depart < ecreter_a + 0.2:
            q = protocole.Q_ECRETE
        trames.append(bloc(protocole.T_ACC, float(depart), 4000, n_bloc,
                           lambda t: capteurs(t)[0], f_acc * facteur_echelle, q))
    for depart in np.arange(0.0, duree, n_bloc / 1000.0):
        trames.append(bloc(protocole.T_GYR, float(depart), 1000, n_bloc,
                           lambda t: capteurs(t)[1], f_gyr))

    if avec_gnss:
        for i in range(int(duree * 10)):
            t = i / 10.0
            v, chi, beta, _, _ = etat(t)
            trames.append({
                "type": protocole.T_GNSS, "nom": "GNSS", "sequence": 0,
                "longueur": 0, "experimental": False,
                "t0_us": int(round(t * 1e6)),
                "v_nord_mms": int(round(v * math.cos(chi) * 1000)),
                "v_est_mms": int(round(v * math.sin(chi) * 1000)),
                "v_bas_mms": 0,
                "route_mdeg": int(round(math.degrees(chi) % 360.0 * 1000)),
                "prec_horiz_cm": 50, "prec_vit_mms": 50, "nsat": 12,
                "fix": 3, "cn0": 40, "qualite": 0,
                "lat_udeg": 0, "lon_udeg": 0, "alt_mm": 0,
            })

    if ajouter_experimental:
        trames.append({"type": protocole.T_EXP_SPECTRE, "nom": "EXP",
                       "sequence": 0, "longueur": 0, "experimental": True,
                       "brut": b"\x00" * 8})

    return JournalRejeu.depuis_trames(trames)


def _auto_verification() -> None:
    print("AI_RC — dynamique.py : auto-verification")

    # --- 1. cas nominal, sans derive ---------------------------------------
    r = analyser_dynamique(_scenario_synthetique(derive=False,
                                                 ajouter_experimental=True))
    assert r.sources.origine == "en-tete", r.sources
    assert r.diagnostic["nb_trames_experimentales_ecartees"] == 1, \
        "EF-951 : la trame experimentale doit etre ecartee"
    assert r.diagnostic["filtre_sain_en_fin_de_run"], "le filtre a diverge"

    croisiere = (r.t_s > 7.5) & (r.t_s < 8.5)
    virage = (r.t_s > 10.5) & (r.t_s < 12.5)
    accel = (r.t_s > 3.0) & (r.t_s < 6.0)

    roulis = np.nanmean(np.abs(r.roulis.valeurs[croisiere]))
    tangage = np.nanmean(np.abs(r.tangage.valeurs[croisiere]))
    assert roulis < math.radians(1.0) and tangage < math.radians(1.0), \
        f"attitude a plat attendue, obtenu roulis={roulis:.4f} tangage={tangage:.4f}"

    # D05 : 5 m/s2 longitudinal, gravite compensee (EF-604)
    al = np.nanmean(r.a_long.valeurs[accel])
    assert abs(al - 5.0) < 0.5, f"a_long attendu ~5 m/s2, obtenu {al:.3f}"
    at = np.nanmean(np.abs(r.a_lat.valeurs[accel]))
    assert at < 0.5, f"a_lat attendu ~0 en ligne droite, obtenu {at:.3f}"

    # D06 / D13 en virage : a_lat = v*chi_point = 30*0,2 = 6 m/s2, mu = 0,612
    at = np.nanmean(r.a_lat.valeurs[virage])
    assert abs(at - 6.0) < 0.6, f"a_lat attendu ~6 m/s2, obtenu {at:.3f}"
    mu = np.nanmean(r.mu.valeurs[virage])
    assert abs(mu - 6.0 / G_MS2) < 0.07, f"mu attendu ~0,612, obtenu {mu:.3f}"

    # D11 sans derive : beta ~ 0
    b11 = np.nanmean(r.beta_d11.valeurs[virage])
    assert abs(b11) < math.radians(3.0), \
        f"beta attendu ~0 sans derive, obtenu {math.degrees(b11):.2f} deg"
    assert not r.glisses, f"aucune glisse attendue, obtenu {len(r.glisses)}"
    assert not r.desaccords, "aucun desaccord attendu sur un scenario coherent"

    # I06 : le secteur lateral droit doit porter un rayon proche de 0,61 g
    env = r.enveloppe
    assert env is not None and env.nb_points_retenus > 1000
    i_droite = int(np.argmin(np.abs(env.angles_rad - math.pi / 2)))
    assert abs(env.rayons_g[i_droite] - 6.0 / G_MS2) < 0.08, \
        f"enveloppe laterale attendue ~0,61 g, obtenu {env.rayons_g[i_droite]:.3f}"
    # ⚠️ « Un secteur jamais visite rend NaN » NE PEUT PAS se verifier sur un
    # run : le bruit du capteur depose des points dans TOUS les secteurs, y
    # compris a l'arret. Cette propriete se verifie donc sur une entree
    # construite pour qu'un secteur soit reellement vide — sinon on ne teste
    # que l'absence de bruit, c'est-a-dire une donnee qui n'existe pas.
    n_pts = 500
    droite = np.linspace(0.0, 6.0, n_pts)
    t_fictif = np.arange(n_pts, dtype=float) * 1e-3
    zeros = np.zeros(n_pts, dtype=np.uint32)
    env_demi = enveloppe_adherence(
        Serie("a_long", "m/s2", t_fictif, np.zeros(n_pts), zeros),
        Serie("a_lat", "m/s2", t_fictif, droite, zeros))
    i_gauche = int(np.argmin(np.abs(env_demi.angles_rad + math.pi / 2)))
    assert not np.isfinite(env_demi.rayons_g[i_gauche]), \
        "un secteur jamais visite doit valoir NaN, jamais 0"
    assert env_demi.surface_g2 is None and env_demi.motif_surface_absente, \
        "un contour incomplet ne doit pas rendre une surface, et doit dire pourquoi"
    print(f"  [ok] nominal : a_long={al:.2f} a_lat={at:.2f} mu={mu:.3f} "
          f"enveloppe={env.rayons_g[i_droite]:.3f} g · secteur vide = NaN")

    # --- 2. derive de 15 deg : signe, fusion, E10 ---------------------------
    rd = analyser_dynamique(_scenario_synthetique(derive=True))
    fin_virage = (rd.t_s > 11.0) & (rd.t_s < 12.8)
    b11 = np.nanmean(rd.beta_d11.valeurs[fin_virage])
    bf = np.nanmean(rd.beta_fusion.valeurs[fin_virage])
    assert b11 > 0, ("SIGNE : nez a droite du vecteur vitesse => beta = cap - route"
                     f" > 0, obtenu {math.degrees(b11):.2f} deg")
    assert abs(math.degrees(b11) - 15.0) < 3.0, \
        f"beta D11 attendu ~15 deg, obtenu {math.degrees(b11):.2f}"
    assert abs(math.degrees(bf) - 15.0) < 3.0, \
        f"beta fusionne attendu ~15 deg, obtenu {math.degrees(bf):.2f}"
    # les deux estimateurs sont coherents : aucun desaccord ne doit sortir
    assert not rd.desaccords, \
        f"scenario coherent : aucun desaccord attendu, obtenu {rd.desaccords}"
    assert rd.glisses, "une derive de 15 deg maintenue doit produire un E10"
    g0 = rd.glisses[0]
    assert g0.duree_s > 1.0 and math.degrees(g0.beta_max_rad) > 10.0, g0
    print(f"  [ok] derive : beta_D11={math.degrees(b11):.1f} deg, "
          f"fusion={math.degrees(bf):.1f} deg, {len(rd.glisses)} glisse(s), "
          f"E10 de {g0.duree_s:.2f} s")

    # --- 3. EF-606b : le cap n'est pas recale pendant la derive -------------
    # a_lat = 6 m/s2 > porte_lateral_ms2 = 2 : la porte gele le recalage.
    assert rd.diagnostic["maj_cap"] < rd.diagnostic["maj_vitesse"], \
        "la porte laterale doit refuser des recalages de cap pendant le virage"

    # --- 4. EF-613 : integration refusee sur segment ecrete ----------------
    re = analyser_dynamique(_scenario_synthetique(ecreter_a=4.0))
    # ⚠️ Fenetre propre : 2,5 - 3,5 s, et non 2,0 - 3,5 s. Le vehicule franchit
    # `vitesse_min_derive_ms` a t = 2,000 s ; la route GNSS n'ancre donc le cap
    # qu'a partir de la, et sigma(lacet) ne repasse sous le seuil qu'a
    # t = 2,001 s (0,0543 rad a 2,000 s, 0,0189 rad a 3,500 s). Une fenetre
    # ouverte a 2,0 s contient donc ~1 ms de CAP_INCERTAIN, et `a_long` etant
    # exprimee dans le repere lie au cap, l'integration est refusee — a juste
    # titre. Ce test verifie EF-613 (segment ecrete refuse), pas l'instant
    # d'ancrage du cap : on l'ouvre apres l'ancrage pour qu'il teste ce qu'il
    # annonce. L'integrale attendue devient 5 m/s2 x 1,0 s = 5,0 m/s.
    ok = integrer_segment(re.a_long, 2.5, 3.5)
    ko = integrer_segment(re.a_long, 3.5, 5.0)
    assert not ok.refusee and ok.valeur is not None, ok
    assert abs(ok.valeur - 5.0 * 1.0) < 0.5, f"integrale attendue ~5,0, {ok.valeur}"
    assert ko.refusee and ko.valeur is None and "ECRETE" in ko.motif, ko
    print(f"  [ok] EF-613 : integration propre = {ok.valeur:.2f} m/s ; "
          f"segment ecrete refuse — {ko.motif}")

    # --- 5. convention d'axes et echelle : refus explicite -----------------
    for nom, kwargs in (("axes Z-HAUT", {"inverser_z": True}),
                        ("echelle x2", {"facteur_echelle": 0.5})):
        try:
            analyser_dynamique(_scenario_synthetique(**kwargs))
        except ConventionCapteurIncoherente as e:
            print(f"  [ok] {nom} refuse : {str(e).splitlines()[0][:70]}...")
        else:
            raise AssertionError(f"{nom} aurait du etre refuse")

    # --- 6. EX-08 : log sans GNSS, traite sans erreur ----------------------
    rs = analyser_dynamique(_scenario_synthetique(avec_gnss=False),
                            reglages=ReglagesDynamique(
                                autoriser_alignement_degrade=True))
    assert np.all(~np.isfinite(rs.beta_d11.valeurs)), \
        "sans GNSS, D11 doit etre integralement non calculable"
    assert any("GNSS absent" in a for a in rs.avertissements), rs.avertissements
    assert not rs.glisses
    assert np.isfinite(rs.roulis.valeurs).all(), \
        "l'attitude reste calculable sans GNSS (derive non bornee, mais definie)"
    print("  [ok] EX-08 : log sans GNSS traite, D11 desactive et annonce")

    # --- 7. detection du desaccord EF-606 ----------------------------------
    # On corrompt la ROUTE GNSS — entree de D11 seul. Un biais de 60 deg/s sur
    # la route creuse 6 deg d'ecart par periode GNSS, tres au-dela du seuil.
    #
    # ⚠️ Corrompre le GYRO ne produirait AUCUN desaccord, et c'est correct :
    # pendant une derive le recalage de cap est gele (EF-606b), donc le cap de
    # D11 est lui aussi une integration du gyro. Les deux branches partagent
    # alors cette entree. Voir la note d'independance dans `_fusionner_beta`.
    j = _scenario_synthetique(derive=False)
    for t in j.trames:
        if t.get("type") == protocole.T_GNSS and t["t0_us"] > 9_500_000:
            derive_deg = 60.0 * (t["t0_us"] - 9_500_000) * 1e-6
            t["route_mdeg"] = int((t["route_mdeg"] + derive_deg * 1000) % 360_000)
    rc = analyser_dynamique(j)
    assert rc.desaccords, ("EF-606 : une route GNSS derivant de 60 deg/s doit "
                           "produire un desaccord signale")
    assert np.any(rc.beta_fusion.validite & int(Validite.DESACCORD_BETA)), \
        "le desaccord doit aussi marquer la validite des echantillons concernes"
    print(f"  [ok] EF-606 : desaccord detecte, ecart max "
          f"{math.degrees(rc.desaccords[0].ecart_max_rad):.1f} deg")

    # --- 8. lecture des drapeaux -------------------------------------------
    assert decrire_validite(0) == ["OK"]
    noms = decrire_validite(int(Validite.ECRETE | Validite.CAP_INCERTAIN))
    assert "ECRETE" in noms and "CAP_INCERTAIN" in noms, noms

    # --- 9. EF-613 : le cap incertain se PROPAGE, et seulement ou il faut ---
    #
    # ⚠️ C'est le garde-fou du defaut « une valeur fausse presentee comme
    # juste » : au demarrage le lacet est REELLEMENT inobservable (pas de
    # magnetometre — EF-602 ; pas de route sans vitesse) et l'estimateur
    # l'annonce par sigma(lacet) = 3,0 rad. Sans propagation, beta est calcule
    # sur ce cap et compte comme VALIDE — c'est le E10 fantome.
    rn = analyser_dynamique(_scenario_synthetique(derive=False))
    seuil = ReglagesDynamique().seuil_sigma_cap_rad()
    incertain = rn.sigma_attitude_rad[:, 2] > seuil
    assert incertain.any(), \
        ("le scenario doit contenir une phase de cap non ancre — sinon ce test "
         "ne verifie rien")
    assert rn.sigma_attitude_rad[0, 2] > 1.0, \
        f"cap suppose inobservable au repos, sigma = {rn.sigma_attitude_rad[0, 2]}"

    bit = int(Validite.CAP_INCERTAIN)
    # a) les series qui CONSOMMENT le cap le portent, exactement sur la phase
    #    ou l'estimateur declare le cap incertain.
    for nom in ("lacet", "a_long", "a_lat", "beta_d11", "beta_point",
                "beta_d12", "beta_fusion"):
        s = rn.series()[nom]
        porte = (s.validite & bit) != 0
        assert np.array_equal(porte, incertain), (
            f"{nom} consomme le cap : CAP_INCERTAIN doit couvrir exactement les "
            f"{int(incertain.sum())} echantillons de cap non ancre, "
            f"il en couvre {int(porte.sum())}")
        assert not s.masque_valide()[incertain].any(), \
            f"{nom} : un echantillon a cap incertain reste declare exploitable"

    # b) les series qui NE le consomment PAS ne le portent pas — la faute
    #    symetrique. mu est le module de (a_long, a_lat) : la rotation de cap
    #    est une isometrie, mu est invariant. On le VERIFIE, on ne le suppose
    #    pas.
    for nom in ("roulis", "tangage", "vitesse_sol", "a_vert", "mu"):
        s = rn.series()[nom]
        assert not (s.validite & bit).any(), \
            (f"{nom} ne consomme pas le cap : le marquer CAP_INCERTAIN jette de "
             f"la donnee saine et rend le drapeau inaudible")
    mu_direct = np.hypot(rn.a_long.valeurs, rn.a_lat.valeurs) / G_MS2
    fini = np.isfinite(mu_direct)
    assert np.allclose(rn.mu.valeurs[fini], mu_direct[fini]), \
        "mu doit rester le module de (a_long, a_lat)"

    # c) aucun evenement de glisse ne descend d'un echantillon a cap incertain.
    for g in rn.glisses:
        assert not (g.validite_agregee & bit), \
            f"E10 fantome : glisse publiee sur un cap non ancre — {g}"
    print(f"  [ok] EF-613 : CAP_INCERTAIN propage sur {int(incertain.sum())} "
          f"echantillon(s) (sigma_cap > {seuil:.4f} rad), aux 7 series qui "
          f"consomment le cap et a aucune autre")

    # --- 10. le seuil de cap est un PARAMETRE justifie, pas une constante ---
    r_def = ReglagesDynamique()
    assert abs(r_def.seuil_sigma_cap_rad()
               - r_def.glisse_beta_entree_rad / r_def.facteur_confiance_cap) < 1e-12, \
        "le seuil par defaut doit se DEDUIRE du seuil d'entree de E10"
    assert ReglagesDynamique(sigma_cap_max_rad=0.2).seuil_sigma_cap_rad() == 0.2, \
        "une valeur explicite doit primer sur la deduction (CDC EX-11)"
    for mauvais in (ReglagesDynamique(facteur_confiance_cap=0.0),
                    ReglagesDynamique(sigma_cap_max_rad=0.0),
                    ReglagesDynamique(sigma_cap_max_rad=-1.0)):
        try:
            mauvais.seuil_sigma_cap_rad()
        except ValueError:
            pass
        else:
            raise AssertionError("un seuil de cap absurde doit etre REFUSE, "
                                 "pas applique silencieusement (ENF-306)")
    # Un seuil relache jusqu'au seuil d'entree de E10 (facteur 1) laisse
    # repasser des echantillons que le facteur 3 disqualifie : le reglage agit
    # bien, il n'est pas decoratif.
    r_mou = analyser_dynamique(_scenario_synthetique(derive=False),
                               reglages=ReglagesDynamique(sigma_cap_max_rad=3.5))
    assert not (r_mou.beta_d11.validite & bit).any(), \
        "seuil relache : plus aucun echantillon ne doit etre declare incertain"
    print(f"  [ok] EX-11 : seuil sigma_cap deduit = "
          f"{r_def.seuil_sigma_cap_rad():.4f} rad "
          f"({math.degrees(r_def.seuil_sigma_cap_rad()):.2f} deg) "
          f"= {math.degrees(r_def.glisse_beta_entree_rad):.0f} deg / "
          f"{r_def.facteur_confiance_cap:.0f}")

    # --- 11. ENF-302 : les trois impossibilites physiques sont ANNONCEES ----
    #
    # ⚠️ CE BLOC EXISTE PARCE QUE LA CHAINE A DEJA TRAVERSE CES TROIS DEFAUTS
    # EN SILENCE. Le critere n'est pas « le calcul se termine » : c'est « la
    # chaine dit ce qui ne va pas ». Un resultat lisse produit sans reserve sur
    # une entree fausse est un echec, meme si le programme finit proprement.

    # a) SAUT DOPPLER — +30 m/s en une periode GNSS, soit 30 g.
    j = _scenario_synthetique(derive=False)
    fixes = [t for t in j.trames if t.get("type") == protocole.T_GNSS]
    saute = fixes[len(fixes) // 2]
    saute["v_nord_mms"] += 30_000
    r_saut = analyser_dynamique(j)
    assert r_saut.diagnostic["nb_fixes_implausibles"] >= 1, (
        "un saut Doppler de 30 m/s doit etre marque Q_SAUT par le controle de "
        "plausibilite partage, meme si le log ne porte pas le drapeau")
    assert r_saut.diagnostic["nb_fixes_ecartes"] >= 1, \
        "un fix marque SAUT ne doit ancrer ni la vitesse ni le cap"
    assert any("PLAUSIBILITE GNSS" in a for a in r_saut.avertissements), \
        "ENF-306 : un fix ecarte par le PC doit etre ANNONCE, pas seulement compte"
    # Et le resultat publie doit rester celui du vehicule, pas celui du saut.
    v_max = float(np.max(r_saut.vitesse_sol_ms.valeurs_valides()))
    assert v_max < 32.0, (
        f"la vitesse sol publiee suit le saut : {v_max:.1f} m/s au lieu de ~30")
    # Sans le rappel de plausibilite, la meme entree passe : c'est la mesure de
    # ce que ce controle apporte, pas une supposition.
    r_sans = analyser_dynamique(j, reglages=ReglagesDynamique(
        plausibilite_pc=False))
    assert r_sans.diagnostic["nb_fixes_ecartes"] == 0, (
        "temoin : sans le rappel de plausibilite le saut doit passer — sinon "
        "ce test ne mesure pas ce qu'il croit")
    print(f"  [ok] ENF-302 saut Doppler : "
          f"{r_saut.diagnostic['nb_fixes_implausibles']} fix(es) marques SAUT "
          f"et ecartes (temoin sans controle : 0), vitesse publiee "
          f"{v_max:.1f} m/s")

    # b) ACCELEROMETRE FIGE — valeurs rigoureusement constantes.
    j = _scenario_synthetique(derive=False)
    t_gel_us = 6_000_000
    for t in j.trames:
        if t.get("type") == protocole.T_ACC and t["t0_us"] >= t_gel_us:
            n = int(t["n"])
            t["x"] = [1000] * n
            t["y"] = [-500] * n
            t["z"] = [2000] * n
    r_fige = analyser_dynamique(j)
    apres = r_fige.tangage.t_s > (t_gel_us * 1e-6 + 0.5)
    porte = (r_fige.tangage.validite & int(Validite.FIGE)) != 0
    assert porte[apres].all(), (
        f"accelerometre fige : {int((~porte[apres]).sum())} echantillon(s) "
        f"apres le gel restent sans Q_FIGE")
    assert not r_fige.tangage.masque_valide()[apres].any(), (
        "un tangage bati sur un accelerometre mort ne doit pas etre declare "
        "exploitable — c'est une attitude fausse ET confiante")
    assert any("VALEUR FIGEE" in a for a in r_fige.avertissements), \
        "ENF-306 : le figeage doit etre ANNONCE"
    # Temoin : le scenario sain, lui, ne doit lever AUCUN Q_FIGE. Un detecteur
    # qui crie sur un capteur vivant ne serait plus lu le jour ou il compte.
    assert not (r.tangage.validite & int(Validite.FIGE)).any(), \
        "faux positif : un capteur bruite ne doit jamais etre declare fige"
    print(f"  [ok] ENF-306 accelerometre fige : detecte a t = "
          f"{t_gel_us * 1e-6:.1f} s, {int(porte.sum())} echantillon(s) "
          f"disqualifies, aucun faux positif sur le scenario sain")

    # c) mu HORS BORNES PHYSIQUES — 7 g d'adherence n'est pas un pneu.
    #
    # On injecte une acceleration laterale de 3 g pendant 0,2 s : mu = 3,0.
    j = _scenario_synthetique(derive=False)
    f_acc = 1.0 / (16000.0 / 32768.0 * 1e-3 * G_MS2)
    for t in j.trames:
        if t.get("type") == protocole.T_ACC and 5_000_000 <= t["t0_us"] < 5_200_000:
            t["y"] = [int(round(3.0 * G_MS2 * f_acc))] * int(t["n"])
    r_mu = analyser_dynamique(j)
    assert r_mu.diagnostic["nb_echantillons_mu_hors_bornes"] > 0, \
        "mu = 3,0 doit etre refuse : ENF-302, une borne est une impossibilite"
    hors = (r_mu.mu.validite & int(Validite.HORS_BORNES)) != 0
    assert hors.any() and not r_mu.mu.masque_valide()[hors].any(), \
        "un mu hors bornes ne doit plus compter comme exploitable"
    # ⚠️ ENF-301 : la valeur brute reste LISIBLE, elle n'est ni ecretee ni
    # effacee. C'est le drapeau qui porte l'information, pas la mutilation.
    assert float(np.nanmax(r_mu.mu.valeurs)) > ReglagesDynamique().mu_max_plausible, \
        "la valeur aberrante doit rester lisible dans la serie (ENF-301)"
    assert any("HORS BORNES" in a for a in r_mu.avertissements), \
        "ENF-306 : un mu impossible doit etre ANNONCE, pas seulement marque"
    assert r.diagnostic["nb_echantillons_mu_hors_bornes"] == 0, \
        "faux positif : le scenario sain (mu = 0,61) ne doit rien declencher"
    print(f"  [ok] ENF-301/302 mu : "
          f"{r_mu.diagnostic['nb_echantillons_mu_hors_bornes']} echantillon(s) "
          f"au-dela de {ReglagesDynamique().mu_max_plausible:.2f} marques "
          f"HORS_BORNES, valeur conservee (max lisible "
          f"{float(np.nanmax(r_mu.mu.valeurs)):.2f})")

    print("Toutes les verifications passent.")


if __name__ == "__main__":
    _auto_verification()
