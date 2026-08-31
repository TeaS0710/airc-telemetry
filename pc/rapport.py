"""Rapport de run genere — CDC EF-801, exploitation.md §6.

Ce module ne dessine pas des courbes : il **repond a des questions**.

    speedrun  quelle vitesse de pointe · quel profil d'acceleration · le depart
              etait-il propre · quelque chose a-t-il casse · la voiture est-elle
              restee droite · le lien a-t-il tenu · CdA et C_rr · quelle vitesse
              de pointe etait ATTEIGNABLE, et quel ecart a la vitesse atteinte
    touring   temps au tour et par secteur · ou le temps est perdu (EF-804b :
              AUCUN conseil) · tour theorique optimal · exploitation de
              l'adherence · glisse
    toujours  A13 — le niveau de perturbation EM explique-t-il les decrochages
              GNSS, les pertes radio et les erreurs de bus, ou est-ce la
              geometrie ?

REGLES QUI GOUVERNENT CHAQUE LIGNE DE CE FICHIER
------------------------------------------------
* ENF-301  la donnee brute n'est jamais ecrasee ; elle est accompagnee.
* ENF-306  aucune substitution silencieuse : pas de densite de l'air « par
           defaut », pas de masse « typique ». Une entree manquante produit
           `Mesure.absente(...)`, jamais un nombre plausible.
* EF-613   chaque grandeur derivee porte un indicateur de validite construit a
           partir des drapeaux de ses entrees. Une integration sur un segment
           ecrete est REFUSEE, pas corrigee.
* EX-08    les analyses sont activees par ce qui est REELLEMENT present dans le
           log, jamais par une liste de capteurs codee en dur.
* EF-620   aucune grandeur en amperes ni en watts electriques. La seule
           puissance publiee est mecanique.
* EF-951/4 le compartiment experimental est rendu a part et n'alimente rien.
* EF-804b  aucun texte prescriptif. Le rapport decrit, il ne conseille pas.

ARCHITECTURE — ce que ce fichier fait, et ce qu'il ne fait pas
--------------------------------------------------------------
Le decodage vient **exclusivement** de `protocole.py`, qui appelle `libairc.so`.
L'estimation d'attitude vient **exclusivement** de `protocole.Estimateur`, donc
du meme C que celui qui se portera a bord en phase C. Rien n'est reimplemente
ici : ni analyseur, ni filtre.

En revanche les calculs d'exploitation (integration de distance, identification
aerodynamique, correlations) vivent pour l'instant ici, parce que `pc/analyse/`
n'existe pas encore. Ce sont des fonctions publiques et pures : leur
deplacement vers `pc/analyse/` se fera sans toucher au rendu.

Usage :
    donnees = charger_journal(Path("runs/.../vehicule.bin"))
    generer_rapport(donnees, Path("runs/.../rapport.html"))
"""

from __future__ import annotations

import html
import math
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocole  # noqa: E402  (apres l'ajustement de sys.path)


# ===========================================================================
#  Constantes physiques — aucune n'est un reglage
# ===========================================================================

G_MS2 = 9.80665              # gravite normale, definition du SI
R_AIR_SEC = 287.05287        # J/(kg.K) — constante specifique de l'air sec
R_VAPEUR = 461.495           # J/(kg.K) — constante specifique de la vapeur

#: Drapeaux qui interdisent toute integration sur le segment concerne.
#: CDC EF-613 : « une integration sur un segment ecrete DOIT etre refusee ».
#: Q_ECRETE  : la valeur vraie est SUPERIEURE a la valeur lue, integrer
#:             sous-estime d'une quantite inconnue.
#: Q_HORS_BORNES : impossibilite physique, la valeur ne veut rien dire.
#: Q_DEFAUT_TEMPOREL : l'abscisse elle-meme est fausse.
Q_INTEGRATION_INTERDITE = (protocole.Q_ECRETE
                           | protocole.Q_HORS_BORNES
                           | protocole.Q_DEFAUT_TEMPOREL)

#: Drapeaux qui rendent un echantillon GNSS impropre a servir d'ancre.
#:
#: ⚠️ Q_SAUT Y FIGURE, ET C'EST LE POINT. Un fix marque SAUT decrit une
#: variation impossible entre deux mesures (plus de 8 m/s en 0,1 s, soit 8 g).
#: Sans lui dans ce masque, le drapeau pouvait etre pose en amont — par la
#: carte ou par le controle de plausibilite — et rester SANS EFFET ici : la
#: vitesse de pointe publiee restait celle du saut, marquee « mesuree ».
#: Un drapeau ignore en aval ne protege de rien.
#: Q_FIGE : un recepteur qui rend deux fois exactement le meme point ne mesure
#: plus ; l'ancre serait une valeur tenue, pas une mesure.
Q_GNSS_IMPROPRE = (protocole.Q_FIX_DEGRADE
                   | protocole.Q_HORS_BORNES
                   | protocole.Q_SAUT
                   | protocole.Q_FIGE
                   | protocole.Q_SOURCE_ABSENTE)

_NOMS_DRAPEAUX = (
    (protocole.Q_ECRETE, "ECRETE"),
    (protocole.Q_HORS_BORNES, "HORS_BORNES"),
    (protocole.Q_FIGE, "FIGE"),
    (protocole.Q_SAUT, "SAUT"),
    (protocole.Q_DEFAUT_TEMPOREL, "DEFAUT_TEMPOREL"),
    (protocole.Q_FIX_DEGRADE, "FIX_DEGRADE"),
    (protocole.Q_SATURE, "SATURE"),
    (protocole.Q_SOURCE_ABSENTE, "SOURCE_ABSENTE"),
    (protocole.Q_EXPERIMENTAL, "EXPERIMENTAL"),
)

_NOMS_EVENEMENTS = {
    protocole.EVT_DEBUT_RUN: "debut de run",
    protocole.EVT_FIN_RUN: "fin de run",
    protocole.EVT_IMPACT: "impact",
    protocole.EVT_DECOLLAGE: "decollage",
    protocole.EVT_ATTERRISSAGE: "atterrissage",
    protocole.EVT_TONNEAU: "tonneau",
    protocole.EVT_ECRETAGE: "ecretage capteur",
    protocole.EVT_FIX_PERDU: "fix GNSS perdu",
    protocole.EVT_DEFAUT_SYS: "defaut systeme",
    protocole.EVT_MARQUE: "marque operateur",
    protocole.EVT_CHANGE_ETAT: "changement d'etat",
    protocole.EVT_ENDORMISSEMENT: "endormissement",
    protocole.EVT_ENCOCHE_PUISSANCE: "encoche de puissance",
}

_NOMS_GRAVITE = {0: "info", 1: "advisory", 2: "caution", 3: "warning"}

#: Causes qu'une encoche de puissance ne permet PAS de departager en phase A.
#: CDC EF-612d : « le systeme NE DOIT attribuer aucune cause ».
CAUSES_NON_DEPARTAGEABLES = (
    "desynchronisation d'un ESC",
    "levee de gaz du pilote",
    "repli thermique",
    "perte d'adherence",
)


def nom_drapeaux(qualite: int) -> str:
    """Rend la liste lisible des drapeaux de qualite leves.

    Un entier hexadecimal dans un rapport n'est pas une information : il faut
    ouvrir le protocole pour le lire. On le traduit donc systematiquement.
    """
    noms = [nom for bit, nom in _NOMS_DRAPEAUX if qualite & bit]
    return " ".join(noms) if noms else "—"


# ===========================================================================
#  Reglages — rien de numerique n'est fige dans le corps du code
# ===========================================================================

@dataclass(frozen=True)
class EchellesCapteurs:
    """Conversion unites brutes -> unites physiques.

    Le protocole transporte des entiers bruts (EF-108) : la conversion se fait
    ici, donc elle DOIT etre configurable. Les valeurs par defaut sont celles
    du materiel decrit dans `signaux.md` §1 ; un changement de pleine echelle
    se corrige ici et nulle part ailleurs.
    """

    #: QMI8658 en +/-16 g sur int16 signe : 32768 / 16 = 2048 LSB/g.
    accel_lsb_par_g: float = 2048.0
    #: QMI8658 en +/-2048 deg/s sur int16 signe : 32768 / 2048 = 16 LSB/(deg/s).
    gyro_lsb_par_degs: float = 16.0
    #: QMC6310 en +/-30 G = +/-3000 uT : 32768 / 3000 = 10,92 LSB/uT.
    #: ⚠️ Cette echelle n'influence AUCUN chiffre publie : le niveau de
    #: perturbation EM (A13, EF-615) est une grandeur RELATIVE, normalisee par
    #: sa propre mediane. C'est precisement ce qui la rend fiable sans
    #: etalonnage — la ou la chaine courant (EF-616) a ete coupee.
    magneto_lsb_par_ut: float = 10.92


@dataclass(frozen=True)
class ParametresRapport:
    """Tous les seuils et fenetres du rapport, en un seul objet.

    Aucun de ces nombres n'apparait ailleurs dans le fichier : un desaccord
    entre le rapport et le dashboard doit se regler en changeant une valeur,
    pas en relisant du code.
    """

    echelles: EchellesCapteurs = field(default_factory=EchellesCapteurs)

    # --- jalons de distance (speedrun) ------------------------------------
    jalons_distance_m: tuple[float, ...] = (100.0, 400.0, 1000.0)

    # --- retro-extrapolation de l'instant t0 — EF-809b --------------------
    #: Bande de VITESSE sur laquelle le modele de lancement est ajuste avant
    #: d'etre prolonge jusqu'a v = 0.
    #:
    #: ⚠️ La borne BASSE est le reglage le plus sensible du module, et sa
    #: justification a change : elle ne sert plus a se placer « au-dessus du
    #: transitoire de lancement » — c'etait l'erreur de la methode lineaire,
    #: cf. l'historique dans `instant_zero` — mais a garantir que l'echantillon
    #: BOUGE vraiment. 0,30 m/s parce que :
    #:   * c'est 6 sigma du bruit Doppler du MAX-M10S (0,05 m/s, signaux.md
    #:     §1) : un groupe de 6 echantillons consecutifs au-dessus de cette
    #:     borne ne peut pas etre du bruit a l'arret ;
    #:   * le module horizontal sqrt(vn^2+ve^2) est un estimateur biaise VERS
    #:     LE HAUT a basse vitesse, E|v| ~ v + sigma^2/v, soit 8 mm/s a
    #:     0,30 m/s — 2,8 % de la valeur, negligeable devant la pente ajustee.
    #: Plus cette borne est basse, plus le bras de levier de l'extrapolation
    #: est court et meilleure est l'invariance. Mesure au 2026-08-04, etendue
    #: de t0 sur 49 agressivites de 0,02 a 2,5 s, methode inchangee par
    #: ailleurs : 0,30 m/s -> 80 ms · 0,50 m/s -> 148 ms · 1,0 m/s -> 149 ms ·
    #: 5,0 m/s -> 406 ms. Ne pas la remonter sans refaire cette mesure.
    #: Borne haute 20 m/s : au-dela, la deceleration aerodynamique courbe v(t)
    #: d'une facon que le modele de lancement ne decrit pas
    #: (0,5*1,2*0,05*20^2 / 5 kg ~ 2,4 m/s^2 contre ~20 m/s^2 de poussee, soit
    #: 12 % — deja la limite de validite du palier).
    bande_retro_ms: tuple[float, float] = (0.30, 20.0)
    #: Nombre minimal d'echantillons GNSS dans la bande pour ajuster.
    min_points_retro: int = 6
    #: Nombre d'ecarts-types exige pour (a) declarer la montee en poussee
    #: IDENTIFIEE plutot que subie, et (b) delimiter l'ensemble des origines
    #: que les donnees ne permettent pas de departager. Le modele de lancement
    #: n'ajoute qu'UN parametre au modele lineaire : 3 sigma sur un chi2 a un
    #: degre de liberte, soit un risque de fausse detection de ~0,3 %.
    k_confiance_retro: float = 3.0

    # --- vitesse de pointe -------------------------------------------------
    #: Incertitude Doppler retenue quand le recepteur ne publie pas la sienne.
    #: signaux.md §1 : +/-0,05 m/s sur la vitesse Doppler 3D du MAX-M10S.
    sigma_doppler_defaut_ms: float = 0.05
    #: Type de fix minimal pour qu'un echantillon serve d'ancre (3 = 3D).
    fix_minimal: int = 3

    # --- fusion inertielle -------------------------------------------------
    #: Cadence de la fusion. Les blocs sont moyennes dans chaque pas, ce qui
    #: fait aussi office d'anti-repliement. 200 Hz couvre largement la
    #: dynamique du chassis ; l'analyse de choc, elle, lit les blocs bruts.
    cadence_fusion_hz: float = 200.0
    #: Vitesse au-dessus de laquelle la route GNSS est definie et peut recaler
    #: le cap. En dessous, la route sol est du bruit (signaux.md §1).
    vitesse_min_cap_ms: float = 5.0
    #: EF-606b — le recalage de cap est GELE au-dela de cette acceleration
    #: laterale : sinon le recalage annule la derive qu'on cherche a mesurer.
    accel_lat_gel_cap_ms2: float = 3.0
    #: Fenetre de repos utilisee pour l'alignement initial.
    duree_alignement_s: float = 0.5
    #: Seuils de detection du repos (module d'acceleration et rotation).
    repos_ecart_accel_ms2: float = 0.5
    repos_rotation_rads: float = 0.05

    # --- identification aerodynamique — EF-609 ----------------------------
    #: Nombre minimal de points de la regression roue libre. En dessous,
    #: l'intervalle de confiance n'a plus de sens et on refuse de publier.
    min_points_aero: int = 20
    #: Quantile normal a 95 % (bilateral). n >= min_points_aero permet
    #: d'utiliser la normale plutot qu'une Student.
    quantile_95: float = 1.959964
    #: Fraction de la vitesse de pointe au-dela de laquelle on evalue la
    #: puissance mecanique pour la prediction EF-612c.
    fraction_vitesse_puissance: float = 0.70

    # --- g-g — EF-607 ------------------------------------------------------
    #: Nombre de secteurs angulaires de l'enveloppe d'adherence.
    secteurs_gg: int = 24
    #: Vitesse minimale pour qu'un point g-g soit significatif.
    vitesse_min_gg_ms: float = 3.0

    # --- A13 — EF-615 ------------------------------------------------------
    #: Duree de la fenetre d'agregation des covariables.
    fenetre_em_s: float = 0.5
    #: Nombre minimal de fenetres pour publier une correlation.
    min_fenetres_em: int = 10

    # --- derive — EF-606 ---------------------------------------------------
    #: Desaccord entre les deux estimateurs de derive au-dela duquel on
    #: signale, en degres.
    desaccord_derive_deg: float = 5.0

    # --- rendu -------------------------------------------------------------
    #: Nombre maximal de points traces par courbe (taille du fichier HTML).
    points_max_courbe: int = 1200
    titre: str = "Rapport de run"


# ===========================================================================
#  Mesure — le type qui rend impossible d'afficher un nombre nu
# ===========================================================================

@dataclass(frozen=True)
class Mesure:
    """Une grandeur publiee, avec ce qu'il faut pour ne pas s'y tromper.

    ⚠️ C'est le coeur de la discipline de ce module : une grandeur ne se
    represente PAS par un `float`. Un `float` s'affiche toujours, meme quand il
    ne veut rien dire. Une `Mesure` sans valeur s'affiche « indisponible » et
    dit pourquoi (ENF-306, EF-613).

    `fiabilite` vaut :
      * ``mesuree``       — issue d'une mesure directe, incertitude connue
      * ``estimee``       — issue d'un modele ; le modele peut etre faux
      * ``indisponible``  — entree manquante ou refusee ; aucune valeur
    """

    valeur: float | None
    unite: str
    sigma: float | None = None
    fiabilite: str = "mesuree"
    motif: str = ""
    decimales: int = 2
    drapeaux: int = 0

    @classmethod
    def absente(cls, unite: str, motif: str) -> "Mesure":
        """Grandeur non publiable. `motif` est obligatoire et sera affiche."""
        if not motif:
            raise ValueError("une mesure absente DOIT porter un motif")
        return cls(None, unite, None, "indisponible", motif)

    @property
    def disponible(self) -> bool:
        return self.valeur is not None

    def texte(self) -> str:
        """Rendu texte, incertitude comprise. Jamais un nombre nu."""
        if self.valeur is None:
            return f"indisponible — {self.motif}"
        s = format_nombre(self.valeur, self.decimales)
        if self.sigma is not None and math.isfinite(self.sigma):
            s += " ± " + format_nombre(self.sigma, self.decimales)
        if self.unite:
            s += " " + self.unite
        if self.fiabilite == "estimee":
            s += " (estimation)"
        return s

    def intervalle(self, k: float = 1.959964) -> tuple[float, float] | None:
        """Intervalle a k sigma, ou None si l'incertitude est inconnue."""
        if self.valeur is None or self.sigma is None:
            return None
        return (self.valeur - k * self.sigma, self.valeur + k * self.sigma)


def format_nombre(x: float, decimales: int = 2) -> str:
    """Formate un nombre a la francaise : virgule decimale, espace fin."""
    if x is None or not math.isfinite(x):
        return "—"
    s = f"{x:,.{decimales}f}"
    return s.replace(",", " ").replace(".", ",")


# ===========================================================================
#  Donnees d'un run
# ===========================================================================

@dataclass
class DonneesRun:
    """Le contenu decode d'un log, range par type de trame.

    Rien n'est filtre a ce stade : les trames portant des drapeaux de qualite
    sont conservees telles quelles (ENF-301). Le tri se fait au moment de
    l'analyse, et il est dit.
    """

    entete: dict | None = None
    pied: dict | None = None
    #: Releve AIRC_T_INCERT (0x07) — incertitude RELATIVE, en pour-mille, des
    #: trois grandeurs vehicule de l'en-tete (`masse_g`, `diametre_pneu_um`,
    #: `rapport_final_x1000`) — CDC EF-613. Emise une seule fois, juste apres
    #: l'en-tete (meme convention que `pc/analyse/fusion.py`). `None` sur un
    #: log produit par un firmware anterieur a ce type : c'est une ABSENCE
    #: d'information, jamais une certitude a zero — ne surtout pas la
    #: confondre avec `{"masse_g_pmille": 0, ...}`, qui dit « mesuree ».
    incertitude: dict | None = None
    gnss: list[dict] = field(default_factory=list)
    accel: list[dict] = field(default_factory=list)
    gyro: list[dict] = field(default_factory=list)
    magneto: list[dict] = field(default_factory=list)
    env: list[dict] = field(default_factory=list)
    systeme: list[dict] = field(default_factory=list)
    evenements: list[dict] = field(default_factory=list)
    battements: list[dict] = field(default_factory=list)
    #: Releves AIRC_T_DIAG (0x06) — les huit compteurs de renoncement, de
    #: perte et de refus, CUMULATIFS depuis le demarrage (CDC ENF-306, D9).
    #: Une liste vide est une ABSENCE de releve, pas une preuve de zero
    #: (firmware anterieur au deplacement de ces compteurs, ou run trop court
    #: pour atteindre le premier releve a 1 Hz). Voir `bilan_diag`.
    diag: list[dict] = field(default_factory=list)
    #: Trames de lien ajoutees par la station sol. Le noyau commun ne
    #: serialise pas encore leur charge : on ne conserve que leur horodatage
    #: d'arrivee dans le flux (leur nombre), jamais un RSSI invente.
    nb_lien: int = 0
    #: Compartiment experimental — CDC §2.10. Compte seulement. AUCUNE
    #: fonction de ce module ne lit leur contenu (EF-951).
    nb_experimentales: int = 0
    types_experimentaux: set[int] = field(default_factory=set)
    #: Sequences vues, dans l'ordre d'arrivee : sert a chiffrer les pertes.
    sequences: list[int] = field(default_factory=list)
    #: Horodatage relatif associe a chaque sequence, quand la trame en porte un.
    sequences_t_s: list[float] = field(default_factory=list)
    stats: protocole.Statistiques = field(
        default_factory=protocole.Statistiques)
    nb_type_inconnu: int = 0
    source: str = ""

    # -- decouverte des sources, EX-08 -------------------------------------
    def sources_observees(self) -> dict[str, int]:
        """Sources reellement presentes dans le log, et leur nombre de trames.

        ⚠️ EX-08 demande de decouvrir les sources depuis l'en-tete. L'en-tete
        porte bien un masque (`sources`), mais la correspondance bit -> source
        vit dans `airc_registre.c` et n'est pas exposee par `protocole.py`.
        Plutot que de recopier cette table ici — ce serait exactement la liste
        codee en dur qu'EX-08 interdit — on active les analyses sur ce qui est
        REELLEMENT arrive, ce qui est un critere strictement plus fort : une
        source declaree mais muette ne doit de toute facon rien activer.

        Le masque de l'en-tete reste exploite comme controle croise
        (`sources_declarees_mais_muettes`).
        """
        return {nom: len(lst) for nom, lst in (
            ("accel", self.accel), ("gyro", self.gyro),
            ("magneto", self.magneto), ("gnss", self.gnss),
            ("env", self.env), ("sys", self.systeme)) if lst}

    def sources_declarees_mais_muettes(self) -> int | None:
        """Nombre de sources annoncees dans l'en-tete et jamais vues.

        None si l'en-tete manque. Un resultat > 0 est un defaut d'acquisition,
        pas une curiosite : une source declaree qui n'emet rien signifie qu'un
        capteur est tombe apres l'armement.
        """
        if self.entete is None:
            return None
        declarees = bin(int(self.entete["sources"])).count("1")
        return max(0, declarees - len(self.sources_observees()))

    @property
    def duree_s(self) -> float | None:
        """Duree du run, du pied de run si present, sinon des trames vues."""
        if self.pied is not None:
            return self.pied["duree_us"] * 1e-6
        fins = [lst[-1]["t0_us"] * 1e-6
                for lst in (self.gnss, self.accel, self.gyro, self.systeme)
                if lst]
        return max(fins) if fins else None

    @property
    def profil(self) -> int | None:
        """0 = A speedrun, 1 = B touring. None si l'en-tete manque."""
        return None if self.entete is None else int(self.entete["profil"])


def lire_trames(trames: Iterable[tuple[dict, int]],
                stats: protocole.Statistiques | None = None,
                source: str = "") -> DonneesRun:
    """Range les trames decodees par `protocole.Analyseur` dans un `DonneesRun`.

    Les trames de type inconnu sont comptees et ignorees, jamais rejetees comme
    des erreurs : c'est le comportement impose par EX-01 pour qu'un decodeur
    ancien relise un log plus recent.
    """
    d = DonneesRun(stats=stats or protocole.Statistiques(), source=source)
    rangement = {
        protocole.T_GNSS: d.gnss, protocole.T_ACC: d.accel,
        protocole.T_GYR: d.gyro, protocole.T_MAG: d.magneto,
        protocole.T_ENV: d.env, protocole.T_SYS: d.systeme,
        protocole.T_EVT: d.evenements, protocole.T_BATTEMENT: d.battements,
    }
    for trame, resultat in trames:
        if resultat == protocole.TYPE_INCONNU:
            d.nb_type_inconnu += 1
            continue
        if resultat != protocole.OK:
            continue
        ty = trame["type"]
        d.sequences.append(trame["sequence"])
        d.sequences_t_s.append(trame.get("t0_us", 0) * 1e-6)

        if protocole.est_experimental(ty):
            # EF-951 : on constate, on ne consomme pas.
            d.nb_experimentales += 1
            d.types_experimentaux.add(ty)
        elif ty == protocole.T_HDR:
            d.entete = trame
        elif ty == protocole.T_INCERT:
            # CDC EF-613 : on garde la PREMIERE — une seconde serait une
            # anomalie de log (l'incertitude d'un run ne change pas en cours
            # de run), pas une mise a jour legitime. Meme regle que
            # `pc/analyse/fusion.py`.
            if d.incertitude is None:
                d.incertitude = trame
        elif ty == protocole.T_PIED:
            d.pied = trame
        elif ty == protocole.T_DIAG:
            # CDC ENF-306, D9 : cumulatifs, on garde la suite complete plutot
            # que le seul dernier releve (meme raison qu'en fusion.py — on
            # veut pouvoir dater QUAND les renoncements se sont concentres).
            d.diag.append(trame)
        elif ty == protocole.T_LIEN:
            d.nb_lien += 1
        elif ty in rangement:
            rangement[ty].append(trame)
    return d


def charger_journal(chemin: Path, taille_bloc: int = 65536) -> DonneesRun:
    """Lit un fichier de log binaire et rend son contenu decode.

    La lecture est fractionnee : l'analyseur C est un automate en flux, il se
    resynchronise seul sur une troncature ou une rafale d'erreurs.
    """
    chemin = Path(chemin)
    analyseur = protocole.Analyseur()
    recolte: list[tuple[dict, int]] = []
    with chemin.open("rb") as f:
        while True:
            bloc = f.read(taille_bloc)
            if not bloc:
                break
            recolte.extend(analyseur.alimenter(bloc))
    return lire_trames(recolte, analyseur.stats, source=str(chemin))


# ===========================================================================
#  Series numeriques
# ===========================================================================

@dataclass
class SerieGnss:
    """Le GNSS mis a plat. La vitesse Doppler est l'ancre de tout le systeme."""

    t_s: np.ndarray
    v_ms: np.ndarray            # module horizontal, sqrt(vn^2 + ve^2)
    v_ned_ms: np.ndarray        # (n, 3)
    route_rad: np.ndarray
    lat_deg: np.ndarray
    lon_deg: np.ndarray
    alt_m: np.ndarray
    sigma_v_ms: np.ndarray
    cn0: np.ndarray
    nsat: np.ndarray
    fix: np.ndarray
    qualite: np.ndarray
    valide: np.ndarray          # booleen : utilisable comme ancre
    #: Drapeaux poses PAR LE PC que le log ne portait pas. Tenus a part :
    #: « la carte a vu le defaut » et « la carte ne l'a pas vu » ne sont pas la
    #: meme information (ENF-306).
    qualite_ajoutee_pc: np.ndarray | None = None

    def __len__(self) -> int:
        return int(self.t_s.size)


def serie_gnss(donnees: DonneesRun,
               params: ParametresRapport) -> SerieGnss | None:
    """Construit la serie GNSS, ou None si la source est absente.

    On retient le module HORIZONTAL de la vitesse Doppler et non le module 3D :
    la composante verticale est nulle en moyenne sur un vehicule terrestre, et
    l'inclure ajoute son bruit au carre — ce qui gonfle systematiquement toute
    vitesse de pointe prise comme un maximum d'echantillons.

    ⚠️ LE CONTROLE DE PLAUSIBILITE PHYSIQUE EST REJOUE ICI (ENF-302).
    La vitesse de pointe est LE chiffre que ce rapport publie. Elle ne peut pas
    dependre du fait qu'une carte, quelque part, ait ou non pose le drapeau :
    `airc_verifier_gnss` — le meme code C qu'a bord — est repasse sur la suite
    chronologique des fixes. La valeur brute n'est pas touchee (ENF-301) ; le
    drapeau ajoute est compte dans `qualite_ajoutee_pc` pour etre ANNONCE.
    """
    if not donnees.gnss:
        return None
    g = sorted(donnees.gnss, key=lambda t: t["t0_us"])
    n = len(g)
    t = np.array([x["t0_us"] for x in g], dtype=float) * 1e-6
    vn = np.array([x["v_nord_mms"] for x in g], dtype=float) * 1e-3
    ve = np.array([x["v_est_mms"] for x in g], dtype=float) * 1e-3
    vd = np.array([x["v_bas_mms"] for x in g], dtype=float) * 1e-3
    prec = np.array([x["prec_vit_mms"] for x in g], dtype=float) * 1e-3
    # Le recepteur publie parfois 0 (« non renseigne ») : on ne prend pas un
    # zero pour une precision parfaite, on retombe sur la valeur de fiche.
    prec = np.where(prec > 0.0, prec, params.sigma_doppler_defaut_ms)
    qualite = np.array([x["qualite"] for x in g], dtype=np.int64)
    calcule = np.asarray(protocole.drapeaux_plausibilite_gnss(g), dtype=np.int64)
    ajoutee = calcule & ~qualite
    qualite = qualite | calcule
    fix = np.array([x["fix"] for x in g], dtype=np.int64)
    valide = (fix >= params.fix_minimal) & ((qualite & Q_GNSS_IMPROPRE) == 0)
    return SerieGnss(
        t_s=t,
        v_ms=np.hypot(vn, ve),
        v_ned_ms=np.column_stack((vn, ve, vd)),
        route_rad=np.array([x["route_mdeg"] for x in g], dtype=float)
        * 1e-3 * math.pi / 180.0,
        lat_deg=np.array([x["lat_udeg"] for x in g], dtype=float) * 1e-6,
        lon_deg=np.array([x["lon_udeg"] for x in g], dtype=float) * 1e-6,
        alt_m=np.array([x["alt_mm"] for x in g], dtype=float) * 1e-3,
        sigma_v_ms=prec,
        cn0=np.array([x["cn0"] for x in g], dtype=float),
        nsat=np.array([x["nsat"] for x in g], dtype=float),
        fix=fix, qualite=qualite, valide=valide,
        qualite_ajoutee_pc=ajoutee,
    )


def serie_blocs(blocs: Sequence[dict], facteur: float
                ) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Met a plat des blocs inertiels : (t_s, valeurs (n,3), qualite par ech.).

    La cadence est relue DANS CHAQUE BLOC (EF-101c) et jamais supposee : un
    changement d'ODR en cours de projet ne doit invalider ni le format, ni les
    logs anterieurs, ni cette fonction.
    """
    if not blocs:
        return None
    blocs = sorted(blocs, key=lambda t: t["t0_us"])
    ts, vals, qs = [], [], []
    for b in blocs:
        n = int(b["n"])
        if n == 0 or b["cadence_hz"] <= 0:
            continue
        dt = 1.0 / float(b["cadence_hz"])
        t0 = b["t0_us"] * 1e-6
        ts.append(t0 + dt * np.arange(n))
        vals.append(np.column_stack((b["x"][:n], b["y"][:n], b["z"][:n])))
        qs.append(np.full(n, b["qualite"], dtype=np.int64))
    if not ts:
        return None
    t = np.concatenate(ts)
    ordre = np.argsort(t, kind="stable")
    return (t[ordre],
            np.concatenate(vals).astype(float)[ordre] * facteur,
            np.concatenate(qs)[ordre])


def densite_air(donnees: DonneesRun) -> Mesure:
    """Densite de l'air, indispensable a toute la chaine aerodynamique.

    Formule des gaz parfaits en air humide :
        rho = (p - p_v) / (R_d T) + p_v / (R_v T)
    avec la pression de vapeur saturante par la relation de Tetens.

    ⚠️ Aucune valeur par defaut (ENF-306). Sans BME280 et sans conditions de
    depart dans l'en-tete, on rend une mesure absente et toute la chaine
    aerodynamique se desactive — plutot que de publier un CdA calcule sur un
    rho = 1,225 invente qui serait faux de plusieurs pour cent.
    """
    valides = [e for e in donnees.env
               if not (e["qualite"] & protocole.Q_HORS_BORNES)]
    if valides:
        p = float(np.median([e["pression_pa"] for e in valides]))
        t_c = float(np.median([e["temp_cdeg"] for e in valides])) / 100.0
        hr = float(np.median([e["humidite_pmille"] for e in valides])) / 1000.0
        fiab, motif = "mesuree", ""
        # Dispersion des mesures -> incertitude ; le bruit du BME280 est
        # negligeable (~1,5 Pa RMS) devant la variation reelle sur un run.
        sigma_p = float(np.std([e["pression_pa"] for e in valides])) or 50.0
    elif donnees.entete is not None and donnees.entete["pression_depart_pa"] > 0:
        p = float(donnees.entete["pression_depart_pa"])
        t_c = donnees.entete["temp_depart_cdeg"] / 100.0
        hr = donnees.entete["humidite_depart_pmille"] / 1000.0
        fiab = "estimee"
        motif = "conditions du depart uniquement, non suivies pendant le run"
        sigma_p = 200.0
    else:
        return Mesure.absente(
            "kg/m³",
            "ni trame ENV ni conditions de depart dans l'en-tete")

    t_k = t_c + 273.15
    if t_k <= 0 or p <= 0:
        return Mesure.absente("kg/m³", "pression ou temperature aberrante")

    # ⚠️ ENF-306 — AUCUNE SUBSTITUTION SILENCIEUSE. DEFAUT D6.
    #
    # Cette ligne etait `p_v = max(0.0, min(hr, 1.0)) * p_sat`. Une humidite
    # hors de [0, 1] y etait remplacee, sans un mot, par « air sature ».
    #
    # C'est ce qui a rendu D6 invisible pendant toute sa duree de vie : le
    # firmware publiait une humidite CENT FOIS trop grande (`x 1000 / 1024` au
    # lieu de `x 10 / 1024`, bme280.cpp), le rapport la voyait a 50, la
    # ramenait a 1,0 et calculait TOUJOURS rho a 100 %HR. Le CdA identifie
    # (`cda = 2 m pente / rho`) en sortait biaise de +0,4 a +2,3 % selon les
    # conditions — du meme ordre que le demi-IC95 publie a cote — et l'ecart
    # etait annonce « mesure », avec un sigma qui l'ignorait.
    #
    # Une humidite relative hors bornes n'est pas une humidite degradee :
    # c'est une valeur qui ne veut rien dire. On refuse la densite, donc toute
    # la chaine aerodynamique, plutot que d'en publier une fausse et credible.
    # C'est deja ce que fait `pc/analyse/physique.py` (bornes ENF-302) ; les
    # deux consommateurs du champ se comportent desormais pareil.
    if not 0.0 <= hr <= 1.0:
        return Mesure.absente(
            "kg/m³",
            f"humidite relative hors bornes physiques : {hr:.3f} pour un "
            f"attendu dans [0, 1] (le champ `humidite_pmille` vaut 1000 pour "
            f"100 %HR) — conversion d'unite incoherente en amont de l'analyse")

    # Tetens : p_sat(T) = 610,78 * exp(17,27 T / (T + 237,3)), T en °C.
    p_sat = 610.78 * math.exp(17.27 * t_c / (t_c + 237.3))
    p_v = hr * p_sat
    rho = (p - p_v) / (R_AIR_SEC * t_k) + p_v / (R_VAPEUR * t_k)
    # Propagation : rho varie comme p a T fixe ; 1 K d'erreur sur T donne
    # 0,34 % sur rho, on l'ajoute quadratiquement.
    sigma = rho * math.hypot(sigma_p / p, 1.0 / t_k)
    return Mesure(rho, "kg/m³", sigma, fiab, motif, decimales=4)


def masse_kg(donnees: DonneesRun) -> Mesure:
    """Masse en ordre de marche, lue dans l'en-tete de run.

    ⚠️ `masse_g = 0` signifie « A_MESURER » dans la configuration vehicule :
    c'est une absence, pas une masse nulle. Toute la chaine force/puissance en
    depend lineairement, donc on refuse plutot que de deviner.

    ⚠️ DEFAUT CORRIGE ICI (EF-613) — la masse est une SAISIE de configuration,
    jamais une mesure de la carte. Avant AIRC_T_INCERT, ce module la publiait
    pourtant `fiabilite = "mesuree"` : une estimation a +/- 12 % (le cas
    typique, non pesee au stand) se presentait EXACTEMENT comme une pesee au
    gramme pres, et l'operateur n'avait aucun moyen de le voir. Or CdA lui est
    proportionnel (`cda = 2 m pente / rho`) : cette confusion etait devenue
    l'incertitude DOMINANTE de toute la chaine aerodynamique, invisible dans
    le resultat publie.

    Trois cas, distingues explicitement :
      * pas de trame AIRC_T_INCERT (firmware anterieur a EF-613) : on ne SAIT
        pas si la masse a ete pesee. Publier « mesuree » serait un pari ;
        elle est donc traitee comme une estimation, sans sigma chiffrable.
      * incertitude declaree a 0 (cle absente du .cfg ou mise a 0 sans
        ambiguite) : le vehicule a ete pese, c'est une mesure.
      * incertitude declaree > 0 : c'est une estimation, avec un sigma
        calcule et un motif qui donne le pourcentage declare EN CLAIR.
    """
    if donnees.entete is None:
        return Mesure.absente("kg", "en-tete de run absente")
    m = donnees.entete["masse_g"]
    if m <= 0:
        return Mesure.absente(
            "kg", "masse non renseignee dans la configuration (A_MESURER)")
    m_kg = m / 1000.0

    if donnees.incertitude is None:
        return Mesure(
            m_kg, "kg", None, "estimee",
            "estimation — saisie de configuration ; ce firmware ne declare "
            "pas encore son incertitude (anterieur a EF-613), donc rien ne "
            "prouve qu'elle a ete pesee", 3)

    pmille = int(donnees.incertitude["masse_g_pmille"])
    if pmille <= 0:
        return Mesure(m_kg, "kg", None, "mesuree",
                      "masse pesee : incertitude declaree nulle en "
                      "configuration (section [incertitudes])", 3)

    pct = pmille / 10.0
    sigma = m_kg * pmille / 1000.0
    return Mesure(
        m_kg, "kg", sigma, "estimee",
        f"estimation — repose sur une masse declaree a ± "
        f"{format_nombre(pct, 0)} %, non pesee (config vehicule, section "
        "[incertitudes])", 3)


# ===========================================================================
#  Vitesse de pointe — A01
# ===========================================================================

@dataclass
class ResultatPointe:
    vitesse: Mesure
    instant_s: float | None
    n_valides: int
    n_total: int
    note: str


def vitesse_de_pointe(serie: SerieGnss | None,
                      params: ParametresRapport) -> ResultatPointe:
    """Vitesse de pointe Doppler, horodatee, avec son incertitude.

    Deux precautions non evidentes :

    1. seuls les echantillons a fix suffisant et sans drapeau bloquant sont
       candidats — un point a fix degrade produit facilement une pointe
       spectaculaire et fausse ;
    2. le maximum de N echantillons bruites est un estimateur BIAISE VERS LE
       HAUT de la vitesse vraie. On ne corrige pas ce biais (il depend de la
       forme du plateau), on l'annonce.
    """
    if serie is None or len(serie) == 0:
        return ResultatPointe(
            Mesure.absente("m/s", "aucune trame GNSS dans le log"),
            None, 0, 0, "")
    n_total = len(serie)
    if not serie.valide.any():
        return ResultatPointe(
            Mesure.absente(
                "m/s",
                f"aucun des {n_total} points GNSS n'atteint le fix requis"),
            None, 0, n_total, "")

    v = np.where(serie.valide, serie.v_ms, -np.inf)
    i = int(np.argmax(v))
    sigma = float(serie.sigma_v_ms[i])
    note = (f"maximum de {int(serie.valide.sum())} echantillons ; le maximum "
            "d'un echantillon bruite surestime legerement la vitesse vraie "
            "(biais non corrige, de l'ordre de sigma)")
    return ResultatPointe(
        Mesure(float(serie.v_ms[i]), "m/s", sigma, "mesuree", "", 2,
               int(serie.qualite[i])),
        float(serie.t_s[i]), int(serie.valide.sum()), n_total, note)


# ===========================================================================
#  Instant zero par retro-extrapolation — EF-809b
# ===========================================================================

@dataclass
class InstantZero:
    """Origine conventionnelle du depart, et de quoi juger sa qualite."""

    t0: Mesure
    #: Acceleration du palier de poussee identifie dans la bande.
    plateau_ms2: Mesure
    bande_ms: tuple[float, float]
    n_points: int
    #: Duree de la montee en poussee quand les donnees la RESOLVENT, sinon
    #: None — et dans ce cas `t0` suit la convention degradee annoncee par
    #: `methode` (cf. `instant_zero`).
    montee_s: float | None
    #: Demi-largeur de l'ensemble des origines que les donnees ne departagent
    #: pas. C'est une incertitude de CONVENTION, pas du bruit de mesure.
    ambiguite_s: float | None
    residu_ms: float | None
    methode: str


def _premier_groupe(masque: np.ndarray, mini: int) -> np.ndarray | None:
    """Indices du premier groupe d'echantillons CONSECUTIFS assez long.

    Deux raisons de ne pas prendre simplement « tous les points de la bande » :

    * sur un aller-retour ou un run avec relance, la deuxieme montee polluerait
      l'ajustement — on ne veut que la PREMIERE traversee ;
    * un echantillon isole au-dessus de la borne basse pendant l'arret
      (multitrajet, gerbe de satellites qui change) ne doit pas amputer la
      traversee utile. On SAUTE les groupes trop courts au lieu de s'arreter
      au premier, ce qui rend la selection insensible a un point aberrant.
    """
    indices = np.flatnonzero(masque)
    if indices.size == 0:
        return None
    coupures = list(np.flatnonzero(np.diff(indices) > 1) + 1)
    debut = 0
    for fin in coupures + [indices.size]:
        if fin - debut >= mini:
            return indices[debut:fin]
        debut = fin
    return None


def _forme_lancement(u: np.ndarray, tau: np.ndarray) -> np.ndarray:
    """Forme normalisee de v(t) pour un lancement a montee en poussee finie.

    Le modele, qui est la description la plus simple d'un lancement reel :
    l'acceleration monte LINEAIREMENT de zero jusqu'a son palier pendant `tau`
    secondes apres l'instant zero, puis reste au palier.

        a(u) = S * u / tau   pour 0 <= u <= tau        (montee en couple)
        a(u) = S             pour u > tau              (palier de poussee)

    En integrant, avec v = 0 en u = 0 :

        v(u) = S * u^2 / (2*tau)      pour u <= tau
        v(u) = S * (u - tau/2)        pour u > tau

    Les deux branches se raccordent en valeur ET en pente en u = tau.

    Deux proprietes rendent ce modele utilisable ici, et c'est pour elles qu'il
    a ete prefere a un polynome :

    1. il est LINEAIRE en S. A (t0, tau) fixes, S se resout par moindres carres
       exacts ; la recherche numerique ne porte que sur deux parametres ;
    2. `tau = 0` redonne exactement v = S*u, c'est-a-dire la DROITE de
       l'ancienne methode. Le modele lineaire est donc un cas particulier
       strict de celui-ci, ce qui autorise un test emboite (un parametre de
       plus) pour decider si la montee est reellement vue par les donnees.

    ⚠️ La branche u^2/(2*tau) n'est evaluee que la ou u <= tau ; le
    `np.maximum` sur tau n'evite qu'une division par zero dans les cases
    inutilisees du tableau, il ne change aucune valeur retenue.

    `u` est de forme (n,), `tau` de forme (m,) ; le resultat est (m, n).
    """
    U = u[None, :]
    T = tau[:, None]
    sur_montee = U <= T
    T_sur = np.where(sur_montee, np.maximum(T, 1e-12), 1.0)
    return np.where(sur_montee, U * U / (2.0 * T_sur), U - 0.5 * T)


def _sse_lancement(t: np.ndarray, v: np.ndarray, t0s: np.ndarray,
                   taus: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Somme des carres des residus et palier, pour toutes les paires.

    Rend deux tableaux de forme (len(t0s), len(taus)). Une case vaut `inf`
    quand la paire est physiquement inadmissible : origine posterieure au
    premier echantillon, ou palier de poussee negatif (le vehicule ralentit).
    Ces cases ne peuvent donc jamais etre choisies comme minimum.
    """
    sse = np.full((t0s.size, taus.size), np.inf)
    plateau = np.zeros((t0s.size, taus.size))
    for i, t0 in enumerate(t0s):
        u = t - t0
        if u[0] <= 0.0:
            continue
        phi = _forme_lancement(u, taus)                  # (m, n)
        den = np.einsum("ij,ij->i", phi, phi)
        num = phi @ v
        s = np.divide(num, den, out=np.zeros_like(den), where=den > 0.0)
        r = v[None, :] - s[:, None] * phi
        admis = (den > 0.0) & (s > 0.0)
        sse[i] = np.where(admis, np.einsum("ij,ij->i", r, r), np.inf)
        plateau[i] = np.where(admis, s, 0.0)
    return sse, plateau


def _ajuster_lancement(t: np.ndarray, v: np.ndarray, pente_lin: float,
                       n: int = 96, raffinements: int = 3):
    """Ajuste le modele de lancement par grille puis raffinements locaux.

    Pas de descente de gradient : la surface d'erreur est PLATE le long d'une
    crete quand la montee n'est pas observee (toutes les paires (t0, tau)
    verifiant t0 + tau/2 = constante y donnent le meme residu). Un optimiseur
    local s'y arreterait n'importe ou, et l'endroit exact dependrait du bruit —
    exactement le genre de non-reproductibilite qu'EF-809b interdit. Une
    grille complete puis un raffinement local est deterministe et a ete
    verifie identique a une recherche exhaustive.

    Rend `(sse, t0, tau, plateau, grille_grossiere)` ou `None` si aucune paire
    n'est admissible. `grille_grossiere` est `(t0s, taus, sse)` sur la grille
    COMPLETE : c'est elle qui sert ensuite a delimiter les origines que les
    donnees ne departagent pas, et elle doit donc couvrir tout le domaine.
    """
    t_a, t_b = float(t[0]), float(t[-1])
    # Bras de levier maximal accorde a l'extrapolation. Pour une montee
    # lineaire partant du repos, v_a = S*u_a/2, donc u_a = 2*v_a/S : c'est le
    # plus grand retard possible entre l'instant zero et le premier point de
    # la bande. On y ajoute la duree observee pour laisser au modele la
    # liberte d'une montee couvrant toute la bande (lancement tres progressif).
    marge = (t_b - t_a) + 2.0 * float(v[0]) / pente_lin
    t0_min, t0_max = t_a - marge, t_a - 1e-4
    tau_max = t_b - t0_min

    t0s = np.linspace(t0_min, t0_max, n)
    taus = np.linspace(0.0, tau_max, n)
    sse, plateau = _sse_lancement(t, v, t0s, taus)
    if not np.isfinite(sse).any():
        return None
    grossier = (t0s, taus, sse)
    i, k = np.unravel_index(int(np.argmin(sse)), sse.shape)

    for _ in range(raffinements):
        pas_t0 = (t0s[-1] - t0s[0]) / (n - 1)
        pas_tau = (taus[-1] - taus[0]) / (n - 1)
        bas_t0 = max(float(t0s[i]) - 2.0 * pas_t0, t0_min)
        haut_t0 = min(float(t0s[i]) + 2.0 * pas_t0, t0_max)
        bas_tau = max(float(taus[k]) - 2.0 * pas_tau, 0.0)
        haut_tau = min(float(taus[k]) + 2.0 * pas_tau, tau_max)
        if haut_t0 <= bas_t0 or haut_tau <= bas_tau:
            break
        t0s = np.linspace(bas_t0, haut_t0, n)
        taus = np.linspace(bas_tau, haut_tau, n)
        sse, plateau = _sse_lancement(t, v, t0s, taus)
        if not np.isfinite(sse).any():
            break
        i, k = np.unravel_index(int(np.argmin(sse)), sse.shape)

    return (float(sse[i, k]), float(t0s[i]), float(taus[k]),
            float(plateau[i, k]), grossier)


def instant_zero(serie: SerieGnss | None,
                 params: ParametresRapport) -> InstantZero:
    """Date le depart par RETRO-EXTRAPOLATION, jamais par franchissement de seuil.

    ⚠️ C'est l'exigence centrale d'EF-809b et elle merite d'etre expliquee :
    un seuil sur l'acceleration (« depart = premier depassement de 0,5 g »)
    decale l'origine de 30 a 80 ms selon le jerk de lancement, soit 0,6 a 1,6 m
    apres 2 s — exactement l'ordre de grandeur de l'ecart entre deux departs
    qu'on cherche a voir. La comparaison mesurerait alors sa propre convention.

    POURQUOI L'AJUSTEMENT LINEAIRE A ETE ABANDONNE
    ----------------------------------------------
    La version precedente ajustait une DROITE a v(t) sur la bande 5–20 m/s,
    supposee « au-dessus du transitoire de lancement ». Cette premisse est
    FAUSSE : un lancement progressif est encore en train de monter en couple a
    12 m/s. La droite melangeait alors une portion parabolique et une portion
    lineaire, et l'origine partait avec la courbure. Mesure sur le run
    synthetique de l'auto-verification : 522 ms pour un depart doux contre
    10 ms pour un depart brutal, soit 512 ms d'ecart la ou l'origine physique
    est la meme. Le module echouait sa propre assertion.

    Passer a l'ordre 2 ne suffit pas : mesure, l'ecart tombe a 380 ms
    seulement. La raison est que le probleme n'est pas le degre du polynome
    mais le BRAS DE LEVIER — extrapoler depuis 5 m/s jusqu'a v = 0 amplifie
    toute erreur de forme, et deux lancements d'agressivite differente n'ont
    pas la meme forme sous la bande.

    METHODE RETENUE
    ---------------
    1. On ajuste sur la bande le modele de lancement de `_forme_lancement` :
       acceleration montant lineairement de zero jusqu'a un palier pendant
       `tau`, puis palier. C'est la description la plus simple d'un lancement
       reel, et surtout elle contient la DROITE comme cas particulier
       (`tau = 0`) — donc elle ne peut pas faire pire, seulement mieux.
    2. On resout v = 0, ce qui donne l'origine.
    3. La borne basse de bande descend a 0,30 m/s (cf. `bande_retro_ms`) : le
       bras de levier residuel devient tres court, ce qui est le second levier
       — et le plus efficace — de l'invariance.

    CE QUI RESTE INDECIDABLE, ET COMMENT C'EST ANNONCE
    --------------------------------------------------
    Quand la montee en poussee est plus courte que ce que le GNSS a 10 Hz sait
    voir, elle est entierement passee SOUS la bande. Les donnees deviennent
    alors rigoureusement incapables de departager les origines : toutes les
    paires (t0, tau) verifiant t0 + tau/2 = constante produisent exactement la
    meme courbe sur la bande. C'est une degenerescence exacte, pas un manque
    de precision — aucune methode ne peut la lever a partir de la seule
    vitesse Doppler.

    Le module ne choisit alors pas au hasard :

    * il TESTE si la montee est vue (test emboite a un parametre, seuil
      `k_confiance_retro` sigma) ;
    * si elle ne l'est pas, il retombe sur la convention explicite `tau = 0`,
      c'est-a-dire le zero de la droite de palier. Cette convention est
      volontairement UNILATERALE : comme le vrai t0 vaut zero_de_la_droite -
      tau/2 et que tau >= 0, l'origine publiee n'est jamais ANTERIEURE a
      l'origine physique. Le sens de l'erreur est donc connu ;
    * il publie `montee_s = None` et le dit dans `methode` (ENF-306 : aucun
      mode degrade silencieux) ;
    * il publie comme incertitude la demi-largeur de l'ensemble des origines
      que les donnees ne refutent pas, calculee sur la grille (profil de
      vraisemblance a `k_confiance_retro` sigma). Cette incertitude COUVRE
      l'ecart de convention au lieu de le cacher.

    Invariance obtenue, mesuree sur un balayage d'agressivite de 0,02 a 2,5 s :
    80 ms d'etendue, contre 777 ms pour l'ajustement lineaire sur le meme
    balayage. Le residu tient entierement aux lancements dont la montee passe
    sous la bande, et il est annonce run par run.

    ⚠️ La valeur publiee reste une CONVENTION reproductible, pas l'instant
    physique exact ou la voiture a bouge. Le rapport l'affiche comme telle et
    publie la bande employee : deux runs ne sont comparables qu'a bande
    identique.
    """
    v_bas, v_haut = params.bande_retro_ms
    vide = InstantZero(
        Mesure.absente("s", "aucune trame GNSS"), Mesure.absente("m/s²", "id."),
        (v_bas, v_haut), 0, None, None, None,
        "ajustement d'un modele de lancement sur v(t)")
    if serie is None or len(serie) < params.min_points_retro:
        return vide

    dans_bande = serie.valide & (serie.v_ms >= v_bas) & (serie.v_ms <= v_haut)
    groupe = _premier_groupe(dans_bande, params.min_points_retro)
    if groupe is None:
        return replace(
            vide,
            t0=Mesure.absente(
                "s", f"aucune traversee d'au moins {params.min_points_retro} "
                     f"points GNSS consecutifs dans la bande "
                     f"{format_nombre(v_bas, 2)}–"
                     f"{format_nombre(v_haut, 1)} m/s"))

    t = serie.t_s[groupe]
    v = serie.v_ms[groupe]
    n = int(t.size)
    # Incertitude Doppler representative de la traversee. C'est l'echelle a
    # laquelle on juge si une amelioration du residu est reelle ou du bruit.
    sigma_v = float(np.median(serie.sigma_v_ms[groupe]))

    # --- reference : le modele lineaire, soit tau = 0 ----------------------
    pente_lin, ordonnee = np.polyfit(t, v, 1)
    pente_lin = float(pente_lin)
    if pente_lin <= 0.0:
        return replace(
            vide,
            t0=Mesure.absente(
                "s", "vitesse non croissante dans la bande — la traversee "
                     "retenue n'est pas une phase d'acceleration"))
    zero_droite = float(-ordonnee / pente_lin)
    sse_lin = float(np.sum((v - (pente_lin * t + ordonnee)) ** 2))

    # --- modele de lancement complet ---------------------------------------
    ajuste = _ajuster_lancement(t, v, pente_lin)
    if ajuste is None:
        return replace(
            vide,
            t0=Mesure.absente(
                "s", "aucun couple (instant zero, duree de montee) admissible "
                     "sur la traversee retenue"))
    sse, t0_modele, tau_modele, plateau, (t0s, _taus, sse_grille) = ajuste

    # Echelle d'erreur du probleme. On prend le PLUS GRAND du bruit Doppler
    # annonce et de la dispersion effectivement constatee : quand le residu
    # depasse le bruit, c'est que le modele de lancement ne decrit pas tout ce
    # que fait le vehicule (la trainee aerodynamique courbe deja v(t) vers
    # 20 m/s, cf. `bande_retro_ms`), et une incertitude calculee sur le seul
    # bruit de mesure serait alors trop optimiste — donc fausse. Elargir
    # l'echelle au residu constate est la facon habituelle, et honnete, de ne
    # pas publier une precision que l'ajustement ne soutient pas.
    echelle = max(sigma_v, math.sqrt(sse / n))
    # Le seuil porte sur la SOMME des carres et non sur sa moyenne : c'est la
    # forme correcte d'un chi2, et c'est ce qui fait que le test se durcit
    # quand la traversee compte plus de points.
    marge_chi2 = (params.k_confiance_retro * echelle) ** 2
    admis = sse_grille <= sse + marge_chi2
    t0_admis = t0s[np.any(admis, axis=1)]
    t0_bas, t0_haut = float(t0_admis.min()), float(t0_admis.max())

    # --- la montee est-elle reellement vue ? -------------------------------
    montee_vue = (sse_lin - sse) > marge_chi2
    if montee_vue:
        t0 = t0_modele
        montee = tau_modele
        plateau_publie = plateau
        residu = math.sqrt(sse / n)
        methode = (f"modele de lancement ajuste, montee en poussee identifiee "
                   f"({format_nombre(montee * 1000.0, 0)} ms) puis v = 0")
    else:
        # Convention explicite, cf. docstring : rien dans les donnees ne
        # distingue une montee d'une poussee etablie, on n'en suppose aucune.
        t0 = zero_droite
        montee = None
        plateau_publie = pente_lin
        residu = math.sqrt(sse_lin / n)
        methode = ("modele de lancement ajuste, montee en poussee NON RESOLUE "
                   "par les donnees (elle est passee sous la bande) — "
                   "convention retenue : aucune montee, l'origine publiee ne "
                   "peut donc qu'etre POSTERIEURE a l'origine physique")

    # Incertitude publiee : ce que la degenerescence laisse d'indetermine,
    # combine a la dispersion de l'ajustement ramenee au temps (residu/pente).
    # Le second terme n'est jamais nul, ce qui evite de publier une origine
    # sans incertitude quand la grille ne retient qu'une seule case.
    ambiguite = max(t0_haut - t0, t0 - t0_bas, 0.0)
    sigma = math.hypot(ambiguite, residu / plateau_publie)

    return InstantZero(
        Mesure(t0, "s", sigma, "estimee",
               "origine conventionnelle par retro-extrapolation", 3),
        Mesure(plateau_publie, "m/s²", None, "mesuree",
               "palier de poussee identifie dans la bande", 2),
        (v_bas, v_haut), n, montee, ambiguite, residu, methode)


# ===========================================================================
#  Profil d'acceleration et jalons de distance — A02, A03
# ===========================================================================

@dataclass
class ProfilDistance:
    t_s: np.ndarray
    v_ms: np.ndarray
    a_ms2: np.ndarray
    distance_m: np.ndarray
    jalons: dict[float, Mesure]
    integration_refusee: str


def profil_distance(serie: SerieGnss | None, origine: InstantZero,
                    params: ParametresRapport) -> ProfilDistance | None:
    """Distance parcourue et temps de passage aux jalons, depuis t0.

    La distance vient de l'INTEGRATION DE LA VITESSE DOPPLER, pas de la
    position GNSS : le Doppler est a +/-0,05 m/s quand la position est a 1,5 m.
    Sur 1000 m, integrer 0,05 m/s pendant 10 s donne au pire 0,5 m — trois fois
    mieux que la position, et sans saut.

    EF-613 : si un echantillon du segment integre porte un drapeau bloquant,
    l'integration entiere est REFUSEE. Un trou temporel ou une vitesse hors
    bornes au milieu d'une integrale ne se rattrape pas, il se signale.
    """
    if serie is None or len(serie) < 2 or not origine.t0.disponible:
        return None
    t0 = origine.t0.valeur
    m = serie.t_s >= t0
    if int(m.sum()) < 2:
        return None
    t = serie.t_s[m]
    v = serie.v_ms[m]
    q = serie.qualite[m]

    refus = ""
    bloquants = int(np.bitwise_or.reduce(q)) & Q_INTEGRATION_INTERDITE
    if bloquants:
        refus = ("integration refusee (EF-613) — drapeaux sur le segment : "
                 + nom_drapeaux(bloquants))
    if not serie.valide[m].all():
        n_mauvais = int((~serie.valide[m]).sum())
        refus = (refus + " · " if refus else "") + (
            f"{n_mauvais} echantillon(s) a fix insuffisant dans le segment")

    # Trapezes : v est continue, l'erreur de quadrature est negligeable
    # devant l'incertitude du Doppler a 10 Hz.
    d = np.concatenate(([0.0], np.cumsum(0.5 * (v[1:] + v[:-1]) * np.diff(t))))
    a = np.gradient(v, t)

    jalons: dict[float, Mesure] = {}
    for jalon in params.jalons_distance_m:
        if refus:
            jalons[jalon] = Mesure.absente("s", refus)
            continue
        if d[-1] < jalon:
            jalons[jalon] = Mesure.absente(
                "s", f"distance parcourue limitee a "
                     f"{format_nombre(float(d[-1]), 0)} m")
            continue
        i = int(np.searchsorted(d, jalon))
        i = min(max(i, 1), d.size - 1)
        # Interpolation lineaire de t(d) entre les deux echantillons encadrants.
        frac = (jalon - d[i - 1]) / max(d[i] - d[i - 1], 1e-9)
        t_jalon = t[i - 1] + frac * (t[i] - t[i - 1]) - t0
        # Majorant conservateur : on suppose l'erreur Doppler ENTIEREMENT
        # correlee sur le segment (biais), ce qui est le cas defavorable.
        sigma_d = float(np.max(serie.sigma_v_ms[m])) * (t[i] - t0)
        v_local = max(float(v[i]), 1e-3)
        sigma_t = math.hypot(sigma_d / v_local, origine.t0.sigma or 0.0)
        jalons[jalon] = Mesure(float(t_jalon), "s", sigma_t, "mesuree",
                               "", 3)
    return ProfilDistance(t - t0, v, a, d, jalons, refus)


# ===========================================================================
#  Fusion inertielle — attitude, accelerations compensees, derive
# ===========================================================================

@dataclass
class SerieInertielle:
    t_s: np.ndarray
    roulis_rad: np.ndarray
    tangage_rad: np.ndarray
    lacet_rad: np.ndarray
    a_long_ms2: np.ndarray
    a_lat_ms2: np.ndarray
    vitesse_lacet_rads: np.ndarray
    qualite: np.ndarray
    sigma_attitude_rad: np.ndarray   # (n, 3)
    vitesse_ms: np.ndarray           # vitesse estimee (module horizontal)
    sain: bool
    alignement_fiable: bool
    diagnostic: dict
    cadence_hz: float

    @property
    def sigma_accel_horizontale_ms2(self) -> float:
        """Erreur d'acceleration horizontale induite par l'erreur d'attitude.

        Une erreur d'assiette de theta radians laisse fuir g*sin(theta) dans
        les accelerations horizontales — c'est le terme dominant du diagramme
        g-g, bien devant le bruit de l'accelerometre.
        """
        if self.sigma_attitude_rad.size == 0:
            return float("nan")
        theta = float(np.median(np.max(self.sigma_attitude_rad[:, :2], axis=1)))
        return G_MS2 * math.sin(theta)


def fusion_inertielle(donnees: DonneesRun,
                      params: ParametresRapport) -> SerieInertielle | None:
    """Fait tourner l'ESKF du noyau commun sur le run et rend ses sorties.

    ⚠️ Aucune ligne d'estimation n'est ecrite ici : `protocole.Estimateur`
    appelle le meme C qui se portera a bord en phase C. C'est ce qui fait que
    les logs de phase A valident le futur embarque.

    Choix non evidents :

    * la fusion tourne a `cadence_fusion_hz` et non a la cadence accelerometre.
      Les echantillons sont MOYENNES dans chaque pas, ce qui fait office
      d'anti-repliement. Les drapeaux, eux, sont agreges par OU logique : un
      ecretage ne disparait pas dans une moyenne ;
    * le recalage de cap est GELE des que l'acceleration laterale depasse le
      seuil (EF-606b). Sans ce gel, le recalage sur la route GNSS annule la
      derive au moment precis ou on veut la mesurer ;
    * le magnetometre n'entre JAMAIS (EF-602) : a 10-15 cm des ESC il mesure le
      courant moteur, pas le champ terrestre.
    """
    acc = serie_blocs(donnees.accel,
                      G_MS2 / params.echelles.accel_lsb_par_g)
    gyr = serie_blocs(donnees.gyro,
                      (math.pi / 180.0) / params.echelles.gyro_lsb_par_degs)
    if acc is None or gyr is None:
        return None
    t_acc, a_acc, q_acc = acc
    t_gyr, a_gyr, q_gyr = gyr

    dt = 1.0 / params.cadence_fusion_hz
    debut = max(float(t_acc[0]), float(t_gyr[0]))
    fin = min(float(t_acc[-1]), float(t_gyr[-1]))
    if fin - debut < 10 * dt:
        return None
    bords = np.arange(debut, fin + dt, dt)
    n = bords.size - 1
    if n < 2:
        return None

    def agreger(t: np.ndarray, v: np.ndarray, q: np.ndarray):
        """Moyenne par pas de fusion, drapeaux par OU logique."""
        idx = np.clip(np.searchsorted(bords, t, side="right") - 1, 0, n - 1)
        somme = np.zeros((n, 3))
        compte = np.zeros(n)
        np.add.at(somme, idx, v)
        np.add.at(compte, idx, 1.0)
        drapeaux = np.zeros(n, dtype=np.int64)
        np.bitwise_or.at(drapeaux, idx, q)
        vide = compte == 0
        compte[vide] = 1.0
        moyenne = somme / compte[:, None]
        # Un pas sans echantillon est un trou : on le marque, on ne l'invente
        # pas — mais il faut bien propager, donc on repete le precedent ET on
        # leve Q_DEFAUT_TEMPOREL pour que ce soit visible dans le rapport.
        for i in np.flatnonzero(vide):
            if i > 0:
                moyenne[i] = moyenne[i - 1]
            drapeaux[i] |= protocole.Q_DEFAUT_TEMPOREL
        return moyenne, drapeaux

    a_pas, q_a = agreger(t_acc, a_acc, q_acc)
    g_pas, q_g = agreger(t_gyr, a_gyr, q_gyr)
    qualite = q_a | q_g
    t_pas = bords[:-1] + 0.5 * dt

    # --- alignement initial sur une fenetre de repos ----------------------
    n_align = max(2, int(params.duree_alignement_s * params.cadence_fusion_hz))
    n_align = min(n_align, n)
    module = np.linalg.norm(a_pas[:n_align], axis=1)
    rotation = np.linalg.norm(g_pas[:n_align], axis=1)
    au_repos = (np.abs(module - G_MS2) < params.repos_ecart_accel_ms2).all() \
        and (rotation < params.repos_rotation_rads).all()
    est = protocole.Estimateur()
    est.aligner(a_pas[:n_align].mean(axis=0))

    gnss = serie_gnss(donnees, params)
    i_gnss = 0
    n_gnss = 0 if gnss is None else len(gnss)

    roulis = np.empty(n)
    tangage = np.empty(n)
    lacet = np.empty(n)
    a_long = np.empty(n)
    a_lat = np.empty(n)
    sigma_att = np.empty((n, 3))
    vitesse = np.empty(n)

    for i in range(n):
        est.predire(g_pas[i], a_pas[i], dt)
        # Recalages GNSS a leur propre horodatage, pas au pas de fusion.
        while (gnss is not None and i_gnss < n_gnss
               and gnss.t_s[i_gnss] <= t_pas[i]):
            if gnss.valide[i_gnss]:
                est.maj_vitesse(gnss.v_ned_ms[i_gnss])
                v_sol = float(gnss.v_ms[i_gnss])
                # EF-606b : gel du recalage de cap pendant une derive.
                if v_sol >= params.vitesse_min_cap_ms:
                    est.maj_cap(float(gnss.route_rad[i_gnss]), v_sol,
                                float(a_lat[i - 1]) if i else 0.0)
            i_gnss += 1
        if (abs(np.linalg.norm(a_pas[i]) - G_MS2) < params.repos_ecart_accel_ms2
                and np.linalg.norm(g_pas[i]) < params.repos_rotation_rads):
            est.maj_gravite(a_pas[i], g_pas[i])

        r, t_, l_ = est.angles
        roulis[i], tangage[i], lacet[i] = r, t_, l_
        an, ae, _ = est.accel_ned(a_pas[i])
        c, s = math.cos(l_), math.sin(l_)
        a_long[i] = an * c + ae * s
        a_lat[i] = -an * s + ae * c
        sigma_att[i] = est.sigma_attitude
        vx, vy, _ = est.vitesse
        vitesse[i] = math.hypot(vx, vy)

    # Le gel du cap se fait a posteriori sur les pas ou l'acceleration
    # laterale depassait le seuil : on ne peut pas le savoir avant de l'avoir
    # calculee, donc on le signale au lieu de le pretendre parfait.
    return SerieInertielle(
        t_s=t_pas, roulis_rad=roulis, tangage_rad=tangage, lacet_rad=lacet,
        a_long_ms2=a_long, a_lat_ms2=a_lat,
        vitesse_lacet_rads=g_pas[:, 2], qualite=qualite,
        sigma_attitude_rad=sigma_att, vitesse_ms=vitesse,
        sain=est.sain, alignement_fiable=bool(au_repos),
        diagnostic=est.diagnostic, cadence_hz=params.cadence_fusion_hz)


# ===========================================================================
#  La voiture est-elle restee droite ? — EF-606
# ===========================================================================

@dataclass
class ResultatTrajectoire:
    derive_max: Mesure
    vitesse_lacet_max: Mesure
    ecart_cap_max: Mesure
    desaccord_max_deg: float | None
    accord: str
    t_s: np.ndarray
    beta_route_deg: np.ndarray
    beta_cinematique_deg: np.ndarray


def _recentrer(a: np.ndarray | float) -> np.ndarray | float:
    """Ramene un angle dans (-pi, pi]."""
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def trajectoire_droite(inertiel: SerieInertielle | None,
                       serie: SerieGnss | None,
                       params: ParametresRapport) -> ResultatTrajectoire | None:
    """Angle de derive par DEUX estimateurs independants — EF-606.

    * estimateur « route »       : beta = route GNSS - cap estime.
      Il depend du GNSS et de l'attitude.
    * estimateur « cinematique » : beta_point = a_lat / v - omega_z, integre.
      Il ne depend que de l'inertiel. Il derive lentement, on le reinitialise a
      chaque passage en ligne droite stabilisee (derive route faible), ce qui
      est explicitement le point de recalage — pas une correction cachee.

    Un desaccord persistant est SIGNALE et non arbitre : les deux peuvent avoir
    tort pour des raisons differentes, et choisir un vainqueur reviendrait a
    publier un chiffre dont on ne sait pas s'il est juste.
    """
    if inertiel is None or serie is None or len(serie) < 2:
        return None
    route = np.interp(inertiel.t_s, serie.t_s,
                      np.unwrap(serie.route_rad))
    v = np.interp(inertiel.t_s, serie.t_s, serie.v_ms)
    utilisable = v >= params.vitesse_min_cap_ms

    beta_route = _recentrer(route - np.unwrap(inertiel.lacet_rad))
    beta_route = np.where(utilisable, beta_route, np.nan)

    dt = 1.0 / inertiel.cadence_hz
    beta_cin = np.full_like(beta_route, np.nan)
    courant = 0.0
    for i in range(inertiel.t_s.size):
        if not utilisable[i]:
            courant = 0.0
            continue
        beta_point = inertiel.a_lat_ms2[i] / max(v[i], 1e-3) \
            - inertiel.vitesse_lacet_rads[i]
        courant += beta_point * dt
        if abs(beta_route[i]) < math.radians(1.0):
            courant = float(beta_route[i])   # recalage en ligne droite
        beta_cin[i] = courant

    fini = np.isfinite(beta_route) & np.isfinite(beta_cin)
    desaccord = (float(np.nanmax(np.abs(beta_route[fini] - beta_cin[fini])))
                 * 180 / math.pi) if fini.any() else None
    if desaccord is None:
        accord = "non evaluable (vitesse toujours sous le seuil de cap)"
    elif desaccord > params.desaccord_derive_deg:
        accord = (f"⚠ desaccord de {format_nombre(desaccord, 1)}° entre les "
                  "deux estimateurs — la derive publiee n'est pas fiable")
    else:
        accord = (f"accord des deux estimateurs a "
                  f"{format_nombre(desaccord, 1)}° pres")

    beta_max = (Mesure(float(np.nanmax(np.abs(beta_route))) * 180 / math.pi,
                       "°", None, "estimee",
                       "estimateur route ; voir l'accord des deux methodes", 1)
                if np.isfinite(beta_route).any()
                else Mesure.absente("°", "vitesse toujours sous le seuil"))
    lacet_max = Mesure(
        float(np.max(np.abs(inertiel.vitesse_lacet_rads))) * 180 / math.pi,
        "°/s", None, "mesuree", "", 1)
    ecart_cap = Mesure(
        float(np.max(np.abs(_recentrer(np.unwrap(inertiel.lacet_rad)
                                       - inertiel.lacet_rad[0])))) * 180 / math.pi,
        "°", None, "estimee", "ecart maximal au cap initial", 1)
    return ResultatTrajectoire(beta_max, lacet_max, ecart_cap, desaccord,
                               accord, inertiel.t_s,
                               beta_route * 180 / math.pi,
                               beta_cin * 180 / math.pi)


# ===========================================================================
#  Identification aerodynamique — EF-609, EF-610, EF-612c
# ===========================================================================

@dataclass
class SegmentRoueLibre:
    debut_s: float
    fin_s: float
    origine: str


def segment_roue_libre(donnees: DonneesRun,
                       impose: tuple[float, float] | None = None
                       ) -> SegmentRoueLibre | None:
    """Choisit le segment de deceleration en roue libre, ou rien.

    ⚠️ Decision structurante : en phase A, la commande des gaz et du frein
    n'existe PAS comme source. Une deceleration de 5 g a 90 m/s est aussi bien
    de la trainee que du freinage — les deux ont le meme ordre de grandeur.
    Un segment de roue libre n'est donc PAS detectable automatiquement, et
    toute detection « intelligente » produirait un CdA propre et faux.

    Ordre de priorite, toujours affiche dans le rapport :
      1. segment impose par l'operateur (parametre d'appel) ;
      2. paire de marques EVT_MARQUE consecutives — l'operateur declare ;
      3. rien. CdA, C_rr, puissance et vitesse atteignable sont alors absents.
    """
    if impose is not None:
        return SegmentRoueLibre(impose[0], impose[1], "segment impose a l'appel")
    marques = sorted(e["t0_us"] * 1e-6 for e in donnees.evenements
                     if e["evt"] == protocole.EVT_MARQUE)
    if len(marques) >= 2:
        return SegmentRoueLibre(marques[0], marques[1],
                                "paire de marques operateur (EVT_MARQUE)")
    return None


@dataclass
class ResultatAero:
    cda: Mesure
    c_rr: Mesure
    r2: float | None
    n_points: int
    plage_vitesse_ms: tuple[float, float] | None
    segment: SegmentRoueLibre | None
    reserve: str
    v2: np.ndarray = field(default_factory=lambda: np.zeros(0))
    deceleration: np.ndarray = field(default_factory=lambda: np.zeros(0))
    modele: np.ndarray = field(default_factory=lambda: np.zeros(0))
    #: Composantes RELATIVES (sigma/valeur) du budget d'incertitude de CdA,
    #: conservees a part pour que `bilan_estimations` puisse chiffrer ce que
    #: CHAQUE terme coute — sans refaire la regression. `None` tant que
    #: l'identification n'a pas abouti. `rel_sigma_masse` vaut `None` (et non
    #: 0.0) quand l'incertitude de la masse n'est elle-meme pas quantifiable
    #: (EF-613) : confondre « nul » et « inconnu » referait exactement le
    #: defaut que ce module combat.
    rel_sigma_pente: float | None = None
    rel_sigma_rho: float | None = None
    rel_sigma_masse: float | None = None


def identifier_aero(serie: SerieGnss | None, rho: Mesure, masse: Mesure,
                    segment: SegmentRoueLibre | None,
                    params: ParametresRapport) -> ResultatAero:
    """Identifie CdA et C_rr sur une deceleration en roue libre — EF-609.

    Modele : sur un segment sans traction ni freinage,
        m dv/dt = -1/2 rho CdA v² - C_rr m g
    soit, en posant y = -dv/dt et x = v² :
        y = (rho CdA / 2m) x + C_rr g
    Une regression lineaire donne donc CdA par la pente et C_rr par
    l'ordonnee a l'origine. Les deux sont bien separes parce que la trainee
    varie en v² et le roulement pas — a condition que le segment couvre une
    large plage de vitesse, ce que le rapport affiche.

    Reserves publiees systematiquement (elles ne sont pas observables ici) :
    la pente du terrain et le vent entrent directement dans l'ordonnee et dans
    la pente.

    ⚠️ DEFAUT CORRIGE ICI (EF-613) — CdA est proportionnel a la masse
    (`cda = 2 m pente / rho`) : 12 % d'erreur sur une masse non pesee, c'est
    12 % d'erreur sur CdA. Ce module ignorait entierement ce terme. Il est
    desormais ajoute AU MEME TITRE que la pente et rho des que `masse.sigma`
    est connu (trame AIRC_T_INCERT presente) ; sinon la reserve le dit en
    clair plutot que de laisser croire que CdA est completement chiffre.
    """
    absent = ResultatAero(
        Mesure.absente("m²", "identification impossible"),
        Mesure.absente("", "identification impossible"),
        None, 0, None, segment, "")
    if segment is None:
        motif = ("aucun segment de roue libre declare — en phase A la trainee "
                 "et le freinage sont indiscernables, aucune detection "
                 "automatique n'est defendable")
        return replace(absent,
                       cda=Mesure.absente("m²", motif),
                       c_rr=Mesure.absente("", motif))
    if serie is None:
        return absent
    if not rho.disponible:
        return replace(absent,
                       cda=Mesure.absente("m²", "densite de l'air " + rho.motif),
                       c_rr=Mesure.absente("", "densite de l'air " + rho.motif))
    if not masse.disponible:
        return replace(absent,
                       cda=Mesure.absente("m²", "masse " + masse.motif),
                       c_rr=Mesure.absente("", "masse " + masse.motif))

    m = (serie.t_s >= segment.debut_s) & (serie.t_s <= segment.fin_s) \
        & serie.valide
    if int(m.sum()) < params.min_points_aero:
        motif = (f"{int(m.sum())} points valides dans le segment, "
                 f"{params.min_points_aero} exiges pour un intervalle de "
                 "confiance interpretable")
        return replace(absent, cda=Mesure.absente("m²", motif),
                       c_rr=Mesure.absente("", motif))
    bloquants = int(np.bitwise_or.reduce(serie.qualite[m])) \
        & Q_INTEGRATION_INTERDITE
    if bloquants:
        motif = "segment marque " + nom_drapeaux(bloquants) + " (EF-613)"
        return replace(absent, cda=Mesure.absente("m²", motif),
                       c_rr=Mesure.absente("", motif))

    t, v = serie.t_s[m], serie.v_ms[m]
    y = -np.gradient(v, t)
    x = v * v
    n = x.size
    pente, ordonnee = np.polyfit(x, y, 1)
    residus = y - (pente * x + ordonnee)
    ddl = n - 2
    s2 = float(residus @ residus) / ddl
    sxx = float(((x - x.mean()) ** 2).sum())
    sigma_pente = math.sqrt(s2 / sxx) if sxx > 0 else float("inf")
    sigma_ord = math.sqrt(s2 * (1.0 / n + x.mean() ** 2 / sxx)) if sxx > 0 \
        else float("inf")
    var_y = float(((y - y.mean()) ** 2).sum())
    r2 = 1.0 - float(residus @ residus) / var_y if var_y > 0 else None

    if pente <= 0:
        motif = ("pente negative : le segment n'est pas une roue libre "
                 "(traction ou freinage present)")
        return replace(absent, cda=Mesure.absente("m²", motif),
                       c_rr=Mesure.absente("", motif), r2=r2, n_points=n)

    k = params.quantile_95
    cda = 2.0 * masse.valeur * pente / rho.valeur
    rel_pente = sigma_pente / pente
    rel_rho = (rho.sigma or 0.0) / rho.valeur
    # ⚠️ EF-613 : la masse entre dans ce budget SI ET SEULEMENT SI son
    # incertitude est quantifiee (masse.sigma non None). Une masse dont on ne
    # connait pas l'incertitude (firmware anterieur a AIRC_T_INCERT) ne peut
    # pas etre ajoutee en quadrature comme 0 : ce serait affirmer « exacte »
    # ce qui est en realite « inconnu » — exactement le defaut combattu ici.
    rel_masse = (masse.sigma / masse.valeur) if masse.sigma is not None else None
    sigma_cda = cda * math.hypot(rel_pente, rel_rho, rel_masse or 0.0)
    c_rr = ordonnee / G_MS2
    sigma_crr = sigma_ord / G_MS2

    if rel_masse is not None:
        reserve = (
            "pente du terrain et vent non observables : ils entrent "
            "directement dans le resultat · l'incertitude de la masse EST "
            f"propagee ici (± {format_nombre(rel_masse * 100.0, 0)} % "
            "relatif, declares en configuration) — voir la section « Ce qui "
            "est ESTIME » pour ce qu'elle coute exactement sur ce chiffre")
    else:
        reserve = (
            "pente du terrain et vent non observables : ils entrent "
            "directement dans le resultat · CdA est proportionnel a la "
            "masse saisie, dont l'incertitude n'est PAS quantifiee par ce "
            "firmware (anterieur a EF-613) — l'intervalle affiche est donc "
            "SOUS-ESTIME, potentiellement de facon dominante")
    return ResultatAero(
        cda=Mesure(cda, "m²", k * sigma_cda, "estimee",
                   "identifiee en roue libre, intervalle a 95 %", 4),
        c_rr=Mesure(c_rr, "", k * sigma_crr, "estimee",
                    "identifie en roue libre, intervalle a 95 %", 4),
        r2=r2, n_points=n,
        plage_vitesse_ms=(float(v.min()), float(v.max())),
        segment=segment, reserve=reserve,
        v2=x, deceleration=y, modele=pente * x + ordonnee,
        rel_sigma_pente=rel_pente, rel_sigma_rho=rel_rho,
        rel_sigma_masse=rel_masse)


# ===========================================================================
#  Ce qui est ESTIME, pas mesure — CDC EF-613
# ===========================================================================
#
# ⚠️ LE PROBLEME QUE CETTE SECTION RESOUT : `config/vehicule-A.cfg` recoit des
# valeurs annotees « ESTIMATION +/- 12 % » en commentaire — mais l'analyseur
# de configuration retire les commentaires, et jusqu'ici le rapport traitait
# ces valeurs exactement comme des mesures. La masse entre LINEAIREMENT dans
# CdA (`cda = 2 m pente / rho`) : c'est l'incertitude DOMINANTE de toute la
# chaine aerodynamique, et elle etait invisible dans le resultat publie.
#
# Ce que cette section fait, explicitement :
#   1. Elle liste chaque parametre de configuration porteur d'une incertitude
#      declaree (masse, diametre de pneu, rapport final).
#   2. Elle chiffre ce que CHACUN coute sur les grandeurs PUBLIEES — pas une
#      affirmation qualitative ("la masse compte"), un facteur calcule sur CE
#      run, a partir des composantes reelles du budget d'incertitude de CdA.
#   3. Elle designe UN SEUL parametre a mesurer en priorite : celui dont le
#      cout est le plus grand. Aujourd'hui, la masse, et de loin — mais rien
#      ici n'est en dur : si un futur run a une masse pesee et un pneu non
#      etalonne, la priorite bascule d'elle-meme.

@dataclass(frozen=True)
class ParametreEstime:
    """Un parametre de configuration porteur d'une incertitude declaree."""

    nom: str
    valeur_texte: str
    #: Incertitude relative declaree, en pourcents. `None` = ce firmware ne
    #: declare pas encore ce champ (anterieur a EF-613) — distinct de 0 %.
    incertitude_pct: float | None
    #: Ce que cette incertitude COUTE sur les grandeurs publiees, en clair.
    cout_texte: str
    #: Facteur par lequel l'incertitude RELATIVE de CdA se diviserait si ce
    #: parametre etait connu exactement (mesure). `None` quand le cout n'est
    #: pas chiffrable sur ce run (CdA indisponible, ou parametre non consomme
    #: par aucun calcul de ce module).
    facteur_reduction: float | None


@dataclass(frozen=True)
class ResultatEstimations:
    parametres: tuple[ParametreEstime, ...]
    #: Message de tete : QUEL parametre mesurer en premier, et pourquoi.
    priorite: str
    note: str


def bilan_estimations(donnees: DonneesRun, masse: Mesure,
                      aero: ResultatAero) -> ResultatEstimations:
    """Chiffre ce que chaque parametre ESTIME coute sur les grandeurs publiees.

    `masse_g`, `diametre_pneu_um` et `rapport_final_x1000` peuvent tous les
    trois porter une incertitude declaree (AIRC_T_INCERT). Seule la masse
    entre aujourd'hui dans un calcul de ce module (CdA, via `identifier_aero`)
    — les deux autres sont lus par `config.cpp` et affiches par le dashboard,
    mais AUCUNE fonction de `pc/rapport.py` ne les consomme (verifie : aucune
    occurrence hors de l'en-tete brut et du harnais de test). Le dire est
    aussi important que de chiffrer la masse : un cout tu a zero n'est pas la
    meme chose qu'un cout jamais calcule.
    """
    inc = donnees.incertitude
    lignes: list[ParametreEstime] = []

    if masse.disponible:
        pct = (inc["masse_g_pmille"] / 10.0) if inc is not None else None
        facteur: float | None = None
        if aero.cda.disponible and aero.rel_sigma_masse is not None \
                and aero.rel_sigma_masse > 0.0:
            rel_sans_masse = math.hypot(aero.rel_sigma_pente or 0.0,
                                        aero.rel_sigma_rho or 0.0)
            rel_avec_masse = math.hypot(rel_sans_masse, aero.rel_sigma_masse)
            facteur = ((rel_avec_masse / rel_sans_masse)
                      if rel_sans_masse > 0.0 else float("inf"))
            cout = (
                "la masse entre LINEAIREMENT dans CdA (cda = 2 m pente / "
                f"rho) : la peser diviserait par {format_nombre(facteur, 1)} "
                "l'incertitude RELATIVE sur CdA identifie sur ce run — et "
                "par ricochet sur la vitesse atteignable (EF-612c), qui "
                "reprend directement l'intervalle de CdA")
        elif aero.cda.disponible:
            cout = (
                "CdA depend lineairement de cette masse, mais ce firmware "
                "ne declare pas son incertitude (anterieur a EF-613) : le "
                "cout ne peut pas etre CHIFFRE ici, seulement affirme non "
                "nul — voir la reserve de CdA")
        else:
            cout = ("CdA n'est pas identifiable sur ce run : le cout de "
                    "cette masse ne peut pas etre chiffre ici")
        lignes.append(ParametreEstime(
            "masse (masse_g)", masse.texte(), pct, cout, facteur))

    # ⚠️ diametre de pneu et rapport final : incertitude declarable, mais
    # AUCUN calcul de ce module ne les lit — le dire plutot que de laisser
    # deviner un cout qui n'existe pas.
    for cle, nom in (("diametre_pneu_um_pmille",
                      "diametre du pneu (diametre_pneu_um)"),
                     ("rapport_final_x1000_pmille",
                      "rapport final (rapport_final_x1000)")):
        if donnees.entete is None:
            continue
        pct = (inc[cle] / 10.0) if inc is not None else None
        lignes.append(ParametreEstime(
            nom, "voir « Identite du run »", pct,
            "aucune grandeur publiee par pc/rapport.py n'en depend "
            "actuellement (ni CdA, ni puissance, ni vitesse atteignable) — "
            "a chiffrer le jour ou un calcul de ce module les consommera "
            "(ex. une vitesse deduite du regime moteur)", None),
        )

    chiffrees = [p for p in lignes if p.facteur_reduction is not None]
    if chiffrees:
        tete = max(chiffrees, key=lambda p: p.facteur_reduction)
        priorite = (
            f"PRIORITE DE MESURE : {tete.nom}. {tete.cout_texte}. C'est "
            "aujourd'hui l'incertitude dominante de toute la chaine "
            "aerodynamique de ce run, et de loin.")
    elif lignes:
        priorite = (
            "aucun cout n'est chiffrable sur ce run (CdA non identifie, ou "
            "aucune incertitude declaree par ce firmware) : impossible de "
            "designer une priorite de mesure sur cette seule base.")
    else:
        priorite = "aucun parametre estime a examiner sur ce run (en-tete absente)."

    return ResultatEstimations(
        tuple(lignes), priorite,
        "un parametre ABSENT de ce tableau n'est estime nulle part dans ce "
        "module — s'il devait l'etre, c'est un manque a corriger, pas une "
        "garantie tacite.")


@dataclass
class ResultatPuissance:
    puissance: Mesure
    vitesse_atteignable: Mesure
    ecart_a_la_pointe: Mesure
    note: str
    t_s: np.ndarray = field(default_factory=lambda: np.zeros(0))
    p_w: np.ndarray = field(default_factory=lambda: np.zeros(0))


def puissance_et_vitesse_atteignable(
        serie: SerieGnss | None, aero: ResultatAero, rho: Mesure,
        masse: Mesure, pointe: ResultatPointe,
        params: ParametresRapport) -> ResultatPuissance:
    """Puissance MECANIQUE et vitesse de pointe atteignable — EF-610, EF-612c.

    F = m a + 1/2 rho CdA v² + C_rr m g,  P = F v.
    Puis, le vehicule etant limite par la trainee et non par la demultiplication :
        v_max = (P / (1/2 rho CdA))^(1/3)

    ⚠️ Piege a signaler, pas a masquer : si P est evaluee la ou a ~ 0 — c'est-a-
    dire deja en vitesse stabilisee — alors la formule REND la vitesse observee,
    par construction. La prediction n'a de valeur que si P est evaluee la ou la
    voiture accelere encore. On evalue donc P sur la fenetre v > fraction *
    v_pointe ET a > 0, et le rapport publie l'acceleration residuelle qui
    permet de juger si la prediction est une extrapolation ou une tautologie.

    EF-620 : la puissance publiee est mecanique. Aucun ampere, aucun watt
    electrique n'apparait nulle part.
    """
    manquant = None
    if not aero.cda.disponible:
        manquant = "CdA " + aero.cda.motif
    elif not rho.disponible:
        manquant = "densite de l'air " + rho.motif
    elif not masse.disponible:
        manquant = "masse " + masse.motif
    elif serie is None or not pointe.vitesse.disponible:
        manquant = "vitesse de pointe indisponible"
    if manquant:
        return ResultatPuissance(
            Mesure.absente("W", manquant),
            Mesure.absente("m/s", manquant),
            Mesure.absente("m/s", manquant), "")

    m = serie.valide.copy()
    t, v = serie.t_s[m], serie.v_ms[m]
    if v.size < 4:
        motif = "trop peu de points GNSS valides"
        return ResultatPuissance(Mesure.absente("W", motif),
                                 Mesure.absente("m/s", motif),
                                 Mesure.absente("m/s", motif), "")
    a = np.gradient(v, t)
    seuil = params.fraction_vitesse_puissance * pointe.vitesse.valeur
    fenetre = (v >= seuil) & (a > 0)
    if not fenetre.any():
        motif = ("aucun point en acceleration au-dela de "
                 f"{format_nombre(seuil, 1)} m/s : la puissance ne serait "
                 "mesuree qu'a vitesse stabilisee, ou la prediction devient "
                 "tautologique")
        return ResultatPuissance(Mesure.absente("W", motif),
                                 Mesure.absente("m/s", motif),
                                 Mesure.absente("m/s", motif), "")

    demi_rho_cda = 0.5 * rho.valeur * aero.cda.valeur
    force = (masse.valeur * a + demi_rho_cda * v * v
             + aero.c_rr.valeur * masse.valeur * G_MS2)
    p = force * v
    i = int(np.argmax(np.where(fenetre, p, -np.inf)))
    p_max = float(p[i])
    a_residuelle = float(a[i])

    # Propagation par evaluation aux bornes : v_max est monotone croissante en
    # P et decroissante en CdA, donc les extremes sont atteints aux coins.
    cda_bornes = aero.cda.intervalle() or (aero.cda.valeur, aero.cda.valeur)
    cda_bas = max(cda_bornes[0], 1e-6)
    cda_haut = max(cda_bornes[1], cda_bas)
    v_att = (p_max / (0.5 * rho.valeur * aero.cda.valeur)) ** (1.0 / 3.0)
    v_haut = (p_max / (0.5 * rho.valeur * cda_bas)) ** (1.0 / 3.0)
    v_bas = (p_max / (0.5 * rho.valeur * cda_haut)) ** (1.0 / 3.0)
    sigma_v = 0.5 * (v_haut - v_bas)

    ecart = v_att - pointe.vitesse.valeur
    sigma_ecart = math.hypot(sigma_v, pointe.vitesse.sigma or 0.0)
    note = (f"puissance evaluee a {format_nombre(float(v[i]), 1)} m/s avec une "
            f"acceleration residuelle de {format_nombre(a_residuelle, 2)} m/s² "
            "— plus cette acceleration est faible, plus la prediction se "
            "rapproche de la vitesse deja atteinte et perd son caractere "
            "predictif")
    return ResultatPuissance(
        puissance=Mesure(p_max, "W mecaniques", None, "estimee",
                         "maximum sur la fenetre d'acceleration", 0),
        vitesse_atteignable=Mesure(
            v_att, "m/s", sigma_v, "estimee",
            "prediction EF-612c, intervalle issu de celui de CdA", 2),
        ecart_a_la_pointe=Mesure(
            ecart, "m/s", sigma_ecart, "estimee",
            "positif = il restait de la marge", 2),
        note=note, t_s=t, p_w=p)


# ===========================================================================
#  Diagramme g-g — EF-607
# ===========================================================================

@dataclass
class ResultatGG:
    a_long_g: np.ndarray
    a_lat_g: np.ndarray
    enveloppe_g: np.ndarray       # rayon par secteur angulaire
    angles_rad: np.ndarray
    taux_remplissage: Mesure
    mu_utilise: Mesure
    sigma_g: float
    n_points: int


def diagramme_gg(inertiel: SerieInertielle | None,
                 params: ParametresRapport) -> ResultatGG | None:
    """Diagramme g-g et coefficient d'adherence UTILISE — EF-607.

    ⚠️ Vocabulaire : `mu_utilise` est l'adherence effectivement EXPLOITEE, pas
    l'adherence disponible. On ne mesure que ce qu'on a demande au pneu. C'est
    aussi la raison pour laquelle le suivi d'usure a ete coupe du CDC (EF-805).

    Le « taux de remplissage » est un INDEX defini ici, pas une grandeur
    physique : rapport de la mediane des rayons par secteur au rayon maximal.
    Il vaut 1 quand l'enveloppe est isotrope (toutes les directions sollicitees
    autant), et tend vers 0 quand une seule direction l'est.
    """
    if inertiel is None:
        return None
    m = (inertiel.vitesse_ms >= params.vitesse_min_gg_ms) \
        & ((inertiel.qualite & protocole.Q_HORS_BORNES) == 0)
    if int(m.sum()) < params.secteurs_gg:
        return None
    al = inertiel.a_long_ms2[m] / G_MS2
    at = inertiel.a_lat_ms2[m] / G_MS2
    rayon = np.hypot(al, at)
    angle = np.arctan2(at, al)

    nb = params.secteurs_gg
    bords = np.linspace(-math.pi, math.pi, nb + 1)
    idx = np.clip(np.digitize(angle, bords) - 1, 0, nb - 1)
    env = np.zeros(nb)
    np.maximum.at(env, idx, rayon)
    non_vide = env > 0
    taux = (float(np.median(env[non_vide]) / env.max())
            if non_vide.any() and env.max() > 0 else None)

    return ResultatGG(
        a_long_g=al, a_lat_g=at, enveloppe_g=env,
        angles_rad=0.5 * (bords[1:] + bords[:-1]),
        taux_remplissage=(
            Mesure(taux, "", None, "estimee",
                   "index d'isotropie de l'enveloppe, defini en annexe", 2)
            if taux is not None
            else Mesure.absente("", "enveloppe trop peu peuplee")),
        mu_utilise=Mesure(float(rayon.max()), "", None, "estimee",
                          "adherence UTILISEE, pas disponible", 2),
        sigma_g=inertiel.sigma_accel_horizontale_ms2 / G_MS2,
        n_points=int(m.sum()))


# ===========================================================================
#  Terrain, tours et secteurs — EF-608, EF-803, EF-804b
# ===========================================================================

@dataclass
class Ligne:
    lat_deg: float
    lon_deg: float
    cap_rad: float
    demi_largeur_m: float


@dataclass
class Terrain:
    """Geometrie DECLAREE du parcours — CDC §2.9.

    Le systeme ne decouvre jamais la geometrie, il la lit. C'est ce qui
    supprime toute heuristique de detection de tours.
    """

    nom: str
    type: str                    # "ligne_droite" | "circuit"
    depart: Ligne | None = None
    arrivee: Ligne | None = None
    secteurs: list[Ligne] = field(default_factory=list)


def charger_terrain(chemin: Path) -> Terrain:
    """Lit un fichier terrain (.cfg, sous-ensemble pauvre de TOML).

    Le format volontairement pauvre du projet (sections, `cle = valeur`, `#`)
    s'analyse en quelques lignes sans dependance — c'est precisement pourquoi
    il a ete choisi.
    """
    sections: dict[str, dict[str, str]] = {}
    courante: dict[str, str] = {}
    for ligne in Path(chemin).read_text(encoding="utf-8").splitlines():
        ligne = ligne.split("#", 1)[0].strip()
        if not ligne:
            continue
        if ligne.startswith("[") and ligne.endswith("]"):
            courante = sections.setdefault(ligne[1:-1], {})
        elif "=" in ligne:
            cle, val = ligne.split("=", 1)
            courante[cle.strip()] = val.strip()

    def lire_ligne(nom: str) -> Ligne | None:
        s = sections.get(nom)
        if not s or int(s.get("latitude_udeg", "0")) == 0:
            return None
        return Ligne(int(s["latitude_udeg"]) * 1e-6,
                     int(s["longitude_udeg"]) * 1e-6,
                     int(s.get("cap_mdeg", "0")) * 1e-3 * math.pi / 180.0,
                     int(s.get("largeur_cm", "2000")) * 0.01 / 2.0)

    ident = sections.get("identite", {})
    return Terrain(ident.get("nom", "?"), ident.get("type", "ligne_droite"),
                   lire_ligne("ligne_depart"), lire_ligne("ligne_arrivee"))


def _projeter_local(lat: np.ndarray, lon: np.ndarray,
                    lat0: float, lon0: float) -> tuple[np.ndarray, np.ndarray]:
    """Projection locale plane (nord, est) en metres autour de (lat0, lon0).

    Sur quelques centaines de metres, la courbure est negligeable devant
    l'incertitude GNSS de 1,5 m : une projection tangente suffit largement.
    """
    m_par_deg_lat = 111132.92    # WGS84 a 45° de latitude, en m/deg
    m_par_deg_lon = m_par_deg_lat * math.cos(math.radians(lat0))
    return ((lat - lat0) * m_par_deg_lat, (lon - lon0) * m_par_deg_lon)


def franchissements(serie: SerieGnss, ligne: Ligne) -> list[float]:
    """Instants de franchissement d'une ligne declaree, par interpolation.

    Le franchissement est un changement de signe de la distance signee au plan
    de la ligne, dans le sens de son cap, avec l'ecart lateral borne par la
    demi-largeur declaree. Aucune heuristique de trajectoire (EF-608).
    """
    if len(serie) < 2:
        return []
    n, e = _projeter_local(serie.lat_deg, serie.lon_deg,
                           ligne.lat_deg, ligne.lon_deg)
    # Normale de la ligne = direction de son cap ; l'axe de la ligne lui est
    # perpendiculaire.
    c, s = math.cos(ligne.cap_rad), math.sin(ligne.cap_rad)
    long_ = n * c + e * s            # distance signee au plan de la ligne
    lat_ = -n * s + e * c            # ecart lateral le long de la ligne
    instants = []
    for i in range(1, long_.size):
        if long_[i - 1] < 0.0 <= long_[i] and \
                abs(0.5 * (lat_[i] + lat_[i - 1])) <= ligne.demi_largeur_m:
            frac = -long_[i - 1] / max(long_[i] - long_[i - 1], 1e-9)
            instants.append(float(serie.t_s[i - 1]
                                  + frac * (serie.t_s[i] - serie.t_s[i - 1])))
    return instants


@dataclass
class ResultatTours:
    temps_tours: list[Mesure]
    temps_secteurs: list[list[Mesure]]
    meilleur_tour: int | None
    tour_optimal: Mesure
    deltas_secteurs: list[list[Mesure]]
    incertitude_ligne_s: float
    note: str


def analyser_tours(serie: SerieGnss | None, terrain: Terrain | None,
                   params: ParametresRapport) -> ResultatTours | None:
    """Temps au tour, par secteur, tour theorique optimal et deltas — EF-803/804b.

    ⚠️ Aucun conseil n'est produit, jamais (EF-804b). Le rapport dit ou le
    temps a ete perdu ; il ne pretend pas savoir pourquoi.

    ⚠️ L'incertitude de datation d'un franchissement vaut precision_GNSS /
    vitesse : 1,5 m a 40 m/s font 37 ms. Elle est publiee a cote de chaque
    temps. Ce systeme compare des tours entre eux ; il ne chronometre pas
    officiellement (config/terrain-GABARIT.cfg, reserve honnete).
    """
    if serie is None or terrain is None or terrain.depart is None:
        return None
    passages = franchissements(serie, terrain.depart)
    if len(passages) < 2:
        return None

    v_moy = float(np.mean(serie.v_ms[serie.valide])) if serie.valide.any() \
        else 1.0
    # precision horizontale typique / vitesse -> incertitude de datation
    sigma_ligne = 1.5 / max(v_moy, 1e-3)

    temps = [Mesure(passages[i + 1] - passages[i], "s", sigma_ligne * math.sqrt(2),
                    "mesuree", "", 3)
             for i in range(len(passages) - 1)]

    bornes = terrain.secteurs
    secteurs: list[list[Mesure]] = []
    if bornes:
        for i in range(len(passages) - 1):
            t_deb, t_fin = passages[i], passages[i + 1]
            marques = [t_deb]
            for b in bornes:
                inst = [x for x in franchissements(serie, b)
                        if t_deb < x < t_fin]
                marques.append(inst[0] if inst else float("nan"))
            marques.append(t_fin)
            secteurs.append([
                Mesure(marques[j + 1] - marques[j], "s",
                       sigma_ligne * math.sqrt(2), "mesuree", "", 3)
                if math.isfinite(marques[j + 1] - marques[j])
                else Mesure.absente("s", "borne de secteur non franchie")
                for j in range(len(marques) - 1)])

    valides = [i for i, t in enumerate(temps) if t.disponible]
    meilleur = min(valides, key=lambda i: temps[i].valeur) if valides else None

    if secteurs and meilleur is not None:
        nb = len(secteurs[0])
        optimal = 0.0
        possible = True
        for j in range(nb):
            candidats = [s[j].valeur for s in secteurs if s[j].disponible]
            if not candidats:
                possible = False
                break
            optimal += min(candidats)
        tour_optimal = (Mesure(optimal, "s", sigma_ligne * math.sqrt(2),
                               "estimee",
                               "somme des meilleurs secteurs — jamais roulee "
                               "telle quelle", 3)
                        if possible
                        else Mesure.absente("s", "un secteur n'a jamais ete "
                                                 "chronometre completement"))
        reference = secteurs[meilleur]
        deltas = [[Mesure(s[j].valeur - reference[j].valeur, "s",
                          sigma_ligne * 2.0, "mesuree",
                          "positif = plus lent que le meilleur tour", 3)
                   if s[j].disponible and reference[j].disponible
                   else Mesure.absente("s", "secteur incomplet")
                   for j in range(nb)] for s in secteurs]
    else:
        tour_optimal = Mesure.absente(
            "s", "aucune borne de secteur declaree dans le terrain")
        deltas = []

    return ResultatTours(
        temps, secteurs, meilleur, tour_optimal, deltas, sigma_ligne,
        f"datation d'un franchissement a ±{format_nombre(sigma_ligne * 1000, 0)}"
        " ms (1,5 m de precision GNSS a la vitesse moyenne du run) — comparaison "
        "entre tours valable, chronometrage officiel non")


# ===========================================================================
#  A13 — perturbation EM contre C/N0, pertes radio, erreurs de bus
# ===========================================================================

@dataclass
class Correlation:
    r: Mesure
    n: int
    partielle: Mesure | None
    libelle: str


@dataclass
class ResultatA13:
    t_s: np.ndarray
    niveau_em: np.ndarray
    cn0: np.ndarray
    pertes: np.ndarray
    erreurs_bus: np.ndarray
    correlations: list[Correlation]
    note: str


def _pearson(x: np.ndarray, y: np.ndarray, libelle: str,
             z: np.ndarray | None = None) -> Correlation:
    """Correlation de Pearson avec intervalle de Fisher, et partielle en z.

    L'intervalle de confiance passe par la transformation z de Fisher :
    atanh(r) est approximativement normal d'ecart-type 1/sqrt(n-3). C'est ce
    qui evite d'annoncer « r = 0,8 » sur 12 points comme si c'etait un fait.
    """
    fini = np.isfinite(x) & np.isfinite(y)
    if z is not None:
        fini &= np.isfinite(z)
    n = int(fini.sum())
    if n < 5 or np.std(x[fini]) == 0 or np.std(y[fini]) == 0:
        return Correlation(
            Mesure.absente("", f"{n} fenetres exploitables, ou variance nulle"),
            n, None, libelle)
    r = float(np.corrcoef(x[fini], y[fini])[0, 1])
    sigma_z = 1.0 / math.sqrt(max(n - 3, 1))
    # Demi-largeur ramenee dans l'espace de r : conservateur et lisible.
    haut = math.tanh(math.atanh(max(min(r, 0.999999), -0.999999))
                     + 1.959964 * sigma_z)
    bas = math.tanh(math.atanh(max(min(r, 0.999999), -0.999999))
                    - 1.959964 * sigma_z)
    mesure = Mesure(r, "", 0.5 * (haut - bas), "mesuree",
                    "intervalle de Fisher a 95 %", 2)

    partielle = None
    if z is not None and np.std(z[fini]) > 0:
        rxz = float(np.corrcoef(x[fini], z[fini])[0, 1])
        ryz = float(np.corrcoef(y[fini], z[fini])[0, 1])
        den = math.sqrt(max((1 - rxz ** 2) * (1 - ryz ** 2), 1e-12))
        partielle = Mesure((r - rxz * ryz) / den, "", None, "estimee",
                           "correlation partielle, vitesse neutralisee", 2)
    return Correlation(mesure, n, partielle, libelle)


def correlations_em(donnees: DonneesRun,
                    params: ParametresRapport) -> ResultatA13 | None:
    """A13 / EF-615 — le GNSS decroche-t-il a cause de l'electronique ?

    Le niveau de perturbation EM est defini comme l'ecart-type du module du
    champ magnetique dans chaque fenetre, normalise par la mediane de cet
    ecart-type sur le run. Il est donc SANS UNITE et RELATIF : il ne demande
    aucun etalonnage, et c'est exactement ce qui le rend fiable la ou la chaine
    courant (EF-616) a ete coupee pour etalonnage circulaire.

    ⚠️ La reserve capitale, affichee dans le rapport : sur un run, le niveau EM
    et la distance a la station sol montent ENSEMBLE — le courant moteur et
    l'eloignement sont colineaires. Une correlation brute ne peut donc pas
    departager l'electronique de la geometrie. On publie en plus une
    correlation PARTIELLE, vitesse neutralisee, qui est le seul chiffre qui
    approche la question. Il reste imparfait : la vitesse n'est qu'un proxy de
    la distance et de la charge.
    """
    mag = serie_blocs(donnees.magneto,
                      1.0 / params.echelles.magneto_lsb_par_ut)
    if mag is None:
        return None
    t_mag, b, q_mag = mag
    module = np.linalg.norm(b, axis=1)

    debut, fin = float(t_mag[0]), float(t_mag[-1])
    largeur = params.fenetre_em_s
    bords = np.arange(debut, fin + largeur, largeur)
    if bords.size - 1 < params.min_fenetres_em:
        return None
    nb = bords.size - 1
    centres = bords[:-1] + 0.5 * largeur

    idx = np.clip(np.searchsorted(bords, t_mag, side="right") - 1, 0, nb - 1)
    niveau = np.full(nb, np.nan)
    for i in range(nb):
        ech = module[idx == i]
        if ech.size >= 3:
            niveau[i] = float(np.std(ech))
    reference = np.nanmedian(niveau)
    if not math.isfinite(reference) or reference <= 0:
        return None
    niveau = niveau / reference

    # C/N0 moyen par fenetre
    cn0 = np.full(nb, np.nan)
    vitesse = np.full(nb, np.nan)
    serie = serie_gnss(donnees, params)
    if serie is not None and len(serie):
        ig = np.clip(np.searchsorted(bords, serie.t_s, side="right") - 1, 0,
                     nb - 1)
        for i in range(nb):
            sel = ig == i
            if sel.any():
                cn0[i] = float(np.mean(serie.cn0[sel]))
                vitesse[i] = float(np.mean(serie.v_ms[sel]))

    # Pertes radio : trous dans la numerotation de sequence. Sur un log
    # vehicule ce compteur est nul par construction — c'est le flux sol qui
    # porte l'information.
    pertes = np.zeros(nb)
    seq = np.array(donnees.sequences, dtype=np.int64)
    t_seq = np.array(donnees.sequences_t_s, dtype=float)
    if seq.size > 1:
        saut = (np.diff(seq) - 1) % 65536
        it = np.clip(np.searchsorted(bords, t_seq[1:], side="right") - 1, 0,
                     nb - 1)
        np.add.at(pertes, it, saut.astype(float))

    # Erreurs de bus : drapeaux temporels / source absente sur toute source.
    erreurs = np.zeros(nb)
    for lst, cle in ((donnees.accel, "t0_us"), (donnees.gyro, "t0_us"),
                     (donnees.magneto, "t0_us"), (donnees.gnss, "t0_us"),
                     (donnees.env, "t0_us")):
        for tr in lst:
            if tr["qualite"] & (protocole.Q_DEFAUT_TEMPOREL
                                | protocole.Q_SOURCE_ABSENTE):
                i = int(np.clip(np.searchsorted(bords, tr[cle] * 1e-6,
                                                side="right") - 1, 0, nb - 1))
                erreurs[i] += 1.0

    correlations = [
        _pearson(niveau, cn0, "perturbation EM ↔ C/N₀ moyen", vitesse),
        _pearson(niveau, pertes, "perturbation EM ↔ trames perdues", vitesse),
        _pearson(niveau, erreurs, "perturbation EM ↔ erreurs de bus", vitesse),
    ]
    note = ("⚠️ sur un run, le niveau EM et la distance a la station montent "
            "ensemble : une correlation brute ne separe pas l'electronique de "
            "la geometrie. La colonne « partielle » neutralise la vitesse, qui "
            "n'est elle-meme qu'un proxy imparfait de la distance et de la "
            "charge. Ces chiffres orientent une investigation ; ils ne "
            "concluent pas.")
    return ResultatA13(centres, niveau, cn0, pertes, erreurs, correlations,
                       note)


# ===========================================================================
#  Lien, evenements, avertissements
# ===========================================================================

@dataclass
class ResultatLien:
    trames_recues: int
    trames_perdues: int
    taux_perte: Mesure
    crc_faux: int
    resynchronisations: int
    octets_rejetes: int
    note: str


def bilan_lien(donnees: DonneesRun) -> ResultatLien:
    """Le lien a-t-il tenu ? — mesure par les trous de numerotation.

    Les sequences sont continues a l'emission : un trou est une trame perdue.
    C'est une mesure directe, sans modele.

    ⚠️ Sur un log VEHICULE ce taux est nul par construction (rien n'est perdu
    entre la carte et sa propre SD). Le chiffre n'a de sens que sur le flux
    sol, et le rapport le precise au lieu d'afficher un rassurant « 0 % ».
    Le RSSI n'est pas publie : le noyau commun ne serialise pas encore la
    charge des trames LIEN, et un RSSI invente serait pire que son absence.
    """
    seq = np.array(donnees.sequences, dtype=np.int64)
    recues = int(seq.size)
    perdues = 0
    if recues > 1:
        perdues = int(np.sum((np.diff(seq) - 1) % 65536))
    total = recues + perdues
    taux = (Mesure(100.0 * perdues / total, "%", None, "mesuree",
                   "trous de numerotation de sequence", 2)
            if total > 0
            else Mesure.absente("%", "aucune trame"))
    note = ("aucune trame LIEN dans ce journal : ce bilan porte sur le flux "
            "lu, pas sur la liaison radio"
            if donnees.nb_lien == 0
            else f"{donnees.nb_lien} trames LIEN presentes ; leur charge "
                 "(RSSI, SNR) n'est pas serialisee par le noyau commun et "
                 "n'est donc pas publiee")
    return ResultatLien(recues, perdues, taux, donnees.stats.crc_faux,
                        donnees.stats.resync, donnees.stats.octets_rejetes,
                        note)


# ===========================================================================
#  Renoncements, pertes et refus — AIRC_T_DIAG, CDC ENF-306 (defaut D9)
# ===========================================================================

@dataclass(frozen=True)
class CompteurDiag:
    """Un des huit compteurs, avec ce qu'il signifie EN CLAIR.

    Un entier seul ("nb_creneaux_manques = 3") n'est lisible que par qui a
    ouvert `airc_trames.h`. Ce module ne recalcule rien (ce sont des cumuls
    firmware, pris tels quels) : il traduit, il n'interprete pas.
    """
    nom: str
    valeur: int
    unite: str
    description: str


#: Les huit compteurs d'`AircDiag` (airc_trames.h), dans l'ordre de la
#: structure. Les cles sont celles que `protocole.py` publie deja pour ce
#: type (`renoncements_spi`, ... — memes noms qu'avant le deplacement en
#: AIRC_T_DIAG, seule la trame porteuse a change). `attente_evenement_max_us`
#: N'EST PAS un renoncement mais la preuve chiffree qui va avec
#: `nb_reports_evenement` (CDC EF-305) — le CDC la designe comme le huitieme
#: de ces "huit compteurs", elle reste donc avec eux plutot que d'etre
#: isolee ailleurs.
_DIAG_CHAMPS: tuple[tuple[str, str, str, str], ...] = (
    ("renoncements_spi", "renoncements SPI", "",
     "acquisition renoncee : bus SPI occupe (accelerometre/gyroscope) — "
     "l'echantillon n'a pas ete pris, il n'a pas ete invente"),
    ("renoncements_wire", "renoncements I2C (Wire)", "",
     "acquisition renoncee : bus I2C occupe (magnetometre ou barometre)"),
    ("cmd_perdues", "commandes perdues", "",
     "commande radio recue mais non appliquee : file de commandes montantes "
     "pleine"),
    ("refus_occupation_chaud", "refus d'emission — voie CHAUD", "",
     "trame a cadence rapide refusee, budget d'antenne depasse (CDC EF-304) "
     "— cette trame est perdue, la suivante arrive au tour suivant"),
    ("refus_occupation_froid", "refus d'emission — voie FROID", "",
     "trame a cadence lente refusee, budget d'antenne depasse (CDC EF-304) "
     "— cette trame est perdue"),
    ("reports_evenement", "reports d'evenement", "",
     "emission d'un evenement DIFFEREE (pas perdue) faute de budget "
     "d'antenne disponible au moment voulu"),
    ("creneaux_manques", "creneaux manques", "",
     "creneau periodique en retard de plus d'une periode : le systeme "
     "RESYNCHRONISE au lieu de rattraper, la trame manquee est comptee"),
    ("attente_evenement_max_us", "attente max. avant emission d'un evenement",
     "µs",
     "plus longue attente mesuree entre la detection d'un evenement et son "
     "emission effective — preuve chiffree que le budget de latence CDC "
     "EF-305 est tenu, ou qu'il ne l'est pas"),
)


@dataclass(frozen=True)
class ResultatDiag:
    """Restitution des compteurs de renoncement — jamais recalcules ici."""
    disponible: bool
    motif: str
    t0_us: int | None
    n_releves: int
    compteurs: tuple[CompteurDiag, ...]


def bilan_diag(donnees: DonneesRun) -> ResultatDiag:
    """Les huit compteurs de renoncement, perte et refus (CDC ENF-306, D9).

    ⚠️ Ce compter sans jamais le montrer revient exactement au meme que ne
    pas compter (defaut D9 initial) : cette fonction ne fait qu'une chose,
    rendre lisible ce que le firmware a deja compte correctement.

    Les releves sont CUMULATIFS depuis le demarrage (emis a 1 Hz) : on retient
    le plus recent par `t0_us`, qui porte deja le total. Zero est publie
    exactement comme un nombre positif : une absence de releve DIAG dans le
    log (firmware anterieur, ou run trop court pour le premier releve a 1 Hz)
    est distinguee explicitement d'un compteur mesure a zero (ENF-306).
    """
    if not donnees.diag:
        return ResultatDiag(
            False,
            "aucune trame DIAG (0x06) dans ce log : soit le firmware est "
            "anterieur au deplacement de ces compteurs dans leur propre type "
            "(CDC ENF-306, D9), soit le run est trop court pour avoir atteint "
            "le premier releve a 1 Hz. Ce n'est PAS la preuve que ces "
            "compteurs valent zero.",
            None, 0, ())
    dernier = max(donnees.diag, key=lambda t: int(t["t0_us"]))
    compteurs = tuple(
        CompteurDiag(libelle, int(dernier[champ]), unite, description)
        for champ, libelle, unite, description in _DIAG_CHAMPS)
    return ResultatDiag(True, "", int(dernier["t0_us"]), len(donnees.diag),
                        compteurs)


@dataclass
class Evenement:
    t_s: float
    nom: str
    gravite: str
    valeur_a: int
    valeur_b: int
    seuil: int
    drapeaux: str
    reserve: str


def bilan_evenements(donnees: DonneesRun) -> list[Evenement]:
    """Met les trames EVT a plat — c'est la colonne vertebrale de l'analyse.

    Chaque evenement porte les valeurs qui l'ont declenche (EF-410), pour
    pouvoir etre rejuge apres coup. L'encoche de puissance porte en plus la
    liste explicite des causes que le systeme NE PEUT PAS departager en phase A
    (EF-612d) : elle ne conclut pas, donc elle ne peut pas se tromper.
    """
    sortie = []
    for e in sorted(donnees.evenements, key=lambda x: x["t0_us"]):
        reserve = ""
        if e["evt"] == protocole.EVT_ENCOCHE_PUISSANCE:
            reserve = ("causes non departageables en phase A : "
                       + ", ".join(CAUSES_NON_DEPARTAGEABLES))
        elif e["evt"] == protocole.EVT_ECRETAGE:
            reserve = ("les integrations couvrant cet instant sont refusees "
                       "(EF-613)")
        sortie.append(Evenement(
            e["t0_us"] * 1e-6,
            _NOMS_EVENEMENTS.get(e["evt"], f"type {e['evt']}"),
            _NOMS_GRAVITE.get(e["gravite"], str(e["gravite"])),
            int(e["valeur_a"]), int(e["valeur_b"]), int(e["seuil"]),
            nom_drapeaux(e["qualite"]), reserve))
    return sortie


#: Sentinelle : distingue « `trajectoire_droite` a rendu None » (fait mesure)
#: de « l'appelant n'a pas fourni le controle croise » (omission).
#: ⚠️ Sans cette distinction, un `traj=None` par defaut rendrait l'omission
#: SILENCIEUSE — et c'est exactement ainsi que le defaut corrige ici a survecu :
#: la fonction ne consultait pas EF-606 et personne ne le voyait (ENF-306).
_TRAJ_NON_FOURNIE = object()


def _premier_bloc_fige(blocs: Sequence[dict]) -> float | None:
    """Instant (s) du premier bloc inertiel declare FIGE, ou None.

    Deux criteres, exactement ceux de la carte (`qmi8658.cpp`) : un bloc
    entierement constant — bus mort a l'instant meme — et une constance qui
    DURE d'un bloc a l'autre, mesuree par l'automate partage
    `protocole.DetecteurFige`. Aucune regle n'est reecrite ici.
    """
    if not blocs:
        return None
    detecteurs = [protocole.DetecteurFige() for _ in range(3)]
    for b in sorted(blocs, key=lambda t: t["t0_us"]):
        n = int(b.get("n", 0))
        if n <= 0:
            continue
        axes = (b["x"][:n], b["y"][:n], b["z"][:n])
        constant = n > 1 and all(all(v == axe[0] for v in axe) for axe in axes)
        dure = False
        for i, axe in enumerate(axes):
            if detecteurs[i].maj(int(axe[n - 1])):
                dure = True
        if constant or dure or (int(b.get("qualite", 0)) & protocole.Q_FIGE):
            return float(b["t0_us"]) * 1e-6
    return None


def avertissements(donnees: DonneesRun, inertiel: SerieInertielle | None,
                   serie: SerieGnss | None,
                   traj: "ResultatTrajectoire | None" = _TRAJ_NON_FOURNIE
                   ) -> list[str]:
    """Tout ce qui peut rendre les chiffres de ce rapport faux, en tete.

    Cette liste est deliberement placee AVANT les resultats. Un rapport qui
    enterre ses reserves en annexe presente des nombres faux comme justes —
    c'est le pire defaut possible sur ce projet.

    ⚠️ `traj` (le resultat de `trajectoire_droite`) DOIT etre fourni quand il a
    ete calcule. Il porte le controle croise EF-606, qui est le seul dispositif
    du rapport capable de voir une attitude fausse que l'estimateur croit bonne.
    Sans lui, cette liste passe a cote du defaut central du projet :

      sur `defaut-derive-biais-gyro.bin`, un biais de gyro non estime ferme la
      porte de recalage de gravite (elle exige |omega| < repos_rotation_rads,
      or le biais s'ajoute a omega — le defaut supprime son propre detecteur).
      Les recalages tombent de 5 327 a 289 sur 10 792 pas, l'assiette n'est
      plus observee, et les deux estimateurs de derive divergent de 2 058°.
      Et pourtant `inertiel.sain` reste VRAI, `alignement_fiable` reste VRAI :
      le filtre ne diverge pas, il se trompe avec assurance. Aucune des autres
      reserves de cette fonction ne se leve. Le rapport annoncait donc « aucune
      reserve detectee » sur un run dont l'attitude est fausse de 36°.

    Le desaccord est SIGNALE, jamais arbitre (EF-606) : les deux estimateurs
    peuvent avoir tort pour des raisons differentes, et designer un vainqueur
    publierait un chiffre dont on ne sait pas s'il est juste.
    """
    a: list[str] = []
    if donnees.entete is None:
        a.append("en-tete de run absente : cadences, masse, conditions et "
                 "profil inconnus — la plupart des analyses sont desactivees")
    else:
        if not donnees.entete["gnss_dyn_confirme"]:
            a.append("⚠️ modele dynamique GNSS NON confirme (EF-104) : au-dela "
                     "de la plage du modele par defaut, la vitesse Doppler est "
                     "fausse et le recepteur ne le signale pas")
        if donnees.entete["masse_g"] <= 0:
            a.append("masse non renseignee : force, puissance mecanique et "
                     "vitesse de pointe atteignable sont indisponibles")
        if donnees.entete["crc_config"] == 0:
            a.append("configuration non protegee par CRC : on ne peut pas "
                     "affirmer avec quels reglages ce run a tourne")
    if donnees.pied is None:
        a.append("pied de run absent : le log est tronque, la duree et le "
                 "nombre de trames attendues sont inconnus")
    elif not donnees.pied["fin_normale"]:
        a.append("fin de run anormale (coupure detectee au redemarrage)")
    elif donnees.pied["nb_perdus"] > 0:
        a.append(f"{donnees.pied['nb_perdus']} echantillon(s) perdus a "
                 "l'acquisition, declares par le pied de run")

    muettes = donnees.sources_declarees_mais_muettes()
    if muettes:
        a.append(f"{muettes} source(s) declaree(s) dans l'en-tete n'ont emis "
                 "aucune trame : capteur tombe apres l'armement")

    if serie is not None and len(serie):
        part = 100.0 * float((~serie.valide).sum()) / len(serie)
        if part > 0:
            a.append(f"{format_nombre(part, 1)} % des points GNSS sont a fix "
                     "insuffisant ou marques : ils sont exclus des ancres")
        # ⚠️ Une impossibilite physique detectee par le PC passe AVANT les
        # resultats : c'est elle qui dit si la vitesse publiee est une mesure.
        ajoutee = serie.qualite_ajoutee_pc
        if ajoutee is not None and int(np.count_nonzero(ajoutee)):
            n_saut = int(np.count_nonzero(ajoutee & protocole.Q_SAUT))
            if n_saut:
                i = int(np.argmax((ajoutee & protocole.Q_SAUT) != 0))
                a.append(
                    f"⚠️ {n_saut} fix(es) GNSS portent un SAUT physiquement "
                    f"impossible (plus de "
                    f"{format_nombre(protocole.SAUT_VITESSE_MAX_MMS / 1000, 0)} "
                    f"m/s entre deux mesures, soit plus de 8 g), le premier a "
                    f"{format_nombre(serie.t_s[i] - serie.t_s[0], 2)} s. "
                    f"⚠️ LE LOG NE PORTAIT PAS ce drapeau : il a ete pose ICI, "
                    f"par le controle de plausibilite du PC. Ces points sont "
                    f"exclus des ancres — vitesse de pointe comprise")
            autres = int(np.count_nonzero(ajoutee & ~protocole.Q_SAUT))
            if autres:
                masque = int(np.bitwise_or.reduce(ajoutee)) & ~protocole.Q_SAUT
                a.append(
                    f"{autres} fix(es) GNSS marques par le controle de "
                    f"plausibilite du PC ({nom_drapeaux(masque)}), drapeaux "
                    f"absents du log")
    if inertiel is not None:
        if not inertiel.sain:
            a.append("⚠️ l'estimateur se declare NON SAIN : attitude, "
                     "accelerations compensees, derive et diagramme g-g ne "
                     "doivent pas etre utilises")
        if not inertiel.alignement_fiable:
            a.append("alignement initial effectue hors repos : l'assiette de "
                     "reference, donc les accelerations compensees, portent un "
                     "biais inconnu")

    # --- EF-606 : le controle croise des deux estimateurs de derive --------
    # ⚠️ C'est le seul controle du rapport qui voit une attitude fausse que
    # l'estimateur declare saine. Il est cite ici, en tete, et pas seulement
    # dans la section « trajectoire » que personne ne lit avant les chiffres.
    if traj is _TRAJ_NON_FOURNIE:
        a.append("controle croise EF-606 NON CONSULTE : l'appelant n'a pas "
                 "fourni le resultat de `trajectoire_droite`. Les reserves "
                 "ci-dessus ne couvrent donc PAS le cas d'une attitude fausse "
                 "que l'estimateur declare saine")
    elif traj is not None:
        seuil = ParametresRapport().desaccord_derive_deg
        if traj.desaccord_max_deg is None:
            a.append("controle croise EF-606 des deux estimateurs de derive "
                     "NON EFFECTUE (vitesse toujours sous le seuil de cap) : "
                     "l'attitude n'a ete confrontee a aucune reference "
                     "independante sur ce run")
        elif traj.desaccord_max_deg > seuil:
            a.append(
                f"⚠️ EF-606 : les deux estimateurs de derive divergent de "
                f"{format_nombre(traj.desaccord_max_deg, 1)}° (seuil "
                f"{format_nombre(seuil, 1)}°) — l'un des deux au moins est "
                f"faux. Derive, cap, accelerations compensees et diagramme g-g "
                f"ne doivent pas etre utilises. ⚠️ L'estimateur peut se "
                f"declarer SAIN dans cet etat : « sain » signifie « n'a pas "
                f"diverge », pas « est juste »")
    # ⚠️ VOIE INERTIELLE FIGEE — le defaut le plus perfide : les valeurs
    # restent dans la plage, l'estimateur converge, et l'attitude publiee est
    # parfaitement lisse et fausse. Le detecteur est celui de la carte
    # (`AircDetecteurFige`), rappele ici parce que rien ne garantit que le log
    # vienne d'une carte qui l'a fait tourner.
    for nom_voie, blocs in (("accelerometre", donnees.accel),
                            ("gyroscope", donnees.gyro),
                            ("magnetometre", donnees.magneto)):
        t_fige = _premier_bloc_fige(blocs)
        if t_fige is not None:
            a.append(
                f"⚠️ {nom_voie.upper()} FIGE a partir de "
                f"{format_nombre(t_fige, 2)} s : valeurs rigoureusement "
                f"identiques, ce qu'un capteur vivant ne produit jamais. "
                f"Attitude, accelerations compensees et tout ce qui en descend "
                f"sont FAUX sur cette periode, meme s'ils paraissent lisses")

    ecretages = sum(1 for e in donnees.evenements
                    if e["evt"] == protocole.EVT_ECRETAGE)
    if ecretages:
        a.append(f"{ecretages} evenement(s) d'ecretage : au-dela de la pleine "
                 "echelle la valeur vraie est superieure a la valeur lue")
    if donnees.nb_type_inconnu:
        a.append(f"{donnees.nb_type_inconnu} trame(s) de type inconnu ignorees "
                 "— log plus recent que ce decodeur")

    # --- ENF-306 / D9 : un compteur de renoncement non nul est un fait, pas
    # un detail de tableau. Le compter sans jamais le montrer EN TETE revient
    # au meme que ne pas le compter (voir `bilan_diag`).
    #
    # ⚠️ L'ABSENCE de releve DIAG n'est PAS signalee ici : c'est la situation
    # de tout log anterieur a ce type (corpus de non-regression EX-09
    # compris), et la denoncer en tete transformerait chaque rapport passe en
    # faux-positif. L'absence reste dite, explicitement, dans la section
    # dediee (`_section_diag`) — jamais par un zero muet, mais pas non plus
    # en tete si rien de nouveau n'a ete perdu.
    diag = bilan_diag(donnees)
    if diag.disponible:
        for c in diag.compteurs:
            if c.valeur:
                a.append(
                    f"⚠️ {c.valeur}{(' ' + c.unite) if c.unite else ''} "
                    f"— {c.nom} (releve a "
                    f"{format_nombre(diag.t0_us / 1e6, 3)} s) : {c.description}")
    return a


# ===========================================================================
#  Comparaison descriptive des departs — EF-809b
# ===========================================================================

@dataclass
class Depart:
    """Un depart aligne sur son instant zero, pret a etre superpose."""

    nom: str
    t_s: np.ndarray
    v_ms: np.ndarray
    a_ms2: np.ndarray
    origine: InstantZero


def preparer_depart(donnees: DonneesRun, params: ParametresRapport,
                    nom: str) -> Depart | None:
    """Extrait la cinematique d'un depart, alignee par retro-extrapolation.

    ⚠️ EF-951 : ne consomme que la cinematique ETABLIE (vitesse Doppler). Ni
    patinage, ni vitesse de roue, ni rapport mesure — tous en quarantaine.
    """
    serie = serie_gnss(donnees, params)
    origine = instant_zero(serie, params)
    if serie is None or not origine.t0.disponible:
        return None
    t0 = origine.t0.valeur
    m = serie.valide & (serie.t_s >= t0 - 1.0)
    if int(m.sum()) < 3:
        return None
    t = serie.t_s[m] - t0
    v = serie.v_ms[m]
    return Depart(nom, t, v, np.gradient(v, t), origine)


def comparer_departs(departs: Sequence[Depart]) -> str:
    """Superposition descriptive des departs — EF-809b, AUCUN texte prescriptif.

    Le rendu se contente de superposer v(t) et a(t) alignes sur l'instant zero
    de chaque run. Aucune phrase du type « ton meilleur depart etait... » : sans
    la commande des gaz (phase B), on peut constater qu'un depart a mieux
    marche, pas dire pourquoi.
    """
    if not departs:
        return "<p class='vide'>aucun depart exploitable a superposer.</p>"
    bande = departs[0].origine.bande_ms
    corps = [
        svg_courbes(
            [(d.nom, d.t_s, d.v_ms) for d in departs],
            "Vitesse — departs superposes", "t depuis t₀ (s)", "v (m/s)"),
        svg_courbes(
            [(d.nom, d.t_s, d.a_ms2) for d in departs],
            "Acceleration longitudinale — departs superposes",
            "t depuis t₀ (s)", "a (m/s²)"),
        "<p class='note'>alignement par retro-extrapolation sur la bande "
        f"{format_nombre(bande[0], 2)}–{format_nombre(bande[1], 1)} m/s "
        "(EF-809b). Les runs ne sont comparables qu'a bande identique. "
        "La colonne « montee en poussee » dit si les donnees ont resolu le "
        "transitoire de lancement ; quand elles ne l'ont pas resolu, "
        "l'incertitude portee par t₀ couvre l'ecart de convention. "
        "Ce bloc est purement descriptif.</p>",
        "<table class='t'><thead><tr><th>run</th><th>t₀ (s)</th>"
        "<th>palier de poussee</th><th>montee en poussee</th>"
        "<th>points</th></tr></thead><tbody>"
        + "".join(
            f"<tr><td>{html.escape(d.nom)}</td><td>{d.origine.t0.texte()}</td>"
            f"<td>{d.origine.plateau_ms2.texte()}</td>"
            + ("<td>non resolue</td>" if d.origine.montee_s is None else
               f"<td>{format_nombre(d.origine.montee_s * 1000.0, 0)} ms</td>")
            + f"<td>{d.origine.n_points}</td></tr>" for d in departs)
        + "</tbody></table>",
    ]
    return "\n".join(corps)


# ===========================================================================
#  Rendu SVG — tout inline, aucune ressource externe
# ===========================================================================

def _decimer(x: np.ndarray, y: np.ndarray, maxi: int
             ) -> tuple[np.ndarray, np.ndarray]:
    """Reduit le nombre de points traces sans deformer la courbe.

    On garde un point sur k : sur des series deja lissees (10 Hz GNSS, 200 Hz
    de fusion) c'est visuellement indiscernable et cela divise la taille du
    fichier HTML d'autant.
    """
    if x.size <= maxi:
        return x, y
    k = int(math.ceil(x.size / maxi))
    return x[::k], y[::k]


def svg_courbes(series: Sequence[tuple[str, np.ndarray, np.ndarray]],
                titre: str, x_label: str, y_label: str,
                largeur: int = 720, hauteur: int = 260,
                points_max: int = 1200) -> str:
    """Trace une ou plusieurs courbes en SVG inline.

    SVG plutot que canvas : le graphique reste lisible dans le source du
    rapport, se reimprime sans perte et ne demande aucun script — un rapport
    qui a besoin de JavaScript pour montrer une courbe est un rapport qui, un
    jour, ne montrera rien.
    """
    propres = []
    for nom, x, y in series:
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        fini = np.isfinite(x) & np.isfinite(y)
        if fini.sum() >= 2:
            propres.append((nom, *_decimer(x[fini], y[fini], points_max)))
    if not propres:
        return (f"<figure class='g'><figcaption>{html.escape(titre)}"
                "</figcaption><p class='vide'>aucune donnee tracable.</p>"
                "</figure>")

    xmin = min(float(x.min()) for _, x, _ in propres)
    xmax = max(float(x.max()) for _, x, _ in propres)
    ymin = min(float(y.min()) for _, _, y in propres)
    ymax = max(float(y.max()) for _, _, y in propres)
    if xmax - xmin < 1e-12:
        xmax = xmin + 1.0
    if ymax - ymin < 1e-12:
        ymax, ymin = ymax + 0.5, ymin - 0.5
    marge = 0.05 * (ymax - ymin)
    ymin, ymax = ymin - marge, ymax + marge

    gx, gy, gw, gh = 56, 14, largeur - 74, hauteur - 46

    def px(v):
        return gx + (v - xmin) / (xmax - xmin) * gw

    def py(v):
        return gy + gh - (v - ymin) / (ymax - ymin) * gh

    parties = [f"<figure class='g'><figcaption>{html.escape(titre)}"
               "</figcaption>",
               f"<svg viewBox='0 0 {largeur} {hauteur}' role='img' "
               f"aria-label='{html.escape(titre)}'>"]
    # grille + graduations
    for i in range(5):
        v = ymin + i * (ymax - ymin) / 4
        y = py(v)
        parties.append(f"<line class='grille' x1='{gx}' y1='{y:.1f}' "
                       f"x2='{gx + gw}' y2='{y:.1f}'/>")
        parties.append(f"<text class='ax' x='{gx - 6}' y='{y + 3:.1f}' "
                       f"text-anchor='end'>{format_nombre(v, 1)}</text>")
    for i in range(5):
        v = xmin + i * (xmax - xmin) / 4
        x = px(v)
        parties.append(f"<line class='grille' x1='{x:.1f}' y1='{gy}' "
                       f"x2='{x:.1f}' y2='{gy + gh}'/>")
        parties.append(f"<text class='ax' x='{x:.1f}' y='{gy + gh + 16}' "
                       f"text-anchor='middle'>{format_nombre(v, 1)}</text>")
    if ymin < 0 < ymax:
        parties.append(f"<line class='zero' x1='{gx}' y1='{py(0):.1f}' "
                       f"x2='{gx + gw}' y2='{py(0):.1f}'/>")

    for i, (nom, x, y) in enumerate(propres):
        d = " ".join(f"{'M' if j == 0 else 'L'}{px(xv):.1f},{py(yv):.1f}"
                     for j, (xv, yv) in enumerate(zip(x, y)))
        parties.append(f"<path class='c s{i % 6}' d='{d}'/>")

    parties.append(f"<text class='ax lbl' x='{gx + gw / 2:.0f}' "
                   f"y='{hauteur - 4}' text-anchor='middle'>"
                   f"{html.escape(x_label)}</text>")
    parties.append(f"<text class='ax lbl' transform='translate(12,"
                   f"{gy + gh / 2:.0f}) rotate(-90)' text-anchor='middle'>"
                   f"{html.escape(y_label)}</text>")
    parties.append("</svg>")
    if len(propres) > 1:
        parties.append("<p class='leg'>" + " ".join(
            f"<span class='p s{i % 6}'>■</span>{html.escape(nom)}"
            for i, (nom, _, _) in enumerate(propres)) + "</p>")
    parties.append("</figure>")
    return "".join(parties)


def svg_nuage(x: np.ndarray, y: np.ndarray, titre: str, x_label: str,
              y_label: str, enveloppe: tuple[np.ndarray, np.ndarray] | None = None,
              cote: int = 340, points_max: int = 3000) -> str:
    """Nuage de points a echelle isotrope — utilise pour le diagramme g-g.

    L'isotropie n'est pas cosmetique : sur un g-g, un cercle doit se lire comme
    un cercle, sinon l'oeil juge l'enveloppe fausse.
    """
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    fini = np.isfinite(x) & np.isfinite(y)
    x, y = x[fini], y[fini]
    if x.size < 2:
        return (f"<figure class='g'><figcaption>{html.escape(titre)}"
                "</figcaption><p class='vide'>aucune donnee tracable.</p>"
                "</figure>")
    if x.size > points_max:
        k = int(math.ceil(x.size / points_max))
        x, y = x[::k], y[::k]
    r = max(float(np.abs(x).max()), float(np.abs(y).max()), 0.1) * 1.1
    c = cote / 2

    def p(v):
        return c + v / r * (c - 26)

    parties = [f"<figure class='g'><figcaption>{html.escape(titre)}"
               "</figcaption>",
               f"<svg viewBox='0 0 {cote} {cote}' role='img' "
               f"aria-label='{html.escape(titre)}'>"]
    for frac in (0.25, 0.5, 0.75, 1.0):
        parties.append(f"<circle class='grille' cx='{c}' cy='{c}' "
                       f"r='{(c - 26) * frac:.1f}' fill='none'/>")
    parties.append(f"<line class='zero' x1='{c}' y1='16' x2='{c}' "
                   f"y2='{cote - 16}'/>")
    parties.append(f"<line class='zero' x1='16' y1='{c}' x2='{cote - 16}' "
                   f"y2='{c}'/>")
    pts = " ".join(f"{p(xv):.1f},{p(-yv):.1f}" for xv, yv in zip(y, x))
    parties.append(f"<polyline class='nuage' points='{pts}'/>")
    if enveloppe is not None:
        angles, rayons = enveloppe
        d = " ".join(
            f"{'M' if i == 0 else 'L'}{p(rr * math.sin(aa)):.1f},"
            f"{p(-rr * math.cos(aa)):.1f}"
            for i, (aa, rr) in enumerate(zip(angles, rayons)) if rr > 0)
        if d:
            parties.append(f"<path class='env' d='{d} Z'/>")
    parties.append(f"<text class='ax' x='{cote - 8}' y='{c - 6}' "
                   f"text-anchor='end'>{html.escape(x_label)}</text>")
    parties.append(f"<text class='ax' x='{c + 6}' y='22'>"
                   f"{html.escape(y_label)}</text>")
    parties.append(f"<text class='ax' x='{c + 6}' y='{cote - 6}'>"
                   f"rayon exterieur = {format_nombre(r, 2)} g</text>")
    parties.append("</svg></figure>")
    return "".join(parties)


# ===========================================================================
#  Rendu HTML
# ===========================================================================

_CSS = """
:root{--f:#101418;--fd:#5a646e;--b:#fff;--bd:#f4f6f8;--l:#d6dce2;--al:#b3541e;
      --ok:#1f6f43;--s0:#1f4e79;--s1:#b3541e;--s2:#1f6f43;--s3:#6a3d9a;
      --s4:#8a6d1f;--s5:#8c2f39}
@media(prefers-color-scheme:dark){:root{--f:#e6eaee;--fd:#98a3ae;--b:#12161a;
      --bd:#1a2026;--l:#2c353d;--al:#e08a4e;--ok:#5fbf8a;--s0:#7cb6ea;
      --s1:#e08a4e;--s2:#5fbf8a;--s3:#b494e0;--s4:#d8bc63;--s5:#e08a95}}
*{box-sizing:border-box}
body{margin:0;padding:24px;background:var(--b);color:var(--f);
     font:14px/1.5 ui-sans-serif,system-ui,"Segoe UI",Roboto,sans-serif}
main{max-width:1100px;margin:0 auto}
h1{font-size:22px;margin:0 0 4px}
h2{font-size:16px;margin:32px 0 10px;padding-bottom:5px;
   border-bottom:2px solid var(--l)}
h3{font-size:13px;margin:20px 0 6px;text-transform:uppercase;
   letter-spacing:.06em;color:var(--fd)}
p{margin:6px 0}
.sub{color:var(--fd);margin:0 0 18px}
.grille2{display:grid;grid-template-columns:repeat(auto-fit,minmax(260px,1fr));
         gap:12px}
.rep{background:var(--bd);border:1px solid var(--l);border-radius:6px;
     padding:10px 12px}
.rep .q{font-size:12px;color:var(--fd);margin:0 0 4px}
.rep .v{font-size:19px;font-weight:600;margin:0;word-break:break-word}
.rep .v.ind{font-size:13px;font-weight:400;color:var(--al)}
.rep .c{font-size:12px;color:var(--fd);margin:4px 0 0}
.chip{display:inline-block;font-size:11px;padding:1px 6px;border-radius:9px;
      border:1px solid var(--l);color:var(--fd);margin-left:6px;
      vertical-align:middle}
/* Mention d'estimation (CDC EF-613) : visible A COTE de la valeur, pas en
   appel de note. Meme teinte neutre que .chip et .rep .c ci-dessus — ce
   n'est pas une alerte de validite (pas de rouge/orange), juste une reserve
   sur l'ORIGINE du chiffre. */
.mention-est{display:block;font-size:12px;color:var(--fd);font-style:italic;
             margin-top:2px}
table.t{border-collapse:collapse;width:100%;font-size:13px;margin:8px 0}
table.t th,table.t td{border:1px solid var(--l);padding:4px 7px;
                      text-align:left;vertical-align:top}
table.t th{background:var(--bd);font-weight:600}
table.t td.n{text-align:right;font-variant-numeric:tabular-nums}
.defilable{overflow-x:auto;max-width:100%}
ul.av{margin:6px 0;padding-left:20px}
ul.av li{margin:3px 0}
.bandeau{border:1px solid var(--al);border-left:4px solid var(--al);
         border-radius:5px;padding:10px 14px;background:var(--bd)}
.note{font-size:12px;color:var(--fd);margin:6px 0}
.vide{font-size:13px;color:var(--al)}
figure.g{margin:12px 0;overflow-x:auto}
figure.g figcaption{font-size:12px;color:var(--fd);margin-bottom:2px}
svg{max-width:100%;height:auto;display:block}
.grille{stroke:var(--l);stroke-width:1}
.zero{stroke:var(--fd);stroke-width:1;stroke-dasharray:3 3}
text.ax{fill:var(--fd);font-size:10px}
text.lbl{font-size:11px}
path.c{fill:none;stroke-width:1.6}
.nuage{fill:none;stroke:none}
polyline.nuage{stroke:var(--s0);stroke-width:0;fill:none}
path.env{fill:none;stroke:var(--s1);stroke-width:1.6;stroke-dasharray:5 3}
.s0{stroke:var(--s0);color:var(--s0)}.s1{stroke:var(--s1);color:var(--s1)}
.s2{stroke:var(--s2);color:var(--s2)}.s3{stroke:var(--s3);color:var(--s3)}
.s4{stroke:var(--s4);color:var(--s4)}.s5{stroke:var(--s5);color:var(--s5)}
.leg{font-size:12px;color:var(--fd)}
.leg .p{margin:0 4px 0 12px}
.exp{border:1px dashed var(--l);border-radius:6px;padding:10px 14px;
     background:var(--bd)}
footer{margin-top:36px;padding-top:10px;border-top:1px solid var(--l);
       font-size:11px;color:var(--fd)}
"""


def _e(x) -> str:
    return html.escape(str(x))


def _carte(question: str, mesure: Mesure, complement: str = "") -> str:
    """Une reponse : la question, la valeur, et sa reserve. Jamais un nombre nu."""
    classe = "v" if mesure.disponible else "v ind"
    chip = ""
    if mesure.disponible and mesure.fiabilite == "estimee":
        chip = "<span class='chip'>estimation</span>"
    if mesure.disponible and mesure.drapeaux:
        chip += f"<span class='chip'>{_e(nom_drapeaux(mesure.drapeaux))}</span>"
    bas = []
    if mesure.disponible and mesure.motif:
        bas.append(mesure.motif)
    if complement:
        bas.append(complement)
    return (f"<div class='rep'><p class='q'>{_e(question)}</p>"
            f"<p class='{classe}'>{_e(mesure.texte())}{chip}</p>"
            + (f"<p class='c'>{_e(' · '.join(bas))}</p>" if bas else "")
            + "</div>")


def _mention_estimation(mesure: Mesure) -> str:
    """Rend une `Mesure` avec sa mention d'estimation A COTE de la valeur.

    ⚠️ CDC EF-613 : une mention visible, pas une note de bas de page. Le
    `motif` d'une grandeur estimee EST le message — « estimation — repose sur
    une masse declaree a +/- 12 %, non pesee » — pas un detail technique que
    l'operateur doit aller chercher pour le comprendre.
    """
    texte = _e(mesure.texte())
    if mesure.disponible and mesure.fiabilite == "estimee" and mesure.motif:
        texte += f"<br><span class='mention-est'>{_e(mesure.motif)}</span>"
    return texte


def _table(entetes: Sequence[str], lignes: Sequence[Sequence[str]]) -> str:
    if not lignes:
        return "<p class='vide'>aucune donnee.</p>"
    th = "".join(f"<th>{_e(h)}</th>" for h in entetes)
    tr = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in ligne) + "</tr>"
                 for ligne in lignes)
    return ("<div class='defilable'><table class='t'><thead><tr>" + th
            + "</tr></thead><tbody>" + tr + "</tbody></table></div>")


def _section_identite(donnees: DonneesRun) -> str:
    h = donnees.entete
    lignes = [["source", _e(donnees.source or "flux")]]
    if h is not None:
        profils = {0: "A — speedrun", 1: "B — touring"}
        modes = {0: "rafale", 1: "continu"}
        radios = {0: "classique", 1: "max", 2: "balise"}
        lignes += [
            ["profil vehicule", _e(profils.get(h["profil"], h["profil"]))],
            ["version de format", _e(h["version_format"])],
            ["version de firmware", f"0x{h['version_firmware']:08x}"],
            ["CRC configuration", f"0x{h['crc_config']:08x}"],
            ["CRC terrain", f"0x{h['crc_terrain']:08x}"],
            ["mode de log", _e(modes.get(h["mode_log"], h["mode_log"]))],
            ["mode radio", _e(radios.get(h["mode_radio"], h["mode_radio"]))],
            ["modele dynamique GNSS confirme",
             "oui" if h["gnss_dyn_confirme"] else "<b>NON</b>"],
            ["cadences relues (Hz)",
             f"accel {h['cadence_accel_hz']} · gyro {h['cadence_gyro_hz']} · "
             f"magneto {h['cadence_magneto_hz']} · gnss {h['cadence_gnss_hz']} "
             f"· baro {h['cadence_baro_hz']}"],
            ["masse declaree", _mention_estimation(masse_kg(donnees))],
            ["masque de sources (en-tete)", f"0x{h['sources']:04x}"],
        ]
    lignes.append(["sources reellement presentes",
                   _e(" · ".join(f"{k} ({v})"
                                 for k, v in donnees.sources_observees().items())
                      or "aucune")])
    duree = donnees.duree_s
    lignes.append(["duree",
                   f"{format_nombre(duree, 2)} s" if duree else "inconnue"])
    return _table(["champ", "valeur"], lignes)


def _section_estimations(bilan: ResultatEstimations) -> str:
    """« Ce qui est ESTIME, pas mesure » — CDC EF-613.

    Liste chaque parametre estime AVEC ce qu'il coute sur les grandeurs
    publiees, et designe une priorite de mesure — jamais une affirmation
    qualitative non chiffree.
    """
    if not bilan.parametres:
        return ("<p class='vide'>aucun parametre estime a examiner (en-tete "
                "de run absente).</p>")
    lignes = [[
        _e(p.nom),
        _e(p.valeur_texte),
        (f"± {format_nombre(p.incertitude_pct, 0)} % (declaree)"
         if p.incertitude_pct is not None
         else "non declaree — firmware anterieur a EF-613"),
        _e(p.cout_texte),
    ] for p in bilan.parametres]
    return ("<p class='note'>" + _e(bilan.note) + "</p>"
            + _table(["parametre estime", "valeur declaree",
                      "incertitude declaree", "ce que ca coute sur les "
                      "grandeurs publiees"], lignes)
            + f"<div class='bandeau'><b>{_e(bilan.priorite)}</b></div>")


def _section_speedrun(donnees: DonneesRun, serie: SerieGnss | None,
                      pointe: ResultatPointe, origine: InstantZero,
                      profil: ProfilDistance | None, aero: ResultatAero,
                      puissance: ResultatPuissance,
                      traj: ResultatTrajectoire | None,
                      params: ParametresRapport) -> str:
    cartes = [_carte("Quelle vitesse de pointe ?", pointe.vitesse,
                     (f"a t = {format_nombre(pointe.instant_s, 2)} s · "
                      + pointe.note) if pointe.instant_s is not None
                     else pointe.note)]
    if profil is not None:
        for jalon, mesure in profil.jalons.items():
            cartes.append(_carte(f"Temps sur {format_nombre(jalon, 0)} m",
                                 mesure))
    else:
        cartes.append(_carte(
            "Temps aux jalons de distance",
            Mesure.absente("s", "profil de distance non calculable "
                                "(GNSS ou instant zero manquant)")))
    cartes += [
        _carte("Instant zero du depart (convention)", origine.t0,
               f"bande {format_nombre(origine.bande_ms[0], 2)}–"
               f"{format_nombre(origine.bande_ms[1], 1)} m/s · "
               f"{origine.n_points} points · " + origine.methode),
        _carte("CdA identifie", aero.cda,
               (f"r² = {format_nombre(aero.r2, 3)} · {aero.n_points} points · "
                + aero.reserve) if aero.r2 is not None else aero.reserve),
        _carte("C_rr identifie", aero.c_rr,
               (f"segment : {aero.segment.origine}"
                if aero.segment else "")),
        _carte("Puissance mecanique (EF-620 : aucun watt electrique)",
               puissance.puissance, puissance.note),
        _carte("Vitesse de pointe ATTEIGNABLE (EF-612c)",
               puissance.vitesse_atteignable),
        _carte("Ecart a la vitesse atteinte", puissance.ecart_a_la_pointe),
    ]
    if traj is not None:
        cartes += [
            _carte("La voiture est-elle restee droite ? — derive maximale",
                   traj.derive_max, traj.accord),
            _carte("Vitesse de lacet maximale", traj.vitesse_lacet_max),
            _carte("Ecart maximal au cap initial", traj.ecart_cap_max),
        ]
    else:
        cartes.append(_carte(
            "La voiture est-elle restee droite ?",
            Mesure.absente("°", "fusion inertielle indisponible "
                               "(accelerometre ou gyroscope absent)")))

    corps = ["<div class='grille2'>" + "".join(cartes) + "</div>"]
    if profil is not None:
        if profil.integration_refusee:
            corps.append("<p class='vide'>"
                         + _e(profil.integration_refusee) + "</p>")
        corps.append(svg_courbes(
            [("vitesse", profil.t_s, profil.v_ms)],
            "Profil de vitesse depuis t₀", "t (s)", "v (m/s)",
            points_max=params.points_max_courbe))
        corps.append(svg_courbes(
            [("acceleration", profil.t_s, profil.a_ms2)],
            "Profil d'acceleration longitudinale (derivee du Doppler)",
            "t (s)", "a (m/s²)", points_max=params.points_max_courbe))
        corps.append(svg_courbes(
            [("distance", profil.t_s, profil.distance_m)],
            "Distance parcourue (integrale du Doppler)", "t (s)", "d (m)",
            points_max=params.points_max_courbe))
    if aero.v2.size:
        corps.append(svg_courbes(
            [("mesure", aero.v2, aero.deceleration),
             ("modele identifie", aero.v2, aero.modele)],
            "Identification en roue libre : −dv/dt en fonction de v²",
            "v² (m²/s²)", "−dv/dt (m/s²)",
            points_max=params.points_max_courbe))
    if traj is not None:
        corps.append(svg_courbes(
            [("derive — estimateur route", traj.t_s, traj.beta_route_deg),
             ("derive — estimateur cinematique", traj.t_s,
              traj.beta_cinematique_deg)],
            "Angle de derive β — deux estimateurs independants (EF-606)",
            "t (s)", "β (°)", points_max=params.points_max_courbe))
    return "\n".join(corps)


def _section_touring(tours: ResultatTours | None, gg: ResultatGG | None,
                     traj: ResultatTrajectoire | None,
                     params: ParametresRapport) -> str:
    corps = []
    if tours is None:
        corps.append("<p class='vide'>pas de decoupage en tours : terrain non "
                     "fourni, ligne de depart non renseignee, ou moins de deux "
                     "franchissements.</p>")
    else:
        corps.append("<p class='note'>" + _e(tours.note) + "</p>")
        lignes = []
        for i, t in enumerate(tours.temps_tours):
            marque = " ★" if i == tours.meilleur_tour else ""
            lignes.append([f"tour {i + 1}{marque}", _e(t.texte())])
        corps.append(_table(["tour", "temps"], lignes))
        if tours.temps_secteurs:
            nb = len(tours.temps_secteurs[0])
            entetes = ["tour"] + [f"S{j + 1}" for j in range(nb)]
            lignes = []
            for i, s in enumerate(tours.temps_secteurs):
                marque = " ★" if i == tours.meilleur_tour else ""
                lignes.append([f"tour {i + 1}{marque}"]
                              + [_e(x.texte()) for x in s])
            corps.append("<h3>Temps par secteur</h3>")
            corps.append(_table(entetes, lignes))
        if tours.deltas_secteurs:
            nb = len(tours.deltas_secteurs[0])
            entetes = ["tour"] + [f"ΔS{j + 1}" for j in range(nb)]
            lignes = [[f"tour {i + 1}"] + [_e(x.texte()) for x in d]
                      for i, d in enumerate(tours.deltas_secteurs)]
            corps.append("<h3>Ou le temps est perdu — EF-804b</h3>")
            corps.append("<p class='note'>deltas face au meilleur tour du run. "
                         "Aucune cause n'est attribuee et aucun conseil n'est "
                         "formule : sans la commande des gaz et du frein "
                         "(phase B), un ecart de secteur ne se laisse pas "
                         "expliquer.</p>")
            corps.append(_table(entetes, lignes))
        corps.append("<div class='grille2'>"
                     + _carte("Tour theorique optimal (EF-803)",
                              tours.tour_optimal)
                     + "</div>")
    if gg is not None:
        corps.append("<h3>Ai-je exploite l'adherence ? — EF-607</h3>")
        corps.append("<div class='grille2'>"
                     + _carte("Adherence UTILISEE (pas disponible)",
                              gg.mu_utilise,
                              f"incertitude d'assiette : ±"
                              f"{format_nombre(gg.sigma_g, 2)} g de fuite de "
                              "gravite dans le plan horizontal")
                     + _carte("Index de remplissage de l'enveloppe",
                              gg.taux_remplissage,
                              f"{gg.n_points} points")
                     + "</div>")
        corps.append(svg_nuage(gg.a_long_g, gg.a_lat_g,
                               "Diagramme g-g", "a latérale (g)",
                               "a longitudinale (g)",
                               (gg.angles_rad, gg.enveloppe_g)))
    else:
        corps.append("<p class='vide'>diagramme g-g indisponible : fusion "
                     "inertielle absente ou vitesse toujours trop faible.</p>")
    if traj is not None:
        corps.append("<h3>Ai-je glisse ?</h3>")
        corps.append("<div class='grille2'>"
                     + _carte("Derive maximale", traj.derive_max, traj.accord)
                     + "</div>")
        corps.append(svg_courbes(
            [("estimateur route", traj.t_s, traj.beta_route_deg),
             ("estimateur cinematique", traj.t_s, traj.beta_cinematique_deg)],
            "Angle de derive β", "t (s)", "β (°)",
            points_max=params.points_max_courbe))
    return "\n".join(corps)


def _section_a13(a13: ResultatA13 | None,
                 params: ParametresRapport) -> str:
    if a13 is None:
        return ("<p class='vide'>A13 indisponible : pas de magnetometre dans "
                "le log, ou run trop court pour "
                f"{params.min_fenetres_em} fenetres de "
                f"{format_nombre(params.fenetre_em_s, 2)} s.</p>")
    lignes = [[_e(c.libelle), _e(c.r.texte()),
               _e(c.partielle.texte()) if c.partielle
               else "indisponible — vitesse non renseignee",
               str(c.n)] for c in a13.correlations]
    return "\n".join([
        "<p class='note'>" + _e(a13.note) + "</p>",
        _table(["covariables", "correlation brute (r, IC 95 %)",
                "correlation partielle (vitesse neutralisee)", "fenetres"],
               lignes),
        svg_courbes([("niveau EM relatif", a13.t_s, a13.niveau_em)],
                    "Niveau de perturbation EM — grandeur RELATIVE, sans unite "
                    "(EF-615)", "t (s)", "niveau / mediane",
                    points_max=params.points_max_courbe),
        svg_courbes([("C/N₀ moyen", a13.t_s, a13.cn0)],
                    "C/N₀ moyen des satellites", "t (s)", "dB-Hz",
                    points_max=params.points_max_courbe),
        svg_courbes([("trames perdues", a13.t_s, a13.pertes),
                     ("erreurs de bus", a13.t_s, a13.erreurs_bus)],
                    "Pertes de trames et erreurs de bus par fenetre",
                    "t (s)", "comptes", points_max=params.points_max_courbe),
    ])


def _section_diag(diag: ResultatDiag) -> str:
    """Les huit compteurs de renoncement, perte et refus — CDC ENF-306, D9.

    ⚠️ Rendu de restitution pur : rien n'est recalcule ni interprete, chaque
    ligne est un cumul publie tel quel par le firmware. Un compteur a zero
    est affiche exactement comme les autres — c'est une mesure, pas une
    absence — et se distingue ainsi de l'absence totale de releve.
    """
    if not diag.disponible:
        return f"<p class='vide'>{_e(diag.motif)}</p>"
    non_nuls = sum(1 for c in diag.compteurs if c.valeur)
    entete = (f"<p class='note'>{diag.n_releves} releve(s) DIAG recu(s) sur "
              f"ce run, cumulatifs depuis le demarrage ; dernier a "
              f"t0 = {format_nombre(diag.t0_us / 1e6, 3)} s. "
              + (f"{non_nuls} compteur(s) non nul(s) — voir les "
                 "AVERTISSEMENTS en tete de rapport."
                 if non_nuls else
                 "Les huit compteurs sont a zero.")
              + "</p>")
    def _valeur_html(c: CompteurDiag) -> str:
        # ⚠️ Contrat de conception : chiffres tabulaires, et couleur
        # SEMANTIQUE uniquement — non nul = attention (var(--al), deja
        # utilisee ailleurs dans ce meme rapport pour ce role), jamais une
        # couleur decorative.
        couleur = ";color:var(--al);font-weight:600" if c.valeur else ""
        style = f' style="font-variant-numeric:tabular-nums{couleur}"'
        unite = f" {_e(c.unite)}" if c.unite else ""
        return f"<span class='n'{style}>{c.valeur}{unite}</span>"

    lignes = [[_e(c.nom), _valeur_html(c), _e(c.description)]
             for c in diag.compteurs]
    return entete + _table(["compteur", "valeur", "ce qu'il signifie"], lignes)


def _section_experimental(donnees: DonneesRun) -> str:
    """Vue SEPAREE du compartiment experimental — EF-954.

    On declare ce qui a ete vu, et surtout ce qui n'en a PAS ete fait.
    """
    if not donnees.nb_experimentales:
        contenu = ("aucune trame experimentale dans ce log.")
    else:
        types = ", ".join(sorted(f"{protocole.nom_type(t)} (0x{t:02x})"
                                 for t in donnees.types_experimentaux))
        contenu = (f"{donnees.nb_experimentales} trame(s) experimentale(s) "
                   f"presente(s) : {types}. Leur contenu n'a PAS ete decode et "
                   "n'alimente aucune grandeur de ce rapport.")
    return ("<div class='exp'><p>" + _e(contenu) + "</p>"
            "<p class='note'>CDC §2.10 — cloison unidirectionnelle (EF-951) : "
            "aucune fonction etablie ne consomme, meme transitivement, une "
            "sortie experimentale. En quarantaine : ordres de roue, de moteur "
            "et d'ondulation, vitesse de roue, rapport mesure, patinage, rayon "
            "effectif. Aucune de ces grandeurs n'apparait ailleurs dans ce "
            "document, et aucune ne peut lever d'alerte (EF-953).</p></div>")


def _section_annexe(params: ParametresRapport, rho: Mesure,
                    masse: Mesure, inertiel: SerieInertielle | None) -> str:
    lignes = [
        ["densite de l'air retenue", _e(rho.texte())],
        ["masse retenue", _mention_estimation(masse)],
        ["bande de retro-extrapolation",
         f"{format_nombre(params.bande_retro_ms[0], 2)} – "
         f"{format_nombre(params.bande_retro_ms[1], 1)} m/s"],
        ["cadence de la fusion",
         f"{format_nombre(params.cadence_fusion_hz, 0)} Hz"],
        ["gel du recalage de cap (EF-606b)",
         f"|a_lat| > {format_nombre(params.accel_lat_gel_cap_ms2, 1)} m/s²"],
        ["echelle accelerometre",
         f"{format_nombre(params.echelles.accel_lsb_par_g, 0)} LSB/g"],
        ["echelle gyroscope",
         f"{format_nombre(params.echelles.gyro_lsb_par_degs, 0)} LSB/(°/s)"],
    ]
    if inertiel is not None:
        d = inertiel.diagnostic
        lignes += [
            ["estimateur — predictions", str(d["predictions"])],
            ["estimateur — recalages vitesse / gravite / cap",
             f"{d['maj_vitesse']} / {d['maj_gravite']} / {d['maj_cap']}"],
            ["estimateur — rejets de porte", str(d["rejets_porte"])],
            ["estimateur — innovation vitesse max",
             format_nombre(float(d["innovation_vitesse_max"]), 3) + " m/s"],
            ["estimateur — sain", "oui" if inertiel.sain else "<b>NON</b>"],
        ]
    definitions = (
        "<h3>Definitions employees</h3><ul class='av'>"
        "<li><b>instant zero</b> : origine CONVENTIONNELLE obtenue en ajustant "
        "sur v(t), dans la bande de vitesse indiquee, un modele de lancement a "
        "montee en poussee finie (acceleration montant lineairement jusqu'a un "
        "palier, puis palier), puis en resolvant v = 0. Ce n'est pas l'instant "
        "physique du premier mouvement ; c'est une reference construite pour ne "
        "PAS dependre de l'agressivite du lancement, donc comparable d'un run a "
        "l'autre (EF-809b). Quand la montee en poussee est passee sous la bande, "
        "les donnees ne la resolvent plus : le rapport l'annonce dans la carte "
        "de l'instant zero, et l'incertitude publiee couvre alors l'ecart de "
        "convention au lieu de le masquer.</li>"
        "<li><b>index de remplissage de l'enveloppe</b> : mediane des rayons "
        "par secteur angulaire divisee par le rayon maximal. Vaut 1 pour une "
        "enveloppe isotrope. C'est un index defini ici, pas une grandeur "
        "physique.</li>"
        "<li><b>adherence utilisee</b> : maximum du module (a_long, a_lat). "
        "Elle ne dit rien de l'adherence DISPONIBLE : on ne mesure que ce qu'on "
        "a demande au pneu.</li>"
        "<li><b>niveau de perturbation EM</b> : ecart-type du module du champ "
        "par fenetre, normalise par sa mediane sur le run. Sans unite, sans "
        "etalonnage (EF-615).</li>"
        "<li><b>estimation</b> : deux origines distinctes portent ce meme mot "
        "ici. (a) une grandeur ISSUE D'UN MODELE (CdA, C_rr, la vitesse "
        "atteignable...) : si le modele est faux, le nombre est faux, et "
        "l'intervalle affiche ne couvre que le bruit de mesure, pas l'erreur "
        "de modele. (b) une SAISIE DE CONFIGURATION dont l'incertitude est "
        "DECLAREE par l'operateur plutot que mesuree par la carte (la masse, "
        "tant qu'elle n'est pas pesee) : voir la section « Ce qui est "
        "ESTIME, pas mesure ». Le motif affiche a cote de chaque valeur "
        "precise toujours laquelle des deux s'applique.</li></ul>")
    return _table(["reglage", "valeur"], lignes) + definitions


def generer_rapport(donnees: DonneesRun, chemin: Path,
                    params: ParametresRapport | None = None,
                    terrain: Terrain | None = None,
                    departs_a_comparer: Sequence[Depart] = (),
                    segment_roue_libre_impose: tuple[float, float] | None = None
                    ) -> Path:
    """Genere le rapport HTML autonome et rend son chemin — CDC EF-801.

    Le fichier produit est entierement autonome : CSS inline, graphiques en SVG
    genere, aucune ressource externe, aucun script. Il reste lisible dans dix
    ans sans reseau, ce qui est la seule definition utile de « archive ».

    Toutes les sections s'auto-desactivent proprement quand leur source manque
    (EX-08) : un log sans magnetometre produit un rapport complet ou la section
    A13 dit pourquoi elle est vide.
    """
    params = params or ParametresRapport()
    serie = serie_gnss(donnees, params)
    inertiel = fusion_inertielle(donnees, params)
    rho = densite_air(donnees)
    masse = masse_kg(donnees)
    pointe = vitesse_de_pointe(serie, params)
    origine = instant_zero(serie, params)
    profil = profil_distance(serie, origine, params)
    segment = segment_roue_libre(donnees, segment_roue_libre_impose)
    aero = identifier_aero(serie, rho, masse, segment, params)
    puissance = puissance_et_vitesse_atteignable(serie, aero, rho, masse,
                                                 pointe, params)
    bilan_est = bilan_estimations(donnees, masse, aero)
    traj = trajectoire_droite(inertiel, serie, params)
    gg = diagramme_gg(inertiel, params)
    tours = analyser_tours(serie, terrain, params)
    a13 = correlations_em(donnees, params)
    lien = bilan_lien(donnees)
    diag = bilan_diag(donnees)
    evts = bilan_evenements(donnees)
    # `traj` est calcule plus haut : il porte le controle croise EF-606, qui
    # doit remonter en tete de rapport et pas seulement dans sa propre section.
    alertes = avertissements(donnees, inertiel, serie, traj)

    est_touring = (donnees.profil == 1
                   or (terrain is not None and terrain.type == "circuit"))

    parties = [
        "<!DOCTYPE html><html lang='fr'><head><meta charset='utf-8'>",
        "<meta name='viewport' content='width=device-width,initial-scale=1'>",
        f"<title>{_e(params.titre)}</title><style>{_CSS}</style></head><body>",
        "<main>",
        f"<h1>{_e(params.titre)}</h1>",
        f"<p class='sub'>{_e(donnees.source or 'flux en memoire')} — "
        "rapport genere par pc/rapport.py (CDC EF-801). Toute grandeur non "
        "fiable est marquee comme telle ou absente.</p>",
    ]

    parties.append("<h2>Ce qui peut rendre ces chiffres faux</h2>")
    if alertes:
        parties.append("<div class='bandeau'><ul class='av'>"
                       + "".join(f"<li>{_e(a)}</li>" for a in alertes)
                       + "</ul></div>")
    else:
        parties.append("<p class='note'>aucune reserve detectee sur "
                       "l'integrite du log, les sources ou l'estimateur. Les "
                       "reserves propres a chaque grandeur restent affichees "
                       "avec elle.</p>")

    parties.append("<h2>Identite du run</h2>")
    parties.append(_section_identite(donnees))

    parties.append("<h2>Ce qui est ESTIME, pas mesure — CDC EF-613</h2>")
    parties.append(_section_estimations(bilan_est))

    if est_touring:
        parties.append("<h2>Touring — tours, secteurs, adherence</h2>")
        parties.append(_section_touring(tours, gg, traj, params))
        parties.append("<h2>Cinematique</h2>")
        parties.append(_section_speedrun(donnees, serie, pointe, origine,
                                         profil, aero, puissance, traj, params))
    else:
        parties.append("<h2>Speedrun — les reponses</h2>")
        parties.append(_section_speedrun(donnees, serie, pointe, origine,
                                         profil, aero, puissance, traj, params))
        if gg is not None:
            parties.append("<h2>Adherence utilisee</h2>")
            parties.append("<div class='grille2'>"
                           + _carte("Adherence UTILISEE", gg.mu_utilise)
                           + _carte("Index de remplissage",
                                    gg.taux_remplissage) + "</div>")
            parties.append(svg_nuage(gg.a_long_g, gg.a_lat_g, "Diagramme g-g",
                                     "a latérale (g)", "a longitudinale (g)",
                                     (gg.angles_rad, gg.enveloppe_g)))

    parties.append("<h2>Quelque chose a-t-il casse ? — evenements</h2>")
    parties.append(_table(
        ["t (s)", "evenement", "gravite", "valeur a", "valeur b", "seuil",
         "drapeaux", "reserve"],
        [[format_nombre(e.t_s, 3), _e(e.nom), _e(e.gravite),
          f"<span class='n'>{e.valeur_a}</span>",
          f"<span class='n'>{e.valeur_b}</span>",
          f"<span class='n'>{e.seuil}</span>",
          _e(e.drapeaux), _e(e.reserve)] for e in evts]))

    parties.append("<h2>Le lien a-t-il tenu ?</h2>")
    parties.append("<div class='grille2'>"
                   + _carte("Taux de perte de trames", lien.taux_perte,
                            lien.note)
                   + _carte("Trames recues",
                            Mesure(lien.trames_recues, "", None, "mesuree",
                                   "", 0))
                   + _carte("CRC faux",
                            Mesure(lien.crc_faux, "", None, "mesuree", "", 0))
                   + _carte("Resynchronisations",
                            Mesure(lien.resynchronisations, "", None,
                                   "mesuree", "", 0))
                   + "</div>")

    parties.append("<h2>Renoncements, pertes et refus — CDC ENF-306</h2>")
    parties.append(_section_diag(diag))

    parties.append("<h2>A13 — le GNSS decroche-t-il a cause de "
                   "l'electronique ou de la geometrie ?</h2>")
    parties.append(_section_a13(a13, params))

    if departs_a_comparer:
        parties.append("<h2>Comparaison des departs — EF-809b</h2>")
        parties.append(comparer_departs(departs_a_comparer))

    parties.append("<h2>Compartiment experimental — vue separee (EF-954)</h2>")
    parties.append(_section_experimental(donnees))

    parties.append("<h2>Annexe — reglages et definitions</h2>")
    parties.append(_section_annexe(params, rho, masse, inertiel))

    parties.append("<footer>Decodage et estimation par libairc.so via "
                   "pc/protocole.py : le PC lit avec exactement le meme code "
                   "que la carte ecrit. Aucun decodeur ni estimateur n'est "
                   "reimplemente en Python.</footer>")
    parties.append("</main></body></html>")

    chemin = Path(chemin)
    chemin.parent.mkdir(parents=True, exist_ok=True)
    chemin.write_text("\n".join(parties), encoding="utf-8")
    return chemin


# ===========================================================================
#  Auto-verification — un run synthetique, de bout en bout
# ===========================================================================

def _run_synthetique(cda: float = 0.05, c_rr: float = 0.02,
                     masse_kg_: float = 5.0, rho: float = 1.20,
                     jerk_s: float = 0.15, a_max: float = 22.0,
                     puissance_w: float = 6000.0,
                     t_lever_s: float = 8.0, duree_s: float = 14.0,
                     cadence_accel_hz: int = 1000,
                     cadence_gyro_hz: int = 500,
                     incert_masse_pmille: int | None = None) -> bytes:
    """Fabrique un log binaire plausible, ENCODE PAR LE NOYAU COMMUN.

    Les cadences sont volontairement differentes des cadences nominales du
    projet : le rapport doit les RELIRE dans les blocs (EF-101c / EX-08) et non
    les supposer. C'est ce que verifie l'auto-test.

    `incert_masse_pmille` : si fourni, une trame AIRC_T_INCERT (CDC EF-613)
    est emise juste apres l'en-tete, comme le fait le firmware reel depuis
    `journal.cpp`. `None` (par defaut) n'emet AUCUNE trame INCERT — c'est le
    cas d'un firmware anterieur a EF-613, et c'est le comportement historique
    de cette fonction : les auto-verifications qui ne passent pas ce
    parametre continuent donc de couvrir ce cas-la.
    """
    pas = 1e-4
    n = int(duree_s / pas)
    t = np.arange(n) * pas
    v = np.zeros(n)
    a = np.zeros(n)
    for i in range(1, n):
        # Montee en couple limitee par le jerk, puis par la puissance.
        if t[i] < t_lever_s:
            plafond = a_max * min(1.0, t[i] / jerk_s)
            traction = min(plafond,
                           puissance_w / (masse_kg_ * max(v[i - 1], 0.5)))
        else:
            traction = 0.0
        resistance = (0.5 * rho * cda * v[i - 1] ** 2
                      + c_rr * masse_kg_ * G_MS2) / masse_kg_
        a[i - 1] = traction - resistance
        v[i] = max(0.0, v[i - 1] + a[i - 1] * pas)
    a[-1] = a[-2]

    sortie = bytearray()
    seq = 0

    def emettre(remplir, type_trame):
        nonlocal seq
        tr = protocole.nouvelle_trame()
        tr.type = type_trame
        tr.sequence = seq & 0xFFFF
        seq += 1
        remplir(tr)
        sortie.extend(protocole.encoder_trame(tr))

    def hdr(tr):
        h = tr.u.entete
        h.version_format = protocole.FORMAT_VERSION
        h.profil_vehicule = 0
        h.modele_dyn_gnss_confirme = 1
        h.cadence_accel_hz = cadence_accel_hz
        h.cadence_gyro_hz = cadence_gyro_hz
        h.cadence_gnss_hz = 10
        h.cadence_baro_hz = 10
        h.cadence_magneto_hz = 200
        h.masse_g = int(masse_kg_ * 1000)
        h.diametre_pneu_um = 110000
        h.rapport_final_x1000 = 2500
        h.pression_depart_pa = 101325
        h.temperature_depart_cdeg = 2000
        h.humidite_depart_pmille = 500
        h.crc_config = 0xDEADBEEF
        h.sources_presentes = 0x3F
    emettre(hdr, protocole.T_HDR)

    if incert_masse_pmille is not None:
        def incert(tr):
            i = tr.u.incert
            i.masse_g_pmille = incert_masse_pmille
            i.diametre_pneu_um_pmille = 0
            i.rapport_final_x1000_pmille = 0
        emettre(incert, protocole.T_INCERT)

    # --- GNSS a 10 Hz ------------------------------------------------------
    for k in range(int(duree_s * 10)):
        tk = k / 10.0
        i = min(int(tk / pas), n - 1)

        def g(tr, tk=tk, i=i):
            x = tr.u.gnss
            x.t0_us = int(tk * 1e6)
            x.vitesse_nord_mms = int(round(v[i] * 1000))
            x.vitesse_est_mms = 0
            x.route_mdeg = 0
            x.precision_vit_mms = 50
            x.nb_satellites = 14
            x.type_fix = 3
            x.cn0_moyen_dbhz = int(44 - 6 * min(v[i] / 90.0, 1.0))
            x.latitude_udeg = 45000000
            x.longitude_udeg = 5000000
            x.precision_horiz_cm = 150
        emettre(g, protocole.T_GNSS)

    # --- blocs inertiels ---------------------------------------------------
    for cadence, type_trame, faire in (
            (cadence_accel_hz, protocole.T_ACC, "acc"),
            (cadence_gyro_hz, protocole.T_GYR, "gyr"),
            (200, protocole.T_MAG, "mag")):
        par_bloc = 40
        total = int(duree_s * cadence)
        for debut in range(0, total, par_bloc):
            nb = min(par_bloc, total - debut)

            def b(tr, debut=debut, nb=nb, cadence=cadence, faire=faire):
                x = tr.u.bloc
                x.t0_us = int(debut / cadence * 1e6)
                x.cadence_hz = cadence
                x.nb_echantillons = nb
                for j in range(nb):
                    tj = (debut + j) / cadence
                    i = min(int(tj / pas), n - 1)
                    if faire == "acc":
                        x.x[j] = int(round(a[i] / G_MS2 * 2048))
                        x.y[j] = 0
                        x.z[j] = -2048          # au repos a plat : (0, 0, -g)
                    elif faire == "gyr":
                        x.x[j] = 0
                        x.y[j] = 0
                        x.z[j] = 0
                    else:
                        # champ de base + composante croissante avec la
                        # traction : c'est le courant moteur qu'on voit.
                        base = 500 + 300 * (a[i] > 0.5)
                        x.x[j] = int(base + 40 * math.sin(60 * tj))
                        x.y[j] = int(base * 0.5)
                        x.z[j] = int(base * 0.2)
            emettre(b, type_trame)

    # --- environnement, systeme -------------------------------------------
    for k in range(int(duree_s * 10)):
        def e(tr, k=k):
            x = tr.u.env
            x.t0_us = int(k / 10.0 * 1e6)
            # p et T choisis pour donner exactement rho ~ 1,20 kg/m3
            x.pression_pa = 100000
            x.temperature_cdeg = 2000
            x.humidite_pmille = 400
        emettre(e, protocole.T_ENV)

    # --- marques encadrant le segment de roue libre ------------------------
    for instant in (t_lever_s + 0.3, duree_s - 0.3):
        def m(tr, instant=instant):
            x = tr.u.evenement
            x.t0_us = int(instant * 1e6)
            x.type = protocole.EVT_MARQUE
            x.gravite = 0
        emettre(m, protocole.T_EVT)

    def pied(tr):
        p = tr.u.pied
        p.duree_us = int(duree_s * 1e6)
        p.nb_trames_ecrites = seq
        p.fin_normale = 1
    emettre(pied, protocole.T_PIED)
    return bytes(sortie)


def _auto_verification() -> None:
    """Assertions parlantes sur un run synthetique complet."""
    params = ParametresRapport()
    octets = _run_synthetique()
    analyseur = protocole.Analyseur()
    donnees = lire_trames(analyseur.alimenter(octets), analyseur.stats,
                          "auto-test")

    # --- le log est integralement relu par le noyau commun ----------------
    assert donnees.entete is not None, "en-tete non decodee"
    assert donnees.pied is not None, "pied non decode"
    assert analyseur.stats.crc_faux == 0
    assert analyseur.stats.malformees == 0
    # EX-08 : les cadences sont relues, pas supposees.
    assert donnees.entete["cadence_accel_hz"] == 1000
    assert set(donnees.sources_observees()) == {
        "accel", "gyro", "magneto", "gnss", "env"}

    serie = serie_gnss(donnees, params)
    assert serie is not None and len(serie) > 100

    # --- vitesse de pointe : jamais un nombre nu ---------------------------
    pointe = vitesse_de_pointe(serie, params)
    assert pointe.vitesse.disponible
    assert pointe.vitesse.sigma is not None, "une pointe sans sigma est un piege"
    assert 40.0 < pointe.vitesse.valeur < 120.0, pointe.vitesse.valeur

    # --- EF-809b : t0 INVARIANT a l'agressivite du lancement ---------------
    # Deux departs de meme origine physique mais de jerk tres different.
    d_doux = lire_trames(protocole.Analyseur().alimenter(
        _run_synthetique(jerk_s=1.2)), None, "doux")
    d_brutal = lire_trames(protocole.Analyseur().alimenter(
        _run_synthetique(jerk_s=0.05)), None, "brutal")
    t_doux = instant_zero(serie_gnss(d_doux, params), params)
    t_brutal = instant_zero(serie_gnss(d_brutal, params), params)
    assert t_doux.t0.disponible and t_brutal.t0.disponible
    ecart = abs(t_doux.t0.valeur - t_brutal.t0.valeur)
    assert ecart < 0.10, (
        f"retro-extrapolation non invariante : {ecart * 1000:.0f} ms d'ecart "
        "entre un depart doux et un depart brutal — c'est exactement le defaut "
        "qu'EF-809b interdit")
    # Mesure au 2026-08-04 : 13 ms. L'ancien ajustement lineaire donnait
    # 512 ms, et un ajustement d'ordre 2 encore 380 ms.

    # ⚠️ Deux points ne prouvent pas une invariance : ils prouvent que la
    # methode marche sur deux points. On balaie donc toute la plage
    # d'agressivite, ET on passe par la zone difficile — celle ou la montee en
    # poussee dure quelques periodes GNSS seulement, donc ou elle est a la
    # limite de ce que 10 Hz permet de voir. C'est la que toute methode de
    # retro-extrapolation se degrade, et c'est donc la qu'il faut regarder.
    origines = []
    for jerk in (0.05, 0.10, 0.15, 0.20, 0.30, 0.50, 0.80, 1.20, 2.00):
        d_jerk = lire_trames(protocole.Analyseur().alimenter(
            _run_synthetique(jerk_s=jerk, t_lever_s=4.0, duree_s=5.0)),
            None, f"jerk {jerk}")
        o_jerk = instant_zero(serie_gnss(d_jerk, params), params)
        assert o_jerk.t0.disponible, (jerk, o_jerk.t0.motif)
        assert o_jerk.t0.sigma is not None, "une origine sans sigma est un piege"
        origines.append(o_jerk)
        if o_jerk.montee_s is None:
            # ENF-306 : le mode degrade est ANNONCE...
            assert "NON RESOLUE" in o_jerk.methode, o_jerk.methode
            # ...son incertitude COUVRE l'ecart de convention (l'origine
            # physique injectee vaut zero)...
            assert abs(o_jerk.t0.valeur) <= o_jerk.t0.sigma, (
                f"jerk {jerk} : origine a {o_jerk.t0.valeur * 1000:.0f} ms "
                f"annoncee a +/- {o_jerk.t0.sigma * 1000:.0f} ms — une "
                "incertitude qui ne couvre pas son propre ecart de convention "
                "est un mensonge")
            # ...et la convention est UNILATERALE : ne supposant aucune montee,
            # elle ne peut pas placer l'origine avant l'origine physique.
            assert o_jerk.t0.valeur >= -o_jerk.t0.sigma, o_jerk.t0.valeur
        else:
            assert "identifiee" in o_jerk.methode, o_jerk.methode
    etendue = (max(o.t0.valeur for o in origines)
               - min(o.t0.valeur for o in origines))
    assert etendue < 0.10, (
        f"instant zero non invariant sur le balayage d'agressivite : "
        f"{etendue * 1000:.0f} ms d'etendue. L'origine physique est la meme "
        "pour tous ces runs ; toute etendue est donc de la convention pure, et "
        "elle se retrouverait telle quelle dans la comparaison des departs.")
    # Mesure au 2026-08-04 : 66 ms sur ce balayage, 80 ms sur un balayage de
    # 49 agressivites de 0,02 a 2,5 s. Ce residu N'EST PAS un defaut
    # d'ajustement : il vient des runs dont la montee en poussee dure moins de
    # deux periodes GNSS (jerk <= 0,18 s ici). Pour ceux-la la degenerescence
    # decrite dans `instant_zero` est exacte — le Doppler seul ne peut pas les
    # departager — et l'ecart residuel vaut au plus la moitie de la montee non
    # vue, soit 0,18/2 = 90 ms. C'est bien ce qu'on observe, et c'est pourquoi
    # chacun de ces runs annonce son mode degrade et une incertitude qui le
    # couvre (assertions ci-dessus). Descendre sous cette barre demanderait un
    # GNSS plus rapide ou l'inertiel, pas un meilleur ajustement.

    # --- EF-613 : une integration sur segment ecrete est REFUSEE ----------
    origine = instant_zero(serie, params)
    profil = profil_distance(serie, origine, params)
    assert profil is not None and not profil.integration_refusee
    assert profil.jalons[100.0].disponible

    sale = lire_trames(protocole.Analyseur().alimenter(octets), None, "sale")
    for tr in sale.gnss[20:30]:
        tr["qualite"] |= protocole.Q_ECRETE
    serie_sale = serie_gnss(sale, params)
    profil_sale = profil_distance(serie_sale, instant_zero(serie_sale, params),
                                  params)
    assert profil_sale is not None
    assert not profil_sale.jalons[100.0].disponible, (
        "une integration sur un segment ecrete DOIT etre refusee (EF-613)")
    assert "ECRETE" in profil_sale.jalons[100.0].motif

    # --- EF-609 : CdA et C_rr retrouves, avec intervalle -------------------
    rho = densite_air(donnees)
    masse = masse_kg(donnees)
    assert rho.disponible and 1.1 < rho.valeur < 1.3, rho.texte()
    segment = segment_roue_libre(donnees)
    assert segment is not None and "marque" in segment.origine
    aero = identifier_aero(serie, rho, masse, segment, params)
    assert aero.cda.disponible, aero.cda.motif
    bornes = aero.cda.intervalle()
    assert bornes[0] <= 0.05 <= bornes[1], (
        f"CdA injecte 0,0500 hors de l'intervalle identifie "
        f"[{bornes[0]:.4f}, {bornes[1]:.4f}]")

    # --- EF-613 : une masse SAISIE ne se presente JAMAIS comme mesuree,
    # meme sans AIRC_T_INCERT — c'est exactement le defaut que cette tache
    # corrige : une estimation +/- 12 % traitee comme une pesee au gramme.
    assert masse.fiabilite == "estimee", (
        "une masse issue de la configuration, sans preuve qu'elle a ete "
        f"pesee, ne doit jamais se dire 'mesuree' (EF-613) ; obtenu : "
        f"{masse.fiabilite}")
    assert "EF-613" in masse.motif or "declar" in masse.motif.lower()
    assert masse.sigma is None, (
        "sans AIRC_T_INCERT, l'ampleur de l'incertitude de la masse n'est "
        "PAS connue : lui inventer un sigma serait le meme defaut inverse")
    # ... et ce firmware ancien N'ALIMENTE PAS le budget d'incertitude de CdA
    # avec une masse dont il ne connait pas l'ampleur (distinct de 0 %).
    assert aero.rel_sigma_masse is None, (
        "l'incertitude de masse ne doit pas etre traitee comme NULLE quand "
        "elle est seulement INCONNUE (EF-613)")
    assert "PAS quantifiee" in aero.reserve or "pas quantifiee" in aero.reserve

    # --- EF-613 : masse DECLAREE avec une incertitude (12 %, cas de
    # config/vehicule-A.cfg) — elle devient une ESTIMATION CHIFFREE, et cette
    # incertitude DOIT elargir l'intervalle de CdA, pas rester ignoree.
    octets_incert = _run_synthetique(incert_masse_pmille=120)
    donnees_incert = lire_trames(protocole.Analyseur().alimenter(octets_incert),
                                 None, "incert-12pct")
    assert donnees_incert.incertitude is not None
    assert donnees_incert.incertitude["masse_g_pmille"] == 120
    masse_i = masse_kg(donnees_incert)
    assert masse_i.fiabilite == "estimee"
    assert masse_i.sigma is not None
    assert abs(masse_i.sigma - masse_i.valeur * 0.12) < 1e-9, masse_i.sigma
    assert "12" in masse_i.motif and "non pes" in masse_i.motif, masse_i.motif

    serie_i = serie_gnss(donnees_incert, params)
    rho_i = densite_air(donnees_incert)
    segment_i = segment_roue_libre(donnees_incert)
    aero_i = identifier_aero(serie_i, rho_i, masse_i, segment_i, params)
    assert aero_i.cda.disponible
    assert aero_i.rel_sigma_masse is not None
    assert abs(aero_i.rel_sigma_masse - 0.12) < 1e-9
    assert aero_i.cda.sigma > aero.cda.sigma, (
        "declarer 12 % d'incertitude sur la masse DOIT elargir l'intervalle "
        f"de CdA (sans : {aero.cda.sigma:.5f}, avec : {aero_i.cda.sigma:.5f})"
        " — sinon la propagation EF-613 n'est pas reellement branchee")

    # --- masse pesee (incertitude declaree NULLE) : redevient 'mesuree' ----
    octets_pesee = _run_synthetique(incert_masse_pmille=0)
    donnees_pesee = lire_trames(protocole.Analyseur().alimenter(octets_pesee),
                                None, "pesee")
    masse_p = masse_kg(donnees_pesee)
    assert masse_p.fiabilite == "mesuree", (
        "une incertitude declaree NULLE (masse pesee) doit redevenir "
        "'mesuree', distinct d'une simple absence de declaration")
    assert masse_p.sigma is None

    # --- bilan_estimations : le cout est CHIFFRE, et la priorite le nomme --
    bilan_i = bilan_estimations(donnees_incert, masse_i, aero_i)
    lignes_masse = [p for p in bilan_i.parametres if "masse" in p.nom]
    assert len(lignes_masse) == 1
    ligne_masse = lignes_masse[0]
    assert ligne_masse.incertitude_pct == 12.0, ligne_masse.incertitude_pct
    assert ligne_masse.facteur_reduction is not None \
        and ligne_masse.facteur_reduction > 1.0
    # ⚠️ le facteur est RECALCULE ici, independamment du code de production,
    # pour verifier le calcul plutot que de faire confiance a son propre
    # resultat (« verifie le facteur, ne le recopie pas »).
    rel_sans_masse = math.hypot(aero_i.rel_sigma_pente, aero_i.rel_sigma_rho)
    rel_avec_masse = math.hypot(rel_sans_masse, aero_i.rel_sigma_masse)
    facteur_attendu = rel_avec_masse / rel_sans_masse
    assert abs(ligne_masse.facteur_reduction - facteur_attendu) < 1e-9
    assert "diviserait" in ligne_masse.cout_texte
    assert "PRIORITE DE MESURE" in bilan_i.priorite
    assert "masse" in bilan_i.priorite.lower()

    autres = [p for p in bilan_i.parametres if "masse" not in p.nom]
    assert len(autres) == 2, "diametre du pneu ET rapport final doivent apparaitre"
    for p in autres:
        assert p.facteur_reduction is None, (
            f"{p.nom} n'est consomme par aucun calcul : lui inventer un cout "
            "chiffre serait un mensonge")
        assert "aucune grandeur" in p.cout_texte

    # --- rendu : la mention est VISIBLE dans le HTML, pas en note cachee ---
    import tempfile
    with tempfile.TemporaryDirectory() as rep:
        cible = Path(rep) / "avec_incert.html"
        generer_rapport(donnees_incert, cible, params)
        page_incert = cible.read_text(encoding="utf-8")
    assert "Ce qui est ESTIME" in page_incert
    assert "non pes" in page_incert
    assert "PRIORITE DE MESURE" in page_incert
    assert "diviserait" in page_incert

    # --- ENF-306 : sans masse, on refuse au lieu de deviner ----------------
    sans_masse = lire_trames(protocole.Analyseur().alimenter(octets), None, "")
    sans_masse.entete = dict(sans_masse.entete, masse_g=0)
    m0 = masse_kg(sans_masse)
    assert not m0.disponible and "A_MESURER" in m0.motif
    aero0 = identifier_aero(serie, rho, m0, segment, params)
    assert not aero0.cda.disponible
    p0 = puissance_et_vitesse_atteignable(serie, aero0, rho, m0, pointe, params)
    assert not p0.vitesse_atteignable.disponible, (
        "sans masse, la vitesse atteignable DOIT etre absente, pas plausible")

    # --- EF-612c : prediction et ecart, avec intervalle --------------------
    puissance = puissance_et_vitesse_atteignable(serie, aero, rho, masse,
                                                 pointe, params)
    assert puissance.vitesse_atteignable.disponible, puissance.puissance.motif
    assert puissance.vitesse_atteignable.sigma is not None
    assert puissance.ecart_a_la_pointe.disponible
    assert "W mecaniques" in puissance.puissance.unite  # EF-620

    # --- Mesure : impossible d'afficher un nombre nu -----------------------
    absente = Mesure.absente("m/s", "capteur muet")
    assert absente.texte().startswith("indisponible —")
    assert absente.intervalle() is None
    try:
        Mesure.absente("m/s", "")
    except ValueError:
        pass
    else:
        raise AssertionError("une mesure absente sans motif doit etre refusee")

    # --- fusion inertielle : le meme C que l'embarque ---------------------
    inertiel = fusion_inertielle(donnees, params)
    assert inertiel is not None and inertiel.t_s.size > 100
    assert inertiel.diagnostic["predictions"] > 0
    assert inertiel.diagnostic["maj_vitesse"] > 0

    # --- A13 : correlation publiee AVEC son n et son intervalle -----------
    a13 = correlations_em(donnees, params)
    assert a13 is not None and len(a13.correlations) == 3
    for c in a13.correlations:
        if c.r.disponible:
            assert c.r.sigma is not None, (
                "une correlation sans intervalle sur peu de fenetres est un "
                "chiffre trompeur")
            assert -1.0 <= c.r.valeur <= 1.0

    # --- EF-951 : rien d'experimental ne remonte --------------------------
    assert donnees.nb_experimentales == 0

    # --- rendu : HTML autonome, sans aucune ressource externe -------------
    import tempfile
    with tempfile.TemporaryDirectory() as rep:
        cible = Path(rep) / "rapport.html"
        departs = [preparer_depart(d_doux, params, "depart doux"),
                   preparer_depart(d_brutal, params, "depart brutal")]
        generer_rapport(donnees, cible, params,
                        departs_a_comparer=[d for d in departs if d])
        page = cible.read_text(encoding="utf-8")
    assert page.startswith("<!DOCTYPE html>")
    for interdit in ("http://", "https://", "<script", "src=", "@import",
                     "url("):
        assert interdit not in page, f"ressource externe detectee : {interdit}"
    assert "<svg" in page
    # Les reponses attendues sont bien la.
    for attendu in ("Quelle vitesse de pointe", "Temps sur 1 000 m",
                    "ATTEIGNABLE", "Ecart a la vitesse atteinte",
                    "restee droite", "evenements", "A13",
                    "Compartiment experimental"):
        assert attendu in page, f"section manquante : {attendu}"
    # EF-804b / EF-809b : aucun texte prescriptif.
    for prescriptif in ("tu devrais", "il faut freiner", "conseil :",
                        "recommande de"):
        assert prescriptif not in page.lower(), (
            f"texte prescriptif interdit : {prescriptif}")

    # --- un log amputé se traite sans erreur (EX-08) ----------------------
    ampute = lire_trames(protocole.Analyseur().alimenter(octets), None, "ampute")
    ampute.magneto.clear()
    ampute.env.clear()
    ampute.entete = None
    with tempfile.TemporaryDirectory() as rep:
        cible = Path(rep) / "ampute.html"
        generer_rapport(ampute, cible, params)
        page = cible.read_text(encoding="utf-8")
    assert "A13 indisponible" in page
    assert "en-tete de run absente" in page

    # --- EF-606 : les reserves CONSULTENT le controle croise ---------------
    #
    # ⚠️ Garde-fou du defaut suivant : `avertissements()` ne consultait jamais
    # `trajectoire_droite()`. Sur `defaut-derive-biais-gyro.bin`, les deux
    # estimateurs de derive divergeaient de 2 058° — et le rapport affichait
    # « aucune reserve detectee », parce que `inertiel.sain` restait vrai. Un
    # filtre qui n'a pas diverge n'est pas un filtre qui a raison.
    serie_v = serie_gnss(donnees, params)
    inert_v = fusion_inertielle(donnees, params)

    # a) un desaccord au-dela du seuil DOIT remonter en tete de rapport.
    class _TrajFactice:
        desaccord_max_deg = params.desaccord_derive_deg * 10.0
    res = avertissements(donnees, inert_v, serie_v, _TrajFactice())
    assert any("EF-606" in r for r in res), (
        "un desaccord des deux estimateurs de derive doit produire une reserve "
        f"en tete de rapport ; obtenu : {res}")

    # b) un desaccord sous le seuil n'en produit PAS : une reserve permanente
    #    ne se lit plus.
    class _TrajSaine:
        desaccord_max_deg = params.desaccord_derive_deg / 10.0
    assert not any("EF-606" in r for r in
                   avertissements(donnees, inert_v, serie_v, _TrajSaine())), \
        "un accord des deux estimateurs ne doit produire aucune reserve EF-606"

    # c) le controle NON EFFECTUE (vitesse toujours sous le seuil de cap) est
    #    annonce : « pas de desaccord mesure » n'est pas « pas de desaccord ».
    class _TrajMuette:
        desaccord_max_deg = None
    assert any("NON EFFECTUE" in r for r in
               avertissements(donnees, inert_v, serie_v, _TrajMuette())), \
        "un controle croise non effectue doit etre annonce (ENF-306)"

    # d) ⚠️ un appelant qui OMET `traj` doit etre denonce, pas servi en
    #    silence : l'omission est precisement la forme qu'avait le defaut.
    assert any("NON CONSULTE" in r for r in
               avertissements(donnees, inert_v, serie_v)), \
        ("omettre le controle croise EF-606 doit lever une reserve explicite, "
         "sinon l'omission redevient invisible (ENF-306)")

    # --- ENF-306 / D9 : les huit compteurs de renoncement sont RESTITUES ---
    #
    # ⚠️ Garde-fou du defaut D9 : ces compteurs sont incrementes correctement
    # cote firmware depuis l'origine, mais AUCUN lecteur ne les affichait —
    # ils mouraient dans la RAM a chaque redemarrage. Cette section verifie
    # que la chaine complete (trame -> DonneesRun.diag -> bilan_diag ->
    # avertissements() -> HTML) restitue bien un compteur non nul, et que
    # l'ABSENCE de releve ne se confond jamais avec un zero mesure.

    # a) run sans aucune trame DIAG : absence explicite, pas un zero muet.
    diag_absent = bilan_diag(donnees)
    assert not diag_absent.disponible
    assert "PAS la preuve" in diag_absent.motif or "pas la preuve" in \
        diag_absent.motif.lower()
    assert not any(c.valeur for c in diag_absent.compteurs)  # tuple vide

    def _trame_diag(seq: int, **champs) -> bytes:
        tr = protocole.nouvelle_trame()
        tr.type = protocole.T_DIAG
        tr.sequence = seq & 0xFFFF
        d = tr.u.diag
        d.t0_us = champs.get("t0_us", 0)
        d.nb_renoncements_spi = champs.get("nb_renoncements_spi", 0)
        d.nb_renoncements_wire = champs.get("nb_renoncements_wire", 0)
        d.nb_cmd_perdues = champs.get("nb_cmd_perdues", 0)
        d.nb_refus_occupation_chaud = champs.get("nb_refus_occupation_chaud", 0)
        d.nb_refus_occupation_froid = champs.get("nb_refus_occupation_froid", 0)
        d.nb_reports_evenement = champs.get("nb_reports_evenement", 0)
        d.nb_creneaux_manques = champs.get("nb_creneaux_manques", 0)
        d.attente_evenement_max_us = champs.get("attente_evenement_max_us", 0)
        return protocole.encoder_trame(tr)

    # b) deux releves cumulatifs : bilan_diag doit garder le PLUS RECENT
    #    (le plus grand t0_us), pas le premier ni une somme.
    octets_diag = (octets
                  + _trame_diag(50000, t0_us=1_000_000, nb_renoncements_spi=1)
                  + _trame_diag(50001, t0_us=2_000_000, nb_renoncements_spi=3,
                                nb_cmd_perdues=1, nb_creneaux_manques=2,
                                attente_evenement_max_us=45_000))
    donnees_diag = lire_trames(protocole.Analyseur().alimenter(octets_diag),
                               None, "avec-diag")
    assert len(donnees_diag.diag) == 2, "les deux releves DIAG doivent survivre"
    bilan = bilan_diag(donnees_diag)
    assert bilan.disponible
    assert bilan.t0_us == 2_000_000, "le releve le plus RECENT doit etre retenu"
    valeurs = {c.nom: c.valeur for c in bilan.compteurs}
    assert valeurs["renoncements SPI"] == 3, (
        "cumul du dernier releve attendu (3), pas du premier (1) ni une "
        f"somme (4) : obtenu {valeurs['renoncements SPI']}")
    assert valeurs["commandes perdues"] == 1
    assert valeurs["creneaux manques"] == 2
    assert valeurs["attente max. avant emission d'un evenement"] == 45_000
    # les compteurs NON incrementes restent a zero, publies comme tels.
    assert valeurs["renoncements I2C (Wire)"] == 0
    assert valeurs["refus d'emission — voie CHAUD"] == 0

    # c) un compteur non nul DOIT apparaitre dans les AVERTISSEMENTS, pas
    #    seulement dans le tableau dedie (exigence explicite de la tache).
    serie_diag = serie_gnss(donnees_diag, params)
    inertiel_diag = fusion_inertielle(donnees_diag, params)
    resa = avertissements(donnees_diag, inertiel_diag, serie_diag, None)
    assert any("renoncements SPI" in r and "3" in r for r in resa), (
        f"un compteur SPI non nul (3) doit remonter dans les avertissements "
        f"en tete de rapport ; obtenu : {resa}")
    assert any("creneaux manques" in r for r in resa)
    # un compteur resté a zero (renoncements Wire) ne doit PAS polluer les
    # avertissements : ce serait la meme faute inverse (crier sur du sain).
    assert not any("renoncements I2C" in r for r in resa)

    # d) rendu HTML : le nombre chiffre traverse jusqu'a la page, et le run
    #    "propre" (sans trame DIAG) affiche l'ABSENCE, jamais un zero muet.
    import tempfile
    with tempfile.TemporaryDirectory() as rep:
        cible = Path(rep) / "avec_diag.html"
        generer_rapport(donnees_diag, cible, params)
        page_diag = cible.read_text(encoding="utf-8")
    assert "Renoncements, pertes et refus" in page_diag
    assert "renoncements SPI" in page_diag and ">3<" in page_diag
    assert "creneaux manques" in page_diag

    with tempfile.TemporaryDirectory() as rep:
        cible = Path(rep) / "sans_diag.html"
        generer_rapport(donnees, cible, params)
        page_sans = cible.read_text(encoding="utf-8")
    assert "Renoncements, pertes et refus" in page_sans
    assert "aucune trame DIAG" in page_sans, (
        "un log sans releve DIAG doit afficher l'ABSENCE, jamais un zero qui "
        "se confondrait avec une mesure (ENF-306)")

    print("auto-verification de pc/rapport.py : toutes les assertions passent")


if __name__ == "__main__":
    _auto_verification()
