"""AI_RC — serveur du dashboard temps reel.

CDC EF-708 a EF-710 : latence percue < 100 ms, affichage permanent de la
vitesse, de l'armement, du log, de la qualite du fix, de la qualite du lien et
des alertes actives ; delta-time dominant en profil touring.

PRINCIPES DE CE FICHIER
-----------------------
1. **Aucun decodeur, aucun estimateur ecrit ici.** Tout passe par
   `pc/protocole.py`, qui charge `libairc.so` — le meme code que celui qui
   encode a bord (CDC EX-02). Ce module n'est qu'un *presentateur*.

2. **Aucun nombre plausible en sortie d'une entree qui ne le permet pas.**
   Chaque grandeur publiee porte un triplet `valeur / validite / raisons`
   (CDC EF-613). Une source absente, une trame perimee ou un drapeau de
   qualite leve produisent `valeur = None` ou une validite degradee
   EXPLICITE, jamais un zero ni la derniere valeur connue presentee comme
   courante (CDC ENF-306).

3. **La donnee brute n'est ni bornee ni filtree** (CDC ENF-301). Le serveur
   n'applique aucun seuil statistique a la donnee : il relaie les drapeaux
   emis a bord.

4. **Cloison experimentale** (CDC §2.10, EF-951 a EF-955). Les trames dont le
   bit 0x80 est arme sont routees vers un objet distinct, publiees dans un
   espace de noms JSON distinct (`experimental`), prefixees `exp_`, et ne
   peuvent lever aucune alerte. Le bloc d'auto-verification en fin de fichier
   le VERIFIE au lieu de le promettre.

5. **Zero dependance.** Bibliotheque standard uniquement (plus `cffi` via
   `protocole`). Ce programme doit demarrer sur un portable au bord d'une
   piste, sans reseau, sans installation.

TRANSPORT
---------
Pas de websocket : `http.server` en HTTP/1.1 avec connexions persistantes et
**attente longue** (`long polling`). Le client demande l'etat « plus recent que
la version N » ; le serveur ne repond que lorsqu'il y a du neuf, ou au bout du
delai de garde. Le delai d'acheminement est donc celui de la boucle de
lecture, pas celui d'une periode de scrutation. Le serveur mesure et publie
ce delai (`latence_ms`) : EF-708 devient verifiable, pas affirme.

`latence_ms` mesure UN SEUL segment, celui que ce programme possede : de
l'instant ou les octets sont lus sur la source a l'instant ou l'etat qui les
contient est publie (lot d'envoi + decapsulation COBS + decodage + ingestion).
Ce n'est NI l'age de la donnee la plus fraiche (c'est `liaison.silence_ms`, et
il est borne par la cadence d'emission du vehicule, pas par le PC), NI le
trajet HTTP (mesure par `pc/banc_performance.py` §5, ~0,5 ms au p50), NI le
temps de rendu du navigateur (la page mesure son propre « AGE AFFICHAGE »).
Voir le bloc ⚠️ de `EtatDashboard.ingerer` : confondre ces segments a deja
produit une alerte fausse.

UTILISATION
-----------
    python serveur.py --source /dev/ttyACM0 --bauds 921600
    python serveur.py --source fifo:/tmp/airc.fifo
    python serveur.py --source tcp:192.168.1.50:5555
    python serveur.py --verifier          # auto-verification seule
"""

from __future__ import annotations

import argparse
import errno
import json
import logging
import math
import os
import select
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, field, replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from itertools import islice
from pathlib import Path
from typing import Any, Iterable, Sequence

# ---------------------------------------------------------------------------
# Import de l'interface figee
#
# Le dashboard vit dans pc/dashboard/, protocole.py dans pc/. On insere le
# parent du paquet plutot que de dupliquer quoi que ce soit.
# ---------------------------------------------------------------------------

_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))

import protocole as proto  # noqa: E402  (apres ajustement de sys.path)
import cobs               # noqa: E402  (meme ajustement de sys.path)

RACINE_LOGICIEL = _RACINE_PC.parent
DOSSIER_CONFIG = RACINE_LOGICIEL / "config"
PAGE_PAR_DEFAUT = Path(__file__).resolve().parent / "page.html"

journal = logging.getLogger("airc.dashboard")

# ---------------------------------------------------------------------------
# Constantes physiques et de conversion
# ---------------------------------------------------------------------------

MS_VERS_KMH = 3.6
G_NORMALE_MS2 = 9.80665          # CODATA, identique a la convention du firmware

# WGS84 — utilisees pour la projection locale de la trajectoire.
WGS84_A_M = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

# Niveaux d'alerte — CDC EF-701. L'ordre est celui de la severite croissante.
NIVEAU_STATUS = "STATUS"
NIVEAU_ADVISORY = "ADVISORY"
NIVEAU_CAUTION = "CAUTION"
NIVEAU_WARNING = "WARNING"
ORDRE_NIVEAUX = {NIVEAU_STATUS: 0, NIVEAU_ADVISORY: 1,
                 NIVEAU_CAUTION: 2, NIVEAU_WARNING: 3}

# Gravite portee par une trame EVT (airc_trames.h : 0 info .. 3 warning).
NIVEAU_PAR_GRAVITE = {0: NIVEAU_STATUS, 1: NIVEAU_ADVISORY,
                      2: NIVEAU_CAUTION, 3: NIVEAU_WARNING}

PROFIL_SPEEDRUN = 0
PROFIL_TOURING = 1
NOMS_PROFIL = {PROFIL_SPEEDRUN: "A - speedrun", PROFIL_TOURING: "B - touring"}
NOMS_MODE_LOG = {0: "rafale", 1: "continu"}
NOMS_MODE_RADIO = {0: "classique", 1: "max", 2: "balise"}

# Etats systeme — baseline.md §1.4.
#
# ATTENTION : le codage NUMERIQUE de `etat_systeme` n'est PAS fige dans
# airc_trames.h a ce jour. Cette table est donc une CONFIGURATION, surchargeable
# par le fichier de configuration ([etats] 3 = ARME), et une valeur absente de
# la table est affichee « ETAT INCONNU (n) » — jamais devinee.
NOMS_ETAT_DEFAUT = {
    0: "BOOT",
    1: "STAND",
    2: "VEILLE",
    3: "SOMMEIL",
    4: "ARME",
    5: "RUN",
    6: "REFROIDISSEMENT",
}
# Etats consideres « en piste » : c'est la seule information dont les regles
# d'inhibition par phase (CDC EF-703) ont besoin.
ETATS_EN_PISTE_DEFAUT = ("ARME", "RUN")

NOMS_TYPE_FIX = {
    0: "aucun fix",
    1: "reserve",
    2: "2D",
    3: "3D",
    4: "3D + estime",
    5: "temps seul",
}

NOMS_EVENEMENT = {
    proto.EVT_DEBUT_RUN: "debut de run",
    proto.EVT_FIN_RUN: "fin de run",
    proto.EVT_IMPACT: "impact",
    proto.EVT_DECOLLAGE: "decollage",
    proto.EVT_ATTERRISSAGE: "atterrissage",
    proto.EVT_TONNEAU: "tonneau",
    proto.EVT_ECRETAGE: "ecretage capteur",
    proto.EVT_FIX_PERDU: "fix GNSS perdu",
    proto.EVT_DEFAUT_SYS: "defaut systeme",
    proto.EVT_MARQUE: "marque pilote",
    proto.EVT_CHANGE_ETAT: "changement d'etat",
    proto.EVT_ENDORMISSEMENT: "endormissement annonce",
    proto.EVT_ENCOCHE_PUISSANCE: "encoche de puissance",
}

# Action suggeree par type d'evenement — CDC EF-702 : « une alerte sans action
# suggeree est refusee ». Table de DONNEES, surchargeable ([actions] dans le
# fichier de regles).
ACTIONS_EVENEMENT_DEFAUT = {
    proto.EVT_IMPACT: "arreter le run, inspecter le vehicule avant de repartir",
    proto.EVT_DECOLLAGE: "lever le pied a l'approche de la bosse au tour suivant",
    proto.EVT_ATTERRISSAGE: "verifier la tenue des fixations au prochain arret",
    proto.EVT_TONNEAU: "arreter le run, remettre le vehicule sur ses roues",
    proto.EVT_ECRETAGE: "grandeurs derivees refusees sur ce segment ; "
                        "augmenter la pleine echelle du capteur",
    proto.EVT_FIX_PERDU: "vitesse et trajectoire non fiables ; "
                         "degager la vue du ciel avant le prochain run",
    proto.EVT_DEFAUT_SYS: "consulter l'onglet SYSTEME, ne pas armer avant "
                          "d'avoir compris",
    proto.EVT_ENDORMISSEMENT: "reveiller la carte avant le prochain run",
    proto.EVT_ENCOCHE_PUISSANCE: "aucune action immediate ; a rejuger apres coup "
                                 "(constat sans cause attribuee)",
    proto.EVT_DEBUT_RUN: "aucune action",
    proto.EVT_FIN_RUN: "aucune action",
    proto.EVT_MARQUE: "aucune action",
    proto.EVT_CHANGE_ETAT: "aucune action",
}

# Libelle des drapeaux de qualite — CDC ENF-301. Ils SIGNALENT, ils ne
# corrigent pas : le dashboard les affiche tels quels.
NOMS_QUALITE = [
    (proto.Q_ECRETE, "ECRETE"),
    (proto.Q_HORS_BORNES, "HORS_BORNES"),
    (proto.Q_FIGE, "FIGE"),
    (proto.Q_SAUT, "SAUT"),
    (proto.Q_DEFAUT_TEMPOREL, "DEFAUT_TEMPOREL"),
    (proto.Q_FIX_DEGRADE, "FIX_DEGRADE"),
    (proto.Q_SATURE, "SATURE"),
    (proto.Q_SOURCE_ABSENTE, "SOURCE_ABSENTE"),
    (proto.Q_EXPERIMENTAL, "EXPERIMENTAL"),
]

# Validites publiees. « perime » et « degrade » ne sont PAS des nuances de
# style : ils changent le rendu et interdisent la lecture au premier coup d'oeil.
V_VALIDE = "valide"
V_DEGRADE = "degrade"
V_PERIME = "perime"
V_INVALIDE = "invalide"
V_INDISPONIBLE = "indisponible"


def libelles_qualite(drapeaux: int) -> list[str]:
    """Rend la liste des drapeaux de qualite armes dans `drapeaux`.

    Un bit inconnu de cette table est rendu tel quel (`BIT_0x0200`) plutot
    qu'ignore : un drapeau ajoute au firmware ne doit pas disparaitre du
    dashboard en silence (CDC ENF-306).
    """
    restants = int(drapeaux)
    noms: list[str] = []
    for bit, nom in NOMS_QUALITE:
        if restants & bit:
            noms.append(nom)
            restants &= ~bit
    bit = 1
    while restants:
        if restants & bit:
            noms.append(f"BIT_0x{bit:04X}")
            restants &= ~bit
        bit <<= 1
    return noms


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

def lire_cfg(chemin: Path) -> dict[str, dict[str, str]]:
    """Lit le sous-ensemble pauvre de TOML utilise par tout le projet.

    Meme grammaire que les fichiers de `config/` : `[section]`, `cle = valeur`,
    `#` en commentaire. Aucun tableau, aucune imbrication — pour rester
    editable a la main au stand (CDC EX-13) et analysable sans allocation
    cote firmware.

    Leve `ValueError` sur une ligne non conforme : un fichier de configuration
    partiellement compris est plus dangereux qu'un fichier refuse.
    """
    sections: dict[str, dict[str, str]] = {}
    courante: dict[str, str] = sections.setdefault("", {})
    for numero, ligne_brute in enumerate(
            chemin.read_text(encoding="utf-8").splitlines(), start=1):
        ligne = ligne_brute.split("#", 1)[0].strip()
        if not ligne:
            continue
        if ligne.startswith("[") and ligne.endswith("]"):
            courante = sections.setdefault(ligne[1:-1].strip(), {})
            continue
        if "=" not in ligne:
            raise ValueError(f"{chemin}:{numero} : ligne non conforme : {ligne_brute!r}")
        cle, valeur = ligne.split("=", 1)
        courante[cle.strip()] = valeur.strip()
    return sections


@dataclass
class Reglages:
    """Tous les parametres reglables du dashboard.

    Rien de ce qui suit n'est en dur dans le corps du code : un seuil ecrit en
    dur est un seuil qu'on ne peut pas corriger au bord de la piste.
    """

    # --- reseau ---------------------------------------------------------
    hote: str = "127.0.0.1"          # localhost par defaut : au bord d'une
                                     # piste on n'expose rien sans le demander
    port: int = 8770
    attente_longue_ms: int = 5000    # delai de garde de l'attente longue
    periode_min_envoi_ms: int = 25   # borne haute de cadence d'envoi : 40 Hz.
                                     # 25 ms << 100 ms de budget EF-708, et
                                     # cela borne la charge CPU du portable.

    # --- fraicheur ------------------------------------------------------
    # Une donnee est « perimee » au-dela de N periodes de sa source. N = 5
    # tolere quatre trames manquantes d'affilee sans crier, ce qui arrive
    # normalement sur une liaison radio.
    facteur_peremption: float = 5.0
    peremption_min_ms: float = 300.0     # plancher : evite de crier a 10 Hz
    silence_liaison_ms: float = 1500.0   # au-dela : plus rien n'est courant
    budget_latence_ms: float = 100.0     # CDC EF-708

    # --- conversion capteur --------------------------------------------
    # ATTENTION : la pleine echelle de l'accelerometre n'est PAS dans l'en-tete
    # de run (airc_trames.h). Sans ce facteur, AUCUNE valeur en g n'est publiee
    # — on ne devine pas une echelle, on refuse le calcul (CDC EF-613).
    # Pour le QMI8658 en +/- 16 g sur 16 bits signes :
    #     16000 mg / 32768 LSB = 0,48828125 mg/LSB
    accel_mg_par_lsb: float | None = None

    # --- affichage ------------------------------------------------------
    vitesse_pleine_echelle_kmh: float = 400.0   # profil A : 350 km/h vise
    vitesse_pleine_echelle_touring_kmh: float = 200.0
    gg_pleine_echelle_g: float = 3.0
    gg_hz_max: float = 200.0        # decimation des points envoyes au client.
                                    # L'ENVELOPPE, elle, est calculee sur TOUS
                                    # les echantillons : on decime le rendu,
                                    # jamais la mesure.
    gg_secteurs: int = 36           # 36 secteurs = 10 deg
    capacite_points_gg: int = 4000
    capacite_points_trajectoire: int = 30000
    capacite_evenements: int = 200
    duree_alerte_evenement_s: float = 30.0

    # --- qualite GNSS ---------------------------------------------------
    fix_minimal: int = 3                 # 3D exige pour une vitesse etablie
    precision_vitesse_max_mms: int = 500  # 0,5 m/s : au-dela le Doppler ne
                                          # tient plus le budget d'incertitude
    precision_horiz_max_cm: int = 500     # 5 m

    # --- energie et systeme --------------------------------------------
    seuil_autonomie_caution_pct: int = 20   # CDC EF-257
    seuil_autonomie_warning_pct: int = 10
    capacite_pack_mah: float | None = None  # sans elle : autonomie en % seul
    seuil_tampon_caution_pct: int = 85
    seuil_cpu_advisory_pct: int = 90
    seuil_marge_pile_warning_pct: int = 20  # CDC ENF-105
    seuil_pertes_caution_pmille: float = 50.0
    seuil_crc_advisory_pmille: float = 10.0
    ecart_sequence_max: int = 1000   # au-dela, on parle de resynchronisation,
                                     # pas de paquets perdus

    # --- tables surchargeables -----------------------------------------
    noms_etat: dict[int, str] = field(
        default_factory=lambda: dict(NOMS_ETAT_DEFAUT))
    etats_en_piste: tuple[str, ...] = ETATS_EN_PISTE_DEFAUT
    actions_evenement: dict[int, str] = field(
        default_factory=lambda: dict(ACTIONS_EVENEMENT_DEFAUT))

    # --- tracabilite ----------------------------------------------------
    # Renseigne par `charger_reglages` : ce qui a ete lu, et ce qui ne l'a pas
    # ete. Affiche dans l'onglet SYSTEME (CDC ENF-306).
    origine: list[str] = field(default_factory=list)
    avertissements: list[str] = field(default_factory=list)

    def peremption_ms(self, cadence_hz: float | None) -> float:
        """Age au-dela duquel une donnee cesse d'etre presentee comme courante.

        Derivee de la cadence REELLE relue dans l'en-tete de run (CDC EF-101c,
        EX-08) et non d'une cadence supposee : changer la cadence a bord ne
        doit pas transformer le dashboard en menteur.
        """
        if not cadence_hz or cadence_hz <= 0.0:
            return self.silence_liaison_ms
        return max(self.peremption_min_ms,
                   self.facteur_peremption * 1000.0 / float(cadence_hz))


def _convertir(valeur: str, gabarit: Any) -> Any:
    """Convertit une valeur texte du .cfg selon le type du defaut."""
    if isinstance(gabarit, bool):
        return valeur.strip().lower() in ("1", "vrai", "true", "oui")
    if isinstance(gabarit, int) and not isinstance(gabarit, bool):
        return int(valeur)
    if isinstance(gabarit, float):
        return float(valeur)
    return valeur


def charger_reglages(chemin: Path | None) -> Reglages:
    """Construit les reglages, en partant des defauts et en appliquant le .cfg.

    Un fichier absent n'est PAS une erreur (le dashboard doit demarrer sur un
    portable nu), mais il est ANNONCE : `avertissements` remonte jusqu'a
    l'ecran. Une cle inconnue est signalee et non ignoree — une faute de frappe
    dans un seuil est exactement le genre de silence qui coute un run.
    """
    reglages = Reglages()
    if chemin is None:
        reglages.origine.append("valeurs par defaut du code")
        return reglages
    if not chemin.exists():
        reglages.origine.append("valeurs par defaut du code")
        reglages.avertissements.append(
            f"fichier de reglages absent : {chemin} — valeurs par defaut")
        return reglages

    sections = lire_cfg(chemin)
    reglages.origine.append(str(chemin))
    champs = {c: getattr(reglages, c) for c in reglages.__dataclass_fields__}

    for cle, valeur in sections.get("dashboard", {}).items():
        if cle not in champs or cle in ("origine", "avertissements",
                                        "noms_etat", "actions_evenement",
                                        "etats_en_piste"):
            reglages.avertissements.append(
                f"{chemin} : cle inconnue dans [dashboard] : {cle}")
            continue
        gabarit = champs[cle]
        try:
            if gabarit is None:            # champs optionnels : float ou vide
                converti: Any = float(valeur) if valeur else None
            else:
                converti = _convertir(valeur, gabarit)
        except ValueError:
            reglages.avertissements.append(
                f"{chemin} : valeur illisible pour {cle} : {valeur!r}")
            continue
        setattr(reglages, cle, converti)

    for cle, valeur in sections.get("etats", {}).items():
        try:
            reglages.noms_etat[int(cle)] = valeur
        except ValueError:
            reglages.avertissements.append(
                f"{chemin} : [etats] cle non numerique : {cle}")
    if "en_piste" in sections.get("phases", {}):
        reglages.etats_en_piste = tuple(
            m.strip() for m in sections["phases"]["en_piste"].split("|") if m.strip())
    for cle, valeur in sections.get("actions", {}).items():
        try:
            reglages.actions_evenement[int(cle)] = valeur
        except ValueError:
            reglages.avertissements.append(
                f"{chemin} : [actions] cle non numerique : {cle}")

    return reglages


# ---------------------------------------------------------------------------
# Alertes — CDC EF-701 a EF-707
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Alerte:
    """Une alerte active.

    CDC EF-702 : trois elements obligatoires — message court, cause MESUREE,
    action suggeree. Le constructeur REFUSE une alerte incomplete : une alerte
    sans action est un bruit qui apprend au pilote a ignorer le bandeau.
    """

    identifiant: str
    niveau: str
    message: str
    cause: str
    action: str
    source: str = "dashboard"
    occurrence: int = 0          # incremente a chaque nouvelle apparition :
                                 # un acquittement ne vaut que pour l'occurrence
                                 # acquittee (CDC EF-705)
    debut_monotone: float = 0.0

    def __post_init__(self) -> None:
        if self.niveau not in ORDRE_NIVEAUX:
            raise ValueError(f"niveau d'alerte inconnu : {self.niveau!r}")
        if not self.message.strip():
            raise ValueError("alerte sans message court (CDC EF-702)")
        if not self.cause.strip():
            raise ValueError("alerte sans cause mesuree (CDC EF-702)")
        if not self.action.strip():
            raise ValueError("alerte sans action suggeree — refusee (CDC EF-702)")
        if self.identifiant.startswith("exp_"):
            # CDC EF-953 : une fonction experimentale ne leve jamais d'alerte.
            raise ValueError(
                "une grandeur experimentale ne peut pas lever d'alerte (EF-953)")

    def cle_acquittement(self) -> str:
        return f"{self.identifiant}#{self.occurrence}"

    def en_dict(self, maintenant: float, acquittees: set[str]) -> dict[str, Any]:
        return {
            "id": self.identifiant,
            "niveau": self.niveau,
            "message": self.message,
            "cause": self.cause,
            "action": self.action,
            "source": self.source,
            "depuis_s": round(max(0.0, maintenant - self.debut_monotone), 1),
            "acquittee": self.cle_acquittement() in acquittees,
            "cle": self.cle_acquittement(),
        }


# ---------------------------------------------------------------------------
# Anneau versionne — envoi incremental des traces
# ---------------------------------------------------------------------------

class Anneau:
    """File bornee dont chaque element porte un index global monotone.

    Le client renvoie l'index recu ; le serveur ne reemet que la suite. Une
    trajectoire de 30 000 points ne traverse donc le reseau qu'une fois.

    Si le client a pris trop de retard, `depuis` le dit (`reinitialiser`) au
    lieu d'envoyer un morceau qui aurait l'air continu : un trou dans une
    trajectoire ne doit pas ressembler a une ligne droite.
    """

    def __init__(self, capacite: int) -> None:
        if capacite <= 0:
            raise ValueError("capacite d'anneau nulle")
        self._elements: deque = deque(maxlen=capacite)
        self._premier_index = 0
        self._prochain_index = 0

    def ajouter(self, element: Any) -> None:
        if len(self._elements) == self._elements.maxlen:
            self._premier_index += 1
        self._elements.append(element)
        self._prochain_index += 1

    def __len__(self) -> int:
        return len(self._elements)

    @property
    def prochain_index(self) -> int:
        return self._prochain_index

    def dernier(self) -> Any | None:
        return self._elements[-1] if self._elements else None

    def depuis(self, index: int | None) -> tuple[int, list, bool]:
        """Rend `(index_de_depart, elements, reinitialiser)`."""
        if index is None or index < self._premier_index or index > self._prochain_index:
            return self._premier_index, list(self._elements), True
        decalage = index - self._premier_index
        return index, list(islice(self._elements, decalage, None)), False


# ---------------------------------------------------------------------------
# Etat experimental — CDC §2.10, cloison unidirectionnelle
# ---------------------------------------------------------------------------

class EtatExperimental:
    """Reservoir des trames du compartiment experimental.

    CDC EF-951 : la cloison est unidirectionnelle. Cet objet est ECRIT par
    l'ingestion et LU uniquement par `instantane()`, qui range son contenu dans
    une cle JSON distincte. Aucune methode de `EtatDashboard` ne le consulte
    pour produire une grandeur etablie, et aucune alerte n'en sort (EF-953).

    CDC EF-952 : toutes les cles publiees portent le prefixe `exp_`.

    Les charges de `exp_SPECTRE` et `exp_ORDRE` n'ont pas de structure figee
    dans `airc_trames.h` : elles ne sont donc PAS interpretees ici. On publie
    ce qu'on sait (type, cadence d'arrivee, taille, sequence) et on le dit.
    """

    def __init__(self) -> None:
        self.compteurs: dict[int, int] = {}
        self.dernier_par_type: dict[int, dict[str, Any]] = {}
        self.total = 0

    def ingerer(self, trame: dict[str, Any], reception_monotone: float) -> None:
        type_trame = int(trame["type"])
        if not proto.est_experimental(type_trame):
            raise AssertionError(
                "trame etablie routee vers le compartiment experimental")
        self.compteurs[type_trame] = self.compteurs.get(type_trame, 0) + 1
        self.total += 1
        self.dernier_par_type[type_trame] = {
            "exp_type": f"0x{type_trame:02X}",
            "exp_nom": trame.get("nom", "?"),
            "exp_sequence": int(trame.get("sequence", 0)),
            "exp_longueur_octets": int(trame.get("longueur", 0)),
            "exp_reception_monotone": reception_monotone,
        }

    def instantane(self, maintenant: float) -> dict[str, Any]:
        """Rend l'espace de noms experimental — CDC EF-954 et EF-955."""
        lignes = []
        for type_trame, dernier in sorted(self.dernier_par_type.items()):
            ligne = dict(dernier)
            ligne["exp_recues"] = self.compteurs.get(type_trame, 0)
            ligne["exp_age_ms"] = round(
                (maintenant - ligne.pop("exp_reception_monotone")) * 1000.0, 1)
            ligne["exp_charge"] = "non interpretee — format non fige"
            ligne["exp_drapeau"] = "HORS_DOMAINE"   # CDC EF-956 : jamais de
                                                    # sortie sans drapeau
            lignes.append(ligne)
        return {
            "exp_total_trames": self.total,
            "exp_lignes": lignes,
            "exp_avertissement": (
                "COMPARTIMENT EXPERIMENTAL — CDC §2.10. Ces grandeurs ne "
                "levent aucune alerte, n'alimentent aucune fonction etablie "
                "et ne doivent servir a aucune decision."),
        }


# ---------------------------------------------------------------------------
# Etat du dashboard
# ---------------------------------------------------------------------------

@dataclass
class _Datee:
    """Une trame et l'instant monotone de sa reception au sol."""
    trame: dict[str, Any]
    reception: float


class EtatDashboard:
    """Etat courant publie par le serveur. Sur, du point de vue des fils.

    Il est alimente par un seul fil (le lecteur) et lu par les fils HTTP.
    Toutes les mutations passent par `_condition`, qui sert aussi de reveil
    pour l'attente longue : c'est ce qui donne la latence de EF-708 sans
    scrutation.
    """

    def __init__(self, reglages: Reglages) -> None:
        self.reglages = reglages
        self._condition = threading.Condition(threading.Lock())
        self._version = 0

        # --- derniere trame connue par famille ---
        self._entete: dict[str, Any] | None = None
        #: Releve AIRC_T_INCERT (CDC EF-613) — incertitude RELATIVE, en
        #: pour-mille, des trois grandeurs vehicule de l'en-tete. `None` sur
        #: un firmware anterieur a ce type : une ABSENCE, jamais un zero
        #: (voir `pc/rapport.py.DonneesRun.incertitude`, meme convention).
        self._incertitude: dict[str, Any] | None = None
        self._pied: dict[str, Any] | None = None
        self._gnss: _Datee | None = None
        self._sys: _Datee | None = None
        #: Trames radio condensees (CDC EF-302/EF-304, defauts D2/D3) — la
        #: SEULE chose que la voiture emet sur la liaison. Decodees par
        #: `protocole.deserialiser_chaud/froid` (donc par `libairc.so`), jamais
        #: par un `struct.unpack` ecrit ici : `protocole._lire_chaud/_froid`
        #: sont la seule source de verite pour cette charge.
        self._chaud: _Datee | None = None
        self._froid: _Datee | None = None
        self._battement: _Datee | None = None
        self._env: _Datee | None = None
        self._diag: _Datee | None = None
        self._acc: _Datee | None = None
        self._gyr: _Datee | None = None
        self._mag: _Datee | None = None
        self._derniere_reception: float | None = None
        self._debut_monotone = time.monotonic()

        # --- traces ---
        self._traj = Anneau(reglages.capacite_points_trajectoire)
        self._gg = Anneau(reglages.capacite_points_gg)
        self._gg_courant: dict[str, Any] | None = None
        self._enveloppe = [0.0] * reglages.gg_secteurs
        self._gg_points_ecretes = 0
        self._gg_points_retenus = 0
        self._origine_geo: tuple[float, float] | None = None

        # --- comptage de liaison ---
        self._sequence_precedente: int | None = None
        self._paquets_manquants = 0
        self._desordres_sequence = 0
        self._trames_recues = 0
        self._types_inconnus: dict[int, int] = {}
        self._stats = proto.Statistiques()

        # --- alertes ---
        self._evenements: deque = deque(maxlen=reglages.capacite_evenements)
        self._alertes_evenement: dict[str, Alerte] = {}
        self._alertes_externes: dict[str, Alerte] = {}
        self._occurrences: dict[str, int] = {}
        self._debuts_alertes: dict[str, float] = {}
        self._precedemment_actives: set[str] = set()
        self._acquittees: set[str] = set()

        # --- injections externes (voir les docstrings des publier_*) ---
        self._delta_time: dict[str, Any] = {
            "valeur_s": None,
            "validite": V_INDISPONIBLE,
            "raisons": ["analyse de tours absente : le delta-time exige la "
                        "geometrie declaree du terrain (CDC EF-608)"],
            "reference": None,
            "secteur": None,
        }
        self._lien: dict[str, Any] | None = None

        # --- cloison experimentale ---
        self._exp = EtatExperimental()

        # --- latence de la chaine de presentation (EF-708) ---
        # `None` tant qu'aucun lot n'a ete publie avec son instant de lecture :
        # une latence non mesuree est INCONNUE, pas nulle. Un 0,0 initial
        # aurait ete un chiffre parfaitement lisible et parfaitement faux —
        # il aurait affirme « chaine instantanee » avant la premiere trame.
        self._latence_ms: float | None = None
        self._latence_raison: str | None = (
            "aucun lot ingere : la latence de la chaine n'est pas encore mesuree")

    # -- reveil ------------------------------------------------------------

    def _marquer_change(self) -> None:
        """Incremente la version et reveille les attentes longues."""
        self._version += 1
        self._condition.notify_all()

    def attendre(self, version_vue: int, delai_s: float) -> None:
        """Bloque tant que la version n'a pas depasse `version_vue`.

        C'est le coeur de EF-708 : le client n'attend pas un tic d'horloge, il
        est reveille par l'arrivee de la donnee.
        """
        echeance = time.monotonic() + delai_s
        with self._condition:
            while self._version <= version_vue:
                restant = echeance - time.monotonic()
                if restant <= 0.0:
                    return
                self._condition.wait(restant)

    @property
    def version(self) -> int:
        with self._condition:
            return self._version

    # -- ingestion ---------------------------------------------------------

    def ingerer(self, trames: Sequence[tuple[dict[str, Any], int]],
                stats: proto.Statistiques,
                maintenant: float | None = None,
                instant_lecture: float | None = None) -> None:
        """Absorbe le lot de trames rendu par `protocole.Analyseur.alimenter`.

        `stats` est recopie tel quel : les compteurs de l'analyseur sont la
        seule mesure honnete de la qualite du lien tant que la charge de la
        trame LIEN n'est pas figee.

        `instant_lecture` est l'instant monotone auquel les octets de la PLUS
        ANCIENNE trame encore en attente ont ete lus sur la source (voir
        `Lecteur.run`). C'est l'origine de la latence de la chaine. Il est
        facultatif : un appelant qui alimente des trames fabriquees (bancs,
        auto-verification) n'a pas d'instant de lecture a declarer, et la
        latence reste alors INCONNUE — jamais supposee nulle.

        ⚠️ CE QUE `latence_ms` MESURE, ET LE PIEGE QU'IL A TENDU.
        Jusqu'ici `latence_ms` etait recalcule dans `instantane()` comme
        `maintenant - self._derniere_reception`, c'est-a-dire l'AGE DE LA
        DONNEE LA PLUS FRAICHE — exactement, au caractere pres, la formule
        deja publiee sous son vrai nom dans `_liaison()["silence_ms"]`. Une
        meme mesure portait donc deux noms, dont un faux, et c'est le faux
        qui etait compare au budget EF-708.
        Consequence mesuree le 2 septembre 2026, radio etablie : le vehicule
        emettait une rafale FROID+LIEN a 5,07 Hz (76 + 76 trames en 15 s,
        sequences appariees), soit une arrivee toutes les 197 ms. L'age de la
        donnee la plus fraiche vaut alors 0 juste apres une rafale et 197 ms
        juste avant la suivante. Le dashboard a donc annonce « LATENCE
        DASHBOARD HORS BUDGET — 198 ms contre 100 ms (EF-708) » et conseille
        « fermer les autres onglets ; reduire la cadence d'affichage ».
        Les 198 ms n'etaient pas une latence : c'etait la PERIODE D'EMISSION
        DU VEHICULE, que le portable ne peut ni causer ni corriger. Reproduit
        a l'identique par le point 22 de l'auto-verification : par le chemin
        reel du client (attente longue), la meme chaine mesure 0 ms.
        La latence est donc mesuree ici, a la publication, sur le seul segment
        que ce programme possede : lecture des octets -> etat publie. Ce qui
        s'ecoule AVANT (cadence d'emission, trajet radio) n'est pas de la
        latence de dashboard ; ce qui reste APRES (HTTP, rendu) est mesure
        ailleurs — voir l'en-tete du fichier.
        """
        if maintenant is None:
            maintenant = time.monotonic()
        with self._condition:
            self._stats = stats
            for trame, resultat in trames:
                self._ingerer_une(trame, resultat, maintenant)
            self._derniere_reception = maintenant if trames else self._derniere_reception
            if trames:
                self._mesurer_latence_chaine(instant_lecture)
                self._marquer_change()

    def _mesurer_latence_chaine(self, instant_lecture: float | None) -> None:
        """Date la publication et en deduit la latence du segment possede.

        L'instant de publication est pris ICI, apres le decodage et
        l'ingestion du lot : la mesure englobe donc l'attente dans le lot
        d'envoi (`periode_min_envoi_ms`), la decapsulation COBS et le decodage
        — les trois seuls postes sur lesquels un reglage du PC agit.

        Un `instant_lecture` posterieur a la publication est physiquement
        impossible sur une horloge monotone : plutot que de le ramener a zero
        (ce qui publierait « chaine instantanee », plausible et faux), on
        refuse la mesure et on DIT pourquoi — CDC ENF-306.
        """
        if instant_lecture is None:
            self._latence_ms = None
            self._latence_raison = (
                "aucun instant de lecture declare par l'appelant : trames "
                "fabriquees (banc ou auto-verification), pas lues sur une "
                "source — la latence de la chaine n'est pas mesurable")
            return
        ecart_ms = (time.monotonic() - instant_lecture) * 1000.0
        if ecart_ms < 0.0:
            self._latence_ms = None
            self._latence_raison = (
                f"instant de lecture incoherent ({-ecart_ms:.1f} ms dans le "
                "futur) : mesure refusee plutot que ramenee a zero")
            return
        self._latence_ms = ecart_ms
        self._latence_raison = None

    def _ingerer_une(self, trame: dict[str, Any], resultat: int,
                     maintenant: float) -> None:
        type_trame = int(trame["type"])
        self._trames_recues += 1
        self._compter_sequence(int(trame.get("sequence", 0)))

        # CDC EF-951 : la cloison se teste AVANT tout le reste, sur le bit de
        # type, donc sans avoir a comprendre la charge. Aucune trame
        # experimentale ne peut atteindre le code etabli, meme si son type
        # devient structure un jour.
        if proto.est_experimental(type_trame):
            self._exp.ingerer(trame, maintenant)
            return

        if resultat == proto.TYPE_INCONNU:
            # CDC EX-01 : ce n'est PAS une erreur. La trame est valide, seule
            # sa charge n'est pas structuree par le decodeur commun (CAL,
            # CHAUD, FROID, LIEN a ce jour). On compte, on note, on poursuit.
            self._types_inconnus[type_trame] = \
                self._types_inconnus.get(type_trame, 0) + 1
            if type_trame == proto.T_LIEN:
                # La charge de LIEN n'a pas de structure figee dans
                # airc_trames.h. On ne l'invente pas : voir `publier_lien`.
                self._lien = {
                    "recue": True,
                    "longueur_octets": int(trame.get("longueur", 0)),
                    "reception": maintenant,
                }
            elif type_trame == proto.T_CHAUD:
                # `trame` porte deja les champs decodes par
                # `protocole._lire_chaud` (donc par `airc_deserialiser_chaud`,
                # C commun) : rien n'est reinterprete ici. Une charge trop
                # courte rend "charge_illisible" et n'est PAS publiee comme
                # une vitesse a 0 (ce serait une valeur fausse).
                if not trame.get("charge_illisible"):
                    self._chaud = _Datee(trame, maintenant)
            elif type_trame == proto.T_FROID:
                # Idem, via `protocole._lire_froid` / `airc_deserialiser_froid`.
                if not trame.get("charge_illisible"):
                    self._froid = _Datee(trame, maintenant)
            return

        if type_trame == proto.T_HDR:
            self._entete = trame
            self._reinitialiser_session()
        elif type_trame == proto.T_INCERT:
            # CDC EF-613 — emise une fois, juste apres l'en-tete. On garde la
            # premiere : une seconde serait une anomalie de log, pas une mise
            # a jour legitime (l'incertitude d'un run ne change pas en cours
            # de run) — meme regle que `pc/rapport.py` et `pc/analyse/fusion.py`.
            if self._incertitude is None:
                self._incertitude = trame
        elif type_trame == proto.T_PIED:
            self._pied = trame
        elif type_trame == proto.T_GNSS:
            self._gnss = _Datee(trame, maintenant)
            self._ajouter_point_trajectoire(trame)
        elif type_trame == proto.T_SYS:
            self._sys = _Datee(trame, maintenant)
        elif type_trame == proto.T_BATTEMENT:
            self._battement = _Datee(trame, maintenant)
        elif type_trame == proto.T_ENV:
            self._env = _Datee(trame, maintenant)
        elif type_trame == proto.T_DIAG:
            # CDC ENF-306, defaut D9 : cumulatif depuis le demarrage, on ne
            # garde que le DERNIER releve — il porte deja le total.
            self._diag = _Datee(trame, maintenant)
        elif type_trame == proto.T_ACC:
            self._acc = _Datee(trame, maintenant)
            self._ajouter_points_gg(trame)
        elif type_trame == proto.T_GYR:
            self._gyr = _Datee(trame, maintenant)
        elif type_trame == proto.T_MAG:
            self._mag = _Datee(trame, maintenant)
        elif type_trame == proto.T_EVT:
            self._ingerer_evenement(trame, maintenant)

    def _reinitialiser_session(self) -> None:
        """Un nouvel en-tete = un nouveau run : les traces d'avant ne s'y
        rapportent plus et seraient un mensonge graphique."""
        self._traj = Anneau(self.reglages.capacite_points_trajectoire)
        self._gg = Anneau(self.reglages.capacite_points_gg)
        self._enveloppe = [0.0] * self.reglages.gg_secteurs
        self._gg_points_ecretes = 0
        self._gg_points_retenus = 0
        self._gg_courant = None
        self._origine_geo = None
        self._pied = None
        # L'incertitude d'un run n'a rien a dire d'un autre : sans ce reset,
        # un nouveau run sans AIRC_T_INCERT afficherait encore l'incertitude
        # du run precedent, credite au mauvais vehicule/config (EF-613).
        self._incertitude = None

    def _compter_sequence(self, sequence: int) -> None:
        """Compte les paquets manquants a partir des sauts de numero.

        Le numero de sequence est un uint16 incremente par l'emetteur : un
        ecart de N signifie N paquets non arrives. Un ecart superieur a
        `ecart_sequence_max` n'est PAS compte comme perte — c'est plus
        vraisemblablement un redemarrage de l'emetteur ou une resynchronisation
        — et il est compte a part. Compter un redemarrage comme 60 000 pertes
        rendrait le taux de perte inutilisable.
        """
        if self._sequence_precedente is not None:
            attendu = (self._sequence_precedente + 1) & 0xFFFF
            ecart = (sequence - attendu) & 0xFFFF
            if 0 < ecart <= self.reglages.ecart_sequence_max:
                self._paquets_manquants += ecart
            elif ecart != 0:
                self._desordres_sequence += 1
        self._sequence_precedente = sequence

    def _ingerer_evenement(self, trame: dict[str, Any], maintenant: float) -> None:
        """Transforme une trame EVT en alerte, avec inhibition par phase.

        CDC EF-703 : pas d'alerte impact au stand. L'inhibition s'appuie sur
        l'etat systeme ; si cet etat est INCONNU, on N'INHIBE PAS et on le dit
        (voir `_alertes_systeme`) : taire une alerte parce qu'on ne sait pas
        dans quelle phase on est serait la pire des deux erreurs.
        """
        qualite = int(trame.get("qualite", 0))
        code = int(trame.get("evt", 0))
        nom = NOMS_EVENEMENT.get(code, f"evenement {code}")

        entree = {
            "code": code,
            "nom": nom,
            "gravite": int(trame.get("gravite", 0)),
            "t0_us": int(trame.get("t0_us", 0)),
            "valeur_a": int(trame.get("valeur_a", 0)),
            "valeur_b": int(trame.get("valeur_b", 0)),
            "seuil": int(trame.get("seuil", 0)),
            "qualite": libelles_qualite(qualite),
            "reception": maintenant,
        }
        self._evenements.appendleft(entree)

        if qualite & proto.Q_EXPERIMENTAL:
            # CDC EF-953 : une sortie experimentale ne leve jamais d'alerte.
            # L'evenement reste dans l'historique, marque, mais ne remonte pas.
            entree["inhibee"] = "origine experimentale (EF-953)"
            return

        niveau = NIVEAU_PAR_GRAVITE.get(int(trame.get("gravite", 0)), NIVEAU_STATUS)
        if niveau == NIVEAU_STATUS:
            return
        if self._evenement_inhibe(code):
            entree["inhibee"] = "phase (EF-703)"
            return

        identifiant = f"evt_{code}"
        self._poser_alerte(
            self._alertes_evenement, identifiant, niveau,
            message=nom.upper(),
            cause=(f"a t0={entree['t0_us'] / 1e6:.3f} s ; "
                   f"a={entree['valeur_a']} b={entree['valeur_b']} "
                   f"seuil={entree['seuil']}"),
            action=self.reglages.actions_evenement.get(
                code, "consulter l'historique des evenements avant de repartir"),
            source="bord",
            maintenant=maintenant)

    def _evenement_inhibe(self, code: int) -> bool:
        """Vrai si l'evenement ne doit pas alerter dans la phase courante."""
        etat = self._nom_etat_courant()
        if etat is None:
            return False          # phase inconnue : on n'inhibe rien
        en_piste = etat in self.reglages.etats_en_piste
        if en_piste:
            return False
        # Hors piste, les detections de dynamique n'ont aucun sens : on
        # manipule le vehicule a la main au stand.
        return code in (proto.EVT_IMPACT, proto.EVT_DECOLLAGE,
                        proto.EVT_ATTERRISSAGE, proto.EVT_TONNEAU)

    def _nom_etat_courant(self) -> str | None:
        code = self._code_etat_courant()
        if code is None:
            return None
        return self.reglages.noms_etat.get(code)

    def _code_etat_courant(self) -> int | None:
        """Etat systeme le plus recent, du SYS, du battement ou de FROID.

        Les trois le portent ; on prend le plus recemment recu plutot que de
        privilegier une source arbitrairement. FROID est la SEULE source de
        l'etat systeme sur la liaison radio (defaut D3, CDC EF-302/304) : sans
        elle, un vehicule qui n'ecrit pas sur SD afficherait un etat
        eternellement INCONNU alors que la radio le dit 5 fois par seconde.
        """
        candidats: list[tuple[float, int]] = []
        if self._sys is not None:
            candidats.append((self._sys.reception, int(self._sys.trame["etat"])))
        if self._battement is not None:
            candidats.append((self._battement.reception,
                              int(self._battement.trame["etat"])))
        if self._froid is not None:
            candidats.append((self._froid.reception,
                              int(self._froid.trame["etat"])))
        if not candidats:
            return None
        return max(candidats, key=lambda c: c[0])[1]

    def _source_energie(self) -> _Datee | None:
        """La trame la plus recente portant l'etat energie du vehicule.

        Deux sources en portent une : T_SYS (journal complet, 16 o) et FROID
        (radio condensee, CDC EF-302/304, defaut D3 — la SEULE que le vehicule
        emette en direct). On prend la plus fraiche ; les deux ne se
        recouvrent normalement pas (journal rejoue vs liaison radio en
        direct), mais rien n'empeche un banc de test d'injecter les deux.
        """
        candidats = [d for d in (self._sys, self._froid) if d is not None]
        if not candidats:
            return None
        return max(candidats, key=lambda d: d.reception)

    # -- traces ------------------------------------------------------------

    def _ajouter_point_trajectoire(self, trame: dict[str, Any]) -> None:
        """Projette la position sur un plan tangent local, en metres.

        Projection : rayons de courbure WGS84 evalues a la latitude d'origine.
        L'erreur reste sous 0,1 % sur quelques kilometres — tres en deca de la
        precision GNSS — et c'est une projection d'AFFICHAGE, jamais une
        entree d'un calcul publie.

        Un point de fix insuffisant n'est pas jete (CDC ENF-301) : il est
        marque, et la page le dessine autrement.
        """
        latitude = trame["lat_udeg"] / 1e6
        longitude = trame["lon_udeg"] / 1e6
        qualite = int(trame.get("qualite", 0))
        fix = int(trame.get("fix", 0))

        if latitude == 0.0 and longitude == 0.0 and fix < 2:
            return                       # pas de position du tout : rien a tracer

        if self._origine_geo is None:
            if fix < self.reglages.fix_minimal:
                return                   # on n'ancre pas la trace sur un fix douteux
            self._origine_geo = (latitude, longitude)

        lat0, lon0 = self._origine_geo
        phi = math.radians(lat0)
        sin_phi = math.sin(phi)
        denominateur = 1.0 - WGS84_E2 * sin_phi * sin_phi
        rayon_meridien = WGS84_A_M * (1.0 - WGS84_E2) / denominateur ** 1.5
        rayon_normal = WGS84_A_M / math.sqrt(denominateur)

        nord_m = math.radians(latitude - lat0) * rayon_meridien
        est_m = math.radians(longitude - lon0) * rayon_normal * math.cos(phi)

        degrade = (fix < self.reglages.fix_minimal
                   or bool(qualite & (proto.Q_FIX_DEGRADE | proto.Q_HORS_BORNES))
                   or int(trame.get("prec_horiz_cm", 0))
                   > self.reglages.precision_horiz_max_cm)

        vitesse_ms = self._norme_horizontale(trame)
        self._traj.ajouter([round(est_m, 2), round(nord_m, 2),
                            round(vitesse_ms * MS_VERS_KMH, 1),
                            1 if degrade else 0])

    @staticmethod
    def _norme_horizontale(trame_gnss: dict[str, Any]) -> float:
        """Vitesse sol en m/s, depuis le Doppler 3D (mm/s dans le protocole)."""
        return math.hypot(trame_gnss["v_nord_mms"],
                          trame_gnss["v_est_mms"]) / 1000.0

    def _ajouter_points_gg(self, trame: dict[str, Any]) -> None:
        """Alimente le diagramme g-g depuis un bloc accelerometre.

        Convention (identique au firmware) : force specifique en repere corps,
        x avant, y droite, z vers le bas. Sur route plate, la composante
        horizontale de la force specifique EST l'acceleration horizontale :
        +x = acceleration, -x = freinage, +y = virage a droite.

        Sans facteur d'echelle declare (`accel_mg_par_lsb`), rien n'est publie :
        convertir des LSB en g avec une pleine echelle supposee produirait un
        diagramme parfaitement credible et faux d'un facteur 2, 4 ou 8.

        L'ENVELOPPE est calculee sur TOUS les echantillons du bloc ; seuls les
        points ENVOYES sont decimes. On ne decime jamais la mesure.

        CDC EF-613 : un bloc marque ECRETE ou HORS_BORNES est exclu de
        l'enveloppe — un maximum tire d'une valeur en butee est un maximum
        faux — mais ses points restent traces et comptes.
        """
        facteur = self.reglages.accel_mg_par_lsb
        if facteur is None:
            return
        n = int(trame.get("n", 0))
        if n <= 0:
            return

        qualite = int(trame.get("qualite", 0))
        suspect = bool(qualite & (proto.Q_ECRETE | proto.Q_HORS_BORNES
                                  | proto.Q_SATURE | proto.Q_FIGE))
        vers_g = facteur / 1000.0

        cadence = float(trame.get("cadence_hz", 0)) or 0.0
        pas = 1
        if cadence > 0.0 and self.reglages.gg_hz_max > 0.0:
            pas = max(1, int(round(cadence / self.reglages.gg_hz_max)))

        xs = trame["x"]
        ys = trame["y"]
        somme_x = 0.0
        somme_y = 0.0
        for indice in range(n):
            longitudinal = xs[indice] * vers_g
            lateral = ys[indice] * vers_g
            somme_x += longitudinal
            somme_y += lateral
            if suspect:
                self._gg_points_ecretes += 1
            else:
                self._gg_points_retenus += 1
                self._mettre_a_jour_enveloppe(lateral, longitudinal)
            if indice % pas == 0:
                self._gg.ajouter([round(lateral, 3), round(longitudinal, 3),
                                  1 if suspect else 0])

        # Point courant : moyenne du bloc. A 4 kHz un bloc de 40 echantillons
        # couvre 10 ms — tres en deca du budget de latence de 100 ms — et la
        # moyenne enleve le bruit haute frequence sans masquer un transitoire.
        self._gg_courant = {
            "lateral_g": round(somme_y / n, 3),
            "longitudinal_g": round(somme_x / n, 3),
            "suspect": suspect,
            "qualite": libelles_qualite(qualite),
        }

    def _mettre_a_jour_enveloppe(self, lateral: float, longitudinal: float) -> None:
        module = math.hypot(lateral, longitudinal)
        if module <= 0.0:
            return
        secteurs = self.reglages.gg_secteurs
        angle = math.atan2(longitudinal, lateral)
        indice = int((angle + math.pi) / (2.0 * math.pi) * secteurs) % secteurs
        if module > self._enveloppe[indice]:
            self._enveloppe[indice] = module

    # -- injections externes ----------------------------------------------

    def publier_delta_time(self, valeur_s: float | None, validite: str,
                           raisons: Iterable[str], reference: str | None = None,
                           secteur: str | None = None) -> None:
        """Point d'injection du delta-time — CDC EF-608 et EF-710.

        Le dashboard ne CALCULE PAS le delta-time : il exige la geometrie
        declaree du terrain et la detection de tours, qui vivent dans
        `pc/analyse/`. Tant que personne ne l'alimente, l'ecran affiche
        « indisponible » avec la raison, jamais un chiffre.
        """
        with self._condition:
            self._delta_time = {
                "valeur_s": valeur_s,
                "validite": validite,
                "raisons": list(raisons),
                "reference": reference,
                "secteur": secteur,
            }
            self._marquer_change()

    def publier_lien(self, rssi_dbm: float | None, snr_db: float | None,
                     pertes_station: int | None) -> None:
        """Point d'injection de la qualite radio mesuree par la station sol.

        La charge de la trame LIEN (0x30) n'a pas encore de structure figee
        dans `airc_trames.h` ; le serveur ne la decode donc PAS. Quand elle
        sera figee, c'est le lecteur de la station sol qui appellera cette
        methode. En attendant, le RSSI s'affiche « — » avec sa raison, et la
        qualite du lien repose sur ce que le dashboard mesure vraiment :
        pertes de sequence, CRC faux, resynchronisations.
        """
        with self._condition:
            self._lien = {
                "recue": True,
                "rssi_dbm": rssi_dbm,
                "snr_db": snr_db,
                "pertes_station": pertes_station,
                "reception": time.monotonic(),
            }
            self._marquer_change()

    def publier_alertes_externes(self, alertes: Iterable[Alerte]) -> None:
        """Point d'injection du moteur d'alertes — CDC EF-707.

        Les regles et seuils metier vivent en donnees, hors de ce fichier
        (`pc/alertes/`). Le dashboard n'heberge que les alertes dont il est la
        SEULE source possible : integrite de la liaison et fraicheur de la
        donnee. Il les affiche toutes de la meme facon.
        """
        maintenant = time.monotonic()
        with self._condition:
            nouvelles: dict[str, Alerte] = {}
            for alerte in alertes:
                ancienne = self._alertes_externes.get(alerte.identifiant)
                if ancienne is not None and ancienne.niveau == alerte.niveau:
                    nouvelles[alerte.identifiant] = replace(
                        alerte, occurrence=ancienne.occurrence,
                        debut_monotone=ancienne.debut_monotone)
                else:
                    compteur = self._occurrences.get(alerte.identifiant, 0) + 1
                    self._occurrences[alerte.identifiant] = compteur
                    nouvelles[alerte.identifiant] = replace(
                        alerte, occurrence=compteur, debut_monotone=maintenant)
            self._alertes_externes = nouvelles
            self._marquer_change()

    def acquitter(self, cle: str) -> bool:
        """Acquitte une occurrence d'alerte — CDC EF-705.

        L'acquittement porte sur `identifiant#occurrence` : si la condition
        disparait puis revient, l'alerte re-sonne. Acquitter une fois pour
        toutes reviendrait a couper l'alarme.
        """
        with self._condition:
            self._acquittees.add(cle)
            self._marquer_change()
        return True

    def acquitter_tout(self) -> int:
        with self._condition:
            actives = self._toutes_alertes(time.monotonic())
            for alerte in actives:
                self._acquittees.add(alerte.cle_acquittement())
            self._marquer_change()
            return len(actives)

    # -- alertes internes --------------------------------------------------

    def _poser_alerte(self, registre: dict[str, Alerte], identifiant: str,
                      niveau: str, message: str, cause: str, action: str,
                      source: str, maintenant: float) -> None:
        ancienne = registre.get(identifiant)
        if ancienne is not None and ancienne.niveau == niveau:
            registre[identifiant] = replace(ancienne, cause=cause)
            return
        compteur = self._occurrences.get(identifiant, 0) + 1
        self._occurrences[identifiant] = compteur
        registre[identifiant] = Alerte(
            identifiant=identifiant, niveau=niveau, message=message,
            cause=cause, action=action, source=source,
            occurrence=compteur, debut_monotone=maintenant)

    def _alertes_systeme(self, maintenant: float) -> list[Alerte]:
        """Alertes dont le dashboard est la seule source possible.

        Elles portent toutes sur l'INTEGRITE de la chaine : si la liaison se
        tait ou si la donnee est perimee, aucun moteur de regles exterieur ne
        peut le savoir a notre place.
        """
        alertes: list[Alerte] = []

        def poser(identifiant: str, niveau: str, message: str, cause: str,
                  action: str) -> None:
            """Pose une alerte en conservant son occurrence et son debut.

            L'occurrence n'est incrementee que lorsque la condition REAPPARAIT
            apres avoir disparu : sinon l'acquittement du pilote serait annule
            a chaque rafraichissement, et le bandeau re-sonnerait sans fin.
            """
            if identifiant in self._precedemment_actives:
                compteur = self._occurrences.get(identifiant, 1)
                debut = self._debuts_alertes.get(identifiant, maintenant)
            else:
                compteur = self._occurrences.get(identifiant, 0) + 1
                self._occurrences[identifiant] = compteur
                debut = maintenant
                self._debuts_alertes[identifiant] = debut
            alertes.append(Alerte(identifiant, niveau, message, cause,
                                  action, source="dashboard",
                                  occurrence=compteur, debut_monotone=debut))

        # --- silence de la liaison ---
        if self._derniere_reception is None:
            age_ms = (maintenant - self._debut_monotone) * 1000.0
            if age_ms > self.reglages.silence_liaison_ms:
                poser("liaison_muette", NIVEAU_WARNING, "AUCUNE TELEMETRIE",
                      f"aucune trame depuis le demarrage ({age_ms / 1000.0:.0f} s)",
                      "verifier l'alimentation de la station sol et le cablage")
        else:
            age_ms = (maintenant - self._derniere_reception) * 1000.0
            if age_ms > self.reglages.silence_liaison_ms:
                poser("liaison_muette", NIVEAU_WARNING, "LIAISON PERDUE",
                      f"derniere trame recue il y a {age_ms / 1000.0:.1f} s",
                      "rien a l'ecran n'est courant ; regarder la voiture, "
                      "se rapprocher ou reorienter l'antenne")

        # --- fraicheur GNSS ---
        cadence_gnss = self._cadence("cadence_gnss_hz")
        if self._gnss is not None:
            age_ms = (maintenant - self._gnss.reception) * 1000.0
            if age_ms > self.reglages.peremption_ms(cadence_gnss):
                poser("gnss_perime", NIVEAU_CAUTION, "VITESSE PERIMEE",
                      f"derniere position GNSS il y a {age_ms:.0f} ms",
                      "ne pas lire la vitesse affichee ; attendre le retour du fix")
            else:
                fix = int(self._gnss.trame.get("fix", 0))
                qualite = int(self._gnss.trame.get("qualite", 0))
                if fix < self.reglages.fix_minimal or (qualite & proto.Q_FIX_DEGRADE):
                    poser("fix_degrade", NIVEAU_CAUTION, "FIX DEGRADE",
                          f"fix={NOMS_TYPE_FIX.get(fix, fix)} "
                          f"sats={self._gnss.trame.get('nsat')} "
                          f"prec_vit={self._gnss.trame.get('prec_vit_mms')} mm/s",
                          "vitesse et trajectoire non etablies ; degager la vue "
                          "du ciel avant le prochain run")

        # --- energie et sante carte ---
        # Source T_SYS (journal complet) ou FROID (radio condensee, defaut
        # D3) : voir `_source_energie`. FROID nomme le remplissage tampon
        # `remplissage_pct`, pas `tampon_pct` (memes cles que le journal).
        source_energie = self._source_energie()
        if source_energie is not None:
            sys_trame = source_energie.trame
            qualite_energie = int(sys_trame.get("qualite", 0))
            if qualite_energie & proto.Q_SOURCE_ABSENTE:
                # CDC EF-613 / M9 : source d'energie muette a bord. Ne PAS
                # comparer un 0 % qui n'est pas une mesure a un seuil
                # d'alerte — un pack a 0 % et un pack non caracterise sont
                # deux situations opposees, et lever "AUTONOMIE CRITIQUE" sur
                # la seconde ferait rentrer une voiture qui pouvait rouler.
                pass
            else:
                autonomie = int(sys_trame.get("autonomie_pct", 0))
                if autonomie <= self.reglages.seuil_autonomie_warning_pct:
                    poser("autonomie_critique", NIVEAU_WARNING,
                          "AUTONOMIE CRITIQUE",
                          f"{autonomie} % restants "
                          f"({sys_trame.get('tension_mv')} mV)",
                          "rentrer le vehicule et changer le pack avant tout run")
                elif autonomie <= self.reglages.seuil_autonomie_caution_pct:
                    poser("autonomie_basse", NIVEAU_CAUTION, "AUTONOMIE BASSE",
                          f"{autonomie} % restants "
                          f"({sys_trame.get('tension_mv')} mV)",
                          "prevoir le changement de pack apres ce run")
            tampon = int(sys_trame.get("tampon_pct", sys_trame.get("remplissage_pct", 0)))
            if tampon >= self.reglages.seuil_tampon_caution_pct:
                poser("tampon_plein", NIVEAU_CAUTION, "TAMPON DE LOG PLEIN",
                      f"{tampon} % occupes",
                      "vider les logs au stand ; la fin du run risque d'etre perdue")
            cpu = int(sys_trame.get("cpu_pct", 0))
            if cpu >= self.reglages.seuil_cpu_advisory_pct:
                poser("cpu_haut", NIVEAU_ADVISORY, "CHARGE CPU BORD ELEVEE",
                      f"{cpu} %",
                      "surveiller les pertes d'echantillons dans l'onglet SYSTEME")
            marge = int(sys_trame.get("marge_pile_pct", 100))
            if marge <= self.reglages.seuil_marge_pile_warning_pct:
                poser("marge_pile", NIVEAU_WARNING, "MARGE DE PILE FAIBLE",
                      f"{marge} % de marge minimale mesuree a bord",
                      "ne pas armer ; remonter le log au responsable firmware")

        # --- qualite du lien mesuree par le dashboard ---
        total = self._trames_recues + self._paquets_manquants
        if total >= 100:                     # sous 100 trames le taux n'a pas
                                             # de sens statistique
            pertes_pmille = 1000.0 * self._paquets_manquants / total
            if pertes_pmille >= self.reglages.seuil_pertes_caution_pmille:
                poser("pertes_liaison", NIVEAU_CAUTION, "LIAISON DEGRADEE",
                      f"{pertes_pmille:.0f} pour mille de paquets manquants "
                      f"({self._paquets_manquants} sur {total})",
                      "reorienter l'antenne de la station sol ; "
                      "les trous de trace viennent de la")
            recues = max(1, self._stats.trames_ok + self._stats.crc_faux)
            crc_pmille = 1000.0 * self._stats.crc_faux / recues
            if crc_pmille >= self.reglages.seuil_crc_advisory_pmille:
                poser("crc_faux", NIVEAU_ADVISORY, "TRAMES CORROMPUES",
                      f"{crc_pmille:.0f} pour mille de CRC faux "
                      f"({self._stats.crc_faux})",
                      "verifier le blindage et l'alimentation de la station sol")

        # --- integrite de configuration ---
        if self._entete is not None:
            if int(self._entete.get("version_format", 0)) != proto.FORMAT_VERSION:
                poser("version_format", NIVEAU_WARNING, "FORMAT DE LOG INCONNU",
                      f"en-tete v{self._entete.get('version_format')} "
                      f"contre v{proto.FORMAT_VERSION} attendu",
                      "ne pas se fier a l'affichage ; mettre a jour le PC "
                      "ou la carte pour les remettre en phase")
            if int(self._entete.get("masse_g", 0)) <= 0:
                poser("masse_absente", NIVEAU_ADVISORY,
                      "MASSE VEHICULE NON MESUREE",
                      "masse_g = 0 dans l'en-tete de run",
                      "renseigner la masse : sans elle aucune force ni "
                      "puissance mecanique n'est publiable")
            if not self._entete.get("gnss_dyn_confirme", False):
                poser("gnss_dyn", NIVEAU_ADVISORY,
                      "MODELE DYNAMIQUE GNSS NON CONFIRME",
                      "modele_dyn_gnss_confirme = 0 dans l'en-tete",
                      "verifier la configuration du recepteur : un modele "
                      "inadapte lisse la vitesse sans le dire")

        if self._code_etat_courant() is not None and self._nom_etat_courant() is None:
            poser("etat_inconnu", NIVEAU_ADVISORY, "ETAT SYSTEME INCONNU",
                  f"code {self._code_etat_courant()} absent de la table "
                  f"d'etats configuree",
                  "completer [etats] dans le fichier de reglages ; "
                  "l'inhibition par phase est suspendue en attendant")

        if self.reglages.accel_mg_par_lsb is None:
            poser("echelle_accel", NIVEAU_ADVISORY, "DIAGRAMME G-G INDISPONIBLE",
                  "facteur d'echelle accelerometre non declare "
                  "(accel_mg_par_lsb)",
                  "renseigner accel_mg_par_lsb dans les reglages ; "
                  "aucune valeur en g ne sera affichee sans lui")

        # CDC EF-708. La condition porte sur la latence du SEGMENT POSSEDE
        # (lecture des octets -> etat publie), jamais sur l'age de la donnee :
        # un vehicule qui emet a 5 Hz laisse forcement vieillir sa derniere
        # trame jusqu'a 200 ms, et ce n'est pas un defaut du PC. Le silence de
        # la donnee a deja ses propres alertes, correctement nommees
        # (`liaison_muette`, `gnss_perime`) et son propre chiffre publie
        # (`liaison.silence_ms`). Voir le bloc ⚠️ de `ingerer`.
        # Une latence INCONNUE ne declenche rien : on n'alerte pas sur une
        # grandeur qu'on n'a pas mesuree (elle est publiee avec sa raison).
        if (self._latence_ms is not None
                and self._latence_ms > self.reglages.budget_latence_ms):
            poser("latence", NIVEAU_ADVISORY, "LATENCE DASHBOARD HORS BUDGET",
                  f"{self._latence_ms:.0f} ms entre la lecture des octets sur "
                  f"la source et la publication de l'etat, contre "
                  f"{self.reglages.budget_latence_ms:.0f} ms (EF-708)",
                  "reduire periode_min_envoi_ms dans les reglages et alleger "
                  "la charge du portable ; la cadence d'emission du vehicule "
                  "n'entre pas dans cette mesure et n'y changerait rien")

        return alertes

    def _toutes_alertes(self, maintenant: float) -> list[Alerte]:
        """Assemble les alertes des trois origines, du plus grave au plus vieux."""
        expirees = [
            identifiant for identifiant, alerte in self._alertes_evenement.items()
            if maintenant - alerte.debut_monotone
            > self.reglages.duree_alerte_evenement_s]
        for identifiant in expirees:
            del self._alertes_evenement[identifiant]

        alertes = (self._alertes_systeme(maintenant)
                   + list(self._alertes_evenement.values())
                   + list(self._alertes_externes.values()))
        self._precedemment_actives = {a.identifiant for a in alertes}
        alertes.sort(key=lambda a: (-ORDRE_NIVEAUX[a.niveau], a.debut_monotone))
        return alertes

    # -- publication -------------------------------------------------------

    def _grandeur(self, valeur: Any, validite: str, raisons: list[str],
                  **extras: Any) -> dict[str, Any]:
        """Emballe une grandeur derivee avec son indicateur de validite.

        CDC EF-613 : aucune grandeur derivee ne circule sans indicateur. Ce
        format unique interdit d'en oublier un.
        """
        sortie = {"valeur": valeur, "validite": validite, "raisons": raisons}
        sortie.update(extras)
        return sortie

    def _cadence(self, cle: str) -> float | None:
        """Cadence REELLE relue dans l'en-tete — CDC EX-08.

        On ne suppose jamais une cadence : sans en-tete, la reponse est None,
        et les fonctions qui en dependent le disent.
        """
        if self._entete is None:
            return None
        valeur = float(self._entete.get(cle, 0))
        return valeur if valeur > 0.0 else None

    def _vitesse(self, maintenant: float) -> dict[str, Any]:
        """Vitesse sol, depuis le Doppler GNSS — l'ancre du systeme.

        Aucune vitesse n'est fabriquee par integration de l'accelerometre :
        cela produirait un chiffre lisse et faux des que le fix s'absente.
        """
        raisons: list[str] = []
        if self._entete is not None and self._cadence("cadence_gnss_hz") is None:
            return self._grandeur(
                None, V_INDISPONIBLE,
                ["source GNSS non declaree dans l'en-tete de run (EX-08)"])
        if self._gnss is None:
            if self._chaud is not None:
                # Pas de journal complet (T_GNSS) : c'est la liaison radio en
                # direct, ou seule la trame CHAUD circule (CDC EF-302/304,
                # defaut D2/D3). `vitesse_sol_cms` vient de
                # `protocole._lire_chaud`, elle-meme `airc_deserialiser_chaud`
                # (C commun) — jamais un `struct.unpack` ecrit ici.
                return self._vitesse_depuis_chaud(maintenant)
            return self._grandeur(None, V_INDISPONIBLE,
                                  ["aucune trame GNSS ni CHAUD recue"])

        trame = self._gnss.trame
        age_ms = (maintenant - self._gnss.reception) * 1000.0
        vitesse_kmh = self._norme_horizontale(trame) * MS_VERS_KMH
        qualite = int(trame.get("qualite", 0))
        fix = int(trame.get("fix", 0))
        precision_mms = int(trame.get("prec_vit_mms", 0))

        validite = V_VALIDE
        if age_ms > self.reglages.peremption_ms(self._cadence("cadence_gnss_hz")):
            validite = V_PERIME
            raisons.append(f"donnee agee de {age_ms:.0f} ms")
        if qualite & proto.Q_HORS_BORNES:
            validite = V_INVALIDE
            raisons.append("HORS_BORNES leve a bord : impossibilite physique")
        elif validite != V_PERIME:
            if fix < self.reglages.fix_minimal:
                validite = V_DEGRADE
                raisons.append(f"fix {NOMS_TYPE_FIX.get(fix, fix)} "
                               f"< {NOMS_TYPE_FIX.get(self.reglages.fix_minimal)}")
            if qualite & proto.Q_FIX_DEGRADE:
                validite = V_DEGRADE
                raisons.append("FIX_DEGRADE leve a bord")
            if precision_mms > self.reglages.precision_vitesse_max_mms:
                validite = V_DEGRADE
                raisons.append(
                    f"incertitude annoncee {precision_mms / 1000.0:.2f} m/s")

        return self._grandeur(
            round(vitesse_kmh, 1), validite, raisons,
            unite="km/h",
            sigma=round(precision_mms * MS_VERS_KMH / 1000.0, 2),
            age_ms=round(age_ms, 0),
            source="GNSS Doppler 3D",
            vitesse_verticale_ms=round(trame["v_bas_mms"] / -1000.0, 2),
            route_deg=round(trame["route_mdeg"] / 1000.0, 1),
            drapeaux=libelles_qualite(qualite))

    def _vitesse_depuis_chaud(self, maintenant: float) -> dict[str, Any]:
        """Vitesse sol depuis la trame radio CHAUD (0x20), sans GNSS complet.

        `vitesse_sol_cms` est deja la norme horizontale, calculee A BORD : il
        n'y a ni route ni vitesse verticale a reconstruire (elles restent
        dans le journal SD, `AircGnss`, jamais sur la radio — CDC EF-302/304).
        `route_deg`, `vitesse_verticale_ms` et `sigma` sont donc absents du
        resultat, pas None : la radio ne les transporte pas, la page ne les
        affiche pas plutot que d'inventer une precision qu'on ne connait pas.
        """
        assert self._chaud is not None
        trame = self._chaud.trame
        age_ms = (maintenant - self._chaud.reception) * 1000.0
        qualite = int(trame.get("qualite", 0))

        if qualite & proto.Q_SOURCE_ABSENTE:
            # CDC EF-613 : GNSS muet a bord. Pas d'alerte fabriquee ici, pas
            # de validite "mesuree" : seule la raison passe (bullet 2, P3).
            return self._grandeur(
                None, V_INDISPONIBLE,
                ["GNSS muet a bord : AIRC_Q_SOURCE_ABSENTE (radio CHAUD)"],
                unite="km/h", age_ms=round(age_ms, 0), source="Radio CHAUD")

        raisons: list[str] = []
        vitesse_kmh = int(trame.get("vitesse_sol_cms", 0)) / 100.0 * MS_VERS_KMH
        validite = V_VALIDE
        if age_ms > self.reglages.peremption_ms(self._cadence("cadence_gnss_hz")):
            validite = V_PERIME
            raisons.append(f"donnee agee de {age_ms:.0f} ms")
        if qualite & proto.Q_HORS_BORNES:
            validite = V_INVALIDE
            raisons.append("HORS_BORNES leve a bord : impossibilite physique")
        elif validite != V_PERIME and (qualite & proto.Q_FIX_DEGRADE):
            validite = V_DEGRADE
            raisons.append("FIX_DEGRADE leve a bord")

        return self._grandeur(
            round(vitesse_kmh, 1), validite, raisons,
            unite="km/h", age_ms=round(age_ms, 0),
            source="Radio CHAUD (CDC EF-302/304)",
            drapeaux=libelles_qualite(qualite))

    def _systeme(self, maintenant: float) -> dict[str, Any]:
        """Bandeau bas : etat, armement, log, energie."""
        code_etat = self._code_etat_courant()
        nom_etat = self._nom_etat_courant()
        sortie: dict[str, Any] = {
            "etat_code": code_etat,
            "etat": nom_etat if nom_etat is not None
            else (None if code_etat is None else f"INCONNU ({code_etat})"),
            "en_piste": (nom_etat in self.reglages.etats_en_piste)
            if nom_etat is not None else None,
            "log": None,
            "autonomie": self._grandeur(None, V_INDISPONIBLE,
                                        ["aucune trame SYS ni FROID recue"],
                                        unite="%"),
        }

        if self._entete is not None:
            sortie["log"] = NOMS_MODE_LOG.get(int(self._entete.get("mode_log", 0)),
                                              f"mode {self._entete.get('mode_log')}")
            sortie["log_actif"] = self._pied is None
        if self._pied is not None:
            sortie["log_actif"] = False
            sortie["pied"] = {
                "duree_s": round(self._pied["duree_us"] / 1e6, 2),
                "trames": self._pied["nb_trames"],
                "echantillons_perdus": self._pied["nb_perdus"],
                "fin_normale": self._pied["fin_normale"],
            }

        # Source T_SYS (journal complet) ou FROID (radio condensee, defaut
        # D3 — la SEULE que le vehicule emette en direct) : `_source_energie`
        # prend la plus fraiche. FROID nomme le remplissage tampon
        # `remplissage_pct`, pas `tampon_pct` : memes cles que le journal,
        # cle propre a la trame (voir `protocole._lire_froid`).
        source_energie = self._source_energie()
        if source_energie is not None:
            trame = source_energie.trame
            age_ms = (maintenant - source_energie.reception) * 1000.0
            qualite = int(trame.get("qualite", 0))
            if qualite & proto.Q_SOURCE_ABSENTE:
                # CDC EF-613 / M9 : l'AXP2101 est muet a bord. `autonomie_pct`
                # vaut 0 sur le fil, mais ce N'EST PAS une mesure — un pack a
                # 0 % et un pack non caracterise sont deux situations
                # opposees. On ne publie ni valeur ni validite "mesuree" :
                # seule la raison passe.
                sortie["autonomie"] = self._grandeur(
                    None, V_INDISPONIBLE,
                    ["capteur d'energie (AXP2101) muet a bord : "
                     "AIRC_Q_SOURCE_ABSENTE — pack non caracterise, "
                     "distinct d'un pack a 0 % (CDC EF-613)"],
                    unite="%", age_ms=round(age_ms, 0))
            else:
                # CDC EF-256 : l'autonomie est estimee A BORD. Le PC
                # l'affiche, il ne la recalcule pas — deux estimations
                # divergentes seraient pires qu'une seule.
                autonomie_pct = int(trame["autonomie_pct"])
                raisons: list[str] = []
                validite = V_VALIDE
                if age_ms > self.reglages.silence_liaison_ms:
                    validite = V_PERIME
                    raisons.append(f"donnee agee de {age_ms / 1000.0:.0f} s")
                minutes = None
                if (self.reglages.capacite_pack_mah is not None
                        and int(trame["courant_ma"]) > 0):
                    # mAh restants / mA consommes * 60 = minutes
                    restant_mah = (self.reglages.capacite_pack_mah
                                   * autonomie_pct / 100.0)
                    minutes = round(restant_mah / int(trame["courant_ma"]) * 60.0, 0)
                elif self.reglages.capacite_pack_mah is None:
                    raisons.append("capacite_pack_mah non declaree : "
                                   "autonomie en pourcentage seulement")
                sortie["autonomie"] = self._grandeur(
                    autonomie_pct, validite, raisons, unite="%",
                    minutes_restantes=minutes,
                    tension_mv=int(trame["tension_mv"]),
                    courant_ma=int(trame["courant_ma"]),
                    en_charge=int(trame["courant_ma"]) < 0,
                    age_ms=round(age_ms, 0))
            sortie["tampon_pct"] = int(trame.get("tampon_pct",
                                                 trame.get("remplissage_pct", 0)))
            sortie["cpu_pct"] = int(trame["cpu_pct"])
            sortie["marge_pile_pct"] = int(trame["marge_pile_pct"])
            sortie["drapeaux_sys"] = libelles_qualite(qualite)
            sortie["source_energie"] = ("FROID (radio, CDC EF-302/304)"
                                        if source_energie is self._froid
                                        else "SYS (journal)")

        if self._battement is not None:
            trame = self._battement.trame
            sortie["battement"] = {
                "age_ms": round((maintenant - self._battement.reception) * 1000.0, 0),
                "compteurs": {
                    "accel": int(trame["c_accel"]), "gyro": int(trame["c_gyro"]),
                    "magneto": int(trame["c_magneto"]), "gnss": int(trame["c_gnss"]),
                    "env": int(trame["c_env"]),
                },
                "cpu_pct": int(trame["cpu_pct"]),
                "drapeaux": libelles_qualite(int(trame["qualite"])),
            }

        if self._env is not None:
            trame = self._env.trame
            sortie["environnement"] = {
                "pression_hpa": round(trame["pression_pa"] / 100.0, 2),
                "temperature_c": round(trame["temp_cdeg"] / 100.0, 1),
                "humidite_pct": round(trame["humidite_pmille"] / 10.0, 1),
                "age_ms": round((maintenant - self._env.reception) * 1000.0, 0),
                "drapeaux": libelles_qualite(int(trame["qualite"])),
            }
        sortie["diag"] = self._diagnostic_renoncements(maintenant)
        return sortie

    def _diagnostic_renoncements(self, maintenant: float) -> dict[str, Any]:
        """Les huit compteurs de renoncement, perte et refus — CDC ENF-306,
        defaut D9 : « ce qu'on jette doit etre COMPTE » n'a de sens que si le
        compte SORT de la carte ET s'affiche. Ce module ne recalcule rien :
        il restitue tel quel ce que le firmware a deja compte (AIRC_T_DIAG).

        `disponible = False` DIT POURQUOI (ENF-306) au lieu d'un tiret muet :
        absence de trame DIAG et compteur mesure a zero ne sont pas la meme
        information.
        """
        if self._diag is None:
            return {
                "disponible": False,
                "raison": "aucune trame DIAG (0x06) recue depuis le "
                          "demarrage du serveur : firmware anterieur au "
                          "deplacement de ces compteurs (CDC ENF-306, D9), "
                          "ou aucun releve (emis a 1 Hz) encore arrive",
            }
        trame = self._diag.trame
        compteurs = [
            {"cle": "renoncements_spi", "libelle": "renoncements SPI",
             "valeur": int(trame["renoncements_spi"]), "unite": "",
             "description": "acquisition renoncee : bus SPI occupe "
                            "(accelerometre/gyroscope)"},
            {"cle": "renoncements_wire", "libelle": "renoncements I2C (Wire)",
             "valeur": int(trame["renoncements_wire"]), "unite": "",
             "description": "acquisition renoncee : bus I2C occupe "
                            "(magnetometre ou barometre)"},
            {"cle": "cmd_perdues", "libelle": "commandes perdues",
             "valeur": int(trame["cmd_perdues"]), "unite": "",
             "description": "commande radio recue mais non appliquee : "
                            "file de commandes montantes pleine"},
            {"cle": "refus_occupation_chaud",
             "libelle": "refus d'emission — voie CHAUD",
             "valeur": int(trame["refus_occupation_chaud"]), "unite": "",
             "description": "trame a cadence rapide refusee, budget "
                            "d'antenne depasse (CDC EF-304) — trame perdue"},
            {"cle": "refus_occupation_froid",
             "libelle": "refus d'emission — voie FROID",
             "valeur": int(trame["refus_occupation_froid"]), "unite": "",
             "description": "trame a cadence lente refusee, budget "
                            "d'antenne depasse (CDC EF-304) — trame perdue"},
            {"cle": "reports_evenement", "libelle": "reports d'evenement",
             "valeur": int(trame["reports_evenement"]), "unite": "",
             "description": "emission d'un evenement DIFFEREE (pas perdue) "
                            "faute de budget d'antenne disponible"},
            {"cle": "creneaux_manques", "libelle": "creneaux manques",
             "valeur": int(trame["creneaux_manques"]), "unite": "",
             "description": "creneau periodique en retard de plus d'une "
                            "periode : resynchronise, pas rattrape"},
            {"cle": "attente_evenement_max_us",
             "libelle": "attente max. avant emission d'un evenement",
             "valeur": int(trame["attente_evenement_max_us"]), "unite": "µs",
             "description": "plus longue attente mesuree avant l'emission "
                            "d'un evenement — preuve chiffree d'EF-305"},
        ]
        return {
            "disponible": True,
            "t0_us": int(trame["t0_us"]),
            "age_ms": round((maintenant - self._diag.reception) * 1000.0, 0),
            "compteurs": compteurs,
        }

    def _fix(self, maintenant: float) -> dict[str, Any]:
        if self._gnss is None:
            return {"disponible": False,
                    "raison": "aucune trame GNSS recue"}
        trame = self._gnss.trame
        return {
            "disponible": True,
            "type": int(trame["fix"]),
            "nom": NOMS_TYPE_FIX.get(int(trame["fix"]), f"code {trame['fix']}"),
            "satellites": int(trame["nsat"]),
            "cn0_dbhz": int(trame["cn0"]),
            "precision_horiz_m": round(int(trame["prec_horiz_cm"]) / 100.0, 2),
            "precision_vitesse_ms": round(int(trame["prec_vit_mms"]) / 1000.0, 2),
            "age_ms": round((maintenant - self._gnss.reception) * 1000.0, 0),
            "drapeaux": libelles_qualite(int(trame["qualite"])),
        }

    def _liaison(self, maintenant: float) -> dict[str, Any]:
        total = self._trames_recues + self._paquets_manquants
        sortie: dict[str, Any] = {
            "trames_recues": self._trames_recues,
            "paquets_manquants": self._paquets_manquants,
            "desordres_sequence": self._desordres_sequence,
            "taux_perte_pmille": round(1000.0 * self._paquets_manquants / total, 1)
            if total > 0 else None,
            "crc_faux": self._stats.crc_faux,
            "resync": self._stats.resync,
            "malformees": self._stats.malformees,
            "octets_rejetes": self._stats.octets_rejetes,
            "types_inconnus": {f"0x{t:02X}": n
                               for t, n in sorted(self._types_inconnus.items())},
            "silence_ms": round((maintenant - self._derniere_reception) * 1000.0, 0)
            if self._derniere_reception is not None else None,
        }
        if self._lien is None or "rssi_dbm" not in self._lien:
            sortie["rssi_dbm"] = None
            sortie["snr_db"] = None
            sortie["raison_rssi"] = (
                "trame LIEN (0x30) sans charge figee dans airc_trames.h — "
                "non decodee, jamais devinee")
            if self._lien is not None:
                sortie["raison_rssi"] += (
                    f" ; {self._lien['longueur_octets']} octets recus")
        else:
            sortie["rssi_dbm"] = self._lien["rssi_dbm"]
            sortie["snr_db"] = self._lien["snr_db"]
            sortie["pertes_station"] = self._lien["pertes_station"]
            sortie["age_lien_ms"] = round(
                (maintenant - self._lien["reception"]) * 1000.0, 0)
        return sortie

    def _session(self) -> dict[str, Any]:
        """Ce que le PC DECOUVRE dans l'en-tete de run — CDC EX-08.

        Les sources presentes sont deduites des CADENCES REELLES relues, pas
        d'une liste codee en dur. Le masque `sources_presentes` est publie
        brut : son affectation de bits n'est pas figee dans airc_trames.h, on
        ne l'interprete donc pas.
        """
        if self._entete is None:
            return {"presente": False,
                    "raison": "aucun en-tete de run recu : les sources, les "
                              "cadences et le profil sont inconnus (EX-08)"}
        entete = self._entete
        cadences = {
            "accel": int(entete["cadence_accel_hz"]),
            "gyro": int(entete["cadence_gyro_hz"]),
            "magneto": int(entete["cadence_magneto_hz"]),
            "gnss": int(entete["cadence_gnss_hz"]),
            "baro": int(entete["cadence_baro_hz"]),
        }
        return {
            "presente": True,
            "version_format": int(entete["version_format"]),
            "version_firmware": f"0x{int(entete['version_firmware']):08X}",
            "crc_config": f"0x{int(entete['crc_config']):08X}",
            "crc_terrain": f"0x{int(entete['crc_terrain']):08X}",
            "profil": int(entete["profil"]),
            "profil_nom": NOMS_PROFIL.get(int(entete["profil"]),
                                          f"profil {entete['profil']}"),
            "mode_log": NOMS_MODE_LOG.get(int(entete["mode_log"]), "?"),
            "mode_radio": NOMS_MODE_RADIO.get(int(entete["mode_radio"]), "?"),
            "gnss_dyn_confirme": bool(entete["gnss_dyn_confirme"]),
            "cadences_hz": cadences,
            "sources": {nom: (hz > 0) for nom, hz in cadences.items()},
            "masque_sources_brut": f"0x{int(entete['sources']):04X}",
            "masque_interprete": False,
            "masse_g": int(entete["masse_g"]),
            "diametre_pneu_um": int(entete["diametre_pneu_um"]),
            "rapport_final": (int(entete["rapport_final_x1000"]) / 1000.0
                              if int(entete["rapport_final_x1000"]) > 0 else None),
            # CDC EF-613 — incertitude RELATIVE (pour-mille) declaree pour
            # masse_g / diametre_pneu_um / rapport_final_x1000. `None` = ce
            # firmware ne declare pas encore ce champ (anterieur a EF-613) :
            # distinct d'une incertitude declaree nulle (mesuree/pesee), que
            # la page distingue a l'affichage (pas de chip vs chip "estimee").
            "incertitude": (None if self._incertitude is None else {
                "masse_g_pmille": int(self._incertitude["masse_g_pmille"]),
                "diametre_pneu_um_pmille":
                    int(self._incertitude["diametre_pneu_um_pmille"]),
                "rapport_final_x1000_pmille":
                    int(self._incertitude["rapport_final_x1000_pmille"]),
            }),
            "utc_us": int(entete["utc_us"]),
        }

    def instantane(self, index_traj: int | None = None,
                   index_gg: int | None = None) -> dict[str, Any]:
        """Construit l'instantane JSON complet.

        `index_traj` et `index_gg` sont les index deja recus par le client :
        seuls les points nouveaux sont renvoyes, ce qui garde la reponse
        petite meme apres une heure de session.
        """
        maintenant = time.monotonic()
        with self._condition:
            # ⚠️ RIEN NE RECALCULE `_latence_ms` ICI, ET C'EST LE CORRECTIF.
            # Ces trois lignes valaient auparavant
            # `_latence_ms = (maintenant - _derniere_reception) * 1000`, donc
            # l'age de la donnee — qui depend de la cadence d'emission du
            # vehicule et pas du PC, et qui est deja publie sous son vrai nom
            # dans `_liaison()["silence_ms"]`. La latence est desormais datee
            # une seule fois, la ou elle a un sens : a la publication du lot,
            # dans `ingerer`. `instantane` est un LECTEUR de l'etat, il n'a
            # aucune mesure a fabriquer.
            alertes = self._toutes_alertes(maintenant)
            non_acquittees = [a for a in alertes
                              if a.cle_acquittement() not in self._acquittees]
            master_warning = any(a.niveau == NIVEAU_WARNING for a in non_acquittees)
            master_caution = any(a.niveau == NIVEAU_CAUTION for a in non_acquittees)

            debut_traj, points_traj, reinit_traj = self._traj.depuis(index_traj)
            debut_gg, points_gg, reinit_gg = self._gg.depuis(index_gg)

            profil = (int(self._entete["profil"]) if self._entete is not None
                      else None)
            pleine_echelle = (self.reglages.vitesse_pleine_echelle_touring_kmh
                              if profil == PROFIL_TOURING
                              else self.reglages.vitesse_pleine_echelle_kmh)

            instantane = {
                "version": self._version,
                "horloge_s": round(maintenant - self._debut_monotone, 2),
                # Latence du seul segment possede par ce programme : lecture
                # des octets sur la source -> etat publie. `None` quand elle
                # n'est pas mesurable, et `latence_raison` DIT alors pourquoi
                # (ENF-306) : un tiret muet et un zero se ressemblent trop.
                # L'age de la donnee, lui, est `liaison.silence_ms`.
                "latence_ms": (None if self._latence_ms is None
                               else round(self._latence_ms, 0)),
                "latence_raison": self._latence_raison,
                "latence_portee": (
                    "lecture des octets sur la source -> etat publie "
                    "(lot d'envoi + COBS + decodage + ingestion). N'inclut "
                    "ni la cadence d'emission du vehicule, ni le trajet HTTP, "
                    "ni le rendu du navigateur."),
                "budget_latence_ms": self.reglages.budget_latence_ms,
                "flux_actif": (self._derniere_reception is not None
                               and (maintenant - self._derniere_reception) * 1000.0
                               <= self.reglages.silence_liaison_ms),
                "session": self._session(),
                "vitesse": self._vitesse(maintenant),
                "delta_time": dict(self._delta_time),
                "profil_dominant": ("delta_time" if profil == PROFIL_TOURING
                                    else "vitesse"),
                "pleine_echelle_kmh": pleine_echelle,
                "alertes": {
                    "master_warning": master_warning,
                    "master_caution": master_caution,
                    "liste": [a.en_dict(maintenant, self._acquittees)
                              for a in alertes],
                },
                "evenements": [
                    {**{c: v for c, v in evenement.items() if c != "reception"},
                     "age_s": round(maintenant - evenement["reception"], 1)}
                    for evenement in list(self._evenements)[:20]
                ],
                "fix": self._fix(maintenant),
                "liaison": self._liaison(maintenant),
                "systeme": self._systeme(maintenant),
                "trajectoire": {
                    "index": debut_traj + len(points_traj),
                    "reinitialiser": reinit_traj,
                    "points": points_traj,
                    "total": self._traj.prochain_index,
                },
                "gg": {
                    "index": debut_gg + len(points_gg),
                    "reinitialiser": reinit_gg,
                    "points": points_gg,
                    "courant": self._gg_courant,
                    "enveloppe": [round(v, 3) for v in self._enveloppe],
                    "secteurs": self.reglages.gg_secteurs,
                    "pleine_echelle_g": self.reglages.gg_pleine_echelle_g,
                    "points_retenus": self._gg_points_retenus,
                    "points_exclus": self._gg_points_ecretes,
                    "disponible": self.reglages.accel_mg_par_lsb is not None,
                    "raison": None if self.reglages.accel_mg_par_lsb is not None
                    else ("facteur d'echelle accelerometre non declare : "
                          "aucune valeur en g n'est publiee (EF-613)"),
                    "note_enveloppe":
                        "enveloppe des points OBSERVES depuis le debut du run, "
                        "descriptive. Les blocs marques ECRETE ou HORS_BORNES en "
                        "sont exclus (EF-613). Ce n'est pas un coefficient "
                        "d'adherence disponible.",
                },
                "reglages": {
                    "origine": self.reglages.origine,
                    "avertissements": self.reglages.avertissements,
                    "accel_mg_par_lsb": self.reglages.accel_mg_par_lsb,
                },
                # CDC EF-954 et EF-955 : espace de noms distinct, jamais
                # melange aux grandeurs etablies.
                "experimental": self._exp.instantane(maintenant),
            }
        return instantane


# ---------------------------------------------------------------------------
# Sources d'octets
# ---------------------------------------------------------------------------

class SourceOctets:
    """Interface d'une source d'octets bruts issus de la station sol."""

    def lire(self, delai_s: float) -> bytes:
        """Rend les octets disponibles, `b""` si rien avant `delai_s`."""
        raise NotImplementedError

    def fermer(self) -> None:
        pass

    @property
    def description(self) -> str:
        return self.__class__.__name__


class SourceDescripteur(SourceOctets):
    """Source basee sur un descripteur POSIX : tty, FIFO, fichier, stdin.

    Ouverte en non bloquant et lue par `select` : une source muette ne gele
    jamais le serveur, et un FIFO sans ecrivain ne bloque pas a l'ouverture.
    """

    def __init__(self, chemin: str, bauds: int | None = None,
                 taille_lecture: int = 65536) -> None:
        self.chemin = chemin
        self.taille_lecture = taille_lecture
        if chemin == "-":
            self._fd = sys.stdin.fileno()
            self._a_fermer = False
        else:
            self._fd = os.open(chemin, os.O_RDONLY | os.O_NONBLOCK)
            self._a_fermer = True
        if bauds is not None and os.isatty(self._fd):
            self._configurer_tty(bauds)

    def _configurer_tty(self, bauds: int) -> None:
        """Met le port serie en mode brut a la vitesse demandee.

        Sans mode brut, le noyau interprete des octets de la telemetrie comme
        des caracteres de controle et le flux est silencieusement mutile.
        """
        import termios
        constante = getattr(termios, f"B{bauds}", None)
        if constante is None:
            disponibles = sorted(
                int(nom[1:]) for nom in dir(termios)
                if nom.startswith("B") and nom[1:].isdigit())
            raise ValueError(
                f"vitesse {bauds} non supportee par termios ; "
                f"valeurs possibles : {disponibles}")
        attributs = termios.tcgetattr(self._fd)
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = attributs
        iflag &= ~(termios.IXON | termios.IXOFF | termios.ICRNL
                   | termios.INLCR | termios.IGNCR | termios.ISTRIP
                   | termios.BRKINT | termios.INPCK | termios.PARMRK)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ICANON | termios.ECHO | termios.ECHOE
                   | termios.ECHONL | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc = list(cc)
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        termios.tcsetattr(self._fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, constante, constante, cc])

    def lire(self, delai_s: float) -> bytes:
        prets, _, _ = select.select([self._fd], [], [], delai_s)
        if not prets:
            return b""
        try:
            donnees = os.read(self._fd, self.taille_lecture)
        except OSError as erreur:
            if erreur.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return b""
            raise
        if donnees == b"":
            # Fin de fichier sur un fichier ordinaire : on attend qu'il
            # grossisse (semantique « tail -f »), ce qui permet de suivre un
            # log en cours d'ecriture sans inventer de cadence.
            time.sleep(min(delai_s, 0.05))
        return donnees

    def fermer(self) -> None:
        if self._a_fermer:
            try:
                os.close(self._fd)
            except OSError:
                pass

    @property
    def description(self) -> str:
        return f"descripteur {self.chemin}"


class SourceTcp(SourceOctets):
    """Source TCP : station sol deportee ou pont serie sur reseau.

    Reconnecte seule. Une coupure TCP n'arrete pas le dashboard : elle se voit
    comme un silence de liaison, ce qui est exactement ce que le pilote doit
    savoir.
    """

    def __init__(self, hote: str, port: int, delai_reconnexion_s: float = 1.0) -> None:
        self.hote = hote
        self.port = port
        self.delai_reconnexion_s = delai_reconnexion_s
        self._prise: socket.socket | None = None
        self._prochaine_tentative = 0.0

    def _connecter(self) -> None:
        if time.monotonic() < self._prochaine_tentative:
            return
        try:
            prise = socket.create_connection((self.hote, self.port), timeout=2.0)
            prise.setblocking(False)
            self._prise = prise
            journal.info("connecte a %s:%d", self.hote, self.port)
        except OSError as erreur:
            self._prise = None
            self._prochaine_tentative = time.monotonic() + self.delai_reconnexion_s
            journal.warning("connexion a %s:%d impossible : %s",
                            self.hote, self.port, erreur)

    def lire(self, delai_s: float) -> bytes:
        if self._prise is None:
            self._connecter()
            if self._prise is None:
                time.sleep(min(delai_s, self.delai_reconnexion_s))
                return b""
        prets, _, _ = select.select([self._prise], [], [], delai_s)
        if not prets:
            return b""
        try:
            donnees = self._prise.recv(65536)
        except OSError:
            donnees = b""
        if donnees == b"":
            try:
                self._prise.close()
            finally:
                self._prise = None
                self._prochaine_tentative = (time.monotonic()
                                             + self.delai_reconnexion_s)
        return donnees

    def fermer(self) -> None:
        if self._prise is not None:
            self._prise.close()
            self._prise = None

    @property
    def description(self) -> str:
        return f"tcp {self.hote}:{self.port}"


def construire_source(specification: str, bauds: int | None) -> SourceOctets:
    """Construit une source depuis sa specification en ligne de commande.

    Formes acceptees :
      `-`                    entree standard
      `tcp:hote:port`        station sol deportee
      `fifo:/chemin`         tube nomme
      `/chemin`              port serie, tube ou fichier
    """
    if specification == "-":
        return SourceDescripteur("-")
    if specification.startswith("tcp:"):
        _, hote, port = specification.split(":", 2)
        return SourceTcp(hote, int(port))
    if specification.startswith("fifo:"):
        return SourceDescripteur(specification[len("fifo:"):], None)
    return SourceDescripteur(specification, bauds)


# ---------------------------------------------------------------------------
# Lecteur
# ---------------------------------------------------------------------------

class Lecteur(threading.Thread):
    """Fil unique de lecture : source d'octets -> analyseur C -> etat.

    Un seul fil touche l'`Analyseur` cffi : l'objet C n'est pas concu pour
    l'acces concurrent, et le rendre partageable n'apporterait rien.
    """

    def __init__(self, source: SourceOctets, etat: EtatDashboard,
                 periode_min_s: float, encadrement_cobs: bool = True) -> None:
        super().__init__(name="airc-lecteur", daemon=True)
        self.source = source
        self.etat = etat
        self.periode_min_s = periode_min_s
        self._analyseur = proto.Analyseur()
        # ⚠️ DECAPSULATION COBS — LE MAILLON QUI MANQUAIT A TOUTE LA CHAINE.
        # CDC IF-02 : le pont USB de la station sol encadre en COBS. Ce lecteur
        # donnait les octets encadres directement a l'analyseur, qui rejetait
        # donc 100 % des trames en CRC faux. Constat du 2 septembre 2026, les
        # deux cartes alimentees et le lien radio etabli : le dashboard
        # affichait « AUCUNE TELEMETRIE » pendant que la station sol debitait
        # 755 octets par seconde de trames parfaitement valides sur ce port.
        # Avec la decapsulation : 152 blocs livres, crc_faux=0, 76 FROID et
        # 76 LIEN, tension_mv=504 conforme a ce qu'affiche la console du
        # vehicule. Voir pc/cobs.py.
        self._cobs = cobs.DecodeurCobs() if encadrement_cobs else None
        self._arret = threading.Event()
        self.erreur_fatale: str | None = None

    def arreter(self) -> None:
        self._arret.set()

    def run(self) -> None:
        en_attente: list[tuple[dict[str, Any], int]] = []
        # Instant de lecture des octets qui ont produit la PLUS ANCIENNE trame
        # encore en attente : c'est l'origine de la latence de la chaine, et
        # c'est cette trame-la qui aura le plus attendu dans le lot d'envoi.
        # Dater le lot a son octet le plus vieux, et non a l'envoi, est ce qui
        # rend le temps passe dans `en_attente` VISIBLE au lieu de le cacher.
        origine_latence: float | None = None
        dernier_envoi = 0.0
        while not self._arret.is_set():
            try:
                octets = self.source.lire(self.periode_min_s)
            except Exception as erreur:            # noqa: BLE001 — on veut TOUT
                # ENF-306 : une source qui meurt ne doit pas laisser un ecran
                # fige plein de chiffres d'il y a dix secondes.
                self.erreur_fatale = f"{type(erreur).__name__} : {erreur}"
                journal.error("lecture impossible : %s", self.erreur_fatale)
                return
            if octets:
                # Date prise AUSSITOT le `select` revenu, avant tout decodage :
                # decapsulation COBS et CRC comptent dans la latence, ils n'en
                # sont pas exclus.
                instant_lecture = time.monotonic()
                blocs = (self._cobs.alimenter(octets) if self._cobs is not None
                         else [octets])
                for bloc in blocs:
                    livrees = self._analyseur.alimenter(bloc)
                    # ⚠️ L'ORIGINE EST CELLE DE LA PREMIERE TRAME COMPLETE DU
                    # LOT, PAS DE LA PREMIERE LECTURE. Une lecture qui ne rend
                    # qu'un fragment de trame ne fait naitre aucune trame : la
                    # trame n'est recevable qu'a l'arrivee de son dernier
                    # octet. Dater depuis le fragment gonflerait la latence du
                    # temps de transmission de la trame elle-meme, qui
                    # appartient au cable, pas au dashboard.
                    if livrees and origine_latence is None:
                        origine_latence = instant_lecture
                    en_attente.extend(livrees)
            maintenant = time.monotonic()
            if en_attente and (maintenant - dernier_envoi) >= self.periode_min_s:
                self.etat.ingerer(en_attente, self._analyseur.stats, maintenant,
                                  instant_lecture=origine_latence)
                en_attente = []
                origine_latence = None
                dernier_envoi = maintenant


# ---------------------------------------------------------------------------
# Serveur HTTP
# ---------------------------------------------------------------------------

class Gestionnaire(BaseHTTPRequestHandler):
    """Routes du dashboard. Aucune ne touche au systeme de fichiers en dehors
    de la page elle-meme : pas de service de repertoire, donc pas de traversee
    de chemin possible."""

    protocol_version = "HTTP/1.1"      # connexions persistantes : indispensable
                                       # pour tenir EF-708 en attente longue
    # D11 : sans ceci, Nagle retient l'ecriture du corps (apres celle des
    # en-tetes) jusqu'a l'ACK differe du client (~40 ms, delayed ACK Linux).
    # Mesure banc_performance.py : mediane 41,3-41,7 ms -> 0,11-0,14 ms.
    disable_nagle_algorithm = True
    etat: EtatDashboard
    chemin_page: Path
    verbeux = False

    # -- utilitaires -------------------------------------------------------

    def log_message(self, format_: str, *args: Any) -> None:
        """Journalisation par `logging`, jamais par print (EX-13)."""
        if self.verbeux:
            journal.debug("%s - %s", self.address_string(), format_ % args)

    def _repondre(self, code: int, corps: bytes, type_mime: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", type_mime)
        self.send_header("Content-Length", str(len(corps)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(corps)

    def _repondre_json(self, donnees: dict[str, Any], code: int = 200) -> None:
        corps = json.dumps(donnees, ensure_ascii=False,
                           allow_nan=False).encode("utf-8")
        self._repondre(code, corps, "application/json; charset=utf-8")

    @staticmethod
    def _entier(parametres: dict[str, list[str]], cle: str) -> int | None:
        valeurs = parametres.get(cle)
        if not valeurs:
            return None
        try:
            return int(valeurs[0])
        except ValueError:
            return None

    # -- routes ------------------------------------------------------------

    def do_GET(self) -> None:      # noqa: N802 — nom impose par http.server
        try:
            from urllib.parse import parse_qs, urlparse
            adresse = urlparse(self.path)
            parametres = parse_qs(adresse.query)

            if adresse.path in ("/", "/index.html"):
                self._servir_page()
            elif adresse.path == "/etat":
                self._servir_etat(parametres)
            elif adresse.path == "/sante":
                self._repondre(200, b"ok\n", "text/plain; charset=utf-8")
            else:
                self._repondre_json({"erreur": "route inconnue",
                                     "chemin": adresse.path}, code=404)
        except (BrokenPipeError, ConnectionResetError):
            pass                     # le navigateur a ferme : normal
        except Exception as erreur:  # noqa: BLE001
            journal.exception("erreur de traitement")
            try:
                self._repondre_json({"erreur": f"{type(erreur).__name__}: {erreur}"},
                                    code=500)
            except OSError:
                pass

    def do_HEAD(self) -> None:     # noqa: N802
        self.do_GET()

    def do_POST(self) -> None:     # noqa: N802
        try:
            from urllib.parse import urlparse
            adresse = urlparse(self.path)
            longueur = int(self.headers.get("Content-Length") or 0)
            if longueur > 4096:
                self._repondre_json({"erreur": "corps trop grand"}, code=413)
                return
            corps = self.rfile.read(longueur) if longueur else b"{}"
            try:
                donnees = json.loads(corps.decode("utf-8") or "{}")
            except (ValueError, UnicodeDecodeError):
                self._repondre_json({"erreur": "JSON invalide"}, code=400)
                return

            if adresse.path == "/acquitter":
                if donnees.get("tout"):
                    nombre = self.etat.acquitter_tout()
                    self._repondre_json({"ok": True, "acquittees": nombre})
                    return
                cle = donnees.get("cle")
                if not isinstance(cle, str) or not cle:
                    self._repondre_json({"erreur": "cle d'alerte manquante"},
                                        code=400)
                    return
                self.etat.acquitter(cle)
                self._repondre_json({"ok": True, "acquittees": 1})
            else:
                self._repondre_json({"erreur": "route inconnue"}, code=404)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception as erreur:  # noqa: BLE001
            journal.exception("erreur de traitement POST")
            try:
                self._repondre_json({"erreur": f"{type(erreur).__name__}: {erreur}"},
                                    code=500)
            except OSError:
                pass

    def _servir_page(self) -> None:
        """Sert la page. Relue a chaque requete : on peut corriger un detail
        d'affichage au stand sans redemarrer l'acquisition."""
        try:
            corps = self.chemin_page.read_bytes()
        except OSError as erreur:
            self._repondre(
                500,
                f"page introuvable : {self.chemin_page} ({erreur})".encode("utf-8"),
                "text/plain; charset=utf-8")
            return
        self._repondre(200, corps, "text/html; charset=utf-8")

    def _servir_etat(self, parametres: dict[str, list[str]]) -> None:
        """Attente longue : ne repond que lorsque l'etat a change."""
        version_vue = self._entier(parametres, "v")
        attente_ms = self._entier(parametres, "attente_ms")
        if version_vue is not None:
            delai = (attente_ms if attente_ms is not None
                     else self.etat.reglages.attente_longue_ms) / 1000.0
            self.etat.attendre(version_vue, max(0.0, min(delai, 30.0)))
        instantane = self.etat.instantane(self._entier(parametres, "t"),
                                          self._entier(parametres, "g"))
        self._repondre_json(instantane)


def demarrer_serveur(etat: EtatDashboard, chemin_page: Path,
                     hote: str, port: int, verbeux: bool) -> ThreadingHTTPServer:
    """Cree et lance le serveur HTTP dans un fil dedie."""
    gestionnaire = type("GestionnaireLie", (Gestionnaire,),
                        {"etat": etat, "chemin_page": chemin_page,
                         "verbeux": verbeux})
    serveur = ThreadingHTTPServer((hote, port), gestionnaire)
    serveur.daemon_threads = True
    fil = threading.Thread(target=serveur.serve_forever, name="airc-http",
                           daemon=True)
    fil.start()
    return serveur


# ---------------------------------------------------------------------------
# Auto-verification
# ---------------------------------------------------------------------------

def _trame_entete(sequence: int, profil: int = PROFIL_SPEEDRUN) -> bytes:
    trame = proto.nouvelle_trame()
    trame.type = proto.T_HDR
    trame.sequence = sequence
    entete = trame.u.entete
    entete.version_format = proto.FORMAT_VERSION
    entete.horodatage_utc_us = 1_700_000_000_000_000
    entete.profil_vehicule = profil
    entete.mode_log = 0
    entete.mode_radio = 0
    entete.modele_dyn_gnss_confirme = 1
    entete.cadence_accel_hz = 4000
    entete.cadence_gyro_hz = 1000
    entete.cadence_magneto_hz = 200
    entete.cadence_gnss_hz = 10
    entete.cadence_baro_hz = 10
    entete.masse_g = 4200
    entete.diametre_pneu_um = 110000
    entete.rapport_final_x1000 = 2500
    entete.sources_presentes = 0x001F
    return proto.encoder_trame(trame)


def _trame_incert(sequence: int, masse_pmille: int = 0,
                  diametre_pmille: int = 0, rapport_pmille: int = 0) -> bytes:
    """AIRC_T_INCERT (0x07) — CDC EF-613. Toutes les valeurs a 0 par defaut :
    a l'appelant de declarer explicitement l'incertitude qu'il veut tester."""
    trame = proto.nouvelle_trame()
    trame.type = proto.T_INCERT
    trame.sequence = sequence
    incert = trame.u.incert
    incert.masse_g_pmille = masse_pmille
    incert.diametre_pneu_um_pmille = diametre_pmille
    incert.rapport_final_x1000_pmille = rapport_pmille
    return proto.encoder_trame(trame)


def _trame_gnss(sequence: int, v_nord_mms: int, v_est_mms: int,
                fix: int = 3, qualite: int = 0) -> bytes:
    trame = proto.nouvelle_trame()
    trame.type = proto.T_GNSS
    trame.sequence = sequence
    gnss = trame.u.gnss
    gnss.t0_us = sequence * 100_000
    gnss.latitude_udeg = 45_000_000
    gnss.longitude_udeg = 5_000_000
    gnss.altitude_mm = 300_000
    gnss.vitesse_nord_mms = v_nord_mms
    gnss.vitesse_est_mms = v_est_mms
    gnss.vitesse_bas_mms = 0
    gnss.route_mdeg = 90_000
    gnss.precision_horiz_cm = 40
    gnss.precision_vit_mms = 50
    gnss.nb_satellites = 14
    gnss.type_fix = fix
    gnss.cn0_moyen_dbhz = 44
    gnss.drapeaux_qualite = qualite
    return proto.encoder_trame(trame)


def _trame_accel(sequence: int, x_lsb: int, y_lsb: int, qualite: int = 0,
                 n: int = 40) -> bytes:
    trame = proto.nouvelle_trame()
    trame.type = proto.T_ACC
    trame.sequence = sequence
    bloc = trame.u.bloc
    bloc.t0_us = sequence * 10_000
    bloc.cadence_hz = 4000
    bloc.nb_echantillons = n
    for indice in range(n):
        bloc.x[indice] = x_lsb
        bloc.y[indice] = y_lsb
        bloc.z[indice] = -2048
    bloc.drapeaux_qualite = qualite
    return proto.encoder_trame(trame)


def _trame_evenement(sequence: int, code: int, gravite: int,
                     qualite: int = 0) -> bytes:
    trame = proto.nouvelle_trame()
    trame.type = proto.T_EVT
    trame.sequence = sequence
    evenement = trame.u.evenement
    evenement.t0_us = sequence * 1000
    evenement.type = code
    evenement.gravite = gravite
    evenement.drapeaux_qualite = qualite
    evenement.valeur_a = 15000
    evenement.valeur_b = 0
    evenement.seuil = 12000
    return proto.encoder_trame(trame)


def _trame_diag(sequence: int, t0_us: int = 0, **compteurs: int) -> bytes:
    """Trame AIRC_T_DIAG (0x06) — CDC ENF-306, D9. `compteurs` prend les cles
    du struct C (`renoncements_spi`, `cmd_perdues`, ...), toutes a zero par
    defaut : seuls ceux qu'on veut non nuls sont a passer."""
    trame = proto.nouvelle_trame()
    trame.type = proto.T_DIAG
    trame.sequence = sequence
    diag = trame.u.diag
    diag.t0_us = t0_us
    diag.nb_renoncements_spi = compteurs.get("renoncements_spi", 0)
    diag.nb_renoncements_wire = compteurs.get("renoncements_wire", 0)
    diag.nb_cmd_perdues = compteurs.get("cmd_perdues", 0)
    diag.nb_refus_occupation_chaud = compteurs.get("refus_occupation_chaud", 0)
    diag.nb_refus_occupation_froid = compteurs.get("refus_occupation_froid", 0)
    diag.nb_reports_evenement = compteurs.get("reports_evenement", 0)
    diag.nb_creneaux_manques = compteurs.get("creneaux_manques", 0)
    diag.attente_evenement_max_us = compteurs.get("attente_evenement_max_us", 0)
    return proto.encoder_trame(trame)


def _trame_sys(sequence: int, autonomie_pct: int, etat_code: int = 4) -> bytes:
    trame = proto.nouvelle_trame()
    trame.type = proto.T_SYS
    trame.sequence = sequence
    sys_trame = trame.u.sys
    sys_trame.t0_us = sequence * 1_000_000
    sys_trame.tension_batterie_mv = 3900
    sys_trame.courant_batterie_ma = 180
    sys_trame.etat = etat_code
    sys_trame.autonomie_pct = autonomie_pct
    sys_trame.remplissage_tampon_pct = 10
    sys_trame.charge_cpu_pct = 40
    sys_trame.marge_pile_min_pct = 60
    return proto.encoder_trame(trame)


def _trame_chaud(sequence: int, vitesse_sol_cms: int = 0,
                 qualite: int = 0) -> bytes:
    """Trame radio CHAUD (0x20) — CDC EF-302/304, defaut D2. Charge LIBRE
    dans `airc_trames.h` : on la serialise avec `airc_serialiser_chaud`
    (le meme code que le firmware), puis on l'encadre avec `encoder_brut`
    comme n'importe quelle charge non structuree par le decodeur commun."""
    v = proto.ffi.new("AircChaud *")
    v.t0_us = sequence * 40_000
    v.latitude_udeg = 45_000_000
    v.longitude_udeg = 5_000_000
    v.vitesse_sol_cms = vitesse_sol_cms
    v.drapeaux_qualite = qualite
    tampon = proto.ffi.new("uint8_t[16]")
    n = proto.lib.airc_serialiser_chaud(v, tampon, 16)
    assert n > 0, f"airc_serialiser_chaud a echoue : {n}"
    charge = bytes(proto.ffi.buffer(tampon, n))
    return proto.encoder_brut(proto.T_CHAUD, sequence, charge)


def _trame_froid(sequence: int, autonomie_pct: int = 80, etat_code: int = 4,
                 qualite: int = 0) -> bytes:
    """Trame radio FROID (0x21) — CDC EF-302/304, defaut D3. Meme principe
    que `_trame_chaud` : `airc_serialiser_froid` puis `encoder_brut`."""
    v = proto.ffi.new("AircFroid *")
    v.t0_us = sequence * 200_000
    v.latitude_udeg = 45_000_000
    v.longitude_udeg = 5_000_000
    v.tension_batterie_mv = 3900
    v.courant_batterie_ma = 180
    v.etat = etat_code
    v.autonomie_pct = autonomie_pct
    v.remplissage_tampon_pct = 10
    v.charge_cpu_pct = 40
    v.marge_pile_min_pct = 60
    v.nb_satellites = 12
    v.type_fix = 3
    v.drapeaux_qualite = qualite
    tampon = proto.ffi.new("uint8_t[25]")
    n = proto.lib.airc_serialiser_froid(v, tampon, 25)
    assert n > 0, f"airc_serialiser_froid a echoue : {n}"
    charge = bytes(proto.ffi.buffer(tampon, n))
    return proto.encoder_brut(proto.T_FROID, sequence, charge)


def auto_verification() -> None:
    """Verifie sur des trames REELLES que le presentateur ne ment pas.

    Chaque assertion correspond a une exigence nommee. Les trames sont
    produites par `protocole.encoder_trame`, donc par `libairc.so` : ce test
    echoue aussi si la bibliotheque commune est desynchronisee du PC.
    """
    reglages = Reglages(accel_mg_par_lsb=16000.0 / 32768.0,  # QMI8658 +/- 16 g
                        silence_liaison_ms=1e9)             # pas de silence ici
    etat = EtatDashboard(reglages)
    analyseur = proto.Analyseur()

    def alimenter(*trames: bytes, instant: float | None = None) -> None:
        octets = b"".join(trames)
        etat.ingerer(analyseur.alimenter(octets), analyseur.stats, instant)

    # --- 1. sans en-tete ni GNSS, AUCUN chiffre n'est publie ---------------
    vue = etat.instantane()
    assert vue["vitesse"]["valeur"] is None, "vitesse inventee sans GNSS"
    assert vue["vitesse"]["validite"] == V_INDISPONIBLE
    assert vue["session"]["presente"] is False
    assert vue["delta_time"]["valeur_s"] is None, \
        "delta-time invente sans analyse de tours (EF-608)"

    # --- 2. vitesse : 97,2 m/s plein nord = 349,9 km/h ---------------------
    # 97 222 mm/s * 3,6 / 1000 = 349,999 km/h
    base = time.monotonic()
    alimenter(_trame_entete(1), _trame_gnss(2, 97_222, 0), instant=base)
    vue = etat.instantane()
    assert abs(vue["vitesse"]["valeur"] - 349.999) < 0.05, vue["vitesse"]
    assert vue["vitesse"]["validite"] == V_VALIDE, vue["vitesse"]["raisons"]
    assert vue["session"]["sources"]["gnss"] is True
    assert vue["session"]["profil_nom"].startswith("A")

    # --- 3. peremption : la meme trame, 3 s plus tard, n'est plus courante --
    vue = etat.instantane()
    etat._derniere_reception = base           # gel de l'horloge de reception
    vue_perimee = EtatDashboard(reglages)
    alimenter_temps = time.monotonic() - 3.0
    autre = proto.Analyseur()
    vue_perimee.ingerer(autre.alimenter(_trame_entete(1) + _trame_gnss(2, 97_222, 0)),
                        autre.stats, alimenter_temps)
    resultat = vue_perimee.instantane()["vitesse"]
    assert resultat["validite"] == V_PERIME, resultat
    assert resultat["valeur"] is not None, \
        "la valeur brute reste affichee, marquee perimee (ENF-301)"

    # --- 4. fix degrade : valeur conservee, validite abaissee --------------
    degrade = EtatDashboard(reglages)
    troisieme = proto.Analyseur()
    degrade.ingerer(
        troisieme.alimenter(_trame_entete(1)
                            + _trame_gnss(2, 10_000, 0, fix=2,
                                          qualite=proto.Q_FIX_DEGRADE)),
        troisieme.stats)
    resultat = degrade.instantane()["vitesse"]
    assert resultat["validite"] == V_DEGRADE, resultat
    assert "FIX_DEGRADE" in resultat["drapeaux"]

    # --- 5. diagramme g-g : echelle declaree, ecretage exclu ---------------
    # 2048 LSB * 0,48828125 mg/LSB = 1000 mg = 1,000 g
    alimenter(_trame_accel(3, x_lsb=2048, y_lsb=0))
    vue = etat.instantane()
    assert abs(vue["gg"]["courant"]["longitudinal_g"] - 1.0) < 1e-3, vue["gg"]
    enveloppe_avant = max(vue["gg"]["enveloppe"])
    assert abs(enveloppe_avant - 1.0) < 1e-3
    alimenter(_trame_accel(4, x_lsb=32000, y_lsb=0, qualite=proto.Q_ECRETE))
    vue = etat.instantane()
    assert abs(max(vue["gg"]["enveloppe"]) - enveloppe_avant) < 1e-3, \
        "un bloc ECRETE a contamine l'enveloppe (EF-613)"
    assert vue["gg"]["points_exclus"] == 40
    assert vue["gg"]["courant"]["suspect"] is True

    # --- 6. sans echelle declaree, aucune valeur en g ----------------------
    sans_echelle = EtatDashboard(Reglages(accel_mg_par_lsb=None))
    quatrieme = proto.Analyseur()
    sans_echelle.ingerer(quatrieme.alimenter(_trame_accel(1, 2048, 0)),
                         quatrieme.stats)
    vue_sans = sans_echelle.instantane()
    assert vue_sans["gg"]["courant"] is None
    assert vue_sans["gg"]["disponible"] is False
    assert vue_sans["gg"]["raison"]

    # --- 7. alerte d'evenement : trois elements obligatoires (EF-702) ------
    alimenter(_trame_sys(5, autonomie_pct=80),
              _trame_evenement(6, proto.EVT_IMPACT, gravite=3))
    vue = etat.instantane()
    impacts = [a for a in vue["alertes"]["liste"] if a["id"] == "evt_3"]
    assert impacts, "alerte impact absente en etat ARME"
    assert impacts[0]["niveau"] == NIVEAU_WARNING
    assert impacts[0]["action"] and impacts[0]["cause"]
    assert vue["alertes"]["master_warning"] is True

    # --- 8. acquittement (EF-705) -----------------------------------------
    etat.acquitter(impacts[0]["cle"])
    vue = etat.instantane()
    impacts = [a for a in vue["alertes"]["liste"] if a["id"] == "evt_3"]
    assert impacts[0]["acquittee"] is True
    assert vue["alertes"]["master_warning"] is False, \
        "le master warning doit s'eteindre apres acquittement"

    # --- 9. inhibition par phase (EF-703) ---------------------------------
    stand = EtatDashboard(reglages)
    cinquieme = proto.Analyseur()
    stand.ingerer(cinquieme.alimenter(
        _trame_entete(1) + _trame_sys(2, 90, etat_code=1)       # STAND
        + _trame_evenement(3, proto.EVT_IMPACT, gravite=3)), cinquieme.stats)
    vue_stand = stand.instantane()
    assert not [a for a in vue_stand["alertes"]["liste"] if a["id"] == "evt_3"], \
        "alerte impact levee au stand (EF-703)"
    assert vue_stand["evenements"][0]["inhibee"] == "phase (EF-703)", \
        "l'evenement inhibe doit rester visible dans l'historique"

    # --- 10. cloison experimentale (EF-951, EF-952, EF-954) ---------------
    alimenter(proto.encoder_brut(proto.T_EXP_ORDRE, 7, b"\x01\x02\x03\x04"))
    vue = etat.instantane()
    exp = vue["experimental"]
    assert exp["exp_total_trames"] == 1
    assert all(cle.startswith("exp_") for cle in exp), \
        "cle experimentale sans prefixe exp_ (EF-952)"
    for ligne in exp["exp_lignes"]:
        assert all(cle.startswith("exp_") for cle in ligne), \
            "cle experimentale sans prefixe exp_ (EF-952)"
        assert ligne["exp_drapeau"], "sortie experimentale sans drapeau (EF-956)"
    etablies = {c: v for c, v in vue.items() if c != "experimental"}
    texte_etabli = json.dumps(etablies, ensure_ascii=False)
    assert "exp_" not in texte_etabli, \
        "une grandeur experimentale a fuit dans les grandeurs etablies (EF-951)"
    assert not any(a["id"].startswith("exp_") for a in vue["alertes"]["liste"]), \
        "une fonction experimentale a leve une alerte (EF-953)"

    # --- 11. un evenement marque EXPERIMENTAL n'alerte pas (EF-953) -------
    marque = EtatDashboard(reglages)
    sixieme = proto.Analyseur()
    marque.ingerer(sixieme.alimenter(
        _trame_entete(1) + _trame_sys(2, 90, etat_code=5)       # RUN
        + _trame_evenement(3, proto.EVT_DEFAUT_SYS, gravite=3,
                           qualite=proto.Q_EXPERIMENTAL)), sixieme.stats)
    vue_marque = marque.instantane()
    assert not [a for a in vue_marque["alertes"]["liste"] if a["id"] == "evt_9"], \
        "un evenement d'origine experimentale a leve une alerte (EF-953)"

    # --- 12. Alerte incomplete refusee (EF-702) ---------------------------
    for champs in ({"message": ""}, {"cause": ""}, {"action": ""}):
        arguments = {"identifiant": "essai", "niveau": NIVEAU_CAUTION,
                     "message": "M", "cause": "C", "action": "A"}
        arguments.update(champs)
        try:
            Alerte(**arguments)
        except ValueError:
            pass
        else:
            raise AssertionError(f"alerte incomplete acceptee : {champs}")
    try:
        Alerte("exp_ordre", NIVEAU_CAUTION, "M", "C", "A")
    except ValueError:
        pass
    else:
        raise AssertionError("une alerte experimentale a ete acceptee (EF-953)")

    # --- 13. comptage des paquets manquants -------------------------------
    lien = EtatDashboard(reglages)
    septieme = proto.Analyseur()
    lien.ingerer(septieme.alimenter(
        _trame_gnss(10, 0, 0) + _trame_gnss(14, 0, 0)
        + proto.encoder_brut(proto.T_LIEN, 15, b"\x00" * 8)), septieme.stats)
    vue_lien = lien.instantane()["liaison"]
    assert vue_lien["paquets_manquants"] == 3, vue_lien
    assert vue_lien["rssi_dbm"] is None and vue_lien["raison_rssi"], \
        "un RSSI a ete invente alors que la charge LIEN n'est pas figee"
    assert "8 octets" in vue_lien["raison_rssi"], vue_lien["raison_rssi"]
    lien.publier_lien(rssi_dbm=-92.0, snr_db=7.5, pertes_station=12)
    vue_lien = lien.instantane()["liaison"]
    assert vue_lien["rssi_dbm"] == -92.0 and vue_lien["snr_db"] == 7.5, vue_lien

    # --- 14. envoi incremental des traces ---------------------------------
    complet = etat.instantane()
    nombre_total = len(complet["trajectoire"]["points"])
    suite = etat.instantane(index_traj=complet["trajectoire"]["index"])
    assert suite["trajectoire"]["points"] == [], "points de trace renvoyes deux fois"
    assert nombre_total >= 1
    assert suite["trajectoire"]["reinitialiser"] is False

    # --- 15. serialisation JSON stricte -----------------------------------
    # allow_nan=False : un NaN qui traverse en JSON devient `null` cote client,
    # c'est-a-dire une absence silencieuse. On veut une exception.
    json.dumps(etat.instantane(), ensure_ascii=False, allow_nan=False)

    # --- 16. anneau : perte de rattrapage annoncee ------------------------
    anneau = Anneau(3)
    for valeur in range(5):
        anneau.ajouter(valeur)
    debut, elements, reinitialiser = anneau.depuis(0)
    assert reinitialiser is True and debut == 2 and elements == [2, 3, 4]

    # --- 17. profil touring : le delta-time devient dominant (EF-710) ------
    touring = EtatDashboard(reglages)
    huitieme = proto.Analyseur()
    touring.ingerer(huitieme.alimenter(_trame_entete(1, profil=PROFIL_TOURING)),
                    huitieme.stats)
    vue_touring = touring.instantane()
    assert vue_touring["profil_dominant"] == "delta_time", vue_touring
    assert vue_touring["delta_time"]["validite"] == V_INDISPONIBLE
    touring.publier_delta_time(-0.312, V_VALIDE, [], reference="tour 4",
                               secteur="S2")
    vue_touring = touring.instantane()
    assert vue_touring["delta_time"]["valeur_s"] == -0.312
    assert vue_touring["delta_time"]["reference"] == "tour 4"

    # --- 18. les alertes du dashboard gardent leur age et leur occurrence --
    age = EtatDashboard(Reglages(silence_liaison_ms=1e9,
                                 accel_mg_par_lsb=0.48828125))
    neuvieme = proto.Analyseur()
    age.ingerer(neuvieme.alimenter(_trame_entete(1) + _trame_sys(2, 5)),
                neuvieme.stats)
    premiere = [a for a in age.instantane()["alertes"]["liste"]
                if a["id"] == "autonomie_critique"]
    seconde = [a for a in age.instantane()["alertes"]["liste"]
               if a["id"] == "autonomie_critique"]
    assert premiere and seconde
    assert premiere[0]["cle"] == seconde[0]["cle"], \
        "l'occurrence change a chaque rafraichissement : "
    assert seconde[0]["depuis_s"] >= premiere[0]["depuis_s"]

    # --- 19. compteurs de renoncement (AIRC_T_DIAG, CDC ENF-306, D9) -------
    #
    # ⚠️ Le defaut corrige ici : ces compteurs sont incrementes correctement
    # cote firmware, mais aucun lecteur ne les affichait. On verifie la
    # chaine complete jusqu'a l'onglet SYSTEME du dashboard.

    # a) avant toute trame DIAG : absence EXPLICITE, pas un zero muet.
    frais = EtatDashboard(reglages)
    dixieme = proto.Analyseur()
    frais.ingerer(dixieme.alimenter(_trame_entete(1)), dixieme.stats)
    diag_vide = frais.instantane()["systeme"]["diag"]
    assert diag_vide["disponible"] is False
    assert diag_vide["raison"], "une absence sans raison est un tiret muet"

    # b) un releve a huit compteurs a zero est publie comme tel : DISPONIBLE
    #    et zero, distinct de l'absence ci-dessus.
    alimenter(_trame_diag(20, t0_us=1_000_000))
    diag_zero = etat.instantane()["systeme"]["diag"]
    assert diag_zero["disponible"] is True
    assert diag_zero["t0_us"] == 1_000_000
    assert len(diag_zero["compteurs"]) == 8, \
        "les huit compteurs doivent tous etre restitues, meme a zero"
    assert all(c["valeur"] == 0 for c in diag_zero["compteurs"])

    # c) des compteurs non nuls traversent jusqu'au client, valeurs EXACTES,
    #    rien de recalcule ni d'arrondi.
    alimenter(_trame_diag(21, t0_us=2_000_000, renoncements_spi=3,
                          cmd_perdues=1, creneaux_manques=2,
                          attente_evenement_max_us=45_000))
    diag_vue = etat.instantane()["systeme"]["diag"]
    assert diag_vue["disponible"] is True and diag_vue["t0_us"] == 2_000_000
    valeurs = {c["cle"]: c["valeur"] for c in diag_vue["compteurs"]}
    assert valeurs["renoncements_spi"] == 3, valeurs
    assert valeurs["cmd_perdues"] == 1
    assert valeurs["creneaux_manques"] == 2
    assert valeurs["attente_evenement_max_us"] == 45_000
    assert valeurs["renoncements_wire"] == 0, \
        "un compteur non touche doit rester a zero, pas disparaitre"
    # chaque compteur porte sa description en clair (pas un code a chercher
    # dans airc_trames.h).
    assert all(c["description"] for c in diag_vue["compteurs"])

    # d) serialisable en JSON strict, comme le reste de l'instantane.
    json.dumps(etat.instantane(), ensure_ascii=False, allow_nan=False)

    # --- 20. incertitude declaree (AIRC_T_INCERT, CDC EF-613) ---------------
    #
    # ⚠️ Le defaut corrige ici : une masse (ou un diametre de pneu, un rapport
    # final) saisie en configuration n'a pendant longtemps ete distinguable
    # nulle part d'une valeur mesuree. Ce bloc verifie que l'incertitude
    # declaree traverse jusqu'a `session.incertitude`, et que son ABSENCE (ce
    # firmware ne la declare pas) ne se confond jamais avec une declaration
    # de zero (mesuree/pesee).

    # a) sans trame INCERT du tout : absence EXPLICITE, jamais des zeros.
    sans_incert = EtatDashboard(reglages)
    onzieme = proto.Analyseur()
    sans_incert.ingerer(onzieme.alimenter(_trame_entete(1)), onzieme.stats)
    assert sans_incert.instantane()["session"]["incertitude"] is None, (
        "un firmware qui ne declare pas AIRC_T_INCERT ne doit JAMAIS "
        "produire une incertitude a zero par defaut (EF-613)")

    # b) avec une trame INCERT : les trois valeurs EXACTES traversent.
    avec_incert = EtatDashboard(reglages)
    douzieme = proto.Analyseur()
    avec_incert.ingerer(
        douzieme.alimenter(_trame_entete(1)
                           + _trame_incert(2, masse_pmille=120,
                                           diametre_pmille=50,
                                           rapport_pmille=200)),
        douzieme.stats)
    inc = avec_incert.instantane()["session"]["incertitude"]
    assert inc is not None
    assert inc["masse_g_pmille"] == 120
    assert inc["diametre_pneu_um_pmille"] == 50
    assert inc["rapport_final_x1000_pmille"] == 200

    # c) incertitude declaree NULLE (mesuree/pesee) : distincte de l'absence
    #    ci-dessus — {"masse_g_pmille": 0, ...} n'est PAS `None`.
    pesee = EtatDashboard(reglages)
    treizieme = proto.Analyseur()
    pesee.ingerer(treizieme.alimenter(_trame_entete(1) + _trame_incert(2)),
                 treizieme.stats)
    inc_pesee = pesee.instantane()["session"]["incertitude"]
    assert inc_pesee is not None and inc_pesee["masse_g_pmille"] == 0, (
        "une incertitude declaree a 0 doit rester DISPONIBLE (dict de "
        "zeros), distincte de l'absence totale de declaration (None)")

    # d) un nouveau run (nouvel en-tete) efface l'incertitude du run
    #    precedent : elle ne doit JAMAIS survivre, credite au mauvais run.
    quatorzieme = proto.Analyseur()
    avec_incert.ingerer(quatorzieme.alimenter(_trame_entete(3)),
                       quatorzieme.stats)
    assert avec_incert.instantane()["session"]["incertitude"] is None, (
        "l'incertitude d'un run precedent a survecu a un nouvel en-tete "
        "(EF-613) : elle serait credite au mauvais vehicule/config"
    )

    # e) serialisable en JSON strict.
    json.dumps(avec_incert.instantane(), ensure_ascii=False, allow_nan=False)

    # --- 21. CHAUD et FROID atteignent l'etat publie (P3) -------------------
    #
    # ⚠️ Le defaut corrige ici : le vehicule n'emet sur la radio QUE des
    # trames CHAUD et FROID (CDC EF-302/304, defauts D2/D3) — le dashboard
    # les jetait (0 occurrence de `vitesse_sol_cms` dans ce fichier). Un
    # vehicule qui emet parfaitement affichait un ecran vide.

    # a) CHAUD seule (pas de GNSS complet) : la vitesse dominante vient de
    #    `vitesse_sol_cms`, decodee par `protocole._lire_chaud` /
    #    `airc_deserialiser_chaud` — jamais un struct.unpack ecrit ici.
    # 2500 cm/s = 25,00 m/s = 90,0 km/h
    radio = EtatDashboard(reglages)
    quinzieme = proto.Analyseur()
    radio.ingerer(quinzieme.alimenter(_trame_entete(1)
                                      + _trame_chaud(2, vitesse_sol_cms=2500)),
                 quinzieme.stats)
    vue_radio = radio.instantane()
    assert abs(vue_radio["vitesse"]["valeur"] - 90.0) < 0.05, vue_radio["vitesse"]
    assert vue_radio["vitesse"]["validite"] == V_VALIDE, vue_radio["vitesse"]
    assert vue_radio["vitesse"]["source"].startswith("Radio CHAUD")

    # b) FROID seule : l'etat systeme (armement, autonomie) et l'etat
    #    machine (etat_code) viennent de FROID, decodee par
    #    `protocole._lire_froid` / `airc_deserialiser_froid`.
    seizieme = proto.Analyseur()
    radio.ingerer(seizieme.alimenter(_trame_froid(3, autonomie_pct=64,
                                                  etat_code=5)),  # RUN
                 seizieme.stats)
    vue_radio = radio.instantane()
    assert vue_radio["systeme"]["autonomie"]["valeur"] == 64, \
        vue_radio["systeme"]["autonomie"]
    assert vue_radio["systeme"]["autonomie"]["validite"] == V_VALIDE
    assert vue_radio["systeme"]["etat_code"] == 5
    assert vue_radio["systeme"]["source_energie"].startswith("FROID")

    # c) Q_SOURCE_ABSENTE sur CHAUD : ni alerte, ni validite "mesuree" — la
    #    RAISON est publiee, la vitesse reste None (bullet 2, P3 : EF-613).
    muet = EtatDashboard(reglages)
    dix_septieme = proto.Analyseur()
    muet.ingerer(dix_septieme.alimenter(
        _trame_entete(1) + _trame_chaud(2, vitesse_sol_cms=0,
                                        qualite=proto.Q_SOURCE_ABSENTE)),
        dix_septieme.stats)
    vue_muet = muet.instantane()["vitesse"]
    assert vue_muet["valeur"] is None, \
        "une source GNSS absente a produit une vitesse (EF-613)"
    assert vue_muet["validite"] == V_INDISPONIBLE, vue_muet
    assert vue_muet["raisons"], "une valeur indisponible doit porter sa raison"

    # d) autonomie_pct inconnue (Q_SOURCE_ABSENTE sur FROID) : PAS 0 %, pas
    #    d'alerte "AUTONOMIE CRITIQUE" fabriquee sur une valeur qu'on ignore
    #    (bullet 3, P3 ; M9 de l'inventaire). Un pack a 0 % et un pack non
    #    caracterise sont deux situations opposees.
    inconnue = EtatDashboard(reglages)
    dix_huitieme = proto.Analyseur()
    inconnue.ingerer(dix_huitieme.alimenter(
        _trame_entete(1) + _trame_froid(2, autonomie_pct=0,
                                        qualite=proto.Q_SOURCE_ABSENTE)),
        dix_huitieme.stats)
    vue_inconnue = inconnue.instantane()
    assert vue_inconnue["systeme"]["autonomie"]["valeur"] is None, (
        "autonomie_pct=0 avec Q_SOURCE_ABSENTE a ete publie comme une "
        "mesure : un pack a 0 % et un pack non caracterise sont confondus"
    )
    assert vue_inconnue["systeme"]["autonomie"]["validite"] == V_INDISPONIBLE
    assert vue_inconnue["systeme"]["autonomie"]["raisons"], \
        "l'autonomie inconnue doit porter sa raison, pas un tiret muet"
    assert not [a for a in vue_inconnue["alertes"]["liste"]
               if a["id"] in ("autonomie_critique", "autonomie_basse")], \
        "une alerte autonomie a ete levee sur une source absente (EF-613)"

    # e) serialisable en JSON strict, comme le reste de l'instantane.
    json.dumps(vue_radio, ensure_ascii=False, allow_nan=False)
    json.dumps(vue_inconnue, ensure_ascii=False, allow_nan=False)

    # --- 22. la latence publiee est celle de la CHAINE, pas l'age de la
    #         donnee (constat du 2 septembre 2026) ------------------------
    #
    # ⚠️ Le defaut corrige ici : `latence_ms` etait recalcule dans
    # `instantane()` comme `maintenant - _derniere_reception`, c'est-a-dire
    # l'AGE de la trame la plus fraiche — la formule deja publiee sous son
    # vrai nom dans `liaison.silence_ms`. Le vehicule emettant une rafale
    # FROID+LIEN a 5,07 Hz (mesure reelle : 76 + 76 trames en 15 s), cet age
    # oscille entre 0 et 197 ms selon l'instant d'observation. Le dashboard
    # annoncait donc « LATENCE HORS BUDGET — 198 ms contre 100 » et conseillait
    # de fermer des onglets, pour une periode d'emission radio que le portable
    # ne cause pas et ne peut pas corriger. Une valeur fausse d'apparence
    # juste, dans un champ nomme comme une preuve d'EF-708.

    # a) la chaine REELLE, de bout en bout : Lecteur -> COBS -> analyseur ->
    #    etat. C'est le seul cas qui prouve le cablage des deux moities du
    #    correctif (le lecteur date la lecture, l'etat en deduit la latence).
    class _SourceRafale(SourceOctets):
        """Le pont USB : une rafale de blocs COBS, puis plus rien.

        Deux blocs distincts, comme sur le cable mesure (34 et 115 octets,
        une trame par bloc), pour que le chemin multi-blocs soit exerce.
        """

        def __init__(self) -> None:
            self._reste = [cobs.encoder(_trame_entete(1))
                           + cobs.encoder(_trame_froid(2, etat_code=4))]

        def lire(self, delai_s: float) -> bytes:
            if self._reste:
                return self._reste.pop(0)
            time.sleep(min(delai_s, 0.005))
            return b""

    chaine = EtatDashboard(Reglages(silence_liaison_ms=1e9))
    lecteur_essai = Lecteur(_SourceRafale(), chaine, 0.01)
    lecteur_essai.start()
    try:
        chaine.attendre(0, 2.0)          # reveille des la publication du lot
    finally:
        lecteur_essai.arreter()
        lecteur_essai.join(2.0)
    vue_chaine = chaine.instantane()
    assert vue_chaine["systeme"]["etat_code"] == 4, \
        "la trame FROID n'a pas traverse la chaine COBS : cas 22 sans objet"
    assert vue_chaine["latence_ms"] is not None, \
        "chaine reelle : la latence doit etre MESUREE, pas inconnue"
    assert vue_chaine["latence_ms"] <= chaine.reglages.budget_latence_ms, \
        f"latence de chaine hors budget sur un lot instantane : {vue_chaine}"
    assert not [a for a in vue_chaine["alertes"]["liste"]
                if a["id"] == "latence"], "alerte de latence sur une chaine saine"

    # b) la MEME chaine, la donnee vieillie de 198 ms — l'ecart entre deux
    #    rafales a 5,07 Hz. L'age remonte sous son vrai nom ; la latence, elle,
    #    ne bouge pas d'une milliseconde et n'alerte pas.
    with chaine._condition:
        chaine._derniere_reception -= 0.198
    vue_agee = chaine.instantane()
    assert vue_agee["liaison"]["silence_ms"] >= 197, vue_agee["liaison"]
    assert vue_agee["latence_ms"] == vue_chaine["latence_ms"], (
        "l'age de la donnee a de nouveau contamine la latence : c'est "
        "exactement le defaut du 2 septembre 2026")
    assert not [a for a in vue_agee["alertes"]["liste"] if a["id"] == "latence"], (
        "« LATENCE HORS BUDGET » levee sur la cadence d'emission du vehicule")

    # c) le correctif ne desarme pas l'alerte, il la rebranche : une chaine
    #    reellement lente (500 ms entre lecture et publication) est denoncee,
    #    et l'action proposee nomme le vrai levier.
    lente = EtatDashboard(Reglages(silence_liaison_ms=1e9))
    dix_neuvieme = proto.Analyseur()
    lente.ingerer(dix_neuvieme.alimenter(_trame_entete(1)), dix_neuvieme.stats,
                  instant_lecture=time.monotonic() - 0.5)
    vue_lente = lente.instantane()
    assert vue_lente["latence_ms"] >= 500.0, vue_lente["latence_ms"]
    alerte_lente = [a for a in vue_lente["alertes"]["liste"]
                    if a["id"] == "latence"]
    assert alerte_lente, "une chaine a 500 ms ne declenche plus rien"
    assert "periode_min_envoi_ms" in alerte_lente[0]["action"], \
        "l'action doit nommer un levier qui agit vraiment sur cette mesure"

    # d) trames fabriquees, sans instant de lecture declare : la latence est
    #    INCONNUE et le DIT. Surtout pas 0, qui affirmerait une chaine
    #    instantanee sur une mesure qui n'a jamais eu lieu.
    fabriquee = EtatDashboard(Reglages(silence_liaison_ms=1e9))
    vingtieme = proto.Analyseur()
    fabriquee.ingerer(vingtieme.alimenter(_trame_entete(1)), vingtieme.stats)
    vue_fabriquee = fabriquee.instantane()
    assert vue_fabriquee["latence_ms"] is None, (
        "une latence jamais mesuree a ete publiee comme un chiffre")
    assert vue_fabriquee["latence_raison"], \
        "une absence sans raison est un tiret muet (ENF-306)"
    assert not [a for a in vue_fabriquee["alertes"]["liste"]
                if a["id"] == "latence"], \
        "alerte levee sur une latence non mesuree"

    # e) un instant de lecture dans le futur est REFUSE, pas ramene a zero.
    futur = EtatDashboard(Reglages(silence_liaison_ms=1e9))
    vingt_et_unieme = proto.Analyseur()
    futur.ingerer(vingt_et_unieme.alimenter(_trame_entete(1)),
                  vingt_et_unieme.stats,
                  instant_lecture=time.monotonic() + 10.0)
    vue_futur = futur.instantane()
    assert vue_futur["latence_ms"] is None, \
        "un instant de lecture incoherent a produit une latence"
    assert "futur" in vue_futur["latence_raison"], vue_futur["latence_raison"]

    # f) serialisable en JSON strict, comme le reste de l'instantane.
    json.dumps(vue_agee, ensure_ascii=False, allow_nan=False)
    json.dumps(vue_fabriquee, ensure_ascii=False, allow_nan=False)


# ---------------------------------------------------------------------------
# Point d'entree
# ---------------------------------------------------------------------------

def construire_analyseur_arguments() -> argparse.ArgumentParser:
    analyseur = argparse.ArgumentParser(
        description="AI_RC — dashboard temps reel (CDC EF-708 a EF-710)")
    analyseur.add_argument("--source", help="'-' | tcp:hote:port | fifo:/chemin "
                                            "| /dev/ttyACM0 | /chemin/log.airc")
    analyseur.add_argument("--bauds", type=int, default=None,
                           help="vitesse du port serie (ex. 921600)")
    analyseur.add_argument("--hote", default=None,
                           help="adresse d'ecoute (defaut 127.0.0.1)")
    analyseur.add_argument("--port", type=int, default=None,
                           help="port HTTP (defaut 8770)")
    analyseur.add_argument("--reglages", type=Path,
                           default=DOSSIER_CONFIG / "dashboard.cfg",
                           help="fichier de reglages (format .cfg du projet)")
    analyseur.add_argument("--accel-mg-par-lsb", type=float, default=None,
                           help="facteur d'echelle accelerometre ; sans lui, "
                                "aucune valeur en g n'est affichee")
    analyseur.add_argument("--capacite-pack-mah", type=float, default=None,
                           help="capacite du pack, pour convertir l'autonomie "
                                "en minutes")
    analyseur.add_argument("--page", type=Path, default=PAGE_PAR_DEFAUT)
    analyseur.add_argument("--verifier", action="store_true",
                           help="execute l'auto-verification et quitte")
    analyseur.add_argument("--verbeux", action="store_true")
    return analyseur


def main(arguments: Sequence[str] | None = None) -> int:
    """Lance l'auto-verification puis, si une source est fournie, le serveur."""
    options = construire_analyseur_arguments().parse_args(arguments)
    logging.basicConfig(
        level=logging.DEBUG if options.verbeux else logging.INFO,
        format="%(asctime)s %(levelname)-7s %(message)s")

    # L'auto-verification tourne AVANT de servir quoi que ce soit : elle coute
    # quelques millisecondes et elle prouve que libairc.so est bien celle que
    # ce code attend. Un dashboard qui demarre sur une bibliotheque desaccordee
    # afficherait des chiffres credibles et faux.
    auto_verification()
    journal.info("auto-verification passee")
    if options.verifier:
        return 0

    if not options.source:
        journal.error("aucune source : utiliser --source (voir --help)")
        return 2

    reglages = charger_reglages(options.reglages)
    if options.hote is not None:
        reglages.hote = options.hote
    if options.port is not None:
        reglages.port = options.port
    if options.accel_mg_par_lsb is not None:
        reglages.accel_mg_par_lsb = options.accel_mg_par_lsb
    if options.capacite_pack_mah is not None:
        reglages.capacite_pack_mah = options.capacite_pack_mah
    for avertissement in reglages.avertissements:
        journal.warning("%s", avertissement)
    if reglages.accel_mg_par_lsb is None:
        journal.warning("accel_mg_par_lsb non declare : le diagramme g-g "
                        "restera vide (aucune echelle ne sera supposee)")

    etat = EtatDashboard(reglages)
    try:
        source = construire_source(options.source, options.bauds)
    except (OSError, ValueError) as erreur:
        journal.error("source inutilisable (%s) : %s", options.source, erreur)
        return 2

    lecteur = Lecteur(source, etat, reglages.periode_min_envoi_ms / 1000.0)
    lecteur.start()

    try:
        serveur = demarrer_serveur(etat, options.page, reglages.hote,
                                   reglages.port, options.verbeux)
    except OSError as erreur:
        journal.error("ecoute impossible sur %s:%d : %s",
                      reglages.hote, reglages.port, erreur)
        lecteur.arreter()
        return 2

    journal.info("dashboard sur http://%s:%d/  — source : %s",
                 reglages.hote, reglages.port, source.description)
    try:
        while lecteur.is_alive():
            lecteur.join(0.5)
        if lecteur.erreur_fatale:
            journal.error("le lecteur s'est arrete : %s", lecteur.erreur_fatale)
            return 1
    except KeyboardInterrupt:
        journal.info("arret demande")
    finally:
        lecteur.arreter()
        serveur.shutdown()
        source.fermer()
    return 0


if __name__ == "__main__":
    sys.exit(main())
