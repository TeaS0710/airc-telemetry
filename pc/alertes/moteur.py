"""Moteur de regles d'alerte — hierarchie EICAS / ECAM.   CDC EF-701 a EF-707.

Ce module ne contient AUCUNE regle. Les regles, leurs seuils, leurs niveaux et
leurs inhibitions vivent dans `config/alertes.cfg` (EF-707) : on ajoute une
alerte en editant un fichier texte, sans recompilation ni reflash.

Ce que ce module garantit, et qui ne se delegue pas a un fichier de config :

  EF-702  toute alerte porte TROIS elements — message court, cause MESUREE,
          action suggeree. Une regle sans action est REFUSEE au chargement.
  EF-703  inhibition par phase : la machine a etats conditionne quelles regles
          sont evaluees. Pas d'alerte impact au stand.
  EF-409  confirmation sur N echantillons consecutifs, et hysterese DISTINCTE
          au retour, elle aussi confirmee. Une alerte qui crie faux une fois
          est ignoree pour toujours.
  EF-704  master warning / master caution derives des alertes actives.
  EF-705  acquittement, qui eteint l'indicateur global sans effacer l'alerte.
  EF-706  WARNING = son continu, CAUTION = son unique, ADVISORY et STATUS muets.
  EF-953  ⚠️ cloison experimentale : le moteur REFUSE de declarer une regle dont
          une entree porte le prefixe `exp_`, et le dit. Un drapeau
          Q_EXPERIMENTAL sur une entree rend en outre la regle non evaluable,
          toujours, sans reglage possible.
  EX-08   une entree absente ne vaut PAS zero : la regle se desactive et se
          nomme dans `Bilan.indisponibles`. Un log sans une source se traite
          sans erreur, en desactivant les analyses concernees.

⚠️ LE POINT LE PLUS IMPORTANT. Ce moteur ne repond jamais « pas d'alerte »
quand il n'a pas pu conclure. Entree manquante, valeur non finie, drapeau de
qualite bloquant, expression en erreur : la regle bascule INDISPONIBLE, elle
est nommee avec son motif, et le journal le garde. Le silence par ignorance et
le silence par mesure ne se confondent nulle part.

Tracabilite (EF-702, ENF-306) : chaque transition journalise l'horodatage,
l'etat de la machine, et la VALEUR de chaque entree au moment du declenchement.
Un run se rejuge apres coup, seuils changes, sans le refaire.
"""

from __future__ import annotations

import ast
import math
import sys
from collections import deque
from dataclasses import dataclass, field
from enum import Enum, IntEnum
from pathlib import Path
from typing import Any, Iterable, Mapping, Sequence

# Les drapeaux de qualite viennent du protocole, qui les tient lui-meme du C.
# Aucune redefinition locale : le jour ou un drapeau bouge dans airc_trames.h,
# il bouge ici sans intervention.
_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))
import protocole  # noqa: E402

RACINE = _RACINE_PC.parent
CHEMIN_REGLES_DEFAUT = RACINE / "config" / "alertes.cfg"

PREFIXE_EXPERIMENTAL = "exp_"   # EF-952 — le prefixe est la cloison


# ---------------------------------------------------------------------------
# Niveaux, etats, transitions
# ---------------------------------------------------------------------------

class Niveau(IntEnum):
    """Hierarchie EF-701. L'ordre numerique EST l'ordre de gravite.

    Croissant : comparer deux niveaux, trier une liste d'alertes ou calculer un
    master indicator se fait par comparaison directe, sans table de priorite a
    maintenir a cote.
    """

    STATUS = 1     # blanc — information d'etat, jamais sonore
    ADVISORY = 2   # cyan  — a savoir, sans son (EF-706)
    CAUTION = 3    # ambre — son unique
    WARNING = 4    # rouge — son continu, action immediate

    @property
    def couleur(self) -> str:
        """Couleur normalisee du niveau, pour le rendu (EF-701)."""
        return {
            Niveau.WARNING: "rouge",
            Niveau.CAUTION: "ambre",
            Niveau.ADVISORY: "cyan",
            Niveau.STATUS: "blanc",
        }[self]

    @property
    def sonore(self) -> bool:
        """EF-706 — seuls WARNING et CAUTION produisent un son."""
        return self >= Niveau.CAUTION


class Etat(Enum):
    """Machine a etats du vehicule — CDC EF-250, baseline.md §1.4.

    L'inhibition par phase (EF-703) s'exprime en termes de ces etats et
    d'aucune autre variable : c'est ce qui la rend verifiable.
    """

    BOOT = "BOOT"
    STAND = "STAND"
    VEILLE = "VEILLE"
    SOMMEIL = "SOMMEIL"
    ARME = "ARME"
    RUN = "RUN"
    REFROIDISSEMENT = "REFROIDISSEMENT"


class Transition(Enum):
    """Ce qui est journalise. Une alerte n'apparait ni ne disparait sans trace."""

    ACTIVATION = "ACTIVATION"
    RETOUR = "RETOUR"
    INHIBITION = "INHIBITION"          # EF-703, changement de phase
    ACQUITTEMENT = "ACQUITTEMENT"      # EF-705
    INDISPONIBILITE = "INDISPONIBILITE"
    DISPONIBILITE = "DISPONIBILITE"


class Son(Enum):
    """EF-706 — le son est le canal principal : en RC le pilote regarde la
    voiture, pas l'ecran."""

    AUCUN = "AUCUN"
    UNIQUE = "UNIQUE"      # CAUTION : une fois, a l'apparition
    CONTINU = "CONTINU"    # WARNING : tant que l'alerte n'est pas acquittee


# Noms de drapeaux acceptes dans `qualite_bloquante`. Les valeurs viennent du
# protocole : ce dictionnaire ne fait que nommer, il ne definit rien.
DRAPEAUX_QUALITE: dict[str, int] = {
    "AUCUN": 0,
    "ECRETE": protocole.Q_ECRETE,
    "HORS_BORNES": protocole.Q_HORS_BORNES,
    "FIGE": protocole.Q_FIGE,
    "SAUT": protocole.Q_SAUT,
    "DEFAUT_TEMPOREL": protocole.Q_DEFAUT_TEMPOREL,
    "FIX_DEGRADE": protocole.Q_FIX_DEGRADE,
    "SATURE": protocole.Q_SATURE,
    "SOURCE_ABSENTE": protocole.Q_SOURCE_ABSENTE,
    "EXPERIMENTAL": protocole.Q_EXPERIMENTAL,
}

# ⚠️ EF-953 — non negociable, ajoute a TOUT masque, y compris a AUCUN. Une
# entree marquee experimentale ne peut pas participer a une alerte, meme si la
# regle a ete ecrite par erreur pour la consommer.
MASQUE_EXPERIMENTAL_IMPOSE = protocole.Q_EXPERIMENTAL


class ErreurRegle(Exception):
    """Refus de declaration d'une regle. Levee au CHARGEMENT, jamais en vol.

    Toutes les erreurs d'un fichier sont accumulees puis levees ensemble : on
    corrige une passe, pas une erreur a la fois (critere des 10 minutes,
    EF-707).
    """

    def __init__(self, motifs: Sequence[str]):
        self.motifs = tuple(motifs)
        super().__init__(
            "regles refusees :\n  - " + "\n  - ".join(self.motifs)
        )


# ---------------------------------------------------------------------------
# Lecture du format de configuration (meme sous-ensemble que vehicule-A.cfg)
# ---------------------------------------------------------------------------

def lire_cfg(chemin: Path | str) -> dict[str, dict[str, str]]:
    """Lit le format « TOML pauvre » du projet : [section] et cle = valeur.

    Volontairement sans dependance : le meme format est analyse a bord en C
    avec un tampon de ligne fixe (ENF-101). Deux analyseurs, une grammaire —
    donc une grammaire qu'on garde minuscule.

    Un doublon de section ou de cle est une ERREUR, pas un ecrasement
    silencieux : dans un fichier de seuils, la seconde definition qui gagne en
    silence est exactement le defaut qu'on ne verra jamais.
    """
    chemin = Path(chemin)
    texte = chemin.read_text(encoding="utf-8")
    sections: dict[str, dict[str, str]] = {}
    courante: dict[str, str] | None = None
    nom_courant = ""
    erreurs: list[str] = []

    for numero, brute in enumerate(texte.splitlines(), start=1):
        ligne = _retirer_commentaire(brute).strip()
        if not ligne:
            continue
        if ligne.startswith("[") and ligne.endswith("]"):
            nom_courant = ligne[1:-1].strip()
            if nom_courant in sections:
                erreurs.append(f"{chemin.name}:{numero} : section [{nom_courant}] en double")
            courante = sections.setdefault(nom_courant, {})
            continue
        if courante is None:
            erreurs.append(f"{chemin.name}:{numero} : couple hors de toute section")
            continue
        if "=" not in ligne:
            erreurs.append(f"{chemin.name}:{numero} : ligne sans « = » : {ligne!r}")
            continue
        cle, valeur = ligne.split("=", 1)   # une seule fois : « >= » survit
        cle = cle.strip()
        if cle in courante:
            erreurs.append(f"{chemin.name}:{numero} : cle « {cle} » en double dans [{nom_courant}]")
        courante[cle] = valeur.strip()

    if erreurs:
        raise ErreurRegle(erreurs)
    return sections


def _retirer_commentaire(ligne: str) -> str:
    """Coupe un commentaire « # » en debut de ligne ou precede d'un espace.

    Pourquoi pas n'importe quel « # » : une action suggeree est du texte libre
    destine au pilote, et peut legitimement en contenir. La regle « espace puis
    diese » est celle que l'analyseur C applique aussi.
    """
    if ligne.lstrip().startswith("#"):
        return ""
    for i in range(1, len(ligne)):
        if ligne[i] == "#" and ligne[i - 1] in " \t":
            return ligne[:i]
    return ligne


# ---------------------------------------------------------------------------
# Compilation des expressions — grammaire fermee, pas d'eval libre
# ---------------------------------------------------------------------------

_NOEUDS_AUTORISES = (
    ast.Expression, ast.BoolOp, ast.And, ast.Or,
    ast.UnaryOp, ast.Not, ast.USub, ast.UAdd,
    ast.BinOp, ast.Add, ast.Sub, ast.Mult, ast.Div, ast.Mod, ast.Pow,
    ast.Compare, ast.Eq, ast.NotEq, ast.Lt, ast.LtE, ast.Gt, ast.GtE,
    ast.Name, ast.Load, ast.Constant, ast.Call,
)

# Le strict necessaire pour ecrire un seuil. Toute fonction ajoutee ici devient
# une surface d'erreur dans un fichier edite au stand : on n'en ajoute pas sans
# un besoin reel.
FONCTIONS_AUTORISEES: dict[str, Any] = {"abs": abs, "min": min, "max": max}


def _compiler_expression(texte: str, origine: str) -> tuple[Any, frozenset[str]]:
    """Compile une expression de regle et rend (code, noms des entrees).

    La grammaire est fermee par liste blanche de noeuds AST : ni attribut, ni
    indexation, ni lambda, ni comprehension, ni litteral chaine. Ce qui reste
    est de l'arithmetique et de la comparaison sur des noms — donc `eval` sur
    l'arbre valide ne peut rien atteindre d'autre que les valeurs fournies.

    Rendre l'ensemble des noms n'est pas un detail : c'est ce qui permet au
    moteur de savoir quelles mesures la regle exige (EX-08), de refuser une
    entree `exp_` (EF-953) et de journaliser la cause mesuree (EF-702) sans que
    l'auteur de la regle ait a la lister.
    """
    if not texte.strip():
        raise ErreurRegle([f"{origine} : expression vide"])
    try:
        arbre = ast.parse(texte, mode="eval")
    except SyntaxError as err:
        raise ErreurRegle([f"{origine} : expression invalide ({err.msg}) : {texte!r}"]) from None

    noms: set[str] = set()
    appels: set[str] = set()
    for noeud in ast.walk(arbre):
        if not isinstance(noeud, _NOEUDS_AUTORISES):
            raise ErreurRegle(
                [f"{origine} : construction interdite « {type(noeud).__name__} » dans {texte!r}"]
            )
        if isinstance(noeud, ast.Constant) and not isinstance(noeud.value, (int, float, bool)):
            raise ErreurRegle([f"{origine} : litteral non numerique {noeud.value!r}"])
        if isinstance(noeud, ast.Call):
            if not isinstance(noeud.func, ast.Name) or noeud.func.id not in FONCTIONS_AUTORISEES:
                raise ErreurRegle([f"{origine} : appel de fonction non autorise dans {texte!r}"])
            if noeud.keywords:
                raise ErreurRegle([f"{origine} : arguments nommes interdits dans {texte!r}"])
            appels.add(noeud.func.id)
        if isinstance(noeud, ast.Name):
            noms.add(noeud.id)

    entrees = frozenset(n for n in noms if n not in appels)
    conflit = sorted(entrees & set(FONCTIONS_AUTORISEES))
    if conflit:
        raise ErreurRegle([f"{origine} : variable homonyme d'une fonction : {conflit}"])
    return compile(arbre, f"<{origine}>", "eval"), entrees


def _evaluer(code: Any, entrees: Iterable[str], valeurs: Mapping[str, Any],
             origine: str) -> bool:
    """Evalue une expression compilee sur des valeurs deja verifiees.

    Le resultat DOIT etre un bool. Un int ou un float remonterait d'un
    `a or b` sur des 0/1 : la regle « marcherait » en apparence tout en ayant
    une semantique differente de celle ecrite. On refuse, en nommant le defaut.
    """
    globaux: dict[str, Any] = {"__builtins__": {}}
    globaux.update(FONCTIONS_AUTORISEES)
    locaux = {nom: valeurs[nom] for nom in entrees}
    resultat = eval(code, globaux, locaux)   # grammaire fermee, cf. _compiler_expression
    if not isinstance(resultat, bool):
        raise TypeError(
            f"{origine} : l'expression a produit {type(resultat).__name__} et non bool "
            "— les variables booleennes doivent etre fournies en True/False, pas en 0/1"
        )
    return resultat


# ---------------------------------------------------------------------------
# Regles
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Reglages:
    """Valeurs par defaut du moteur, section [moteur] du fichier de regles."""

    confirmations_defaut: int = 3
    retours_defaut: int = 3
    delai_ms_defaut: int = 0
    qualite_bloquante_defaut: int = protocole.Q_SOURCE_ABSENTE
    journal_max: int = 20000
    version: int = 1


@dataclass(frozen=True)
class Regle:
    """Une regle d'alerte declaree. Immuable : elle est une DONNEE (EF-707).

    `message`, `cause` et `action` sont les trois elements de EF-702. La cause
    n'est pas un texte : c'est l'ensemble des entrees, dont les valeurs sont
    relevees au declenchement.
    """

    identifiant: str
    niveau: Niveau
    message: str
    action: str
    condition_texte: str
    retour_texte: str
    etats: frozenset[Etat]
    confirmations: int
    retours: int
    delai_ms: int
    qualite_bloquante: int
    cause_extra: tuple[str, ...]
    entrees: frozenset[str]
    code_condition: Any = field(repr=False, compare=False)
    code_retour: Any = field(repr=False, compare=False)

    @property
    def variables(self) -> frozenset[str]:
        """Toutes les variables citees, entrees decisionnelles et cause enrichie."""
        return self.entrees | frozenset(self.cause_extra)


_CLES_REGLE = {
    "niveau", "message", "condition", "retour", "action", "etats",
    "confirmations", "retours", "delai_ms", "qualite_bloquante", "cause",
}
_CLES_MOTEUR = {
    "version", "confirmations_defaut", "retours_defaut", "delai_ms_defaut",
    "qualite_bloquante_defaut", "journal_max",
}


def _verifier_non_experimental(noms: Iterable[str], origine: str, erreurs: list[str]) -> None:
    """EF-951 / EF-953 — la cloison est verifiee ici, une fois, pour toutes."""
    for nom in sorted(noms):
        if nom.startswith(PREFIXE_EXPERIMENTAL):
            erreurs.append(
                f"{origine} : entree experimentale « {nom} » — EF-953, une fonction "
                "experimentale ne leve JAMAIS d'alerte. Regle refusee."
            )


def _entier(valeur: str, origine: str, mini: int, erreurs: list[str], defaut: int) -> int:
    try:
        n = int(valeur)
    except ValueError:
        erreurs.append(f"{origine} : entier attendu, recu {valeur!r}")
        return defaut
    if n < mini:
        erreurs.append(f"{origine} : valeur {n} inferieure au minimum {mini}")
        return defaut
    return n


def _masque_qualite(valeur: str, origine: str, erreurs: list[str], defaut: int) -> int:
    masque = 0
    for mot in (m.strip().upper() for m in valeur.split(",") if m.strip()):
        if mot not in DRAPEAUX_QUALITE:
            erreurs.append(
                f"{origine} : drapeau de qualite inconnu « {mot} » "
                f"(connus : {', '.join(sorted(DRAPEAUX_QUALITE))})"
            )
            return defaut
        masque |= DRAPEAUX_QUALITE[mot]
    return masque


def creer_regle(identifiant: str, champs: Mapping[str, str],
                reglages: Reglages) -> tuple[Regle | None, list[str]]:
    """Construit une regle a partir de ses champs bruts, ou explique le refus.

    Rend (regle, erreurs). Les erreurs sont accumulees plutot que levees pour
    qu'un chargement rapporte TOUS les defauts d'un fichier en une passe.

    Sont refusees, entre autres : une action absente (EF-702), un `retour`
    absent (EF-409 — une alerte sans hysterese explicite finit par crier faux),
    une liste d'etats absente (EF-703 — l'inhibition doit etre un choix ecrit),
    une cle inconnue (une faute de frappe dans un seuil ne doit pas se traduire
    par un seuil par defaut applique en silence).
    """
    erreurs: list[str] = []
    origine = f"[alerte.{identifiant}]"

    if identifiant.startswith(PREFIXE_EXPERIMENTAL):
        erreurs.append(f"{origine} : identifiant experimental — EF-953, refuse")
    if not identifiant.replace("_", "").isalnum():
        erreurs.append(f"{origine} : identifiant non alphanumerique")

    inconnues = sorted(set(champs) - _CLES_REGLE)
    if inconnues:
        erreurs.append(
            f"{origine} : cle(s) inconnue(s) {inconnues} "
            f"(connues : {', '.join(sorted(_CLES_REGLE))})"
        )

    # --- les trois elements de EF-702 -------------------------------------
    message = champs.get("message", "").strip()
    if not message:
        erreurs.append(f"{origine} : « message » vide — EF-702")
    action = champs.get("action", "").strip()
    if not action:
        erreurs.append(
            f"{origine} : « action » absente — EF-702, une alerte sans action "
            "suggeree est REFUSEE. Que doit faire le pilote ?"
        )

    niveau = Niveau.STATUS
    texte_niveau = champs.get("niveau", "").strip().upper()
    if texte_niveau not in Niveau.__members__:
        erreurs.append(
            f"{origine} : niveau « {texte_niveau} » inconnu "
            f"(attendus : {', '.join(Niveau.__members__)})"
        )
    else:
        niveau = Niveau[texte_niveau]

    # --- inhibition par phase, EF-703 -------------------------------------
    etats: frozenset[Etat] = frozenset()
    texte_etats = champs.get("etats", "").strip()
    if not texte_etats:
        erreurs.append(
            f"{origine} : « etats » absente — EF-703, les etats ou la regle est "
            "active doivent etre ecrits. Utiliser « TOUS » si c'est vraiment le cas."
        )
    elif texte_etats.upper() == "TOUS":
        etats = frozenset(Etat)
    else:
        trouves = []
        for mot in (m.strip().upper() for m in texte_etats.split(",") if m.strip()):
            if mot not in Etat.__members__:
                erreurs.append(
                    f"{origine} : etat « {mot} » inconnu "
                    f"(attendus : {', '.join(Etat.__members__)})"
                )
            else:
                trouves.append(Etat[mot])
        etats = frozenset(trouves)

    # --- expressions -------------------------------------------------------
    code_condition = code_retour = None
    entrees: frozenset[str] = frozenset()
    try:
        code_condition, e_cond = _compiler_expression(
            champs.get("condition", ""), f"{origine}.condition")
        entrees |= e_cond
    except ErreurRegle as err:
        erreurs.extend(err.motifs)

    if "retour" not in champs:
        erreurs.append(
            f"{origine} : « retour » absente — EF-409, l'hysterese de retour doit "
            "etre DISTINCTE de la condition de montee et ecrite explicitement."
        )
    else:
        try:
            code_retour, e_ret = _compiler_expression(
                champs["retour"], f"{origine}.retour")
            entrees |= e_ret
        except ErreurRegle as err:
            erreurs.extend(err.motifs)

    cause_extra = tuple(
        m.strip() for m in champs.get("cause", "").split(",") if m.strip()
    )
    _verifier_non_experimental(entrees, origine, erreurs)
    _verifier_non_experimental(cause_extra, origine, erreurs)

    # --- temporisations ----------------------------------------------------
    confirmations = _entier(champs.get("confirmations", str(reglages.confirmations_defaut)),
                            f"{origine}.confirmations", 1, erreurs,
                            reglages.confirmations_defaut)
    retours = _entier(champs.get("retours", str(reglages.retours_defaut)),
                      f"{origine}.retours", 1, erreurs, reglages.retours_defaut)
    delai_ms = _entier(champs.get("delai_ms", str(reglages.delai_ms_defaut)),
                       f"{origine}.delai_ms", 0, erreurs, reglages.delai_ms_defaut)

    if "qualite_bloquante" in champs:
        masque = _masque_qualite(champs["qualite_bloquante"],
                                 f"{origine}.qualite_bloquante", erreurs,
                                 reglages.qualite_bloquante_defaut)
    else:
        masque = reglages.qualite_bloquante_defaut
    masque |= MASQUE_EXPERIMENTAL_IMPOSE   # EF-953, non negociable

    if erreurs:
        return None, erreurs

    return Regle(
        identifiant=identifiant, niveau=niveau, message=message, action=action,
        condition_texte=champs["condition"].strip(),
        retour_texte=champs["retour"].strip(),
        etats=etats, confirmations=confirmations, retours=retours,
        delai_ms=delai_ms, qualite_bloquante=masque, cause_extra=cause_extra,
        entrees=entrees, code_condition=code_condition, code_retour=code_retour,
    ), []


def charger_regles(chemin: Path | str = CHEMIN_REGLES_DEFAUT
                   ) -> tuple[Reglages, list[Regle]]:
    """Charge le fichier de regles. Rend (reglages, regles) ou leve ErreurRegle.

    Toutes les sections `[alerte.<identifiant>]` sont chargees ; les autres
    sections (`[moteur]`, `[integrite]`) sont reconnues, et toute section
    inattendue est une erreur — un `[alerte_perte_lien]` mal orthographie ne
    doit pas produire un moteur silencieusement ampute d'une alerte.
    """
    sections = lire_cfg(chemin)
    erreurs: list[str] = []

    bruts = sections.get("moteur", {})
    inconnues = sorted(set(bruts) - _CLES_MOTEUR)
    if inconnues:
        erreurs.append(f"[moteur] : cle(s) inconnue(s) {inconnues}")
    defaut = Reglages()
    reglages = Reglages(
        confirmations_defaut=_entier(bruts.get("confirmations_defaut",
                                               str(defaut.confirmations_defaut)),
                                     "[moteur].confirmations_defaut", 1, erreurs,
                                     defaut.confirmations_defaut),
        retours_defaut=_entier(bruts.get("retours_defaut", str(defaut.retours_defaut)),
                               "[moteur].retours_defaut", 1, erreurs,
                               defaut.retours_defaut),
        delai_ms_defaut=_entier(bruts.get("delai_ms_defaut", str(defaut.delai_ms_defaut)),
                                "[moteur].delai_ms_defaut", 0, erreurs,
                                defaut.delai_ms_defaut),
        qualite_bloquante_defaut=_masque_qualite(
            bruts.get("qualite_bloquante_defaut", "SOURCE_ABSENTE"),
            "[moteur].qualite_bloquante_defaut", erreurs,
            defaut.qualite_bloquante_defaut),
        journal_max=_entier(bruts.get("journal_max", str(defaut.journal_max)),
                            "[moteur].journal_max", 1, erreurs, defaut.journal_max),
        version=_entier(bruts.get("version", str(defaut.version)),
                        "[moteur].version", 1, erreurs, defaut.version),
    )

    regles: list[Regle] = []
    for nom, champs in sections.items():
        if nom in ("moteur", "integrite"):
            continue
        if not nom.startswith("alerte."):
            erreurs.append(
                f"[{nom}] : section inattendue — attendu [alerte.<identifiant>], "
                "[moteur] ou [integrite]"
            )
            continue
        regle, motifs = creer_regle(nom[len("alerte."):], champs, reglages)
        erreurs.extend(motifs)
        if regle is not None:
            regles.append(regle)

    if erreurs:
        raise ErreurRegle(erreurs)
    if not regles:
        raise ErreurRegle([f"{Path(chemin).name} : aucune regle declaree"])
    return reglages, regles


# ---------------------------------------------------------------------------
# Contexte, alertes, bilan, journal
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class Contexte:
    """L'entree du moteur a un instant donne.

    `valeurs` : nom -> mesure. ⚠️ Une variable ABSENTE de ce dictionnaire est
    une source absente, pas un zero (EX-08). Les grandeurs booleennes doivent
    etre de vrais bool.

    `qualite` : nom -> drapeaux Q_* du protocole. Une mesure presente mais
    marquee peut rendre une regle non evaluable (ENF-301 : on n'ecrase pas la
    donnee, on l'accompagne d'un drapeau — et le drapeau se propage jusqu'ici).
    """

    horodatage_us: int
    etat: Etat
    valeurs: Mapping[str, float | bool]
    qualite: Mapping[str, int] = field(default_factory=dict)


@dataclass(frozen=True)
class Alerte:
    """Une alerte active, telle qu'elle est presentee (EF-702, EF-709)."""

    identifiant: str
    niveau: Niveau
    message: str
    action: str
    cause: Mapping[str, Any]
    depuis_us: int
    acquittee: bool
    entrees_indisponibles: bool

    def duree_ms(self, maintenant_us: int) -> float:
        return (maintenant_us - self.depuis_us) / 1000.0

    def texte_cause(self) -> str:
        """Cause MESUREE, formatee — les valeurs qui ont declenche l'alerte."""
        return " · ".join(f"{nom} = {_format_valeur(v)}"
                          for nom, v in sorted(self.cause.items()))


@dataclass(frozen=True)
class Indisponibilite:
    """Une regle qui n'a PAS pu etre evaluee, et pourquoi.

    ⚠️ C'est la structure qui empeche la confusion la plus couteuse : « aucune
    alerte » et « je n'ai pas pu regarder » ne sont pas la meme information.
    """

    identifiant: str
    motif: str


@dataclass(frozen=True)
class Bilan:
    """Sortie d'une evaluation. Tout ce que le dashboard doit afficher."""

    horodatage_us: int
    etat: Etat
    actives: tuple[Alerte, ...]
    indisponibles: tuple[Indisponibilite, ...]
    inhibees: tuple[str, ...]
    master_warning: bool
    master_caution: bool
    son: Son

    def par_niveau(self, niveau: Niveau) -> tuple[Alerte, ...]:
        return tuple(a for a in self.actives if a.niveau is niveau)


@dataclass(frozen=True)
class EntreeJournal:
    """Une transition journalisee — de quoi rejuger un run apres coup."""

    horodatage_us: int
    identifiant: str
    niveau: Niveau
    transition: Transition
    etat: Etat
    message: str
    action: str
    cause: Mapping[str, Any]
    detail: str = ""

    def ligne(self) -> str:
        cause = " · ".join(f"{n}={_format_valeur(v)}" for n, v in sorted(self.cause.items()))
        base = (f"{self.horodatage_us / 1e6:12.3f}s {self.transition.value:<16} "
                f"{self.niveau.name:<8} {self.identifiant:<20} [{self.etat.value}]")
        if cause:
            base += f" | {cause}"
        if self.detail:
            base += f" | {self.detail}"
        return base


def _format_valeur(v: Any) -> str:
    if isinstance(v, bool) or v is None:
        return str(v)
    if isinstance(v, float):
        return f"{v:.6g}"
    return str(v)


def noms_drapeaux(masque: int) -> tuple[str, ...]:
    """Noms lisibles des drapeaux de qualite presents dans un masque."""
    return tuple(nom for nom, bit in DRAPEAUX_QUALITE.items()
                 if bit and (masque & bit))


# ---------------------------------------------------------------------------
# Etat interne d'une regle
# ---------------------------------------------------------------------------

@dataclass
class _EtatRegle:
    active: bool = False
    acquittee: bool = False
    compteur_montee: int = 0
    compteur_descente: int = 0
    depuis_us: int | None = None
    cause: dict[str, Any] = field(default_factory=dict)
    eligible_depuis_us: int | None = None
    motif_indisponible: str | None = None
    nb_declenchements: int = 0


# ---------------------------------------------------------------------------
# Le moteur
# ---------------------------------------------------------------------------

class MoteurAlertes:
    """Evalue un jeu de regles a chaque rafraichissement et rend un Bilan.

    Sans etat cache : tout ce qui persiste d'une evaluation a l'autre est le
    compteur de confirmation, le compteur de retour, et l'acquittement. C'est
    ce qui rend le comportement reproductible sur un log rejoue.
    """

    def __init__(self, regles: Sequence[Regle], reglages: Reglages | None = None):
        reglages = reglages or Reglages()
        doublons = [r.identifiant for r in regles
                    if sum(1 for x in regles if x.identifiant == r.identifiant) > 1]
        if doublons:
            raise ErreurRegle([f"identifiant en double : {sorted(set(doublons))}"])
        self.reglages = reglages
        self.regles = tuple(regles)
        self._etats: dict[str, _EtatRegle] = {r.identifiant: _EtatRegle() for r in self.regles}
        self._journal: deque[EntreeJournal] = deque(maxlen=reglages.journal_max)
        self.journal_perdu = 0        # ENF-306 : ce qu'on jette, on le compte
        self._dernier_us: int | None = None
        self._nb_evaluations = 0
        self._etat_courant = Etat.BOOT
        self._index = {r.identifiant: r for r in self.regles}

    @classmethod
    def depuis_fichier(cls, chemin: Path | str = CHEMIN_REGLES_DEFAUT) -> "MoteurAlertes":
        """Construit le moteur a partir du fichier de regles (EF-707)."""
        reglages, regles = charger_regles(chemin)
        return cls(regles, reglages)

    # -- introspection ------------------------------------------------------

    @property
    def variables_requises(self) -> frozenset[str]:
        """Toutes les variables citees par au moins une regle.

        Permet a l'appelant de savoir ce qu'il doit fournir, et au dashboard de
        signaler d'avance les regles qu'un log donne ne pourra pas evaluer.
        """
        union: frozenset[str] = frozenset()
        for regle in self.regles:
            union |= regle.variables
        return union

    def regles_pour_etat(self, etat: Etat) -> tuple[Regle, ...]:
        """Regles actives dans cet etat — la table d'inhibition EF-703, lisible."""
        return tuple(r for r in self.regles if etat in r.etats)

    @property
    def journal(self) -> tuple[EntreeJournal, ...]:
        return tuple(self._journal)

    def etat_regle(self, identifiant: str) -> _EtatRegle:
        return self._etats[identifiant]

    def reinitialiser(self) -> None:
        """Remet compteurs, alertes actives et acquittements a zero.

        Le journal, lui, n'est PAS efface : il est la trace du run.
        """
        self._etats = {r.identifiant: _EtatRegle() for r in self.regles}
        self._dernier_us = None

    # -- acquittement, EF-705 ----------------------------------------------

    def acquitter(self, identifiant: str, horodatage_us: int | None = None) -> bool:
        """Acquitte une alerte active. Rend True si quelque chose a change.

        L'acquittement eteint l'indicateur global et le son (EF-704, EF-706)
        mais LAISSE l'alerte dans la liste : le pilote a dit « j'ai vu », pas
        « c'est resolu ». Elle se reactive si elle retombe puis remonte.
        """
        if identifiant not in self._etats:
            raise KeyError(f"regle inconnue : {identifiant}")
        etat = self._etats[identifiant]
        if not etat.active or etat.acquittee:
            return False
        etat.acquittee = True
        regle = self._regle(identifiant)
        self._journaliser(horodatage_us if horodatage_us is not None else (self._dernier_us or 0),
                          regle, Transition.ACQUITTEMENT,
                          self._etat_courant, dict(etat.cause))
        return True

    def acquitter_tout(self, horodatage_us: int | None = None) -> int:
        """Acquitte toutes les alertes actives. Rend le nombre d'acquittements."""
        return sum(1 for ident in list(self._etats)
                   if self.acquitter(ident, horodatage_us))

    # -- evaluation ---------------------------------------------------------

    def evaluer(self, contexte: Contexte) -> Bilan:
        """Evalue toutes les regles sur ce contexte et rend le Bilan.

        Ordre du traitement, pour chaque regle :
          1. inhibition par phase (EF-703) — hors de ses etats, une regle n'est
             pas evaluee, et une alerte deja levee retombe en INHIBITION ;
          2. delai apres entree dans un etat eligible ;
          3. disponibilite des entrees (presence, finitude, type, qualite) ;
          4. montee confirmee sur N, ou retour confirme sur M (EF-409).
        """
        if self._dernier_us is not None and contexte.horodatage_us < self._dernier_us:
            raise ValueError(
                f"horodatage non monotone : {contexte.horodatage_us} < {self._dernier_us}. "
                "Les compteurs de confirmation et les durees d'alerte seraient faux."
            )
        self._dernier_us = contexte.horodatage_us
        self._etat_courant = contexte.etat
        self._nb_evaluations += 1

        indisponibles: list[Indisponibilite] = []
        inhibees: list[str] = []
        nouvelles_cautions = False

        for regle in self.regles:
            etat_r = self._etats[regle.identifiant]

            # 1. inhibition par phase — EF-703
            if contexte.etat not in regle.etats:
                if etat_r.active:
                    self._journaliser(contexte.horodatage_us, regle, Transition.INHIBITION,
                                      contexte.etat, dict(etat_r.cause),
                                      f"etat {contexte.etat.value} hors de la portee de la regle")
                self._remettre_a_zero(etat_r)
                inhibees.append(regle.identifiant)
                continue

            if etat_r.eligible_depuis_us is None:
                etat_r.eligible_depuis_us = contexte.horodatage_us

            # 2. delai de silence apres entree dans un etat eligible
            ecoule_ms = (contexte.horodatage_us - etat_r.eligible_depuis_us) / 1000.0
            if ecoule_ms < regle.delai_ms:
                etat_r.compteur_montee = 0
                indisponibles.append(Indisponibilite(
                    regle.identifiant,
                    f"delai d'etablissement : {ecoule_ms:.0f} ms sur {regle.delai_ms} ms"))
                continue

            # 3. disponibilite des entrees — EX-08, ENF-306, EF-953
            motif = self._motif_indisponibilite(regle, contexte)
            if motif is not None:
                self._signaler_indisponible(contexte, regle, etat_r, motif)
                indisponibles.append(Indisponibilite(regle.identifiant, motif))
                continue

            if etat_r.motif_indisponible is not None:
                self._journaliser(contexte.horodatage_us, regle, Transition.DISPONIBILITE,
                                  contexte.etat, {},
                                  f"entrees a nouveau exploitables (etait : {etat_r.motif_indisponible})")
                etat_r.motif_indisponible = None

            # 4. montee / retour, avec confirmation des deux cotes — EF-409
            try:
                if not etat_r.active:
                    vrai = _evaluer(regle.code_condition, regle.entrees, contexte.valeurs,
                                    f"[alerte.{regle.identifiant}].condition")
                    etat_r.compteur_montee = etat_r.compteur_montee + 1 if vrai else 0
                    if etat_r.compteur_montee >= regle.confirmations:
                        cause = self._releve_cause(regle, contexte)
                        etat_r.active = True
                        etat_r.acquittee = False
                        etat_r.depuis_us = contexte.horodatage_us
                        etat_r.cause = cause
                        etat_r.compteur_descente = 0
                        etat_r.nb_declenchements += 1
                        if regle.niveau is Niveau.CAUTION:
                            nouvelles_cautions = True
                        self._journaliser(contexte.horodatage_us, regle, Transition.ACTIVATION,
                                          contexte.etat, cause,
                                          f"{regle.confirmations} confirmation(s) · "
                                          f"condition : {regle.condition_texte}")
                else:
                    vrai = _evaluer(regle.code_retour, regle.entrees, contexte.valeurs,
                                    f"[alerte.{regle.identifiant}].retour")
                    etat_r.compteur_descente = etat_r.compteur_descente + 1 if vrai else 0
                    if etat_r.compteur_descente >= regle.retours:
                        cause = self._releve_cause(regle, contexte)
                        self._journaliser(contexte.horodatage_us, regle, Transition.RETOUR,
                                          contexte.etat, cause,
                                          f"{regle.retours} confirmation(s) · "
                                          f"retour : {regle.retour_texte}")
                        self._remettre_a_zero(etat_r)
                        etat_r.eligible_depuis_us = contexte.horodatage_us
            except (TypeError, ZeroDivisionError, ValueError) as err:
                motif = f"erreur d'evaluation : {err}"
                self._signaler_indisponible(contexte, regle, etat_r, motif)
                indisponibles.append(Indisponibilite(regle.identifiant, motif))

        actives = self._alertes_actives(contexte)
        master_w = any(a.niveau is Niveau.WARNING and not a.acquittee for a in actives)
        master_c = any(a.niveau is Niveau.CAUTION and not a.acquittee for a in actives)

        # EF-706 : le continu prime sur l'unique ; l'unique ne sonne qu'a
        # l'apparition, sinon le stand devient inaudible.
        if master_w:
            son = Son.CONTINU
        elif nouvelles_cautions and master_c:
            son = Son.UNIQUE
        else:
            son = Son.AUCUN

        return Bilan(
            horodatage_us=contexte.horodatage_us,
            etat=contexte.etat,
            actives=actives,
            indisponibles=tuple(indisponibles),
            inhibees=tuple(inhibees),
            master_warning=master_w,
            master_caution=master_c,
            son=son,
        )

    # -- interne ------------------------------------------------------------

    def _regle(self, identifiant: str) -> Regle:
        return self._index[identifiant]

    @staticmethod
    def _remettre_a_zero(etat_r: _EtatRegle) -> None:
        etat_r.active = False
        etat_r.acquittee = False
        etat_r.compteur_montee = 0
        etat_r.compteur_descente = 0
        etat_r.depuis_us = None
        etat_r.cause = {}
        etat_r.eligible_depuis_us = None

    def _motif_indisponibilite(self, regle: Regle, contexte: Contexte) -> str | None:
        """Dit pourquoi une regle n'est pas evaluable, ou None si elle l'est.

        ⚠️ On exige la disponibilite des entrees de la condition ET de celles du
        retour, meme quand l'alerte n'est pas encore levee : une alerte qu'on ne
        pourrait pas faire retomber ne doit pas etre levee.

        Une valeur non finie (NaN, inf) est traitee comme une indisponibilite,
        jamais comme une comparaison fausse : NaN > seuil vaut False en Python,
        ce qui produirait exactement le silence trompeur qu'on refuse.
        """
        for nom in sorted(regle.entrees):
            if nom not in contexte.valeurs:
                return f"entree absente : {nom} (source non presente dans ce log — EX-08)"
            valeur = contexte.valeurs[nom]
            if isinstance(valeur, bool):
                pass
            elif isinstance(valeur, (int, float)):
                if not math.isfinite(valeur):
                    return f"valeur non finie : {nom} = {valeur}"
            else:
                return f"type non numerique : {nom} = {type(valeur).__name__}"
            drapeaux = int(contexte.qualite.get(nom, 0)) & regle.qualite_bloquante
            if drapeaux:
                noms = ", ".join(noms_drapeaux(drapeaux))
                if drapeaux & MASQUE_EXPERIMENTAL_IMPOSE:
                    return (f"entree {nom} marquee EXPERIMENTAL — EF-953, aucune alerte "
                            f"ne peut en dependre (drapeaux : {noms})")
                return f"qualite bloquante sur {nom} : {noms}"
        return None

    def _signaler_indisponible(self, contexte: Contexte, regle: Regle,
                               etat_r: _EtatRegle, motif: str) -> None:
        """Gele la regle et journalise le motif — une seule fois par motif.

        ⚠️ DECISION : une alerte DEJA ACTIVE dont les entrees disparaissent
        n'est pas effacee. Elle reste affichee, marquee « entrees
        indisponibles ». Faire retomber une alerte parce que la mesure a
        disparu reviendrait a rassurer sur la foi d'une absence de donnee — or
        la disparition d'une source pendant un run est elle-meme une anomalie.
        Seul un retour MESURE et confirme fait retomber une alerte.
        """
        etat_r.compteur_montee = 0
        etat_r.compteur_descente = 0
        if etat_r.motif_indisponible != motif:
            etat_r.motif_indisponible = motif
            self._journaliser(contexte.horodatage_us, regle, Transition.INDISPONIBILITE,
                              contexte.etat, dict(etat_r.cause), motif)

    def _releve_cause(self, regle: Regle, contexte: Contexte) -> dict[str, Any]:
        """Releve les valeurs qui ont declenche — EF-702, tracabilite.

        Les entrees de la condition sont toujours presentes (verifie en amont).
        Les variables de « cause » enrichie sont informatives : absentes, elles
        sont notees None plutot que de bloquer la regle.
        """
        cause: dict[str, Any] = {nom: contexte.valeurs[nom] for nom in regle.entrees}
        for nom in regle.cause_extra:
            cause[nom] = contexte.valeurs.get(nom, None)
        drapeaux = {nom: noms_drapeaux(int(contexte.qualite.get(nom, 0)))
                    for nom in regle.variables
                    if int(contexte.qualite.get(nom, 0)) != 0}
        if drapeaux:
            cause["_qualite"] = drapeaux
        return cause

    def _alertes_actives(self, contexte: Contexte) -> tuple[Alerte, ...]:
        alertes = []
        for regle in self.regles:
            etat_r = self._etats[regle.identifiant]
            if not etat_r.active or etat_r.depuis_us is None:
                continue
            alertes.append(Alerte(
                identifiant=regle.identifiant, niveau=regle.niveau,
                message=regle.message, action=regle.action,
                cause=dict(etat_r.cause), depuis_us=etat_r.depuis_us,
                acquittee=etat_r.acquittee,
                entrees_indisponibles=etat_r.motif_indisponible is not None,
            ))
        # Le plus grave d'abord, puis le plus ancien : l'ordre de lecture d'un
        # bandeau EICAS.
        alertes.sort(key=lambda a: (-int(a.niveau), a.depuis_us))
        return tuple(alertes)

    def _journaliser(self, horodatage_us: int, regle: Regle, transition: Transition,
                     etat: Etat, cause: Mapping[str, Any], detail: str = "") -> None:
        if self._journal.maxlen is not None and len(self._journal) == self._journal.maxlen:
            self.journal_perdu += 1
        self._journal.append(EntreeJournal(
            horodatage_us=horodatage_us, identifiant=regle.identifiant,
            niveau=regle.niveau, transition=transition, etat=etat,
            message=regle.message, action=regle.action, cause=dict(cause),
            detail=detail,
        ))


# ---------------------------------------------------------------------------
# Auto-verification — python3 pc/alertes/moteur.py
# ---------------------------------------------------------------------------

def _regle_test(**champs) -> Regle:
    """Fabrique une regle valide, surchargeable champ par champ."""
    base = {
        "niveau": "CAUTION", "message": "test", "action": "faire quelque chose",
        "condition": "v > 10", "retour": "v < 5", "etats": "RUN",
        "confirmations": "3", "retours": "2",
    }
    base.update({k: str(v) for k, v in champs.items()})
    identifiant = base.pop("identifiant", "essai")
    regle, erreurs = creer_regle(identifiant, base, Reglages())
    assert regle is not None, erreurs
    return regle


def _ctx(t_ms: float, etat: Etat, **valeurs) -> Contexte:
    qualite = valeurs.pop("_qualite", {})
    return Contexte(int(t_ms * 1000), etat, valeurs, qualite)


def _autoverification() -> None:
    import time

    # --- 1. le fichier de regles par defaut charge, et il est complet -------
    reglages, regles = charger_regles(CHEMIN_REGLES_DEFAUT)
    attendues = {
        "perte_lien", "impact", "tonneau", "perte_fix", "ecretage_imu",
        "sortie_couloir", "survitesse", "derive_excessive", "sous_tension",
        "sd_pleine", "log_non_arme", "encoche_puissance",
    }
    presentes = {r.identifiant for r in regles}
    assert attendues <= presentes, f"alertes de phase A manquantes : {attendues - presentes}"
    # EF-702 : les trois elements, sur chaque regle, sans exception.
    for r in regles:
        assert r.message and r.action, r.identifiant
        assert r.entrees, f"{r.identifiant} : une regle sans entree n'a pas de cause mesuree"
        assert r.etats, r.identifiant
    # EF-703 : l'exemple canonique du CDC.
    assert Etat.STAND not in {e for r in regles if r.identifiant == "impact" for e in r.etats}, \
        "EF-703 viole : l'alerte impact est active au stand"

    # La table d'inhibition, lisible : au stand on surveille le systeme, en run
    # on surveille le vehicule.
    moteur = MoteurAlertes(regles, reglages)
    assert {r.identifiant for r in moteur.regles_pour_etat(Etat.SOMMEIL)} == set(), \
        "aucune regle ne doit tourner en SOMMEIL"
    assert "sd_pleine" in {r.identifiant for r in moteur.regles_pour_etat(Etat.STAND)}

    # --- 2. refus a la declaration ----------------------------------------
    _, err = creer_regle("sans_action", {
        "niveau": "WARNING", "message": "m", "condition": "v > 1",
        "retour": "v < 1", "etats": "RUN"}, Reglages())
    assert any("EF-702" in m for m in err), err            # action absente

    _, err = creer_regle("sans_retour", {
        "niveau": "WARNING", "message": "m", "condition": "v > 1",
        "action": "a", "etats": "RUN"}, Reglages())
    assert any("EF-409" in m for m in err), err            # hysterese absente

    _, err = creer_regle("sans_etats", {
        "niveau": "WARNING", "message": "m", "condition": "v > 1",
        "retour": "v < 1", "action": "a"}, Reglages())
    assert any("EF-703" in m for m in err), err            # inhibition non declaree

    # ⚠️ EF-953 : la cloison experimentale, verifiee a la declaration.
    _, err = creer_regle("interdite", {
        "niveau": "WARNING", "message": "m", "condition": "exp_f_roue > 100",
        "retour": "exp_f_roue < 50", "action": "a", "etats": "RUN"}, Reglages())
    assert any("EF-953" in m and "exp_f_roue" in m for m in err), err

    _, err = creer_regle("faute_de_frappe", {
        "niveau": "WARNING", "message": "m", "condition": "v > 1", "retour": "v < 1",
        "action": "a", "etats": "RUN", "confirmatons": "3"}, Reglages())
    assert any("inconnue" in m for m in err), err          # seuil qui n'aurait rien fait

    for expression in ("__import__('os').system('x')", "v.attribut > 1", "[v][0] > 1"):
        try:
            _compiler_expression(expression, "test")
        except ErreurRegle:
            pass
        else:                                              # pragma: no cover
            raise AssertionError(f"expression acceptee a tort : {expression}")

    # --- 3. confirmation sur N et hysterese distincte au retour (EF-409) ---
    m = MoteurAlertes([_regle_test(confirmations=3, retours=2)])
    for i in range(2):
        b = m.evaluer(_ctx(100 * i, Etat.RUN, v=20.0))
        assert not b.actives, "levee avant les 3 confirmations"
    b = m.evaluer(_ctx(200, Etat.RUN, v=20.0))
    assert b.master_caution and b.son is Son.UNIQUE and len(b.actives) == 1
    assert b.actives[0].cause["v"] == 20.0, "cause mesuree non relevee (EF-702)"
    # Entre 5 et 10 : ni montee ni retour — c'est tout l'interet de l'hysterese.
    b = m.evaluer(_ctx(300, Etat.RUN, v=7.0))
    assert b.actives and b.son is Son.AUCUN, "un son unique ne doit pas se repeter"
    b = m.evaluer(_ctx(400, Etat.RUN, v=4.0))
    assert b.actives, "retombee avant les 2 confirmations de retour"
    b = m.evaluer(_ctx(500, Etat.RUN, v=4.0))
    assert not b.actives and not b.master_caution

    # --- 4. inhibition par phase (EF-703) ---------------------------------
    m = MoteurAlertes([_regle_test(confirmations=1, etats="RUN")])
    b = m.evaluer(_ctx(0, Etat.STAND, v=99.0))
    assert not b.actives and "essai" in b.inhibees
    b = m.evaluer(_ctx(100, Etat.RUN, v=99.0))
    assert b.actives, "regle non evaluee dans son etat"
    b = m.evaluer(_ctx(200, Etat.STAND, v=99.0))
    assert not b.actives, "alerte maintenue hors de sa phase"
    assert m.journal[-1].transition is Transition.INHIBITION

    # --- 5. entree absente : indisponible, JAMAIS « pas d'alerte » ---------
    m = MoteurAlertes([_regle_test(confirmations=1)])
    b = m.evaluer(_ctx(0, Etat.RUN))                       # aucune valeur fournie
    assert not b.actives and len(b.indisponibles) == 1
    assert "absente" in b.indisponibles[0].motif and "EX-08" in b.indisponibles[0].motif
    # NaN : la comparaison serait fausse en silence. On refuse d'evaluer.
    b = m.evaluer(_ctx(100, Etat.RUN, v=float("nan")))
    assert not b.actives and "non finie" in b.indisponibles[0].motif
    # 0/1 au lieu de bool sur un « or » : detecte, pas subi.
    m2 = MoteurAlertes([_regle_test(condition="a or b", retour="not a and not b",
                                    confirmations=1, retours=1)])
    b = m2.evaluer(_ctx(0, Etat.RUN, a=0, b=1))
    assert not b.actives and "bool" in b.indisponibles[0].motif

    # --- 6. drapeaux de qualite -------------------------------------------
    m = MoteurAlertes([_regle_test(confirmations=1, qualite_bloquante="SAUT")])
    b = m.evaluer(_ctx(0, Etat.RUN, v=99.0, _qualite={"v": protocole.Q_SAUT}))
    assert not b.actives and "SAUT" in b.indisponibles[0].motif
    # ⚠️ EF-953 : Q_EXPERIMENTAL bloque meme si la regle ne l'a pas demande.
    m = MoteurAlertes([_regle_test(confirmations=1, qualite_bloquante="AUCUN")])
    b = m.evaluer(_ctx(0, Etat.RUN, v=99.0, _qualite={"v": protocole.Q_EXPERIMENTAL}))
    assert not b.actives and "EF-953" in b.indisponibles[0].motif

    # --- 7. une alerte active ne retombe pas sur une source disparue -------
    m = MoteurAlertes([_regle_test(confirmations=1, retours=1)])
    assert m.evaluer(_ctx(0, Etat.RUN, v=99.0)).actives
    b = m.evaluer(_ctx(100, Etat.RUN))                     # la source disparait
    assert b.actives and b.actives[0].entrees_indisponibles

    # --- 8. acquittement et master indicators (EF-704, EF-705) ------------
    m = MoteurAlertes([_regle_test(identifiant="grave", niveau="WARNING",
                                   confirmations=1, retours=1)])
    b = m.evaluer(_ctx(0, Etat.RUN, v=99.0))
    assert b.master_warning and b.son is Son.CONTINU
    assert m.acquitter("grave") and not m.acquitter("grave")
    b = m.evaluer(_ctx(100, Etat.RUN, v=99.0))
    assert b.actives and b.actives[0].acquittee
    assert not b.master_warning and b.son is Son.AUCUN, "l'acquittement doit eteindre le master"

    # --- 9. delai apres entree dans un etat eligible -----------------------
    m = MoteurAlertes([_regle_test(confirmations=1, delai_ms=1000)])
    assert not m.evaluer(_ctx(0, Etat.RUN, v=99.0)).actives
    assert not m.evaluer(_ctx(999, Etat.RUN, v=99.0)).actives
    assert m.evaluer(_ctx(1000, Etat.RUN, v=99.0)).actives

    # --- 10. tracabilite et horodatage ------------------------------------
    entree = [e for e in m.journal if e.transition is Transition.ACTIVATION][0]
    assert entree.cause["v"] == 99.0 and entree.action and "condition" in entree.detail
    assert entree.ligne()
    try:
        m.evaluer(_ctx(0, Etat.RUN, v=1.0))
    except ValueError as err:
        assert "monotone" in str(err)
    else:                                                  # pragma: no cover
        raise AssertionError("horodatage retrograde accepte")

    # --- 11. tri EICAS et budget de temps ---------------------------------
    m = MoteurAlertes([
        _regle_test(identifiant="a_advisory", niveau="ADVISORY", confirmations=1),
        _regle_test(identifiant="b_warning", niveau="WARNING", confirmations=1),
    ])
    b = m.evaluer(_ctx(0, Etat.RUN, v=99.0))
    assert [a.identifiant for a in b.actives] == ["b_warning", "a_advisory"]

    # stack.md : evaluation des regles < 100 us. Marge x10 pour ne pas
    # dependre de la charge de la machine de test.
    moteur = MoteurAlertes(regles, reglages)
    valeurs = dict(silence_radio_ms=10.0, rssi_dbm=-90.0, perte_paquets_pct=1.0,
                   evt_impact_age_ms=1e9, evt_impact_amplitude_mg=0.0,
                   evt_tonneau_age_ms=1e9, evt_tonneau_lacet_mdegs=0.0,
                   evt_encoche_age_ms=1e9, encoche_amplitude_rel=0.0,
                   encoche_temps_montee_ms=0.0, fix_type=3, nb_satellites=12,
                   precision_horiz_m=1.2, precision_vitesse_ms=0.05,
                   vitesse_ms=80.0, ecretage_accel=False, ecretage_gyro=False,
                   depassement_couloir_m=-8.0, derive_deg=4.0, derive_accord=True,
                   tension_mv=3900.0, autonomie_pct=70.0, sd_presente=True,
                   sd_libre_pct=80.0, tampon_pct=12.0, log_arme=True, log_actif=True)
    manquantes = moteur.variables_requises - set(valeurs)
    assert not manquantes, f"vocabulaire incomplet dans l'auto-test : {manquantes}"
    # Pas de 200 ms : 200 iterations couvrent 40 s, donc au-dela des delais
    # d'etablissement les plus longs (30 s pour l'acquisition du fix).
    debut = time.perf_counter()
    for i in range(200):
        bilan = moteur.evaluer(Contexte(i * 200_000, Etat.RUN, valeurs))
    duree_us = (time.perf_counter() - debut) / 200 * 1e6
    assert not bilan.actives and not bilan.indisponibles, \
        f"nominal bruyant : {bilan.actives} {bilan.indisponibles}"
    assert duree_us < 1000, f"evaluation trop lente : {duree_us:.0f} us"

    print(f"moteur.py : auto-verification OK — {len(regles)} regles chargees depuis "
          f"{CHEMIN_REGLES_DEFAUT.name}, {duree_us:.0f} us par evaluation complete")


if __name__ == "__main__":
    _autoverification()
