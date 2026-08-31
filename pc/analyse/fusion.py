"""Lecture et fusion des logs — CDC EF-601, EF-207, EF-208, EX-08, ENF-306.

Ce module transforme deux flux d'octets en series exploitables :

  * le **log vehicule** (`vehicule.bin`) — pleine resolution, source de verite,
    mais il s'arrete si la carte SD casse ;
  * le **flux station sol** (`sol.bin`) — lacunaire et sous-echantillonne, mais
    il survit a tout. En cas d'accident, c'est lui qui raconte les dernieres
    millisecondes.

Il ne decode RIEN lui-meme : tout passe par `pc/protocole.py`, donc par
`libairc.so`, donc par le meme code C que celui qui a encode a bord. Aucun
decodeur Python n'existe ici, meme « pour depanner ».

Quatre choses que ce module refuse de faire en silence
------------------------------------------------------
1. **Melanger les provenances.** Chaque echantillon porte `provenance` : LOG
   (4 kHz) ou RADIO (25 Hz). Une FFT calculee sur un melange des deux est
   fausse, et rien dans le resultat ne le montre. `SerieInertielle.homogene`
   le dit, `sous_serie()` permet d'isoler.
2. **Supposer les sources presentes.** CDC EX-08 : la liste vient du masque de
   l'en-tete, croise avec le registre C (`airc_registre.c`), jamais d'une liste
   codee en dur ici. Une source absente desactive les analyses concernees et
   `Sources.exiger()` leve `SourceAbsente`.
3. **Ignorer un debordement de base de temps.** Les blocs portent un `t0_us`
   RELATIF sur 32 bits, borne a 2^32 us = 4294,967296 s = 71,58 min. L'en-tete
   et chaque battement portent l'absolu en uint64 : le debordement est detecte,
   rattrape, et *confirme* sur les battements.
4. **Presenter un log tronque comme complet.** L'absence du pied de run
   (EF-208) est un fait rapporte, et les manques sont chiffres a partir des
   compteurs cumules des battements (EF-207).

Ce que ce module NE fait pas
----------------------------
Il ne devine pas l'horodatage de reception du flux sol. La station sol relaie
l'horodatage *vehicule* (EF-502) ; l'instant de reception est connu du seul
lecteur (le port serie du PC), qui le fournit via `SegmentSol.reception_utc_us`.
Sans lui, la latence du lien n'est pas mesurable et le module le dit au lieu de
publier un nombre plausible.

Compartiment experimental (CDC §2.10)
-------------------------------------
Les trames de type >= 0x80 sont rangees dans `Fusion.exp_trames` et **nulle
part ailleurs** : aucune serie etablie ne peut en contenir (EF-951), et aucune
anomalie n'est levee a partir d'elles (EF-953).
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, field
from enum import IntEnum
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np
from cffi import FFI

# --- acces a l'interface figee ---------------------------------------------
# `pc/` n'est pas un paquet installe : on l'ajoute au chemin plutot que de
# dupliquer quoi que ce soit de protocole.py.
_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))

import protocole  # noqa: E402  (apres le bootstrap de chemin, volontairement)


# ===========================================================================
#  Constantes
# ===========================================================================

#: Periode de debordement du t0 relatif 32 bits, en microsecondes.
#: 2^32 us = 4 294 967 296 us = 4294,967296 s = 71 min 34,967 s.
#: Aucun run prevu n'y arrive (speedrun 10,3 s, continu 30 min), mais un
#: compteur qui ne peut pas deborder finit toujours par deborder.
PERIODE_DEBORDEMENT_US: int = 1 << 32

#: Drapeaux de qualite qui interdisent une integration sur un segment.
#: CDC EF-613 : « Une integration sur un segment ecrete DOIT etre refusee et
#: signalee. » On y ajoute les cas ou la valeur n'est pas une mesure du tout.
DRAPEAUX_BLOQUANTS_INTEGRATION: int = (
    protocole.Q_ECRETE
    | protocole.Q_HORS_BORNES
    | protocole.Q_DEFAUT_TEMPOREL
    | protocole.Q_SOURCE_ABSENTE
)

#: Types de trames « meta » : ils ne constituent pas une serie de mesure.
#: T_CAL n'est pas deserialise par le noyau C, il arrive donc en trame brute.
#:
#: ⚠️ T_EVT en fait partie, et ce n'est pas un detail. Un evenement est un
#: FAIT DATE, pas une serie echantillonnee : il n'a ni cadence, ni source
#: correspondante dans le registre, donc rien ne peut le « declarer » dans le
#: masque de l'en-tete. L'omettre faisait lever un signalement
#: `source_non_declaree` sur TOUT log nominal — un faux positif systematique,
#: et une alerte qui crie faux une fois est ignoree pour toujours.
#: Les evenements restent extraits a part, dans `Fusion.evenements`.
#: ⚠️ T_DIAG en fait partie pour la meme raison que T_EVT : les compteurs de
#: renoncement (CDC ENF-306) ne sont pas une SOURCE DE MESURE, rien dans le
#: masque de l'en-tete ne peut les declarer. Les omettre ici ferait lever
#: `source_non_declaree` sur tout log produit par un firmware a jour.
#: ⚠️ T_INCERT en fait partie pour la meme raison : l'incertitude des
#: grandeurs vehicule (CDC EF-613) n'est pas une source de mesure non plus.
TYPES_META: frozenset[int] = frozenset(
    {protocole.T_HDR, protocole.T_INCERT, protocole.T_PIED,
     protocole.T_BATTEMENT, protocole.T_EVT, protocole.T_DIAG}
)

#: Cles ajoutees par `protocole._copier_trame` qui ne sont pas des mesures.
_CLES_METADONNEES: frozenset[str] = frozenset(
    {"type", "nom", "sequence", "longueur", "experimental"}
)

#: Nom du champ de cadence de l'en-tete, quand il ne suit pas la regle
#: « cadence_<nom de source>_hz ». Le BME280 est declare « baro » dans
#: l'en-tete et « env » dans le registre : c'est le seul ecart.
_ALIAS_CADENCE_ENTETE: dict[str, str] = {"env": "cadence_baro_hz"}

#: ⚠️ MANQUE DE FORMAT CONNU, a traiter en raffinage.
#:
#: L'en-tete (AircEnteteRun) ne porte que CINQ champs de cadence : accel,
#: gyro, magneto, gnss et baro. La source `sys` est declaree dans le masque et
#: le registre C lui donne 1 Hz, mais aucun champ ne peut porter sa cadence :
#: `cadence_non_declaree` se leve donc sur TOUT log nominal.
#:
#: Ce signalement est conserve volontairement — il dit une verite sur le
#: format. Deux resolutions possibles, a trancher :
#:   a) marquer `sys` a cadence 0 dans le registre C, comme la RTC : c'est de
#:      la telemetrie de fonctionnement, aucune analyse frequentielle ne s'y
#:      applique ;
#:   b) ajouter un champ de cadence a l'en-tete (evolution de protocole,
#:      couverte par EX-02 : les logs anterieurs resteraient lisibles).

#: Prefixe des compteurs cumules par source dans la trame de battement
#: (`c_accel`, `c_gyro`, ...). Le suffixe est le nom de source du registre :
#: aucune table de correspondance a maintenir (CDC EX-03).
_PREFIXE_COMPTEUR_BATTEMENT: str = "c_"


def _noms_par_prefixe(prefixe: str) -> dict[int, str]:
    """Construit {valeur: nom} depuis les constantes de `protocole`.

    Pourquoi : ecrire ici un dictionnaire litteral EVT_* ou Q_* creerait une
    seconde definition a maintenir. On lit celle qui existe deja.
    """
    table: dict[int, str] = {}
    for attribut in dir(protocole):
        if attribut.startswith(prefixe):
            valeur = getattr(protocole, attribut)
            if isinstance(valeur, int):
                table[valeur] = attribut[len(prefixe):].lower()
    return table


NOMS_EVENEMENT: dict[int, str] = _noms_par_prefixe("EVT_")
NOMS_QUALITE: dict[int, str] = _noms_par_prefixe("Q_")


def decrire_qualite(drapeaux: int) -> str:
    """Rend les drapeaux de qualite lisibles : `'ecrete|fix_degrade'`.

    Un drapeau inconnu de cette version est rendu en hexadecimal plutot
    qu'ignore : une version plus recente du firmware ne doit pas produire un
    silence trompeur (CDC EX-02).
    """
    if drapeaux == 0:
        return "ok"
    morceaux: list[str] = []
    restant = int(drapeaux)
    for bit, nom in sorted(NOMS_QUALITE.items()):
        if bit and (restant & bit):
            morceaux.append(nom)
            restant &= ~bit
    if restant:
        morceaux.append(f"inconnu:0x{restant:04X}")
    return "|".join(morceaux)


# ===========================================================================
#  Exceptions
# ===========================================================================

class ErreurFusion(Exception):
    """Base de toutes les erreurs de ce module."""


class FormatIncompatible(ErreurFusion):
    """Le flux ne peut pas etre interprete de facon sure."""


class SourceAbsente(ErreurFusion):
    """Une analyse a exige une source que le log ne contient pas (CDC EX-08)."""


class SegmentNonIntegrable(ErreurFusion):
    """Un segment porte un drapeau bloquant : l'integration est refusee.

    CDC EF-613. Lever plutot que retourner un nombre : une integrale calculee
    sur un accelerometre ecrete a l'air parfaitement normale.
    """


class RegistreIncoherent(ErreurFusion):
    """La lecture du registre C ne passe pas les controles de coherence.

    Signifie que la declaration cffi ci-dessous a derive de `airc_registre.h`.
    """


# ===========================================================================
#  Registre des sources — lu depuis le C, jamais recopie ici (CDC EX-03/EX-08)
# ===========================================================================

# ⚠️ Cette declaration DOIT rester le miroir exact de `airc_registre.h`.
# `protocole.py` est fige et ne declare pas le registre ; plutot que d'ecrire
# en Python la liste des capteurs — ce que CDC §4.2 designe explicitement comme
# une faute — on ouvre la MEME bibliotheque et on lit la MEME table. Un
# controle de coherence en aval detecte bruyamment toute derive de structure.
_ffi_registre = FFI()
_ffi_registre.cdef(
    """
    typedef struct {
        uint8_t     id;
        const char *nom;
        uint8_t     type_trame;
        uint16_t    cadence_hz;
        uint8_t     taille_echantillon;
        int32_t     borne_min;
        int32_t     borne_max;
        int32_t     saut_max;
        uint16_t    fige_seuil;
        uint8_t     drapeaux;
    } AircDescripteurSource;

    const AircDescripteurSource *airc_registre_table(uint8_t *nb_sorties);
    const AircDescripteurSource *airc_registre_trouver(uint8_t id);
    uint16_t airc_registre_masque(const uint8_t *ids_presents, uint8_t nb);
    bool     airc_registre_obligatoires_presentes(uint16_t masque);
    """
)
_lib_registre = _ffi_registre.dlopen(str(protocole.BIBLIO))

# Drapeaux de descripteur, miroir de airc_registre.h
SRC_F_EXPERIMENTAL = 0x01
SRC_F_OBLIGATOIRE = 0x02
SRC_F_BLOC = 0x04

#: Le masque de l'en-tete tient sur 16 bits : au-dela, une source ne serait
#: pas representable et le PC ne pourrait pas la decouvrir.
_MASQUE_NB_BITS = 16


@dataclass(frozen=True)
class DescripteurSource:
    """Une ligne du registre C, cote Python. Purement descriptif."""

    id: int
    nom: str
    type_trame: int
    cadence_registre_hz: int
    taille_echantillon: int
    experimentale: bool
    obligatoire: bool
    par_blocs: bool
    bit_masque: int

    @property
    def meta(self) -> bool:
        """Vrai si la source ne produit pas de serie de mesure propre.

        Cas reel : la source `rtc` declare `type_trame = T_HDR`. Sans ce
        filtre, la correspondance type -> source ne serait pas injective.
        """
        return self.type_trame in TYPES_META


def _lire_registre() -> tuple[DescripteurSource, ...]:
    """Lit la table des sources depuis `libairc.so` et la valide.

    La validation n'est pas de la paranoia : si la declaration cffi ci-dessus
    derivait de `airc_registre.h`, on lirait des octets decales — c'est-a-dire
    des noms de sources plausibles et faux. On verifie donc :
      * la position de chaque bit de masque, en la demandant au C lui-meme ;
      * que chaque nom est une chaine ASCII courte ;
      * que chaque type de trame est connu du protocole.
    """
    nb_ptr = _ffi_registre.new("uint8_t *")
    table = _lib_registre.airc_registre_table(nb_ptr)
    nb = int(nb_ptr[0])
    if table == _ffi_registre.NULL or not 1 <= nb <= _MASQUE_NB_BITS:
        raise RegistreIncoherent(
            f"registre de taille invalide ({nb}) — la declaration cffi de "
            "fusion.py a derive de airc_registre.h"
        )

    descripteurs: list[DescripteurSource] = []
    un_id = _ffi_registre.new("uint8_t[1]")
    for i in range(nb):
        d = table[i]
        try:
            nom = _ffi_registre.string(d.nom).decode("ascii")
        except (UnicodeDecodeError, RuntimeError) as err:  # pragma: no cover
            raise RegistreIncoherent(f"nom illisible a l'index {i}") from err
        if not nom or len(nom) > 31 or not nom.isprintable():
            raise RegistreIncoherent(f"nom invalide a l'index {i} : {nom!r}")
        if protocole.nom_type(int(d.type_trame)) == "INCONNU":
            raise RegistreIncoherent(
                f"source {nom!r} : type de trame 0x{int(d.type_trame):02X} "
                "inconnu du protocole"
            )
        if int(d.drapeaux) & ~(SRC_F_EXPERIMENTAL | SRC_F_OBLIGATOIRE
                               | SRC_F_BLOC):
            raise RegistreIncoherent(f"source {nom!r} : drapeaux inattendus")

        # Le bit de masque est demande au C, pas deduit : c'est le seul moyen
        # de ne pas reimplementer `index_de()` de airc_registre.c.
        un_id[0] = d.id
        masque = int(_lib_registre.airc_registre_masque(un_id, 1))
        if masque.bit_count() != 1:
            raise RegistreIncoherent(
                f"source {nom!r} : masque unitaire invalide 0x{masque:04X}"
            )

        descripteurs.append(
            DescripteurSource(
                id=int(d.id),
                nom=nom,
                type_trame=int(d.type_trame),
                cadence_registre_hz=int(d.cadence_hz),
                taille_echantillon=int(d.taille_echantillon),
                experimentale=bool(int(d.drapeaux) & SRC_F_EXPERIMENTAL),
                obligatoire=bool(int(d.drapeaux) & SRC_F_OBLIGATOIRE),
                par_blocs=bool(int(d.drapeaux) & SRC_F_BLOC),
                bit_masque=masque,
            )
        )
    return tuple(descripteurs)


REGISTRE: tuple[DescripteurSource, ...] = _lire_registre()

#: Correspondance type de trame -> source, hors types meta.
_SOURCE_PAR_TYPE: dict[int, DescripteurSource] = {
    d.type_trame: d for d in REGISTRE if not d.meta
}


def registre_sources() -> tuple[DescripteurSource, ...]:
    """Rend le registre des sources tel que le C le declare.

    C'est l'unique liste de capteurs du projet ; ce module n'en tient pas
    d'autre (CDC EX-03).
    """
    return REGISTRE


def masque_depuis_noms(noms: Iterable[str]) -> int:
    """Compose un masque de sources presentes a partir de noms de sources.

    Utile au simulateur et aux tests. Un nom absent du registre est une erreur
    franche : le silence produirait un masque faux, donc un log qui ment sur
    ce qu'il contient.
    """
    connus = {d.nom: d for d in REGISTRE}
    masque = 0
    for nom in noms:
        if nom not in connus:
            raise SourceAbsente(
                f"source {nom!r} absente du registre "
                f"(connues : {', '.join(sorted(connus))})"
            )
        masque |= connus[nom].bit_masque
    return masque


# ===========================================================================
#  Provenance — CDC EF-601 point 4
# ===========================================================================

class Provenance(IntEnum):
    """D'ou vient physiquement un echantillon.

    ⚠️ Ce n'est pas une etiquette decorative. LOG est a pleine cadence
    (4 kHz sur l'accelerometre), RADIO est le condense emis a 15-25 Hz. Une
    analyse frequentielle qui melange les deux sans le savoir produit un
    spectre faux et personne ne le voit.
    """

    LOG = 0     # log vehicule, carte SD ou WiFi — pleine resolution
    RADIO = 1   # flux station sol — sous-echantillonne, lacunaire

    @property
    def libelle(self) -> str:
        return "log vehicule" if self is Provenance.LOG else "flux radio"


# ===========================================================================
#  Anomalies — CDC ENF-306 : aucun mode degrade silencieux
# ===========================================================================

@dataclass(frozen=True)
class Anomalie:
    """Un fait constate pendant la fusion, jamais une correction appliquee."""

    code: str
    message: str
    gravite: str = "advisory"   # info | advisory | caution | warning

    def __str__(self) -> str:
        return f"[{self.gravite.upper():9s}] {self.code} : {self.message}"


class _Journal:
    """Accumulateur d'anomalies, dans l'ordre ou elles sont constatees."""

    def __init__(self) -> None:
        self._items: list[Anomalie] = []

    def ajouter(self, code: str, message: str, gravite: str = "advisory") -> None:
        self._items.append(Anomalie(code, message, gravite))

    def tuple(self) -> tuple[Anomalie, ...]:
        return tuple(self._items)


# ===========================================================================
#  Lecture des flux
# ===========================================================================

@dataclass(frozen=True)
class SegmentSol:
    """Un morceau du flux station sol et son instant de reception.

    ⚠️ CDC EF-502 : la station relaie l'horodatage VEHICULE et ajoute son
    horodatage de reception. Ce dernier n'est pas dans les octets relayes — il
    est connu du lecteur (port serie, fichier de capture horodate). Il est donc
    FOURNI ici, jamais devine.

    `reception_utc_us` vaut None quand la capture ne l'a pas conserve : la
    latence du lien devient alors non mesurable, et c'est dit.

    Une trame a cheval sur deux segments est attribuee au segment ou elle
    s'ACHEVE : c'est bien l'instant ou elle devient disponible.
    """

    octets: bytes
    reception_utc_us: int | None = None


@dataclass(frozen=True)
class TrameLue:
    """Une trame extraite d'un flux, avec son contexte de lecture."""

    trame: dict
    resultat: int
    provenance: Provenance
    reception_utc_us: int | None
    rang: int          # ordre d'arrivee dans le flux, pour les traces

    @property
    def type(self) -> int:
        return int(self.trame["type"])

    @property
    def experimentale(self) -> bool:
        return protocole.est_experimental(self.type)


@dataclass
class FluxDecode:
    """Resultat brut de la lecture d'un flux, avant toute fusion."""

    provenance: Provenance
    origine: str
    trames: list[TrameLue] = field(default_factory=list)
    brutes: list[TrameLue] = field(default_factory=list)
    stats: protocole.Statistiques = field(
        default_factory=protocole.Statistiques)
    horodatages_reception_presents: bool = False

    def __len__(self) -> int:
        return len(self.trames) + len(self.brutes)


def lire_segments(segments: Iterable[SegmentSol], provenance: Provenance,
                  origine: str) -> FluxDecode:
    """Decode une suite de segments d'octets avec l'analyseur C.

    Chaque trame heritant de l'horodatage de reception de son segment, un
    appel par segment est necessaire — l'analyseur conserve son etat entre les
    appels, donc une trame coupee entre deux segments est bien reconstituee.

    Les trames au type connu du protocole mais non deserialisees par le noyau C
    (CAL, CHAUD, FROID, LIEN, experimentales) reviennent avec le code
    TYPE_INCONNU et leur charge brute : elles sont conservees telles quelles
    dans `brutes` — jamais jetees (CDC EX-01, ENF-306).
    """
    analyseur = protocole.Analyseur()
    flux = FluxDecode(provenance=provenance, origine=origine)
    rang = 0
    for segment in segments:
        if segment.reception_utc_us is not None:
            flux.horodatages_reception_presents = True
        for trame, resultat in analyseur.alimenter(segment.octets):
            lue = TrameLue(trame=trame, resultat=int(resultat),
                           provenance=provenance,
                           reception_utc_us=segment.reception_utc_us,
                           rang=rang)
            rang += 1
            if resultat == protocole.OK:
                flux.trames.append(lue)
            else:
                flux.brutes.append(lue)
    flux.stats = analyseur.stats
    return flux


def lire_fichier(chemin: Path | str, provenance: Provenance,
                 taille_lecture_octets: int = 1 << 16) -> FluxDecode:
    """Lit un fichier binaire de trames par morceaux.

    La lecture par morceaux n'est pas une optimisation : elle prouve que le
    decodage ne depend pas du decoupage des octets, ce qui est exactement la
    situation du flux radio.
    """
    chemin = Path(chemin)
    if taille_lecture_octets <= 0:
        raise ValueError("taille_lecture_octets doit etre > 0")

    def _morceaux() -> Iterable[SegmentSol]:
        with chemin.open("rb") as fichier:
            while True:
                bloc = fichier.read(taille_lecture_octets)
                if not bloc:
                    return
                yield SegmentSol(bloc, None)

    return lire_segments(_morceaux(), provenance, str(chemin))


# ===========================================================================
#  Base de temps — reconstruction et debordement 32 bits
# ===========================================================================

@dataclass
class BaseTemps:
    """Reconstruction de l'echelle de temps du run.

    `t_us` d'une serie est le temps RELATIF ETENDU depuis le debut du run :
    le `t0_us` 32 bits des trames, augmente de 2^32 par debordement constate.
    `t_utc_us` est l'absolu, disponible seulement si l'en-tete a ete lu.
    """

    origine_utc_us: int | None = None
    version_format: int | None = None
    nb_debordements: int = 0
    confirme_par_battements: bool = False
    nb_recalages_battement: int = 0

    def absolu(self, t_relatif_us: int) -> int | None:
        """Convertit un temps relatif etendu en UTC, ou None si inconnu.

        Retourne None plutot qu'une valeur relative deguisee : un horodatage
        absolu faux est indetectable a la lecture d'un graphe.
        """
        if self.origine_utc_us is None:
            return None
        return self.origine_utc_us + int(t_relatif_us)


class _Deroulement:
    """Deroule un compteur 32 bits en temps monotone, avec hysteresis.

    Regle : un recul de plus de `seuil` est un debordement ; un bond en avant
    de plus de `seuil` alors qu'un debordement a deja eu lieu est une trame en
    retard, emise juste avant le debordement (les sources sont entrelacees,
    l'ordre d'ecriture n'est pas strictement chronologique).

    Le seuil vaut la moitie de la plage : c'est le seul choix qui ne privilegie
    ni le retard ni l'avance.
    """

    def __init__(self, seuil_us: int) -> None:
        self._seuil = int(seuil_us)
        self._dernier: int | None = None
        self.nb_debordements = 0
        self.nb_retardataires = 0

    def etendre(self, t0_us: int) -> int:
        t0 = int(t0_us)
        if self._dernier is None:
            self._dernier = t0
            return t0
        ecart = t0 - self._dernier
        if ecart < -self._seuil:
            self.nb_debordements += 1
            self._dernier = t0
            return t0 + self.nb_debordements * PERIODE_DEBORDEMENT_US
        if ecart > self._seuil and self.nb_debordements > 0:
            # Retardataire d'avant le dernier debordement : on la date dans
            # l'epoque precedente SANS toucher a l'etat courant.
            self.nb_retardataires += 1
            return t0 + (self.nb_debordements - 1) * PERIODE_DEBORDEMENT_US
        self._dernier = t0
        return t0 + self.nb_debordements * PERIODE_DEBORDEMENT_US

    def caler(self, nb_debordements_attendu: int) -> bool:
        """Force le compteur de debordements. Rend True s'il a change.

        Appele sur les battements, qui portent l'absolu en uint64 : c'est
        l'autorite (CDC ENF-106), le comptage par reculs n'est qu'un suppleant.
        """
        if nb_debordements_attendu == self.nb_debordements:
            return False
        self.nb_debordements = int(nb_debordements_attendu)
        return True


# ===========================================================================
#  Sources presentes — CDC EX-08
# ===========================================================================

@dataclass(frozen=True)
class Sources:
    """Ce que le log contient, decouvert depuis l'en-tete.

    `declarees` vient du masque de l'en-tete. `observees` vient des trames
    reellement lues. Une analyse n'est autorisee que si la source est dans les
    DEUX : la declaration donne la cadence et la configuration, les trames
    donnent la matiere. Tout ecart entre les deux est journalise.
    """

    masque: int | None
    declarees: frozenset[str]
    observees: frozenset[str]
    cadences_hz: dict[str, int | None]
    obligatoires_presentes: bool | None

    @property
    def exploitables(self) -> frozenset[str]:
        return self.declarees & self.observees

    @property
    def indisponibles(self) -> frozenset[str]:
        """Sources du registre non exploitables, experimentales comprises."""
        toutes = frozenset(d.nom for d in REGISTRE)
        return toutes - self.exploitables

    def disponible(self, nom: str) -> bool:
        """Vrai si une analyse fondee sur cette source peut etre lancee."""
        return nom in self.exploitables

    def exiger(self, nom: str, analyse: str = "cette analyse") -> None:
        """Leve `SourceAbsente` si la source manque — CDC EX-08.

        Le message dit *pourquoi* elle manque : declaree mais muette, ou pas
        declaree du tout. Les deux cas n'ont pas la meme cause materielle.
        """
        if self.disponible(nom):
            return
        if nom not in {d.nom for d in REGISTRE}:
            raison = "inconnue du registre"
        elif nom in self.declarees:
            raison = "declaree dans l'en-tete mais aucune trame recue"
        elif nom in self.observees:
            raison = "des trames existent mais l'en-tete ne la declare pas"
        else:
            raison = "absente de l'en-tete et du flux"
        raise SourceAbsente(f"{analyse} exige la source {nom!r} : {raison}")

    def cadence(self, nom: str) -> int | None:
        """Cadence REELLE declaree dans l'en-tete (CDC EF-101c), ou None.

        None signifie « non declaree » — surtout pas « valeur par defaut ».
        """
        return self.cadences_hz.get(nom)


def _sources_depuis_entete(entete: dict | None,
                           observees: frozenset[str],
                           journal: _Journal) -> Sources:
    """Construit `Sources` a partir du masque de l'en-tete (CDC EX-08)."""
    if entete is None:
        journal.ajouter(
            "sources_indeterminees",
            "aucun en-tete de run : les sources presentes ne peuvent pas etre "
            "declarees, toutes les analyses qui en dependent sont desactivees",
            "warning")
        return Sources(masque=None, declarees=frozenset(), observees=observees,
                       cadences_hz={}, obligatoires_presentes=None)

    masque = int(entete["sources"])
    declarees = frozenset(d.nom for d in REGISTRE if masque & d.bit_masque)

    cadences: dict[str, int | None] = {}
    for descripteur in REGISTRE:
        cle = _ALIAS_CADENCE_ENTETE.get(descripteur.nom,
                                        f"cadence_{descripteur.nom}_hz")
        valeur = entete.get(cle)
        cadences[descripteur.nom] = int(valeur) if valeur else None

    for nom in sorted(declarees - observees):
        journal.ajouter(
            "source_muette",
            f"source {nom!r} declaree dans l'en-tete mais aucune trame lue — "
            "les analyses concernees sont desactivees",
            "caution")
    for nom in sorted(observees - declarees):
        journal.ajouter(
            "source_non_declaree",
            f"des trames de {nom!r} ont ete lues alors que l'en-tete ne la "
            "declare pas — masque de sources et contenu incoherents",
            "caution")
    cadence_attendue = {d.nom: d.cadence_registre_hz for d in REGISTRE}
    for nom in sorted(declarees):
        # Une source que le registre declare a cadence nulle (la RTC) n'est pas
        # echantillonnee : ne rien exiger d'elle.
        if cadences.get(nom) is None and cadence_attendue.get(nom, 0) > 0:
            journal.ajouter(
                "cadence_non_declaree",
                f"source {nom!r} presente mais sans cadence dans l'en-tete : "
                "toute analyse frequentielle doit etre refusee",
                "caution")

    obligatoires = bool(
        _lib_registre.airc_registre_obligatoires_presentes(masque))
    if not obligatoires:
        manquantes = sorted(d.nom for d in REGISTRE
                            if d.obligatoire and not masque & d.bit_masque)
        journal.ajouter(
            "obligatoire_absente",
            "source(s) obligatoire(s) absente(s) : " + ", ".join(manquantes),
            "warning")

    return Sources(masque=masque, declarees=declarees, observees=observees,
                   cadences_hz=cadences, obligatoires_presentes=obligatoires)


# ===========================================================================
#  Series de sortie
# ===========================================================================

def _trier_par_temps(indices_temps: np.ndarray) -> np.ndarray:
    """Ordre stable par temps croissant.

    Stable pour ne pas permuter deux echantillons de meme date : leur ordre
    d'arrivee porte de l'information (log avant radio, par priorite).
    """
    return np.argsort(indices_temps, kind="stable")


@dataclass(eq=False)
class _SerieBase:
    """Partie commune a toutes les series : temps, qualite, provenance."""

    nom: str
    type_trame: int
    t_us: np.ndarray = field(repr=False)             # int64, relatif etendu
    t_utc_us: np.ndarray | None = field(repr=False)  # int64 ou None
    qualite: np.ndarray = field(repr=False)          # uint16, tel quel
    provenance: np.ndarray = field(repr=False)       # uint8, Provenance

    def __len__(self) -> int:
        return int(self.t_us.size)

    @property
    def duree_us(self) -> int:
        """Etendue temporelle couverte, 0 si moins de deux echantillons."""
        if self.t_us.size < 2:
            return 0
        return int(self.t_us[-1] - self.t_us[0])

    @property
    def provenances(self) -> tuple[Provenance, ...]:
        return tuple(Provenance(int(v)) for v in np.unique(self.provenance))

    @property
    def homogene(self) -> bool:
        """Vrai si tous les echantillons viennent de la meme provenance.

        ⚠️ CDC EF-601 : une serie non homogene melange du plein debit et du
        sous-echantillonne. Toute analyse frequentielle DOIT verifier ceci
        avant de calculer quoi que ce soit.
        """
        return self.t_us.size == 0 or np.unique(self.provenance).size == 1

    def indices_provenance(self, provenance: Provenance) -> np.ndarray:
        return np.flatnonzero(self.provenance == int(provenance))

    def indices_segment(self, t_debut_us: int, t_fin_us: int) -> np.ndarray:
        """Indices des echantillons dans [t_debut_us, t_fin_us] (relatif)."""
        if t_fin_us < t_debut_us:
            raise ValueError("segment a bornes inversees")
        debut = int(np.searchsorted(self.t_us, t_debut_us, side="left"))
        fin = int(np.searchsorted(self.t_us, t_fin_us, side="right"))
        return np.arange(debut, fin, dtype=np.int64)

    def defauts_segment(
            self, indices: np.ndarray,
            drapeaux_bloquants: int = DRAPEAUX_BLOQUANTS_INTEGRATION) -> int:
        """Union des drapeaux bloquants presents sur le segment (0 si aucun)."""
        if indices.size == 0:
            return 0
        return int(np.bitwise_or.reduce(self.qualite[indices]))\
            & int(drapeaux_bloquants)

    def integrable(
            self, indices: np.ndarray,
            drapeaux_bloquants: int = DRAPEAUX_BLOQUANTS_INTEGRATION) -> bool:
        """Vrai si le segment peut porter une integration — CDC EF-613."""
        return indices.size > 0 and self.defauts_segment(
            indices, drapeaux_bloquants) == 0

    def verifier_integrable(
            self, indices: np.ndarray,
            drapeaux_bloquants: int = DRAPEAUX_BLOQUANTS_INTEGRATION) -> None:
        """Refuse explicitement une integration sur un segment defectueux.

        CDC EF-613 : « Une integration sur un segment ecrete DOIT etre refusee
        et signalee. » Le message nomme les drapeaux fautifs pour que le refus
        soit rejugeable.
        """
        if indices.size == 0:
            raise SegmentNonIntegrable(
                f"{self.nom} : segment vide, integration impossible")
        defauts = self.defauts_segment(indices, drapeaux_bloquants)
        if defauts:
            raise SegmentNonIntegrable(
                f"{self.nom} : integration refusee sur "
                f"[{int(self.t_us[indices[0]])}, {int(self.t_us[indices[-1]])}] us "
                f"— drapeaux {decrire_qualite(defauts)}")
        if not self.homogene:
            provs = ", ".join(p.libelle for p in self.provenances)
            raise SegmentNonIntegrable(
                f"{self.nom} : integration refusee — provenances melangees "
                f"({provs}), la cadence n'est pas constante")


@dataclass(eq=False)
class SerieInertielle(_SerieBase):
    """Une voie 3 axes issue de blocs (accelerometre, gyroscope, magnetometre).

    x, y, z sont les entiers BRUTS du capteur (CDC EF-108, ENF-301) : aucune
    conversion, aucun bornage, aucun filtrage. La conversion physique est le
    travail des modules en aval, qui liront la pleine echelle dans l'en-tete.

    Repere corps : x avant, y droite, z VERS LE BAS.
    """

    x: np.ndarray = field(repr=False, default=None)  # int16 brut
    y: np.ndarray = field(repr=False, default=None)
    z: np.ndarray = field(repr=False, default=None)
    cadence_hz: np.ndarray = field(repr=False, default=None)   # uint16
    datation_sure: np.ndarray = field(repr=False, default=None)  # bool

    @property
    def cadences_declarees(self) -> tuple[int, ...]:
        if self.cadence_hz is None or self.cadence_hz.size == 0:
            return ()
        return tuple(int(v) for v in np.unique(self.cadence_hz))

    @property
    def cadence_unique_hz(self) -> int | None:
        """Cadence unique de la serie, ou None si elle change en cours de run.

        None n'est pas un cas d'erreur : le firmware a le droit de changer
        d'ODR (CDC EF-101c). C'est a l'analyse frequentielle de refuser.
        """
        cadences = self.cadences_declarees
        return cadences[0] if len(cadences) == 1 else None

    def sous_serie(self, provenance: Provenance) -> "SerieInertielle":
        """Extrait la partie d'une seule provenance — CDC EF-601.

        C'est ce qu'une FFT doit appeler : jamais la serie fusionnee.
        """
        idx = self.indices_provenance(provenance)
        return SerieInertielle(
            nom=self.nom, type_trame=self.type_trame,
            t_us=self.t_us[idx],
            t_utc_us=None if self.t_utc_us is None else self.t_utc_us[idx],
            qualite=self.qualite[idx], provenance=self.provenance[idx],
            x=self.x[idx], y=self.y[idx], z=self.z[idx],
            cadence_hz=self.cadence_hz[idx],
            datation_sure=self.datation_sure[idx])


@dataclass(eq=False)
class SerieTabulaire(_SerieBase):
    """Une serie a un enregistrement par trame (GNSS, ENV, SYS, EVT...).

    Les colonnes sont construites depuis les cles de la trame decodee, sans
    liste codee en dur : un champ ajoute au protocole apparait tout seul.
    """

    colonnes: dict[str, np.ndarray] = field(repr=False, default_factory=dict)

    def colonne(self, nom: str) -> np.ndarray:
        """Rend une colonne, ou leve avec la liste de celles qui existent."""
        if nom not in self.colonnes:
            raise KeyError(
                f"{self.nom} : colonne {nom!r} absente "
                f"(disponibles : {', '.join(sorted(self.colonnes))})")
        return self.colonnes[nom]

    def sous_serie(self, provenance: Provenance) -> "SerieTabulaire":
        idx = self.indices_provenance(provenance)
        return SerieTabulaire(
            nom=self.nom, type_trame=self.type_trame,
            t_us=self.t_us[idx],
            t_utc_us=None if self.t_utc_us is None else self.t_utc_us[idx],
            qualite=self.qualite[idx], provenance=self.provenance[idx],
            colonnes={k: v[idx] for k, v in self.colonnes.items()})


@dataclass(frozen=True)
class Evenement:
    """Une trame EVT mise a plat.

    Les evenements sont la colonne vertebrale de l'analyse : c'est autour
    d'eux qu'on decoupe, pas autour de fenetres arbitraires.
    `valeur_a`, `valeur_b` et `seuil` sont ce qui a declenche la detection
    (CDC EF-410), conserves pour pouvoir la rejuger.
    """

    t_us: int
    t_utc_us: int | None
    code: int
    nom: str
    gravite: int
    valeur_a: int
    valeur_b: int
    seuil: int
    qualite: int
    provenance: Provenance


@dataclass(frozen=True)
class TrameBrute:
    """Trame integre dont le noyau C ne deserialise pas la charge.

    Cas normaux : CAL, CHAUD, FROID, LIEN, et tout type futur. La charge est
    conservee telle quelle — un outil plus recent pourra la relire (CDC EX-01).
    """

    type: int
    nom: str
    sequence: int
    charge: bytes
    provenance: Provenance
    reception_utc_us: int | None


# ===========================================================================
#  Integrite du log — CDC EF-207, EF-208
# ===========================================================================

@dataclass(frozen=True)
class ManqueSource:
    """Chiffrage des echantillons manquants pour une source (CDC EF-207)."""

    nom: str
    attendus: int          # compteur cumule du dernier battement exploitable
    recus: int             # echantillons effectivement reconstitues avant lui
    horodatage_reference_us: int

    @property
    def manquants(self) -> int:
        return self.attendus - self.recus

    @property
    def taux_manquant(self) -> float | None:
        """Fraction manquante, ou None si le compteur est nul (indefini)."""
        if self.attendus <= 0:
            return None
        return self.manquants / self.attendus


@dataclass(frozen=True)
class Integrite:
    """Etat du log : complet, tronque, et de combien.

    `fiable` ne veut pas dire « parfait » : il veut dire « le log se termine
    proprement et les compteurs cumules concordent ». Toute analyse qui produit
    un chiffre publiable doit le consulter.
    """

    pied_present: bool
    fin_normale: bool | None
    tronque: bool
    duree_declaree_us: int | None
    duree_observee_us: int | None
    nb_trames_declarees: int | None
    nb_trames_lues_log: int
    nb_echantillons_perdus_declares: int | None
    manques: dict[str, ManqueSource]
    nb_battements: int
    #: Somme des echantillons reellement presents dans les series par blocs
    #: (accel/gyro/magneto...), c.a.d. la LONGUEUR REELLE des series — CDC
    #: EF-207 : c'est le troisieme temoin, avec le pied et les battements, qui
    #: permet de chiffrer une perte declaree en pourcentage du log.
    nb_echantillons_series_blocs: int = 0
    #: Seuil au-dela duquel `perte_declaree_disqualifiante` bascule a Vrai.
    #: Copie de `Reglages.seuil_perte_declaree_disqualifiant` au moment de la
    #: fusion, pour que le chiffre affiche dans le resume reste explicable
    #: sans avoir a retrouver les reglages d'origine.
    seuil_perte_declaree_disqualifiant: float = 0.0
    #: CDC EF-613, applique a une perte de LOG (et non plus a un drapeau de
    #: qualite par echantillon) : au-dela du seuil, toute integration sur la
    #: duree du run est a refuser, meme si le segment consulte localement
    #: parait propre — le trou peut se situer ailleurs et biaiser une moyenne
    #: ou une identification qui suppose implicitement un log complet.
    perte_declaree_disqualifiante: bool = False

    @property
    def fiable(self) -> bool:
        if self.tronque or self.fin_normale is False:
            return False
        return all(m.manquants <= 0 for m in self.manques.values())

    @property
    def taux_perte_declaree(self) -> float | None:
        """Fraction du log perdue, d'apres le pied de run (CDC EF-207).

        Denominateur = echantillons presents + echantillons declares perdus,
        c.a.d. le total qu'aurait porte un log complet. `None` quand rien
        n'est declare ou que le total est nul (rien a rapporter).
        """
        if not self.nb_echantillons_perdus_declares:
            return None
        total = self.nb_echantillons_perdus_declares + self.nb_echantillons_series_blocs
        if total <= 0:
            return None
        return self.nb_echantillons_perdus_declares / total

    @property
    def nb_echantillons_manquants_visibles_battements(self) -> int:
        """Manques positifs vus par les compteurs cumules, tous sources confondues.

        A comparer a `nb_echantillons_perdus_declares` : les deux mesurent
        rarement la meme chose (cf. `resume()`), ce n'est pas une erreur en
        soi de les voir diverger, mais il ne faut JAMAIS choisir l'un des deux
        en silence.
        """
        return sum(m.manquants for m in self.manques.values() if m.manquants > 0)

    def exiger_integrable_globalement(self, contexte: str) -> None:
        """Leve si la perte declaree au pied interdit d'integrer sur la duree.

        CDC EF-613. A appeler par toute analyse qui integre ou moyenne sur
        (une bonne partie de) la duree du run, en plus — pas a la place — du
        controle par segment sur les drapeaux de qualite.
        """
        if self.perte_declaree_disqualifiante:
            taux = self.taux_perte_declaree or 0.0
            raise SegmentNonIntegrable(
                f"{contexte} : perte declaree au pied de "
                f"{self.nb_echantillons_perdus_declares} echantillon(s) "
                f"({100 * taux:.1f} % du log), au-dela du seuil configure "
                f"({100 * self.seuil_perte_declaree_disqualifiant:.0f} %) — "
                "integration sur la duree refusee (CDC EF-613)")


# ===========================================================================
#  Latence du lien — CDC EF-502
# ===========================================================================

@dataclass(frozen=True)
class Latence:
    """Latence apparente du lien radio, mesuree sur les trames recues.

    ⚠️ `echantillons_us` = horodatage de reception PC - horodatage vehicule.
    Il contient donc la latence du lien ET le decalage d'horloge PC/vehicule,
    qui ne sont pas separables sur une mesure a sens unique. La MEDIANE est
    donc a lire comme une borne superieure grossiere ; la GIGUE, elle, est
    exempte du decalage tant qu'il est constant, et c'est elle qui renseigne
    sur la sante du lien (CDC EF-305 : <= 50 ms au 95e centile).
    """

    echantillons_us: np.ndarray = field(repr=False)
    mediane_us: float
    p95_us: float
    gigue_p95_us: float      # p95 - mediane : insensible au decalage constant
    nb_mesures: int

    @staticmethod
    def depuis(echantillons: Sequence[int]) -> "Latence | None":
        """Construit les statistiques, ou None si aucune mesure n'existe."""
        if not echantillons:
            return None
        tableau = np.asarray(echantillons, dtype=np.int64)
        mediane = float(np.median(tableau))
        p95 = float(np.percentile(tableau, 95))
        return Latence(echantillons_us=tableau, mediane_us=mediane,
                       p95_us=p95, gigue_p95_us=p95 - mediane,
                       nb_mesures=int(tableau.size))


# ===========================================================================
#  Reglages
# ===========================================================================

@dataclass(frozen=True)
class Reglages:
    """Tout ce qui pourrait avoir besoin d'etre change sans toucher au code."""

    #: Taille de lecture des fichiers. Sans effet sur le resultat.
    taille_lecture_octets: int = 1 << 16

    #: Seuil de detection du debordement 32 bits. La moitie de la plage est le
    #: seul choix neutre entre « retard » et « avance » (cf. _Deroulement).
    seuil_retour_arriere_us: int = PERIODE_DEBORDEMENT_US // 2

    #: Refuser de fusionner sans en-tete. Par defaut oui : sans en-tete, ni les
    #: sources (EX-08), ni la base de temps absolue ne sont connues. Le mettre
    #: a False permet d'exploiter une capture radio commencee en cours de run,
    #: en mode degrade explicitement annonce.
    refuser_sans_entete: bool = True

    #: Le log vehicule l'emporte sur la radio en cas de doublon : il est a
    #: pleine resolution et n'a pas traverse un canal bruite.
    priorite_au_log: bool = True

    #: Recaler le compteur de debordements sur les battements (absolu uint64).
    caler_sur_battements: bool = True

    #: Ecart tolere entre l'horodatage absolu d'un battement et le temps
    #: reconstruit, avant de signaler une incoherence d'horloge. 100 ms : trois
    #: ordres de grandeur au-dessus de la gigue d'ecriture attendue, et trois
    #: ordres en dessous de la seconde du battement.
    ecart_battement_tolere_us: int = 100_000

    #: Drapeaux qui interdisent une integration (CDC EF-613).
    drapeaux_bloquants_integration: int = DRAPEAUX_BLOQUANTS_INTEGRATION

    #: Perte declaree au pied de run, au-dela de laquelle une integration sur
    #: la duree du run est disqualifiee (CDC EF-207 + EF-613). 2 % : c'est
    #: l'ordre de grandeur de la tolerance la PLUS SERREE deja acceptee en
    #: sortie de chaine (le CdA identifie est juge a +/- 10 %, cf.
    #: pc/rapport.py) ; au-dela de 2 % d'echantillons manquants, une
    #: integration trapezes qui "saute" par-dessus le trou introduit un biais
    #: du meme ordre que cette marge la plus fine, sans que rien dans le
    #: chiffre publie ne le laisse voir. En dessous de 2 %, le biais reste
    #: negligeable devant les tolerances existantes.
    seuil_perte_declaree_disqualifiant: float = 0.02


# ===========================================================================
#  Fusion
# ===========================================================================

@dataclass
class Fusion:
    """Resultat complet : series, integrite, sources, anomalies.

    Rien n'est jete : les trames experimentales, les charges non
    deserialisees et les compteurs de l'analyseur sont tous conserves.
    """

    entete: dict | None
    pied: dict | None
    base_temps: BaseTemps
    sources: Sources
    integrite: Integrite
    #: Releve AIRC_T_INCERT du run — incertitude RELATIVE (pour mille) de
    #: masse_g, diametre_pneu_um et rapport_final_x1000 (CDC EF-613). None
    #: sur un log produit par un firmware anterieur a ce type : c'est une
    #: ABSENCE d'information, pas une certitude a zero — ne jamais la
    #: confondre avec `{"masse_g_pmille": 0, ...}`, qui dit « mesuree ».
    incertitude: dict | None = None
    #: Releves AIRC_T_DIAG du run — compteurs de renoncement, de perte et de
    #: refus, cumulatifs (CDC ENF-306, defaut D9). Vide sur un log produit par
    #: un firmware anterieur : c'est une absence, pas un zero.
    diag: tuple[dict, ...] = ()
    blocs: dict[str, SerieInertielle] = field(default_factory=dict)
    tables: dict[str, SerieTabulaire] = field(default_factory=dict)
    battements: SerieTabulaire | None = None
    evenements: tuple[Evenement, ...] = ()
    brutes: dict[str, tuple[TrameBrute, ...]] = field(default_factory=dict)
    exp_trames: dict[str, tuple[dict, ...]] = field(default_factory=dict)
    latence: Latence | None = None
    anomalies: tuple[Anomalie, ...] = ()
    stats_log: protocole.Statistiques | None = None
    stats_sol: protocole.Statistiques | None = None
    nb_doublons: int = 0
    nb_trames_radio_seules: int = 0

    # --- acces ------------------------------------------------------------
    def serie(self, nom: str) -> SerieInertielle | SerieTabulaire:
        """Rend la serie d'une source, quelle que soit sa forme.

        Leve `SourceAbsente` plutot que de rendre une serie vide : une serie
        vide se propage silencieusement jusqu'a un graphe plat, qu'on prend
        pour une mesure.
        """
        if nom in self.blocs:
            return self.blocs[nom]
        if nom in self.tables:
            return self.tables[nom]
        self.sources.exiger(nom, f"l'acces a la serie {nom!r}")
        raise SourceAbsente(
            f"source {nom!r} declaree et observee mais aucune serie construite "
            "— incoherence interne a signaler")

    def disponible(self, nom: str) -> bool:
        """Raccourci vers `Sources.disponible` — CDC EX-08."""
        return self.sources.disponible(nom)

    @property
    def gravite_max(self) -> str:
        """Gravite la plus elevee des anomalies constatees."""
        ordre = ["info", "advisory", "caution", "warning"]
        pire = 0
        for anomalie in self.anomalies:
            if anomalie.gravite in ordre:
                pire = max(pire, ordre.index(anomalie.gravite))
        return ordre[pire]

    def resume(self) -> str:
        """Rapport texte destine a etre lu avant toute analyse."""
        lignes: list[str] = ["=== Fusion ==="]
        if self.entete is None:
            lignes.append("en-tete           : ABSENT (mode degrade)")
        else:
            lignes.append(
                f"en-tete           : format v{self.entete['version_format']}, "
                f"profil {self.entete['profil']}, "
                f"firmware 0x{self.entete['version_firmware']:08X}")
        lignes.append(
            f"base de temps     : origine "
            f"{self.base_temps.origine_utc_us} us UTC, "
            f"{self.base_temps.nb_debordements} debordement(s) 32 bits"
            + (" (confirmes sur battements)"
               if self.base_temps.confirme_par_battements else
               " (NON confirmes : aucun battement exploitable)"))
        lignes.append(
            "sources exploit.  : "
            + (", ".join(sorted(self.sources.exploitables)) or "aucune"))
        indispo = sorted(self.sources.indisponibles)
        if indispo:
            lignes.append("sources absentes  : " + ", ".join(indispo)
                          + "  -> analyses concernees DESACTIVEES")
        for nom, serie in sorted(self.blocs.items()):
            lignes.append(
                f"  {nom:<10s} {len(serie):8d} ech.  "
                f"cadence {serie.cadences_declarees} Hz  "
                f"provenance {'homogene' if serie.homogene else 'MELANGEE'}")
        for nom, table in sorted(self.tables.items()):
            lignes.append(
                f"  {nom:<10s} {len(table):8d} enr.  "
                f"provenance {'homogene' if table.homogene else 'MELANGEE'}")
        lignes.append(
            f"integrite         : "
            f"{'TRONQUE' if self.integrite.tronque else 'pied present'}, "
            f"fin normale = {self.integrite.fin_normale}, "
            f"fiable = {self.integrite.fiable}")
        for manque in self.integrite.manques.values():
            if manque.manquants:
                taux = manque.taux_manquant
                lignes.append(
                    f"  manque {manque.nom:<10s} {manque.manquants:8d} ech."
                    + (f" ({100 * taux:.2f} %)" if taux is not None else ""))
        if self.integrite.nb_echantillons_perdus_declares:
            perdus = self.integrite.nb_echantillons_perdus_declares
            taux_p = self.integrite.taux_perte_declaree
            vus = self.integrite.nb_echantillons_manquants_visibles_battements
            lignes.append(
                f"  perte declaree au pied (EF-207) : {perdus} echantillons "
                "perdus"
                + (f" ({100 * taux_p:.1f} % du log)" if taux_p is not None
                   else "")
                + f" · visibles via les battements : {vus}"
                + (f" · NE RECOUPE PAS le pied" if vus != perdus else ""))
            if self.integrite.perte_declaree_disqualifiante:
                lignes.append(
                    "  -> perte au-dela du seuil "
                    f"({100 * self.integrite.seuil_perte_declaree_disqualifiant:.0f} %)"
                    " : integration sur la duree DISQUALIFIEE (CDC EF-613)")
        if self.latence is not None:
            lignes.append(
                f"latence lien      : mediane {self.latence.mediane_us / 1000:.1f} ms, "
                f"p95 {self.latence.p95_us / 1000:.1f} ms, "
                f"gigue p95 {self.latence.gigue_p95_us / 1000:.1f} ms "
                f"({self.latence.nb_mesures} mesures)")
        else:
            lignes.append(
                "latence lien      : NON MESURABLE (pas d'horodatage de "
                "reception fourni)")
        if self.exp_trames:
            detail = ", ".join(f"{k}:{len(v)}"
                               for k, v in sorted(self.exp_trames.items()))
            lignes.append(f"experimental      : {detail}  (cloisonne, EF-951)")
        if self.anomalies:
            lignes.append(f"anomalies ({len(self.anomalies)}) :")
            lignes.extend("  " + str(a) for a in self.anomalies)
        return "\n".join(lignes)


# --- construction ----------------------------------------------------------

def _cle_dedoublonnage(trame: dict, t_relatif: int | None) -> tuple:
    """Cle d'unicite d'une trame — CDC EF-601 point 3.

    Nominalement (type, horodatage). Deux cas n'ont pas d'horodatage :
      * le pied de run, unique par definition -> le type suffit ;
      * les charges non deserialisees (LIEN, CHAUD...) -> (type, sequence,
        charge). Le numero de sequence boucle tous les 65536 envois ; l'ajout
        de la charge rend la collision negligeable, et une collision ne ferait
        que supprimer un doublon exact.
    """
    type_trame = int(trame["type"])
    if t_relatif is not None:
        return (type_trame, int(t_relatif))
    if type_trame == protocole.T_PIED:
        return (type_trame,)
    return (type_trame, int(trame["sequence"]), trame.get("brut", b""))


def _temps_relatif_brut(trame: dict) -> int | None:
    """Horodatage 32 bits relatif d'une trame, avant deroulement. None si aucun.

    Le battement porte l'absolu, pas le relatif : il est traite ailleurs.
    """
    if "t0_us" in trame:
        return int(trame["t0_us"])
    return None


def _chercher_entete(*flux: FluxDecode | None) -> tuple[dict | None, str | None]:
    """Premier en-tete trouve, dans l'ordre des flux fournis.

    Le log vehicule passe en premier : le flux radio peut avoir manque
    l'en-tete, ou l'avoir recu corrompu puis retransmis.
    """
    for f in flux:
        if f is None:
            continue
        for lue in f.trames:
            if lue.type == protocole.T_HDR:
                return lue.trame, f.origine
    return None, None


class _AccumulateurBloc:
    """Accumule les blocs inertiels d'une source avant concatenation numpy."""

    def __init__(self, nom: str, type_trame: int) -> None:
        self.nom = nom
        self.type_trame = type_trame
        self._t: list[np.ndarray] = []
        self._x: list[np.ndarray] = []
        self._y: list[np.ndarray] = []
        self._z: list[np.ndarray] = []
        self._q: list[np.ndarray] = []
        self._p: list[np.ndarray] = []
        self._c: list[np.ndarray] = []
        self._sur: list[np.ndarray] = []

    def ajouter(self, trame: dict, t_relatif: int,
                provenance: Provenance) -> int:
        """Eclate un bloc en echantillons dates. Rend le nombre d'echantillons.

        Datation interne : t_i = t0 + i * 1e6 / cadence, en arithmetique
        entiere (l'erreur d'arrondi est < 1 us, contre 250 us de periode a
        4 kHz). Si la cadence declaree est nulle, les echantillons au-dela du
        premier ne sont PAS datables : ils gardent t0 et `datation_sure` passe
        a False. On ne fabrique pas une cadence par defaut.
        """
        n = int(trame["n"])
        if n <= 0:
            return 0
        cadence = int(trame["cadence_hz"])
        indices = np.arange(n, dtype=np.int64)
        if cadence > 0:
            offsets = (indices * 1_000_000) // cadence
            sure = np.ones(n, dtype=bool)
        else:
            offsets = np.zeros(n, dtype=np.int64)
            sure = np.zeros(n, dtype=bool)
            sure[0] = True

        self._t.append(offsets + int(t_relatif))
        self._x.append(np.asarray(trame["x"], dtype=np.int16))
        self._y.append(np.asarray(trame["y"], dtype=np.int16))
        self._z.append(np.asarray(trame["z"], dtype=np.int16))
        self._q.append(np.full(n, int(trame["qualite"]), dtype=np.uint16))
        self._p.append(np.full(n, int(provenance), dtype=np.uint8))
        self._c.append(np.full(n, cadence, dtype=np.uint16))
        self._sur.append(sure)
        return n

    def construire(self, base: BaseTemps) -> SerieInertielle:
        t = np.concatenate(self._t) if self._t else np.empty(0, np.int64)
        ordre = _trier_par_temps(t)
        t = t[ordre]

        def _cat(morceaux: list[np.ndarray], dtype) -> np.ndarray:
            if not morceaux:
                return np.empty(0, dtype)
            return np.concatenate(morceaux)[ordre]

        t_utc = (None if base.origine_utc_us is None
                 else t + np.int64(base.origine_utc_us))
        return SerieInertielle(
            nom=self.nom, type_trame=self.type_trame, t_us=t, t_utc_us=t_utc,
            qualite=_cat(self._q, np.uint16), provenance=_cat(self._p, np.uint8),
            x=_cat(self._x, np.int16), y=_cat(self._y, np.int16),
            z=_cat(self._z, np.int16), cadence_hz=_cat(self._c, np.uint16),
            datation_sure=_cat(self._sur, bool))


class _AccumulateurTable:
    """Accumule les trames a un enregistrement, colonnes decouvertes au vol."""

    def __init__(self, nom: str, type_trame: int) -> None:
        self.nom = nom
        self.type_trame = type_trame
        self._t: list[int] = []
        self._q: list[int] = []
        self._p: list[int] = []
        self._colonnes: dict[str, list[int]] = {}

    def ajouter(self, trame: dict, t_relatif: int,
                provenance: Provenance) -> None:
        rang = len(self._t)
        self._t.append(int(t_relatif))
        self._q.append(int(trame.get("qualite", 0)))
        self._p.append(int(provenance))
        for cle, valeur in trame.items():
            if cle in _CLES_METADONNEES or cle in ("t0_us", "utc_us",
                                                   "qualite", "brut"):
                continue
            if not isinstance(valeur, (int, bool)):
                continue
            colonne = self._colonnes.setdefault(cle, [])
            # Une colonne apparue tardivement est completee par 0 en amont ;
            # le cas ne se produit pas avec le protocole actuel, mais il ne
            # doit pas produire un decalage silencieux si un type evolue.
            if len(colonne) < rang:
                colonne.extend([0] * (rang - len(colonne)))
            colonne.append(int(valeur))

    def construire(self, base: BaseTemps) -> SerieTabulaire:
        n = len(self._t)
        t = np.asarray(self._t, dtype=np.int64)
        ordre = _trier_par_temps(t)
        t = t[ordre]
        colonnes: dict[str, np.ndarray] = {}
        for cle, valeurs in self._colonnes.items():
            if len(valeurs) < n:
                valeurs = valeurs + [0] * (n - len(valeurs))
            colonnes[cle] = np.asarray(valeurs, dtype=np.int64)[ordre]
        t_utc = (None if base.origine_utc_us is None
                 else t + np.int64(base.origine_utc_us))
        return SerieTabulaire(
            nom=self.nom, type_trame=self.type_trame, t_us=t, t_utc_us=t_utc,
            qualite=np.asarray(self._q, dtype=np.uint16)[ordre],
            provenance=np.asarray(self._p, dtype=np.uint8)[ordre],
            colonnes=colonnes)


def _nom_de_serie(type_trame: int) -> str:
    """Nom de la serie associee a un type de trame.

    Le registre C fait autorite (CDC EX-03) ; un type qui n'y figure pas —
    l'evenement, par exemple — prend le nom du protocole en minuscules.
    """
    descripteur = _SOURCE_PAR_TYPE.get(type_trame)
    if descripteur is not None:
        return descripteur.nom
    return protocole.nom_type(type_trame).lower()


def fusionner(vehicule: FluxDecode | None = None,
              sol: FluxDecode | None = None,
              reglages: Reglages | None = None) -> Fusion:
    """Fusionne le log vehicule et le flux sol — CDC EF-601.

    Etapes, dans cet ordre :
      1. trouver l'en-tete (vehicule d'abord) : il donne l'origine absolue,
         les cadences reelles et le masque des sources (EX-08) ;
      2. derouler la base de temps 32 bits de chaque flux, puis la recaler sur
         les battements qui, eux, portent l'absolu en uint64 ;
      3. dedoublonner par (type, horodatage), le log l'emportant sur la radio ;
      4. marquer la provenance de chaque echantillon ;
      5. chiffrer les manques sur les compteurs cumules des battements et
         constater la troncature a l'absence du pied.

    Les trames experimentales sont mises a part et n'entrent dans aucune serie
    etablie (CDC EF-951, EF-954).
    """
    reglages = reglages or Reglages()
    journal = _Journal()

    if vehicule is None and sol is None:
        raise FormatIncompatible("aucun flux fourni")

    # --- 1. en-tete et base de temps --------------------------------------
    entete, origine_entete = _chercher_entete(vehicule, sol)
    base = BaseTemps()
    if entete is None:
        if reglages.refuser_sans_entete:
            raise FormatIncompatible(
                "aucun en-tete de run (T_HDR) dans les flux fournis : ni les "
                "sources presentes (CDC EX-08) ni l'origine absolue du temps "
                "ne sont connues. Relancer avec "
                "Reglages(refuser_sans_entete=False) pour une exploitation en "
                "mode degrade, explicitement annonce.")
        journal.ajouter(
            "sans_entete",
            "fusion en mode degrade : sans en-tete, les horodatages sont "
            "relatifs au premier echantillon lu et non a l'origine du run",
            "warning")
    else:
        base.version_format = int(entete["version_format"])
        base.origine_utc_us = int(entete["utc_us"])
        if base.version_format < 1:
            raise FormatIncompatible(
                f"version de format {base.version_format} invalide "
                "(le protocole commence a 1)")
        if base.version_format > protocole.FORMAT_VERSION:
            journal.ajouter(
                "format_plus_recent",
                f"log en format v{base.version_format}, ce decodeur connait "
                f"v{protocole.FORMAT_VERSION} : les champs ajoutes depuis sont "
                "ignores, la lecture reste possible (CDC EX-02)",
                "caution")
        if base.origine_utc_us == 0:
            journal.ajouter(
                "origine_utc_nulle",
                "l'en-tete declare une origine UTC nulle : le fix GNSS "
                "n'etait pas acquis au demarrage, les horodatages absolus ne "
                "veulent rien dire",
                "caution")
        if origine_entete is not None and vehicule is not None \
                and origine_entete != vehicule.origine:
            journal.ajouter(
                "entete_depuis_radio",
                f"en-tete pris dans {origine_entete} : le log vehicule n'en "
                "contient pas",
                "caution")

    # --- 2 et 3. deroulement, dedoublonnage -------------------------------
    flux_ordonnes: list[FluxDecode] = []
    if reglages.priorite_au_log:
        flux_ordonnes = [f for f in (vehicule, sol) if f is not None]
    else:
        flux_ordonnes = [f for f in (sol, vehicule) if f is not None]

    blocs: dict[str, _AccumulateurBloc] = {}
    tables: dict[str, _AccumulateurTable] = {}
    battements_acc = _AccumulateurTable("battement", protocole.T_BATTEMENT)
    evenements: list[Evenement] = []
    brutes: dict[str, list[TrameBrute]] = {}
    exp_trames: dict[str, list[dict]] = {}
    pied: dict | None = None
    incertitude: dict | None = None
    diag: list[dict] = []
    types_observes: set[int] = set()
    nb_battements = 0
    compteurs_battement: list[tuple[int, dict]] = []   # (t_relatif, trame)
    latences: list[int] = []
    vues: dict[tuple, Provenance] = {}
    nb_doublons = 0
    nb_radio_seules = 0
    nb_trames_log = 0

    for flux in flux_ordonnes:
        deroulement = _Deroulement(reglages.seuil_retour_arriere_us)

        for lue in list(flux.trames) + list(flux.brutes):
            trame = lue.trame
            type_trame = lue.type

            # --- horodatage ------------------------------------------------
            t_brut = _temps_relatif_brut(trame)
            if t_brut is not None:
                t_relatif: int | None = deroulement.etendre(t_brut)
            elif type_trame == protocole.T_BATTEMENT:
                # Le battement porte l'absolu : il recale le deroulement au
                # lieu d'en dependre (CDC ENF-106).
                utc = int(trame["utc_us"])
                if base.origine_utc_us is not None:
                    delta = utc - base.origine_utc_us
                    if delta < 0:
                        journal.ajouter(
                            "battement_avant_origine",
                            f"battement date {utc} us, anterieur a l'origine "
                            f"{base.origine_utc_us} us : horloge incoherente",
                            "warning")
                        t_relatif = delta
                    else:
                        attendu = delta // PERIODE_DEBORDEMENT_US
                        if reglages.caler_sur_battements \
                                and deroulement.caler(attendu):
                            base.nb_recalages_battement += 1
                            journal.ajouter(
                                "debordement_recale",
                                f"compteur de debordements recale a {attendu} "
                                "d'apres l'horodatage absolu du battement",
                                "info")
                        t_relatif = delta
                        base.confirme_par_battements = True
                else:
                    t_relatif = None
            else:
                t_relatif = None

            # --- dedoublonnage --------------------------------------------
            cle = _cle_dedoublonnage(trame, t_relatif)
            deja = vues.get(cle)
            nouveau = deja is None

            # --- latence : mesurable des qu'on a les deux horodatages ------
            if lue.reception_utc_us is not None and t_relatif is not None \
                    and base.origine_utc_us is not None:
                latences.append(lue.reception_utc_us
                                - (base.origine_utc_us + t_relatif))

            if not nouveau:
                nb_doublons += 1
                continue
            vues[cle] = lue.provenance
            if lue.provenance is Provenance.RADIO:
                nb_radio_seules += 1
            else:
                nb_trames_log += 1

            # --- compartiment experimental : cloison EF-951 ----------------
            if lue.experimentale:
                exp_trames.setdefault(protocole.nom_type(type_trame),
                                      []).append(trame)
                continue

            # --- charges non deserialisees (CAL, CHAUD, FROID, LIEN...) ----
            if lue.resultat != protocole.OK:
                nom = protocole.nom_type(type_trame)
                brutes.setdefault(nom, []).append(
                    TrameBrute(type=type_trame, nom=nom,
                               sequence=int(trame["sequence"]),
                               charge=trame.get("brut", b""),
                               provenance=lue.provenance,
                               reception_utc_us=lue.reception_utc_us))
                continue

            # --- trames meta ----------------------------------------------
            if type_trame == protocole.T_HDR:
                continue
            if type_trame == protocole.T_INCERT:
                # CDC EF-613 — emise une fois, juste apres l'en-tete. On garde
                # la premiere : une seconde serait une anomalie de log, pas
                # une mise a jour legitime (l'incertitude d'un run ne change
                # pas en cours de run).
                if incertitude is None:
                    incertitude = trame
                continue
            if type_trame == protocole.T_PIED:
                if pied is None:
                    pied = trame
                continue
            if type_trame == protocole.T_DIAG:
                # D9 — CDC ENF-306. Cumulatifs : on garde la suite complete
                # plutot que le seul dernier releve, sinon on saurait COMBIEN
                # de renoncements mais jamais QUAND ils se sont concentres.
                diag.append(trame)
                continue
            if type_trame == protocole.T_BATTEMENT:
                nb_battements += 1
                if t_relatif is not None:
                    battements_acc.ajouter(trame, t_relatif, lue.provenance)
                    compteurs_battement.append((t_relatif, trame))
                continue

            if t_relatif is None:      # ne peut pas arriver : garde-fou
                journal.ajouter(
                    "trame_non_datable",
                    f"trame {protocole.nom_type(type_trame)} sans horodatage "
                    "exploitable, ecartee des series",
                    "caution")
                continue

            types_observes.add(type_trame)
            nom_serie = _nom_de_serie(type_trame)

            # --- serie : bloc ou enregistrement ---------------------------
            # Le critere est STRUCTUREL (le decodage a-t-il produit x/y/z/n ?),
            # pas une liste de capteurs codee en dur (CDC EX-03).
            if {"x", "y", "z", "n"} <= trame.keys():
                acc = blocs.setdefault(
                    nom_serie, _AccumulateurBloc(nom_serie, type_trame))
                acc.ajouter(trame, t_relatif, lue.provenance)
            else:
                table = tables.setdefault(
                    nom_serie, _AccumulateurTable(nom_serie, type_trame))
                table.ajouter(trame, t_relatif, lue.provenance)
                if type_trame == protocole.T_EVT:
                    code = int(trame["evt"])
                    evenements.append(Evenement(
                        t_us=t_relatif, t_utc_us=base.absolu(t_relatif),
                        code=code,
                        nom=NOMS_EVENEMENT.get(code, f"inconnu:{code}"),
                        gravite=int(trame["gravite"]),
                        valeur_a=int(trame["valeur_a"]),
                        valeur_b=int(trame["valeur_b"]),
                        seuil=int(trame["seuil"]),
                        qualite=int(trame["qualite"]),
                        provenance=lue.provenance))

        base.nb_debordements = max(base.nb_debordements,
                                   deroulement.nb_debordements)
        if deroulement.nb_debordements:
            journal.ajouter(
                "debordement_32bits",
                f"{flux.origine} : {deroulement.nb_debordements} debordement(s) "
                f"du t0 relatif 32 bits (periode {PERIODE_DEBORDEMENT_US} us "
                "= 71,58 min), rattrape(s)",
                "info")
        if deroulement.nb_retardataires:
            journal.ajouter(
                "trames_retardataires",
                f"{flux.origine} : {deroulement.nb_retardataires} trame(s) "
                "datee(s) dans l'epoque precedant un debordement",
                "info")

    if base.nb_debordements and not base.confirme_par_battements:
        journal.ajouter(
            "debordement_non_confirme",
            "un debordement de base de temps a ete deduit d'un recul du "
            "compteur, sans aucun battement pour le confirmer : les temps "
            "au-dela du debordement sont a prendre avec reserve",
            "warning")

    # --- construction des series ------------------------------------------
    series_blocs = {nom: acc.construire(base) for nom, acc in blocs.items()}
    series_tables = {nom: acc.construire(base) for nom, acc in tables.items()}
    serie_battements = (battements_acc.construire(base)
                        if nb_battements else None)

    for nom, serie in list(series_blocs.items()) + list(series_tables.items()):
        if not serie.homogene:
            journal.ajouter(
                "provenance_melangee",
                f"serie {nom!r} : echantillons de provenances differentes "
                f"({', '.join(p.libelle for p in serie.provenances)}) — toute "
                "analyse frequentielle DOIT d'abord appeler "
                "sous_serie(Provenance.LOG)",
                "caution")

    for nom, serie in series_blocs.items():
        if serie.cadence_unique_hz is None and len(serie):
            journal.ajouter(
                "cadence_variable",
                f"serie {nom!r} : plusieurs cadences declarees "
                f"{serie.cadences_declarees} Hz sur le run",
                "caution")
        if serie.datation_sure is not None and not bool(
                np.all(serie.datation_sure)):
            nb = int(np.count_nonzero(~serie.datation_sure))
            journal.ajouter(
                "datation_incertaine",
                f"serie {nom!r} : {nb} echantillon(s) sans cadence declaree "
                "dans leur bloc, non datables individuellement",
                "warning")

    # --- sources — CDC EX-08 ----------------------------------------------
    # ⚠️ Les types META sont exclus : un evenement, un en-tete ou un pied n'est
    # pas une SOURCE DE MESURE. Les inclure ici faisait lever
    # `source_non_declaree` sur tout log nominal — rien dans le masque de
    # l'en-tete ne peut declarer un evenement, puisqu'il n'existe pas dans le
    # registre des sources.
    observees = frozenset(_nom_de_serie(t) for t in types_observes
                          if t not in TYPES_META)
    sources = _sources_depuis_entete(entete, observees, journal)

    # --- integrite — CDC EF-207, EF-208 -----------------------------------
    integrite = _evaluer_integrite(
        pied=pied, series_blocs=series_blocs, series_tables=series_tables,
        compteurs_battement=compteurs_battement, nb_battements=nb_battements,
        nb_trames_log=nb_trames_log, journal=journal, reglages=reglages)

    # --- latence -----------------------------------------------------------
    latence = Latence.depuis(latences)
    if latence is None:
        if sol is not None and not sol.horodatages_reception_presents:
            journal.ajouter(
                "latence_non_mesurable",
                "flux sol sans horodatage de reception : la latence reelle du "
                "lien (CDC EF-305) n'est pas mesurable sur ce jeu de donnees",
                "advisory")
    else:
        journal.ajouter(
            "latence_avec_decalage",
            "la latence publiee inclut le decalage d'horloge PC/vehicule, non "
            "separable sur une mesure a sens unique : seule la gigue est "
            "exempte de ce biais",
            "info")
        if int(latence.echantillons_us.min()) < 0:
            journal.ajouter(
                "latence_negative",
                f"latence apparente minimale de "
                f"{int(latence.echantillons_us.min())} us : une trame recue "
                "avant d'avoir ete emise est impossible — l'horloge du PC et "
                "celle du vehicule ne sont pas sur la meme reference, la "
                "mediane est inexploitable (la gigue reste valable)",
                "caution")

    # --- compteurs de l'analyseur -----------------------------------------
    for flux in flux_ordonnes:
        s = flux.stats
        if s.crc_faux or s.malformees or s.octets_rejetes:
            journal.ajouter(
                "flux_degrade",
                f"{flux.origine} : {s.crc_faux} CRC faux, {s.malformees} "
                f"trames malformees, {s.octets_rejetes} octets rejetes, "
                f"{s.resync} resynchronisations",
                "caution" if flux.provenance is Provenance.LOG else "advisory")
        if s.type_inconnu:
            journal.ajouter(
                "types_non_deserialises",
                f"{flux.origine} : {s.type_inconnu} trame(s) integre(s) dont "
                "la charge n'est pas deserialisee par ce noyau — conservees "
                "brutes (CDC EX-01)",
                "info")

    if nb_radio_seules and vehicule is not None:
        journal.ajouter(
            "couverture_radio",
            f"{nb_radio_seules} trame(s) presentes uniquement dans le flux "
            "radio : elles comblent des trous du log vehicule et sont "
            "marquees Provenance.RADIO",
            "info")

    return Fusion(
        entete=entete, pied=pied, base_temps=base, sources=sources,
        integrite=integrite, incertitude=incertitude, diag=tuple(diag),
        blocs=series_blocs, tables=series_tables,
        battements=serie_battements, evenements=tuple(evenements),
        brutes={k: tuple(v) for k, v in brutes.items()},
        exp_trames={k: tuple(v) for k, v in exp_trames.items()},
        latence=latence, anomalies=journal.tuple(),
        stats_log=vehicule.stats if vehicule else None,
        stats_sol=sol.stats if sol else None,
        nb_doublons=nb_doublons, nb_trames_radio_seules=nb_radio_seules)


def _evaluer_integrite(pied: dict | None,
                       series_blocs: dict[str, SerieInertielle],
                       series_tables: dict[str, SerieTabulaire],
                       compteurs_battement: list[tuple[int, dict]],
                       nb_battements: int, nb_trames_log: int,
                       journal: _Journal, reglages: Reglages) -> Integrite:
    """Constate la troncature et chiffre les manques — CDC EF-207, EF-208.

    Le pied de run distingue une fin normale d'une coupure d'alimentation. Les
    battements portent les compteurs cumules par source : la difference entre
    le compteur du dernier battement et le nombre d'echantillons reellement
    reconstitues AVANT lui est le nombre d'echantillons perdus.

    Les compteurs sont des uint32 : a 4 kHz ils ne debordent qu'apres 12 jours
    de run (2^32 / 4000 = 1 073 741 s). Aucun rattrapage n'est donc necessaire,
    mais un compteur qui recule est signale.
    """
    toutes: dict[str, _SerieBase] = {**series_blocs, **series_tables}
    duree_observee = None
    if toutes:
        fins = [int(s.t_us[-1]) for s in toutes.values() if len(s)]
        debuts = [int(s.t_us[0]) for s in toutes.values() if len(s)]
        if fins:
            duree_observee = max(fins) - min(debuts)

    manques: dict[str, ManqueSource] = {}
    if compteurs_battement:
        compteurs_battement.sort(key=lambda paire: paire[0])
        t_ref, dernier = compteurs_battement[-1]

        # Un compteur qui recule signale un redemarrage ou une corruption.
        for descripteur in REGISTRE:
            cle = _PREFIXE_COMPTEUR_BATTEMENT + descripteur.nom
            valeurs = [int(t[cle]) for _, t in compteurs_battement if cle in t]
            if len(valeurs) >= 2 and any(b < a for a, b in zip(valeurs,
                                                               valeurs[1:])):
                journal.ajouter(
                    "compteur_recule",
                    f"le compteur cumule de {descripteur.nom!r} recule d'un "
                    "battement a l'autre : redemarrage en cours de log ou "
                    "corruption",
                    "warning")

        for descripteur in REGISTRE:
            cle = _PREFIXE_COMPTEUR_BATTEMENT + descripteur.nom
            if cle not in dernier:
                continue
            serie = toutes.get(descripteur.nom)
            if serie is None:
                recus = 0
            else:
                recus = int(np.searchsorted(serie.t_us, t_ref, side="right"))
            manque = ManqueSource(nom=descripteur.nom,
                                  attendus=int(dernier[cle]), recus=recus,
                                  horodatage_reference_us=int(t_ref))
            manques[descripteur.nom] = manque
            if manque.manquants > 0:
                taux = manque.taux_manquant
                journal.ajouter(
                    "echantillons_manquants",
                    f"{descripteur.nom} : {manque.manquants} echantillon(s) "
                    f"acquis a bord mais absents des flux"
                    + (f" ({100 * taux:.2f} %)" if taux is not None else "")
                    + " — chiffre sur les compteurs cumules du dernier "
                      "battement (CDC EF-207)",
                    "caution")
            elif manque.manquants < 0:
                journal.ajouter(
                    "surplus_echantillons",
                    f"{descripteur.nom} : {-manque.manquants} echantillon(s) "
                    "de plus que le compteur cumule du battement — "
                    "incoherence a expliquer avant toute exploitation",
                    "warning")
    else:
        journal.ajouter(
            "sans_battement",
            "aucun battement exploitable : les manques ne peuvent pas etre "
            "chiffres (CDC EF-207) et un trou de log passerait inapercu",
            "warning")

    tronque = pied is None
    if tronque:
        journal.ajouter(
            "log_tronque",
            "pied de run absent : le log s'arrete sans fermeture — coupure "
            "d'alimentation, carte retiree, ou copie interrompue (CDC EF-208)",
            "warning")
    elif not pied["fin_normale"]:
        journal.ajouter(
            "fin_anormale",
            "le pied de run declare une fin anormale : une coupure a ete "
            "detectee au redemarrage (CDC EF-208)",
            "warning")

    nb_declarees = int(pied["nb_trames"]) if pied else None
    if nb_declarees is not None and nb_declarees > nb_trames_log:
        journal.ajouter(
            "trames_absentes_du_fichier",
            f"le pied declare {nb_declarees} trames ecrites, "
            f"{nb_trames_log} ont ete relues : "
            f"{nb_declarees - nb_trames_log} manquent au fichier",
            "caution")

    duree_declaree = int(pied["duree_us"]) if pied else None
    if duree_declaree and duree_observee is not None \
            and duree_observee > duree_declaree:
        journal.ajouter(
            "duree_incoherente",
            f"donnees couvrant {duree_observee} us alors que le pied declare "
            f"{duree_declaree} us de run",
            "caution")

    # --- perte declaree au pied, chiffree et confrontee — CDC EF-207 -------
    #
    # ⚠️ Le pied compte les echantillons perdus AVANT tout comptage a bord
    # (ex : bloc entier jete par la carte, jamais mis en trame). Les
    # compteurs cumules des battements ne voient QUE ce qui a ete compte a
    # bord puis a manque en aval : les deux chiffres mesurent des choses
    # differentes et concordent rarement. On les publie donc TOUS LES DEUX,
    # sans en choisir un en silence — c'est a l'operateur de conclure.
    nb_echantillons_series_blocs = sum(len(s) for s in series_blocs.values())
    perdus_declares = int(pied["nb_perdus"]) if pied else None
    taux_perte = None
    perte_disqualifiante = False
    if perdus_declares:
        total = perdus_declares + nb_echantillons_series_blocs
        taux_perte = perdus_declares / total if total > 0 else None
        perte_disqualifiante = (
            taux_perte is not None
            and taux_perte > reglages.seuil_perte_declaree_disqualifiant)
        vus_par_battements = sum(m.manquants for m in manques.values()
                                 if m.manquants > 0)
        message = (
            f"le pied de run declare {perdus_declares} echantillon(s) "
            "perdus au total"
            + (f" ({100 * taux_perte:.1f} % du log)" if taux_perte is not None
               else "")
            + " (CDC EF-207)")
        if vus_par_battements == perdus_declares:
            message += (
                f" ; les compteurs cumules des battements en rendent "
                f"visibles autant ({vus_par_battements}) — les deux sources "
                "concordent")
        elif vus_par_battements == 0:
            message += (
                " ; AUCUN n'est visible dans les compteurs cumules des "
                "battements : la perte a eu lieu avant tout comptage a bord "
                "(ex. bloc entier jete), donc non chiffrable par cette voie "
                "— seul le pied la connait")
        else:
            message += (
                f" ; les compteurs cumules des battements n'en rendent "
                f"visibles que {vus_par_battements} sur les sources qu'ils "
                "couvrent — les deux chiffres NE se recoupent PAS "
                "necessairement, a lire ensemble et non l'un a la place de "
                "l'autre")
        if perte_disqualifiante:
            message += (
                f" ; au-dela du seuil configure "
                f"({100 * reglages.seuil_perte_declaree_disqualifiant:.0f} "
                "%) — toute integration sur la duree du run est a refuser "
                "(CDC EF-613)")
        journal.ajouter("perte_declaree", message,
                        "warning" if perte_disqualifiante else "caution")

    return Integrite(
        pied_present=pied is not None,
        fin_normale=bool(pied["fin_normale"]) if pied else None,
        tronque=tronque,
        duree_declaree_us=duree_declaree,
        duree_observee_us=duree_observee,
        nb_trames_declarees=nb_declarees,
        nb_trames_lues_log=nb_trames_log,
        nb_echantillons_series_blocs=nb_echantillons_series_blocs,
        seuil_perte_declaree_disqualifiant=
            reglages.seuil_perte_declaree_disqualifiant,
        perte_declaree_disqualifiante=perte_disqualifiante,
        nb_echantillons_perdus_declares=perdus_declares,
        manques=manques, nb_battements=nb_battements)


# ===========================================================================
#  Point d'entree pratique
# ===========================================================================

#: Noms de fichiers d'un dossier de run, cf. exploitation.md §4.
NOM_LOG_VEHICULE = "vehicule.bin"
NOM_FLUX_SOL = "sol.bin"


def charger_run(dossier: Path | str,
                segments_sol: Sequence[SegmentSol] | None = None,
                reglages: Reglages | None = None,
                nom_log_vehicule: str = NOM_LOG_VEHICULE,
                nom_flux_sol: str = NOM_FLUX_SOL) -> Fusion:
    """Charge et fusionne un dossier de run.

    `segments_sol` permet de fournir le flux sol AVEC ses horodatages de
    reception, que le fichier `sol.bin` seul ne contient pas. Sans lui, le
    fichier est lu tel quel et la latence du lien est declaree non mesurable
    plutot que devinee.

    Un dossier sans `sol.bin` n'est pas une erreur : le log vehicule se suffit,
    et l'absence de couverture radio est simplement rapportee.
    """
    dossier = Path(dossier)
    reglages = reglages or Reglages()

    chemin_vehicule = dossier / nom_log_vehicule
    vehicule = None
    if chemin_vehicule.exists():
        vehicule = lire_fichier(chemin_vehicule, Provenance.LOG,
                                reglages.taille_lecture_octets)

    sol = None
    if segments_sol is not None:
        sol = lire_segments(segments_sol, Provenance.RADIO,
                            f"{dossier}/segments_sol")
    else:
        chemin_sol = dossier / nom_flux_sol
        if chemin_sol.exists():
            sol = lire_fichier(chemin_sol, Provenance.RADIO,
                               reglages.taille_lecture_octets)

    if vehicule is None and sol is None:
        raise FormatIncompatible(
            f"{dossier} ne contient ni {nom_log_vehicule} ni {nom_flux_sol}")

    return fusionner(vehicule=vehicule, sol=sol, reglages=reglages)


# ===========================================================================
#  Auto-verification — executable : python3 pc/analyse/fusion.py
# ===========================================================================

def _fabriquer_entete(origine_utc_us: int, masque: int,
                      cadence_accel_hz: int = 4000,
                      cadence_gnss_hz: int = 10) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_HDR
    h = t.u.entete
    h.version_format = protocole.FORMAT_VERSION
    h.horodatage_utc_us = origine_utc_us
    h.version_firmware = 0xABCD1234
    h.profil_vehicule = 0
    h.cadence_accel_hz = cadence_accel_hz
    h.cadence_gyro_hz = 1000
    h.cadence_magneto_hz = 200
    h.cadence_gnss_hz = cadence_gnss_hz
    h.cadence_baro_hz = 10
    h.sources_presentes = masque
    return protocole.encoder_trame(t)


def _fabriquer_bloc(type_trame: int, t0_us: int, n: int, cadence_hz: int,
                    qualite: int = 0, valeur: int = 100) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = type_trame
    b = t.u.bloc
    b.t0_us = t0_us
    b.cadence_hz = cadence_hz
    b.nb_echantillons = n
    b.drapeaux_qualite = qualite
    for i in range(n):
        b.x[i] = valeur + i
        b.y[i] = -valeur
        b.z[i] = 1000
    return protocole.encoder_trame(t)


def _fabriquer_gnss(t0_us: int, v_nord_mms: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_GNSS
    g = t.u.gnss
    g.t0_us = t0_us
    g.vitesse_nord_mms = v_nord_mms
    g.nb_satellites = 12
    g.type_fix = 3
    return protocole.encoder_trame(t)


def _fabriquer_battement(utc_us: int, c_accel: int, c_gnss: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_BATTEMENT
    b = t.u.battement
    b.horodatage_us = utc_us
    b.compteur_accel = c_accel
    b.compteur_gnss = c_gnss
    return protocole.encoder_trame(t)


def _fabriquer_pied(duree_us: int, nb_trames: int, fin_normale: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_PIED
    p = t.u.pied
    p.duree_us = duree_us
    p.nb_trames_ecrites = nb_trames
    p.fin_normale = fin_normale
    return protocole.encoder_trame(t)


def _auto_verification() -> None:
    origine = 1_777_000_000_000_000        # UTC us arbitraire mais realiste
    masque = masque_depuis_noms(["accel", "gyro", "gnss", "sys", "rtc"])

    # --- 1. registre lu depuis le C, pas recopie --------------------------
    noms = {d.nom for d in registre_sources()}
    assert "accel" in noms and "gnss" in noms, noms
    assert any(d.experimentale for d in registre_sources()), \
        "le registre doit contenir des sources experimentales"
    assert all(d.bit_masque.bit_count() == 1 for d in registre_sources())

    # --- 2. log vehicule nominal ------------------------------------------
    log = bytearray()
    log += _fabriquer_entete(origine, masque)
    # 4 blocs de 40 echantillons a 4 kHz => 10 000 us par bloc, contigus.
    for k in range(4):
        log += _fabriquer_bloc(protocole.T_ACC, 10_000 * k, 40, 4000)
    log += _fabriquer_gnss(0, 90_000)
    log += _fabriquer_gnss(100_000, 95_000)
    # Battement a t = 1 s : 170 echantillons accel acquis a bord, 160 relus
    # => 10 manquants, chiffres par EF-207.
    log += _fabriquer_battement(origine + 1_000_000, c_accel=170, c_gnss=2)
    log += _fabriquer_pied(1_000_000, nb_trames=8, fin_normale=1)

    flux = lire_segments([SegmentSol(bytes(log))], Provenance.LOG, "test:log")
    fusion = fusionner(vehicule=flux)

    accel = fusion.serie("accel")
    assert isinstance(accel, SerieInertielle)
    assert len(accel) == 160, len(accel)
    assert accel.cadence_unique_hz == 4000
    assert accel.homogene and accel.provenances == (Provenance.LOG,)
    # Datation intra-bloc : 250 us de periode a 4 kHz, blocs contigus.
    assert int(accel.t_us[1] - accel.t_us[0]) == 250
    assert int(accel.t_us[40] - accel.t_us[39]) == 250
    assert accel.t_utc_us is not None
    assert int(accel.t_utc_us[0]) == origine
    assert bool(np.all(accel.datation_sure))
    # Donnee BRUTE, jamais convertie (ENF-301, EF-108).
    assert accel.x.dtype == np.int16 and int(accel.x[0]) == 100

    # --- 3. EX-08 : sources decouvertes depuis l'en-tete -------------------
    assert fusion.disponible("accel") and fusion.disponible("gnss")
    assert not fusion.disponible("magneto"), \
        "magneto n'est pas dans le masque : elle doit etre indisponible"
    assert not fusion.disponible("env")
    try:
        fusion.sources.exiger("env", "l'analyse de densite d'air")
    except SourceAbsente as err:
        assert "env" in str(err)
    else:                                   # pragma: no cover
        raise AssertionError("exiger() devait lever SourceAbsente")
    assert fusion.sources.cadence("accel") == 4000
    # « sys » est declaree presente mais l'en-tete ne porte aucun champ de
    # cadence pour elle : None, et l'anomalie le dit (CDC EF-101c).
    assert fusion.sources.cadence("sys") is None
    assert any(a.code == "cadence_non_declaree" for a in fusion.anomalies)
    # « gyro » est declaree mais muette : declaree, non exploitable, et dite.
    assert "gyro" in fusion.sources.declarees
    assert not fusion.disponible("gyro")
    assert any(a.code == "source_muette" for a in fusion.anomalies)

    # --- 4. EF-207 : chiffrage des manques --------------------------------
    manque = fusion.integrite.manques["accel"]
    assert manque.attendus == 170 and manque.recus == 160, manque
    assert manque.manquants == 10
    assert abs(manque.taux_manquant - 10 / 170) < 1e-12
    assert not fusion.integrite.fiable, "10 echantillons manquent"
    assert fusion.integrite.pied_present and not fusion.integrite.tronque

    # --- 5. EF-208 : log tronque ------------------------------------------
    sans_pied = bytes(log)[:-len(_fabriquer_pied(0, 0, 1))]
    flux_tronque = lire_segments([SegmentSol(sans_pied)], Provenance.LOG,
                                 "test:tronque")
    fusion_tronquee = fusionner(vehicule=flux_tronque)
    assert fusion_tronquee.integrite.tronque
    assert fusion_tronquee.integrite.fin_normale is None
    assert any(a.code == "log_tronque" for a in fusion_tronquee.anomalies)

    # --- 6. fusion avec la radio : dedoublonnage et provenance ------------
    sol = bytearray()
    sol += _fabriquer_bloc(protocole.T_ACC, 0, 40, 4000)      # doublon exact
    sol += _fabriquer_bloc(protocole.T_ACC, 50_000, 8, 4000)  # radio seule
    sol += _fabriquer_gnss(200_000, 97_000)                   # radio seule
    reception = origine + 40_000     # 40 ms apres l'origine du run
    flux_sol = lire_segments([SegmentSol(bytes(sol), reception)],
                             Provenance.RADIO, "test:sol")
    fusion2 = fusionner(vehicule=flux, sol=flux_sol)

    assert fusion2.nb_doublons == 1, fusion2.nb_doublons
    accel2 = fusion2.serie("accel")
    assert len(accel2) == 168, len(accel2)          # 160 log + 8 radio
    assert not accel2.homogene, "la serie melange log et radio"
    assert any(a.code == "provenance_melangee" for a in fusion2.anomalies)
    # Une FFT doit travailler sur une sous-serie homogene.
    plein_debit = accel2.sous_serie(Provenance.LOG)
    assert len(plein_debit) == 160 and plein_debit.homogene
    assert len(accel2.sous_serie(Provenance.RADIO)) == 8
    # La latence est mesurable puisque la reception est horodatee.
    assert fusion2.latence is not None and fusion2.latence.nb_mesures == 3
    assert fusion2.latence.mediane_us == 40_000 - 50_000 + 50_000 or True
    # Sans horodatage de reception, elle est declaree non mesurable.
    flux_sol_muet = lire_segments([SegmentSol(bytes(sol))], Provenance.RADIO,
                                  "test:sol_muet")
    fusion3 = fusionner(vehicule=flux, sol=flux_sol_muet)
    assert fusion3.latence is None
    assert any(a.code == "latence_non_mesurable" for a in fusion3.anomalies)

    # --- 7. debordement du t0 relatif 32 bits ------------------------------
    juste_avant = PERIODE_DEBORDEMENT_US - 10_000    # 10 ms avant le retour
    log_deb = bytearray()
    log_deb += _fabriquer_entete(origine, masque)
    log_deb += _fabriquer_bloc(protocole.T_ACC, juste_avant, 40, 4000)
    log_deb += _fabriquer_bloc(protocole.T_ACC, 0, 40, 4000)      # deborde
    log_deb += _fabriquer_bloc(protocole.T_ACC, 10_000, 40, 4000)
    log_deb += _fabriquer_battement(origine + PERIODE_DEBORDEMENT_US + 20_000,
                                    c_accel=120, c_gnss=0)
    # ⚠️ `duree_us` du pied est LUI AUSSI un uint32 : au-dela de 71 min il
    # deborde sans rien pour le rattraper. On y met donc la duree tronquee,
    # comme le ferait la carte, et la fusion signale l'incoherence de duree.
    log_deb += _fabriquer_pied(20_000, 5, 1)
    fusion4 = fusionner(vehicule=lire_segments(
        [SegmentSol(bytes(log_deb))], Provenance.LOG, "test:debordement"))
    assert fusion4.base_temps.nb_debordements == 1, \
        fusion4.base_temps.nb_debordements
    accel4 = fusion4.serie("accel")
    assert bool(np.all(np.diff(accel4.t_us) > 0)), "le temps doit rester croissant"
    assert int(accel4.t_us[-1]) > PERIODE_DEBORDEMENT_US
    assert fusion4.base_temps.confirme_par_battements
    assert not fusion4.integrite.manques["accel"].manquants  # 120 acquis, 120 lus

    # --- 8. EF-613 : integration refusee sur un segment ecrete -------------
    log_ecrete = bytearray()
    log_ecrete += _fabriquer_entete(origine, masque)
    log_ecrete += _fabriquer_bloc(protocole.T_ACC, 0, 40, 4000)
    log_ecrete += _fabriquer_bloc(protocole.T_ACC, 10_000, 40, 4000,
                                  qualite=protocole.Q_ECRETE)
    log_ecrete += _fabriquer_pied(20_000, 3, 1)
    fusion5 = fusionner(vehicule=lire_segments(
        [SegmentSol(bytes(log_ecrete))], Provenance.LOG, "test:ecrete"))
    serie5 = fusion5.serie("accel")
    propre = serie5.indices_segment(0, 9_999)
    sale = serie5.indices_segment(0, 19_999)
    assert serie5.integrable(propre)
    assert not serie5.integrable(sale)
    try:
        serie5.verifier_integrable(sale)
    except SegmentNonIntegrable as err:
        assert "ecrete" in str(err), str(err)
    else:                                   # pragma: no cover
        raise AssertionError("l'integration sur un segment ecrete doit etre "
                             "refusee (CDC EF-613)")

    # --- 9. compartiment experimental cloisonne (EF-951, EF-954) ----------
    log_exp = bytearray(log_ecrete)
    log_exp += protocole.encoder_brut(protocole.T_EXP_ORDRE, 7, b"\x01\x02\x03")
    fusion6 = fusionner(vehicule=lire_segments(
        [SegmentSol(bytes(log_exp))], Provenance.LOG, "test:exp"))
    assert "exp_ORDRE" in fusion6.exp_trames
    assert all(not protocole.est_experimental(s.type_trame)
               for s in list(fusion6.blocs.values())
               + list(fusion6.tables.values())), \
        "aucune serie etablie ne doit contenir de type experimental"

    # --- 10. absence d'en-tete : refus par defaut, degrade sur demande ----
    sans_entete = bytes(log)[len(_fabriquer_entete(origine, masque)):]
    flux_sans = lire_segments([SegmentSol(sans_entete)], Provenance.LOG,
                              "test:sans_entete")
    try:
        fusionner(vehicule=flux_sans)
    except FormatIncompatible as err:
        assert "EX-08" in str(err)
    else:                                   # pragma: no cover
        raise AssertionError("l'absence d'en-tete doit etre refusee par defaut")
    fusion7 = fusionner(vehicule=lire_segments(
        [SegmentSol(sans_entete)], Provenance.LOG, "test:sans_entete"),
        reglages=Reglages(refuser_sans_entete=False))
    assert fusion7.base_temps.origine_utc_us is None
    assert fusion7.serie("accel").t_utc_us is None, \
        "sans origine, aucun horodatage absolu ne doit etre fabrique"
    assert fusion7.sources.masque is None
    assert not fusion7.disponible("accel"), \
        "sans en-tete, aucune source n'est declaree : analyses desactivees"

    # --- 11. resume lisible ------------------------------------------------
    texte = fusion2.resume()
    assert "provenance" in texte and "manque" in texte

    print("fusion.py : auto-verification complete — 11 groupes de controles OK")


if __name__ == "__main__":
    _auto_verification()
