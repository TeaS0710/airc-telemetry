"""Le terrain comme objet de configuration — CDC §2.9 (EF-901 a EF-908).

L'environnement d'usage est repete, stable, connu, et DECLARE A L'AVANCE.
Le systeme n'a JAMAIS a decouvrir la geometrie du parcours : il la LIT.
Toute la detection automatique de tours — la partie la plus fragile de ce type
de logiciel, celle qui produit des faux tours et des tours manques —
disparait au profit d'un calcul de franchissement sur une geometrie declaree
(EF-906).

Ce module fait cinq choses, et rien d'autre :

  1. lire et verifier un fichier `.cfg` de terrain (format §2.9, ENF-307) ;
  2. dater les franchissements de lignes sur la geometrie declaree (EF-906) ;
  3. decouper un log en tours + secteurs (circuit) ou en runs (ligne droite) ;
  4. surveiller le couloir admissible et journaliser les sorties (EF-908) ;
  5. proposer un terrain a partir d'un log de reconnaissance (EF-907).

⚠️ RESERVE HONNETE — CDC §2.9.3, a repeter partout ou un temps est affiche
------------------------------------------------------------------------
La position GNSS reste precise a **~1,5 m**. Un franchissement de ligne est
donc date a **~15 ms pres a 97 m/s** (1,5 m / 97,2 m/s = 15,4 ms), et la duree
d'un segment cumule l'incertitude de ses deux bornes, soit **~22 ms**
(sqrt(2) x 15,4 ms).

  -> SUFFISANT pour comparer des runs entre eux : l'erreur est du meme ordre
     d'un run a l'autre et se compense largement dans un ecart.
  -> INSUFFISANT pour un chronometrage : 22 ms a 97 m/s, c'est 2,1 m de piste.

**Un temps issu de ce module ne doit JAMAIS etre presente comme un chrono.**
Chaque duree publiee par ce module porte son `incertitude_ms` : l'afficher
sans elle est un defaut de restitution, pas un choix esthetique.

Le terrain declare simplifie la GEOMETRIE, pas la MESURE.

Conventions et regles du CDC appliquees ici
-------------------------------------------
ENF-301  aucune position, aucun horodatage n'est corrige, borne ni lisse. Les
         franchissements sont ACCOMPAGNES de drapeaux, jamais rectifies.
ENF-306  aucune substitution silencieuse : un decoupage impossible rend un
         resultat marque `valide = False` avec ses motifs, jamais un temps
         plausible.
ENF-307  le fichier est protege par CRC32. `crc32 = 0` signifie « non
         protege » : accepte, mais SIGNALE.
EF-613   chaque duree porte un indicateur de validite derive des drapeaux de
         ses entrees. Un segment borne par un fixe degrade est REFUSE.
EX-08    la presence de la source GNSS se lit dans l'en-tete du log
         (`sources`), jamais dans une liste codee en dur.
EF-951   ce module ne consomme aucune sortie experimentale, meme
         transitivement : uniquement les trames GNSS etablies (T_GNSS).

Reperes
-------
Plan local tangent, axes (nord, est) en metres, origine au point de reference
du terrain. Sur 1 km l'approximation plane vaut quelques millimetres — trois
ordres de grandeur sous l'incertitude GNSS.
Une ligne est definie par son point de reference et le **cap de la LIGNE**
(pas celui du vehicule). Le franchissement se mesure le long de la NORMALE,
soit cap + 90 degres, c'est-a-dire vers la droite de la ligne.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path

# Le paquet `pc` n'a pas encore de __init__.py : on ajoute son repertoire au
# chemin d'import plutot que d'inventer un import relatif qui casserait
# l'execution directe de ce fichier (`python pc/analyse/terrain.py`).
_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))

import protocole  # noqa: E402  — L'INTERFACE, source de verite unique.


# ===========================================================================
#  Constantes — chacune porte le calcul qui la justifie.
#  Aucune n'est enfouie dans le code : elles sont toutes surchargeables par
#  parametre nomme des fonctions publiques.
# ===========================================================================

#: Incertitude de position horizontale GNSS retenue par le CDC §2.9.3.
SIGMA_GNSS_HORIZ_CM: int = 150

#: Vitesse de reference du vehicule A : 350 km/h = 97,222 m/s.
VITESSE_REFERENCE_MS: float = 350.0 / 3.6

#: Facteur de confiance applique a l'incertitude GNSS avant de DECLARER une
#: sortie de couloir. 3 sigma : une alerte qui crie faux une fois est ignoree
#: pour toujours (gabarit de terrain, EF-908).
FACTEUR_CONFIANCE: float = 3.0

#: Demi-largeur de couloir en dessous de laquelle l'alerte de sortie n'est
#: plus credible : 3 x 1,5 m = 4,5 m. En dessous, le bruit GNSS seul suffit a
#: sortir du couloir vehicule parfaitement centre.
DEMI_LARGEUR_COULOIR_MIN_CM: int = int(FACTEUR_CONFIANCE * SIGMA_GNSS_HORIZ_CM)

#: Largeur totale minimale d'une ligne : 2 x 3 sigma = 9 m. Plus etroite, un
#: franchissement reel peut passer a cote de la ligne declaree — un tour
#: manque, exactement ce que la geometrie declaree devait supprimer.
LARGEUR_LIGNE_MIN_CM: int = int(2 * FACTEUR_CONFIANCE * SIGMA_GNSS_HORIZ_CM)

#: Hysteresis de rentree dans le couloir : 1 sigma. Empeche une excursion
#: unique de se compter comme N evenements a cause du bruit sur la frontiere.
HYSTERESIS_COULOIR_CM: int = SIGMA_GNSS_HORIZ_CM

#: Temps mort apres un franchissement, avant d'en accepter un autre sur la
#: MEME ligne. A 10 Hz GNSS et pour un vehicule a plus de 10 m/s, refranchir
#: la meme ligne en moins de 2 s demanderait une boucle de moins de 20 m :
#: physiquement exclu sur nos terrains. Protege du double comptage quand la
#: trajectoire longe la ligne.
TEMPS_MORT_LIGNE_S: float = 2.0

#: Vitesse sol en dessous de laquelle un franchissement n'est plus datable :
#: 1,5 m / 2 m/s = 750 ms d'incertitude. Un « temps » a 750 ms pres n'a aucun
#: sens ici — on refuse plutot que de publier un nombre plausible.
VITESSE_MIN_DATATION_MS: float = 2.0

#: Precision horizontale au-dela de laquelle le fixe est refuse pour dater :
#: 5 m / 97,2 m/s = 51 ms, soit plus de 3 fois l'incertitude nominale.
PRECISION_HORIZ_MAX_CM: int = 500

#: Types de fix acceptes pour dater (convention u-blox : 3 = 3D,
#: 4 = GNSS + navigation a l'estime). 0/1/2/5 sont refuses.
TYPES_FIX_ACCEPTES: frozenset[int] = frozenset({3, 4})

#: Drapeaux de qualite qui DISQUALIFIENT un fixe pour la datation (EF-613).
#: Q_FIX_DEGRADE en fait partie : un temps calcule sur un fixe degrade serait
#: presente comme un temps. Le refus est la seule sortie honnete.
QUALITE_DISQUALIFIANTE: int = (
    protocole.Q_HORS_BORNES
    | protocole.Q_FIGE
    | protocole.Q_SAUT
    | protocole.Q_DEFAUT_TEMPOREL
    | protocole.Q_FIX_DEGRADE
    | protocole.Q_SOURCE_ABSENTE
)

#: Le champ `t0_us` des trames est un uint32 de microsecondes : il reboucle
#: toutes les 2^32 us = 4294,97 s = 71,6 min. Un recul d'horodatage dont le
#: deroulement donne un pas plus court que ce seuil est un rebouclage ; au
#: dela c'est un defaut temporel, signale comme tel.
PERIODE_HORODATAGE_US: int = 1 << 32
SEUIL_REBOUCLAGE_US: int = 1_000_000  # 1 s : 10 periodes GNSS a 10 Hz

#: Identifiant de la source GNSS dans le registre (airc_registre.h).
SRC_GNSS: int = 3

#: Niveau d'alerte du CDC EF-701 exige par EF-908.
NIVEAU_CAUTION: str = "CAUTION"

#: Seuil de bouclage pour la proposition automatique de type de terrain
#: (EF-907) : depart et arrivee a moins de 30 m l'un de l'autre, soit 20 fois
#: l'incertitude GNSS, avec un parcours nettement plus long.
SEUIL_BOUCLAGE_M: float = 30.0

#: Marge ajoutee a l'ecart lateral observe pour proposer un couloir (EF-907).
MARGE_COULOIR_PROPOSEE_M: float = 5.0


# ===========================================================================
#  Erreurs
# ===========================================================================

class TerrainInvalide(ValueError):
    """Le fichier de terrain est inexploitable : il manque une section, une
    cle obligatoire, ou une valeur est ininterpretable."""


class TerrainCorrompu(ValueError):
    """Le CRC32 declare ne correspond pas au contenu (ENF-307).

    Le fichier a ete modifie sans etre resigne. On refuse par defaut : un run
    analyse sur une geometrie qui n'est pas celle qu'on croit est un run
    perdu, et il se perd en silence."""


class TerrainIncompatible(RuntimeError):
    """L'operation demandee n'a pas de sens sur ce type de terrain.

    Typiquement : demander un tour de reference sur une ligne droite. La
    comparaison s'y fait RUN A RUN (CDC §2.9.3)."""


# ===========================================================================
#  Signalements
# ===========================================================================

class Gravite(str, Enum):
    """Gravite d'un signalement de chargement.

    INFO         : a savoir, sans consequence sur l'analyse.
    SIGNALEMENT  : degrade une garantie ; l'analyse reste possible mais le
                   resultat doit porter la mention.
    REFUS        : rend le terrain inexploitable (leve une exception).
    """
    INFO = "info"
    SIGNALEMENT = "signalement"
    REFUS = "refus"


@dataclass(frozen=True)
class Anomalie:
    """Un signalement nomme, jamais un simple message.

    Le code permet de filtrer et de tester ; le message est pour l'humain.
    """
    code: str
    message: str
    gravite: Gravite = Gravite.SIGNALEMENT

    def __str__(self) -> str:
        return f"[{self.gravite.value}] {self.code} : {self.message}"


# ===========================================================================
#  1. Analyse du format .cfg
#     Sous-ensemble volontairement pauvre de TOML : [section], cle = valeur,
#     # commentaire jusqu'a la fin de ligne. Ni tableau, ni imbrication, ni
#     chaine multiligne — le meme fichier doit se lire a bord avec un tampon
#     de ligne de taille fixe et sans allocation (ENF-101).
# ===========================================================================

#: Schema : sections connues -> cles connues. Toute cle hors de cette table
#: est SIGNALEE (et non ignoree en silence) : une cle mal orthographiee est
#: un reglage qui ne s'applique pas, sans que personne ne le sache.
SCHEMA_TERRAIN: dict[str, frozenset[str]] = {
    "identite": frozenset({"nom", "type", "version", "altitude_ref_mm"}),
    "ligne_depart": frozenset({"latitude_udeg", "longitude_udeg",
                               "cap_mdeg", "largeur_cm"}),
    "ligne_arrivee": frozenset({"latitude_udeg", "longitude_udeg",
                                "cap_mdeg", "largeur_cm"}),
    "couloir": frozenset({"demi_largeur_cm", "alerte_sortie"}),
    "circuit": frozenset({"sens_rotation", "nb_secteurs",
                          "secteurs", "reference"}),
    "integrite": frozenset({"crc32"}),
}

SECTIONS_OBLIGATOIRES: tuple[str, ...] = (
    "identite", "ligne_depart", "ligne_arrivee", "couloir",
)

CLES_LIGNE_OBLIGATOIRES: tuple[str, ...] = (
    "latitude_udeg", "longitude_udeg", "cap_mdeg", "largeur_cm",
)

TYPES_TERRAIN: frozenset[str] = frozenset({"ligne_droite", "circuit"})
SENS_ROTATION: frozenset[str] = frozenset({"horaire", "antihoraire"})


def analyser_cfg(texte: str,
                 schema: dict[str, frozenset[str]] | None = None,
                 ) -> tuple[dict[str, dict[str, str]], list[Anomalie]]:
    """Analyse un `.cfg` et rend (sections, anomalies).

    Tolerant aux espaces et aux lignes vides, strict sur la structure. Toute
    cle inconnue, toute section inconnue et tout doublon sont SIGNALES : le
    silence sur une cle mal orthographiee est un piege classique de ce format.

    Les valeurs restent des chaines : la conversion et la validation
    physique se font plus haut, avec le contexte necessaire pour un message
    d'erreur utile.

    ⚠️ Un `#` termine la ligne, y compris a l'interieur d'une valeur : c'est
    la regle du format (voir l'en-tete des gabarits), pas un oubli.
    """
    schema = SCHEMA_TERRAIN if schema is None else schema
    sections: dict[str, dict[str, str]] = {}
    anomalies: list[Anomalie] = []
    section_courante: str | None = None

    for numero, ligne_brute in enumerate(texte.splitlines(), start=1):
        ligne = ligne_brute.split("#", 1)[0].strip()
        if not ligne:
            continue

        if ligne.startswith("["):
            if not ligne.endswith("]"):
                anomalies.append(Anomalie(
                    "section_malformee",
                    f"ligne {numero} : « {ligne} » n'est pas une section close",
                    Gravite.REFUS))
                continue
            section_courante = ligne[1:-1].strip()
            if section_courante in sections:
                anomalies.append(Anomalie(
                    "section_dupliquee",
                    f"ligne {numero} : section [{section_courante}] repetee, "
                    "les cles fusionnent et la derniere gagne"))
            elif section_courante not in schema:
                anomalies.append(Anomalie(
                    "section_inconnue",
                    f"ligne {numero} : section [{section_courante}] inconnue, "
                    "son contenu est ignore"))
            sections.setdefault(section_courante, {})
            continue

        if "=" not in ligne:
            anomalies.append(Anomalie(
                "ligne_sans_affectation",
                f"ligne {numero} : « {ligne} » n'est ni une section ni une "
                "affectation cle = valeur", Gravite.REFUS))
            continue

        if section_courante is None:
            anomalies.append(Anomalie(
                "cle_hors_section",
                f"ligne {numero} : « {ligne} » precede toute section",
                Gravite.REFUS))
            continue

        cle, valeur = ligne.split("=", 1)
        cle, valeur = cle.strip(), valeur.strip()
        if not cle:
            anomalies.append(Anomalie(
                "cle_vide", f"ligne {numero} : cle vide", Gravite.REFUS))
            continue

        connues = schema.get(section_courante)
        if connues is not None and cle not in connues:
            anomalies.append(Anomalie(
                "cle_inconnue",
                f"ligne {numero} : cle « {cle} » inconnue dans "
                f"[{section_courante}] — elle ne s'appliquera pas"))
        if cle in sections[section_courante]:
            anomalies.append(Anomalie(
                "cle_dupliquee",
                f"ligne {numero} : cle « {cle} » repetee dans "
                f"[{section_courante}], la derniere valeur gagne"))
        sections[section_courante][cle] = valeur

    return sections, anomalies


def texte_canonique(texte: str) -> str:
    """Forme canonique d'un `.cfg`.

    ⚠️⚠️ CE N'EST PLUS CE QUE PROTEGE LE CRC32 — corrige le 1er septembre 2026.
    Cette fonction a longtemps porte l'empreinte, et sa docstring disait
    « convention a respecter a l'identique cote carte ». La carte ne l'a jamais
    respectee : `firmware/vehicule/src/config.h:37-47` scelle **tous les octets
    du fichier** moins la seule ligne `crc32`, commentaires et lignes vides
    compris. Les deux definitions se declaraient normatives, aucune n'avait lu
    l'autre, et le resultat etait un firmware qui refusait d'armer sur une
    carte pourtant fraichement signee (`blocage` bit C03, CRC_FAUX) :
    l'outil PC ecrivait 1 913 203 061 la ou la carte calculait 384 506 526.

    Le sceau est desormais `texte_scelle()` ci-dessous, fidele a la carte.
    Cette fonction-ci reste disponible pour comparer deux fichiers AU SENS
    (deux `.cfg` qui ne different que par leurs commentaires ont la meme forme
    canonique), mais elle ne scelle plus rien.

    Convention :

    Convention (a respecter a l'identique cote carte) :
      - commentaires, lignes vides et espaces superflus sont RETIRES ;
      - chaque ligne significative devient « [section] » ou « cle=valeur » ;
      - l'ordre du fichier est conserve ;
      - la section [integrite] est EXCLUE EN ENTIER, son en-tete compris :
        elle ne contient que le sceau, et un sceau ne peut pas se sceller
        lui-meme. L'exclure en entier permet en plus d'ajouter la section a un
        fichier qui n'en avait pas sans changer son empreinte ;
      - separateur « \\n », UTF-8.

    POURQUOI exclure commentaires et mise en forme : le CRC doit detecter un
    changement de SENS, pas une correction de faute de frappe dans un
    commentaire. Un CRC qui casse pour rien pousse a le desactiver.
    POURQUOI conserver l'ordre plutot que trier : la forme reste calculable a
    bord ligne par ligne, avec un tampon de taille fixe et zero allocation
    (ENF-101). Un tri exigerait de tout stocker.
    """
    lignes: list[str] = []
    section: str | None = None
    for ligne_brute in texte.splitlines():
        ligne = ligne_brute.split("#", 1)[0].strip()
        if not ligne:
            continue
        if ligne.startswith("[") and ligne.endswith("]"):
            section = ligne[1:-1].strip()
            if section != "integrite":
                lignes.append(f"[{section}]")
            continue
        if "=" not in ligne or section == "integrite":
            continue
        cle, valeur = ligne.split("=", 1)
        lignes.append(f"{cle.strip()}={valeur.strip()}")
    return "".join(f"{l}\n" for l in lignes)


def crc32(donnees: bytes) -> int:
    """CRC32 calcule par le noyau C commun (`airc_crc32`).

    ⚠️ On n'utilise PAS `zlib.crc32`, bien qu'il donne le meme resultat
    aujourd'hui : la regle du projet est que le PC et la carte executent le
    MEME code. Le jour ou le polynome bouge cote embarque, ce module suit
    sans que personne n'ait a y penser.
    """
    if not donnees:
        # ffi.new refuse un tableau vide ; airc_crc32(NULL, 0) rendrait la
        # valeur d'initialisation inversee, soit 0. On la donne directement.
        return 0
    tampon = protocole.ffi.new("uint8_t[]", donnees)
    return int(protocole.lib.airc_crc32(tampon, len(donnees)))


def _est_ligne_crc(ligne: str, section: str | None) -> bool:
    """Vrai pour LA seule ligne que le sceau exclut : `crc32` dans [integrite].

    Meme regle que la carte : `config.cpp` lie le descripteur `crc32` a la
    section `SV_INTEGRITE` et pose `inclure_dans_crc = false` sur cette
    ligne-la, et sur elle seule. L'en-tete `[integrite]`, lui, RESTE dans le
    sceau — contrairement a `texte_canonique`, qui excluait la section entiere.
    """
    nette = ligne.split("#", 1)[0].strip()
    return (section == "integrite" and "=" in nette
            and nette.split("=", 1)[0].strip() == "crc32")


def texte_scelle(texte: str) -> str:
    """Ce que le CRC32 protege reellement — LA definition, celle de la carte.

    `firmware/vehicule/src/config.h:37-47`, mot pour mot : « Le CRC32
    (IEEE 802.3, `airc_crc32`) porte sur TOUS les octets du fichier, [sauf la
    ligne] `crc32` dans la section `[integrite]`, TERMINATEUR DE LIGNE COMPRIS.
    [...] commentaires, espaces et lignes vides inclus. Une reindentation
    change donc le CRC : c'est voulu, le CRC est une empreinte du FICHIER, pas
    des valeurs. »

    ⚠️ POURQUOI C'EST CETTE DEFINITION QUI GAGNE, et pas la forme canonique.
    Trois raisons, dans l'ordre :
      1. la carte est le cote contraint — elle calcule le sceau en UN passage,
         au fil de la lecture, avec un tampon fixe et zero allocation ;
      2. c'est le cote couvert par des tests (`test_config.cpp`, 376
         verifications) et par du silicium ;
      3. pour ENF-307 — detecter une carte SD corrompue par les vibrations —
         une empreinte du FICHIER est strictement plus forte qu'une empreinte
         des VALEURS : un commentaire corrompu est une carte corrompue.

    Le prix, assume : rouvrir le fichier pour corriger une faute de frappe dans
    un commentaire casse le sceau. En pratique il ne se paie jamais, parce que
    `preparer-sd.sh` resigne a chaque copie ; on edite `config/vehicule-A.cfg`
    dans le depot, jamais le fichier de la carte.
    """
    sortie: list[str] = []
    section: str | None = None
    for ligne in texte.splitlines(keepends=True):
        nette = ligne.split("#", 1)[0].strip()
        if nette.startswith("[") and nette.endswith("]"):
            section = nette[1:-1].strip()
            sortie.append(ligne)      # l'EN-TETE reste dans le sceau
            continue
        if _est_ligne_crc(ligne, section):
            continue                  # la seule ligne exclue
        sortie.append(ligne)
    return "".join(sortie)


def empreinte_cfg(texte: str) -> int:
    """Empreinte CRC32 d'un `.cfg` — identique a celle que calcule la carte.

    C'est cette valeur qui va dans `crc_terrain` de l'en-tete de run (EF-905)
    et qui garantit que deux runs compares partagent la meme geometrie.

    ⚠️ Elle doit donc etre calculee EXACTEMENT comme la carte le fait, sans
    quoi le `crc_terrain` d'un run produit a bord ne serait jamais comparable a
    celui qu'un outil PC recalcule sur le meme fichier — deux nombres qui
    designent la meme chose et ne se ressemblent pas.
    """
    return crc32(texte_scelle(texte).encode("utf-8"))


def signer_cfg(texte: str) -> str:
    """Rend le meme `.cfg` avec `crc32` renseigne dans [integrite].

    Ajoute la section si elle manque. C'est l'operation a faire apres toute
    edition manuelle du fichier — sans quoi le chargement refusera.

    ⚠️ L'ORDRE DES OPERATIONS EST LE POINT DELICAT, et c'est lui qui etait faux.
    Le sceau porte sur le fichier **tel qu'il sera ecrit**, moins sa seule
    ligne `crc32`. On ne peut donc PAS empreindre le texte d'entree : ajouter
    un en-tete `[integrite]` a un fichier qui n'en avait pas ajoute des octets
    que la carte, elle, fera entrer dans son calcul. On construit donc d'abord
    le fichier final avec la ligne de CRC a sa place definitive, on scelle tout
    sauf cette ligne, et on l'ecrit ensuite.
    """
    lignes = texte.splitlines()
    section: str | None = None
    debut_integrite: int | None = None
    fin_integrite = len(lignes)
    index_crc: int | None = None

    for i, ligne_brute in enumerate(lignes):
        nette = ligne_brute.split("#", 1)[0].strip()
        if nette.startswith("[") and nette.endswith("]"):
            section = nette[1:-1].strip()
            if section == "integrite":
                debut_integrite = i
            elif debut_integrite is not None and fin_integrite == len(lignes):
                fin_integrite = i
            continue
        if _est_ligne_crc(ligne_brute, section):
            index_crc = i

    # 1. placer la ligne de CRC a sa position DEFINITIVE dans le fichier final.
    if index_crc is not None:
        i_crc = index_crc
    elif debut_integrite is not None:
        lignes.insert(fin_integrite, "")
        i_crc = fin_integrite
    else:
        lignes += ["", "[integrite]", ""]
        i_crc = len(lignes) - 1

    # 2. sceller le fichier final PRIVE de cette seule ligne. Chaque ligne
    #    restante garde son terminateur : c'est exactement ce que la carte
    #    verse dans son registre CRC.
    sans_crc = lignes[:i_crc] + lignes[i_crc + 1:]
    empreinte = crc32(("\n".join(sans_crc) + "\n").encode("utf-8"))

    # 3. et seulement maintenant, ecrire le sceau.
    lignes[i_crc] = f"crc32 = {empreinte}"
    return "\n".join(lignes) + "\n"


# ===========================================================================
#  Geometrie locale
# ===========================================================================

class Projection:
    """Plan tangent local (nord, est) en metres autour d'un point d'origine.

    Les longueurs d'un degre de latitude et de longitude sont prises sur
    l'ellipsoide WGS84 (series usuelles, exactes a ~1 cm) :

        m/deg_lat = 111132,92 - 559,82.cos(2φ) + 1,175.cos(4φ) - 0,0023.cos(6φ)
        m/deg_lon = 111412,84.cos(φ) - 93,5.cos(3φ) + 0,118.cos(5φ)

    Sur un terrain de 1 km l'erreur de la mise a plat est millimetrique, soit
    trois ordres de grandeur sous l'incertitude GNSS : elle n'entre dans aucun
    budget d'erreur de ce module.
    """

    def __init__(self, lat0_udeg: int, lon0_udeg: int) -> None:
        self.lat0_udeg = int(lat0_udeg)
        self.lon0_udeg = int(lon0_udeg)
        phi = math.radians(self.lat0_udeg / 1e6)
        self.m_par_deg_lat = (111132.92
                              - 559.82 * math.cos(2 * phi)
                              + 1.175 * math.cos(4 * phi)
                              - 0.0023 * math.cos(6 * phi))
        self.m_par_deg_lon = (111412.84 * math.cos(phi)
                              - 93.5 * math.cos(3 * phi)
                              + 0.118 * math.cos(5 * phi))
        if abs(self.m_par_deg_lon) < 1.0:
            # Pole : la longitude n'a plus de sens metrique. Le cas n'a aucune
            # realite d'usage, mais on refuse plutot que de diviser par ~0.
            raise TerrainInvalide(
                "terrain declare a une latitude polaire : la projection "
                "locale n'y est pas definie")

    def vers_plan(self, lat_udeg: int, lon_udeg: int) -> tuple[float, float]:
        """(latitude, longitude) en microdegres -> (nord_m, est_m)."""
        return ((lat_udeg - self.lat0_udeg) * 1e-6 * self.m_par_deg_lat,
                (lon_udeg - self.lon0_udeg) * 1e-6 * self.m_par_deg_lon)

    def vers_geo(self, nord_m: float, est_m: float) -> tuple[int, int]:
        """(nord_m, est_m) -> (latitude, longitude) en microdegres arrondis."""
        return (int(round(self.lat0_udeg + nord_m / self.m_par_deg_lat * 1e6)),
                int(round(self.lon0_udeg + est_m / self.m_par_deg_lon * 1e6)))


def _distance_point_segment(p: tuple[float, float],
                            a: tuple[float, float],
                            b: tuple[float, float]) -> tuple[float, float]:
    """Distance de `p` au segment [a, b] et abscisse normalisee du projete.

    L'abscisse vaut 0 en `a`, 1 en `b`, et sort de [0, 1] si le projete tombe
    hors du segment — l'appelant en a besoin pour savoir s'il est dans la zone
    evaluable, la distance seule ne le dit pas.
    """
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    longueur2 = dx * dx + dy * dy
    if longueur2 <= 0.0:
        return math.hypot(px - ax, py - ay), 0.0
    s = ((px - ax) * dx + (py - ay) * dy) / longueur2
    s_borne = min(1.0, max(0.0, s))
    projx, projy = ax + s_borne * dx, ay + s_borne * dy
    return math.hypot(px - projx, py - projy), s


# ===========================================================================
#  2. Modele du terrain
# ===========================================================================

@dataclass(frozen=True)
class Ligne:
    """Une ligne franchissable, declaree : position + cap + largeur (EF-902).

    `cap_mdeg` est le cap de la LIGNE elle-meme, pas celui du vehicule. Le
    franchissement se mesure le long de la normale, cap + 90 degres.
    """
    nom: str
    lat_udeg: int
    lon_udeg: int
    cap_mdeg: int
    largeur_cm: int

    @property
    def demi_largeur_m(self) -> float:
        return self.largeur_cm / 200.0

    def base_locale(self) -> tuple[tuple[float, float], tuple[float, float]]:
        """Rend (u, n) : vecteur unitaire le long de la ligne, et sa normale.

        `u` pointe dans le sens du cap declare ; `n` vers la droite de `u`
        (cap + 90 deg). Un franchissement de sens +1 va dans le sens de `n`.
        """
        cap = math.radians(self.cap_mdeg / 1000.0)
        u = (math.cos(cap), math.sin(cap))          # (nord, est)
        n = (math.cos(cap + math.pi / 2), math.sin(cap + math.pi / 2))
        return u, n


@dataclass(frozen=True)
class Couloir:
    """Le couloir admissible — geofence, EF-908."""
    demi_largeur_cm: int
    alerte_sortie: bool


@dataclass(frozen=True)
class PointReference:
    """Un point de la trajectoire de reference d'un circuit (EF-903)."""
    lat_udeg: int
    lon_udeg: int
    alt_mm: int | None = None


@dataclass(frozen=True)
class Circuit:
    """Complements propres a un terrain de type circuit (EF-903)."""
    sens_rotation: str
    nb_secteurs: int
    secteurs: tuple[Ligne, ...] = ()
    reference: tuple[PointReference, ...] = ()
    fichier_secteurs: str | None = None
    fichier_reference: str | None = None


@dataclass
class Terrain:
    """Un terrain declare, tel qu'il sort du fichier de configuration.

    `crc_declare` est ce que dit le fichier ; `crc_calcule` ce que vaut son
    contenu. Ils sont conserves separement pour que l'ecart reste visible :
    c'est exactement l'information qu'une verification silencieuse detruit.
    """
    nom: str
    type_terrain: str
    version: int
    ligne_depart: Ligne
    ligne_arrivee: Ligne
    couloir: Couloir
    circuit: Circuit | None
    crc_declare: int | None
    crc_calcule: int
    altitude_ref_mm: int | None
    chemin: Path | None
    anomalies: list[Anomalie] = field(default_factory=list)

    @property
    def est_circuit(self) -> bool:
        return self.type_terrain == "circuit"

    @property
    def protege(self) -> bool:
        """Faux si `crc32 = 0` ou absent : le fichier n'est pas protege."""
        return bool(self.crc_declare)

    @property
    def empreinte(self) -> int:
        """Empreinte a journaliser dans l'en-tete de run (EF-905).

        On publie le CRC CALCULE, pas le declare : meme sur un fichier non
        protege, deux runs restent comparables si et seulement si leur
        empreinte coincide.
        """
        return self.crc_calcule

    @property
    def projection(self) -> Projection:
        """Plan local du terrain, ancre sur la ligne de depart.

        Toutes les distances de ce module passent par cette projection unique
        pour qu'aucune comparaison ne melange deux origines.
        """
        if self._projection is None:
            self._projection = Projection(self.ligne_depart.lat_udeg,
                                          self.ligne_depart.lon_udeg)
        return self._projection

    _projection: Projection | None = field(default=None, repr=False,
                                           compare=False)

    def correspond_a_entete(self, entete: dict) -> bool:
        """EF-905 — vrai si l'en-tete de run reference bien ce terrain.

        A appeler avant toute comparaison entre deux runs : deux geometries
        differentes produisent des temps incomparables sans que rien ne le
        signale autrement.
        """
        crc_log = int(entete.get("crc_terrain", 0))
        return crc_log != 0 and crc_log in (self.crc_calcule,
                                            self.crc_declare or 0)

    def lignes(self) -> tuple[Ligne, ...]:
        """Toutes les lignes declarees : depart, arrivee, puis secteurs."""
        secteurs = self.circuit.secteurs if self.circuit else ()
        return (self.ligne_depart, self.ligne_arrivee) + tuple(secteurs)


# --------------------------------------------------------------------------
#  Conversions elementaires, avec messages d'erreur utilisables
# --------------------------------------------------------------------------

def _entier(sections: dict[str, dict[str, str]], section: str, cle: str,
            defaut: int | None = None) -> int:
    valeurs = sections.get(section, {})
    if cle not in valeurs:
        if defaut is not None:
            return defaut
        raise TerrainInvalide(f"[{section}] : cle obligatoire « {cle} » absente")
    brut = valeurs[cle]
    try:
        return int(brut, 10)
    except ValueError as err:
        raise TerrainInvalide(
            f"[{section}] {cle} = « {brut} » n'est pas un entier decimal"
        ) from err


def _texte(sections: dict[str, dict[str, str]], section: str, cle: str,
           defaut: str | None = None) -> str:
    valeurs = sections.get(section, {})
    if cle not in valeurs:
        if defaut is not None:
            return defaut
        raise TerrainInvalide(f"[{section}] : cle obligatoire « {cle} » absente")
    return valeurs[cle]


def _lire_ligne(sections: dict[str, dict[str, str]], section: str,
                nom: str) -> Ligne:
    for cle in CLES_LIGNE_OBLIGATOIRES:
        if cle not in sections.get(section, {}):
            raise TerrainInvalide(
                f"[{section}] : cle obligatoire « {cle} » absente")
    return Ligne(
        nom=nom,
        lat_udeg=_entier(sections, section, "latitude_udeg"),
        lon_udeg=_entier(sections, section, "longitude_udeg"),
        cap_mdeg=_entier(sections, section, "cap_mdeg"),
        largeur_cm=_entier(sections, section, "largeur_cm"),
    )


# --------------------------------------------------------------------------
#  Fichiers annexes : secteurs et trajectoire de reference
# --------------------------------------------------------------------------

COLONNES_SECTEURS: tuple[str, ...] = ("nom", "latitude_udeg", "longitude_udeg",
                                      "cap_mdeg", "largeur_cm")
COLONNES_REFERENCE: tuple[str, ...] = ("latitude_udeg", "longitude_udeg")


def lire_secteurs_csv(texte: str) -> tuple[list[Ligne], list[Anomalie]]:
    """Lit un CSV de bornes de secteurs (EF-903).

    Format : premiere ligne d'en-tete, colonnes
    `nom,latitude_udeg,longitude_udeg,cap_mdeg,largeur_cm`. Le CSV ne liste
    que les lignes INTERMEDIAIRES : la ligne de depart ferme le tour, elle
    n'y figure pas. N secteurs demandent donc N-1 lignes.
    """
    return _lire_csv_lignes(texte, COLONNES_SECTEURS, "secteur")


def _lire_csv_lignes(texte: str, colonnes: tuple[str, ...],
                     etiquette: str) -> tuple[list[Ligne], list[Anomalie]]:
    anomalies: list[Anomalie] = []
    lignes_utiles = [l.strip() for l in texte.splitlines()
                     if l.strip() and not l.strip().startswith("#")]
    if not lignes_utiles:
        return [], [Anomalie(f"{etiquette}s_vides",
                             "le fichier ne contient aucune ligne utile")]
    entete = [c.strip() for c in lignes_utiles[0].split(",")]
    for inconnue in set(entete) - set(colonnes):
        anomalies.append(Anomalie(
            "colonne_inconnue",
            f"colonne « {inconnue} » inconnue dans le fichier de "
            f"{etiquette}s — ignoree"))
    manquantes = [c for c in colonnes if c not in entete]
    if manquantes:
        raise TerrainInvalide(
            f"fichier de {etiquette}s : colonnes obligatoires absentes "
            f"({', '.join(manquantes)})")
    index = {nom: entete.index(nom) for nom in colonnes}

    resultat: list[Ligne] = []
    for numero, ligne in enumerate(lignes_utiles[1:], start=2):
        champs = [c.strip() for c in ligne.split(",")]
        if len(champs) < len(entete):
            anomalies.append(Anomalie(
                "ligne_csv_courte",
                f"ligne {numero} du fichier de {etiquette}s : "
                f"{len(champs)} champs pour {len(entete)} colonnes — ignoree"))
            continue
        try:
            resultat.append(Ligne(
                nom=champs[index["nom"]] or f"{etiquette}_{len(resultat) + 1}",
                lat_udeg=int(champs[index["latitude_udeg"]]),
                lon_udeg=int(champs[index["longitude_udeg"]]),
                cap_mdeg=int(champs[index["cap_mdeg"]]),
                largeur_cm=int(champs[index["largeur_cm"]]),
            ))
        except ValueError as err:
            raise TerrainInvalide(
                f"ligne {numero} du fichier de {etiquette}s : {err}") from err
    return resultat, anomalies


def lire_reference_csv(texte: str) -> tuple[list[PointReference],
                                            list[Anomalie]]:
    """Lit une trajectoire de reference (EF-903) : lat/lon en microdegres.

    La colonne `altitude_mm` est acceptee mais facultative.
    """
    anomalies: list[Anomalie] = []
    lignes_utiles = [l.strip() for l in texte.splitlines()
                     if l.strip() and not l.strip().startswith("#")]
    if not lignes_utiles:
        return [], [Anomalie("reference_vide",
                             "la trajectoire de reference est vide")]
    entete = [c.strip() for c in lignes_utiles[0].split(",")]
    for inconnue in set(entete) - set(COLONNES_REFERENCE) - {"altitude_mm"}:
        anomalies.append(Anomalie(
            "colonne_inconnue",
            f"colonne « {inconnue} » inconnue dans la trajectoire de "
            "reference — ignoree"))
    manquantes = [c for c in COLONNES_REFERENCE if c not in entete]
    if manquantes:
        raise TerrainInvalide(
            "trajectoire de reference : colonnes obligatoires absentes "
            f"({', '.join(manquantes)})")
    i_lat, i_lon = entete.index("latitude_udeg"), entete.index("longitude_udeg")
    i_alt = entete.index("altitude_mm") if "altitude_mm" in entete else None

    points: list[PointReference] = []
    for numero, ligne in enumerate(lignes_utiles[1:], start=2):
        champs = [c.strip() for c in ligne.split(",")]
        if len(champs) <= max(i_lat, i_lon):
            anomalies.append(Anomalie(
                "ligne_csv_courte",
                f"ligne {numero} de la trajectoire de reference — ignoree"))
            continue
        try:
            alt = (int(champs[i_alt])
                   if i_alt is not None and i_alt < len(champs)
                   and champs[i_alt] else None)
            points.append(PointReference(int(champs[i_lat]),
                                         int(champs[i_lon]), alt))
        except ValueError as err:
            raise TerrainInvalide(
                f"ligne {numero} de la trajectoire de reference : {err}"
            ) from err
    return points, anomalies


# --------------------------------------------------------------------------
#  Chargement
# --------------------------------------------------------------------------

def charger_texte(texte: str, *, chemin: Path | None = None,
                  base: Path | None = None,
                  tolerer_crc_faux: bool = False,
                  lire_annexes: bool = True) -> Terrain:
    """Construit un `Terrain` a partir du contenu d'un `.cfg`.

    Verifie le CRC32 (ENF-307) :
      - `crc32` absent ou nul  -> accepte, SIGNALE (« non protege ») ;
      - `crc32` different      -> `TerrainCorrompu`, sauf `tolerer_crc_faux`
                                  qui accepte en signalant tres fort.

    Verifie aussi ce que le CDC exige mais qu'un fichier peut trahir en
    silence : couloir plus etroit que l'incertitude GNSS (EF-908), lignes trop
    courtes, nombre de secteurs incoherent, altitude de reference absente
    (EF-902).
    """
    sections, anomalies = analyser_cfg(texte)

    refus = [a for a in anomalies if a.gravite is Gravite.REFUS]
    if refus:
        raise TerrainInvalide("fichier de terrain illisible : "
                              + " ; ".join(a.message for a in refus))

    manquantes = [s for s in SECTIONS_OBLIGATOIRES if s not in sections]
    if manquantes:
        raise TerrainInvalide(
            f"sections obligatoires absentes : {', '.join(manquantes)}")

    # --- integrite (ENF-307) ------------------------------------------------
    crc_calcule = empreinte_cfg(texte)
    crc_declare: int | None = None
    if "integrite" in sections and "crc32" in sections["integrite"]:
        crc_declare = _entier(sections, "integrite", "crc32")
    else:
        anomalies.append(Anomalie(
            "crc_absent",
            "aucune section [integrite] avec crc32 : fichier NON PROTEGE "
            "(ENF-307). Accepte, mais toute edition passera inapercue."))
    if crc_declare == 0:
        anomalies.append(Anomalie(
            "crc_nul",
            "crc32 = 0 : fichier declare NON PROTEGE (ENF-307). Accepte, mais "
            f"toute edition passera inapercue. Empreinte reelle : {crc_calcule}"))
    elif crc_declare is not None and crc_declare != crc_calcule:
        message = (f"CRC32 declare {crc_declare} != calcule {crc_calcule} : le "
                   "fichier a ete modifie sans etre resigne. Analyser un run "
                   "sur une geometrie incertaine est un run perdu.")
        if not tolerer_crc_faux:
            raise TerrainCorrompu(message)
        anomalies.append(Anomalie("crc_faux", message + " TOLERE SUR DEMANDE.",
                                  Gravite.SIGNALEMENT))

    # --- identite -----------------------------------------------------------
    nom = _texte(sections, "identite", "nom")
    type_terrain = _texte(sections, "identite", "type")
    if type_terrain not in TYPES_TERRAIN:
        raise TerrainInvalide(
            f"[identite] type = « {type_terrain} » inconnu "
            f"(attendu : {' | '.join(sorted(TYPES_TERRAIN))})")
    if nom.upper() in ("", "A_REMPLIR"):
        anomalies.append(Anomalie(
            "terrain_non_nomme",
            "le terrain porte encore le nom du gabarit : les runs seront "
            "impossibles a distinguer a l'analyse"))
    version = _entier(sections, "identite", "version", 1)

    altitude_ref_mm: int | None = None
    if "altitude_ref_mm" in sections.get("identite", {}):
        altitude_ref_mm = _entier(sections, "identite", "altitude_ref_mm")
    else:
        anomalies.append(Anomalie(
            "altitude_ref_absente",
            "altitude de reference absente alors que EF-902 l'exige : les "
            "altitudes du run resteront relatives a l'ellipsoide",
            Gravite.INFO))

    # --- lignes -------------------------------------------------------------
    depart = _lire_ligne(sections, "ligne_depart", "depart")
    arrivee = _lire_ligne(sections, "ligne_arrivee", "arrivee")
    for ligne in (depart, arrivee):
        if ligne.largeur_cm < LARGEUR_LIGNE_MIN_CM:
            anomalies.append(Anomalie(
                "ligne_trop_etroite",
                f"ligne « {ligne.nom} » large de {ligne.largeur_cm} cm, sous "
                f"le minimum de {LARGEUR_LIGNE_MIN_CM} cm (2 x 3 sigma GNSS) : "
                "un franchissement reel peut etre manque"))
        if ligne.largeur_cm <= 0:
            raise TerrainInvalide(
                f"ligne « {ligne.nom} » : largeur_cm doit etre > 0")

    # --- couloir (EF-908) ---------------------------------------------------
    demi_largeur_cm = _entier(sections, "couloir", "demi_largeur_cm")
    alerte = bool(_entier(sections, "couloir", "alerte_sortie", 1))
    if demi_largeur_cm <= 0:
        raise TerrainInvalide("[couloir] demi_largeur_cm doit etre > 0")
    if demi_largeur_cm < DEMI_LARGEUR_COULOIR_MIN_CM:
        anomalies.append(Anomalie(
            "couloir_trop_etroit",
            f"couloir de demi-largeur {demi_largeur_cm} cm, sous le minimum "
            f"de {DEMI_LARGEUR_COULOIR_MIN_CM} cm (3 sigma GNSS) : l'alerte de "
            "sortie se declenchera a tort, et une alerte qui crie faux une "
            "fois est ignoree pour toujours"))
    couloir = Couloir(demi_largeur_cm, alerte)

    # --- circuit (EF-903) ---------------------------------------------------
    circuit: Circuit | None = None
    if type_terrain == "circuit":
        if "circuit" not in sections:
            raise TerrainInvalide(
                "terrain de type circuit sans section [circuit] (EF-903)")
        sens = _texte(sections, "circuit", "sens_rotation", "horaire")
        if sens not in SENS_ROTATION:
            raise TerrainInvalide(
                f"[circuit] sens_rotation = « {sens} » inconnu")
        nb_secteurs = _entier(sections, "circuit", "nb_secteurs", 0)
        fichier_secteurs = sections["circuit"].get("secteurs")
        fichier_reference = sections["circuit"].get("reference")

        secteurs: list[Ligne] = []
        reference: list[PointReference] = []
        if lire_annexes:
            racine = base if base is not None else (
                chemin.parent if chemin is not None else Path("."))
            if fichier_secteurs:
                secteurs, anos = _charger_annexe(
                    racine / fichier_secteurs, lire_secteurs_csv,
                    "secteurs", anomalies)
                anomalies.extend(anos)
            if fichier_reference:
                reference, anos = _charger_annexe(
                    racine / fichier_reference, lire_reference_csv,
                    "trajectoire de reference", anomalies)
                anomalies.extend(anos)

        if nb_secteurs and secteurs and nb_secteurs != len(secteurs) + 1:
            anomalies.append(Anomalie(
                "nb_secteurs_incoherent",
                f"[circuit] nb_secteurs = {nb_secteurs} mais {len(secteurs)} "
                f"bornes intermediaires declarees (soit {len(secteurs) + 1} "
                "secteurs) : le decoupage suivra les bornes, pas le compte"))
        if nb_secteurs > 1 and not secteurs:
            anomalies.append(Anomalie(
                "secteurs_absents",
                f"[circuit] annonce {nb_secteurs} secteurs mais aucune borne "
                "n'est chargee : le decoupage par secteur sera refuse"))

        circuit = Circuit(sens, nb_secteurs, tuple(secteurs), tuple(reference),
                          fichier_secteurs, fichier_reference)

    terrain = Terrain(
        nom=nom, type_terrain=type_terrain, version=version,
        ligne_depart=depart, ligne_arrivee=arrivee, couloir=couloir,
        circuit=circuit, crc_declare=crc_declare, crc_calcule=crc_calcule,
        altitude_ref_mm=altitude_ref_mm, chemin=chemin, anomalies=anomalies,
    )
    _verifier_coherence_lignes(terrain)
    return terrain


def _charger_annexe(chemin: Path, lecteur, etiquette: str,
                    _anomalies: list[Anomalie]):
    """Charge un fichier annexe, ou signale son absence sans echouer.

    ENF-306 : un circuit dont les secteurs manquent reste analysable en tours ;
    ce qui est interdit, c'est de le faire sans le dire.
    """
    if not chemin.exists():
        return [], [Anomalie(
            "annexe_absente",
            f"fichier de {etiquette} introuvable : {chemin} — les analyses "
            "qui en dependent seront refusees")]
    return lecteur(chemin.read_text(encoding="utf-8"))


def _verifier_coherence_lignes(terrain: Terrain) -> None:
    """Controles geometriques qu'un fichier syntaxiquement correct peut rater."""
    proj = terrain.projection
    p_dep = proj.vers_plan(terrain.ligne_depart.lat_udeg,
                           terrain.ligne_depart.lon_udeg)
    p_arr = proj.vers_plan(terrain.ligne_arrivee.lat_udeg,
                           terrain.ligne_arrivee.lon_udeg)
    ecart = math.hypot(p_arr[0] - p_dep[0], p_arr[1] - p_dep[1])

    if not terrain.est_circuit:
        if ecart < LARGEUR_LIGNE_MIN_CM / 100.0:
            terrain.anomalies.append(Anomalie(
                "lignes_confondues",
                f"depart et arrivee distants de {ecart:.1f} m sur une ligne "
                "droite : les franchissements seront indiscernables"))
    else:
        if ecart > SEUIL_BOUCLAGE_M:
            terrain.anomalies.append(Anomalie(
                "arrivee_distincte",
                f"sur ce circuit, l'arrivee est a {ecart:.0f} m du depart. "
                "Les tours sont comptes sur la LIGNE DE DEPART.",
                Gravite.INFO))


def charger_terrain(chemin: str | Path, *, tolerer_crc_faux: bool = False,
                    lire_annexes: bool = True) -> Terrain:
    """Charge un terrain depuis un fichier `.cfg`.

    Les fichiers annexes (secteurs, trajectoire de reference) sont resolus
    relativement au repertoire du `.cfg`.

    Leve `TerrainInvalide` si le fichier est inexploitable, `TerrainCorrompu`
    si le CRC ne correspond pas. Les defauts non bloquants ressortent dans
    `terrain.anomalies` — les ignorer est un choix de l'appelant, mais c'est
    un choix explicite.
    """
    chemin = Path(chemin)
    if not chemin.exists():
        raise TerrainInvalide(f"fichier de terrain introuvable : {chemin}")
    return charger_texte(chemin.read_text(encoding="utf-8"), chemin=chemin,
                         base=chemin.parent,
                         tolerer_crc_faux=tolerer_crc_faux,
                         lire_annexes=lire_annexes)


# ===========================================================================
#  3. Fixes GNSS
# ===========================================================================

@dataclass(frozen=True)
class FixeGnss:
    """Un point GNSS decode, horodatage deja deroule (voir `_derouler`).

    Copie fidele de la trame T_GNSS : aucune valeur n'est corrigee ni bornee
    (ENF-301). `disqualifie` ne modifie rien, il ACCOMPAGNE.
    """
    t_us: int
    lat_udeg: int
    lon_udeg: int
    alt_mm: int
    v_nord_ms: float
    v_est_ms: float
    v_bas_ms: float
    prec_horiz_cm: int
    prec_vit_mms: int
    fix: int
    nsat: int
    qualite: int

    @property
    def vitesse_sol_ms(self) -> float:
        """Norme horizontale, la seule qui compte pour dater une ligne."""
        return math.hypot(self.v_nord_ms, self.v_est_ms)

    @property
    def motifs_disqualification(self) -> tuple[str, ...]:
        """Raisons pour lesquelles ce fixe ne peut pas dater un evenement.

        Vide = utilisable. EF-613 : c'est cette liste qui remonte jusque dans
        la duree publiee, pour qu'aucun temps ne paraisse meilleur qu'il n'est.
        """
        motifs: list[str] = []
        if self.fix not in TYPES_FIX_ACCEPTES:
            motifs.append(f"type de fix {self.fix} insuffisant (3D exige)")
        if self.qualite & QUALITE_DISQUALIFIANTE:
            motifs.append(f"drapeaux qualite 0x{self.qualite:04x}")
        if self.prec_horiz_cm > PRECISION_HORIZ_MAX_CM:
            motifs.append(f"precision horizontale {self.prec_horiz_cm} cm > "
                          f"{PRECISION_HORIZ_MAX_CM} cm")
        return tuple(motifs)

    @property
    def utilisable(self) -> bool:
        return not self.motifs_disqualification


def source_gnss_presente(entete: dict) -> bool:
    """EX-08 — la source GNSS est-elle declaree dans l'en-tete du run ?

    On la lit dans le masque `sources` de la trame T_HDR, jamais dans une
    liste codee en dur. Un log sans GNSS doit se traiter sans erreur, en
    desactivant les analyses de terrain — pas en plantant.
    """
    return bool(int(entete.get("sources", 0)) & (1 << SRC_GNSS))


#: Noms des drapeaux de qualite. Un entier hexadecimal dans un message
#: d'anomalie n'est pas une explication (ENF-306).
_NOMS_QUALITE: tuple[tuple[int, str], ...] = (
    (protocole.Q_ECRETE, "ECRETE"),
    (protocole.Q_HORS_BORNES, "HORS_BORNES"),
    (protocole.Q_FIGE, "FIGE"),
    (protocole.Q_SAUT, "SAUT"),
    (protocole.Q_DEFAUT_TEMPOREL, "DEFAUT_TEMPOREL"),
    (protocole.Q_FIX_DEGRADE, "FIX_DEGRADE"),
    (protocole.Q_SATURE, "SATURE"),
    (protocole.Q_SOURCE_ABSENTE, "SOURCE_ABSENTE"),
)


def _noms_drapeaux(masque: int) -> tuple[str, ...]:
    """Nomme les bits leves ; un bit inconnu est DIT, jamais avale."""
    noms = [nom for bit, nom in _NOMS_QUALITE if masque & bit]
    reste = masque & ~sum(bit for bit, _ in _NOMS_QUALITE)
    if reste:
        noms.append(f"INCONNU_0x{reste:04X}")
    return tuple(noms)


def _derouler(t_us_precedent: int | None, t_brut: int,
              base: int) -> tuple[int, int, bool]:
    """Deroule un horodatage uint32 qui reboucle toutes les 71,6 min.

    Rend (t_absolu, nouvelle_base, defaut_temporel). Un recul d'horodatage
    n'est traite comme un rebouclage que si le pas ainsi obtenu reste sous
    `SEUIL_REBOUCLAGE_US` ; sinon c'est un DEFAUT, signale et non repare
    (ENF-306 : pas de substitution silencieuse).
    """
    t_absolu = base + t_brut
    if t_us_precedent is None or t_absolu >= t_us_precedent:
        return t_absolu, base, False
    pas_si_rebouclage = t_absolu + PERIODE_HORODATAGE_US - t_us_precedent
    if 0 < pas_si_rebouclage <= SEUIL_REBOUCLAGE_US:
        base += PERIODE_HORODATAGE_US
        return base + t_brut, base, False
    return t_absolu, base, True


def fixes_depuis_trames(trames) -> tuple[list[FixeGnss], list[Anomalie]]:
    """Extrait les fixes GNSS d'une suite de trames decodees par `protocole`.

    Accepte indifferemment une liste de dicts de trames ou la liste
    (trame, resultat) que rend `Analyseur.alimenter` — seules les trames
    T_GNSS decodees correctement sont retenues.

    Les horodatages sont deroules ; tout recul non explicable par le
    rebouclage uint32 leve un signalement et marque le fixe
    `Q_DEFAUT_TEMPOREL` (le drapeau ACCOMPAGNE, la valeur brute est
    conservee — ENF-301).

    ⚠️ LE CONTROLE DE PLAUSIBILITE DE `commun/` EST REJOUE ICI.
    `airc_verifier_gnss` tourne a bord, mais rien ne prouve que le log ouvert
    en vienne : un log anterieur, un flux sol partiel ou un log simule n'ont
    jamais traverse cette couche, et un saut Doppler impossible datait alors
    un franchissement comme s'il etait mesure. Le controle est le MEME code C
    (`protocole.ControleGnss`) : aucune seconde regle en Python. La valeur
    reste intacte, seul le drapeau s'ajoute, et le fait qu'il vienne du PC et
    non du log est DIT dans l'anomalie (ENF-301, ENF-306).
    """
    anomalies: list[Anomalie] = []
    fixes: list[FixeGnss] = []
    base = 0
    precedent: int | None = None
    controle = protocole.ControleGnss()
    marques_pc: dict[str, int] = {}

    for element in trames:
        trame = element
        if isinstance(element, tuple):
            trame, resultat = element
            if resultat != protocole.OK:
                continue
        if not isinstance(trame, dict) or trame.get("type") != protocole.T_GNSS:
            continue

        t_abs, base, defaut = _derouler(precedent, int(trame["t0_us"]), base)
        qualite = int(trame["qualite"])
        if defaut:
            anomalies.append(Anomalie(
                "defaut_temporel",
                f"horodatage GNSS en recul ({trame['t0_us']} us apres "
                f"{precedent} us) : ni monotone ni rebouclage — fixe marque "
                "Q_DEFAUT_TEMPOREL"))
            qualite |= protocole.Q_DEFAUT_TEMPOREL
        precedent = t_abs

        # Plausibilite physique (ENF-302), rejouee sur la suite chronologique.
        calcule = controle.verifier(trame)
        ajoutes = calcule & ~qualite
        if ajoutes:
            for nom in _noms_drapeaux(ajoutes):
                marques_pc[nom] = marques_pc.get(nom, 0) + 1
        qualite |= calcule

        fixes.append(FixeGnss(
            t_us=t_abs,
            lat_udeg=int(trame["lat_udeg"]), lon_udeg=int(trame["lon_udeg"]),
            alt_mm=int(trame["alt_mm"]),
            v_nord_ms=int(trame["v_nord_mms"]) / 1000.0,
            v_est_ms=int(trame["v_est_mms"]) / 1000.0,
            v_bas_ms=int(trame["v_bas_mms"]) / 1000.0,
            prec_horiz_cm=int(trame["prec_horiz_cm"]),
            prec_vit_mms=int(trame["prec_vit_mms"]),
            fix=int(trame["fix"]), nsat=int(trame["nsat"]), qualite=qualite,
        ))

    if marques_pc:
        anomalies.append(Anomalie(
            "plausibilite_gnss",
            "controle de plausibilite du PC : "
            + ", ".join(f"{n} fixe(s) marques {d}"
                        for d, n in sorted(marques_pc.items()))
            + " — LE LOG NE PORTAIT PAS ces drapeaux (la carte ne les a pas "
              "poses, ou le log ne vient pas d'une carte). Les fixes concernes "
              "sont disqualifies pour la datation ; leur valeur brute est "
              "conservee (ENF-301, ENF-302)"))

    if not fixes:
        anomalies.append(Anomalie(
            "aucun_fixe",
            "aucune trame GNSS exploitable : toute analyse de terrain est "
            "impossible sur ce log"))
    return fixes, anomalies


# ===========================================================================
#  4. Franchissements de ligne — EF-906
# ===========================================================================

@dataclass(frozen=True)
class Franchissement:
    """Un franchissement de ligne date, avec son incertitude et ses motifs.

    ⚠️ `t_us` est une INTERPOLATION entre deux fixes GNSS. `incertitude_ms`
    n'est pas decoratif : c'est la difference entre « comparer deux runs » et
    « chronometrer », et le second n'est pas dans les capacites du systeme.
    """
    ligne: str
    t_us: int
    incertitude_ms: float
    lat_udeg: int
    lon_udeg: int
    vitesse_ms: float
    sens: int                     # +1 dans le sens de la normale (cap + 90)
    abscisse_m: float             # distance au centre de la ligne, le long d'elle
    valide: bool
    motifs: tuple[str, ...] = ()


def _incertitude_datation_ms(prec_cm: float, vitesse_ms: float) -> float:
    """Incertitude de datation d'un franchissement, en millisecondes.

    sigma_t = sigma_position / vitesse. A 1,5 m et 97,2 m/s : 15,4 ms
    (CDC §2.9.3). C'est une borne optimiste : elle ne compte que l'erreur de
    position perpendiculaire a la ligne.
    """
    if vitesse_ms <= 0.0:
        return math.inf
    return 1000.0 * (prec_cm / 100.0) / vitesse_ms


def detecter_franchissements(ligne: Ligne, fixes: list[FixeGnss],
                             projection: Projection, *,
                             sens_attendu: int | None = None,
                             temps_mort_s: float = TEMPS_MORT_LIGNE_S,
                             ) -> list[Franchissement]:
    """EF-906 — date les franchissements de `ligne` sur la GEOMETRIE DECLAREE.

    Methode, entierement geometrique : pour chaque paire de fixes consecutifs
    on calcule la distance signee au plan de la ligne. Un changement de signe
    est un franchissement ; on interpole lineairement l'instant, la position
    et la vitesse entre les deux fixes. Le franchissement n'est retenu que si
    le point interpole tombe DANS la largeur declaree de la ligne.

    Aucune heuristique de trajectoire n'intervient : ni seuil de distance
    parcourue, ni detection de demi-tour, ni reconnaissance de forme. C'est
    exactement ce que EF-906 exige, et c'est ce qui supprime les faux tours.

    `sens_attendu` (+1 / -1 / None) filtre les franchissements a contresens —
    typiquement le retour au paddock apres le run. None les accepte tous.

    Les franchissements bornes par un fixe disqualifie (EF-613) sont rendus
    avec `valide = False` et leurs motifs : ils sont VISIBLES, pas supprimes.
    Les supprimer ferait disparaitre un tour sans explication.
    """
    if len(fixes) < 2:
        return []

    origine = projection.vers_plan(ligne.lat_udeg, ligne.lon_udeg)
    u, n = ligne.base_locale()
    demi_largeur = ligne.demi_largeur_m

    def coordonnees(fixe: FixeGnss) -> tuple[float, float]:
        """(distance signee a la ligne, abscisse le long de la ligne)."""
        p = projection.vers_plan(fixe.lat_udeg, fixe.lon_udeg)
        d = (p[0] - origine[0], p[1] - origine[1])
        return d[0] * n[0] + d[1] * n[1], d[0] * u[0] + d[1] * u[1]

    resultats: list[Franchissement] = []
    dernier_t: int | None = None

    for precedent, suivant in zip(fixes, fixes[1:]):
        d0, s0 = coordonnees(precedent)
        d1, s1 = coordonnees(suivant)

        # d0 <= 0 < d1 ou d0 >= 0 > d1 : la borne fermee d'un cote evite de
        # compter deux fois un fixe pile sur la ligne.
        if not ((d0 <= 0.0 < d1) or (d0 >= 0.0 > d1)):
            continue
        if d1 == d0:
            continue

        alpha = d0 / (d0 - d1)          # dans [0, 1] par construction
        dt_us = suivant.t_us - precedent.t_us
        if dt_us <= 0:
            resultats.append(Franchissement(
                ligne.nom, precedent.t_us, math.inf,
                precedent.lat_udeg, precedent.lon_udeg,
                precedent.vitesse_sol_ms, 1 if d1 > d0 else -1, s0, False,
                ("pas de temps nul ou negatif entre les deux fixes",)))
            continue

        t_us = precedent.t_us + int(round(alpha * dt_us))
        abscisse = s0 + alpha * (s1 - s0)
        if abs(abscisse) > demi_largeur:
            # Le plan de la ligne est traverse hors de son emprise declaree :
            # ce n'est pas un franchissement. C'est precisement ce que la
            # largeur declaree sert a decider.
            continue

        sens = 1 if d1 > d0 else -1
        if sens_attendu is not None and sens != sens_attendu:
            continue

        if dernier_t is not None and (t_us - dernier_t) < temps_mort_s * 1e6:
            continue

        lat = precedent.lat_udeg + alpha * (suivant.lat_udeg - precedent.lat_udeg)
        lon = precedent.lon_udeg + alpha * (suivant.lon_udeg - precedent.lon_udeg)
        v0, v1 = precedent.vitesse_sol_ms, suivant.vitesse_sol_ms
        vitesse = v0 + alpha * (v1 - v0)
        prec_cm = max(precedent.prec_horiz_cm, suivant.prec_horiz_cm)

        motifs = list(precedent.motifs_disqualification)
        motifs += [m for m in suivant.motifs_disqualification if m not in motifs]
        if vitesse < VITESSE_MIN_DATATION_MS:
            motifs.append(
                f"vitesse {vitesse:.1f} m/s sous le minimum de "
                f"{VITESSE_MIN_DATATION_MS} m/s : franchissement non datable")

        resultats.append(Franchissement(
            ligne=ligne.nom, t_us=t_us,
            incertitude_ms=_incertitude_datation_ms(prec_cm, vitesse),
            lat_udeg=int(round(lat)), lon_udeg=int(round(lon)),
            vitesse_ms=vitesse, sens=sens, abscisse_m=abscisse,
            valide=not motifs, motifs=tuple(motifs)))
        dernier_t = t_us

    return resultats


def sens_attendu_axe(terrain: Terrain, ligne: Ligne) -> int | None:
    """Sens de franchissement attendu, deduit de la GEOMETRIE declaree.

    Ligne droite : le vehicule va du depart vers l'arrivee ; le sens attendu
    est celui de la projection du vecteur depart->arrivee sur la normale de la
    ligne consideree.
    Circuit : deduit de la tangente de la trajectoire de reference au
    voisinage de la ligne. Sans trajectoire de reference, on ne devine pas —
    on rend None, et l'appelant sait alors que les deux sens sont acceptes.
    """
    proj = terrain.projection
    _, n = ligne.base_locale()

    if not terrain.est_circuit:
        p_dep = proj.vers_plan(terrain.ligne_depart.lat_udeg,
                               terrain.ligne_depart.lon_udeg)
        p_arr = proj.vers_plan(terrain.ligne_arrivee.lat_udeg,
                               terrain.ligne_arrivee.lon_udeg)
        axe = (p_arr[0] - p_dep[0], p_arr[1] - p_dep[1])
        produit = axe[0] * n[0] + axe[1] * n[1]
        if abs(produit) < 1e-6:
            return None
        return 1 if produit > 0 else -1

    if terrain.circuit is None or len(terrain.circuit.reference) < 3:
        return None

    points = [proj.vers_plan(p.lat_udeg, p.lon_udeg)
              for p in terrain.circuit.reference]
    centre = proj.vers_plan(ligne.lat_udeg, ligne.lon_udeg)
    i_min = min(range(len(points)),
                key=lambda i: math.hypot(points[i][0] - centre[0],
                                         points[i][1] - centre[1]))
    avant = points[(i_min - 1) % len(points)]
    apres = points[(i_min + 1) % len(points)]
    tangente = (apres[0] - avant[0], apres[1] - avant[1])
    produit = tangente[0] * n[0] + tangente[1] * n[1]
    if abs(produit) < 1e-6:
        return None
    return 1 if produit > 0 else -1


# ===========================================================================
#  5. Decoupage en tours / secteurs / runs — EF-608, EF-903
# ===========================================================================

@dataclass(frozen=True)
class TempsSecteur:
    """Temps d'un secteur, avec sa validite propre (EF-613)."""
    index: int
    nom: str
    t_debut_us: int
    t_fin_us: int
    duree_s: float
    incertitude_ms: float
    valide: bool
    motifs: tuple[str, ...] = ()


@dataclass(frozen=True)
class Segment:
    """Un tour (circuit) ou un run (ligne droite).

    `duree_s` n'est publiable qu'accompagnee de `incertitude_ms`. `valide`
    resume : il est faux des qu'une borne est douteuse, et `motifs` dit
    pourquoi. Un segment invalide n'est PAS supprime — il est montre, sans
    quoi le comptage des tours ne correspondrait plus a ce qui s'est passe.
    """
    index: int
    t_debut_us: int
    t_fin_us: int
    duree_s: float
    incertitude_ms: float
    valide: bool
    motifs: tuple[str, ...] = ()
    secteurs: tuple[TempsSecteur, ...] = ()


@dataclass
class Decoupage:
    """Resultat du decoupage d'un log par la geometrie du terrain.

    `mode` vaut « tour_a_tour » (circuit) ou « run_a_run » (ligne droite).
    `motif_absence_reference` est renseigne quand aucun tour de reference
    n'existe : sur une ligne droite, il n'y en a PAS, et la comparaison se
    fait run a run (CDC §2.9.3). Ce n'est pas une limitation temporaire.
    """
    terrain: str
    mode: str
    segments: tuple[Segment, ...]
    franchissements: tuple[Franchissement, ...]
    anomalies: list[Anomalie] = field(default_factory=list)
    motif_absence_reference: str | None = None

    @property
    def segments_valides(self) -> tuple[Segment, ...]:
        return tuple(s for s in self.segments if s.valide)

    @property
    def reference(self) -> Segment | None:
        """Segment de reference : le plus rapide parmi les VALIDES.

        Rend None sur une ligne droite (pas de tour de reference) comme sur un
        log ou aucun segment n'est exploitable — dans les deux cas
        `motif_absence_reference` dit lequel.
        """
        if self.mode != "tour_a_tour":
            return None
        valides = self.segments_valides
        return min(valides, key=lambda s: s.duree_s) if valides else None


MODE_TOUR = "tour_a_tour"
MODE_RUN = "run_a_run"


def _duree(t0: int, t1: int, u0: float, u1: float) -> tuple[float, float]:
    """Duree en secondes et incertitude en ms, cumulee sur les deux bornes.

    Les deux erreurs de datation sont independantes (deux paires de fixes
    distinctes) : elles se composent quadratiquement. A 97 m/s :
    sqrt(2) x 15,4 = 21,8 ms, soit 2,1 m de piste.
    """
    duree = (t1 - t0) / 1e6
    if math.isinf(u0) or math.isinf(u1):
        return duree, math.inf
    return duree, math.hypot(u0, u1)


def _segment(index: int, debut: Franchissement, fin: Franchissement,
             secteurs: tuple[TempsSecteur, ...] = ()) -> Segment:
    duree, incertitude = _duree(debut.t_us, fin.t_us,
                                debut.incertitude_ms, fin.incertitude_ms)
    motifs: list[str] = []
    for borne, etiquette in ((debut, "debut"), (fin, "fin")):
        motifs += [f"{etiquette} : {m}" for m in borne.motifs]
    if duree <= 0.0:
        motifs.append("duree nulle ou negative : bornes incoherentes")
    motifs += [f"secteur {s.index} : {m}" for s in secteurs
               if not s.valide for m in s.motifs]
    return Segment(index, debut.t_us, fin.t_us, duree, incertitude,
                   not motifs, tuple(motifs), secteurs)


def decouper(terrain: Terrain, fixes: list[FixeGnss], *,
             temps_mort_s: float = TEMPS_MORT_LIGNE_S,
             filtrer_sens: bool = True) -> Decoupage:
    """Decoupe un log en tours + secteurs (circuit) ou en runs (ligne droite).

    Le decoupage repose UNIQUEMENT sur les franchissements des lignes
    declarees (EF-906/EF-608). Aucun seuil de distance, aucune heuristique.

    ⚠️ Ligne droite : il n'existe pas de tour de reference. Les segments sont
    des RUNS, compares run a run (CDC §2.9.3). `decoupage.reference` rend None
    et `motif_absence_reference` l'explique — ce n'est pas une absence de
    donnee, c'est une propriete du terrain.
    """
    proj = terrain.projection
    anomalies: list[Anomalie] = []

    if len(fixes) < 2:
        anomalies.append(Anomalie(
            "trace_trop_courte",
            f"{len(fixes)} fixe(s) GNSS : aucun franchissement calculable"))
        return Decoupage(terrain.nom,
                         MODE_TOUR if terrain.est_circuit else MODE_RUN,
                         (), (), anomalies,
                         "trace insuffisante pour construire une reference")

    def franchir(ligne: Ligne) -> list[Franchissement]:
        attendu = sens_attendu_axe(terrain, ligne) if filtrer_sens else None
        if filtrer_sens and attendu is None:
            anomalies.append(Anomalie(
                "sens_indetermine",
                f"ligne « {ligne.nom} » : sens de franchissement attendu "
                "indeterminable (pas de trajectoire de reference). Les deux "
                "sens sont acceptes — un retour au paddock peut compter.",
                Gravite.INFO))
        return detecter_franchissements(ligne, fixes, proj,
                                        sens_attendu=attendu,
                                        temps_mort_s=temps_mort_s)

    if terrain.est_circuit:
        return _decouper_circuit(terrain, fixes, franchir, anomalies,
                                 temps_mort_s)
    return _decouper_ligne_droite(terrain, franchir, anomalies)


def _decouper_ligne_droite(terrain: Terrain, franchir, anomalies,
                           ) -> Decoupage:
    """Un run = un franchissement du depart suivi du prochain de l'arrivee."""
    departs = franchir(terrain.ligne_depart)
    arrivees = franchir(terrain.ligne_arrivee)
    tous = tuple(sorted(departs + arrivees, key=lambda f: f.t_us))

    segments: list[Segment] = []
    index = 0
    arrivees_restantes = list(arrivees)
    for depart in departs:
        suivantes = [a for a in arrivees_restantes if a.t_us > depart.t_us]
        if not suivantes:
            anomalies.append(Anomalie(
                "run_inacheve",
                f"franchissement du depart a t = {depart.t_us / 1e6:.3f} s "
                "sans franchissement d'arrivee ensuite : run non clos, non "
                "comptabilise"))
            continue
        arrivee = suivantes[0]
        arrivees_restantes = [a for a in arrivees_restantes
                              if a.t_us > arrivee.t_us]
        index += 1
        segments.append(_segment(index, depart, arrivee))

    if not segments:
        anomalies.append(Anomalie(
            "aucun_run",
            "aucun couple depart/arrivee complet : verifier la position, le "
            "cap et la largeur des lignes declarees"))

    return Decoupage(
        terrain=terrain.nom, mode=MODE_RUN, segments=tuple(segments),
        franchissements=tous, anomalies=anomalies,
        motif_absence_reference=(
            "terrain de type ligne_droite : il n'existe PAS de tour de "
            "reference. La comparaison se fait RUN A RUN (CDC §2.9.3)."),
    )


def _decouper_circuit(terrain: Terrain, fixes, franchir, anomalies,
                      temps_mort_s: float) -> Decoupage:
    """Un tour = deux franchissements consecutifs de la ligne de depart."""
    assert terrain.circuit is not None
    proj = terrain.projection
    passages = franchir(terrain.ligne_depart)
    tous = list(passages)

    bornes_secteurs = terrain.circuit.secteurs
    franchissements_secteurs: list[list[Franchissement]] = []
    for borne in bornes_secteurs:
        f = detecter_franchissements(
            borne, fixes, proj,
            sens_attendu=sens_attendu_axe(terrain, borne),
            temps_mort_s=temps_mort_s)
        franchissements_secteurs.append(f)
        tous.extend(f)
    tous.sort(key=lambda f: f.t_us)

    if len(passages) < 2:
        anomalies.append(Anomalie(
            "aucun_tour",
            f"{len(passages)} franchissement(s) de la ligne de depart : "
            "aucun tour complet"))

    segments: list[Segment] = []
    for index, (debut, fin) in enumerate(zip(passages, passages[1:]), start=1):
        secteurs = _temps_secteurs(bornes_secteurs, franchissements_secteurs,
                                   debut, fin)
        segments.append(_segment(index, debut, fin, secteurs))

    return Decoupage(
        terrain=terrain.nom, mode=MODE_TOUR, segments=tuple(segments),
        franchissements=tuple(tous), anomalies=anomalies,
        motif_absence_reference=(
            None if any(s.valide for s in segments)
            else "aucun tour valide : pas de reference possible"),
    )


def _temps_secteurs(bornes: tuple[Ligne, ...],
                    franchissements: list[list[Franchissement]],
                    debut: Franchissement,
                    fin: Franchissement) -> tuple[TempsSecteur, ...]:
    """Decoupe un tour en secteurs a partir des bornes intermediaires.

    N bornes intermediaires font N+1 secteurs, la ligne de depart fermant le
    tour. Une borne non franchie dans la fenetre du tour rend le secteur
    INVALIDE : on ne fabrique pas un temps a partir d'une borne manquante
    (ENF-306), et un secteur absent doit se voir.
    """
    if not bornes:
        return ()

    instants: list[Franchissement | None] = []
    for candidats in franchissements:
        dans_le_tour = [f for f in candidats
                        if debut.t_us < f.t_us < fin.t_us]
        instants.append(dans_le_tour[0] if dans_le_tour else None)

    resultat: list[TempsSecteur] = []
    borne_precedente: Franchissement = debut
    for i, (ligne, instant) in enumerate(zip(bornes, instants), start=1):
        if instant is None:
            resultat.append(TempsSecteur(
                i, ligne.nom, borne_precedente.t_us, 0, 0.0, math.inf, False,
                (f"borne « {ligne.nom} » non franchie dans ce tour",)))
            continue
        duree, incertitude = _duree(borne_precedente.t_us, instant.t_us,
                                    borne_precedente.incertitude_ms,
                                    instant.incertitude_ms)
        motifs = tuple(f"borne : {m}" for m in instant.motifs)
        resultat.append(TempsSecteur(
            i, ligne.nom, borne_precedente.t_us, instant.t_us, duree,
            incertitude, not motifs and duree > 0.0, motifs))
        borne_precedente = instant

    duree, incertitude = _duree(borne_precedente.t_us, fin.t_us,
                                borne_precedente.incertitude_ms,
                                fin.incertitude_ms)
    resultat.append(TempsSecteur(
        len(bornes) + 1, "arrivee_tour", borne_precedente.t_us, fin.t_us,
        duree, incertitude, duree > 0.0,
        () if duree > 0.0 else ("duree de secteur nulle ou negative",)))
    return tuple(resultat)


def deltas_par_secteur(segment: Segment,
                       reference: Segment) -> list[float | None]:
    """EF-804b — ecart de temps par secteur face a un segment de reference.

    Rend None pour tout secteur dont l'un des deux cotes est invalide : un
    delta calcule sur un temps refuse serait un chiffre plausible et faux,
    exactement ce que le CDC interdit. AUCUN conseil n'accompagne ce resultat
    (EF-804 est coupee) : on dit ou le temps est perdu, jamais pourquoi.
    """
    if len(segment.secteurs) != len(reference.secteurs):
        return [None] * len(segment.secteurs)
    return [
        (s.duree_s - r.duree_s) if (s.valide and r.valide) else None
        for s, r in zip(segment.secteurs, reference.secteurs)
    ]


# ===========================================================================
#  6. Geofence — EF-908
# ===========================================================================

@dataclass(frozen=True)
class SortieCouloir:
    """Une excursion hors du couloir declare.

    `certaine` distingue une sortie reelle d'un bruit de position : l'ecart
    doit depasser la frontiere de plus de 3 sigma GNSS. Une sortie NON
    certaine est journalisee sans lever d'alerte — une alerte qui crie faux
    une fois est ignoree pour toujours, et EF-908 perdrait tout son interet.
    """
    t_debut_us: int
    t_fin_us: int
    ecart_max_cm: float
    marge_cm: float
    lat_udeg: int
    lon_udeg: int
    certaine: bool
    niveau: str | None

    @property
    def duree_s(self) -> float:
        return (self.t_fin_us - self.t_debut_us) / 1e6


@dataclass
class RapportCouloir:
    """Resultat de la surveillance du couloir.

    `evaluable` est faux quand la geometrie ne permet pas de conclure — un
    circuit sans trajectoire de reference, par exemple. On ne rend alors PAS
    une liste vide de sorties : « aucune sortie » et « je ne sais pas » sont
    deux reponses differentes (ENF-306).
    """
    evaluable: bool
    motif: str | None
    sorties: tuple[SortieCouloir, ...] = ()
    fixes_hors_zone: int = 0
    anomalies: list[Anomalie] = field(default_factory=list)

    @property
    def alertes(self) -> tuple[SortieCouloir, ...]:
        return tuple(s for s in self.sorties if s.niveau is not None)


def _axe_du_couloir(terrain: Terrain) -> list[tuple[float, float]] | None:
    """Polyligne servant d'axe au couloir, dans le plan local.

    Ligne droite : le segment depart -> arrivee. Circuit : la trajectoire de
    reference declaree ; sans elle, il n'y a pas d'axe, donc pas de geofence.
    """
    proj = terrain.projection
    if not terrain.est_circuit:
        return [proj.vers_plan(terrain.ligne_depart.lat_udeg,
                               terrain.ligne_depart.lon_udeg),
                proj.vers_plan(terrain.ligne_arrivee.lat_udeg,
                               terrain.ligne_arrivee.lon_udeg)]
    if terrain.circuit is None or len(terrain.circuit.reference) < 2:
        return None
    points = [proj.vers_plan(p.lat_udeg, p.lon_udeg)
              for p in terrain.circuit.reference]
    if points[0] != points[-1]:
        points.append(points[0])       # on ferme la boucle
    return points


def surveiller_couloir(terrain: Terrain, fixes: list[FixeGnss], *,
                       facteur_confiance: float = FACTEUR_CONFIANCE,
                       hysteresis_cm: int = HYSTERESIS_COULOIR_CM,
                       ) -> RapportCouloir:
    """EF-908 — detecte les sorties du couloir declare et les journalise.

    Chaque excursion produit UN evenement (pas un par fixe), avec son ecart
    maximal et sa position. Le niveau CAUTION n'est leve que si l'ecart
    depasse la frontiere de plus de `facteur_confiance` x la precision
    horizontale annoncee par le recepteur au moment du fait : c'est la
    condition qui empeche l'alerte de crier faux, et le gabarit de terrain
    l'exige explicitement.

    ⚠️ Sur une ligne droite, seule la zone comprise entre les deux lignes est
    evaluee. Avant le depart et apres l'arrivee, le vehicule est legitimement
    hors axe (retour au paddock) : y lever une alerte serait un faux positif
    garanti. Ces fixes sont comptes dans `fixes_hors_zone`.
    """
    axe = _axe_du_couloir(terrain)
    if axe is None:
        return RapportCouloir(
            False,
            "circuit sans trajectoire de reference : le couloir n'a pas d'axe, "
            "la geofence EF-908 ne peut pas etre evaluee")
    if not fixes:
        return RapportCouloir(False, "aucun fixe GNSS a evaluer")

    proj = terrain.projection
    demi_largeur_cm = terrain.couloir.demi_largeur_cm
    anomalies: list[Anomalie] = []
    if demi_largeur_cm < facteur_confiance * SIGMA_GNSS_HORIZ_CM:
        anomalies.append(Anomalie(
            "couloir_trop_etroit",
            f"couloir de {demi_largeur_cm} cm de demi-largeur : sous "
            f"{facteur_confiance:g} sigma GNSS, aucune sortie ne pourra etre "
            "declaree certaine, donc aucune alerte ne sera levee"))

    ferme = terrain.est_circuit
    sorties: list[SortieCouloir] = []
    hors_zone = 0
    en_cours: dict | None = None

    for fixe in fixes:
        if not fixe.utilisable:
            # Un fixe disqualifie ne peut ni ouvrir ni fermer une excursion :
            # on ne va pas alerter sur une position qu'on refuse par ailleurs.
            continue
        p = proj.vers_plan(fixe.lat_udeg, fixe.lon_udeg)
        distance_m, dans_zone = _distance_a_axe(p, axe, ferme)
        if not dans_zone:
            hors_zone += 1
            continue
        ecart_cm = distance_m * 100.0

        if en_cours is None:
            if ecart_cm > demi_largeur_cm:
                en_cours = {"t_debut": fixe.t_us, "t_fin": fixe.t_us,
                            "ecart_max": ecart_cm, "prec": fixe.prec_horiz_cm,
                            "lat": fixe.lat_udeg, "lon": fixe.lon_udeg}
        else:
            if ecart_cm > demi_largeur_cm - hysteresis_cm:
                en_cours["t_fin"] = fixe.t_us
                if ecart_cm > en_cours["ecart_max"]:
                    en_cours.update(ecart_max=ecart_cm, lat=fixe.lat_udeg,
                                    lon=fixe.lon_udeg,
                                    prec=fixe.prec_horiz_cm)
            else:
                sorties.append(_clore_sortie(en_cours, demi_largeur_cm,
                                             facteur_confiance,
                                             terrain.couloir.alerte_sortie))
                en_cours = None

    if en_cours is not None:
        sorties.append(_clore_sortie(en_cours, demi_largeur_cm,
                                     facteur_confiance,
                                     terrain.couloir.alerte_sortie))

    return RapportCouloir(True, None, tuple(sorties), hors_zone, anomalies)


def _clore_sortie(etat: dict, demi_largeur_cm: int, facteur: float,
                  alerte_active: bool) -> SortieCouloir:
    marge = etat["ecart_max"] - demi_largeur_cm
    certaine = marge > facteur * max(etat["prec"], 1)
    return SortieCouloir(
        t_debut_us=etat["t_debut"], t_fin_us=etat["t_fin"],
        ecart_max_cm=etat["ecart_max"], marge_cm=marge,
        lat_udeg=etat["lat"], lon_udeg=etat["lon"], certaine=certaine,
        niveau=NIVEAU_CAUTION if (certaine and alerte_active) else None)


def _distance_a_axe(p: tuple[float, float], axe: list[tuple[float, float]],
                    ferme: bool) -> tuple[float, bool]:
    """Distance a la polyligne, et appartenance a la zone evaluable.

    Sur une polyligne ouverte (ligne droite), un point dont le projete tombe
    au-dela d'une extremite est HORS ZONE : on ne le juge pas.
    """
    meilleure = math.inf
    dans_zone = False
    for a, b in zip(axe, axe[1:]):
        distance, abscisse = _distance_point_segment(p, a, b)
        if distance < meilleure:
            meilleure = distance
            dans_zone = ferme or 0.0 <= abscisse <= 1.0
    return meilleure, dans_zone


# ===========================================================================
#  7. Creation de terrain a partir d'un log de reconnaissance — EF-907
# ===========================================================================

@dataclass
class Proposition:
    """Proposition de terrain issue d'une trace de reconnaissance.

    ⚠️ C'est une PROPOSITION, pas un terrain. Elle sort d'une trajectoire
    reelle, donc d'une heuristique — ce qui est interdit a l'ANALYSE (EF-906)
    mais legitime a la CREATION, parce qu'un humain relit, ajuste et
    enregistre avant qu'un seul run ne soit analyse.
    """
    texte_cfg: str
    secteurs_csv: str | None
    reference_csv: str | None
    commentaires: list[str] = field(default_factory=list)



def _indice_apres_distance(points: list[tuple[float, float]], distance_m: float,
                           *, depuis_fin: bool) -> int:
    """Indice du premier point situe a plus de `distance_m` d'une extremite.

    Sert a rentrer les lignes proposees a l'interieur de la trace (EF-907) :
    une ligne posee sur le premier echantillon n'est jamais franchie.
    """
    n = len(points)
    if n < 2:
        return 0
    ordre = range(n - 1, -1, -1) if depuis_fin else range(n)
    origine = points[-1] if depuis_fin else points[0]
    for i in ordre:
        if math.hypot(points[i][0] - origine[0],
                      points[i][1] - origine[1]) >= distance_m:
            return i
    return (0 if depuis_fin else n - 1)

def proposer_terrain(fixes: list[FixeGnss], nom: str, *,
                     type_terrain: str | None = None,
                     nb_secteurs: int = 0,
                     marge_couloir_m: float = MARGE_COULOIR_PROPOSEE_M,
                     seuil_bouclage_m: float = SEUIL_BOUCLAGE_M,
                     ) -> Proposition:
    """EF-907 — propose lignes, couloir et secteurs a partir d'un log.

    On roule une fois, le PC propose, l'operateur ajuste et enregistre.

    Ce que la fonction decide, et pourquoi :
      - le TYPE, si l'appelant ne l'impose pas : la trace boucle (depart et
        arrivee a moins de `seuil_bouclage_m`, soit 20 sigma GNSS, pour un
        parcours au moins dix fois plus long) -> circuit, sinon ligne droite ;
      - la ligne de DEPART au premier fixe utilisable, l'ARRIVEE au dernier,
        chacune perpendiculaire au cap local (cap de la ligne = cap du
        vehicule + 90 degres) ;
      - la LARGEUR des lignes : de quoi couvrir tout le couloir propose, avec
        un plancher a 2 x 3 sigma GNSS ;
      - le COULOIR : ecart lateral maximal observe + marge, avec un plancher
        a 3 sigma GNSS ;
      - les SECTEURS, sur un circuit uniquement : `nb_secteurs` bornes
        equireparties en DISTANCE PARCOURUE le long de la trace.

    Les fixes disqualifies sont ecartes et comptes dans les commentaires. Si
    aucun ne survit, `TerrainInvalide` est levee : proposer une geometrie a
    partir de positions refusees serait le pire des services.
    """
    utilisables = [f for f in fixes if f.utilisable]
    commentaires = [
        f"{len(utilisables)} fixes utilisables sur {len(fixes)} "
        f"({len(fixes) - len(utilisables)} ecartes : fix insuffisant, "
        "drapeau de qualite ou precision degradee)"]
    if len(utilisables) < 4:
        raise TerrainInvalide(
            f"trace de reconnaissance inexploitable : {len(utilisables)} fixe(s) "
            "utilisable(s), il en faut au moins 4")

    proj = Projection(utilisables[0].lat_udeg, utilisables[0].lon_udeg)
    points = [proj.vers_plan(f.lat_udeg, f.lon_udeg) for f in utilisables]

    longueur = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                   for a, b in zip(points, points[1:]))
    bouclage = math.hypot(points[-1][0] - points[0][0],
                          points[-1][1] - points[0][1])

    if type_terrain is None:
        type_terrain = ("circuit"
                        if (bouclage < seuil_bouclage_m
                            and longueur > 10 * seuil_bouclage_m)
                        else "ligne_droite")
        commentaires.append(
            f"type propose : {type_terrain} (parcours {longueur:.0f} m, "
            f"bouclage {bouclage:.0f} m)")
    if type_terrain not in TYPES_TERRAIN:
        raise TerrainInvalide(f"type de terrain inconnu : {type_terrain}")

    cap_depart = _cap_local(points, 0)
    cap_arrivee = _cap_local(points, len(points) - 1)
    # (recalcules plus bas une fois les indices d'insertion connus)

    # Ecart lateral a l'axe depart -> arrivee (ligne droite) ou a la trace
    # elle-meme (circuit : une seule reconnaissance ne donne aucune dispersion,
    # l'ecart est nul par construction et seule la marge s'applique).
    if type_terrain == "ligne_droite":
        ecart_max_m = max(
            _distance_point_segment(p, points[0], points[-1])[0]
            for p in points)
        commentaires.append(
            f"ecart lateral maximal observe a l'axe : {ecart_max_m:.1f} m")
    else:
        ecart_max_m = 0.0
        commentaires.append(
            "circuit : la trajectoire de reference EST la trace de "
            "reconnaissance, aucune dispersion n'est mesurable sur un seul "
            "passage — le couloir ne vient que de la marge demandee")

    demi_largeur_cm = max(DEMI_LARGEUR_COULOIR_MIN_CM,
                          int(round((ecart_max_m + marge_couloir_m) * 100)))
    largeur_ligne_cm = max(LARGEUR_LIGNE_MIN_CM, 2 * demi_largeur_cm)

    # ⚠️ Les lignes ne sont PAS placees sur le premier et le dernier fixe.
    #
    # Un vehicule pose exactement SUR la ligne au premier echantillon ne la
    # franchit jamais : le sens du franchissement est indetermine, et le
    # decoupage ne trouve aucun couple depart/arrivee complet. Le terrain
    # propose serait alors incapable de redecouper la trace dont il est issu —
    # ce qui est le minimum qu'on attende de lui.
    #
    # On rentre donc chaque ligne d'une MARGE D'INSERTION a l'interieur de la
    # trace. La marge vaut 3 sigma GNSS (4,5 m) ou 1 % de la longueur du
    # parcours, la plus grande des deux : assez pour que le franchissement soit
    # net, assez peu pour ne pas amputer le parcours de facon sensible.
    marge_insertion_m = max(FACTEUR_CONFIANCE * SIGMA_GNSS_HORIZ_CM / 100.0,
                            0.01 * longueur)
    i_dep = _indice_apres_distance(points, marge_insertion_m, depuis_fin=False)
    i_arr = _indice_apres_distance(points, marge_insertion_m, depuis_fin=True)
    if i_arr <= i_dep:          # trace trop courte : on retombe sur les bouts
        i_dep, i_arr = 0, len(utilisables) - 1
    commentaires.append(
        f"lignes rentrees de {marge_insertion_m:.1f} m dans la trace "
        "(fixes " f"{i_dep} et {i_arr}) : une ligne posee sur le premier "
        "echantillon ne serait jamais franchie")

    lat_dep, lon_dep = utilisables[i_dep].lat_udeg, utilisables[i_dep].lon_udeg
    lat_arr, lon_arr = utilisables[i_arr].lat_udeg, utilisables[i_arr].lon_udeg

    secteurs_csv: str | None = None
    reference_csv: str | None = None
    sens = "horaire"

    if type_terrain == "circuit":
        sens = _sens_rotation(points)
        commentaires.append(f"sens de rotation deduit de la trace : {sens}")
        reference_csv = _ecrire_reference_csv(utilisables)
        if nb_secteurs > 1:
            bornes = _bornes_secteurs(utilisables, points, nb_secteurs,
                                      largeur_ligne_cm)
            secteurs_csv = _ecrire_secteurs_csv(bornes)
            commentaires.append(
                f"{len(bornes)} bornes intermediaires proposees, "
                f"equireparties en distance parcourue ({longueur:.0f} m)")
        # Sur un circuit, l'arrivee EST la ligne de depart.
        lat_arr, lon_arr, cap_arrivee = lat_dep, lon_dep, cap_depart

    fichier_secteurs = f"secteurs-{nom}.csv" if secteurs_csv else None
    fichier_reference = f"reference-{nom}.csv" if reference_csv else None

    texte = _rendre_cfg(
        nom=nom, type_terrain=type_terrain,
        depart=(lat_dep, lon_dep, cap_depart, largeur_ligne_cm),
        arrivee=(lat_arr, lon_arr, cap_arrivee, largeur_ligne_cm),
        altitude_ref_mm=utilisables[0].alt_mm,
        demi_largeur_cm=demi_largeur_cm, sens=sens,
        nb_secteurs=(nb_secteurs if type_terrain == "circuit" else 0),
        fichier_secteurs=fichier_secteurs, fichier_reference=fichier_reference,
    )
    return Proposition(signer_cfg(texte), secteurs_csv, reference_csv,
                       commentaires)


def _cap_local(points: list[tuple[float, float]], index: int,
               fenetre: int = 3) -> int:
    """Cap de la LIGNE a proposer en un point : cap du vehicule + 90 degres.

    Le cap du vehicule est pris sur une fenetre de quelques points pour ne pas
    dependre du bruit d'un seul fixe (1,5 m de bruit sur 10 m de deplacement
    fait 8,5 degres d'erreur ; sur 30 m il n'en fait plus que 2,9).
    Rend un cap en millidegres dans [0, 360000[.
    """
    debut = max(0, index - fenetre)
    fin = min(len(points) - 1, index + fenetre)
    if fin == debut:
        fin = min(len(points) - 1, debut + 1)
    dn = points[fin][0] - points[debut][0]
    de = points[fin][1] - points[debut][1]
    cap_vehicule = math.degrees(math.atan2(de, dn))
    return int(round(((cap_vehicule + 90.0) % 360.0) * 1000))


def _sens_rotation(points: list[tuple[float, float]]) -> str:
    """Sens de parcours d'une boucle, par l'aire signee (formule du lacet).

    En repere (x = est, y = nord), une aire signee positive correspond a un
    parcours antihoraire vu du dessus, nord en haut.
    """
    aire = 0.0
    for a, b in zip(points, points[1:] + points[:1]):
        aire += a[1] * b[0] - b[1] * a[0]     # x = est, y = nord
    return "antihoraire" if aire > 0 else "horaire"


def _bornes_secteurs(fixes: list[FixeGnss], points: list[tuple[float, float]],
                     nb_secteurs: int, largeur_cm: int) -> list[Ligne]:
    """Bornes intermediaires equireparties en distance parcourue.

    N secteurs demandent N-1 bornes : la ligne de depart ferme le tour.
    """
    cumul = [0.0]
    for a, b in zip(points, points[1:]):
        cumul.append(cumul[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
    total = cumul[-1]
    bornes: list[Ligne] = []
    for k in range(1, nb_secteurs):
        cible = total * k / nb_secteurs
        index = min(range(len(cumul)), key=lambda i: abs(cumul[i] - cible))
        bornes.append(Ligne(f"S{k}", fixes[index].lat_udeg,
                            fixes[index].lon_udeg,
                            _cap_local(points, index), largeur_cm))
    return bornes


def _ecrire_secteurs_csv(bornes: list[Ligne]) -> str:
    lignes = ["# AI_RC — bornes de secteurs (EF-903), proposees par EF-907",
              "# N secteurs = N-1 bornes : la ligne de depart ferme le tour.",
              ",".join(COLONNES_SECTEURS)]
    lignes += [f"{b.nom},{b.lat_udeg},{b.lon_udeg},{b.cap_mdeg},{b.largeur_cm}"
               for b in bornes]
    return "\n".join(lignes) + "\n"


def _ecrire_reference_csv(fixes: list[FixeGnss]) -> str:
    lignes = ["# AI_RC — trajectoire de reference (EF-903), issue du log de "
              "reconnaissance",
              "latitude_udeg,longitude_udeg,altitude_mm"]
    lignes += [f"{f.lat_udeg},{f.lon_udeg},{f.alt_mm}" for f in fixes]
    return "\n".join(lignes) + "\n"


def _rendre_cfg(*, nom: str, type_terrain: str,
                depart: tuple[int, int, int, int],
                arrivee: tuple[int, int, int, int],
                altitude_ref_mm: int, demi_largeur_cm: int, sens: str,
                nb_secteurs: int, fichier_secteurs: str | None,
                fichier_reference: str | None) -> str:
    """Rend le texte d'un `.cfg`, gabarit et reserve honnete compris."""
    bloc_circuit = ""
    if type_terrain == "circuit":
        bloc_circuit = (
            "\n[circuit]\n"
            f"sens_rotation   = {sens}\n"
            f"nb_secteurs     = {nb_secteurs}\n")
        if fichier_secteurs:
            bloc_circuit += f"secteurs        = {fichier_secteurs}\n"
        if fichier_reference:
            bloc_circuit += f"reference       = {fichier_reference}\n"

    return f"""\
# ============================================================================
#  AI_RC — terrain « {nom} »
#  PROPOSITION generee depuis un log de reconnaissance (CDC EF-907).
#  A RELIRE ET A AJUSTER avant usage : les lignes sont placees au debut et a
#  la fin de la trace, pas la ou l'operateur les veut.
#
#  RESERVE HONNETE — CDC §2.9.3
#  La position GNSS reste precise a ~1,5 m : un franchissement est date a
#  ~15 ms pres a 97 m/s. Suffisant pour comparer des runs entre eux,
#  INSUFFISANT pour un chronometrage. Ne jamais presenter un temps issu de ce
#  systeme comme un chrono.
# ============================================================================

[identite]
nom     = {nom}
type    = {type_terrain}
version = 1
altitude_ref_mm = {altitude_ref_mm}

[ligne_depart]
latitude_udeg  = {depart[0]}
longitude_udeg = {depart[1]}
cap_mdeg       = {depart[2]}
largeur_cm     = {depart[3]}

[ligne_arrivee]
latitude_udeg  = {arrivee[0]}
longitude_udeg = {arrivee[1]}
cap_mdeg       = {arrivee[2]}
largeur_cm     = {arrivee[3]}

# Le couloir DOIT rester plus large que l'incertitude GNSS (~1,5 m), sinon
# l'alerte de sortie se declenche a tort (EF-908).
[couloir]
demi_largeur_cm = {demi_largeur_cm}
alerte_sortie   = 1
{bloc_circuit}
[integrite]
crc32 = 0
"""


def ecrire_proposition(proposition: Proposition, repertoire: str | Path,
                       nom: str) -> list[Path]:
    """Ecrit la proposition sur disque et rend la liste des fichiers ecrits.

    Refuse d'ecraser un fichier existant : un terrain deja ajuste a la main
    represente un travail qu'une regeneration ne doit pas detruire.
    """
    repertoire = Path(repertoire)
    repertoire.mkdir(parents=True, exist_ok=True)
    ecrits: list[Path] = []
    a_ecrire = [(repertoire / f"terrain-{nom}.cfg", proposition.texte_cfg)]
    if proposition.secteurs_csv:
        a_ecrire.append((repertoire / f"secteurs-{nom}.csv",
                         proposition.secteurs_csv))
    if proposition.reference_csv:
        a_ecrire.append((repertoire / f"reference-{nom}.csv",
                         proposition.reference_csv))
    for chemin, contenu in a_ecrire:
        if chemin.exists():
            raise FileExistsError(
                f"{chemin} existe deja : ecraser un terrain ajuste a la main "
                "est refuse. Renommer ou supprimer explicitement.")
    for chemin, contenu in a_ecrire:
        chemin.write_text(contenu, encoding="utf-8")
        ecrits.append(chemin)
    return ecrits


# ===========================================================================
#  Auto-verification
# ===========================================================================

def _fixe_essai(t_us: int, lat_udeg: int, lon_udeg: int, *,
                v_nord_ms: float = 0.0, v_est_ms: float = 0.0,
                prec_cm: int = 150, fix: int = 3,
                qualite: int = 0) -> FixeGnss:
    """Fabrique un fixe pour les essais. Reserve au bloc d'auto-verification."""
    return FixeGnss(t_us, lat_udeg, lon_udeg, 0, v_nord_ms, v_est_ms, 0.0,
                    prec_cm, 50, fix, 12, qualite)


def _cfg_essai(type_terrain: str = "ligne_droite", **remplacements) -> str:
    lat_arrivee = remplacements.get("lat_arrivee", 45_008_993)
    return f"""
[identite]
nom     = ESSAI
type    = {type_terrain}
version = 1
altitude_ref_mm = 200000

[ligne_depart]
latitude_udeg  = 45000000
longitude_udeg = 5000000
cap_mdeg       = 90000
largeur_cm     = 4000

[ligne_arrivee]
latitude_udeg  = {lat_arrivee}
longitude_udeg = 5000000
cap_mdeg       = 90000
largeur_cm     = 4000

[couloir]
demi_largeur_cm = 1500
alerte_sortie   = 1
"""


if __name__ == "__main__":
    # ---- format .cfg, CRC et signalements (ENF-307) -----------------------
    texte = signer_cfg(_cfg_essai())
    terrain = charger_terrain_essai = charger_texte(texte, lire_annexes=False)
    assert terrain.protege, "un cfg signe doit etre protege"
    assert terrain.crc_declare == terrain.crc_calcule
    assert terrain.altitude_ref_mm == 200_000

    # Une edition non resignee doit etre REFUSEE, pas absorbee.
    altere = texte.replace("largeur_cm     = 4000", "largeur_cm     = 4200", 1)
    try:
        charger_texte(altere, lire_annexes=False)
        raise AssertionError("un CRC faux doit lever TerrainCorrompu")
    except TerrainCorrompu:
        pass
    tolere = charger_texte(altere, tolerer_crc_faux=True, lire_annexes=False)
    assert any(a.code == "crc_faux" for a in tolere.anomalies)

    # crc32 = 0 : accepte, mais signale.
    non_protege = _cfg_essai() + "\n[integrite]\ncrc32 = 0\n"
    t_np = charger_texte(non_protege, lire_annexes=False)
    assert not t_np.protege and any(a.code == "crc_nul" for a in t_np.anomalies)

    # Une cle inconnue ne doit JAMAIS passer en silence.
    _, anomalies = analyser_cfg(_cfg_essai() + "\n[couloir]\nlargeurr = 12\n")
    assert any(a.code == "cle_inconnue" for a in anomalies), anomalies

    # ---- LE SCEAU EST UNE EMPREINTE DU FICHIER, PAS DES VALEURS -----------
    # ⚠️ Cette assertion affirmait l'inverse jusqu'au 1er septembre 2026 :
    # « le CRC ignore commentaires et mise en forme ». C'etait la convention de
    # `texte_canonique`, et la carte ne l'a jamais implementee. La carte scelle
    # TOUS les octets du fichier (`config.h:37-47`), donc un commentaire ajoute
    # CHANGE le sceau. C'est le contrat, et il est desormais teste dans le bon
    # sens — un banc qui affirme la convention perdante est pire qu'absent :
    # il certifie la divergence.
    avec_commentaire = texte.replace("[identite]",
                                     "# un commentaire ajoute\n[identite]")
    assert empreinte_cfg(texte) != empreinte_cfg(avec_commentaire), (
        "le sceau doit couvrir les commentaires — cf. config.h:37-47")
    assert empreinte_cfg(texte) != empreinte_cfg(altere)

    # Et un fichier resigne apres l'ajout du commentaire se recharge, lui.
    assert charger_texte(signer_cfg(avec_commentaire),
                         lire_annexes=False).protege

    # `texte_canonique` garde, elle, l'ancienne propriete — c'est ce qui en
    # fait encore un outil de comparaison AU SENS, mais elle ne scelle plus.
    assert texte_canonique(texte) == texte_canonique(avec_commentaire)
    assert texte_canonique(texte) != texte_canonique(altere)

    # ⚠️ LE BANC QUI MANQUAIT, ET DONT L'ABSENCE A COUTE LE PREMIER ARMEMENT :
    # verifier que l'empreinte PC est bien celle de la CARTE, en recalculant
    # la definition de `config.h` a la main plutot qu'en rappelant la fonction
    # qu'on teste. Deux implementations qui s'accordent, pas une qui se cite.
    def _sceau_a_la_lettre_de_config_h(t: str) -> int:
        octets = bytearray()
        sect = None
        for ligne in t.encode("utf-8").splitlines(keepends=True):
            nue = ligne.split(b"#", 1)[0].strip()
            if nue.startswith(b"[") and nue.endswith(b"]"):
                sect = nue[1:-1].strip()
                octets += ligne
                continue
            if (sect == b"integrite" and b"=" in nue
                    and nue.split(b"=", 1)[0].strip() == b"crc32"):
                continue
            octets += ligne
        return crc32(bytes(octets))

    for echantillon in (texte, signer_cfg(avec_commentaire)):
        assert empreinte_cfg(echantillon) == _sceau_a_la_lettre_de_config_h(
            echantillon), "l'empreinte PC a redivergé de celle de la carte"

    # ---- franchissement de ligne (EF-906) ---------------------------------
    # Ligne est-ouest a 45,000000 N ; vehicule plein nord a 100 m/s.
    # 1 udeg de latitude = 0,1111 m, donc 100 m/s = 900 udeg/s,
    # soit 90 udeg par pas de 100 ms. Depart a -450 udeg : la ligne est
    # franchie a t = 0,5 s.
    # ⚠️ La trajectoire DOIT etre coherente avec la vitesse GNSS declaree,
    # sinon le test mesure autre chose que ce qu'il croit mesurer.
    proj = terrain.projection
    v = 100.0
    fixes = [_fixe_essai(t_ms * 1000, 45_000_000 - 450 + 90 * t_ms // 100,
                         5_000_000, v_nord_ms=v)
             for t_ms in range(0, 1100, 100)]
    passages = detecter_franchissements(terrain.ligne_depart, fixes, proj)
    assert len(passages) == 1, passages
    passage = passages[0]
    assert passage.valide, passage.motifs
    # Le fixe a t = 500 ms est pile sur la ligne : datation attendue 500 ms.
    assert abs(passage.t_us - 500_000) < 20_000, passage
    # 1,5 m / 100 m/s = 15 ms.
    assert 14.0 < passage.incertitude_ms < 16.0, passage.incertitude_ms
    # Cap de ligne 90 deg -> normale au sud : un vehicule plein nord traverse
    # dans le sens -1.
    assert passage.sens == -1 and sens_attendu_axe(terrain,
                                                   terrain.ligne_depart) == -1

    # Hors de la largeur declaree : pas de franchissement (et pas d'invention).
    loin = [_fixe_essai(f.t_us, f.lat_udeg, f.lon_udeg + 10_000,
                        v_nord_ms=v) for f in fixes]
    assert detecter_franchissements(terrain.ligne_depart, loin, proj) == []

    # Fixe degrade : le franchissement existe, mais il est REFUSE (EF-613).
    degrades = [_fixe_essai(f.t_us, f.lat_udeg, f.lon_udeg, v_nord_ms=v,
                            qualite=protocole.Q_FIX_DEGRADE) for f in fixes]
    p_deg = detecter_franchissements(terrain.ligne_depart, degrades, proj)
    assert len(p_deg) == 1 and not p_deg[0].valide and p_deg[0].motifs

    # ---- decoupage run a run (CDC §2.9.3) ---------------------------------
    # 1000 m a 100 m/s : depart a t = 0,5 s, arrivee a t = 10,5 s.
    # 1 udeg de latitude = 0,111 m, donc 100 m/s = 900 udeg/s = 90 udeg par
    # pas de 100 ms. ⚠️ La trajectoire DOIT etre coherente avec la vitesse
    # GNSS declaree : sinon le test mesure autre chose que ce qu'il croit.
    trajet = [_fixe_essai(t_ms * 1000,
                          45_000_000 - 450 + 90 * t_ms // 100,
                          5_000_000, v_nord_ms=v)
              for t_ms in range(0, 11100, 100)]
    d = decouper(terrain, trajet)
    assert d.mode == MODE_RUN and len(d.segments) == 1, (d.mode, d.segments)
    run = d.segments[0]
    assert run.valide and abs(run.duree_s - 10.0) < 0.05, run
    # sqrt(2) x 15 ms = 21,2 ms.
    assert 20.0 < run.incertitude_ms < 23.0, run.incertitude_ms
    assert d.reference is None and "run a run" in d.motif_absence_reference.lower()

    # ---- geofence (EF-908) ------------------------------------------------
    # Couloir a 15 m de demi-largeur ; excursion a ~30 m a l'est.
    # 1 udeg de longitude a 45 deg N = 0,0787 m -> 30 m = 381 udeg.
    devie = []
    for f in trajet:
        decalage = 381 if 3_000_000 <= f.t_us <= 4_000_000 else 0
        devie.append(_fixe_essai(f.t_us, f.lat_udeg, f.lon_udeg + decalage,
                                 v_nord_ms=v))
    rapport = surveiller_couloir(terrain, devie)
    assert rapport.evaluable and len(rapport.sorties) == 1, rapport
    sortie = rapport.sorties[0]
    assert sortie.certaine and sortie.niveau == NIVEAU_CAUTION, sortie
    assert 2800 < sortie.ecart_max_cm < 3200, sortie.ecart_max_cm
    # Trajet centre : aucune sortie, et la zone reste evaluable.
    assert surveiller_couloir(terrain, trajet).sorties == ()

    # Circuit sans trajectoire de reference : « je ne sais pas », pas « rien ».
    cfg_circuit = signer_cfg(_cfg_essai("circuit")
                             + "\n[circuit]\nsens_rotation = horaire\n"
                               "nb_secteurs = 0\n")
    circuit = charger_texte(cfg_circuit, lire_annexes=False)
    r_circ = surveiller_couloir(circuit, trajet)
    assert not r_circ.evaluable and r_circ.motif and r_circ.sorties == ()

    # ---- proposition de terrain (EF-907) ----------------------------------
    proposition = proposer_terrain(trajet, "ESSAI_AUTO")
    propose = charger_texte(proposition.texte_cfg, lire_annexes=False)
    assert propose.type_terrain == "ligne_droite"
    assert propose.protege and propose.crc_declare == propose.crc_calcule
    assert propose.couloir.demi_largeur_cm >= DEMI_LARGEUR_COULOIR_MIN_CM
    # La trace fait 1000 m plein nord : la ligne proposee doit etre est-ouest.
    assert abs(propose.ligne_depart.cap_mdeg - 90_000) < 2_000, \
        propose.ligne_depart.cap_mdeg
    # Le terrain propose doit redecouper la trace d'origine a l'identique.
    d2 = decouper(propose, trajet)
    assert len(d2.segments) == 1 and d2.segments[0].valide, d2

    # ---- EX-08 : la source se lit dans l'en-tete --------------------------
    assert source_gnss_presente({"sources": 1 << SRC_GNSS})
    assert not source_gnss_presente({"sources": 0})
    assert not source_gnss_presente({})

    # ---- horodatage : rebouclage uint32 vs defaut temporel ----------------
    assert _derouler(PERIODE_HORODATAGE_US - 1000, 99_000, 0) \
        == (PERIODE_HORODATAGE_US + 99_000, PERIODE_HORODATAGE_US, False)
    assert _derouler(5_000_000, 1_000_000, 0)[2] is True

    print("terrain.py — auto-verification complete : OK")
    print(f"  incertitude de datation a {VITESSE_REFERENCE_MS:.1f} m/s : "
          f"{_incertitude_datation_ms(SIGMA_GNSS_HORIZ_CM, VITESSE_REFERENCE_MS):.1f} ms"
          " — comparaison de runs OUI, chronometrage NON")
