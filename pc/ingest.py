"""Ingestion du flux de la station sol — lecture, journalisation, distribution.

Ce module est le POINT D'ENTREE du temps reel cote PC. Il fait quatre choses,
dans cet ordre, et rien d'autre :

  1. il lit des octets d'une source (port serie, pty, fichier rejoue) ;
  2. il ECRIT CES OCTETS TELS QUELS dans `sol.bin`, avant tout traitement ;
  3. il les decode avec `protocole.Analyseur` — donc avec le meme code C que
     celui qui a encode a bord (CDC EX-02) ;
  4. il pose les trames decodees dans une file bornee vers le dashboard, et
     tient a jour la qualite du lien.

⚠️ AUCUN decodage n'est reimplemente ici. Ce module n'interprete jamais un
   octet de charge utile : il appelle `protocole` et manipule les
   dictionnaires que celui-ci rend. La seule exception documentee est la trame
   `T_LIEN`, dont la charge n'est PAS serialisee par `firmware/commun/` — voir
   §« Trame LIEN » plus bas : elle n'est PAS devinee, elle est refusee.

⚠️ POURQUOI `sol.bin` EST ECRIT AVANT TOUT (CDC `exploitation.md` §4) :
   « On ne remplace jamais les deux flux bruts par la fusion. Le log vehicule
     est complet mais s'arrete si la carte casse ; le flux sol est lacunaire
     mais survit a tout. En cas d'accident, c'est le flux sol qui raconte les
     dernieres millisecondes. »
   Toute erreur de decodage, toute exception, tout bug de ce fichier doit
   arriver APRES que les octets soient sur le disque.

DEUX HORODATAGES, JAMAIS UN SEUL
--------------------------------
Chaque trame recue porte :
  * `t_vehicule_utc_us`  — l'horodatage du VEHICULE. Il fait foi. Il vaut
    `origine_utc_us` (en-tete de run) + `t0_us` (compteur relatif 32 bits).
  * `t_reception_utc_ns` — l'horodatage de RECEPTION sur le PC. Il ne fait foi
    pour rien, sauf pour mesurer le lien.
Leur difference n'est PAS la latence du lien : c'est la latence PLUS le
decalage entre l'horloge du PC et la base de temps du vehicule. Seule sa
VARIATION est interpretable sans PC synchronise. C'est pour cela que
`StatsIngestion` publie les deux : `latence_brute_*` et `gigue_*`.

Exigences du CDC directement implementees ici :
  EF-309  journaliser RSSI, SNR et compteur de pertes par paquet
  EF-310  signaler un silence radio au-dela d'un seuil configurable
  EF-255  un endormissement ANNONCE ne leve PAS d'alerte de silence radio
  EX-08   les sources sont decouvertes depuis l'en-tete, jamais codees en dur
  EX-01   un type de trame inconnu se traite sans erreur
  ENF-306 aucune substitution silencieuse : toute perte est comptee et publiee
  EF-951  la cloison experimentale : les charges exp_ transitent, rien de plus
"""

from __future__ import annotations

import os
import select
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Callable, Protocol

try:                                   # execute en module d'un paquet
    from . import protocole            # type: ignore[attr-defined]
    from . import cobs                 # type: ignore[attr-defined]
except ImportError:                    # execute en script depuis pc/
    import protocole                   # type: ignore[no-redef]
    import cobs                        # type: ignore[no-redef]


# ===========================================================================
#  Configuration — AUCUNE de ces valeurs n'est en dur dans le code
# ===========================================================================

# Correspondance identifiant de source -> nom, miroir de `AircIdSource` dans
# firmware/commun/airc_registre.h. Ce n'est PAS une liste des sources
# attendues (ce serait EX-08 viole) : c'est le vocabulaire du protocole. Les
# bits absents de cette table sont republies tels quels, jamais ignores.
NOMS_SOURCES: dict[int, str] = {
    0: "accel",
    1: "gyro",
    2: "magneto",
    3: "gnss",
    4: "env",
    5: "sys",
    6: "rtc",
}

# Modes radio, miroir de `AircEnteteRun.mode_radio`.
MODE_CLASSIQUE, MODE_MAX, MODE_BALISE = 0, 1, 2


@dataclass
class ConfigIngestion:
    """Tous les reglages de l'ingestion. Rien d'autre n'est ajustable.

    Les valeurs par defaut sont justifiees par un calcul en commentaire quand
    elles ne sont pas arbitraires.
    """

    # --- persistance -------------------------------------------------------
    chemin_sol_bin: Path
    """Flux recu, octet pour octet. Ouvert en AJOUT : on n'ecrase jamais un
    sol.bin existant, meme si c'est le mauvais repertoire. Un run se distingue
    par son repertoire, pas par un ecrasement."""

    chemin_journal_reception: Path | None = None
    """Journal lateral des horodatages de reception, une ligne par lecture :
    `offset_octets t_reception_ns nb_octets`. Sans lui, `sol.bin` seul ne
    permet plus de reconstituer la latence apres coup — l'information de
    reception n'existerait qu'en memoire vive. `None` desactive."""

    periode_fsync_s: float = 1.0
    """Un `fsync` par seconde. Compromis explicite : au pire on perd la
    derniere seconde de flux sol sur coupure brutale du PC. Un fsync par
    lecture couterait ~30 fsync/s pour rien."""

    # --- source ------------------------------------------------------------
    debit_bauds: int = 921600
    taille_lecture: int = 4096
    """4 ko. A 32 ko/s en pointe cote sol, c'est ~8 lectures/s : assez fin
    pour ne pas quantifier l'horodatage de reception au-dela de ~125 ms dans
    le pire cas, et assez gros pour ne pas tourner a vide."""
    delai_lecture_s: float = 0.05
    """Reveil du `select` en l'absence de donnee. 50 ms = le budget d'alerte
    de EF-305 ; au-dela on ajouterait de la latence a la detection de silence."""

    # --- file vers le dashboard -------------------------------------------
    taille_file: int = 8192

    # ⚠️ VRAI PAR DEFAUT, parce que la source normale de ce programme est le
    # pont USB de la station sol, et que CDC IF-02 impose COBS sur ce lien.
    # A mettre a FAUX pour rejouer un flux DEJA decapsule — mais pas pour
    # relire un `sol.bin`, qui est enregistre encadre, tel qu'arrive au cable.
    # Le mauvais reglage est immediatement visible : sans decapsulation d'un
    # flux COBS, 100 % des trames tombent en CRC faux ; avec decapsulation
    # d'un flux qui n'en a pas, aucun bloc n'est jamais livre.
    encadrement_cobs: bool = True
    """8192 trames. Cote sol le flux condense tourne autour de 30 trames/s
    (EF-302a : etat >= 25 Hz + trame lente >= 5 Hz), soit ~4,5 minutes de
    marge si le dashboard se fige. Au-dela, ce n'est plus un ralentissement
    c'est une panne, et on veut que la file le DISE plutot que d'avaler."""

    # --- qualite de lien ---------------------------------------------------
    mode_radio_suppose: int | None = None
    """Mode radio de la station sol, si l'operateur le declare. Sinon il est
    decouvert dans l'en-tete de run (EX-08). Tant qu'il est inconnu, le seuil
    de silence le plus TOLERANT s'applique : une alerte qui crie faux une fois
    est ignoree pour toujours."""

    silence_classique_s: float = 2.0
    """EF-302a : trame lente >= 5 Hz, soit 200 ms. 2 s = 10 trames lentes
    manquees d'affilee : ce n'est plus une perte, c'est un silence."""
    silence_max_s: float = 3.0
    """EF-302b : trame lente >= 3 Hz, soit 333 ms. 3 s = 9 trames manquees."""
    silence_balise_s: float = 15.0
    """EF-302c : une trame toutes les 5 s. 15 s = 3 trames manquees."""

    fenetre_pertes_s: float = 5.0
    """Fenetre glissante du taux de perte. Assez longue pour etre stable a
    30 trames/s (~150 trames), assez courte pour suivre une perte de portee."""
    min_paquets_fenetre: int = 20
    """En dessous, le taux de perte n'est pas publie : il vaut `None`. Un taux
    calcule sur 3 paquets est un nombre plausible et faux."""

    saut_sequence_max: int = 4096
    """Au-dela de ce saut, on ne compte PAS des milliers de pertes : on
    conclut a une resynchronisation ou a un redemarrage de l'emetteur. Le
    compteur de sequence est un uint16 ; 4096 = 1/16 de sa plage, soit plus de
    2 minutes de trafic a 30 trames/s. Un vrai trou de cette taille est deja
    un silence radio, detecte par ailleurs."""

    # --- horodatage --------------------------------------------------------
    taille_historique_latence: int = 2048
    """~1 minute d'historique a 30 trames/s pour les centiles."""

    latence_max_plausible_ms: float = 60000.0
    """Sert UNIQUEMENT a lever un drapeau `horloge_suspecte`. La valeur n'est
    jamais bornee ni corrigee (ENF-301) : une latence de 4 heures signale une
    horloge PC fausse, ce qui est une information, pas un bruit a masquer."""

    # --- trame LIEN --------------------------------------------------------
    decodeur_lien: Callable[[bytes], "MesureLien | None"] | None = None
    """Decodeur de la charge de `T_LIEN`. Voir §« Trame LIEN » du module :
    tant que `firmware/commun/` ne serialise pas cette charge, il n'y a AUCUN
    format a decoder et ce champ reste `None`. Dans ce cas RSSI et SNR valent
    `None` — jamais un nombre."""

    def seuil_silence_s(self, mode_radio: int | None) -> tuple[float, bool]:
        """Rend (seuil, seuil_par_defaut) pour le mode radio donne.

        Le second element dit si le seuil a ete choisi faute de connaitre le
        mode : le dashboard doit pouvoir l'afficher, sinon l'operateur croit a
        une mesure alors que c'est une hypothese (ENF-306).
        """
        if mode_radio == MODE_CLASSIQUE:
            return self.silence_classique_s, False
        if mode_radio == MODE_MAX:
            return self.silence_max_s, False
        if mode_radio == MODE_BALISE:
            return self.silence_balise_s, False
        # Mode inconnu : le plus tolerant des trois. Retarder une alerte vraie
        # coute moins cher que d'en emettre une fausse.
        return max(self.silence_classique_s, self.silence_max_s,
                   self.silence_balise_s), True


# ===========================================================================
#  Sources d'octets
# ===========================================================================

class SourceIndisponible(RuntimeError):
    """La source demandee ne peut pas etre ouverte, et on refuse de faire
    semblant. Le message dit ce qui manque et ce qu'il faut installer."""


class SourceOctets(Protocol):
    """Contrat minimal d'une source. `lire` rend b'' sur delai ecoule ET sur
    fin de flux — `fin_de_flux` distingue les deux."""

    description: str
    degradations: tuple[str, ...]
    fin_de_flux: bool

    def lire(self, taille: int, delai_s: float) -> bytes: ...
    def fermer(self) -> None: ...


class SourceMemoire:
    """Source alimentee depuis des octets en memoire.

    Utilisee par l'auto-verification et par le simulateur. Elle n'a pas de
    vocation de terrain, mais elle exerce EXACTEMENT le meme chemin de code
    que le port serie : c'est ce qui rend l'auto-verification credible.
    """

    def __init__(self, octets: bytes, taille_bloc: int = 64):
        self._octets = octets
        self._pos = 0
        self._taille_bloc = taille_bloc
        self.description = f"memoire ({len(octets)} octets)"
        self.degradations: tuple[str, ...] = ()
        self.fin_de_flux = False

    def lire(self, taille: int, delai_s: float) -> bytes:
        if self._pos >= len(self._octets):
            self.fin_de_flux = True
            return b""
        n = min(taille, self._taille_bloc, len(self._octets) - self._pos)
        morceau = self._octets[self._pos:self._pos + n]
        self._pos += n
        return morceau

    def fermer(self) -> None:
        self.fin_de_flux = True


class SourceSerie:
    """Port serie via pyserial. C'est le chemin nominal de terrain."""

    def __init__(self, chemin: str, debit_bauds: int):
        try:
            import serial  # type: ignore[import-not-found]
        except ImportError as exc:      # pragma: no cover - depend du poste
            raise SourceIndisponible(
                "pyserial absent : impossible d'ouvrir un port serie avec les "
                "bons reglages de ligne. Installer pyserial dans software/.venv, "
                "ou utiliser SourceDescripteur (degrade, voir ouvrir_source)."
            ) from exc
        self._port = serial.Serial(chemin, baudrate=debit_bauds, timeout=0)
        self.description = f"serie {chemin} @ {debit_bauds} bauds (pyserial)"
        self.degradations: tuple[str, ...] = ()
        self.fin_de_flux = False

    def lire(self, taille: int, delai_s: float) -> bytes:
        self._port.timeout = delai_s
        try:
            return self._port.read(taille)
        except Exception as exc:        # pragma: no cover - debranchement
            self.fin_de_flux = True
            raise SourceIndisponible(f"lecture serie interrompue : {exc}") from exc

    def fermer(self) -> None:
        self.fin_de_flux = True
        try:
            self._port.close()
        except Exception:               # pragma: no cover
            pass


def _configurer_ligne_tty(fd: int, debit_bauds: int) -> tuple[str, ...]:
    """Passe une ligne tty en mode BRUT et applique le debit, sans pyserial.

    ⚠️ CE N'EST PAS UN CONFORT. Une ligne tty laissee dans ses reglages par
    defaut est en mode CANONIQUE : le noyau retient les octets jusqu'a un saut
    de ligne, traduit 0x0d en 0x0a, interprete 0x03 et 0x1a, et renvoie un
    echo. Un flux binaire y est corrompu SILENCIEUSEMENT — la trame passe le
    CRC ou ne le passe pas, sans que rien ne dise pourquoi.

    Rend la liste des degradations restantes (vide si tout est applique).
    """
    import termios

    try:
        iflag, oflag, cflag, lflag, ispeed, ospeed, cc = termios.tcgetattr(fd)
    except termios.error as exc:        # pragma: no cover - depend du materiel
        return (f"reglages de ligne illisibles ({exc}) : le flux binaire peut "
                f"etre corrompu par la discipline de ligne du noyau",)

    iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
               | termios.ISTRIP | termios.INLCR | termios.IGNCR
               | termios.ICRNL | termios.IXON)
    oflag &= ~termios.OPOST
    lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
               | termios.ISIG | termios.IEXTEN)
    cflag &= ~(termios.CSIZE | termios.PARENB)
    cflag |= termios.CS8
    cc = list(cc)
    cc[termios.VMIN] = 0                # lecture non bloquante, `select` decide
    cc[termios.VTIME] = 0

    restantes: list[str] = []
    # Le debit n'existe que s'il a une constante Bxxxx. Pas de table en dur :
    # on interroge termios, ce qui suit automatiquement la plateforme.
    constante = getattr(termios, f"B{debit_bauds}", None)
    if constante is None:
        restantes.append(
            f"debit {debit_bauds} bauds sans constante termios : la ligne garde "
            f"son debit precedent (sans effet sur un lien USB CDC-ACM, FAUX sur "
            f"un UART reel)")
    else:
        ispeed = ospeed = constante

    try:
        termios.tcsetattr(fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, ispeed, ospeed, cc])
    except termios.error as exc:        # pragma: no cover
        restantes.append(f"mode brut refuse par la ligne ({exc}) : flux binaire "
                         f"potentiellement corrompu par le noyau")
    return tuple(restantes)


class SourceDescripteur:
    """Lecture par descripteur brut : fichier, pty, ou port serie SANS pyserial.

    Quand la cible est une ligne tty, le mode brut et le debit sont appliques
    via `termios` (bibliotheque standard) : la degradation par rapport a
    pyserial se reduit alors au controle de flux et au diagnostic d'erreur de
    ligne. Ce qui reste non applique est publie dans `degradations` et remonte
    jusqu'aux statistiques du dashboard (ENF-306) — jamais tu.
    """

    def __init__(self, chemin: str | Path, *, suivre: bool = False,
                 debit_bauds: int | None = None,
                 degradations: tuple[str, ...] = ()):
        self._fd = os.open(str(chemin), os.O_RDONLY | os.O_NONBLOCK)
        self._suivre = suivre
        self.description = f"descripteur {chemin}" + (" (suivi)" if suivre else "")
        if debit_bauds is not None and os.isatty(self._fd):
            degradations = degradations + _configurer_ligne_tty(self._fd,
                                                                debit_bauds)
        self.degradations = degradations
        self.fin_de_flux = False

    def lire(self, taille: int, delai_s: float) -> bytes:
        pret, _, _ = select.select([self._fd], [], [], delai_s)
        if not pret:
            return b""
        try:
            morceau = os.read(self._fd, taille)
        except BlockingIOError:
            return b""
        except OSError:
            # EIO sur raccrochage d'un pty : fin de flux, pas une anomalie.
            self.fin_de_flux = True
            return b""
        if not morceau and not self._suivre:
            self.fin_de_flux = True
        return morceau

    def fermer(self) -> None:
        self.fin_de_flux = True
        try:
            os.close(self._fd)
        except OSError:                 # pragma: no cover
            pass


def ouvrir_source(chemin: str | Path, config: ConfigIngestion, *,
                  suivre: bool = False) -> SourceOctets:
    """Ouvre la meilleure source disponible pour `chemin`, en le DISANT.

    Regle de choix, dans l'ordre :
      * fichier ordinaire  -> `SourceDescripteur` (rejeu ; `suivre` pour tailler) ;
      * peripherique caractere (port serie, pty) -> `SourceSerie` si pyserial
        est installe, sinon `SourceDescripteur` avec une degradation declaree.

    Leve `SourceIndisponible` plutot que de rendre une source muette : une
    station sol qui demarre sans lien doit s'en apercevoir tout de suite.
    """
    chemin = Path(chemin)
    if not chemin.exists():
        raise SourceIndisponible(f"source absente : {chemin}")

    if chemin.is_file():
        return SourceDescripteur(chemin, suivre=suivre)

    try:
        return SourceSerie(str(chemin), config.debit_bauds)
    except SourceIndisponible:
        return SourceDescripteur(
            chemin, suivre=True, debit_bauds=config.debit_bauds,
            degradations=(
                "pyserial absent : lecture par descripteur brut. Mode brut et "
                "debit poses par termios, mais ni controle de flux ni "
                "diagnostic d'erreur de ligne (parite, surcharge) ne sont "
                "disponibles — installer pyserial pour le chemin nominal",
            ),
        )


# ===========================================================================
#  Trame recue — les deux horodatages ensemble, jamais separes
# ===========================================================================

@dataclass(slots=True)
class TrameRecue:
    """Une trame decodee, accompagnee de tout ce qui permet de la juger.

    `trame` est le dictionnaire rendu par `protocole` : il n'est ni modifie ni
    complete. Tout ce que ce module ajoute vit dans les autres champs, pour
    qu'on ne puisse jamais confondre une mesure du vehicule avec une deduction
    du PC.
    """

    trame: dict
    resultat: int
    """`protocole.OK` ou `protocole.TYPE_INCONNU` — l'analyseur ne livre que
    ces deux cas. TYPE_INCONNU n'est pas une erreur (EX-01)."""

    t_reception_utc_ns: int
    """Horloge murale du PC au moment de la lecture du bloc contenant la trame."""
    t_reception_mono_ns: int
    """Horloge monotone : la seule utilisable pour des durees."""

    t0_us: int | None = None
    """Compteur du vehicule tel que transmis, sans correction. `None` si la
    trame n'en porte pas (PIED)."""
    t_vehicule_utc_us: int | None = None
    """Horodatage vehicule ABSOLU, reconstitue. `None` tant que l'en-tete de
    run n'a pas ete recu : sans origine, il n'y a pas de temps absolu, et on
    prefere l'absence a une valeur inventee."""
    latence_brute_ms: float | None = None
    """t_reception - t_vehicule. ⚠️ Contient le decalage d'horloge PC/vehicule.
    N'est PAS bornee, pas meme si elle est negative (ENF-301)."""
    horloge_suspecte: bool = False
    """Vrai si |latence| depasse `latence_max_plausible_ms` : le nombre reste
    publie tel quel, mais accompagne de son drapeau."""
    bouclages_t0: int = 0
    """Nombre de debordements du compteur 32 bits pris en compte."""

    @property
    def experimental(self) -> bool:
        """EF-952 : la cloison est portee par le type de trame lui-meme."""
        return bool(self.trame.get("experimental", False))

    @property
    def qualite(self) -> int:
        """Drapeaux de qualite de la trame, 0 si le type n'en porte pas.

        ⚠️ 0 signifie « aucun drapeau leve », pas « donnee validee ». La
        distinction compte : une trame PIED n'a pas de champ qualite du tout.
        """
        return int(self.trame.get("qualite", 0))


# ===========================================================================
#  Base de temps vehicule
# ===========================================================================

class BaseTempsVehicule:
    """Reconstitue le temps absolu du vehicule a partir des trames.

    Le protocole donne (airc_trames.h) :
      * `HDR.utc_us`   — origine absolue du run, uint64 ;
      * `t0_us`        — compteur RELATIF au debut du run, uint32, donc un
                         debordement toutes les 2^32 us = 4295 s = 71,6 min ;
      * `BATTEMENT.utc_us` — absolu, « rattrape un debordement du relatif ».

    Le nombre de debordements est donc suivi de deux facons independantes :
    par heuristique de recul, et RECALE sur chaque battement. La seconde
    corrige la premiere ; les corrections sont comptees, pas masquees.
    """

    # Un recul du compteur superieur a la moitie de sa plage ne peut pas etre
    # un desordre entre sources (quelques ms) : c'est un debordement.
    SEUIL_RECUL_US = 2 ** 31          # 2147,5 s ~ 35,8 min
    PLAGE_US = 2 ** 32                # 4295 s ~ 71,6 min

    def __init__(self):
        self.origine_utc_us: int | None = None
        self.nb_bouclages: int = 0
        self.dernier_t0_us: int | None = None
        self.nb_corrections_bouclage: int = 0
        self.nb_reinitialisations: int = 0

    def nouvelle_origine(self, utc_us: int) -> None:
        """Un en-tete de run : nouvelle origine, compteurs remis a zero.

        Un HDR en cours de flux signifie que le vehicule a redemarre un run.
        Conserver l'ancienne origine produirait des horodatages faux et
        credibles — le pire cas possible.
        """
        if self.origine_utc_us is not None:
            self.nb_reinitialisations += 1
        self.origine_utc_us = int(utc_us)
        self.nb_bouclages = 0
        self.dernier_t0_us = None

    def recaler_sur_battement(self, utc_us: int) -> None:
        """Recale le compteur de debordements sur un horodatage absolu."""
        if self.origine_utc_us is None:
            return
        ecoule_us = int(utc_us) - self.origine_utc_us
        if ecoule_us < 0:
            return                      # battement anterieur a l'origine : ignore
        attendu = ecoule_us // self.PLAGE_US
        if attendu != self.nb_bouclages:
            self.nb_bouclages = attendu
            self.nb_corrections_bouclage += 1

    def absolu(self, t0_us: int) -> int | None:
        """Rend l'horodatage absolu en us, ou `None` si l'origine est inconnue.

        ⚠️ `None` est une reponse, pas un echec : avant l'en-tete de run, le
        temps absolu du vehicule N'EXISTE PAS cote sol.
        """
        t0_us = int(t0_us)
        if self.dernier_t0_us is not None:
            if self.dernier_t0_us - t0_us > self.SEUIL_RECUL_US:
                self.nb_bouclages += 1
        self.dernier_t0_us = t0_us
        if self.origine_utc_us is None:
            return None
        return self.origine_utc_us + self.nb_bouclages * self.PLAGE_US + t0_us


# ===========================================================================
#  File bornee vers le dashboard
# ===========================================================================

@dataclass(slots=True)
class LotTrames:
    """Ce que le consommateur retire de la file en un appel."""
    trames: list[TrameRecue]
    nb_jetees_depuis_precedent: int
    """⚠️ Non nul = un TROU dans ce que le dashboard voit. Il doit l'afficher,
    pas l'ignorer : c'est exactement l'interdit d'ENF-306."""


class FileTrames:
    """File thread-safe bornee qui jette les trames LES PLUS ANCIENNES.

    POURQUOI jeter les anciennes et non les nouvelles : sur un affichage temps
    reel, la trame utile est la derniere. Un dashboard en retard doit rattraper
    le present, pas rejouer le passe.

    POURQUOI compter : jeter est acceptable, jeter en silence ne l'est pas. Le
    nombre de trames jetees remonte dans chaque lot ET dans les statistiques.
    """

    def __init__(self, taille_max: int):
        if taille_max < 1:
            raise ValueError("taille_max doit valoir au moins 1")
        self._taille_max = taille_max
        self._file: deque[TrameRecue] = deque()
        self._verrou = threading.Lock()
        self._signal = threading.Event()
        self._nb_deposees = 0
        self._nb_jetees = 0
        self._jetees_non_signalees = 0
        self._derniere_seq_jetee: int | None = None

    def deposer(self, trame: TrameRecue) -> None:
        """Depose sans jamais bloquer le producteur.

        Le fil de lecture ne doit JAMAIS attendre le dashboard : s'il attend,
        le tampon du port serie deborde et la perte devient invisible, au
        niveau du systeme d'exploitation, la ou personne ne la comptera.
        """
        with self._verrou:
            while len(self._file) >= self._taille_max:
                vieille = self._file.popleft()
                self._nb_jetees += 1
                self._jetees_non_signalees += 1
                self._derniere_seq_jetee = vieille.trame.get("sequence")
            self._file.append(trame)
            self._nb_deposees += 1
            self._signal.set()

    def recuperer(self, maximum: int | None = None) -> LotTrames:
        """Retire jusqu'a `maximum` trames. Ne bloque jamais."""
        with self._verrou:
            if maximum is None or maximum >= len(self._file):
                trames = list(self._file)
                self._file.clear()
            else:
                trames = [self._file.popleft() for _ in range(maximum)]
            jetees = self._jetees_non_signalees
            self._jetees_non_signalees = 0
            if not self._file:
                self._signal.clear()
        return LotTrames(trames=trames, nb_jetees_depuis_precedent=jetees)

    def attendre(self, delai_s: float) -> bool:
        """Attend qu'au moins une trame soit disponible. Rend False sur delai."""
        return self._signal.wait(delai_s)

    @property
    def profondeur(self) -> int:
        with self._verrou:
            return len(self._file)

    @property
    def compteurs(self) -> tuple[int, int, int | None]:
        """(deposees, jetees, derniere sequence jetee)."""
        with self._verrou:
            return self._nb_deposees, self._nb_jetees, self._derniere_seq_jetee


# ===========================================================================
#  Qualite de lien — EF-309, EF-310, EF-255
# ===========================================================================

@dataclass(slots=True)
class MesureLien:
    """Mesure radio d'un paquet, telle que la fournit le modem SX1262.

    ⚠️ TRAME LIEN — POURQUOI CE MODULE N'EN PRODUIT PAS TOUT SEUL.
    `AIRC_T_LIEN` (0x30) est declare dans `airc_trames.h` mais sa charge n'est
    PAS serialisee par `firmware/commun/` : `airc_taille_charge_attendue` rend
    0 et le decodeur la range dans `u.brut` en signalant `TYPE_INCONNU`. Il
    n'existe donc, a ce jour, AUCUN format partage a decoder.
    Ecrire ici un decodage suppose reviendrait a fabriquer un RSSI plausible a
    partir d'octets dont on ignore la disposition. On refuse : sans
    `ConfigIngestion.decodeur_lien`, `rssi_dbm` et `snr_db` restent `None` et
    les trames LIEN sont comptees comme non decodees.
    Quand `firmware/sol/` serialisera cette charge dans le noyau commun, le
    decodeur viendra de la, pas d'ici.
    """
    rssi_dbm: float
    snr_db: float
    t_reception_mono_ns: int = 0
    """Rempli par l'ingesteur, pas par le decodeur : la date de reception est
    connue de celui qui a lu les octets, jamais de celui qui lit la charge."""


@dataclass(slots=True)
class EtatLien:
    """Photographie de la qualite du lien, pour le dashboard."""
    rssi_dbm: float | None
    snr_db: float | None
    raison_rssi_absent: str | None
    taux_perte: float | None
    """Fraction dans [0, 1] sur la fenetre glissante, ou `None` si trop peu de
    paquets pour que le chiffre veuille dire quelque chose."""
    paquets_fenetre: int
    silence_s: float | None
    """Temps ecoule depuis la derniere trame valide. `None` avant la premiere."""
    silence_radio: bool
    seuil_silence_s: float
    seuil_par_defaut: bool
    endormissement_annonce: bool
    """EF-255 : vrai entre l'annonce d'endormissement et la trame suivante."""
    mode_radio: int | None
    nb_trames_lien_non_decodees: int


class SuiviLien:
    """Suit pertes, silence et endormissement annonce.

    Le taux de perte se deduit des SAUTS DE NUMERO DE SEQUENCE, pas d'un
    comptage de trames attendues : c'est la seule mesure qui capte aussi les
    trames detruites par le canal, celles que l'analyseur rejette au CRC et
    celles dont la charge est malformee — aucune ne remonte au rappel, toutes
    laissent un trou dans la sequence.
    """

    def __init__(self, config: ConfigIngestion):
        self._config = config
        self._mode_radio: int | None = config.mode_radio_suppose
        self._derniere_seq: int | None = None
        self._dernier_paquet_mono_ns: int | None = None
        self._fenetre: deque[tuple[int, int, int]] = deque()  # (t_ns, recus, attendus)
        self._endormi = False
        self._mesure: MesureLien | None = None
        self.nb_sauts_ignores = 0
        self.nb_doublons_sequence = 0
        self.nb_endormissements = 0
        self.nb_silences = 0
        self.nb_trames_lien_non_decodees = 0
        self._silence_en_cours = False

    # -- alimentation -------------------------------------------------------

    def declarer_mode_radio(self, mode: int | None) -> None:
        """Mode lu dans l'en-tete de run (EX-08). Prime sur l'hypothese."""
        if mode is not None:
            self._mode_radio = int(mode)

    def reinitialiser_sequence(self) -> None:
        """A appeler sur un nouvel en-tete : l'emetteur a redemarre son
        compteur de sequence. Sans cela, le premier saut apres redemarrage
        serait compte comme des dizaines de milliers de pertes."""
        self._derniere_seq = None

    def note_trame(self, sequence: int, t_mono_ns: int) -> None:
        """Comptabilise une trame recue, quel que soit son type.

        ⚠️ EF-951 et le comptage : une trame experimentale est comptee ici
        comme n'importe quelle autre. Ce n'est pas consommer une sortie
        experimentale — c'est compter un paquet sur un canal. L'exclure
        creerait de faux trous de sequence, donc un faux taux de perte sur une
        fonction ETABLIE : exactement ce que la cloison cherche a eviter.
        """
        attendus = 1
        if self._derniere_seq is not None:
            saut = (int(sequence) - self._derniere_seq) & 0xFFFF
            if saut == 0:
                self.nb_doublons_sequence += 1
                attendus = 1
            elif saut > self._config.saut_sequence_max:
                # Resynchronisation ou redemarrage emetteur : on ne fabrique
                # pas des milliers de pertes a partir d'une hypothese.
                self.nb_sauts_ignores += 1
                attendus = 1
            else:
                attendus = saut
        self._derniere_seq = int(sequence) & 0xFFFF
        self._fenetre.append((t_mono_ns, 1, attendus))
        self._dernier_paquet_mono_ns = t_mono_ns
        if self._endormi:
            self._endormi = False       # toute trame recue = reveil constate
        self._silence_en_cours = False
        self._purger(t_mono_ns)

    def note_endormissement(self) -> None:
        """EVT_ENDORMISSEMENT recu — EF-255.

        ⚠️ L'annonce suspend l'alerte de silence SANS DUREE : un vehicule
        endormi peut le rester indefiniment. La suspension cesse a la premiere
        trame recue. Aucune duree n'est devinee dans la charge de l'evenement :
        `AircEvenement` ne definit pas ce que porteraient `valeur_a`/`valeur_b`
        pour ce type, et supposer une semantique produirait un reveil attendu
        a une date inventee.
        """
        self._endormi = True
        self.nb_endormissements += 1

    def note_mesure_lien(self, mesure: MesureLien) -> None:
        """Publie une mesure RSSI/SNR issue d'un decodeur EXTERIEUR (EF-309)."""
        self._mesure = mesure

    def note_lien_non_decodee(self) -> None:
        """Une trame LIEN est arrivee mais aucun decodeur n'est fourni."""
        self.nb_trames_lien_non_decodees += 1

    # -- lecture ------------------------------------------------------------

    def _purger(self, t_mono_ns: int) -> None:
        limite = t_mono_ns - int(self._config.fenetre_pertes_s * 1e9)
        while self._fenetre and self._fenetre[0][0] < limite:
            self._fenetre.popleft()

    def etat(self, t_mono_ns: int) -> EtatLien:
        """Etat courant du lien. Met a jour le compteur de silences."""
        self._purger(t_mono_ns)
        recus = sum(e[1] for e in self._fenetre)
        attendus = sum(e[2] for e in self._fenetre)

        taux: float | None = None
        if attendus >= self._config.min_paquets_fenetre and attendus > 0:
            taux = max(0.0, 1.0 - recus / attendus)

        seuil, par_defaut = self._config.seuil_silence_s(self._mode_radio)
        silence_s: float | None = None
        silence = False
        if self._dernier_paquet_mono_ns is not None:
            silence_s = (t_mono_ns - self._dernier_paquet_mono_ns) / 1e9
            # EF-255 : un endormissement annonce n'est PAS un silence radio.
            silence = (silence_s > seuil) and not self._endormi
        if silence and not self._silence_en_cours:
            self.nb_silences += 1
            self._silence_en_cours = True

        rssi = self._mesure.rssi_dbm if self._mesure else None
        snr = self._mesure.snr_db if self._mesure else None
        raison = None
        if self._mesure is None:
            raison = ("aucun decodeur de trame LIEN fourni : la charge de "
                      "T_LIEN n'est pas serialisee par firmware/commun/, "
                      "elle n'est donc pas devinee")

        return EtatLien(
            rssi_dbm=rssi, snr_db=snr, raison_rssi_absent=raison,
            taux_perte=taux, paquets_fenetre=attendus,
            silence_s=silence_s, silence_radio=silence,
            seuil_silence_s=seuil, seuil_par_defaut=par_defaut,
            endormissement_annonce=self._endormi,
            mode_radio=self._mode_radio,
            nb_trames_lien_non_decodees=self.nb_trames_lien_non_decodees,
        )


# ===========================================================================
#  Statistiques publiees
# ===========================================================================

@dataclass(slots=True)
class StatsIngestion:
    """Tout ce que le dashboard doit pouvoir montrer sur l'ingestion.

    Ce n'est pas un journal de debogage : chaque champ existe parce qu'une
    valeur absente ou fausse a l'ecran serait indetectable sans lui.
    """
    source: str
    degradations: tuple[str, ...]
    fin_de_flux: bool
    erreur_fatale: str | None

    octets_lus: int
    octets_ecrits_sol: int
    """⚠️ Doit rester egal a `octets_lus`. Tout ecart est une perte de flux
    brut, c'est-a-dire la perte de la seule trace qui survit a un accident."""
    erreurs_ecriture: int
    derniere_erreur_ecriture: str | None

    trames_livrees: int
    trames_jetees: int
    derniere_sequence_jetee: int | None
    profondeur_file: int
    trames_par_type: dict[str, int]
    trames_experimentales: int
    trames_type_inconnu: int

    analyseur: protocole.Statistiques
    lien: EtatLien

    origine_utc_us: int | None
    sources_declarees: dict[str, bool] | None
    bits_sources_inconnus: int
    cadences_hz: dict[str, int] | None
    nb_entetes_run: int
    nb_bouclages_t0: int
    nb_corrections_bouclage: int

    latence_brute_min_ms: float | None
    latence_brute_med_ms: float | None
    latence_brute_p95_ms: float | None
    gigue_p95_ms: float | None
    """p95(latence) - min(latence). ⚠️ C'est CELA qui approche la latence du
    lien : le decalage d'horloge PC/vehicule, constant, s'elimine. La latence
    brute seule ne se compare a EF-305 que si le PC est synchronise."""
    nb_latences_negatives: int
    nb_horloges_suspectes: int
    nb_trames_sans_temps_absolu: int


# ===========================================================================
#  Ingesteur
# ===========================================================================

class Ingesteur:
    """Chaine complete : source -> sol.bin -> analyseur -> file + qualite.

    Utilisation typique :

        config = ConfigIngestion(chemin_sol_bin=Path("runs/.../sol.bin"))
        with Ingesteur(ouvrir_source("/dev/ttyACM0", config), config) as ing:
            while ...:
                lot = ing.file.recuperer()
                ...
                stats = ing.stats

    Le fil de lecture ne fait jamais de calcul lourd : il lit, ecrit le flux
    brut, decode, et depose. Tout le reste appartient au dashboard.
    """

    def __init__(self, source: SourceOctets, config: ConfigIngestion):
        self._source = source
        self._config = config
        self._analyseur = protocole.Analyseur()
        # ⚠️ DECAPSULATION COBS — VOIR pc/cobs.py POUR L'HISTOIRE COMPLETE.
        # CDC IF-02 impose que le pont USB de la station sol encadre en COBS.
        # Cette etape manquait : l'analyseur recevait les octets encadres et
        # rejetait 100 % des trames en CRC faux. Mesure du 2 septembre 2026,
        # les deux cartes alimentees : trames_ok=0, crc_faux=152. Avec la
        # decapsulation : crc_faux=0, 152 blocs livres, 76 FROID + 76 LIEN.
        # L'ecart etait connu et ecrit dans firmware/sol/src/pont_usb.h ; il
        # n'avait jamais ete comble.
        self._cobs = cobs.DecodeurCobs() if config.encadrement_cobs else None
        self._base_temps = BaseTempsVehicule()
        self._lien = SuiviLien(config)
        self.file = FileTrames(config.taille_file)

        self._verrou = threading.Lock()
        self._fil: threading.Thread | None = None
        self._arret = threading.Event()

        # --- compteurs ---
        self._octets_lus = 0
        self._octets_ecrits = 0
        self._erreurs_ecriture = 0
        self._derniere_erreur_ecriture: str | None = None
        self._trames_par_type: dict[str, int] = {}
        self._trames_exp = 0
        self._trames_type_inconnu = 0
        self._nb_entetes = 0
        self._sources_declarees: dict[str, bool] | None = None
        self._bits_sources_inconnus = 0
        self._cadences: dict[str, int] | None = None
        self._latences: deque[float] = deque(maxlen=config.taille_historique_latence)
        self._nb_latences_negatives = 0
        self._nb_horloges_suspectes = 0
        self._nb_sans_temps_absolu = 0
        self._erreur_fatale: str | None = None

        # --- persistance ---
        config.chemin_sol_bin.parent.mkdir(parents=True, exist_ok=True)
        # Ajout, jamais troncature : ecraser un sol.bin existant detruirait
        # potentiellement le seul enregistrement d'un accident.
        self._flux_sol = open(config.chemin_sol_bin, "ab", buffering=0)
        self._journal = None
        if config.chemin_journal_reception is not None:
            self._journal = open(config.chemin_journal_reception, "a",
                                 encoding="ascii")
        self._dernier_fsync_mono = time.monotonic()

    # -- cycle de vie -------------------------------------------------------

    def __enter__(self) -> "Ingesteur":
        self.demarrer()
        return self

    def __exit__(self, *_exc) -> None:
        self.arreter()

    def demarrer(self) -> None:
        """Lance le fil de lecture. Idempotent."""
        if self._fil is not None:
            return
        self._fil = threading.Thread(target=self._boucle, name="ingest-sol",
                                     daemon=True)
        self._fil.start()

    def arreter(self, delai_s: float = 2.0) -> None:
        """Arrete le fil, vide les tampons disque, ferme tout.

        Le `fsync` final n'est pas optionnel : c'est lui qui garantit que le
        flux sol est reellement sur le disque et pas dans un tampon perdu.
        """
        self._arret.set()
        if self._fil is not None:
            self._fil.join(delai_s)
            self._fil = None
        try:
            self._source.fermer()
        except Exception:               # pragma: no cover
            pass
        self._vider_disque(force=True)
        self._flux_sol.close()
        if self._journal is not None:
            self._journal.close()
            self._journal = None

    def attendre_fin(self, delai_s: float) -> bool:
        """Attend la fin naturelle du flux (rejeu de fichier). Rend True si
        le fil s'est termine dans le delai."""
        if self._fil is None:
            return True
        self._fil.join(delai_s)
        return not self._fil.is_alive()

    def _boucle(self) -> None:
        try:
            while not self._arret.is_set():
                morceau = self._source.lire(self._config.taille_lecture,
                                            self._config.delai_lecture_s)
                if morceau:
                    self.traiter_octets(morceau)
                elif self._source.fin_de_flux:
                    break
                self._vider_disque(force=False)
        except Exception as exc:        # pragma: no cover - chemin d'incident
            # On ne masque pas : l'erreur devient visible dans les stats et le
            # dashboard doit la montrer (ENF-306).
            with self._verrou:
                self._erreur_fatale = f"{type(exc).__name__}: {exc}"
        finally:
            self._vider_disque(force=True)

    # -- traitement ---------------------------------------------------------

    def traiter_octets(self, morceau: bytes,
                       t_reception_utc_ns: int | None = None,
                       t_reception_mono_ns: int | None = None) -> list[TrameRecue]:
        """Traite un bloc d'octets recus. Publique pour permettre un rejeu
        deterministe et l'auto-verification, sans fil d'execution.

        ORDRE IMPOSE : ecriture du flux brut D'ABORD, decodage ensuite. Si le
        decodage lance une exception, les octets sont deja sur le disque.
        """
        t_utc = time.time_ns() if t_reception_utc_ns is None else t_reception_utc_ns
        t_mono = (time.monotonic_ns() if t_reception_mono_ns is None
                  else t_reception_mono_ns)

        self._ecrire_brut(morceau, t_utc)

        # ⚠️ LE FLUX BRUT EST ECRIT AVANT DECAPSULATION, ET C'EST VOULU :
        # `sol.bin` doit contenir ce qui est ARRIVE SUR LE CABLE, pas ce que
        # ce programme a cru comprendre. Une regression du decodeur se
        # rejouerait alors sur l'enregistrement d'origine.
        if self._cobs is not None:
            morceaux = self._cobs.alimenter(morceau)
        else:
            morceaux = [morceau]

        recues: list[TrameRecue] = []
        for bloc in morceaux:
            for trame, resultat in self._analyseur.alimenter(bloc):
                recue = self._traiter_trame(trame, int(resultat), t_utc, t_mono)
                recues.append(recue)
                self.file.deposer(recue)
        return recues

    def _ecrire_brut(self, morceau: bytes, t_utc_ns: int) -> None:
        """Ecrit le flux tel quel, plus une ligne de journal de reception.

        Une erreur d'ecriture NE DOIT PAS arreter l'ingestion : perdre le
        disque ne doit pas faire perdre l'affichage temps reel. Elle est
        comptee et publiee, jamais avalee.
        """
        with self._verrou:
            self._octets_lus += len(morceau)
            offset = self._octets_ecrits
        try:
            self._flux_sol.write(morceau)
            with self._verrou:
                self._octets_ecrits += len(morceau)
            if self._journal is not None:
                self._journal.write(f"{offset} {t_utc_ns} {len(morceau)}\n")
        except (OSError, ValueError) as exc:
            # ValueError : ecriture sur un fichier deja ferme, si `arreter` a
            # abandonne le fil apres son delai. Compte, jamais silencieux.
            with self._verrou:
                self._erreurs_ecriture += 1
                self._derniere_erreur_ecriture = f"{type(exc).__name__}: {exc}"

    def _vider_disque(self, force: bool) -> None:
        """Force l'ecriture physique periodiquement (voir `periode_fsync_s`)."""
        maintenant = time.monotonic()
        if not force and (maintenant - self._dernier_fsync_mono
                          < self._config.periode_fsync_s):
            return
        self._dernier_fsync_mono = maintenant
        try:
            if not self._flux_sol.closed:
                self._flux_sol.flush()
                os.fsync(self._flux_sol.fileno())
            if self._journal is not None and not self._journal.closed:
                self._journal.flush()
                os.fsync(self._journal.fileno())
        except OSError as exc:          # pragma: no cover
            with self._verrou:
                self._erreurs_ecriture += 1
                self._derniere_erreur_ecriture = f"fsync: {exc}"

    def _traiter_trame(self, trame: dict, resultat: int,
                       t_utc_ns: int, t_mono_ns: int) -> TrameRecue:
        """Horodate, met a jour la base de temps et la qualite de lien."""
        type_trame = int(trame["type"])

        # 1. Comptabilite de transport — avant tout decodage de contenu.
        self._lien.note_trame(int(trame["sequence"]), t_mono_ns)

        with self._verrou:
            nom = str(trame.get("nom", "?"))
            self._trames_par_type[nom] = self._trames_par_type.get(nom, 0) + 1
            if trame.get("experimental"):
                self._trames_exp += 1
            if resultat == protocole.TYPE_INCONNU:
                self._trames_type_inconnu += 1

        # 2. Effets de bord propres a certains types ETABLIS.
        if type_trame == protocole.T_HDR:
            self._absorber_entete(trame)
        elif type_trame == protocole.T_BATTEMENT:
            self._base_temps.recaler_sur_battement(int(trame["utc_us"]))
        elif type_trame == protocole.T_EVT:
            if int(trame.get("evt", 0)) == protocole.EVT_ENDORMISSEMENT:
                self._lien.note_endormissement()
        elif type_trame == protocole.T_LIEN:
            self._absorber_lien(trame, t_mono_ns)

        # 3. Horodatage vehicule.
        t0 = trame.get("t0_us")
        t_abs: int | None = None
        if type_trame in (protocole.T_HDR, protocole.T_BATTEMENT):
            # Ces deux-la portent directement un horodatage ABSOLU.
            t_abs = int(trame["utc_us"])
            t0 = None
        elif t0 is not None:
            t_abs = self._base_temps.absolu(int(t0))

        latence: float | None = None
        suspecte = False
        if t_abs is not None:
            latence = (t_utc_ns / 1e6) - (t_abs / 1e3)
            with self._verrou:
                self._latences.append(latence)
                if latence < 0:
                    self._nb_latences_negatives += 1
            if abs(latence) > self._config.latence_max_plausible_ms:
                suspecte = True
                with self._verrou:
                    self._nb_horloges_suspectes += 1
        else:
            with self._verrou:
                self._nb_sans_temps_absolu += 1

        return TrameRecue(
            trame=trame, resultat=resultat,
            t_reception_utc_ns=t_utc_ns, t_reception_mono_ns=t_mono_ns,
            t0_us=None if t0 is None else int(t0),
            t_vehicule_utc_us=t_abs,
            latence_brute_ms=latence, horloge_suspecte=suspecte,
            bouclages_t0=self._base_temps.nb_bouclages,
        )

    def _absorber_entete(self, trame: dict) -> None:
        """EX-08 : les sources et les cadences se DECOUVRENT ici."""
        self._base_temps.nouvelle_origine(int(trame["utc_us"]))
        self._lien.reinitialiser_sequence()
        self._lien.declarer_mode_radio(int(trame.get("mode_radio", 0)))
        presentes, inconnus = sources_depuis_masque(int(trame.get("sources", 0)))
        with self._verrou:
            self._nb_entetes += 1
            self._sources_declarees = presentes
            self._bits_sources_inconnus = inconnus
            self._cadences = {
                "accel": int(trame.get("cadence_accel_hz", 0)),
                "gyro": int(trame.get("cadence_gyro_hz", 0)),
                "magneto": int(trame.get("cadence_magneto_hz", 0)),
                "gnss": int(trame.get("cadence_gnss_hz", 0)),
                "baro": int(trame.get("cadence_baro_hz", 0)),
            }

    def _absorber_lien(self, trame: dict, t_mono_ns: int) -> None:
        """Trame LIEN : decodee UNIQUEMENT par un decodeur fourni.

        Sans decodeur, on compte et on passe. Aucun octet n'est interprete —
        voir la docstring de `MesureLien` pour le raisonnement complet.
        """
        decodeur = self._config.decodeur_lien
        if decodeur is None:
            self._lien.note_lien_non_decodee()
            return
        try:
            mesure = decodeur(bytes(trame.get("brut", b"")))
        except Exception:
            self._lien.note_lien_non_decodee()
            return
        if mesure is None:
            self._lien.note_lien_non_decodee()
            return
        mesure.t_reception_mono_ns = t_mono_ns
        self._lien.note_mesure_lien(mesure)

    # -- lecture ------------------------------------------------------------

    @property
    def stats(self) -> StatsIngestion:
        """Photographie coherente des compteurs, pour le dashboard."""
        t_mono = time.monotonic_ns()
        deposees, jetees, seq_jetee = self.file.compteurs
        with self._verrou:
            latences = sorted(self._latences)
            stats = StatsIngestion(
                source=self._source.description,
                degradations=tuple(self._source.degradations),
                fin_de_flux=self._source.fin_de_flux,
                erreur_fatale=self._erreur_fatale,
                octets_lus=self._octets_lus,
                octets_ecrits_sol=self._octets_ecrits,
                erreurs_ecriture=self._erreurs_ecriture,
                derniere_erreur_ecriture=self._derniere_erreur_ecriture,
                trames_livrees=deposees,
                trames_jetees=jetees,
                derniere_sequence_jetee=seq_jetee,
                profondeur_file=self.file.profondeur,
                trames_par_type=dict(self._trames_par_type),
                trames_experimentales=self._trames_exp,
                trames_type_inconnu=self._trames_type_inconnu,
                analyseur=self._analyseur.stats,
                lien=self._lien.etat(t_mono),
                origine_utc_us=self._base_temps.origine_utc_us,
                sources_declarees=(None if self._sources_declarees is None
                                   else dict(self._sources_declarees)),
                bits_sources_inconnus=self._bits_sources_inconnus,
                cadences_hz=(None if self._cadences is None
                             else dict(self._cadences)),
                nb_entetes_run=self._nb_entetes,
                nb_bouclages_t0=self._base_temps.nb_bouclages,
                nb_corrections_bouclage=self._base_temps.nb_corrections_bouclage,
                latence_brute_min_ms=_centile(latences, 0),
                latence_brute_med_ms=_centile(latences, 50),
                latence_brute_p95_ms=_centile(latences, 95),
                gigue_p95_ms=(None if not latences
                              else _centile(latences, 95) - _centile(latences, 0)),
                nb_latences_negatives=self._nb_latences_negatives,
                nb_horloges_suspectes=self._nb_horloges_suspectes,
                nb_trames_sans_temps_absolu=self._nb_sans_temps_absolu,
            )
        return stats


# ===========================================================================
#  Utilitaires
# ===========================================================================

def sources_depuis_masque(masque: int) -> tuple[dict[str, bool], int]:
    """Traduit `AircEnteteRun.sources_presentes` — CDC EX-08.

    Rend (dictionnaire nom -> present, masque des bits non reconnus).

    ⚠️ Le second element n'est pas un detail : un firmware plus recent peut
    declarer une source que ce PC ne connait pas. La signaler permet a
    l'operateur de savoir qu'il lui manque une version d'outil, plutot que de
    voir une source disparaitre sans un mot (EX-01, ENF-306).
    """
    presentes = {nom: bool(masque & (1 << bit)) for bit, nom in NOMS_SOURCES.items()}
    connus = 0
    for bit in NOMS_SOURCES:
        connus |= (1 << bit)
    return presentes, masque & ~connus


def _centile(valeurs_triees: list[float], p: float) -> float | None:
    """Centile par rang le plus proche. `None` sur echantillon vide — on ne
    rend pas 0,0 pour « pas de mesure », ce serait un chiffre faux."""
    if not valeurs_triees:
        return None
    i = int(round((p / 100.0) * (len(valeurs_triees) - 1)))
    return valeurs_triees[min(max(i, 0), len(valeurs_triees) - 1)]


# ===========================================================================
#  Auto-verification
# ===========================================================================

def _trame_entete(sequence: int, origine_utc_us: int, *, mode_radio: int = 0,
                  masque_sources: int = 0b0001111) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_HDR
    t.sequence = sequence
    e = t.u.entete
    e.version_format = protocole.FORMAT_VERSION
    e.horodatage_utc_us = origine_utc_us
    e.mode_radio = mode_radio
    e.cadence_accel_hz = 4000
    e.cadence_gyro_hz = 1000
    e.cadence_magneto_hz = 200
    e.cadence_gnss_hz = 10
    e.cadence_baro_hz = 10
    e.sources_presentes = masque_sources
    return protocole.encoder_trame(t)


def _trame_gnss(sequence: int, t0_us: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_GNSS
    t.sequence = sequence
    g = t.u.gnss
    g.t0_us = t0_us
    g.vitesse_nord_mms = 97200          # 97,2 m/s = 350 km/h
    g.nb_satellites = 12
    g.type_fix = 3
    return protocole.encoder_trame(t)


def _trame_evt(sequence: int, t0_us: int, evt: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_EVT
    t.sequence = sequence
    v = t.u.evenement
    v.t0_us = t0_us
    v.type = evt
    return protocole.encoder_trame(t)


def _trame_battement(sequence: int, utc_us: int) -> bytes:
    t = protocole.nouvelle_trame()
    t.type = protocole.T_BATTEMENT
    t.sequence = sequence
    b = t.u.battement
    b.horodatage_us = utc_us
    return protocole.encoder_trame(t)


def _auto_verification() -> None:
    import tempfile

    US = 1_000_000
    origine = 1_800_000_000 * US        # origine UTC arbitraire mais absolue

    with tempfile.TemporaryDirectory() as rep:
        rep = Path(rep)
        config = ConfigIngestion(
            encadrement_cobs=False,
            chemin_sol_bin=rep / "sol.bin",
            chemin_journal_reception=rep / "sol.reception.txt",
            taille_file=4,
            fenetre_pertes_s=60.0,
            min_paquets_fenetre=1,
        )

        # -- flux de test : bruit + entete + gnss + saut de sequence + evt --
        flux = b"".join([
            b"\x00\xff\xa5",                       # bruit avant synchro
            _trame_entete(10, origine),
            _trame_gnss(11, 1 * US),
            _trame_gnss(12, 2 * US),
            # sequences 13 et 14 perdues par le canal
            _trame_gnss(15, 5 * US),
            _trame_battement(16, origine + 5 * US),
            _trame_evt(17, 6 * US, protocole.EVT_ENDORMISSEMENT),
        ])

        source = SourceMemoire(flux, taille_bloc=7)   # decoupage hostile
        ing = Ingesteur(source, config)

        # Horodatage de reception force : 200 ms apres l'origine du run, pour
        # que la latence soit deterministe dans le test.
        t_reception_ns = (origine + 200_000) * 1000
        # L'horloge monotone, elle, doit rester celle du systeme : c'est celle
        # que `stats` interroge pour la fenetre glissante.
        while not source.fin_de_flux:
            morceau = source.lire(4096, 0.0)
            if morceau:
                ing.traiter_octets(morceau, t_reception_utc_ns=t_reception_ns,
                                   t_reception_mono_ns=time.monotonic_ns())

        stats = ing.stats

        # 1. Le flux brut est ecrit TEL QUEL, octet pour octet, bruit compris.
        ing.arreter()
        ecrit = (rep / "sol.bin").read_bytes()
        assert ecrit == flux, "sol.bin doit etre le flux recu a l'identique"
        assert stats.octets_lus == stats.octets_ecrits_sol == len(flux)

        # 2. Le journal de reception permet de reconstituer la latence.
        lignes = (rep / "sol.reception.txt").read_text().strip().splitlines()
        assert lignes, "journal de reception vide"
        assert int(lignes[0].split()[0]) == 0
        assert sum(int(l.split()[2]) for l in lignes) == len(flux)

        # 3. Le bruit initial est compte, pas ignore (ENF-306).
        assert stats.analyseur.octets_rejetes >= 1 or stats.analyseur.resync >= 1

        # 4. Les sources sont DECOUVERTES depuis l'en-tete (EX-08).
        assert stats.sources_declarees is not None
        assert stats.sources_declarees["accel"] is True
        assert stats.sources_declarees["gnss"] is True
        assert stats.sources_declarees["sys"] is False
        assert stats.cadences_hz == {"accel": 4000, "gyro": 1000, "magneto": 200,
                                     "gnss": 10, "baro": 10}

        # 5. Le taux de perte voit les deux sequences detruites par le canal.
        #    6 trames recues pour 8 attendues -> 25 %.
        assert stats.lien.taux_perte is not None
        assert abs(stats.lien.taux_perte - 0.25) < 1e-9, stats.lien.taux_perte

        # 6. EF-255 : l'endormissement annonce est enregistre.
        assert stats.lien.endormissement_annonce is True

        # 7. RSSI/SNR ne sont JAMAIS fabriques sans decodeur de trame LIEN.
        assert stats.lien.rssi_dbm is None and stats.lien.snr_db is None
        assert stats.lien.raison_rssi_absent is not None

        # 8. La file de 4 places a jete les plus anciennes, et l'a compte.
        assert stats.trames_livrees == 6
        assert stats.trames_jetees == 2, stats.trames_jetees
        lot = ing.file.recuperer()
        assert len(lot.trames) == 4
        assert lot.nb_jetees_depuis_precedent == 2
        assert ing.file.recuperer().nb_jetees_depuis_precedent == 0

    # -- horodatages : les DEUX sont conserves, la latence en decoule --------
    with tempfile.TemporaryDirectory() as rep2:
        config2 = ConfigIngestion(chemin_sol_bin=Path(rep2) / "sol.bin",
                                  encadrement_cobs=False)
        ing2 = Ingesteur(SourceMemoire(b""), config2)

        # Avant l'en-tete : pas d'origine, donc PAS de temps absolu ni de
        # latence. On rend None, on n'invente pas.
        [avant] = ing2.traiter_octets(_trame_gnss(1, 1 * US),
                                      t_reception_utc_ns=origine * 1000)
        assert avant.t0_us == 1 * US
        assert avant.t_vehicule_utc_us is None
        assert avant.latence_brute_ms is None

        # Apres l'en-tete : temps absolu et latence disponibles.
        ing2.traiter_octets(_trame_entete(2, origine),
                            t_reception_utc_ns=origine * 1000)
        [apres] = ing2.traiter_octets(
            _trame_gnss(3, 3 * US),
            t_reception_utc_ns=(origine + 3 * US + 40_000) * 1000)
        assert apres.t_vehicule_utc_us == origine + 3 * US
        assert apres.latence_brute_ms is not None
        assert abs(apres.latence_brute_ms - 40.0) < 1e-3, apres.latence_brute_ms
        assert apres.t_reception_utc_ns != apres.t_vehicule_utc_us * 1000

        # Une latence negative (horloge PC en avance ou en retard) n'est ni
        # bornee ni masquee : ENF-301.
        [negatif] = ing2.traiter_octets(
            _trame_gnss(4, 4 * US),
            t_reception_utc_ns=(origine + 4 * US - 30_000) * 1000)
        assert negatif.latence_brute_ms is not None
        assert negatif.latence_brute_ms < 0
        assert ing2.stats.nb_latences_negatives == 1
        ing2.arreter()

    # -- debordement du compteur 32 bits ------------------------------------
    with tempfile.TemporaryDirectory() as rep3:
        config3 = ConfigIngestion(chemin_sol_bin=Path(rep3) / "sol.bin",
                                  encadrement_cobs=False)
        ing3 = Ingesteur(SourceMemoire(b""), config3)
        ing3.traiter_octets(_trame_entete(0, origine))
        ing3.traiter_octets(_trame_gnss(1, 4_200_000_000))     # ~70 min
        [apres_bouclage] = ing3.traiter_octets(_trame_gnss(2, 100_000))
        assert apres_bouclage.bouclages_t0 == 1
        assert apres_bouclage.t_vehicule_utc_us == origine + 2**32 + 100_000
        ing3.arreter()

    # -- silence radio et EF-255 --------------------------------------------
    config4 = ConfigIngestion(chemin_sol_bin=Path("/dev/null"),
                               encadrement_cobs=False,
                              mode_radio_suppose=MODE_CLASSIQUE)
    suivi = SuiviLien(config4)
    t0 = 100 * 10**9
    suivi.note_trame(1, t0)
    assert suivi.etat(t0 + 10**9).silence_radio is False          # 1 s < 2 s
    assert suivi.etat(t0 + 5 * 10**9).silence_radio is True       # 5 s > 2 s
    assert suivi.etat(t0 + 5 * 10**9).seuil_par_defaut is False
    suivi.note_endormissement()
    etat = suivi.etat(t0 + 60 * 10**9)
    assert etat.silence_radio is False, "EF-255 : endormissement annonce"
    assert etat.endormissement_annonce is True
    suivi.note_trame(2, t0 + 61 * 10**9)                          # reveil
    assert suivi.etat(t0 + 61 * 10**9).endormissement_annonce is False

    # Mode radio inconnu : seuil le plus tolerant, et il est ANNONCE comme tel.
    suivi_flou = SuiviLien(ConfigIngestion(chemin_sol_bin=Path("/dev/null")))
    suivi_flou.note_trame(1, t0)
    etat_flou = suivi_flou.etat(t0 + 5 * 10**9)
    assert etat_flou.seuil_par_defaut is True
    assert etat_flou.silence_radio is False, "pas d'alerte sur un seuil suppose"

    # Un saut de sequence enorme n'est pas transforme en 60000 pertes.
    suivi2 = SuiviLien(config4)
    suivi2.note_trame(1, t0)
    suivi2.note_trame(50000, t0 + 10**9)
    assert suivi2.nb_sauts_ignores == 1
    assert suivi2.etat(t0 + 10**9).taux_perte in (None, 0.0)

    # -- masque de sources : les bits inconnus sont signales ----------------
    presentes, inconnus = sources_depuis_masque(0b1000_0000_0000_1001)
    assert presentes["accel"] is True and presentes["gnss"] is True
    assert presentes["gyro"] is False
    assert inconnus == 0b1000_0000_0000_0000, "bit inconnu a signaler"

    # -- trame LIEN : rien sans decodeur, tout avec ------------------------
    trame_lien = protocole.encoder_brut(protocole.T_LIEN, 7, b"\x9c\xff\x0b")

    with tempfile.TemporaryDirectory() as repl:
        # Sans decodeur : la charge n'est PAS interpretee, RSSI reste None.
        cfg_sans = ConfigIngestion(chemin_sol_bin=Path(repl) / "sol.bin",
                                   encadrement_cobs=False)
        ing_sans = Ingesteur(SourceMemoire(b""), cfg_sans)
        [recue] = ing_sans.traiter_octets(trame_lien)
        assert recue.resultat == protocole.TYPE_INCONNU  # EX-01, pas une erreur
        assert recue.trame["brut"] == b"\x9c\xff\x0b"
        etat_sans = ing_sans.stats.lien
        assert etat_sans.rssi_dbm is None and etat_sans.snr_db is None
        assert etat_sans.nb_trames_lien_non_decodees == 1
        ing_sans.arreter()

        # Avec un decodeur fourni par la station sol : la mesure est publiee,
        # et sa date de reception est posee par l'ingesteur.
        def _decodeur(charge: bytes) -> MesureLien | None:
            if len(charge) != 3:
                return None
            rssi = int.from_bytes(charge[0:2], "little", signed=True)
            return MesureLien(rssi_dbm=float(rssi), snr_db=float(charge[2]))

        cfg_avec = ConfigIngestion(chemin_sol_bin=Path(repl) / "sol2.bin",
                               encadrement_cobs=False,
                                   decodeur_lien=_decodeur)
        ing_avec = Ingesteur(SourceMemoire(b""), cfg_avec)
        ing_avec.traiter_octets(trame_lien)
        etat_avec = ing_avec.stats.lien
        assert etat_avec.rssi_dbm == -100.0, etat_avec.rssi_dbm
        assert etat_avec.snr_db == 11.0
        assert etat_avec.raison_rssi_absent is None
        assert etat_avec.nb_trames_lien_non_decodees == 0
        # Un decodeur qui refuse la charge ne fabrique pas de mesure.
        ing_avec.traiter_octets(protocole.encoder_brut(protocole.T_LIEN, 8, b"\x00"))
        assert ing_avec.stats.lien.nb_trames_lien_non_decodees == 1
        ing_avec.arreter()

    # -- chemin reel : fil de lecture sur une vraie source de fichier -------
    with tempfile.TemporaryDirectory() as rep5:
        rep5 = Path(rep5)
        flux5 = _trame_entete(0, origine) + b"".join(
            _trame_gnss(i, i * 100_000) for i in range(1, 21))
        (rep5 / "entree.bin").write_bytes(flux5)

        config5 = ConfigIngestion(chemin_sol_bin=rep5 / "sol.bin",
                                  encadrement_cobs=False)
        source5 = ouvrir_source(rep5 / "entree.bin", config5)
        with Ingesteur(source5, config5) as ing5:
            assert ing5.attendre_fin(5.0), "le fil de lecture doit se terminer"
            stats5 = ing5.stats
        assert stats5.erreur_fatale is None, stats5.erreur_fatale
        assert stats5.trames_livrees == 21, stats5.trames_livrees
        assert stats5.analyseur.trames_ok == 21
        assert (rep5 / "sol.bin").read_bytes() == flux5
        # sol.bin est ferme et synchronise : il survit a un arret brutal.
        assert stats5.octets_ecrits_sol == len(flux5)

    # -- pty : le chemin degrade ne doit PAS corrompre le binaire -----------
    #    Une ligne tty laissee en mode canonique retiendrait les octets
    #    jusqu'a un 0x0a et traduirait les 0x0d. Ce test le verifie sur un
    #    flux qui contient justement ces octets.
    import pty as _pty
    try:
        maitre, esclave = _pty.openpty()
    except OSError as exc:              # pragma: no cover - poste sans pty
        raise RuntimeError(
            "pas de pty disponible : le chemin serie degrade n'a PAS ete "
            "verifie sur cette machine") from exc
    try:
        with tempfile.TemporaryDirectory() as rep6:
            rep6 = Path(rep6)
            config6 = ConfigIngestion(chemin_sol_bin=rep6 / "sol.bin",
                                  encadrement_cobs=False,
                                      delai_lecture_s=0.01)
            source6 = ouvrir_source(os.ttyname(esclave), config6)
            flux6 = (_trame_entete(0, origine)
                     + _trame_gnss(1, 1000)
                     + b"\x0d\x0a\x03\x1a\xff")   # octets pieges par un tty
            with Ingesteur(source6, config6) as ing6:
                os.write(maitre, flux6)
                # La boucle d'attente reste NECESSAIRE : sans elle, `arreter()`
                # poserait `_arret` avant meme que le pty ait rendu ses octets
                # et `_boucle` sortirait sans les avoir lus. Elle attend donc
                # que les octets soient ARRIVES -- rien de plus.
                fin = time.monotonic() + 3.0
                while ing6.stats.octets_lus < len(flux6) and time.monotonic() < fin:
                    time.sleep(0.01)
                # Le depassement du delai doit se nommer lui-meme (ENF-306).
                # Sinon un pty reellement muet se deguiserait en echec
                # incomprehensible sur `trames_livrees`, plus bas.
                assert ing6.stats.octets_lus == len(flux6), (
                    "le pty n'a pas rendu les octets dans le delai de 3 s : "
                    f"{ing6.stats.octets_lus}/{len(flux6)}")

            # ⚠️ `octets_lus` NE DIT RIEN DES TRAMES, ET L'INSTANTANE SE PREND
            # DONC HORS DU `with`. Ce compteur est incremente en tete de
            # `traiter_octets`, par `_ecrire_brut`, c'est-a-dire AVANT
            # `_analyseur.alimenter` et AVANT `file.deposer` : il signifie
            # « octets arrives du cable », jamais « trames decodees ». Attendre
            # sur lui puis photographier `trames_livrees`, `trames_par_type` ou
            # `nb_latences_negatives` DANS le `with` est une course : la photo
            # tombe dans la fenetre qui separe l'increment du premier depot.
            # Ici la course etait de surcroit AMORCEE : pyserial fait attendre
            # `read()` jusqu'au bout de `delai_lecture_s` meme quand les octets
            # sont deja la, ce qui met le fil de lecture en phase avec le
            # `sleep(0.01)` ci-dessus ; le sondage gagnant tombe alors a une
            # fraction de milliseconde de l'increment, en plein dans la
            # fenetre. C'est ce qui rendait ce banc capricieux SELON LA
            # MACHINE : vert sur le chemin sans pyserial, rouge par
            # intermittence avec (6 echecs sur 40 passes mesures sur ce poste
            # avant correction, toujours sur `trames_livrees`). Sans pyserial
            # le defaut n'est pas ABSENT, seulement rarement touche : en
            # elargissant la fenetre a 200 ms, le banc d'avant echouait 3 fois
            # sur 3 sur LES DEUX chemins de source.
            # La sortie du `with` appelle `arreter()`, donc `join()`. Comme
            # `_boucle` ne teste `_arret` qu'en HAUT de boucle, le morceau deja
            # lu est traite JUSQU'AU BOUT avant que le fil ne sorte. Apres le
            # join, plus aucun fil ne peut toucher un compteur : l'instantane
            # est fige par construction, pas par un delai d'attente.
            assert not any(f.name == "ingest-sol" and f.is_alive()
                           for f in threading.enumerate()), \
                "un fil de lecture a survecu a arreter() : l'instantane " \
                "n'est pas fige, les compteurs peuvent encore bouger"
            stats6 = ing6.stats
            assert stats6.octets_lus == len(flux6), stats6.octets_lus
            assert (rep6 / "sol.bin").read_bytes() == flux6, \
                "le mode brut du tty doit laisser passer le binaire intact"
            assert stats6.trames_livrees == 2
            # L'origine de test est dans le futur : la latence est enorme et
            # negative. Elle n'est ni bornee ni masquee, seulement signalee.
            assert stats6.nb_latences_negatives == 2
            assert stats6.nb_horloges_suspectes == 2
    finally:
        os.close(maitre)
        os.close(esclave)

    # -- la file ne bloque jamais et compte ce qu'elle jette ---------------
    file_test = FileTrames(2)
    for i in range(5):
        file_test.deposer(TrameRecue(trame={"sequence": i, "type": 0x13},
                                     resultat=protocole.OK,
                                     t_reception_utc_ns=0, t_reception_mono_ns=0))
    lot = file_test.recuperer()
    assert [t.trame["sequence"] for t in lot.trames] == [3, 4], "on jette le vieux"
    assert lot.nb_jetees_depuis_precedent == 3


if __name__ == "__main__":
    _auto_verification()
