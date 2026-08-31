"""Fabrique le corpus de non-regression — CDC EX-09.

    « Toute analyse DOIT etre re-executable sur tout log anterieur. Un corpus
      de logs de reference DOIT etre maintenu et rejoue a chaque evolution. »

Ce fichier ne contient AUCUNE analyse. Il ne fait que trois choses :

  1. il execute `sim/fake_vehicule.py` avec des lignes de commande explicites,
     une par CAS, et ecrit le resultat dans `sim/corpus/` ;
  2. il derive deux cas qu'aucune ligne de commande du simulateur ne sait
     produire — le log TRONQUE et le log a TYPE DE TRAME INCONNU — a partir
     d'un log deja produit, avec des outils invocables en ligne de commande
     eux aussi ;
  3. il ecrit `sim/corpus/manifeste.json` : pour chaque log, sa graine, sa
     ligne de commande exacte, son empreinte SHA-256, et CE QU'IL TESTE.

⚠️ LE CORPUS EST UNE COLLECTION DE CAS, PAS UNE ARCHIVE.
   Chaque entree justifie sa presence par une exigence precise. Un log qui ne
   teste rien de plus qu'un autre n'a rien a faire ici : il coute du temps de
   rejeu et il donne l'illusion d'une couverture.

⚠️ LES LIGNES DE COMMANDE DU MANIFESTE SONT CELLES QUI ONT REELLEMENT TOURNE.
   Elles sont executees par `subprocess`, puis recopiees telles quelles dans le
   manifeste. Une documentation qui derive du code est pire qu'aucune
   documentation ; ici la derive est structurellement impossible.

REPRODUCTIBILITE
   `fake_vehicule.py` tire son alea d'un xorshift64* graine explicitement, pas
   du module `random`. A graine egale, le flux est identique octet pour octet,
   quelle que soit la version de Python. C'est la condition sans laquelle un
   corpus de non-regression ne prouve rien.

Usage :
    python sim/generer_corpus.py                 # regenere tout le corpus
    python sim/generer_corpus.py tronquer  --entree A --sortie B --octets N
    python sim/generer_corpus.py type-inconnu --entree A --sortie B ...
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path

RACINE_SOFTWARE = Path(__file__).resolve().parent.parent
CORPUS = RACINE_SOFTWARE / "sim" / "corpus"
MANIFESTE = CORPUS / "manifeste.json"

sys.path.insert(0, str(RACINE_SOFTWARE / "pc"))
sys.path.insert(0, str(RACINE_SOFTWARE / "sim"))
import protocole  # noqa: E402

import fake_vehicule  # noqa: E402


#: Interpreteur utilise pour les sous-processus. On reutilise CELUI QUI TOURNE :
#: le corpus doit etre fabrique avec le meme environnement que celui qui le
#: rejoue, sinon « meme graine, meme flux » n'est plus verifiable.
PYTHON = sys.executable


# ===========================================================================
#  Parcours d'un flux — par le decodeur C, jamais par un decodeur Python
# ===========================================================================

def parcourir_trames(octets: bytes) -> list[tuple[int, int, int]]:
    """Rend la liste des trames du flux : (offset, taille, type).

    ⚠️ Le decoupage passe par `airc_decoder`, donc par le meme C que la carte.
    Redecouper un flux « a la main » ici — chercher le mot de synchro, lire la
    longueur — serait un second decodeur, et le jour ou les deux divergent le
    corpus fabrique des logs qui ne sont pas ceux qu'on croit.
    """
    ffi, lib = protocole.ffi, protocole.lib
    base = ffi.cast("uint8_t *", ffi.from_buffer(octets))
    trame = ffi.new("AircTrame *")
    consomme = ffi.new("size_t *")

    sortie: list[tuple[int, int, int]] = []
    pos, n = 0, len(octets)
    while pos < n:
        r = int(lib.airc_decoder(base + pos, n - pos, trame, consomme))
        pris = int(consomme[0])
        if pris <= 0:
            raise ValueError(
                f"flux non decoupable a l'offset {pos} : resultat {r}. "
                "Le corpus ne se derive que d'un flux integre.")
        sortie.append((pos, pris, int(trame.type)))
        pos += pris
    return sortie


# ===========================================================================
#  Outil 1 — troncature
# ===========================================================================

def offset_troncature(octets: bytes, fraction: float) -> int:
    """Choisit un offset de coupure situe A L'INTERIEUR d'une trame.

    ⚠️ Couper sur une frontiere de trame produirait un log court mais PROPRE :
    exactement ce que le cas de test doit exclure. Une coupure d'alimentation
    tombe au milieu d'une ecriture. Le decodeur doit alors garder la trame
    partielle dans son tampon, ne jamais l'emettre, et ne signaler aucune
    erreur — l'octet manquant n'est pas une corruption.
    """
    if not 0.0 < fraction < 1.0:
        raise ValueError("fraction hors de ]0 ; 1[")
    cible = int(len(octets) * fraction)
    for offset, taille, _ in parcourir_trames(octets):
        if offset < cible < offset + taille:
            return cible
        if offset > cible:
            # La cible est tombee pile sur une frontiere : on entre dans la
            # trame suivante, d'un tiers de sa longueur.
            return offset + max(1, taille // 3)
    raise ValueError("fraction trop proche de la fin du flux")


def tronquer(entree: Path, sortie: Path, octets_gardes: int) -> int:
    brut = entree.read_bytes()
    if not 0 < octets_gardes < len(brut):
        raise ValueError(f"--octets doit etre dans ]0 ; {len(brut)}[")
    sortie.write_bytes(brut[:octets_gardes])
    return octets_gardes


# ===========================================================================
#  Outil 2 — injection de types de trames inconnus  (CDC EX-02, EX-01)
# ===========================================================================

#: Types absents de `airc_taille_charge_attendue` : le decodeur les rendra en
#: AIRC_TYPE_INCONNU, charge brute conservee.
#:   0x42 — type ordinaire d'un format futur ;
#:   0x8F — type futur ET experimental (bit 0x80), qui doit rester du cote
#:          experimental de la cloison EF-951 sans rien casser.
TYPES_INCONNUS: tuple[int, ...] = (0x42, 0x8F)

#: Longueurs de charge balayees, y compris les deux extremes utiles : une
#: charge VIDE et une charge presque pleine. Une trame inconnue de longueur 0
#: est le cas ou une implementation naive avance de zero octet et boucle.
LONGUEURS_INCONNUES: tuple[int, ...] = (0, 8, 200)


def _charge_temoin(longueur: int, indice: int) -> bytes:
    """Charge deterministe et reconnaissable, sans signification de protocole."""
    return bytes(((indice * 31 + i * 7) & 0xFF) for i in range(longueur))


def injecter_type_inconnu(entree: Path, sortie: Path, periode: int) -> int:
    """Reecrit `entree` en y intercalant des trames de type inconnu.

    Les insertions se font UNIQUEMENT sur des frontieres de trames, y compris
    avant la toute premiere (donc avant l'en-tete de run) et apres la derniere
    (donc apres le pied de run). Aucun octet du flux d'origine n'est modifie :
    c'est ce qui permet a `replay.py` d'exiger que le decodage des trames
    CONNUES soit rigoureusement identique a celui du log d'origine.

    Rend le nombre de trames inconnues inserees.
    """
    if periode < 1:
        raise ValueError("--periode doit valoir au moins 1")
    brut = entree.read_bytes()
    trames = parcourir_trames(brut)

    #: Frontieres retenues, en offsets croissants : debut du flux, puis une
    #: frontiere toutes les `periode` trames, puis la fin du flux.
    frontieres = [0]
    for i, (offset, taille, _) in enumerate(trames, start=1):
        if i % periode == 0:
            frontieres.append(offset + taille)
    if frontieres[-1] != len(brut):
        frontieres.append(len(brut))

    morceaux: list[bytes] = []
    precedent = 0
    inserees = 0
    for frontiere in frontieres:
        morceaux.append(brut[precedent:frontiere])
        type_trame = TYPES_INCONNUS[inserees % len(TYPES_INCONNUS)]
        longueur = LONGUEURS_INCONNUES[inserees % len(LONGUEURS_INCONNUES)]
        morceaux.append(protocole.encoder_brut(
            type_trame, inserees & 0xFFFF, _charge_temoin(longueur, inserees)))
        inserees += 1
        precedent = frontiere
    morceaux.append(brut[precedent:])

    sortie.write_bytes(b"".join(morceaux))
    return inserees


# ===========================================================================
#  Definition du corpus
# ===========================================================================

@dataclass(frozen=True)
class Cas:
    """Une entree du corpus, et la raison pour laquelle elle existe."""

    nom: str
    teste: str                       # ⚠️ obligatoire : pas de log sans mandat
    exigences: tuple[str, ...]
    graine: int | None = None
    #: Arguments passes a `fake_vehicule.py` (hors `--sortie`).
    arguments: tuple[str, ...] = ()
    #: Cas de base a deriver, pour les logs qu'aucune option ne produit.
    derive_de: str | None = None
    #: Segment de roue libre DECLARE, comme le ferait l'operateur avec deux
    #: marques (`segment_roue_libre`, EF-609). None = analyse aero desactivee.
    roue_libre_s: tuple[float, float] | None = None
    #: Rempli a la generation : lignes de commande reellement executees.
    _commandes: list[str] = field(default_factory=list, compare=False)

    @property
    def fichier(self) -> Path:
        return CORPUS / f"{self.nom}.bin"


#: Bornes de la roue libre du profil speedrun par defaut de `fake_vehicule.py`.
#: On les DECLARE, on ne les detecte pas : en phase A la commande des gaz n'est
#: pas une source, et toute detection automatique produirait un CdA propre et
#: faux (cf. `rapport.segment_roue_libre`).
#: On laisse 0,3 s de garde a chaque bout pour ne pas mordre sur les
#: transitoires d'entree et de sortie de segment.
#:
#: ⚠️ CALCULEES, PAS RECOPIEES. Les durees de phase de `Profil` sont derivees
#: de la physique declaree (a_max_ms2, CdA, C_rr) : les recopier en dur ici
#: les ferait mentir des que l'un de ces coefficients bouge, et le segment
#: declare mordrait alors sur le palier ou sur le freinage — donc un CdA faux
#: et propre, exactement ce que ce corpus existe pour attraper.
_PROFIL_A = fake_vehicule.Profil()
_T_COUPURE_GAZ_S = (_PROFIL_A.t_arret_initial_s + _PROFIL_A.t_lancement_s
                    + _PROFIL_A.t_palier_s)
ROUE_LIBRE_SPEEDRUN = (round(_T_COUPURE_GAZ_S + 0.3, 2),
                       round(_T_COUPURE_GAZ_S + _PROFIL_A.t_roue_libre_s - 0.3,
                             2))

CAS: tuple[Cas, ...] = (
    Cas(
        nom="nominal-speedrun",
        teste=(
            "Le cas de reference. Profil A : arret, lancement (5,5 s, crete "
            "a 12 m/s2), palier a 42 m/s, roue libre jusqu'a 4 m/s (39 s), "
            "freinage, arret. C'est le SEUL cas ou la "
            "chaine complete est exercee de bout en bout, identification "
            "aerodynamique comprise — la roue libre est la seule phase qui "
            "separe CdA de C_rr. Toute analyse qui change de resultat ici "
            "change de resultat partout."),
        exigences=("EF-609", "EF-610", "EF-612c", "EF-809b", "EX-16"),
        graine=1001,
        arguments=("--vehicule", "A"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="nominal-touring",
        teste=(
            "Profil B : palier long (20 s) et lacet ample (25 deg d'amplitude, "
            "periode 8 s). Le speedrun roule presque droit ; il ne dit donc "
            "RIEN de la tenue du cap, de l'angle de derive ni du diagramme "
            "g-g lateral. Ce cas est la seule entree du corpus qui charge "
            "l'axe lateral, et la seule qui fasse travailler le recalage de "
            "cap et ses portes."),
        exigences=("EF-606", "EF-606b", "EF-607", "EX-16"),
        graine=1002,
        arguments=("--vehicule", "B"),
    ),
    Cas(
        nom="defaut-capteur-muet-gnss",
        teste=(
            "Classe « capteur muet ». Le GNSS ne dit rien de tout le run, et "
            "le masque de sources de l'en-tete le declare absent. Verifie "
            "EX-08 : les analyses s'activent sur ce qui est REELLEMENT "
            "present, et un log sans GNSS se traite sans erreur en "
            "desactivant vitesse de pointe, instant zero, distance, "
            "aerodynamique et tours — au lieu de publier des zeros."),
        exigences=("EX-08", "ENF-306"),
        graine=1003,
        arguments=("--vehicule", "A", "--defaut", "capteur_muet=gnss",
                   "--defaut", "capteur_muet_t_s=0.0"),
    ),
    Cas(
        nom="defaut-ecretage",
        teste=(
            "Classe « ecretage ». Un pic de 25 g pendant 20 ms sature "
            "l'accelerometre a 6,0 s. Verifie EF-613 : au-dela de la pleine "
            "echelle la valeur vraie est SUPERIEURE a la valeur lue, donc "
            "toute integration couvrant l'instant est refusee et non "
            "corrigee, le drapeau Q_ECRETE remonte, et l'evenement "
            "EVT_ECRETAGE apparait dans les avertissements en tete de "
            "rapport."),
        exigences=("EF-613", "ENF-301", "ENF-306"),
        graine=1004,
        arguments=("--vehicule", "A", "--defaut", "ecretage_t_s=6.0",
                   "--defaut", "ecretage_amplitude_g=25.0",
                   "--defaut", "ecretage_duree_s=0.02"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="defaut-perte-fix",
        teste=(
            "Classe « perte de fix ». Le recepteur perd le fix 3 s a partir "
            "de 9,0 s, en plein palier, puis le retrouve. Verifie que les "
            "points a fix insuffisant sont EXCLUS des ancres au lieu d'etre "
            "moyennes, que le pourcentage exclu est annonce, et que le trou "
            "de 3 s ne se traduit pas par une interpolation silencieuse de "
            "la vitesse."),
        exigences=("EF-613", "ENF-306", "EX-08"),
        graine=1005,
        arguments=("--vehicule", "A", "--defaut", "perte_fix_t_s=9.0",
                   "--defaut", "perte_fix_duree_s=3.0"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="defaut-corruption-trame",
        teste=(
            "Classe « corruption de trame ». 5 octets sur 10 000 sont "
            "retournes d'un bit. Verifie que le CRC16 REJETTE ces trames au "
            "lieu de livrer des valeurs plausibles et fausses, que "
            "l'analyseur se resynchronise seul, et surtout ENF-306 : les "
            "trames jetees sont COMPTEES (crc_faux, resync, octets rejetes) "
            "et republiees, jamais absorbees en silence."),
        exigences=("ENF-306", "EF-501", "EF-505"),
        graine=1006,
        arguments=("--vehicule", "A",
                   "--defaut", "proba_corruption_octet=0.0005"),
    ),
    Cas(
        nom="defaut-derive-horloge",
        teste=(
            "Classe « derive d'horloge ». L'horloge du vehicule avance de "
            "500 ppm par rapport au temps vrai. Verifie que la base de temps "
            "reste monotone et coherente entre sources, et que la duree "
            "annoncee par le pied de run est bien celle du VEHICULE — pas "
            "une duree recalee en douce sur le PC. 500 ppm sur 54 s font "
            "27 ms : sous le seuil de l'oeil, au-dessus de celui qui fausse "
            "une datation de franchissement."),
        exigences=("ENF-106", "EF-207", "EF-208"),
        graine=1007,
        arguments=("--vehicule", "A", "--defaut", "derive_horloge_ppm=500.0"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="defaut-baisse-tension",
        teste=(
            "Classe « baisse de tension ». La tension chute de 300 mV/s a "
            "partir de 6,0 s, jusqu'au plancher de 2 800 mV. Verifie que la "
            "grandeur descend REELLEMENT dans les trames SYS, que "
            "l'autonomie suit, et que rien dans la chaine ne compense ni "
            "n'ecrete la mesure. EF-254 : en etat ARME aucune economie "
            "d'energie ne doit se declencher pour « sauver » le run."),
        exigences=("EF-254", "ENF-301", "EF-701"),
        graine=1008,
        arguments=("--vehicule", "A", "--defaut", "baisse_tension_t_s=6.0",
                   "--defaut", "baisse_tension_mv_par_s=300.0"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="defaut-blocs-manques",
        teste=(
            "Classe « perte d'echantillons et gigue temporelle ». 5 % des "
            "blocs inertiels ne sont jamais emis, et les horodatages portent "
            "+/-200 us de gigue. Distincte de la corruption : ici les trames "
            "sont INTEGRES, c'est l'axe des temps qui est troue. Verifie que "
            "les trous ne sont pas rebouches par interpolation et que le pied "
            "de run declare les echantillons perdus."),
        exigences=("ENF-306", "EF-207", "EF-101c"),
        graine=1009,
        arguments=("--vehicule", "A", "--defaut", "proba_bloc_manque=0.05",
                   "--defaut", "gigue_us=200"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="defaut-derive-biais-gyro",
        teste=(
            "Classe « derive de biais gyroscopique ». Le biais du gyroscope "
            "derive de 2 deg/s par seconde, soit 108 deg/s en fin de run. "
            "Aucun autre cas du corpus n'exerce l'ESTIMATION EN LIGNE DU "
            "BIAIS de l'ESKF : c'est la seule boucle du filtre qui corrige "
            "une erreur qui grandit au lieu d'une erreur qui oscille. Non "
            "estime, ce biais s'integre en une attitude fausse et "
            "parfaitement lisse — le type de resultat qui ne se voit pas."),
        exigences=("EX-16", "EF-604", "ENF-306"),
        graine=1010,
        arguments=("--vehicule", "A",
                   "--defaut", "derive_biais_degs_par_s=2.0"),
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
    Cas(
        nom="tronque-sans-pied",
        teste=(
            "LE CAS QUI DISTINGUE UNE FIN NORMALE D'UNE COUPURE "
            "D'ALIMENTATION. Le log nominal speedrun coupe net au milieu "
            "d'une trame, sans pied de run. Verifie trois choses : la trame "
            "partielle n'est JAMAIS emise (elle reste dans le tampon de "
            "l'analyseur), la coupure ne compte pas comme une corruption "
            "(crc_faux reste nul), et l'absence de pied est ANNONCEE en tete "
            "de rapport au lieu d'etre confondue avec un run court. Sans ce "
            "cas, un run interrompu se lit comme un run reussi."),
        exigences=("ENF-306", "EF-801", "EX-09"),
        derive_de="nominal-speedrun",
    ),
    Cas(
        nom="type-inconnu",
        teste=(
            "EX-02 : « un decodeur doit lire toutes les versions de format "
            ">= 1 ». Le log nominal speedrun, augmente de trames d'un type "
            "que ce decodeur ne connait pas (0x42 ordinaire et 0x8F "
            "experimental), de longueurs 0, 8 et 200 octets, inserees sur "
            "des frontieres de trames — y compris AVANT l'en-tete de run et "
            "APRES le pied. Aucun octet du flux d'origine n'est modifie : "
            "`replay.py` peut donc exiger que le decodage des trames CONNUES "
            "soit RIGOUREUSEMENT identique a celui du cas nominal. C'est "
            "l'exigence qui garantit qu'une evolution du protocole ne rendra "
            "jamais un log anterieur illisible."),
        exigences=("EX-02", "EX-01", "EF-951"),
        derive_de="nominal-speedrun",
        roue_libre_s=ROUE_LIBRE_SPEEDRUN,
    ),
)


# ===========================================================================
#  Generation
# ===========================================================================

def sha256(chemin: Path) -> str:
    h = hashlib.sha256()
    with chemin.open("rb") as f:
        for bloc in iter(lambda: f.read(1 << 20), b""):
            h.update(bloc)
    return h.hexdigest()


def _texte_commande(argv: list[str]) -> str:
    """Ligne de commande lisible, relative a `software/`."""
    propre = []
    for a in argv:
        if a == PYTHON:
            propre.append("python")
        elif a.startswith(str(RACINE_SOFTWARE)):
            propre.append(str(Path(a).relative_to(RACINE_SOFTWARE)))
        else:
            propre.append(a)
    return " ".join(propre)


def _executer(argv: list[str]) -> str:
    """Execute et rend la ligne de commande telle qu'elle a tourne."""
    r = subprocess.run(argv, cwd=str(RACINE_SOFTWARE),
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(
            f"echec de {_texte_commande(argv)} :\n{r.stdout}\n{r.stderr}")
    return _texte_commande(argv)


def generer(cas_demandes: tuple[str, ...] = ()) -> dict:
    CORPUS.mkdir(parents=True, exist_ok=True)
    par_nom = {c.nom: c for c in CAS}
    entrees: dict[str, dict] = {}

    for cas in CAS:
        if cas_demandes and cas.nom not in cas_demandes:
            continue
        commandes: list[str] = []

        if cas.derive_de is None:
            argv = [PYTHON, str(RACINE_SOFTWARE / "sim" / "fake_vehicule.py"),
                    "--sortie", str(cas.fichier),
                    "--graine", str(cas.graine), *cas.arguments]
            commandes.append(_executer(argv))
            detail: dict = {}
        else:
            source = par_nom[cas.derive_de].fichier
            if not source.exists():
                raise RuntimeError(
                    f"{cas.nom} derive de {cas.derive_de}, absent du corpus")
            outil = str(RACINE_SOFTWARE / "sim" / "generer_corpus.py")

            if cas.nom == "tronque-sans-pied":
                # ⚠️ L'offset est CALCULE ici puis FIGE dans le manifeste : la
                # commande republiee est rejouable telle quelle, sans dependre
                # de la taille du fichier source au moment ou on la relit.
                n = offset_troncature(source.read_bytes(), 0.618)
                argv = [PYTHON, outil, "tronquer",
                        "--entree", str(source), "--sortie", str(cas.fichier),
                        "--octets", str(n)]
                commandes.append(_executer(argv))
                detail = {"octets_gardes": n,
                          "octets_source": source.stat().st_size}
            elif cas.nom == "type-inconnu":
                argv = [PYTHON, outil, "type-inconnu",
                        "--entree", str(source), "--sortie", str(cas.fichier),
                        "--periode", "137"]
                commandes.append(_executer(argv))
                detail = {"trames_inconnues_inserees":
                          _compter_inconnues(cas.fichier),
                          "types_injectes": [hex(t) for t in TYPES_INCONNUS]}
            else:
                raise RuntimeError(f"cas derive sans recette : {cas.nom}")

        entrees[cas.nom] = {
            "fichier": cas.fichier.name,
            "graine": cas.graine,
            "derive_de": cas.derive_de,
            "commandes": commandes,
            "teste": cas.teste,
            "exigences": list(cas.exigences),
            "roue_libre_declaree_s": (list(cas.roue_libre_s)
                                      if cas.roue_libre_s else None),
            "octets": cas.fichier.stat().st_size,
            "sha256": sha256(cas.fichier),
            **detail,
        }
        print(f"  {cas.nom:26s} {entrees[cas.nom]['octets']:>9d} o  "
              f"{entrees[cas.nom]['sha256'][:16]}")

    if cas_demandes and MANIFESTE.exists():
        ancien = json.loads(MANIFESTE.read_text(encoding="utf-8"))
        ancien["cas"].update(entrees)
        entrees = ancien["cas"]

    manifeste = {
        "format": 1,
        "produit_par": "sim/generer_corpus.py",
        "python": f"{sys.version_info.major}.{sys.version_info.minor}."
                  f"{sys.version_info.micro}",
        "note": ("Chaque ligne de `commandes` est celle qui a REELLEMENT "
                 "tourne, executee depuis software/. A graine egale, "
                 "fake_vehicule.py rend le meme flux octet pour octet."),
        "cas": {nom: entrees[nom] for nom in (c.nom for c in CAS)
                if nom in entrees},
    }
    MANIFESTE.write_text(
        json.dumps(manifeste, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8")
    return manifeste


def _compter_inconnues(chemin: Path) -> int:
    """Compte les trames de type inconnu d'un log, par le decodeur C."""
    analyseur = protocole.Analyseur()
    n = 0
    with chemin.open("rb") as f:
        while (bloc := f.read(1 << 16)):
            for _, resultat in analyseur.alimenter(bloc):
                if resultat == protocole.TYPE_INCONNU:
                    n += 1
    return n


# ===========================================================================
#  Ligne de commande
# ===========================================================================

def principal(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Fabrique le corpus de non-regression (CDC EX-09)")
    sous = ap.add_subparsers(dest="commande")

    p = sous.add_parser("generer", help="regenere le corpus et le manifeste")
    p.add_argument("--cas", nargs="*", default=[],
                   help="ne regenerer que ces cas")

    p = sous.add_parser("tronquer", help="coupe un log a N octets")
    p.add_argument("--entree", type=Path, required=True)
    p.add_argument("--sortie", type=Path, required=True)
    p.add_argument("--octets", type=int, required=True)

    p = sous.add_parser("type-inconnu",
                        help="intercale des trames de type inconnu (EX-02)")
    p.add_argument("--entree", type=Path, required=True)
    p.add_argument("--sortie", type=Path, required=True)
    p.add_argument("--periode", type=int, default=137)

    p = sous.add_parser("lister", help="affiche le mandat de chaque cas")

    a = ap.parse_args(argv)

    if a.commande == "tronquer":
        n = tronquer(a.entree, a.sortie, a.octets)
        print(f"{a.sortie} — {n} octets gardes sur {a.entree.stat().st_size}")
        return 0
    if a.commande == "type-inconnu":
        n = injecter_type_inconnu(a.entree, a.sortie, a.periode)
        print(f"{a.sortie} — {n} trames de type inconnu inserees")
        return 0
    if a.commande == "lister":
        for cas in CAS:
            print(f"\n{cas.nom}  [{', '.join(cas.exigences)}]\n  {cas.teste}")
        return 0

    demandes = tuple(getattr(a, "cas", []) or ())
    print("corpus de non-regression — CDC EX-09")
    generer(demandes)
    print(f"manifeste : {MANIFESTE.relative_to(RACINE_SOFTWARE)}")
    return 0


if __name__ == "__main__":
    sys.exit(principal())
