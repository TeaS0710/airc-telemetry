#!/usr/bin/env python3
"""Confronte le decodeur COBS du PC a l'implementation C de reference.

⚠️ POURQUOI CE FICHIER EXISTE, ET POURQUOI IL A FAILLI NE JAMAIS EXISTER.

`pc/cobs.py` affirme, dans sa propre docstring :

    « CE DECODEUR EST UNE TRANSCRIPTION, PAS UNE REECRITURE. [...] Toute
      divergence entre les deux serait exactement le genre de defaut que ce
      projet combat : deux implementations d'un meme contrat qui derivent
      l'une de l'autre sans que rien ne le dise. `pc/test_cobs.py` les
      confronte sur les memes vecteurs. »

Cette derniere phrase etait FAUSSE au moment ou elle a ete ecrite, le
2 septembre 2026 : le fichier n'existait pas. C'est la batterie unifiee
(`make verifier`) qui l'a signale, en refusant de compter un module comme
verifie sans le dire. Une affirmation fausse dans un commentaire est de la
meme famille qu'une valeur fausse d'apparence juste : elle se croit.

CE QUE CE BANC PROUVE : que `pc/cobs.py` et `firmware/sol/src/cobs.cpp`
rendent EXACTEMENT les memes blocs et EXACTEMENT les memes compteurs de rejet,
sur les memes octets — y compris sur des entrees hostiles, tronquees ou
corrompues (CDC EF-505, ENF-304). Le C est compile ici meme : il ne depend ni
d'Arduino ni de FreeRTOS, ce qui est precisement la raison pour laquelle il a
ete ecrit ainsi.

CE QUE CE BANC NE PROUVE PAS : que le format est le bon. Il prouve que les
deux implementations sont d'accord. Si elles se trompaient de la meme facon,
il resterait vert — c'est la limite de tout test differentiel, et elle est
dite ici plutot que sous-entendue.
"""

from __future__ import annotations

import ctypes
import random
import subprocess
import sys
import tempfile
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent
SOURCE_C = RACINE / "firmware" / "sol" / "src" / "cobs.cpp"

sys.path.insert(0, str(RACINE / "pc"))
import cobs  # noqa: E402


BLOC_MAX = 300


class _Decodeur(ctypes.Structure):
    """Miroir exact de AircCobsDecodeur (firmware/sol/src/cobs.h).

    ⚠️ L'ordre et les types des champs sont recopies a la main. Si la
    structure C change, ce banc lira n'importe quoi. Le controle ci-dessous
    (`_verifier_disposition`) confronte donc la taille vue par ctypes a celle
    que le C rapporte lui-meme, au lieu de la supposer.
    """

    _fields_ = [
        ("bloc", ctypes.c_uint8 * BLOC_MAX),
        ("remplissage", ctypes.c_size_t),
        ("code", ctypes.c_uint8),
        ("reste", ctypes.c_uint8),
        ("debut_groupe", ctypes.c_bool),
        ("bloc_perdu", ctypes.c_bool),
        ("nb_blocs_livres", ctypes.c_uint32),
        ("nb_blocs_trop_longs", ctypes.c_uint32),
        ("nb_blocs_malformes", ctypes.c_uint32),
        ("nb_octets_rejetes", ctypes.c_uint32),
    ]


_RAPPEL = ctypes.CFUNCTYPE(None, ctypes.POINTER(ctypes.c_uint8),
                           ctypes.c_size_t, ctypes.c_void_p)


def _compiler(repertoire: Path):
    """Compile la reference C en bibliotheque partagee, avec les gardes.

    On compile avec les memes exigences que le reste du projet : -Werror et
    les desinfecteurs. Un decodeur qui lit une entree hostile doit etre PROUVE
    sans depassement, pas seulement « sembler correct ».
    """
    biblio = repertoire / "libcobs.so"
    aide = repertoire / "aide.c"
    # Le C++ de reference n'expose pas la taille de sa structure ; on la lui
    # demande, plutot que de la deduire de notre propre miroir.
    aide.write_text(
        '#include "cobs.h"\n'
        'extern "C" size_t airc_cobs_taille_etat(void) {\n'
        '    return sizeof(AircCobsDecodeur);\n'
        '}\n',
        encoding="ascii")
    # ⚠️ UBSan SEUL, ET IL FAUT DIRE POURQUOI PLUTOT QUE DE LAISSER CROIRE
    # QUE LES DEUX TOURNENT. ASan refuse de fonctionner dans une bibliotheque
    # chargee par dlopen sans etre pre-charge :
    #     « ASan runtime does not come first in initial library list »
    # Le contourner par LD_PRELOAD ferait dependre ce banc du chemin exact de
    # la bibliotheque ASan de la machine, ce qui est une fragilite pire que le
    # manque. UBSan, lui, fonctionne en bibliotheque partagee et couvre les
    # debordements arithmetiques, les decalages invalides et les acces
    # desalignes. `-fno-sanitize-recover=all` fait ECHOUER au premier ecart au
    # lieu de l'imprimer et de continuer.
    # ⚠️ CE QUI RESTE DONC NON COUVERT ICI : les depassements de tampon, qui
    # sont precisement ce qu'ASan attrape le mieux. Ils le sont ailleurs — le
    # banc sol `test_cobs` (firmware/sol/tests/) compile ce meme fichier en
    # executable avec ASan actif. Ce banc-ci prouve l'ACCORD des deux
    # implementations ; celui-la prouve la surete memoire du C.
    fait = subprocess.run(
        ["g++", "-std=c++17", "-O1", "-fPIC", "-shared",
         "-Wall", "-Wextra", "-Werror",
         "-fsanitize=undefined", "-fno-sanitize-recover=all",
         "-I", str(SOURCE_C.parent),
         str(SOURCE_C), str(aide), "-o", str(biblio)],
        capture_output=True, text=True)
    if fait.returncode != 0:
        raise SystemExit(
            "la reference C ne compile pas — le banc ne peut RIEN affirmer :\n"
            + fait.stdout + fait.stderr)
    return ctypes.CDLL(str(biblio))


class RefC:
    """Le decodeur de reference, vu depuis Python."""

    def __init__(self, lib):
        self._lib = lib
        self.etat = _Decodeur()
        lib.airc_cobs_decodeur_init(ctypes.byref(self.etat))

    def alimenter(self, octets: bytes) -> list[bytes]:
        livres: list[bytes] = []

        def rappel(bloc, n, _ctx):
            livres.append(bytes(bloc[i] for i in range(n)))

        tampon = (ctypes.c_uint8 * max(1, len(octets)))(*octets)
        self._lib.airc_cobs_decodeur_alimenter(
            ctypes.byref(self.etat), tampon, ctypes.c_size_t(len(octets)),
            _RAPPEL(rappel), None)
        return livres

    def compteurs(self) -> tuple[int, int, int, int]:
        e = self.etat
        return (e.nb_blocs_livres, e.nb_blocs_malformes,
                e.nb_blocs_trop_longs, e.nb_octets_rejetes)


def _py_compteurs(d: cobs.DecodeurCobs) -> tuple[int, int, int, int]:
    s = d.stats
    return (s.blocs_livres, s.blocs_malformes, s.blocs_trop_longs,
            s.octets_rejetes)


# ---------------------------------------------------------------------------
#  Le banc
# ---------------------------------------------------------------------------

_ECHECS: list[str] = []
_VERIFS = 0


def verif(condition: bool, libelle: str, detail: str = "") -> None:
    global _VERIFS
    _VERIFS += 1
    if condition:
        print(f"[  ok  ] {libelle}")
    else:
        print(f"[ ECHEC] {libelle}")
        if detail:
            print(f"         {detail}")
        _ECHECS.append(libelle)


def confronter(lib, octets: bytes, libelle: str, decoupe: int = 0) -> None:
    """Passe les memes octets aux deux decodeurs et exige l'egalite stricte.

    `decoupe` alimente par morceaux de cette taille : les frontieres de blocs
    ne coincident jamais avec les lectures d'un port serie, et un decodeur qui
    ne serait juste que sur un flux d'un seul tenant serait faux en service.
    """
    ref, py = RefC(lib), cobs.DecodeurCobs()
    if decoupe > 0:
        morceaux = [octets[i:i + decoupe] for i in range(0, len(octets), decoupe)] or [b""]
    else:
        morceaux = [octets]

    blocs_ref: list[bytes] = []
    blocs_py: list[bytes] = []
    for m in morceaux:
        blocs_ref.extend(ref.alimenter(m))
        blocs_py.extend(py.alimenter(m))

    memes_blocs = blocs_ref == blocs_py
    memes_compteurs = ref.compteurs() == _py_compteurs(py)
    verif(memes_blocs and memes_compteurs, libelle,
          f"C   : blocs={[b.hex() for b in blocs_ref][:4]} compteurs={ref.compteurs()}\n"
          f"         py  : blocs={[b.hex() for b in blocs_py][:4]} compteurs={_py_compteurs(py)}\n"
          f"         entree ({len(octets)} o) : {octets[:48].hex(' ')}")


def main() -> int:
    print("=" * 74)
    print("  pc/cobs.py confronte a firmware/sol/src/cobs.cpp")
    print("=" * 74)

    with tempfile.TemporaryDirectory() as rep:
        lib = _compiler(Path(rep))

        taille_c = lib.airc_cobs_taille_etat
        taille_c.restype = ctypes.c_size_t
        verif(ctypes.sizeof(_Decodeur) == taille_c(),
              "la structure d'etat vue par ctypes a la taille que le C annonce",
              f"ctypes={ctypes.sizeof(_Decodeur)} C={taille_c()}")

        # --- aller-retour : ce que l'encodeur Python produit se relit ------
        for charge in (b"", b"\x00", b"\x00\x00", b"\x01",
                       b"bonjour", b"avec\x00des\x00zeros",
                       bytes(range(1, 255)), bytes(254), bytes(255),
                       bytes(BLOC_MAX), bytes(BLOC_MAX + 1)):
            confronter(lib, cobs.encoder(charge),
                       f"aller-retour, charge de {len(charge)} octet(s)")

        # --- flux hostiles : c'est le vrai contrat (EF-505) ----------------
        hostiles = [
            (b"", "flux vide"),
            (b"\x00", "delimiteur seul"),
            (b"\x00\x00\x00", "trois delimiteurs de suite"),
            (b"\x05ab\x00", "un groupe annonce plus long qu'il n'est"),
            (b"\x02a", "flux tronque, jamais termine"),
            (b"\xffabc\x00", "code 255 sans les 254 octets promis"),
            (b"\x01" * 400 + b"\x00", "bloc bien plus long que la borne"),
            (b"\x02a\x00\x02b\x00", "deux blocs minuscules colles"),
            (cobs.encoder(b"bon")[:-1] + cobs.encoder(b"suivant"),
             "delimiteur manquant entre deux blocs"),
        ]
        for octets, libelle in hostiles:
            confronter(lib, octets, f"entree hostile : {libelle}")

        # --- decoupage : les frontieres ne tombent jamais bien -------------
        flux = b"".join(cobs.encoder(bytes([i % 251]) * (i % 40 + 1))
                        for i in range(25))
        for taille in (1, 2, 3, 7, 64, 4096):
            confronter(lib, flux, f"meme flux alimente par morceaux de {taille} o",
                       decoupe=taille)

        # --- aleatoire : la ou personne n'a pense -------------------------
        alea = random.Random(20260902)
        for essai in range(400):
            n = alea.randrange(0, 600)
            octets = bytes(alea.randrange(0, 256) for _ in range(n))
            ref, py = RefC(lib), cobs.DecodeurCobs()
            taille = alea.choice((1, 5, 17, 128, 1024))
            br, bp = [], []
            for i in range(0, max(1, len(octets)), taille):
                m = octets[i:i + taille]
                br.extend(ref.alimenter(m))
                bp.extend(py.alimenter(m))
            if br != bp or ref.compteurs() != _py_compteurs(py):
                verif(False, f"flux aleatoire #{essai}",
                      f"C={ref.compteurs()} py={_py_compteurs(py)}\n"
                      f"         entree : {octets.hex(' ')}")
                break
        else:
            verif(True, "400 flux aleatoires (jusqu'a 600 o, decoupes varies)")

    print("=" * 74)
    print(f"  {_VERIFS} verifications · {len(_ECHECS)} ECHEC(S)")
    print("=" * 74)
    if _ECHECS:
        for e in _ECHECS:
            print(f"  - {e}")
        return 1
    print("Les deux implementations rendent les memes blocs et les memes "
          "compteurs.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
