#!/usr/bin/env python3
"""Confronte la disposition memoire REELLE du C a ce que cffi declare.

======================================================================
POURQUOI CE FICHIER EXISTE
======================================================================

`pc/protocole.py` charge `libairc.so` en mode **ABI** : il ne compile rien, il
declare a la main, dans un `ffi.cdef(...)`, la forme des structures du noyau C.
Ces declarations sont une SECONDE SOURCE DE VERITE.

⚠️ En mode ABI, un decalage ne leve AUCUNE erreur. cffi ne compare rien : il
applique la disposition qu'on lui a decrite a de la memoire produite par une
autre disposition, et rend des entiers. Pas d'exception, pas de segfault dans
le cas courant — des VALEURS FAUSSES, presentees comme justes. C'est exactement
le defaut que ce projet combat, et il vivait au coeur meme du mecanisme cense
le rendre impossible.

Ce n'est pas theorique. En aout 2026, huit compteurs (defaut D9) ont ete
ajoutes a `AircPiedRun` cote C sans l'etre cote Python : la structure valait
**48 octets en C et 16 en Python**. Rien n'a echoue. Le decodeur PC lisait
`duree_us` et `nb_trames_ecrites` a la bonne place, puis n'importe quoi
au-dela — et l'aurait fait pour toujours.

CE QUE CE BANC FAIT
  1. il extrait de `pc/protocole.py` la liste des structures declarees a cffi ;
  2. il ecrit, compile et execute un petit programme C qui imprime le `sizeof`
     de chaque structure et l'`offsetof` + le `sizeof` de CHAQUE champ, en
     incluant les vrais en-tetes de `firmware/commun/` ;
  3. il confronte ces chiffres a ceux que cffi calcule depuis sa declaration ;
  4. il ECHOUE en nommant la structure, le champ, et les deux valeurs.

Il verifie aussi les TAILLES DE CHARGE SUR LE FIL (CDC EX-02) : la disposition
memoire et la serialisation sont deux choses differentes, et c'est la seconde
qui rend un log ancien lisible ou non.

USAGE
    software/.venv/bin/python pc/test_tailles.py
Sortie : 0 si tout concorde, 1 sinon.
"""

from __future__ import annotations

import re
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import protocole  # noqa: E402  (apres l'ajustement de sys.path)

RACINE = Path(__file__).resolve().parent.parent
COMMUN = RACINE / "firmware" / "commun"

#: En-tetes qui, ensemble, definissent tout ce que `protocole.py` declare.
ENTETES = ("airc_trames.h", "airc_plausibilite.h", "airc_estimateur.h")

#: Nombre de structures attendu, a la louche. Sert de garde-fou a l'extraction
#: par expression reguliere : si elle cesse de fonctionner, un banc qui ne
#: verifie plus RIEN passerait en silence — le pire des resultats possibles.
MIN_STRUCTURES = 10


# ===========================================================================
#  1. Ce que Python declare
# ===========================================================================

def structures_declarees() -> list[str]:
    """Noms des structures du `ffi.cdef` de `protocole.py`, dans l'ordre.

    Lues dans le TEXTE de protocole.py plutot que recopiees ici : une
    quatrieme liste a tenir a jour serait une quatrieme occasion de deriver.
    """
    source = (Path(protocole.__file__)).read_text(encoding="utf-8")
    debut = source.index("ffi.cdef(")
    fin = source.index('"""\n)', debut)
    cdef = source[debut:fin]
    noms = re.findall(r"\}\s*(Airc\w+)\s*;", cdef)
    vus: list[str] = []
    for n in noms:
        if n not in vus:
            vus.append(n)
    return vus


def champs_declares(nom: str) -> list[tuple[str, int, int]]:
    """(champ, offset, taille) tels que cffi les calcule pour `nom`."""
    resultat = []
    for champ, descr in protocole.ffi.typeof(nom).fields:
        resultat.append((champ, descr.offset,
                         protocole.ffi.sizeof(descr.type)))
    return resultat


# ===========================================================================
#  2. Ce que le C dit vraiment
# ===========================================================================

def _programme_c(plan: dict[str, list[str]]) -> str:
    lignes = [
        "/* Genere par pc/test_tailles.py — ne pas editer, ne pas versionner. */",
        "#include <stdio.h>",
        "#include <stddef.h>",
    ]
    lignes += [f'#include "{h}"' for h in ENTETES]
    lignes.append("int main(void) {")
    for struct, champs in plan.items():
        lignes.append(
            f'    printf("S|{struct}||%zu\\n", sizeof({struct}));')
        for champ in champs:
            # sizeof(((T *)0)->champ) : marche pour un tableau, une union
            # anonyme ou un scalaire, sans avoir a nommer le type du champ.
            lignes.append(
                f'    printf("C|{struct}|{champ}|%zu|%zu\\n", '
                f'offsetof({struct}, {champ}), '
                f'sizeof(((({struct} *)0)->{champ})));')
    lignes.append("    return 0;")
    lignes.append("}")
    return "\n".join(lignes) + "\n"


def mesurer_en_c(plan: dict[str, list[str]]) -> tuple[dict, dict, str]:
    """Compile et execute le programme temoin.

    Rend ({struct: taille}, {(struct, champ): (offset, taille)}, diagnostic).
    `diagnostic` est vide si tout s'est bien passe ; sinon il porte la sortie
    du compilateur — qui nomme deja la structure et le champ fautifs.
    """
    with tempfile.TemporaryDirectory(prefix="airc_tailles_") as tmp:
        src = Path(tmp) / "temoin.c"
        exe = Path(tmp) / "temoin"
        src.write_text(_programme_c(plan), encoding="utf-8")

        compilation = subprocess.run(
            ["cc", "-std=c99", "-Wall", "-Wextra", "-I", str(COMMUN),
             str(src), "-o", str(exe)],
            capture_output=True, text=True)
        if compilation.returncode != 0:
            return {}, {}, compilation.stderr.strip()

        execution = subprocess.run([str(exe)], capture_output=True, text=True)
        if execution.returncode != 0:
            return {}, {}, execution.stderr.strip()

    tailles: dict[str, int] = {}
    champs: dict[tuple[str, str], tuple[int, int]] = {}
    for ligne in execution.stdout.splitlines():
        morceaux = ligne.split("|")
        if morceaux[0] == "S":
            tailles[morceaux[1]] = int(morceaux[3])
        elif morceaux[0] == "C":
            champs[(morceaux[1], morceaux[2])] = (int(morceaux[3]),
                                                  int(morceaux[4]))
    return tailles, champs, ""


# ===========================================================================
#  3. Tailles de charge SUR LE FIL — CDC EX-02
#
#  ⚠️ Different de la disposition memoire. Un champ peut bouger en memoire sans
#  consequence ; changer la taille d'une charge deja emise rend illisibles tous
#  les logs anterieurs. Ces valeurs sont GELEES : les modifier ici pour faire
#  taire le banc, c'est casser la lecture des logs deja ecrits.
#
#  La regle qui les protege est ecrite en tete de `airc_trames.h` : on fait
#  grandir ce protocole en AJOUTANT DES TYPES, jamais en faisant grossir une
#  charge existante.
# ===========================================================================

CHARGES_GELEES: dict[str, tuple[int, int]] = {
    # nom lisible : (type, taille de charge en octets)
    "HDR":       (protocole.T_HDR,       62),
    "INCERT":    (protocole.T_INCERT,     6),   # CDC EF-613
    "PIED":      (protocole.T_PIED,      16),   # ⚠️ 16. Voir D9.
    "DIAG":      (protocole.T_DIAG,      36),
    "BATTEMENT": (protocole.T_BATTEMENT, 32),
    "GNSS":      (protocole.T_GNSS,      42),
    "ENV":       (protocole.T_ENV,       16),
    "SYS":       (protocole.T_SYS,       16),
    "EVT":       (protocole.T_EVT,       20),
}


# ===========================================================================
#  4. Banc
# ===========================================================================

class Bilan:
    def __init__(self) -> None:
        self.reussis = 0
        self.echecs: list[str] = []

    def exiger(self, condition: bool, message: str) -> None:
        if condition:
            self.reussis += 1
        else:
            self.echecs.append(message)


def executer() -> Bilan:
    bilan = Bilan()

    noms = structures_declarees()
    print(f"structures declarees a cffi dans protocole.py : {len(noms)}")
    if len(noms) < MIN_STRUCTURES:
        bilan.echecs.append(
            f"extraction des structures cassee : {len(noms)} trouvee(s), "
            f"au moins {MIN_STRUCTURES} attendues. ⚠️ Un banc qui ne verifie "
            f"plus rien passerait en silence — c'est pire qu'un banc absent.")
        return bilan

    plan = {nom: [c for c, _, _ in champs_declares(nom)] for nom in noms}
    nb_champs = sum(len(v) for v in plan.values())
    print(f"champs a confronter : {nb_champs}")

    tailles_c, champs_c, diagnostic = mesurer_en_c(plan)
    if diagnostic:
        bilan.echecs.append(
            "le programme temoin en C n'a pas pu etre construit ou execute. "
            "Un champ declare cote Python n'existe peut-etre pas cote C — le "
            "compilateur nomme lequel :\n" + _indenter(diagnostic))
        return bilan

    print()
    for nom in noms:
        taille_py = protocole.ffi.sizeof(nom)
        taille_c = tailles_c.get(nom)
        bilan.exiger(
            taille_c == taille_py,
            f"{nom} : sizeof = {taille_c} octets en C, {taille_py} octets "
            f"dans la declaration cffi de protocole.py. "
            f"⚠️ En mode ABI ce decalage ne leve rien : le decodeur PC lirait "
            f"du faux, en silence.")

        ecarts = 0
        for champ, offset_py, taille_champ_py in champs_declares(nom):
            mesure = champs_c.get((nom, champ))
            if mesure is None:
                bilan.echecs.append(
                    f"{nom}.{champ} : le programme temoin n'a rien rendu pour "
                    f"ce champ")
                ecarts += 1
                continue
            offset_c, taille_champ_c = mesure
            if offset_c != offset_py:
                bilan.echecs.append(
                    f"{nom}.{champ} : offsetof = {offset_c} en C, "
                    f"{offset_py} dans la declaration cffi")
                ecarts += 1
            else:
                bilan.reussis += 1
            if taille_champ_c != taille_champ_py:
                bilan.echecs.append(
                    f"{nom}.{champ} : sizeof du champ = {taille_champ_c} en C, "
                    f"{taille_champ_py} dans la declaration cffi")
                ecarts += 1
            else:
                bilan.reussis += 1

        etat = "OK " if (ecarts == 0 and taille_c == taille_py) else "ECART"
        print(f"  [{etat}] {nom:<20} {taille_c!s:>5} o · "
              f"{len(plan[nom]):>2} champ(s)")

    # --- charges sur le fil — CDC EX-02 -----------------------------------
    print()
    for nom, (type_trame, attendu) in CHARGES_GELEES.items():
        obtenu = protocole.lib.airc_taille_charge_attendue(type_trame)
        bilan.exiger(
            obtenu == attendu,
            f"charge de la trame {nom} (type 0x{type_trame:02X}) : "
            f"{obtenu} octets sur le fil, {attendu} attendus. "
            f"⚠️ CDC EX-02 — une charge deja emise ne change pas de taille : "
            f"tout log anterieur devient illisible. On ajoute un TYPE, pas un "
            f"champ (voir la regle en tete de airc_trames.h).")
        print(f"  [{'OK ' if obtenu == attendu else 'ECART'}] charge {nom:<12} "
              f"{obtenu:>3} o sur le fil")

    # Un aller-retour reel, pas seulement la table : la table pourrait mentir.
    t = protocole.nouvelle_trame()
    t.type = protocole.T_PIED
    t.u.pied.duree_us = 53952433
    t.u.pied.nb_trames_ecrites = 8206
    t.u.pied.fin_normale = 1
    octets = protocole.encoder_trame(t)
    bilan.exiger(
        octets[3] == 16,
        f"le pied de run serialise annonce {octets[3]} octets de charge et non "
        f"16 : la table de tailles et la serialisation ont diverge")

    a = protocole.Analyseur()
    recoltees = a.alimenter(octets)
    bilan.exiger(
        len(recoltees) == 1 and recoltees[0][1] == protocole.OK,
        "un pied de run de 16 octets doit se decoder sans erreur")
    if recoltees and recoltees[0][1] == protocole.OK:
        pied = recoltees[0][0]
        bilan.exiger(pied["duree_us"] == 53952433 and pied["nb_trames"] == 8206,
                     f"les valeurs du pied ne survivent pas a l'aller-retour : "
                     f"{pied}")

    # --- charges RADIO — defaut D2 -----------------------------------------
    # ⚠️ CHAUD et FROID ne sont PAS dans CHARGES_GELEES : leur charge est libre
    # dans le protocole (`airc_taille_charge_attendue` rend 0). Leur taille est
    # pourtant ce qui decide si la cadence d'EF-302 tient sous EF-304 : un
    # paquet CHAUD de 50 o demandait 68,7 % du canal pour 50 % accordes. Elle
    # est donc verifiee ici, sur la SERIALISATION reelle, et non sur une table.
    print()
    for nom, taille, serialiser, structure in (
            ("CHAUD", 16, protocole.lib.airc_serialiser_chaud, "AircChaud *"),
            ("FROID", 25, protocole.lib.airc_serialiser_froid, "AircFroid *")):
        v = protocole.ffi.new(structure)
        tampon = protocole.ffi.new("uint8_t[64]")
        n = serialiser(v, tampon, 64)
        bilan.exiger(
            n == taille,
            f"charge {nom} : {n} octets serialises, {taille} attendus. "
            f"⚠️ Defaut D2 — le budget d'antenne des trois modes est calcule "
            f"sur cette taille (radio.cpp, radio_cadences_defaut). La changer "
            f"sans refaire le calcul refait tomber la cadence d'etat.")
        paquet = 6 + n + 2
        print(f"  [{'OK ' if n == taille else 'ECART'}] charge {nom:<12} "
              f"{n:>3} o sur le fil, paquet radio {paquet} o")
    bilan.exiger(
        6 + 16 + 2 <= 29,
        "le paquet CHAUD doit tenir sous 29 octets (phase-0 §3.1 D2)")

    return bilan


def _indenter(texte: str) -> str:
    return "\n".join("      " + l for l in texte.splitlines())


def main() -> int:
    print("=" * 74)
    print("  Disposition memoire : le C contre la declaration cffi")
    print("  ⚠️ En mode ABI, un decalage ne leve rien — il lit du faux.")
    print("=" * 74)
    print()

    bilan = executer()

    print()
    print("=" * 74)
    if bilan.echecs:
        print(f"  {len(bilan.echecs)} ECART(S) — {bilan.reussis} verification(s) "
              f"passees")
        print("=" * 74)
        for e in bilan.echecs:
            print("\n  · " + e.replace("\n", "\n    "))
        print()
        print("⚠️ Ne pas realigner protocole.py sans se demander D'ABORD si le "
              "changement cote C\n   etait licite : faire grossir une charge "
              "existante viole EX-02.")
        return 1

    print(f"  {bilan.reussis} verifications · 0 ECART")
    print("=" * 74)
    print("La declaration cffi de protocole.py decrit exactement les "
          "structures du C.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
