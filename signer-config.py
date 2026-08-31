#!/usr/bin/env python3
"""Signe un fichier .cfg avec son CRC32 — appele par preparer-sd.sh.

⚠️ CE FICHIER N'IMPLEMENTE RIEN. Il appelle `signer_cfg` et `empreinte_cfg`
de `pc/analyse/terrain.py`, qui font autorite parce que ce sont elles que le
VERIFICATEUR emploie.

Reecrire ici une canonicalisation « equivalente » serait une seconde source de
verite, donc une derive garantie — et un firmware qui refuse d'armer sur une
carte pourtant saine. C'est exactement ce qui est arrive le 5 aout 2026 :
une reimplementation de trois lignes a produit un CRC de 507 777 829 la ou le
verificateur en calculait 2 680 437 008.

Usage :  signer-config.py <fichier.cfg>
Ecrit le fichier signe en place, imprime le CRC32 en decimal.
"""

import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "pc" / "analyse"))

import terrain  # noqa: E402


def principal(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage : signer-config.py <fichier.cfg>", file=sys.stderr)
        return 2

    chemin = Path(argv[1])
    if not chemin.is_file():
        print(f"ERREUR : {chemin} introuvable", file=sys.stderr)
        return 2

    signe = terrain.signer_cfg(chemin.read_text(encoding="utf-8"))
    chemin.write_text(signe, encoding="utf-8")
    print(terrain.empreinte_cfg(signe))
    return 0


if __name__ == "__main__":
    sys.exit(principal(sys.argv))
