#!/usr/bin/env python3
"""Genere un terrain LIBRE a partir d'une position MESUREE par la carte.

⚠️ POURQUOI CET OUTIL EXISTE — LE CERCLE DE LA QUESTION Q14.
`proposer_terrain()` (EF-907) construit un terrain a partir d'un log : « on
roule une fois, le PC propose, l'operateur ajuste ». Mais l'armement exige un
terrain AVANT de pouvoir rouler :

    terrain_charge -> position_dans_terrain -> fix_gnss_suffisant

On ne peut donc pas enregistrer la trace qui servirait a proposer le terrain.
C'est exactement la question Q14 laissee ouverte par `inventaire.md`
(« terrain-LIBRE.cfg : versionne ou genere a la premiere mise en route ? »).
Cet outil tranche pour la seconde option : GENERE, et genere A PARTIR D'UNE
MESURE.

⚠️ AUCUNE COORDONNEE N'EST INVENTEE ICI. Le centre du terrain vient du fix du
recepteur, lu sur la console de la carte. Sans fix, l'outil REFUSE d'ecrire
plutot que de proposer un point plausible : un terrain fabrique servirait
ensuite a juger la position du vehicule, et ce serait exactement la valeur
fausse d'apparence juste que ce projet combat.

Le terrain produit est deliberement PERMISSIF — axe long, couloir large — parce
qu'il n'a qu'un role : autoriser le premier roulage. Le vrai terrain se
construit ensuite depuis la trace, avec `proposer_terrain()`.

Usage :
    ./preparer-terrain.py --port /dev/ttyACM1 --sortie /media/$USER/sd/config/terrain.cfg
    ./preparer-terrain.py --lat-udeg 37566500 --lon-udeg 126977900 --sortie ...
"""

import argparse
import math
import re
import sys
import time
from pathlib import Path

RACINE = Path(__file__).resolve().parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "pc" / "analyse"))
import terrain as mod_terrain  # noqa: E402

#: Demi-longueur de l'axe et demi-largeur du couloir, en metres. Volontairement
#: grandes : ce terrain n'a pas vocation a delimiter quoi que ce soit, seulement
#: a ne rien interdire pendant le premier roulage.
DEMI_AXE_M     = 2000.0
DEMI_COULOIR_M = 2000.0

#: 1 microdegre de latitude vaut ~0,1111 m ; en longitude il faut diviser par
#: cos(latitude). Sources : les memes constantes que `pc/analyse/terrain.py`.
M_PAR_UDEG_LAT = 0.111194927


def lire_fix(port: str, attente_s: float) -> tuple[int, int]:
    """Lit une position REELLE sur la console de la carte. Leve si pas de fix."""
    import serial
    s = serial.Serial(port, 115200, timeout=0.1)
    s.setDTR(False); s.setRTS(True); time.sleep(0.2); s.setRTS(False)
    t0 = time.time()
    while time.time() - t0 < attente_s:
        s.read(8192)
    s.reset_input_buffer()
    s.write(b"s"); s.flush()
    time.sleep(3.0)
    texte = s.read(32768).decode("utf-8", "replace")
    s.close()

    if "AUCUNE POSITION" in texte:
        raise SystemExit(
            "REFUS : la carte n'a pas de fix GNSS.\n"
            "  Aucune coordonnee ne sera inventee : un terrain fabrique\n"
            "  servirait ensuite a juger la position du vehicule.\n"
            "  Sors la carte a ciel decouvert et recommence.")
    m = re.search(r"lat=(-?\d+) lon=(-?\d+) udeg", texte)
    if not m:
        raise SystemExit("REFUS : aucune ligne de position lisible sur la console.")
    return int(m.group(1)), int(m.group(2))


def composer(lat_udeg: int, lon_udeg: int, nom: str) -> str:
    """Terrain LIBRE centre sur la position donnee, axe oriente plein nord."""
    d_lat = int(round(DEMI_AXE_M / M_PAR_UDEG_LAT))
    demi_couloir_cm = int(round(DEMI_COULOIR_M * 100.0))
    largeur_cm      = demi_couloir_cm * 2

    return f"""\
# ===========================================================================
#  TERRAIN LIBRE — genere le {time.strftime('%Y-%m-%d')} par preparer-terrain.py
#
#  /!\\ CE FICHIER NE DELIMITE RIEN, ET C'EST VOULU.
#  Il existe pour lever le cercle de la question Q14 : l'armement exige un
#  terrain, et le vrai terrain se construit depuis une trace qu'on ne peut pas
#  enregistrer sans armer. Ce terrain-ci est donc PERMISSIF — axe de
#  {int(DEMI_AXE_M*2)} m, couloir de {int(DEMI_COULOIR_M*2)} m — et n'a qu'un role :
#  autoriser le PREMIER roulage.
#
#  /!\\ IL NE DOIT PAS SERVIR DE REFERENCE. Aucun delta-time, aucun secteur,
#  aucune comparaison de tours n'a de sens sur un couloir de 4 km. Une fois la
#  premiere trace enregistree, remplace-le par le terrain propose depuis cette
#  trace (`proposer_terrain()`, EF-907).
#
#  /!\\ LE CENTRE VIENT D'UNE MESURE, PAS D'UNE ESTIMATION : latitude
#  {lat_udeg} et longitude {lon_udeg} microdegres, lues sur le
#  recepteur de la carte. Rien ici n'a ete devine.
# ===========================================================================

[identite]
nom     = {nom}
type    = ligne_droite
version = 1
# ATTENTION : ALTITUDE NON MESUREE, ET DITE COMME TELLE. Le fix qui a fourni la
# position portait aussi une altitude, mais un fix GNSS neuf en donne une a
# plusieurs dizaines de metres pres. La renseigner ici la ferait passer pour
# une reference. 0 = « pas de reference d'altitude », ce que le verificateur
# signale sans refuser.
altitude_ref_mm = 0

# Ligne de depart : {int(DEMI_AXE_M)} m au sud du point mesure, cap est-ouest.
[ligne_depart]
latitude_udeg  = {lat_udeg - d_lat}
longitude_udeg = {lon_udeg}
cap_mdeg       = 90000
largeur_cm     = {largeur_cm}

# Ligne d'arrivee : {int(DEMI_AXE_M)} m au nord.
[ligne_arrivee]
latitude_udeg  = {lat_udeg + d_lat}
longitude_udeg = {lon_udeg}
cap_mdeg       = 90000
largeur_cm     = {largeur_cm}

[couloir]
demi_largeur_cm = {demi_couloir_cm}
alerte_sortie   = 0

[circuit]
sens_rotation   = horaire
nb_secteurs     = 0

[integrite]
crc32 = 0
"""


def principal() -> int:
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument("--port", help="port serie du vehicule, pour LIRE le fix")
    a.add_argument("--attente", type=float, default=46.0,
                   help="secondes a laisser au demarrage avant d'interroger")
    a.add_argument("--lat-udeg", type=int, help="position deja mesuree")
    a.add_argument("--lon-udeg", type=int)
    a.add_argument("--nom", default="LIBRE_PREMIER_RUN")
    a.add_argument("--sortie", required=True)
    o = a.parse_args()

    if o.port:
        lat, lon = lire_fix(o.port, o.attente)
        print(f"  fix LU sur la carte : lat={lat} lon={lon} udeg")
    elif o.lat_udeg is not None and o.lon_udeg is not None:
        lat, lon = o.lat_udeg, o.lon_udeg
        print(f"  position FOURNIE : lat={lat} lon={lon} udeg")
    else:
        raise SystemExit("REFUS : donne --port (pour lire un fix) ou "
                         "--lat-udeg/--lon-udeg. Rien ne sera invente.")

    if lat == 0 and lon == 0:
        raise SystemExit("REFUS : (0,0) n'est pas une position.")

    texte = mod_terrain.signer_cfg(composer(lat, lon, o.nom))
    Path(o.sortie).write_text(texte, encoding="utf-8")
    print(f"  ecrit : {o.sortie}")
    print(f"  CRC32 : {mod_terrain.empreinte_cfg(texte)}")
    print("  ATTENTION : terrain PERMISSIF — pour rouler une premiere fois, pas pour comparer.")
    return 0


if __name__ == "__main__":
    sys.exit(principal())
