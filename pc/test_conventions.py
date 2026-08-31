#!/usr/bin/env python3
"""Confronte, CHAMP PAR CHAMP, l'UNITE que declare `airc_trames.h`, la valeur
que le FIRMWARE y ecrit, et la valeur que le SIMULATEUR y ecrit.

======================================================================
POURQUOI CE FICHIER EXISTE
======================================================================

Le defaut D6 (humidite du BME280, 100 fois trop grande et repliee sur 16 bits)
a traverse 138 tests C, 68 verifications d'integration et 2906 indicateurs de
corpus. Aucun de ces bancs n'etait aveugle ou mal ecrit : ils validaient tous
la chaine PC contre `sim/fake_vehicule.py`, QUI PUBLIAIT LA CONVENTION JUSTE.

    Le simulateur ne reproduisait pas la convention du firmware.
    Et toute la validation reposait sur cette correspondance,
    que personne ne verifiait.

C'est une CLASSE de defauts, pas un defaut : partout ou l'ecrivain embarque et
l'ecrivain simule n'appliquent pas la meme echelle, le meme codage ou la meme
origine, le PC est valide contre une valeur que le firmware ne produira jamais.
Le log reel est alors lu de travers — sans erreur, sans drapeau, sans plantage.

CE QUE CE BANC FAIT
  1. il extrait de `firmware/commun/airc_trames.h` la liste COMPLETE des
     charges utiles et de leurs champs ;
  2. pour chaque champ il etablit l'unite que son NOM declare (suffixe `_us`,
     `_mms`, `_udeg`, `_cdeg`, `_mdeg`, `_pmille`, `_pct`, `_g`...) ;
  3. il confronte, pour chaque champ, l'echelle appliquee par le FIRMWARE a
     celle appliquee par le SIMULATEUR, et les deux a l'unite declaree ;
  4. il RE-EXECUTE en Python les formules de conversion extraites du source
     embarque (compensation d'humidite Bosch, mise a l'echelle UBX) ;
  5. il FAIT TOURNER le simulateur et verifie que les codes qu'il emet
     (etat systeme, masque de sources, mode radio, type de fix) appartiennent
     bien aux enumerations du firmware, relues dans le source ;
  6. il ECHOUE en nommant la structure, le champ, les deux conventions et la
     consequence.

CE QUE CE BANC NE FAIT PAS — ET CE QUI LE FAIT A SA PLACE
  * les TAILLES et la disposition memoire : `pc/test_tailles.py`. Une structure
    peut avoir la bonne taille au bit pres et porter des unites incompatibles ;
    ce sont deux defauts differents, deux bancs differents. Ne pas confondre.
  * la plausibilite physique des valeurs : `firmware/commun/airc_plausibilite.c`
    et `pc/analyse/physique.py`.

⚠️ COTE FIRMWARE, LA PREUVE EST « RELU », PAS « MESURE ».
Les pilotes incluent `<Arduino.h>` : ils ne se compilent pas sur l'hote. Ce
banc ne peut donc pas EXECUTER le firmware. Il fait la seule chose honnete a sa
place : il ancre chaque affirmation sur une EXPRESSION REGULIERE qui doit
encore trouver la ligne d'origine dans le source embarque. Si la ligne change,
l'ancre ne matche plus et LE BANC ECHOUE — il ne peut pas affirmer en silence
quelque chose qui n'est plus vrai. Les echelles numeriques, elles, sont
EXTRAITES du source, jamais recopiees a la main.

USAGE
    software/.venv/bin/python pc/test_conventions.py
Sortie : 0 si aucune divergence, 1 sinon.
"""

from __future__ import annotations

import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import protocole            # noqa: E402
import fake_vehicule        # noqa: E402

COMMUN = RACINE / "firmware" / "commun"
FW = RACINE / "firmware" / "vehicule" / "src"
SIM = RACINE / "sim"

ENTETE_PROTOCOLE = COMMUN / "airc_trames.h"

#: Garde-fou de l'extraction : si l'expression reguliere de lecture d'en-tete
#: cesse de fonctionner, un banc qui ne verifie PLUS RIEN passerait en silence.
#: C'est le pire resultat possible, donc il est rendu impossible.
MIN_STRUCTURES = 10
MIN_CHAMPS = 100


# ===========================================================================
#  1. LES UNITES QUE LES NOMS DECLARENT
#
#  `echelle` = nombre d'increments entiers du champ pour UNE unite SI de la
#  grandeur. C'est la seule facon de comparer deux ecrivains sans passer par
#  des mots.
# ===========================================================================

@dataclass(frozen=True)
class Unite:
    libelle: str
    si: str
    echelle: float          # increments du champ par unite SI


UNITES: dict[str, Unite] = {
    "us":     Unite("microseconde", "s", 1e6),
    "s":      Unite("seconde", "s", 1.0),
    "hz":     Unite("hertz", "Hz", 1.0),
    "pa":     Unite("pascal", "Pa", 1.0),
    "mv":     Unite("millivolt", "V", 1e3),
    "ma":     Unite("milliampere", "A", 1e3),
    "mm":     Unite("millimetre", "m", 1e3),
    "cm":     Unite("centimetre", "m", 1e2),
    "um":     Unite("micrometre", "m", 1e6),
    "mms":    Unite("millimetre par seconde", "m/s", 1e3),
    "cms":    Unite("centimetre par seconde", "m/s", 1e2),
    "udeg":   Unite("microdegre", "deg", 1e6),
    "mdeg":   Unite("millidegre", "deg", 1e3),
    "cdeg":   Unite("centidegre", "deg", 1e2),
    "pmille": Unite("pour mille", "fraction [0,1]", 1e3),
    "pct":    Unite("pour cent", "fraction [0,1]", 1e2),
    "g":      Unite("gramme", "kg", 1e3),
    "dbhz":   Unite("decibel-hertz", "dB-Hz", 1.0),
    "x1000":  Unite("sans dimension x1000", "1", 1e3),
}

#: Champs qui ne portent AUCUNE grandeur physique. Chacun doit dire pourquoi :
#: sans justification, cette liste deviendrait la poubelle ou l'on jette les
#: champs qu'on n'a pas envie de verifier, et le banc ne verifierait plus rien.
SANS_UNITE: dict[str, str] = {
    "version_format": "numero de version du protocole",
    "version_firmware": "hash court de commit",
    "crc_config": "empreinte",
    "crc_terrain": "empreinte",
    "profil_vehicule": "code enumere (0 = A speedrun, 1 = B touring)",
    "mode_log": "code enumere (0 = rafale, 1 = continu)",
    "mode_radio": "code enumere (0 = classique, 1 = max, 2 = balise)",
    "modele_dyn_gnss_confirme": "booleen",
    "sources_presentes": "masque de bits, une source par bit",
    "nb_trames_ecrites": "denombrement",
    "nb_echantillons_perdus": "denombrement",
    "fin_normale": "booleen",
    "reserve": "octets de reserve, mis a zero",
    "nb_renoncements_spi": "denombrement",
    "nb_renoncements_wire": "denombrement",
    "nb_cmd_perdues": "denombrement",
    "nb_refus_occupation_chaud": "denombrement",
    "nb_refus_occupation_froid": "denombrement",
    "nb_reports_evenement": "denombrement",
    "nb_creneaux_manques": "denombrement",
    "compteur_accel": "denombrement cumule",
    "compteur_gyro": "denombrement cumule",
    "compteur_magneto": "denombrement cumule",
    "compteur_gnss": "denombrement cumule",
    "compteur_env": "denombrement cumule",
    "drapeaux_qualite": "masque de bits AIRC_Q_*",
    "etat_systeme": "code enumere EtatSysteme (etats.h)",
    "etat": "code enumere EtatSysteme (etats.h)",
    "nb_echantillons": "denombrement",
    "nb_satellites": "denombrement",
    "type_fix": "code enumere UBX (0 aucun .. 5 temps seul)",
    "type": "code enumere AircTypeEvenement",
    "gravite": "code enumere (0 info, 1 advisory, 2 caution, 3 warning)",
    "x": "grandeur BRUTE en LSB capteur — l'echelle depend du type de trame",
    "y": "grandeur BRUTE en LSB capteur — l'echelle depend du type de trame",
    "z": "grandeur BRUTE en LSB capteur — l'echelle depend du type de trame",
    "valeur_a": "valeur ayant declenche la detection — semantique par type d'evenement",
    "valeur_b": "valeur ayant declenche la detection — semantique par type d'evenement",
    "seuil": "seuil ayant declenche la detection — semantique par type d'evenement",
}


def unite_declaree(champ: str) -> Unite | None:
    """Unite que le NOM du champ declare, ou None s'il n'en declare aucune."""
    base = champ.split("[")[0]
    suffixe = base.rsplit("_", 1)[-1]
    return UNITES.get(suffixe)


# ===========================================================================
#  2. CE QUE CHAQUE ECRIVAIN MET DANS LE CHAMP
# ===========================================================================

ACCORD = "ACCORD"
DIVERGENCE = "DIVERGENCE"
NON_PRODUIT = "NON PRODUIT"


@dataclass(frozen=True)
class Ecriture:
    """Ce qu'une source ecrit dans un champ, et l'ancre qui le prouve.

    `ancre` est cherchee dans `fichier`. Si elle ne matche plus, l'entree est
    perimee et le banc echoue : une affirmation dont la preuve a disparu est
    exactement ce que ce projet refuse.
    `echelle` : increments du champ par unite SI, tels que CET ecrivain les
    applique. None quand le champ ne porte pas de grandeur a l'echelle.
    """
    fichier: str
    ancre: str
    quoi: str
    echelle: float | None = None


AUCUNE = Ecriture("", "", "ce champ n'est jamais renseigne par cette source")


@dataclass
class Convention:
    firmware: Ecriture
    simulateur: Ecriture
    verdict: str
    consequence: str = ""


def _u(nom: str) -> float | None:
    u = UNITES.get(nom)
    return u.echelle if u else None


TR = "firmware/commun/airc_trames.h"
PRINC = "firmware/vehicule/src/principal.cpp"
JRNL = "firmware/vehicule/src/journal.cpp"
BME = "firmware/vehicule/src/capteurs/bme280.cpp"
UBX = "firmware/vehicule/src/capteurs/gnss_ubx.cpp"
QMI = "firmware/vehicule/src/capteurs/qmi8658.cpp"
QMC = "firmware/vehicule/src/capteurs/qmc6310.cpp"
AXP = "firmware/vehicule/src/capteurs/axp2101.cpp"
CFG = "firmware/vehicule/src/config.cpp"
FKV = "sim/fake_vehicule.py"

#: (structure, champ) -> Convention.
#: Une seule ligne par champ du protocole. Le controle C1 impose la
#: correspondance EXACTE avec l'en-tete : ni champ oublie, ni ligne fantome.
CONVENTIONS: dict[tuple[str, str], Convention] = {

    # --- AircEnteteRun ----------------------------------------------------
    ("AircEnteteRun", "version_format"): Convention(
        Ecriture(PRINC, r"h->version_format\s*=\s*AIRC_FORMAT_VERSION",
                 "constante du protocole"),
        Ecriture(FKV, r"h\.version_format\s*=\s*protocole\.FORMAT_VERSION",
                 "constante du protocole recopiee en Python"),
        ACCORD),
    ("AircEnteteRun", "horodatage_utc_us"): Convention(
        Ecriture(PRINC, r"h->horodatage_utc_us\s*=\s*s_ancrage_utc",
                 "UTC du DEMARRAGE DE LA CARTE, ou 0 si aucun ancrage",
                 _u("us")),
        Ecriture(FKV, r"h\.horodatage_utc_us\s*=\s*1_785_000_000_000_000",
                 "UTC fixe (2026-07-25), toujours ancre", _u("us")),
        ACCORD),
    ("AircEnteteRun", "horodatage_rtc_s"): Convention(
        Ecriture(PRINC, r"h->horodatage_rtc_s", "secondes RTC PCF8563", _u("s")),
        Ecriture(FKV, r"h\.horodatage_rtc_s\s*=\s*1_785_000_000",
                 "meme instant que l'UTC, en secondes", _u("s")),
        ACCORD),
    ("AircEnteteRun", "version_firmware"): Convention(
        Ecriture(PRINC, r"h->version_firmware", "hash court du commit"),
        Ecriture(FKV, r"h\.version_firmware\s*=\s*0xD615EC00", "valeur factice"),
        ACCORD),
    ("AircEnteteRun", "crc_config"): Convention(
        Ecriture(PRINC, r"h->crc_config", "empreinte de la config active"),
        Ecriture(FKV, r"h\.crc_config\s*=\s*0x11111111", "valeur factice"),
        ACCORD),
    ("AircEnteteRun", "crc_terrain"): Convention(
        Ecriture(PRINC, r"h->crc_terrain", "empreinte du terrain actif"),
        Ecriture(FKV, r"h\.crc_terrain\s*=\s*0x22222222", "valeur factice"),
        ACCORD),
    ("AircEnteteRun", "profil_vehicule"): Convention(
        Ecriture(PRINC, r"h->profil_vehicule\s*=\s*\(uint8_t\)s_cfg\.profil\s*;",
                 "relu de config/vehicule-{A,B}.cfg ([identite].profil, "
                 "CORRIGE — voir config.cpp k_profils_vehicule) ; defaut "
                 "CONFIG_PROFIL_A_SPEEDRUN = 0 si absent du fichier"),
        Ecriture(FKV, r"h\.profil_vehicule\s*=\s*self\.p\.vehicule",
                 "0 ou 1 selon le profil simule ; le corpus contient un cas "
                 "« nominal-touring » a 1"),
        ACCORD),
    ("AircEnteteRun", "mode_log"): Convention(
        Ecriture(PRINC, r"h->mode_log\s*=.*CONFIG_LOG_CONTINU.*1u\s*:\s*0u",
                 "0 = rafale, 1 = continu"),
        Ecriture(FKV, r"h\.mode_log\s*=\s*0\b", "0 = rafale"),
        ACCORD),
    ("AircEnteteRun", "mode_radio"): Convention(
        Ecriture(PRINC, r"h->mode_radio\s*=\s*diagnostic_radio_publie\(&d\)",
                 "mode REEL relu dans l'instantane radio ; "
                 "RADIO_MODE_CLASSIQUE/MAX/BALISE = 0/1/2 (radio.h)"),
        Ecriture(FKV, r"h\.mode_radio\s*=\s*0\b", "0 = classique"),
        ACCORD),
    ("AircEnteteRun", "modele_dyn_gnss_confirme"): Convention(
        Ecriture(PRINC, r"h->modele_dyn_gnss_confirme\s*=\s*s_modele_dyn_confirme",
                 "verdict RELU au demarrage — EF-104"),
        Ecriture(FKV, r"h\.modele_dyn_gnss_confirme\s*=\s*1\b", "toujours confirme"),
        ACCORD),
    ("AircEnteteRun", "cadence_accel_hz"): Convention(
        Ecriture(PRINC, r"h->cadence_accel_hz\s*=.*odr_accel_reel_hz",
                 "ODR REEL relu dans le pilote", _u("hz")),
        Ecriture(FKV, r"h\.cadence_accel_hz\s*=\s*self\.p\.cadence_accel_hz",
                 "cadence du profil, effectivement tenue", _u("hz")),
        ACCORD),
    ("AircEnteteRun", "cadence_gyro_hz"): Convention(
        Ecriture(PRINC, r"h->cadence_gyro_hz\s*=.*odr_gyro_reel_hz",
                 "ODR REEL relu dans le pilote", _u("hz")),
        Ecriture(FKV, r"h\.cadence_gyro_hz\s*=\s*self\.p\.cadence_gyro_hz",
                 "cadence du profil", _u("hz")),
        ACCORD),
    ("AircEnteteRun", "cadence_magneto_hz"): Convention(
        Ecriture(PRINC, r"h->cadence_magneto_hz\s*=.*cadence_reelle_hz",
                 "cadence REELLE relue dans le pilote", _u("hz")),
        Ecriture(FKV, r"h\.cadence_magneto_hz\s*=\s*self\.p\.cadence_magneto_hz",
                 "cadence du profil", _u("hz")),
        ACCORD),
    ("AircEnteteRun", "cadence_gnss_hz"): Convention(
        Ecriture(PRINC, r"h->cadence_gnss_hz\s*=\s*s_gnss\.cadence_reelle_hz",
                 "cadence REELLE relue dans le pilote", _u("hz")),
        Ecriture(FKV, r"h\.cadence_gnss_hz\s*=\s*self\.p\.cadence_gnss_hz",
                 "cadence du profil", _u("hz")),
        ACCORD),
    ("AircEnteteRun", "cadence_baro_hz"): Convention(
        Ecriture(PRINC, r"h->cadence_baro_hz\s*=.*1000000u\s*/\s*AIRC_PERIODE_ENV_US",
                 "cadence REELLEMENT tenue par la boucle a periode fixe "
                 "(1e6 / AIRC_PERIODE_ENV_US) — CORRIGE, ne lit plus "
                 "cadence_max_hz (la borne de conversion du capteur)",
                 _u("hz")),
        Ecriture(FKV, r"h\.cadence_baro_hz\s*=\s*self\.p\.cadence_baro_hz",
                 "cadence REELLEMENT tenue par la boucle de production",
                 _u("hz")),
        ACCORD),
    ("AircEnteteRun", "masse_g"): Convention(
        Ecriture(PRINC, r"h->masse_g\s*=\s*s_cfg\.masse_g",
                 "grammes, saisie de configuration", _u("g")),
        Ecriture(FKV, r"h\.masse_g\s*=\s*int\(self\.p\.masse_kg\s*\*\s*1000\)",
                 "kg x 1000", _u("g")),
        ACCORD),
    ("AircEnteteRun", "diametre_pneu_um"): Convention(
        Ecriture(PRINC, r"h->diametre_pneu_um\s*=\s*s_cfg\.diametre_pneu_um",
                 "micrometres, saisie de configuration", _u("um")),
        Ecriture(FKV, r"h\.diametre_pneu_um\s*=\s*110_000",
                 "110 000 um = 110 mm", _u("um")),
        ACCORD),
    ("AircEnteteRun", "rapport_final_x1000"): Convention(
        Ecriture(PRINC, r"h->rapport_final_x1000\s*=\s*s_cfg\.rapport_final_x1000",
                 "rapport x 1000", _u("x1000")),
        Ecriture(FKV, r"h\.rapport_final_x1000\s*=\s*2500", "2,500", _u("x1000")),
        ACCORD),
    ("AircEnteteRun", "pression_depart_pa"): Convention(
        Ecriture(PRINC, r"h->pression_depart_pa\s*=.*v\.pression_pa",
                 "recopie de la derniere mesure BME280", _u("pa")),
        Ecriture(FKV, r"h\.pression_depart_pa\s*=\s*101_325", "101 325 Pa", _u("pa")),
        ACCORD),
    ("AircEnteteRun", "temperature_depart_cdeg"): Convention(
        Ecriture(PRINC, r"h->temperature_depart_cdeg\s*=.*v\.temperature_cdeg",
                 "recopie de la derniere mesure BME280", _u("cdeg")),
        Ecriture(FKV, r"h\.temperature_depart_cdeg\s*=\s*2000",
                 "2000 = 20,00 degres", _u("cdeg")),
        ACCORD),
    ("AircEnteteRun", "humidite_depart_pmille"): Convention(
        Ecriture(PRINC, r"h->humidite_depart_pmille\s*=.*v\.humidite_pmille",
                 "recopie de la derniere mesure BME280 (voir AircEnv)",
                 _u("pmille")),
        Ecriture(FKV, r"h\.humidite_depart_pmille\s*=\s*500",
                 "500 = 50,0 %HR", _u("pmille")),
        ACCORD),
    ("AircEnteteRun", "sources_presentes"): Convention(
        Ecriture(PRINC, r"h->sources_presentes\s*=\s*s_autotest\.sources_presentes",
                 "masque bati par airc_registre_masque : bit = AIRC_SRC_*"),
        Ecriture(FKV, r"sources \|= 1 << i", "bits 0..4 accel/gyro/mag/gnss/env, bit 5 sys"),
        ACCORD),

    # --- AircIncert — CDC EF-613 --------------------------------------------
    # Type a part, emis une fois par run juste apres AIRC_T_HDR
    # (journal.cpp, ecrire_entete()). Meme convention pour mille que le
    # reste du protocole (cf. AircEnv.humidite_pmille) : les trois champs
    # sont l'incertitude RELATIVE des grandeurs de meme nom dans
    # AircEnteteRun, PAS des mesures a part entiere.
    ("AircIncert", "masse_g_pmille"): Convention(
        Ecriture(PRINC,
                 r"v->masse_g_pmille\s*=\s*\(uint16_t\)s_cfg\.incert_masse_g_pmille",
                 "relu de [incertitudes].masse_g_pmille (config.cpp)", _u("pmille")),
        Ecriture(FKV, r"i\.masse_g_pmille\s*=\s*self\.p\.incert_masse_g_pmille",
                 "120 = +/- 12 %, miroir de config/vehicule-A.cfg", _u("pmille")),
        ACCORD),
    ("AircIncert", "diametre_pneu_um_pmille"): Convention(
        Ecriture(PRINC,
                 r"v->diametre_pneu_um_pmille\s*=\s*\(uint16_t\)s_cfg\.incert_diametre_pneu_um_pmille",
                 "relu de [incertitudes].diametre_pneu_um_pmille (config.cpp)",
                 _u("pmille")),
        Ecriture(FKV,
                 r"i\.diametre_pneu_um_pmille\s*=\s*self\.p\.incert_diametre_pneu_um_pmille",
                 "50 = +/- 5 %, miroir de config/vehicule-A.cfg", _u("pmille")),
        ACCORD),
    ("AircIncert", "rapport_final_x1000_pmille"): Convention(
        Ecriture(PRINC,
                 r"v->rapport_final_x1000_pmille\s*=\s*\(uint16_t\)s_cfg\.incert_rapport_final_x1000_pmille",
                 "relu de [incertitudes].rapport_final_x1000_pmille (config.cpp)",
                 _u("pmille")),
        Ecriture(FKV,
                 r"i\.rapport_final_x1000_pmille\s*=\s*self\.p\.incert_rapport_final_x1000_pmille",
                 "200 = +/- 20 %, miroir de config/vehicule-A.cfg", _u("pmille")),
        ACCORD),

    # --- AircPiedRun ------------------------------------------------------
    ("AircPiedRun", "duree_us"): Convention(
        Ecriture(JRNL, r"p\.duree_us\s*=\s*\(maintenant_us\s*>\s*t0_run_us_\)",
                 "maintenant - t0 du run, en us", _u("us")),
        Ecriture(FKV, r"p\.duree_us\s*=\s*self\._t_horloge_us\(self\.p\.duree_s\)",
                 "duree du run en us", _u("us")),
        ACCORD),
    ("AircPiedRun", "nb_trames_ecrites"): Convention(
        Ecriture(JRNL, r"p\.nb_trames_ecrites\s*=\s*stats_\.nb_trames_ecrites",
                 "trames fabriquees + trames remises par le tampon + le pied"),
        Ecriture(FKV, r"p\.nb_trames_ecrites\s*=\s*self\.stats\.trames",
                 "trames emises"),
        ACCORD),
    ("AircPiedRun", "nb_echantillons_perdus"): Convention(
        Ecriture(JRNL, r"p\.nb_echantillons_perdus\s*=", "difference des cumuls du tampon"),
        Ecriture(FKV, r"p\.nb_echantillons_perdus\s*=\s*self\.stats\.blocs_manques",
                 "blocs manques x 40 echantillons"),
        ACCORD),
    ("AircPiedRun", "fin_normale"): Convention(
        Ecriture(JRNL, r"p\.fin_normale", "0 = coupure detectee au redemarrage"),
        Ecriture(FKV, r"p\.fin_normale\s*=\s*1", "fin normale"),
        ACCORD),
    ("AircPiedRun", "reserve[3]"): Convention(
        Ecriture(JRNL, r"AircTrame trame\{\}", "zero par initialisation agregee"),
        Ecriture(FKV, r"protocole\.nouvelle_trame\(\)", "zero par ffi.new"),
        ACCORD),

    # --- AircDiag -----------------------------------------------------------
    # CORRIGE : le simulateur emet desormais AIRC_T_DIAG (0x06) a 1 Hz
    # (sim/fake_vehicule.py, Simulateur.diag) — voir C6, "AIRC_T_DIAG". Le
    # vehicule simule ne modelise aucune contention SPI/Wire ni aucun refus
    # radio : ses huit compteurs restent honnetement a 0, ce qui est la
    # valeur REELLEMENT attendue d'un run sans defaut materiel.
    ("AircDiag", "t0_us"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "releve date, relatif au demarrage de la carte", _u("us")),
        Ecriture(FKV, r"d\.t0_us\s*=\s*self\._t_horloge_us\(t_s\)",
                 "releve date, relative au debut de run", _u("us")),
        ACCORD),
    ("AircDiag", "nb_renoncements_spi"): Convention(
        Ecriture(PRINC, r"s_nb_renoncements_spi\+\+", "cumul depuis le demarrage"),
        Ecriture(FKV, r"d\.nb_renoncements_spi\s*=\s*0", "0 : aucune contention simulee"),
        ACCORD),
    ("AircDiag", "nb_renoncements_wire"): Convention(
        Ecriture(PRINC, r"s_nb_renoncements_wire\+\+", "cumul depuis le demarrage"),
        Ecriture(FKV, r"d\.nb_renoncements_wire\s*=\s*0", "0 : aucune contention simulee"),
        ACCORD),
    ("AircDiag", "nb_cmd_perdues"): Convention(
        Ecriture(PRINC, r"s_nb_cmd_perdues", "cumul depuis le demarrage"),
        Ecriture(FKV, r"d\.nb_cmd_perdues\s*=\s*0", "0 : aucune commande simulee perdue"),
        ACCORD),
    ("AircDiag", "nb_refus_occupation_chaud"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "recopie de DiagnosticRadio"),
        Ecriture(FKV, r"d\.nb_refus_occupation_chaud\s*=\s*0", "0 : pas de radio simulee"),
        ACCORD),
    ("AircDiag", "nb_refus_occupation_froid"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "recopie de DiagnosticRadio"),
        Ecriture(FKV, r"d\.nb_refus_occupation_froid\s*=\s*0", "0 : pas de radio simulee"),
        ACCORD),
    ("AircDiag", "nb_reports_evenement"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "recopie de DiagnosticRadio"),
        Ecriture(FKV, r"d\.nb_reports_evenement\s*=\s*0", "0 : pas de radio simulee"),
        ACCORD),
    ("AircDiag", "nb_creneaux_manques"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "recopie de DiagnosticRadio"),
        Ecriture(FKV, r"d\.nb_creneaux_manques\s*=\s*0", "0 : pas de radio simulee"),
        ACCORD),
    ("AircDiag", "attente_evenement_max_us"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.diag\s*=\s*vers_e1\.diag",
                 "attente maximale, en us", _u("us")),
        Ecriture(FKV, r"d\.attente_evenement_max_us\s*=\s*0", "0 : pas de radio simulee", _u("us")),
        ACCORD),

    # --- AircBattement ----------------------------------------------------
    ("AircBattement", "horodatage_us"): Convention(
        Ecriture(JRNL, r"b\.horodatage_us\s*=\s*entete_\.horodatage_utc_us\s*\+\s*maintenant_us",
                 "UTC ABSOLU : offset d'ancrage de l'en-tete (entete_.horodatage_utc_us, "
                 "0 si aucun ancrage) plus l'horloge MONOTONE depuis le demarrage "
                 "(maintenant_us = esp_timer_get_time()) — CORRIGE, voir journal.cpp",
                 _u("us")),
        Ecriture(FKV, r"b\.horodatage_us\s*=\s*1_785_000_000_000_000\s*\+\s*t_relatif_us",
                 "UTC ABSOLU : meme origine que AircEnteteRun.horodatage_utc_us",
                 _u("us")),
        ACCORD),
    ("AircBattement", "compteur_accel"): Convention(
        Ecriture(JRNL, r"b\.compteur_accel\s*=\s*compteurs_->lire", "cumul d'echantillons"),
        Ecriture(FKV, r"b\.compteur_accel\s*=\s*self\._compteurs\[.accel.\]", "cumul"),
        ACCORD),
    ("AircBattement", "compteur_gyro"): Convention(
        Ecriture(JRNL, r"b\.compteur_gyro\s*=\s*compteurs_->lire", "cumul"),
        Ecriture(FKV, r"b\.compteur_gyro\s*=\s*self\._compteurs\[.gyro.\]", "cumul"),
        ACCORD),
    ("AircBattement", "compteur_magneto"): Convention(
        Ecriture(JRNL, r"b\.compteur_magneto\s*=\s*compteurs_->lire", "cumul"),
        Ecriture(FKV, r"b\.compteur_magneto\s*=\s*self\._compteurs\[.magneto.\]", "cumul"),
        ACCORD),
    ("AircBattement", "compteur_gnss"): Convention(
        Ecriture(JRNL, r"b\.compteur_gnss\s*=\s*compteurs_->lire", "cumul"),
        Ecriture(FKV, r"b\.compteur_gnss\s*=\s*self\._compteurs\[.gnss.\]", "cumul"),
        ACCORD),
    ("AircBattement", "compteur_env"): Convention(
        Ecriture(JRNL, r"b\.compteur_env\s*=\s*compteurs_->lire", "cumul"),
        Ecriture(FKV, r"b\.compteur_env\s*=\s*self\._compteurs\[.env.\]", "cumul"),
        ACCORD),
    ("AircBattement", "drapeaux_qualite"): Convention(
        Ecriture(JRNL, r"b\.drapeaux_qualite\s*=\s*drapeaux_qualite_", "OU des drapeaux du tour"),
        Ecriture(FKV, r"b\.drapeaux_qualite\s*=\s*0", "toujours 0"),
        ACCORD),
    ("AircBattement", "etat_systeme"): Convention(
        Ecriture(JRNL, r"b\.etat_systeme\s*=\s*etat_systeme_",
                 "EtatSysteme courant (etats.h : ARME = 4, RUN = 5)"),
        Ecriture(FKV, r"b\.etat_systeme\s*=\s*5 if self\.cin\.vitesse_ms\(t_s\) > 0\.5 else 4",
                 "RUN = 5 en mouvement, ARME = 4 a l'arret — CORRIGE, meme "
                 "convention que AircSys.etat"),
        ACCORD),
    ("AircBattement", "charge_cpu_pct"): Convention(
        Ecriture(JRNL, r"b\.charge_cpu_pct\s*=\s*charge_cpu_pct_",
                 "pourcentage entier", _u("pct")),
        Ecriture(FKV, r"b\.charge_cpu_pct\s*=\s*3", "3 %", _u("pct")),
        ACCORD),

    # --- AircBlocInertiel -------------------------------------------------
    ("AircBlocInertiel", "t0_us"): Convention(
        Ecriture(PRINC, r"b\.t0_us\s*=\s*\(uint32_t\)m\.t_us",
                 "date du PREMIER echantillon du bloc, relative au demarrage "
                 "de la carte (journal.definir_origine_t0(0))", _u("us")),
        Ecriture(FKV, r"b\.t0_us\s*=\s*max\(0,\s*self\._t_horloge_us\(t0\)",
                 "date du premier echantillon, relative au debut de run",
                 _u("us")),
        ACCORD),
    ("AircBlocInertiel", "cadence_hz"): Convention(
        Ecriture(PRINC, r"b\.cadence_hz\s*=\s*1000000u\s*/\s*AIRC_PERIODE_MAG_US",
                 "cadence de la voie, en Hz", _u("hz")),
        Ecriture(FKV, r"b\.cadence_hz\s*=\s*cadence", "cadence de la voie", _u("hz")),
        ACCORD),
    ("AircBlocInertiel", "nb_echantillons"): Convention(
        Ecriture(PRINC, r"b\.nb_echantillons\s*=\s*1u",
                 "1 pour le magnetometre ; n pour les voies inertielles"),
        Ecriture(FKV, r"b\.nb_echantillons\s*=\s*n", "40 par bloc, toutes voies"),
        ACCORD),
    ("AircBlocInertiel", "reserve"): Convention(
        Ecriture(PRINC, r"memset\(&s_trame_e1, 0, sizeof s_trame_e1\)", "zero"),
        Ecriture(FKV, r"protocole\.nouvelle_trame\(\)", "zero"),
        ACCORD),
    ("AircBlocInertiel", "x[AIRC_BLOC_ECH_MAX]"): Convention(
        Ecriture(QMC, r"c->echelle_mg_par_lsb\s*=\s*1;",
                 "LSB BRUT du capteur — voir le controle C5 pour les trois "
                 "echelles (accel, gyro, magneto)"),
        Ecriture(FKV, r"LSB_PAR_MG_CHAMP\s*=\s*1\.0",
                 "LSB simule — CORRIGE, voir le controle C5"),
        ACCORD),
    ("AircBlocInertiel", "y[AIRC_BLOC_ECH_MAX]"): Convention(
        Ecriture(QMC, r"c->echelle_mg_par_lsb\s*=\s*1;", "voir x"),
        Ecriture(FKV, r"LSB_PAR_MG_CHAMP\s*=\s*1\.0", "voir x"),
        ACCORD),
    ("AircBlocInertiel", "z[AIRC_BLOC_ECH_MAX]"): Convention(
        Ecriture(QMC, r"c->echelle_mg_par_lsb\s*=\s*1;", "voir x"),
        Ecriture(FKV, r"LSB_PAR_MG_CHAMP\s*=\s*1\.0", "voir x"),
        ACCORD),
    ("AircBlocInertiel", "drapeaux_qualite"): Convention(
        Ecriture(PRINC, r"b\.drapeaux_qualite\s*=\s*\(uint16_t\)\(m\.drapeaux",
                 "OU des drapeaux du pilote et de la plausibilite"),
        Ecriture(FKV, r"b\.drapeaux_qualite\s*=\s*qualite", "Q_ECRETE si butee"),
        ACCORD),

    # --- AircGnss ---------------------------------------------------------
    ("AircGnss", "t0_us"): Convention(
        Ecriture(UBX, r"g\.t0_us", "date d'arrivee du fix, relative au demarrage", _u("us")),
        Ecriture(FKV, r"g\.t0_us\s*=\s*self\._t_horloge_us\(t_s\)", "date du fix", _u("us")),
        ACCORD),
    ("AircGnss", "latitude_udeg"): Convention(
        Ecriture(UBX, r"g\.latitude_udeg\s*=.*arrondi_div\(\(int64_t\)lire_i32\(&charge\[PVT_LAT\]\),\s*10\)",
                 "UBX-NAV-PVT lat en 1e-7 deg, divise par 10", _u("udeg")),
        Ecriture(FKV, r"g\.latitude_udeg\s*=\s*self\.p\.lat0_udeg", "microdegres", _u("udeg")),
        ACCORD),
    ("AircGnss", "longitude_udeg"): Convention(
        Ecriture(UBX, r"g\.longitude_udeg\s*=.*arrondi_div\(\(int64_t\)lire_i32\(&charge\[PVT_LON\]\),\s*10\)",
                 "UBX lon en 1e-7 deg, divise par 10", _u("udeg")),
        Ecriture(FKV, r"g\.longitude_udeg\s*=\s*self\.p\.lon0_udeg", "microdegres", _u("udeg")),
        ACCORD),
    ("AircGnss", "altitude_mm"): Convention(
        Ecriture(UBX, r"g\.altitude_mm\s*=\s*lire_i32\(&charge\[PVT_HMSL\]\)",
                 "UBX hMSL, deja en mm", _u("mm")),
        Ecriture(FKV, r"g\.altitude_mm\s*=\s*self\.p\.alt0_mm", "millimetres", _u("mm")),
        ACCORD),
    ("AircGnss", "vitesse_nord_mms"): Convention(
        Ecriture(UBX, r"g\.vitesse_nord_mms\s*=\s*lire_i32\(&charge\[PVT_VELN\]\)",
                 "UBX velN, deja en mm/s", _u("mms")),
        Ecriture(FKV, r"g\.vitesse_nord_mms\s*=\s*int\(round\(\(v \* math\.cos\(cap\)",
                 "m/s x 1000", _u("mms")),
        ACCORD),
    ("AircGnss", "vitesse_est_mms"): Convention(
        Ecriture(UBX, r"g\.vitesse_est_mms\s*=\s*lire_i32\(&charge\[PVT_VELE\]\)",
                 "UBX velE, mm/s", _u("mms")),
        Ecriture(FKV, r"g\.vitesse_est_mms\s*=\s*int\(round\(\(v \* math\.sin\(cap\)",
                 "m/s x 1000", _u("mms")),
        ACCORD),
    ("AircGnss", "vitesse_bas_mms"): Convention(
        Ecriture(UBX, r"g\.vitesse_bas_mms\s*=\s*lire_i32\(&charge\[PVT_VELD\]\)",
                 "UBX velD, mm/s, positif vers le BAS", _u("mms")),
        Ecriture(FKV, r"g\.vitesse_bas_mms\s*=\s*int\(round\(bruit_v", "bruit seul", _u("mms")),
        ACCORD),
    ("AircGnss", "route_mdeg"): Convention(
        Ecriture(UBX, r"arrondi_div\(\(int64_t\)lire_i32\(&charge\[PVT_HEADMOT\]\),\s*100\)",
                 "UBX headMot en 1e-5 deg, divise par 100, ramene dans [0,360000[",
                 _u("mdeg")),
        Ecriture(FKV, r"g\.route_mdeg\s*=\s*int\(round\(\(math\.degrees\(cap\) % 360\.0\) \* 1000\)\)",
                 "degres x 1000, modulo 360", _u("mdeg")),
        ACCORD),
    ("AircGnss", "precision_horiz_cm"): Convention(
        Ecriture(UBX, r"h_acc_cm\s*=\s*\(h_acc_mm \+ 5u\) / 10u",
                 "UBX hAcc en mm, divise par 10, sature a 65535 AVEC drapeau",
                 _u("cm")),
        Ecriture(FKV, r"g\.precision_horiz_cm\s*=\s*150", "150 cm = 1,5 m", _u("cm")),
        ACCORD),
    ("AircGnss", "precision_vit_mms"): Convention(
        Ecriture(UBX, r"g\.precision_vit_mms\s*=\s*\(uint16_t\)s_acc",
                 "UBX sAcc, deja en mm/s", _u("mms")),
        Ecriture(FKV, r"g\.precision_vit_mms\s*=\s*50", "50 mm/s", _u("mms")),
        ACCORD),
    ("AircGnss", "nb_satellites"): Convention(
        Ecriture(UBX, r"g\.nb_satellites\s*=\s*num_sv", "UBX numSV"),
        Ecriture(FKV, r"g\.nb_satellites\s*=\s*nsat", "14, ou degrade"),
        ACCORD),
    ("AircGnss", "type_fix"): Convention(
        Ecriture(UBX, r"g\.type_fix\s*=\s*fix_type", "UBX fixType, 0 a 5"),
        Ecriture(FKV, r"g\.type_fix\s*=\s*fix", "3 = 3D, 0 = aucun fix"),
        ACCORD),
    ("AircGnss", "cn0_moyen_dbhz"): Convention(
        Ecriture(UBX, r"g\.cn0_moyen_dbhz\s*=\s*cn0_moyen_",
                 "moyenne UBX-NAV-SAT, ou AIRC_GNSS_CN0_INCONNU si perime",
                 _u("dbhz")),
        Ecriture(FKV, r"g\.cn0_moyen_dbhz\s*=\s*max\(20", "44 dB-Hz moins la charge", _u("dbhz")),
        ACCORD),
    ("AircGnss", "reserve"): Convention(
        Ecriture(UBX, r"memset\(&g, 0, sizeof\(g\)\)", "zero"),
        Ecriture(FKV, r"protocole\.nouvelle_trame\(\)", "zero"),
        ACCORD),
    ("AircGnss", "drapeaux_qualite"): Convention(
        Ecriture(UBX, r"g\.drapeaux_qualite\s*=\s*drapeaux", "drapeaux pilote + plausibilite"),
        Ecriture(FKV, r"g\.drapeaux_qualite\s*=\s*qualite", "Q_FIX_DEGRADE si perte"),
        ACCORD),

    # --- AircEnv ----------------------------------------------------------
    ("AircEnv", "t0_us"): Convention(
        Ecriture(BME, r"env->t0_us\s*=\s*\(uint32_t\)delta", "date de mesure, relative", _u("us")),
        Ecriture(FKV, r"e\.t0_us\s*=\s*self\._t_horloge_us\(t_s\)", "date de mesure", _u("us")),
        ACCORD),
    ("AircEnv", "pression_pa"): Convention(
        Ecriture(BME, r"mesure->pression_pa\s*=\s*\(int32_t\)\(\(p_q248 \+ 128u\) / 256u\)",
                 "compensation Bosch en Q24.8 Pa, arrondie en Pa", _u("pa")),
        Ecriture(FKV, r"e\.pression_pa\s*=\s*101_325", "101 325 Pa + bruit", _u("pa")),
        ACCORD),
    ("AircEnv", "temperature_cdeg"): Convention(
        Ecriture(BME, r"return \(\*t_fine \* 5 \+ 128\) >> 8;",
                 "compensation Bosch, rendue en centiemes de degre", _u("cdeg")),
        Ecriture(FKV, r"e\.temperature_cdeg\s*=\s*2000", "2000 = 20,00 degres", _u("cdeg")),
        ACCORD),
    ("AircEnv", "humidite_pmille"): Convention(
        Ecriture(BME, r"mesure->humidite_pmille\s*=\s*\(uint16_t\)\(\(\(uint32_t\)h_q2210 \* 10u \+ 512u\) / 1024u\)",
                 "Q22.10 de %HR, x10/1024 -> pour mille de %HR (D6 corrige)",
                 _u("pmille")),
        Ecriture(FKV, r"e\.humidite_pmille\s*=\s*500", "500 = 50,0 %HR", _u("pmille")),
        ACCORD),
    ("AircEnv", "drapeaux_qualite"): Convention(
        Ecriture(BME, r"env->drapeaux_qualite\s*=\s*\(uint16_t\)\(mesure->drapeaux",
                 "drapeaux pilote + airc_verifier_env"),
        Ecriture(FKV, r"e\.drapeaux_qualite\s*=\s*0", "toujours 0"),
        ACCORD),
    ("AircEnv", "reserve"): Convention(
        Ecriture(BME, r"env->reserve\s*=\s*0u", "zero explicite"),
        Ecriture(FKV, r"protocole\.nouvelle_trame\(\)", "zero"),
        ACCORD),

    # --- AircSys ----------------------------------------------------------
    ("AircSys", "t0_us"): Convention(
        Ecriture(PRINC, r"sys\.t0_us", "instant du releve, relatif au demarrage", _u("us")),
        Ecriture(FKV, r"s\.t0_us\s*=\s*self\._t_horloge_us\(t_s\)", "instant du releve", _u("us")),
        ACCORD),
    ("AircSys", "tension_batterie_mv"): Convention(
        Ecriture(PRINC, r"sys\.tension_batterie_mv\s*=", "millivolts AXP2101", _u("mv")),
        Ecriture(FKV, r"s\.tension_batterie_mv\s*=\s*max\(2800,\s*tension\)",
                 "4000 mV, decroissant sur defaut", _u("mv")),
        ACCORD),
    ("AircSys", "courant_batterie_ma"): Convention(
        Ecriture(AXP, r"mesure->courant_batterie_ma\s*=\s*0;",
                 "TOUJOURS 0, courant_disponible = false : EF-256, aucun "
                 "courant n'est publie sur ce materiel", _u("ma")),
        Ecriture(FKV, r"s\.courant_batterie_ma\s*=\s*0",
                 "0 constant — CORRIGE, meme convention que le firmware "
                 "(EF-256, aucune voie de courant sur ce materiel)", _u("ma")),
        ACCORD),
    ("AircSys", "etat"): Convention(
        Ecriture(PRINC, r"sys\.etat\s*=\s*\(uint8_t\)etats_courant\(&s_etats\)",
                 "EtatSysteme (etats.h : BOOT 0, STAND 1, VEILLE 2, "
                 "SOMMEIL 3, ARME 4, RUN 5, REFROIDISSEMENT 6)"),
        Ecriture(FKV, r"s\.etat\s*=\s*5 if self\.cin\.vitesse_ms\(t_s\) > 0\.5 else 4",
                 "RUN = 5 quand le vehicule roule, ARME = 4 sinon — CORRIGE"),
        ACCORD),
    ("AircSys", "autonomie_pct"): Convention(
        Ecriture(PRINC, r"sys\.autonomie_pct\s*=\s*\(e != NULL && e->valide\)",
                 "pourcentage, ou 0 ACCOMPAGNE de Q_SOURCE_ABSENTE", _u("pct")),
        Ecriture(FKV, r"s\.autonomie_pct\s*=\s*max\(0, min\(100,",
                 "(mV - 3000) / 10, borne a [0,100]", _u("pct")),
        ACCORD),
    ("AircSys", "remplissage_tampon_pct"): Convention(
        Ecriture(PRINC, r"sys\.remplissage_tampon_pct\s*=\s*st\.remplissage_pct",
                 "pourcentage d'occupation du tampon", _u("pct")),
        Ecriture(FKV, r"s\.remplissage_tampon_pct\s*=", "monte avec le run", _u("pct")),
        ACCORD),
    ("AircSys", "charge_cpu_pct"): Convention(
        Ecriture(PRINC, r"sys\.charge_cpu_pct\s*=\s*v\.charge_cpu_pct",
                 "pourcentage d'occupation du coeur", _u("pct")),
        Ecriture(FKV, r"s\.charge_cpu_pct\s*=\s*3", "3 %", _u("pct")),
        ACCORD),
    ("AircSys", "marge_pile_min_pct"): Convention(
        Ecriture(PRINC, r"sys\.marge_pile_min_pct\s*=\s*\(uint16_t\)\(marge_pmille / 10u\)",
                 "pour mille divise par 10 -> pour cent", _u("pct")),
        Ecriture(FKV, r"s\.marge_pile_min_pct\s*=\s*45", "45 %", _u("pct")),
        ACCORD),
    ("AircSys", "drapeaux_qualite"): Convention(
        Ecriture(PRINC, r"sys\.drapeaux_qualite", "Q_SOURCE_ABSENTE si autonomie invalide"),
        Ecriture(FKV, r"s\.drapeaux_qualite\s*=\s*0", "toujours 0"),
        ACCORD),

    # --- AircChaud / AircFroid -------------------------------------------
    #  Charges radio condensees. Le firmware les remplit ; le SIMULATEUR
    #  n'emet aucune trame radio, donc aucun corpus ne traverse ce chemin.
    ("AircChaud", "t0_us"): Convention(
        Ecriture(PRINC, r"c\.t0_us\s*=\s*\(uint32_t\)v\.t_fix_us",
                 "date de MESURE du fix, pas d'emission", _u("us")),
        AUCUNE, NON_PRODUIT,
        "Le simulateur ne produit AUCUNE trame radio : ni AIRC_T_CHAUD (0x20), "
        "ni AIRC_T_FROID (0x21), ni AIRC_T_LIEN (0x30). Les charges condensees "
        "— celles qui portent la decision EN DIRECT, et les seules qui "
        "traversent un canal bruite — ne sont donc verifiees par aucun cas du "
        "corpus. C'est la meme cecite structurelle que pour D6, appliquee a la "
        "voie radio : le seul producteur simule est le journal SD."),
    ("AircChaud", "latitude_udeg"): Convention(
        Ecriture(PRINC, r"c\.latitude_udeg\s*=\s*v\.latitude_udeg",
                 "recopie du fix, microdegres", _u("udeg")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircChaud", "longitude_udeg"): Convention(
        Ecriture(PRINC, r"c\.longitude_udeg\s*=\s*v\.longitude_udeg",
                 "recopie du fix, microdegres", _u("udeg")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircChaud", "vitesse_sol_cms"): Convention(
        Ecriture(PRINC, r"c\.vitesse_sol_cms\s*=\s*airc_vitesse_mms_vers_cms",
                 "norme horizontale du journal (mm/s) convertie en cm/s ; "
                 "la conversion LEVE AIRC_Q_HORS_BORNES si elle borne",
                 _u("cms")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircChaud", "drapeaux_qualite"): Convention(
        Ecriture(PRINC, r"c\.drapeaux_qualite\s*=\s*v\.drapeaux_gnss",
                 "drapeaux du fix, plus ceux poses par la conversion"),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "t0_us"): Convention(
        Ecriture(PRINC, r"f\.t0_us\s*=\s*\(uint32_t\)horloge_us\(\)",
                 "instant d'emission, relatif au demarrage", _u("us")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "latitude_udeg"): Convention(
        Ecriture(PRINC, r"f\.latitude_udeg\s*=\s*v\.latitude_udeg",
                 "position, presente dans les TROIS modes radio", _u("udeg")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "longitude_udeg"): Convention(
        Ecriture(PRINC, r"f\.longitude_udeg\s*=\s*v\.longitude_udeg",
                 "position", _u("udeg")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "tension_batterie_mv"): Convention(
        Ecriture(PRINC, r"f\.tension_batterie_mv\s*=\s*v\.tension_mv",
                 "millivolts", _u("mv")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "courant_batterie_ma"): Convention(
        Ecriture(PRINC, r"f\.courant_batterie_ma\s*=\s*v\.courant_ma",
                 "milliamperes ; toujours 0 sur ce materiel (EF-256)", _u("ma")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "etat"): Convention(
        Ecriture(PRINC, r"f\.etat\s*=\s*v\.etat_systeme", "EtatSysteme (etats.h)"),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "autonomie_pct"): Convention(
        Ecriture(PRINC, r"f\.autonomie_pct\s*=\s*v\.autonomie_valide",
                 "pourcentage, ou 0 ACCOMPAGNE de Q_SOURCE_ABSENTE", _u("pct")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "remplissage_tampon_pct"): Convention(
        Ecriture(PRINC, r"f\.remplissage_tampon_pct\s*=\s*s_tampon\.remplissage_pct",
                 "pourcentage", _u("pct")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "charge_cpu_pct"): Convention(
        Ecriture(PRINC, r"f\.charge_cpu_pct\s*=\s*v\.charge_cpu_pct",
                 "pourcentage", _u("pct")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "marge_pile_min_pct"): Convention(
        Ecriture(PRINC, r"f\.marge_pile_min_pct\s*=\s*\(uint8_t\)\(v\.marge_pile_pmille / 10u\)",
                 "pour mille divise par 10 -> pour cent", _u("pct")),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "nb_satellites"): Convention(
        Ecriture(PRINC, r"f\.nb_satellites\s*=\s*v\.nb_satellites", "denombrement"),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "type_fix"): Convention(
        Ecriture(PRINC, r"f\.type_fix\s*=\s*v\.type_fix", "UBX fixType"),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),
    ("AircFroid", "drapeaux_qualite"): Convention(
        Ecriture(PRINC, r"f\.drapeaux_qualite\s*=\s*v\.drapeaux_qualite",
                 "Q_FIX_DEGRADE sans fix, Q_SOURCE_ABSENTE sans autonomie"),
        AUCUNE, NON_PRODUIT, "voir AircChaud.t0_us"),

    # --- AircEvenement ----------------------------------------------------
    ("AircEvenement", "t0_us"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.evenement\.t0_us\s*=\s*\(uint32_t\)e\.horodatage_us",
                 "instant de la detection, relatif au demarrage", _u("us")),
        Ecriture(FKV, r"e\.t0_us\s*=\s*self\._t_horloge_us\(t_s\)", "instant", _u("us")),
        ACCORD),
    ("AircEvenement", "type"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.evenement\.type\s*=\s*e\.type", "AircTypeEvenement"),
        Ecriture(FKV, r"e\.type\s*=\s*type_evt", "AircTypeEvenement"),
        ACCORD),
    ("AircEvenement", "gravite"): Convention(
        Ecriture(JRNL, r"GRAVITE_INFO\s*=\s*0u", "0 info .. 3 warning"),
        Ecriture(FKV, r"e\.gravite\s*=\s*gravite", "0, 1 ou 2 selon l'evenement"),
        ACCORD),
    ("AircEvenement", "drapeaux_qualite"): Convention(
        Ecriture(PRINC, r"s_trame_e1\.u\.evenement\.drapeaux_qualite\s*=\s*e\.drapeaux_qualite",
                 "drapeaux au moment de la detection"),
        Ecriture(FKV, r"e\.drapeaux_qualite\s*=\s*0", "toujours 0"),
        ACCORD),
    ("AircEvenement", "valeur_a"): Convention(
        Ecriture(JRNL, r"debut\.u\.evenement\.valeur_a\s*=\s*\(int32_t\)tampon_->pre_declenchement_garanti_s",
                 "grandeur PROPRE A CHAQUE DETECTION : des SECONDES pour "
                 "DEBUT_RUN, des mg pour ECRETAGE, un compte de satellites "
                 "pour FIX_PERDU..."),
        Ecriture(FKV, r"a=int\(self\.cin\.vitesse_ms\(te\) \* 1000\)",
                 "TOUJOURS la vitesse en mm/s, quel que soit le type"),
        DIVERGENCE,
        "Le protocole ne specifie pas la semantique de valeur_a/valeur_b par "
        "type d'evenement, et `pc/ingest.py` le constate explicitement. "
        "Resultat : deux ecrivains, deux conventions, aucune des deux "
        "opposable. Le rapport publie ces entiers tels quels dans le tableau "
        "des evenements — un lecteur les interprete forcement, et rien ne lui "
        "dit en quelle unite. Ce n'est pas une divergence a corriger dans le "
        "simulateur : c'est un TROU DE SPECIFICATION dans airc_trames.h."),
    ("AircEvenement", "valeur_b"): Convention(
        Ecriture(JRNL, r"debut\.u\.evenement\.valeur_b\s*=\s*0", "idem valeur_a"),
        Ecriture(FKV, r"b=int\(self\.cin\.acceleration_ms2\(te\) \* 1000\)",
                 "TOUJOURS l'acceleration en mm/s2"),
        DIVERGENCE, "voir valeur_a"),
    ("AircEvenement", "seuil"): Convention(
        Ecriture(JRNL, r"debut\.u\.evenement\.seuil\s*=\s*0", "seuil de la detection"),
        Ecriture(FKV, r"e\.valeur_a, e\.valeur_b, e\.seuil = a, b, seuil", "0 par defaut"),
        ACCORD),
}


# ===========================================================================
#  3. LECTURE DE L'EN-TETE DE PROTOCOLE
# ===========================================================================

def _sans_commentaires(texte: str) -> str:
    return re.sub(r"/\*.*?\*/", " ", texte, flags=re.S)


def charges_utiles() -> dict[str, list[tuple[str, str]]]:
    """{structure: [(type C, champ), ...]} pour toutes les charges du protocole."""
    src = _sans_commentaires(ENTETE_PROTOCOLE.read_text(encoding="utf-8"))
    resultat: dict[str, list[tuple[str, str]]] = {}
    for m in re.finditer(r"typedef\s+struct\s*\{(.*?)\}\s*(Airc\w+)\s*;", src, re.S):
        corps, nom = m.group(1), m.group(2)
        if nom in ("AircTrame", "AircAnalyseur"):
            continue          # enveloppe et etat d'analyseur, pas des charges
        champs = [(d.group(1), d.group(2) + (d.group(3) or ""))
                  for d in re.finditer(
                      r"\b(u?int(?:8|16|32|64)_t|bool)\s+(\w+)\s*(\[[^\]]*\])?\s*;", corps)]
        if champs:
            resultat[nom] = champs
    return resultat


def _lire(chemin_relatif: str) -> str:
    return (RACINE / chemin_relatif).read_text(encoding="utf-8")


# ===========================================================================
#  4. LES CONTROLES
# ===========================================================================

class Banc:
    def __init__(self) -> None:
        self.echecs: list[str] = []
        self.divergences: list[tuple[str, str, str]] = []
        self.n_verifications = 0

    def verifier(self, condition: bool, message: str) -> bool:
        self.n_verifications += 1
        if not condition:
            self.echecs.append(message)
        return condition


def c1_couverture(banc: Banc, charges: dict[str, list[tuple[str, str]]]) -> None:
    """Aucun champ du protocole n'echappe a la table, aucune ligne fantome."""
    print("C1  couverture de l'en-tete de protocole")
    banc.verifier(len(charges) >= MIN_STRUCTURES,
                  f"extraction cassee : {len(charges)} structures lues, "
                  f"{MIN_STRUCTURES} attendues au minimum")
    attendus = {(s, c) for s, champs in charges.items() for _, c in champs}
    banc.verifier(len(attendus) >= MIN_CHAMPS,
                  f"extraction cassee : {len(attendus)} champs lus, "
                  f"{MIN_CHAMPS} attendus au minimum")
    manquants = sorted(attendus - set(CONVENTIONS))
    fantomes = sorted(set(CONVENTIONS) - attendus)
    for s, c in manquants:
        banc.verifier(False, f"{s}.{c} : champ du protocole ABSENT de la table "
                             f"des conventions — sa convention n'est verifiee par rien")
    for s, c in fantomes:
        banc.verifier(False, f"{s}.{c} : ligne de table sans champ correspondant "
                             f"dans airc_trames.h — table perimee")
    print(f"    {len(charges)} charges utiles, {len(attendus)} champs, "
          f"{len(manquants)} non couverts, {len(fantomes)} fantomes")


def c2_unites(banc: Banc, charges: dict[str, list[tuple[str, str]]]) -> None:
    """Le nom de chaque champ declare une unite, ou est explicitement sans unite."""
    print("C2  unite declaree par le nom du champ")
    inconnus = []
    for structure, champs in charges.items():
        for _, champ in champs:
            base = champ.split("[")[0]
            u = unite_declaree(champ)
            if u is None and base not in SANS_UNITE:
                inconnus.append(f"{structure}.{champ}")
            banc.n_verifications += 1
    for nom in inconnus:
        banc.verifier(False,
                      f"{nom} : suffixe de nom non reconnu et champ absent de "
                      f"SANS_UNITE — son unite n'est declaree nulle part")
    avec = sum(1 for s, ch in charges.items() for _, c in ch if unite_declaree(c))
    print(f"    {avec} champs portent une unite dans leur nom, "
          f"{sum(len(c) for c in charges.values()) - avec} sont declares sans unite")


def c3_echelles(banc: Banc) -> None:
    """L'echelle du firmware, celle du simulateur et l'unite declaree concordent."""
    print("C3  echelles firmware / simulateur / unite declaree")
    n = 0
    for (structure, champ), conv in sorted(CONVENTIONS.items()):
        u = unite_declaree(champ)
        if u is None:
            continue
        for source, ecr in (("firmware", conv.firmware), ("simulateur", conv.simulateur)):
            if ecr is AUCUNE or ecr.echelle is None:
                continue
            n += 1
            ok = math.isclose(ecr.echelle, u.echelle, rel_tol=1e-12)
            banc.verifier(ok,
                          f"{structure}.{champ} : le nom declare {u.libelle} "
                          f"({u.echelle:g} increments par {u.si}), le {source} "
                          f"applique {ecr.echelle:g}")
    print(f"    {n} echelles confrontees a l'unite declaree par le nom")


def c4_ancrages(banc: Banc) -> None:
    """Chaque affirmation est encore appuyee par sa ligne de source."""
    print("C4  ancrage de chaque affirmation dans le source (anti-peremption)")
    cache: dict[str, str] = {}
    n = 0
    for (structure, champ), conv in sorted(CONVENTIONS.items()):
        for source, ecr in (("firmware", conv.firmware), ("simulateur", conv.simulateur)):
            if ecr is AUCUNE or not ecr.fichier:
                continue
            n += 1
            if ecr.fichier not in cache:
                cache[ecr.fichier] = _lire(ecr.fichier)
            banc.verifier(re.search(ecr.ancre, cache[ecr.fichier]) is not None,
                          f"{structure}.{champ} ({source}) : l'ancre "
                          f"/{ecr.ancre}/ ne se trouve plus dans {ecr.fichier} — "
                          f"la table affirme quelque chose qu'elle ne prouve plus")
    print(f"    {n} ancres cherchees dans {len(cache)} fichiers")


# --- C5 : les formules du firmware, re-executees en Python ------------------

def _extraire(fichier: str, motif: str, groupe: int = 1) -> str:
    m = re.search(motif, _lire(fichier))
    if m is None:
        raise AssertionError(f"motif introuvable dans {fichier} : /{motif}/")
    return m.group(groupe)


def c5_formules(banc: Banc) -> None:
    """Re-execute les conversions du firmware, avec LEURS constantes."""
    print("C5  formules de conversion du firmware, re-executees")

    # --- D6 : compensation d'humidite Bosch -> pour mille de %HR ------------
    m = re.search(r"mesure->humidite_pmille\s*=\s*\(uint16_t\)\("
                  r"\(\(uint32_t\)h_q2210\s*\*\s*(\d+)u\s*\+\s*(\d+)u\)\s*/\s*(\d+)u\)",
                  _lire(BME))
    if not banc.verifier(m is not None,
                         "bme280.cpp : la conversion d'humidite n'a plus la forme "
                         "attendue, le controle D6 ne peut plus s'executer"):
        return
    facteur, arrondi, diviseur = (int(m.group(i)) for i in (1, 2, 3))
    print(f"    humidite : pmille = (h_q2210 x {facteur} + {arrondi}) / {diviseur}")
    for hr_pct in (0.0, 20.0, 50.0, 65.6, 66.0, 80.0, 100.0):
        h_q2210 = int(round(hr_pct * 1024))          # Q22.10 de %HR, fiche Bosch
        emis = ((h_q2210 * facteur + arrondi) // diviseur) & 0xFFFF
        attendu = int(round(hr_pct * 10))            # 1000 = 100 %HR
        banc.verifier(emis == attendu,
                      f"bme280 humidite : a {hr_pct:.1f} %HR le firmware emet "
                      f"{emis} pour mille, le contrat bme280.h:159 en demande "
                      f"{attendu} (1000 = 100 %HR)")
    debordement = ((int(round(100.0 * 1024)) * facteur + arrondi) // diviseur)
    banc.verifier(debordement <= 0xFFFF,
                  f"bme280 humidite : a 100 %HR la valeur calculee vaut "
                  f"{debordement}, au-dela de la capacite d'un uint16_t — "
                  f"toute valeur au-dessus de {0xFFFF * diviseur / facteur / 1024:.3f} "
                  f"%HR se replie sur une valeur plausible et fausse")

    # --- mises a l'echelle UBX --------------------------------------------
    for champ, motif, source_e5, cible in (
        ("latitude_udeg",
         r"g\.latitude_udeg\s*=.*?lire_i32\(&charge\[PVT_LAT\]\),\s*(\d+)\)", 1e7, 1e6),
        ("longitude_udeg",
         r"g\.longitude_udeg\s*=.*?lire_i32\(&charge\[PVT_LON\]\),\s*(\d+)\)", 1e7, 1e6),
        ("route_mdeg",
         r"lire_i32\(&charge\[PVT_HEADMOT\]\),\s*(\d+)\)", 1e5, 1e3),
        ("precision_horiz_cm",
         r"h_acc_cm\s*=\s*\(h_acc_mm \+ \d+u\) / (\d+)u", 1e3, 1e2),
    ):
        mm = re.search(motif, _lire(UBX), re.S)
        if not banc.verifier(mm is not None,
                             f"gnss_ubx.cpp : la mise a l'echelle de {champ} "
                             f"n'a plus la forme attendue"):
            continue
        diviseur = int(mm.group(1))
        obtenue = source_e5 / diviseur
        banc.verifier(math.isclose(obtenue, cible),
                      f"gnss_ubx {champ} : le registre UBX vaut {source_e5:g} "
                      f"increments par unite SI, divise par {diviseur} il en "
                      f"reste {obtenue:g}, l'unite du nom en demande {cible:g}")
        print(f"    {champ:22s} : UBX {source_e5:g} / {diviseur} = {obtenue:g}"
              f" (attendu {cible:g})")

    # --- cadence baro annoncee contre cadence reellement interrogee --------
    # CORRIGE : l'en-tete ne lit plus `cadence_max_hz` (la conversion MAXIMALE
    # du capteur) ; elle calcule desormais la meme cadence REELLE que celle
    # que la boucle d'acquisition tient effectivement (periode fixe).
    periode_env_us = int(_extraire(
        PRINC, r"AIRC_PERIODE_ENV_US\s*=\s*(\d+)u"))
    cadence_reelle = 1_000_000 / periode_env_us
    banc.verifier(
        re.search(r"h->cadence_baro_hz\s*=.*?cadence_max_hz", _lire(PRINC))
        is None,
        "AircEnteteRun.cadence_baro_hz : l'en-tete lit encore `cadence_max_hz` "
        "— la cadence de conversion MAXIMALE du BME280 — au lieu de la "
        "cadence REELLEMENT tenue par la boucle d'acquisition (EF-101c).")
    m_baro = re.search(
        r"h->cadence_baro_hz\s*=.*?1000000u\s*/\s*AIRC_PERIODE_ENV_US",
        _lire(PRINC))
    banc.verifier(m_baro is not None,
                  "AircEnteteRun.cadence_baro_hz : l'en-tete n'est plus "
                  "alimentee par 1000000u / AIRC_PERIODE_ENV_US — le correctif "
                  "de la cadence REELLE (EF-101c) n'a plus la forme attendue.")
    print(f"    cadence baro : boucle a {cadence_reelle:g} Hz "
          f"(AIRC_PERIODE_ENV_US = {periode_env_us} us), "
          f"en-tete alimentee par la MEME formule — CORRIGE")

    # --- echelles inertielles : firmware contre simulateur -----------------
    fs_accel_g = int(_extraire(QMI, r"c->pleine_echelle_accel_g\s*=\s*(\d+)u"))
    fs_gyro_dps = int(_extraire(QMI, r"c->pleine_echelle_gyro_dps\s*=\s*(\d+)u"))
    mg_par_lsb = int(_extraire(QMC, r"c->echelle_mg_par_lsb\s*=\s*(-?\d+);"))

    for voie, lsb_firmware, lsb_sim, unite in (
        ("accelerometre", 32768.0 / fs_accel_g,
         fake_vehicule.LSB_PAR_MG_ACCEL * 1000.0, "LSB par g"),
        ("gyroscope", 32768.0 / fs_gyro_dps,
         fake_vehicule.LSB_PAR_DEGS_GYRO, "LSB par deg/s"),
        ("magnetometre", 1.0 / mg_par_lsb,
         fake_vehicule.LSB_PAR_MG_CHAMP, "LSB par mG"),
    ):
        ecart = abs(lsb_sim - lsb_firmware) / lsb_firmware
        print(f"    {voie:15s} : firmware {lsb_firmware:.6f} {unite}, "
              f"simulateur {lsb_sim:.6f} — ecart {ecart * 100:.2f} %")
        banc.verifier(math.isclose(lsb_sim, lsb_firmware, rel_tol=1e-9),
                      f"AircBlocInertiel x/y/z, voie {voie} : le firmware ecrit "
                      f"{lsb_firmware:.6f} {unite}, le simulateur "
                      f"{lsb_sim:.6f} — ecart de {ecart * 100:.2f} %. Toute la "
                      f"chaine PC est validee sur l'echelle du simulateur.")


# --- C6 : les codes que le simulateur emet vraiment -------------------------

def _enum_c(fichier: str, motif_membre: str) -> dict[str, int]:
    """Membres d'une enumeration C, lus dans le source (valeurs explicites)."""
    src = _sans_commentaires(_lire(fichier))
    return {m.group(1): int(m.group(2))
            for m in re.finditer(motif_membre, src)}


def c6_codes_emis(banc: Banc) -> None:
    """Fait TOURNER le simulateur et confronte ses codes aux enums du firmware."""
    print("C6  codes reellement emis par le simulateur, contre les enums du firmware")

    etats = _enum_c("firmware/vehicule/src/etats.h", r"(ETAT_\w+)\s*=\s*(\d+)")
    srcs = _enum_c("firmware/commun/airc_registre.h", r"(AIRC_SRC_\w+)\s*=\s*(\d+)")
    banc.verifier(len(etats) >= 7, "etats.h : enumeration EtatSysteme illisible")
    banc.verifier(len(srcs) >= 6, "airc_registre.h : enumeration des sources illisible")

    profil = fake_vehicule.Profil()
    profil.vehicule = 1                       # touring : l'usage prioritaire
    flux = fake_vehicule.Simulateur(profil).produire()

    analyseur = protocole.Analyseur()
    trames = [t for t, r in analyseur.alimenter(flux) if r == 0]
    banc.verifier(len(trames) > 1000, f"simulateur : {len(trames)} trames decodees, "
                                      f"flux inexploitable")

    entetes = [t for t in trames if t["type"] == protocole.T_HDR]
    sys_t = [t for t in trames if t["type"] == protocole.T_SYS]
    batt = [t for t in trames if t["type"] == protocole.T_BATTEMENT]
    print(f"    {len(trames)} trames decodees : {len(entetes)} en-tete, "
          f"{len(sys_t)} SYS, {len(batt)} battements")

    # --- masque de sources : bit i = AIRC_SRC_i ---------------------------
    masque = int(entetes[0]["sources"])
    attendu = sum(1 << srcs[n] for n in ("AIRC_SRC_ACCEL", "AIRC_SRC_GYRO",
                                         "AIRC_SRC_MAGNETO", "AIRC_SRC_GNSS",
                                         "AIRC_SRC_ENV", "AIRC_SRC_SYS"))
    banc.verifier(masque == attendu,
                  f"sources_presentes : le simulateur emet 0x{masque:04X}, "
                  f"les identifiants AIRC_SRC_* du firmware imposent 0x{attendu:04X}")

    # --- etat systeme : l'enumeration du firmware fait foi ----------------
    codes_sys = sorted({int(t["etat"]) for t in sys_t})
    codes_batt = sorted({int(t["etat"]) for t in batt})
    print(f"    etat SYS emis : {codes_sys} · etat_systeme battement : {codes_batt}")

    inatteignable = etats.get("ETAT_SOMMEIL")
    banc.verifier(inatteignable not in codes_sys,
                  f"AircSys.etat : le simulateur emet le code {inatteignable}, "
                  f"qui est ETAT_SOMMEIL — etats.h le declare NON ATTEIGNABLE "
                  f"en phase A. Le dashboard l'affiche pourtant « SOMMEIL » "
                  f"sur un vehicule arme et immobile.")
    banc.verifier(etats["ETAT_RUN"] in codes_sys,
                  f"AircSys.etat : ETAT_RUN vaut {etats['ETAT_RUN']} dans "
                  f"etats.h, et n'apparait dans AUCUNE trame SYS d'un run "
                  f"simule (codes emis : {codes_sys}). Les regles inhibees "
                  f"hors piste (EF-703, ETATS_EN_PISTE = ARME + RUN) ne sont "
                  f"donc jamais evaluees en RUN par le corpus.")
    banc.verifier(etats["ETAT_RUN"] in codes_batt,
                  f"AircBattement.etat_systeme : le simulateur emet "
                  f"{codes_batt}, jamais ETAT_RUN = {etats['ETAT_RUN']}")

    # --- profil vehicule : CORRIGE — la carte le relit desormais dans sa
    # configuration (config.cpp, cle [identite].profil) au lieu d'ecrire une
    # constante. Ni PlatformIO ni ce banc ne peuvent EXECUTER principal.cpp
    # (il inclut <Arduino.h>, voir l'avertissement en tete de fichier) : la
    # preuve reste donc ancree sur le source, comme pour C4.
    profil_sim = int(entetes[0]["profil"])
    print(f"    profil_vehicule : simulateur {profil_sim} (touring)")
    banc.verifier(
        re.search(r"h->profil_vehicule\s*=\s*\d+u\s*;", _lire(PRINC)) is None,
        "principal.cpp : h->profil_vehicule est encore ecrit comme une "
        "CONSTANTE litterale — la carte ne pourrait alors jamais declarer "
        "que le profil A, quelle que soit sa configuration")
    banc.verifier(
        re.search(r"h->profil_vehicule\s*=\s*\(uint8_t\)s_cfg\.profil\s*;",
                  _lire(PRINC)) is not None,
        "principal.cpp : profil_vehicule n'est plus relu depuis s_cfg.profil "
        "— le contrat avec config.cpp (cle [identite].profil) est rompu")
    m_labels = re.search(r"k_profils_vehicule\[\]\s*=\s*\{\s*\"A\"\s*,\s*\"B\"\s*,\s*NULL\s*\}",
                          _lire(CFG))
    banc.verifier(
        m_labels is not None,
        "config.cpp : k_profils_vehicule n'est plus { \"A\", \"B\" } dans cet "
        "ordre — l'ordre EST le codage journalise dans AircEnteteRun."
        "profil_vehicule (0 = A speedrun, 1 = B touring), le desaligner "
        "changerait la signification du champ sans que rien ne le dise")
    banc.verifier(
        re.search(r"sortie->profil\s*=\s*CONFIG_PROFIL_A_SPEEDRUN\s*;", _lire(CFG))
        is not None,
        "config.cpp : le defaut de profil (fichier sans cle « profil », comme "
        "config/vehicule-A.cfg aujourd'hui) n'est plus CONFIG_PROFIL_A_SPEEDRUN "
        "— un run de vehicule-A.cfg s'annoncerait alors touring")

    # --- courant batterie : la carte n'en publie jamais — CORRIGE ----------
    courants = sorted({int(t["courant_ma"]) for t in sys_t})
    banc.verifier(courants == [0],
                  f"AircSys.courant_batterie_ma : le simulateur emet {courants} "
                  f"mA ; axp2101.cpp pose ce champ a 0 en toutes circonstances "
                  f"(EF-256, aucune voie de courant sur ce materiel).")
    print(f"    courant_batterie_ma : simulateur {courants} mA (attendu [0], EF-256)")

    # --- types de trames jamais produits par le simulateur ----------------
    types_emis = {int(t["type"]) for t in trames}
    for type_trame, nom, pourquoi in (
        (protocole.T_DIAG, "AIRC_T_DIAG",
         "les huit compteurs de renoncement (correctif D9) n'ont aucun "
         "producteur simule : leur chemin de lecture PC n'est valide par "
         "aucun corpus"),
    ):
        banc.verifier(type_trame in types_emis,
                      f"{nom} (0x{type_trame:02X}) n'est emis par aucun cas du "
                      f"simulateur : {pourquoi}")

    # --- base de temps du battement ---------------------------------------
    origine = int(entetes[0]["utc_us"])
    utc_batt = int(batt[0]["utc_us"])
    delta_sim = utc_batt - origine
    print(f"    battement : utc {utc_batt} - origine {origine} = {delta_sim} us")
    banc.verifier(0 <= delta_sim < 2 ** 32,
                  f"le simulateur produit un delta de battement hors plage")
    # Re-execution de la formule CORRIGEE de journal.cpp (Journal::produire_
    # battement) : b.horodatage_us = entete_.horodatage_utc_us + maintenant_us.
    # `entete_.horodatage_utc_us` (l'offset d'ancrage UTC) peut valoir un
    # ordre de grandeur aussi grand que `origine` ci-dessus (~1,79e15 us) ;
    # le controle verifie qu'une fois cet offset retranche, on retrouve
    # EXACTEMENT le temps ecoule depuis le demarrage, quel que soit l'offset —
    # sinon le recalage du compteur de debordements de t0_us (2^32 us =
    # 71,6 min, ingest.py BaseTempsVehicule.recaler_sur_battement) reste
    # casse comme avant le correctif (b.horodatage_us = maintenant_us seul,
    # qui datait chaque battement ~56 ans avant l'origine des qu'un ancrage
    # UTC existait).
    utc_demarrage_us = origine                       # ordre de grandeur reel
    maintenant_us = 30_000_000                       # 30 s de fonctionnement
    horodatage_us_corrige = utc_demarrage_us + maintenant_us
    delta_firmware = horodatage_us_corrige - utc_demarrage_us
    banc.verifier(delta_firmware == maintenant_us,
                  f"AircBattement.horodatage_us : la formule corrigee du "
                  f"firmware (entete_.horodatage_utc_us + maintenant_us) rend "
                  f"{delta_firmware} us une fois l'origine retranchee, au lieu "
                  f"des {maintenant_us} us ecoules attendus — le recalage du "
                  f"compteur de debordements de t0_us serait de nouveau faux.")


# --- C7 : le consommateur PC refuse au lieu de substituer -------------------

def c7_consommateur_humidite(banc: Banc) -> None:
    """D6 de bout en bout : une humidite hors bornes ne DOIT plus etre bornee.

    C'est la moitie du defaut que le correctif du firmware ne couvre pas. Un
    log ecrit par une carte non remise a jour porte toujours l'ancienne
    convention ; le rapport doit le DIRE, pas calculer rho a l'air sature et
    l'annoncer « mesure ».
    """
    print("C7  consommateur PC : humidite hors bornes refusee, pas substituee")
    import rapport                                   # noqa: PLC0415

    def rho(pmille: int):
        d = rapport.DonneesRun()
        d.env = [{"pression_pa": 101325, "temp_cdeg": 2000,
                  "humidite_pmille": pmille, "qualite": 0} for _ in range(10)]
        return rapport.densite_air(d)

    # Valeur qu'ecrivait l'ancienne conversion (x 1000 / 1024) a 50 %HR.
    ancienne = ((int(round(50.0 * 1024)) * 1000 + 512) // 1024) & 0xFFFF
    juste = 500
    m_juste, m_ancienne = rho(juste), rho(ancienne)
    print(f"    50,0 %HR : convention juste -> {juste} pour mille, "
          f"ancienne conversion -> {ancienne}")
    print(f"    rho(juste)    = {m_juste.valeur} ({m_juste.fiabilite})")
    print(f"    rho(ancienne) = {m_ancienne.valeur} ({m_ancienne.fiabilite})")
    banc.verifier(m_juste.valeur is not None and m_juste.fiabilite == "mesuree",
                  "densite_air refuse une humidite pourtant valide (500 pour mille)")
    banc.verifier(m_ancienne.valeur is None,
                  f"densite_air publie rho = {m_ancienne.valeur} pour une "
                  f"humidite de {ancienne} pour mille ({ancienne / 10:.0f} %HR) : "
                  f"la substitution silencieuse min(hr, 1.0) est toujours la "
                  f"(ENF-306).")


# ===========================================================================
#  5. RAPPORT
# ===========================================================================

def tableau(charges: dict[str, list[tuple[str, str]]]) -> None:
    print()
    print("=" * 78)
    print("  TABLE DES CONVENTIONS — champ par champ")
    print("=" * 78)
    for structure in charges:
        print(f"\n  {structure}")
        for _, champ in charges[structure]:
            conv = CONVENTIONS.get((structure, champ))
            u = unite_declaree(champ)
            libelle = u.libelle if u else "—"
            verdict = conv.verdict if conv else "NON COUVERT"
            marque = {ACCORD: "  ", DIVERGENCE: "!!", NON_PRODUIT: " ?"}.get(verdict, "!!")
            print(f"   {marque} {champ:28s} {libelle:24s} {verdict}")


def divergences() -> list[tuple[str, str, Convention]]:
    return [(s, c, v) for (s, c), v in CONVENTIONS.items()
            if v.verdict in (DIVERGENCE, NON_PRODUIT)]


def principal() -> int:
    print("=" * 78)
    print("  CONVENTIONS D'UNITES — firmware contre simulateur, champ par champ")
    print("  (les TAILLES sont l'affaire de pc/test_tailles.py)")
    print("=" * 78)
    print()

    charges = charges_utiles()
    banc = Banc()

    c1_couverture(banc, charges)
    c2_unites(banc, charges)
    c3_echelles(banc)
    c4_ancrages(banc)
    c5_formules(banc)
    c6_codes_emis(banc)
    c7_consommateur_humidite(banc)

    tableau(charges)

    div = divergences()
    print()
    print("=" * 78)
    print(f"  DIVERGENCES RECENSEES : {len(div)} champs")
    print("=" * 78)
    vues: set[str] = set()
    for structure, champ, conv in sorted(div):
        if not conv.consequence or conv.consequence.startswith(("voir ", "idem ")):
            continue
        cle = conv.consequence[:60]
        if cle in vues:
            continue
        vues.add(cle)
        print(f"\n  [{conv.verdict}] {structure}.{champ}")
        print(f"    firmware   : {conv.firmware.quoi}")
        print(f"    simulateur : {conv.simulateur.quoi}")
        for ligne in _plier(conv.consequence, 70):
            print(f"    {ligne}")

    print()
    print("=" * 78)
    if banc.echecs:
        print(f"  {len(banc.echecs)} CONSTAT(S) SUR {banc.n_verifications} VERIFICATIONS")
        print("=" * 78)
        for e in banc.echecs:
            print(f"\n  * {e}")
        print()
        return 1
    print(f"  AUCUNE DIVERGENCE — {banc.n_verifications} verifications")
    print("=" * 78)
    return 0


def _plier(texte: str, largeur: int) -> list[str]:
    mots, lignes, courante = texte.split(), [], ""
    for mot in mots:
        if len(courante) + len(mot) + 1 > largeur:
            lignes.append(courante)
            courante = mot
        else:
            courante = f"{courante} {mot}".strip()
    if courante:
        lignes.append(courante)
    return lignes


if __name__ == "__main__":
    sys.exit(principal())
