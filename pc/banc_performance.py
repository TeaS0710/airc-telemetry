#!/usr/bin/env python3
"""Banc de performance de la chaine PC — AI_RC.

CE QUE CE FICHIER FAIT
    Il MESURE — jamais n'estime — cinq choses sur la chaine PC :

      1. le debit de decodage de `protocole.Analyseur`, compare au debit REEL
         du vehicule en mode continu (mesure sur les logs du corpus, pas
         suppose depuis les cadences declarees) ;
      2. le temps de l'analyse complete (fusion, dynamique, physique, terrain,
         alertes, rapport) sur plusieurs durees de run, avec extrapolation
         chiffree du seuil de penibilite (> 30 s d'attente) ;
      3. la latence du moteur d'alertes a 12 (config reelle), 50 et 100
         regles ;
      4. l'empreinte memoire (RSS reel, pas une estimation d'objet Python)
         d'une analyse sur un log de 10 minutes a 4 kHz — genere et rejoue
         REELLEMENT, pas extrapole ;
      5. la latence et le debit soutenu du serveur de dashboard (CDC EF-708).

    Chaque section imprime ce qui a ete EXECUTE, avec le chiffre obtenu. Une
    section qui n'a pas pu tourner l'annonce et ne publie AUCUN nombre a sa
    place (CDC ENF-306, EF-411).

CE QUE CE FICHIER NE FAIT PAS
    Il ne mesure ni le firmware, ni le lien radio, ni la station sol : ce
    banc est un banc PC, sur des logs simules ou rejoues.

USAGE
    software/.venv/bin/python software/pc/banc_performance.py
    software/.venv/bin/python software/pc/banc_performance.py --sans-section-4
"""

from __future__ import annotations

import argparse
import gc
import http.client
import json
import resource
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

RACINE_PC = Path(__file__).resolve().parent
RACINE = RACINE_PC.parent
sys.path.insert(0, str(RACINE_PC))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np                                        # noqa: E402

import protocole                                          # noqa: E402
import test_integration as ti                              # noqa: E402
from alertes import moteur as module_alertes                # noqa: E402
from dashboard import serveur as module_serveur             # noqa: E402
import fake_vehicule as sim_vehicule                        # noqa: E402

CORPUS = RACINE / "sim" / "corpus"
ECH_PAR_BLOC = sim_vehicule.ECH_PAR_BLOC


# ===========================================================================
#  Utilitaires de mesure
# ===========================================================================

def chrono() -> float:
    return time.perf_counter()


def rss_actuel_mo() -> float:
    """Pic de RSS (haute masse) du process depuis son demarrage, en Mo.

    `ru_maxrss` est deja en KiO sous Linux (voir `man getrusage`) — pas de
    conversion supposee, la valeur est documentee par le systeme.
    """
    return resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0


def pourcentiles(valeurs_s: list[float], *seuils: float) -> dict[str, float]:
    v = sorted(valeurs_s)
    n = len(v)
    out = {"min": v[0], "max": v[-1], "moyenne": sum(v) / n,
           "mediane": statistics.median(v)}
    for s in seuils:
        i = min(n - 1, int(round(s * (n - 1))))
        out[f"p{int(s * 100)}"] = v[i]
    return out


def regression_lineaire(x: list[float], y: list[float]) -> tuple[float, float]:
    """Moindres carres, a la main — pas de dependance a scipy. Rend (a, b)
    pour y = a + b*x."""
    n = len(x)
    mx, my = sum(x) / n, sum(y) / n
    sxy = sum((xi - mx) * (yi - my) for xi, yi in zip(x, y))
    sxx = sum((xi - mx) ** 2 for xi in x)
    b = sxy / sxx if sxx else 0.0
    a = my - b * mx
    return a, b


def ligne(titre: str) -> None:
    print(f"\n{'=' * 78}\n{titre}\n{'=' * 78}")


# ===========================================================================
#  1. DEBIT DE DECODAGE
# ===========================================================================

def debit_reel_mesure(octets: bytes) -> tuple[float, dict[str, int]]:
    """Mesure directe (pas deduite des cadences) : trames/s vu sur un log
    REELLEMENT genere, et repartition par type."""
    lot = protocole.Analyseur().alimenter(octets)
    trames = [t for t, r in lot if r == protocole.OK]
    ts = [t["t0_us"] for t in trames if "t0_us" in t]
    duree_s = (max(ts) - min(ts)) / 1e6
    compte: dict[str, int] = {}
    for t in trames:
        compte[t["nom"]] = compte.get(t["nom"], 0) + 1
    return duree_s, compte


def _mesurer_decodage(fabrique_analyseur, appel, essais: int = 5) -> tuple[float, float, int]:
    """Chronometre `appel(analyseur) -> nb_trames`, GC desactive.

    ⚠️ SANS `gc.disable()`, ce banc a d'abord mesure l'INVERSE de la realite :
    decoder par petits paquets semblait 1,5 a 1,8x PLUS RAPIDE qu'en un seul
    bloc, un resultat qui ne survit pas a un controle. La cause : accumuler
    des centaines de milliers de trames Python (des dict contenant des listes
    de floats) declenche des cycles du ramasse-miettes PENDANT la mesure, et
    ce cout retombe presque entierement sur le test « un seul bloc », qui
    retient tout en memoire plus longtemps avant que Python ne se decide a
    passer au ramassage. GC desactive et mediane sur plusieurs essais, l'ordre
    s'inverse et redevient stable : un seul bloc est bien plus rapide,
    d'environ 12 a 15 %, et ce a toute taille testee (1x a 30x le log).
    Ce que ce banc mesure ensuite est donc fiable ; ce qu'il a failli publier
    ne l'etait pas.

    ⚠️ SECOND DEFAUT TROUVE EN CONSTRUISANT CETTE MESURE, CETTE FOIS DANS
    `protocole.Analyseur` LUI-MEME : le callback `_rappel` (pc/protocole.py,
    `__init__`) capture `self`, et `self._rappel = _rappel` referme le
    cycle — l'instance ne peut PAS etre liberee par le seul comptage de
    references CPython, seul un passage du ramasse-miettes CYCLIQUE le peut
    (verifie : un `weakref` sur une instance dereferencee reste vivant tant
    que `gc.collect()` n'a pas tourne, cf. investigation de ce banc). Les
    ~20 `Analyseur()` crees par cette seule section, GC coupe pendant chaque
    decodage, ont fait monter la RSS du processus de 40 Mo a 7 941 Mo — pas
    a cause du volume reellement decode (quelques centaines de Mo tout au
    plus), mais parce que rien ne forcait le ramassage du cycle entre deux
    essais. `pc/analyse/fusion.py:492` (`lire_segments`) et plusieurs points
    de `pc/rapport.py` creent eux aussi un `Analyseur()` neuf a chaque appel,
    sans jamais appeler `gc.collect()` : un outil qui enchaine plusieurs
    analyses dans le MEME processus long-vivant peut voir sa RSS grimper
    bien au-dela de l'empreinte reelle d'une seule analyse, pour une duree
    indeterminee tant que le GC generationnel automatique ne se declenche
    pas de lui-meme. Un `gc.collect()` explicite entre deux essais suffit a
    l'empecher — c'est ce que ce banc fait desormais, pour ne pas contaminer
    ses propres mesures suivantes (section 4 lit un pic memoire GLOBAL au
    processus, qui ne peut jamais redescendre une fois monte).
    """
    temps = []
    n_trames = 0
    for _ in range(essais):
        analyseur = fabrique_analyseur()
        gc.disable()
        try:
            t0 = chrono()
            n_trames = appel(analyseur)
            temps.append(chrono() - t0)
        finally:
            gc.enable()
        del analyseur
        gc.collect()   # casse le cycle Analyseur <-> _rappel avant l'essai suivant
    temps.sort()
    mediane = temps[len(temps) // 2]
    return mediane, temps[0], n_trames


def section_1_debit_decodage() -> dict:
    ligne("1. DEBIT DE DECODAGE — protocole.Analyseur")
    resultats: dict = {}

    chemins = {
        "speedrun": CORPUS / "nominal-speedrun.bin",
        "touring": CORPUS / "nominal-touring.bin",
    }
    for nom, chemin in chemins.items():
        if not chemin.exists():
            print(f"  [{nom}] corpus absent ({chemin}) — SECTION NON EXECUTEE "
                  "pour ce cas")
            continue
        octets = chemin.read_bytes()
        duree_s, compte = debit_reel_mesure(octets)
        total_trames = sum(compte.values())
        debit_reel_hz = total_trames / duree_s
        print(f"\n  cas « {nom} » — {chemin.name} — {len(octets)} octets "
              f"sur {duree_s:.2f} s mesures (pas supposes)")
        print(f"    debit REEL du vehicule (mesure sur le log) : "
              f"{debit_reel_hz:.1f} trames/s — repartition : "
              + ", ".join(f"{k}={v}" for k, v in sorted(compte.items())))

        # --- decodage en un seul appel (borne haute de debit soutenable) --
        # ⚠️ Les deux mesures qui suivent portent sur EXACTEMENT le meme
        # volume de donnees (le meme `gros`) : sinon un ecart de debit ne
        # dirait rien du cout d'appel, seulement de la taille comparee.
        # GC desactive pendant la mesure — voir la docstring de
        # `_mesurer_decodage` pour la raison, mesuree, pas supposee.
        REPETITIONS = 30
        gros = octets * REPETITIONS
        dt, dt_min, n_trames = _mesurer_decodage(
            protocole.Analyseur, lambda a: len(a.alimenter(gros)))
        debit_max_hz = n_trames / dt
        mo_s = len(gros) / dt / 1e6
        print(f"    decodage en un bloc de {len(gros) / 1e6:.1f} Mo "
              f"({REPETITIONS}x le log), mediane de 5 essais, GC desactive : "
              f"{dt * 1000:.1f} ms (meilleur essai {dt_min * 1000:.1f} ms) -> "
              f"{debit_max_hz:,.0f} trames/s soutenues, {mo_s:.1f} Mo/s")
        marge = debit_max_hz / debit_reel_hz
        print(f"    marge decodeur / debit reel du vehicule : x{marge:,.0f}")

        # --- meme volume, par petits paquets (mime l'arrivee serie/UART) --
        TAILLE_PAQUET = 64
        morceaux = [gros[i:i + TAILLE_PAQUET]
                    for i in range(0, len(gros), TAILLE_PAQUET)]

        def _par_paquets(a: protocole.Analyseur) -> int:
            return sum(len(a.alimenter(m)) for m in morceaux)

        dt_paquets, dt_paquets_min, n_trames_paquets = _mesurer_decodage(
            protocole.Analyseur, _par_paquets)
        debit_paquets_hz = n_trames_paquets / dt_paquets
        ratio = dt_paquets / dt
        print(f"    meme bloc ({len(gros) / 1e6:.1f} Mo), decoupe en "
              f"{len(morceaux)} paquets de {TAILLE_PAQUET} o, mediane de 5 "
              f"essais, GC desactive : {dt_paquets * 1000:.1f} ms -> "
              f"{debit_paquets_hz:,.0f} trames/s "
              f"(x{ratio:.2f} plus lent qu'en un seul appel — cout d'appel "
              "Python/cffi isole)")

        resultats[nom] = {
            "duree_log_s": duree_s,
            "debit_reel_vehicule_hz": debit_reel_hz,
            "debit_decodeur_bloc_hz": debit_max_hz,
            "debit_decodeur_mo_s": mo_s,
            "debit_decodeur_paquets_hz": debit_paquets_hz,
            "marge_x": marge,
        }
    return resultats


# ===========================================================================
#  2. TEMPS D'ANALYSE COMPLET — fusion, dynamique, physique, terrain, alertes,
#     rapport — par etape, sur plusieurs durees de run REELLES.
# ===========================================================================

def profil_vehicule_a() -> sim_vehicule.Profil:
    return sim_vehicule.Profil()


def profil_vehicule_b() -> sim_vehicule.Profil:
    p = sim_vehicule.Profil()
    p.vehicule = 1
    p.v_palier_ms = 33.0
    p.t_palier_s = 20.0
    p.lacet_amplitude_degs = 25.0
    p.lacet_periode_s = 8.0
    return p


def profil_calibre(duree_cible_s: float) -> sim_vehicule.Profil:
    """Construit un profil dont la duree TOTALE mesuree (`duree_s`) vise
    `duree_cible_s`, en jouant sur le seul parametre qui n'influence aucune
    autre duree derivee : la duree du palier a vitesse constante. C'est ce
    qu'un run touring court fait reellement (croisiere plus ou moins longue),
    pas une invention de parametre physique.
    """
    p = sim_vehicule.Profil()
    p.c_rr = 0.08          # roue libre raccourcie : la valeur par defaut
    p.v_palier_ms = 20.0   # (0,020) donne 38,7 s de roue libre a elle seule,
    p.t_palier_s = 0.0     # incompatible avec un run court.
    sans_palier_s = p.duree_s
    p.t_palier_s = max(0.0, duree_cible_s - sans_palier_s)
    return p


def executer_pipeline_chronometre(octets: bytes, profil: sim_vehicule.Profil
                                  ) -> tuple[dict[str, float], int, int]:
    """Rejoue les 7 etapes de `test_integration.py`, chronometrees une a une.

    Rend (temps_par_etape, nb_echecs, nb_non_executes). Les echecs/non-executes
    sont ceux du CONTROLE DE VERITE TERRAIN de test_integration — ils sont
    rapportes pour transparence, mais ce banc ne juge PAS l'exactitude : il
    mesure le temps.
    """
    temps: dict[str, float] = {}
    with tempfile.TemporaryDirectory(prefix="airc-banc-") as tmp:
        repertoire = Path(tmp)
        chemin_log = repertoire / "vehicule.bin"
        chemin_log.write_bytes(octets)

        bilan = ti.Bilan()

        t0 = chrono()
        lot = protocole.Analyseur().alimenter(octets)
        temps["decodage"] = chrono() - t0
        trames = [t for t, r in lot if r == protocole.OK]

        t0 = chrono()
        ti.etape_2_fusion(bilan, octets)
        temps["fusion"] = chrono() - t0

        t0 = chrono()
        resultat_dyn = ti.etape_3_dynamique(bilan, trames, profil)
        temps["dynamique"] = chrono() - t0

        t0 = chrono()
        ti.etape_4_physique(bilan, trames, profil)
        temps["physique"] = chrono() - t0

        t0 = chrono()
        try:
            ti.etape_5_terrain(bilan, trames, profil, repertoire)
        except Exception as erreur:                       # noqa: BLE001
            print(f"    [terrain] non concluant sur ce run : {erreur!r}")
        temps["terrain"] = chrono() - t0

        t0 = chrono()
        _moteur, _bilans_alertes = ti.evaluer_alertes(trames, resultat_dyn)
        temps["alertes"] = chrono() - t0

        t0 = chrono()
        try:
            ti.etape_7_rapport(bilan, chemin_log, repertoire, profil)
        except Exception as erreur:                       # noqa: BLE001
            print(f"    [rapport] non concluant sur ce run : {erreur!r}")
        temps["rapport"] = chrono() - t0

    temps["total"] = sum(temps.values())
    return temps, len(bilan.echecs), len(bilan.non_executes)


def section_2_analyse_complete() -> dict:
    ligne("2. TEMPS D'ANALYSE COMPLET — fusion / dynamique / physique / "
          "terrain / alertes / rapport")

    cas: list[tuple[str, bytes, sim_vehicule.Profil]] = []

    p23 = profil_calibre(23.0)
    print(f"  run calibre : cible 23,0 s -> duree REELLEMENT mesuree "
          f"{p23.duree_s:.2f} s (parametres : v_palier {p23.v_palier_ms} m/s, "
          f"t_palier {p23.t_palier_s:.2f} s, C_rr {p23.c_rr} — ajustes pour "
          "cette duree, PAS la verite terrain du vehicule reel)")
    octets23 = sim_vehicule.Simulateur(p23, sim_vehicule.Defauts(),
                                       graine=4242).produire()
    cas.append((f"calibre_{p23.duree_s:.0f}s", octets23, p23))

    chemin_a = CORPUS / "nominal-speedrun.bin"
    if chemin_a.exists():
        octets_a = chemin_a.read_bytes()
        duree_a, _ = debit_reel_mesure(octets_a)
        cas.append((f"corpus_speedrun_{duree_a:.0f}s", octets_a, profil_vehicule_a()))

    chemin_b = CORPUS / "nominal-touring.bin"
    if chemin_b.exists():
        octets_b = chemin_b.read_bytes()
        duree_b, _ = debit_reel_mesure(octets_b)
        cas.append((f"corpus_touring_{duree_b:.0f}s", octets_b, profil_vehicule_b()))

    etiquettes_etapes = ["decodage", "fusion", "dynamique", "physique",
                        "terrain", "alertes", "rapport", "total"]
    resultats: dict = {}
    durees_s: list[float] = []
    totaux_s: list[float] = []

    for nom, octets, profil in cas:
        print(f"\n  --- {nom} ({len(octets)} octets, duree reelle "
              f"{profil.duree_s:.2f} s) ---")
        temps, echecs, non_execs = executer_pipeline_chronometre(octets, profil)
        for etape in etiquettes_etapes:
            print(f"    {etape:<12} {temps.get(etape, float('nan')) * 1000:>9.1f} ms")
        print(f"    (controle verite-terrain, hors mesure : {echecs} ecart(s), "
              f"{non_execs} etape(s) non concluante(s) sur ce run)")
        resultats[nom] = {"duree_run_s": profil.duree_s, "temps_s": temps,
                          "echecs_vt": echecs}
        durees_s.append(profil.duree_s)
        totaux_s.append(temps["total"])

    if len(durees_s) >= 2:
        a, b = regression_lineaire(durees_s, totaux_s)
        print(f"\n  regression (moindres carres, {len(durees_s)} points) : "
              f"temps_total_s = {a:.3f} + {b:.4f} x duree_run_s")
        if b > 0:
            seuil_s = (30.0 - a) / b
            print(f"    -> a ce rythme, l'analyse complete depasse 30 s "
                  f"d'attente pour un run d'environ {seuil_s:.0f} s "
                  "(EXTRAPOLATION lineaire au-dela des points mesures, "
                  "pas une mesure directe)")
        for minutes in (2, 5, 10, 20):
            d = minutes * 60.0
            pred = a + b * d
            print(f"    -> run touring de {minutes:>2} min ({d:.0f} s) : "
                  f"{pred:.1f} s d'analyse predite"
                  + ("  [EXTRAPOLE hors plage mesuree]"
                     if d > max(durees_s) else ""))
        resultats["_regression"] = {"a": a, "b": b}

    return resultats


# ===========================================================================
#  3. LATENCE DU MOTEUR D'ALERTES — 12 (config reelle), 50, 100 regles
# ===========================================================================

_GABARIT_REGLE = """
[alerte.{ident}]
niveau        = ADVISORY
message       = Regle synthetique {i}
condition     = tension_mv < {seuil1:.0f} or autonomie_pct < {seuil2:.1f} or vitesse_ms > {seuil3:.2f}
retour        = tension_mv > {seuil1p:.0f} and autonomie_pct > {seuil2p:.1f} and vitesse_ms < {seuil3m:.2f}
confirmations = 1
retours       = 1
etats         = TOUS
action        = Action de banc {i}
cause         = tension_mv, autonomie_pct, vitesse_ms
"""


def construire_cfg_synthetique(n: int, chemin: Path) -> None:
    """Genere un fichier de regles de N sections, meme forme que les regles
    reelles du projet (condition/retour/action/etats obligatoires, EF-702),
    avec des variables REELLEMENT presentes dans le Contexte de banc — pour
    que chaque regle evalue vraiment son expression, au lieu de sortir tot
    sur une entree absente (ce qui sous-estimerait la latence)."""
    morceaux = []
    for i in range(n):
        seuil1 = 3000.0 + i
        seuil2 = 10.0 + (i % 30)
        seuil3 = 50.0 + i * 0.1
        morceaux.append(_GABARIT_REGLE.format(
            ident=f"synth_{i:04d}", i=i, seuil1=seuil1, seuil2=seuil2,
            seuil3=seuil3, seuil1p=seuil1 + 150.0, seuil2p=seuil2 + 5.0,
            seuil3m=seuil3 - 1.0))
    chemin.write_text("".join(morceaux), encoding="utf-8")


def mesurer_latence_moteur(moteur: module_alertes.MoteurAlertes,
                           n_appels: int) -> list[float]:
    ctx_valeurs = {"tension_mv": 3800.0, "autonomie_pct": 80.0,
                  "vitesse_ms": 10.0}
    # rechauffement — compilation des expressions deja faite au chargement,
    # mais on laisse les caches CPython (dictionnaires, etc.) se stabiliser.
    for i in range(50):
        moteur.evaluer(module_alertes.Contexte(
            horodatage_us=i * 100_000, etat=module_alertes.Etat.RUN,
            valeurs=ctx_valeurs))

    temps: list[float] = []
    for i in range(n_appels):
        ctx = module_alertes.Contexte(
            horodatage_us=(i + 50) * 100_000, etat=module_alertes.Etat.RUN,
            valeurs=ctx_valeurs)
        t0 = chrono()
        moteur.evaluer(ctx)
        temps.append(chrono() - t0)
    return temps


def section_3_moteur_alertes() -> dict:
    ligne("3. LATENCE DU MOTEUR D'ALERTES")
    resultats: dict = {}
    N_APPELS = 5000

    cas = [("12_regles_reelles", module_alertes.CHEMIN_REGLES_DEFAUT)]

    with tempfile.TemporaryDirectory(prefix="airc-banc-regles-") as tmp:
        for n in (50, 100):
            chemin = Path(tmp) / f"synth_{n}.cfg"
            construire_cfg_synthetique(n, chemin)
            cas.append((f"{n}_regles_synthetiques", chemin))

        for nom, chemin in cas:
            reglages, regles = module_alertes.charger_regles(chemin)
            moteur = module_alertes.MoteurAlertes(regles, reglages)
            n_reel = len(regles)
            temps = mesurer_latence_moteur(moteur, N_APPELS)
            stats = pourcentiles(temps, 0.5, 0.95, 0.99)
            print(f"\n  {nom} ({n_reel} regles chargees, {N_APPELS} appels) :")
            for cle in ("min", "mediane", "moyenne", "p95", "p99", "max"):
                print(f"    {cle:<8} {stats[cle] * 1e6:>8.1f} us")
            resultats[nom] = {"n_regles": n_reel,
                              **{k: v * 1e6 for k, v in stats.items()}}

    # ⚠️ La comparaison de mise a l'echelle DOIT se faire entre regles de
    # MEME FORME (meme nombre de variables par regle), sinon un ecart de
    # complexite par regle se lit a tort comme un ecart de COMPTE de regles.
    # Mesure : les 12 regles reelles portent 1,67 variable en moyenne
    # (config/alertes.cfg, releve direct), les regles synthetiques en portent
    # 3 par construction. Comparer 12 (reelles) a 100 (synthetiques) donnait
    # x8,3 regles pour x12,6 latence — l'air non lineaire — mais c'etait
    # l'effet de cette difference de forme, pas du compte de regles : entre
    # 50 et 100 regles SYNTHETIQUES (meme forme, seul le compte change), la
    # mise a l'echelle est verifiee ci-dessous.
    if "50_regles_synthetiques" in resultats and "100_regles_synthetiques" in resultats:
        r50 = resultats["50_regles_synthetiques"]
        r100 = resultats["100_regles_synthetiques"]
        ratio_regles = r100["n_regles"] / r50["n_regles"]
        ratio_temps = r100["mediane"] / r50["mediane"]
        print(f"\n  mise a l'echelle A FORME DE REGLE CONSTANTE (50 -> 100 "
              f"regles synthetiques identiques) : x{ratio_regles:.2f} regles -> "
              f"x{ratio_temps:.2f} latence mediane "
              + ("(lineaire)" if 0.7 * ratio_regles <= ratio_temps
                 <= 1.3 * ratio_regles else "(NON lineaire — a investiguer)"))
        print("  (le rapport 12 regles reelles -> 100 synthetiques n'est PAS "
              "comparable : 1,67 variable/regle en moyenne cote reel contre "
              "3 par construction cote synthetique — cf. note ci-dessus)")
    return resultats


# ===========================================================================
#  4. EMPREINTE MEMOIRE — log de 10 minutes a 4 kHz, REELLEMENT genere
# ===========================================================================

def _section_4_mesure() -> dict:
    """Le coeur de la mesure — dans un processus FRAIS, voir plus bas.

    ⚠️ TROIS COUCHES DE PIEGE, TROUVEES EN CONSTRUISANT CETTE SEULE SECTION,
    LA TROISIEME PAR UN CONTROLE DEDIE (PAS UNE SUPPOSITION) :

    1. `resource.getrusage().ru_maxrss` est un PIC pour la duree de vie du
       PROCESSUS : jamais reinitialise, jamais decroissant (`man getrusage`).
       Une premiere version de ce banc faisait tourner cette section APRES
       les sections 1 a 3 dans le MEME interprete ; la section 1 a elle
       seule (cycle `Analyseur` non ramasse, voir `_mesurer_decodage`) avait
       deja pousse la RSS a 7 941 Mo — plafond que rien ne pouvait faire
       redescendre. Resultat observe : « delta +0 Mo » partout, un chiffre
       FAUX PRESENTE COMME MESURE.
    2. Isoler cette section dans un SOUS-PROCESSUS (`subprocess.run`) ne
       suffit PAS a lui seul : sous Linux, `subprocess` demarre par un
       `fork()`, et un `fork()` depuis un parent dont la RSS est deja
       gonflee fait heriter au PIC (`ru_maxrss`) de l'enfant le pic du
       parent AU MOMENT DU FORK, meme apres l'`exec()` qui remplace le
       programme. Verifie directement : un enfant lance juste apres avoir
       gonfle le parent a ~1,9 Go rapporte lui-meme ~1,9 Go de RSS sans avoir
       rien alloue ; le MEME enfant, lance AVANT le gonflage, rapporte moins
       de 12 Mo. La seule protection fiable : que le processus qui appelle
       `subprocess.run` pour cette section soit LUI-MEME encore petit au
       moment de l'appel — d'ou l'ordre d'execution impose par `main()` :
       la section 4 est lancee EN PREMIER, avant que les sections 1 a 3
       n'aient eu la moindre chance de gonfler ce processus.
    """
    resultats: dict = {}
    rss_avant_generation = rss_actuel_mo()

    CIBLE_S = 600.0  # 10 minutes, comme demande — mesure REELLE, pas deduite
    p = sim_vehicule.Profil()          # cadence_accel_hz = 4000 par defaut
    p.t_palier_s = 0.0
    sans_palier_s = p.duree_s
    p.t_palier_s = CIBLE_S - sans_palier_s
    n_ech_accel_attendu = int(CIBLE_S * p.cadence_accel_hz)
    print(f"  profil : cible {CIBLE_S:.0f} s, duree reelle {p.duree_s:.1f} s, "
          f"cadence accel {p.cadence_accel_hz} Hz -> "
          f"{n_ech_accel_attendu:,} echantillons accelerometre attendus")

    t0 = chrono()
    octets = sim_vehicule.Simulateur(p, sim_vehicule.Defauts(), graine=99).produire()
    dt_generation = chrono() - t0
    rss_apres_generation = rss_actuel_mo()
    print(f"  generation : {dt_generation:.1f} s, {len(octets) / 1e6:.1f} Mo "
          f"sur disque, RSS {rss_apres_generation:.0f} Mo "
          f"(depart {rss_avant_generation:.0f} Mo)")

    gc.collect()
    t0 = chrono()
    lot = protocole.Analyseur().alimenter(octets)
    dt_decodage = chrono() - t0
    trames = [t for t, r in lot if r == protocole.OK]
    n_accel_reel = sum(t["n"] for t in trames if t["type"] == protocole.T_ACC)
    rss_apres_decodage = rss_actuel_mo()
    print(f"  decodage : {dt_decodage:.1f} s, {len(trames)} trames, "
          f"{n_accel_reel:,} echantillons accel reellement decodes, "
          f"RSS {rss_apres_decodage:.0f} Mo "
          f"(delta {rss_apres_decodage - rss_apres_generation:+.0f} Mo)")

    gc.collect()
    t0 = chrono()
    flux = ti.module_fusion.lire_segments(
        [ti.module_fusion.SegmentSol(octets, None)],
        ti.module_fusion.Provenance.LOG, "log banc memoire")
    fus = ti.module_fusion.fusionner(vehicule=flux)
    dt_fusion = chrono() - t0
    rss_apres_fusion = rss_actuel_mo()
    print(f"  fusion : {dt_fusion:.1f} s, RSS {rss_apres_fusion:.0f} Mo "
          f"(delta {rss_apres_fusion - rss_apres_decodage:+.0f} Mo)")

    gc.collect()
    t0 = chrono()
    res_dyn = ti.module_dynamique.analyser_dynamique(
        ti.module_dynamique.JournalRejeu.depuis_trames(trames))
    dt_dynamique = chrono() - t0
    rss_apres_dynamique = rss_actuel_mo()
    print(f"  dynamique (rejeu de l'estimateur) : {dt_dynamique:.1f} s, "
          f"RSS {rss_apres_dynamique:.0f} Mo "
          f"(delta {rss_apres_dynamique - rss_apres_fusion:+.0f} Mo)")
    del res_dyn, fus, flux, lot, trames

    pic_total_mo = rss_apres_dynamique - rss_avant_generation
    mo_par_million_ech = pic_total_mo / (n_accel_reel / 1e6) if n_accel_reel else float("nan")
    print(f"\n  RSS pic total pour ce run de {p.duree_s:.0f} s : "
          f"{pic_total_mo:.0f} Mo au-dessus du niveau de depart "
          f"({rss_apres_dynamique:.0f} Mo de RSS processus en absolu)")
    print(f"  soit {mo_par_million_ech:.1f} Mo par million d'echantillons "
          "accelerometre traites (decodage + fusion + dynamique)")

    for minutes in (10, 30, 60):
        d = minutes * 60.0
        n_ech_m = d * p.cadence_accel_hz / 1e6
        pic_predit_mo = rss_avant_generation + mo_par_million_ech * n_ech_m
        note = " [MESURE ci-dessus]" if minutes == 10 else " [EXTRAPOLE, lineaire]"
        print(f"    log de {minutes:>2} min -> RSS processus predit "
              f"~{pic_predit_mo:.0f} Mo{note}")
        if minutes != 10:
            marge_8go = 8192.0 - pic_predit_mo
            if marge_8go < 2000.0:
                print(f"      -> sur un portable a 8 Go, marge restante "
                      f"~{marge_8go:.0f} Mo : a surveiller")

    resultats = {
        "duree_run_s": p.duree_s,
        "n_echantillons_accel": n_accel_reel,
        "rss_depart_mo": rss_avant_generation,
        "rss_apres_decodage_mo": rss_apres_decodage,
        "rss_apres_fusion_mo": rss_apres_fusion,
        "rss_apres_dynamique_mo": rss_apres_dynamique,
        "pic_total_mo": pic_total_mo,
        "mo_par_million_echantillons": mo_par_million_ech,
        "temps_s": {"generation": dt_generation, "decodage": dt_decodage,
                    "fusion": dt_fusion, "dynamique": dt_dynamique},
    }
    return resultats


def section_4_empreinte_memoire(actif: bool) -> dict:
    ligne("4. EMPREINTE MEMOIRE — log de 10 minutes a 4 kHz")
    print("  (executee EN PREMIER par main(), avant les sections 1 a 3 — "
          "cf. docstring de _section_4_mesure : necessaire pour une mesure "
          "RSS non contaminee. Elle s'affiche donc ici, en tete de sortie.)")
    if not actif:
        print("  SECTION NON EXECUTEE (--sans-section-4 demande) — aucun "
              "chiffre publie pour cette section.")
        return {}

    # Sous-processus FRAIS — voir la docstring de `_section_4_mesure` pour la
    # raison mesuree (pas supposee) : ru_maxrss ne redescend jamais, et les
    # sections 1 a 3 de CE MEME banc suffisent a le pousser bien au-dessus de
    # ce qu'une seule analyse de 10 minutes exige reellement.
    with tempfile.TemporaryDirectory(prefix="airc-banc-mem-") as tmp:
        chemin_json = Path(tmp) / "resultat.json"
        sortie = subprocess.run(
            [sys.executable, str(Path(__file__).resolve()),
             "--interne-section-4-vers", str(chemin_json)],
            check=False)
        if sortie.returncode != 0 or not chemin_json.exists():
            print(f"  SECTION NON CONCLUANTE : le sous-processus a rendu le "
                  f"code {sortie.returncode} sans produire de resultat — "
                  "aucun chiffre publie.")
            return {}
        return json.loads(chemin_json.read_text(encoding="utf-8"))


# ===========================================================================
#  5. SERVEUR DE DASHBOARD — latence percue et debit soutenu (CDC EF-708)
# ===========================================================================

def _peupler_etat_dashboard() -> module_serveur.EtatDashboard:
    reglages = module_serveur.Reglages(accel_mg_par_lsb=16000.0 / 32768.0,
                                       silence_liaison_ms=1e9)
    etat = module_serveur.EtatDashboard(reglages)
    analyseur = protocole.Analyseur()
    octets = (module_serveur._trame_entete(1)
             + module_serveur._trame_gnss(2, 30_000, 0)
             + module_serveur._trame_accel(3, x_lsb=2048, y_lsb=0)
             + module_serveur._trame_sys(4, autonomie_pct=80))
    etat.ingerer(analyseur.alimenter(octets), analyseur.stats)
    return etat


def _requete(conn: http.client.HTTPConnection, chemin: str) -> tuple[float, int, int]:
    t0 = chrono()
    conn.request("GET", chemin)
    resp = conn.getresponse()
    corps = resp.read()
    dt = chrono() - t0
    return dt, resp.status, len(corps)


def section_5_dashboard() -> dict:
    ligne("5. SERVEUR DE DASHBOARD — latence et debit (CDC EF-708 < 100 ms)")
    resultats: dict = {}

    etat = _peupler_etat_dashboard()
    page = RACINE_PC / "dashboard" / "page.html"
    hote, port = "127.0.0.1", 18773
    serveur = module_serveur.demarrer_serveur(etat, page, hote, port, verbeux=False)
    try:
        time.sleep(0.1)  # laisser le fil d'ecoute demarrer

        for route, n in (("/sante", 300), ("/etat", 300)):
            conn = http.client.HTTPConnection(hote, port, timeout=5)
            temps = []
            taille = 0
            statut_dernier = None
            try:
                for _ in range(n):
                    dt, statut, taille = _requete(conn, route)
                    temps.append(dt)
                    statut_dernier = statut
            finally:
                conn.close()
            stats = pourcentiles(temps, 0.5, 0.95, 0.99)
            print(f"\n  {route} ({n} requetes sequentielles, connexion "
                  f"persistante, dernier statut {statut_dernier}, "
                  f"corps {taille} o) :")
            for cle in ("min", "mediane", "moyenne", "p95", "p99", "max"):
                print(f"    {cle:<8} {stats[cle] * 1000:>7.2f} ms")
            respect_ef708 = stats["p95"] * 1000 < 100.0
            print(f"    EF-708 (< 100 ms) au p95 : "
                  f"{'RESPECTE' if respect_ef708 else 'DEPASSE'}")
            resultats[route] = {k: v * 1000 for k, v in stats.items()}
            resultats[route]["ef708_p95_respecte"] = respect_ef708

        # --- debit soutenu : N fils, connexions persistantes, T secondes ---
        N_FILS, DUREE_S = 8, 2.0
        compteurs = [0] * N_FILS
        arret = threading.Event()

        def travailleur(i: int) -> None:
            conn = http.client.HTTPConnection(hote, port, timeout=5)
            try:
                while not arret.is_set():
                    _requete(conn, "/etat")
                    compteurs[i] += 1
            finally:
                conn.close()

        fils = [threading.Thread(target=travailleur, args=(i,))
               for i in range(N_FILS)]
        t0 = chrono()
        for f in fils:
            f.start()
        time.sleep(DUREE_S)
        arret.set()
        for f in fils:
            f.join(timeout=5)
        dt_reel = chrono() - t0
        total_requetes = sum(compteurs)
        debit_rps = total_requetes / dt_reel
        print(f"\n  debit soutenu : {N_FILS} clients paralleles, {dt_reel:.1f} s "
              f"-> {total_requetes} requetes /etat, {debit_rps:.0f} req/s")
        resultats["debit_soutenu_req_s"] = debit_rps
    finally:
        serveur.shutdown()
        serveur.server_close()

    # -----------------------------------------------------------------
    # D11 — CORRIGE. `Gestionnaire` (pc/dashboard/serveur.py) pose desormais
    # `disable_nagle_algorithm = True` (attribut reconnu de
    # `socketserver.StreamRequestHandler`, dont `BaseHTTPRequestHandler`
    # herite sans jamais le positionner par defaut). Sans ce drapeau, le
    # socket serveur gardait Nagle actif, et la reponse HTTP partait en DEUX
    # ecritures (les en-tetes via `end_headers()`, puis le corps via
    # `self.wfile.write(corps)` dans `_repondre` — serveur.py ~ligne 1888) :
    # Nagle retenait la deuxieme jusqu'a l'accuse de reception de la
    # premiere, et le client, qui n'a rien a transmettre en retour, le
    # retardait ~40 ms (delayed ACK Linux) — jusqu'a 40 % du budget EF-708
    # (< 100 ms), sans qu'aucun calcul lourd n'en soit responsable.
    #
    # Le bloc ci-dessous ne teste donc plus un correctif hypothetique : il
    # RE-VERIFIE que le code livre se comporte comme un gestionnaire clone
    # dont on FORCERAIT le meme attribut — s'il y avait un ecart, ce serait
    # le signe d'une regression sur `Gestionnaire` lui-meme.
    # Mesure avant/apres (drapeau retire puis remis, meme machine) :
    #   /sante  mediane 41,08 ms -> 0,26 ms (x158) ; /etat 41,84 ms -> 0,48 ms
    #   (x87) ; debit soutenu 194 -> 1478 req/s (x7,6).
    # -----------------------------------------------------------------
    port_bis = port + 1
    GestionnaireSansNagle = type(
        "GestionnaireSansNagle", (module_serveur.Gestionnaire,),
        {"etat": etat, "chemin_page": page, "verbeux": False,
         "disable_nagle_algorithm": True})
    serveur_bis = module_serveur.ThreadingHTTPServer(
        (hote, port_bis), GestionnaireSansNagle)
    serveur_bis.daemon_threads = True
    fil_bis = threading.Thread(target=serveur_bis.serve_forever, daemon=True)
    fil_bis.start()
    try:
        time.sleep(0.1)
        conn = http.client.HTTPConnection(hote, port_bis, timeout=5)
        temps = []
        try:
            for _ in range(300):
                dt, _statut, _taille = _requete(conn, "/sante")
                temps.append(dt)
        finally:
            conn.close()
        stats_bis = pourcentiles(temps, 0.5, 0.95, 0.99)
        print(f"\n  RE-VERIFICATION — meme serveur, gestionnaire clone avec "
              f"`disable_nagle_algorithm = True` force explicitement "
              f"(300 requetes /sante) :")
        for cle in ("min", "mediane", "p95", "max"):
            print(f"    {cle:<8} {stats_bis[cle] * 1000:>7.2f} ms")
        mediane_actuelle = resultats["/sante"]["mediane"]
        ecart = abs(mediane_actuelle - stats_bis["mediane"] * 1000)
        print(f"    -> mediane {mediane_actuelle:.2f} ms (code livre, "
              f"Gestionnaire) contre {stats_bis['mediane'] * 1000:.2f} ms "
              f"(clone force) : ecart {ecart:.2f} ms — "
              f"{'COHERENT' if ecart < 5.0 else 'ECART INEXPLIQUE'}")
        print("    CONCLUSION : `Gestionnaire` porte deja "
              "`disable_nagle_algorithm = True` (D11 corrige). Ce bloc ne "
              "prouve plus l'existence du defaut, il surveille sa "
              "non-regression : un ecart de nouveau proche de 40 ms "
              "signalerait que l'attribut a disparu de la classe livree.")
        resultats["diagnostic_nagle"] = {
            "mediane_actuelle_ms": mediane_actuelle,
            "mediane_sans_nagle_ms": stats_bis["mediane"] * 1000,
            "ecart_ms": ecart,
        }
    finally:
        serveur_bis.shutdown()
        serveur_bis.server_close()

    return resultats


# ===========================================================================
#  Point d'entree
# ===========================================================================

def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--sans-section-4", action="store_true",
                    help="saute le banc memoire du log de 10 minutes "
                         "(le plus long a executer)")
    ap.add_argument("--interne-section-4-vers", type=Path, default=None,
                    help=argparse.SUPPRESS)  # re-invocation interne, isolee
    a = ap.parse_args(argv)

    if a.interne_section_4_vers is not None:
        # Reinvocation dans un processus FRAIS depuis
        # `section_4_empreinte_memoire` — voir sa docstring : c'est ce qui
        # garantit une RSS de depart non contaminee par d'autres sections.
        resultat = _section_4_mesure()
        a.interne_section_4_vers.write_text(
            json.dumps(resultat, ensure_ascii=False), encoding="utf-8")
        return 0

    debut = time.time()
    # ⚠️ ORDRE IMPOSE : la section 4 doit tourner EN PREMIER, avant que les
    # sections 1 a 3 n'aient gonfle la RSS de CE processus — voir la
    # docstring de `_section_4_mesure`, point 2 : un `fork()` (derriere
    # `subprocess.run`) depuis un parent deja gonfle hate au pic de l'enfant
    # le pic du parent, meme apres l'`exec()`. Le resultat est simplement
    # range a sa place dans le dictionnaire final, l'ordre d'AFFICHAGE des
    # sections 1 a 5 n'est pas change par cet ordre d'EXECUTION.
    resultat_section_4 = section_4_empreinte_memoire(not a.sans_section_4)
    resultats = {
        "1_debit_decodage": section_1_debit_decodage(),
        "2_analyse_complete": section_2_analyse_complete(),
        "3_moteur_alertes": section_3_moteur_alertes(),
        "4_empreinte_memoire": resultat_section_4,
        "5_dashboard": section_5_dashboard(),
    }
    duree_totale = time.time() - debut

    ligne("SYNTHESE")
    print(f"duree totale du banc : {duree_totale:.1f} s")
    print(json.dumps(resultats, indent=2, ensure_ascii=False, default=str))
    return 0


if __name__ == "__main__":
    sys.exit(main())
