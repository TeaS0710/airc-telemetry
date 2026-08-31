"""Test d'integration de bout en bout de la chaine PC — AI_RC.

CE QUE CE FICHIER FAIT, ET POURQUOI IL EXISTE
    Il enchaine la chaine COMPLETE sur un log SIMULE, puis il compare ce que la
    chaine publie a ce que le simulateur a REELLEMENT mis dans le vehicule.

        sim/fake_vehicule.py   ->  log binaire, graine fixe
        pc/analyse/fusion.py   ->  series, sources (EX-08), integrite
        pc/analyse/dynamique.py->  rejeu de l'estimateur : attitude, derive, g-g
        pc/analyse/physique.py ->  identification de CdA et C_rr (EF-609)
        pc/analyse/terrain.py  ->  decoupage du run sur la geometrie declaree
        pc/alertes/moteur.py   ->  evaluation des regles
        pc/rapport.py          ->  rapport HTML autonome (EF-801)

    ⚠️ LE SEUL TEST QUI PROUVE QUELQUE CHOSE : LA VERITE TERRAIN.
    Le simulateur CONNAIT masse_kg, cda_m2, c_rr, rho_kgm3 et v_palier_ms
    (`sim/fake_vehicule.py`, classe `Profil`). La chaine PC ne voit que le log.
    Si elle ne retrouve pas ces nombres, elle ment — et un chiffre faux presente
    comme juste est le pire defaut possible de ce projet. C'est le seul moyen de
    valider EF-609 sans materiel : on connait la reponse.

CE QUE CE FICHIER NE FAIT PAS
    Il ne teste ni le firmware, ni la station sol, ni le lien radio : le log
    simule n'a pas d'horodatage de reception, donc la latence du lien est
    declaree non mesurable et non verifiee ici.

CONVENTION DE VERDICT
    Chaque verification rend un constat. Rien n'est masque : une tolerance
    depassee est imprimee avec son chiffre et son ecart, et le processus sort
    en code 1. Une verification qui n'a pas pu etre executee est rendue comme
    NON EXECUTEE, jamais comme reussie (ENF-306, EF-411).

USAGE
    software/.venv/bin/python software/pc/test_integration.py
    software/.venv/bin/python software/pc/test_integration.py --rapide
    software/.venv/bin/python software/pc/test_integration.py --graines 20

ETAT MESURE AU 2026-08-05 (graine 1, 12 graines pour le controle de biais)
    68 verifications · 0 ECHEC · duree ~68 s (mesure a jour, commits `3a80692`
    puis `26712fa`). Ce fichier est VERT : les correctifs D6/D7/D8 ci-dessous
    sont EN PLACE et verifies. La liste qui suit reste — a titre d'archive du
    diagnostic qui a motive chaque correctif, et parce que ce test continue de
    verifier explicitement que ces defauts ne sont pas revenus (voir la
    section « 8. modes degrades » : chaque cas D1-D8 y est rejoue et son
    verdict OK est ce qui prouve que le correctif tient) :

    a) VERITE TERRAIN AERO — `detecter_segments_roue_libre` retient un segment
       qui COMMENCE AVANT la coupure des gaz (12 graines sur 12). Cause :
       `_pente_glissante` estime la pente sur une fenetre CENTREE de 0,5 s ;
       0,25 s avant la coupure, cette fenetre voit deja la deceleration et
       declare le point « en roue libre » alors que la vitesse y est encore
       constante. Une seule fenetre d'ajustement contaminee sur vingt suffit :
       CdA -17,7 % de biais moyen (12/12 du meme cote), C_rr +147 %, et
       l'intervalle a 95 % publie sur CdA ne couvre la verite que 3 fois sur
       12. Mesure de controle : en imposant le segment propre 9,0-20,9 s sur
       le meme log, CdA passe de -6,1 % a +1,3 % et C_rr de +67,7 % a -37,7 %,
       les deux intervalles couvrant la verite.

    b) SAUT DE VITESSE GNSS NON FILTRE (D6) — un saut Doppler de +30 m/s
       pendant 0,15 s fait publier une vitesse de pointe de 59,97 +/- 0,05 m/s
       au lieu de 42,0 (+42,8 %), marquee « mesuree », sans aucune reserve :
       0 fixe disqualifie, 0 mise a jour refusee par la porte de l'estimateur
       (innovation acceptee : 30,0 m/s), 0 avertissement dans le rapport.

    c) CAPTEUR FIGE NON DETECTE (D7) — accelerometre bloque sur une valeur
       constante a partir de t = 6 s : aucun drapeau Q_FIGE, filtre declare
       sain, 99,5 % des echantillons declares VALIDES, tangage publie jusqu'a
       82,8 degres sur un vehicule qui reste a plat, sigma annonce 0,0076 rad.

    d) GLISSE ET mu FANTOMES — le cap non encore ancre (CAP_INCERTAIN,
       sigma 0,86 rad) n'est pas disqualifiant : `FLAGS_DISQUALIFIANTS_DEFAUT`
       contient ATTITUDE_INCERTAINE mais pas CAP_INCERTAIN. Resultat, un
       evenement de glisse E10 de 0,58 s, beta_max 31,9 deg, mu_max 5,83, est
       publie comme un FAIT avec 100 % d'echantillons declares valides. Le mu
       maximal du run atteint 7,19 — un coefficient d'adherence superieur a 1
       n'est pas une mesure, c'est un defaut, et rien ne le dit.

    e) FAUX POSITIFS DE FUSION — sur un log NOMINAL, trois anomalies de
       gravite `warning` (`surplus_echantillons`, ecart de 1 echantillon) et
       `integrite.fiable = False`. Convention de bord : les compteurs du
       battement comptent le bloc emis a l'instant du battement, la serie n'y
       compte que l'echantillon date de cet instant. Une gravite qui crie faux
       sur tous les runs ne sera plus lue le jour ou elle comptera.

    f) PERTE DECLAREE NON ANNONCEE (D8) — le pied de run declare 5 640
       echantillons perdus (4,7 % du log) ; la fusion les range dans
       `Integrite.nb_echantillons_perdus_declares` et n'en dit rien : ni
       anomalie, ni ligne de resume.

    g) LA REFERENCE ELLE-MEME (etape 0) — `fake_vehicule.py` produit une
       vitesse discontinue a t = 21,0 s (15,77 -> 0 m/s en 1 ms, soit
       -78 849 m/s2), une acceleration de lancement de 65,8 m/s2 alors que le
       meme `Profil` declare `a_max_ms2 = 12,0`, et deux echelons de cap. Les
       37,1 degres de tangage publies en fin de run et une part du mu aberrant
       viennent de LA, pas de l'estimateur. Un test de verite terrain ne vaut
       que ce que vaut sa verite : c'est pourquoi l'etape 0 existe.

CDC : EF-609, EF-606, EF-607, EF-613, EF-801, EF-906, EX-08, EX-09, ENF-306.
"""

from __future__ import annotations

import argparse
import math
import sys
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent          # .../software
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np                                        # noqa: E402

import fake_vehicule as sim_vehicule                      # noqa: E402
import protocole                                          # noqa: E402
import rapport as module_rapport                          # noqa: E402
from alertes import moteur as module_alertes              # noqa: E402
from analyse import dynamique as module_dynamique         # noqa: E402
from analyse import fusion as module_fusion               # noqa: E402
from analyse import physique as module_physique           # noqa: E402
from analyse import terrain as module_terrain             # noqa: E402

G_MS2 = 9.80665

#: Graine du run de reference. Fixe, donc le resultat est rejouable a
#: l'identique (CDC EX-09) — c'est la condition pour qu'un ecart mesure
#: aujourd'hui soit comparable a celui de demain.
GRAINE_REFERENCE = 1

#: Nombre de graines du controle statistique. Une seule realisation ne separe
#: pas un BIAIS d'une fluctuation : c'est precisement la confusion qu'un test
#: mono-graine laisserait passer.
GRAINES_STATISTIQUE = 12


# ===========================================================================
#  Collecte des constats
# ===========================================================================

VERDICT_OK = "OK"
VERDICT_ECHEC = "ECHEC"
VERDICT_NON_EXECUTE = "NON EXECUTE"


#: Longueur maximale d'un detail imprime. Au-dela on coupe en le DISANT :
#: un detail tronque en silence est une information perdue sans trace.
DETAIL_MAX = 400


def _abreger(texte: str) -> str:
    if len(texte) <= DETAIL_MAX:
        return texte
    return (texte[:DETAIL_MAX]
            + f" […{len(texte) - DETAIL_MAX} caracteres coupes a l'affichage]")


def _motifs_distincts(motifs) -> str:
    """Resume une famille de motifs repetes sans en perdre le nombre."""
    familles: dict[str, int] = {}
    for motif in motifs:
        cle = motif.split(":")[0].strip()
        familles[cle] = familles.get(cle, 0) + 1
    return " | ".join(f"{cle} (x{n})" for cle, n in sorted(familles.items()))


@dataclass
class Constat:
    etape: str
    nom: str
    verdict: str
    detail: str = ""


@dataclass
class Bilan:
    constats: list[Constat] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)

    # -- primitives --------------------------------------------------------

    def exiger(self, etape: str, nom: str, vrai: bool, detail: str = "") -> bool:
        self.constats.append(
            Constat(etape, nom, VERDICT_OK if vrai else VERDICT_ECHEC, detail))
        return bool(vrai)

    def non_execute(self, etape: str, nom: str, motif: str) -> None:
        """⚠️ Ni reussite ni echec : on ne rend compte que de ce qu'on a fait
        tourner."""
        self.constats.append(Constat(etape, nom, VERDICT_NON_EXECUTE, motif))

    def noter(self, texte: str) -> None:
        """Observation qui n'est pas un verdict — un fait a lire."""
        self.notes.append(texte)

    def comparer(self, etape: str, nom: str, mesure: float | None,
                 verite: float, tolerance_relative: float,
                 unite: str = "") -> bool:
        """Compare une grandeur publiee a la verite terrain du simulateur."""
        if mesure is None or not math.isfinite(mesure):
            self.constats.append(Constat(
                etape, nom, VERDICT_ECHEC,
                f"grandeur non publiee (verite {verite:.6g} {unite})"))
            return False
        ecart = mesure / verite - 1.0 if verite != 0.0 else math.inf
        vrai = abs(ecart) <= tolerance_relative
        self.constats.append(Constat(
            etape, nom, VERDICT_OK if vrai else VERDICT_ECHEC,
            f"mesure {mesure:.6g} {unite} · verite {verite:.6g} {unite} · "
            f"ecart {100 * ecart:+.1f} % · tolerance +/- "
            f"{100 * tolerance_relative:.0f} %"))
        return vrai

    def comparer_absolu(self, etape: str, nom: str, mesure: float | None,
                        verite: float, tolerance: float, unite: str = "") -> bool:
        if mesure is None or not math.isfinite(mesure):
            self.constats.append(Constat(
                etape, nom, VERDICT_ECHEC,
                f"grandeur non publiee (verite {verite:.6g} {unite})"))
            return False
        ecart = mesure - verite
        vrai = abs(ecart) <= tolerance
        self.constats.append(Constat(
            etape, nom, VERDICT_OK if vrai else VERDICT_ECHEC,
            f"mesure {mesure:.6g} {unite} · verite {verite:.6g} {unite} · "
            f"ecart {ecart:+.6g} {unite} · tolerance +/- {tolerance:.6g} {unite}"))
        return vrai

    # -- restitution -------------------------------------------------------

    @property
    def echecs(self) -> list[Constat]:
        return [c for c in self.constats if c.verdict == VERDICT_ECHEC]

    @property
    def non_executes(self) -> list[Constat]:
        return [c for c in self.constats if c.verdict == VERDICT_NON_EXECUTE]

    def imprimer(self) -> None:
        etape_courante = None
        for c in self.constats:
            if c.etape != etape_courante:
                etape_courante = c.etape
                print(f"\n--- {etape_courante}")
            marque = {VERDICT_OK: "  ok  ", VERDICT_ECHEC: " ECHEC",
                      VERDICT_NON_EXECUTE: " n/ex "}[c.verdict]
            print(f"[{marque}] {c.nom}")
            if c.detail:
                print(f"           {_abreger(c.detail)}")

        if self.notes:
            print("\n--- observations (faits, pas verdicts)")
            for note in self.notes:
                print(f"  · {note}")

        n = len(self.constats)
        print("\n" + "=" * 74)
        print(f"{n} verifications · {len(self.echecs)} ECHEC(S) · "
              f"{len(self.non_executes)} non executee(s)")
        if self.echecs:
            print("\nECHECS :")
            for c in self.echecs:
                print(f"  - [{c.etape}] {c.nom}")
                if c.detail:
                    print(f"      {_abreger(c.detail)}")
        print("=" * 74)


# ===========================================================================
#  Etape 0 — la reference elle-meme est-elle physique ?
# ===========================================================================

def etape_0_coherence_simulateur(bilan: Bilan,
                                 profil: sim_vehicule.Profil) -> None:
    """Verifie la VERITE TERRAIN avant de s'en servir pour juger la chaine.

    ⚠️ Un test de verite terrain ne vaut que ce que vaut sa verite. Si la
    trajectoire simulee contient une discontinuite, l'estimateur produira une
    aberration — et on l'accuserait a tort. Cette etape mesure d'abord la
    coherence du simulateur, pour que chaque ecart trouve plus loin soit
    imputable a la bonne moitie de la chaine.
    """
    etape = "0. coherence de la verite terrain"
    cinematique = sim_vehicule.Cinematique(profil)

    # Continuite de la vitesse : aucun saut ne doit exceder ce que
    # l'acceleration maximale declaree autorise sur un pas de 1 ms.
    pas = 1e-3
    instants = np.arange(0.0, profil.duree_s, pas)
    vitesses = np.asarray([cinematique.vitesse_ms(t) for t in instants])
    sauts = np.abs(np.diff(vitesses))
    i_pire = int(np.argmax(sauts))
    saut_max = float(sauts[i_pire])
    bilan.comparer_absolu(
        etape, "la vitesse simulee est continue",
        saut_max, 0.0, profil.a_max_ms2 * pas, "m/s")
    if saut_max > profil.a_max_ms2 * pas:
        bilan.noter(
            f"discontinuite de vitesse a t = {instants[i_pire]:.3f} s : "
            f"{vitesses[i_pire]:.2f} -> {vitesses[i_pire + 1]:.2f} m/s en "
            f"{pas * 1000:.0f} ms, soit "
            f"{cinematique.acceleration_ms2(instants[i_pire + 1]):.0f} m/s2. "
            "Toute aberration d'attitude a cet instant vient de la reference, "
            "pas de l'estimateur.")

    # L'acceleration reellement produite doit respecter le a_max declare : le
    # champ existe dans le meme `Profil`, il n'est pas decoratif.
    accelerations = np.asarray([cinematique.acceleration_ms2(t)
                                for t in np.arange(profil.t_arret_initial_s,
                                                   profil.duree_s - 2.5, 0.005)])
    pire = float(np.max(np.abs(accelerations)))
    bilan.comparer_absolu(
        etape, "l'acceleration simulee respecte a_max_ms2 declare",
        pire, 0.0, profil.a_max_ms2, "m/s2")

    # Le cap ne doit pas sauter : un echelon de cap fabrique une vitesse de
    # lacet infinie, donc une derive et une glisse qui n'existent pas.
    caps = np.asarray([cinematique.lacet_rad(t) for t in instants])
    saut_cap = float(np.max(np.abs(np.diff(caps))))
    # 1 ms a la vitesse de lacet nominale maximale : quelques centiemes de degre.
    limite = math.radians(profil.lacet_amplitude_degs) * \
        2.0 * math.pi / profil.lacet_periode_s * pas * 2.0
    bilan.comparer_absolu(etape, "le cap simule est continu",
                          saut_cap, 0.0, limite, "rad")


# ===========================================================================
#  Etape 1 — le simulateur produit le log
# ===========================================================================

def etape_1_simuler(bilan: Bilan, profil: sim_vehicule.Profil,
                    graine: int) -> bytes:
    """Produit le log de reference et verifie qu'il est rejouable (EX-09)."""
    etape = "1. sim/fake_vehicule.py"

    octets = sim_vehicule.Simulateur(profil, sim_vehicule.Defauts(),
                                     graine=graine).produire()
    bis = sim_vehicule.Simulateur(profil, sim_vehicule.Defauts(),
                                  graine=graine).produire()
    autre = sim_vehicule.Simulateur(profil, sim_vehicule.Defauts(),
                                    graine=graine + 1).produire()

    bilan.exiger(etape, "log non vide", len(octets) > 100_000,
                 f"{len(octets)} octets")
    bilan.exiger(etape, "meme graine, meme flux (EX-09)", octets == bis,
                 f"graine {graine}")
    bilan.exiger(etape, "graine differente, flux different", octets != autre,
                 f"graines {graine} et {graine + 1}")
    return octets


# ===========================================================================
#  Etape 2 — fusion
# ===========================================================================

def etape_2_fusion(bilan: Bilan, octets: bytes) -> module_fusion.Fusion:
    etape = "2. pc/analyse/fusion.py"

    flux = module_fusion.lire_segments(
        [module_fusion.SegmentSol(octets, None)],
        module_fusion.Provenance.LOG, "log simule")
    fus = module_fusion.fusionner(vehicule=flux)

    bilan.exiger(etape, "aucune trame rejetee par le CRC",
                 flux.stats.crc_faux == 0 and flux.stats.malformees == 0,
                 f"crc_faux {flux.stats.crc_faux}, "
                 f"malformees {flux.stats.malformees}")

    attendues = {"accel", "gyro", "magneto", "gnss", "env", "sys"}
    bilan.exiger(etape, "sources decouvertes dans l'en-tete (EX-08)",
                 attendues <= fus.sources.exploitables,
                 f"exploitables : {sorted(fus.sources.exploitables)}")

    bilan.exiger(etape, "series inertielles construites",
                 {"accel", "gyro", "magneto"} <= set(fus.blocs),
                 ", ".join(f"{n}={len(s)}" for n, s in sorted(fus.blocs.items())))

    bilan.exiger(etape, "pied de run present, fin normale",
                 fus.integrite.pied_present and fus.integrite.fin_normale is True,
                 f"tronque={fus.integrite.tronque}")

    # ⚠️ Verification de non-regression sur les FAUX POSITIFS : un log nominal
    # ne doit pas produire d'anomalie de gravite warning, sinon la gravite ne
    # veut plus rien dire et personne ne la lira le jour ou elle comptera.
    warnings = [a for a in fus.anomalies if a.gravite == "warning"]
    bilan.exiger(etape, "aucune anomalie 'warning' sur un log nominal",
                 not warnings,
                 " | ".join(f"{a.code}: {a.message}" for a in warnings)
                 or "aucune")

    bilan.exiger(etape, "integrite declaree fiable sur un log nominal",
                 fus.integrite.fiable,
                 "manques : " + ", ".join(
                     f"{m.nom}={m.manquants}"
                     for m in fus.integrite.manques.values()))

    return fus


# ===========================================================================
#  Etape 3 — rejeu de l'estimateur
# ===========================================================================

def etape_3_dynamique(bilan: Bilan, trames: list[dict],
                      profil: sim_vehicule.Profil
                      ) -> module_dynamique.ResultatDynamique:
    etape = "3. pc/analyse/dynamique.py"

    res = module_dynamique.analyser_dynamique(
        module_dynamique.JournalRejeu.depuis_trames(trames))

    diag = res.diagnostic
    bilan.exiger(etape, "estimateur sain en fin de run",
                 bool(diag["filtre_sain_en_fin_de_run"]), str(diag["predictions"])
                 + " predictions")
    bilan.exiger(etape, "alignement initial non degrade",
                 not diag["alignement_degrade"],
                 f"accel au repos {diag['accel_repos_ms2']}")
    bilan.exiger(etape, "les portes rejettent pendant les phases dynamiques",
                 int(diag["rejets_porte"]) > 0,
                 f"{diag['rejets_porte']} rejets")

    # --- verite terrain : le vehicule simule ne s'incline JAMAIS -----------
    #
    # Tolerance 3 degres : le simulateur n'introduit aucun roulis ni tangage.
    # Ce qui reste est l'erreur de l'estimateur, et 3 degres est deja le double
    # de sigma_attitude_max_rad (0,05 rad = 2,9 deg) que le module s'autorise.
    t_fin_physique = (profil.t_arret_initial_s + profil.t_lancement_s
                      + profil.t_palier_s + profil.t_roue_libre_s)

    for nom, serie in (("roulis", res.roulis), ("tangage", res.tangage)):
        val = serie.masque_valide()
        avant = val & (serie.t_s < t_fin_physique)
        if not avant.any():
            bilan.non_execute(etape, f"{nom} plat avant la fin de la roue libre",
                              "aucun echantillon valide")
        else:
            pire = float(np.max(np.abs(np.degrees(serie.valeurs[avant]))))
            bilan.comparer_absolu(
                etape, f"{nom} plat sur 0 - {t_fin_physique:.0f} s",
                pire, 0.0, 3.0, "deg")

        if not val.any():
            bilan.non_execute(etape, f"{nom} plat sur le run entier",
                              "aucun echantillon valide")
        else:
            pire_tout = float(np.max(np.abs(np.degrees(serie.valeurs[val]))))
            bilan.comparer_absolu(etape, f"{nom} plat sur le run entier",
                                  pire_tout, 0.0, 3.0, "deg")

    # --- vitesse de pointe vue par l'estimateur ---------------------------
    vs = res.vitesse_sol_ms
    val = vs.masque_valide()
    if val.any():
        bilan.comparer_absolu(etape, "vitesse de pointe rejouee",
                              float(np.max(vs.valeurs[val])),
                              profil.v_palier_ms, 0.30, "m/s")
    else:
        bilan.non_execute(etape, "vitesse de pointe rejouee",
                          "serie de vitesse sol entierement invalide")

    # --- g-g : le diagramme doit exister (EF-607) -------------------------
    bilan.exiger(etape, "enveloppe d'adherence (g-g) construite",
                 res.enveloppe is not None
                 and int(res.enveloppe.nb_points_retenus) > 1000,
                 f"{res.enveloppe.nb_points_retenus} points retenus"
                 if res.enveloppe else "enveloppe absente")

    # --- derive : le vehicule simule ne derive pas ------------------------
    beta = res.beta_fusion
    val = beta.masque_valide()
    if val.any():
        # Le lacet simule est une oscillation de cap a vitesse etablie, sans
        # ripage : la derive vraie est nulle. 5 degres est la marge que le
        # module s'accorde lui-meme (desaccord_beta_rad x 2).
        bilan.comparer_absolu(etape, "derive nulle (vehicule sans ripage)",
                              float(np.max(np.abs(np.degrees(beta.valeurs[val])))),
                              0.0, 5.0, "deg")
    else:
        bilan.non_execute(etape, "derive nulle (vehicule sans ripage)",
                          "beta_fusion entierement invalide")

    bilan.exiger(etape, "aucune glisse sur un run sans glisse",
                 not res.glisses,
                 " | ".join(
                     f"{g.t_debut_s:.2f}-{g.t_fin_s:.2f} s, beta_max "
                     f"{math.degrees(g.beta_max_rad):.1f} deg, mu_max "
                     f"{g.mu_max:.2f}, "
                     f"{100 * g.part_echantillons_valides:.0f} % "
                     "d'echantillons declares valides"
                     for g in res.glisses) or "aucune")

    # ⚠️ PLAUSIBILITE PHYSIQUE : mu est un coefficient d'adherence. Au-dela de
    # ~1,5 ce n'est plus un pneu, c'est un defaut de la chaine ou de l'entree.
    # Le publier sans reserve, c'est publier un chiffre faux presente comme
    # juste — exactement ce que le projet interdit.
    mu = res.mu
    val = mu.masque_valide()
    if val.any():
        bilan.comparer_absolu(etape, "mu publie reste physiquement plausible",
                              float(np.max(mu.valeurs[val])), 0.0, 1.5, "")
    else:
        bilan.non_execute(etape, "mu publie reste physiquement plausible",
                          "serie mu entierement invalide")

    bilan.exiger(etape, "aucun desaccord entre les deux estimateurs (EF-606)",
                 not res.desaccords,
                 f"{len(res.desaccords)} desaccord(s)")

    return res


# ===========================================================================
#  Etape 4 — identification aerodynamique : LE COEUR DU TEST
# ===========================================================================

def _serie_gnss_brute(trames: list[dict]) -> tuple[np.ndarray, np.ndarray,
                                                   np.ndarray]:
    """Temps, module horizontal de la vitesse Doppler, drapeaux qualite."""
    fixes = [t for t in trames if t["type"] == protocole.T_GNSS]
    t_s = np.asarray([f["t0_us"] / 1e6 for f in fixes], dtype=float)
    v = np.hypot(np.asarray([f["v_nord_mms"] for f in fixes], dtype=float) / 1000.0,
                 np.asarray([f["v_est_mms"] for f in fixes], dtype=float) / 1000.0)
    q = np.asarray([f["qualite"] for f in fixes], dtype=np.uint32)
    return t_s, v, q


def _incertitude(trames: list[dict]) -> dict | None:
    """La trame AIRC_T_INCERT du log, ou None si le firmware ne l'emet pas.

    ⚠️ None et {..._pmille: 0} ne disent pas la meme chose : le premier est une
    absence d'information, le second l'affirmation que la grandeur est mesuree.
    """
    for trame in trames:
        if trame["type"] == protocole.T_INCERT:
            return trame
    return None


def _identifier(trames: list[dict], rho: float,
                ) -> module_physique.ResultatIdentification:
    t_s, v, q = _serie_gnss_brute(trames)
    entete = next(t for t in trames if t["type"] == protocole.T_HDR)
    vehicule = module_physique.ParametresVehicule.depuis_entete(
        entete, incert=_incertitude(trames))
    return module_physique.identifier_meilleur_segment(t_s, v, vehicule, rho, q)


def etape_4_physique(bilan: Bilan, trames: list[dict],
                     profil: sim_vehicule.Profil,
                     ) -> module_physique.ResultatIdentification:
    etape = "4. pc/analyse/physique.py — VERITE TERRAIN"

    # --- densite de l'air, depuis le BME280 du log ------------------------
    env = [t for t in trames if t["type"] == protocole.T_ENV]
    densite = module_physique.densite_air_depuis_trame_env(env[len(env) // 2])
    bilan.exiger(etape, "densite de l'air calculee", densite.validite.valide,
                 f"{densite.rho_kg_m3:.4f} kg/m3")
    # Le simulateur a mis rho = 1,204 en dur dans sa physique mais publie une
    # atmosphere a 50 % d'humidite : l'ecart est REEL, pas une erreur de la
    # chaine. Il est mesure ici pour qu'il ne soit pas impute a CdA.
    bilan.comparer(etape, "rho identifie vs rho du simulateur",
                   densite.rho_kg_m3, profil.rho_kgm3, 0.01, "kg/m3")

    # --- masse : elle vient de l'en-tete ----------------------------------
    entete = next(t for t in trames if t["type"] == protocole.T_HDR)
    incert = _incertitude(trames)
    vehicule = module_physique.ParametresVehicule.depuis_entete(
        entete, incert=incert)
    bilan.comparer(etape, "masse relue dans l'en-tete", vehicule.masse_kg,
                   profil.masse_kg, 1e-6, "kg")

    # ⚠️ L'INCERTITUDE DE LA MASSE DOIT AVOIR FAIT TOUT LE CHEMIN : .cfg ->
    # config.cpp -> AIRC_T_INCERT -> decodeur -> ParametresVehicule. Si elle se
    # perd n'importe ou sur ce trajet, l'intervalle de CdA se retrecit sans
    # bruit et redevient FAUX — c'est le defaut que ce projet combat, et il ne
    # se voit sur aucune courbe.
    bilan.exiger(etape, "le log porte sa trame d'incertitude (AIRC_T_INCERT)",
                 incert is not None,
                 f"masse_g_pmille = {incert['masse_g_pmille']}"
                 if incert else "trame absente")
    if incert is not None:
        bilan.comparer(
            etape, "incertitude de masse decodee vs profil du simulateur",
            float(incert["masse_g_pmille"]),
            float(profil.incert_masse_g_pmille), 1e-9, "pour mille")
        bilan.comparer(
            etape, "incertitude-type relative de masse portee par I01",
            vehicule.incertitude_relative_masse,
            (profil.incert_masse_g_pmille / 1000.0) / 1.959964, 1e-6, "")

    # --- detection du segment de roue libre -------------------------------
    t_s, v, q = _serie_gnss_brute(trames)
    segments = module_physique.detecter_segments_roue_libre(t_s, v, q)
    retenus = [s for s in segments if s.retenu]
    bilan.exiger(etape, "un segment de roue libre est retenu", bool(retenus),
                 " | ".join(f"[{s.i_debut}:{s.i_fin}] {s.duree_s:.2f} s"
                            for s in retenus) or "aucun")

    # ⚠️ Le segment de roue libre COMMENCE a la coupure des gaz, pas avant.
    # Un segment qui mord sur le palier de vitesse contient des points ou la
    # deceleration est nulle : ils tirent b vers le bas et a0 vers le haut.
    t_coupure = (profil.t_arret_initial_s + profil.t_lancement_s
                 + profil.t_palier_s)
    if retenus:
        meilleur = max(retenus, key=lambda s: s.v_debut_ms ** 2 - s.v_fin_ms ** 2)
        debut_s = float(t_s[meilleur.i_debut])
        bilan.exiger(
            etape, "le segment retenu ne mord pas sur le palier de vitesse",
            debut_s >= t_coupure - 1e-9,
            f"segment debute a {debut_s:.2f} s, coupure des gaz a "
            f"{t_coupure:.2f} s "
            f"({max(0.0, t_coupure - debut_s) / 0.1:.0f} fixe(s) de palier "
            "inclus)")
    else:
        bilan.non_execute(etape, "le segment retenu ne mord pas sur le palier",
                          "aucun segment retenu")

    # --- identification ---------------------------------------------------
    ident = _identifier(trames, densite.rho_kg_m3)
    bilan.exiger(etape, "identification retenue", ident.retenu,
                 " | ".join(ident.raisons) or "sans reserve")

    if not ident.retenu:
        bilan.non_execute(etape, "CdA identifie vs verite terrain",
                          "identification refusee")
        bilan.non_execute(etape, "C_rr identifie vs verite terrain",
                          "identification refusee")
        return ident

    # ⚠️ TOLERANCES, ET LEUR JUSTIFICATION
    #   CdA a +/- 10 % : la chaine publie elle-meme un intervalle a 95 % de
    #   l'ordre de +/- 13 % sur ce run. Un resultat qui sort de +/- 10 % alors
    #   que son propre intervalle annonce mieux est un chiffre faux presente
    #   comme juste.
    #   C_rr a +/- 30 % : a0 est extrapole vers v2 = 0 depuis une plage de v2
    #   qui n'y descend pas ; il est structurellement moins bien determine que
    #   b. 30 % est large, et c'est deja genereux.
    bilan.comparer(etape, "CdA identifie vs verite terrain",
                   ident.cda_m2, profil.cda_m2, 0.10, "m2")
    bilan.comparer(etape, "C_rr identifie vs verite terrain",
                   ident.crr_apparent, profil.c_rr, 0.30, "")

    bilan.exiger(etape, "IC95 de CdA couvre la verite terrain",
                 ident.cda_ic95 is not None
                 and ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1],
                 f"IC95 [{ident.cda_ic95[0]:.5f} ; {ident.cda_ic95[1]:.5f}] "
                 f"· verite {profil.cda_m2}")
    bilan.exiger(etape, "IC95 de C_rr couvre la verite terrain",
                 ident.crr_ic95 is not None
                 and ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1],
                 f"IC95 [{ident.crr_ic95[0]:.5f} ; {ident.crr_ic95[1]:.5f}] "
                 f"· verite {profil.c_rr}")

    # --- EF-613 : l'intervalle de CdA porte-t-il l'incertitude DOMINANTE ? ---
    # Le simulateur declare la masse a +/- 12 % (miroir de vehicule-A.cfg) et
    # l'ajustement pese ~3 %. Un IC95 qui resterait a 3 % serait un intervalle
    # QUI OMET SON TERME DOMINANT : faux, et invisible sur toute courbe.
    budget = ident.budget_cda
    contrib_b = budget._par_source(module_physique.SOURCE_AJUSTEMENT_B)
    demi_ajust = (module_physique._t_student_95(ident.ddl)
                  * contrib_b.u_relative_source)
    demi_total = ident.incertitude_relative_cda
    bilan.exiger(
        etape, "IC95 de CdA elargi par l'incertitude de masse declaree",
        demi_total > 3.0 * demi_ajust,
        f"ajustement seul +/- {100 * demi_ajust:.1f} % -> total +/- "
        f"{100 * demi_total:.1f} % (masse declaree a +/- "
        f"{profil.incert_masse_g_pmille / 10:.0f} %)")
    bilan.comparer(
        etape, "IC95 de CdA = quadrature (ajustement, masse) — sources "
        "independantes", demi_total,
        math.hypot(demi_ajust, profil.incert_masse_g_pmille / 1000.0),
        0.02, "")
    # La DECOMPOSITION est le livrable : elle dit ou porter l'effort. Sans elle
    # l'operateur voit +/- 12 % et croit que le traitement est en cause.
    bilan.exiger(
        etape, "la decomposition designe la masse comme poste dominant",
        budget.dominante == module_physique.SOURCE_MASSE
        and "PESER" in budget.action_utile,
        budget.texte())
    # ⚠️ ET C_rr NE BOUGE PAS : il ne depend pas de la masse (C_rr = a0/g).
    # L'elargir « par prudence » serait aussi faux que retrecir celui de CdA.
    bilan.exiger(
        etape, "l'IC95 de C_rr est INDIFFERENT a l'incertitude de masse",
        module_physique.SOURCE_MASSE not in ident.budget_crr.parts,
        ident.budget_crr.texte())

    bilan.noter(
        f"identification : a0 = {ident.a0_ms2:.4f} m/s2 (attendu "
        f"{profil.c_rr * G_MS2:.4f}), b = {ident.b_par_m:.6f} /m (attendu "
        f"{profil.rho_kgm3 * profil.cda_m2 / (2 * profil.masse_kg):.6f}), "
        f"r2 = {ident.r2:.4f}, {ident.n_fenetres} fenetres")
    return ident


def etape_4bis_statistique(bilan: Bilan, profil: sim_vehicule.Profil,
                           nb_graines: int) -> None:
    """Separe le BIAIS de la fluctuation — une graine ne le permet pas.

    Une identification bruitee mais juste se disperse autour de la verite. Une
    identification biaisee tombe du meme cote a chaque fois. Seul ce controle
    multi-graines distingue les deux, et c'est la difference entre « imprecis »
    et « faux ».
    """
    etape = f"4bis. biais sur {nb_graines} graines"

    ecarts_cda: list[float] = []
    ecarts_crr: list[float] = []
    couvre_cda = 0
    couvre_cda_ajust = 0
    couvre_crr = 0
    debuts_avant_coupure = 0
    t_coupure = (profil.t_arret_initial_s + profil.t_lancement_s
                 + profil.t_palier_s)

    for graine in range(1, nb_graines + 1):
        octets = sim_vehicule.Simulateur(profil, sim_vehicule.Defauts(),
                                         graine=graine).produire()
        lot = protocole.Analyseur().alimenter(octets)
        trames = [t for t, r in lot if r == protocole.OK]
        t_s, v, q = _serie_gnss_brute(trames)
        segments = [s for s in module_physique.detecter_segments_roue_libre(
            t_s, v, q) if s.retenu]
        if segments:
            meilleur = max(segments,
                           key=lambda s: s.v_debut_ms ** 2 - s.v_fin_ms ** 2)
            if float(t_s[meilleur.i_debut]) < t_coupure - 1e-9:
                debuts_avant_coupure += 1
        ident = _identifier(trames, profil.rho_kgm3)
        if not ident.retenu:
            continue
        ecarts_cda.append(ident.cda_m2 / profil.cda_m2 - 1.0)
        ecarts_crr.append(ident.crr_apparent / profil.c_rr - 1.0)
        if ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1]:
            couvre_cda += 1
        if ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1]:
            couvre_crr += 1
        # ⚠️ CE CONTROLE-CI RESTE INDISPENSABLE, ET IL A FAILLI DISPARAITRE.
        # Depuis que l'incertitude de masse est propagee, l'IC95 total vaut
        # +/- 12 % alors que la dispersion mesuree ici n'est que de 1,4 % : la
        # couverture ci-dessus est desormais trivialement a 100 % et ne teste
        # plus rien de l'ajustement. Or dans CE banc la masse du simulateur EST
        # la masse declaree — l'erreur de pesee ne se materialise jamais, donc
        # l'elargissement n'est pas mis a l'epreuve. On garde donc a part la
        # couverture de l'intervalle D'AJUSTEMENT SEUL, qui est celui dont la
        # calibration se joue ici. La mise a l'epreuve de l'elargissement, elle,
        # demande de tirer des masses fausses : c'est `_diag_masse.py`.
        contrib = ident.budget_cda._par_source(module_physique.SOURCE_AJUSTEMENT_B)
        demi_ajust = (module_physique._t_student_95(ident.ddl)
                      * contrib.u_relative_source * ident.cda_m2)
        if abs(ident.cda_m2 - profil.cda_m2) <= demi_ajust:
            couvre_cda_ajust += 1

    if not ecarts_cda:
        bilan.non_execute(etape, "biais de CdA",
                          "aucune identification retenue")
        return

    ec = np.asarray(ecarts_cda)
    er = np.asarray(ecarts_crr)
    n = ec.size

    bilan.exiger(
        etape, "CdA sans biais systematique", abs(float(ec.mean())) <= 0.05,
        f"biais moyen {100 * ec.mean():+.1f} % · dispersion "
        f"{100 * ec.std():.1f} % · pire ecart {100 * np.abs(ec).max():.1f} % "
        f"· {int(np.sum(ec < 0))}/{n} graines du meme cote")
    bilan.exiger(
        etape, "C_rr sans biais systematique", abs(float(er.mean())) <= 0.20,
        f"biais moyen {100 * er.mean():+.1f} % · dispersion "
        f"{100 * er.std():.1f} % · pire ecart {100 * np.abs(er).max():.1f} % "
        f"· {int(np.sum(er > 0))}/{n} graines du meme cote")

    # Un intervalle a 95 % qui ne couvre la verite que 5 fois sur 20 n'est pas
    # un intervalle : c'est un ornement. Seuil a 80 % pour laisser la place a
    # la fluctuation d'echantillonnage sur douze tirages.
    bilan.exiger(etape, "IC95 de CdA honnete (couverture >= 80 %)",
                 couvre_cda >= 0.80 * n,
                 f"couverture {couvre_cda}/{n} = {100 * couvre_cda / n:.0f} % "
                 "(attendu ~95 %)")
    bilan.exiger(etape, "IC95 de C_rr honnete (couverture >= 80 %)",
                 couvre_crr >= 0.80 * n,
                 f"couverture {couvre_crr}/{n} = {100 * couvre_crr / n:.0f} % "
                 "(attendu ~95 %)")
    # L'ajustement seul, masse supposee exacte : c'est CE terme dont la
    # calibration est mise a l'epreuve ici, la masse du banc etant juste.
    bilan.exiger(
        etape, "IC95 du seul AJUSTEMENT honnete (couverture >= 80 %)",
        couvre_cda_ajust >= 0.80 * n,
        f"couverture {couvre_cda_ajust}/{n} = "
        f"{100 * couvre_cda_ajust / n:.0f} % (attendu ~95 %) — l'IC total, "
        "masse comprise, couvre lui "
        f"{100 * couvre_cda / n:.0f} % et ne discrimine plus a ce banc")
    bilan.exiger(
        etape, "aucun segment ne mord sur le palier de vitesse",
        debuts_avant_coupure == 0,
        f"{debuts_avant_coupure}/{nb_graines} graines ou le segment retenu "
        "debute avant la coupure des gaz")


# ===========================================================================
#  Etape 5 — terrain
# ===========================================================================

def _terrain_de_la_ligne(profil: sim_vehicule.Profil, repertoire: Path,
                         distance_depart_m: float,
                         distance_arrivee_m: float) -> Path:
    """Ecrit un terrain « ligne droite » cale sur la trajectoire simulee.

    Le vehicule simule part de (lat0, lon0) et avance PLEIN NORD ; les deux
    lignes sont donc perpendiculaires a sa route (cap de ligne = 90 deg, plein
    est), et leur largeur declaree couvre largement le bruit de position GNSS
    de 1,5 m.
    """
    def latitude(distance_m: float) -> int:
        # 1 udeg de latitude = 0,1111 m — meme conversion que le simulateur.
        return profil.lat0_udeg + int(round(distance_m / 0.1111))

    texte = f"""[identite]
nom     = LIGNE_SIMULEE
type    = ligne_droite
version = 1

[ligne_depart]
latitude_udeg  = {latitude(distance_depart_m)}
longitude_udeg = {profil.lon0_udeg}
cap_mdeg       = 90000
largeur_cm     = 6000

[ligne_arrivee]
latitude_udeg  = {latitude(distance_arrivee_m)}
longitude_udeg = {profil.lon0_udeg}
cap_mdeg       = 90000
largeur_cm     = 6000

[couloir]
demi_largeur_cm = 1500
alerte_sortie   = 1

[integrite]
crc32 = 0
"""
    chemin = repertoire / "terrain-LIGNE_SIMULEE.cfg"
    chemin.write_text(module_terrain.signer_cfg(texte), encoding="utf-8")
    return chemin


def _instant_a_la_distance(cinematique: sim_vehicule.Cinematique,
                           distance_m: float, duree_s: float) -> float:
    """Instant ou le vehicule simule atteint `distance_m` — verite terrain.

    Dichotomie sur la meme fonction de distance que celle qui a servi a
    fabriquer les positions GNSS : la reference et la mesure parlent donc du
    meme parcours, et l'ecart mesure est bien celui de la chaine.
    """
    bas, haut = 0.0, duree_s
    for _ in range(60):
        milieu = 0.5 * (bas + haut)
        if cinematique.distance_m(milieu) < distance_m:
            bas = milieu
        else:
            haut = milieu
    return 0.5 * (bas + haut)


def etape_5_terrain(bilan: Bilan, trames: list[dict],
                    profil: sim_vehicule.Profil, repertoire: Path
                    ) -> module_terrain.Decoupage | None:
    etape = "5. pc/analyse/terrain.py"

    distance_depart_m, distance_arrivee_m = 60.0, 400.0
    chemin = _terrain_de_la_ligne(profil, repertoire, distance_depart_m,
                                  distance_arrivee_m)
    terrain = module_terrain.charger_terrain(chemin)
    bilan.exiger(etape, "terrain relu et signe",
                 terrain.protege and terrain.crc_declare == terrain.crc_calcule,
                 f"empreinte 0x{terrain.empreinte:08X}")

    fixes, anomalies = module_terrain.fixes_depuis_trames(trames)
    bilan.exiger(etape, "fixes GNSS extraits sans anomalie",
                 bool(fixes) and not anomalies,
                 f"{len(fixes)} fixes · "
                 + (" | ".join(str(a) for a in anomalies) or "aucune anomalie"))

    decoupage = module_terrain.decouper(terrain, fixes)
    bilan.exiger(etape, "le run est decoupe en un segment",
                 len(decoupage.segments_valides) == 1,
                 f"mode {decoupage.mode} · {len(decoupage.segments)} segment(s) "
                 f"· {len(decoupage.franchissements)} franchissement(s)")

    if len(decoupage.segments_valides) == 1:
        segment = decoupage.segments_valides[0]
        cinematique = sim_vehicule.Cinematique(profil)
        t_depart = _instant_a_la_distance(cinematique, distance_depart_m,
                                          profil.duree_s)
        t_arrivee = _instant_a_la_distance(cinematique, distance_arrivee_m,
                                           profil.duree_s)
        # ⚠️ Tolerance 100 ms : la datation d'un franchissement est une
        # INTERPOLATION entre deux fixes a 10 Hz, avec 1,5 m d'incertitude de
        # position. Le module annonce lui-meme ~70 ms sur ce run.
        bilan.comparer_absolu(etape, "duree du run vs verite terrain",
                              segment.duree_s, t_arrivee - t_depart, 0.10, "s")
        bilan.noter(
            f"franchissements : depart mesure a "
            f"{segment.t_debut_us / 1e6:.3f} s (verite {t_depart:.3f} s), "
            f"arrivee a {segment.t_fin_us / 1e6:.3f} s (verite "
            f"{t_arrivee:.3f} s), incertitude annoncee "
            f"{segment.incertitude_ms:.0f} ms")
    else:
        bilan.non_execute(etape, "duree du run vs verite terrain",
                          "le decoupage n'a pas rendu un segment unique")

    couloir = module_terrain.surveiller_couloir(terrain, fixes)
    bilan.exiger(etape, "aucune sortie de couloir sur une trajectoire droite",
                 couloir.evaluable and not couloir.alertes,
                 f"evaluable={couloir.evaluable} · {len(couloir.sorties)} "
                 f"excursion(s) · {len(couloir.alertes)} alerte(s)")
    return decoupage


# ===========================================================================
#  Etape 6 — moteur d'alertes
# ===========================================================================

def _intervalles_ecretes(trames: list[dict], type_trame: int
                         ) -> list[tuple[float, float]]:
    """Fenetres temporelles ou un bloc inertiel porte Q_ECRETE."""
    fenetres: list[tuple[float, float]] = []
    for t in trames:
        if t["type"] != type_trame or not (t["qualite"] & protocole.Q_ECRETE):
            continue
        debut = t["t0_us"] / 1e6
        fenetres.append((debut, debut + t["n"] / max(1, t["cadence_hz"])))
    return fenetres


def _dans(fenetres: list[tuple[float, float]], instant: float) -> bool:
    return any(a <= instant < b for a, b in fenetres)


def evaluer_alertes(trames: list[dict],
                    resultat_dyn: module_dynamique.ResultatDynamique | None,
                    ) -> tuple[module_alertes.MoteurAlertes,
                               list[module_alertes.Bilan]]:
    """Rejoue les regles d'alerte a la cadence GNSS sur les mesures du log.

    ⚠️ CE QUI EST FOURNI, ET CE QUI NE L'EST PAS.
    Ne sont fournies que les variables que le LOG porte reellement. Tout ce qui
    vient du lien radio (silence_radio_ms, rssi_dbm, perte_paquets_pct), du
    couloir (depassement_couloir_m), de la carte SD (sd_presente, sd_libre_pct)
    ou de la voie de courant (encoche_*) est ABSENT — donc les regles
    correspondantes doivent se declarer INDISPONIBLES et se nommer, pas rendre
    « rien a signaler » (CDC EX-08). C'est verifie plus bas.

    ⚠️ L'ETAT DE LA MACHINE EST DEDUIT DE LA VITESSE, PAS DECODE.
    La trame T_SYS porte un champ `etat` numerique, mais AUCUNE correspondance
    entre ce code et `moteur.Etat` n'existe dans le protocole ni dans le
    firmware partage. Plutot que d'inventer la table, on reproduit ici la regle
    du simulateur (v > 0,5 m/s => RUN, sinon ARME) et on le declare.
    """
    moteur = module_alertes.MoteurAlertes.depuis_fichier(
        RACINE / "config" / "alertes.cfg")

    ecretage_acc = _intervalles_ecretes(trames, protocole.T_ACC)
    ecretage_gyr = _intervalles_ecretes(trames, protocole.T_GYR)

    sys_trames = sorted((t for t in trames if t["type"] == protocole.T_SYS),
                        key=lambda t: t["t0_us"])
    evenements = sorted((t for t in trames if t["type"] == protocole.T_EVT),
                        key=lambda t: t["t0_us"])
    fixes = sorted((t for t in trames if t["type"] == protocole.T_GNSS),
                   key=lambda t: t["t0_us"])

    beta_t = beta_v = None
    if resultat_dyn is not None:
        masque = resultat_dyn.beta_fusion.masque_valide()
        if masque.any():
            beta_t = resultat_dyn.beta_fusion.t_s[masque]
            beta_v = resultat_dyn.beta_fusion.valeurs[masque]
    desaccords = ([] if resultat_dyn is None
                  else [(d.t_debut_s, d.t_fin_s) for d in resultat_dyn.desaccords])

    bilans: list[module_alertes.Bilan] = []
    i_sys = 0
    t_debut_us = fixes[0]["t0_us"] if fixes else 0

    for fixe in fixes:
        t_us = int(fixe["t0_us"])
        t_s = t_us / 1e6
        while i_sys + 1 < len(sys_trames) and sys_trames[i_sys + 1]["t0_us"] <= t_us:
            i_sys += 1
        etat_sys = sys_trames[i_sys] if sys_trames else None

        vitesse = math.hypot(fixe["v_nord_mms"], fixe["v_est_mms"]) / 1000.0
        valeurs: dict[str, float | bool] = {
            "vitesse_ms": vitesse,
            "fix_type": float(fixe["fix"]),
            "nb_satellites": float(fixe["nsat"]),
            "precision_horiz_m": fixe["prec_horiz_cm"] / 100.0,
            "precision_vitesse_ms": fixe["prec_vit_mms"] / 1000.0,
            "ecretage_accel": _dans(ecretage_acc, t_s),
            "ecretage_gyro": _dans(ecretage_gyr, t_s),
            # Le log existe et son en-tete a ete relu : l'enregistrement est
            # bien arme. Ce n'est pas une supposition, c'est une constatation.
            "log_arme": True,
        }
        if etat_sys is not None:
            valeurs["tension_mv"] = float(etat_sys["tension_mv"])
            valeurs["autonomie_pct"] = float(etat_sys["autonomie_pct"])

        # Age depuis le dernier evenement de chaque type.
        # ⚠️ Tant qu'aucun evenement de ce type n'a ete journalise, l'age
        # N'EXISTE PAS : la variable est OMISE, ce qui rend la regle
        # indisponible et nommee. Fabriquer un age (« depuis le debut du run »)
        # ferait crier l'alerte impact au demarrage de chaque run — le contraire
        # exact de EF-703, et l'alerte serait ignoree pour toujours.
        for nom, type_evt in (("impact", protocole.EVT_IMPACT),
                              ("tonneau", protocole.EVT_TONNEAU),
                              ("encoche", protocole.EVT_ENCOCHE_PUISSANCE)):
            derniers = [e for e in evenements
                        if e["evt"] == type_evt and e["t0_us"] <= t_us]
            if derniers:
                valeurs[f"evt_{nom}_age_ms"] = (
                    (t_us - derniers[-1]["t0_us"]) / 1000.0)

        if beta_t is not None and beta_t.size:
            i = int(np.searchsorted(beta_t, t_s))
            i = min(max(i, 0), beta_t.size - 1)
            if abs(float(beta_t[i]) - t_s) <= 0.05:
                valeurs["derive_deg"] = math.degrees(float(beta_v[i]))
                valeurs["derive_accord"] = not any(a <= t_s <= b
                                                   for a, b in desaccords)

        etat = (module_alertes.Etat.RUN if vitesse > 0.5
                else module_alertes.Etat.ARME)
        bilans.append(moteur.evaluer(module_alertes.Contexte(
            horodatage_us=t_us, etat=etat, valeurs=valeurs,
            qualite={"vitesse_ms": int(fixe["qualite"]),
                     "fix_type": int(fixe["qualite"]),
                     "nb_satellites": int(fixe["qualite"])})))
    return moteur, bilans


def etape_6_alertes(bilan: Bilan, trames: list[dict],
                    resultat_dyn: module_dynamique.ResultatDynamique) -> None:
    etape = "6. pc/alertes/moteur.py"

    moteur, bilans = evaluer_alertes(trames, resultat_dyn)
    bilan.exiger(etape, "les regles ont ete evaluees a chaque fixe",
                 len(bilans) > 200, f"{len(bilans)} evaluations")

    activations = [e for e in moteur.journal
                   if e.transition is module_alertes.Transition.ACTIVATION]
    bilan.exiger(etape, "aucune alerte sur un run nominal", not activations,
                 " | ".join(f"{e.identifiant} a {e.horodatage_us / 1e6:.2f} s"
                            for e in activations) or "aucune")

    # ⚠️ EX-08 : « aucune alerte » et « je n'ai pas pu regarder » sont deux
    # informations differentes. Les regles dont les entrees ne sont pas dans le
    # log DOIVENT etre nommees — indisponibles ou inhibees — jamais
    # silencieusement muettes.
    nommees: set[str] = set()
    for b in bilans:
        nommees |= {i.identifiant for i in b.indisponibles}
        nommees |= set(b.inhibees)
    attendues_nommees = {"perte_lien", "sortie_couloir", "sd_pleine",
                         "encoche_puissance", "impact", "tonneau"}
    bilan.exiger(etape, "regles sans entrees nommees, jamais muettes (EX-08)",
                 attendues_nommees <= nommees,
                 "manquantes : "
                 + (", ".join(sorted(attendues_nommees - nommees)) or "aucune"))

    # Les regles que le log alimente reellement doivent, elles, etre EVALUEES
    # au moins une fois : une regle jamais evaluee ne protege personne.
    evaluees: set[str] = {r.identifiant for r in moteur.regles}
    for b in bilans:
        evaluees -= {i.identifiant for i in b.indisponibles}
    attendues_evaluees = {"ecretage_imu", "survitesse", "sous_tension"}
    bilan.exiger(etape, "regles alimentees par le log effectivement evaluees",
                 attendues_evaluees <= evaluees,
                 "jamais evaluees : "
                 + (", ".join(sorted(attendues_evaluees - evaluees))
                    or "aucune"))

    # ⚠️ CONSTAT DE PORTEE, PAS UN DEFAUT DE LA CHAINE : `perte_fix` porte un
    # delai d'etablissement de 30 s (acquisition du fix au demarrage). Sur un
    # run de 23 s elle n'est JAMAIS evaluee. Le moteur le dit — c'est ce qu'on
    # verifie ici — mais la regle ne protege pas un run court demarre a froid.
    motifs_perte_fix = {i.motif for b in bilans for i in b.indisponibles
                        if i.identifiant == "perte_fix"}
    bilan.exiger(etape, "perte_fix inevaluable sur 23 s, et le moteur le dit",
                 any("delai" in m for m in motifs_perte_fix),
                 _motifs_distincts(motifs_perte_fix) or "aucun motif")

    dernier = bilans[-1]
    bilan.exiger(etape, "ni master warning ni master caution en fin de run",
                 not dernier.master_warning and not dernier.master_caution,
                 f"warning={dernier.master_warning}, "
                 f"caution={dernier.master_caution}")


# ===========================================================================
#  Etape 7 — rapport HTML
# ===========================================================================

def etape_7_rapport(bilan: Bilan, chemin_log: Path, repertoire: Path,
                    profil: sim_vehicule.Profil) -> None:
    etape = "7. pc/rapport.py"

    donnees = module_rapport.charger_journal(chemin_log)
    params = module_rapport.ParametresRapport(
        titre="AI_RC — test d'integration sur log simule")

    bilan.comparer_absolu(etape, "duree du run relue", donnees.duree_s,
                          profil.duree_s, 0.05, "s")

    serie = module_rapport.serie_gnss(donnees, params)
    pointe = module_rapport.vitesse_de_pointe(serie, params)
    # Tolerance 0,30 m/s = 6 sigma Doppler : au-dela, ce n'est plus le bruit du
    # recepteur, c'est un desaccord de la chaine avec la trajectoire simulee.
    bilan.comparer_absolu(etape, "vitesse de pointe publiee vs verite terrain",
                          pointe.vitesse.valeur, profil.v_palier_ms, 0.30, "m/s")

    # ⚠️ Le segment de roue libre est IMPOSE ici : rapport.py refuse de le
    # detecter tout seul (« en phase A la trainee et le freinage sont
    # indiscernables »). C'est un choix documente du module, pas un manque.
    t_coupure = (profil.t_arret_initial_s + profil.t_lancement_s
                 + profil.t_palier_s)
    t_fin_rl = t_coupure + profil.t_roue_libre_s - 0.1
    segment = module_rapport.segment_roue_libre(donnees, (t_coupure, t_fin_rl))
    rho = module_rapport.densite_air(donnees)
    masse = module_rapport.masse_kg(donnees)
    aero = module_rapport.identifier_aero(serie, rho, masse, segment, params)

    bilan.comparer(etape, "CdA du rapport (segment impose) vs verite terrain",
                   aero.cda.valeur, profil.cda_m2, 0.10, "m2")
    bilan.comparer(etape, "C_rr du rapport (segment impose) vs verite terrain",
                   aero.c_rr.valeur, profil.c_rr, 0.30, "")

    sortie = repertoire / "rapport.html"
    module_rapport.generer_rapport(donnees, sortie, params)
    bilan.exiger(etape, "rapport HTML genere", sortie.exists()
                 and sortie.stat().st_size > 20_000,
                 f"{sortie.stat().st_size} octets")

    texte = sortie.read_text(encoding="utf-8")
    # EF-801 : le rapport doit rester lisible dans dix ans, sans reseau.
    externes = [motif for motif in ("http://", "https://", "<script")
                if motif in texte]
    bilan.exiger(etape, "rapport autonome (aucune ressource externe)",
                 not externes, "trouve : " + ", ".join(externes)
                 if externes else "aucun lien ni script externe")


# ===========================================================================
#  Modes degrades — les defauts injectables doivent etre ANNONCES
# ===========================================================================

def _preparer(profil: sim_vehicule.Profil, graine: int, **defauts):
    octets = sim_vehicule.Simulateur(
        profil, sim_vehicule.Defauts(**defauts), graine=graine).produire()
    lot = protocole.Analyseur().alimenter(octets)
    trames = [t for t, r in lot if r == protocole.OK]
    return octets, lot, trames


def etape_8_modes_degrades(bilan: Bilan, profil: sim_vehicule.Profil,
                           graine: int, repertoire: Path) -> None:
    """Injecte des defauts et verifie que la chaine les DETECTE et les ANNONCE.

    Le critere n'est pas « la chaine ne plante pas » : c'est « la chaine dit ce
    qui ne va pas ». Un resultat lisse produit sans reserve sur une entree
    fausse est un echec, meme si le programme se termine proprement.
    """
    etape = "8. modes degrades"

    def fusionner(octets: bytes):
        flux = module_fusion.lire_segments(
            [module_fusion.SegmentSol(octets, None)],
            module_fusion.Provenance.LOG, "log degrade")
        return module_fusion.fusionner(vehicule=flux), flux

    # --- D1 : GNSS muet ---------------------------------------------------
    octets, lot, trames = _preparer(profil, graine, capteur_muet="gnss",
                                    capteur_muet_t_s=0.0)
    fus, _ = fusionner(octets)
    codes = {a.code for a in fus.anomalies}
    bilan.exiger(etape, "D1 GNSS muet : source declaree absente (EX-08)",
                 "gnss" in fus.sources.indisponibles
                 and "obligatoire_absente" in codes,
                 f"indisponibles {sorted(fus.sources.indisponibles)} · "
                 f"anomalies {sorted(codes)}")
    ident = _identifier(trames, profil.rho_kgm3)
    bilan.exiger(etape, "D1 GNSS muet : identification aero refusee",
                 not ident.retenu, " | ".join(ident.raisons) or "retenue")

    # --- D2 : ecretage de l'accelerometre ---------------------------------
    t_ecretage = 12.0
    octets, lot, trames = _preparer(profil, graine, ecretage_t_s=t_ecretage)
    blocs_ecretes = sum(1 for t in trames if t["type"] == protocole.T_ACC
                        and t["qualite"] & protocole.Q_ECRETE)
    bilan.exiger(etape, "D2 ecretage : le drapeau Q_ECRETE est porte",
                 blocs_ecretes > 0, f"{blocs_ecretes} bloc(s) ACC marques")
    res = module_dynamique.analyser_dynamique(
        module_dynamique.JournalRejeu.depuis_trames(trames))
    integration = module_dynamique.integrer_segment(
        res.a_long, t_ecretage - 1.0, t_ecretage + 1.0)
    bilan.exiger(etape, "D2 ecretage : integration refusee sur le segment "
                 "(EF-613)",
                 integration.refusee and integration.valeur is None,
                 f"motif : {integration.motif}")

    # --- D3 : perte de fix ------------------------------------------------
    octets, lot, trames = _preparer(profil, graine, perte_fix_t_s=12.0,
                                    perte_fix_duree_s=2.0)
    fixes, _ = module_terrain.fixes_depuis_trames(lot)
    inutilisables = [f for f in fixes if not f.utilisable]
    bilan.exiger(etape, "D3 perte de fix : fixes disqualifies et motives",
                 len(inutilisables) >= 15
                 and all(f.motifs_disqualification for f in inutilisables),
                 f"{len(inutilisables)} fixes inutilisables · exemple : "
                 + (" ; ".join(inutilisables[0].motifs_disqualification)
                    if inutilisables else "aucun"))
    # ⚠️ L'alerte perte_fix ne peut PAS etre testee sur ce log : son delai
    # d'etablissement de 30 s depasse la duree du run. Ce qui est verifie ici
    # est donc la detection cote donnees, ci-dessus, et le fait que le moteur
    # nomme son incapacite plutot que de se taire.
    moteur, bilans_alertes = evaluer_alertes(trames, None)
    motifs = {i.motif for b in bilans_alertes for i in b.indisponibles
              if i.identifiant == "perte_fix"}
    bilan.exiger(etape, "D3 perte de fix : le moteur nomme son incapacite",
                 any("delai" in m for m in motifs),
                 "motifs : " + (_motifs_distincts(motifs) or "aucun"))

    # --- D4 : corruption d'octets ----------------------------------------
    octets, lot, trames = _preparer(profil, graine,
                                    proba_corruption_octet=0.0005)
    fus, flux = fusionner(octets)
    codes = {a.code for a in fus.anomalies}
    bilan.exiger(etape, "D4 corruption : trames rejetees et COMPTEES (ENF-306)",
                 flux.stats.crc_faux > 0 and "flux_degrade" in codes,
                 f"{flux.stats.crc_faux} trames au CRC faux · "
                 f"anomalies {sorted(codes)}")

    # --- D5 : baisse de tension ------------------------------------------
    octets, lot, trames = _preparer(profil, graine, baisse_tension_t_s=8.0,
                                    baisse_tension_mv_par_s=300.0)
    moteur, _ = evaluer_alertes(trames, None)
    leve = {e.identifiant for e in moteur.journal
            if e.transition is module_alertes.Transition.ACTIVATION}
    bilan.exiger(etape, "D5 baisse de tension : l'alerte sous_tension est levee",
                 "sous_tension" in leve, "alertes levees : "
                 + (", ".join(sorted(leve)) or "aucune"))

    # --- D6 : saut de vitesse GNSS ---------------------------------------
    #
    # ⚠️ LE CAS QUI COMPTE : un saut de +30 m/s pendant 0,15 s n'est pas
    # physiquement possible sur ce vehicule (30 g sur le Doppler). La chaine
    # doit soit le rejeter, soit publier une reserve. Publier une vitesse de
    # pointe fausse avec son sigma nominal est exactement le defaut que tout le
    # projet cherche a rendre impossible.
    octets, lot, trames = _preparer(profil, graine, saut_vitesse_t_s=12.0,
                                    saut_vitesse_ms=30.0)
    chemin = repertoire / "saut.bin"
    chemin.write_bytes(octets)
    donnees = module_rapport.charger_journal(chemin)
    params = module_rapport.ParametresRapport()
    serie = module_rapport.serie_gnss(donnees, params)
    pointe = module_rapport.vitesse_de_pointe(serie, params)
    inertiel = module_rapport.fusion_inertielle(donnees, params)
    # `traj` porte le controle croise EF-606 : sans lui les reserves du rapport
    # ne couvrent pas l'attitude fausse mais « saine ».
    traj = module_rapport.trajectoire_droite(inertiel, serie, params)
    reserves = module_rapport.avertissements(donnees, inertiel, serie, traj)
    fixes, _ = module_terrain.fixes_depuis_trames(lot)
    disqualifies = sum(1 for f in fixes if not f.utilisable)
    res = module_dynamique.analyser_dynamique(
        module_dynamique.JournalRejeu.depuis_trames(trames))
    annonce = bool(reserves) or disqualifies > 0 or \
        int(res.diagnostic["nb_maj_vitesse_refusees_porte"]) > 0
    bilan.exiger(
        etape, "D6 saut de vitesse : le saut est rejete ou annonce",
        annonce,
        f"vitesse de pointe publiee {pointe.vitesse.texte()} a "
        f"{pointe.instant_s:.1f} s (verite {profil.v_palier_ms} m/s, "
        f"ecart {100 * (pointe.vitesse.valeur / profil.v_palier_ms - 1):+.1f} %) "
        f"· fiabilite « {pointe.vitesse.fiabilite} » · "
        f"{disqualifies} fixe(s) disqualifie(s) · "
        f"{res.diagnostic['nb_maj_vitesse_refusees_porte']} mise(s) a jour "
        f"refusee(s) par la porte (innovation max "
        f"{res.diagnostic['innovation_vitesse_max']:.1f} m/s) · "
        f"reserves du rapport : {reserves or 'aucune'}")

    # --- D7 : accelerometre fige -----------------------------------------
    #
    # ⚠️ Un capteur fige est le defaut le plus perfide : les valeurs restent
    # dans la plage, l'estimateur converge, et l'attitude publiee est
    # parfaitement lisse et fausse.
    octets, lot, trames = _preparer(profil, graine, valeur_figee="accel",
                                    valeur_figee_t_s=6.0)
    figes = sum(1 for t in trames if t["type"] == protocole.T_ACC
                and t["qualite"] & protocole.Q_FIGE)
    res = module_dynamique.analyser_dynamique(
        module_dynamique.JournalRejeu.depuis_trames(trames))
    tangage = res.tangage
    valides = tangage.masque_valide()
    pire = (float(np.max(np.abs(np.degrees(tangage.valeurs[valides]))))
            if valides.any() else float("nan"))
    part_valide = float(np.mean(valides[tangage.t_s > 8.0])) if valides.size else 0.0
    annonce = (figes > 0
               or not res.diagnostic["filtre_sain_en_fin_de_run"]
               or bool(res.avertissements[1:])
               or part_valide < 0.5)
    bilan.exiger(
        etape, "D7 accelerometre fige : le figeage est detecte ou annonce",
        annonce,
        f"{figes} bloc(s) marques Q_FIGE · tangage publie jusqu'a "
        f"{pire:.1f} deg (le vehicule simule reste a plat) · "
        f"{100 * part_valide:.1f} % des echantillons declares VALIDES apres "
        f"le figeage · sigma tangage final "
        f"{res.sigma_attitude_rad[-1][1]:.4f} rad · "
        f"filtre declare sain : {res.diagnostic['filtre_sain_en_fin_de_run']}")

    # --- D8 : blocs manques ----------------------------------------------
    #
    # ⚠️ CE QUI EST TESTE ICI est le cote CHAINE uniquement : le pied de run
    # DECLARE le nombre d'echantillons perdus ; la fusion doit l'ANNONCER.
    # Les compteurs cumules des battements du simulateur, eux, n'incrementent
    # pas sur un bloc jete — le manque n'y est donc pas observable, et ce
    # n'est pas a la chaine de l'inventer.
    octets, lot, trames = _preparer(profil, graine, proba_bloc_manque=0.05)
    fus, _ = fusionner(octets)
    perdus = fus.integrite.nb_echantillons_perdus_declares or 0
    total = sum(len(s) for s in fus.blocs.values())
    annonce = ("perdus" in fus.resume()
               or any("perdu" in a.message for a in fus.anomalies))
    bilan.exiger(
        etape,
        "D8 blocs manques : la perte declaree au pied est annoncee (EF-207)",
        perdus > 0 and annonce,
        f"pied declare {perdus} echantillons perdus "
        f"({100 * perdus / max(1, total + perdus):.1f} % du log) · "
        "anomalies de fusion : "
        + ", ".join(sorted({a.code for a in fus.anomalies}))
        + " · le resume de fusion en parle : " + str(annonce))


# ===========================================================================
#  Enchainement complet
# ===========================================================================

def executer(graine: int, nb_graines: int, rapide: bool) -> Bilan:
    bilan = Bilan()
    profil = sim_vehicule.Profil()

    print("=" * 74)
    print("AI_RC — test d'integration de bout en bout de la chaine PC")
    print(f"profil « {profil.nom} » · graine {graine} · "
          f"run de {profil.duree_s:.1f} s")
    print("verite terrain du simulateur : "
          f"masse {profil.masse_kg} kg · CdA {profil.cda_m2} m2 · "
          f"C_rr {profil.c_rr} · rho {profil.rho_kgm3} kg/m3 · "
          f"v_palier {profil.v_palier_ms} m/s")
    print("=" * 74)

    with tempfile.TemporaryDirectory(prefix="airc-integration-") as tmp:
        repertoire = Path(tmp)

        etape_0_coherence_simulateur(bilan, profil)
        octets = etape_1_simuler(bilan, profil, graine)
        chemin_log = repertoire / "vehicule.bin"
        chemin_log.write_bytes(octets)

        lot = protocole.Analyseur().alimenter(octets)
        trames = [t for t, r in lot if r == protocole.OK]

        etape_2_fusion(bilan, octets)
        resultat_dyn = etape_3_dynamique(bilan, trames, profil)
        etape_4_physique(bilan, trames, profil)
        if not rapide:
            etape_4bis_statistique(bilan, profil, nb_graines)
        else:
            bilan.non_execute("4bis. biais sur plusieurs graines",
                              "controle du biais", "--rapide demande")
        etape_5_terrain(bilan, trames, profil, repertoire)
        etape_6_alertes(bilan, trames, resultat_dyn)
        etape_7_rapport(bilan, chemin_log, repertoire, profil)
        etape_8_modes_degrades(bilan, profil, graine, repertoire)

    return bilan


def principal(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Test d'integration de bout en bout de la chaine PC AI_RC")
    ap.add_argument("--graine", type=int, default=GRAINE_REFERENCE)
    ap.add_argument("--graines", type=int, default=GRAINES_STATISTIQUE,
                    help="nombre de graines du controle de biais")
    ap.add_argument("--rapide", action="store_true",
                    help="saute le controle multi-graines")
    a = ap.parse_args(argv)

    debut = time.time()
    bilan = executer(a.graine, a.graines, a.rapide)
    bilan.imprimer()
    print(f"duree du test : {time.time() - debut:.1f} s")

    if bilan.echecs:
        print("\nRESULTAT : la chaine ne retrouve pas la verite terrain sur "
              f"{len(bilan.echecs)} point(s). Voir le detail ci-dessus.")
        return 1
    print("\nRESULTAT : la chaine retrouve la verite terrain sur tous les "
          "points verifies.")
    return 0


if __name__ == "__main__":
    sys.exit(principal())
