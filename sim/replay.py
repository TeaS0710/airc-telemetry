"""Rejeu du corpus de non-regression — CDC EX-09.

    « Toute analyse DOIT etre re-executable sur tout log anterieur. Un corpus
      de logs de reference DOIT etre maintenu et rejoue a chaque evolution. »

CE QUE FAIT CE FICHIER
----------------------
Il relit chaque log de `sim/corpus/`, le fait traverser LA CHAINE PC REELLE
(`pc/protocole.py` -> `libairc.so`, puis `pc/rapport.py`), en extrait un jeu
d'indicateurs numeriques, et les compare a `sim/corpus/references.json`.

Il ECHOUE BRUYAMMENT — code de retour 1, ecart par ecart, sur stderr — des
qu'une analyse ne rend plus le meme resultat sur un log anterieur.

POURQUOI CE FICHIER EXISTE
--------------------------
Sans lui, « le changement n'a rien casse » est une opinion. Avec lui, c'est un
fait date et rejouable. C'est la difference entre une mise a jour PROUVABLE et
un pari.

TROIS CATEGORIES D'ECHEC, VOLONTAIREMENT DISTINGUEES
----------------------------------------------------
1. **LOG MODIFIE** — l'empreinte SHA-256 d'un fichier du corpus ne correspond
   plus au manifeste. Ce n'est PAS une regression d'analyse : c'est le
   referentiel lui-meme qui a bouge, et plus rien n'est comparable. On le dit
   en premier et on ne cherche pas plus loin sur ce cas.
2. **ANALYSE MODIFIEE** — meme log, resultat different. C'est la regression que
   ce fichier existe pour attraper.
3. **INVARIANT VIOLE** — une propriete qui doit tenir independamment de toute
   valeur de reference. Aujourd'hui : EX-02, la lecture des formats futurs
   (cf. `_verifier_ex02`).

CE QUI EST COMPARE, ET COMMENT
------------------------------
Entiers, booleens et chaines : a l'IDENTIQUE. Un motif d'indisponibilite qui
change de texte est une regression — c'est ce texte que l'operateur lit pour
savoir pourquoi un chiffre manque (ENF-306).

Flottants : a `--tolerance` pres, en ecart RELATIF, avec un plancher absolu.
La tolerance par defaut vaut 1e-9 : les memes octets, le meme code et la meme
machine doivent rendre le meme bit. Elle se releve pour comparer deux machines
dont les bibliotheques d'algebre lineaire ne sont pas les memes.

⚠️ CE FICHIER NE FIGE PAS LA VERITE PHYSIQUE, IL FIGE LE COMPORTEMENT.
   Une reference n'affirme pas que CdA vaut 0,030 m² ; elle affirme que la
   chaine, sur CE log, rend CE chiffre. Si le chiffre etait faux, le rejeu le
   figerait tel quel. C'est `fake_vehicule.py` (qui connait la verite terrain)
   et les auto-verifications des modules PC qui jugent la justesse. Le rejeu,
   lui, juge la STABILITE. Les deux sont necessaires et aucun ne remplace
   l'autre.

Usage :
    python sim/replay.py                 # rejoue et compare  (defaut)
    python sim/replay.py --figer         # (re)ecrit les references
    python sim/replay.py --cas nominal-speedrun defaut-ecretage
    python sim/replay.py --verbeux
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

import numpy as np

RACINE_SOFTWARE = Path(__file__).resolve().parent.parent
CORPUS = RACINE_SOFTWARE / "sim" / "corpus"
MANIFESTE = CORPUS / "manifeste.json"
REFERENCES = CORPUS / "references.json"

sys.path.insert(0, str(RACINE_SOFTWARE / "pc"))
sys.path.insert(0, str(RACINE_SOFTWARE / "sim"))

import protocole   # noqa: E402
import rapport     # noqa: E402


#: Tolerance relative par defaut sur les flottants. Voir l'en-tete.
TOLERANCE_DEFAUT = 1e-9
#: Plancher absolu : en dessous, deux nombres sont consideres egaux quel que
#: soit leur ecart relatif. Sans lui, 1e-18 et 2e-18 seraient « 100 % d'ecart ».
PLANCHER_ABSOLU = 1e-12


# ===========================================================================
#  Mise a plat des resultats de la chaine PC
# ===========================================================================

def _f(x: Any) -> float | None:
    """Convertit en flottant Python natif ; laisse passer None."""
    if x is None:
        return None
    return float(x)


def _mesure(sortie: dict, prefixe: str, m: rapport.Mesure) -> None:
    """Met une `Mesure` a plat — valeur, sigma, fiabilite ET motif.

    ⚠️ Le motif est compare comme le reste. Le texte qui explique pourquoi un
    chiffre est absent fait partie du resultat publie : le changer en silence
    reviendrait a changer ce que l'operateur croit savoir (ENF-306).
    """
    sortie[prefixe + ".valeur"] = _f(m.valeur)
    sortie[prefixe + ".sigma"] = _f(m.sigma)
    sortie[prefixe + ".fiabilite"] = m.fiabilite
    sortie[prefixe + ".motif"] = m.motif


def _serie(sortie: dict, prefixe: str, v: np.ndarray) -> None:
    """Resume une serie par des statistiques stables : n, min, max, somme.

    La somme plutot que la moyenne : elle depend de TOUS les echantillons, y
    compris de leur nombre, donc un echantillon perdu ou duplique se voit.
    """
    a = np.asarray(v, dtype=float).ravel()
    sortie[prefixe + ".n"] = int(a.size)
    if a.size == 0:
        sortie[prefixe + ".min"] = None
        sortie[prefixe + ".max"] = None
        sortie[prefixe + ".somme"] = None
        return
    sortie[prefixe + ".min"] = float(np.min(a))
    sortie[prefixe + ".max"] = float(np.max(a))
    sortie[prefixe + ".somme"] = float(np.sum(a))


def indicateurs(chemin: Path,
                roue_libre_s: tuple[float, float] | None) -> dict[str, Any]:
    """Fait traverser la chaine PC a un log et rend ses indicateurs a plat.

    ⚠️ L'ordre des appels reproduit celui de `rapport.generer_rapport` : le
    rejeu doit exercer la chaine telle qu'elle tourne, pas une version
    simplifiee qui passerait la ou la vraie casserait.
    """
    p = rapport.ParametresRapport()
    out: dict[str, Any] = {}

    # -- 1. decodage, par le noyau commun en C ----------------------------
    donnees = rapport.charger_journal(chemin)
    st = donnees.stats
    out["decode.trames_ok"] = int(st.trames_ok)
    out["decode.crc_faux"] = int(st.crc_faux)
    out["decode.resync"] = int(st.resync)
    out["decode.type_inconnu"] = int(st.type_inconnu)
    out["decode.malformees"] = int(st.malformees)
    out["decode.octets_rejetes"] = int(st.octets_rejetes)

    # -- 2. contenu du log -------------------------------------------------
    out["log.entete_presente"] = donnees.entete is not None
    out["log.pied_present"] = donnees.pied is not None
    out["log.fin_normale"] = (None if donnees.pied is None
                              else bool(donnees.pied["fin_normale"]))
    out["log.pied_nb_trames"] = (None if donnees.pied is None
                                 else int(donnees.pied["nb_trames"]))
    out["log.pied_nb_perdus"] = (None if donnees.pied is None
                                 else int(donnees.pied["nb_perdus"]))
    out["log.duree_s"] = _f(donnees.duree_s)
    out["log.profil"] = donnees.profil
    for nom, lst in (("gnss", donnees.gnss), ("accel", donnees.accel),
                     ("gyro", donnees.gyro), ("magneto", donnees.magneto),
                     ("env", donnees.env), ("sys", donnees.systeme),
                     ("evt", donnees.evenements),
                     ("battement", donnees.battements)):
        out[f"log.n_{nom}"] = len(lst)
    # ⚠️ Les drapeaux de qualite sont figes SOURCE PAR SOURCE. C'est sur eux
    # que reposent EF-613 (integration refusee sur segment ecrete) et ENF-306
    # (ce qu'on jette, on le compte) : un drapeau qui cesse d'etre leve ne
    # change aucune moyenne, ne fait planter aucun test, et transforme
    # silencieusement une valeur refusee en valeur publiee. C'est exactement
    # le defaut que ce projet classe comme le pire possible.
    for nom, lst in (("accel", donnees.accel), ("gyro", donnees.gyro),
                     ("magneto", donnees.magneto), ("env", donnees.env),
                     ("sys", donnees.systeme), ("gnss", donnees.gnss),
                     ("evt", donnees.evenements)):
        ou = 0
        marquees = 0
        for t in lst:
            q = int(t["qualite"])
            ou |= q
            marquees += 1 if q else 0
        out[f"qualite.{nom}.ou"] = ou
        out[f"qualite.{nom}.noms"] = rapport.nom_drapeaux(ou)
        out[f"qualite.{nom}.trames_marquees"] = marquees

    out["log.n_lien"] = int(donnees.nb_lien)
    out["log.n_experimentales"] = int(donnees.nb_experimentales)
    out["log.types_experimentaux"] = sorted(donnees.types_experimentaux)
    out["log.n_type_inconnu"] = int(donnees.nb_type_inconnu)
    out["log.sources_observees"] = sorted(donnees.sources_observees())
    out["log.sources_declarees_muettes"] = donnees.sources_declarees_mais_muettes()
    if donnees.entete is not None:
        for cle in ("version_format", "profil", "mode_log", "mode_radio",
                    "cadence_accel_hz", "cadence_gyro_hz", "cadence_magneto_hz",
                    "cadence_gnss_hz", "cadence_baro_hz", "masse_g", "sources"):
            out[f"entete.{cle}"] = int(donnees.entete[cle])
        out["entete.gnss_dyn_confirme"] = bool(donnees.entete["gnss_dyn_confirme"])

    # -- 3. GNSS -----------------------------------------------------------
    serie = rapport.serie_gnss(donnees, p)
    out["gnss.present"] = serie is not None
    if serie is not None:
        out["gnss.n"] = len(serie)
        out["gnss.n_valides"] = int(serie.valide.sum())
        _serie(out, "gnss.v_ms", serie.v_ms)
        _serie(out, "gnss.cn0", serie.cn0)
        _serie(out, "gnss.nsat", serie.nsat)
        out["gnss.qualite_ou"] = int(np.bitwise_or.reduce(serie.qualite)) \
            if serie.qualite.size else 0

    # -- 4. vitesse de pointe, instant zero, distance ----------------------
    pointe = rapport.vitesse_de_pointe(serie, p)
    _mesure(out, "pointe.vitesse", pointe.vitesse)
    out["pointe.instant_s"] = _f(pointe.instant_s)
    out["pointe.n_valides"] = int(pointe.n_valides)
    out["pointe.n_total"] = int(pointe.n_total)

    origine = rapport.instant_zero(serie, p)
    _mesure(out, "t0.valeur", origine.t0)
    _mesure(out, "t0.plateau", origine.plateau_ms2)
    out["t0.n_points"] = int(origine.n_points)
    out["t0.montee_s"] = _f(origine.montee_s)
    out["t0.ambiguite_s"] = _f(origine.ambiguite_s)
    out["t0.residu_ms"] = _f(origine.residu_ms)
    out["t0.methode"] = origine.methode

    profil = rapport.profil_distance(serie, origine, p)
    out["distance.present"] = profil is not None
    if profil is not None:
        out["distance.integration_refusee"] = profil.integration_refusee
        _serie(out, "distance.m", profil.distance_m)
        for jalon, mesure in sorted(profil.jalons.items()):
            _mesure(out, f"distance.jalon_{int(jalon)}m", mesure)

    # -- 5. atmosphere, masse, aerodynamique -------------------------------
    rho = rapport.densite_air(donnees)
    masse = rapport.masse_kg(donnees)
    _mesure(out, "air.rho", rho)
    _mesure(out, "vehicule.masse", masse)

    segment = rapport.segment_roue_libre(donnees, roue_libre_s)
    out["aero.segment_origine"] = None if segment is None else segment.origine
    aero = rapport.identifier_aero(serie, rho, masse, segment, p)
    _mesure(out, "aero.cda", aero.cda)
    _mesure(out, "aero.c_rr", aero.c_rr)
    out["aero.r2"] = _f(aero.r2)
    out["aero.n_points"] = int(aero.n_points)
    out["aero.plage_vitesse_ms"] = (list(map(float, aero.plage_vitesse_ms))
                                    if aero.plage_vitesse_ms else None)

    puissance = rapport.puissance_et_vitesse_atteignable(
        serie, aero, rho, masse, pointe, p)
    _mesure(out, "puissance.meca", puissance.puissance)
    _mesure(out, "puissance.v_atteignable", puissance.vitesse_atteignable)
    _mesure(out, "puissance.ecart_a_la_pointe", puissance.ecart_a_la_pointe)

    # -- 6. inertiel : l'ESKF du noyau commun ------------------------------
    inertiel = rapport.fusion_inertielle(donnees, p)
    out["inertiel.present"] = inertiel is not None
    if inertiel is not None:
        out["inertiel.sain"] = bool(inertiel.sain)
        out["inertiel.alignement_fiable"] = bool(inertiel.alignement_fiable)
        out["inertiel.cadence_hz"] = _f(inertiel.cadence_hz)
        _serie(out, "inertiel.roulis_rad", inertiel.roulis_rad)
        _serie(out, "inertiel.tangage_rad", inertiel.tangage_rad)
        _serie(out, "inertiel.lacet_rad", inertiel.lacet_rad)
        _serie(out, "inertiel.a_long", inertiel.a_long_ms2)
        _serie(out, "inertiel.a_lat", inertiel.a_lat_ms2)
        _serie(out, "inertiel.vitesse", inertiel.vitesse_ms)
        out["inertiel.sigma_accel_horiz"] = _f(
            inertiel.sigma_accel_horizontale_ms2)
        for cle in sorted(inertiel.diagnostic):
            out[f"inertiel.diag.{cle}"] = _f(inertiel.diagnostic[cle])

    traj = rapport.trajectoire_droite(inertiel, serie, p)
    out["traj.present"] = traj is not None
    if traj is not None:
        _mesure(out, "traj.derive_max", traj.derive_max)
        _mesure(out, "traj.vitesse_lacet_max", traj.vitesse_lacet_max)
        _mesure(out, "traj.ecart_cap_max", traj.ecart_cap_max)
        out["traj.desaccord_max_deg"] = _f(traj.desaccord_max_deg)
        out["traj.accord"] = traj.accord

    gg = rapport.diagramme_gg(inertiel, p)
    out["gg.present"] = gg is not None
    if gg is not None:
        out["gg.n_points"] = int(gg.n_points)
        out["gg.sigma_g"] = _f(gg.sigma_g)
        _mesure(out, "gg.mu_utilise", gg.mu_utilise)
        _mesure(out, "gg.taux_remplissage", gg.taux_remplissage)
        _serie(out, "gg.enveloppe_g", gg.enveloppe_g)

    # -- 7. A13, lien, evenements, avertissements --------------------------
    a13 = rapport.correlations_em(donnees, p)
    out["a13.present"] = a13 is not None
    if a13 is not None:
        out["a13.note"] = a13.note
        out["a13.n_correlations"] = len(a13.correlations)
        for c in a13.correlations:
            _mesure(out, f"a13.r[{c.libelle}]", c.r)
            out[f"a13.n[{c.libelle}]"] = int(c.n)
            if c.partielle is not None:
                _mesure(out, f"a13.partielle[{c.libelle}]", c.partielle)

    lien = rapport.bilan_lien(donnees)
    out["lien.trames_recues"] = int(lien.trames_recues)
    out["lien.trames_perdues"] = int(lien.trames_perdues)
    _mesure(out, "lien.taux_perte", lien.taux_perte)
    out["lien.crc_faux"] = int(lien.crc_faux)
    out["lien.resync"] = int(lien.resynchronisations)
    out["lien.octets_rejetes"] = int(lien.octets_rejetes)

    evts = rapport.bilan_evenements(donnees)
    out["evt.n"] = len(evts)
    out["evt.liste"] = [f"{e.t_s:.6f} {e.nom} {e.gravite}" for e in evts]

    # ⚠️ `traj` est passe : sans lui, le controle croise EF-606 ne remonte pas
    # dans les reserves, et le corpus cesserait de garder le seul indicateur
    # capable de voir une attitude fausse que l'estimateur declare saine.
    out["avertissements"] = rapport.avertissements(donnees, inertiel, serie,
                                                   traj)

    # -- 8. le rendu doit passer sur CHAQUE log ----------------------------
    # ⚠️ On ne fige pas le HTML (sa taille bouge au moindre reglage de style),
    # mais on exige qu'il se genere sans exception sur tous les cas du corpus,
    # y compris ceux ou la moitie des sections sont indisponibles. Un rapport
    # qui leve une exception sur un log degrade est un rapport qui n'existera
    # pas le jour ou on en a besoin.
    with tempfile.TemporaryDirectory() as rep:
        rapport.generer_rapport(donnees, Path(rep) / "r.html", p,
                                segment_roue_libre_impose=roue_libre_s)
        out["rapport.genere"] = True

    return out


# ===========================================================================
#  Comparaison
# ===========================================================================

class Ecart:
    __slots__ = ("cle", "attendu", "obtenu", "motif")

    def __init__(self, cle: str, attendu: Any, obtenu: Any, motif: str):
        self.cle, self.attendu, self.obtenu, self.motif = (
            cle, attendu, obtenu, motif)

    def __str__(self) -> str:
        return (f"    {self.cle}\n"
                f"        attendu : {self.attendu!r}\n"
                f"        obtenu  : {self.obtenu!r}   ({self.motif})")


def _egaux(a: Any, b: Any, tolerance: float) -> tuple[bool, str]:
    """Egalite typee. Rend (verdict, motif de l'ecart)."""
    if a is None or b is None:
        return (a is None and b is None), "presence"
    if isinstance(a, bool) or isinstance(b, bool):
        # ⚠️ En Python `1 == True`. Ici, non : un compteur qui devient un
        # drapeau — ou l'inverse — est un changement de ce qui est publie, pas
        # une equivalence. On exige donc le meme type des deux cotes.
        if isinstance(a, bool) != isinstance(b, bool):
            return False, "type (booleen d'un cote, nombre de l'autre)"
        return bool(a) == bool(b), "booleen"
    if isinstance(a, str) or isinstance(b, str):
        return a == b, "texte"
    if isinstance(a, (list, tuple)) or isinstance(b, (list, tuple)):
        if not isinstance(a, (list, tuple)) or not isinstance(b, (list, tuple)):
            return False, "type"
        if len(a) != len(b):
            return False, f"longueur {len(b)} au lieu de {len(a)}"
        for x, y in zip(a, b):
            ok, motif = _egaux(x, y, tolerance)
            if not ok:
                return False, "element : " + motif
        return True, ""
    if isinstance(a, int) and isinstance(b, int):
        return a == b, f"entier, ecart {b - a:+d}"
    fa, fb = float(a), float(b)
    if math.isnan(fa) or math.isnan(fb):
        # ⚠️ NaN == NaN est faux en flottant, mais « la chaine n'a rien pu
        # calculer » est un resultat stable qu'on doit pouvoir figer.
        return math.isnan(fa) and math.isnan(fb), "NaN"
    if fa == fb:
        return True, ""
    ecart = abs(fb - fa)
    if ecart <= PLANCHER_ABSOLU:
        return True, ""
    relatif = ecart / max(abs(fa), abs(fb))
    return relatif <= tolerance, f"ecart relatif {relatif:.3e}"


def comparer(reference: dict, obtenu: dict, tolerance: float) -> list[Ecart]:
    ecarts: list[Ecart] = []
    for cle in sorted(set(reference) | set(obtenu)):
        if cle not in reference:
            ecarts.append(Ecart(cle, "<indicateur absent de la reference>",
                                obtenu[cle], "indicateur apparu"))
            continue
        if cle not in obtenu:
            ecarts.append(Ecart(cle, reference[cle],
                                "<indicateur non produit>",
                                "indicateur disparu"))
            continue
        ok, motif = _egaux(reference[cle], obtenu[cle], tolerance)
        if not ok:
            ecarts.append(Ecart(cle, reference[cle], obtenu[cle], motif))
    return ecarts


# ===========================================================================
#  Invariant EX-02 — un decodeur lit toutes les versions de format >= 1
# ===========================================================================

#: Indicateurs dont on ATTEND qu'ils different entre le log nominal et le meme
#: log augmente de trames de type inconnu. Tout le reste doit etre identique
#: — c'est la formulation la plus forte d'EX-02 : « sans perte des autres
#: trames » ne veut pas dire « presque pareil ».
_EX02_ATTENDUS_DIFFERENTS = frozenset({
    "decode.type_inconnu",     # les trames inconnues sont comptees...
    "log.n_type_inconnu",      # ...et republiees au niveau du log...
    "avertissements",          # ...et annoncees en tete de rapport.
})


def _verifier_ex02(nominal: dict, inconnu: dict,
                   nb_injectees: int, tolerance: float) -> list[str]:
    """Verifie que les trames de type inconnu n'ont RIEN coute au reste.

    Trois affirmations, toutes verifiables sans reference figee :

      1. les trames inconnues sont comptees, et leur nombre est exactement
         celui qui a ete injecte — aucune n'est confondue avec du bruit ;
      2. elles ne produisent ni CRC faux, ni resynchronisation, ni octet
         rejete, ni trame malformee : elles sont IGNOREES, pas subies ;
      3. tout le reste du resultat d'analyse est identique, bit pour bit, a
         celui du log d'origine. C'est le coeur d'EX-02 : une evolution du
         protocole ne doit jamais rendre un log anterieur illisible, ni meme
         legerement different.
    """
    fautes: list[str] = []

    if inconnu["decode.type_inconnu"] != nb_injectees:
        fautes.append(
            f"EX-02 : {inconnu['decode.type_inconnu']} trames de type inconnu "
            f"comptees alors que {nb_injectees} ont ete injectees — une trame "
            "inconnue s'est evaporee ou a ete prise pour autre chose")
    if inconnu["log.n_type_inconnu"] != nb_injectees:
        fautes.append(
            f"EX-02 : le log republie {inconnu['log.n_type_inconnu']} trames "
            f"inconnues au lieu de {nb_injectees} (ENF-306)")

    for cle in ("decode.crc_faux", "decode.malformees",
                "decode.resync", "decode.octets_rejetes"):
        if inconnu[cle] != nominal[cle]:
            fautes.append(
                f"EX-02 : {cle} passe de {nominal[cle]} a {inconnu[cle]} en "
                "presence de types inconnus — un type non reconnu doit etre "
                "IGNORE proprement, pas traite comme une erreur de flux")

    for cle in sorted(set(nominal) | set(inconnu)):
        if cle in _EX02_ATTENDUS_DIFFERENTS:
            continue
        if cle not in nominal or cle not in inconnu:
            fautes.append(f"EX-02 : l'indicateur {cle} n'existe que d'un cote")
            continue
        ok, motif = _egaux(nominal[cle], inconnu[cle], tolerance)
        if not ok:
            fautes.append(
                f"EX-02 : {cle} differe entre le log nominal et le meme log "
                f"augmente de types inconnus ({motif}) — "
                f"{nominal[cle]!r} -> {inconnu[cle]!r}. Des trames connues ont "
                "ete perdues ou alterees par la presence d'un type futur")

    # L'avertissement doit EXISTER et nommer le nombre : le rapport annonce
    # qu'il a vu plus recent que lui (EF-411 : un fait, pas une conclusion).
    attendu = f"{nb_injectees} trame(s) de type inconnu ignorees"
    if not any(attendu in a for a in inconnu["avertissements"]):
        fautes.append(
            "EX-02 : le rapport ne signale pas les trames de type inconnu ; "
            "un log plus recent que le decodeur doit le DIRE, pas passer "
            f"inapercu (attendu : « {attendu} … »)")
    return fautes


# ===========================================================================
#  Rejeu
# ===========================================================================

def sha256(chemin: Path) -> str:
    h = hashlib.sha256()
    with chemin.open("rb") as f:
        for bloc in iter(lambda: f.read(1 << 20), b""):
            h.update(bloc)
    return h.hexdigest()


def _charger_manifeste() -> dict:
    if not MANIFESTE.exists():
        raise SystemExit(
            f"manifeste absent : {MANIFESTE}\n"
            "Le corpus n'a jamais ete fabrique. Lancer d'abord :\n"
            "    python sim/generer_corpus.py")
    return json.loads(MANIFESTE.read_text(encoding="utf-8"))


def rejouer(cas_demandes: tuple[str, ...], figer: bool, tolerance: float,
            verbeux: bool) -> int:
    manifeste = _charger_manifeste()
    references: dict = {"format": 1, "cas": {}}
    if REFERENCES.exists():
        references = json.loads(REFERENCES.read_text(encoding="utf-8"))
    elif not figer:
        raise SystemExit(
            f"references absentes : {REFERENCES}\n"
            "Aucun resultat de reference n'existe : il n'y a rien a comparer.\n"
            "Les figer une premiere fois, APRES avoir verifie les chiffres :\n"
            "    python sim/replay.py --figer")

    noms = [n for n in manifeste["cas"]
            if not cas_demandes or n in cas_demandes]
    inconnus = set(cas_demandes) - set(manifeste["cas"])
    if inconnus:
        raise SystemExit(f"cas absents du manifeste : {sorted(inconnus)}")

    print(f"rejeu du corpus de non-regression — {len(noms)} cas — "
          f"CDC EX-09{'  [MODE FIGE]' if figer else ''}")
    print(f"corpus     : {CORPUS.relative_to(RACINE_SOFTWARE)}")
    print(f"references : {REFERENCES.relative_to(RACINE_SOFTWARE)}")
    print(f"tolerance  : {tolerance:g} en ecart relatif sur les flottants\n")

    logs_modifies: list[str] = []
    regressions: dict[str, list[Ecart]] = {}
    invariants: list[str] = []
    resultats: dict[str, dict] = {}
    nouveaux: list[str] = []

    for nom in noms:
        entree = manifeste["cas"][nom]
        chemin = CORPUS / entree["fichier"]
        t0 = time.monotonic()

        if not chemin.exists():
            logs_modifies.append(f"{nom} : fichier absent ({chemin.name})")
            print(f"  {nom:26s} ABSENT")
            continue

        empreinte = sha256(chemin)
        if empreinte != entree["sha256"]:
            logs_modifies.append(
                f"{nom} : SHA-256 {empreinte[:16]} au lieu de "
                f"{entree['sha256'][:16]} — le log lui-meme a change, "
                "il n'est plus un point de reference")
            print(f"  {nom:26s} LOG MODIFIE")
            continue

        roue = entree.get("roue_libre_declaree_s")
        obtenu = indicateurs(chemin, tuple(roue) if roue else None)
        resultats[nom] = obtenu
        duree = time.monotonic() - t0

        if figer:
            references["cas"][nom] = {"sha256": empreinte,
                                      "indicateurs": obtenu}
            print(f"  {nom:26s} fige — {len(obtenu):3d} indicateurs "
                  f"({duree:.1f} s)")
            continue

        ref = references["cas"].get(nom)
        if ref is None:
            nouveaux.append(nom)
            print(f"  {nom:26s} SANS REFERENCE")
            continue

        ecarts = comparer(ref["indicateurs"], obtenu, tolerance)
        if ecarts:
            regressions[nom] = ecarts
            print(f"  {nom:26s} ECHEC — {len(ecarts)} ecart(s) ({duree:.1f} s)")
        else:
            print(f"  {nom:26s} ok — {len(obtenu):3d} indicateurs "
                  f"({duree:.1f} s)")

    # -- invariant EX-02 ---------------------------------------------------
    if "type-inconnu" in resultats and "nominal-speedrun" in resultats:
        nb = manifeste["cas"]["type-inconnu"].get(
            "trames_inconnues_inserees", 0)
        invariants = _verifier_ex02(resultats["nominal-speedrun"],
                                    resultats["type-inconnu"], nb, tolerance)
        print(f"\n  EX-02 (types inconnus) : "
              f"{'OK' if not invariants else 'ECHEC'} — "
              f"{nb} trames de type futur inserees, "
              "tout le reste doit etre identique")
    elif not cas_demandes:
        invariants = ["EX-02 non verifie : les cas nominal-speedrun et "
                      "type-inconnu n'ont pas pu etre rejoues tous les deux"]

    if figer:
        references["format"] = 1
        references["tolerance_conseillee"] = tolerance
        references["note"] = (
            "Resultats de reference du corpus EX-09. Fige le COMPORTEMENT de "
            "la chaine PC, pas la verite physique : voir l'en-tete de "
            "sim/replay.py. Ne jamais refiger pour faire taire un ecart sans "
            "avoir explique l'ecart.")
        REFERENCES.write_text(
            json.dumps(references, ensure_ascii=False, indent=1,
                       sort_keys=True) + "\n", encoding="utf-8")
        total = sum(len(v["indicateurs"]) for v in references["cas"].values())
        print(f"\nreferences ecrites : {REFERENCES.relative_to(RACINE_SOFTWARE)} "
              f"— {len(references['cas'])} cas, {total} indicateurs")
        return 0

    # -- verdict -----------------------------------------------------------
    print()
    if not logs_modifies and not regressions and not invariants and not nouveaux:
        total = sum(len(v) for v in resultats.values())
        print(f"CORPUS REJOUE SANS ECART — {len(resultats)} cas, "
              f"{total} indicateurs compares.")
        print("Toute analyse rend, sur tout log anterieur, le meme resultat "
              "qu'a la mise en reference.")
        return 0

    sortie = sys.stderr
    print("=" * 78, file=sortie)
    print("ECHEC DU REJEU DE NON-REGRESSION — CDC EX-09", file=sortie)
    print("=" * 78, file=sortie)

    if logs_modifies:
        print("\n[1] LE REFERENTIEL A BOUGE — un log du corpus n'est plus "
              "celui du manifeste.", file=sortie)
        print("    Aucune comparaison d'analyse n'est possible sur ces cas.",
              file=sortie)
        for m in logs_modifies:
            print(f"    - {m}", file=sortie)

    if regressions:
        print("\n[2] UNE ANALYSE A CHANGE DE RESULTAT SUR UN LOG ANTERIEUR.",
              file=sortie)
        print("    C'est exactement ce que EX-09 existe pour interdire "
              "sans justification.", file=sortie)
        for nom, ecarts in regressions.items():
            print(f"\n  {nom} — {len(ecarts)} ecart(s) :", file=sortie)
            for e in (ecarts if verbeux else ecarts[:12]):
                print(str(e), file=sortie)
            if not verbeux and len(ecarts) > 12:
                print(f"    ... {len(ecarts) - 12} autres "
                      "(relancer avec --verbeux)", file=sortie)

    if invariants:
        print("\n[3] INVARIANT VIOLE.", file=sortie)
        for f in invariants:
            print(f"    - {f}", file=sortie)

    if nouveaux:
        print("\n[4] CAS SANS REFERENCE : "
              f"{', '.join(nouveaux)}", file=sortie)
        print("    Un cas ajoute au corpus ne prouve rien tant que son "
              "resultat n'a pas ete", file=sortie)
        print("    LU, JUGE, puis fige : python sim/replay.py --figer",
              file=sortie)

    print("\n" + "=" * 78, file=sortie)
    print("Ne pas refiger les references pour faire taire ces ecarts. "
          "Les expliquer d'abord.", file=sortie)
    print("=" * 78, file=sortie)
    return 1


# ===========================================================================
#  Auto-verification — un detecteur de regression qui ne detecte rien est pire
#  qu'aucun detecteur : il produit une confiance non fondee.
# ===========================================================================

def _auto_verification() -> None:
    """Prouve que le rejeu ECHOUE quand il doit echouer.

    ⚠️ Un rejeu qui passe toujours est indiscernable d'un rejeu qui marche.
    Ces assertions verifient les CHEMINS D'ECHEC, pas le chemin nominal.
    """
    t = TOLERANCE_DEFAUT

    # -- egalite typee ----------------------------------------------------
    assert _egaux(3, 3, t)[0] and not _egaux(3, 4, t)[0], "entiers"
    assert not _egaux(True, False, t)[0], "booleens"
    assert not _egaux(1, True, t)[0], (
        "1 et True doivent differer : un compteur qui devient un drapeau est "
        "une regression, pas une equivalence")
    assert not _egaux("a", "b", t)[0], "textes"
    assert not _egaux(None, 0.0, t)[0], (
        "⚠️ None et 0,0 ne sont PAS la meme chose : une grandeur indisponible "
        "qui devient un zero est le defaut central que ENF-306 interdit")
    assert not _egaux(0.0, None, t)[0], "symetrie de la comparaison a None"
    assert _egaux(None, None, t)[0], "deux absences sont egales"
    assert _egaux(float("nan"), float("nan"), t)[0], "NaN stable"
    assert not _egaux(float("nan"), 1.0, t)[0], "NaN vers valeur"
    assert not _egaux(1.0, float("nan"), t)[0], "valeur vers NaN"

    # Flottants : la tolerance mord au bon endroit, des deux cotes.
    assert _egaux(1.0, 1.0 + 1e-12, t)[0], "bruit de dernier bit tolere"
    assert not _egaux(1.0, 1.0 + 1e-6, t)[0], (
        "un ecart relatif de 1e-6 DOIT etre signale a la tolerance par defaut")
    assert _egaux(0.0, 1e-15, t)[0], "plancher absolu autour de zero"
    assert not _egaux(0.030186, 0.030187, t)[0], (
        "un CdA qui bouge a la 6e decimale est une regression a signaler")

    # Listes : longueur ET contenu.
    assert _egaux([1, 2], [1, 2], t)[0]
    assert not _egaux([1, 2], [1, 2, 3], t)[0], "longueur de liste"
    assert not _egaux(["a"], ["b"], t)[0], "contenu de liste"

    # -- comparaison de jeux d'indicateurs --------------------------------
    ref = {"a": 1, "b": 2.0, "c": "x"}
    assert comparer(ref, dict(ref), t) == []
    assert len(comparer(ref, {"a": 1, "b": 2.0, "c": "y"}, t)) == 1, "valeur"
    assert len(comparer(ref, {"a": 1, "b": 2.0}, t)) == 1, (
        "un indicateur qui DISPARAIT doit etre signale : une analyse qui cesse "
        "de publier une grandeur est une regression silencieuse")
    assert len(comparer(ref, {**ref, "d": 0}, t)) == 1, (
        "un indicateur qui APPARAIT doit etre signale : sa valeur n'a jamais "
        "ete jugee, il ne peut pas etre considere comme conforme")

    # -- invariant EX-02 ---------------------------------------------------
    base = {
        "decode.crc_faux": 0, "decode.malformees": 0, "decode.resync": 0,
        "decode.octets_rejetes": 0, "decode.type_inconnu": 0,
        "log.n_type_inconnu": 0, "log.n_gnss": 230, "aero.cda.valeur": 0.0301,
        "avertissements": [],
    }
    bon = dict(base, **{
        "decode.type_inconnu": 5, "log.n_type_inconnu": 5,
        "avertissements": ["5 trame(s) de type inconnu ignorees — log plus "
                           "recent que ce decodeur"]})
    assert _verifier_ex02(base, bon, 5, t) == [], _verifier_ex02(base, bon, 5, t)

    # Une trame connue perdue a cause d'un type inconnu : EX-02 doit hurler.
    perdu = dict(bon, **{"log.n_gnss": 229})
    assert any("log.n_gnss" in f for f in _verifier_ex02(base, perdu, 5, t)), (
        "⚠️ EX-02 n'a pas vu la perte d'une trame connue en presence d'un "
        "type inconnu — c'est precisement le defaut qu'il doit rendre "
        "impossible")
    # Un type inconnu traite comme une erreur de flux.
    subi = dict(bon, **{"decode.crc_faux": 5})
    assert any("crc_faux" in f for f in _verifier_ex02(base, subi, 5, t))
    # Une trame inconnue qui s'evapore sans etre comptee.
    evapore = dict(bon, **{"decode.type_inconnu": 4})
    assert any("evaporee" in f for f in _verifier_ex02(base, evapore, 5, t))
    # Le rapport qui ne dit pas qu'il a vu plus recent que lui.
    muet = dict(bon, avertissements=[])
    assert any("ne signale pas" in f for f in _verifier_ex02(base, muet, 5, t))
    # Une analyse qui derive de facon indetectable a l'oeil.
    derive = dict(bon, **{"aero.cda.valeur": 0.0301001})
    assert any("aero.cda.valeur" in f for f in _verifier_ex02(base, derive, 5, t))

    print("sim/replay.py — auto-verification : OK")
    print("  la comparaison distingue None de 0, 1 de True, et mord a 1e-6")
    print("  l'invariant EX-02 detecte perte de trame, erreur de flux, "
          "evaporation et silence")


def principal(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        description="Rejoue le corpus de non-regression (CDC EX-09)")
    ap.add_argument("--verifier", action="store_true",
                    help="auto-verification du comparateur, sans toucher au "
                         "corpus")
    ap.add_argument("--figer", action="store_true",
                    help="(re)ecrit les resultats de reference")
    ap.add_argument("--cas", nargs="*", default=[],
                    help="ne rejouer que ces cas")
    ap.add_argument("--tolerance", type=float, default=TOLERANCE_DEFAUT,
                    help=f"ecart relatif tolere (defaut {TOLERANCE_DEFAUT:g})")
    ap.add_argument("--verbeux", action="store_true",
                    help="affiche tous les ecarts, sans troncature")
    a = ap.parse_args(argv)
    if a.verifier:
        _auto_verification()
        return 0
    return rejouer(tuple(a.cas), a.figer, a.tolerance, a.verbeux)


if __name__ == "__main__":
    sys.exit(principal())
