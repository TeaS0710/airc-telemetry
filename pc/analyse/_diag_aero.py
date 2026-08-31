"""Diagnostic jetable de la chaine aero — non livre, sert a mesurer."""
from __future__ import annotations
import math
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np
import fake_vehicule as sv
import protocole
from analyse import physique as ph

G = 9.80665


def serie(trames):
    fixes = [t for t in trames if t["type"] == protocole.T_GNSS]
    t_s = np.asarray([f["t0_us"] / 1e6 for f in fixes], dtype=float)
    v = np.hypot(np.asarray([f["v_nord_mms"] for f in fixes], float) / 1000.0,
                 np.asarray([f["v_est_mms"] for f in fixes], float) / 1000.0)
    q = np.asarray([f["qualite"] for f in fixes], dtype=np.uint32)
    return t_s, v, q


def run(graine, profil, reglages=ph.ReglagesRoueLibre(), bruit=True):
    octets = sv.Simulateur(profil, sv.Defauts(), graine=graine).produire()
    lot = protocole.Analyseur().alimenter(octets)
    trames = [t for t, r in lot if r == protocole.OK]
    t_s, v, q = serie(trames)
    if not bruit:
        cin = sv.Cinematique(profil)
        v = np.asarray([cin.vitesse_ms(t) for t in t_s])
    entete = next(t for t in trames if t["type"] == protocole.T_HDR)
    veh = ph.ParametresVehicule.depuis_entete(entete)
    ident = ph.identifier_meilleur_segment(t_s, v, veh, profil.rho_kgm3, q,
                                           reglages=reglages)
    return t_s, v, q, ident


def bilan(nom, profil, reglages=ph.ReglagesRoueLibre(), n=12, bruit=True):
    t_coup = profil.t_arret_initial_s + profil.t_lancement_s + profil.t_palier_s
    e_cda, e_crr, cov_cda, cov_crr, avant = [], [], 0, 0, 0
    lignes = []
    for g in range(1, n + 1):
        t_s, v, q, ident = run(g, profil, reglages, bruit)
        if not ident.retenu:
            lignes.append(f"  graine {g}: REFUS {ident.raisons}")
            continue
        d = float(t_s[ident.segment.i_debut])
        if d < t_coup - 1e-9:
            avant += 1
        e_cda.append(ident.cda_m2 / profil.cda_m2 - 1.0)
        e_crr.append(ident.crr_apparent / profil.c_rr - 1.0)
        c1 = ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1]
        c2 = ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1]
        cov_cda += c1
        cov_crr += c2
        lignes.append(
            f"  graine {g:2d}: debut {d:6.2f} (coup {t_coup:.2f}) "
            f"CdA {ident.cda_m2:.5f} ({100*e_cda[-1]:+6.1f}%) "
            f"IC[{ident.cda_ic95[0]:.5f};{ident.cda_ic95[1]:.5f}] {'ok' if c1 else 'NON'} "
            f"| a0 {ident.a0_ms2:.4f} Crr {ident.crr_apparent:.5f} "
            f"({100*e_crr[-1]:+6.1f}%) {'ok' if c2 else 'NON'} "
            f"| nf {ident.n_fenetres} rms {ident.residu_rms_ms2:.4f} r2 {ident.r2:.4f}")
    print(f"=== {nom}")
    print("\n".join(lignes))
    ec, er = np.asarray(e_cda), np.asarray(e_crr)
    print(f"  CdA biais {100*ec.mean():+.1f}% disp {100*ec.std():.1f}% "
          f"couverture {cov_cda}/{len(ec)} | Crr biais {100*er.mean():+.1f}% "
          f"disp {100*er.std():.1f}% couverture {cov_crr}/{len(er)} | "
          f"segments avant coupure {avant}/{n}")
    return ec, er, cov_cda, cov_crr


if __name__ == "__main__":
    profil = sv.Profil()
    print(f"verite : a0 {profil.a0_ms2:.4f} b {profil.b_par_m:.6f} "
          f"CdA {profil.cda_m2} Crr {profil.c_rr}")
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 12
    bilan(f"SIMULATEUR REEL, {n} graines", profil, n=n)
