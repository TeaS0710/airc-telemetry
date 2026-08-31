"""Monte-Carlo rapide sur la seule voie GNSS — mesure la couverture reelle.

Reproduit exactement la voie vitesse de `fake_vehicule.gnss` (bruit Doppler
gaussien 0,05 m/s sur chaque composante NED, arrondi au mm/s) sans reconstruire
tout le log : 300 realisations au lieu de 12, donc une couverture mesuree a
+/- 2 points au lieu de +/- 12.
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np
import fake_vehicule as sv
from analyse import physique as ph


def tirage(profil, cin, t_s, rng):
    v = np.asarray([cin.vitesse_ms(t) for t in t_s])
    cap = np.asarray([cin.lacet_rad(t) for t in t_s])
    vn = np.round((v * np.cos(cap) + 0.05 * rng.standard_normal(t_s.size)) * 1000)
    ve = np.round((v * np.sin(cap) + 0.05 * rng.standard_normal(t_s.size)) * 1000)
    return np.hypot(vn / 1000.0, ve / 1000.0)


def mc(n_tirages=300, reglages=ph.ReglagesRoueLibre(), graine=12345,
       profil=None, etiquette=""):
    profil = profil or sv.Profil()
    cin = sv.Cinematique(profil)
    veh = ph.ParametresVehicule(masse_kg=profil.masse_kg)
    t_s = np.arange(0.0, profil.duree_s, 1.0 / profil.cadence_gnss_hz)
    t_coup = (profil.t_arret_initial_s + profil.t_lancement_s
              + profil.t_palier_s)
    rng = np.random.default_rng(graine)

    e_cda, e_crr, cov_cda, cov_crr, avant, refus = [], [], 0, 0, 0, 0
    demi_cda = []
    for _ in range(n_tirages):
        v = tirage(profil, cin, t_s, rng)
        ident = ph.identifier_meilleur_segment(t_s, v, veh, profil.rho_kgm3,
                                               reglages=reglages)
        if not ident.retenu:
            refus += 1
            continue
        if float(t_s[ident.segment.i_debut]) < t_coup - 1e-9:
            avant += 1
        e_cda.append(ident.cda_m2 / profil.cda_m2 - 1.0)
        e_crr.append(ident.crr_apparent / profil.c_rr - 1.0)
        demi_cda.append(ident.incertitude_relative_cda)
        cov_cda += ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1]
        cov_crr += ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1]
    ec, er, dc = np.asarray(e_cda), np.asarray(e_crr), np.asarray(demi_cda)
    n = ec.size
    print(f"--- {etiquette} ({n} tirages retenus, {refus} refus)")
    print(f"    CdA biais {100*ec.mean():+.2f} % · dispersion reelle "
          f"{100*ec.std(ddof=1):.2f} % · demi-IC95 annonce moyen "
          f"{100*dc.mean():.2f} % · rapport reel/annonce "
          f"{ec.std(ddof=1)/(dc.mean()/1.0):.2f}")
    print(f"    couverture CdA {cov_cda}/{n} = {100*cov_cda/n:.0f} % · "
          f"couverture Crr {cov_crr}/{n} = {100*cov_crr/n:.0f} %")
    print(f"    Crr biais {100*er.mean():+.2f} % · dispersion "
          f"{100*er.std(ddof=1):.2f} % · segments avant coupure {avant}/{n}")
    return ec, er, cov_cda / n, cov_crr / n


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    mc(n, etiquette="reglages par defaut")
