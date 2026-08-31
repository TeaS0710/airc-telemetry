"""Balayage de `fenetre_derivee_s` — la variance de a0 decroit-elle en 1/T ?

Theorie : y_k = dv_k/T a pour variance 2*sigma_v2/T2 (bruit Doppler aux deux
bords de la fenetre), et le nombre de fenetres disjointes vaut D/T. Donc
    Var(a0_estime) = (2*sigma_v2/T2) * (T/D) * K = 2*sigma_v2*K/(T*D)
soit une variance INVERSEMENT proportionnelle a la duree de fenetre. Allonger
les fenetres devrait donc resserrer l'intervalle sans introduire de biais, tant
que le couple (dv exact, <v2> par trapezes) reste exact.

Ce script mesure les deux : biais SANS bruit (erreur de trapezes seule) et
dispersion AVEC bruit.
"""
from __future__ import annotations
import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np
import fake_vehicule as sv
from analyse import physique as ph

from dataclasses import replace


def bruit_simulateur(rng, n):
    return rng.uniform(-0.5, 0.5, size=(4, n)).sum(axis=0) / 0.5773502691896258


def etude(fenetre, n_tirages=400, graine=987):
    profil = sv.Profil()
    cin = sv.Cinematique(profil)
    veh = ph.ParametresVehicule(masse_kg=profil.masse_kg)
    t_s = np.arange(0.0, profil.duree_s, 1.0 / profil.cadence_gnss_hz)
    v_vrai = np.asarray([cin.vitesse_ms(t) for t in t_s])
    cap = np.asarray([cin.lacet_rad(t) for t in t_s])
    reglages = replace(ph.ReglagesRoueLibre(), fenetre_derivee_s=fenetre)
    b_vrai, a0_vrai = profil.b_par_m, profil.a0_ms2

    # --- sans bruit : biais de discretisation seul ------------------------
    net = ph.identifier_meilleur_segment(t_s, v_vrai, veh, profil.rho_kgm3,
                                         reglages=reglages)
    biais_a0 = net.a0_ms2 / a0_vrai - 1.0
    biais_b = net.b_par_m / b_vrai - 1.0

    rng = np.random.default_rng(graine)
    za, ea, ec, cov_crr, cov_cda, demi = [], [], [], 0, 0, []
    nfen = 0
    for _ in range(n_tirages):
        vn = np.round((v_vrai * np.cos(cap)
                       + 0.05 * bruit_simulateur(rng, t_s.size)) * 1000)
        ve = np.round((v_vrai * np.sin(cap)
                       + 0.05 * bruit_simulateur(rng, t_s.size)) * 1000)
        v = np.hypot(vn / 1000.0, ve / 1000.0)
        ident = ph.identifier_meilleur_segment(t_s, v, veh, profil.rho_kgm3,
                                               reglages=reglages)
        if not ident.retenu:
            continue
        nfen = ident.n_fenetres
        t95 = ph._t_student_95(ident.ddl)
        se_a0 = (ident.a0_ic95[1] - ident.a0_ic95[0]) / (2.0 * t95)
        za.append((ident.a0_ms2 - a0_vrai) / se_a0)
        ea.append(ident.a0_ms2 / a0_vrai - 1.0)
        ec.append(ident.cda_m2 / profil.cda_m2 - 1.0)
        demi.append((ident.crr_ic95[1] - ident.crr_ic95[0]) / 2.0 / profil.c_rr)
        cov_crr += ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1]
        cov_cda += ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1]
    za, ea, ec, demi = map(np.asarray, (za, ea, ec, demi))
    n = za.size
    print(f"T={fenetre:4.2f}s  {nfen:3d} fen · SANS bruit : a0 {100*biais_a0:+6.2f} % "
          f"b {100*biais_b:+6.2f} %  ||  AVEC bruit : a0 biais {100*ea.mean():+6.2f} % "
          f"disp {100*ea.std(ddof=1):5.2f} % · demi-IC95 Crr {100*demi.mean():5.1f} % "
          f"· z(a0) sd {za.std(ddof=1):.3f} · couv Crr {100*cov_crr/n:4.1f} % "
          f"· CdA disp {100*ec.std(ddof=1):4.2f} % couv {100*cov_cda/n:4.1f} %")


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 400
    for f in (0.3, 0.5, 0.8, 1.0, 1.5, 2.0, 3.0, 4.0):
        etude(f, n)
