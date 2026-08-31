"""Le pivot de l'ajustement est-il calibre ?

Mesure z = (b_estime - b_vrai) / erreur-type_publiee sur un grand nombre de
realisations. Si l'erreur-type est honnete, sd(z) vaut 1 et |z| depasse t95
dans 5 % des cas. Si sd(z) > 1, l'incertitude publiee est SOUS-ESTIMEE, et de
combien.

Le bruit reproduit celui du simulateur (somme de 4 uniformes, ecart-type 1,
queues bornees) et non une gaussienne : c'est la loi qui sera jugee.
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


def bruit_simulateur(rng, n):
    """Meme loi que `fake_vehicule.Alea.gauss` : somme de 4 uniformes."""
    return rng.uniform(-0.5, 0.5, size=(4, n)).sum(axis=0) / 0.5773502691896258


def etude(n_tirages=500, reglages=ph.ReglagesRoueLibre(), graine=987,
          etiquette="", loi="simulateur"):
    profil = sv.Profil()
    cin = sv.Cinematique(profil)
    veh = ph.ParametresVehicule(masse_kg=profil.masse_kg)
    t_s = np.arange(0.0, profil.duree_s, 1.0 / profil.cadence_gnss_hz)
    v_vrai = np.asarray([cin.vitesse_ms(t) for t in t_s])
    cap = np.asarray([cin.lacet_rad(t) for t in t_s])
    t_coup = (profil.t_arret_initial_s + profil.t_lancement_s
              + profil.t_palier_s)
    b_vrai = profil.b_par_m
    a0_vrai = profil.a0_ms2
    rng = np.random.default_rng(graine)

    zb, za, e_cda, cov_cda, cov_crr, avant, refus = [], [], [], 0, 0, 0, 0
    debuts = []
    for _ in range(n_tirages):
        if loi == "simulateur":
            n1 = bruit_simulateur(rng, t_s.size)
            n2 = bruit_simulateur(rng, t_s.size)
        else:
            n1 = rng.standard_normal(t_s.size)
            n2 = rng.standard_normal(t_s.size)
        vn = np.round((v_vrai * np.cos(cap) + 0.05 * n1) * 1000)
        ve = np.round((v_vrai * np.sin(cap) + 0.05 * n2) * 1000)
        v = np.hypot(vn / 1000.0, ve / 1000.0)
        ident = ph.identifier_meilleur_segment(t_s, v, veh, profil.rho_kgm3,
                                               reglages=reglages)
        if not ident.retenu:
            refus += 1
            continue
        debuts.append(float(t_s[ident.segment.i_debut]))
        if debuts[-1] < t_coup - 1e-9:
            avant += 1
        # erreur-type publiee, reconstruite depuis l'intervalle publie
        t95 = ph._t_student_95(ident.ddl)
        se_b = (ident.b_ic95[1] - ident.b_ic95[0]) / (2.0 * t95)
        se_a0 = (ident.a0_ic95[1] - ident.a0_ic95[0]) / (2.0 * t95)
        zb.append((ident.b_par_m - b_vrai) / se_b)
        za.append((ident.a0_ms2 - a0_vrai) / se_a0)
        e_cda.append(ident.cda_m2 / profil.cda_m2 - 1.0)
        cov_cda += ident.cda_ic95[0] <= profil.cda_m2 <= ident.cda_ic95[1]
        cov_crr += ident.crr_ic95[0] <= profil.c_rr <= ident.crr_ic95[1]

    zb, za, ec = np.asarray(zb), np.asarray(za), np.asarray(e_cda)
    n = zb.size
    print(f"--- {etiquette or 'defaut'} · {n} tirages ({refus} refus) · loi {loi}")
    print(f"    z(b)   moyenne {zb.mean():+.3f} · ECART-TYPE {zb.std(ddof=1):.3f} "
          f"· |z|>2 dans {100*np.mean(np.abs(zb) > 2.0):.1f} % des cas")
    print(f"    z(a0)  moyenne {za.mean():+.3f} · ECART-TYPE {za.std(ddof=1):.3f}")
    print(f"    CdA biais {100*ec.mean():+.2f} % · dispersion {100*ec.std(ddof=1):.2f} %")
    print(f"    couverture CdA {100*cov_cda/n:.1f} % · Crr {100*cov_crr/n:.1f} % "
          f"· debuts avant coupure {avant}/{n} · debut median "
          f"{np.median(debuts):.2f} s (coupure {t_coup:.2f} s)")
    return zb, ec, cov_cda / n


if __name__ == "__main__":
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 500
    etude(n, etiquette="reglages actuels")
