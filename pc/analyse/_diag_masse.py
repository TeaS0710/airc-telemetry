"""Couverture reelle de l'IC95 de CdA quand la MASSE est estimee — jetable.

Meme famille que `_diag_mc.py` (non livre, sert a mesurer), mais il fait varier
la grandeur qui manquait au budget : la masse.

LE MONTAGE, ET POURQUOI IL EST FAIT COMME CA
--------------------------------------------
Dans la vraie vie, `config/vehicule-A.cfg` declare `masse_g = 5800` et la
voiture pese autre chose, quelque part dans +/- 12 %. Le simulateur, lui, est
la VERITE : on lui donne la masse REELLE (tiree au sort), et on identifie avec
la masse DECLAREE. Comme b = rho*CdA/(2*m) est ce que l'ajustement mesure
reellement, on obtient

    CdA_estime = 2*m_declaree*b / rho = CdA_vrai * (m_declaree / m_vraie)

c'est-a-dire exactement l'erreur de masse, reportee 1 pour 1 sur CdA. C'est ce
que le budget d'incertitude doit couvrir, et c'est ce que la couverture mesure.

⚠️ DEUX LOIS SONT ESSAYEES, ET C'EST LE POINT DELICAT DU LOT. « +/- 12 % » ne
dit pas quelle loi suit l'erreur ; `incertitude_type_depuis_pmille` a choisi de
lire cette demi-largeur comme une COUVERTURE A 95 %. Ce choix n'est defendable
que s'il est confronte a l'autre lecture raisonnable (bornes strictes, loi
uniforme). Les deux sont donc mesurees ici :
  * `normale`  — m_vraie ~ N(m_decl, (0,12/1,96)*m_decl). C'est l'hypothese que
    la convention retenue rend exacte par construction ; la couverture doit
    tomber sur 95 %.
  * `uniforme` — m_vraie uniforme sur [-12 %, +12 %]. L'operateur qui ecrit
    « +/- 12 % » veut souvent dire « jamais au-dela » : l'intervalle publie doit
    alors SUR-couvrir. Si la couverture depasse largement 95 % ici, l'intervalle
    n'est pas faux, il est prudent — et on peut le dire au lieu de le decouvrir.

Usage :  .venv/bin/python pc/analyse/_diag_masse.py [n_tirages]
"""
from __future__ import annotations

import sys
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(RACINE / "pc"))
sys.path.insert(0, str(RACINE / "sim"))

import numpy as np                                            # noqa: E402
import fake_vehicule as sv                                    # noqa: E402
from analyse import physique as ph                            # noqa: E402
from _diag_mc import tirage                                   # noqa: E402


def _demi_ic_ajustement_seul(ident: ph.ResultatIdentification) -> float:
    """L'IC95 relatif de CdA D'AVANT ce lot : le bruit d'ajustement, seul.

    Reconstruit a partir du budget plutot que recopie : t95(ddl) * (se_b/b) est
    exactement ce que publiait `identifier_cda_crr` avant que la masse n'y
    entre. Le calculer ici garantit que le « avant » compare est bien l'ancien
    chiffre, et pas une approximation de celui-ci.
    """
    contrib = ident.budget_cda._par_source(ph.SOURCE_AJUSTEMENT_B)
    return ph._t_student_95(ident.ddl) * abs(contrib.sensibilite) * \
        contrib.u_relative_source


def campagne(loi: str, n_tirages: int, pmille: int, graine: int = 987654):
    """Tire des masses vraies, identifie avec la masse DECLAREE, compte."""
    modele = sv.Profil()
    m_declaree = modele.masse_kg
    u_type = ph.incertitude_type_depuis_pmille(pmille)
    demi_declaree = pmille / 1000.0
    rng = np.random.default_rng(graine)
    t_s = np.arange(0.0, modele.duree_s, 1.0 / modele.cadence_gnss_hz)

    # ⚠️ On identifie avec la masse DECLAREE, jamais avec la vraie : c'est la
    # situation du stand. Le temoin « AVANT » n'a pas besoin d'un second objet —
    # il se reconstruit du budget par `_demi_ic_ajustement_seul`, ce qui
    # garantit qu'on compare bien a l'ancien chiffre et pas a une approximation.
    vehicule = ph.ParametresVehicule(masse_kg=m_declaree,
                                     incertitude_relative_masse=u_type)

    couv_avant = couv_apres = couv_crr = 0
    n = refus = 0
    demi_avant: list[float] = []
    demi_apres: list[float] = []
    ecarts: list[float] = []
    parts_masse: list[float] = []
    for _ in range(n_tirages):
        if loi == "normale":
            facteur = 1.0 + rng.normal(0.0, u_type)
        elif loi == "uniforme":
            facteur = 1.0 + rng.uniform(-demi_declaree, demi_declaree)
        else:
            raise ValueError(f"loi inconnue : {loi}")
        if facteur <= 0.1:
            raise ValueError("masse tiree non physique : loi trop large")

        # ⚠️ LA VERITE : le vehicule pese `m_vraie`. Le simulateur reconstruit
        # donc sa cinematique avec cette masse-la ; CdA et C_rr, eux, ne
        # changent pas — ce sont les grandeurs qu'on cherche a retrouver.
        vrai = sv.Profil(masse_kg=m_declaree * facteur)
        v = tirage(vrai, sv.Cinematique(vrai), t_s, rng)

        ident = ph.identifier_meilleur_segment(t_s, v, vehicule,
                                               vrai.rho_kgm3)
        if not ident.retenu:
            refus += 1
            continue
        n += 1
        ecarts.append(ident.cda_m2 / vrai.cda_m2 - 1.0)
        parts_masse.append(ident.budget_cda.parts.get(ph.SOURCE_MASSE, 0.0))

        demi_a = _demi_ic_ajustement_seul(ident) * ident.cda_m2
        demi_avant.append(demi_a / vrai.cda_m2)
        if abs(ident.cda_m2 - vrai.cda_m2) <= demi_a:
            couv_avant += 1

        bas, haut = ident.cda_ic95
        demi_apres.append((haut - bas) / 2.0 / vrai.cda_m2)
        if bas <= vrai.cda_m2 <= haut:
            couv_apres += 1
        if ident.crr_ic95[0] <= vrai.c_rr <= ident.crr_ic95[1]:
            couv_crr += 1

    ec = np.asarray(ecarts)
    print(f"--- loi {loi}, masse declaree {m_declaree} kg a +/- {pmille/10:.0f} % "
          f"({n} tirages retenus, {refus} refus)")
    print(f"    dispersion REELLE de CdA {100*ec.std(ddof=1):.2f} % "
          f"(biais {100*ec.mean():+.2f} %)")
    print(f"    AVANT (ajustement seul)  demi-IC95 moyen "
          f"{100*np.mean(demi_avant):5.2f} %  ->  couverture "
          f"{couv_avant}/{n} = {100*couv_avant/n:.0f} %")
    print(f"    APRES (masse propagee)   demi-IC95 moyen "
          f"{100*np.mean(demi_apres):5.2f} %  ->  couverture "
          f"{couv_apres}/{n} = {100*couv_apres/n:.0f} %")
    print(f"    part de la masse dans la variance de CdA : "
          f"{100*np.mean(parts_masse):.0f} %")
    print(f"    couverture de C_rr (que la masse ne touche PAS) "
          f"{couv_crr}/{n} = {100*couv_crr/n:.0f} %")
    return couv_avant / n, couv_apres / n, couv_crr / n


if __name__ == "__main__":
    nb = int(sys.argv[1]) if len(sys.argv) > 1 else 400
    campagne("normale", nb, 120)
    campagne("uniforme", nb, 120)
    # Temoin : masse REELLEMENT pesee (0 pour mille declare, aucune erreur
    # tiree). Le lot ne doit RIEN changer a ce cas — c'est la non-regression.
    campagne("normale", nb, 0)
