"""Chaine aerodynamique — densite de l'air, CdA, C_rr, force, puissance, energie.

Couvre les fonctions D10, I01 a I05 de `baseline.md`, soit les exigences
EF-609, EF-610, EF-612c du CDC revision G.

C'est la chaine la plus utile de la speedrun : elle donne la force et la
puissance **sans aucun capteur de courant**, donc sans le facteur d'echelle
devine qui a fait couper EF-616 a EF-619.

    densite_air (D10)  ─┐
                        ├─►  identifier_cda_crr (I01)  ─┐
    deceleration        ┘                                │
    en roue libre                                        ▼
                                              force_traction (I02)
                                                         │
                                                         ▼
                                            puissance_mecanique (I03)
                                                    │        │
                                                    ▼        ▼
                                       energie_run (I04)   vitesse_pointe (I05)

REGLES QUI GOUVERNENT CE FICHIER
--------------------------------
ENF-301  On ne borne, ne filtre ni n'ecrase JAMAIS une entree. Quand une entree
         est hors des bornes physiques, on REFUSE de produire la grandeur
         derivee et on le dit — on ne « corrige » pas.
ENF-302  Les bornes sont des impossibilites physiques (record mondial de
         pression, temperature de survie du boitier), jamais des seuils
         statistiques. A 350 km/h les valeurs SONT extremes : 28 m/s2 de
         deceleration en roue libre a pleine vitesse est normal.
ENF-306  Aucune substitution silencieuse. Toute grandeur non calculable vaut
         None (scalaire) ou NaN (echantillon d'une serie), jamais 0.
EF-613   Chaque grandeur derivee porte un indicateur de validite construit a
         partir des drapeaux de qualite de ses entrees. Une integration sur un
         segment ecrete est REFUSEE.
         ⚠️ Et un BUDGET D'INCERTITUDE, decompose par source. Une grandeur
         « valide » dont l'intervalle de confiance omet son terme dominant
         reste une valeur fausse presentee comme juste : la validite booleenne
         ne suffit pas, il faut dire DE COMBIEN et A CAUSE DE QUOI. La masse du
         .cfg est une ESTIMATION a +/- 12 % tant que la voiture n'est pas
         pesee, contre +/- 3 % pour le bruit d'ajustement — voir la section
         « Budget d'incertitude » plus bas, et `pc/analyse/_diag_masse.py` pour
         la couverture reelle mesuree (34 % avant ce mecanisme, 96 % apres).
EF-620   Aucune grandeur en amperes ni en watts electriques. La seule puissance
         publiee ici est MECANIQUE, en watts au niveau des roues.
EF-951   Cloison experimentale unidirectionnelle : ce module est etabli, donc
         il REFUSE tout echantillon portant `Q_EXPERIMENTAL`. Aucune vitesse de
         roue, aucun rapport mesure, aucun patinage n'entre ici — meme pas
         transitivement.
EX-08    Aucune liste de sources codee en dur. L'absence du BME280 se traite
         sans erreur : la densite vaut None avec sa raison, et tout l'aval
         devient non calculable de facon explicite.

CONVENTIONS D'ENTREE — une erreur de signe produit un chiffre plausible et FAUX
------------------------------------------------------------------------------
* `vitesse_ms`      : norme de la vitesse sol, positive, en m/s.
* `accel_long_ms2`  : acceleration longitudinale VRAIE (D05, EF-604), donc
                      DEJA compensee de la gravite par l'attitude estimee.
                      ⚠️ Ne JAMAIS passer la voie x brute de l'accelerometre :
                      c'est une force specifique, elle contient -g projete. Sur
                      une pente de 5 % l'erreur vaut 0,49 m/s2, soit 2 N sur
                      4 kg — invisible, et faux.
* `pente_rad`       : positive en MONTEE.
* Les series doivent etre deja alignees sur une base de temps commune. Le
  reechantillonnage est le travail du module de fusion, pas du notre.

Les constantes de drapeaux viennent de `pc/protocole.py`, lui-meme adosse au C
de `firmware/commun/` : elles ne sont jamais redefinies ici, pour qu'elles ne
puissent pas deriver.
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

# --- Acces a l'interface figee ---------------------------------------------
# protocole.py est la source de verite des drapeaux de qualite : on les importe
# au lieu de les recopier, pour qu'une evolution du C se propage ici.
_RACINE_PC = Path(__file__).resolve().parent.parent
if str(_RACINE_PC) not in sys.path:
    sys.path.insert(0, str(_RACINE_PC))

from protocole import (  # noqa: E402  (import apres ajustement de sys.path)
    Q_DEFAUT_TEMPOREL,
    Q_ECRETE,
    Q_EXPERIMENTAL,
    Q_FIGE,
    Q_FIX_DEGRADE,
    Q_HORS_BORNES,
    Q_SAUT,
    Q_SOURCE_ABSENTE,
    T_ENV,
)

__all__ = [
    "Validite",
    "SerieDerivee",
    "ResultatScalaire",
    "Contribution",
    "BudgetIncertitude",
    "SOURCE_MASSE",
    "SOURCE_DENSITE",
    "SOURCE_AJUSTEMENT_A0",
    "SOURCE_AJUSTEMENT_B",
    "GROUPE_AJUSTEMENT",
    "ACTIONS_OPERATEUR",
    "incertitude_type_depuis_pmille",
    "ResultatDensite",
    "SegmentRoueLibre",
    "ResultatIdentification",
    "ParametresVehicule",
    "ParametresAero",
    "BornesAtmosphere",
    "ReglagesRoueLibre",
    "MasseNonRenseignee",
    "MASQUE_DISQUALIFIANT_DEFAUT",
    "pression_vapeur_saturante_pa",
    "densite_air",
    "densite_air_depuis_trame_env",
    "densite_air_depuis_entete",
    "detecter_segments_roue_libre",
    "identifier_cda_crr",
    "identifier_meilleur_segment",
    "force_traction",
    "puissance_mecanique",
    "energie_run",
    "vitesse_pointe_atteignable",
    "vitesse_pointe_avec_roulement",
]


# ===========================================================================
#  Constantes physiques
#  Elles sont ici parce qu'elles ne sont PAS configurables : ce sont des
#  constantes de la nature, pas des reglages.
# ===========================================================================

# CODATA 2018.
R_UNIVERSEL_J_PAR_MOL_K = 8.314462618

# CIPM-2007 : masse molaire de l'air sec, et de l'eau.
M_AIR_SEC_KG_PAR_MOL = 28.96546e-3
M_VAPEUR_EAU_KG_PAR_MOL = 18.01528e-3

# Constantes specifiques = R / M. Calculees, pas recopiees : la traçabilite du
# chiffre vaut mieux qu'un 287,05 sorti de nulle part.
R_AIR_SEC_J_PAR_KG_K = R_UNIVERSEL_J_PAR_MOL_K / M_AIR_SEC_KG_PAR_MOL      # 287,05
R_VAPEUR_J_PAR_KG_K = R_UNIVERSEL_J_PAR_MOL_K / M_VAPEUR_EAU_KG_PAR_MOL    # 461,52

# Meme valeur que la gravite du repere NED de l'estimateur (0, 0, +9,80665).
# ⚠️ Toute autre valeur ici desaccorderait C_rr de l'attitude estimee.
G_NORMALE_MS2 = 9.80665

ZERO_CELSIUS_K = 273.15

# Buck (1996), pression de vapeur saturante au-dessus de l'eau liquide.
# Precision annoncee : 0,05 % entre -30 et +50 degres — 40 fois mieux que la
# formule de Magnus simple, pour trois multiplications de plus.
_BUCK_A_PA = 611.21
_BUCK_B = 18.678
_BUCK_C_C = 234.5
_BUCK_D_C = 257.14
# Facteur d'accroissement (l'air n'est pas un gaz parfait) — Buck 1981.
# Effet sur rho : la vapeur pese ~2 % du total, le facteur la corrige de 0,3 %,
# soit 6e-5 sur rho. Negligeable, mais gratuit : on le garde pour ne pas avoir
# a se demander plus tard s'il manquait quelque chose.
_BUCK_F0 = 1.00072
_BUCK_F1_PAR_HPA = 3.2e-6
_BUCK_F2_PAR_HPA_K2 = 5.9e-10

# Niveau de confiance des intervalles rendus. ⚠️ La table de Student ci-dessous
# est tabulee pour CE niveau : le changer sans changer la table donnerait des
# intervalles faux.
NIVEAU_CONFIANCE = 0.95

# t de Student bilateral a 95 %, degres de liberte 1 a 30 (Abramowitz & Stegun).
_T_STUDENT_95 = {
    1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776, 5: 2.571, 6: 2.447, 7: 2.365,
    8: 2.306, 9: 2.262, 10: 2.228, 11: 2.201, 12: 2.179, 13: 2.160, 14: 2.145,
    15: 2.131, 16: 2.120, 17: 2.110, 18: 2.101, 19: 2.093, 20: 2.086,
    21: 2.080, 22: 2.074, 23: 2.069, 24: 2.064, 25: 2.060, 26: 2.056,
    27: 2.052, 28: 2.048, 29: 2.045, 30: 2.042,
}
_Z_95 = 1.959964  # quantile normal bilateral a 95 %

# Drapeaux qui interdisent d'utiliser un echantillon dans une grandeur derivee.
#   Q_ECRETE          la valeur est une borne, pas une mesure (EF-613)
#   Q_HORS_BORNES     impossibilite physique detectee a l'acquisition
#   Q_FIGE / Q_SAUT   le capteur ne suit plus
#   Q_DEFAUT_TEMPOREL l'horodatage n'est pas fiable — or on derive et on integre
#   Q_FIX_DEGRADE     la vitesse Doppler est l'entree numero un de I01
#   Q_SOURCE_ABSENTE  il n'y a pas de mesure du tout
#   Q_EXPERIMENTAL    cloison EF-951 : une sortie experimentale n'entre jamais
# Q_SATURE (magnetometre en butee) n'est pas retenu : le champ magnetique
# n'intervient dans aucune grandeur de ce module.
MASQUE_DISQUALIFIANT_DEFAUT = (
    Q_ECRETE | Q_HORS_BORNES | Q_FIGE | Q_SAUT | Q_DEFAUT_TEMPOREL
    | Q_FIX_DEGRADE | Q_SOURCE_ABSENTE | Q_EXPERIMENTAL
)


class MasseNonRenseignee(ValueError):
    """La masse du vehicule vaut 0 : c'est `A_MESURER` de `vehicule-A.cfg`.

    Levee plutot que contournee : force, puissance, energie et vitesse de pointe
    sont toutes PROPORTIONNELLES a la masse. Produire un chiffre avec m = 0 ou
    avec une masse « par defaut » donnerait une courbe propre, credible, et
    fausse d'un facteur inconnu — exactement le defaut qui a fait couper EF-616.
    """


# ===========================================================================
#  Validite — EF-613
# ===========================================================================

@dataclass(frozen=True)
class Validite:
    """Indicateur de validite d'une grandeur derivee (EF-613).

    Trois champs, et les trois sont necessaires :
      * `valide`   : peut-on publier le chiffre ?
      * `drapeaux` : union des drapeaux de qualite des entrees, pour que
                     l'aval puisse re-decider sans remonter aux sources ;
      * `raisons`  : texte lisible. Un refus sans raison est inexploitable au
                     stand — c'est le meme principe qu'EF-702 pour les alertes.
    """

    valide: bool
    drapeaux: int = 0
    raisons: tuple[str, ...] = ()

    def combiner(self, autre: "Validite") -> "Validite":
        """Conjonction : le resultat n'est valide que si les deux le sont.

        C'est la propagation demandee par EF-613 : la validite d'une grandeur
        derivee ne peut pas etre meilleure que celle de la pire de ses entrees.
        """
        return Validite(
            valide=self.valide and autre.valide,
            drapeaux=self.drapeaux | autre.drapeaux,
            raisons=self.raisons + autre.raisons,
        )

    def avec_refus(self, raison: str) -> "Validite":
        """Rend une copie invalidee, en conservant l'historique des raisons."""
        return Validite(False, self.drapeaux, self.raisons + (raison,))


VALIDE = Validite(True)


@dataclass(frozen=True)
class SerieDerivee:
    """Serie temporelle derivee, accompagnee de sa validite echantillon par
    echantillon.

    `valeurs` vaut NaN — jamais 0 — la ou l'entree ne permet pas de conclure.
    Un 0 se moyenne, s'integre et se trace sans rien signaler ; un NaN
    contamine visiblement tout calcul qui l'ignore. C'est voulu (ENF-306).
    """

    valeurs: np.ndarray
    unite: str
    drapeaux: np.ndarray          # uint16 par echantillon
    validite: Validite
    #: Decomposition de l'incertitude RELATIVE de la serie, evaluee au point de
    #: reference indique dans ses notes. `None` = non etablie, jamais « nulle ».
    budget: "BudgetIncertitude | None" = None

    def __post_init__(self) -> None:
        if self.valeurs.shape != self.drapeaux.shape:
            raise ValueError("valeurs et drapeaux de tailles differentes")

    @property
    def masque_valide(self) -> np.ndarray:
        """Vrai la ou l'echantillon est publiable."""
        return np.isfinite(self.valeurs)

    @property
    def taux_valide(self) -> float:
        """Fraction d'echantillons publiables — 0,0 si la serie est vide."""
        if self.valeurs.size == 0:
            return 0.0
        return float(np.count_nonzero(self.masque_valide)) / self.valeurs.size


@dataclass(frozen=True)
class ResultatScalaire:
    """Grandeur scalaire derivee. `valeur is None` <=> non calculable."""

    valeur: float | None
    unite: str
    validite: Validite
    #: Decomposition de l'incertitude, quand elle est etablie. `None` signifie
    #: « non calculee », JAMAIS « nulle » (ENF-306).
    budget: "BudgetIncertitude | None" = None


# ===========================================================================
#  Budget d'incertitude — EF-613 applique a NOUS-MEMES
# ===========================================================================
#
#  LE DEFAUT QUE CETTE SECTION REPARE
#  ----------------------------------
#  `config/vehicule-A.cfg` porte `masse_g = 5800`. Ce n'est pas une pesee,
#  c'est une estimation a +/- 12 %. L'analyseur de configuration retire les
#  commentaires : sans la section [incertitudes] et sans ce qui suit, le
#  systeme traite cette estimation EXACTEMENT comme une mesure, et publie un
#  intervalle de confiance de CdA qui ne contient que le bruit de
#  l'ajustement — soit +/- 3 %, alors que le terme dominant vaut +/- 12 %.
#  ⚠️ Un intervalle qui omet son terme dominant n'est pas optimiste, IL EST
#  FAUX : c'est une valeur fausse presentee comme juste, le defaut meme que ce
#  projet combat, applique a nous.
#
#  CE QUI EST PROPAGE, ET COMMENT
#  ------------------------------
#  Chaque grandeur derivee porte un `BudgetIncertitude` : la liste des sources
#  qui la font varier, avec pour chacune sa SENSIBILITE d ln(Y)/d ln(X), signee.
#  * deux contributions de MEME source sont parfaitement correlees : leurs
#    sensibilites S'ADDITIONNENT (c'est la meme masse, pas deux masses) ;
#  * deux sources DIFFERENTES sont independantes : leurs variances se composent
#    en QUADRATURE. L'independance est ici un fait, pas une commodite : une
#    erreur de pesee au stand n'a aucun lien avec le bruit Doppler du recepteur
#    GNSS, ni avec la derive du BME280. Elle est donc ECRITE ici plutot
#    qu'appliquee en silence. La seule exception connue est le couple (a0, b) de
#    l'ajustement, correles a ~ -0,7 : leur terme croise est porte explicitement
#    par `BudgetIncertitude.correlation_a0_b`, jamais neglige.
#
#  TROIS RESULTATS CONTRE-INTUITIFS, TOUS VERIFIES DANS `_auto_verification`
#  ------------------------------------------------------------------------
#  1. CdA = 2*m*b/rho  ->  sensibilite +1 a la masse : 12 % d'erreur de pesee
#     font 12 % d'erreur sur CdA, de plein fouet.
#     C_rr = a0/g      ->  sensibilite 0 : la masse ne l'atteint PAS. Elargir
#     l'intervalle de C_rr « par prudence » serait aussi faux que retrecir
#     celui de CdA.
#  2. F = m*a + 0,5*rho*CdA*v2 + C_rr*m*g*cos + m*g*sin. Quand CdA sort de NOTRE
#     identification, CdA porte deja la masse ; en substituant CdA = 2mb/rho et
#     C_rr = a0/g il vient F = m*(a + b*v2 + a0*cos + g*sin). Donc :
#       - la sensibilite de F a la masse vaut +1 EXACTEMENT, sur tous les
#         termes et pas seulement sur m*a ;
#       - la sensibilite de F a rho vaut 0 : la densite entre par CdA (+1) et
#         en sort par l'identification (-1), elle s'annule.
#     Une chaine qui composerait « l'incertitude de m » et « celle de CdA » en
#     quadrature compterait la masse deux fois ET la traiterait comme deux
#     sources independantes : deux fautes de sens contraire, un chiffre faux.
#  3. v_max = (P / (0,5*rho*CdA))^(1/3). La racine cubique divise par 3 toute
#     incertitude — mais AVANT cela, P porte la masse a +1 et CdA aussi, avec
#     des exposants +1/3 et -1/3 : LA MASSE S'ANNULE COMPLETEMENT. La vitesse de
#     pointe deduite d'une puissance mesuree sur le MEME run est insensible a
#     l'erreur de pesee. Elle ne l'est plus des que la puissance vient d'ailleurs
#     (objectif, banc moteur) : la masse revient alors, a +1/3 seulement.
#  Ces annulations ne sont pas codees en dur : elles TOMBENT de la fusion par
#  nom de source. C'est pourquoi la fusion additionne les sensibilites au lieu
#  de les composer en quadrature.
#
#  FACTEUR D'ELARGISSEMENT
#  -----------------------
#  Les incertitudes d'ajustement sont de type A (estimees, `ddl` fini, loi de
#  Student) ; celles de la masse et de rho sont de type B (declarees, `ddl`
#  infini, loi normale). Melanger t et z dans une meme quadrature n'a pas de
#  sens ; on applique donc Welch-Satterthwaite (GUM, annexe G) : le nombre de
#  degres de liberte EFFECTIF du melange donne le facteur. Quand l'ajustement
#  domine, on retrouve exactement t95(ddl) — donc AUCUNE regression sur les
#  chiffres publies jusqu'ici. Quand la masse domine, le facteur tend vers
#  z95 = 1,96, ce qui est le comportement correct.
#
#  CONVENTION DE LECTURE DE [incertitudes] — choix explicite, voir
#  `incertitude_type_depuis_pmille`.

#: Sources d'incertitude. Le NOM est la cle de fusion : deux contributions de
#: meme nom viennent de la MEME grandeur physique.
SOURCE_MASSE = "masse"
SOURCE_DENSITE = "densite_air"
SOURCE_AJUSTEMENT_A0 = "ajustement_a0"
SOURCE_AJUSTEMENT_B = "ajustement_b"

#: a0 et b sont deux parametres d'un MEME ajustement : pour l'operateur ils ne
#: font qu'un poste, et c'est a ce niveau que le terme croise a un sens.
GROUPE_AJUSTEMENT = "ajustement"

#: Ou porter l'effort, poste par poste. C'est la raison d'etre de la
#: decomposition : un intervalle total ne dit pas quoi faire, une decomposition
#: si. Si la masse pese 12 % et l'ajustement 3 %, aucun perfectionnement du
#: traitement ne changera le resultat — il faut aller peser la voiture.
ACTIONS_OPERATEUR: dict[str, str] = {
    SOURCE_MASSE:
        "PESER le vehicule en ordre de marche (accu, carrosserie, lest) et "
        "corriger masse_g dans config/vehicule-A.cfg, puis ramener "
        "[incertitudes].masse_g_pmille a la precision de la balance",
    SOURCE_DENSITE:
        "verifier le BME280 (pression, temperature, humidite) et le placer hors "
        "du flux d'air chaud ; a defaut, declarer son incertitude reelle",
    SOURCE_AJUSTEMENT_B:
        "refaire une roue libre PLUS LONGUE et depuis une vitesse PLUS HAUTE : "
        "b se lit dans l'etendue de v2",
    SOURCE_AJUSTEMENT_A0:
        "refaire une roue libre qui DESCEND PLUS BAS en vitesse : a0 n'est "
        "observable que la ou le roulement pese",
}

#: Nom lisible des groupes, pour le texte rendu a l'operateur.
_LIBELLE_GROUPE = {
    SOURCE_MASSE: "masse",
    SOURCE_DENSITE: "densite de l'air",
    GROUPE_AJUSTEMENT: "ajustement",
}


def _groupe(source: str) -> str:
    if source in (SOURCE_AJUSTEMENT_A0, SOURCE_AJUSTEMENT_B):
        return GROUPE_AJUSTEMENT
    return source


def incertitude_type_depuis_pmille(pmille: int | float) -> float:
    """Convertit un champ `*_pmille` d'AIRC_T_INCERT en ecart-type relatif.

    ⚠️ CONVENTION DE LECTURE, ET POURQUOI CELLE-LA. `airc_trames.h` documente
    le champ comme « +/- masse_g_pmille / 1000 » : c'est une DEMI-LARGEUR, pas
    un ecart-type, et le fichier de configuration l'ecrit dans les termes de
    l'operateur (« ESTIMATION +/- 12 % — A PESER »). On la lit donc comme une
    demi-largeur de COUVERTURE A 95 %, et on remonte a l'ecart-type par
    u = demi_largeur / z95. Consequence directe et voulue : quand le bruit
    d'ajustement est negligeable, l'intervalle publie sur CdA redonne
    EXACTEMENT le +/- 12 % declare — ce que l'operateur a ecrit est ce que le
    systeme publie, sans facteur cache.

    L'autre lecture defendable (GUM, §4.3.7 : bornes sans loi => distribution
    rectangulaire, u = a/sqrt(3)) donnerait un intervalle a 95 % de
    1,96*a/sqrt(3) = 1,13*a, soit +/- 13,6 % pour +/- 12 % declares. Elle est
    documentee ici parce qu'elle n'est pas absurde, et ecartee parce qu'elle
    publie un intervalle plus large que celui que l'operateur a declare, sans
    qu'aucune ligne du .cfg ne le laisse prevoir. La couverture reelle des deux
    lectures est MESUREE, pas supposee : voir `pc/analyse/_diag_masse.py`.

    0 => 0,0 : la grandeur est declaree mesuree. L'ABSENCE de trame
    AIRC_T_INCERT est une information differente (firmware anterieur) et se
    traite en amont, jamais ici — ne jamais fabriquer un 0 a partir d'un None.
    """
    valeur = float(pmille)
    if not math.isfinite(valeur) or valeur < 0.0:
        raise ValueError(f"incertitude en pour mille invalide : {pmille}")
    if valeur > 1000.0:
        raise ValueError(
            f"incertitude de {valeur} pour mille (> 100 %) : au-dela, "
            "l'estimation ne dit plus rien d'exploitable — c'est presque "
            "toujours une saisie en % au lieu de pour mille (config.cpp borne "
            "deja la cle a [0, 1000], ceci est la deuxieme barriere)")
    return (valeur / 1000.0) / _Z_95


@dataclass(frozen=True)
class Contribution:
    """Part d'UNE source d'incertitude dans UNE grandeur derivee.

    `sensibilite` est d ln(Y)/d ln(X), SIGNEE — et le signe porte tout le sens :
    c'est lui qui fait que la masse s'annule dans la vitesse de pointe (+1/3
    par la puissance, -1/3 par CdA) au lieu de s'y ajouter.

    `ddl` distingue les deux natures d'incertitude (GUM) :
      * fini   — type A, estimee sur les donnees du run (bruit d'ajustement) ;
      * infini — type B, DECLAREE par l'operateur (masse pesee ou estimee).
    Elles ne se moyennent pas de la meme facon, d'ou Welch-Satterthwaite.
    """

    source: str
    sensibilite: float
    u_relative_source: float
    ddl: float = float("inf")
    origine: str = ""

    def __post_init__(self) -> None:
        if not math.isfinite(self.sensibilite):
            raise ValueError(f"sensibilite non finie pour {self.source}")
        if not (math.isfinite(self.u_relative_source)
                and self.u_relative_source >= 0.0):
            raise ValueError(
                f"u_relative_source = {self.u_relative_source} pour "
                f"{self.source} : attendu un reel >= 0")

    @property
    def u_relative(self) -> float:
        """Ecart-type relatif apporte a la grandeur derivee (1 sigma)."""
        return abs(self.sensibilite) * self.u_relative_source

    @property
    def groupe(self) -> str:
        return _groupe(self.source)

    @property
    def action(self) -> str:
        return ACTIONS_OPERATEUR.get(self.source, "")


@dataclass(frozen=True)
class BudgetIncertitude:
    """Decomposition de l'incertitude d'une grandeur derivee, par source.

    Le total seul ne dit pas quoi faire ; la decomposition, si. C'est elle qui
    repond a « ou porter l'effort ? » — et la reponse est souvent « nulle part
    dans le logiciel ».
    """

    grandeur: str
    contributions: tuple[Contribution, ...]
    #: Correlation entre a0 et b dans l'ajustement (~ -0,7 sur un coast-down).
    #: Portee ici parce qu'elle n'est PAS negligeable des que les deux
    #: parametres entrent dans la meme grandeur (la force, la puissance).
    #: `None` = pas de terme croise a appliquer (une seule des deux sources).
    correlation_a0_b: float | None = None
    notes: tuple[str, ...] = ()
    #: Plus grande contribution AVANT fusion des sources de meme nom. C'est
    #: l'echelle a laquelle comparer le total pour savoir si une compensation
    #: est exacte : apres fusion, une source qui s'annule a deja une
    #: sensibilite quasi nulle, donc se comparer a soi-meme ne prouve rien.
    u_relative_brute_max: float = 0.0

    # --- composition ------------------------------------------------------
    def _par_source(self, source: str) -> Contribution | None:
        for c in self.contributions:
            if c.source == source:
                return c
        return None

    @property
    def variance_ajustement(self) -> float:
        """Variance relative du poste ajustement, terme croise a0-b COMPRIS."""
        ca = self._par_source(SOURCE_AJUSTEMENT_A0)
        cb = self._par_source(SOURCE_AJUSTEMENT_B)
        ua = ca.sensibilite * ca.u_relative_source if ca else 0.0
        ub = cb.sensibilite * cb.u_relative_source if cb else 0.0
        var = ua * ua + ub * ub
        if ca is not None and cb is not None and self.correlation_a0_b is not None:
            var += 2.0 * float(self.correlation_a0_b) * ua * ub
        # Le terme croise est negatif quand a0 et b tirent dans le meme sens :
        # c'est une compensation REELLE (un b sous-estime se paie par un a0
        # surestime), mesuree par l'ajustement, pas une commodite. On la garde
        # telle quelle ; le max(0) ne protege que de l'arrondi.
        return max(var, 0.0)

    @property
    def variances_par_groupe(self) -> dict[str, float]:
        """Variance relative apportee par chaque poste, ajustement regroupe.

        ⚠️ Un poste de variance NULLE n'y figure pas, et c'est voulu : « masse :
        0 % » se lit comme « la masse a ete prise en compte et ne pese rien »,
        alors que le cas courant est « la masse n'a AUCUNE incertitude
        declaree ». Les deux se disent, mais pas au meme endroit : le second est
        rendu par `sources_non_declarees`, qui le nomme pour ce qu'il est — une
        hypothese d'exactitude, pas un resultat de mesure.

        ⚠️ Un poste qui S'ANNULE n'y figure pas non plus. La masse entre dans la
        vitesse de pointe a +1/3 par la puissance et a -1/3 par CdA : la somme
        vaut zero a 1e-17 pres, jamais zero exactement (les poids des termes de
        la force ne somment a 1 qu'a l'arrondi pres). Un seuil est donc
        indispensable, et il est pris RELATIF a l'echelle des contributions
        avant fusion — le meme critere que `compensation_exacte`, pour que les
        deux ne puissent pas se contredire.
        """
        parts: dict[str, float] = {}
        for c in self.contributions:
            if c.source in (SOURCE_AJUSTEMENT_A0, SOURCE_AJUSTEMENT_B):
                continue
            parts[c.groupe] = parts.get(c.groupe, 0.0) + c.u_relative ** 2
        var_ajust = self.variance_ajustement
        if var_ajust > 0.0:
            parts[GROUPE_AJUSTEMENT] = var_ajust
        plancher = (1e-9 * self.u_relative_brute_max) ** 2
        return {g: v for g, v in parts.items() if v > 0.0 and v > plancher}

    @property
    def variance_relative(self) -> float:
        return sum(self.variances_par_groupe.values())

    @property
    def u_relative(self) -> float:
        """Incertitude-type composee, relative (1 sigma)."""
        return math.sqrt(self.variance_relative)

    @property
    def ddl_effectif(self) -> float:
        """Degres de liberte effectifs, Welch-Satterthwaite (GUM annexe G).

        Les composantes de type B (masse, rho) ont un ddl infini et ne
        contribuent donc pas au denominateur : plus elles pesent, plus le
        melange se rapproche d'une loi normale, et plus le facteur
        d'elargissement tend vers z95 = 1,96. Quand l'ajustement domine seul,
        on retrouve exactement le ddl de l'ajustement — donc exactement les
        intervalles publies avant ce lot.
        """
        u = self.u_relative
        if u <= 0.0:
            return float("inf")
        denom = 0.0
        # Les deux parametres d'ajustement partagent le meme ddl et sont
        # correles : ils forment UNE composante de type A, dont la variance est
        # la forme quadratique complete.
        ddl_ajust = float("inf")
        for c in self.contributions:
            if c.source in (SOURCE_AJUSTEMENT_A0, SOURCE_AJUSTEMENT_B):
                if math.isfinite(c.ddl):
                    ddl_ajust = c.ddl
                continue
            if math.isfinite(c.ddl) and c.ddl > 0.0 and c.u_relative > 0.0:
                denom += c.u_relative ** 4 / c.ddl
        var_ajust = self.variance_ajustement
        if math.isfinite(ddl_ajust) and ddl_ajust > 0.0 and var_ajust > 0.0:
            denom += var_ajust ** 2 / ddl_ajust
        if denom <= 0.0:
            return float("inf")
        return u ** 4 / denom

    @property
    def facteur_elargissement(self) -> float:
        return _t_student_95_reel(self.ddl_effectif)

    @property
    def demi_largeur_relative_95(self) -> float:
        """Demi-largeur relative de l'IC95 — le chiffre a publier."""
        return self.facteur_elargissement * self.u_relative

    def intervalle_95(self, valeur: float) -> tuple[float, float]:
        demi = self.demi_largeur_relative_95 * abs(valeur)
        return (valeur - demi, valeur + demi)

    # --- lecture ----------------------------------------------------------
    @property
    def parts(self) -> dict[str, float]:
        """Part de VARIANCE de chaque poste, dans [0, 1]. Somme = 1.

        La variance, pas la demi-largeur : c'est la variance qui est additive.
        Un poste a 12 % face a un poste a 3 % ne pese pas 80 % mais 94 % — et
        c'est ce 94 % qui dit qu'il n'y a rien a gagner ailleurs.
        """
        total = self.variance_relative
        if total <= 0.0:
            return {}
        return {g: v / total for g, v in self.variances_par_groupe.items()}

    @property
    def compensation_exacte(self) -> bool:
        """Vrai quand les sources se compensent au bruit de calcul pres.

        ⚠️ SANS CE CONTROLE, LA DECOMPOSITION MENT. Quand la masse entre a +1/3
        par la puissance et a -1/3 par CdA, la somme des sensibilites vaut zero
        a 1e-16 pres — mais pas exactement zero en flottant. Classer ce residu
        donnerait « DOMINANTE : masse, 96 % » sur une incertitude totale de
        0,000 000 000 001 %, et enverrait l'operateur peser une voiture pour
        rien. Constate sur `vitesse_pointe_avec_roulement`, ou TOUTES les
        sources se compensent : le budget affichait « DOMINANTE : masse, 96 % »
        sur un total de 7e-15.

        ⚠️ La comparaison se fait a `u_relative_brute_max`, l'echelle AVANT
        fusion — pas aux contributions fusionnees. Se comparer a celles-ci ne
        prouverait rien : une source qui s'annule a, apres fusion, une
        sensibilite deja quasi nulle, donc le rapport vaut 1 et la compensation
        passe inapercue. C'est exactement l'erreur qu'a faite la premiere
        version de ce controle.
        """
        if self.u_relative_brute_max <= 0.0:
            return False
        return self.u_relative <= 1e-9 * self.u_relative_brute_max

    @property
    def sources_non_declarees(self) -> tuple[str, ...]:
        """Sources qui agissent sur la grandeur mais sans incertitude declaree.

        Elles sont traitees comme EXACTES, ce qui est une affirmation forte :
        la lister est le seul moyen de ne pas la faire passer pour un resultat.
        """
        return tuple(c.source for c in self.contributions
                     if c.u_relative_source == 0.0 and c.sensibilite != 0.0)

    @property
    def dominante(self) -> str | None:
        if self.compensation_exacte:
            return None
        parts = {g: v for g, v in self.variances_par_groupe.items() if v > 0.0}
        if not parts:
            return None
        return max(parts.items(), key=lambda kv: kv[1])[0]

    @property
    def action_utile(self) -> str:
        """Ce qu'il faut FAIRE pour reduire l'incertitude publiee."""
        dom = self.dominante
        if dom is None:
            return ""
        if dom == GROUPE_AJUSTEMENT:
            ca = self._par_source(SOURCE_AJUSTEMENT_A0)
            cb = self._par_source(SOURCE_AJUSTEMENT_B)
            pire = max((c for c in (ca, cb) if c is not None),
                       key=lambda c: c.u_relative, default=None)
            return ACTIONS_OPERATEUR.get(pire.source, "") if pire else ""
        return ACTIONS_OPERATEUR.get(dom, "")

    def texte(self) -> str:
        """Une ligne lisible au stand : total, decomposition, action."""
        if not self.contributions:
            return f"{self.grandeur} : aucune source d'incertitude declaree"
        manquantes = self.sources_non_declarees
        suffixe = ""
        if manquantes:
            suffixe = (" · sources sans incertitude declaree, donc traitees "
                       "comme EXACTES : "
                       + ", ".join(_LIBELLE_GROUPE.get(s, s) for s in manquantes))
        if self.compensation_exacte:
            noms = ", ".join(sorted({
                _LIBELLE_GROUPE.get(c.groupe, c.groupe)
                for c in self.contributions if c.u_relative_source > 0.0}))
            return (f"{self.grandeur} : les sources se COMPENSENT exactement "
                    f"({noms}) — cette grandeur ne depend pas d'elles, et son "
                    "incertitude ne doit donc pas etre elargie" + suffixe)
        parts = {g: p for g, p in self.parts.items() if p > 0.0}
        detail = " · ".join(
            f"{_LIBELLE_GROUPE.get(g, g)} {100 * p:.0f} % "
            f"(+/- {100 * self.facteur_elargissement * math.sqrt(self.variances_par_groupe[g]):.1f} %)"
            for g, p in sorted(parts.items(), key=lambda kv: -kv[1]))
        dom = self.dominante
        texte = (f"{self.grandeur} : +/- {100 * self.demi_largeur_relative_95:.1f} % "
                 f"a 95 % — {detail}")
        if dom is not None and parts.get(dom, 0.0) >= 0.5:
            texte += (f" · DOMINANTE : {_LIBELLE_GROUPE.get(dom, dom)}"
                      f" — {self.action_utile}")
        if dom == SOURCE_MASSE and parts.get(dom, 0.0) >= 0.75:
            texte += (" · aucune amelioration du traitement du signal ne "
                      "changera ce chiffre tant que ce poste domine")
        texte += suffixe
        for note in self.notes:
            texte += " · " + note
        return texte


def _fusionner_budget(grandeur: str,
                      contributions,
                      correlation_a0_b: float | None = None,
                      notes: tuple[str, ...] = ()) -> BudgetIncertitude:
    """Fusionne des contributions par NOM DE SOURCE.

    ⚠️ C'EST ICI QUE SE JOUE LA CORRELATION. Deux contributions de meme source
    designent la MEME grandeur physique : leurs sensibilites S'ADDITIONNENT
    (correlation parfaite, +1). Les composer en quadrature les traiterait comme
    deux masses independantes — ce qui gonflerait l'intervalle de la force et,
    pire, empecherait la masse de s'annuler dans la vitesse de pointe. Les
    sources distinctes, elles, restent independantes et se composent en
    quadrature au moment du total.

    Une meme source declaree avec DEUX incertitudes differentes est refusee et
    non arbitree : cela signifie qu'on melange deux vehicules ou deux
    configurations, et choisir l'une des deux en silence serait exactement la
    substitution silencieuse qu'interdit ENF-306.
    """
    ordre: list[str] = []
    par_source: dict[str, Contribution] = {}
    brute_max = 0.0
    for c in contributions:
        brute_max = max(brute_max, c.u_relative)
        if c.source not in par_source:
            par_source[c.source] = c
            ordre.append(c.source)
            continue
        ref = par_source[c.source]
        echelle = max(1e-30, abs(ref.u_relative_source), abs(c.u_relative_source))
        if abs(ref.u_relative_source - c.u_relative_source) > 1e-9 * echelle:
            raise ValueError(
                f"source « {c.source} » declaree avec deux incertitudes "
                f"differentes ({ref.u_relative_source:.6g} et "
                f"{c.u_relative_source:.6g}) dans la meme grandeur "
                f"« {grandeur} » : deux configurations ont ete melangees. "
                "Refus d'arbitrer (ENF-306)")
        par_source[c.source] = replace(
            ref, sensibilite=ref.sensibilite + c.sensibilite)
    return BudgetIncertitude(grandeur, tuple(par_source[s] for s in ordre),
                             correlation_a0_b, tuple(notes), brute_max)


def _echelle_budget(budget: "BudgetIncertitude | None",
                    exposant: float) -> list[Contribution]:
    """Contributions de `budget` vues a travers Y = X^exposant.

    Rend une liste vide si le budget est absent : une incertitude NON ETABLIE
    n'est pas une incertitude nulle, et l'appelant doit le signaler par une
    note — ce que font `force_traction` et `vitesse_pointe_atteignable`.
    """
    if budget is None:
        return []
    return [replace(c, sensibilite=c.sensibilite * exposant)
            for c in budget.contributions]


# ===========================================================================
#  Parametres — tout ce qui pourrait changer d'un vehicule ou d'un jour a
#  l'autre est ici, jamais en dur dans le code.
# ===========================================================================

@dataclass(frozen=True)
class ParametresVehicule:
    """Caracteristiques constantes du vehicule.

    Le refus de la masse nulle est place dans le constructeur : c'est le seul
    point de passage, donc aucune fonction de ce module ne peut recevoir une
    masse invalide sans que ce soit deja detecte.
    """

    masse_kg: float
    # Incertitude-type relative sur la masse (1 sigma). Une balance de cuisine a
    # +/- 5 g sur 4 kg donne 0,00125 ; `masse_g = 5800` non pesee, declaree a
    # +/- 12 % dans [incertitudes], en donne 0,0612 (voir
    # `incertitude_type_depuis_pmille`). Elle elargit l'intervalle de CdA, qui
    # est PROPORTIONNEL a la masse, et ne touche pas C_rr, qui ne l'est pas.
    # ⚠️ 0,0 signifie « masse pesee, incertitude negligeable » — ce n'est PAS
    # une valeur neutre : c'est une affirmation. Ne l'employer par defaut que
    # quand le log ne porte aucune trame AIRC_T_INCERT, et le dire alors.
    incertitude_relative_masse: float = 0.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.masse_kg) or self.masse_kg <= 0.0:
            raise MasseNonRenseignee(
                f"masse_kg = {self.masse_kg} : renseigner `masse_g` dans "
                "config/vehicule-A.cfg (valeur A_MESURER). Sans elle, force, "
                "puissance et vitesse de pointe sont fausses d'un facteur "
                "inconnu — le systeme refuse de les produire."
            )
        if not 0.0 <= self.incertitude_relative_masse < 1.0:
            raise ValueError("incertitude_relative_masse hors [0, 1[")

    @classmethod
    def depuis_entete(cls, entete: dict,
                      incertitude_relative_masse: float = 0.0,
                      incert: dict | None = None,
                      ) -> "ParametresVehicule":
        """Construit depuis une trame T_HDR decodee (cle `masse_g`).

        `incert` est la trame AIRC_T_INCERT du meme run (`Fusion.incertitude`,
        ou la trame decodee par `protocole.Analyseur`). Quand elle est fournie,
        c'est ELLE qui fixe l'incertitude de la masse : le .cfg est la seule
        source qui sache si `masse_g` est une pesee ou une estimation, et le
        lot « format » l'a fait voyager jusqu'ici precisement pour cela.

        ⚠️ `incert is None` et `incert = {"masse_g_pmille": 0}` ne disent PAS la
        meme chose, et cette methode ne les confond pas :
          * None  — le log ne porte aucune trame d'incertitude (firmware
            anterieur, ou trame perdue). On retombe sur
            `incertitude_relative_masse`, qui vaut 0 par defaut ; l'appelant qui
            veut publier un intervalle honnete doit alors savoir qu'il affirme
            « masse pesee » sans preuve. C'est pourquoi la fabrique de budget de
            `identifier_cda_crr` porte une note explicite dans ce cas.
          * 0 — le .cfg declare la grandeur MESUREE. C'est une information
            positive, pas une absence.

        Leve `MasseNonRenseignee` si le log a ete enregistre avec la valeur
        A_MESURER a 0 : le run est exploitable pour la cinematique, mais pas
        pour la dynamique. Le dire tot vaut mieux que le decouvrir sur une
        courbe.
        """
        if "masse_g" not in entete:
            raise KeyError("trame d'en-tete sans champ `masse_g`")
        if incert is not None:
            if "masse_g_pmille" not in incert:
                raise KeyError(
                    "trame d'incertitude sans champ `masse_g_pmille` : ce n'est "
                    "pas une AIRC_T_INCERT")
            incertitude_relative_masse = incertitude_type_depuis_pmille(
                incert["masse_g_pmille"])
        return cls(masse_kg=float(entete["masse_g"]) / 1000.0,
                   incertitude_relative_masse=incertitude_relative_masse)


@dataclass(frozen=True)
class ParametresAero:
    """Jeu aerodynamique utilise par I02, I03 et I05.

    `crr_apparent` porte ce nom pour une raison : l'identification I01 ne peut
    pas separer la resistance au roulement de la trainee de transmission (voir
    `identifier_cda_crr`). Le nommer `c_rr` laisserait croire a une mesure de
    pneu.
    """

    rho_kg_m3: float
    cda_m2: float
    crr_apparent: float
    incertitude_relative_rho: float = 0.0
    #: ⚠️ PROVENANCE DE CdA — indispensable, pas decoratif. Quand CdA sort de
    #: notre identification, il PORTE DEJA la masse (CdA = 2*m*b/rho) et la
    #: densite (avec un exposant -1). L'aval ne peut composer honnetement que
    #: s'il le sait : sans ces budgets, la force compterait la masse deux fois
    #: et la vitesse de pointe ne verrait pas la masse s'annuler. `None` = CdA
    #: vient d'ailleurs (soufflerie, saisie) et est alors traite comme une
    #: entree independante SANS incertitude declaree — ce qui est signale.
    budget_cda: BudgetIncertitude | None = None
    budget_crr: BudgetIncertitude | None = None

    def __post_init__(self) -> None:
        if not math.isfinite(self.rho_kg_m3) or self.rho_kg_m3 <= 0.0:
            raise ValueError("rho_kg_m3 doit etre > 0")
        if not math.isfinite(self.cda_m2) or self.cda_m2 <= 0.0:
            raise ValueError("cda_m2 doit etre > 0")
        if not math.isfinite(self.crr_apparent) or self.crr_apparent < 0.0:
            raise ValueError("crr_apparent doit etre >= 0")

    @classmethod
    def depuis_identification(cls, ident: "ResultatIdentification"
                              ) -> "ParametresAero":
        """Construit depuis un resultat I01 RETENU.

        Refuse un resultat non retenu : c'est la seule facon d'empecher qu'un
        ajustement mal conditionne se propage silencieusement dans la force et
        la puissance (ENF-306).
        """
        if not ident.retenu or ident.cda_m2 is None or ident.crr_apparent is None:
            raise ValueError(
                "identification non retenue, refus de construire un jeu aero : "
                + " | ".join(ident.raisons)
            )
        return cls(rho_kg_m3=ident.rho_kg_m3,
                   cda_m2=ident.cda_m2,
                   crr_apparent=ident.crr_apparent,
                   incertitude_relative_rho=ident.incertitude_relative_rho,
                   budget_cda=ident.budget_cda,
                   budget_crr=ident.budget_crr)


@dataclass(frozen=True)
class BornesAtmosphere:
    """Bornes de PLAUSIBILITE PHYSIQUE de l'entree du BME280 (ENF-302).

    Ce ne sont pas des seuils statistiques : ce sont des valeurs qu'une
    atmosphere terrestre ne peut pas prendre. Au-dela, ce n'est plus une
    condition meteo extreme, c'est un capteur en defaut.
    """

    # Record mondial au niveau de la mer : 108 330 Pa (Agata, 1968). On borne
    # a 110 000. En bas : 30 000 Pa correspond a ~9 000 m — au-dela le vehicule
    # n'est plus sur un circuit.
    pression_min_pa: float = 30_000.0
    pression_max_pa: float = 110_000.0
    # Records terrestres : -89,2 et +56,7 degres. Marge pour l'auto-echauffement
    # du boitier au soleil, qui est reel et peut depasser l'air ambiant.
    temperature_min_c: float = -60.0
    temperature_max_c: float = 70.0
    humidite_min: float = 0.0
    humidite_max: float = 1.0


@dataclass(frozen=True)
class ReglagesRoueLibre:
    """Criteres de selection d'un segment de deceleration en roue libre (I01).

    Toutes les valeurs sont des reglages, pas des constantes physiques : elles
    dependent du vehicule, du terrain et de la qualite du GNSS. Les valeurs par
    defaut visent le profil A (speedrun 1/7, coupure des gaz vers 95 m/s).
    """

    # En dessous, le terme aerodynamique est noye : a 5 m/s avec CdA = 0,02 m2,
    # rho = 1,2 et m = 4 kg, b*v2 = 0,075 m/s2 contre a0 ~ 0,2 m/s2. CdA n'y
    # est tout simplement pas observable.
    vitesse_min_ms: float = 5.0
    # Duree minimale d'un segment exploitable.
    duree_min_s: float = 2.0
    # Levier de l'ajustement : b se lit dans l'ETENDUE de v2. Un rapport de
    # 1,6 sur v donne 2,56 sur v2, soit un levier deja net.
    rapport_vitesse_min: float = 1.6
    # Pente de vitesse maximale toleree : gaz coupes => deceleration. On admet
    # une valeur legerement negative plutot que 0 pour ne pas retenir un palier
    # de vitesse maintenu, qui n'apprend rien sur la trainee.
    pente_max_ms2: float = -0.05
    # Fenetre de lissage utilisee pour DETECTER la pente (pas pour l'ajuster).
    # ⚠️ Elle n'est JAMAIS centree : voir `_pente_locale`.
    fenetre_pente_s: float = 0.5
    # Nombre d'erreurs-types exigees pour OUVRIR un segment (voir
    # `detecter_segments_roue_libre`). 3 sigma sur une pente estimee au moindres
    # carres : la probabilite qu'un palier de vitesse bruite ouvre un segment
    # par hasard tombe sous le pour mille. C'est le prix a payer pour que le
    # premier point du segment ne contienne PAS de traction.
    # ⚠️ L'erreur-type d'une fenetre de 6 points n'a que 4 degres de liberte :
    # elle fluctue de +/- 35 %, et une fluctuation vers le BAS suffit a rendre
    # significative une pente qui n'est que du bruit. Ce test seul laissait
    # passer 1,2 % d'ouvertures avant la coupure des gaz (mesure sur 500
    # tirages) — d'ou la confirmation ci-dessous, qui ne repose pas sur une
    # erreur-type estimee.
    k_entree_sigma: float = 3.0
    # Duree pendant laquelle la deceleration doit avoir ete CONTINUMENT visible
    # avant qu'un segment puisse s'ouvrir. Tant que cette duree n'est pas
    # ecoulee, la fenetre causale du point d'ouverture chevauche encore le
    # regime precedent : ouvrir la ferait entrer de la traction dans
    # l'ajustement. Egale a `fenetre_pente_s` par construction — c'est
    # exactement la condition « la fenetre causale est entierement dans la roue
    # libre ». Prix paye : le segment perd une demi-seconde de haute vitesse,
    # donc du levier, donc un intervalle de confiance plus large. C'est le sens
    # de l'echange : large et juste plutot qu'etroit et faux.
    confirmation_ouverture_s: float = 0.5
    # Fenetres d'estimation de dv/dt pour l'ajustement. Elles sont DISJOINTES :
    # des fenetres glissantes correleraient les residus et retreciraient
    # faussement les intervalles de confiance — le defaut classique de ce type
    # d'identification.
    #
    # ⚠️ POURQUOI 1,0 s ET PAS 0,5 s — c'est un choix D'INFORMATION, demontre.
    # Sur une fenetre de duree T, dv/dt est pris comme (v_fin - v_debut)/T : le
    # bruit Doppler n'entre que par les DEUX BORDS, donc
    #     Var(y_k) = 2*sigma_v2 / T2
    # et le segment de duree D fournit n = D/T fenetres disjointes. La variance
    # de l'ordonnee a l'origine d'une regression vaut sigma_y2/n fois un facteur
    # K = <x2>/var(x) qui ne depend QUE de la repartition des v2 sur le segment,
    # donc pas de T. D'ou
    #     Var(a0_estime) = (2*sigma_v2/T2) * (T/D) * K = 2*sigma_v2*K / (T*D)
    # ⇒ la variance de a0 decroit en 1/T. Raccourcir les fenetres ne « donne pas
    # plus de points », cela amplifie le bruit de derivation exactement autant
    # que cela multiplie les points, et un peu plus.
    #
    # Loi verifiee, 400 tirages Monte-Carlo par point, bruit du simulateur
    # (0,05 m/s par composante NED), profil A, segment de 32,5 s :
    #     T (s)          0,30   0,50   0,80   1,00   1,50   2,00   3,00   4,00
    #     dispersion a0  19,0 % 13,9 % 11,6 %  9,7 %  9,1 %  9,5 %  8,4 %  7,6 %
    #     ecart-type z   0,987  1,012  1,045  1,034  1,088  1,183  1,247  1,261
    #     couverture Crr 95,2 % 95,2 % 94,0 % 95,2 % 95,0 % 93,5 % 93,5 % 96,0 %
    # (dispersion en 1/sqrt(T) jusqu'a 1 s : 13,9/9,7 = 1,43 pour un sqrt(2) =
    # 1,41 attendu — la loi tient.)
    #
    # Le choix s'arrete a 1,0 s et pas plus loin parce que c'est la que les deux
    # exigences se croisent : au-dela, il reste trop peu de fenetres pour que
    # sigma2 = RSS/ddl soit une estimation fiable du bruit, l'ecart-type du
    # pivot z = (a0 - a0_vrai)/se_publie quitte 1 (1,18 a 2 s, 1,25 a 3 s) et
    # l'intervalle publie devient TROP ETROIT — la couverture reelle tombe a
    # 93,5 % pour 95 % annonces. Gagner 1 point de dispersion en echange d'un
    # intervalle qui ment est exactement le marche que ce projet refuse.
    # A 1,0 s : dispersion minimale parmi les reglages dont le pivot reste
    # calibre (sd(z) = 1,034), couverture 95,2 % pour 95 % annonces.
    #
    # ⚠️ AUCUN BIAIS N'EST INTRODUIT par cet allongement, et c'est ce qui rend
    # le choix legitime : le couple (dv exact, <v2> par trapezes) est exact quel
    # que soit T (cf. `identifier_cda_crr`). Mesure sur le coast-down du
    # simulateur SANS bruit, de 0,3 s a 4,0 s : biais de a0 +0,01 % et biais de
    # b -0,01 % a toutes les durees, sans tendance. On n'echange donc pas de la
    # justesse contre de la precision : on recupere de la precision qui etait
    # jetee.
    fenetre_derivee_s: float = 1.0
    points_min_par_fenetre: int = 3
    # 5 fenetres => 3 degres de liberte => t(95 %) = 3,18. En dessous, un
    # intervalle de confiance n'a plus de sens.
    fenetres_min: int = 5
    # Au-dela de cette demi-largeur relative sur CdA, on marque l'ajustement
    # mal conditionne : le chiffre reste publie, avec son intervalle, mais il
    # ne doit pas servir de reference.
    incertitude_relative_max: float = 0.25
    # Vitesse de lacet maximale toleree, si le gyroscope est fourni : un virage
    # ajoute du ripage de pneu et de la trainee induite, tous deux comptes a
    # tort dans CdA. 0,15 rad/s ~ 8,6 degres/s.
    lacet_max_rads: float = 0.15
    # Trainee de transmission supposee, en m/s2, si elle a ete mesuree par
    # ailleurs (roues en l'air, par exemple). 0 par defaut : on ne suppose rien,
    # et C_rr sort donc APPARENT.
    trainee_transmission_ms2: float = 0.0
    masque_disqualifiant: int = MASQUE_DISQUALIFIANT_DEFAUT


# ===========================================================================
#  Outils internes
# ===========================================================================

def _t_student_95(ddl: int) -> float:
    """Quantile de Student bilateral a 95 % pour `ddl` degres de liberte.

    Table exacte jusqu'a 30, puis developpement classique
    t ~ z*(1 + (z2+1)/(4*ddl)), qui vaut 2,039 a ddl = 30 contre 2,042 tabule
    (0,15 % d'ecart) — negligeable devant l'incertitude du modele lui-meme.
    """
    if ddl < 1:
        raise ValueError("degres de liberte < 1 : aucun intervalle n'a de sens")
    if ddl in _T_STUDENT_95:
        return _T_STUDENT_95[ddl]
    return _Z_95 * (1.0 + (_Z_95 * _Z_95 + 1.0) / (4.0 * ddl))


def _t_student_95_reel(ddl: float) -> float:
    """Meme quantile, pour un nombre de degres de liberte REEL.

    Welch-Satterthwaite rend un ddl fractionnaire. On PLANCHE (`floor`) au lieu
    d'interpoler : t decroit avec ddl, donc plancher elargit legerement
    l'intervalle. Entre deux approximations, on prend celle qui ne peut pas
    rendre l'intervalle trop etroit — un intervalle trop etroit est un chiffre
    faux, un intervalle un poil trop large est seulement moins utile.

    `ddl = inf` (toutes les sources sont declarees, aucune n'est estimee sur les
    donnees) rend z95 : c'est le comportement correct, pas un cas limite bricole.
    """
    if math.isnan(ddl):
        raise ValueError("degres de liberte effectifs indefinis")
    if math.isinf(ddl):
        return _Z_95
    # ⚠️ RECALAGE SUR L'ENTIER LE PLUS PROCHE quand on en est a 1e-6 pres.
    # Quand une seule source de type A est en jeu, Welch-Satterthwaite rend
    # exactement le ddl de l'ajustement — mais en flottant il rend 25,999999996,
    # que `floor` transformerait en 25 et qui donnerait un facteur DIFFERENT de
    # celui publie avant ce lot. Une regression de 0,5 % sur tous les
    # intervalles, causee par un arrondi : constatee, puis corrigee ici.
    proche = round(ddl)
    if abs(ddl - proche) <= 1e-6 * max(1.0, abs(ddl)):
        ddl = float(proche)
    if ddl < 1.0:
        raise ValueError("degres de liberte < 1 : aucun intervalle n'a de sens")
    if ddl >= 30.0:
        return _Z_95 * (1.0 + (_Z_95 * _Z_95 + 1.0) / (4.0 * ddl))
    return _T_STUDENT_95[int(math.floor(ddl))]


def _integrer_trapezes(y: np.ndarray, x: np.ndarray) -> float:
    """Integration par trapezes, compatible NumPy 1.x et 2.x.

    `np.trapz` a disparu en NumPy 2.0 : on ne veut pas qu'une montee de version
    casse le calcul d'energie.
    """
    fonction = getattr(np, "trapezoid", None) or np.trapz
    return float(fonction(y, x))


def _pente_locale(t_s: np.ndarray, v_ms: np.ndarray, fenetre_s: float,
                  sens: int) -> tuple[np.ndarray, np.ndarray]:
    """Estime dv/dt par moindres carres sur une fenetre NON CENTREE.

    ⚠️ POURQUOI JAMAIS CENTREE — c'est le defaut que cette fonction repare.
    Une fenetre centree de 0,5 s voit 0,25 s dans le FUTUR : un quart de seconde
    AVANT la coupure des gaz, elle contient deja la deceleration a venir et
    declare le point « en roue libre » alors que la vitesse y est encore
    maintenue par le moteur. Le segment s'ouvre trop tot, il contient de la
    traction, et l'ajustement de CdA est biaise — mesure sur 12 graines : CdA
    -11,9 % (12/12 du meme cote) et C_rr +47,2 %. Une causalite violee de
    0,25 s suffit a rendre faux le chiffre le plus utile de la chaine.

    `sens = -1` : fenetre CAUSALE, indices dont l'instant est dans
                  [t_i - fenetre, t_i]. Elle ne regarde que le passe : c'est
                  celle qui autorise l'OUVERTURE d'un segment.
    `sens = +1` : fenetre ANTICIPATIVE, [t_i, t_i + fenetre]. Elle ne regarde
                  que l'avenir : c'est celle qui protege la FERMETURE, pour que
                  le segment ne deborde pas sur le regime suivant.

    Rend `(pentes, erreurs_types)`. L'erreur-type est celle des moindres carres
    ordinaires sur la fenetre ; elle vaut +inf si la fenetre a moins de trois
    points (aucun residu, donc aucune idee du bruit — on ne fait pas semblant
    d'en avoir une, ENF-306). Elle est indispensable a la detection : sur une
    fenetre qui CHEVAUCHE la coupure, la vitesse n'est pas une droite, les
    residus explosent et l'erreur-type avec eux — la significativite disparait
    exactement la ou il ne faut pas ouvrir de segment.

    Choix conserve de l'ancienne version : ajustement local plutot que
    difference finie sur une serie lissee. Un lissage prealable deforme la
    pente aux extremites du segment — c'est-a-dire exactement la ou se trouve
    l'information sur b (haute vitesse).
    """
    if sens not in (-1, 1):
        raise ValueError("sens doit valoir -1 (causale) ou +1 (anticipative)")
    n = t_s.size
    pentes = np.full(n, np.nan)
    erreurs = np.full(n, np.inf)
    for i in range(n):
        if sens < 0:
            debut = int(np.searchsorted(t_s, t_s[i] - fenetre_s, side="left"))
            fin = i + 1
        else:
            debut = i
            fin = int(np.searchsorted(t_s, t_s[i] + fenetre_s, side="right"))
        if fin - debut < 2:
            continue
        tt = t_s[debut:fin]
        vv = v_ms[debut:fin]
        if not (np.all(np.isfinite(tt)) and np.all(np.isfinite(vv))):
            continue
        etendue = tt[-1] - tt[0]
        if etendue <= 0.0:
            continue
        tc = tt - tt.mean()
        denom = float(np.dot(tc, tc))
        if denom <= 0.0:
            continue
        pente = float(np.dot(tc, vv - vv.mean())) / denom
        pentes[i] = pente
        m = tt.size
        if m >= 3:
            residus = (vv - vv.mean()) - pente * tc
            rss = float(np.dot(residus, residus))
            erreurs[i] = math.sqrt(max(rss, 0.0) / (m - 2) / denom)
    return pentes, erreurs


def _conditionnement(matrice: np.ndarray) -> float:
    """Conditionnement de la matrice de regression apres normalisation des
    colonnes.

    Sans normalisation, le conditionnement mesurerait surtout le rapport des
    unites (1 contre v2 ~ 9000), pas la colinearite reelle des regresseurs.
    """
    normes = np.linalg.norm(matrice, axis=0)
    if np.any(normes <= 0.0):
        return float("inf")
    return float(np.linalg.cond(matrice / normes))


def _drapeaux_serie(n: int, drapeaux: np.ndarray | None) -> np.ndarray:
    """Normalise un tableau de drapeaux optionnel en uint16 de longueur n."""
    if drapeaux is None:
        return np.zeros(n, dtype=np.uint16)
    tableau = np.asarray(drapeaux, dtype=np.uint16)
    if tableau.shape != (n,):
        raise ValueError(f"drapeaux de taille {tableau.shape}, attendu ({n},)")
    return tableau


# ===========================================================================
#  D10 — densite de l'air
# ===========================================================================

@dataclass(frozen=True)
class ResultatDensite:
    """Densite de l'air et les grandeurs intermediaires qui l'expliquent.

    On rend aussi la pression de vapeur : c'est elle qui permet de verifier au
    stand qu'une densite surprenante vient bien de l'humidite et non d'un
    capteur en defaut.
    """

    rho_kg_m3: float | None
    pression_pa: float
    temperature_c: float
    humidite_relative: float
    pression_vapeur_pa: float | None
    validite: Validite


def pression_vapeur_saturante_pa(temperature_c: float,
                                 pression_pa: float | None = None) -> float:
    """Pression de vapeur saturante au-dessus de l'eau liquide, formule de Buck.

    `pression_pa` active le facteur d'accroissement (l'air humide n'est pas un
    melange de gaz parfaits). Son effet sur rho est de 6e-5 en relatif : il ne
    change rien aux conclusions, il evite juste d'avoir a se demander plus tard
    s'il manquait un terme.
    """
    t = float(temperature_c)
    p_sat = _BUCK_A_PA * math.exp((_BUCK_B - t / _BUCK_C_C) * (t / (_BUCK_D_C + t)))
    if pression_pa is None:
        return p_sat
    p_hpa = float(pression_pa) / 100.0
    facteur = (_BUCK_F0 + _BUCK_F1_PAR_HPA * p_hpa
               + _BUCK_F2_PAR_HPA_K2 * p_hpa * t * t)
    return p_sat * facteur


def densite_air(pression_pa: float,
                temperature_c: float,
                humidite_relative: float,
                drapeaux: int = 0,
                bornes: BornesAtmosphere = BornesAtmosphere(),
                masque_disqualifiant: int = MASQUE_DISQUALIFIANT_DEFAUT,
                ) -> ResultatDensite:
    """D10 — densite de l'air humide (kg/m3), loi de Dalton complete.

        rho = p_sec / (R_air_sec * T) + p_vapeur / (R_vapeur * T)

    Pourquoi pas simplement P/(R*T) : la vapeur d'eau est PLUS LEGERE que l'air
    sec (18 g/mol contre 29). L'air humide est donc MOINS dense — resultat
    contre-intuitif, et de l'ordre de 2 % a 30 degres et 100 % d'humidite. Or
    2 % sur rho, c'est 2 % sur la trainee, donc 0,7 % sur la vitesse de pointe
    predite (racine cubique) : plus que l'ecart qu'on cherche a mesurer entre
    deux reglages. C'est exactement ce qui « rend les runs comparables ».

    `humidite_relative` est une FRACTION dans [0, 1], pas un pourcentage.

    Refus explicite (rho = None) si une entree sort des bornes physiques ou si
    un drapeau disqualifiant est leve. On ne borne pas l'entree : on refuse la
    sortie (ENF-301).
    """
    raisons: list[str] = []
    drapeaux = int(drapeaux) & 0xFFFF

    if drapeaux & masque_disqualifiant:
        raisons.append(
            f"drapeaux de qualite disqualifiants sur T_ENV : 0x{drapeaux:04X}")

    for nom, valeur, mini, maxi in (
        ("pression_pa", pression_pa, bornes.pression_min_pa, bornes.pression_max_pa),
        ("temperature_c", temperature_c, bornes.temperature_min_c, bornes.temperature_max_c),
        ("humidite_relative", humidite_relative, bornes.humidite_min, bornes.humidite_max),
    ):
        if not math.isfinite(valeur):
            raisons.append(f"{nom} non fini ({valeur})")
        elif not mini <= valeur <= maxi:
            raisons.append(
                f"{nom} = {valeur} hors bornes physiques [{mini}, {maxi}]")

    if raisons:
        return ResultatDensite(None, float(pression_pa), float(temperature_c),
                               float(humidite_relative), None,
                               Validite(False, drapeaux, tuple(raisons)))

    temperature_k = float(temperature_c) + ZERO_CELSIUS_K
    p_vapeur = float(humidite_relative) * pression_vapeur_saturante_pa(
        temperature_c, pression_pa)
    p_sec = float(pression_pa) - p_vapeur
    if p_sec <= 0.0:
        # Physiquement impossible : la vapeur ne peut pas depasser la pression
        # totale. Signature d'un couple (P, T) incoherent.
        return ResultatDensite(
            None, float(pression_pa), float(temperature_c),
            float(humidite_relative), p_vapeur,
            Validite(False, drapeaux,
                     ("pression de vapeur >= pression totale : entrees incoherentes",)))

    rho = (p_sec / (R_AIR_SEC_J_PAR_KG_K * temperature_k)
           + p_vapeur / (R_VAPEUR_J_PAR_KG_K * temperature_k))

    return ResultatDensite(rho, float(pression_pa), float(temperature_c),
                           float(humidite_relative), p_vapeur,
                           Validite(True, drapeaux))


def densite_air_depuis_trame_env(trame: dict,
                                 bornes: BornesAtmosphere = BornesAtmosphere(),
                                 masque_disqualifiant: int = MASQUE_DISQUALIFIANT_DEFAUT,
                                 ) -> ResultatDensite:
    """D10 a partir d'une trame T_ENV decodee par `protocole.Analyseur`.

    Conversions d'unites du protocole : `temp_cdeg` en centidegres,
    `humidite_pmille` en pour mille, `pression_pa` deja en pascals.
    """
    if int(trame.get("type", -1)) != T_ENV:
        raise ValueError(
            f"trame de type 0x{int(trame.get('type', -1)):02X}, T_ENV attendu")
    return densite_air(
        pression_pa=float(trame["pression_pa"]),
        temperature_c=float(trame["temp_cdeg"]) / 100.0,
        humidite_relative=float(trame["humidite_pmille"]) / 1000.0,
        drapeaux=int(trame.get("qualite", 0)),
        bornes=bornes,
        masque_disqualifiant=masque_disqualifiant,
    )


def densite_air_depuis_entete(entete: dict,
                              bornes: BornesAtmosphere = BornesAtmosphere(),
                              ) -> ResultatDensite:
    """D10 a partir des conditions de DEPART journalisees dans T_HDR.

    Mode degrade assume et annonce (ENF-306) : ces valeurs datent de
    l'armement, pas du run. Sur un run de 10,3 s l'ecart est nul en pratique ;
    sur une session d'une heure au soleil, la temperature du boitier derive.
    A n'employer que si la source ENV est absente du log (EX-08) — la voie
    normale reste `densite_air_depuis_trame_env`.

    Refuse si l'en-tete porte des zeros : le BME280 etait absent ou muet, et
    0 Pa n'est pas une mesure.
    """
    manquants = [c for c in ("pression_depart_pa", "temp_depart_cdeg",
                             "humidite_depart_pmille") if c not in entete]
    if manquants:
        raise KeyError(f"en-tete sans les champs {manquants}")

    if int(entete["pression_depart_pa"]) == 0:
        return ResultatDensite(
            None, 0.0, float(entete["temp_depart_cdeg"]) / 100.0,
            float(entete["humidite_depart_pmille"]) / 1000.0, None,
            Validite(False, Q_SOURCE_ABSENTE,
                     ("pression de depart nulle dans l'en-tete : source ENV "
                      "absente ou muette a l'armement (EX-08) — chaine "
                      "aerodynamique desactivee",)))

    resultat = densite_air(
        pression_pa=float(entete["pression_depart_pa"]),
        temperature_c=float(entete["temp_depart_cdeg"]) / 100.0,
        humidite_relative=float(entete["humidite_depart_pmille"]) / 1000.0,
        bornes=bornes,
    )
    # Le mode degrade doit rester lisible en aval, meme si le chiffre est bon.
    return ResultatDensite(
        resultat.rho_kg_m3, resultat.pression_pa, resultat.temperature_c,
        resultat.humidite_relative, resultat.pression_vapeur_pa,
        Validite(resultat.validite.valide, resultat.validite.drapeaux,
                 resultat.validite.raisons
                 + ("mode degrade : conditions de DEPART, non celles du run",)),
    )


# ===========================================================================
#  I01 — identification de CdA et C_rr
# ===========================================================================

@dataclass(frozen=True)
class SegmentRoueLibre:
    """Segment candidat de deceleration en roue libre.

    Les segments rejetes sont rendus eux aussi, avec leurs raisons : savoir
    qu'un run ne contient QUE des segments trop courts est une information de
    conduite d'essai, pas un detail d'implementation.
    """

    i_debut: int
    i_fin: int                    # exclu
    duree_s: float
    v_debut_ms: float
    v_fin_ms: float
    n_points: int
    decel_moyenne_ms2: float
    drapeaux: int
    retenu: bool
    raisons: tuple[str, ...] = ()

    @property
    def rapport_vitesse(self) -> float:
        """v_debut / v_fin — mesure directe du levier de l'ajustement."""
        if self.v_fin_ms <= 0.0:
            return float("inf")
        return self.v_debut_ms / self.v_fin_ms


@dataclass(frozen=True)
class ResultatIdentification:
    """Sortie de I01 : CdA et C_rr apparent, avec leurs intervalles de confiance.

    `a0_ms2` et `b_par_m` sont les coefficients BRUTS de l'ajustement
    dv/dt = -(a0 + b*v2). Ils sont rendus meme quand le resultat est refuse :
    un b negatif est un diagnostic (drag brake actif, pente, vent arriere), pas
    un rien.
    """

    retenu: bool
    raisons: tuple[str, ...]
    rho_kg_m3: float
    masse_kg: float
    segment: SegmentRoueLibre | None = None
    a0_ms2: float | None = None
    a0_ic95: tuple[float, float] | None = None
    b_par_m: float | None = None
    b_ic95: tuple[float, float] | None = None
    cda_m2: float | None = None
    cda_ic95: tuple[float, float] | None = None
    crr_apparent: float | None = None
    crr_ic95: tuple[float, float] | None = None
    n_fenetres: int = 0
    ddl: int = 0
    residu_rms_ms2: float | None = None
    r2: float | None = None
    conditionnement: float | None = None
    plage_v2_m2s2: tuple[float, float] | None = None
    mal_conditionne: bool = False
    incertitude_relative_cda: float | None = None
    # Demi-largeur de l'IC95 de C_rr rapportee a C_rr. Publiee TOUJOURS, parce
    # que C_rr est structurellement le parametre mal determine des deux : a 42
    # m/s le terme aerodynamique vaut 5,14 m/s2 contre 0,196 m/s2 pour le
    # roulement, soit un facteur 26. Un lecteur qui voit « C_rr = 0,023 » sans
    # ce chiffre a cote croit a une mesure ; c'est une extrapolation.
    incertitude_relative_crr: float | None = None
    crr_peu_identifiable: bool = False
    # Coefficient de correlation entre a0 et b dans l'ajustement, tire de la
    # matrice de covariance. Voisin de -0,7 sur un coast-down typique : les deux
    # parametres se compensent, un b trop petit se paie par un a0 trop grand.
    # Il est publie pour que ce couplage soit AUDITABLE et non suppose.
    correlation_a0_b: float | None = None
    drapeaux: int = 0
    # --- budgets d'incertitude, EF-613 -------------------------------------
    #: Decomposition de l'IC95 de CdA : ce qui vient de l'ajustement, ce qui
    #: vient de la masse declaree, ce qui vient de la densite. C'est ce champ
    #: qui dit a l'operateur OU porter l'effort — le total seul ne le dit pas.
    budget_cda: BudgetIncertitude | None = None
    #: Idem pour C_rr. ⚠️ Il ne contient AUCUNE contribution de la masse, et
    #: c'est un resultat, pas un oubli : C_rr = a0/g.
    budget_crr: BudgetIncertitude | None = None
    #: Incertitudes-types relatives DECLAREES en entree, republiées telles
    #: quelles pour que l'aval n'ait pas a les redeviner.
    incertitude_relative_masse: float = 0.0
    incertitude_relative_rho: float = 0.0


def detecter_segments_roue_libre(
    t_s: np.ndarray,
    v_ms: np.ndarray,
    drapeaux: np.ndarray | None = None,
    lacet_rads: np.ndarray | None = None,
    reglages: ReglagesRoueLibre = ReglagesRoueLibre(),
) -> list[SegmentRoueLibre]:
    """Detecte automatiquement les segments de deceleration en roue libre.

    ⚠️ CONDITION D'ESSAI, ELLE N'EST PAS DETECTABLE ICI : le **drag brake des
    deux ESC DOIT etre a 0 %**. Sinon le freinage electromagnetique s'ajoute a
    la deceleration, se lit comme de la trainee, et CdA sort trop grand — donc
    la force, la puissance et la vitesse de pointe predite avec. Aucun code ne
    peut le rattraper a posteriori : le freinage moteur croit lui aussi avec la
    vitesse et se deguise en terme aerodynamique.

    En phase A il n'y a pas de voie de gaz (elle arrive en phase B avec
    l'iBUS) : la coupure des gaz se deduit donc de la GEOMETRIE de la vitesse —
    deceleration continue sur une plage large. C'est le critere qu'implemente
    cette fonction, et c'est pourquoi il est conservateur.

    ⚠️ AUCUNE FENETRE DE PENTE N'EST CENTREE, ET C'EST LE POINT CENTRAL DE
    CETTE FONCTION. Une fenetre centree regarde une demi-largeur dans le futur :
    elle voit la deceleration a venir avant qu'elle n'arrive et ouvre le segment
    AVANT la coupure des gaz. Le segment contient alors des points sous
    traction, ou la deceleration est nulle : ils tirent b vers le bas (CdA
    sous-estime) et a0 vers le haut (C_rr surestime). Mesure sur 12 graines du
    simulateur, fenetre centree de 0,5 s : segment ouvert 1 a 3 fixes trop tot
    sur 12/12, CdA -11,9 % et C_rr +47,2 %, tous du meme cote.

    Deux fenetres, deux roles, aucune centree :
      * fenetre CAUSALE (passe seul) : elle seule autorise l'OUVERTURE d'un
        segment, et il faut en plus que la deceleration y soit SIGNIFICATIVE —
        pente + `k_entree_sigma` x erreur-type <= `pente_max_ms2`. Tant que le
        moteur tient la vitesse, la pente causale vaut zero a un bruit pres et
        n'a aucune chance de passer ce test ; la fenetre qui CHEVAUCHE la
        coupure, elle, n'est pas une droite, donc son erreur-type explose et
        elle est refusee aussi. Le segment ne peut donc s'ouvrir qu'une fois la
        fenetre causale entierement dans la roue libre.
      * fenetre ANTICIPATIVE (futur seul) : elle participe a la POURSUITE du
        segment, pour que celui-ci ne deborde pas sur le regime qui suit.

    Le prix paye est connu et assume : le segment s'ouvre environ une fenetre
    apres la coupure reelle, donc on perd les premiers points — les plus
    rapides, donc les plus informatifs sur b. Perdre du levier elargit
    l'intervalle de confiance ; garder de la traction fausse le chiffre. On
    prefere un chiffre large et juste a un chiffre etroit et faux.

    Criteres, tous configurables via `reglages` :
      1. echantillon utilisable  : fini, drapeaux non disqualifiants (EF-613),
                                   v >= `vitesse_min_ms` ;
      2. deceleration            : pente causale ET pente anticipative
                                   <= `pente_max_ms2` ;
      2bis. ouverture            : pente causale significativement <=
                                   `pente_max_ms2` a `k_entree_sigma` sigma ;
      3. trajectoire droite      : |lacet| <= `lacet_max_rads` si le gyroscope
                                   est fourni — un virage ajoute du ripage et
                                   de la trainee induite, comptes a tort dans
                                   CdA ;
      4. duree                   : >= `duree_min_s` ;
      5. levier                  : v_debut/v_fin >= `rapport_vitesse_min`.

    Rend TOUS les segments candidats (critere 1-3 satisfait), chacun marque
    `retenu` ou non avec ses raisons. Aucun n'est efface en silence.

    ⚠️ CE QUE CETTE FONCTION NE PEUT PAS FAIRE : distinguer la roue libre d'un
    FREINAGE. Les deux decelerent, et la geometrie de la vitesse seule ne les
    separe pas. Ici c'est le plancher `vitesse_min_ms` qui tient ce role sur le
    profil A (on freine sous ce plancher) ; sur un run ou l'on freine a haute
    vitesse, le segment serait pollue et CdA sortirait trop grand. La voie de
    gaz de la phase B levera l'ambiguite ; d'ici la, c'est une condition
    d'essai, pas un resultat de calcul.
    """
    t_s = np.asarray(t_s, dtype=float)
    v_ms = np.asarray(v_ms, dtype=float)
    if t_s.shape != v_ms.shape or t_s.ndim != 1:
        raise ValueError("t_s et v_ms doivent etre des vecteurs de meme taille")
    if t_s.size == 0:
        return []
    if np.any(np.diff(t_s) <= 0.0):
        raise ValueError("t_s doit etre strictement croissant "
                         "(fusion et tri sont en amont de ce module)")

    qual = _drapeaux_serie(t_s.size, drapeaux)
    utilisable = (np.isfinite(v_ms)
                  & (v_ms >= reglages.vitesse_min_ms)
                  & ((qual & reglages.masque_disqualifiant) == 0))

    if lacet_rads is not None:
        lacet = np.asarray(lacet_rads, dtype=float)
        if lacet.shape != t_s.shape:
            raise ValueError("lacet_rads de taille differente de t_s")
        utilisable &= np.isfinite(lacet) & (np.abs(lacet) <= reglages.lacet_max_rads)

    pente_causale, se_causale = _pente_locale(
        t_s, v_ms, reglages.fenetre_pente_s, sens=-1)
    pente_future, _ = _pente_locale(
        t_s, v_ms, reglages.fenetre_pente_s, sens=+1)

    # Poursuite : la deceleration doit se voir AVANT et APRES le point, sur deux
    # fenetres qui ne se chevauchent qu'en lui. Aucune ne regarde a travers une
    # transition de regime.
    utilisable &= (np.isfinite(pente_causale)
                   & (pente_causale <= reglages.pente_max_ms2)
                   & np.isfinite(pente_future)
                   & (pente_future <= reglages.pente_max_ms2))

    # Ouverture, critere 1 sur 2 : la deceleration causale doit etre
    # significative. `se` vaut +inf des que la fenetre a moins de trois points,
    # donc le produit vaut +inf et le test echoue — on n'ouvre pas un segment
    # sur une pente dont on ne sait rien.
    ouverture = utilisable & (
        pente_causale + reglages.k_entree_sigma * se_causale
        <= reglages.pente_max_ms2)

    # Ouverture, critere 2 sur 2 : CONFIRMATION. Tous les points de la fenetre
    # de confirmation qui PRECEDE le point d'ouverture doivent deja etre
    # decelerants, et cette fenetre doit etre pleine. Ce test ne depend d'aucune
    # erreur-type estimee : il ne peut donc pas etre mis en defaut par une
    # fluctuation de l'estimation du bruit, contrairement au critere 1 seul.
    # Il porte aussi la garantie de causalite : quand la deceleration est
    # continument visible depuis `confirmation_ouverture_s`, la fenetre causale
    # du point d'ouverture est entierement dans le regime de roue libre, donc
    # elle ne contient plus aucun point sous traction.
    if reglages.confirmation_ouverture_s > 0.0:
        confirmation = float(reglages.confirmation_ouverture_s)
        cumul = np.concatenate(([0], np.cumsum(utilisable.astype(np.int64))))
        debuts = np.searchsorted(t_s, t_s - confirmation, side="left")
        indices = np.arange(t_s.size)
        tous_decelerants = (cumul[indices + 1] - cumul[debuts]
                            == indices - debuts + 1)
        # Fenetre pleine : sans cela, le tout premier point d'une serie
        # ouvrirait un segment, sa fenetre de confirmation etant vide. La
        # tolerance de 0,1 % absorbe l'arrondi a la microseconde des
        # horodatages, pas un fixe manquant : si un fixe manque, la fenetre
        # n'est pas pleine et l'ouverture attend un point de plus. C'est
        # voulu — on ne confirme pas une deceleration sur une donnee absente.
        fenetre_pleine = (t_s - t_s[debuts] >= confirmation * (1.0 - 1e-3))
        ouverture &= tous_decelerants & fenetre_pleine

    segments: list[SegmentRoueLibre] = []
    i = 0
    n = t_s.size
    while i < n:
        if not ouverture[i]:
            i += 1
            continue
        j = i
        while j < n and utilisable[j]:
            j += 1

        duree = float(t_s[j - 1] - t_s[i])
        v_debut, v_fin = float(v_ms[i]), float(v_ms[j - 1])
        n_points = j - i
        decel = (v_debut - v_fin) / duree if duree > 0.0 else float("nan")
        drapeaux_seg = int(np.bitwise_or.reduce(qual[i:j])) if n_points else 0

        raisons: list[str] = []
        if duree < reglages.duree_min_s:
            raisons.append(
                f"duree {duree:.2f} s < {reglages.duree_min_s} s")
        rapport = v_debut / v_fin if v_fin > 0.0 else float("inf")
        if rapport < reglages.rapport_vitesse_min:
            raisons.append(
                f"plage de vitesse trop etroite : v_debut/v_fin = {rapport:.2f} "
                f"< {reglages.rapport_vitesse_min} — l'ajustement serait mal "
                "conditionne, b et a0 ne seraient pas separables")
        if n_points < reglages.fenetres_min * reglages.points_min_par_fenetre:
            raisons.append(
                f"{n_points} points, il en faut au moins "
                f"{reglages.fenetres_min * reglages.points_min_par_fenetre}")

        segments.append(SegmentRoueLibre(
            i_debut=i, i_fin=j, duree_s=duree, v_debut_ms=v_debut,
            v_fin_ms=v_fin, n_points=n_points, decel_moyenne_ms2=decel,
            drapeaux=drapeaux_seg, retenu=not raisons, raisons=tuple(raisons)))
        i = j

    return segments


def identifier_cda_crr(
    t_s: np.ndarray,
    v_ms: np.ndarray,
    segment: SegmentRoueLibre,
    vehicule: ParametresVehicule,
    rho_kg_m3: float,
    drapeaux: np.ndarray | None = None,
    incertitude_relative_rho: float = 0.0,
    reglages: ReglagesRoueLibre = ReglagesRoueLibre(),
) -> ResultatIdentification:
    """I01 — identifie CdA et C_rr apparent sur un segment de roue libre.

    Modele :   dv/dt = -(a0 + b*v2)
    avec       a0 = C_rr*g + trainee de transmission        [m/s2]
               b  = rho*CdA / (2*m)                          [1/m]
    d'ou       CdA = 2*m*b / rho
               C_rr apparent = (a0 - trainee_transmission) / g

    ⚠️ **Le drag brake des deux ESC DOIT etre a 0 %.** Le freinage
    electromagnetique croit avec la vitesse : il se loge dans b, exactement
    comme la trainee. CdA sort alors trop grand — et avec lui la force, la
    puissance mecanique et la vitesse de pointe predite. C'est la seule erreur
    de cette chaine qui produit une courbe parfaitement propre et fausse.

    ⚠️ **C_rr est APPARENT** : la deceleration en roue libre ne peut pas
    separer la resistance au roulement de la trainee de transmission (roulements,
    pignonnerie, moteurs entraines). `a0` est la grandeur reellement mesuree.
    Renseigner `reglages.trainee_transmission_ms2` si elle a ete mesuree a part
    (roues en l'air) transforme l'apparent en reel — sinon on ne suppose rien.

    METHODE, et pourquoi elle est celle-la :
      * dv/dt est estime sur des fenetres temporelles DISJOINTES. Des fenetres
        glissantes (ou un np.gradient point a point) correleraient fortement les
        residus et retreciraient artificiellement les intervalles de confiance :
        on obtiendrait une precision annoncee 5 a 10 fois meilleure que la
        realite. C'est le piege classique de cette identification.
      * Sur chaque fenetre, dv/dt est pris comme (v_fin - v_debut)/T et non
        comme la pente des moindres carres locaux, et il est apparie a la
        MOYENNE TEMPORELLE de v2 (integrale par trapezes / T). Ce couple-la est
        exact : integrer le modele sur la fenetre donne
        v_fin - v_debut = -(a0*T + b*integrale(v2 dt)), sans aucune
        approximation. La pente des moindres carres, elle, vaut la derivee AU
        CENTRE de la fenetre ; l'apparier a <v2> introduit un biais b*var(v),
        mesure sur coast-down de synthese SANS bruit a +1,2 % sur a0 (donc sur
        C_rr) en fenetres de 0,3 s, +3,4 % a 0,5 s et +9,9 % a 1 s. Le couple
        exact reste a +0,46 % quelle que soit la fenetre. Le prix paye est une
        variance un peu plus grande (facteur ~1,2 sur le residu) : du bruit se
        voit dans l'intervalle de confiance, un biais non.
      * La duree des fenetres n'est pas neutre : Var(a0) = 2*sigma_v2*K/(T*D)
        decroit en 1/T. Voir la demonstration et sa verification Monte-Carlo
        dans `ReglagesRoueLibre.fenetre_derivee_s` — c'est la que se joue la
        precision de C_rr, pas dans la formule de l'intervalle.
      * Moindres carres ordinaires a deux parametres, puis composition avec les
        incertitudes DECLAREES de la masse et de rho dans un
        `BudgetIncertitude` — car CdA leur est proportionnel (voir plus bas).

    ⚠️ **L'INTERVALLE DE CdA CONTIENT LA MASSE, ET C'EST LE POINT DE CE
    MODULE.** `masse_g` vient de `config/vehicule-A.cfg` ; tant que la voiture
    n'a pas ete pesee, c'est une ESTIMATION a +/- 12 %, et l'analyseur de
    configuration retire les commentaires qui le disaient. Or CdA = 2*m*b/rho :
    la masse y entre a la puissance +1, donc 12 % d'erreur de pesee font 12 %
    d'erreur sur CdA, contre 3 % pour le bruit de l'ajustement. Publier
    l'intervalle de l'ajustement seul, c'est publier un intervalle qui omet son
    terme dominant. `budget_cda` porte la DECOMPOSITION, parce qu'un total sans
    decomposition ne dit pas ou porter l'effort : si la masse pese 94 % de la
    variance, aucun perfectionnement du traitement du signal ne changera le
    resultat — il faut aller peser la voiture, et le systeme doit le DIRE.

    ⚠️ **C_rr, LUI, N'EST PAS TOUCHE PAR LA MASSE** — resultat contre-intuitif
    et verifie : C_rr = a0/g, ou a0 est une DECELERATION. Une deceleration en
    roue libre ne depend pas de la masse (elle se simplifie entre l'inertie et
    les forces, toutes proportionnelles a m). `budget_crr` ne contient donc
    aucune contribution de masse, et l'y ajouter « par prudence » publierait
    une incertitude sans cause.

    ⚠️ **a0 ET b SONT FORTEMENT CORRELES, ET C'EST DEJA PROPAGE.** Sur un
    coast-down, la correlation vaut environ -0,7 : un b sous-estime se paie
    immediatement par un a0 surestime, donc par un C_rr surestime. Cette
    correlation n'a PAS a etre ajoutee a la main dans l'intervalle — elle est
    deja dans `cov = sigma2 * (X'X)^-1`, dont le terme (0,0) est la variance
    MARGINALE de l'ordonnee a l'origine. Verifie et non suppose : le pivot
    z = (a0 - a0_vrai)/se_a0 a pour ecart-type 1,023 sur 800 realisations, et
    l'IC95 de C_rr couvre la verite dans 95,1 % des cas. `correlation_a0_b` est
    publie pour que ce point reste auditable run par run.

    Un ajustement sur une plage etroite est mal conditionne et DOIT le dire :
    `mal_conditionne` passe a vrai des que la demi-largeur relative de
    l'intervalle sur CdA depasse `reglages.incertitude_relative_max`, et
    `crr_peu_identifiable` fait de meme pour C_rr, qui a sa propre reserve parce
    qu'il est structurellement le moins observable des deux (facteur 26 entre
    les deux termes de la deceleration a 42 m/s). Le chiffre reste publie avec
    son intervalle — il n'est simplement pas une reference.
    """
    t_s = np.asarray(t_s, dtype=float)
    v_ms = np.asarray(v_ms, dtype=float)
    qual = _drapeaux_serie(t_s.size, drapeaux)

    base = dict(rho_kg_m3=float(rho_kg_m3), masse_kg=vehicule.masse_kg,
                segment=segment, drapeaux=segment.drapeaux,
                incertitude_relative_masse=vehicule.incertitude_relative_masse,
                incertitude_relative_rho=float(incertitude_relative_rho))

    if not math.isfinite(rho_kg_m3) or rho_kg_m3 <= 0.0:
        return ResultatIdentification(
            False, ("densite de l'air non calculable : D10 a refuse, donc I01 "
                    "aussi (EF-613)",), **base)

    if not segment.retenu:
        return ResultatIdentification(
            False, ("segment non retenu : " + " | ".join(segment.raisons),),
            **base)

    i0, i1 = segment.i_debut, segment.i_fin
    tt = t_s[i0:i1]
    vv = v_ms[i0:i1]
    qq = qual[i0:i1]

    if np.any(qq & reglages.masque_disqualifiant):
        # EF-613 : une identification est une integration deguisee. Un seul
        # echantillon ecrete suffit a la refuser.
        return ResultatIdentification(
            False, ("echantillons disqualifiants dans le segment "
                    f"(masque 0x{reglages.masque_disqualifiant:04X}) — "
                    "identification refusee (EF-613)",), **base)

    # --- decoupage en fenetres disjointes ---------------------------------
    # Duree de fenetre EFFECTIVE. La variance de a0 decroit en 1/T (demonstration
    # dans `ReglagesRoueLibre.fenetre_derivee_s`), donc on veut T aussi grand que
    # possible ; mais il faut au moins `fenetres_min` fenetres pour qu'un
    # intervalle de confiance ait un sens. Sur un segment court, on raccourcit
    # donc les fenetres juste ce qu'il faut au lieu de refuser l'identification :
    # un segment de 3 s garde 5 fenetres de 0,6 s. Sur le segment nominal de
    # 32,5 s le plafond `fenetre_derivee_s` s'applique et rien ne change.
    # ⚠️ Cette duree ne depend QUE de la geometrie du segment (sa duree et son
    # pas d'echantillonnage), jamais des valeurs de vitesse : elle ne peut donc
    # pas etre ajustee par le bruit, ni tiree vers un resultat souhaite.
    #
    # Borne : les fenetres se suivent avec un PAS de fenetre_s + un intervalle
    # d'echantillonnage (la fenetre suivante commence au point d'apres, pas au
    # meme instant). Le nombre de fenetres est donc au moins
    # duree / (fenetre_s + dt_max), et exiger `fenetres_min` fenetres impose
    #     fenetre_s <= duree / fenetres_min - dt_max.
    duree_segment = float(tt[-1] - tt[0]) if tt.size >= 2 else 0.0
    dt_max = float(np.max(np.diff(tt))) if tt.size >= 2 else 0.0
    plafond = duree_segment / max(reglages.fenetres_min, 1) - dt_max
    fenetre_s = min(reglages.fenetre_derivee_s, plafond)
    if not (fenetre_s > 0.0):
        # Segment trop court pour porter `fenetres_min` fenetres, quelle que
        # soit leur duree : on laisse le decoupage nominal produire ce qu'il
        # peut, et le controle `n_fen < fenetres_min` ci-dessous refusera en le
        # disant. On ne fabrique pas des fenetres de duree nulle.
        fenetre_s = reglages.fenetre_derivee_s

    pentes: list[float] = []
    v2_moyens: list[float] = []
    debut = 0
    n = tt.size
    while debut < n:
        fin = int(np.searchsorted(tt, tt[debut] + fenetre_s, side="right"))
        if fin - debut < reglages.points_min_par_fenetre:
            break
        f_t = tt[debut:fin]
        f_v = vv[debut:fin]
        duree_fen = float(f_t[-1] - f_t[0])
        if duree_fen > 0.0:
            pentes.append(float(f_v[-1] - f_v[0]) / duree_fen)
            v2_moyens.append(_integrer_trapezes(f_v * f_v, f_t) / duree_fen)
        debut = fin

    n_fen = len(pentes)
    if n_fen < reglages.fenetres_min:
        return ResultatIdentification(
            False, (f"{n_fen} fenetres exploitables, minimum "
                    f"{reglages.fenetres_min} — pas assez pour un intervalle "
                    "de confiance",),
            n_fenetres=n_fen, **base)

    y = np.asarray(pentes)          # dv/dt, negatif
    x = np.asarray(v2_moyens)       # v2

    # --- moindres carres : y = c0 + c1*x, avec a0 = -c0 et b = -c1 --------
    matrice = np.column_stack((np.ones_like(x), x))
    coeffs, *_ = np.linalg.lstsq(matrice, y, rcond=None)
    residus = y - matrice @ coeffs
    ddl = n_fen - 2
    rss = float(np.dot(residus, residus))
    sigma2 = rss / ddl
    try:
        cov = sigma2 * np.linalg.inv(matrice.T @ matrice)
    except np.linalg.LinAlgError:
        return ResultatIdentification(
            False, ("matrice de regression singuliere : v2 ne varie pas "
                    "assez sur le segment",),
            n_fenetres=n_fen, ddl=ddl, **base)

    a0 = -float(coeffs[0])
    b = -float(coeffs[1])
    se_a0 = math.sqrt(max(cov[0, 0], 0.0))
    se_b = math.sqrt(max(cov[1, 1], 0.0))
    t95 = _t_student_95(ddl)

    # ⚠️ LA CORRELATION ENTRE a0 ET b EST DEJA DANS se_a0 — verifie, pas suppose.
    # cov = sigma2 * (X'X)^-1 : son terme (0,0) est la variance MARGINALE de
    # l'ordonnee a l'origine, c'est-a-dire celle qui integre deja le fait que b
    # est ajuste en meme temps (l'inverse de la matrice normale, pas l'inverse
    # des termes diagonaux). Publier t95*se_a0 n'omet donc AUCUN terme hors
    # diagonale : ce serait le cas si l'on avait ecrit sigma/sqrt(n), ou si l'on
    # avait fixe b puis estime a0. Ce n'est pas ce qui est fait ici.
    # Verification numerique du pivot z = (a0_estime - a0_vrai) / se_a0 sur 800
    # realisations du simulateur : moyenne -0,06, ecart-type 1,023, couverture
    # reelle de l'IC95 de C_rr 95,1 % pour 95 % annonces. L'intervalle est donc
    # HONNETE ; l'elargir arbitrairement le rendrait faux dans l'autre sens.
    # `correlation_a0_b` est publie pour que ce raisonnement reste verifiable
    # sur chaque run plutot que d'etre a croire sur parole.
    denom_corr = se_a0 * se_b
    correlation = (float(cov[0, 1]) / denom_corr) if denom_corr > 0.0 else None

    sst = float(np.dot(y - y.mean(), y - y.mean()))
    r2 = 1.0 - rss / sst if sst > 0.0 else float("nan")
    cond = _conditionnement(matrice)
    plage_v2 = (float(x.min()), float(x.max()))
    residu_rms = math.sqrt(rss / n_fen)

    raisons: list[str] = []
    if b <= 0.0:
        raisons.append(
            f"coefficient de trainee b = {b:.3e} <= 0 : physiquement "
            "impossible. Causes a verifier dans l'ordre — drag brake non nul, "
            "pente descendante non corrigee, vent arriere, plage de vitesse "
            "trop etroite")
    if a0 <= 0.0:
        raisons.append(
            f"a0 = {a0:.3f} m/s2 <= 0 : le vehicule accelererait en roue "
            "libre. Verifier la pente du terrain")

    a0_ic = (a0 - t95 * se_a0, a0 + t95 * se_a0)
    b_ic = (b - t95 * se_b, b + t95 * se_b)

    if raisons:
        return ResultatIdentification(
            False, tuple(raisons), a0_ms2=a0, a0_ic95=a0_ic, b_par_m=b,
            b_ic95=b_ic, n_fenetres=n_fen, ddl=ddl, residu_rms_ms2=residu_rms,
            r2=r2, conditionnement=cond, plage_v2_m2s2=plage_v2,
            correlation_a0_b=correlation, **base)

    # --- passage aux grandeurs physiques ----------------------------------
    cda = 2.0 * vehicule.masse_kg * b / float(rho_kg_m3)
    crr = (a0 - reglages.trainee_transmission_ms2) / G_NORMALE_MS2

    # --- budgets d'incertitude, EF-613 ------------------------------------
    # ⚠️ C'EST ICI QUE LA CHAINE DEVIENT HONNETE, ET C'EST UNE CORRECTION DE
    # FOND, PAS UN AFFICHAGE. L'intervalle publie jusqu'ici ne contenait que
    # `t95*se_b/b`, le bruit de l'ajustement : +/- 3 % sur le profil A. Or la
    # masse entre dans CdA a la puissance +1 EXACTEMENT (CdA = 2*m*b/rho) et
    # elle est declaree a +/- 12 % dans config/vehicule-A.cfg. Le terme
    # DOMINANT etait donc absent de l'intervalle — un intervalle qui omet son
    # terme dominant n'est pas optimiste, il est faux.
    #
    # Les trois sources sont INDEPENDANTES, et il faut le dire plutot que de
    # l'appliquer en silence : l'erreur de pesee au stand est sans lien avec le
    # bruit Doppler du recepteur GNSS (elle est faite une fois, hors du run, par
    # une autre personne et un autre instrument), et sans lien avec l'erreur du
    # BME280 sur rho. C'est ce qui autorise la composition en quadrature, et
    # rien d'autre. Si un jour rho etait DEDUIT de la masse (il ne l'est pas),
    # cette ligne deviendrait fausse.
    #
    # Sensibilites, lues directement sur CdA = 2*m*b/rho :
    #     d ln CdA / d ln m   = +1     la masse frappe CdA de plein fouet
    #     d ln CdA / d ln b   = +1
    #     d ln CdA / d ln rho = -1
    contribs_cda = [
        Contribution(SOURCE_AJUSTEMENT_B, +1.0, se_b / b, float(ddl),
                     "erreur-type des moindres carres sur b"),
        Contribution(SOURCE_MASSE, +1.0, vehicule.incertitude_relative_masse,
                     float("inf"),
                     "declaree — [incertitudes].masse_g_pmille du .cfg"),
        Contribution(SOURCE_DENSITE, -1.0, float(incertitude_relative_rho),
                     float("inf"), "declaree — incertitude du BME280"),
    ]
    notes_cda: tuple[str, ...] = ()
    if vehicule.incertitude_relative_masse == 0.0:
        # ⚠️ Ne pas laisser passer ce cas sans le dire : « masse pesee » est une
        # AFFIRMATION. Si elle vient d'un defaut de code plutot que du .cfg,
        # l'intervalle publie est trop etroit et personne ne peut le savoir.
        notes_cda += (
            "masse declaree SANS incertitude (0 pour mille) : l'intervalle "
            "suppose une pesee exacte — verifier [incertitudes] du .cfg et la "
            "presence de la trame AIRC_T_INCERT dans le log",)
    # La correlation a0-b est portee par les deux budgets meme quand un seul des
    # deux parametres y figure : elle ne sert a rien ici (le terme croise exige
    # les deux sources) mais elle DOIT voyager, parce que la force et la
    # puissance, elles, contiennent a0 ET b. La perdre en route ferait publier
    # sur la force une incertitude sans son terme croise, donc trop large — et
    # une incertitude fausse par exces reste une incertitude fausse.
    budget_cda = _fusionner_budget("CdA", contribs_cda,
                                   correlation_a0_b=correlation,
                                   notes=notes_cda)

    # C_rr = a0/g : g est une constante de la nature, donc UNE SEULE source.
    # ⚠️ LA MASSE N'Y FIGURE PAS, et ce n'est pas un oubli — c'est le resultat.
    # Contre-intuitif parce qu'on attend d'une erreur de masse qu'elle
    # contamine toute la dynamique ; elle ne contamine que ce qui est
    # PROPORTIONNEL a la masse, et a0 = C_rr*g est une deceleration, pas une
    # force. Elargir l'intervalle de C_rr « par prudence » serait aussi faux
    # que retrecir celui de CdA : ce serait publier une incertitude qui n'a pas
    # de cause. Verifie numeriquement dans `_auto_verification` : deux masses
    # dans un rapport 1,12 donnent le MEME C_rr au bit pres, et deux CdA dans
    # le meme rapport 1,12.
    # d ln C_rr / d ln a0 = a0 / (a0 - trainee). Vaut exactement 1 dans le cas
    # nominal (trainee non mesuree, donc nulle) ; le cas general est ecrit
    # quand meme, sinon retrancher une trainee mesuree retrecirait faussement
    # l'intervalle relatif de C_rr.
    denom_crr = a0 - reglages.trainee_transmission_ms2
    if denom_crr != 0.0:
        sens_a0_crr = a0 / denom_crr
        budget_crr = _fusionner_budget(
            "C_rr",
            [Contribution(SOURCE_AJUSTEMENT_A0, sens_a0_crr, se_a0 / abs(a0),
                          float(ddl),
                          "erreur-type des moindres carres sur a0, correlation "
                          "avec b comprise (terme (0,0) de sigma2*(X'X)^-1)")],
            correlation_a0_b=correlation)
    else:
        budget_crr = None

    u_rel_cda = budget_cda.demi_largeur_relative_95
    cda_ic = budget_cda.intervalle_95(cda)

    if budget_crr is not None:
        u_rel_crr = budget_crr.demi_largeur_relative_95
        crr_ic = budget_crr.intervalle_95(crr)
    else:
        # C_rr exactement nul : l'incertitude RELATIVE n'est pas definie. On ne
        # fabrique pas un 0 ni un intervalle a demi-largeur nulle (ENF-306).
        u_rel_crr = float("inf")
        crr_ic = (crr - t95 * se_a0 / G_NORMALE_MS2,
                  crr + t95 * se_a0 / G_NORMALE_MS2)

    # ⚠️ `mal_conditionne` juge L'AJUSTEMENT, PAS LA MASSE. C'est une distinction
    # de fond, pas de vocabulaire : son message dit « refaire une roue libre plus
    # longue », or refaire dix roues libres ne changera rien a une masse
    # estimee a +/- 12 %. Melanger les deux enverrait l'operateur travailler la
    # ou il n'y a rien a gagner — exactement l'inverse de ce que la
    # decomposition est censee lui apprendre. Le poste « masse » a donc sa
    # propre reserve, ci-dessous, avec sa propre action.
    u_ajust_cda = budget_cda.facteur_elargissement * math.sqrt(
        budget_cda.variance_ajustement)
    mal_cond = u_ajust_cda > reglages.incertitude_relative_max
    if mal_cond:
        raisons.append(
            f"ajustement mal conditionne : CdA a +/- {100 * u_ajust_cda:.0f} % "
            f"du seul fait de l'ajustement (limite "
            f"{100 * reglages.incertitude_relative_max:.0f} %). "
            "Refaire une roue libre plus longue, depuis une vitesse plus haute")
    if budget_cda.dominante == SOURCE_MASSE:
        part = budget_cda.parts.get(SOURCE_MASSE, 0.0)
        raisons.append(
            f"incertitude de CdA DOMINEE par la masse declaree : "
            f"{100 * part:.0f} % de la variance, soit +/- "
            f"{100 * budget_cda.demi_largeur_relative_95:.1f} % au total contre "
            f"+/- {100 * u_ajust_cda:.1f} % pour le seul ajustement. "
            + ACTIONS_OPERATEUR[SOURCE_MASSE])

    # ⚠️ RESERVE PROPRE A C_rr — elle n'existait pas, et son absence etait le
    # defaut : `mal_conditionne` ne regarde QUE CdA. Or les deux parametres ne
    # sont pas logés a la meme enseigne. A 42 m/s, sur ce vehicule :
    #     terme aerodynamique  rho*CdA*v2/(2m) = 5,14 m/s2
    #     terme de roulement   C_rr*g          = 0,196 m/s2
    # soit un facteur 26. C_rr ne se lit que dans le bas de la roue libre, et
    # l'ordonnee a l'origine est EXTRAPOLEE depuis une plage de v2 qui ne
    # descend pas jusqu'a zero. Sa demi-largeur relative est donc typiquement 4
    # a 5 fois celle de CdA (mesure : +/- 16 % contre +/- 3,5 % sur le profil A).
    # Publier C_rr avec la meme assurance que CdA, c'est presenter une
    # extrapolation comme une mesure. La reserve ci-dessous le dit, avec le
    # chiffre, a chaque fois que le seuil est franchi.
    crr_douteux = u_rel_crr > reglages.incertitude_relative_max
    if crr_douteux:
        raisons.append(
            f"C_rr peu identifiable sur ce segment : +/- {100 * u_rel_crr:.0f} % "
            f"a 95 % (limite {100 * reglages.incertitude_relative_max:.0f} %). "
            "Le roulement ne pese que "
            f"{100 * a0 / (a0 + b * plage_v2[1]):.1f} % de la deceleration a la "
            "vitesse la plus haute du segment : il n'y est pas observable. "
            "A NE PAS UTILISER COMME REFERENCE — refaire une roue libre qui "
            "descend plus bas en vitesse")
    if reglages.trainee_transmission_ms2 == 0.0:
        raisons.append(
            "C_rr est APPARENT : il englobe la trainee de transmission, non "
            "mesuree separement")

    return ResultatIdentification(
        True, tuple(raisons), a0_ms2=a0, a0_ic95=a0_ic, b_par_m=b, b_ic95=b_ic,
        cda_m2=cda, cda_ic95=cda_ic, crr_apparent=crr, crr_ic95=crr_ic,
        n_fenetres=n_fen, ddl=ddl, residu_rms_ms2=residu_rms, r2=r2,
        conditionnement=cond, plage_v2_m2s2=plage_v2, mal_conditionne=mal_cond,
        incertitude_relative_cda=u_rel_cda,
        incertitude_relative_crr=u_rel_crr, crr_peu_identifiable=crr_douteux,
        correlation_a0_b=correlation,
        budget_cda=budget_cda, budget_crr=budget_crr, **base)


def identifier_meilleur_segment(
    t_s: np.ndarray,
    v_ms: np.ndarray,
    vehicule: ParametresVehicule,
    rho_kg_m3: float,
    drapeaux: np.ndarray | None = None,
    lacet_rads: np.ndarray | None = None,
    incertitude_relative_rho: float = 0.0,
    reglages: ReglagesRoueLibre = ReglagesRoueLibre(),
) -> ResultatIdentification:
    """Detecte les segments de roue libre et identifie sur le plus informatif.

    Le classement se fait sur l'ETENDUE de v2 (v_debut2 - v_fin2), pas sur la
    duree : c'est cette etendue qui separe a0 de b. Un long segment a basse
    vitesse n'apprend presque rien sur CdA.

    Rend un resultat non retenu — jamais une exception, jamais None — quand
    aucun segment n'est exploitable : un run sans roue libre est un cas normal,
    pas une erreur (EX-08, meme esprit).
    """
    segments = detecter_segments_roue_libre(t_s, v_ms, drapeaux, lacet_rads,
                                            reglages)
    retenus = [s for s in segments if s.retenu]
    if not retenus:
        detail = ("aucun segment candidat" if not segments else
                  " ; ".join(f"[{s.i_debut}:{s.i_fin}] " + " / ".join(s.raisons)
                             for s in segments))
        return ResultatIdentification(
            False,
            ("aucun segment de roue libre exploitable — " + detail,),
            rho_kg_m3=float(rho_kg_m3), masse_kg=vehicule.masse_kg)

    meilleur = max(retenus, key=lambda s: s.v_debut_ms ** 2 - s.v_fin_ms ** 2)
    return identifier_cda_crr(t_s, v_ms, meilleur, vehicule, rho_kg_m3,
                              drapeaux, incertitude_relative_rho, reglages)


# ===========================================================================
#  I02 / I03 / I04 / I05 — force, puissance, energie, vitesse de pointe
# ===========================================================================

def force_traction(
    vehicule: ParametresVehicule,
    aero: ParametresAero,
    vitesse_ms: np.ndarray,
    accel_long_ms2: np.ndarray,
    drapeaux: np.ndarray | None = None,
    pente_rad: np.ndarray | None = None,
    masque_disqualifiant: int = MASQUE_DISQUALIFIANT_DEFAUT,
) -> SerieDerivee:
    """I02 — force de traction aux roues, en newtons.

        F = m*a + 1/2*rho*CdA*v2 + C_rr*m*g*cos(pente) + m*g*sin(pente)

    Les deux derniers termes sont les seuls ajouts au modele du CDC : sur une
    pente de 1 %, m*g*sin vaut 0,39 N sur 4 kg, soit 0,35 % de la force a
    350 km/h — negligeable la, mais 40 % de la force a 30 km/h. `pente_rad` est
    optionnelle et vaut 0 par defaut ; l'hypothese « terrain plat » est alors
    portee dans les raisons de la validite, pas passee sous silence.

    ⚠️ `accel_long_ms2` est l'acceleration longitudinale VRAIE (D05), deja
    compensee de la gravite par l'attitude (EF-604). Passer la voie x brute de
    l'accelerometre donnerait un resultat plausible et faux.

    Les echantillons dont un drapeau est disqualifiant valent NaN, et leurs
    drapeaux sont propages tels quels dans la serie de sortie (EF-613).
    """
    v = np.asarray(vitesse_ms, dtype=float)
    a = np.asarray(accel_long_ms2, dtype=float)
    if v.shape != a.shape or v.ndim != 1:
        raise ValueError("vitesse_ms et accel_long_ms2 : vecteurs de meme taille")
    qual = _drapeaux_serie(v.size, drapeaux)

    if pente_rad is None:
        pente = np.zeros_like(v)
        raisons: tuple[str, ...] = (
            "pente non fournie : terrain suppose plat (hypothese, non mesure)",)
    else:
        pente = np.asarray(pente_rad, dtype=float)
        if pente.shape != v.shape:
            raise ValueError("pente_rad de taille differente de vitesse_ms")
        raisons = ()

    m = vehicule.masse_kg
    utilisable = (np.isfinite(v) & np.isfinite(a) & np.isfinite(pente)
                  & ((qual & masque_disqualifiant) == 0))
    # ⚠️ v < 0 n'a pas de sens : `vitesse_ms` est une norme.
    utilisable &= v >= 0.0

    force = np.full(v.size, np.nan)
    if np.any(utilisable):
        vu, au, pu = v[utilisable], a[utilisable], pente[utilisable]
        force[utilisable] = (
            m * au
            + 0.5 * aero.rho_kg_m3 * aero.cda_m2 * vu * vu
            + aero.crr_apparent * m * G_NORMALE_MS2 * np.cos(pu)
            + m * G_NORMALE_MS2 * np.sin(pu)
        )

    n_refuses = int(np.count_nonzero(~utilisable))
    if n_refuses:
        raisons += (f"{n_refuses} echantillon(s) sur {v.size} refuses "
                    "(drapeaux ou valeurs non finies)",)

    validite = Validite(valide=bool(np.any(utilisable)),
                        drapeaux=int(np.bitwise_or.reduce(qual)) if qual.size else 0,
                        raisons=raisons)
    if not np.any(utilisable):
        validite = validite.avec_refus("aucun echantillon exploitable")

    budget = _budget_force(vehicule, aero, force, v, a, pente, utilisable)
    return SerieDerivee(force, "N", qual, validite, budget)


def _budget_force(vehicule: ParametresVehicule,
                  aero: ParametresAero,
                  force: np.ndarray,
                  v: np.ndarray,
                  a: np.ndarray,
                  pente: np.ndarray,
                  utilisable: np.ndarray) -> BudgetIncertitude | None:
    """Decompose l'incertitude relative de la force — EF-613.

    ⚠️ LE PIEGE QUE CETTE FONCTION EVITE. La tentation est d'ecrire
    « la masse entre par le terme m*a, donc sa contribution vaut m*a/F ».
    C'est FAUX des que CdA vient de notre propre identification : CdA = 2*m*b/rho
    porte deja la masse, et C_rr*m*g aussi. En substituant,

        F = m*(a + b*v2 + a0*cos(p) + g*sin(p))

    et les quatre termes sont proportionnels a m. **La sensibilite de F a la
    masse vaut donc +1 exactement**, pas la fraction inertielle. Sur un run a
    vitesse etablie ou m*a ~ 0, le calcul naif annoncerait une contribution
    quasi nulle de la masse a la force ; la vraie vaut 100 %.

    ⚠️ SECOND RESULTAT, DU MEME MECANISME : la densite s'annule. Elle entre par
    le terme aerodynamique (+1) et ressort par CdA (-1), parce que CdA a ete
    identifie AVEC cette densite-la. Une chaine qui composerait « incertitude de
    rho » et « incertitude de CdA » en quadrature publierait une incertitude qui
    n'existe pas.

    Rien de tout cela n'est code en dur : les deux annulations tombent de la
    fusion par nom de source dans `_fusionner_budget`. Elles n'ont lieu que si
    `aero.budget_cda` est renseigne, c'est-a-dire si CdA vient bien de ce run.
    Sinon CdA est une entree independante, et c'est dit dans les notes.

    Le budget est evalue AU POINT DE VITESSE MAXIMALE des echantillons
    exploitables : les poids des termes varient avec v (a 5 m/s le roulement
    domine, a 97 m/s c'est la trainee), donc une decomposition « moyenne »
    n'aurait de sens nulle part. Le point de vitesse maximale est celui qui
    porte la puissance et la vitesse de pointe, donc celui qui interesse.
    ⚠️ La contribution de la MASSE, elle, vaut +1 a tous les points : c'est le
    poste dominant, et il ne depend pas du point de reference choisi.
    """
    if not np.any(utilisable):
        return None
    indices = np.flatnonzero(utilisable)
    i_ref = int(indices[np.argmax(v[indices])])
    f_ref = float(force[i_ref])
    if not math.isfinite(f_ref) or f_ref == 0.0:
        return None

    m = vehicule.masse_kg
    v_ref, a_ref, p_ref = float(v[i_ref]), float(a[i_ref]), float(pente[i_ref])
    t_inertie = m * a_ref
    t_aero = 0.5 * aero.rho_kg_m3 * aero.cda_m2 * v_ref * v_ref
    t_roulement = aero.crr_apparent * m * G_NORMALE_MS2 * math.cos(p_ref)
    t_pente = m * G_NORMALE_MS2 * math.sin(p_ref)

    # Poids de chaque terme dans F. Ils SOMMENT a 1 par construction.
    w_aero = t_aero / f_ref
    w_roul = t_roulement / f_ref
    w_masse_directe = (t_inertie + t_roulement + t_pente) / f_ref

    contribs = [
        # m apparait explicitement dans m*a, C_rr*m*g*cos et m*g*sin.
        Contribution(SOURCE_MASSE, w_masse_directe,
                     vehicule.incertitude_relative_masse, float("inf"),
                     "masse explicite des termes inertiel, roulement et pente"),
        # rho apparait explicitement dans le terme aerodynamique.
        Contribution(SOURCE_DENSITE, w_aero, aero.incertitude_relative_rho,
                     float("inf"), "densite explicite du terme aerodynamique"),
    ]
    notes: list[str] = [
        f"budget evalue a v = {v_ref:.1f} m/s (echantillon {i_ref}), "
        f"poids des termes : aero {100 * w_aero:.0f} %, "
        f"inertie {100 * t_inertie / f_ref:.0f} %, "
        f"roulement {100 * w_roul:.0f} %, pente {100 * t_pente / f_ref:.0f} %"]

    # ... et implicitement, par CdA et par C_rr, quand ils viennent de ce run.
    if aero.budget_cda is not None:
        contribs += _echelle_budget(aero.budget_cda, w_aero)
    else:
        notes.append(
            "CdA fourni sans budget : son incertitude propre n'est PAS "
            "propagee dans la force (entree independante, non identifiee ici)")
    if aero.budget_crr is not None:
        contribs += _echelle_budget(aero.budget_crr, w_roul)
    elif t_roulement != 0.0:
        notes.append("C_rr fourni sans budget : son incertitude propre n'est "
                     "PAS propagee dans la force")

    correlation = None
    for budget in (aero.budget_cda, aero.budget_crr):
        if budget is not None and budget.correlation_a0_b is not None:
            correlation = budget.correlation_a0_b
            break
    return _fusionner_budget("force", contribs, correlation_a0_b=correlation,
                             notes=tuple(notes))


def puissance_mecanique(force: SerieDerivee,
                        vitesse_ms: np.ndarray) -> SerieDerivee:
    """I03 — puissance MECANIQUE aux roues, en watts.

        P = F * v

    ⚠️ EF-620 : c'est la SEULE puissance publiee en phase A. Aucune grandeur en
    amperes ni en watts electriques n'existe dans ce module. La conversion vers
    l'electrique demanderait un rendement et une tension sous charge devines —
    c'est ce qui a fait couper EF-616 : le « courant » n'aurait ete que la
    puissance renommee.

    Prend une `SerieDerivee` et non un tableau brut : la validite de la force
    doit remonter dans la puissance sans qu'on puisse l'oublier (EF-613).
    """
    v = np.asarray(vitesse_ms, dtype=float)
    if v.shape != force.valeurs.shape:
        raise ValueError("vitesse_ms de taille differente de la serie de force")

    puissance = np.full(v.size, np.nan)
    utilisable = np.isfinite(force.valeurs) & np.isfinite(v) & (v >= 0.0)
    puissance[utilisable] = force.valeurs[utilisable] * v[utilisable]

    # P = F*v, et v est une mesure Doppler dont l'incertitude n'est PAS declaree
    # ici (elle l'est echantillon par echantillon, par les drapeaux de qualite,
    # pas comme une incertitude-type). L'incertitude RELATIVE de P est donc
    # celle de F, a l'identique : multiplier par une grandeur exacte ne change
    # ni les sensibilites ni les parts. On renomme la grandeur pour que le texte
    # rendu au stand ne parle pas de force en croyant parler de puissance.
    budget = None
    if force.budget is not None:
        budget = replace(
            force.budget, grandeur="puissance mecanique",
            notes=force.budget.notes
            + ("P = F*v : incertitude relative identique a celle de la force, "
               "la vitesse Doppler n'ayant pas d'incertitude-type declaree",))

    return SerieDerivee(puissance, "W (mecanique)", force.drapeaux,
                        force.validite, budget)


def energie_run(t_s: np.ndarray,
                puissance: SerieDerivee,
                i_debut: int | None = None,
                i_fin: int | None = None) -> ResultatScalaire:
    """I04 — energie mecanique du run, en joules : integrale de P dt.

    ⚠️ EF-613, applique a la lettre : **une integration sur un segment
    comportant un echantillon invalide est REFUSEE**, pas comblee. Un trou dans
    une integrale ne se voit pas dans le resultat — c'est precisement pour cela
    qu'il faut refuser plutot qu'interpoler. Le refus rend `valeur = None` avec
    l'indice du premier echantillon fautif.

    Pour integrer malgre un trou, choisir explicitement une fenetre
    `[i_debut, i_fin[` propre : le choix reste a l'operateur, il n'est jamais
    fait a sa place.

    Proxy de charge thermique : c'est l'usage prevu par la baseline. Il n'est
    valable que si le rendement varie peu sur le run — hypothese, non mesure.
    """
    t = np.asarray(t_s, dtype=float)
    if t.shape != puissance.valeurs.shape:
        raise ValueError("t_s de taille differente de la serie de puissance")

    i_debut = 0 if i_debut is None else int(i_debut)
    i_fin = t.size if i_fin is None else int(i_fin)
    if not 0 <= i_debut < i_fin <= t.size:
        raise ValueError(f"fenetre [{i_debut}:{i_fin}[ invalide pour {t.size} points")

    tt = t[i_debut:i_fin]
    pp = puissance.valeurs[i_debut:i_fin]
    qq = puissance.drapeaux[i_debut:i_fin]
    drapeaux_union = int(np.bitwise_or.reduce(qq)) if qq.size else 0

    if tt.size < 2:
        return ResultatScalaire(None, "J", Validite(
            False, drapeaux_union, ("moins de deux points : rien a integrer",)))
    if np.any(np.diff(tt) <= 0.0):
        return ResultatScalaire(None, "J", Validite(
            False, drapeaux_union, ("base de temps non strictement croissante",)))

    invalides = np.flatnonzero(~np.isfinite(pp))
    if invalides.size:
        premier = int(invalides[0]) + i_debut
        return ResultatScalaire(None, "J", Validite(
            False, drapeaux_union,
            (f"{invalides.size} echantillon(s) invalides dans la fenetre, le "
             f"premier a l'indice {premier} (drapeaux "
             f"0x{int(puissance.drapeaux[premier]):04X}) — integration refusee "
             "(EF-613)",)))

    energie = _integrer_trapezes(pp, tt)
    # E = integrale de P dt. Les sensibilites de P varient avec la vitesse, donc
    # celles de E sont une moyenne ponderee par P — sauf pour la MASSE, dont la
    # sensibilite vaut +1 a tout instant et donc +1 sur l'integrale, exactement.
    # On reporte le budget de P en le disant : le poste dominant est exact, les
    # postes d'ajustement sont evalues au point de vitesse maximale et sont donc
    # majorants sur l'integrale (ils y pesent moins qu'a pleine vitesse).
    budget = None
    if puissance.budget is not None:
        budget = replace(
            puissance.budget, grandeur="energie",
            notes=puissance.budget.notes
            + ("E = integrale de P dt : la contribution de la masse (+1) est "
               "exacte sur l'integrale ; celles de l'ajustement sont reprises "
               "du point de vitesse maximale, ou elles sont les plus grandes",))
    return ResultatScalaire(energie, "J",
                            Validite(True, drapeaux_union,
                                     puissance.validite.raisons),
                            budget)


def vitesse_pointe_atteignable(puissance_meca_w: float,
                               aero: ParametresAero,
                               budget_puissance: BudgetIncertitude | None = None,
                               ) -> ResultatScalaire:
    """I05 / EF-612c — vitesse de pointe atteignable, en m/s.

        v_max = (P / (1/2 * rho * CdA))^(1/3)

    ⚠️ **COMMENT L'INCERTITUDE S'Y PROPAGE — CE N'EST PAS 1 POUR 1, ET CE N'EST
    MEME PAS 1 POUR 3.** Deux effets se superposent :

    1. la racine cubique DIVISE PAR 3 toute incertitude relative :
       d ln v / d ln X = (1/3) * d ln(P/(rho*CdA)) / d ln X. C'est le meme
       mecanisme qui fait que +10 % de puissance ne donnent que +3,2 % de
       vitesse ;
    2. mais AVANT la racine, la masse est PRESENTE DEUX FOIS, avec des signes
       opposes. P porte la masse a +1 (voir `_budget_force`) et CdA aussi, au
       denominateur donc a -1. Avec l'exposant 1/3 :
           d ln v / d ln m = (1/3)*(+1) + (-1/3)*(+1) = 0
       **LA MASSE S'ANNULE COMPLETEMENT.** La vitesse de pointe deduite d'une
       puissance mesuree sur le MEME run est insensible a l'erreur de pesee —
       et c'est physiquement evident une fois ecrit : v_max ne depend que du
       rapport puissance/trainee, et une masse fausse gonfle les deux du meme
       facteur. La densite s'annule de la meme facon.
       ⚠️ Cette annulation DISPARAIT des que `budget_puissance` est absent ou
       vient d'ailleurs (objectif de conception, banc moteur) : la masse revient
       alors par CdA seul, a -1/3. C'est pourquoi la provenance de P doit etre
       passee explicitement plutot que devinee.

    Consequence pratique, et elle est franche : chercher a peser la voiture pour
    mieux predire la vitesse de pointe DE CE RUN ne sert a rien. Peser la
    voiture sert a connaitre CdA, la force et la puissance. Le systeme doit
    distinguer les deux au lieu d'elargir tous les intervalles par prudence.

    ⚠️ **C'est une racine cubique, et c'est ce qui doit orienter les efforts.**
    +10 % de puissance ne donne que 1,1^(1/3) - 1 = **+3,2 %** de vitesse ;
    doubler la puissance ne donne que +26 %. A l'inverse, -10 % de CdA donne
    +3,6 % de vitesse pour un cout de zero watt. Sur ce vehicule, l'aero est le
    levier, pas le moteur — et la demultiplication n'est pas la limite (cf.
    materiel.md §2.2).

    Le modele NEGLIGE la resistance au roulement, conformement a EF-612c. Sur
    le profil A elle vaut ~0,8 % de la puissance a 350 km/h, donc v_max est
    surestimee d'environ 0,3 %. `vitesse_pointe_avec_roulement` donne la valeur
    exacte quand cette marge compte.

    Refuse une puissance negative ou nulle : elle ne correspond a aucun regime
    etabli.
    """
    if not math.isfinite(puissance_meca_w) or puissance_meca_w <= 0.0:
        return ResultatScalaire(None, "m/s", Validite(
            False, 0, (f"puissance mecanique = {puissance_meca_w} W : une "
                       "vitesse de pointe n'a de sens que pour P > 0",)))

    denominateur = 0.5 * aero.rho_kg_m3 * aero.cda_m2
    v_max = (puissance_meca_w / denominateur) ** (1.0 / 3.0)

    tiers = 1.0 / 3.0
    contribs = _echelle_budget(budget_puissance, tiers)
    contribs += _echelle_budget(aero.budget_cda, -tiers)
    contribs.append(Contribution(SOURCE_DENSITE, -tiers,
                                 aero.incertitude_relative_rho, float("inf"),
                                 "densite explicite du denominateur"))
    notes: list[str] = []
    if budget_puissance is None:
        notes.append(
            "puissance fournie SANS budget : traitee comme une entree exacte. "
            "La masse ne s'annule donc pas — elle subsiste par CdA, a -1/3")
    if aero.budget_cda is None:
        notes.append("CdA fourni sans budget : son incertitude n'est pas "
                     "propagee dans la vitesse de pointe")
    correlation = (aero.budget_cda.correlation_a0_b
                   if aero.budget_cda is not None else None)
    if correlation is None and budget_puissance is not None:
        correlation = budget_puissance.correlation_a0_b
    budget = _fusionner_budget("vitesse de pointe", contribs,
                               correlation_a0_b=correlation,
                               notes=tuple(notes))

    return ResultatScalaire(v_max, "m/s", Validite(
        True, 0, ("resistance au roulement negligee (modele EF-612c)",)),
        budget)


def vitesse_pointe_avec_roulement(puissance_meca_w: float,
                                  vehicule: ParametresVehicule,
                                  aero: ParametresAero,
                                  pente_rad: float = 0.0,
                                  budget_puissance: BudgetIncertitude | None = None,
                                  ) -> ResultatScalaire:
    """Raffinement de I05 : vitesse de pointe en tenant compte du roulement.

    Resout exactement l'equilibre en regime etabli

        P = (1/2*rho*CdA) * v^3 + (C_rr*m*g*cos(p) + m*g*sin(p)) * v

    par la formule de Cardan. Les coefficients etant positifs, la cubique a une
    racine reelle unique : pas de choix de branche, donc pas d'ambiguite
    silencieuse possible.

    Publiee EN PLUS de `vitesse_pointe_atteignable`, jamais a sa place : la
    grandeur exigee par EF-612c reste celle de la formule du CDC.
    """
    if not math.isfinite(puissance_meca_w) or puissance_meca_w <= 0.0:
        return ResultatScalaire(None, "m/s", Validite(
            False, 0, (f"puissance mecanique = {puissance_meca_w} W : hors "
                       "domaine",)))

    coef_a = 0.5 * aero.rho_kg_m3 * aero.cda_m2                       # v^3
    coef_b = (aero.crr_apparent * vehicule.masse_kg * G_NORMALE_MS2
              * math.cos(pente_rad)
              + vehicule.masse_kg * G_NORMALE_MS2 * math.sin(pente_rad))  # v
    if coef_b < 0.0:
        # Descente assez raide pour que la gravite fasse plus que compenser le
        # roulement : le regime etabli n'est plus borne par la seule trainee et
        # la racine unique n'est plus garantie. On refuse plutot que de rendre
        # une des trois racines au hasard.
        return ResultatScalaire(None, "m/s", Validite(
            False, 0, ("pente descendante dominant le roulement : equilibre "
                       "non unique, refus de trancher",)))

    # v^3 + p*v + q = 0 avec p = b/a, q = -P/a. Discriminant > 0 => une racine
    # reelle : v = cbrt(-q/2 + sqrt(D)) + cbrt(-q/2 - sqrt(D)).
    p = coef_b / coef_a
    demi_q = puissance_meca_w / (2.0 * coef_a)          # = -q/2
    discriminant = demi_q * demi_q + (p / 3.0) ** 3
    racine = math.sqrt(discriminant)
    u = demi_q + racine
    w = demi_q - racine
    v_max = math.copysign(abs(u) ** (1.0 / 3.0), u) + math.copysign(
        abs(w) ** (1.0 / 3.0), w)

    # Propagation par DERIVATION IMPLICITE de P = A*v3 + B*v — il n'y a pas de
    # formule explicite en produit de puissances, donc pas d'exposants a lire.
    # En differentiant a P, A, B variables :
    #     dP = (3*A*v2 + B) dv + v3 dA + v dB
    # d'ou, en logarithmes et avec D = 3*A*v2 + B :
    #     d ln v / d ln X = [ P*s_P - A*v3*s_A - B*v*s_B ] / (v*D)
    # ⚠️ La masse s'y annule EXACTEMENT comme dans la formule EF-612c, et la
    # demonstration ne suppose rien : avec s_P = s_A = s_B = 1 (tout est
    # proportionnel a m), la parenthese vaut P - A*v3 - B*v = 0 par definition
    # meme de l'equilibre. Ce n'est donc pas une coincidence de la formule
    # simplifiee : c'est structurel.
    grand_d = 3.0 * coef_a * v_max * v_max + coef_b
    budget = None
    if grand_d > 0.0 and v_max > 0.0:
        k_p = puissance_meca_w / (v_max * grand_d)
        k_a = -coef_a * v_max * v_max / grand_d
        k_b = -coef_b / grand_d
        # Part de C_rr dans B = m*g*(C_rr*cos + sin) : le terme de pente ne
        # depend pas de C_rr.
        denom_b = aero.crr_apparent * math.cos(pente_rad) + math.sin(pente_rad)
        w_crr = ((aero.crr_apparent * math.cos(pente_rad)) / denom_b
                 if denom_b != 0.0 else 0.0)
        contribs = _echelle_budget(budget_puissance, k_p)
        contribs += _echelle_budget(aero.budget_cda, k_a)
        contribs.append(Contribution(SOURCE_DENSITE, k_a,
                                     aero.incertitude_relative_rho,
                                     float("inf"),
                                     "densite explicite du terme aerodynamique"))
        contribs.append(Contribution(SOURCE_MASSE, k_b,
                                     vehicule.incertitude_relative_masse,
                                     float("inf"),
                                     "masse explicite du terme de roulement et "
                                     "de pente"))
        contribs += _echelle_budget(aero.budget_crr, k_b * w_crr)
        notes: tuple[str, ...] = ()
        if budget_puissance is None:
            notes += ("puissance fournie SANS budget : traitee comme exacte, "
                      "la masse ne s'annule donc pas",)
        correlation = (aero.budget_cda.correlation_a0_b
                       if aero.budget_cda is not None else None)
        budget = _fusionner_budget("vitesse de pointe (roulement compris)",
                                   contribs, correlation_a0_b=correlation,
                                   notes=notes)

    return ResultatScalaire(v_max, "m/s", Validite(True, 0), budget)


# ===========================================================================
#  Auto-verification
# ===========================================================================

def _auto_verification() -> None:
    """Verifications executables de la chaine complete.

    Le coast-down de synthese est engendre par la solution ANALYTIQUE de
    dv/dt = -(a0 + b*v2), pas par une integration numerique : sinon on
    verifierait l'integrateur contre lui-meme.
    """
    # --- D10 : atmosphere standard ISA au niveau de la mer -----------------
    isa = densite_air(101325.0, 15.0, 0.0)
    assert isa.validite.valide, isa.validite
    assert abs(isa.rho_kg_m3 - 1.2250) < 1e-3, isa.rho_kg_m3

    # L'air humide est MOINS dense que l'air sec — contre-intuitif, et c'est
    # tout l'interet de la correction d'humidite.
    sec = densite_air(101325.0, 30.0, 0.0).rho_kg_m3
    humide = densite_air(101325.0, 30.0, 1.0).rho_kg_m3
    assert humide < sec, (humide, sec)
    assert 0.015 < (sec - humide) / sec < 0.025, (sec - humide) / sec

    # Refus explicite hors bornes physiques, sans ecraser l'entree (ENF-301).
    refus = densite_air(5_000.0, 15.0, 0.5)
    assert refus.rho_kg_m3 is None and not refus.validite.valide
    assert refus.pression_pa == 5_000.0, "l'entree brute doit etre conservee"
    assert any("hors bornes" in r for r in refus.validite.raisons)

    # Un drapeau d'ecretage suffit a refuser la densite (EF-613).
    assert densite_air(101325.0, 15.0, 0.5, drapeaux=Q_ECRETE).rho_kg_m3 is None

    # --- Refus de la masse nulle (valeur A_MESURER) ------------------------
    try:
        ParametresVehicule(masse_kg=0.0)
        raise AssertionError("masse nulle acceptee : refus manquant")
    except MasseNonRenseignee:
        pass
    try:
        ParametresVehicule.depuis_entete({"masse_g": 0})
        raise AssertionError("masse nulle acceptee depuis l'en-tete")
    except MasseNonRenseignee:
        pass
    vehicule = ParametresVehicule.depuis_entete({"masse_g": 4000})
    assert vehicule.masse_kg == 4.0

    # --- I01 : identification sur un coast-down de synthese ----------------
    masse = 4.0
    rho = 1.20
    cda_vrai = 0.020                       # m2, ordre de grandeur d'une 1/7
    crr_vrai = 0.020
    b_vrai = rho * cda_vrai / (2.0 * masse)          # 0,003 1/m
    a0_vrai = crr_vrai * G_NORMALE_MS2               # 0,1961 m/s2
    v0 = 95.0                                        # coupure des gaz

    # v(t) = sqrt(a0/b) * tan(atan(v0*sqrt(b/a0)) - sqrt(a0*b)*t)
    k = math.sqrt(b_vrai / a0_vrai)
    omega = math.sqrt(a0_vrai * b_vrai)
    phase0 = math.atan(v0 * k)
    t_fin = (phase0 - math.atan(20.0 * k)) / omega    # jusqu'a 20 m/s

    cadence_hz = 10.0                                 # GNSS, EF-101
    t_s = np.arange(0.0, t_fin, 1.0 / cadence_hz)
    v_exact = np.tan(phase0 - omega * t_s) / k
    alea = np.random.default_rng(20260804)
    # Bruit Doppler u-blox typique : ~3 cm/s d'ecart-type.
    v_ms = v_exact + alea.normal(0.0, 0.03, t_s.size)

    vehicule = ParametresVehicule(masse_kg=masse)
    ident = identifier_meilleur_segment(t_s, v_ms, vehicule, rho)
    assert ident.retenu, ident.raisons
    assert abs(ident.cda_m2 - cda_vrai) / cda_vrai < 0.05, ident.cda_m2
    assert abs(ident.crr_apparent - crr_vrai) < 5e-3, ident.crr_apparent
    assert ident.cda_ic95[0] < cda_vrai < ident.cda_ic95[1], ident.cda_ic95
    assert ident.crr_ic95[0] < crr_vrai < ident.crr_ic95[1], ident.crr_ic95
    assert not ident.mal_conditionne, ident.incertitude_relative_cda
    # C_rr est apparent tant que la trainee de transmission n'est pas mesuree.
    assert any("APPARENT" in r for r in ident.raisons)

    # Biais pur de l'estimateur, mesure sans bruit : c'est le seul defaut que
    # l'intervalle de confiance ne peut pas revéler.
    sans_bruit = identifier_meilleur_segment(t_s, v_exact, vehicule, rho)
    assert abs(sans_bruit.cda_m2 / cda_vrai - 1.0) < 0.005, sans_bruit.cda_m2
    assert abs(sans_bruit.a0_ms2 / a0_vrai - 1.0) < 0.01, sans_bruit.a0_ms2

    # Les intervalles de confiance doivent COUVRIR : un intervalle trop etroit
    # est pire que pas d'intervalle du tout. 40 tirages, couverture nominale
    # 95 % ; le seuil a 0,80 laisse la marge d'echantillonnage (ecart-type de
    # la couverture sur 40 tirages : 3,4 points).
    couverts = 0
    for graine in range(40):
        bruit = np.random.default_rng(graine).normal(0.0, 0.03, t_s.size)
        essai = identifier_meilleur_segment(t_s, v_exact + bruit, vehicule, rho)
        assert essai.retenu, essai.raisons
        if essai.cda_ic95[0] < cda_vrai < essai.cda_ic95[1]:
            couverts += 1
    assert couverts >= 32, f"couverture de l'IC sur CdA : {couverts}/40"

    # --- INCERTITUDE DE MASSE : ce que la chaine doit dire, et ne disait pas --
    # `masse_g` de config/vehicule-A.cfg est une ESTIMATION a +/- 12 %, pas une
    # pesee. Les commentaires du .cfg qui le disaient sont retires par
    # l'analyseur de configuration ; c'est la trame AIRC_T_INCERT qui porte
    # l'information jusqu'ici.
    u_masse = incertitude_type_depuis_pmille(120)
    assert abs(u_masse - 0.12 / _Z_95) < 1e-12, u_masse
    veh_estime = ParametresVehicule.depuis_entete(
        {"masse_g": 4000}, incert={"masse_g_pmille": 120})
    assert abs(veh_estime.incertitude_relative_masse - u_masse) < 1e-12
    # 0 pour mille dit « MESUREE ». Ce n'est pas la meme chose que l'absence de
    # trame, qui ne dit rien du tout — les deux ne doivent pas se confondre.
    assert ParametresVehicule.depuis_entete(
        {"masse_g": 4000}, incert={"masse_g_pmille": 0}
    ).incertitude_relative_masse == 0.0
    assert ParametresVehicule.depuis_entete(
        {"masse_g": 4000}).incertitude_relative_masse == 0.0
    # Une saisie en % au lieu de pour mille est refusee, jamais appliquee.
    try:
        incertitude_type_depuis_pmille(1200)
        raise AssertionError("incertitude > 100 % acceptee")
    except ValueError:
        pass

    ident_estime = identifier_meilleur_segment(
        t_s, v_ms, ParametresVehicule(masse_kg=masse,
                                      incertitude_relative_masse=u_masse), rho)
    assert ident_estime.retenu, ident_estime.raisons

    # 1. LE POINT DE VUE PHYSIQUE : CdA est proportionnel a la masse, C_rr non.
    #    ⚠️ Verifie plutot que suppose — c'est le resultat le plus contre-intuitif
    #    du lot, et celui dont depend tout le reste.
    lourd = identifier_meilleur_segment(
        t_s, v_ms, ParametresVehicule(masse_kg=masse * 1.12), rho)
    assert abs(lourd.cda_m2 / ident.cda_m2 - 1.12) < 1e-12, (
        "CdA n'est pas proportionnel a la masse : "
        f"{lourd.cda_m2 / ident.cda_m2}")
    assert lourd.crr_apparent == ident.crr_apparent, (
        "C_rr a bouge avec la masse : il ne le doit pas (C_rr = a0/g)")
    assert lourd.crr_ic95 == ident.crr_ic95, (
        "l'intervalle de C_rr a bouge avec la masse : il ne le doit pas")

    # 2. L'INTERVALLE S'ELARGIT EN CONSEQUENCE, ET DE LA BONNE QUANTITE.
    #    Composition en quadrature de deux sources INDEPENDANTES : le bruit
    #    Doppler de l'ajustement et l'erreur de pesee au stand n'ont aucun lien.
    demi_ajustement = ident.incertitude_relative_cda
    demi_total = ident_estime.incertitude_relative_cda
    assert demi_total > 3.0 * demi_ajustement, (demi_ajustement, demi_total)
    attendu = math.hypot(0.12, _Z_95 * (demi_ajustement / _t_student_95(ident.ddl)))
    assert abs(demi_total - attendu) / attendu < 0.02, (demi_total, attendu)
    # Le facteur d'elargissement glisse de Student vers la loi normale quand la
    # masse (type B) prend le dessus — Welch-Satterthwaite, pas un reglage.
    assert abs(ident.budget_cda.facteur_elargissement
               - _t_student_95(ident.ddl)) < 1e-9
    assert abs(ident_estime.budget_cda.facteur_elargissement - _Z_95) < 0.01

    # 3. LA DECOMPOSITION DIT OU PORTER L'EFFORT. C'est elle qui distingue
    #    « imprecis » de « imprecis POUR UNE RAISON SUR LAQUELLE ON PEUT AGIR ».
    parts = ident_estime.budget_cda.parts
    assert ident_estime.budget_cda.dominante == SOURCE_MASSE, parts
    assert parts[SOURCE_MASSE] > 0.90, parts
    assert parts[GROUPE_AJUSTEMENT] < 0.10, parts
    assert "PESER" in ident_estime.budget_cda.action_utile
    assert any("DOMINEE par la masse" in r for r in ident_estime.raisons)
    # ... et l'ajustement, lui, reste declare BIEN conditionne : la masse ne
    # doit pas contaminer un diagnostic qui parle de la roue libre.
    assert not ident_estime.mal_conditionne, (
        "la masse declaree a fait passer l'ajustement pour mal conditionne : "
        "l'operateur irait refaire des roues libres pour rien")
    # C_rr, lui, ne porte AUCUNE contribution de masse.
    assert SOURCE_MASSE not in ident_estime.budget_crr.parts
    assert ident_estime.incertitude_relative_crr == ident.incertitude_relative_crr

    # 4. NON-REGRESSION : masse pesee (0 pour mille) => l'intervalle d'avant.
    assert ident.cda_ic95 is not None
    assert abs(ident.incertitude_relative_cda
               - _t_student_95(ident.ddl)
               * ident.budget_cda._par_source(SOURCE_AJUSTEMENT_B).u_relative_source
               ) < 1e-12

    # 5. FORCE ET PUISSANCE : sensibilite +1 A LA MASSE, exactement.
    #    ⚠️ Le calcul naif « la masse entre par m*a » donnerait ~0 ici (regime
    #    etabli, a = 0). La bonne reponse est 1 : CdA et C_rr portent deja la
    #    masse. Ce controle est la pour que ce piege ne puisse pas revenir.
    aero_estime = ParametresAero.depuis_identification(ident_estime)
    veh_estime2 = ParametresVehicule(masse_kg=masse,
                                     incertitude_relative_masse=u_masse)
    # Regime etabli a 350 km/h : a = 0, donc le terme inertiel m*a est NUL.
    # C'est exactement le cas ou le calcul naif « la masse entre par m*a » se
    # trompe le plus : il annoncerait une contribution nulle de la masse.
    v_mc = np.full(5, 97.2)
    a_mc = np.zeros(5)
    t_mc = np.arange(5) * 0.1
    f_est = force_traction(veh_estime2, aero_estime, v_mc, a_mc)
    sens_masse = f_est.budget._par_source(SOURCE_MASSE).sensibilite
    assert abs(sens_masse - 1.0) < 1e-9, (
        f"sensibilite de la force a la masse = {sens_masse}, attendu 1 : le "
        "terme aerodynamique et le roulement portent AUSSI la masse par CdA")
    # ... et le controle numerique, qui ne suppose rien du raisonnement :
    # multiplier la masse par 1,12 multiplie la force par 1,12.
    ident_lourd = identifier_meilleur_segment(
        t_s, v_ms, ParametresVehicule(masse_kg=masse * 1.12), rho)
    f_lourd = force_traction(ParametresVehicule(masse_kg=masse * 1.12),
                             ParametresAero.depuis_identification(ident_lourd),
                             v_mc, a_mc)
    assert abs(f_lourd.valeurs[0] / f_est.valeurs[0] - 1.12) < 1e-9, (
        f_lourd.valeurs[0] / f_est.valeurs[0])
    # La densite, elle, s'ANNULE : elle entre par le terme aero (+1) et sort par
    # CdA (-1), puisque CdA a ete identifie avec cette densite-la.
    assert abs(f_est.budget._par_source(SOURCE_DENSITE).sensibilite) < 1e-12, (
        "la densite ne s'annule pas dans la force : elle serait comptee deux "
        "fois")
    p_est = puissance_mecanique(f_est, v_mc)
    assert abs(p_est.budget.demi_largeur_relative_95
               - f_est.budget.demi_largeur_relative_95) < 1e-12
    e_est = energie_run(t_mc, p_est)
    assert e_est.budget is not None
    assert abs(e_est.budget.demi_largeur_relative_95
               - p_est.budget.demi_largeur_relative_95) < 1e-12
    assert p_est.budget.dominante == SOURCE_MASSE, p_est.budget.parts

    # 6. VITESSE DE POINTE : la racine cubique, ET l'annulation de la masse.
    #    ⚠️ Ce n'est PAS 1 pour 1, et ce n'est pas non plus 1 pour 3 :
    #    quand P vient du meme run, la masse s'annule COMPLETEMENT (+1/3 par la
    #    puissance, -1/3 par CdA). Quand P vient d'ailleurs, elle revient a 1/3.
    p_ref = float(p_est.valeurs[0])
    vp_meme_run = vitesse_pointe_atteignable(p_ref, aero_estime, p_est.budget)
    sens_m = vp_meme_run.budget._par_source(SOURCE_MASSE).sensibilite
    assert abs(sens_m) < 1e-12, (
        f"la masse ne s'annule pas dans la vitesse de pointe (sens {sens_m}) : "
        "elle entre a +1/3 par P et a -1/3 par CdA")
    assert SOURCE_MASSE not in vp_meme_run.budget.parts
    # Preuve numerique independante du raisonnement : une masse fausse de 12 %
    # ne deplace pas la vitesse de pointe deduite du meme run.
    aero_lourd = ParametresAero.depuis_identification(ident_lourd)
    p_lourd = float(puissance_mecanique(f_lourd, v_mc).valeurs[0])
    vp_lourd = vitesse_pointe_atteignable(p_lourd, aero_lourd)
    assert abs(vp_lourd.valeur / vp_meme_run.valeur - 1.0) < 1e-9, (
        vp_lourd.valeur, vp_meme_run.valeur)
    # Puissance d'origine EXTERIEURE (objectif, banc) : la masse revient, a 1/3.
    vp_externe = vitesse_pointe_atteignable(p_ref, aero_estime)
    sens_ext = vp_externe.budget._par_source(SOURCE_MASSE).sensibilite
    assert abs(sens_ext + 1.0 / 3.0) < 1e-12, sens_ext
    assert abs(vp_externe.budget.demi_largeur_relative_95
               - ident_estime.incertitude_relative_cda / 3.0) < 1e-3, (
        vp_externe.budget.demi_largeur_relative_95,
        ident_estime.incertitude_relative_cda / 3.0)
    assert any("SANS budget" in n for n in vp_externe.budget.notes)
    # La cubique exacte : toutes les sources se compensent quand la puissance
    # est celle du meme regime etabli — v_max y redonne la vitesse de depart,
    # quels que soient les coefficients. Le budget doit l'ANNONCER au lieu de
    # classer du bruit de calcul.
    vpr = vitesse_pointe_avec_roulement(p_ref, veh_estime2, aero_estime, 0.0,
                                        p_est.budget)
    assert vpr.budget.compensation_exacte, vpr.budget.texte()
    assert vpr.budget.dominante is None
    assert "COMPENSENT" in vpr.budget.texte()

    # 7. ENF-306 : deux incertitudes differentes pour la MEME masse ne sont pas
    #    arbitrees en silence — c'est le signe que deux configurations ont ete
    #    melangees.
    try:
        force_traction(ParametresVehicule(masse_kg=masse,
                                          incertitude_relative_masse=0.03),
                       aero_estime, v_mc, a_mc)
        raise AssertionError("deux incertitudes de masse melangees en silence")
    except ValueError as erreur:
        assert "deux incertitudes" in str(erreur), erreur

    # 8. COUVERTURE REELLE — le seul controle qui puisse dire si l'intervalle
    #    est HONNETE. On tire la masse VRAIE dans l'incertitude declaree, on
    #    identifie avec la masse DECLAREE, et on compte. Sans propagation,
    #    l'intervalle a 95 % ne couvre qu'une fois sur trois ; c'est la mesure
    #    de ce que valait le chiffre publie. Campagne complete (400 tirages,
    #    deux lois) dans `pc/analyse/_diag_masse.py` : 34 % avant, 96 % apres.
    couv_avant = couv_apres = 0
    n_essais = 40
    for graine in range(n_essais):
        alea_mc = np.random.default_rng(10_000 + graine)
        facteur = 1.0 + alea_mc.normal(0.0, u_masse)
        # La verite : le vehicule pese `masse*facteur`, donc b_vrai change.
        b_reel = rho * cda_vrai / (2.0 * masse * facteur)
        k_r = math.sqrt(b_reel / a0_vrai)
        om_r = math.sqrt(a0_vrai * b_reel)
        ph0_r = math.atan(v0 * k_r)
        t_r = np.arange(0.0, (ph0_r - math.atan(20.0 * k_r)) / om_r,
                        1.0 / cadence_hz)
        v_r = (np.tan(ph0_r - om_r * t_r) / k_r
               + alea_mc.normal(0.0, 0.03, t_r.size))
        # ... et on identifie avec la masse DECLAREE, comme au stand.
        essai = identifier_meilleur_segment(
            t_r, v_r, ParametresVehicule(masse_kg=masse,
                                         incertitude_relative_masse=u_masse),
            rho)
        assert essai.retenu, essai.raisons
        demi_avant = (_t_student_95(essai.ddl)
                      * essai.budget_cda._par_source(
                          SOURCE_AJUSTEMENT_B).u_relative_source
                      * essai.cda_m2)
        if abs(essai.cda_m2 - cda_vrai) <= demi_avant:
            couv_avant += 1
        if essai.cda_ic95[0] <= cda_vrai <= essai.cda_ic95[1]:
            couv_apres += 1
    assert couv_avant <= 24, (
        f"l'intervalle SANS la masse couvre {couv_avant}/{n_essais} : le "
        "montage de ce controle ne reproduit pas le defaut qu'il doit mesurer")
    assert couv_apres >= 33, (
        f"couverture reelle de l'IC95 de CdA : {couv_apres}/{n_essais} — "
        "l'intervalle est TROP ETROIT malgre la propagation")
    assert couv_apres <= n_essais, couv_apres

    # --- I01 : la CORRELATION a0/b est publiee et bien du signe attendu ----
    # Sur un coast-down, un b sous-estime se paie par un a0 surestime : les deux
    # parametres se compensent, la correlation est fortement NEGATIVE. C'est le
    # mecanisme meme qui rend C_rr fragile ; il doit etre lisible dans la
    # sortie, pas seulement dans un commentaire.
    assert ident.correlation_a0_b is not None
    assert ident.correlation_a0_b < -0.5, ident.correlation_a0_b
    # Et l'intervalle de C_rr en tient DEJA compte. Demonstration :
    #   Var(a0) = sigma2 * somme(x2) / (n * somme((x-moy_x)2))
    #           = (sigma2/n) * (1 + (moy_x/ecart_type_x)2)
    # Le second facteur est le PRIX DE LA CORRELATION : il vaut 1 seulement si
    # moy_x = 0. Or x = v2 > 0 sur un coast-down, donc moy_x > 0 strictement :
    # l'intervalle publie est TOUJOURS strictement plus large que l'intervalle
    # naif sigma/sqrt(n) qui supposerait b connu. Et il croit quand la plage de
    # vitesse se resserre, puisque moy_x/ecart_type_x croit — c'est exactement
    # pourquoi C_rr se degrade sur une roue libre qui ne descend pas.
    # Ce controle compare donc DEUX segments et exige la monotonie, plutot que
    # de fixer un seuil arbitraire. Valeurs mesurees : 1,54 sur 95 -> 20 m/s et
    # 3,63 sur 95 -> 30 m/s.
    def _inflation(res: ResultatIdentification) -> float:
        """Rapport IC publie / IC naif qui ignorerait la correlation a0-b."""
        sigma = res.residu_rms_ms2 * math.sqrt(
            res.n_fenetres / max(res.ddl, 1))
        naif = (_t_student_95(res.ddl) * sigma
                / math.sqrt(res.n_fenetres) / G_NORMALE_MS2)
        return ((res.crr_ic95[1] - res.crr_ic95[0]) / 2.0) / naif

    _infl_large = _inflation(ident)
    assert _infl_large > 1.0, (
        f"l'IC de C_rr n'est pas plus large (x{_infl_large:.2f}) que l'IC naif "
        "qui ignore la correlation a0-b : elle a ete perdue en route")

    # --- I01 : C_rr n'est PAS observable a haute vitesse, et la chaine le dit
    # Physique : a 95 m/s avec ce vehicule, b*v2 = 27,1 m/s2 contre a0 = 0,196
    # m/s2, soit un facteur 138. Un coast-down qui ne descend pas en vitesse ne
    # contient tout simplement pas l'information qui separe le roulement de la
    # trainee. La chaine doit alors publier C_rr AVEC SA RESERVE, jamais comme
    # une mesure. Reference mesuree sur cette trajectoire de synthese :
    #   95 -> 45 m/s : C_rr a +/- 157 %   ·  95 -> 30 m/s : +/- 55 %
    #   95 -> 20 m/s : C_rr a +/-  26 %   ·  profil A complet (jusqu'a 5 m/s) :
    #   +/- 16 %, et la reserve ne se declenche pas.
    t_haut = np.arange(0.0, (phase0 - math.atan(30.0 * k)) / omega,
                       1.0 / cadence_hz)
    v_haut = (np.tan(phase0 - omega * t_haut) / k
              + np.random.default_rng(7).normal(0.0, 0.03, t_haut.size))
    seg_haut = detecter_segments_roue_libre(t_haut, v_haut)
    ident_haut = identifier_cda_crr(t_haut, v_haut, seg_haut[0], vehicule, rho)
    assert ident_haut.retenu, ident_haut.raisons
    # CdA, lui, reste parfaitement determine : c'est bien C_rr le probleme, pas
    # l'ajustement dans son ensemble.
    assert ident_haut.incertitude_relative_cda < 0.05, \
        ident_haut.incertitude_relative_cda
    assert ident_haut.incertitude_relative_crr > 0.30, \
        ident_haut.incertitude_relative_crr
    assert ident_haut.crr_peu_identifiable, "C_rr publie sans reserve alors " \
        "qu'il est a +/- 55 % : un chiffre credible et faux"
    assert any("peu identifiable" in r for r in ident_haut.raisons), \
        ident_haut.raisons
    # Sur un segment qui DESCEND VRAIMENT BAS, au contraire, aucune reserve : le
    # controle discrimine, il ne rale pas systematiquement. Il faut pour cela un
    # coast-down qui va chercher la ou C_rr pese : la meme trajectoire poussee
    # jusqu'a 10 m/s fait tomber l'incertitude de +/- 66 % a +/- 16 %, et
    # jusqu'a 6 m/s a +/- 11 %. C'est la mesure directe du fait que C_rr n'est
    # observable qu'a basse vitesse — et la seule facon honnete de le publier
    # comme une mesure plutot que comme une extrapolation.
    t_bas = np.arange(0.0, (phase0 - math.atan(10.0 * k)) / omega,
                      1.0 / cadence_hz)
    v_bas = (np.tan(phase0 - omega * t_bas) / k
             + np.random.default_rng(20260804).normal(0.0, 0.03, t_bas.size))
    ident_bas = identifier_meilleur_segment(t_bas, v_bas, vehicule, rho)
    assert ident_bas.retenu, ident_bas.raisons
    assert abs(ident_bas.crr_apparent - crr_vrai) < 5e-3, ident_bas.crr_apparent
    assert not ident_bas.crr_peu_identifiable, \
        ident_bas.incertitude_relative_crr
    assert ident_bas.incertitude_relative_crr < ident.incertitude_relative_crr
    # La correlation se resserre quand la plage de vitesse se resserre, et le
    # prix paye sur l'intervalle de C_rr croit avec elle. Monotonie exigee : pas
    # de seuil a regler, c'est la structure de l'ajustement qui l'impose.
    assert ident_haut.correlation_a0_b < ident.correlation_a0_b, (
        ident_haut.correlation_a0_b, ident.correlation_a0_b)
    assert _inflation(ident_haut) > _infl_large > 1.0, (
        _inflation(ident_haut), _infl_large)

    # --- I01 : la duree de fenetre s'adapte a un segment court --------------
    # Var(a0) decroit en 1/T, donc les fenetres sont longues (1 s) ; mais il
    # faut au moins `fenetres_min` fenetres pour un intervalle de confiance. Sur
    # un segment court, la duree effective doit se reduire au lieu de faire
    # echouer l'identification.
    t_court = np.arange(0.0, 4.0 + 1e-9, 1.0 / cadence_hz)
    v_court = np.tan(phase0 - omega * t_court) / k
    seg_court = detecter_segments_roue_libre(t_court, v_court)
    ident_court = identifier_cda_crr(t_court, v_court, seg_court[0], vehicule,
                                     rho)
    assert ident_court.retenu, ident_court.raisons
    assert ident_court.n_fenetres >= ReglagesRoueLibre().fenetres_min, \
        f"{ident_court.n_fenetres} fenetres sur un segment de 4 s"

    # --- I01 : une plage etroite DOIT etre refusee, pas ajustee -------------
    masque_etroit = v_ms < 24.0                       # 24 -> 20 m/s seulement
    etroit = identifier_meilleur_segment(t_s[masque_etroit], v_ms[masque_etroit],
                                         vehicule, rho)
    assert not etroit.retenu, "un ajustement sur plage etroite a ete accepte"
    assert any("etroite" in r or "fenetres" in r for r in etroit.raisons), \
        etroit.raisons

    # --- I01 : un echantillon ecrete disqualifie le segment (EF-613) -------
    qual = np.zeros(t_s.size, dtype=np.uint16)
    qual[t_s.size // 2] = Q_ECRETE
    segments = detecter_segments_roue_libre(t_s, v_ms)
    pollue = identifier_cda_crr(t_s, v_ms, segments[0], vehicule, rho,
                                drapeaux=qual)
    assert not pollue.retenu and any("EF-613" in r for r in pollue.raisons)

    # --- I02 / I03 / I05 : coherence en regime etabli ----------------------
    aero = ParametresAero.depuis_identification(ident)
    v_palier = 97.2                                   # 350 km/h
    v_serie = np.full(5, v_palier)
    a_serie = np.zeros(5)                             # regime etabli
    force = force_traction(vehicule, aero, v_serie, a_serie)
    assert force.validite.valide and force.taux_valide == 1.0
    attendu = (0.5 * rho * cda_vrai * v_palier ** 2
               + crr_vrai * masse * G_NORMALE_MS2)
    assert abs(force.valeurs[0] - attendu) / attendu < 0.05, force.valeurs[0]

    puissance = puissance_mecanique(force, v_serie)
    assert puissance.unite.startswith("W (mecanique)")   # EF-620
    assert abs(puissance.valeurs[0] - force.valeurs[0] * v_palier) < 1e-6

    # La cubique exacte doit redonner la vitesse de palier de depart.
    p_palier = float(puissance.valeurs[0])
    exacte = vitesse_pointe_avec_roulement(p_palier, vehicule, aero)
    assert abs(exacte.valeur - v_palier) / v_palier < 0.01, exacte.valeur
    # La formule EF-612c, qui neglige le roulement, surestime legerement.
    ef612c = vitesse_pointe_atteignable(p_palier, aero)
    assert ef612c.valeur > exacte.valeur
    assert (ef612c.valeur - exacte.valeur) / exacte.valeur < 0.01

    # La racine cubique : +10 % de puissance => +3,2 % de vitesse seulement.
    plus10 = vitesse_pointe_atteignable(1.1 * p_palier, aero).valeur
    assert abs(plus10 / ef612c.valeur - 1.0323) < 1e-3, plus10 / ef612c.valeur

    # --- I04 : integration refusee des qu'un echantillon manque ------------
    t_energie = np.arange(5) * 0.1
    energie_ok = energie_run(t_energie, puissance)
    assert energie_ok.valeur is not None
    assert abs(energie_ok.valeur - p_palier * 0.4) / (p_palier * 0.4) < 1e-9

    qual_pollue = np.zeros(5, dtype=np.uint16)
    qual_pollue[2] = Q_ECRETE
    force_pollue = force_traction(vehicule, aero, v_serie, a_serie,
                                  drapeaux=qual_pollue)
    assert not np.isfinite(force_pollue.valeurs[2])
    energie_ko = energie_run(t_energie,
                             puissance_mecanique(force_pollue, v_serie))
    assert energie_ko.valeur is None, "integration sur segment ecrete acceptee"
    assert any("EF-613" in r for r in energie_ko.validite.raisons)
    # Mais une fenetre propre choisie explicitement reste calculable.
    assert energie_run(t_energie, puissance_mecanique(force_pollue, v_serie),
                       0, 2).valeur is not None

    # --- EF-951 : la cloison experimentale est etanche ----------------------
    qual_exp = np.zeros(5, dtype=np.uint16)
    qual_exp[:] = Q_EXPERIMENTAL
    force_exp = force_traction(vehicule, aero, v_serie, a_serie,
                               drapeaux=qual_exp)
    assert not force_exp.validite.valide, \
        "une entree experimentale a traverse la cloison EF-951"

    # --- ENF-306 : un resultat non retenu ne se propage pas en silence -----
    try:
        ParametresAero.depuis_identification(etroit)
        raise AssertionError("un ajustement refuse a produit un jeu aero")
    except ValueError:
        pass


if __name__ == "__main__":
    _auto_verification()
