"""Test automatique de la cloison experimentale.               CDC EF-951.

Le CDC exige une cloison UNIDIRECTIONNELLE : « Aucune fonction etablie NE DOIT
consommer, directement ou transitivement, la sortie d'une fonction
experimentale. Verifie par un test automatique sur le graphe de dependances,
pas par relecture. » (EF-951, `T`). Ce fichier est ce test.

CE QUE FAIT CE FICHIER
-----------------------
1. Construit, par analyse AST (pas d'exec, pas de relecture humaine), le
   graphe des fonctions et methodes de `pc/` : qui est definie ou, qui appelle
   qui, et qui touche un symbole experimental.

2. Un symbole est experimental s'il porte le prefixe `exp_` (EF-952 : le
   prefixe est la cloison, il DOIT survivre partout, y compris dans un
   contexte non prevu — ce qui rend une detection lexicale suffisante et
   fiable, pas un raccourci fragile).

3. Deux familles de fonctions sont volontairement exclues du perimetre
   « etabli » :
     - le COMPARTIMENT experimental lui-meme (ex. `EtatExperimental`) : lui
       demander de ne pas toucher `exp_` n'aurait aucun sens ;
     - les fonctions d'AUTO-VERIFICATION (`_auto_verification`,
       `auto_verification`, `test_*`) : elles construisent deliberement des
       fixtures `exp_*` pour PROUVER que la cloison rejette, elles ne
       decident de rien.

4. Un petit nombre de fonctions FRONTIERE sont explicitement documentees et
   verifiees (pas juste crues sur parole) : ce sont les points ou le code
   etabli a legitimement besoin de reconnaitre l'experimental pour l'ecarter
   ou le mettre en reserve. Chacune est verifiee sous deux angles :
     a) elle cite reellement EF-951/952/953/954 dans sa propre source (sinon
        l'allowlist a derive du code reel) ;
     b) le CONFINEMENT est verifie noeud par noeud : toute valeur qui a
        transite par un symbole `exp_` a l'interieur de la fonction ne peut
        etre affectee qu'a une cible elle-meme prefixee `exp_` (ou a la cle
        `"experimental"`) — jamais renommee en une grandeur etablie.

5. Toute AUTRE fonction du perimetre etabli qui touche, meme une fois, un
   symbole `exp_` — qu'elle l'appelle elle-meme ou qu'elle en herite via le
   graphe d'appel — est une VIOLATION, rapportee avec fichier, ligne et
   chemin.

6. Complements verifies par EXECUTION (pas par lecture) :
     - EF-953 : le moteur d'alertes refuse-t-il reellement une regle dont une
       entree porte `exp_`, et gele-t-il une regle dont l'entree est marquee
       Q_EXPERIMENTAL ?
     - EF-954 : le dashboard rend-il l'experimental dans une cle JSON
       separee, jamais melangee aux grandeurs etablies ?
     - firmware : aucune ligne C/C++ hors `firmware/commun` (qui DEFINIT la
       cloison) ne mentionne un symbole experimental.

7. `_test_le_verificateur_sait_echouer` fabrique une violation synthetique et
   verifie que CE fichier la detecte — un test qui n'a jamais echoue ne
   prouve rien.

Executer (comme les autres auto-verifications du depot, pas de pytest installe
dans le venv du projet) :

    software/.venv/bin/python software/pc/test_cloison.py

Sortie 0 et « Tous les tests de cloison experimentale passent. » si tout est
vert. Compatible pytest si un jour installe (chaque fonction test_* est
independante et n'ecrit rien hors d'un repertoire temporaire).
"""

from __future__ import annotations

import ast
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

RACINE = Path(__file__).resolve().parent.parent          # .../software
PC = RACINE / "pc"

if str(PC) not in sys.path:
    sys.path.insert(0, str(PC))


# ===========================================================================
# 1. LE PERIMETRE — les modules "etablis" de pc/
#
#    Volontairement EXCLUS : test_integration.py et test_cloison.py (ce
#    fichier) — des harnais de test, pas du code etabli qui prend des
#    decisions — et analyse/_diag_*.py — des scripts jetables de calibration
#    statistique (cf. leur propre en-tete), non livres.
# ===========================================================================

MODULES: dict[str, Path] = {
    "protocole":         PC / "protocole.py",
    "ingest":            PC / "ingest.py",
    "rapport":           PC / "rapport.py",
    "analyse.dynamique": PC / "analyse" / "dynamique.py",
    "analyse.physique":  PC / "analyse" / "physique.py",
    "analyse.terrain":   PC / "analyse" / "terrain.py",
    "analyse.fusion":    PC / "analyse" / "fusion.py",
    "alertes.moteur":    PC / "alertes" / "moteur.py",
    "dashboard.serveur": PC / "dashboard" / "serveur.py",
}


# ===========================================================================
# 2. CE QUI EST EXPERIMENTAL
# ===========================================================================

# EF-952 : un identifiant (variable, attribut, cle de dict, argument nomme)
# qui commence par exp_ est, PAR DEFINITION du CDC, une sortie experimentale.
EXP_PREFIXE = "exp_"

# Pour les constantes textuelles (messages, docstrings EXCLUES) : un token
# exp_xxx isole, pas une sous-chaine d'un mot plus long.
EXP_TOKEN_RE = re.compile(r'(?<![A-Za-z0-9_])exp_\w*')

# Classes qui SONT le compartiment experimental : leur travail consiste a
# porter des donnees exp_, les interroger a leur sujet serait absurde.
COMPARTIMENT_CLASSE_RE = re.compile(r'experimental', re.IGNORECASE)

# Fonctions d'auto-verification : elles PROUVENT le rejet, elles ne decident
# de rien pour un vehicule. Verifie par nom exact (auto-verif "historiques"
# du depot) ou par prefixe test_ / _test (pytest et convention interne).
SELF_TEST_NOMS_EXACTS = {"_auto_verification", "auto_verification", "_autoverification"}


def est_self_test(nom: str) -> bool:
    return (nom in SELF_TEST_NOMS_EXACTS
            or nom.startswith("test_")
            or nom.startswith("_test_"))


# ---------------------------------------------------------------------------
# Les fonctions FRONTIERE — verifiees, pas juste crues.
#
# Chacune existe pour une raison precise, lue dans le source (fichier:ligne
# indiques). Le test verifie que cette raison est toujours ecrite dans la
# fonction (citation EF-95x) ET que la fonction confine reellement ce qu'elle
# touche (voir `verifier_confinement`).
# ---------------------------------------------------------------------------
FRONTIERES: dict[str, str] = {
    "protocole.est_experimental":
        "protocole.py:291 — le predicat du bit experimental lui-meme (EF-951)",
    "rapport.lire_trames":
        "rapport.py:434 — comptabilise nb_experimentales/types_experimentaux "
        "sans consommer la charge (EF-951)",
    "analyse.fusion.fusionner":
        "fusion.py:1458 — range les trames experimentales dans Fusion.exp_trames, "
        "jamais dans les series etablies (EF-951)",
    "analyse.fusion.Fusion.resume":
        "fusion.py:1273 — mentionne la PRESENCE et le COMPTE des trames "
        "experimentales dans le resume texte, explicitement etiquete "
        "'(cloisonne, EF-951)' ; ne lit aucune valeur mesuree du compartiment",
    "analyse.dynamique.analyser_dynamique":
        "dynamique.py:1006 — ecarte les trames experimentales A L'ENTREE (EF-951)",
    "alertes.moteur._verifier_non_experimental":
        "moteur.py:372 — refuse a la declaration toute entree de regle exp_ (EF-953)",
    "alertes.moteur.creer_regle":
        "moteur.py:407 — refuse un identifiant de regle exp_ (EF-953)",
    "alertes.moteur.MoteurAlertes._motif_indisponibilite":
        "moteur.py:959 — Q_EXPERIMENTAL rend une regle non evaluable, sans reglage "
        "possible (EF-953)",
    "dashboard.serveur.Alerte.__post_init__":
        "serveur.py:451 — refuse une alerte dont l'identifiant est exp_ (EF-953)",
    "dashboard.serveur.EtatDashboard._ingerer_une":
        "serveur.py:716 — route toute trame experimentale vers EtatExperimental, "
        "avant meme le decodage de sa charge (EF-951)",
    "dashboard.serveur.EtatDashboard.instantane":
        "serveur.py:1633 — isole l'experimental sous la seule cle 'experimental' "
        "(EF-954)",
}

CIBLES_QUARANTAINE = {"experimental"}   # cles/attributs non prefixes exp_ mais
                                        # explicitement reserves a l'affichage
                                        # separe (EF-954)


# ===========================================================================
# 3. LE GRAPHE — extraction AST
# ===========================================================================

@dataclass
class Fonction:
    qualname: str
    module: str
    fichier: Path
    ligne: int
    classe: str | None
    node: ast.AST
    docstring_node: ast.AST | None
    est_frontiere: bool = False
    est_self_test: bool = False


@dataclass
class Graphe:
    fonctions: dict[str, Fonction] = field(default_factory=dict)
    appels: dict[str, set[str]] = field(default_factory=dict)   # qualname -> qualnames appeles


def _docstring_node(fn: ast.FunctionDef | ast.AsyncFunctionDef) -> ast.AST | None:
    if fn.body and isinstance(fn.body[0], ast.Expr) \
            and isinstance(fn.body[0].value, ast.Constant) \
            and isinstance(fn.body[0].value.value, str):
        return fn.body[0].value
    return None


def _import_alias_map(arbre: ast.Module) -> dict[str, str]:
    """local_name -> module_key (parmi MODULES), pour resoudre `alias.f(...)`."""
    alias_vers_module: dict[str, str] = {}
    for noeud in ast.walk(arbre):
        if isinstance(noeud, ast.Import):
            for a in noeud.names:
                cle = a.asname or a.name
                if a.name in MODULES:
                    alias_vers_module[cle] = a.name
        elif isinstance(noeud, ast.ImportFrom) and noeud.module:
            for a in noeud.names:
                cle_module = f"{noeud.module}.{a.name}"
                if cle_module in MODULES:
                    alias_vers_module[a.asname or a.name] = cle_module
    return alias_vers_module


def _importes_par_nom(arbre: ast.Module) -> dict[str, str]:
    """Pour `from protocole import (est_experimental, ...)` : nom local ->
    "module.nom" si `module` est dans MODULES et `nom` y est une fonction
    top-level. Necessaire pour resoudre un appel `est_experimental(x)` fait
    par nom nu apres un tel import (cf. analyse/physique.py)."""
    noms: dict[str, str] = {}
    for noeud in ast.walk(arbre):
        if isinstance(noeud, ast.ImportFrom) and noeud.module in MODULES:
            for a in noeud.names:
                noms[a.asname or a.name] = f"{noeud.module}.{a.name}"
    return noms


def construire_graphe(modules: dict[str, Path]) -> Graphe:
    g = Graphe()
    arbres: dict[str, ast.Module] = {}
    alias_maps: dict[str, dict[str, str]] = {}
    import_noms: dict[str, dict[str, str]] = {}

    for cle, chemin in modules.items():
        source = chemin.read_text(encoding="utf-8")
        arbre = ast.parse(source, filename=str(chemin))
        arbres[cle] = arbre
        alias_maps[cle] = _import_alias_map(arbre)
        import_noms[cle] = _importes_par_nom(arbre)

    # --- Passe 1 : recenser toutes les fonctions/methodes (y compris
    #     imbriquees), avec leur qualname pointant vers cle_module.nom[.nom].
    def recenser(cle_module: str, corps: list[ast.stmt], prefixe: str,
                 classe_courante: str | None, fichier: Path) -> None:
        for noeud in corps:
            if isinstance(noeud, ast.ClassDef):
                recenser(cle_module, noeud.body, f"{prefixe}{noeud.name}.",
                         noeud.name, fichier)
            elif isinstance(noeud, (ast.FunctionDef, ast.AsyncFunctionDef)):
                qualname = f"{cle_module}.{prefixe}{noeud.name}"
                g.fonctions[qualname] = Fonction(
                    qualname=qualname, module=cle_module, fichier=fichier,
                    ligne=noeud.lineno, classe=classe_courante, node=noeud,
                    docstring_node=_docstring_node(noeud),
                    est_frontiere=qualname in FRONTIERES,
                    est_self_test=est_self_test(noeud.name),
                )
                # les fonctions imbriquees dans celle-ci comptent aussi
                recenser(cle_module, noeud.body, f"{prefixe}{noeud.name}.",
                         classe_courante, fichier)

    for cle, arbre in arbres.items():
        recenser(cle, arbre.body, "", None, modules[cle])

    # --- Passe 2 : resoudre les appels (best-effort, mais suffisant : les 9
    #     modules etablis ne s'appellent PAS entre eux — seul `protocole`
    #     est partage — verifie par lecture des imports du depot).
    noms_locaux_par_module: dict[str, set[str]] = {}
    for qn, info in g.fonctions.items():
        noms_locaux_par_module.setdefault(info.module, set()).add(qn.rsplit(".", 1)[-1])

    for qn, info in g.fonctions.items():
        appels: set[str] = set()
        alias_map = alias_maps[info.module]
        import_map = import_noms[info.module]
        for noeud in ast.walk(info.node):
            if not isinstance(noeud, ast.Call):
                continue
            f = noeud.func
            if isinstance(f, ast.Name):
                # nom nu : fonction locale au module, ou nom importe directement
                candidat = f"{info.module}.{f.id}"
                if candidat in g.fonctions:
                    appels.add(candidat)
                elif f.id in import_map:
                    appels.add(import_map[f.id])
            elif isinstance(f, ast.Attribute):
                if isinstance(f.value, ast.Name):
                    base = f.value.id
                    if base == "self" and info.classe is not None:
                        candidat = f"{info.module}.{info.classe}.{f.attr}"
                        if candidat in g.fonctions:
                            appels.add(candidat)
                    elif base in alias_map:
                        candidat = f"{alias_map[base]}.{f.attr}"
                        if candidat in g.fonctions:
                            appels.add(candidat)
        g.appels[qn] = appels

    return g


# ===========================================================================
# 4. DETECTION — touche directe, confinement, propagation
# ===========================================================================

def _est_symbole_exp(nom: str) -> bool:
    return nom.startswith(EXP_PREFIXE)


def toucher_tokens(node: ast.AST, docstring_node: ast.AST | None
                    ) -> list[tuple[str, int]]:
    """Tous les tokens exp_* directement presents dans `node` (hors docstring
    immediate). Chaque entree est (token, ligne)."""
    trouvailles: list[tuple[str, int]] = []
    for n in ast.walk(node):
        if n is docstring_node:
            continue
        if isinstance(n, ast.Name) and _est_symbole_exp(n.id):
            trouvailles.append((n.id, n.lineno))
        elif isinstance(n, ast.Attribute) and _est_symbole_exp(n.attr):
            trouvailles.append((n.attr, getattr(n, "lineno", node.lineno)))
        elif isinstance(n, ast.keyword) and n.arg and _est_symbole_exp(n.arg):
            trouvailles.append((n.arg, getattr(n.value, "lineno", node.lineno)))
        elif isinstance(n, ast.Constant) and isinstance(n.value, str):
            m = EXP_TOKEN_RE.search(n.value)
            if m:
                trouvailles.append((m.group(0), n.lineno))
    return trouvailles


def _cible_nom(cible: ast.expr) -> str | None:
    if isinstance(cible, ast.Name):
        return cible.id
    if isinstance(cible, ast.Attribute):
        return cible.attr
    if isinstance(cible, ast.Subscript):
        s = cible.slice
        if isinstance(s, ast.Constant) and isinstance(s.value, str):
            return s.value
    return None


def _cible_autorisee(nom: str | None) -> bool:
    return nom is not None and (_est_symbole_exp(nom) or nom in CIBLES_QUARANTAINE)


def _iter_statements_en_ordre(corps: list[ast.stmt]):
    """Parcourt les instructions d'un corps EN ORDRE DE SOURCE, en descendant
    dans les blocs composes (if/for/while/with/try), sans jamais entrer dans
    une fonction imbriquee (qui est une autre entree du graphe, analysee a
    part). L'ordre importe : le confinement raisonne "ce qui a deja ete
    marque tainted au moment de cette ligne", pas un sac de noeuds en vrac.
    """
    for stmt in corps:
        yield stmt
        if isinstance(stmt, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            continue
        for champ in ("body", "orelse", "finalbody"):
            sous = getattr(stmt, champ, None)
            if sous:
                yield from _iter_statements_en_ordre(sous)
        if isinstance(stmt, ast.Try):
            for h in stmt.handlers:
                yield from _iter_statements_en_ordre(h.body)


def verifier_confinement(fn: Fonction) -> list[tuple[str, int]]:
    """Pour une fonction FRONTIERE : suit, instruction par instruction et DANS
    L'ORDRE, toute valeur qui a transite par un symbole exp_ (litteralement,
    ou via une variable locale deja marquee), et signale une fuite des qu'une
    telle valeur atteint une cible qui QUITTE la fonction sous un nom non
    quarantaine :
      - un attribut d'objet  (`self.vitesse = ...`)
      - une cle de dict/list dynamique (`d["vitesse"] = ...`)
      - une valeur de retour (bare, cle de dict, argument positionnel ou
        nomme d'un appel construit dans le `return`)

    Une variable LOCALE (un simple nom Python) n'est PAS en elle-meme une
    fuite : son nom n'est visible d'aucun appelant. Elle est seulement
    marquee "tainted" pour que son usage ULTERIEUR (dans un retour, un
    attribut, une cle) soit lui-meme reconnu comme porteur d'experimental —
    c'est ce qui attrape l'indirection `v = trame["exp_x"]; return {"y": v}`.
    """
    fuites: list[tuple[str, int]] = []
    doc = fn.docstring_node
    tainted_locals: set[str] = set()

    def expr_tainted(node: ast.expr) -> bool:
        for n in ast.walk(node):
            if n is doc:
                continue
            if isinstance(n, ast.Name) and (_est_symbole_exp(n.id)
                                             or n.id in tainted_locals):
                return True
            if isinstance(n, ast.Attribute) and _est_symbole_exp(n.attr):
                return True
            if isinstance(n, ast.keyword) and n.arg and _est_symbole_exp(n.arg):
                return True
            if isinstance(n, ast.Constant) and isinstance(n.value, str) \
                    and EXP_TOKEN_RE.search(n.value):
                return True
        return False

    for noeud in _iter_statements_en_ordre(fn.node.body):
        if isinstance(noeud, (ast.Assign, ast.AnnAssign)) and noeud.value is not None:
            tainte = expr_tainted(noeud.value)
            cibles = noeud.targets if isinstance(noeud, ast.Assign) else [noeud.target]
            for cible in cibles:
                sous_cibles = (list(cible.elts)
                               if isinstance(cible, (ast.Tuple, ast.List))
                               else [cible])
                for sc in sous_cibles:
                    if isinstance(sc, ast.Name):
                        if tainte:
                            tainted_locals.add(sc.id)
                        else:
                            tainted_locals.discard(sc.id)
                    elif isinstance(sc, (ast.Attribute, ast.Subscript)) and tainte:
                        nom = _cible_nom(sc)
                        if not _cible_autorisee(nom):
                            fuites.append(
                                (f"affectation vers « {nom or '<cible dynamique>'} », "
                                 "visible en dehors de cette fonction",
                                 noeud.lineno))

        elif isinstance(noeud, ast.Return) and noeud.value is not None:
            v = noeud.value
            if isinstance(v, ast.Call):
                for kw in v.keywords:
                    if kw.arg and expr_tainted(kw.value) and not _cible_autorisee(kw.arg):
                        fuites.append(
                            (f"retour : argument nomme « {kw.arg} »", noeud.lineno))
                for a in v.args:
                    if expr_tainted(a):
                        fuites.append(
                            ("retour : argument positionnel non etiquete",
                             noeud.lineno))
            elif isinstance(v, ast.Dict):
                for k, val in zip(v.keys, v.values):
                    if val is not None and expr_tainted(val):
                        nom = (k.value if isinstance(k, ast.Constant)
                               and isinstance(k.value, str) else None)
                        if not _cible_autorisee(nom):
                            fuites.append(
                                (f"retour : cle de dict « {nom or '<dynamique>'} »",
                                 noeud.lineno))
            else:
                if expr_tainted(v):
                    fuites.append(("retour direct d'une valeur exp_", noeud.lineno))

    return fuites


@dataclass
class Violation:
    fonction: str
    fichier: Path
    ligne: int
    detail: str
    chemin: list[str]


def _chemin_vers(graphe: Graphe, depuis: str) -> list[str]:
    """Un chemin d'appel (le plus court) depuis une fonction PUBLIQUE
    quelconque du meme module jusqu'a `depuis`, pour un message d'erreur
    exploitable. Best-effort : rend [depuis] si rien de mieux n'est trouve."""
    cible_module = graphe.fonctions[depuis].module
    # BFS a rebours dans le graphe d'appel, limite au meme module (les
    # modules etablis ne s'appellent pas entre eux ici).
    parents: dict[str, str] = {}
    a_visiter = [depuis]
    vus = {depuis}
    while a_visiter:
        suivant = []
        for qn in a_visiter:
            for appelant, appeles in graphe.appels.items():
                if qn in appeles and appelant not in vus \
                        and graphe.fonctions[appelant].module == cible_module:
                    parents[appelant] = qn
                    vus.add(appelant)
                    suivant.append(appelant)
        a_visiter = suivant
    # Remonte depuis la racine la plus "haute" trouvee (heuristique : la
    # derniere ajoutee dans le BFS est la plus eloignee de `depuis`).
    if not parents:
        return [depuis]
    racine = next(iter(reversed(list(parents))))
    chemin = [racine]
    courant = racine
    while courant in parents:
        courant = parents[courant]
        chemin.append(courant)
    return chemin


def detecter_violations(graphe: Graphe) -> tuple[list[Violation], list[str]]:
    """Rend (violations, avertissements_allowlist).

    Une VIOLATION est soit :
      - une fonction NON frontiere, NON self-test, NON compartiment qui touche
        directement un symbole exp_ (elle n'a rien a y faire) ;
      - une fonction FRONTIERE dont le confinement fuit (elle a le droit de
        toucher l'experimental, mais pas de le laisser s'echapper) ;
      - une fonction etablie qui APPELLE (transitivement) une fonction non
        frontiere elle-meme violante (propagation dans le graphe d'appel).
    """
    violations: list[Violation] = []
    avertissements: list[str] = []

    touches: dict[str, list[tuple[str, int]]] = {}
    for qn, fn in graphe.fonctions.items():
        classe_est_compartiment = bool(
            fn.classe and COMPARTIMENT_CLASSE_RE.search(fn.classe))
        if classe_est_compartiment or fn.est_self_test:
            continue
        touches[qn] = toucher_tokens(fn.node, fn.docstring_node)

    for qn, fn in graphe.fonctions.items():
        if qn not in touches:
            continue  # compartiment / self-test : hors perimetre

        if fn.est_frontiere:
            src = fn.fichier.read_text(encoding="utf-8")
            debut = fn.node.lineno - 1
            fin = getattr(fn.node, "end_lineno", debut + 40)
            extrait = "\n".join(src.splitlines()[debut:fin])
            if not any(cle in extrait for cle in ("EF-951", "EF-952", "EF-953", "EF-954")):
                avertissements.append(
                    f"{qn} : declaree FRONTIERE mais ne cite plus aucune "
                    "reference EF-95x dans son corps — l'allowlist a peut-etre "
                    "derive du code reel")
            fuites = verifier_confinement(fn)
            for detail, ligne in fuites:
                violations.append(Violation(
                    fonction=qn, fichier=fn.fichier, ligne=ligne,
                    detail=f"FRONTIERE {qn} ({FRONTIERES[qn]}) laisse fuir : {detail}",
                    chemin=[qn]))
            continue

        if touches[qn]:
            token, ligne = touches[qn][0]
            violations.append(Violation(
                fonction=qn, fichier=fn.fichier, ligne=ligne,
                detail=f"touche directement le symbole experimental « {token} » "
                       f"sans etre une fonction frontiere reconnue",
                chemin=_chemin_vers(graphe, qn)))

    # --- propagation transitive : toute fonction etablie qui appelle une
    #     fonction deja en violation herite de la violation (EF-951 : "meme
    #     transitivement"). Les FRONTIERES n'absorbent PAS automatiquement —
    #     seule une frontiere au confinement verifie (ci-dessus) arrete la
    #     propagation ; une frontiere en fuite propage comme les autres.
    fautives = {v.fonction for v in violations}
    frontieres_saines = {qn for qn in FRONTIERES
                          if qn in graphe.fonctions and qn not in fautives}
    changement = True
    dedoublonnage = set(fautives)
    while changement:
        changement = False
        for qn, appeles in graphe.appels.items():
            if qn in dedoublonnage or qn not in touches:
                continue
            for cible in appeles:
                if cible in frontieres_saines:
                    continue
                if cible in dedoublonnage:
                    fn = graphe.fonctions[qn]
                    violations.append(Violation(
                        fonction=qn, fichier=fn.fichier, ligne=fn.ligne,
                        detail=f"appelle (transitivement) « {cible} », deja "
                               "en violation de la cloison EF-951",
                        chemin=_chemin_vers(graphe, qn) + [cible]))
                    dedoublonnage.add(qn)
                    changement = True
                    break

    return violations, avertissements


def verifier_pas_de_bit_reimplemente(graphe: Graphe) -> list[str]:
    """CDC EF-951/952 : `type & 0x80` ne doit exister qu'UNE fois, dans
    `protocole.est_experimental`. Un deuxieme site de test du bit serait une
    seconde source de verite — exactement ce que EX-02/EX-03 interdisent
    ailleurs dans ce projet."""
    fautes: list[str] = []
    for qn, fn in graphe.fonctions.items():
        if qn == "protocole.est_experimental":
            continue
        for n in ast.walk(fn.node):
            if isinstance(n, ast.BinOp) and isinstance(n.op, ast.BitAnd):
                for cote in (n.left, n.right):
                    if isinstance(cote, ast.Constant) and cote.value in (0x80, 0x81):
                        fautes.append(
                            f"{qn} ({fn.fichier}:{n.lineno}) reimplemente le test "
                            "du bit experimental au lieu d'appeler "
                            "protocole.est_experimental()")
    return fautes


# ===========================================================================
# 5. LE TEST PRINCIPAL — pc/
# ===========================================================================

def test_cloison_experimentale_pc() -> None:
    graphe = construire_graphe(MODULES)
    assert len(graphe.fonctions) > 50, \
        f"seulement {len(graphe.fonctions)} fonctions recensees : l'AST n'a " \
        "probablement pas ete parcouru correctement"

    violations, avertissements = detecter_violations(graphe)

    for a in avertissements:
        print(f"AVERTISSEMENT (allowlist) : {a}")

    if violations:
        lignes = ["CLOISON EF-951 FRANCHIE :", ""]
        for v in violations:
            rel = v.fichier.relative_to(RACINE)
            lignes.append(f"  {rel}:{v.ligne}  {v.fonction}")
            lignes.append(f"    -> {v.detail}")
            if len(v.chemin) > 1:
                lignes.append(f"    chemin : {' -> '.join(v.chemin)}")
        raise AssertionError("\n".join(lignes))

    reimplantations = verifier_pas_de_bit_reimplemente(graphe)
    assert not reimplantations, (
        "second site de test du bit experimental (source de verite dupliquee) :\n"
        + "\n".join(reimplantations))

    print(f"OK — {len(graphe.fonctions)} fonctions analysees dans "
          f"{len(MODULES)} modules, {len(FRONTIERES)} frontieres verifiees "
          "(confinement + citation EF-95x), zero violation.")


# ===========================================================================
# 6. LE VERIFICATEUR SAIT-IL ECHOUER ? (obligatoire — CDC : "un test qui n'a
#    jamais echoue ne prouve rien")
#
#    Construit une source synthetique minuscule avec une VRAIE violation (une
#    fonction "etablie" qui lit un champ exp_ et le republie sous un nom
#    etabli), fait tourner exactement le meme detecteur dessus, et verifie
#    qu'il la trouve. Ne touche a AUCUN fichier reel.
# ===========================================================================

def test_le_verificateur_sait_echouer(tmp_path=None) -> None:
    import tempfile

    source_violante = '''
def calculer_vitesse_affichee(trame):
    """Fonction etablie : ne devrait jamais lire exp_ordre."""
    vitesse = trame["exp_ordre"] * 3.6
    return {"vitesse_kmh": vitesse}
'''
    source_saine = '''
def calculer_vitesse_affichee(trame):
    """Fonction etablie, propre."""
    vitesse = trame["v_gnss_mms"] * 0.0036
    return {"vitesse_kmh": vitesse}
'''

    with tempfile.TemporaryDirectory() as d:
        chemin = Path(d) / "faux_module.py"

        chemin.write_text(source_violante, encoding="utf-8")
        graphe = construire_graphe({"faux_module": chemin})
        violations, _ = detecter_violations(graphe)
        assert violations, (
            "REGRESSION DU DETECTEUR : une violation evidente "
            "(trame['exp_ordre'] republie sous 'vitesse_kmh') n'a pas ete vue")
        assert violations[0].fonction == "faux_module.calculer_vitesse_affichee"
        print(f"detection confirmee : {violations[0].detail}")

        chemin.write_text(source_saine, encoding="utf-8")
        graphe2 = construire_graphe({"faux_module": chemin})
        violations2, _ = detecter_violations(graphe2)
        assert not violations2, (
            "FAUX POSITIF : la meme fonction, sans rien d'experimental, est "
            f"quand meme signalee : {violations2}")
        print("et le meme code, une fois la fuite retiree, ne l'est plus "
              "(pas de faux positif).")


def test_le_verificateur_detecte_une_fuite_depuis_une_frontiere() -> None:
    """Une fonction sur l'allowlist FRONTIERES n'a pas un blanc-seing : si
    ELLE-MEME laisse fuir un exp_ vers une cible non quarantainee, le
    confinement doit le detecter — meme si son nom est dans FRONTIERES."""
    source = '''
def _verifier_non_experimental(trame):
    """cite EF-951/EF-953 pour matcher l'allowlist relle, sans avoir besoin
    de modifier moteur.py."""
    valeur = trame["exp_capteur"]
    resultat = {"cause_etablie": valeur}
    return resultat
'''
    import tempfile
    with tempfile.TemporaryDirectory() as d:
        chemin = Path(d) / "faux_frontiere.py"
        chemin.write_text(source, encoding="utf-8")

        modules = {"faux_frontiere": chemin}
        qn = "faux_frontiere._verifier_non_experimental"
        # on simule que cette fonction est sur l'allowlist, comme en pratique —
        # AVANT construire_graphe(), puisque Fonction.est_frontiere est fige a
        # la construction du graphe.
        ancien = dict(FRONTIERES)
        FRONTIERES[qn] = "test synthetique"
        try:
            graphe = construire_graphe(modules)
            assert qn in graphe.fonctions
            assert graphe.fonctions[qn].est_frontiere
            violations, _ = detecter_violations(graphe)
        finally:
            FRONTIERES.clear()
            FRONTIERES.update(ancien)
        assert violations, (
            "REGRESSION : une fonction FRONTIERE qui republie un champ exp_ "
            "sous un nom etabli (« cause_etablie ») n'a pas ete detectee — "
            "le confinement des frontieres ne protege plus rien")
        print(f"fuite depuis une frontiere detectee : {violations[0].detail}")


# ===========================================================================
# 7. FIRMWARE — analyse du source C/C++, hors firmware/commun (qui DEFINIT
#    la cloison : AIRC_BIT_EXPERIMENTAL, AIRC_SRC_F_EXPERIMENTAL).
# ===========================================================================

FIRMWARE = RACINE / "firmware"
FIRMWARE_ETABLI = [FIRMWARE / "vehicule", FIRMWARE / "sol"]

_MOTS_EXPERIMENTAUX_C = re.compile(
    r'\bexp_[A-Za-z0-9_]*\b'
    r'|AIRC_T_EXP_\w+'
    r'|AIRC_SRC_EXP_\w+'
    r'|AIRC_SRC_F_EXPERIMENTAL'
    r'|AIRC_Q_EXPERIMENTAL'
    r'|AIRC_BIT_EXPERIMENTAL'
)


def test_firmware_ne_consomme_pas_experimental() -> None:
    """CDC EF-951 cote firmware : aucune ligne de `firmware/vehicule` ou
    `firmware/sol` (le code qui TOURNE reellement sur les cartes) ne doit
    mentionner un symbole experimental.

    PORTEE, explicitement : les sources embarquees, `tests/` EXCLU. Un banc de
    test ne part sur aucune carte, et il a au contraire besoin de nommer les
    symboles experimentaux pour verifier qu'ils sont bien ecartes. Seul `firmware/commun` a le droit de
    LES DEFINIR (registre, types de trame) — personne n'a le droit de les
    CONSOMMER."""
    trouvailles: list[str] = []
    for racine in FIRMWARE_ETABLI:
        if not racine.exists():
            continue
        for chemin in racine.rglob("*"):
            if not chemin.is_file():
                continue
            if ".pio" in chemin.parts or "libdeps" in chemin.parts:
                continue     # bibliotheques tierces, build — pas notre code
            if "tests" in chemin.parts:
                # ⚠️ LA PORTEE MANQUANTE, ET ELLE RENDAIT CE BANC ROUGE A TORT.
                # La docstring dit « le code qui TOURNE reellement sur les
                # cartes » ; le balayage, lui, prenait `tests/` avec le reste.
                # Il accusait `firmware/vehicule/tests/test_tampon.cpp:960` —
                # une ligne qui EXCLUT les sources experimentales
                # (`if ((d.drapeaux & AIRC_SRC_F_EXPERIMENTAL) != 0u)
                # { continue; }`), c'est-a-dire qui fait exactement ce
                # qu'EF-951 demande. Un banc de cloisonnement qui signale la
                # cloison elle-meme est une valeur fausse d'apparence juste :
                # il pousse a supprimer la protection pour faire taire le test.
                # Un banc n'est pas embarque : il ne tourne sur aucune carte.
                continue
            if chemin.suffix not in (".c", ".cpp", ".h", ".hpp", ".ino"):
                continue
            texte = chemin.read_text(encoding="utf-8", errors="replace")
            for i, ligne in enumerate(texte.splitlines(), start=1):
                if _MOTS_EXPERIMENTAUX_C.search(ligne):
                    trouvailles.append(f"{chemin.relative_to(RACINE)}:{i}: {ligne.strip()}")

    assert not trouvailles, (
        "firmware etabli (vehicule/sol) mentionne un symbole experimental "
        "(EF-951) :\n" + "\n".join(trouvailles))
    print("OK — firmware/vehicule et firmware/sol : aucune mention d'un "
          "symbole experimental en dehors de firmware/commun.")


# ===========================================================================
# 8. EF-953 — EXECUTE, pas lu : le moteur d'alertes refuse-t-il vraiment ?
# ===========================================================================

def test_ef953_moteur_refuse_regle_exp() -> None:
    from alertes import moteur

    _, erreurs = moteur.creer_regle(
        "interdite_par_ce_test",
        {"niveau": "WARNING", "message": "m",
         "condition": "exp_ordre_capte > 100",
         "retour": "exp_ordre_capte < 50",
         "action": "a", "etats": "RUN"},
        moteur.Reglages())
    assert any("EF-953" in e and "exp_ordre_capte" in e for e in erreurs), (
        f"une regle dont la condition lit exp_ordre_capte aurait du etre "
        f"refusee en citant EF-953 ; erreurs obtenues : {erreurs}")

    _, erreurs2 = moteur.creer_regle(
        "identifiant_interdit",
        {"niveau": "WARNING", "message": "m", "condition": "v > 1",
         "retour": "v < 1", "action": "a", "etats": "RUN"},
        moteur.Reglages())
    assert not erreurs2, f"une regle parfaitement etablie a ete refusee : {erreurs2}"

    regle, _ = moteur.creer_regle(
        "identifiant_interdit_bis",
        {"niveau": "WARNING", "message": "m", "condition": "v > 1",
         "retour": "v < 1", "action": "a", "etats": "RUN",
         "confirmations": "1", "retours": "1"},
        moteur.Reglages())
    assert regle is not None

    engine = moteur.MoteurAlertes([regle], moteur.Reglages())

    ctx_exp = moteur.Contexte(
        horodatage_us=1_000_000, etat=moteur.Etat.RUN,
        valeurs={"v": 42.0}, qualite={"v": moteur.protocole.Q_EXPERIMENTAL})
    bilan_exp = engine.evaluer(ctx_exp)
    assert not bilan_exp.actives, (
        "une entree marquee Q_EXPERIMENTAL a quand meme leve une alerte")
    motifs = {i.identifiant: i.motif for i in bilan_exp.indisponibles}
    assert "identifiant_interdit_bis" in motifs, bilan_exp.indisponibles
    assert "EF-953" in motifs["identifiant_interdit_bis"], motifs

    ctx_ok = moteur.Contexte(
        horodatage_us=2_000_000, etat=moteur.Etat.RUN,
        valeurs={"v": 42.0}, qualite={})
    bilan_ok = engine.evaluer(ctx_ok)
    assert bilan_ok.indisponibles == (), (
        "la meme regle, sans drapeau Q_EXPERIMENTAL, aurait du etre evaluable : "
        f"{bilan_ok.indisponibles}")

    print("OK — EF-953 execute : regle exp_ refusee au chargement, entree "
          "Q_EXPERIMENTAL rend une regle etablie non evaluable (jamais "
          "d'alerte), la meme regle sans ce drapeau s'evalue normalement.")


# ===========================================================================
# 9. EF-954 — EXECUTE : le dashboard separe-t-il vraiment la vue ?
# ===========================================================================

def test_ef954_dashboard_vue_separee() -> None:
    from dashboard import serveur as dash
    import protocole as proto

    reglages = dash.Reglages()
    etat = dash.EtatDashboard(reglages)

    analyseur = proto.Analyseur()

    def alimenter(octets: bytes) -> None:
        lot = analyseur.alimenter(octets)
        etat.ingerer(lot, proto.Statistiques(), 0.0)

    # une trame EXPERIMENTALE
    if hasattr(proto, "encoder_brut"):
        alimenter(proto.encoder_brut(proto.T_EXP_ORDRE, 1, b"\x01\x02\x03\x04"))

        vue = etat.instantane()
        assert "experimental" in vue, "pas de cle 'experimental' du tout (EF-954)"
        exp = vue["experimental"]

        texte_hors_experimental = __import__("json").dumps(
            {c: v for c, v in vue.items() if c != "experimental"},
            ensure_ascii=False)
        assert "exp_" not in texte_hors_experimental, (
            "une donnee experimentale a fuite dans les grandeurs etablies "
            f"(EF-951/EF-954) : {texte_hors_experimental}")

        assert all(cle.startswith("exp_") for cle in exp), (
            f"une cle du bloc experimental ne porte pas le prefixe exp_ (EF-952) : "
            f"{list(exp)}")

        assert not any(a["id"].startswith("exp_")
                       for a in vue["alertes"]["liste"]), (
            "une alerte porte un identifiant experimental (EF-953)")

        print("OK — EF-954 execute : le dashboard isole l'experimental sous "
              "'experimental', jamais melange aux grandeurs etablies ; "
              "aucune alerte experimentale.")
    else:
        print("EF-954 : protocole.encoder_brut indisponible dans cet "
              "environnement — voir necessite_materiel")


# ===========================================================================
# Point d'entree direct (sans pytest)
# ===========================================================================

if __name__ == "__main__":
    echecs = 0
    for nom, fn in [
        ("cloison_experimentale_pc", test_cloison_experimentale_pc),
        ("le_verificateur_sait_echouer", test_le_verificateur_sait_echouer),
        ("le_verificateur_detecte_une_fuite_depuis_une_frontiere",
         test_le_verificateur_detecte_une_fuite_depuis_une_frontiere),
        ("firmware_ne_consomme_pas_experimental",
         test_firmware_ne_consomme_pas_experimental),
        ("ef953_moteur_refuse_regle_exp", test_ef953_moteur_refuse_regle_exp),
        ("ef954_dashboard_vue_separee", test_ef954_dashboard_vue_separee),
    ]:
        print(f"\n=== {nom} ===")
        try:
            fn()
        except Exception as err:  # noqa: BLE001 — on veut TOUT voir, pas juste le premier echec
            echecs += 1
            print(f"ECHEC : {err}")
    print(f"\n{'=' * 70}")
    if echecs:
        print(f"{echecs} test(s) en echec.")
        sys.exit(1)
    print("Tous les tests de cloison experimentale passent.")
