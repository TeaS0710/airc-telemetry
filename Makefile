# ===========================================================================
#  AI_RC — LA batterie de verification. Une commande, une liste, un endroit.
#
#      make verifier      toute la batterie, du noyau C au rejeu de corpus
#      make noyau         reconstruit libairc.so, et rien d'autre
#      make propre        efface les artefacts derives
#      make aide          la liste complete des cibles
#
#  ---------------------------------------------------------------------
#  POURQUOI CE FICHIER EXISTE — constat F-04-05, corrige le 2 septembre 2026
#  ---------------------------------------------------------------------
#  Il n'y avait, avant ce fichier, AUCUN index executable de la batterie :
#  pas de Makefile racine, pas de pyproject.toml, pas de tox.ini, pas de
#  .github/. Un banc s'executait parce qu'un humain se souvenait de sa
#  commande. Le mecanisme de defaut etait toujours le meme, et c'est ce qui
#  en fait UNE cause et non quatre :
#
#      L'INSCRIPTION EST MANUELLE ET L'OUBLI EST SILENCIEUX.
#
#  Rien n'echouait quand on oubliait. Le vert obtenu etait un vert qui
#  n'avait rien verifie — violation directe d'ENF-306 appliquee non aux
#  donnees, mais a la verification elle-meme : ce qu'on ne verifie pas
#  n'est ni annonce, ni compte.
#
#  Ce fichier repond aux deux moities du probleme :
#    1. il EXECUTE la batterie entiere en une commande (cible `verifier`) ;
#    2. il REFUSE de rester vert si un banc du depot n'est pas dans ses
#       listes (cible `inventaire`, incluse dans `verifier`). Une liste
#       manuelle non verifiee rejouerait la cause racine a l'identique.
#
# ⚠️ CE QUE CE FICHIER NE CORRIGE PAS, ET QU'IL FAUT SAVOIR.
#  pc/protocole.py, fonction `_charger()`, reconstruit libairc.so si le
#  fichier est ABSENT, jamais s'il est PERIME :
#
#      def _charger():
#          if not BIBLIO.exists():          # <-- la ligne fautive
#              subprocess.run(["make", "-C", str(COMMUN)], ...)
#
# ⚠️ AUCUN NUMERO DE LIGNE N'EST CITE DANS CE FICHIER, ET C'EST VOLONTAIRE.
#  Le constat d'origine designait « pc/protocole.py:325-333 » ; quelques
#  heures plus tard, un autre lot ayant ajoute des declarations cffi, la
#  meme fonction etait a la ligne 371. Un numero de ligne dans un
#  commentaire est une seconde source de verite qui devient fausse en
#  silence — le defaut meme que ce fichier corrige. On cite donc le NOM de
#  la fonction et son code, qui, eux, se retrouvent par recherche.
#
#  Et `*.so` est ignore par .gitignore : libairc.so est un artefact
#  purement local, construit UNE FOIS a la premiere execution de la chaine
#  PC, puis plus jamais. Une .so perimee ne leve AUCUNE erreur : cffi en
#  mode ABI applique la disposition memoire DECLAREE a de la memoire
#  produite par une AUTRE disposition, et rend des entiers. Vitesse de
#  pointe, attitude, compteurs de filtre : tout a l'apparence exacte d'une
#  mesure. C'est le pire defaut possible au sens de la discipline du projet.
#
#  Ce Makefile n'a pas le droit de modifier pc/protocole.py (mandat), mais
#  il neutralise la faute POUR LA BATTERIE, et il le fait de deux facons :
#    - toute cible qui lance du Python depend de `noyau`, donc libairc.so
#      est FRAICHE avant qu'un seul interpreteur ne demarre ;
#    - comme elle est alors presente, la branche `if not BIBLIO.exists()`
#      de protocole.py ne s'execute JAMAIS pendant la batterie. C'est aussi
#      ce qui evite N `gcc -shared -o libairc.so` concurrents : chaque
#      processus Python de la batterie importe protocole, et sans cette
#      garantie ils se marcheraient dessus (meme mode de corruption que
#      celui deja interdit pour les repertoires .pio partages).
#  Hors batterie — un `python pc/rapport.py` lance a la main — la faute est
#  intacte. `make fraicheur` existe pour repondre a la question avant.
#
# ⚠️ CE QUE J'AI MESURE ET QUI N'ETAIT PAS EVIDENT : `pio run` NE LANCE PAS
#  LE BANC. Sur la plate-forme native, `pio run -e native_test_etats`
#  imprime :
#        `.pio/build/native_test_etats/program' is up to date.
#        ========== [SUCCESS] Took 0.39 seconds ==========
#  ... sans avoir execute UNE SEULE verification. Le binaire, lance a la
#  main juste apres, dit « 55 verifications, 0 echec(s) ». Une batterie qui
#  se contenterait de `pio run` annoncerait donc NEUF bancs verts en ayant
#  execute ZERO assertion : exactement le defaut que ce fichier corrige,
#  reintroduit par sa propre correction. Chaque banc vehicule est donc ici
#  en DEUX temps — construire, PUIS executer .pio/build/<env>/program — et
#  l'absence du binaire est un ECHEC, pas un silence.
#  (Cote sol, `pio test -e native` execute bel et bien : la station a un
#  `test_dir`, le vehicule non. L'asymetrie est reelle, elle est ici.)
# ===========================================================================

SHELL := /bin/bash
.ONESHELL:

# Chemin absolu de la racine du depot, deduit de l'emplacement de CE fichier.
# Rien ici ne depend du repertoire courant de l'appelant : `make -f .../Makefile`
# depuis n'importe ou doit donner le meme resultat.
RACINE  := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
PY      := $(RACINE)/.venv/bin/python
PIO     := $(RACINE)/.venv-pio/bin/pio
COMMUN  := $(RACINE)/firmware/commun
VEHIC   := $(RACINE)/firmware/vehicule
SOL     := $(RACINE)/firmware/sol

# Journaux et etat de la batterie. `build/` est deja ignore par .gitignore,
# verifie par `git check-ignore -v build/verif/x.log` : rien de ce que ce
# fichier ecrit ne peut se retrouver dans un commit par accident.
# ⚠️ UN REPERTOIRE PAR EXECUTION, ET C'EST LA CORRECTION LA PLUS IMPORTANTE
# DE CE FICHIER. Il etait fixe a build/verif, et OUTILS vide resultats.tsv au
# demarrage : deux batteries lancees en meme temps dans le meme depot
# s'ecrasaient mutuellement. Mesure du controle adverse, 2 septembre 2026 —
# deux `make rapide` simultanes ont imprime « 29 bancs · 29 reussis » et
# « 30 bancs · 30 reussis · 8 NON EXECUTE(S) » alors que les comptes vrais
# etaient 15 et 4, LES DEUX EN RENDANT exit 0.
# Un recapitulatif qui AFFIRME un nombre fabrique par entrelacement, c'est
# « une valeur fausse d'apparence juste » : le defaut que ce projet nomme
# comme le pire de tous, dans le fichier meme qui existe pour les traquer.
# Le PID rend les executions etanches sans interdire la concurrence, et
# `build/verif/dernier` pointe toujours vers la plus recente.
# ⚠️ `?=` PUIS `export` : C'EST LA COMBINAISON QUI COMPTE, PAS LE NOM.
# `verifier` delegue a des sous-make (vehicule, sol, commun, suites...). Il
# faut donc UN repertoire par batterie, mais PARTAGE par toute sa descendance,
# sinon le recapitulatif du pere lit un journal vide — je l'ai casse ainsi une
# premiere fois en corrigeant la concurrence, et le symptome etait un « make
# suites » qui creait son repertoire sans jamais y ecrire.
#   export  -> les sous-make heritent de la valeur du pere ;
#   ?=      -> et ils ne la recalculent donc PAS.
# Le tirage aleatoire, plutot que le PID, parce que deux make lances dans la
# meme seconde par le meme shell peuvent partager un PPID.
# ⚠️ `ifeq (origin, undefined)` PUIS `:=` PUIS `export`, ET AUCUN DES TROIS
# N'EST DECORATIF. Je me suis trompe deux fois avant d'arriver la, et les deux
# erreurs sont instructives :
#   - avec un repertoire FIXE, deux batteries simultanees dans le meme depot
#     s'ecrasaient et imprimaient chacune un compte faux en rendant exit 0 ;
#   - avec `?=`, la variable devient a expansion RECURSIVE : `$(shell ...)`
#     se rejouait a CHAQUE reference et tirait un repertoire different a
#     chaque banc. Symptome : « 0 bancs · 0 reussis », un vert parfaitement
#     vide. `:=` fige la valeur a la premiere evaluation.
# Le `ifeq` laisse passer la valeur heritee d'un pere : `verifier` delegue a
# des sous-make, et tous doivent ecrire dans LE MEME journal, sinon le
# recapitulatif du pere ne voit rien.
ifeq ($(origin JOURNAL),undefined)
JOURNAL := $(RACINE)/build/verif/run-$(shell od -An -N4 -tu4 /dev/urandom | tr -cd '0-9')
endif
export JOURNAL

# Bornes de temps. Un banc qui depasse sa borne est un ECHEC NOMME, jamais un
# banc qu'on abandonne en silence. BORNE_BANC couvre le pire cas mesure de la
# batterie ordinaire (pc/test_integration.py : 94 s) avec une large marge ;
# BORNE_PERF couvre pc/banc_performance.py (181,7 s mesures le 2 sept. 2026).
BORNE_BANC ?= 600
BORNE_PERF ?= 900

# ===========================================================================
#  LES LISTES. Elles sont EXPLICITES, et c'est volontaire.
#
# ⚠️ UNE LISTE EXPLICITE REJOUE LA CAUSE RACINE DE F-04-05 — sauf si quelque
#  chose la garde honnete. C'est le role de la cible `inventaire`, qui
#  confronte chacune de ces listes au contenu reel du depot et ECHOUE en
#  NOMMANT ce qui manque. Si `inventaire` est affaibli ou retire, on retombe
#  integralement dans F-04-05. Ne pas le retirer.
#
#  Pourquoi pas un glob, alors ? Parce qu'un glob ramasse ce qu'il ne faut
#  pas : `pc/analyse/_diag_*.py` portent tous un bloc __main__ et se
#  declarent « jetables, non livres » dans leur propre docstring — ce sont
#  des Monte-Carlo de calibration, lents, sans verdict binaire. Un glob les
#  ferait entrer dans la batterie. La liste choisit ; l'inventaire verifie.
# ===========================================================================

# --- 9 bancs natifs du vehicule -------------------------------------------
# Un env par banc : chaque test_*.cpp porte sa propre main(), on ne peut pas
# les lier ensemble. Voir firmware/vehicule/platformio.ini.
ENVS_VEHICULE := \
	native_test_radio \
	native_test_etats \
	native_test_journal \
	native_test_config \
	native_test_autotest \
	native_test_ecran_bord \
	native_test_journal_complet \
	native_test_detections \
	native_test_tampon

# --- 5 bancs natifs de la station sol -------------------------------------
# Un sous-repertoire par banc sous firmware/sol/tests/. Ils sont lances un a
# un (`-f`) et non en bloc : sinon le recapitulatif dirait « le banc sol a
# echoue » sans dire LEQUEL, ce qui est une facon de ne pas repondre.
BANCS_SOL := \
	test_cobs \
	test_presentation \
	test_qualite_lien \
	test_commande_sol \
	test_boutons

# --- 4 suites PC ----------------------------------------------------------
SUITES_PC := \
	test_cloison \
	test_cobs \
	test_conventions \
	test_integration \
	test_tailles

# --- auto-verifications des modules PC livres -----------------------------
# Ce sont les blocs __main__ de chaque module : le module se prouve lui-meme.
# Ils etaient ORPHELINS avant ce fichier — aucune suite ne les appelait.
MODULES_PC := \
	pc.protocole \
	pc.ingest \
	pc.rapport \
	pc.analyse.physique \
	pc.analyse.fusion \
	pc.analyse.dynamique \
	pc.analyse.terrain \
	pc.alertes.moteur

# ⚠️ pc/dashboard/serveur.py NE S'AUTO-VERIFIE QU'AVEC --verifier. Sans
# option, il demarre un serveur HTTP et ne rend jamais la main : lance nu
# dans une batterie, il la bloque indefiniment. Il a donc sa propre entree,
# separee de MODULES_PC, avec son option en dur.
MODULE_DASHBOARD := pc.dashboard.serveur

# ⚠️ pc/banc_performance.py est le DIXIEME module livre. Il n'est pas dans
# MODULES_PC parce qu'il dure 181,7 s (mesure du 2 sept. 2026, section 4
# comprise) — plus que tout le reste de la batterie reuni. Il a sa cible a
# lui (`make performance`) et il est NOMME comme non execute dans le
# recapitulatif de `make verifier` : un banc saute doit se voir, sinon on
# retombe dans le silence qui est la cause de F-04-05. `make verifier
# PERF=1` l'inclut.
MODULE_PERF := pc.banc_performance

# --- modules PC livres SANS auto-verification, declares ici avec la raison --
# ⚠️ CE N'EST PAS UNE LISTE DE DISPENSE, C'EST UNE DETTE AFFICHEE. Tout ce
# qui est ici est COMPTE et NOMME a chaque recapitulatif. Ce qui n'y est pas
# et qui n'a pas d'auto-verification fait ECHOUER `inventaire`. La difference
# est exactement celle qu'ENF-306 impose : degrader est permis, degrader en
# silence ne l'est pas.
# ⚠️ CETTE LISTE EST VIDE DEPUIS LE 2 SEPTEMBRE 2026, ET LA DETTE QU'ELLE
# PORTAIT MERITE D'ETRE RACONTEE : elle nommait `pc/cobs.py`, dont la docstring
# affirmait « pc/test_cobs.py les confronte » alors que ce fichier n'existait
# pas. C'est cette batterie qui l'a dit, en refusant de compter un module comme
# verifie sans le declarer. Le banc a ete ecrit dans la foulee : il compile
# firmware/sol/src/cobs.cpp et exige que les deux implementations rendent les
# memes blocs ET les memes compteurs sur 400 flux aleatoires, les entrees
# hostiles et six decoupages differents.
# Une liste vide n'est donc pas une liste inutile : c'est la trace qu'il n'y a
# plus rien a declarer. La remplir de nouveau est permis ; l'oublier ne l'est
# pas, `inventaire` fait echouer tout module livre sans auto-verification.
ORPHELINS_PC :=
ORPHELINS_PC_RAISON :=

# --- exclusions du recensement, avec leur raison --------------------------
# pc/test_*.py       : ce sont les suites elles-memes (voir SUITES_PC).
# pc/analyse/_diag_* : jetables, non livres, Monte-Carlo lents (leur propre
#                      docstring le dit). Cinq fichiers : _diag_aero,
#                      _diag_fenetre, _diag_masse, _diag_mc, _diag_pivot.
# __init__.py        : il n'y en a aucun (paquets implicites PEP 420), la
#                      regle est la par symetrie si un lot en ajoute.

# --- jetons interdits, verifies dans ce fichier meme (P8) -----------------
# Aucune cible ne doit pouvoir flasher une carte ni ouvrir un port serie.
# `inventaire` relit ce Makefile hors commentaires et refuse ces jetons.
JETONS_INTERDITS := tbeam-supreme t3-s3 /dev/ttyACM --target upload

# ===========================================================================
#  OUTILS PARTAGES — deux blocs, chacun defini UNE SEULE FOIS et reutilise
#  par toutes les cibles concernees :
#    GARDE_SIMULATION  refus du mode -n (ci-dessous)
#    OUTILS            banc() / saute() / dette() / recapituler()
#
# ⚠️ UNE SEULE DEFINITION, DELIBEREMENT. Ce projet a subi QUATRE fois le meme
#  piege en deux jours (unite du compteur FIFO, ordre des bits SPI, parcours
#  FAT, decapsulation COBS) : une logique dupliquee corrigee a un seul des
#  deux endroits. Une deuxieme copie de `banc()` dans `rapide` serait la
#  cinquieme. `verifier` et `rapide` partagent donc le meme bloc, et rien
#  d'autre dans ce fichier ne lance de banc.
# ===========================================================================

# ---------------------------------------------------------------------------
#  SCRIPT_VEHICULE — construire PUIS executer UN banc natif du vehicule.
# ---------------------------------------------------------------------------
# ⚠️ CE BLOC EXISTE PARCE QUE JE L'AVAIS DEJA DUPLIQUE. Premiere ecriture de
#  ce fichier : la meme logique en deux exemplaires, dans `verifier` et dans
#  la cible partielle `vehicule`. Le temoin negatif l'a montre tout de suite
#  — `verifier` refusait un binaire non executable, `vehicule` non, parce
#  que la garde n'avait ete ajoutee qu'a un seul des deux endroits. C'est
#  MOT POUR MOT le piege que ce projet a subi quatre fois en deux jours
#  (unite du compteur FIFO, ordre des bits SPI, parcours FAT, decapsulation
#  COBS). Une seule definition, deux appelants.
#
# ⚠️ AUCUNE APOSTROPHE DANS CE SCRIPT. Il est insere tel quel entre
#  apostrophes par ses deux appelants (bash -c '...'), une seule suffirait a
#  couper la chaine en deux. L'environnement voyage en argument positionnel.
define SCRIPT_VEHICULE
set -e
nom_env="$$1"
"$(PIO)" run -d "$(VEHIC)" -e "$$nom_env"
prog="$(VEHIC)/.pio/build/$$nom_env/program"
if [ ! -e "$$prog" ]; then
	echo "ECHEC : le binaire du banc est ABSENT."
	echo "        attendu : $$prog"
	echo "        PlatformIO vient pourtant d annoncer SUCCESS ci-dessus :"
	echo "        il a construit, il n a rien execute. Il n y a donc RIEN"
	echo "        a lancer, et un banc non execute n est pas un banc vert."
	exit 1
fi
if [ ! -x "$$prog" ]; then
	echo "ECHEC : le binaire du banc existe mais n est PAS EXECUTABLE."
	echo "        fichier : $$prog"
	echo "        La batterie refuse de compter ce banc comme passe :"
	echo "        elle ne peut pas le lancer, donc elle ne sait rien de lui."
	exit 1
fi
"$$prog"
endef

# ⚠️ REFUS EN MODE SIMULATION — PIEGE MESURE, PAS SUPPOSE.
#  GNU make execute POUR DE VRAI toute recette contenant une invocation
#  recursive de lui-meme, y compris sous l'option de simulation -n (c'est
#  documente : il faut bien descendre dans les sous-repertoires pour savoir
#  ce qui s'y passerait). Avec .ONESHELL, la recette entiere ne fait qu'UNE
#  ligne : la condition porte donc sur tout le script. Constat du 2 sept.
#  2026 : « make -n verifier », tape pour demander « que ferais-tu ? », est
#  parti pour 3 min 30 de batterie reelle. Un outil qui fait le contraire de
#  ce que son option annonce est exactement le genre de silence trompeur que
#  ce fichier corrige. La premiere « parole » de MAKEFLAGS porte les options
#  courtes accolees et sans tiret : « n », « kn »... (verifie a la main).
define GARDE_SIMULATION
# ⚠️ TROIS OPTIONS, PAS UNE — corrige le 2 septembre 2026. GNU make execute
# pour de vrai les recettes contenant $(MAKE) sous -n, MAIS AUSSI sous -q et
# -t. Le garde ne testait que « n » : mesure en bac a sable, `make -q propre`
# et `make -t propre` effacaient reellement build/verif et les caches Python
# en rendant exit 0. Une commande d'interrogation qui detruit est pire qu'une
# commande destructrice, parce que personne ne s'en mefie.
case "$${MAKEFLAGS%% *}" in
	*n*|*q*|*t*)
		echo "  REFUS (mode -n, -q ou -t) : cette recette contient une invocation" >&2
		echo "  recursive de make, que GNU make executerait POUR DE VRAI malgre -n." >&2
		echo "  Elle s'arrete donc ici plutot que d'agir sans qu'on le lui demande :" >&2
		echo "  « make -n verifier » lancerait 3 min 30 de batterie, « make -n propre »" >&2
		echo "  effacerait. Pour agir, demander la cible sans -n." >&2
		exit 1 ;;
esac
endef

define OUTILS

# Etat de la batterie : trois fichiers, un par nature de resultat.
mkdir -p "$(JOURNAL)"
RESULTATS="$(JOURNAL)/resultats.tsv"
SAUTES="$(JOURNAL)/non_executes.tsv"
DETTES="$(JOURNAL)/sans_verification.tsv"
: > "$$RESULTATS"; : > "$$SAUTES"; : > "$$DETTES"
# Raccourci vers la derniere execution, pour qu'on n'ait pas a chercher le PID.
ln -sfn "$(JOURNAL)" "$(RACINE)/build/verif/dernier" 2>/dev/null || true

# banc <nom lisible> <commande...>
#   Lance UN banc, borne son temps, journalise tout, et enregistre une ligne
#   de resultat. Ne s'arrete jamais sur echec : une batterie qui s'arrete au
#   premier rouge cache l'etat des suivants, et cacher est le defaut qu'on
#   corrige. Le code de sortie global est decide a la fin, par recapituler().
banc() {
	local nom="$$1"; shift
	local fic="$(JOURNAL)/$${nom//[^A-Za-z0-9._-]/_}.log"
	local t0=$$SECONDS
	# ⚠️ UNE SEULE BORNE PAR BANC, ET ELLE EST ICI. Un appelant qui a besoin
	# de plus de temps prefixe l'appel par BORNE=<secondes> ; imbriquer un
	# second `timeout` dans la commande donnerait DEUX bornes dont la plus
	# petite gagnerait en silence — et le recapitulatif accuserait la
	# mauvaise. Voir l'appel de banc_performance dans `verifier`.
	local borne="$${BORNE:-$(BORNE_BANC)}"
	printf '  ... %-42s ' "$$nom"
	timeout -k 5 "$$borne" "$$@" > "$$fic" 2>&1
	local code=$$?
	local duree=$$(( SECONDS - t0 ))
	# ⚠️ 124 = borne atteinte (timeout), 137 = tue apres -k. Ces deux cas
	# NE SONT PAS des reussites et ne sont pas non plus des echecs de code :
	# ils sont nommes a part pour que le recapitulatif ne mente pas sur la
	# nature du probleme.
	# ⚠️ LE DEPASSEMENT SE RECONNAIT A LA DUREE, PAS AU CODE DE SORTIE — et
	# c'est une correction du 2 septembre 2026, apres qu'un controle adverse
	# a montre que cette branche etait DU CODE MORT sur cette machine.
	# Le code rendu par `timeout` quand la borne est atteinte N'EST PAS
	# PORTABLE : GNU coreutils rend 124, mais uutils coreutils 0.2.2 — celui
	# installe ici — rend 125 des lors qu'on passe -k. Mesure :
	#     timeout    1 sleep 5  -> 124        timeout -k 5 1 sleep 5 -> 125
	# Le `case 124|137` ne mordait donc jamais : un banc qui depassait sa
	# borne etait classe ECHEC, avec un journal vide et pas un mot sur la
	# borne. Le recapitulatif mentait sur la NATURE du probleme, ce qui est
	# exactement ce que ce fichier existe pour empecher.
	# La duree, elle, est un fait local qu'aucune implementation ne change.
	# On garde les codes connus en plus, pour les cas ou le processus rend
	# la main juste avant la borne.
	local statut
	if [ "$$duree" -ge "$$borne" ]; then
		statut=BORNE
	else
		case "$$code" in
			0)            statut=OK ;;
			124|125|137)  statut=BORNE ;;
			*)            statut=ECHEC ;;
		esac
	fi
	# Resume = la DERNIERE ligne PARLANTE que le banc a lui-meme imprimee.
	# On ne recalcule aucun chiffre a sa place : un compte recopie ici
	# deviendrait une seconde source de verite, donc une source de derive.
	# ⚠️ ON ECARTE LES LIGNES DE SEPARATION. Sans cela, la moitie des bancs
	# affichaient « ======================= » comme resume : le banc avait
	# bien imprime son compte, mais une ligne de tirets venait apres. Un
	# recapitulatif qui n'apprend rien finit par ne plus etre lu.
	# RESUME_MOTIF (optionnel, meme mecanique que BORNE) restreint d'abord
	# les lignes candidates : les bancs sol le posent, parce que la derniere
	# ligne de PlatformIO y est « 0 test cases: 0 succeeded » — vrai (ces
	# bancs n'utilisent pas Unity) mais parfaitement trompeur en resume.
	# Les tabulations sont retirees : le journal de resultats EST un TSV,
	# une tabulation dans le resume decalerait toutes les colonnes suivantes.
	local resume
	resume=$$(grep -E "$${RESUME_MOTIF:-.}" "$$fic" 2>/dev/null \
	          | sed -E 's/^[[:space:]=_*#-]+//; s/[[:space:]=_*#-]+$$//' \
	          | grep -E '[[:alnum:]]' | tail -1 | tr -d '\r\t' | cut -c1-62)
	# ⚠️ UN BANC QUI N IMPRIME RIEN LE DIT. Il sort a 0, donc il passe ;
	# mais « (aucune sortie) » se voit dans le tableau, alors qu'une case
	# vide se lit comme une colonne mal alignee et ne se voit pas.
	[ -n "$$resume" ] || resume="(aucune sortie)"
	printf '%-6s %4ds\n' "$$statut" "$$duree"
	printf '%s\t%s\t%s\t%s\t%s\n' "$$statut" "$$duree" "$$nom" "$$resume" "$$fic" >> "$$RESULTATS"
}

# saute <nom> <raison>   — un banc volontairement non execute. Il est COMPTE.
saute() { printf '%s\t%s\n' "$$1" "$$2" >> "$$SAUTES"; }

# dette <texte>          — un module livre sans auto-verification. Il est COMPTE.
dette() { printf '%s\n' "$$1" >> "$$DETTES"; }

# recapituler — la derniere ligne de la batterie, et son code de sortie.
recapituler() {
	local n_ok n_echec n_borne n_total n_saute n_dette
	n_ok=$$(awk -F'\t' '$$1=="OK"'    "$$RESULTATS" | wc -l)
	n_echec=$$(awk -F'\t' '$$1=="ECHEC"' "$$RESULTATS" | wc -l)
	n_borne=$$(awk -F'\t' '$$1=="BORNE"' "$$RESULTATS" | wc -l)
	n_total=$$(wc -l < "$$RESULTATS")
	n_saute=$$(wc -l < "$$SAUTES")
	n_dette=$$(wc -l < "$$DETTES")
	echo
	echo "=========================================================================="
	echo "  RECAPITULATIF — batterie AI_RC"
	echo "=========================================================================="
	awk -F'\t' '{ printf "  %-6s %4ss  %-38s %s\n", $$1, $$2, $$3, $$4 }' "$$RESULTATS"
	echo "--------------------------------------------------------------------------"
	# Le detail des echecs est imprime ICI, dans le recapitulatif, et pas
	# seulement laisse dans un fichier : un humain qui doit aller ouvrir un
	# journal pour savoir ce qui a casse finira par ne pas l'ouvrir.
	if [ "$$n_echec" -gt 0 ] || [ "$$n_borne" -gt 0 ]; then
		awk -F'\t' '$$1!="OK"' "$$RESULTATS" | while IFS=$$'\t' read -r st du no re fi; do
			echo
			echo "  >>> $$st : $$no"
			echo "      journal complet : $$fi"
			sed -e 's/^/      | /' "$$fi" 2>/dev/null | tail -25
		done
		echo
		echo "--------------------------------------------------------------------------"
	fi
	if [ "$$n_saute" -gt 0 ]; then
		echo "  BANCS NON EXECUTES — declares, jamais silencieux :"
		while IFS=$$'\t' read -r no ra; do echo "    - $$no : $$ra"; done < "$$SAUTES"
	fi
	if [ "$$n_dette" -gt 0 ]; then
		echo "  MODULES LIVRES SANS AUTO-VERIFICATION — declares (ENF-306) :"
		while read -r li; do echo "    - $$li"; done < "$$DETTES"
	fi
	if [ "$$n_saute" -gt 0 ] || [ "$$n_dette" -gt 0 ]; then
		echo "--------------------------------------------------------------------------"
	fi
	printf '  %d bancs · %d reussis · %d ECHEC(S) · %d HORS BORNE · %d NON EXECUTE(S)\n' \
	       "$$n_total" "$$n_ok" "$$n_echec" "$$n_borne" "$$n_saute"
	if [ "$$n_echec" -gt 0 ] || [ "$$n_borne" -gt 0 ]; then
		printf '  ECHECS : '
		awk -F'\t' '$$1!="OK" { printf "%s ", $$3 }' "$$RESULTATS"; echo
		echo "=========================================================================="
		return 1
	fi
	echo "  Aucun echec. Ce vert a execute les $$n_total bancs listes ci-dessus."
	echo "=========================================================================="
	return 0
}
endef

# ===========================================================================
#  CIBLES
# ===========================================================================

.PHONY: aide verifier rapide noyau fraicheur inventaire performance propre \
        commun vehicule sol suites modules rejeu

# ⚠️ LE BUT PAR DEFAUT EST L'AIDE, PAS LA BATTERIE. platformio.ini porte deja
# la lecon (`default_envs`) : un `make` tape par reflexe ne doit pas partir
# pour trois minutes de travail que personne n'a demande.
.DEFAULT_GOAL := aide

aide:
	@echo "AI_RC — cibles de verification"
	echo
	echo "  make verifier      TOUTE la batterie (noyau, 9 bancs vehicule,"
	echo "                     5 bancs sol, 4 suites PC, 9 auto-verifications"
	echo "                     de module, rejeu de corpus, inventaire)."
	echo "                     Sortie non nulle des qu'un banc echoue."
	echo "  make verifier PERF=1"
	echo "                     idem, plus pc/banc_performance.py (181 s mesures)."
	echo "  make rapide        le sous-ensemble sans PlatformIO ni"
	echo "                     test_integration. NOMME ce qu'il saute."
	echo "  make performance   pc/banc_performance.py seul, borne a $(BORNE_PERF) s"
	echo "                     (3 min 00 mesurees). Options du banc :"
	echo "                     make performance ARGS_PERF=--sans-section-4"
	echo
	echo "  make noyau         reconstruit libairc.so si elle est perimee,"
	echo "                     et le DIT."
	echo "  make fraicheur     repond « la .so est-elle a jour ? » sans rien"
	echo "                     reconstruire. Sortie non nulle si perimee."
	echo "  make inventaire    verifie que les listes de ce Makefile couvrent"
	echo "                     tout ce que le depot contient."
	echo "  make propre        efface les artefacts derives."
	echo
	echo "  Cibles partielles : commun vehicule sol suites modules rejeu"
	echo
	echo "  CODE DE SORTIE : 0 si tout passe, 2 des qu'un banc echoue (make"
	echo "                   rend toujours 2 sur echec de recette). La ligne"
	echo "                   de synthese nomme les bancs en cause."
	echo "  L'option -n est REFUSEE sur verifier, rapide, noyau et propre :"
	echo "  ces recettes appellent make recursivement, et GNU make les"
	echo "  executerait pour de vrai malgre la simulation."

# ---------------------------------------------------------------------------
#  noyau — LA reponse a la cause racine de F-04-05, cote batterie.
# ---------------------------------------------------------------------------
# ⚠️ LA DECISION DE RECONSTRUIRE N'EST PAS PRISE ICI. Elle est deleguee a
#  firmware/commun/Makefile, dont la regle `libairc.so: $(SRC) *.h` est
#  correcte depuis toujours — on ne la lui demandait simplement jamais.
#  Recopier ici la liste des sources creerait une SECONDE regle de fraicheur,
#  donc une derive possible entre les deux : precisement le defaut du projet.
#  `make -q` interroge cette regle unique et repond sans rien construire ;
#  le `find` qui suit ne sert qu'a NOMMER le coupable, jamais a decider.
noyau:
	@$(GARDE_SIMULATION)
	mkdir -p "$(JOURNAL)"
	# ⚠️ VERROU. D'autres agents travaillent en parallele sur ce depot et
	# plusieurs `gcc -shared -o libairc.so` simultanes produisent une .so
	# tronquee ou entrelacee — meme mode de corruption que celui deja
	# interdit pour les repertoires .pio partages. Le verrou serialise les
	# `make noyau` concurrents. Il ne protege pas d'un gcc lance hors de ce
	# Makefile : c'est pour cela que toutes les cibles Python dependent de
	# `noyau`, afin que la branche `if not BIBLIO.exists()` de
	# `_charger()` (pc/protocole.py) ne se declenche jamais pendant la batterie.
	# ⚠️ ANNONCE SI LE VERROU MANQUE. Sans flock (util-linux), la protection
	# n'existe pas : on le DIT au lieu de laisser croire qu'elle est la.
	if command -v flock >/dev/null 2>&1; then
		exec 9>"$(JOURNAL)/noyau.verrou"
		flock 9
	else
		echo "  noyau : ⚠️ flock absent — reconstruction NON serialisee. Ne pas" >&2
		echo "          lancer deux « make noyau » en meme temps." >&2
	fi
	$(MAKE) --no-print-directory -C "$(COMMUN)" -q libairc.so >/dev/null 2>&1
	etat=$$?
	if [ "$$etat" -ge 2 ]; then
		echo "  noyau : ERREUR — firmware/commun/Makefile ne repond pas." >&2
		exit 1
	fi
	if [ "$$etat" -eq 0 ]; then
		echo "  noyau : libairc.so a jour ($$(date -r "$(COMMUN)/libairc.so" '+%F %T'))."
	else
		# ENF-306 : on annonce ce qu'on repare, on ne le repare pas en silence.
		if [ -e "$(COMMUN)/libairc.so" ]; then
			coupable=$$(find "$(COMMUN)" -maxdepth 1 \( -name '*.c' -o -name '*.h' \) \
			            -newer "$(COMMUN)/libairc.so" -printf '%T@\t%p\n' \
			            | sort -rn | head -1 | cut -f2-)
			echo "  noyau : ⚠️ libairc.so PERIMEE — reconstruction."
			echo "          libairc.so       $$(date -r "$(COMMUN)/libairc.so" '+%F %T')"
			[ -n "$$coupable" ] && \
			echo "          plus recent      $$(date -r "$$coupable" '+%F %T')  $$(basename "$$coupable")"
			echo "          Une .so perimee ne leve AUCUNE erreur : cffi applique la"
			echo "          disposition declaree a une autre disposition et rend des"
			echo "          entiers d'apparence juste. C'est pour cela qu'on reconstruit."
		else
			echo "  noyau : ⚠️ libairc.so ABSENTE (artefact local, ignore par git) — construction."
		fi
		$(MAKE) --no-print-directory -C "$(COMMUN)" || exit 1
		echo "  noyau : libairc.so reconstruite ($$(date -r "$(COMMUN)/libairc.so" '+%F %T'))."
	fi

# ---------------------------------------------------------------------------
#  fraicheur — la meme question, mais SANS reconstruire.
# ---------------------------------------------------------------------------
# Utile avant de lancer un module a la main (`python pc/rapport.py`), cas ou
# la faute de `_charger()` (pc/protocole.py) reste entiere. Repond, ne repare pas.
fraicheur:
	@if [ ! -e "$(COMMUN)/libairc.so" ]; then
		echo "PERIMEE : libairc.so est ABSENTE. -> make noyau" >&2
		exit 1
	fi
	$(MAKE) --no-print-directory -C "$(COMMUN)" -q libairc.so >/dev/null 2>&1
	etat=$$?
	if [ "$$etat" -eq 0 ]; then
		echo "A JOUR : libairc.so ($$(date -r "$(COMMUN)/libairc.so" '+%F %T'))"
		exit 0
	fi
	echo "PERIMEE : libairc.so est plus ancienne que ses sources." >&2
	echo "  libairc.so   $$(date -r "$(COMMUN)/libairc.so" '+%F %T')" >&2
	find "$(COMMUN)" -maxdepth 1 \( -name '*.c' -o -name '*.h' \) \
	     -newer "$(COMMUN)/libairc.so" -printf '%T@\t%p\n' | sort -rn | \
	while IFS=$$'\t' read -r ts chemin; do
		echo "  plus recent  $$(date -r "$$chemin" '+%F %T')  $$(basename "$$chemin")" >&2
	done
	echo "  -> make noyau        (ou : make -C firmware/commun)" >&2
	echo "  ⚠️ Tant que ce n'est pas fait, la chaine PC decode avec un noyau" >&2
	echo "     qui ne correspond plus a ses sources, SANS lever d'erreur." >&2
	exit 1

# ---------------------------------------------------------------------------
#  inventaire — ce qui empeche ce Makefile de redevenir F-04-05.
# ---------------------------------------------------------------------------
# Confronte chaque liste ci-dessus au contenu REEL du depot. Un banc present
# sur le disque mais absent d'une liste est un banc que personne ne lance :
# il ECHOUE ici, en etant nomme. C'est la seule chose qui transforme une
# liste manuelle en liste auto-verifiee.
inventaire:
	@ecarts=0
	echo "  inventaire : confrontation des listes au contenu du depot"
	# --- 1. bancs vehicule : disque <-> platformio.ini <-> liste ci-dessus --
	for f in $$(cd "$(VEHIC)/tests" && ls test_*.cpp 2>/dev/null); do
		if ! grep -q "tests/$$f>" "$(VEHIC)/platformio.ini"; then
			echo "    ECART  firmware/vehicule/tests/$$f n'est reference par AUCUN"
			echo "           build_src_filter de platformio.ini : ce banc ne se compile"
			echo "           nulle part, donc rien ne l'execute."
			ecarts=$$((ecarts+1))
		fi
	done
	# ⚠️ SENS INVERSE, ET C'EST LUI QUI GARDE CE FICHIER HONNETE : un env
	# native_test_* ajoute a platformio.ini par un autre lot et oublie ici
	# serait un banc que la batterie ne lance pas, sans que rien ne le dise.
	for e in $$(grep -oE '^\[env:native_test_[a-z_]+\]' "$(VEHIC)/platformio.ini" \
	            | sed 's/^\[env:\(.*\)\]$$/\1/'); do
		case " $(ENVS_VEHICULE) " in
			*" $$e "*) ;;
			*) echo "    ECART  l'env $$e existe dans platformio.ini mais est absent de"
			   echo "           ENVS_VEHICULE : la batterie ne le lance pas."
			   ecarts=$$((ecarts+1)) ;;
		esac
	done
	# --- 2. bancs sol : un sous-repertoire par banc -------------------------
	for d in $$(cd "$(SOL)/tests" && ls -d test_*/ 2>/dev/null | tr -d '/'); do
		case " $(BANCS_SOL) " in
			*" $$d "*) ;;
			*) echo "    ECART  firmware/sol/tests/$$d/ existe mais est absent de BANCS_SOL."
			   ecarts=$$((ecarts+1)) ;;
		esac
	done
	# --- 3. suites PC -------------------------------------------------------
	for f in $$(cd "$(RACINE)/pc" && ls test_*.py 2>/dev/null | sed 's/\.py$$//'); do
		case " $(SUITES_PC) " in
			*" $$f "*) ;;
			*) echo "    ECART  pc/$$f.py existe mais est absent de SUITES_PC."
			   ecarts=$$((ecarts+1)) ;;
		esac
	done
	# --- 4. modules PC livres ----------------------------------------------
	# Recensement : tout .py de pc/ qui n'est ni une suite, ni un diagnostic
	# jetable, ni un __init__. Chacun doit etre soit auto-verifie par la
	# batterie, soit declare dans ORPHELINS_PC avec sa raison.
	connus=" $(MODULES_PC) $(MODULE_DASHBOARD) $(MODULE_PERF) "
	orphelins=" $(ORPHELINS_PC) "
	while read -r chemin; do
		rel=$${chemin#$(RACINE)/}
		mod=$$(echo "$$rel" | sed 's/\.py$$//; s#/#.#g')
		case "$$connus" in *" $$mod "*) continue ;; esac
		case "$$orphelins" in *" $$rel "*) continue ;; esac
		echo "    ECART  $$rel est livre mais n'a AUCUNE auto-verification dans la"
		echo "           batterie, et n'est pas declare dans ORPHELINS_PC."
		echo "           -> lui ecrire un bloc __main__ et l'ajouter a MODULES_PC,"
		echo "              ou le declarer dans ORPHELINS_PC avec la raison."
		ecarts=$$((ecarts+1))
	done < <(find "$(RACINE)/pc" -name '*.py' \
	              ! -name 'test_*.py' ! -name '_diag_*.py' ! -name '__init__.py' \
	              ! -path '*/__pycache__/*' | sort)
	# --- 5. jetons interdits dans ce Makefile meme (P8) ---------------------
	# ⚠️ On relit le Makefile HORS COMMENTAIRES : les jetons apparaissent
	# forcement dans les explications ci-dessus, ce sont les commandes qui
	# sont interdites, pas le fait de les nommer.
	for jeton in $(JETONS_INTERDITS); do
		if grep -v '^[[:space:]]*#' "$(RACINE)/Makefile" | grep -v 'JETONS_INTERDITS' \
		   | grep -qF -- "$$jeton"; then
			echo "    ECART  ce Makefile contient le jeton interdit « $$jeton » hors"
			echo "           commentaire. Aucune cible ne doit flasher ni ouvrir un port."
			ecarts=$$((ecarts+1))
		fi
	done
	if [ "$$ecarts" -gt 0 ]; then
		echo "  inventaire : $$ecarts ECART(S) — des bancs du depot ne sont lances par rien."
		exit 1
	fi
	echo "  inventaire : aucun ecart. Toutes les listes couvrent le depot."

# ---------------------------------------------------------------------------
#  Cibles partielles — chacune ne lance QUE son groupe, sans recapitulatif.
#  Elles servent au travail au jour le jour ; `verifier` seule fait foi.
#
# ⚠️ CE QUI EST PARTAGE AVEC `verifier`, ET CE QUI NE L'EST PAS.
#  Toutes ces cibles parcourent LES MEMES LISTES (ENVS_VEHICULE, BANCS_SOL,
#  SUITES_PC, MODULES_PC) : une liste ne peut donc pas diverger entre le
#  travail au jour le jour et la batterie. `vehicule` partage en plus le
#  SCRIPT (SCRIPT_VEHICULE), parce que lui porte de la LOGIQUE — construire,
#  verifier que le binaire existe et est executable, l'executer — et que
#  cette logique-la, dupliquee, avait deja diverge une fois (voir son bloc).
#  Les autres ne repetent qu'une invocation unique, sans decision : y
#  partager du code couterait plus de lisibilite qu'il n'eviterait de risque.
#  Si l'une d'elles gagne une decision un jour, elle rejoint SCRIPT_VEHICULE.
# ---------------------------------------------------------------------------
commun: noyau
	@$(MAKE) --no-print-directory -C "$(COMMUN)/tests"

vehicule:
	@for e in $(ENVS_VEHICULE); do
		echo "=== $$e ==="
		bash -c '$(SCRIPT_VEHICULE)' _ "$$e" || exit 1
	done

sol:
	@for b in $(BANCS_SOL); do
		$(PIO) test -d "$(SOL)" -e native -f "$$b" || exit 1
	done

suites: noyau
	@for s in $(SUITES_PC); do
		echo "=== pc/$$s.py ==="
		cd "$(RACINE)" && $(PY) "pc/$$s.py" || exit 1
	done

modules: noyau
	@cd "$(RACINE)"
	for m in $(MODULES_PC); do
		echo "=== $$m ==="
		$(PY) -m "$$m" || exit 1
	done
	echo "=== $(MODULE_DASHBOARD) --verifier ==="
	$(PY) -m $(MODULE_DASHBOARD) --verifier

rejeu: noyau
	@cd "$(RACINE)" && $(PY) sim/replay.py

# ---------------------------------------------------------------------------
#  performance — le dixieme module PC, a part parce qu'il est long.
# ---------------------------------------------------------------------------
# 181,7 s mesures le 2 septembre 2026, section 4 (empreinte memoire, qui se
# re-invoque en sous-processus) comprise. `--sans-section-4` le raccourcit.
performance: noyau
	@cd "$(RACINE)"
	echo "  pc/banc_performance.py — borne a $(BORNE_PERF) s (181,7 s mesures)."
	timeout -k 5 "$(BORNE_PERF)" $(PY) -m $(MODULE_PERF) $(ARGS_PERF)

# ---------------------------------------------------------------------------
#  verifier — LA batterie. C'est la seule commande a retenir.
# ---------------------------------------------------------------------------
# ⚠️ ORDRE VOLONTAIRE : `noyau` d'abord, toujours. Tout ce qui suit lance des
#  processus Python qui importent pc/protocole.py ; si libairc.so etait
#  absente, chacun d'eux declencherait son propre `make -C firmware/commun`
#  (`_charger()`) — N compilations concurrentes sur le meme fichier de
#  sortie. La faire construire une fois, ici, sous verrou, ferme ce risque.
verifier: noyau
	@$(GARDE_SIMULATION)
	$(OUTILS)
	echo
	echo "=========================================================================="
	echo "  BATTERIE AI_RC — $$(date '+%F %T')"
	echo "=========================================================================="
	banc "inventaire des listes"       $(MAKE) --no-print-directory -C "$(RACINE)" inventaire
	banc "noyau commun (test_commun)"  $(MAKE) --no-print-directory -C "$(COMMUN)/tests"
	# --- 9 bancs vehicule ---------------------------------------------------
	# ⚠️ DEUX TEMPS, ET LE SECOND EST L'ESSENTIEL : `pio run` construit et
	# imprime SUCCESS sans rien executer. Sans l'execution du binaire, ces
	# neuf bancs seraient neuf verts vides. Le script est partage avec la
	# cible partielle `vehicule` — voir SCRIPT_VEHICULE et son bloc ⚠️.
	for e in $(ENVS_VEHICULE); do
		banc "vehicule/$$e" bash -c '$(SCRIPT_VEHICULE)' _ "$$e"
	done
	# --- 5 bancs sol --------------------------------------------------------
	# Cote sol `pio test` execute reellement le binaire (test_dir = tests) ;
	# un par un, pour que le recapitulatif nomme celui qui a lache.
	# ⚠️ RESUME_MOTIF ICI PARCE QUE LA DERNIERE LIGNE DE PlatformIO MENT PAR
	# OMISSION : elle dit « 0 test cases: 0 succeeded » — exact, ces bancs
	# portent leur propre main() et n'emettent aucun cas Unity — mais lu
	# dans un recapitulatif, cela se comprend comme « rien n'a tourne ».
	# La ligne qui porte le verdict reel est « native:<banc> [PASSED] ».
	for b in $(BANCS_SOL); do
		RESUME_MOTIF='\[PASSED\]|\[FAILED\]|\[ERRORED\]|\[IGNORED\]' \
		banc "sol/$$b" "$(PIO)" test -d "$(SOL)" -e native -f "$$b"
	done
	# --- 4 suites PC --------------------------------------------------------
	for s in $(SUITES_PC); do
		banc "pc/$$s.py" bash -c 'cd "$(RACINE)" && exec "$(PY)" "pc/$$1.py"' _ "$$s"
	done
	# --- 9 auto-verifications de module ------------------------------------
	# ⚠️ `-m pc.xxx` et non `pc/xxx.py` : lance en script, pc/analyse/fusion.py
	# aurait pc/analyse/ en tete de sys.path et ne retrouverait pas protocole.
	# Les paquets sont implicites (PEP 420, aucun __init__.py), d ou le cd.
	for m in $(MODULES_PC); do
		banc "$$m" bash -c 'cd "$(RACINE)" && exec "$(PY)" -m "$$1"' _ "$$m"
	done
	banc "$(MODULE_DASHBOARD) --verifier" \
	     bash -c 'cd "$(RACINE)" && "$(PY)" -m $(MODULE_DASHBOARD) --verifier'
	# --- rejeu du corpus ----------------------------------------------------
	banc "sim/replay.py" bash -c 'cd "$(RACINE)" && "$(PY)" sim/replay.py'
	# --- le dixieme module PC ----------------------------------------------
	if [ -n "$(PERF)" ]; then
		BORNE=$(BORNE_PERF) banc "$(MODULE_PERF)" \
		  bash -c 'cd "$(RACINE)" && exec "$(PY)" -m $(MODULE_PERF)'
	else
		saute "pc/banc_performance.py" \
		      "181,7 s mesures — hors batterie par defaut. -> make performance (ou make verifier PERF=1)"
	fi
	# --- la dette affichee --------------------------------------------------
	dette "$(ORPHELINS_PC_RAISON)"
	recapituler

# ---------------------------------------------------------------------------
#  rapide — le sous-ensemble qui tient en une minute.
# ---------------------------------------------------------------------------
# ⚠️ RAISON D'ETRE : une batterie trop longue n'est pas lancee, et une
#  batterie qu'on ne lance pas est le defaut F-04-05 sous une autre forme.
#  Mais `rapide` NOMME et COMPTE tout ce qu'il saute, et ne rend jamais 0 en
#  laissant croire qu'il a tout vu. Il ne remplace pas `verifier`.
rapide: noyau
	@$(GARDE_SIMULATION)
	$(OUTILS)
	echo
	echo "=========================================================================="
	echo "  BATTERIE AI_RC — MODE RAPIDE (INCOMPLET) — $$(date '+%F %T')"
	echo "=========================================================================="
	banc "inventaire des listes"       $(MAKE) --no-print-directory -C "$(RACINE)" inventaire
	banc "noyau commun (test_commun)"  $(MAKE) --no-print-directory -C "$(COMMUN)/tests"
	for s in test_cloison test_conventions test_tailles; do
		banc "pc/$$s.py" bash -c 'cd "$(RACINE)" && exec "$(PY)" "pc/$$1.py"' _ "$$s"
	done
	for m in $(MODULES_PC); do
		banc "$$m" bash -c 'cd "$(RACINE)" && exec "$(PY)" -m "$$1"' _ "$$m"
	done
	banc "$(MODULE_DASHBOARD) --verifier" \
	     bash -c 'cd "$(RACINE)" && "$(PY)" -m $(MODULE_DASHBOARD) --verifier'
	banc "sim/replay.py" bash -c 'cd "$(RACINE)" && "$(PY)" sim/replay.py'
	saute "9 bancs natifs vehicule" "PlatformIO, hors mode rapide. -> make vehicule"
	saute "5 bancs natifs sol"      "PlatformIO, hors mode rapide. -> make sol"
	saute "pc/test_integration.py"  "94 s mesures, hors mode rapide. -> make verifier"
	saute "pc/banc_performance.py"  "181,7 s mesures. -> make performance"
	dette "$(ORPHELINS_PC_RAISON)"
	recapituler
	code=$$?
	echo "  ⚠️ MODE RAPIDE : ce vert ne vaut PAS pour la batterie complete."
	exit $$code

# ---------------------------------------------------------------------------
#  propre
# ---------------------------------------------------------------------------
# ⚠️ .pio/ N'EST PAS EFFACE, ET C'EST DELIBERE. Les repertoires
#  firmware/*/.pio sont partages avec d'autres agents travaillant en
#  parallele ; les supprimer detruirait leurs constructions en cours. C'est
#  le mode de corruption explicitement interdit par le projet. Pour nettoyer
#  un env natif, PlatformIO a sa propre commande, et c'est a l'humain de la
#  passer en connaissance de cause :
#      .venv-pio/bin/pio run -d firmware/vehicule -e native_test_etats -t clean
propre:
	@# ⚠️ LE GARDE-FOU N'EST PAS DECORATIF ICI. Cette recette contient une
	# invocation recursive de make, donc GNU make l'executerait POUR DE VRAI
	# sous -n : « make -n propre », tape pour voir ce qui serait efface,
	# effacerait. C'est le seul endroit destructeur du fichier.
	$(GARDE_SIMULATION)
	$(MAKE) --no-print-directory -C "$(COMMUN)" clean
	$(MAKE) --no-print-directory -C "$(COMMUN)/tests" clean
	rm -rf "$(JOURNAL)"
	find "$(RACINE)/pc" "$(RACINE)/sim" "$(RACINE)/firmware" \
	     -name '__pycache__' -type d -prune -exec rm -rf {} + 2>/dev/null || true
	echo "  propre : libairc.so, binaires de test natifs, journaux et __pycache__ effaces."
	echo "  propre : .pio/ INTACT (partage avec d'autres agents — voir le commentaire)."
	# ⚠️ ANNONCE OBLIGATOIRE : libairc.so vient d'etre supprimee. Le prochain
	# `python pc/...` lance a la main la reconstruira via `_charger()`, et
	# si plusieurs partent en meme temps ils se marcheront dessus.
	echo "  ⚠️ libairc.so a ete supprimee. Lancer « make noyau » AVANT toute"
	echo "     execution de la chaine PC, et surtout avant d'en lancer plusieurs."
