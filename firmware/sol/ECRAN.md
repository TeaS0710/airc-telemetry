# AI_RC — conception de l'affichage OLED de la station sol (CDC EF-503)

Document de CONCEPTION, écrit avant tout code de rendu. Il fixe ce qu'un
autre lot devra implémenter dans `affichage_oled.cpp` (et l'extension
nécessaire de `presentation.h`/`presentation.cpp`). Rien ici n'est du code.

Sources lues avant conception : `presentation.h`, `presentation.cpp`,
`affichage_oled.h`, `affichage_oled.cpp`, `etat_partage.h`, `qualite_lien.h`,
`config_sol.h`, `commande_sol.h`, et les exigences `CDC.md` (EF-250, EF-255,
EF-258, EF-302, EF-309, EF-310, EF-503) et `CDC-H.md` (EF-503/504/506/711,
révision LOISIR).

---

## 0. Ce que la station sol connaît réellement (`AircInstantane`)

Avant de choisir une hiérarchie, l'inventaire complet de ce qui est
disponible aujourd'hui, parce que la conception ne doit porter QUE sur ça :

| Donnée | Champ | Fraîcheur |
|---|---|---|
| Vitesse sol horizontale | `vitesse_sol_mms` + `vitesse_qualite` | `t_vitesse_us`, règle des 2 s |
| Code d'état brut (NON nommable — règle 3 de `presentation.h`) | `etat_code` | `t_etat_us` |
| Position (BALISE / recherche) | `latitude_udeg`/`longitude_udeg` | `t_position_us` |
| Dernier événement + gravité | `evt_type`, `evt_gravite` (0..3) | `t_evt_us` |
| Séquence de trame | `derniere_sequence` | — |
| RSSI / SNR mesurés | `rssi_ddbm`, `snr_ddb` | instantané, EF-309 |
| Mode radio actif + balayage | `mode_radio_actif`, `balayage` | — |
| Silence radio (EF-310) | `silence`, `silence_ms` | — |
| Endormissement annoncé (EF-255) | `endormissement` | — |
| Compteurs cumulés (paquets/pertes/CRC) | `cumul_*` | — |
| Panne radio de la STATION elle-même | `radio_en_defaut`, `radio_code_defaut` | — |
| Commandes émises / attente de confirmation | `cmd_emises`, `cmd_derniere`, `attente_confirmation`, `commande_proposee` | — |
| Bouton resté bloqué | `bouton_blocages` | — |

⚠️ **Ce qui N'existe PAS dans le protocole gelé** et que `CDC-H.md`
(EF-711, EF-503/504 réétudiées pour le profil LOISIR) voudrait pourtant voir
dominer l'écran : un booléen « enregistrement en cours », une « durée
d'enregistrement restante », une « distance au point de départ », un
acquittement de marque. Aucun de ces champs n'existe dans `AircInstantane`
ni dans le protocole radio actuel (`commande_sol.h` le dit : la voie montante
elle-même est une extension arbitrée hors protocole gelé). **Cette
conception n'invente donc rien de tout ça** — inventer une correspondance
non définie par le protocole est exactement le défaut qu'`ENF-306` et la
règle 3 de `presentation.h` combattent. C'est noté en fin de document comme
écart connu, pas comme un oubli.

---

## 1. La hiérarchie — et la critique de « vitesse = grande case »

**Décision : la case GRANDE n'est pas figée sur la vitesse. Elle porte, à
position fixe, LA SEULE information qui a besoin d'une action ou d'une
attention immédiate ; à défaut de toute urgence, elle affiche la vitesse.**

Pourquoi ce n'est ni « toujours la vitesse » ni « toujours le lien » :

- **Contre « toujours la vitesse »** : en usage loisir/touring (l'usage
  prioritaire de ce projet), le pilote roule des heures sans chrono. La
  vitesse de sa propre voiture, il la voit et l'entend — elle n'a pas besoin
  du plus gros pixel de l'écran pour ça. Ce que ses yeux et ses oreilles ne
  lui donnent PAS, c'est : « est-ce que je reçois encore quelque chose ? »,
  « est-ce que je dois confirmer une action ? », « est-ce qu'il vient de se
  passer quelque chose de grave ? ». C'est l'argument du prompt, et il tient.
- **Contre « toujours le lien / l'enregistrement »** : `CDC-H.md` (EF-711)
  tranche déjà ce débat pour le PC et le dashboard — état d'enregistrement et
  durée restante dominent en LOISIR. Mais **la station sol ne reçoit pas ces
  deux grandeurs** (§0). Les afficher reviendrait à inventer une valeur, ce
  que le projet interdit formellement. Le lien, lui, EST connu (RSSI/SNR/
  silence) — mais un lien qui « tient » n'est pas un événement, c'est un état
  permanent qu'une **barre** communique mieux qu'un mot répété à chaque
  image (§4). Il n'a donc pas besoin du plus gros pixel non plus : il a
  besoin d'être TOUJOURS visible, ce qui est le rôle d'une case MOYENNE
  fixe, pas de la case GRANDE.
- **Conclusion retenue** : la case GRANDE est **prioritaire et adaptative,
  position fixe**, gouvernée par une cascade de priorité (tableau §2.1).
  Par défaut (aucune urgence), elle montre la vitesse — parce que c'est
  la seule des quatre grandeurs d'EF-503 qui change en continu et que les
  trois autres (état, alerte, RSSI) ont chacune leur propre case permanente
  ailleurs sur l'écran. Dès qu'une des conditions de la cascade se lève,
  elle prend sa place, exactement comme le demande le prompt pour
  l'ALERTE — **généralisé à tout ce qui, dans ce que la station sait,
  réclame une action ou une attention qu'un simple glanceover ne doit pas
  manquer.**

Deux cases MOYENNES, à position fixe, JAMAIS remplacées par la cascade
(sauf les 5 états qui prennent tout l'écran haut, §2.1) :

- **LIEN** — une barre de qualité (se lit sans être lue) + son état en mot
  quand un mot vaut mieux qu'une barre (SOMMEIL, SILENCE).
- **ÉTAT** — le code brut `etat_code`, EN NOMBRE, jamais un nom (règle 3).

Quelques PETITES (3 lignes), toujours les mêmes, jamais promues ni
supprimées — le détail pour qui veut vérifier, pas pour le coup d'œil :
RSSI/SNR exacts, mode radio + compteurs P/L/X + séquence, dernière commande
émise.

---

## 2. Les états de l'écran

Le squelette ne bouge JAMAIS : trois zones à position fixe.

```
zone HAUTE   (y 0-19)  : case GRANDE            — police 10x20
zone HAUTE-2 (y 20-35) : case MOYENNE LIEN | ÉTAT — police 7x13
zone BASSE   (y 36-63) : 3 x case PETITE          — police 6x10
```

Le prompt demande six états. Réponse honnête à ce qu'ils impliquent pour
l'écran : **trois d'entre eux — « au stand », « armé », « en run » — NE
PEUVENT PAS être distingués par l'écran**, parce que la station ne connaît
que `etat_code`, un nombre dont le protocole gelé NE DÉFINIT AUCUNE
correspondance vers `STAND`/`ARMÉ`/`RUN` (règle 3, rappelée trois fois dans
le code lu : `presentation.h`, `etat_partage.h`). Écrire « ARMÉ » face à un
code supposé serait précisément le défaut que ce projet combat. Ces trois
« états CDC » se rendent donc **avec le MÊME rendu** (§2.2, "nominal") : le
pilote les distingue par ce qu'il connaît lui-même (vitesse à 0 ou pas, la
dernière commande qu'il vient d'envoyer, visible en case petite) — pas par
un mot que l'écran n'a pas le droit d'afficher.

### 2.1 Cascade de priorité de la case GRANDE (zone haute, les DEUX lignes)

Quand une des conditions ci-dessous est vraie, elle **remplace entièrement**
les deux lignes de la zone haute (case GRANDE + les deux cases MOYENNES) —
c'est le prix de « inratable » : elle prend la place de la vitesse ET du
lien ET de l'état, pas juste d'une petite ligne perdue en bas comme
aujourd'hui. Zone basse (3 petites) inchangée dans tous les cas : le détail
reste consultable pendant une alerte.

Ordre (la première condition vraie gagne) :

| # | Condition | Ligne 1 (10x20) | Ligne 2 (7x13) |
|---|---|---|---|
| 1 | `evt_connu` ET `evt_type != AIRC_EVT_ENDORMISSEMENT` ET `evt_gravite >= 1` ET âge ≤ `AIRC_SOL_ALERTE_RETENUE_MS` | `! ` + `airc_nom_evenement()` | `G<gravite> <duree_courte(age)>` |
| 2 | `radio_en_defaut` | `RADIO` | `DEFAUT <radio_code_defaut>` |
| 3 | `attente_confirmation` | `airc_cmd_nom(commande_proposee)` | `APPUI COURT = OUI` |
| 4 | `bouton_blocages > 0` | `BOUTON` | `BLOQUE x<bouton_blocages>` |
| 5 | `cumul_paquets == 0` | `PAS DE` | `VEHICULE` |
| 6 | `mode_radio_actif == BALISE` ET `position_connue` ET âge ≤ `AIRC_SOL_SILENCE_BALISE_MS` | latitude signée (`position_courte`, sans préfixe) | `LON ` + longitude signée |
| — | *(défaut, aucune des conditions ci-dessus)* | vitesse (règles 1-2 de `presentation.h`, inchangées) | LIEN \| ÉTAT — §2.3 |

⚠️ **Différence assumée avec la cascade actuelle de `ligne[4]`** :
aujourd'hui `attente_confirmation` et `radio_en_defaut` passent AVANT
l'alerte ; ici l'alerte passe en tête. Justification : une alerte porte un
fait sur le VÉHICULE (impact, tonneau, défaut système...) déjà arrivé et
horodaté — la confirmation d'une commande est une interaction que
l'opérateur a lui-même déclenchée et dont il connaît déjà l'existence.
Entre les deux, l'alerte est l'information que l'opérateur ne détient pas
encore. `endormissement` et `silence` sont volontairement RETIRÉS de cette
cascade (ils vivent en case MOYENNE LIEN, §2.3) : ce ne sont pas des faits
qui réclament une action, et EF-255 interdit explicitement de faire
ressembler un sommeil annoncé à une panne — les mélanger à l'alerte
casserait cette règle.

Le blocage de niveau 1 (alerte) **clignote** seulement si `evt_gravite == 3`
(WARNING) — vidéo inversée fixe pour gravité 1-2. Aucun autre état ne
clignote (doctrine du projet : un clignotement qui crie sans raison est
ignoré pour toujours ; un seul signal clignotant sur l'écran garde son
sens). Les niveaux 2 à 6 sont en vidéo inversée fixe (pas de clignotement) —
suffisamment « inratable » sans banaliser le seul signal réservé à l'action
immédiate.

Conséquence pour la structure de données : `AircEcranTexte` (ou son
successeur) doit porter, en plus du texte, DEUX booléens calculés dans
`presentation.cpp` à partir de `t_us` (donc reproductibles/testables) :
« ce bandeau doit être en vidéo inversée » et « ce bandeau doit être
actuellement éteint (phase de clignotement) ». Le dessin lui-même
(inversion, saut de dessin) reste dans `affichage_oled.cpp` — la même
séparation de responsabilité qu'aujourd'hui.

### 2.2 Rendu par état demandé

**Pas de véhicule** (`cumul_paquets == 0`, aujourd'hui « attente
véhicule ») → cascade niveau 5. Zone haute : `PAS DE` / `VEHICULE`. Zone
moyenne absente (rien à y montrer : `etat_connu`, `lien_mesure_connue`,
`sequence_connue` sont tous faux dans ce cas — remplacer plutôt que
montrer trois `--` ne perd aucune information réelle). Petites : `RSSI ----
SNR ----`, mode radio par défaut + compteurs à 0, case commande vide.

**Véhicule présent, au stand** / **armé** / **en run** → **rendu identique**,
dit "nominal" (cascade : aucune condition 1-6 vraie). Voir §2.3 pour le
détail des deux cases moyennes et maquette §5.

**ALERTE active** → cascade niveau 1. Prend toute la zone haute (deux
lignes), vidéo inversée, clignote si gravité 3. La zone basse continue
d'afficher RSSI/SNR/compteurs — un pilote qui vient de voir un impact veut
aussi savoir si le lien tient pour la suite.

**Véhicule endormi** (EF-255) → **PAS** de niveau de cascade dédié : le
rendu reste "nominal" (vitesse repasse en `---.- km/h` naturellement, plus
aucune trame de vitesse n'arrivant), et seule la case MOYENNE LIEN change de
contenu (`SOMMEIL`, texte simple, aucune inversion, aucun clignotement —
§2.3). C'est la traduction directe d'EF-255 : le sommeil ne doit RESSEMBLER
à rien d'alarmant.

### 2.3 Contenu de la zone haute-2 en rendu nominal (les deux MOYENNES)

Deux sous-zones sur la MÊME ligne (y baseline 33, police 7x13), qui ne
bougent jamais l'une par rapport à l'autre :

- **LIEN**, x = 0..~76 :
  - si `endormissement` : texte `SOMMEIL` seul (pas de barre — un sommeil
    n'a pas de "qualité", il ne serait pas honnête d'en dessiner une).
  - sinon si `silence` : texte `SIL. ` + `duree_courte(silence_ms)` (pas de
    barre non plus : le silence EST l'absence de la donnée qui alimenterait
    la barre).
  - sinon si `lien_mesure_connue` : texte `LIEN` + barre 5 segments
    (§4) dérivée de la marge RSSI par rapport au plancher du mode actif.
  - sinon : texte `LIEN` + barre 5 segments toutes vides (creuses).
- **ÉTAT**, x = 90..~111 : `E` + `etat_code` sur 2 chiffres (`etat_connu`),
  ou `E--` sinon. Toujours un NOMBRE — jamais un nom (règle 3).

---

## 3. Polices U8g2 — trois, pas plus

| Rôle | Police exacte | Largeur x hauteur | Colonnes utiles (128 px) |
|---|---|---|---|
| GRANDE (zone haute, ligne 1) | `u8g2_font_10x20_tf` | 10 x 20 px | 12 |
| MOYENNE (zone haute, ligne 2 — LIEN, ÉTAT, et tout contenu de cascade niveau 2-6 sur les deux lignes) | `u8g2_font_7x13_tf` | 7 x 13 px | 18 |
| PETITE (zone basse, 3 lignes) | `u8g2_font_6x10_tf` | 6 x 10 px | 21 |

Les deux premières sont déjà utilisées ailleurs dans le firmware (aucune
n'est nouvelle pour le projet) ; `u8g2_font_7x13_tf` est déjà vendue dans la
même bibliothèque U8g2 (`lib_deps` de `platformio.ini`), c'est une police
bitmap standard (issue des fontes X11 core), donc aucune dépendance
supplémentaire — juste un symbole de plus, placé dans sa propre section
liée par le linker (`U8G2_FONT_SECTION`), et élagué comme les autres
polices non utilisées si jamais elle ne l'était pas.

**Somme des hauteurs, empilement simple (même méthode que le fichier
actuel — baseline cumulée, `setFontPosBaseline()` déjà configuré) :**

```
baseline ligne 1 (10x20) =  20
baseline ligne 2 (7x13)  =  20 + 13 = 33
baseline petite 1 (6x10) =  33 + 10 = 43
baseline petite 2 (6x10) =  43 + 10 = 53
baseline petite 3 (6x10) =  53 + 10 = 63
```

`63` sur `64` disponibles : **1 px de marge**, plus serré que l'écran actuel
(qui utilise 60 de 64, avec une marge de 4 px après un espacement bonus de
2 px entre la grande ligne et les petites). ⚠️ **À vérifier sur l'écran réel
à l'implémentation** : si les descendantes du 7x13 mordent visuellement sur
la première petite ligne, la marge à reprendre est ce 1 px — soit en
retirant 1 px à la ligne 2 (baseline 32 au lieu de 33), soit en resserrant
la ligne 1 (baseline 19). Choix laissé à qui implémente, avec l'écran sous
les yeux — ne pas deviner un sous-pixel sans le voir.

---

## 4. Éléments graphiques — une seule barre, rien de décoratif

**Barre de qualité LIEN** (le seul élément non textuel de cet écran) :
5 segments rectangulaires, 6 px de large, 8 px de haut, 2 px d'écart,
positionnés à x = 32..70, y = 23..31 (à ajuster de ±1-2 px pour l'alignement
visuel avec le texte de la ligne 2, comme noté §3). Chaque segment plein
(`drawBox`) compte pour un niveau atteint ; chaque segment vide dessine
seulement son contour (`drawFrame`) — **le contour n'est pas une
décoration** : c'est lui qui porte l'échelle (« 5 segments possibles »),
sans quoi 2 segments pleins sans échelle visible ne veulent rien dire.

Niveaux (marge = `rssi_ddbm/10 - plancher_dBm(mode_radio_actif)`, planchers
`materiel.md` §4.2 : CLASSIQUE/PROXIMITÉ SF7·BW500 = −112 dBm, MAX SF8·BW500
= −115 dBm, BALISE SF9·BW125 = −129 dBm) :

| Segments allumés | Marge |
|---|---|
| 5/5 | ≥ 25 dB |
| 4/5 | ≥ 18 dB |
| 3/5 | ≥ 12 dB |
| 2/5 | ≥ 6 dB |
| 1/5 | ≥ 0 dB |
| 0/5 | < 0 dB, ou `!lien_mesure_connue` |

⚠️ Ces seuils sont **proposés, pas mesurés** — dans l'esprit d'H9
(`CDC-H.md`) : à ajuster sur les premières sessions réelles plutôt qu'à
garder tels quels par confort. Ils doivent vivre en constantes nommées dans
`config_sol.h`, au même titre que `AIRC_SOL_ALERTE_RETENUE_MS` — jamais en
littéraux dans `presentation.cpp`.

Aucun autre graphique. Pas de cadre autour de l'écran, pas de séparateur
entre les zones (l'espace blanc entre les lignes suffit à marquer la
coupure, gratuitement, sans un seul pixel allumé de plus) — chaque pixel
allumé de cet écran est soit un caractère, soit un segment de la barre.

---

## 5. Maquettes ASCII (128 x 64, `#`=plein, `.`=vide/contour)

**Nominal — véhicule présent, au stand / armé / en run (rendu identique) :**

```
+----------------------------------------------------------+
|42.3 km/h                                                  |  10x20, y0-19
|                                                            |
|LIEN [#####]                          E12                  |  7x13,  y20-35
|                                                            |
|RSSI -87 SNR 6.2                                            |  6x10,  y36-45
|CLA  P1523 L4 X0                                            |  6x10,  y46-55
|SEQ 1847                                                     |  6x10,  y56-63
+----------------------------------------------------------+
```

**Pas de véhicule :**

```
|PAS DE                                                      |
|VEHICULE                                                    |
|RSSI ---- SNR ----                                          |
|CLA  P0 L0 X0                                                |
|SEQ -----                                                    |
```

**ALERTE active (gravité 2, inversée, statique) :**

```
|########  ! IMPACT  #####################################  |  <- vidéo inversée
|########  G2 4.2s   #####################################  |
|RSSI -91 SNR 3.1                                             |
|CLA  P2011 L9 X2                                             |
|SEQ 2205                                                      |
```

**Véhicule endormi (EF-255) :**

```
|---.- km/h                                                   |
|SOMMEIL                                E12                   |
|RSSI -95 SNR 4.0                                              |
|CLA  P998 L1 X0                                               |
|SEQ 1201                                                       |
```

**Silence radio (EF-310, sans endormissement annoncé) :**

```
|18.2 km/h                                                     |
|SIL. 1.8s                              E12                    |
|RSSI -95 SNR 4.0                                               |
|CLA  P998 L1 X0                                                |
|SEQ 1201                                                        |
```

**Mode BALISE, recherche (position fraîche) :**

```
|48.85661                                                       |
|LON 2.29450                                                     |
|RSSI -102 SNR -3.5                                               |
|BAL* P44 L0 X0                                                   |
|SEQ 88                                                            |
```

---

## 6. Cadence de rafraîchissement — inchangée, et pourquoi

`AIRC_SOL_OLED_PERIODE_MS = 200 ms` (5 Hz), déjà configuré dans
`config_sol.h`, **n'a pas besoin de changer**. Le coût d'une image complète
(1024 octets, ~24 ms à 400 kHz, en tête de `affichage_oled.h`) impose de ne
rafraîchir que ce qu'un œil humain qui jette un œil une demi-seconde peut
utiliser — 5 Hz est déjà large pour ça. Le clignotement de l'alerte (gravité
3) n'a pas besoin d'un rafraîchissement plus rapide : à 5 Hz, un demi-cycle
de clignotement de 500 ms couvre 2-3 images, largement perceptible. Le calcul
de la phase de clignotement se fait dans `presentation.cpp` à partir de
`t_us` (`(t_us / 500000u) % 2u`), donc reproductible et testable sur PC —
`affichage_oled.cpp` se contente de lire le booléen produit, comme il lit
déjà le texte.

---

## 7. Écarts connus, non couverts par cette conception

- **EF-711 / EF-503-H (révision LOISIR)** : l'affichage local ne peut pas
  faire dominer « enregistrement actif » ni « durée d'enregistrement
  restante », faute de ces champs dans le protocole gelé et dans
  `AircInstantane`. Si une future révision du protocole les introduit, ils
  entrent naturellement dans la cascade de priorité (§2.1) — probablement au
  niveau de l'alerte ou juste en dessous — sans changer le squelette des
  trois zones.
- **Mode PROXIMITÉ (EF-312, 4ᵉ mode radio)** : `airc_nom_mode_radio()` ne
  connaît que 0/1/2 (CLA/MAX/BAL) ; un mode 3 rendrait `MOD?`, ce qui est le
  comportement VOULU de la fonction existante (jamais un nom inventé), mais
  c'est un rappel que cette table devra être étendue le jour où le
  protocole nomme ce mode.
- **Seuils de la barre LIEN** : proposés, pas mesurés (§4) — à établir sur
  des sessions réelles avant de les figer.
- **Marge verticale de 1 px** (§3) : tenue sur le papier, à confirmer à
  l'implémentation sur l'écran réel.
- **Extension de structure nécessaire** : `AircEcranTexte` doit porter deux
  booléens supplémentaires (inversion, phase de clignotement) — non
  spécifiée ici en détail (ce serait déjà du code), seulement requise.
