# Premier allumage — procédure

> **À quoi sert ce document.** Suivi dans l'ordre, il te donne les **six
> mesures** qui manquent au dossier et tranche les contradictions que personne
> ne peut lever sans matériel.
>
> Compte **une heure**. Fais-le assis, au calme, pas au bord d'une piste.

> ### ⚠️ Ce qui a changé depuis le premier allumage du 5 août 2026
>
> Les deux cartes **ont déjà tourné**. Le premier allumage a corrigé trois
> affirmations fausses du dossier (voir `materiel-verifie.md`) et a laissé
> **un seul échec : la carte microSD**.
>
> Depuis, tout le chemin SD a été **réécrit** — SDIO → SPI, brochage sourcé,
> bus partagé avec la centrale inertielle, verrou d'exclusion mutuelle,
> compteurs d'arbitrage. **Rien de cela n'a jamais tourné sur le matériel.**
>
> **Cette séance a donc deux objets, et deux seulement :**
>
> 1. **la microSD** — étape 2 bis, c'est le cœur ;
> 2. **A02 / la centrale inertielle** — étape 2, la contradiction est
>    **toujours dans le code** et son cas silencieux est décrit là.
>
> Le reste (radio, GNSS, OLED, PSRAM, I²C) a déjà répondu une fois. Vérifie-le
> en passant, ne t'y attarde pas.

---

## Avant de commencer

**Ce qu'il te faut**

- les deux cartes, un câble USB-C par carte
- la carte microSD
- le PC portable, sur secteur
- de quoi noter — tu vas relever des chiffres

**Ce que tu ne branches PAS encore**

⚠️ **Pas de batterie 1S sur la carte véhicule.** Tout le premier allumage se
fait sur USB. Une carte alimentée en USB peut être coupée d'un geste ; une
carte sur batterie, non.

⚠️ **Pas d'ESC, pas de moteurs, rien de la voiture.** On vérifie le système
seul avant de l'approcher d'un engin qui peut faire mal.

---

## Étape 0 — Préparer la carte SD

Branche la microSD sur le PC, puis :

```bash
cd airc-telemetry
./preparer-sd.sh /media/$USER/<nom-du-volume>
```

Le script crée l'arborescence, copie la configuration et **calcule les CRC32**.

**Ce qui doit s'afficher**

```
/config/vehicule-A.cfg      copié · CRC32 posé
/config/terrain-GABARIT.cfg copié · CRC32 posé
/config/alertes.cfg         copié · CRC32 posé
/runs/                      créé
```

⚠️ **Trois valeurs sont encore à `A_MESURER`** dans `vehicule-A.cfg` :
`masse_g`, `diametre_pneu_um`, `rapport_final_x1000`.

Le firmware **refusera d'armer** tant qu'elles valent 0 — c'est voulu. Sans
elles, toute la chaîne aérodynamique produit des chiffres faux d'un facteur
inconnu. Tu peux flasher et démarrer sans, mais pas armer.

Pour le premier allumage, laisse-les à `A_MESURER`. On les mesurera après.

---

## Étape 1 — Flasher la station sol *(la moins risquée, on commence par elle)*

La station sol ne pilote rien et ne touche à aucun capteur. Si quelque chose
se passe mal, il ne se passe rien.

```bash
cd software/firmware/sol
../../.venv-pio/bin/pio run --target upload --upload-port /dev/ttyACM0
```

**Ce qui doit s'afficher** — `Writing at 0x...` puis `Hash of data verified`,
et enfin `Leaving... Hard resetting via RTS pin`.

Puis ouvre la console :

```bash
../../.venv-pio/bin/pio device monitor --port /dev/ttyACM0
```

**Ce que tu dois voir au démarrage**

| Ligne attendue | Ce qu'elle prouve |
|---|---|
| `AI_RC station sol` + version | le binaire est bien le nôtre |
| `PSRAM : 2097152 octets` | la PSRAM quad est vue *(⚠️ si 0, `memory_type` est faux)* |
| `SX1262 : OK` | la radio répond |
| `OLED 0x3C : OK` | l'écran répond |
| `attente vehicule` | elle est prête et écoute |

**Sur l'écran OLED** : le nom, le mode radio, et `--- pas de vehicule ---`.

⚠️ **Si la PSRAM affiche 0**, arrête-toi. Ce n'est pas grave mais c'est un
défaut de configuration à corriger avant d'aller plus loin.

---

## Étape 2 — Flasher le véhicule

```bash
cd software/firmware/vehicule
../../.venv-pio/bin/pio run --target upload --upload-port /dev/ttyACM1
../../.venv-pio/bin/pio device monitor --port /dev/ttyACM1
```

**Ce qui doit s'afficher — l'auto-test**

Il est **bloquant** par conception : un défaut silencieux au stand coûte un run
entier. Il liste chaque source :

```
A01 PSRAM        8388608 octets      OK
A02 QMI8658      identifiant 0x..    ???
A03 QMC6310 0x1C                     OK
A04 BME280  0x77                     OK
A05 AXP2101 0x34                     OK
A06 PCF8563 0x51                     OK
A07 GNSS     UBX répond              OK
A08 SX1262                           OK
A09 microSD  montée, inscriptible    OK
```

### ⚠️ A02 — la contradiction est TOUJOURS DANS LE CODE (vérifié le 5 août)

Ne te fie pas au souvenir « A02 est passé ». **Les deux constantes sont
inchangées dans l'arbre**, et elles lisent le **même registre 0x00** :

| Qui | Fichier | Attend |
|---|---|---|
| l'auto-test | `autotest.h:78` `AUTOTEST_QMI8658_ID_ATTENDU` | **`0x7C`** |
| le pilote | `capteurs/qmi8658.cpp:344` `identite_attendue` | **`0x05`** |

Elles ne peuvent pas avoir raison toutes les deux.

⚠️ **Et le cas `0x7C` est le cas silencieux.** Si la puce répond `0x7C` :

1. **A02 affiche `OK`** — l'auto-test fait sa propre lecture brute
   (`at_qmi8658_identifiant`), il ne regarde pas l'état du pilote ;
2. le pilote, lui, **refuse de s'initialiser** (`QMI8658_E_IDENTITE`) et
   n'imprime qu'**une seule ligne** au milieu d'une vingtaine :
   `[boot] QMI8658 : WHO_AM_I inattendu` ;
3. `imu_ok` est **explicitement jeté** (`principal.cpp:3437 (void)imu_ok;`) :
   rien ne bloque l'armement ;
4. `qmi8658_lire_fifo()` rend **0 pour toujours** (`!e->initialise`) ;
5. **aucun détecteur de source muette ne couvre l'accéléromètre ni le gyro** —
   `sources_muettes` ne surveille que le GNSS (`principal.cpp:2876`).

**Résultat : un run qui s'arme, qui écrit, qui produit un rapport — et dont la
voie inertielle est vide, avec un auto-test au vert.** C'est exactement le
défaut que ce projet combat.

**Ce que tu dois faire, dans cet ordre :**

1. lis la ligne `A02 QMI8658 ... id=0x?? attendu=0x7C` — **note la valeur `id=`** ;
2. **cherche explicitement la ligne `[boot] QMI8658 :`** dans le flot de démarrage.
   Elle doit dire `aucun` (pas d'échec). Si elle dit `WHO_AM_I inattendu`,
   **arrête-toi** : la centrale est morte quoi qu'affiche A02 ;
3. dis-moi les deux, je corrige celui des deux fichiers qui a tort.

### Puis la PSRAM

⚠️ **Elle doit afficher `8388608 octets`** (`A01 PSRAM ... attendu=8388608`).
Si elle affiche 0, le `memory_type` n'a pas pris et **le tampon de log est
impossible** — donc pas de pré-déclenchement, donc on rate tous les lancements.
C'est bloquant, on s'arrête là.

*(Rappel : `memory_type` vaut désormais `qio_qspi`. La PSRAM de cette carte est
QUAD, pas octale — le premier allumage l'a établi, voir `materiel-verifie.md`.)*

---

## Étape 2 bis — **la microSD**, la seule chose qui a changé depuis

> **Pourquoi une étape à elle seule.** Au premier allumage, la microSD était le
> **seul** échec. Le firmware la pilotait en SDIO sur six broches **inventées**.
> Elle est en réalité en **SPI**, sur un bus **physiquement partagé avec la
> centrale inertielle**. Tout ce qui suit a été réécrit pour ça, et **rien de
> tout cela n'a jamais tourné**. Cette étape est le seul juge.

### Le brochage désormais dans le code

| Signal | GPIO | Source |
|---|---|---|
| MOSI | 35 | `[S1]` `[S2]` |
| SCK | 36 | `[S1]` `[S2]` |
| MISO | 37 | `[S1]` `[S2]` |
| **CS carte SD** | **47** | `[S1]` `[S2]` (`SPI_CS`, aliasé `SDCARD_CS`) |
| **CS centrale** | **34** | `[S2]` (`IMU_CS`) |

`[S1]` = fil LilyGO issue #140 · `[S2]` = `utilities.h`, bloc
`T_BEAM_S3_SUPREME`. Les deux mêmes fils portent les deux puces : **seul le CS
les sépare**.

### 1. À l'allumage — les trois lignes à chercher, dans l'ordre

| Ce que tu cherches | Ce que ça veut dire |
|---|---|
| **absence** de toute ligne `[sd] montage REFUSE …` | ✅ **la carte est montée.** Le succès est SILENCIEUX : seul l'échec parle |
| `[sd] montage REFUSE — microSD en SPI, bus partage 35/36/37, CS 47 …` | ❌ la carte n'a pas répondu. Note-le et passe au point 4 ci-dessous |
| `[boot] config : blocage=0x……` | le **bit 0** (`0x00000001`) allumé = fichier de config illisible, donc carte non lue |
| `[boot] journal : pret (defaut 0)` | ✅ le journal accepte d'écrire |
| `[boot] journal : REFUSE (defaut N)` | ❌ **note N** — voir la table des défauts plus bas |

### 2. La ligne d'auto-test — c'est elle le verdict

```
A09 microSD      OK libre=30412544 kio
```

- **`OK`** — la carte est montée **et** un fichier témoin `/airc_test.tmp` a été
  écrit, relu, comparé octet à octet, puis supprimé. C'est un aller-retour réel
  sur le bus partagé, pas une présence.
- **`ABSENT`** — le montage a échoué.
- **`libre=…` en kio** doit être **cohérent avec ta carte**. Une carte de 32 Go
  quasi vide affiche de l'ordre de 3 × 10⁷ kio. ⚠️ **Un `libre=0` avec un `OK`
  est suspect** — relève-le.

**Sur l'OLED**, ligne 4 : `SD libre <N> Mio`. Même chiffre, en mégaoctets.

A09 est **bloquant par conception** : tant qu'il n'est pas `OK`, l'armement est
refusé. C'est voulu — un run sans log est un run perdu.

### 3. La ligne d'arbitrage du bus partagé — **nouvelle, et il faut la lire**

Elle ne sort **que quand un compteur bouge** (une ligne identique répétée à 1 Hz
noierait la seule qui informe) :

```
[spi2] refus_acq=0 (0 ech perdu, FIFO) refus_jrn=0 depassements=0 tronquees=0 \
       | detention_max=1234 us (plafond 8000) attente_jrn_max=210 us \
       | DEBORDEMENTS_FIFO=0 (= ECHANTILLONS PERDUS)
```

**Comment la lire — la distinction ne doit jamais être aplatie :**

| Champ | Unité | Ce que ça veut dire |
|---|---|---|
| `refus_acq` | événements | le cœur 1 a trouvé le bus occupé et a renoncé. **Aucun échantillon perdu** : ils restent dans le FIFO matériel |
| `refus_jrn` | événements | le journal a attendu le bus plus que le plafond |
| `depassements` | événements | le journal a **retenu** le bus plus de 8 ms |
| `tronquees` | événements | un échange a été abandonné en cours — octets douteux **des deux côtés** |
| `detention_max` | µs | **pire détention mesurée**. À comparer au plafond affiché |
| `DEBORDEMENTS_FIFO` | événements | **le seul compteur de perte réelle** |

⚠️ **Le chiffre qui décide, c'est `DEBORDEMENTS_FIFO`.** `refus_acq` peut monter
sans qu'un seul échantillon soit perdu. Ne les additionne jamais.

⚠️ **`detention_max` est le chiffre à me rapporter en priorité.** Voir
l'avertissement en fin d'étape 5.

### 4. Si A09 échoue — ce qu'il faut noter, et rien de plus

| `defaut N` de `[boot] journal` | Nom | Sens |
|---|---|---|
| 0 | `AUCUN` | — |
| 3 | `CARTE_ABSENTE` | le montage a échoué franchement |
| 4 | `CARTE_ILLISIBLE` | — |
| **5** | **`CARTE_SATUREE`** | ⚠️ **peut aussi vouloir dire « volume jamais monté »** — voir ci-dessous |
| 6 | `DOSSIER_IMPOSSIBLE` | `/runs` non créable |
| 7 | `FICHIER_IMPOSSIBLE` | `vehicule.bin` non ouvrable |

⚠️ **Piège connu, vérifié dans le code :** si la carte est présente mais **non
formatée en FAT/exFAT**, tu verras `[sd] montage REFUSE` **et**
`[boot] journal : REFUSE (defaut 5)` — soit *carte saturée*, alors que la vraie
cause est *volume non monté*. **Ne conclus pas que la carte est pleine.**
Reformate-la en FAT32 ou exFAT et recommence.

**Vérifie d'abord le trivial**, dans cet ordre : carte réellement insérée et
enfoncée · carte formatée FAT32 ou exFAT · `./preparer-sd.sh` passé dessus.
Ce n'est qu'après ces trois-là qu'un échec A09 accuse le brochage.

---

## Étape 3 — Les six mesures qui manquent au dossier

C'est le cœur de la séance. Ces six grandeurs ont été **calculées ou simulées**
mais jamais mesurées. Elles décident si un run pourra servir de référence.

Laisse la carte tourner **dix minutes**, immobile sur la table, puis relève ce
que la console imprime à 1 Hz.

| # | À relever | Exigence | Où le lire **réellement** |
|---|---|---|---|
| **U1** | charge CPU | ≤ 30 % | `AircSys.charge_cpu_pct` → **dashboard** ou rapport |
| **U2** | gigue d'échantillonnage, 99,9ᵉ centile | ± 5 % | rapport, à partir des horodatages du log |
| **U3** | marge de pile minimale | ≥ 30 % | `AircSys.marge_pile_min_pct` → **dashboard** ou rapport |
| **U4** | durée maximale de détention du bus SD | *à établir* | ⚠️ ligne console **`[spi2] detention_max=`** — voir étape 2 bis |
| **U5** | latence bout en bout véhicule → PC | ≤ 50 ms | station sol |
| **U6** | consommation en STAND, VEILLE, SOMMEIL | *à établir* | `mA`, sur batterie uniquement |

⚠️ **Correction : ces grandeurs ne sortent PAS sur la console USB** (contrairement
à ce que disait ce document). Elles voyagent dans les trames `SYS` et `DIAG` :
tu les lis au **dashboard** ou dans le **rapport**. La seule exception est U4.

⚠️ **U4 ne se lit pas comme prévu.** `StatsJournal.duree_max_ecriture_us` est
bien **mesuré** dans `journal.cpp`, mais il n'est **publié nulle part** — ni
console, ni trame, ni log. En attendant, le chiffre exploitable est
`detention_max` de la ligne `[spi2]`, qui borne toute détention du bus, écriture
comprise.

**Note les chiffres, même ceux qui passent.** Un budget vérifié vaut un budget
mesuré ; un budget supposé ne vaut rien.

⚠️ **Ne fais pas U6 sur USB** — l'alimentation USB fausse la mesure. Cette
seule mesure se fera plus tard sur batterie, quand le reste sera validé.

---

## Étape 4 — La liaison

Les deux cartes allumées, à un mètre l'une de l'autre.

**Sur la station sol**, l'OLED doit passer de `--- pas de vehicule ---` à
l'affichage de la vitesse, de l'état et du RSSI.

**Sur le PC** :

```bash
cd software
.venv/bin/python pc/ingest.py --port /dev/ttyACM0 --sortie runs/essai/sol.bin
```

Puis, dans un autre terminal :

```bash
.venv/bin/python pc/dashboard/serveur.py --source /dev/ttyACM0 \
    --accel-mg-par-lsb 0.48828125 --capacite-pack-mah 3500
```

Ouvre `http://127.0.0.1:8770/`.

**Ce que tu dois voir** : la vitesse à zéro, le fix GNSS qui monte en
satellites, le RSSI qui s'affiche, l'état `STAND`.

⚠️ **Le GNSS met 30 s à 2 min pour son premier fix**, et il lui faut voir le
ciel. Près d'une fenêtre au minimum. Tant qu'il n'a pas de fix, le dashboard
affichera `fix insuffisant` **avec sa raison** — c'est le comportement correct,
pas une panne.

---

## Étape 5 — Un premier log

Sans rien faire rouler. Objectif : vérifier que la chaîne complète écrit,
transmet et se relit.

1. arme depuis la station sol *(bouton)* ou depuis le dashboard
2. laisse tourner **deux minutes**, en bougeant la carte à la main —
   inclinaisons, rotations, quelques chocs légers sur la table
3. **désarme proprement** — c'est le désarmement qui écrit le pied de run
4. ⚠️ **attends 3 s après le désarmement avant de couper.** La fermeture du run
   fait une dernière écriture SD ; couper pendant, c'est fabriquer soi-même le
   fichier tronqué qu'on cherche à détecter
5. éteins, sors la carte SD, branche-la sur le PC

### 5.a — Ce qui doit être APPARU sur la carte

Regarde la carte **avant** de lancer quoi que ce soit :

```bash
find /media/$USER/<volume>/runs -type f -printf '%s\t%p\n'
```

**Le chemin exact attendu** (`journal.h` : `JOURNAL_RACINE_RUNS` +
`JOURNAL_NOM_FICHIER`) :

```
/runs/AAAAMMJJ_HHMMSS/vehicule.bin
```

| Ce que tu vois | Ce que ça dit |
|---|---|
| `/runs/20260805_143012/vehicule.bin` | ✅ le RTC était valide, le dossier est daté |
| `/runs/SANSRTC_00000123/vehicule.bin` | ⚠️ **le RTC n'était pas valide.** Ce n'est pas une panne : le firmware **refuse de fabriquer une date plausible** et le dit dans le nom. Le nombre est le temps depuis le démarrage, en secondes. **Signale-le-moi** |
| `/runs/…_1/vehicule.bin` *(suffixe)* | deux runs dans la même seconde RTC, ou RTC absente. Normal |
| **`/runs/` vide, ou pas de `/runs/`** | ❌ rien n'a été écrit. Relis `[boot] journal :` et A09 |
| un `/airc_test.tmp` **resté** à la racine | ⚠️ le témoin d'auto-test n'a pas été supprimé — **signale-le**, l'écriture a réussi mais pas l'effacement |

⚠️ **La taille compte.** Deux minutes en mode CONTINU font des **méga-octets**.
Un `vehicule.bin` de quelques kilo-octets = l'en-tête est passé et **les blocs
ne passent pas**. C'est le symptôme d'un bus qui refuse, pas d'un run court.

### 5.b — Le pied de run : comment savoir qu'il est là

C'est **la** question. Le pied de run (CDC EF-208) est la **dernière trame du
fichier**, et lui seul distingue une fin propre d'une coupure d'alimentation.

```bash
cd airc-telemetry
.venv/bin/python pc/ingest.py /media/$USER/<volume>/runs/<le-dossier>/vehicule.bin
```

**Trois choses doivent concorder — et il faut les trois :**

1. l'ingest annonce **`fin_normale = 1`** *(pas seulement « pied présent »)* ;
2. un événement **`FIN_RUN`** figure dans la liste, **juste avant** le pied ;
3. le nombre de blocs annoncé par le pied **égale** le nombre de blocs lus.

⚠️ **Le cas à ne pas confondre.** Un fichier **sans** pied se relit très bien :
`pc/ingest.py` le lit jusqu'au bout et rend des données parfaitement
exploitables. **L'absence de pied ne provoque aucune erreur** — c'est un
**champ**, pas un plantage. Si tu ne le vérifies pas explicitement, tu ne le
verras pas. Le corpus contient d'ailleurs un cas exprès pour ça
(`sim/corpus/tronque-sans-pied.bin`) : compare si tu as un doute.

### 5.c — Puis le rapport

```bash
.venv/bin/python pc/rapport.py runs/<le-dossier>/vehicule.bin \
    --sortie /tmp/premier-rapport.html
```

**Ce qui prouve que la chaîne tient de bout en bout**

- le rapport se génère **sans erreur**
- il annonce une **fin normale**
- ⚠️ **le nombre d'échantillons ACC et GYR est NON NUL et cohérent** — deux
  minutes à 4 kHz font de l'ordre de 5 × 10⁵ échantillons par voie. **Un
  rapport complet avec zéro échantillon inertiel est le scénario A02 décrit à
  l'étape 2** : vérifie-le explicitement, rien d'autre ne te le dira
- l'attitude suit tes mouvements de main
- les chocs apparaissent en événements
- les compteurs de renoncement sont **à zéro**

⚠️ **Ce que le rapport n'aura PAS**, et c'est normal : ni CdA, ni C_rr, ni
vitesse de pointe. Ces grandeurs exigent une décélération en roue libre à
vitesse réelle. Le rapport doit les annoncer **indisponibles avec leur
raison** — s'il en publie une, c'est un défaut, dis-le-moi.

### 5.d — ⚠️ LE CHIFFRE QUE J'ATTENDS DE CETTE SÉANCE

Au **désarmement**, le journal ferme le run et relit l'espace libre de la carte.
Cette relecture **parcourt toute la table d'allocation** et **retient le bus
partagé pendant tout le parcours** — le calcul dit de **50 ms à plusieurs
secondes** selon le formatage, contre un plafond annoncé de **8 ms**. Pendant ce
temps la centrale ne peut pas être lue et son FIFO ne tient que **16 ms**.

**Ce n'est pas mesuré. C'est calculé. Toi seul peux le trancher.**

Juste après le désarmement, relève **la dernière ligne `[spi2]`** :

| Ce que tu lis | Ce que ça veut dire |
|---|---|
| `detention_max` ≤ **8000** µs et `DEBORDEMENTS_FIFO=0` | ✅ le calcul était pessimiste. On garde tel quel |
| `detention_max` ≫ 8000 µs, `DEBORDEMENTS_FIFO` > 0 | ❌ **confirmé.** Il faut supprimer cette relecture du chemin de fermeture. **Ne fais pas de run de référence avant que je l'aie corrigé** |

**Note le formatage de ta carte** (`FAT32` ou `exFAT`) en même temps : l'écart
entre les deux est d'un facteur ~50 sur ce chemin précis.

---

## Si quelque chose se passe mal

**Ne cherche pas à corriger sur le moment.** Relève et rapporte :

- la sortie console complète *(elle est horodatée)*
- ce que l'OLED affichait
- ce que tu faisais à l'instant précis

Le décodeur d'exceptions ESP32 est déjà actif dans la configuration : un
plantage rendra une **pile d'appels lisible**, avec les noms de fonctions.
C'est exactement ce qu'il me faut.

---

## Après cette séance

Dans l'ordre :

1. **le verdict A09 + la ligne `[spi2] detention_max`** — c'est ce qui décide
   si le chemin SD est bon ou s'il faut sortir la relecture d'espace libre du
   chemin de fermeture *(étape 5.d)*
2. **A02 : la valeur `id=` ET la ligne `[boot] QMI8658 :`** — les deux, pas
   l'une des deux ; je corrige alors celui des deux fichiers qui a tort
3. **les six mesures U1 à U6** — elles ferment le dossier de la phase 0
4. **les trois valeurs `A_MESURER`** — masse, diamètre de pneu, rapport final ;
   sans elles, pas d'armement et pas de chaîne aérodynamique
4. **CDC révision H** — le renversement loisir/speedrun et le contrat de
   conception de l'interface
5. **l'UI** — modèle 3D, alertes vocales, journal de bord, vue smartphone

⚠️ **Ce que cette séance ne prouve PAS.** Elle valide le système *au stand*, à
l'arrêt, sur table. Elle ne dit rien du comportement à 100 km/h avec deux ESC
qui découpent à 16 kHz à quinze centimètres du magnétomètre. C'est la séance
suivante, et elle se fera avec les données de celle-ci en main.
