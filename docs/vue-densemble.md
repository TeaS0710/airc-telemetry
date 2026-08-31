# Software — firmware embarqué, liaison, exploitation PC

> Document d'origine du projet (août 2026), conservé tel quel : la vue d'ensemble en français.
> Le point d'entrée en anglais est le [`README.md`](../README.md) à la racine du dépôt.

> **Périmètre baseline : « board only ».**
> On n'utilise que ce qui est **sur** la T-Beam Supreme. Aucun capteur externe,
> aucun bus iBUS, aucun radar. Ce qui est lourd — physique, inférence, analyse —
> part sur le **PC portable**.
>
> Objectif : un système de **logging et d'assistance au pilotage de type F1 /
> avion de ligne**, qui communique en direct avec le PC sur plusieurs centaines de
> mètres, et qui sert **aux deux véhicules** (speedrun et touring).

| Document | Contenu |
|---|---|
| **[`CDC.md`](CDC.md)** | **Le cahier des charges — exigences numérotées et vérifiables. À valider avant toute ligne de code.** |
| **[`baseline.md`](baseline.md)** | **L'inventaire complet — 116 fonctions, du signal brut à la fonction apprise — et le budget d'énergie** |
| **[`plan-de-build.md`](plan-de-build.md)** | **L'ordre du travail — 8 jalons, chacun avec son critère de sortie** |
| **[`tutoriel.md`](tutoriel.md)** | **De la boîte au premier flash** — écrit pour qui ne fait pas d'embarqué |
| [`materiel.md`](materiel.md) | Le matériel réel (NB4+, MAX5, 1600 kV 12S) et les fréquences qui en découlent |
| [`features.md`](features.md) | Les fonctions, par phase, avec ce qui est faisable **board only** |
| [`signaux.md`](signaux.md) | **Tout ce qu'on peut extraire de deux capteurs** — l'arbre de dérivation et les croisements |
| [`decoupage.md`](decoupage.md) | Les quatre contextes d'exécution, la règle de placement, les budgets |
| [`stack.md`](stack.md) | **La stack expliquée** — ce qui change en embarqué, couche par couche |
| [`robustesse.md`](robustesse.md) | Erreurs, valeurs aberrantes, modes dégradés, tests |
| [`usage.md`](usage.md) | La séquence terrain : du stand au run, du run au rapport |
| [`exploitation.md`](exploitation.md) | Formats, fusion, analyse, dashboard, alertes |

---

## 1. Le principe : la carte acquiert, le PC pense

```
┌─ VÉHICULE ─────────────────────────┐        ┌─ SOL ────────────────┐
│  LilyGO T-Beam Supreme             │        │  TTGO LoRa32 V2.1    │
│  ESP32-S3 · 2×240 MHz · 8 Mo PSRAM │  915   │  ESP32 · OLED        │
│                                    │◄──────►│                      │
│  ACQUÉRIR — horodater — détecter   │  MHz   │  RX · CRC · RSSI     │
│  ENREGISTRER — TRANSMETTRE         │        │  pont USB CDC        │
└────────────────────────────────────┘        └──────────┬───────────┘
                                                         │ USB
   Le firmware ne fait AUCUN calcul lourd.               ▼
   Il fait ce que le PC ne peut pas faire :        ┌───────────────┐
   être à bord, à l'heure, sans jamais rater       │  PC PORTABLE  │
   un échantillon.                                 │               │
                                                   │  fusion, EKF  │
                                                   │  physique     │
                                                   │  inférence    │
                                                   │  dashboard    │
                                                   │  ALERTES      │
                                                   └───────────────┘
```

**Le partage est net.** Le firmware garantit une chose : un flux horodaté,
complet, jamais interrompu. Le PC fait tout le reste. C'est ce qui permet
d'itérer vite sur les fonctions intelligentes (côté PC, en Python, rechargeable
en 2 secondes) sans jamais toucher au firmware.

Le firmware ne garde à bord que ce qui **doit** y être :
la cadence d'échantillonnage, la base de temps, et les **détections d'urgence**
qui doivent survivre à une coupure du lien radio.

---

## 2. Ce qu'on a en baseline, et ce qui arrive après

| | **A — board only** | **B — capteurs externes** | **C — aéro active** |
|---|---|---|---|
| Échéance | maintenant | dès l'iBUS branché | moyen / long terme |
| Capteurs | **carte seule** | + ADXL375 Qwiic, + iBUS FlySky | inchangés |
| IMU | QMI8658 6 axes (±16 g) | + ADXL375 ±200 g | |
| Moteur | **rien** | **RPM ×2, T moteur ×2, T ESC ×2, U pack** | |
| Entrée pilote | **rien** | **gaz, direction (iBUS-Servo)** | |
| **Actionnement** | **aucun** | **aucun** | **aileron, prise d'air, diffuseur** |
| Ce que ça débloque | trajectoire, dynamique, tours, delta-time, g-g, chocs, **régime moteur, désynchro** | équilibrage thermique, patinage certain, lancement, retour sur l'écran radio | traînée réduite, appui au lancement |
| **UART utilisés** | **1 / 3** (GPS) | **3 / 3** | 3 / 3 |

> **Le compte d'UART tombe juste** : l'archivage de la détection d'obstacles a
> supprimé le quatrième besoin. Le point de risque n° 1 de `BUILD.md` §2 —
> décoder l'iBUS-Sensor par le RMT — **n'existe plus.**
>
> **Archivés** : détection d'obstacles · RTK et conduite autonome · Tier 0
> parachute · banc à rouleaux de démarrage. Voir [`CDC.md`](CDC.md) §1.3b.

⚠️ **Le magnétomètre QMC6310 est ignoré dès le départ** : 80× le champ terrestre
à 10 cm des câbles de puissance (`BUILD.md` §6). Cap = gyro + route GPS.

---

## 3. Architecture logicielle embarquée

### 3.1 Répartition sur les deux cœurs

| | **Cœur 1 — temps réel** | **Cœur 0 — best effort** |
|---|---|---|
| Tâches | échantillonnage QMI8658 1 kHz, GPS, BME280, horodatage, détecteurs d'urgence | ring buffer, radio, SD, OLED, console USB |
| Interdits | écriture flash / SD, `malloc`, WiFi, BT | — |
| Lien | file d'attente lock-free vers le cœur 0 | — |

Même en baseline sans boucle de contrôle, la séparation est maintenue : c'est ce
qui rend le firmware réutilisable tel quel quand la phase B ajoutera l'iBUS, puis
quand une éventuelle phase D ajoutera de l'actionnement.

### 3.2 Débit et stockage

Baseline, tous capteurs de la carte actifs. ⚠️ **L'accéléromètre passe à 4 kHz** :
l'ordre de rotation moteur est à ~1 142 Hz avec le combo réel, donc inaccessible
à 1 kHz. Justification complète dans [`materiel.md`](materiel.md) §2.

| Source | Cadence | Débit |
|---|---|---|
| QMI8658 accéléromètre | **4 kHz** | 24,6 ko/s |
| QMI8658 gyroscope | 1 kHz | 6,2 ko/s |
| MAX-M10S | 10 Hz | 0,3 ko/s |
| BME280 | 10 Hz | 0,1 ko/s |
| **Total** | | **~31 ko/s** |

| Usage | Durée | Volume | Tient en PSRAM (8 Mo) ? |
|---|---|---|---|
| **Speedrun** — 1 run | 10,3 s | **320 ko** | ✅ largement |
| **Touring** — session courte | 4 min | 7,4 Mo | ✅ à la limite |
| Touring — session longue | 30 min | 56 Mo | ❌ → écriture SD continue |

D'où **deux modes de log**, et c'est la baseline qui sert les deux véhicules :

| Mode | Pour | Comportement |
|---|---|---|
| **RAFALE** | speedrun | tout en PSRAM, **zéro écriture SD pendant le run**, vidange après la ligne |
| **CONTINU** | touring | PSRAM en tampon d'absorption, écriture SD par blocs de 32 ko depuis le cœur 0 |

Dans les deux cas, le cœur 1 n'écrit jamais sur la SD (discipline n° 2 de
`BUILD.md` §4). En mode RAFALE elle devient une propriété structurelle.

**Pré-déclenchement gratuit** : le ring buffer contient déjà les secondes qui
précèdent la détection de départ. On ne rate jamais un lancement.

### 3.3 Liaison radio — le calcul, et pourquoi le LoRa suffit en baseline

Temps d'antenne LoRa SF7 / BW500 / CR4-5, en-tête explicite, CRC :

⚠️ **Ce tableau a été faux jusqu'au correctif du défaut D2** (`phase-0.md`
§3.1) : il décrivait une trame d'état de 18 o **que le firmware n'a jamais
émise** — il envoyait la charge d'un `AircGnss`, soit un paquet de 50 o. Les
valeurs ci-dessous sont celles des paquets réellement émis, recalculées par
`firmware/vehicule/tests/test_radio.cpp`.

| Paquet | Charge utile | Paquet | Temps d'antenne | Cadence | Occupation |
|---|---|---|---|---|---|
| `CHAUD` — position, vitesse, qualité | 16 o | 24 o | **15,4 ms** | 25 Hz | 38,6 % |
| `FROID` — état système **et position** | 25 o | 33 o | 18,0 ms | 5 Hz | 9,0 % |
| `EVT` — alarme, prioritaire | 20 o | 28 o | 16,7 ms | à l'occurrence | dans la réserve |
| | | | | **Total périodique** | **47,6 %** |

**Latence bout en bout : 15,4 ms de temps d'antenne + ≤ 40 ms d'attente
d'ordonnancement.** Dans le budget de 30-50 ms, avec 52 % de canal libre pour la
voie montante, les alarmes et les retransmissions. Une alarme n'attend que la
fin du paquet en cours : **32,1 ms** au pire en CLASSIQUE.

> À titre de comparaison, le budget de `docs/architecture.md` §4.2 — 50 Hz de
> paquets « hot » — donnerait **87 % d'occupation** et ne passerait pas. Ce budget
> avait été calculé pour du FSK, pas du LoRa.

**Le facteur limitant n'est pas la latence, c'est le débit.** Il le deviendra en
phase B, quand l'ADXL375 (3,2 kHz) et l'iBUS s'ajouteront.

→ **Décision** : baseline en **LoRa SF7/BW500**, derrière une **interface radio
abstraite**. Le SX1262 fait aussi du **GFSK jusqu'à 300 kbps** avec la même
antenne : c'est le levier de la phase B, et il ne coûtera qu'une implémentation
de l'interface, pas une refonte.

Repli longue portée : **LoRa SF7/BW125** (+11 dB, 82 ms) pour la balise de fin de
run et le retour au stand.

⚠️ À vérifier avant la première sortie : la **légalité du 915 MHz** sur le lieu
d'usage. `docs/architecture.md` parlait de 869 MHz, qui est la bande européenne.

### 3.4 Vidange des logs — le WiFi redevient légal au stand *(❌ non implémenté)*

> ❌ **Rien de ce paragraphe n'est écrit dans le firmware.** `grep -i wifi` sur
> `firmware/vehicule/src` ne trouve que des commentaires : aucun pilote
> WiFi, aucun Bluetooth, aucun point d'accès, aucun serveur HTTP
> ([`phase-0.md`](phase-0.md) §3.2 **D13**). **Aujourd'hui la vidange se fait en
> retirant la carte microSD**, ou par la console USB CDC. Ce qui suit décrit la
> cible, pas l'état du code.

La règle « couper WiFi et BT » (`BUILD.md` §4) vaut **pendant le run** : 2,4 GHz
partagé avec la FlySky, et gigue des piles logicielles. Au stand, voiture à
l'arrêt, radio de commande éteinte, elle ne s'applique plus.

| Mode | WiFi | Débit de vidange | |
|---|---|---|---|
| **STAND** | AP + serveur HTTP | 175 ko en < 1 s | ❌ cible |
| **RUN** | coupé | — | — |

Par LoRa la même vidange prendrait plusieurs minutes. Transition explicite,
jamais automatique.

⚠️ Quand ce sera écrit, la coupure de l'AP en sortant de STAND devra l'être
**en même temps** que l'AP lui-même : ENF-404 n'est pas une règle de propreté,
c'est une contrainte de cohabitation. Un AP qui reste levé pendant un run ne
dégrade pas la télémétrie, **il dégrade le pilotage de la voiture** sur la même
bande 2,4 GHz que la liaison FlySky.

---

## 4. Arborescence proposée

```
software/
├── README.md · features.md · usage.md · exploitation.md
│
├── firmware/
│   ├── commun/          ← C99 : trames, CRC, contrôles de plausibilité
│   ├── vehicule/        T-Beam Supreme      (PlatformIO)
│   └── sol/             TTGO LoRa32         (PlatformIO)
│
├── pc/
│   ├── protocole.py     GÉNÉRÉ depuis firmware/commun/ — jamais écrit à la main
│   ├── ingest.py        port série sol → décodage → flux temps réel
│   ├── import.py        log SD/WiFi → fusion → Parquet
│   ├── analyse/         EKF, physique, features apprises
│   ├── alertes/         moteur de règles, hiérarchie EICAS (cf. exploitation.md)
│   ├── dashboard/       serveur local + page web
│   └── report.py        rapport de run
│
└── sim/
    ├── fake_vehicule.py émet des trames plausibles sur un port série
    └── replay.py        rejoue un log dans toute la chaîne PC
```

`firmware/commun/` est écrit en **C99 sans aucune dépendance** et porte la
définition unique du protocole **et des contrôles de plausibilité**. Il compile à
l'identique sur l'ESP32, sur la station sol, sur le PC et sous fuzzer.

Une seule source de vérité, donc : pas de dérive silencieuse entre l'émetteur et
le décodeur — le bug le plus coûteux de ce type de projet, parce qu'il ne se voit
qu'à l'analyse, une fois le run passé. Et les mêmes règles de validation
s'appliquent aux trois étages. Voir [`stack.md`](stack.md) §2.3 et
[`robustesse.md`](robustesse.md) §3.

---

## 5. Ordre de travail

Le graphe complet des lots et de leurs dépendances est dans
[`decoupage.md`](decoupage.md) §5. En résumé :

> **Quatre lots sur huit ne dépendent d'aucun matériel** — le protocole, le
> simulateur, la chaîne PC, le dashboard et les alertes. Ce sont ceux qui portent
> l'essentiel de la valeur perçue. Quand les cartes arrivent, le PC les attend
> déjà.

---

## 6. Décisions ouvertes

- [ ] Framework : **PlatformIO + Arduino-ESP32** (recommandé — bâti sur ESP-IDF,
      donc accès aux tâches épinglées, RMT, DMA, tout en gardant RadioLib,
      TinyGPS++, SdFat) vs ESP-IDF pur.
- [ ] Langage PC : **Python** (recommandé — écosystème d'analyse, itération
      rapide, et le temps réel n'est pas côté PC).
- [ ] Bande radio : 915 MHz vs 868 MHz selon le lieu d'usage.
- [ ] **Statut de `docs/architecture.md`** : le document décrit une architecture
      (Tier 0/1/2, Teensy, Pixhawk v6X, RTK, parachute) qui n'est pas celle
      retenue. Son **savoir technique** reste précieux et est cité ici en
      référence. À archiver explicitement pour éviter la confusion.
- [ ] Idem `docs/perception-obstacles.md` (conclut lidar puis se révise en radar)
      et `docs/demarreur.md` vs `docs/demarreur-hybride.md`.
