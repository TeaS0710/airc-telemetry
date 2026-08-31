# Découpage — où tourne quoi, et pourquoi

> Le projet ne se coupe pas en deux mais en **quatre contextes d'exécution**, qui
> n'ont ni les mêmes contraintes, ni le même droit à l'erreur, ni la même vitesse
> d'itération. Une fonction mal placée est soit impossible, soit inutile.

---

## 1. Les quatre contextes

```
┌─────────────────────────────────────────────────────────────────────┐
│ ① BORD — TEMPS RÉEL              cœur 1, 1 kHz, échéance dure       │
│    voit chaque échantillon · ne peut jamais bloquer                 │
│    itération : reflash (~30 s)                                      │
└─────────────────────────────────────────────────────────────────────┘
                                 │ file lock-free
┌─────────────────────────────────────────────────────────────────────┐
│ ② BORD — DIFFÉRÉ                 cœur 0, best effort                │
│    pendant le run : log, radio, OLED                                │
│    APRÈS le run : 8 Mo en RAM, 2 cœurs libres, aucune échéance       │
│    itération : reflash                                              │
└─────────────────────────────────────────────────────────────────────┘
                                 │ LoRa 25 Hz
┌─────────────────────────────────────────────────────────────────────┐
│ ③ SOL — station                  le seul à savoir que le lien meurt │
│    itération : reflash                                              │
└─────────────────────────────────────────────────────────────────────┘
                                 │ USB CDC
┌─────────────────────────────────────────────────────────────────────┐
│ ④ PC                             mémoire et CPU illimités à l'échelle│
│    historique multi-runs · modèles appris · dashboard               │
│    itération : ~2 secondes                                           │
└─────────────────────────────────────────────────────────────────────┘
```

**Le contexte ② après le run est le moins évident et le plus utile.** Entre la
ligne d'arrivée et le retour au stand, la carte a 8 Mo de données en RAM, deux
cœurs oisifs et plusieurs dizaines de secondes. Elle peut calculer un **résumé
de run** — FFT, extrema, verdict — et l'envoyer par LoRa avant même qu'on ait
ramassé la voiture. Le pilote a son verdict immédiatement, sans attendre la
vidange WiFi.

---

## 2. La règle de placement

Une fonction va au bord **si et seulement si** elle coche au moins une case :

| Critère | Pourquoi c'est éliminatoire |
|---|---|
| **Elle a besoin du plein débit** | la radio ne porte que 25 Hz sur 1 kHz. Tout ce qui touche à la vibration, aux ordres de rotation, à la détection de choc **ne peut pas** vivre au PC en direct. |
| **Elle doit survivre à la perte du lien** | à 400 m, derrière une carrosserie, le lien tombera. Ce qui doit être vrai quand même est à bord. |
| **Elle doit horodater à la source** | un marqueur d'événement daté par le PC est faux de 20 à 60 ms. Sur un run de 10,3 s, c'est 2 à 6 m. |
| **Elle qualifie la donnée** | un contrôle de plausibilité appliqué après coup ne sait plus distinguer « la voiture a fait quelque chose d'étrange » de « le capteur a menti ». |

Tout le reste va au PC. En particulier :

- tout ce qui a besoin de **plusieurs runs**
- tout ce qui a besoin d'un **modèle appris**
- tout ce dont la conséquence est **« un humain réagit »** — 50 ms sont gratuits
- tout ce qui **changera souvent** : les règles d'alerte, les seuils, les
  heuristiques de coaching

> **Corollaire de conception :** le firmware doit produire les *ingrédients*, pas
> les *conclusions*. Il sort une amplitude d'ordre 1×, pas un « tu patines ».
> C'est ce qui permet de changer l'interprétation sans reflasher.

---

## 3. Le placement, fonction par fonction

| Fonction | ① temps réel | ② différé bord | ③ sol | ④ PC | Raison |
|---|---|---|---|---|---|
| Échantillonnage, horodatage PPS | ● | | | | échéance |
| Contrôles de plausibilité niveau 0-1 | ● | | | | qualifie à la source |
| Détection choc / tonneau / décollage | ● | | | | plein débit + survit au lien |
| Détection début / fin de run | ● | | | | horodatage |
| Filtre d'attitude (complémentaire) | ● | | | ● | à bord pour les seuils, refait proprement au PC |
| Suivi d'ordre 1× (vitesse roue) | ● | | | | plein débit, cf. `signaux.md` §5.1 |
| Ring buffer, log, radio | | ● | | | |
| **FFT et résumé de run** | | ● | | ● | à bord pour le verdict immédiat, au PC pour l'analyse |
| Détection de silence radio | | | ● | | seul le sol le sait |
| Qualité de lien RSSI / pertes | | | ● | ● | |
| EKF complet position/vitesse/attitude | | | | ● | historique, lissage arrière |
| Angle de dérive, g-g, delta-time | | | | ● | 25 Hz suffit |
| Règles d'alerte, hiérarchie EICAS | | | | ● | **change souvent** |
| Coast-down → CdA, force, puissance | | | | ● | multi-segments |
| Tours, secteurs, trajectoire de référence | | | | ● | multi-runs |
| Modèles appris, classification | | | | ● | |
| Rapport, dashboard | | | | ● | |

---

## 4. Budgets

### 4.1 Calcul embarqué — ce n'est pas la contrainte

| Tâche | Coût | % d'un cœur à 240 MHz |
|---|---|---|
| Lecture IMU SPI 10 MHz, 14 o, 1 kHz | 11 µs × 1000 | **1,1 %** |
| Filtre complémentaire quaternion, 1 kHz | ~50 flops × 1000 | < 0,1 % |
| Gates de plausibilité, 1 kHz | négligeable | < 0,1 % |
| Suivi d'ordre (notch adaptatif), 1 kHz | ~30 flops × 1000 | < 0,1 % |
| FFT 1024 pts réelle, esp-dsp SIMD, 10/s | ~150 µs × 10 | **0,15 %** |
| Copie ring buffer | DMA | ~0 |
| **Total cœur 1** | | **< 2 %** |

> **Le facteur limitant embarqué n'est pas le débit de calcul, c'est le
> déterminisme.** 240 MHz × 2 cœurs avec FPU, c'est énorme pour 17 ko/s. Ce qui
> se paie cher, c'est une écriture SD qui bloque 40 ms, une allocation qui
> fragmente, ou un `printf` dans la boucle.

### 4.2 Latence bout en bout — chemin live

> ⚠️ **Chiffres corrigés au défaut D2** (phase-0 §3.1). Ce tableau comptait une
> trame d'état de **18 o qui n'a jamais existé** : le firmware émettait un
> paquet de **50 o** (charge d'un `AircGnss`), soit 24,4 ms d'antenne et une
> latence d'alarme de 41,1 ms en CLASSIQUE — 74,5 ms en MAX, où le total
> dépassait la limite d'EF-305 (80 ms) **dès le meilleur cas**. Le paquet CHAUD
> fait aujourd'hui **24 o** (`AircChaud`), et les valeurs ci-dessous sont
> recalculées par `firmware/vehicule/tests/test_radio.cpp`.

| Étape | Temps |
|---|---|
| Échantillonnage → mise en trame | ≤ 1 ms |
| **Attente du créneau radio (25 Hz)** | **0 – 40 ms** |
| Temps d'antenne LoRa SF7/BW500, **24 o** | **15,4 ms** |
| Sol → PC, USB CDC 921 600 bauds | < 1 ms |
| Décodage + EKF + règles (Python) | 1 – 5 ms |
| Rendu dashboard (websocket + canvas) | 5 – 15 ms |
| **Total** | **23 – 77 ms** |

La latence est **dominée par l'attente du créneau radio**, pas par le calcul.

**Les trames `EVT` court-circuitent l'attente** : elles n'attendent que la fin
du paquet en cours d'émission, puis partent. Pire cas mesuré par le calcul :
**15,4 ms (fin du CHAUD) + 16,7 ms (l'EVT lui-même) = 32,1 ms** en CLASSIQUE,
**59,1 ms** en MAX (SF8). C'est le chemin des alarmes, et c'est celui qui compte.

| Chemin | Latence | Suffisant pour |
|---|---|---|
| Alarme (`EVT`, prioritaire) | **32 ms** (CLASSIQUE) · 59 ms (MAX) | un humain réagit en 200-250 ms |
| Télémétrie continue (`CHAUD`) | 23-77 ms | un affichage paraît instantané sous 100 ms |
| Delta-time (`FROID`, 5 Hz) | 40-220 ms | acceptable : le delta-time varie lentement |

### 4.3 Traitement PC hors ligne

| Volume | Traitement | Temps |
|---|---|---|
| Run speedrun, 175 ko | fusion + EKF + analyse complète | < 1 s |
| Session touring, 30 min, 30 Mo | idem + tours + FFT sur toute la session | quelques secondes |

Sans objet. Le PC n'est jamais le goulot.

---

## 5. Les lots de travail et leurs dépendances

```
      ┌──────────────────────────┐
      │ L0  commun/ : protocole  │  C99, fuzzable, sans matériel
      │     + gates + CRC        │
      └────────────┬─────────────┘
                   │
     ┌─────────────┼──────────────┬────────────────────┐
     ▼             ▼              ▼                    ▼
┌─────────┐  ┌──────────┐  ┌────────────┐      ┌──────────────┐
│ L1 sim  │  │ L2 socle │  │ L3 chaîne  │      │ L4 firmware  │
│ véhicule│  │ firmware │  │ PC ingest  │      │ sol          │
│ simulé  │  │ + capteurs│ │ + fusion   │      │              │
└────┬────┘  └────┬─────┘  └─────┬──────┘      └──────┬───────┘
     │            │              │                    │
     │            ▼              ▼                    │
     │      ┌──────────┐   ┌───────────┐              │
     │      │ L5 radio │◄──┤ L6 dash   │              │
     │      │ véhicule │   │ + alertes │              │
     │      └────┬─────┘   └─────┬─────┘              │
     │           └───────┬───────┴────────────────────┘
     │                   ▼
     │            ┌──────────────┐
     └───────────►│ L7 détecteurs│  (choc, tonneau, ordres)
                  └──────┬───────┘
                         ▼
                  ┌──────────────┐
                  │ L8 analyse   │  coast-down, g-g, tours,
                  │  + apprises  │  suggestions — a besoin de runs réels
                  └──────────────┘
```

| Lot | Matériel requis | Peut démarrer |
|---|---|---|
| **L0** protocole + gates | **aucun** | **maintenant** |
| **L1** simulateur | **aucun** | **maintenant**, après L0 |
| **L3** ingestion + fusion PC | **aucun** (alimenté par L1) | **maintenant** |
| **L6** dashboard + alertes | **aucun** (alimenté par L1) | **maintenant** |
| L2 socle + pilotes capteurs | T-Beam | à réception |
| L4 firmware sol | LoRa32 | à réception |
| L5 radio véhicule | les deux | à réception |
| L7 détecteurs embarqués | T-Beam | après L2 |
| L8 analyse et modèles appris | des runs réels | après les premières sorties |

> **Quatre lots sur huit ne dépendent d'aucun matériel**, et ce sont ceux qui
> portent l'essentiel de la valeur perçue : le dashboard, les alertes, la fusion.
> Quand les cartes arrivent, le PC les attend déjà.
