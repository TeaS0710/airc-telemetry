# Plan de build — de zéro au premier rapport de run

> **Ce document ordonne le travail.** Il ne décrit pas *quoi* faire — c'est le
> [`CDC`](CDC.md) — mais *dans quel ordre*, *pourquoi cet ordre*, et **à quoi on
> reconnaît qu'un jalon est atteint**.
>
> Principe directeur : **chaque jalon produit quelque chose d'observable.**
> Jamais deux semaines de code avant de voir un résultat.

---

## 0. Vue d'ensemble

```
   J1 ────► J2 ────► J3 ────► J4 ────► J5 ────► J6 ────► J7 ────► J8
   proto    simu     PC       socle    capteurs radio    détect.  analyse
   colle    véhicule chaîne   firmware pilotes  liaison  bord     complète
   │        │        │        │        │        │        │        │
   └─ sans matériel ─┘        └──────── avec la carte ────────────┘
                                                          │
                                          PREMIER RUN RÉEL ┘
```

| | Jalon | Matériel | Ce qu'on voit à la fin |
|---|---|---|---|
| **J1** | Protocole et validation | non | des tests qui passent, un fuzzer qui tourne |
| **J2** | Véhicule simulé | non | un flux de trames plausibles sur un port série |
| **J3** | Chaîne PC complète | non | **un dashboard vivant, alimenté par le simulateur** |
| **J4** | Socle firmware | oui | la carte démarre, s'auto-teste, affiche son état |
| **J5** | Pilotes capteurs | oui | des vraies mesures dans le log |
| **J6** | Liaison | oui | **le dashboard affiche la vraie carte** |
| **J7** | Détections embarquées | oui | des événements horodatés |
| **J8** | Analyse complète | oui | **un rapport de run** |

> **J3 est le jalon qui change tout** : à partir de là, le PC est prêt et
> attend la carte. Tout ce qui suit se voit immédiatement.

---

## 1. Ce qui gouverne l'ordre

Trois règles, et elles expliquent tous les choix qui suivent.

### 1.1 Ce qui ne dépend pas du matériel se fait d'abord

Non par prudence, mais parce que **c'est plus rapide** : un test natif s'exécute
en millisecondes, un cycle de reflash prend trente secondes. Écrire le décodeur
sur desktop et le porter ensuite coûte moins cher que l'écrire sur la carte.

### 1.2 Le protocole d'abord, parce que tout en dépend

`firmware/commun/` est consommé par les trois autres programmes. Le figer en
premier évite trois réécritures.

### 1.3 Chaque jalon est observable

Un jalon qui ne produit rien de visible ne peut pas être déclaré terminé — et on
découvre son défaut trois jalons plus tard, quand il coûte dix fois plus cher.

---

## 2. J1 — Protocole et validation *(sans matériel)*

**Livrable** : `firmware/commun/` en C99, compilable sur desktop.

| # | Tâche | Exigences couvertes |
|---|---|---|
| 1.1 | Définir les types de trames, champ par champ | EF-206, EX-01 |
| 1.2 | Sérialisation / désérialisation | IF-01, IF-05 |
| 1.3 | CRC16 | EF-206 |
| 1.4 | Bornes de plausibilité, les 4 niveaux | ENF-301 à 303, EF-613 |
| 1.5 | Version de format et champ de longueur | EX-01, EX-02 |
| 1.6 | Registre de sources — descripteurs | EX-03, EX-08 |
| 1.7 | Tests unitaires natifs | §6.1 du CDC |
| 1.8 | **Harnais de fuzzing** | ENF-304 |

**Critère de sortie**

- [ ] Tous les tests passent sur desktop
- [ ] **Le fuzzer tourne 10⁸ entrées sans plantage ni lecture hors bornes**
- [ ] Un décodeur ignore proprement un type de trame inconnu *(EX-01)*
- [ ] Ajouter une source factice au registre prend **moins d'une heure**, chronomètre en main *(EX-03)*

> ⚠️ **Le fuzzing n'est pas un luxe de fin de projet.** La station sol reçoit des
> octets d'un canal radio bruité : c'est une entrée hostile au sens strict. Le
> faire maintenant coûte une heure ; le faire après coup coûte une réécriture.

---

## 3. J2 — Véhicule simulé *(sans matériel)*

**Livrable** : `sim/fake_vehicule.py` — émet des trames plausibles sur un port
série virtuel.

| # | Tâche | Pourquoi |
|---|---|---|
| 2.1 | Modèle cinématique simple : accélération, palier, décélération | de quoi alimenter toute la chaîne |
| 2.2 | Bruit réaliste sur chaque voie | sinon les filtres semblent parfaits |
| 2.3 | **Raies vibratoires synthétiques** aux bonnes fréquences | c'est ce qui permet de développer le suivi d'ordres sans voiture |
| 2.4 | Génération des trames via `commun/` | garantit qu'on teste le vrai codec |
| 2.5 | **Catalogue des 13 défauts injectables** | ENF-305 |
| 2.6 | `sim/replay.py` — rejeu d'un log | EX-09 |

**Critère de sortie**

- [ ] Le simulateur produit un log qui se relit sans erreur
- [ ] Les 13 défauts s'injectent et se voient dans le log
- [ ] Une raie d'ordre de roue synthétique **sort d'une FFT** — le détecteur d'ordres est donc développable dès maintenant

---

## 4. J3 — Chaîne PC complète *(sans matériel)* 🎯

**C'est le jalon le plus important du plan.** À la fin, le PC est prêt et
attend la carte.

| # | Tâche | Exigences |
|---|---|---|
| 3.1 | `pc/protocole.py` — **généré** depuis `commun/` via cffi | EX-02, stack.md §6 |
| 3.2 | Ingestion port série, décodage, horodatage | EF-502, EF-601 |
| 3.3 | Fusion log + flux sol, marquage de provenance | EF-601 |
| 3.4 | **Estimateur d'état causal, en C dans `commun/`** | **EX-16** |
| 3.5 | Physique : accélérations vraies, dérive, g-g | EF-602 à EF-607 |
| 3.6 | Terrain : chargement, franchissement, secteurs | **EF-901 à EF-908** |
| 3.7 | Moteur de règles d'alerte, hiérarchie EICAS | EF-701 à EF-707 |
| 3.8 | Dashboard live | EF-708 à EF-710 |
| 3.9 | Rapport de run | EF-801 |

**Critère de sortie**

- [ ] **Le dashboard affiche un run simulé de bout en bout**
- [ ] Ajouter une règle d'alerte prend **moins de 10 minutes**, sans recompiler *(EX-06)*
- [ ] Un log auquel il manque une source se traite sans erreur, en désactivant les analyses concernées *(EX-08)*
- [ ] Un rapport de run est généré à partir d'un log simulé

> ⚠️ **3.4 est le point à ne pas rater.** L'estimateur d'état s'écrit **en C**,
> pas en NumPy — c'est EX-16, et c'est ce qui fait que la phase C ne coûtera pas
> une réécriture. C'est le seul endroit du plan où on paie aujourd'hui pour
> demain.

---

## 5. J4 — Socle firmware *(carte requise)*

| # | Tâche | Exigences |
|---|---|---|
| 4.1 | Chaîne PlatformIO, premier flash, console USB | EF-004 |
| 4.2 | Ordonnancement 2 cœurs, file lock-free | decoupage.md §1 |
| 4.3 | Ring buffer PSRAM | EF-201, S02 |
| 4.4 | Machine à états complète | EF-250 |
| 4.5 | Configuration sur SD, protégée par CRC | ENF-307, IF-04 |
| 4.6 | Auto-test bloquant, OLED | EF-015, R09 |
| 4.7 | Chien de garde par tâche | ENF-104 |
| 4.8 | Mesure de charge CPU et de marge de pile | ENF-103, ENF-105 |

**Critère de sortie**

- [ ] La carte démarre en moins de 10 s *(ENF-107)*
- [ ] L'auto-test détecte l'absence de SD et refuse d'armer
- [ ] **Aucune allocation dynamique après l'initialisation**, vérifié *(ENF-101)*
- [ ] Marge de pile ≥ 30 % sur chaque tâche, journalisée *(ENF-105)*

---

## 6. J5 — Pilotes capteurs *(carte requise)*

> ⚠️ **Ordre imposé** : le GNSS en premier. C'est là qu'est le piège silencieux.

| # | Tâche | Exigences |
|---|---|---|
| 5.1 | **GNSS en UBX** — dont le modèle dynamique « Airborne < 4 g », **relu pour confirmation** | **EF-104** |
| 5.2 | Discipline d'horloge sur la PPS | EF-106 |
| 5.3 | **QMI8658 via FIFO + DMA** — 4 kHz accel, 1 kHz gyro | EF-101, EF-102, EF-103 |
| 5.4 | Vérification du filtre anti-repliement sur fiche | **EF-101b** |
| 5.5 | QMC6310 — pleine échelle, détection de saturation | EF-109b, EF-109c |
| 5.6 | BME280 | EF-107 |
| 5.7 | AXP2101 — tension **et courant** | EF-109, EF-256 |
| 5.8 | Log SD, modes RAFALE et CONTINU | EF-201, EF-202 |

**Critère de sortie**

- [ ] **Le modèle dynamique GNSS est confirmé par relecture** et journalisé
- [ ] La gigue inertielle tient dans ±5 % sur 99,9 % des échantillons *(EF-103)*
- [ ] Un log de 30 s se vide sur SD et se relit sur le PC
- [ ] La consommation réelle est mesurée dans chaque état *(EF-256)*

> **EF-101b se tranche ici**, fiche technique en main : si le filtre du QMI8658
> coupe sous 1,7 kHz à 4 kHz d'ODR, on passe à 8 kHz. Ça ne casse rien.

---

## 7. J6 — Liaison *(les deux cartes)*

| # | Tâche | Exigences |
|---|---|---|
| 6.1 | Interface radio abstraite | **EX-04** |
| 6.2 | Mode CLASSIQUE | EF-302a |
| 6.3 | Modes MAX et BALISE | EF-302b, EF-302c |
| 6.4 | Trames d'événement prioritaires | EF-303 |
| 6.5 | Firmware station sol : réception, CRC, RSSI, pont USB | EF-501 à EF-505 |
| 6.6 | Voie montante | EF-308 |
| 6.7 | Vidange WiFi au stand | EF-209 |

**Critère de sortie**

- [ ] **Le dashboard affiche la vraie carte, en direct**
- [ ] Latence d'alerte ≤ 50 ms au 95ᵉ centile, mesurée *(EF-305)*
- [ ] Occupation du canal ≤ 60 % dans les trois modes *(EF-304)*
- [ ] Portée mesurée sur le terrain *(EF-306)*
- [ ] ⚠️ **Désensibilisation mutuelle avec la NB4+ mesurée sur banc** *(ENF-405)*

---

## 8. J7 — Détections embarquées *(carte requise)*

| # | Tâche | Exigences |
|---|---|---|
| 7.1 | Début / fin de run, pré-déclenchement | EF-204, EF-203 |
| 7.2 | Impact, décollage, tonneau | EF-401 à EF-403 |
| 7.3 | Écrêtage, perte de fix, défauts système | EF-404 à EF-406 |
| 7.4 | Confirmation et hystérésis | EF-409 |
| 7.5 | **Suivi d'ordres** — roue, moteur, ondulation | EF-407, EF-408, EF-408b |
| 7.6 | Gestion d'énergie, 5 états | EF-250 à EF-259 |

**Critère de sortie**

- [ ] Les 13 défauts injectés produisent **le bon drapeau et rien d'autre** *(ENF-305)*
- [ ] Aucune fausse alerte sur un run nominal
- [ ] Le passage en veille est annoncé avant l'endormissement *(EF-255)*
- [ ] **Le firmware ne publie aucune conclusion interprétative** *(EF-411, EX-12)*

---

## 9. J8 — Analyse complète *(runs réels)*

| # | Tâche | Exigences |
|---|---|---|
| 8.1 | Vitesse de pointe, temps sur distance | EF-801 |
| 8.2 | **CdA et C_rr** par décélération en roue libre | EF-609 |
| 8.3 | Force, puissance, vitesse de pointe prédite | EF-610, EF-612c |
| 8.4 | Vitesse de roue, patinage | EF-612 |
| 8.5 | Courant estimé, perturbation EM | EF-615, EF-616, EF-619 |
| 8.6 | Détection de désynchro, 4 indices | EF-612b |
| 8.7 | Tours, secteurs, delta-time, tour optimal | EF-608, EF-803 |
| 8.8 | Rapport de run complet | EF-801, EF-802 |

**Critère de sortie**

- [ ] **Un run réel produit un rapport exploitable le jour même**
- [ ] Le corpus de rejeu est constitué et rejoué *(EX-09)*
- [ ] Les 6 validations de `baseline.md` §3.3 sont tranchées

---

## 10. La séance de première mise en route

Elle mérite d'être ordonnée, parce que **certains essais coûtent cinq minutes et
décident de semaines de travail**. Détail dans [`baseline.md`](baseline.md) §3.5.

| Ordre | Essai | Décide | Durée |
|---|---|---|---|
| 1 | **Un moteur seul, puis l'autre**, à l'arrêt | la séparation des deux courants (D24) | 5 min |
| 2 | **Run A — montage mousse** | ─┐ | |
| 3 | **Run B — montage rigide** | ─┴─ **le montage définitif et 7 fonctions** | 20 min |
| 4 | Dans chaque run : **gaz coupés en fin, drag brake à 0 %** | CdA, force, puissance, vitesse prédite | inclus |

> ⚠️ **Drag brake à 0 % sur les deux MAX5.** Sans ça, la décélération en roue
> libre est polluée par le freinage électromagnétique, et tout ce qui en découle
> sort faux.

---

## 11. Ce qui peut faire dérailler le plan

Nommé à l'avance, avec la parade.

| Risque | Probabilité | Parade |
|---|---|---|
| **Le filtre du QMI8658 coupe trop bas** | moyenne | passer à 8 kHz — EF-101b, sans conséquence |
| **Les raies vibratoires ne sortent pas du bruit** | moyenne | 7 fonctions désactivées proprement (EF-100b), le reste vit |
| **La mousse tue les ordres** | **élevée** | montage réversible (EF-100), tranché par la mesure |
| **Les deux signatures magnétiques sont colinéaires** | moyenne | EF-618 se désactive, la désynchro garde 3 indices sur 4 |
| Le champ sature en permanence | moyenne | courant borné et signalé, pas faux — EF-109b |
| La portée est inférieure au calcul | faible | station au milieu, mât, Yagi : +26 dB disponibles |
| Désensibilisation avec la NB4+ | **faible mais grave** | mesurée sur banc **avant** la première sortie (ENF-405) |
| Le support 18650 lâche sous vibration | moyenne | calage mousse + sangle — c'est du mécanique, à traiter avant le premier run |

> **Aucun de ces risques n'est bloquant**, et c'est le résultat de la conception :
> chaque chaîne se désactive proprement sans emporter les autres.

---

## 12. Ce qui n'est pas dans ce plan

| | Pourquoi |
|---|---|
| Phase B — ADXL375, iBUS | attend que la phase A soit close |
| Phase C — aéro active | réservée par EX-15 à EX-17, pas réalisée |
| Fonctions apprises L03, L05 | classées « plus tard » à la revue — elles ont besoin de plusieurs sessions |
| Optimisation | **aucune optimisation prématurée** : le budget CPU est à 3 % pour un plafond à 30 % |
