# Matériel réel — et ce que ça change pour le logiciel

> Mise à jour du 2 août 2026, **rév. B**. Le matériel est maintenant connu :
> **double combo MAX5 HV Plus G2 + moteur 1600 kV 12S Ø56 sur un arbre commun**,
> radio **NB4+ · récepteur INr4-GYB**, rapport final **2 à 3**, 915 MHz sans
> contrainte de puissance, runs de **1000 m maximum**.
>
> Les hypothèses de `docs/architecture.md` sont refaites ici avec les vraies
> valeurs.

---

## 1. Configuration confirmée

| Élément | Valeur | Conséquence logicielle |
|---|---|---|
| Motorisation | **2 × (MAX5 HV Plus G2 + 1600 kV Ø56)**, **un seul arbre de transmission** | §2 et §3 — c'est ce qui rend la désynchro détectable |
| Pack | **12S**, 50,4 V chargé | ferme un point ouvert de `architecture.md` §10 |
| Rapport final | **2 à 3** (valeur exacte inconnue) | §2 — recalibre toute la table de fréquences |
| Radio de commande | **NB4+ · récepteur INr4-GYB**, AFHDS3 2,4 GHz | §5 |
| Lien télémétrie | **915 MHz**, bande et **puissance non contraintes** | §4 |
| Distance de run | **≤ 1000 m**, speedrun | §4 — deux modes radio |

---

## 2. Les fréquences mécaniques

### 2.1 Le régime moteur, recalculé avec le vrai rapport

Roue Ø110 mm à 97,2 m/s → **16 878 tr/min à la roue, soit 281,3 Hz**.

```
f_moteur = f_roue × rapport = 281,3 × k
```

**Moteurs 4 pôles confirmés**, soit 2 paires de pôles : `f_électrique = 2 × f_mécanique`.

| Rapport `k` | Régime moteur | **f_moteur** | **f_électrique** |
|---|---|---|---|
| 2,0 | 33 756 tr/min | **563 Hz** | 1 125 Hz |
| 2,5 | 42 195 tr/min | **703 Hz** | 1 406 Hz |
| 3,0 | 50 634 tr/min | **844 Hz** | 1 688 Hz |

> **C'est nettement plus bas que ma première estimation** (1 142 Hz avec un
> rapport supposé de 4:1). Le vrai rapport de 2-3 place l'ordre moteur entre
> **563 et 844 Hz**, et l'ordre électrique entre **1,1 et 1,7 kHz**.

### 2.2 Vérification : la voiture est limitée par la traînée, pas par la démultiplication

C'est le contrôle de cohérence qui valide tout le reste.

```
N_à_vide = 1600 kV × 50,4 V = 80 640 tr/min
```

| Rapport | Vitesse théorique à vide | À 350 km/h, le moteur est à |
|---|---|---|
| 2,0 | 836 km/h | **42 % du régime à vide** |
| 2,5 | 669 km/h | **52 %** |
| 3,0 | 557 km/h | **63 %** |

Un moteur brushless délivre sa **puissance maximale à 50 % de son régime à vide**.
À `k = 2,4`, le moteur est exactement à ce point à 350 km/h.

> **Le rapport 2-3 n'est pas choisi pour la vitesse de pointe — il est choisi
> pour la puissance.** La vitesse de pointe est fixée par la traînée
> aérodynamique, pas par la transmission.

Conséquence directe pour le logiciel :

```
v_max = ( P_roue / (½·ρ·CdA) )^⅓
```

C'est une **racine cubique** : +10 % de puissance ne donne que **+3,2 %** de
vitesse, et −10 % de CdA donne **+3,6 %**. Les deux leviers pèsent pareil, et
**la mesure de CdA par décélération en roue libre** ([`signaux.md`](signaux.md)
§5.2) devient la sortie la plus précieuse du système pour la speedrun : elle
prédit directement la vitesse de pointe atteignable.

⚠️ Corollaire thermique : tourner à ~52 % du régime à vide, c'est le point de
puissance maximale — donc de **rendement médiocre** (~50 %). Toute la chaleur non
convertie part dans les moteurs et les ESC. C'est ce qui rend le problème
thermique de `architecture.md` §6.5 aussi sévère, et l'équilibrage des deux ESC
aussi utile.

### 2.3 Le tableau des raies, et où tombe Nyquist

Toutes les fréquences à la vitesse de pointe :

| Source | Fréquence | Ce qu'elle porte |
|---|---|---|
| Suspension suspendue | 3 – 8 Hz | tenue de caisse |
| Suspension non suspendue | 20 – 50 Hz | amortissement, état des pneus |
| **Rotation de roue** | **14 → 281 Hz** | vitesse de roue, patinage, balourd |
| **Rotation moteur** | **563 → 844 Hz** | régime, rapport final |
| **Commutation électrique** | **1 125 → 1 688 Hz** | **couple délivré → désynchro** |
| Engrènement pignon | 11 – 17 kHz | usure de denture |
| Découpage ESC | 8 – 16 kHz | électrique |

### 2.4 La cadence d'échantillonnage — 4 kHz, et c'est le bon compromis

| Cadence accél. | Nyquist | Filtre AA | Roue | Moteur | **Électrique** |
|---|---|---|---|---|---|
| 1 kHz | 500 Hz | 400 Hz | ✅ | ❌ | ❌ |
| 2 kHz | 1 kHz | 800 Hz | ✅ | ✅ (marge faible) | ❌ |
| **4 kHz** | **2 kHz** | **~1,6 kHz** | **✅** | **✅** | **✅** |
| 8 kHz | 4 kHz | ~3,2 kHz | ✅ | ✅ | ✅ + harmoniques |

> **Décision : accéléromètre à 4 kHz, gyroscope à 1 kHz.**
>
> Avec le vrai rapport, **4 kHz suffit à voir l'ordre électrique** — ce qui
> demandait 8 kHz dans mon estimation précédente.

Coût : **~32 ko/s** de log (330 ko par run de 10,3 s, sur 8 Mo de PSRAM).

#### ⚠️ La seule chose qui pourrait forcer 8 kHz

Le filtre anti-repliement du QMI8658 est **interne et configurable**, mais sur ce
type de capteur sa bande passante est souvent spécifiée **en pourcentage de
l'ODR**, pas en hertz absolus. Si c'est le cas ici, à 4 kHz d'ODR la bande
passante pourrait tomber **sous** l'ordre électrique de 1 688 Hz, et le filtrer
au lieu de le laisser passer.

| Situation | Décision |
|---|---|
| Le filtre passe ~1,7 kHz à 4 kHz d'ODR | ✅ **4 kHz, décision finale** |
| Le filtre coupe trop bas à 4 kHz | → **8 kHz d'ODR**, filtre à ~3 kHz |

**Coût du repli à 8 kHz** : 56 ko/s au lieu de 32, soit 580 ko par run. La PSRAM
en tient encore 2,4 minutes. **Sans conséquence.**

> **C'est pour ça que le format de log porte les cadences réelles dans son
> en-tête** (EF-205) et que le PC les découvre au lieu de les supposer (EX-08).
> Changer d'ODR ne casse rien, ni en amont ni en aval. La décision peut donc être
> prise à l'intégration, sur fiche technique, sans rien rejouer.

**Marge à 4 kHz selon le rapport final** — Nyquist est à 2 kHz :

| Rapport `k` | f_électrique | Marge sous Nyquist |
|---|---|---|
| 2,0 | 1 125 Hz | 44 % — confortable |
| **2,5** | **1 406 Hz** | **30 % — confortable** |
| 3,0 | 1 688 Hz | 16 % — juste, au pic de vitesse seulement |

À `k = 3` la marge n'est serrée **qu'à la vitesse de pointe**. Partout ailleurs —
lancement, mi-run, touring — les fréquences sont plus basses et la marge est
large.

---

## 3. Ce que le double moteur sur arbre commun rend possible

Les deux moteurs sont **mécaniquement verrouillés** sur le même arbre : même
régime, même ordre mécanique. Ils ne produisent pas deux raies, mais une seule.
En revanche **les deux ESC sont indépendants**, et c'est ce qui ouvre la porte.

### 3.1 La signature d'une désynchronisation

| Indice | Un ESC décroche | Le pilote lève |
|---|---|---|
| Accélération longitudinale | **chute d'environ 50 %** | chute à −traînée (négative) |
| Ordre mécanique moteur (563-844 Hz) | **persiste** — les roues entraînent le moteur décroché | persiste |
| **Ondulation de couple électrique (1,1-1,7 kHz)** | **divisée par ~2** | s'éteint complètement |

> **Les deux indices se croisent, et le résultat est non ambigu.**
> Une accélération qui chute de moitié pendant que l'ordre mécanique persiste et
> que l'ondulation électrique se divise par deux : il n'y a pas d'autre
> explication qu'un moteur qui a décroché.
>
> **C'est la fonction n° 1 du README racine, en board only, sans l'iBUS.**
> Statut : **à valider** — mais le mécanisme est solide et les trois signaux sont
> dans la bande à 4 kHz.

⚠️ Réserve honnête : les deux ondulations de couple s'additionnent avec un
déphasage fixé par le calage mécanique des deux rotors. **L'amplitude de
référence doit donc être apprise sur les premiers runs, pas supposée.** C'est
exactement le genre de chose que le PC fait bien et le firmware mal — d'où la
règle « le firmware publie l'amplitude suivie, le PC conclut ».

### 3.2 Ce que ça débloque aussi

| Débloqué | Comment | Confiance |
|---|---|---|
| **Régime moteur board only** | ordre 1× à 563-844 Hz | à valider |
| **Rapport final mesuré** | `k = f_moteur / f_roue` — plus besoin de compter les dents, et ça répond à M3 tout seul | à valider |
| **Seuil d'accrochage sensorless `f`** | à 5 m/s le moteur est à ~36 Hz — **dans la bande même à 1 kHz** | à valider |
| Équilibrage des deux ESC | ⚠️ demande les températures → **phase B** | — |

---

## 4. La liaison radio — dimensionnement

### 4.1 Le contexte de propagation, et pourquoi il domine tout

Une voiture RC porte son antenne à ~15 cm du sol. La station sol est posée à
~1,5 m. Dans cette géométrie, on est **au-delà du point de rupture** dès 3 m :

```
d_rupture = 4·h₁·h₂/λ = 4 × 0,15 × 1,5 / 0,328 = 2,7 m
```

Au-delà, l'atténuation ne suit plus `d²` mais **`d⁴`** — le trajet réfléchi au sol
s'oppose au trajet direct.

| Distance | Espace libre | **Deux rayons** (h = 0,15 / 1,5 m) |
|---|---|---|
| 200 m | 77,7 dB | **105,0 dB** |
| 500 m | 85,7 dB | **120,9 dB** |
| 1000 m | 91,7 dB | **133,0 dB** |

> Le modèle réaliste est **41 dB plus sévère** que l'espace libre à 1000 m. Toute
> estimation de portée fondée sur l'espace libre est fausse d'un facteur 5.

### 4.2 Les leviers, classés par rapport gain/coût

En `d⁴`, **12 dB = un doublement de portée**.

| Levier | Gain | Coût |
|---|---|---|
| **Station sol au milieu de la piste**, pas au départ | **+12 dB** | **rien** — 500 m au lieu de 1000 |
| **Antenne sol sur mât à 3 m** au lieu de 1,5 m | **+6 dB** | un pied photo |
| **Yagi 10 dBi côté sol** — le speedrun est en ligne droite, c'est le cas idéal | **+8 dB** | ~15 € |
| Antenne voiture à 25 cm au lieu de 15 | +4,4 dB | placement |
| TX +22 dBm au lieu de +17 | +5 dB | conso ×2,5 |
| SF8 au lieu de SF7 | +3 dB | débit ÷1,75 |

> **Les trois premiers leviers coûtent 15 € et un pied photo, et donnent +26 dB —
> soit 4,5× la portée.** Aucun réglage firmware n'en approche le quart.
>
> **Le levier n° 1 est gratuit et personne n'y pense** : poser la station au
> milieu des 1000 m divise la distance maximale par deux, donc l'atténuation par
> 16.

### 4.3 Les deux modes demandés

Sensibilités SX1262 (ordre de grandeur, à confirmer sur fiche) :
SF7/BW500 −112 dBm · SF8/BW500 −115 dBm · SF9/BW125 −129 dBm.

> ⚠️ **Les occupations ci-dessous ont été fausses jusqu'au correctif du défaut
> D2** (phase-0 §3.1). Elles étaient calculées pour une trame d'état de 18 o
> **qui n'a jamais existé** : le firmware émettait la charge d'un `AircGnss`,
> soit un paquet de 50 o, donc 68,7 % du canal en CLASSIQUE et 74,0 % en MAX —
> pour 60 % permis (EF-304). Le désaccord entre ce fichier et le code est ce qui
> a rendu le défaut invisible pendant des mois.
>
> Les chiffres actuels portent sur les paquets **réellement émis** :
> **CHAUD 24 o** (`AircChaud`, 16 o de charge) et **FROID 33 o** (`AircFroid`,
> 25 o). Ils sont recalculés à chaque exécution par
> `firmware/vehicule/tests/test_radio.cpp`, à partir des tables du firmware —
> plus jamais recopiés à la main.

| Mode | Demande de canal | Plafond du trafic périodique | EF-304 |
|---|---|---|---|
| CLASSIQUE | 25 Hz × 15 424 µs + 5 Hz × 17 984 µs = **47,55 %** | 50 % | ✅ |
| MAX | 15 Hz × 28 288 µs + 3 Hz × 33 408 µs = **52,45 %** | **56 %** (voir ci-dessous) | ✅ |
| BALISE | 33 o / 5 s = **4,94 %** | 50 % | ✅ |

Le plafond périodique du mode MAX est passé de 50 % à 56 % : SF8 double le temps
de symbole de SF7, donc à cadences égales le mode demande structurellement plus
de canal. Les 50 % n'étaient pas une exigence du CDC — EF-304 dit 60 % — mais une
réserve interne pour les alertes (EF-303). Appliquée à MAX, elle faisait refuser
une trame d'état sur dix : **14,1 Hz pour 15 exigés**, en silence. La réserve
d'alerte y vaut désormais 40 ‰, soit une trame d'événement par seconde ; les
alertes différées sont comptées (`nb_reports_evenement`, `attente_evenement_max_us`).

#### Mode **CLASSIQUE** — l'usage normal

| | |
|---|---|
| Cible | **≤ 500 m** — couvre tout un run de 1000 m si la station est au milieu |
| Modulation | LoRa **SF7 / BW500**, CR 4/5 |
| Puissance | **+17 dBm** |
| Cadence | CHAUD 25 Hz (24 o) · FROID 5 Hz (33 o) → **47,6 % d'occupation** |
| Latence | **15,4 ms** de temps d'antenne pour un paquet CHAUD |
| **Marge à 500 m**, antennes basses | **~10 dB** |
| **Marge à 500 m**, station sur mât 3 m | **~16 dB** |

#### Mode **MAX** — la réserve

| | |
|---|---|
| Cible | **≤ 1200 m**, ou géométrie défavorable |
| Modulation | LoRa **SF8 / BW500** (+3 dB de sensibilité) |
| Puissance | **+22 dBm** |
| Cadence | CHAUD 15 Hz (24 o) · FROID 3 Hz (33 o) → **52,5 % d'occupation** |
| Latence | **28,3 ms** de temps d'antenne pour un paquet CHAUD |
| **Marge à 1000 m**, mât 3 m | **~12 dB** |
| **Marge à 1000 m**, mât 3 m + Yagi | **~20 dB** |
| **Marge à 1000 m**, antennes basses | ~6 dB — **insuffisant** |

#### Mode **BALISE** — retrouver la voiture

| | |
|---|---|
| Usage | fin de run, sortie de piste, voiture perdue |
| Modulation | LoRa **SF9 / BW125**, +22 dBm, **1 paquet toutes les 5 s** |
| Contenu | **position**, état, tension — trame FROID de 33 o (défaut D3 : elle ne portait AUCUNE position, dans le mode fait pour retrouver la voiture) |
| Portée | plusieurs kilomètres, et traverse les obstacles |
| Occupation | **4,94 %** (246 784 µs toutes les 5 s) |
| Consommation | rapport cyclique **4,9 %** — l'émission ne domine pas le budget d'énergie (§4.4). ⚠️ Le « 0,2 % » écrit ici jusqu'au correctif D2 ne correspondait à aucun calcul : 246 784 µs toutes les 5 s font 4,9 %, pas 0,2 % |

### 4.4 ⚠️ Sur l'économie de batterie — le chiffre honnête

Tu demandes un mode économe. C'est un bon réflexe, mais **la radio n'est pas le
poste qui compte** :

| Poste | Consommation | Levier réel |
|---|---|---|
| ESP32-S3, 2 cœurs à 240 MHz | 40 – 100 mA | non — on en a besoin |
| GPS MAX-M10S à 10 Hz | ~30 mA | non |
| **Écran OLED** | **10 – 20 mA** | **oui — l'éteindre pendant le run** |
| Carte SD en écriture | pics 50 – 100 mA | le mode RAFALE l'évite déjà |
| Radio, mode CLASSIQUE | ~14 mA moyen | faible |
| Radio, mode MAX | ~38 mA moyen | faible |

> **Passer de +22 à +17 dBm économise ~24 mA. Éteindre l'OLED en économise
> autant.** Sur une session de 30 minutes, l'écart entre les deux modes radio
> représente **moins de 1 %** d'un pack de 2000 mAh.
>
> Le mode CLASSIQUE se justifie donc pour la **propreté du spectre** et pour ne
> pas arroser inutilement — pas vraiment pour l'autonomie. Sur un run de 10,3 s,
> la question ne se pose pas du tout.

**Le vrai levier d'autonomie, si un jour il en faut un** : l'OLED éteint hors du
stand, et le mode BALISE au lieu du mode plein débit dès que la voiture est à
l'arrêt.

### 4.5 Puissance adaptative — proposition

Puisqu'on connaît la distance par GPS, la puissance d'émission peut la suivre :

```
P_TX = P_min + f(distance)      borné entre +10 et +22 dBm
```

Trois bénéfices, aucun inconvénient : autonomie en touring où la voiture est
souvent proche · moins d'interférence · et surtout **la marge de liaison reste
constante**, donc le taux de perte aussi, au lieu de s'effondrer en fin de run.

À noter dans le CDC en **DEVRAIT**, pas en **DOIT** — c'est un raffinement.

### 4.6 Deux questions de fréquence, closes

| Question | Réponse |
|---|---|
| **Décalage Doppler** à 97,2 m/s | 296 Hz sur une porteuse à 915 MHz. LoRa SF7/BW500 tolère de l'ordre de ±125 kHz. **Sans objet.** |
| **Variation de bilan pendant le run** | de 50 m à 1000 m, l'atténuation varie de **52 dB**. Le lien est trivial au départ et tendu à l'arrivée — d'où §4.2 (station au milieu) et §4.5 (puissance adaptative). |

### 4.7 Cohabitation avec la NB4+

| Émetteur | Bande | Conflit |
|---|---|---|
| **NB4+ ↔ INr4-GYB (AFHDS3)** | 2,400 – 2,483 GHz | — |
| **Notre lien** | **915 MHz** | ✅ **aucun** — plus d'un octave d'écart |
| WiFi / BT de l'ESP32-S3 | 2,4 GHz | ❌ **conflit frontal** |

**Le 915 MHz est le bon choix précisément à cause de la NB4+.** Un lien
télémétrie en 2,4 GHz aurait partagé la bande avec le seul lien réellement
critique de la voiture.

Trois règles :

1. **WiFi et Bluetooth coupés hors du mode STAND.** Non négociable.
2. **Antennes 915 MHz et 2,4 GHz séparées d'au moins 15 cm**, orientations
   croisées. D'autant plus important qu'on émet fort.
3. **Mesurer la désensibilisation sur banc** avant la première sortie : portée du
   lien de commande avec et sans notre émetteur actif. 30 minutes d'essai contre
   une perte de contrôle à 350 km/h.

⚠️ Rappel de `BUILD.md` §7 : carbone et **peintures métallisées bloquent les RF**.
Les deux antennes doivent voir du Lexan non peint.

---

## 5. Le récepteur INr4-GYB

### 5.1 Ce que le « GYB » change

Ce récepteur intègre un **gyroscope de stabilisation**. C'est une information
importante pour la phase B, et elle n'est pas anodine :

> **Le récepteur module lui-même la commande de direction.** Ce que le servo
> reçoit n'est donc **pas** ce que le pilote a demandé.

Conséquence : quand on lira les voies en phase B, il faudra savoir **où** on les
lit.

| Ce qu'on lit | Ce que ça vaut |
|---|---|
| Voie de direction **avant** mixage gyro | l'**intention** du pilote — c'est ce qu'on veut pour l'analyse de pilotage |
| Sortie servo **après** mixage gyro | la **commande réelle** — utile pour comprendre ce que la voiture a fait |

Idéalement **les deux**, et leur différence mesure ce que le gyro du récepteur a
corrigé — donc indirectement l'instabilité du véhicule. C'est une donnée
intéressante en soi, et gratuite.

⚠️ Et une note de sûreté : ce gyro **est** dans le chemin de commande. Nous n'y
touchons jamais. Notre lecture doit être strictement passive, sur un port de
sortie dédié, jamais en insertion sur un fil de servo (ENF-402 du CDC).

### 5.2 Ce qu'il me faut, phase B

**i-BUS et i-BUS2 ne sont pas le même protocole.** Le premier est un bus
half-duplex interrogé, le second est plus récent et différent dans son adressage
comme dans son cadencement. L'implémentation du capteur virtuel en dépend
entièrement.

Question, à regarder sur le boîtier — **pas urgent, c'est de la phase B** :

> **Qu'est-ce qui est écrit à côté de chaque connecteur du INr4-GYB ?**
> (par ex. `CH1…CH4`, `i-BUS`, `i-BUS2`, `SENS`, `PPM`, `SBUS`…)

Et si le manuel le dit : le protocole de télémétrie annoncé.

---

## 5bis. Montage de la carte — et le conflit qu'il crée

Configuration retenue : **10 à 15 cm des ESC et des moteurs**, **posée sur une
plaque carbone**, **montée sur mousse anti-vibration**.

### 5bis.1 ⚠️ La mousse et l'analyse d'ordres sont en conflit direct

C'est le seul vrai conflit de toute la conception, et il faut le trancher les
yeux ouverts.

**Le raisonnement.** Une carte sur mousse est un système masse-ressort. Au-dessus
de sa fréquence propre `f_n`, la mousse **atténue** — c'est son but. Or c'est
exactement la bande où vivent les raies qu'on veut mesurer.

Transmissibilité `T ≈ 1 / |1 − (f/f_n)²|` :

| | **Ordre de roue** 281 Hz | **Ordre moteur** ~700 Hz | **Ordre électrique** ~1400 Hz |
|---|---|---|---|
| Mousse souple, `f_n` ≈ 60 Hz | **−26 dB** | **−42 dB** | **−55 dB** |
| Pastille ferme, `f_n` ≈ 200 Hz | ~0 dB *(près de la résonance)* | **−21 dB** | **−34 dB** |
| **Montage rigide** | **0 dB** | **0 dB** | **0 dB** |

> **Une mousse souple met les ordres moteur 42 à 55 dB sous ce qu'ils valent.**
> Les 7 fonctions de la chaîne vibratoire — vitesse de roue, patinage, rayon
> effectif, régime moteur, rapport final mesuré, ondulation de couple, détection
> de désynchro — en dépendent toutes.

### 5bis.2 Mais l'argument inverse est réel aussi

Ton intention est bonne, et elle a une justification solide :

| Pour la mousse | Chiffre |
|---|---|
| **Le QMI8658 plafonne à ±16 g** | `BUILD.md` §3 le dit déjà : « il écrêtera en speedrun » |
| Vibration typique d'un châssis RC à vitesse, montage rigide | 5-20 g efficaces, pics à 3-4× |
| Donc en rigide | **l'écrêtage est quasi permanent** |
| Un signal écrêté | est **non linéaire** : il crée des harmoniques et corrompt aussi la moyenne, donc la dynamique |

Et la mousse protège mécaniquement la carte, ce qui n'est pas rien à 350 km/h.

### 5bis.3 L'asymétrie qui devrait décider

> **On peut toujours filtrer en logiciel ce qu'on a mesuré.
> On ne peut jamais restaurer ce que la mousse a supprimé.**

La dynamique qui nous intéresse — g-g, assiette, dérive, tours — vit entre 0 et
20 Hz. Un passe-bas numérique à 20 Hz retire **toute** la vibration, parfaitement,
sans perte d'information. La mousse fait le même travail, mais de façon
irréversible et en emportant les ordres avec elle.

**Sauf que** cet argument ne tient que si le capteur n'écrête pas. Et à ±16 g en
rigide, il écrête.

### 5bis.4 Ce que faisait `architecture.md`, et pourquoi

`architecture.md` §5 avait déjà résolu le problème — avec **deux capteurs et deux
montages** :

| Capteur | Montage | Pour |
|---|---|---|
| IMU d'attitude | **amorti** | la dynamique, propre |
| **ADXL375 ±200 g** | **rigide** | la vibration, non écrêtée |

C'est la bonne réponse, et elle arrive **en phase B**. En phase A, avec un seul
capteur à ±16 g, il faut choisir.

### 5bis.5 Ce que je recommande

**Rendre le montage réversible, et trancher par la mesure au premier essai.**

```
Run 1 — montage mousse   → spectre + taux d'écrêtage
Run 2 — montage rigide   → spectre + taux d'écrêtage
                            ↓
        Comparer l'amplitude des raies à 281 / 700 / 1400 Hz
```

**Vingt minutes d'essai décident du sort de 7 fonctions.** C'est le meilleur
rapport information/effort de tout le projet.

Trois issues possibles, toutes acceptables :

| Résultat | Conséquence |
|---|---|
| Les raies passent la mousse | ✅ on garde la mousse, tout marche |
| Les raies ne passent qu'en rigide, et l'écrêtage reste tolérable | ✅ montage rigide + filtrage numérique |
| Les raies ne passent qu'en rigide, mais l'écrêtage est massif | ⚠️ **la chaîne vibratoire passe en phase B**, avec l'ADXL375 rigide et la T-Beam sur mousse — exactement ce que prévoyait `architecture.md` |

**En attendant, je conçois pour que les deux marchent** : la chaîne vibratoire est
un module optionnel qui se désactive proprement si les raies ne sortent pas, et le
PC le signale au lieu de produire des chiffres faux (EX-08).

**Si tu veux hedger dès le premier montage** : une pastille **ferme et fine**
(2-3 mm, densité moyenne) plutôt qu'une mousse épaisse et molle. Elle monte `f_n`
et préserve l'ordre de roue, en protégeant quand même des chocs.

### 5bis.6 La plaque carbone — trois effets, deux bénins

| Effet | Verdict |
|---|---|
| **Blindage RF** | ⚠️ le carbone bloque les RF. **L'antenne 915 MHz doit être déportée hors du carbone**, et l'antenne GPS doit voir le ciel. Le connecteur SMA de la T-Beam permet le déport. |
| Plan de masse sous l'antenne GPS | ✅ **plutôt favorable** — une antenne patch aime un plan de masse |
| Courants de Foucault sur le magnétomètre | ✅ **sans objet.** La conductivité du carbone est ~3000 fois plus faible que celle de l'aluminium, et on mesure du **continu** : le blindage magnétique est nul à cette fréquence |

### 5bis.7 À 10-15 cm : la saturation devient un cas nominal

| Courant | à 10 cm | à 15 cm |
|---|---|---|
| 500 A | 10 G | 6,7 G |
| 1000 A | 20 G | 13,3 G |
| **1500 A** | **30 G — pleine échelle** | 20 G |
| 2000 A | ❌ saturé | 26,7 G |
| 2250 A | ❌ | **30 G — pleine échelle** |

**Conséquences pour le logiciel :**

- pleine échelle **±30 G** systématiquement, jamais une plage plus fine
- **détection de saturation obligatoire** et journalisée, comme pour
  l'accéléromètre (EF-404) — un champ saturé donne un courant **borné, pas
  mesuré**, et le PC doit le dire
- ⚠️ **Repliement du champ tournant** : les moteurs produisent un champ à la
  fréquence électrique (1,1-1,7 kHz), échantillonné à 200 Hz. Ça se replie. Le
  **continu du pack reste exploitable** (c'est lui qui domine, les câbles de
  puissance portent bien plus de flux que les fuites de stator), mais la
  **variance** du signal sera gonflée. À filtrer, et à mesurer sur le premier log.

---

## 6. Ce que le MAX5 HV Plus G2 impose

| Fait | Conséquence |
|---|---|
| **Aucune sortie de télémétrie** — la prise est un port de configuration qui ne fonctionne qu'à l'arrêt | tous les canaux moteur sont à reconstruire de l'extérieur |
| Découpage réglable 8 – 16 kHz | voir ci-dessous |
| Drag brake réglable | **doit être à 0 %** pour la mesure de décélération en roue libre (§2.2), qui donne CdA donc la vitesse de pointe |
| 12S = 50,4 V max | fige les diviseurs d'une future île de mesure : 100 kΩ / 4,7 kΩ |

### Fréquence de découpage — le compromis, honnêtement

L'ordre électrique est à 1,1-1,7 kHz. Un découpage à 16 kHz donne ~10 fois la
fréquence électrique, contre ~5 à 8 kHz.

| | 8 kHz | 16 kHz |
|---|---|---|
| Ondulation de courant dans le moteur | plus forte → **pertes fer et cuivre supplémentaires** | plus faible |
| Pertes de commutation dans les FET de l'ESC | plus faibles | **plus fortes** |
| Séparation avec notre bande de mesure (≤ 2 kHz) | déjà large | encore plus large |
| Futur tap de phase (phase C) | filtre difficile | filtre confortable |

> **Recommandation : 16 kHz** — mais c'est un compromis, pas une évidence : on
> déplace des pertes du moteur vers l'ESC. Or c'est l'ESC qui est le point chaud
> du projet.
>
> **Et c'est un essai que notre propre système saura trancher en phase B** :
> deux runs identiques à 8 puis 16 kHz, comparaison des températures ESC au pic
> de refroidissement. Le système mesure la conséquence de son propre réglage.

---

## 7. Ce qu'il me reste à savoir

### Utile pour figer le CDC

| # | Question | Ce que ça décide |
|---|---|---|
| **M4** | **Ø pneu réel**, mesuré à l'arrêt | convertit fréquence → vitesse. Avec M3 mesurable par le système lui-même (§3.2), c'est la dernière inconnue de la chaîne |
| ~~M6~~ | ~~Nombre de pôles~~ | **fermé — toujours 4 pôles**, soit 2 paires |
| **M7** | **Masse réelle** de chaque voiture, en ordre de marche | sans elle, force de traction et puissance sont à un facteur près |
| **M2** | Le kV et le régime maximal réels tenus par ces moteurs | 80 640 tr/min à vide est très élevé pour un Ø56 — mais avec `k=2-3` on ne monte qu'à 34-51 000 en charge, ce qui est raisonnable. **Probablement un non-sujet.** |

### Phase B, sans urgence

| # | Question |
|---|---|
| M5b | Étiquetage des ports du INr4-GYB (§5.2) |
| M8 | Fréquence de découpage actuellement réglée |
| M9 | Drag brake actuellement réglé |
| M10 | La touring : même combo, ou autre chose ? |
| M11 | La touring tourne-t-elle en circuit fermé avec des tours ? *(si non, le delta-time n'a pas d'objet)* |

---

## 8. Ce que cette révision change

| Décision | Rév. A | **Rév. B** |
|---|---|---|
| Ordre moteur | 1 142 Hz (rapport supposé 4:1) | **563 – 844 Hz** (rapport réel 2-3) |
| Ordre électrique | hors de portée à 4 kHz | **dans la bande à 4 kHz** |
| Cadence recommandée | 4 kHz, 8 kHz souhaitable | **4 kHz, et 8 kHz devient inutile** |
| Détection de désynchro board only | spéculative | **à valider, mécanisme solide** — §3.1 |
| Vitesse de pointe | fixée par le rapport | **fixée par la traînée** — la mesure de CdA devient la sortie clé |
| Modes radio | un seul | **CLASSIQUE / MAX / BALISE** — §4.3 |
| Portée | non dimensionnée | **dimensionnée en deux rayons**, avec les leviers d'installation |
| Récepteur | inconnu | **INr4-GYB — gyro intégré, à prendre en compte en phase B** |
