# La stack, expliquée

> Tu fais peu d'embarqué. Ce document part de zéro sur ce qui change quand le
> code tourne sur une puce à 240 MHz avec 512 ko de RAM et une échéance à
> respecter, plutôt que sur un serveur.
>
> Java et Rust sont écartés (voir §8). Ce qui reste : **du C, du C++ restreint et
> du Python**, chacun là où il est vraiment le bon outil.

---

## 1. « Stack » ici veut dire : quatre endroits où du code tourne

Ce n'est pas un projet, c'est quatre programmes qui se parlent.

| | Où | Contrainte dominante | Vitesse d'itération |
|---|---|---|---|
| ① | **Cœur 1 de la T-Beam** | **échéance dure** : rater un échantillon est une faute | reflash, ~30 s |
| ② | **Cœur 0 de la T-Beam** | ne doit jamais bloquer ① | reflash |
| ③ | **Station sol (LoRa32)** | reçoit une entrée non fiable | reflash |
| ④ | **PC portable** | aucune contrainte dure | ~2 secondes |

Le point important : **ces quatre contextes n'ont pas les mêmes règles**, donc
pas les mêmes outils. Utiliser Python en ① serait impossible ; utiliser du C en ④
serait une perte de temps pure.

---

## 2. Ce qui change vraiment en embarqué

Six notions suffisent à comprendre tous les choix qui suivent.

### 2.1 « Temps réel » ne veut pas dire « rapide »

Ça veut dire **prévisible**. Un système qui répond en 2 ms **toujours** est temps
réel. Un système qui répond en 0,1 ms d'habitude et 80 ms une fois par minute ne
l'est pas — et c'est ce « une fois par minute » qui détruit un run.

Chez nous : on échantillonne l'accéléromètre à 4 kHz, soit **une lecture toutes
les 250 µs**. Si une fois sur mille on rate le créneau, le spectre de vibration
est faux et on ne le saura jamais.

### 2.2 Il n'y a pas de système d'exploitation qui te protège

Sur un PC, si ton programme plante, l'OS le tue et la machine continue. Ici, ton
programme **est** la machine. Un plantage = la carte est morte jusqu'à
redémarrage, en plein run.

D'où : un **chien de garde** (watchdog) — un compteur matériel qu'il faut
réarmer régulièrement. Si le code se bloque, le compteur arrive à zéro et la puce
redémarre toute seule. C'est le dernier filet.

### 2.3 L'allocation dynamique est interdite après le démarrage

Sur un PC, `malloc` / `new` / créer un objet, c'est gratuit et infini. Ici :

- la mémoire est **finie** — 512 ko de SRAM, 8 Mo de PSRAM
- l'allocateur **fragmente** : au bout de plusieurs heures, tu as de la place
  libre mais plus un seul bloc contigu → l'allocation échoue
- l'allocateur prend un **temps variable**, ce qui casse le §2.1

**La règle : on alloue tout au démarrage, et plus jamais ensuite.** Tous les
tampons ont une taille fixe, connue à la compilation. Conséquence agréable : on
sait dès le build si ça rentre.

### 2.4 Deux cœurs, et une frontière stricte entre eux

L'ESP32-S3 a deux cœurs. On les sépare :

```
CŒUR 1  ──►  échantillonner, horodater, valider     ← ne bloque JAMAIS
             │
             │  file d'attente (un tampon circulaire, sans verrou)
             ▼
CŒUR 0  ──►  écrire la SD, émettre la radio, l'OLED ← a le droit de bloquer
```

Ce qui rend ça nécessaire : **une écriture sur carte SD peut bloquer 40 ms**
(la carte efface un bloc en interne, tu ne contrôles rien). Si ça arrivait sur le
cœur 1, on perdrait 160 échantillons à 4 kHz.

Le mécanisme qui les relie s'appelle un **ring buffer** (tampon circulaire) : le
cœur 1 écrit dedans, le cœur 0 lit dedans, aucun des deux n'attend l'autre.

### 2.5 Le DMA fait le travail sans le processeur

**DMA** = Direct Memory Access. Un module matériel qui déplace des octets d'un
périphérique vers la mémoire **pendant que le processeur fait autre chose**.

Chez nous : le capteur remplit sa propre file interne (son *FIFO*), le DMA la
vide vers la RAM, et le processeur ne se réveille que tous les 64 échantillons.
C'est ce qui rend le 4 kHz gratuit en CPU.

### 2.6 Ce que « proche de la machine » veut dire concrètement

Trois exemples qu'on va rencontrer :

- **`uint64_t` pour le temps, jamais un `float`.** Un `float` a 24 bits de
  mantisse : au bout de 4 heures en microsecondes, il ne peut plus représenter la
  milliseconde. Le bug est silencieux et l'analyse est fausse.
- **`int16_t` pour les mesures brutes.** L'accéléromètre sort 16 bits. On les
  logue tels quels — la conversion en m/s² se fait sur le PC. On divise le
  volume par deux et on garde la valeur exacte du capteur.
- **La taille d'une structure compte.** Ajouter un champ de 4 octets à une trame
  émise 4 000 fois par seconde, c'est 16 ko/s de plus.

---

## 3. Couche 1 — `firmware/commun/`, en C

C'est **la pièce centrale** de toute la stack, et la plus petite.

### Ce que c'est

Un module qui ne sait rien du matériel. Il ne fait ni entrée/sortie, ni allocation,
ni horloge. Il prend des octets et rend des structures, ou une erreur.

```
trames.h        les définitions : quel type de trame, quels champs, quelle taille
trames.c        sérialiser (structure → octets) et désérialiser (octets → structure)
crc.c           le CRC16 — une empreinte qui détecte une corruption
plausibilite.c  les bornes physiques : « une vitesse GPS de 400 m/s est impossible »
```

### Pourquoi du C, et pas autre chose

Parce que **ce même fichier doit compiler partout** :

| Il tourne sur | Pour faire quoi |
|---|---|
| La T-Beam | fabriquer les trames |
| La station sol | vérifier les trames reçues |
| Le PC | les décoder |
| Un **fuzzer** sur ton portable | prouver qu'aucune séquence d'octets ne le fait planter |

Le C est le seul langage que ces quatre environnements parlent nativement.

### Pourquoi c'est important

Deux raisons, et la seconde est la vraie.

**1.** Si le protocole était écrit deux fois — une en C pour la carte, une en
Python pour le PC — les deux versions divergeraient. Un champ décalé d'un octet,
et le PC lit des chiffres plausibles mais faux. **Ce bug ne se voit pas à
l'exécution.** Il se voit trois semaines plus tard, quand une courbe n'a pas de
sens. Avec un seul code, il ne peut pas exister.

**2. Le fuzzing.** Un *fuzzer* est un programme qui envoie des millions
d'entrées aléatoires ou déformées à ton code et signale tout plantage. C'est
gratuit, ça tourne sur ton portable, et ça n'a besoin d'aucun matériel.

> La station sol reçoit des octets issus d'un canal radio bruité. Ce n'est pas
> une entrée « en général correcte », c'est une **entrée hostile**. Un paquet
> corrompu ne doit jamais faire tomber la station ni le PC. Le fuzzer est ce qui
> le prouve — et il peut tourner dès cette semaine, avant que les cartes
> n'arrivent.

---

## 4. Couche 2 — le firmware, en C++ « restreint »

### Pourquoi C++ et pas C

Parce que le compilateur peut vérifier des choses à ta place, **gratuitement** :

| Ce que le C++ apporte | Concrètement |
|---|---|
| `static_assert` | *« cette trame doit faire exactement 26 octets »* → **si ce n'est pas le cas, ça ne compile pas** |
| Types forts | on ne peut pas passer des millisecondes là où le code attend des microsecondes |
| RAII | un verrou pris est **toujours** relâché, même sur un chemin d'erreur oublié |
| `constexpr` | les calculs de constantes se font au build, coût nul à l'exécution |

### Ce que « restreint » veut dire

Ce n'est pas le C++ des applications. C'est le profil qu'on trouve dans le
logiciel de vol. Concrètement, six règles :

| Règle | Ce que ça évite |
|---|---|
| **Pas d'exceptions** (`-fno-exceptions`) | une exception crée un chemin d'exécution invisible et de durée imprévisible → casse le §2.1 |
| **Pas de RTTI** (`-fno-rtti`) | coût mémoire et temps caché, sans utilité ici |
| **Aucune allocation après l'init** | §2.3 |
| **Pas de conteneurs qui allouent** — pas de `std::vector`, `std::string`, `std::map` | idem. On utilise des tableaux de taille fixe |
| **Pas de `printf` dans le cœur 1** | le formatage alloue et prend un temps variable |
| Compilation en `-Wall -Wextra -Werror` | **aucun avertissement toléré** — en embarqué, un avertissement est un bug qui attend |

> **Ce profil produit le même binaire que du C équivalent.** On ne paie rien à
> l'exécution, on gagne les vérifications à la compilation. C'est le meilleur
> compromis « proche de la machine » sans repartir de zéro.

---

## 5. L'outillage embarqué — qui fait quoi

Trois noms qui reviennent, et qui se superposent :

```
┌──────────────────────────────────────────────────────┐
│  PlatformIO         l'outil de build et de flash     │  ← tu tapes une commande
│  ┌────────────────────────────────────────────────┐  │
│  │  ESP-IDF        le SDK officiel Espressif      │  │  ← les pilotes de la puce
│  │  ┌──────────────────────────────────────────┐  │  │
│  │  │  FreeRTOS   le mini-ordonnanceur         │  │  │  ← les tâches, les files
│  │  └──────────────────────────────────────────┘  │  │
│  └────────────────────────────────────────────────┘  │
└──────────────────────────────────────────────────────┘
```

| Nom | Rôle | Ce que tu en vois |
|---|---|---|
| **PlatformIO** | compile, flashe, gère les bibliothèques | un fichier `platformio.ini`, et une commande |
| **ESP-IDF** | le SDK d'Espressif : SPI, I²C, UART, DMA, PSRAM, WiFi | les appels de pilotes |
| **FreeRTOS** | crée des tâches, les épingle sur un cœur, gère les files | c'est lui qui matérialise le §2.4 |

**FreeRTOS n'est pas un OS** au sens Linux : pas de fichiers, pas de processus,
pas de protection mémoire. C'est un ordonnanceur de quelques kilo-octets qui
permet d'avoir plusieurs « tâches » avec des priorités. C'est exactement ce
qu'il nous faut, et rien de plus.

### Les bibliothèques qu'on prend, et celles qu'on écrit

| Besoin | Choix | Pourquoi |
|---|---|---|
| Radio SX1262 | **RadioLib** | LoRa **et** GFSK sur la même API — c'est ce qui rend le passage en GFSK peu coûteux |
| Carte SD | **SdFat** en SDIO 4 bits | rapide, allocation contrôlable |
| GPS | **on écrit le décodeur UBX nous-mêmes** | ⚠️ les bibliothèques grand public font du NMEA, qui rend mal la vitesse Doppler et la qualité du fix — nos deux données les plus précieuses |
| IMU QMI8658 | **pilote maison** | les bibliothèques publiques lisent registre par registre en bloquant. On veut le FIFO + DMA (§2.5) |
| FFT et filtres | **esp-dsp** (Espressif) | optimisé pour les instructions vectorielles de la puce |

---

## 6. Couche 3 — le PC, en Python

### Pourquoi ce n'est pas une contradiction

On vient de passer cinq sections à parler de déterminisme et d'octets. Puis on
choisit Python. C'est cohérent, et voici pourquoi.

**Le PC n'a aucune échéance dure.** Il affiche des choses pour un humain, qui
perçoit « instantané » en dessous de 100 ms. On a mesuré le chemin complet :

| Étape, pour une trame | Coût |
|---|---|
| Décodage (le C de `commun/`, appelé depuis Python) | ~1 µs |
| Mise à jour du filtre de fusion (NumPy) | 30 – 80 µs |
| Évaluation des règles d'alerte | < 100 µs |
| Envoi vers le navigateur | ~50 µs |
| **Total** | **~200 µs** |
| **À 25 trames/s** | **0,5 % d'un cœur** |

> **Le langage du PC se choisit sur la vitesse d'itération, pas sur la
> performance.** Le calcul lourd de NumPy et SciPy est déjà du C et du Fortran
> compilés — Python ne fait que les piloter.

Et l'itération compte énormément ici : les règles d'alerte, les seuils, les
heuristiques de coaching vont changer **à chaque sortie**. En Python, c'est deux
secondes. En compilé, c'est un cycle de build à chaque idée.

### Le pont : cffi

`cffi` permet à Python d'appeler directement une fonction C compilée.

```
firmware/commun/*.c  ──compilé──►  une bibliothèque
                                        │
                                   cffi │
                                        ▼
                                   pc/protocole.py
```

Résultat : **le PC décode avec exactement le même code que la carte encode.**
Pas de réimplémentation, pas de dérive possible.

---

## 7. Ce que tu touches, quand tu veux faire quoi

C'est le test qui valide une architecture : est-ce qu'un changement typique
touche un seul endroit ?

| Tu veux… | Tu modifies | Faut-il reflasher ? |
|---|---|---|
| Changer un seuil d'alarme | un fichier de configuration sur le PC | non |
| Ajouter une nouvelle alerte | un fichier de règles | non |
| Ajouter une analyse (nouveau graphe, nouvelle mesure) | un module Python | non |
| Ajouter un champ à une trame | `commun/trames.h` — le PC suit automatiquement | oui |
| Ajouter un capteur | un descripteur dans le registre de capteurs | oui |
| Passer de LoRa à GFSK | une implémentation derrière l'interface radio | oui |
| Changer la cadence d'échantillonnage | la configuration sur la carte SD | non |

> **Aucune ligne du chemin temps réel ne bouge quand l'intelligence change.**
> C'est ce qui rend la baseline extensible — et c'est formalisé dans les
> exigences EX du [`CDC.md`](CDC.md) §4.

---

## 8. Ce qu'on n'utilise pas

| | Pourquoi |
|---|---|
| **Java** | écarté. Il n'existe pas de JVM viable sur ESP32-S3 avec des garanties temps réel : le ramasse-miettes peut interrompre l'exécution pendant plusieurs millisecondes, ce qui est rédhibitoire au vu du §2.1 |
| **Rust** | écarté. Le langage serait un bon choix conceptuel, mais les pilotes de *cette* carte — SX1262, UBX, SDMMC, PSRAM, AXP2101 — sont là où le projet se noierait |
| **Assembleur** | inutile. `esp-dsp` exploite déjà les instructions vectorielles de la puce pour la FFT et les filtres. En écrire à la main ne gagnerait rien et coûterait la portabilité vers le desktop |
| **Arduino comme socle** | on garde l'accès aux bibliothèques Arduino quand elles rendent service, mais le cœur temps réel est en ESP-IDF direct : on a besoin d'épingler les tâches sur un cœur précis, ce qu'Arduino masque |

---

## 8bis. Convention de langue — tout en français

**Décision : identifiants, commentaires et documentation en français.**

Une seule contrainte technique à respecter :

> ⚠️ **Pas d'accent ni de cédille dans les identifiants.** Le C99 ne garantit pas
> les caractères non-ASCII dans les noms, et les chaînes d'outils varient.
> Les **commentaires** en revanche acceptent l'UTF-8 sans problème.

```c
/* Densité de l'air, calculée à partir de la pression, de la
   température et de l'humidité mesurées au départ du run. */
float densite_air;          /* et non densité_air */

uint64_t horodatage_us;
int16_t  vitesse_doppler_mms;
uint16_t cadence_hz;
```

**Ce qui reste en anglais, et qu'on ne peut pas changer** : les appels de
bibliothèque (`esp_timer_get_time`, `radio.transmit`, `np.fft.rfft`), les
mots-clés du langage, et les noms de fichiers d'en-tête système. Le mélange est
inévitable et sans gravité.

**Convention de nommage** retenue, pour rester lisible :

| | |
|---|---|
| Types | `TrameImu`, `EtatSysteme` — capitale initiale, sans séparateur |
| Fonctions | `serialiser_trame()`, `verifier_bornes()` — minuscules, souligné |
| Variables | `vitesse_sol`, `nb_satellites` | 
| Constantes | `CADENCE_ACCEL_HZ`, `SEUIL_IMPACT_G` — majuscules |
| Unités dans le nom quand il y a doute | `duree_us`, `distance_mm`, `angle_cdeg` |

Ce dernier point n'est pas cosmétique : **une unité dans le nom évite la classe
d'erreur la plus coûteuse** — mélanger des millisecondes et des microsecondes, ou
des degrés et des centidegrés, dans un système où tout est en entiers.

---

## 9. Récapitulatif

| Couche | Langage | Taille attendue | Ce qui la caractérise |
|---|---|---|---|
| `firmware/commun/` | **C99** | petite, quelques centaines de lignes | compile partout, fuzzable, **zéro dépendance** |
| Firmware véhicule | **C++17 restreint** | le plus gros du code embarqué | déterministe, sans allocation |
| Firmware sol | **C++17 restreint** | petit | ne fait confiance à rien de ce qu'il reçoit |
| PC | **Python** | le plus gros du projet en volume | change tout le temps, et c'est voulu |

**Trois langages, une seule définition du protocole, et une frontière claire :
ce qui doit être prouvé est en C ; ce qui doit être rapide à changer est en
Python ; ce qui doit être à l'heure est en C++ restreint.**
