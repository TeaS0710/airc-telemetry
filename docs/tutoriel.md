# Tutoriel — de la boîte au premier flash

> Écrit pour quelqu'un qui **développe mais ne fait pas d'embarqué**. Les bases
> de programmation sont supposées acquises ; tout ce qui est spécifique à une
> carte est expliqué.
>
> Rien ici n'est irréversible. **L'ESP32-S3 est très difficile à briquer** — il
> a un mode de récupération matériel qui survit à n'importe quel firmware raté.
> Tu peux te tromper sans conséquence.

---

# PARTIE 1 — À la réception

## 1.1 Vérifier ce qui est arrivé

Avant tout branchement. Trois points, et deux d'entre eux sont des erreurs de
commande fréquentes.

| # | À vérifier | Où regarder | Si c'est faux |
|---|---|---|---|
| 1 | **Variante 915 MHz** | sérigraphie sur le module LoRa, ou fiche du vendeur | ⚠️ un module 433 ou 868 MHz ne communiquera pas avec l'autre carte, et l'antenne sera désaccordée |
| 2 | **GPS u-blox MAX-M10S**, pas Quectel L76K | sérigraphie sur le module GNSS | ⚠️ le L76K ne fournit ni le modèle dynamique « Airborne », ni la qualité de fix détaillée — **EF-104 et EF-105 tombent** |
| 3 | **Câble USB-C data**, pas charge seule | essayer : un câble de charge n'énumère aucun périphérique | rien ne se passera au branchement |

**Inventaire attendu**

- [ ] LilyGO T-Beam Supreme — ESP32-S3, 915 MHz, MAX-M10S
- [ ] TTGO LoRa32 V2.1 — 915 MHz *(station sol)*
- [ ] 2 antennes 915 MHz SMA
- [ ] Câble USB-C data
- [ ] microSD 32 Go classe 10
- [ ] *(optionnel à ce stade)* accumulateur 18650

> ⚠️ **Visser les deux antennes avant tout branchement.** Émettre sans antenne
> peut endommager l'étage de puissance du SX1262. C'est la seule manipulation de
> ce tutoriel qui peut casser quelque chose.

## 1.2 Premier branchement

1. Antenne vissée
2. microSD insérée *(formatée en FAT32)*
3. USB-C entre la carte et le PC

**Ce qui doit se passer** : l'écran OLED s'allume avec le firmware d'usine, et un
port série apparaît sur le PC.

```bash
ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null
```

| Résultat | Sens |
|---|---|
| `/dev/ttyACM0` | ✅ **USB natif CDC** — c'est le cas attendu sur T-Beam Supreme |
| `/dev/ttyUSB0` | convertisseur série externe — normal sur la LoRa32 |
| rien | voir §1.3 |

### Permissions — le piège Linux classique

Si le port existe mais que l'accès est refusé :

```bash
sudo usermod -aG dialout $USER
```

⚠️ **Il faut se déconnecter et se reconnecter** pour que le groupe prenne effet.
C'est la cause n° 1 de « ça ne marche pas » sous Linux.

## 1.3 Si rien n'apparaît

Dans l'ordre, du plus probable au moins probable :

| Cause | Vérification |
|---|---|
| Câble de charge | en essayer un autre — c'est la cause la plus fréquente |
| Groupe `dialout` | `groups` doit contenir `dialout` |
| Carte en mode téléchargement | maintenir `BOOT`, appuyer et relâcher `RESET`, relâcher `BOOT` |
| Alimentation insuffisante | brancher sur un port du PC, pas un hub passif |

---

# PARTIE 2 — Ce qui est différent de ce que tu connais

Six notions. Elles suffisent à comprendre tout le reste, et elles expliquent les
règles du [`CDC`](CDC.md) qui pourraient sembler arbitraires.

## 2.1 Il n'y a pas de système d'exploitation

Sur un PC, si ton programme plante, l'OS le tue et la machine continue. Ici,
**ton programme *est* la machine**. Un plantage = la carte est morte jusqu'à
redémarrage — en plein run.

D'où le **chien de garde** : un compteur matériel qu'il faut réarmer
régulièrement. S'il arrive à zéro, la puce redémarre seule. C'est le dernier
filet, et c'est pour ça que `ENF-104` l'exige par tâche.

## 2.2 « Temps réel » veut dire *prévisible*, pas *rapide*

Un système qui répond en 2 ms **toujours** est temps réel. Un système qui répond
en 0,1 ms d'habitude et 80 ms une fois par minute ne l'est pas — et c'est ce
« une fois par minute » qui détruit un run.

Chez nous : l'accéléromètre est lu à 4 kHz, soit **une fois toutes les 250 µs**.
Rater un créneau sur mille fausse le spectre, sans que rien ne le signale.

## 2.3 On n'alloue pas de mémoire après le démarrage

Sur un PC, créer un objet est gratuit et infini. Ici :

- la mémoire est **finie** — 512 ko de SRAM, 8 Mo de PSRAM
- l'allocateur **fragmente** : au bout de quelques heures, il reste de la place
  libre mais plus un seul bloc contigu
- l'allocateur prend un **temps variable**, ce qui casse §2.2

D'où `ENF-101` : **on alloue tout au démarrage, plus jamais ensuite.** Effet
agréable — on sait dès la compilation si ça rentre.

## 2.4 Deux cœurs, et une frontière stricte

```
CŒUR 1  ─►  échantillonner, horodater, valider     ← ne bloque JAMAIS
            │
            │  ring buffer (tampon circulaire, sans verrou)
            ▼
CŒUR 0  ─►  écrire la SD, émettre la radio, l'OLED ← a le droit de bloquer
```

Ce qui rend la séparation nécessaire : **une écriture sur carte SD peut bloquer
40 ms.** La carte efface un bloc en interne et tu ne contrôles rien. Sur le cœur
1, ce serait 160 échantillons perdus à 4 kHz.

## 2.5 Le DMA travaille pendant que le processeur fait autre chose

**DMA** = accès direct à la mémoire. Un module matériel déplace les octets d'un
périphérique vers la RAM sans le processeur.

Chez nous : le capteur remplit sa file interne (son *FIFO*), le DMA la vide vers
la RAM, et le processeur ne se réveille que tous les 64 échantillons. C'est ce
qui rend le 4 kHz gratuit en CPU — et c'est aussi ce qui permet de tenir `EF-103`,
parce que **l'horodatage vient de l'horloge du capteur, pas de la boucle
logicielle**.

## 2.6 Les entiers, pas les flottants

Trois exemples qu'on rencontrera :

| Règle | Pourquoi |
|---|---|
| **`uint64_t` pour le temps, jamais un `float`** | un `float` a 24 bits de mantisse : après 4 h en microsecondes, il ne représente plus la milliseconde. Bug silencieux, analyse fausse |
| **`int16_t` pour les mesures brutes** | l'accéléromètre sort 16 bits. On les logue tels quels et on convertit sur le PC : moitié moins de volume, valeur exacte du capteur |
| **L'unité dans le nom** | `duree_us`, `distance_mm`, `angle_cdeg`. Mélanger des millisecondes et des microsecondes est l'erreur la plus coûteuse d'un système en entiers |

---

# PARTIE 3 — Installer la chaîne d'outils

## 3.1 Ce qu'on installe, et qui fait quoi

```
┌──────────────────────────────────────────────────────┐
│  PlatformIO         build, flash, bibliothèques      │  ← tu tapes une commande
│  ┌────────────────────────────────────────────────┐  │
│  │  ESP-IDF        le SDK Espressif               │  │  ← les pilotes de la puce
│  │  ┌──────────────────────────────────────────┐  │  │
│  │  │  FreeRTOS   l'ordonnanceur               │  │  │  ← tâches, files, priorités
│  │  └──────────────────────────────────────────┘  │  │
│  └────────────────────────────────────────────────┘  │
└──────────────────────────────────────────────────────┘
```

**FreeRTOS n'est pas un OS** au sens Linux : pas de fichiers, pas de processus,
pas de protection mémoire. C'est un ordonnanceur de quelques kilo-octets qui
permet d'avoir des tâches avec des priorités, et de les **épingler sur un cœur**
— ce qui matérialise §2.4.

## 3.2 Installation

```bash
# PlatformIO en ligne de commande
python3 -m venv ~/.platformio-venv
~/.platformio-venv/bin/pip install platformio

# Rendre la commande accessible
echo 'export PATH="$HOME/.platformio-venv/bin:$PATH"' >> ~/.bashrc
source ~/.bashrc

pio --version
```

La première compilation téléchargera la chaîne ESP32 (~500 Mo). C'est long une
fois, puis c'est en cache.

## 3.3 Vérifier que la carte est vue

```bash
pio device list
```

Doit montrer le port et, idéalement, l'identifiant USB d'Espressif.

---

# PARTIE 4 — Le premier programme

> Objectif : **voir quelque chose sur l'écran et dans la console.** Rien
> d'utile, mais qui prouve que toute la chaîne fonctionne.

## 4.1 Structure minimale

```
firmware/vehicule/
├── platformio.ini
└── src/
    └── principal.cpp
```

`platformio.ini` :

```ini
[env:tbeam-supreme]
platform = espressif32
board = esp32-s3-devkitc-1
framework = espidf, arduino
monitor_speed = 115200

; Mémoire externe — indispensable pour le tampon de log
board_build.arduino.memory_type = qio_opi
build_flags =
    -DBOARD_HAS_PSRAM
    -DARDUINO_USB_CDC_ON_BOOT=1   ; la console passe par l'USB natif
    -Wall -Wextra
    -fno-exceptions               ; profil restreint, cf. stack.md §4
    -fno-rtti
```

## 4.2 Le programme

```cpp
/* Premier programme — vérifie que la chaîne complète fonctionne.
   Ne fait rien d'utile : c'est le but. */

#include <Arduino.h>

/* Épingler une tâche sur un cœur précis est la base de tout le reste.
   Voir decoupage.md §1 — cœur 1 temps réel, cœur 0 best effort. */
static void tache_temoin(void* /*parametres*/)
{
    uint32_t compteur = 0;

    for (;;) {
        Serial.printf("[coeur %d] battement %u · PSRAM libre %u o\n",
                      xPortGetCoreID(),
                      compteur++,
                      (unsigned) ESP.getFreePsram());

        vTaskDelay(pdMS_TO_TICKS(1000));   /* rend la main pendant 1 s */
    }
}

void setup()
{
    Serial.begin(115200);
    delay(2000);                            /* le temps que l'USB énumère */

    Serial.println("=== AI_RC — premier demarrage ===");
    Serial.printf("PSRAM totale : %u octets\n", (unsigned) ESP.getPsramSize());

    /* Crée la tâche témoin sur le cœur 1.
       Le dernier argument est le numéro de cœur — c'est LUI qui compte. */
    xTaskCreatePinnedToCore(
        tache_temoin,      /* fonction              */
        "temoin",          /* nom, pour le debug    */
        4096,              /* taille de pile, octets*/
        nullptr,           /* paramètres            */
        5,                 /* priorité              */
        nullptr,           /* poignée de tâche      */
        1                  /* CŒUR 1                */
    );
}

void loop()
{
    /* Vide : tout le travail est dans les tâches.
       loop() tourne sur le cœur 0 avec une priorité basse. */
    vTaskDelay(pdMS_TO_TICKS(1000));
}
```

## 4.3 Compiler, flasher, observer

```bash
cd firmware/vehicule
pio run                    # compiler
pio run -t upload          # flasher
pio device monitor         # observer  (Ctrl+A puis K pour quitter)
```

**Résultat attendu**

```
=== AI_RC — premier demarrage ===
PSRAM totale : 8388608 octets
[coeur 1] battement 0 · PSRAM libre 8386000 o
[coeur 1] battement 1 · PSRAM libre 8386000 o
```

**Ce que ça prouve** — et ce n'est pas rien :

| Observation | Ce qui est validé |
|---|---|
| Le texte apparaît | chaîne d'outils, flash, USB CDC |
| `PSRAM totale : 8388608` | ⚠️ **les 8 Mo de mémoire externe sont actifs** — sans ça, pas de tampon de log |
| `[coeur 1]` | l'épinglage sur un cœur fonctionne |
| Le compteur avance régulièrement | l'ordonnanceur tourne |

> ⚠️ **Si `PSRAM totale : 0`**, la ligne `memory_type = qio_opi` est absente ou
> fausse. Rien d'autre ne marchera : c'est à corriger avant d'aller plus loin.

## 4.4 Si le flash échoue

| Symptôme | Cause | Remède |
|---|---|---|
| `Failed to connect` | la carte n'est pas en mode téléchargement | maintenir `BOOT`, appuyer/relâcher `RESET`, relâcher `BOOT` |
| `Permission denied` | groupe `dialout` | §1.2, et **se reconnecter** |
| Le flash passe, rien à l'écran | l'USB s'est réénuméré | relancer `pio device monitor` |
| Redémarrages en boucle | débordement de pile ou panique | lire la trace dans le moniteur — elle nomme la tâche fautive |

---

# PARTIE 5 — Le mode de récupération

**Rien de ce que tu flasheras ne peut briquer la carte définitivement.**

L'ESP32-S3 a un chargeur d'amorçage **en ROM**, ineffaçable. Si le firmware
plante au démarrage, redémarre en boucle, ou est totalement corrompu :

1. Maintenir `BOOT`
2. Appuyer et relâcher `RESET`
3. Relâcher `BOOT`

La carte est alors en mode téléchargement, **quel que soit** l'état de la flash.

Pour repartir de zéro :

```bash
pio run -t erase          # efface toute la flash
pio run -t upload         # reflashe
```

> C'est la raison pour laquelle on peut expérimenter librement. **La seule
> manipulation réellement risquée de tout ce tutoriel est d'émettre sans
> antenne.**

---

# PARTIE 6 — L'ordre des étapes suivantes

Le plan complet est dans [`plan-de-build.md`](plan-de-build.md). Rappel de
l'essentiel :

| | Étape | Pourquoi cet ordre |
|---|---|---|
| 1 | **Protocole `commun/` en C** | tout en dépend, et ça se teste sur desktop en millisecondes |
| 2 | **Véhicule simulé** | permet de développer tout le PC sans la voiture |
| 3 | **Chaîne PC + dashboard** | à la fin, le PC attend la carte |
| 4 | Socle firmware | ce tutoriel en est le début |
| 5 | **GNSS en premier** parmi les capteurs | ⚠️ le modèle dynamique est le piège silencieux du projet |
| 6 | Radio | quand il y a quelque chose à envoyer |

> **Les trois premières étapes ne demandent pas la carte.** Elle vient d'arriver,
> mais le chemin le plus rapide vers un dashboard vivant ne passe pas par elle.

---

# Annexe — Aide-mémoire

```bash
# Compiler et flasher
pio run -t upload

# Observer la console        (Ctrl+A puis K pour quitter)
pio device monitor

# Tout en un
pio run -t upload -t monitor

# Repartir de zéro
pio run -t erase

# Lister les ports
pio device list

# Taille du binaire et occupation mémoire
pio run -t size
```

| Combinaison | Effet |
|---|---|
| `BOOT` + `RESET` | mode téléchargement — la récupération universelle |
| `RESET` seul | redémarrage simple |
| `Ctrl+A` puis `K` | quitter le moniteur série |

**Les trois erreurs qui coûtent le plus de temps**

1. Câble USB de **charge** au lieu de **data** — rien ne s'énumère
2. Groupe `dialout` sans **reconnexion** — le port existe mais l'accès est refusé
3. `memory_type = qio_opi` oublié — **la PSRAM reste à zéro** et le tampon de log est impossible
