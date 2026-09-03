# Matériel vérifié — relevé du 4 août 2026

> Relevé **par interrogation directe des cartes**, pas sur fiche constructeur.
> Méthode : lecture de l'identifiant de puce par `esptool`, puis capture de la
> séquence de démarrage du firmware d'usine.

> ### ⚠️ Révision du 6 août 2026 — lot L0, « les documents doivent dire ce que le code fait »
>
> Ce document servait de référence à trois chantiers **et il en a fabriqué un
> défaut**. Trois corrections, toutes de la même famille : *une correction
> appliquée à un endroit du document et pas à l'autre.*
>
> | # | Ce qui était écrit | Ce qui est vrai | Conséquence qu'il avait déjà produite |
> |---|---|---|---|
> | 1 | §2 : « QMI8658 · SPI · **ID `0x7C`** », sans source | `0x7C` est un **`REVISION_ID`** (registre `0x01`), pas un identifiant. L'identité est `WHO_AM_I = 0x05` au registre `0x00` — **[S3]**, §2.1 | Recopié dans `firmware/vehicule/src/autotest.h:78` ⇒ **défaut B2**, armement refusé |
> | 2 | §2 : « microSD · Bus **SDIO** » | **SPI**, bus **partagé** avec le QMI8658 (§7, sources [S1]/[S2]) — établi dès le 5 août plus bas dans ce même document | Le document se contredisait d'une section à l'autre |
> | 3 | §6 : véhicule = **`qio_opi`** | **`qio_qspi`** — démenti par le premier allumage, firmware corrigé le 5 août | Le message d'aide de l'auto-test dit encore `qio_opi` (**défaut B3**, lot V3) |
>
> ⚠️ **Ce qui n'est PAS corrigé ici, volontairement** : la valeur `0x3E` que la
> carte rend réellement **reste inexpliquée** (§2.1). C'est le travail de V3,
> *avec une mesure*. Inventer une cause ici la propagerait partout.
>
> **Vérification :** chaque référence `fichier:ligne` de ce document est
> contrôlée par le script d'ancres du lot L0 — voir la fin de
> [`etat-defauts.md`](etat-defauts.md).

---

## 1. Les deux cartes

| | **Véhicule** | **Station sol** |
|---|---|---|
| Modèle | **T-Beam Supreme** | **T3-S3 V1.X** |
| Port | `/dev/ttyACM1` | `/dev/ttyACM0` |
| MAC | `48:CA:43:56:7C:80` | `1C:DB:D4:BD:22:54` |
| Puce | ESP32-S3 QFN56, rév. v0.2 | ESP32-S3 QFN56, rév. v0.2 |
| Cœurs / fréquence | 2 × 240 MHz + cœur basse conso | idem |
| **Flash** | **8 Mo** (GigaDevice) | **4 Mo** (XMC) |
| **PSRAM** | **8 Mo** — externe, octale | **2 Mo** — intégrée, quad |
| USB | **JTAG/série natif** `303a:1001` | idem |
| Quartz | 40 MHz | 40 MHz |

> ⚠️ **Piège de détection à connaître.** `esptool` ne rapporte que la PSRAM
> **intégrée au boîtier**, lue en eFuse. La T-Beam Supreme utilise de la PSRAM
> **externe octale** : `esptool` n'en voit aucune, alors qu'elle est bien
> présente et détectée au démarrage (`PSRAM is enable! PSRAM: 8.00MB`).
> **Ne jamais conclure à l'absence de PSRAM sur la seule sortie d'`esptool`.**

---

## 2. Périphériques du véhicule — tous confirmés

Relevés par le balayage I²C du firmware d'usine. **Les deux périphériques SPI
(QMI8658, SX1262) ne sont pas dans ce balayage** : un scan I²C ne peut, par
construction, rien dire d'un composant SPI. C'est de cet oubli qu'est née la
faute corrigée au §2.1.

| Périphérique | Bus | Adresse | Exigence servie |
|---|---|---|---|
| **QMI8658** — inertiel 6 axes | SPI | CS 34 · **identité : voir §2.1** | EF-101, EF-102 |
| **QMC6310U** — magnétomètre | Wire | `0x1C` | EF-109b · **moniteur de perturbation** |
| **BME280** — P, T, humidité | Wire | `0x77` | EF-107 |
| **OLED** | Wire | `0x3C` | R09 |
| **AXP2101** — gestion d'alimentation | Wire1 | `0x34` | EF-109, **EF-256 auto-mesure de consommation** |
| **PCF8563** — RTC | Wire1 | `0x51` | EF-205 |
| **GNSS u-blox** | UART | — | EF-104, EF-105 |
| **SX1262** — radio | SPI | CS 10, bus dédié (§7) | EF-301 |
| microSD | **SPI** — bus partagé, CS 47 (§7) | — | ⚠️ **`Failed to init Sd Card`** — aucune carte insérée le 4 août |

> ⚠️ **Corrigé le 6 août 2026.** Ce tableau annonçait « microSD · Bus **SDIO** ».
> C'était faux, et le bloc de corrections du 5 août (plus bas) le disait déjà
> sans que la ligne soit reprise : **la microSD est en SPI**, sur le bus
> **partagé** avec le QMI8658. Un document qui se contredit d'une section à
> l'autre laisse le lecteur choisir la mauvaise moitié. Le brochage sourcé est
> au §7 ; le firmware l'a acté
> (`firmware/vehicule/src/principal.cpp:1111`, commentaire de `sd_monter`).

**Deux bus I²C distincts** — capteurs sur `Wire`, alimentation et RTC sur
`Wire1`. C'est une bonne nouvelle pour EF-103 : le trafic de l'AXP2101 et du RTC
ne perturbera pas la lecture des capteurs.

---

### 2.1 ⚠️ L'identité du QMI8658 — ce que `0x7C` désigne réellement

**Ce que ce document affirmait, et qui était faux.** La ligne du tableau
ci-dessus portait « **QMI8658 · SPI · ID `0x7C`** », sans source. Cette valeur
a été recopiée telle quelle dans l'auto-test
(`firmware/vehicule/src/autotest.h:78`, `AUTOTEST_QMI8658_ID_ATTENDU 0x7Cu`),
qui refuse aujourd'hui l'armement du véhicule. **C'est ce document qui a
fabriqué le défaut B2.**

**Ce que dit la fiche technique.** Registres 0x00 et 0x01 du QMI8658 :

| Registre | Nom | Accès | Valeur par défaut | Ce que c'est |
|---|---|---|---|---|
| **`0x00`** | `WHO_AM_I` | lecture seule | **`0x05`** | « *Device identifier 0x05 — to identify the device is a QST sensor* » |
| **`0x01`** | `REVISION_ID` | lecture seule | **`0x7C`** (variante **A**) | « *Device Revision ID* » |

> **Source [S3]** — QST Corporation, *QMI8658A Datasheet*, **Document# 13-52-25,
> Rev A**, © 2022, **§5.2 « Chip Information Register », Table 21**.
> Miroir consulté : `https://files.waveshare.com/upload/5/5f/QMI8658A_Datasheet_Rev_A.pdf`
> Vérifié par extraction du texte du PDF, pas de mémoire.
>
> **Source [S4]** — QST Corporation, *QMI8658C datasheet*, **Rev 0.8**, © 2021,
> **Table 25 « General Purpose Register Description »** : `WHO_AM_I = 0x05`,
> `REVISION_ID = `**`0x79`**.
> Miroir : `https://files.waveshare.com/upload/3/36/QMI8658C_datasheet_rev_0.8.pdf`

**Conclusion, et elle est étroite :**

1. **`0x7C` n'est pas un identifiant de puce. C'est un numéro de révision**, lu
   au registre **`0x01`**, pas au registre `0x00`. Le document l'avait noté
   comme « ID » ; c'était une révision.
2. **Le seul octet d'identité du QMI8658 est `0x05`, au registre `0x00`.** C'est
   la valeur que le pilote attend déjà
   (`firmware/vehicule/src/capteurs/qmi8658.cpp:344`), et il lit bien le bon
   registre (`firmware/vehicule/src/capteurs/qmi8658.cpp:23-24`, puis
   `firmware/vehicule/src/capteurs/qmi8658.cpp:426-440` : `WHO_AM_I` d'abord,
   `REVISION_ID` ensuite et séparément).
   **C'est l'auto-test qui a tort, pas le pilote.**
3. ⚠️ **`REVISION_ID` ne peut de toute façon PAS servir de contrôle
   d'identité** : les deux fiches ne donnent pas la même valeur (`0x7C` pour la
   variante A, `0x79` pour la variante C) — et le tableau récapitulatif de
   registres des **deux** fiches annonce encore une troisième valeur par défaut,
   `01101000` = `0x68`, en désaccord avec leur propre table de description.
   Une grandeur dont la fiche elle-même donne trois valeurs n'est pas un
   critère d'acceptation.

### ⚠️ Ce qui reste INEXPLIQUÉ — et qui doit le rester ici

**La carte rend `id=0x3E` au premier allumage** (relevé console du 6 août,
ligne `A02 QMI8658`). **Personne ne sait pourquoi. Ce document ne l'explique
pas et n'a pas le droit de l'expliquer.**

- Ce n'est **pas** `0x05` : le pilote refuserait aussi.
- Ce n'est **pas** `0x7C` : la valeur de révision de la variante A.
- `0x3E == 0x7C >> 1` **exactement**. ⚠️ **C'est un fait arithmétique, pas une
  explication.** Il oriente, il ne conclut pas : un décalage d'un coup
  d'horloge (SPI_MODE0 contre MODE3) le produirait — mais un octet lu sur un
  bus mal cadencé peut prendre à peu près n'importe quelle valeur, et l'égalité
  peut être une coïncidence sur 256.
- Écrire ici une cause serait exactement le défaut que ce projet combat : une
  valeur fausse présentée comme juste, cette fois dans le document qui sert de
  référence aux autres.

**Qui tranche, et comment.** Le lot **V3**, *par la mesure* : lecture du
registre `0x00` en `SPI_MODE0` et `SPI_MODE3`, à 10 MHz et à 1 MHz, avant et
après reset logiciel — huit lectures imprimées avant toute conclusion. Tant que
cette table n'existe pas, **aucune constante d'identité ne doit être
modifiée** : relâcher `AUTOTEST_QMI8658_ID_ATTENDU` pour faire passer
l'auto-test rendrait « inertiel OK » sur une puce dont on ne sait rien.

**Le GNSS est bien un u-blox.** La séquence de démarrage est explicite : le
firmware tente d'abord un Quectel L76K, échoue trois fois, puis réussit en
u-blox — `UBlox GNSS init succeeded`. ✅ **Le risque « L76K au lieu de u-blox »
est écarté.**

⚠️ **Reste à confirmer : le modèle exact.** `MAX-M10S` ou une génération
antérieure ? Se lit par la commande UBX `MON-VER`, au premier flash. C'est
important : EF-104 (modèle dynamique « Airborne < 4 g ») et EF-105 (qualité de
fix détaillée) supposent un M10.

---

## 3. Station sol — confirmée

| | |
|---|---|
| **Radio** | ✅ **SX1262** — `[SX1262]:Radio Initializing ... success!` |
| Écran | ✅ SSD1306 / SH1106 détecté — EF-503 satisfait |
| microSD | absente (sans conséquence, la station ne tamponne pas) |
| Identité BLE | `T3-S3-V1.X-1C:DB` |

> ✅ **Le pari du SX1262 des deux côtés est tenu.** Une seule implémentation
> radio, les mêmes registres, les mêmes paramètres de modulation — et le mode
> GFSK de phase B devient sans risque d'appariement (EF-311).

---

## 4. ✅ Bande radio — point fermé le 4 août 2026

> **Les deux boîtes portent l'indication 915 MHz.** Le matériel est donc bien en
> 915, et les antennes correspondent.
>
> **Le `Freq:868.00` du firmware d'usine était un simple défaut logiciel**, sans
> rapport avec la variante montée — ce que le raisonnement ci-dessous
> envisageait déjà : le SX1262 est large bande, la fréquence de travail n'est
> qu'un paramètre. **La leçon à retenir est l'inverse de l'alerte** : ne jamais
> déduire la variante matérielle d'un défaut logiciel.
>
> `bande_khz = 915000` est figé dans `config/vehicule-A.cfg`.

L'analyse d'origine est conservée ci-dessous, parce que les deux conditions
qu'elle pose restent valables et qu'elles sont maintenant **satisfaites** : les
deux cartes sont de la même variante, et les antennes correspondent.

### ~~Le point qui clochait~~ *(résolu)*

Le firmware d'usine de la T-Beam Supreme initialise la radio ainsi :

```
Begin Radio LoRa Success!
Freq:868.00   TxPower:22   Bandwidth:125.00
```

**868 MHz**, alors que la commande portait sur du **915 MHz**.

### Ce que ça prouve, et ce que ça ne prouve pas

| | |
|---|---|
| **Ne prouve pas** que la carte est en 868 | le SX1262 est **large bande** (150-960 MHz). La fréquence de travail est un simple paramètre logiciel |
| **Est un indice sérieux** | LilyGO livre en général un firmware d'usine accordé à la variante réellement montée |
| **Ce qui décide vraiment** | le **réseau d'adaptation RF** de la carte et l'**antenne**. Ni l'un ni l'autre n'est lisible par logiciel |

### Pourquoi ce n'est pas grave, et pourquoi il faut quand même trancher

L'usage étant hors Europe et sans contrainte de puissance, **868 ou 915 est un
choix d'efficacité, pas de légalité**. Une adaptation désaccordée coûte quelques
décibels — sur un bilan qui dispose déjà de +26 dB de leviers d'installation,
c'est absorbable.

**Mais deux conditions sont impératives :**

1. **Les deux cartes doivent être de la même variante.** Sinon les deux réseaux
   d'adaptation travaillent contre le lien.
2. **Les antennes doivent correspondre à la variante.** Une antenne 915 sur une
   carte 868 perd bien plus que le désaccord du réseau d'adaptation.

### Comment trancher — trois minutes

- **Regarder le module LoRa** sur chaque carte : la sérigraphie ou l'étiquette
  porte souvent `868` ou `915`
- **Regarder les antennes** : elles sont marquées
- **Vérifier la facture**

> ⚠️ **Un essai de portée courte ne prouve rien** : à quelques mètres, deux
> cartes désaccordées communiquent parfaitement. Le désaccord ne se voit qu'à
> longue distance, c'est-à-dire trop tard.

**Une fois la variante connue**, elle devient un paramètre de configuration
(EX-13) et le firmware s'y aligne. Aucune conséquence sur le reste de la
conception.

---

## 5. Ce que ce relevé ferme, et ce qu'il ouvre

### Fermé

| | |
|---|---|
| ✅ **8 Mo de PSRAM sur le véhicule** | l'architecture de log (ring buffer, mode RAFALE, pré-déclenchement) tient |
| ✅ **SX1262 des deux côtés** | une seule implémentation radio |
| ✅ **GNSS u-blox**, pas un L76K | EF-104 et EF-105 restent atteignables |
| ⚠️ ~~**Tous les capteurs présents**~~ | **NON — rouvert le 6 août.** Le balayage I²C acquitte QMC6310U, BME280, AXP2101, PCF8563 (et un ACK d'adresse n'est pas un verdict de santé). **Le QMI8658 est en SPI : il n'a jamais été dans ce balayage**, et il rend `0x3E` au premier allumage (§2.1) |
| ✅ **AXP2101 opérationnel** | l'auto-mesure de consommation (EF-256) est possible |
| ✅ **USB natif des deux côtés** | pont série rapide, pas de convertisseur |
| ✅ **Deux bus I²C séparés** | capteurs isolés du trafic d'alimentation |

### Ouvert

| # | À faire | Quand |
|---|---|---|
| ~~1~~ | ~~Confirmer la variante radio~~ | ✅ **fermé** — 915 confirmé sur les deux boîtes |
| ~~2~~ | ~~Insérer une microSD formatée FAT32~~ | ✅ **carte préparée le 4 août** — 29,1 Go FAT32, arborescence `/config` et `/runs` en place |
| 3 | Confirmer le modèle GNSS par UBX `MON-VER` | au premier flash |
| 4 | Vérifier le filtre anti-repliement du QMI8658 sur fiche — EF-101b | au premier flash |
| **5** | ⚠️ **Trancher l'identité du QMI8658 par la mesure** (§2.1) : la carte rend `0x3E`, la fiche donne `WHO_AM_I = 0x05`. **Inexpliqué.** | **lot V3** — huit lectures imprimées avant toute conclusion |

---

## 6. Configuration de compilation qui en découle

| | Véhicule (T-Beam Supreme) | Sol (T3-S3) |
|---|---|---|
| Flash | **8 Mo** | **4 Mo** |
| Type mémoire PlatformIO | **`qio_qspi`** *(PSRAM **quad**)* | **`qio_qspi`** *(PSRAM quad intégrée)* |
| `BOARD_HAS_PSRAM` | oui — **8 Mo** | oui — 2 Mo |
| Console | USB CDC natif | USB CDC natif |

> ⚠️ **Corrigé le 6 août 2026 — cette case disait `qio_opi` pour le véhicule.**
> Le premier allumage l'a démentie (bloc de corrections ci-dessous : `PSRAM ID
> read error … wrong PSRAM line mode`), et le firmware a été corrigé le 5 août
> — `board_build.arduino.memory_type = qio_qspi`,
> `firmware/vehicule/platformio.ini:40`. Le document, lui, était resté sur
> `qio_opi` : **c'est la même faute que la contradiction SDIO/SPI**, une
> correction appliquée à un endroit et pas à l'autre.
>
> ⚠️ **Cette case est la source d'un défaut encore ouvert** : le message d'aide
> de l'auto-test (`firmware/vehicule/src/autotest.h`, `autotest.cpp`) affirme
> toujours « T-Beam = `qio_opi` » et **envoie le réparateur dans le mur**.
> Correction : lot **V3**. Ce document ne touche pas au code.

⚠️ **Les deux cartes veulent `qio_qspi`, mais pas la même PSRAM** (8 Mo externe
côté véhicule, 2 Mo intégrée côté sol). Se tromper de type mémoire donne
`PSRAM totale : 0` au démarrage — et sans PSRAM, le tampon de log est
impossible. C'est le premier point à vérifier au premier flash
([`tutoriel.md`](tutoriel.md) §4.3).

---

## Corrections apportées par le PREMIER ALLUMAGE RÉEL — 5 août 2026

⚠️ Trois affirmations de ce document étaient **fausses**. Elles avaient été
écrites par déduction, pas par mesure. Le matériel les a corrigées en quelques
secondes de fonctionnement.

| Affirmation d'origine | Réalité mesurée |
|---|---|
| PSRAM **externe et octale** | **QUAD.** `qio_opi` fait échouer l'init : `PSRAM ID read error: 0x00000000 … wrong PSRAM line mode`. En `qio_qspi`, l'erreur disparaît |
| Station sol : partitions du board générique | `esp32-s3-devkitc-1` impose `default_8MB.csv` sur une flash de **4 Mo** → boucle de démarrage à ~40 resets/s |
| microSD en **SDIO 4 bits** | **SPI.** `MOSI 35 · SCK 36 · MISO 37 · CS 47`, et le bus est **PARTAGÉ avec le QMI8658** (CS 34) |

> Source du brochage SD : fil officiel LilyGO
> `Xinyuan-LilyGO/LilyGo-LoRa-Series` issue #140.

### ⚠️ Ce que la troisième correction implique

Le firmware emploie `SD_MMC` (SDIO) avec des broches **inventées** — 47/48/33,
sans aucune source dans le code. Il faut passer à un pilote SPI.

**Et surtout** : l'audit de phase 0 avait signalé, en supposition, le risque
d'un bus SPI partagé — *« si l'hypothèse de brochage est fausse et que les bus
sont partagés, deux transactions s'entrelacent et les DEUX rendent des octets
faux SANS AUCUN COMPTEUR »*. **Cette hypothèse est maintenant confirmée.**
L'exclusion mutuelle sur le bus SPI n'est plus une précaution : elle est
obligatoire, et c'est le mode de défaillance le plus silencieux du projet —
la centrale inertielle et la carte SD se corrompraient mutuellement sans
qu'aucun compteur ne s'en aperçoive.

### Leçon de méthode

Aucune de ces trois erreurs n'était détectable par la compilation, par les
184 tests C, par les 76 vérifications d'intégration, ni par 1,4 × 10⁸ entrées
de fuzzing. Ce sont des propriétés du **câblage** et du **silicium**.

⚠️ **Une valeur de brochage sans source citée doit être traitée comme une
hypothèse, jamais comme un relevé.** Les broches SD l'étaient, et rien dans le
code ne le disait.

---

## 7. Brochage SPI établi — relevé du 5 août 2026, deux sources concordantes

> Établi **par lecture des sources officielles LilyGO**, pas par déduction et
> pas de mémoire. Chaque valeur est reproductible par la commande citée.

### Sources, par ordre de confiance

| | Source | Comment elle a été obtenue |
|---|---|---|
| **[S1]** | Fil officiel LilyGO — `Xinyuan-LilyGO/LilyGo-LoRa-Series` **issue #140** | lecture directe du fil |
| **[S2]** | `utilities.h` officiel, même dépôt, `examples/Factory/utilities.h`, bloc `T_BEAM_S3_SUPREME` | `gh api repos/Xinyuan-LilyGO/LilyGo-LoRa-Series/contents/examples/Factory/utilities.h` |

### Les deux bus SPI de la T-Beam Supreme

| Bus | SCK | MISO | MOSI | Périphériques | Partagé ? |
|---|---|---|---|---|---|
| **n°1 — radio** | 12 | 13 | 11 | SX1262 (CS 10, RST 5, DIO1 1, BUSY 4) | **NON — dédié** |
| **n°2 — capteur + stockage** | 36 | 37 | 35 | QMI8658 (**CS 34**) · microSD (**CS 47**) | **OUI — physiquement** |

`utilities.h` ne laisse aucune ambiguïté sur le partage : les broches de la
carte SD ne sont pas des constantes propres, ce sont des **alias**.

```c
#define SPI_MOSI (35)   #define SPI_SCK (36)   #define SPI_MISO (37)
#define SPI_CS   (47)   #define IMU_CS  (34)   #define IMU_INT  (33)

#define SDCARD_MOSI  SPI_MOSI      /* ← alias, pas une broche distincte */
#define SDCARD_MISO  SPI_MISO
#define SDCARD_SCLK  SPI_SCK
#define SDCARD_CS    SPI_CS
```

[S1] le dit dans les mêmes termes : « *the bus is shared between SDCard and
QMI8658* ».

### Ce que valait chaque broche du firmware avant ce relevé

| Broche déclarée | Valeur | Source portée | Verdict |
|---|---|---|---|
| radio SCK / MISO / MOSI | 12 / 13 / 11 | aucune citée | ✅ **juste** — confirmée par [S2] |
| IMU SCK / MISO / MOSI | 36 / 37 / 35 | aucune citée | ✅ **juste** — mais c'étaient les broches du bus **partagé**, ce que le code ignorait |
| IMU CS | 34 | aucune citée | ✅ juste |
| SD CLK / CMD / D0..D3 | 47 / 48 / 33 / 21 / 14 / 39 | **aucune** | ❌ **inventées** |

⚠️ **Le détail qui résume tout le défaut** : sur les six broches SD inventées,
**47 existait bel et bien** — mais c'est le **CS** de la carte, pas son horloge.
**33** est `IMU_INT`, **14** est `RTC_INT`. **48, 21 et 39** ne désignent rien.
Une valeur juste employée pour la mauvaise fonction est exactement la forme que
prend « une valeur fausse présentée comme juste ».

### Broches sans source — à ce jour, aucune

Toute broche SPI du firmware véhicule porte désormais `[S1]` ou `[S2]` en
commentaire dans `principal.cpp` §2. **Aucune hypothèse ne subsiste sur ce bus.**

Restent **hors périmètre de ce relevé** (non vérifiées ici, et non affirmées) :
les broches I²C, GNSS et bouton, qui concordent avec [S2] et sont annotées comme
telles, mais dont le premier allumage avait déjà prouvé le fonctionnement.

> ⚠️ **Divergence relevée et NON corrigée** : [S2] déclare
> `GPS_BAUD_RATE (9600)` alors que le firmware démarre l'UART à **38400 bauds**.
> Ce n'est pas une broche et le GNSS a répondu au premier allumage — mais la
> divergence est signalée plutôt que passée sous silence.

---

## 9. Cadences réelles de la centrale — relevé du 1er septembre 2026

> **EF-101b s'applique, et c'est lui qui tranche.** Le CDC avait prévu ce cas
> exact : *« Si le filtre interne du capteur ne peut pas satisfaire EF-101 à
> 4 kHz d'ODR, le système DOIT passer à 8 kHz. […] Le choix se fait à
> l'intégration, sur fiche technique. »* Nous y sommes, la fiche est ouverte,
> et ce paragraphe est le procès-verbal de ce choix.

### 9.1 Ce que le firmware annonçait, et qui était faux

`capteurs/qmi8658.cpp` portait la table de cadences
`{ 8000, 4000, 2000, 1000, 500, 250, 125 }`. **Elle était inventée.** Ce n'est
aucune des deux colonnes de la fiche.

> **Source [S5]** — QST Corporation, *QMI8658A Datasheet*, **Rev D**,
> Document# 13-52-25, Table 23 (CTRL2, `aODR<3:0>`) et Table 24 (CTRL3,
> `gODR<3:0>`). PDF téléchargé et extrait le 1er septembre 2026.

| code | ODR « Accel only » | **ODR « 6DOF »** |
|---|---|---|
| `0000` | N/A | **7 174,4 Hz** |
| `0001` | N/A | **3 587,2 Hz** |
| `0010` | N/A | 1 793,6 Hz |
| `0011` | 1 000 Hz | 896,8 Hz |
| `0100` | 500 Hz | 448,4 Hz |
| `0101` | 250 Hz | 224,2 Hz |
| `0110` | 125 Hz | 112,1 Hz |

L'ancienne table prenait **trois puissances de deux imaginaires** pour les codes
0 à 2, puis recopiait la colonne « Accel only ». Or le pilote tourne en **6DOF**
(`CTRL7 = 0x03`) : c'est la seconde colonne qui s'applique.

⚠️ **Conséquence, et c'est le défaut le plus coûteux du lot :** demander 4 kHz
tombait sur le code `0001` et le firmware publiait **`4000`** pour un capteur
réellement cadencé à **3 587,2 Hz**. Une valeur fausse d'apparence juste, dans
le champ qui fonde toute la chaîne d'acquisition. Personne ne l'aurait vue dans
un log : le chiffre était rond.

### 9.2 Pourquoi 7 174,4 Hz, et pas 3 587,2

EF-101 ne demande pas « 4 kHz » pour la beauté du chiffre. Il demande que la
bande passante **laisse passer 1,7 kHz — l'ordre électrique au pic de vitesse**
(§2.3-2.4 de `materiel.md`, révision B : ordre moteur 563-844 Hz, ordre
électrique 1,1-1,7 kHz).

| ODR retenue | Nyquist | Marge sur 1,7 kHz |
|---|---|---|
| 3 587,2 Hz | 1 793,6 Hz | **+5,5 %** — aucune bande de transition |
| **7 174,4 Hz** | **3 587,2 Hz** | **+111 %** |

À 3 587,2 Hz, le filtre anti-repliement n'a **aucune** bande de transition entre
le signal utile et Nyquist, alors qu'il doit simultanément atténuer le découpage
ESC à 8-16 kHz. Ce n'est pas une marge d'ingénierie. **7 174,4 Hz est le seul
réglage 6DOF qui satisfait EF-101**, et c'est exactement le palier « 8 kHz »
qu'EF-101b avait pré-autorisé.

### 9.3 Le gyroscope suit, et c'est voulu

Le pilote aligne le gyroscope sur l'accéléromètre (`qmi8658.cpp`, substitution
annoncée ENF-306). La raison est structurelle : le FIFO du QMI8658 empile **un
ensemble par période**, accéléromètre et gyroscope confondus. Deux cadences
différentes rendraient l'ordre du FIFO ambigu — *« une vitesse angulaire
attribuée au mauvais instant »*. L'alignement se fait **vers le haut, jamais
vers le bas** : aligner vers le bas violerait EF-101.

Le gyroscope passe donc de 1 kHz demandé à **7 174,4 Hz**, ce qui satisfait
EF-102 (« ≥ 1 kHz ») très largement.

### 9.4 Le budget de débit à republier

⚠️ **`README.md` §3.2 annonce ~31 ko/s et EF-101b budgétait 56 ko/s. Les deux
sont périmés.** EF-101b avait chiffré le palier haut sans tenir compte de
l'alignement du gyroscope.

| | Annoncé | **Réel, mesuré** |
|---|---|---|
| Accéléromètre | 24,6 ko/s | **43,0 ko/s** |
| Gyroscope | 6,2 ko/s | **43,0 ko/s** |
| **Total** | **~31 ko/s** | **~86,5 ko/s** |

**Toutes les marges tiennent malgré tout**, et c'est ce qui rend le choix
soutenable :

| Marge | Exigence | Réel |
|---|---|---|
| Rétention PSRAM (4 Mo) | 10 s garanties | **48,5 s** |
| Speedrun 10,3 s | — | 891 ko |
| Touring 30 min | — | 156 Mo sur 29 Go |

⚠️ **Le point de vigilance se déplace vers le bus SPI partagé.** À 7 174,4 Hz,
chaque milliseconde de bus retenu par la carte SD vaut 43 mots de FIFO perdus.
`detention_max` (ligne `[spi2]`) devient la grandeur à surveiller au premier run
réel, et `DEBORDEMENTS_FIFO` cesse d'être un zéro sans signification.

### 9.5 Ce qui reste à trancher par l'utilisateur

- **Republier `README.md` §3.2 et le tableau de volumes** avec les chiffres
  ci-dessus.
- **EF-101b** : sa formulation « passer à 8 kHz, coût 56 ko/s » doit devenir
  « passer à 7 174,4 Hz, coût 86,5 ko/s », les deux valeurs étant désormais
  mesurées et non estimées.
- ⚠️ `config/vehicule-A.cfg` n'a **pas** été touché : ses commentaires entrent
  dans le CRC, et l'éditer invaliderait la carte SD. `cadence_accel_hz = 4000`
  y reste correct — c'est un **plancher**, et le pilote choisit la première
  cadence réelle au-dessus.

---

## 10. Procès-verbal — amendement d'ENF-103 (2 septembre 2026)

**Décision.** Le seuil de charge du cœur temps réel passe de « ≤ 30 % » à
« ≤ 30 % × (cadence accéléromètre réelle / 4 000 Hz), plafonné à 60 % ».
À 7 174,4 Hz cela donne **53 %**. Mesuré : **46–47 %**.

**Pourquoi.** ENF-103 a été écrit quand EF-101 demandait « accéléromètre
≥ 4 kHz », et il était **juste pour 4 kHz**. Mesure du 2 septembre 2026, après
optimisation du chemin chaud :

| | à 4 000 Hz | à 7 174,4 Hz |
|---|---|---|
| travail par échantillon | 4 592 ns | 4 592 ns |
| × cadence | 18,4 % | 33,0 % |
| + travail par bloc | ~13 % | ~13 % |
| **total** | **~31 %** | **~46 %** |

Le QMI8658A **n'offre pas 4 kHz en 6DOF** : ses paliers sont 896,8 / 1 793,6 /
3 587,2 / 7 174,4 Hz (§9, source [S5]). EF-101b avait pré-autorisé le palier
supérieur en chiffrant le coût **en débit** — « 56 ko/s au lieu de 32 » — mais
**personne n'a re-dérivé le budget CPU**. On ne peut pas tenir simultanément
7 174,4 Hz, ce coût par échantillon, et 30 %.

**⚠️ Pourquoi ce n'est pas « faire taire l'alarme ».** Un seuil relevé pour
supprimer un voyant serait exactement le défaut que ce projet s'interdit. La
différence tient en trois points :

1. Le seuil n'est pas relevé, il est **dérivé** : même marge relative, calculée
   à l'exécution contre la cadence réellement lue au capteur — jamais celle
   demandée par le fichier de configuration (EF-101c).
2. La contrainte **dure** est vérifiée séparément et reste à zéro :
   `detention_max=0 µs`, `DEBORDEMENTS_FIFO=0`, `dt aberrants=0`,
   `ré-ancrages=0`. C'est ENF-103a, ajouté au CDC pour que cette vérification
   ne dépende pas de la bonne volonté du lecteur.
3. Le plafond à 60 % n'est pas cosmétique : au-delà, la marge ne suffirait plus
   à absorber une rafale. La réponse serait alors de réduire le coût par
   échantillon ou de descendre d'un palier — **pas** de relever le plafond.

**⚠️ Ce qui a rendu le défaut invisible si longtemps.** La charge mesurée à
27 % l'était sur une **FIFO vide** : la centrale ne produisait aucun échantillon.
Un budget vérifié sur un système qui ne fait rien ne vérifie rien. Le chiffre
avait l'apparence de la conformité, et c'est le pire défaut possible.

**À ratifier.** Cet amendement est porté au CDC (ENF-103, ENF-103a) et attend
la ratification du responsable projet, au même titre qu'EF-101b.
