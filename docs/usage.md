# Usage — la séquence terrain

> Périmètre **phase A, board only**. Ce document décrit ce que le système doit
> rendre possible sur la piste ; il justifie la machine à états du
> [`README.md`](README.md) §3 et les alertes de [`features.md`](features.md) lot 7.
>
> **En phase A, le retour au pilote passe par le PC, pas par la radio FlySky.**
> C'est cohérent avec l'usage RC : le pilote est à 2 m du portable. Le canal le
> plus efficace est le **son**, le second l'affichage en gros caractères.
> Le retour sur l'écran de la FlySky arrive en phase B avec l'iBUS.

---

## 1. La machine à états

```
        ┌──────┐  auto-test OK   ┌────────┐
        │ BOOT ├────────────────►│ STAND  │◄──────────────────┐
        └──────┘                 └───┬────┘                   │
                                     │ armement explicite     │
                                     ▼                        │
                                 ┌────────┐                   │
                                 │  ARMÉ  │                   │
                                 └───┬────┘                   │
             seuil accel + vitesse   │                        │
                                     ▼                        │
                                 ┌────────┐              ┌────┴──────────┐
                                 │  RUN   ├─────────────►│ REFROIDISSE-  │
                                 └────────┘  vitesse ≈ 0 │ MENT          │
                                                          └───────────────┘
```

| État | WiFi / BT | Radio | Log | Ce qui compte |
|---|---|---|---|---|
| **BOOT** | off | off | non | auto-test, fix GPS, montage SD |
| **STAND** | **AP autorisé** *(❌ non implémenté)* | LoRa lent | non | config, calibration ; vidange par microSD ou USB |
| **ARMÉ** | **coupés** | mode run | ring buffer tournant | **pré-déclenchement actif** |
| **RUN** | coupés | mode run | RAFALE ou CONTINU | aucune allocation, aucun blocage |
| **REFROIDISSEMENT** | coupés | mode run | réduit | 🔵 utile en phase B seulement (thermique) |

> La transition **STAND → ARMÉ est explicite** — bouton sur la carte ou commande
> depuis la station sol. Jamais automatique : c'est elle qui coupe le WiFi et
> engage le mode temps réel.

---

## 2. Les deux profils de véhicule, un seul firmware

| | **A — Speedrun 1/7** | **B — Touring** |
|---|---|---|
| Nature | rafale de 10,3 s | session de plusieurs minutes |
| Mode de log | **RAFALE** — tout en PSRAM | **CONTINU** — SD par blocs |
| Détection de run | seuil accel au départ, arrêt en fin | détection de **tours** par ligne GPS |
| Fonction phare | vitesse de pointe, profil d'accélération | **delta-time live** vs meilleur tour |
| Analyse | temps sur 100 / 400 / 1000 m, g-g longitudinal | g-g complet, trajectoires, secteurs, angle de dérive |
| Alertes dominantes | impact, tonneau, écrêtage, perte de lien | dérive excessive, sortie de zone, delta-time |

Le profil se choisit dans le fichier de configuration (`features.md` 0.9).
C'est la seule chose qui change entre les deux voitures.

---

## 3. Séquence d'une session

### 3.1 Au stand, avant le premier run

| Étape | Qui | Vérifie |
|---|---|---|
| Alimenter (USB ou BEC) | opérateur | OLED s'allume |
| Auto-test bloquant | firmware | I²C (QMI8658, BME280), SD montée, radio répond |
| Attendre le fix GPS | firmware | ≥ 6 satellites, fix 3D, **modèle dynamique confirmé** |
| Calibration IMU au repos | opérateur + firmware | voiture immobile 10 s → offsets gyro dans l'en-tête du run |
| Vérifier la config | opérateur | profil véhicule, seuils, zone, mode radio — OLED ou WiFi |
| Vérifier le lien | opérateur | RSSI affiché des deux côtés, dashboard PC vivant |
| Relever la **ligne de départ / d'arrivée** (touring) | opérateur | une position GPS + un cap, saisis sur le PC |

⚠️ **Un défaut silencieux au stand coûte un run entier.** L'auto-test est
bloquant et son résultat est lisible sur l'OLED — pas dans un log à relire après.

### 3.2 Mise en ligne et démarrage sensorless

Les MAX5 sont sensorless : la voiture doit rouler avant que les ESC accrochent.
**Le firmware est spectateur** — banc à rouleaux (`docs/demarreur.md`) ou
démarreur hybride (`docs/demarreur-hybride.md`).

Ce que la phase A apporte déjà à cette question :

| Apport | Comment |
|---|---|
| **Mesurer la vitesse d'accrochage des ESC** | pousser la voiture gaz appliqués, en log. L'accrochage se voit comme un **saut d'accélération longitudinale** sur l'IMU, horodaté, et la vitesse Doppler au même instant donne le seuil. |
| Répondre à « les deux ESC accrochent-ils ensemble ? » | un seul saut d'accel, ou deux séparés |
| Comparer banc / poussée à la main / démarreur | même mesure, trois protocoles |

> C'est la question bloquante de `docs/demarreur.md` §4 — et elle se répond
> **board only, sans un euro de matériel supplémentaire.** C'est peut-être le
> premier usage réel du système, avant même le premier vrai run.
>
> La mesure du **RPM** d'accrochage, elle, demande l'iBUS (phase B). La vitesse
> suffit à décider si un banc est nécessaire.

### 3.3 Armement

Bouton sur la carte, ou commande depuis la station sol.
→ WiFi et BT coupés, ring buffer tournant, radio en mode run.
→ OLED **ARMÉ**, dashboard PC en vert.

### 3.4 Pendant le run

Le firmware ne demande rien à personne. Il enregistre, transmet, et signale.

Le PC :

- affiche la vitesse, la trace, le **delta-time** (touring)
- surveille les règles d'alerte et **sonne** si l'une se déclenche
- garde le flux reçu, même si le véhicule se tait ensuite

Personne ne lit un graphique pendant 10,3 s. Le dashboard sert **avant** (tout
est vert ?) et **pendant** (rien n'a cassé ?). L'analyse vient après.

### 3.5 Après

| Étape | Résultat |
|---|---|
| Détection de fin de run | fermeture du buffer, passage en REFROIDISSEMENT |
| Retour au stand → **STAND** | ❌ **pas de WiFi AP — voir ci-dessous** |
| Vidange du log | ⚠️ **retirer la carte microSD**, ou console USB CDC |
| Fusion avec le flux sol | `fusion.parquet` |
| **Rapport de run généré** | où est le temps, ce qui s'est passé, ce qu'il faut changer |
| Réglages, réarmement | run suivant |

> ❌ **La vidange par WiFi n'existe pas dans cette version.** Ce tableau
> annonçait « 175 ko en moins d'une seconde » ; il n'y a **aucune ligne de code**
> de WiFi dans le firmware véhicule — ni point d'accès, ni serveur HTTP
> (`phase-0.md` §3.2 **D13**, `baseline.md` §2.8 S18). Sur la piste, prévoir
> **un lecteur de carte microSD**, ou récupérer par la console USB CDC.
> Ne pas partir en session en comptant dessus.

🔵 En phase B, l'état REFROIDISSEMENT prend son sens : continuer à logger les
températures 120 s, parce que **le pic thermique arrive 30 à 120 s après la
ligne** (`architecture.md` §6.5). C'est là que se trouve la donnée de
l'équilibrage des deux ESC.

---

## 4. Les autres usages du matériel

| Usage | Ce qu'on fait | Ce que ça apporte |
|---|---|---|
| **Banc d'établi** | carte sur USB, console CDC | développement et tests sans voiture |
| **Développement sans matériel** | `sim/fake_vehicule.py` sur port série | toute la chaîne PC se teste immédiatement |
| **Mesure de la vitesse d'accrochage** | §3.2 | débloque la décision démarreur |
| **Relevé de circuit** | un tour lent en log continu | trace de référence, ligne de départ, secteurs |
| **Roulage libre** | log continu sans détection de run | cartographie, sessions longues |
| **Rejeu** | `sim/replay.py` sur un ancien log | tester une nouvelle règle d'alerte sur des données réelles |

---

## 5. Modes de défaillance

| Défaillance | Effet sur la voiture | Comportement attendu |
|---|---|---|
| **La carte plante en plein run** | **aucun** — le pilote garde tout | c'est le principe du niveau 1, rien à prévoir |
| SD absente ou pleine | pas de log | **détecté au stand, refus d'armer** |
| Perte du fix GPS | pas de vitesse sol, pas de tours, pas de delta-time | continuer à logger l'IMU ; **marquer les données comme dégradées** ; CAUTION |
| Perte du lien radio | pas de dashboard live | le log est la source de vérité, aucun impact. Le sol lève l'alerte après N ms de silence. |
| PSRAM saturée (session longue en mode RAFALE) | perte des données les plus anciennes | **refuser d'armer en RAFALE si le profil est touring** ; alerte à 80 % de remplissage |
| IMU écrêtée (±16 g atteint) | données saturées | ADVISORY, marquage du log — l'ADXL375 lève la limite en phase B |
| Sous-tension carte | arrêt imminent | CAUTION dès le seuil, vidange d'urgence du buffer vers la SD |

> **Aucune de ces défaillances ne touche le chemin des gaz ni de la direction.**
> C'est ce qui permet d'itérer vite sur le logiciel sans jamais risquer la
> voiture — et c'est la raison d'être du niveau 1.
