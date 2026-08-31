# Fonctions souhaitées

> **Phase A = baseline « board only »** — uniquement les capteurs de la T-Beam.
> **Phase B** — ajout de l'ADXL375 Qwiic et des bus iBUS FlySky.
> **Phase C** — **aéro active** : le seul actionnement retenu, et jamais sur les
> gaz ni la direction.
>
> Statuts : **✅** faisable en phase A · **🔵** phase B · **⚪** phase C
> · **⚠️** faisable mais une inconnue à lever · **⛔** hors périmètre
>
> Perception d'obstacles, RTK, conduite autonome et Tier 0 sont **archivés** —
> voir le lot 10 et [`CDC.md`](CDC.md) §1.3b.

Le partage est constant d'un bout à l'autre :
**la carte acquiert et horodate, le PC calcule et décide.**

---

## FIRMWARE VÉHICULE

### Lot 0 — Socle

| # | Fonction | | Note |
|---|---|---|---|
| 0.1 | Ordonnancement 2 cœurs, file lock-free, watchdog matériel | ✅ | |
| 0.2 | **Base de temps unifiée** : compteur µs monotone recalé sur la **PPS du GPS** | ✅ | la seule façon de fusionner proprement log SD et flux live |
| 0.3 | Configuration sur carte SD (fichier texte) | ✅ | **jamais de seuil en dur** — se régler au stand sans reflasher |
| 0.4 | Console USB CDC : état, dump, commandes | ✅ | ne consomme aucun UART |
| 0.5 | OLED : état, fix GPS, capteurs, code d'erreur, décompte | ✅ | lisible au stand, avec des gants |
| 0.6 | Machine à états `BOOT → STAND → ARMÉ → RUN → REFROIDISSEMENT` | ✅ | pilote les modes radio / WiFi / log |
| 0.7 | Auto-test au boot, **bloquant** | ✅ | un défaut silencieux au stand = un run perdu |
| 0.8 | Gestion AXP2101 : tension d'alimentation, alerte sous-tension | ✅ | |
| 0.9 | Profil de véhicule en config : **A speedrun / B touring** | ✅ | un firmware, deux voitures |

### Lot 1 — Acquisition (phase A : la carte seule)

| # | Source | Cadence | | Note |
|---|---|---|---|---|
| 1.1 | **QMI8658** accel 3 axes ±16 g | **4 kHz** | ✅ | ⚠️ 4 kHz pour capter l'ordre moteur **et** la commutation — `materiel.md` §2.4 |
| 1.1b | **QMI8658** gyro 3 axes | 1 kHz | ✅ | la dynamique n'a pas besoin de plus |
| 1.2 | **MAX-M10S** position, **vitesse Doppler**, cap route | 10 Hz | ⚠️ | **modèle dynamique « Airborne < 4 g » obligatoire** — sinon le filtre interne écrête et la vitesse est fausse (`architecture.md` §5). Configuration UBX au boot, à vérifier en relecture. |
| 1.3 | **BME280** pression, T ambiante, humidité | 10 Hz | ✅ | densité de l'air, altitude |
| 1.4 | PCF8563 horodatage réel | — | ✅ | nommage des runs |
| 1.5 | Détection d'**écrêtage** du QMI8658 (±16 g atteint) | 4 kHz | ✅ | **à logger** : sans ça l'analyse post-run ment |
| **1.5b** | **QMC6310 — champ magnétique 3 axes**, pleine échelle ±30 G | 200 Hz | ✅ | ⚠️ **pas une boussole : un capteur de courant et un moniteur de perturbation.** Renverse la conclusion de `BUILD.md` §6. Cf. `signaux.md` §5.7 |
| 1.6 | **ADXL375 ±200 g** (Qwiic) | 800-3200 Hz | 🔵 | lève l'écrêtage de 1.5 |
| 1.7 | **iBUS-Servo** — gaz, direction | 100 Hz | 🔵 | l'entrée pilote : la moitié de l'intérêt de la télémétrie |
| 1.8 | **iBUS-Sensor** — RPM ×2, T moteur ×2, T ESC ×2, U pack | 10-30 Hz | 🔵 | cadence imposée par le récepteur |

### Lot 2 — Enregistrement

| # | Fonction | | Note |
|---|---|---|---|
| 2.1 | Ring buffer PSRAM | ✅ | 8 Mo = 175 ko par run speedrun, ~8 min de touring |
| 2.2 | **Mode RAFALE** (speedrun) : tout en PSRAM, zéro écriture SD pendant le run | ✅ | |
| 2.3 | **Mode CONTINU** (touring) : écriture SD par blocs de 32 ko, cœur 0 | ✅ | c'est ce qui rend la baseline utilisable sur les deux véhicules |
| 2.4 | Format binaire à trames typées + CRC16 | ✅ | cf. `exploitation.md` §2 |
| 2.5 | **Détection automatique début / fin de run** | ✅ | accélération longitudinale + vitesse GPS |
| 2.6 | **Pré-déclenchement** : les N s avant le départ sont déjà en buffer | ✅ | gratuit, conséquence du ring buffer |
| 2.7 | En-tête de run complet | ✅ | un log sans son contexte est ininterprétable 3 mois plus tard — `exploitation.md` §3 |
| 2.8 | Vidange WiFi au stand (AP + HTTP) | ✅ | WiFi **strictement interdit hors mode STAND** |
| 2.9 | **Log de refroidissement** 120 s après la ligne | 🔵 | ⚠️ le pic thermique arrive 30-120 s après le run. Sans capteur de température moteur (phase B), sans objet en phase A. |

### Lot 3 — Liaison radio

| # | Fonction | | Note |
|---|---|---|---|
| 3.1 | **Interface radio abstraite** | ✅ | LoRa aujourd'hui, GFSK en phase B sans refonte |
| 3.2 | Mode **LoRa SF7/BW500** — baseline | ✅ | **47,6 %** d'occupation (calculé sur les paquets réellement émis, défaut D2), latence ≤ 50 ms |
| 3.3 | Mode **LoRa SF7/BW125** — repli longue portée | ✅ | balise de fin de run, retour au stand |
| 3.4 | Trame `CHAUD` : date du fix, position, vitesse, drapeaux | ✅ | 25 Hz · 16 o de charge — ce qui change vraiment toutes les 40 ms |
| 3.5 | Trame `FROID` : état système **et position** | ✅ | 5 Hz · 25 o — la position y est dans les **trois** modes : en BALISE c'est la seule trame émise (défaut D3) |
| 3.6 | Trame `EVT` **prioritaire, hors cadence** | ✅ | une alarme n'attend pas son tour |
| 3.7 | Voie montante sol → véhicule : armer, marquer, demander un dump | ✅ | **jamais dans une boucle de contrôle** |
| 3.8 | Mode **GFSK ~100 kbps** (SX1262) | 🔵 | quand le débit deviendra le facteur limitant |

### Lot 4 — Détections embarquées

> **Volontairement minimal.** Ne reste à bord que ce qui doit survivre à une
> coupure du lien radio. Tout le reste est sur le PC.

| # | Détection | | Méthode |
|---|---|---|---|
| 4.1 | Début / fin de run | ✅ | seuils accel + vitesse |
| 4.2 | **Choc / impact** | ✅ | pic accel > seuil → trame `EVT` immédiate + marquage du log |
| 4.3 | **Tonneau / spin** | ✅ | vitesse de lacet ou attitude hors gabarit |
| 4.4 | **Décollage** | ✅ | accélération verticale ≈ 0 g prolongée |
| 4.5 | Écrêtage capteur | ✅ | cf. 1.5 |
| 4.6 | Perte de fix GPS | ✅ | marque les données comme dégradées |
| 4.7 | Défauts système : SD pleine, sous-tension, capteur muet | ✅ | |
| 4.8 | **Désynchronisation ESC** : gaz > seuil ET RPM ≈ 0 | 🔵 | **fonction n° 1 du README racine.** Demande l'iBUS. |
| 4.9 | Divergence RPM₁ / RPM₂ | 🔵 | un moteur a décroché, l'autre pas — invisible au pilote, destructeur pour la transmission commune |

---

## FIRMWARE STATION SOL (TTGO LoRa32)

| # | Fonction | | Note |
|---|---|---|---|
| 5.1 | Réception, CRC, comptage des pertes, **RSSI / SNR par paquet** | ✅ | qualité du lien vs distance = donnée de sécurité |
| 5.2 | Pont USB CDC vers PC, trames encadrées (COBS) | ✅ | |
| 5.3 | OLED de secours : vitesse, état, alarme, RSSI | ✅ | permet un essai sans PC |
| 5.4 | Boutons : armer, marquer un instant, demander un dump | ✅ | |
| 5.5 | Détection de silence radio > N ms → alerte au PC | ✅ | le sol sait avant le PC que le véhicule s'est tu |

---

## PC — LE CERVEAU

### Lot 6 — Fusion et physique

Tout ici tourne **sur le PC portable**, en Python, rechargeable en 2 secondes.

| # | Fonction | | Méthode |
|---|---|---|---|
| 6.1 | Décodage du flux sol, horodatage de réception | ✅ | |
| 6.2 | Import du log véhicule (WiFi / SD) | ✅ | |
| 6.3 | **Fusion des deux flux** par horodatage véhicule | ✅ | le log est complet, le flux sol survit à tout |
| 6.4 | **EKF attitude** : gyro + accel, cap recalé sur la route GPS | ✅ | pas de magnétomètre |
| 6.5 | **EKF vitesse / position** : IMU 1 kHz + GPS 10 Hz | ✅ | vitesse haute cadence entre deux points GPS |
| 6.6 | Vitesse de pointe **Doppler ±0,05 m/s** | ✅ | précision RTK-like sur la vitesse, sans RTK |
| 6.7 | **Accélérations longitudinale et latérale**, vitesse de lacet | ✅ | |
| 6.8 | **Angle de dérive** `β = cap gyro − route GPS` | ✅ | **mesure directe du drift** — pas besoin de l'entrée volant. Fonction forte pour la touring. |
| 6.9 | **Diagramme g-g** (cercle d'adhérence) | ✅ | l'outil canonique d'analyse de pilotage |
| 6.10 | **Détection de tours** par ligne virtuelle GPS + temps au tour / secteurs | ✅ | |
| 6.11 | **Delta-time live** vs meilleur tour de référence | ✅ | projection de la position courante sur le tour de référence — **la fonction phare d'assistance** |
| 6.12 | Comparaison de trajectoires, écart latéral à la ligne de référence | ✅ | |
| 6.13 | Points de freinage / remise des gaz, vitesse minimale en virage | ✅ | |
| 6.14 | Runs d'accélération : 0-100 km/h, temps sur 100 / 400 / 1000 m | ✅ | usage speedrun direct |
| 6.15 | **FFT des vibrations** | ✅ | 1 kHz → spectre jusqu'à 500 Hz. Étendu à 1,6 kHz en phase B avec l'ADXL375. |
| 6.16 | Densité de l'air, profil d'altitude | ✅ | rend les runs comparables d'un jour à l'autre |
| 6.17 | Patinage (slip ratio) `v_roue` vs vitesse Doppler | 🔵 | demande le RPM iBUS + rapport final + Ø pneu |
| 6.18 | Corrélation gaz / vitesse / RPM / température | 🔵 | |
| **6.19** | **Niveau de perturbation EM** comme covariable de qualité | ✅ | champ ↔ C/N₀ GPS, ↔ pertes radio, ↔ erreurs de bus. **Répond enfin à « le GPS décroche à cause de l'électronique ou de la géométrie ? »** |
| **6.20** | **Courant pack estimé** | ⚠️ | magnétomètre calibré. **Pas de pince ampèremétrique** → étalonnage indirect par la physique (`baseline.md` §3.4) : gain linéaire donc **relatif bon, absolu approximatif** |
| 6.21 | Charge électrique du run, `∫I²dt` | ⚠️ | **dégradé de priorité** — l'équilibrage thermique est abandonné (voir lot 10). Reste utile pour surveiller qu'on ne cuit pas le combo entre deux runs. Logué, pas d'alerte. |
| **6.22** | **Courant par moteur** | ⚠️ | 3 axes pour 2 sources, moindres carrés. Justification révisée : plus l'équilibrage thermique, mais **savoir *quel* moteur a décroché** — 4ᵉ indice de 4.8 |

### Lot 7 — Dashboard et alertes

> **Philosophie d'alerte de type EICAS / ECAM** — c'est la référence que tu as
> citée, et elle se transpose directement.

| Niveau | Couleur | Son | Sens |
|---|---|---|---|
| **WARNING** | rouge | continu | action immédiate — arrêter, lever le pied |
| **CAUTION** | ambre | unique | attention, pas immédiat |
| **ADVISORY** | cyan | aucun | information, conseil |
| **STATUS** | blanc | aucun | état du système |

Chaque alerte porte **trois choses** : le message court, la cause mesurée, et
l'action suggérée. Une alerte sans action suggérée est du bruit.

| # | Fonction | | Note |
|---|---|---|---|
| 7.1 | Moteur de règles d'alerte, seuils en fichier de config | ✅ | modifiable sans toucher au code |
| 7.2 | **Inhibition par phase** | ✅ | pas d'alerte « choc » pendant le transport au stand. C'est exactement ce que fait un ECAM par phase de vol. |
| 7.3 | Master warning / master caution + liste déroulante | ✅ | un seul indicateur global, le détail en dessous |
| 7.4 | Acquittement des alertes | ✅ | |
| 7.5 | **Alertes sonores** | ✅ | en RC le pilote est à 2 m du PC : le son est le canal le plus efficace |
| 7.6 | Dashboard live, latence perçue < 100 ms | ✅ | cf. `exploitation.md` §7 |
| 7.7 | **Delta-time live** affiché en grand | ✅ | 6.11 |
| 7.8 | Trace de trajectoire en direct sur fond de circuit | ✅ | |
| 7.9 | Qualité du lien : RSSI, pertes, distance | ✅ | |
| 7.10 | Retour des alertes **sur l'écran de la FlySky** via capteur virtuel iBUS | 🔵 | le seuil se règle dans la radio, le firmware ne sort qu'un nombre |

**Alertes disponibles en phase A**, board only :

| Alerte | Niveau | Source |
|---|---|---|
| Perte du lien radio | CAUTION | silence sol > N ms |
| Impact détecté | WARNING | 4.2 |
| Tonneau / spin | WARNING | 4.3 |
| Perte du fix GPS | CAUTION | 4.6 |
| Écrêtage IMU — données saturées | ADVISORY | 4.5 |
| Sortie de zone (geofence) | CAUTION | position GPS |
| Survitesse vs consigne | CAUTION | vitesse Doppler |
| Dérive excessive (β élevé) | CAUTION | 6.8 |
| Sous-tension carte / SD pleine | CAUTION | 4.7 |
| Log non armé alors que la voiture roule | CAUTION | machine à états |

En phase B s'ajoutent les vraies alertes moteur : **désynchro ESC**, divergence
RPM, dérive thermique entre les deux ESC.

### Lot 8 — Analyse post-run et fonctions apprises

C'est ici que se trouve l'« AI » de AI_RC. Rien de tout ça ne tourne à bord.

| # | Fonction | | Méthode |
|---|---|---|---|
| 8.1 | **Rapport de run auto-généré** | ✅ | HTML, cf. `exploitation.md` §6 |
| 8.2 | Comparaison run à run, tour à tour | ✅ | |
| 8.3 | **Tour théorique optimal** = somme des meilleurs secteurs | ✅ | et l'écart au tour réel : où est le temps perdu |
| 8.4 | **Suggestions de pilotage** : freinage trop tôt / trop tard, apex manqué, gaz repris tard | ✅ | comparaison au tour de référence, secteur par secteur |
| 8.5 | **Enveloppe d'adhérence apprise** (g-g) et son évolution dans la session | ✅ | proxy de dégradation des pneus / de la température de piste |
| 8.6 | **Classification d'événements** : glisse, drift, saut, tête-à-queue | ✅ | sur signature IMU + β. Régression / arbre simple sur quelques dizaines d'exemples. |
| 8.7 | **Détection d'anomalie mécanique** par signature vibratoire | ⚠️ | FFT comparée à une référence saine. Demande plusieurs sessions de référence avant de dire quoi que ce soit. |
| 8.8 | Prédiction du temps au tour en cours | ✅ | extrapolation du delta-time |
| ~~8.9~~ | ~~Équilibrage thermique des 2 ESC~~ | ⛔ | **abandonné le 2026-08-02.** La température n'arrive qu'après le run et ce n'est pas de la compétition — la fonction ne sert à rien en pratique. ⚠️ **Contredit la « fonction n° 2 » du README racine, à mettre à jour.** |
| 8.10 | **Profil de lancement conseillé** | 🔵 | demande gaz + RPM + patinage |

> Toutes ces fonctions apprennent **sur le PC, entre les runs**, sur quelques
> dizaines d'échantillons. Le firmware n'applique jamais qu'un coefficient.
> C'est le même choix que la F1 : le calcul lourd est au stand, pas à bord.

---

## Lot 9 — Phase C : aéro active

> Confirmée comme cible à moyen / long terme. **Réservée dès la phase A** par les
> exigences EX-15 à EX-17 du [`CDC.md`](CDC.md) §4.1b — pas réalisée.

| # | Fonction | | Note |
|---|---|---|---|
| 9.1 | **Estimateur d'état causal**, portable bord ↔ PC | ⚪ | ⚠️ **la seule chose qui coûte quelque chose aujourd'hui** : écrire l'EKF en **C dans `commun/`** plutôt qu'en NumPy. Il tourne sur le PC en phase A et se porte à bord sans réécriture — et les logs de phase A le valident |
| 9.2 | Boucle de commande déterministe 200-500 Hz | ⚪ | lois de commande des surfaces dans `docs/architecture.md` §3 |
| 9.3 | **Repli mécanique** des surfaces | ⚪ | par ressort, avec coupure **matérielle** des sorties par le chien de garde. Aucune ligne de code ne doit s'exécuter pour que la voiture soit sûre |
| 9.4 | Sorties PWM | ⚪ | ⚠️ 2 GPIO libres pour 3 surfaces — cf. `CDC.md` §4.1c |

## Lot 10 — Archivé, ou en retrait

| # | | Statut |
|---|---|---|
| 10.1 | Radar, lidar, soustraction de fond | **archivé** — et ça libère le 4ᵉ UART |
| 10.2 | RTK, conduite autonome, moving baseline | **archivé** |
| 10.3 | Tier 0 — parachute | **archivé.** Indépendant par construction s'il revient |
| 10.4 | Banc à rouleaux de démarrage | **archivé**, remplacé par le démarreur hybride |
| 10.5 | Pilotage de l'ESC du démarreur | **en retrait.** Question ouverte et difficile — modes de défaillance analysés dans `CDC.md` §8.4. En attendant, le logiciel **mesure `f` sans rien commander** |
| ~~10.6~~ | ~~Modèle thermique I²t~~ | **sorti de l'archive** — le magnétomètre fournit le courant, cf. 6.20 à 6.22 |

---

## Ordre de travail

**Sans matériel, dès maintenant :**

1. `firmware/commun/` — **le protocole de trames.** Tout en dépend.
2. `sim/fake_vehicule.py` — un véhicule simulé qui émet des trames plausibles.
3. Lot 6 (fusion, EKF, physique) puis Lot 7 (dashboard, alertes) — alimentés par le simulateur.

**À la réception de la carte :**

4. Lot 0 — socle firmware.
5. Lot 1 — pilotes capteurs. ⚠️ **1.2 en premier** : le modèle dynamique GPS est le piège silencieux.
6. Lot 2 — log, les deux modes.
7. Lot 3 + Lot 5 — la liaison, des deux côtés.
8. Lot 4 — les détections embarquées.

**Après les premiers runs :**

9. Lot 8 — l'analyse et les fonctions apprises. Elles ont besoin de données réelles pour se calibrer, pas avant.
