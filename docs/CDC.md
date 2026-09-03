# CDC — Cahier des charges logiciel AI_RC

**Révision G — 2 août 2026 · état : 🔒 GELÉ le 4 août 2026**

> **Ce document fait foi.** Toute évolution passe par une nouvelle révision
> datée, inscrite au §9, et justifiée. Une exigence ne se modifie pas en
> silence : si le code ne peut pas la tenir, c'est l'exigence qui est révisée,
> explicitement — pas le code qui s'en écarte.

> Ce document fige *ce que le système doit faire*, pas comment. Le comment est
> dans [`stack.md`](stack.md), [`decoupage.md`](decoupage.md),
> [`signaux.md`](signaux.md), [`robustesse.md`](robustesse.md).
>
> **Aucune ligne de code ne s'écrit avant que ce document soit validé.**

---

## 0. Conventions

| | |
|---|---|
| **DOIT** | exigence contractuelle. Non tenue = le système ne répond pas au besoin |
| **DEVRAIT** | fortement souhaitable. Un écart se justifie et se journalise |
| **PEUT** | optionnel |

**Phase** : `A` baseline board only · `B` + ADXL375 et bus iBUS · `C` aéro active.

**Vérification** : `T` test exécutable · `A` analyse ou calcul · `I` inspection de code ou de configuration · `D` démonstration sur le système réel.

### 0.1 Conventions de projet

| | |
|---|---|
| **Langue** | **français partout** — identifiants, commentaires, documentation. ⚠️ Pas d'accent ni de cédille dans les identifiants (limite du C99) ; les commentaires acceptent l'UTF-8. Nommage détaillé dans [`stack.md`](stack.md) §8bis |
| **Contrôle de version** | **git**, dépôt initialisé le 2026-08-02. **EX-02 et EX-09 en dépendent** : sans identifiant de version reproductible, « le format évolue sans casser les anciens logs » et « toute analyse est rejouable » ne sont pas vérifiables |
| **Unités** | SI, en **entiers**, avec l'unité dans le nom de la variable quand il y a doute (`duree_us`, `distance_mm`, `angle_cdeg`) |
| **Références croisées** | toute exigence justifiée par un calcul renvoie au document qui le porte |

---

## 1. Objet et périmètre

### 1.1 Le système

Un ensemble de **quatre programmes** — firmware véhicule, firmware station sol,
chaîne d'ingestion PC, chaîne d'analyse et de restitution PC — formant un
**système de télémétrie, d'enregistrement et d'assistance au pilotage** pour deux
véhicules RC :

| | Véhicule A — speedrun | Véhicule B — touring |
|---|---|---|
| Vitesse cible | 350 km/h (97,2 m/s) | 100 – 150 km/h |
| Nature | rafale de ~10,3 s, **sur 1000 m maximum** | session de plusieurs minutes |
| Motorisation | **2 ×** (MAX5 HV Plus G2 + 1600 kV 12S Ø56) sur **un arbre commun**, rapport final 2 à 3 | à préciser |
| Radio de commande | FlySky **NB4+** · récepteur **INr4-GYB** (AFHDS3, 2,4 GHz, gyro intégré) | idem |

**Un seul jeu de logiciels sert les deux véhicules**, différenciés par un profil
de configuration.

### 1.2 La règle de sûreté — elle prime sur toute autre exigence

> **Le système lit, enregistre, calcule, transmet et alerte. Il n'actionne rien
> sur le chemin des gaz ni de la direction.**
>
> Si le système plante en plein run, le contrôle du pilote est **intégralement**
> préservé.

Toute exigence de ce document qui entrerait en conflit avec cette règle est nulle.

### 1.3 Périmètre par phase

| | **A — board only** *(objet de ce CDC)* | **B — capteurs externes** | **C — aéro active** |
|---|---|---|---|
| Échéance | maintenant | dès l'iBUS branché | moyen / long terme |
| Capteurs | **carte seule** : QMI8658, MAX-M10S, BME280, PCF8563, AXP2101 | + ADXL375 ±200 g · iBUS-Servo · iBUS-Sensor | inchangés |
| Grandeurs moteur | aucune mesure directe | RPM ×2, T moteur ×2, T ESC ×2, U pack | inchangées |
| Entrée pilote | aucune | gaz, direction | inchangée |
| Retour au pilote | **dashboard PC** (visuel + sonore) | + capteur virtuel sur l'écran NB4+ | inchangé |
| **Actionnement** | **aucun** | **aucun** | **surfaces aérodynamiques** — aileron, prise d'air, diffuseur |
| Boucle de commande | — | — | **200-500 Hz, embarquée, déterministe** |

Les exigences marquées `B` et `C` figurent ici **pour que l'architecture les
prévoie**, pas pour être réalisées maintenant.

### 1.3a Le principe « board only », dans sa forme stricte

> **La baseline n'utilise QUE le matériel embarqué sur la carte.**
>
> Ni capteur externe, ni instrument de mesure externe, **ni saisie manuelle d'une
> grandeur mesurée ailleurs**.

Ce troisième point a des dents. Il a directement écarté deux fonctions qui
semblaient acceptables :

| Écartée | Pourquoi |
|---|---|
| Étalonnage du courant contre une **pince ampèremétrique** | instrument externe |
| Bilan énergétique divisé par les **mAh du chargeur** | saisie manuelle d'une mesure externe |

Et c'est ce principe qui a rendu la chaîne courant incalibrable, donc circulaire,
donc coupée (§2.10 et [`signaux.md`](signaux.md) §5.7). **La contrainte et le
verdict de l'audit se rejoignent.**

Ce qui reste autorisé : les **caractéristiques constantes** du véhicule saisies
en configuration — masse, Ø pneu, rapport final. Ce ne sont pas des mesures d'un
run, ce sont des paramètres.

### 1.3b Ce qui est archivé — et ce que ça libère

| Archivé | Conséquence |
|---|---|
| **Détection d'obstacles** (radar, lidar) | ✅ **le quatrième UART n'est plus nécessaire.** Le point de compatibilité de `BUILD.md` §2 — décoder l'iBUS-Sensor par le RMT — **disparaît**. En phase B on utilise 3 UART sur 3. |
| **RTK, conduite autonome, moving baseline** | le magnétomètre et la seconde antenne restent hors sujet |
| **Tier 0 — parachute** | s'il revient un jour, il est **par construction indépendant** (MCU, IMU et alimentation propres) : il ne contraindra pas ce logiciel |
| **Banc à rouleaux de démarrage** | remplacé par le démarreur hybride embarqué — cf. §8.4 |
| Île de mesure moteur isolée (tap de phase, tore + hall) | hors périmètre zéro-soudure. Le régime moteur est reconstruit par l'ordre vibratoire |

### 1.3c La règle de sûreté, étendue à la phase C

La règle du §1.2 est écrite pour un système qui n'actionne rien. La phase C
introduit un actionnement — elle exige donc une formulation étendue, **à valider
avant d'ouvrir la phase C** :

> **En phase A et B : la carte n'actionne rien.**
>
> **En phase C : la carte actionne des surfaces aérodynamiques, jamais les gaz
> ni la direction. Toute position de repli est obtenue mécaniquement — par
> ressort — et la coupure des sorties est matérielle, pas logicielle.**

Autrement dit : si la carte plante en phase C, les surfaces reviennent seules à
leur position sûre sans qu'aucune ligne de code n'ait à s'exécuter. C'est
exactement ce que `docs/architecture.md` §3 avait spécifié (aileron → max appui,
prise d'air → ouverte, diffuseur → neutre, tous à ressort).

### 1.4 Contexte d'exécution

Voir [`decoupage.md`](decoupage.md) §1. Quatre contextes : ① bord temps réel ·
② bord différé · ③ station sol · ④ PC.

---

## 2. Exigences fonctionnelles

### 2.1 Acquisition — EF-1xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-100** | A | ⚠️ **Le montage de la carte DOIT être réversible** — mousse amortissante **ou** liaison rigide — jusqu'à ce qu'un essai comparatif ait tranché. Voir [`materiel.md`](materiel.md) §5bis : une mousse souple atténue les ordres moteur de **42 à 55 dB** et rendrait inexploitables 7 fonctions ; un montage rigide fait écrêter le capteur ±16 g. **Le choix se fait par la mesure, pas par hypothèse.** | D |
| **EF-100b** | A | La chaîne d'analyse vibratoire **DOIT** être un module **désactivable proprement**. Si les raies ne sortent pas du bruit, le PC **DOIT** le signaler et désactiver les fonctions dépendantes, **jamais produire un chiffre faux**. | I + T |
| **EF-101** | A | Le système **DOIT** échantillonner l'accélération 3 axes à **≥ 4 kHz**, avec le filtre anti-repliement du capteur actif. Sa bande passante **DOIT** laisser passer **1,7 kHz** — l'ordre électrique au pic de vitesse — tout en atténuant le découpage ESC (8-16 kHz). *(Justification : [`materiel.md`](materiel.md) §2.3-2.4.)* | T |
| **EF-101b** | A | Si le filtre interne du capteur ne peut pas satisfaire EF-101 à 4 kHz d'ODR, le système **DOIT** passer à **8 kHz**. Coût : 56 ko/s au lieu de 32, sans conséquence sur les marges. Le choix se fait à l'intégration, sur fiche technique. | I |
| **EF-101c** | A | La **cadence réelle de chaque source DOIT** figurer dans l'en-tête de run, et le PC **DOIT** la lire au lieu de la supposer. Un changement d'ODR **NE DOIT** invalider ni le format, ni les logs antérieurs, ni les analyses. *(C'est EX-08 appliqué.)* | T |
| **EF-102** | A | Le système **DOIT** échantillonner la vitesse angulaire 3 axes à **≥ 1 kHz**. | T |
| **EF-103** | A | L'écart entre deux échantillons inertiels consécutifs **DOIT** rester dans **± 5 %** de la période nominale pour **≥ 99,9 %** des échantillons d'un run. ⚠️ **À 4 kHz cela fait 250 µs ± 12,5 µs — inatteignable par une boucle logicielle.** L'exigence **DOIT** être tenue par le **FIFO matériel du capteur**, lu par blocs : l'horodatage vient alors de l'horloge interne du capteur, et la gigue de l'ordonnanceur ne pollue plus l'axe des temps. | T |
| **EF-103b** | A | La dérive de l'horloge interne du capteur inertiel **DOIT** être estimée contre la PPS du GNSS et journalisée. *(Le FIFO donne une cadence régulière, pas une cadence exacte : deux horloges différentes.)* | T |
| **EF-104** | A | Le récepteur GNSS **DOIT** être configuré en modèle dynamique **« Airborne < 4 g »**. La configuration **DOIT** être **relue après écriture** et le résultat journalisé dans l'en-tête de run. | I + T |
| **EF-105** | A | Le système **DOIT** acquérir à **≥ 10 Hz** : position, altitude, **vitesse Doppler 3D**, route sol, nombre de satellites, précision estimée, qualité du fix. | T |
| **EF-106** | A | La base de temps **DOIT** être un compteur monotone en **microsecondes sur 64 bits**, discipliné par la PPS du GNSS. La dérive résiduelle **DOIT** rester ≤ 1 ms/s. | T |
| **EF-107** | A | Le système **DOIT** acquérir pression, température et humidité à **≥ 10 Hz**. | T |
| **EF-108** | A | Toute mesure **DOIT** être journalisée dans son **unité brute capteur** (entier signé), la conversion physique étant faite en aval. | I |
| **EF-109** | A | Le système **DOIT** journaliser la tension d'alimentation à ≥ 1 Hz. | T |
| **EF-109b** | A | Le système **DOIT** acquérir le **champ magnétique 3 axes** (QMC6310) à **≥ 200 Hz**, **en pleine échelle ±30 G systématiquement**, avec **détection de saturation obligatoire et journalisée**. ⚠️ À 10-15 cm des ESC, la saturation est un **cas nominal** au-delà de ~1500 A : un champ saturé donne un courant **borné, pas mesuré**, et le PC **DOIT** le dire. Ce n'est pas une boussole — c'est un capteur de courant et un moniteur de perturbation. Renverse `docs/BUILD.md` §6. | T |
| **EF-109c** | A | Le système **DOIT** relever l'offset de champ à courant nul **avant chaque run**, véhicule immobile, et le journaliser dans l'en-tête. | D |
| EF-110 | B | Le système **DOIT** acquérir l'ADXL375 à ≥ 3,2 kHz. | T |
| EF-111 | B | Le système **DOIT** lire l'entrée pilote (gaz, direction, voies auxiliaires) à ≥ 50 Hz, **en lecture seule**, sur un port dédié du récepteur. | T |
| EF-112 | B | Le système **DOIT** lire les capteurs du bus de télémétrie : régimes, températures moteur et ESC, tension pack. | T |
| EF-113 | B | Le système **DOIT** publier ≥ 2 capteurs virtuels sur le bus de télémétrie, lisibles sur l'écran de la NB4+. | D |

### 2.2 Enregistrement — EF-2xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-201** | A | En **mode RAFALE**, le système **DOIT** enregistrer intégralement un run de ≥ 30 s **sans aucune écriture sur carte SD pendant le run**. | T |
| **EF-202** | A | En **mode CONTINU**, le système **DOIT** enregistrer sans perte pendant ≥ 30 minutes, par blocs ≥ 32 ko écrits **exclusivement depuis le contexte ②**. | T |
| **EF-203** | A | Le tampon **DOIT** conserver **≥ 10 s** de données antérieures au déclenchement de run. | T |
| **EF-204** | A | La détection de début et de fin de run **DOIT** être automatique, et chaque transition journalisée comme événement horodaté. | T |
| **EF-205** | A | Chaque run **DOIT** produire un en-tête contenant au minimum : horodatage RTC et UTC · version du firmware · empreinte de la configuration · **version du format de trames** · profil véhicule · mode de log · mode radio · **cadences réelles de chaque source** · offsets de calibration · **confirmation du modèle dynamique GNSS** · pression, température, humidité au départ · rapport final et Ø pneu · note libre de l'opérateur. | I |
| **EF-206** | A | Chaque trame **DOIT** porter un **numéro de séquence** et un **CRC16**. | I + T |
| **EF-207** | A | Une **trame de battement** **DOIT** être émise à ≥ 1 Hz, portant les compteurs cumulés par source, afin qu'un log tronqué reste exploitable et que les manques soient chiffrables. | T |
| **EF-208** | A | Un **pied de run** **DOIT** être écrit à la fermeture, permettant de distinguer une fin normale d'une coupure d'alimentation. | T |
| **EF-209** | A | Le WiFi et le Bluetooth **DOIVENT** être désactivés dans tout état autre que STAND. En STAND, un point d'accès **DOIT** permettre le téléchargement des logs. | I + D |
| **EF-210** | A | La calibration au repos (offsets gyroscope et accéléromètre) **DOIT** être réalisable au stand et journalisée. | D |
| EF-211 | B | Le système **DOIT** poursuivre l'enregistrement des températures pendant **≥ 120 s** après la fin du run. *(Le pic thermique arrive 30 à 120 s après la ligne. Journalisation seule — l'équilibrage thermique est abandonné, §7.)* | T |

### 2.2b Gestion d'énergie — EF-25x

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-250** | A | Le système **DOIT** implémenter **cinq états** : `STAND actif` · `VEILLE` · `SOMMEIL` · `ARMÉ` · `RUN` (plus `BOOT` et `REFROIDISSEMENT` en transition). Définition et consommations dans [`baseline.md`](baseline.md) §1.4. | I + T |
| **EF-251** | A | Le passage en **VEILLE DOIT** être automatique après un arrêt configurable (défaut 2 min) **et seulement hors état ARMÉ**. Consommation cible **≤ 15 mA**. | T |
| **EF-252** | A | La **VEILLE DOIT conserver le fix GNSS**. Le réveil depuis la VEILLE **DOIT** rétablir la pleine cadence en **≤ 20 ms**, sans perte de fix. | T |
| **EF-253** | A | Le passage en **SOMMEIL DOIT** être automatique après un arrêt long (défaut 15 min) ou sur commande. Consommation cible **≤ 0,5 mA**. Réveil sur **détection de mouvement** par l'interruption du capteur inertiel. | T |
| **EF-254** | A | ⚠️ **Aucun état d'économie d'énergie NE DOIT s'appliquer en état ARMÉ.** L'armement rétablit immédiatement la pleine cadence de tous les capteurs. *(Sinon le pré-déclenchement est compromis et le lancement est manqué.)* | I + T |
| **EF-255** | A | Le véhicule **DOIT annoncer** son passage en veille ou en sommeil **avant** de s'endormir. La station sol **NE DOIT PAS** lever d'alerte « silence radio » sur un endormissement annoncé. | T |
| **EF-256** | A | Le système **DOIT** journaliser sa **propre consommation** (tension et courant AXP2101) dans chaque état, et en déduire une **autonomie restante estimée**, affichée sur l'OLED et sur le dashboard. | T |
| **EF-257** | A | Une alerte **CAUTION DOIT** être levée sous un seuil d'autonomie configurable. | T |
| **EF-258** | A | L'OLED **DOIT** être éteint hors du mode STAND actif. *(Poste de consommation comparable à l'écart entre les deux modes radio — cf. `baseline.md` §1.5.)* | I |
| **EF-259** | A | Le PC **NE DOIT PAS** se mettre en veille système. Il **DOIT** réduire son activité d'affichage quand le véhicule est en veille, sans jamais lâcher le port série. | I + D |

### 2.3 Liaison — EF-3xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-301** | A | La liaison **DOIT** opérer en **915 MHz**. *(Usage hors Europe confirmé : bande autorisée et puissance non contrainte — la puissance d'émission peut aller au maximum du SX1262, +22 dBm, et aucun rapport cyclique ne s'applique.)* | I |
| **EF-302** | A | Le système **DOIT** offrir **trois modes radio**, commutables sans reflash : **CLASSIQUE** (≤ 500 m), **MAX** (≤ 1200 m), **BALISE** (récupération). Définition dans [`materiel.md`](materiel.md) §4.3. | T + D |
| EF-302a | A | **CLASSIQUE** — LoRa SF7/BW500, +17 dBm, état à **≥ 25 Hz**, trame lente à **≥ 5 Hz**. | T |
| EF-302b | A | **MAX** — LoRa SF8/BW500, +22 dBm, état à **≥ 15 Hz**, trame lente à ≥ 3 Hz. | T |
| EF-302c | A | **BALISE** — LoRa SF9/BW125, +22 dBm, une trame de position et d'état toutes les 5 s. Activable automatiquement à l'arrêt prolongé et sur commande. | T |
| **EF-303** | A | Les trames d'événement **DOIVENT** être émises **hors cadence**, avec priorité sur les trames périodiques, **dans les trois modes**. | T |
| **EF-304** | A | L'occupation du canal **DOIT** rester **≤ 60 %** dans chaque mode. | A + T |
| **EF-305** | A | La latence d'une alerte, de sa détection embarquée à son affichage sur le PC, **DOIT** être **≤ 50 ms au 95ᵉ centile** en mode CLASSIQUE, ≤ 80 ms en mode MAX. | T |
| **EF-306** | A | **CLASSIQUE DOIT** tenir **500 m** et **MAX DOIT** tenir **1000 m** avec un taux de perte ≤ 5 %, dans la configuration d'installation de référence (antenne sol à 3 m). *(EF-302 annonce 1200 m pour MAX : c'est la portée de conception, 1000 m est le critère de recette — la marge est volontaire.)* ⚠️ Bilan établi en **modèle deux rayons**, pas en espace libre. | A + D |
| **EF-306b** | A | La **configuration d'installation de référence DOIT** être documentée et rappelée à l'opérateur : station sol **au milieu du parcours**, antenne à **3 m**, antenne véhicule dégagée du carbone. *(Ces trois points valent +26 dB — plus que tout réglage firmware, cf. [`materiel.md`](materiel.md) §4.2.)* | I + D |
| EF-307 | A | Le système **DEVRAIT** adapter la puissance d'émission à la distance GPS, bornée entre +10 et +22 dBm, afin de maintenir une marge de liaison constante. | T |
| **EF-308** | A | Une **voie montante** **DOIT** permettre au minimum : armer, désarmer, poser une marque, demander un résumé de run. | D |
| **EF-309** | A | La station sol **DOIT** journaliser RSSI, SNR et compteur de pertes **par paquet**. | T |
| **EF-310** | A | La station sol **DOIT** signaler un **silence radio** au-delà d'un seuil configurable. | T |
| EF-311 | B | Un mode **GFSK** **DOIT** être disponible derrière la même interface radio, sans modification du reste du firmware. | I |

### 2.4 Détection embarquée — EF-4xx

> Ne vit à bord que ce qui a besoin du plein débit, doit survivre à la perte du
> lien, ou doit horodater à la source. Voir [`decoupage.md`](decoupage.md) §2.

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-401** | A | Le système **DOIT** détecter et horodater un **impact** (dépassement d'un seuil d'accélération configurable). | T |
| **EF-402** | A | Le système **DOIT** détecter un **tonneau ou un tête-à-queue** (attitude ou vitesse de lacet hors gabarit). | T |
| **EF-403** | A | Le système **DOIT** détecter un **décollage** (‖force spécifique‖ ≈ 0 pendant ≥ 50 ms). | T |
| **EF-404** | A | Le système **DOIT** détecter et signaler l'**écrêtage** de chaque voie inertielle, **sans modifier la valeur**. | T |
| **EF-405** | A | Le système **DOIT** détecter la perte ou la dégradation du fix GNSS et marquer les données concernées. | T |
| **EF-406** | A | Le système **DOIT** détecter les défauts système : carte SD absente ou saturée, sous-tension, capteur muet, tampon proche de la saturation. | T |
| **EF-407** | **exp** | Le système **PEUT** suivre l'**ordre de rotation de roue** et publier `exp_f_roue`. ⚠️ **Compartiment expérimental (§2.10)**, soumis à EF-956 à EF-960 : sortie `NaN` si le pic est à moins de 8 dB du plancher, `AMBIGU` s'il coïncide avec un harmonique, `HORS_DOMAINE` sous la borne de chirp. *(SNR mesuré de −35 à −21 dB — cf. [`signaux.md`](signaux.md) §5.1.)* | T |
| **EF-408** | **exp** | Le système **PEUT** suivre l'**ordre de rotation moteur** (563 – 844 Hz) et publier `exp_f_moteur`, mêmes garde-fous. ⚠️ Le SNR y est **favorable** (+5 à +25 dB) mais la grandeur est **informationnellement vide** sur une transmission rigide : `f_moteur = k·f_roue` avec `k` constant. Le seul contenu est le scalaire `k`, **qui se mesure en comptant les dents**. | T |
| **EF-408b** | **exp** | Le système **PEUT** suivre l'**amplitude de l'ondulation de couple électrique** (1,1 – 1,7 kHz) et publier `exp_ondulation`. ⚠️ À 4 kHz, Nyquist est à 2 kHz : il ne reste que **16 % de marge**, et les deux ondulations moteur peuvent s'annuler par interférence destructive selon le calage relatif des rotors. | T |
| **EF-408c** | A | Le **spectre brut** des voies inertielles **DOIT** être journalisé, indépendamment de toute exploitation. *(~4 ko/s. Permet de rejuger toute la chaîne expérimentale après coup, sans refaire de run.)* | T |
| **EF-409** | A | Toute détection **DOIT** exiger **N confirmations consécutives** (N configurable) et disposer d'une **hystérésis** distincte au retour. | I + T |
| **EF-410** | A | Toute détection **DOIT** journaliser les valeurs qui l'ont déclenchée, afin d'être rejugée après coup. | I |
| **EF-411** | A | Le firmware **NE DOIT PAS** publier de conclusion interprétative — il publie des grandeurs mesurées et des événements factuels. *(cf. EX-12.)* | I |
| EF-412 | B | Le système **DOIT** détecter une **désynchronisation d'ESC** : commande de gaz au-dessus d'un seuil et régime nul ou effondré pendant > T. | T |
| EF-413 | B | Le système **DOIT** détecter une **divergence entre les régimes** de deux moteurs. | T |

### 2.5 Station sol — EF-5xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-501** | A | La station **DOIT** vérifier le CRC de chaque trame et **rejeter sans effet de bord** toute trame invalide. | T + fuzz |
| **EF-502** | A | La station **DOIT** relayer vers le PC en conservant l'horodatage véhicule **et** en ajoutant l'horodatage de réception. | T |
| **EF-503** | A | La station **DOIT** afficher localement au minimum : vitesse, état système, alerte active, RSSI — pour permettre un essai sans PC. | D |
| **EF-504** | A | La station **DOIT** exposer des commandes physiques : armer, marquer, demander un résumé. | D |
| **EF-505** | A | La station **NE DOIT JAMAIS** faire confiance au contenu reçu avant validation complète. | I + fuzz |

### 2.6 PC — fusion et physique — EF-6xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-601** | A | Le PC **DOIT** fusionner le log véhicule et le flux sol par horodatage véhicule, dédoublonner, et **marquer la provenance de chaque échantillon**. | T |
| **EF-602** | A | Le PC **DOIT** estimer l'attitude (roulis, tangage, lacet) par fusion inertielle, le lacet étant recalé sur la route GNSS. ⚠️ **Le magnétomètre NE DOIT JAMAIS entrer dans l'estimation d'attitude** — à 10-15 cm des ESC il mesure le courant moteur, pas le champ terrestre. Il est acquis (EF-109b) et exploité (EF-615 à EF-619) **exclusivement** comme capteur de courant et moniteur de perturbation. | T |
| **EF-603** | A | Le PC **DOIT** estimer vitesse et position à cadence inertielle, ancrées sur la vitesse Doppler. | T |
| **EF-604** | A | Les accélérations longitudinale et latérale **DOIVENT** être **compensées de la gravité** au moyen de l'attitude estimée. Une estimation issue de l'accéléromètre seul est **interdite**. | I + T |
| **EF-605** | A | Le PC **DOIT** estimer en ligne le **biais du gyroscope de lacet** à partir des segments en ligne droite stabilisée. | T |
| **EF-606** | A | Le PC **DOIT** calculer l'**angle de dérive** par **deux estimateurs indépendants** et signaler tout désaccord persistant. | T |
| **EF-606b** | A | ⚠️ Le recalage du cap sur la route GNSS **DOIT être gelé pendant un événement de dérive**, et la latence GNSS **DOIT** être compensée. *(Sans ce gel, le recalage annule la grandeur cherchée : une dérive établie de 25° maintenue 3 s avec une constante de temps de 1 s se lit **1,2°** — sous tout seuil. Le recalage détruit β au moment précis où on en a besoin, puis fabrique un faux contre-événement à la sortie.)* | T |
| **EF-607** | A | Le PC **DOIT** produire le **diagramme g-g** et le coefficient d'adhérence utilisé. | T |
| **EF-608** | A | Le PC **DOIT** détecter les tours, découper en secteurs et calculer le **delta-time** par rapport à un tour de référence, **sur la géométrie déclarée du terrain** (§2.9), jamais par heuristique de trajectoire. Sur un terrain de type `ligne droite`, la comparaison se fait **run à run** au lieu de tour à tour. | T |
| **EF-609** | A | Le PC **DOIT** identifier `CdA` et `C_rr` à partir d'un segment de décélération en roue libre. | T |
| **EF-610** | A | Le PC **DOIT** estimer la **force de traction** et la **puissance mécanique**, en corrigeant de la densité de l'air mesurée. | T |
| **EF-611** | A | Le PC **DOIT** produire l'analyse spectrale des voies inertielles. | T |
| **EF-612** | **exp** | Le PC **PEUT** calculer le **taux de patinage** `exp_patinage` dès lors qu'une vitesse de roue expérimentale est disponible. **Compartiment expérimental (§2.10)** — aucune fonction établie ne le consomme. | T |
| ~~EF-612b~~ | — | ~~Détection de **désynchronisation d'ESC** par croisement de quatre indices.~~ **COUPÉE sous cette forme le 2026-08-02.** ⚠️ **L'indice ② se réfutait lui-même** : « persiste » figurait dans les deux colonnes du tableau — les moteurs sont à aimants permanents et liés aux roues par un rapport fixe, donc `f_moteur = k·v/(π·Ø)` **identiquement, entraînés ou non**. Son pouvoir discriminant était nul par construction. Et sans la commande des gaz (phase B), une levée partielle produit le même événement, daté et plausible. Remplacée par **EF-612d**. | — |
| **EF-612d** | A | **Encoche de puissance — le remplaçant honnête.** Le PC **DOIT** détecter et dater une **chute rapide de l'accélération longitudinale hors freinage**, et publier : instant · amplitude relative · temps de montée · **et la liste explicite des causes qu'il ne peut pas départager** (désynchronisation d'un ESC, levée de gaz, repli thermique, perte d'adhérence). ⚠️ **Le système NE DOIT attribuer aucune cause.** *(Elle ne peut pas produire un nombre faux : elle ne produit pas de conclusion. L'attribution redevient possible en phase B, avec la commande des gaz.)* | T |
| **EF-612c** | A | Le PC **DOIT** prédire la **vitesse de pointe atteignable** à partir de `CdA` mesuré et de la puissance estimée : `v_max = (P/(½ρ·CdA))^⅓`. *(Le véhicule est limité par la traînée, pas par la démultiplication — cf. [`materiel.md`](materiel.md) §2.2.)* | T |
| **EF-615** | A | Le PC **DOIT** exposer le **niveau de perturbation électromagnétique** comme covariable de qualité — **grandeur relative, sans unité physique** — et le **corréler** avec le C/N₀ des satellites, le taux de perte radio et les erreurs de bus capteur. *(Répond à « le GPS décroche-t-il à cause de l'électronique ou de la géométrie ? ». Ne demande **aucun étalonnage** : c'est ce qui la rend fiable là où EF-616 ne l'était pas.)* | T |
| ~~EF-616~~ | — | ~~Estimation du **courant pack** à partir du champ magnétique.~~ **COUPÉE le 2026-08-02.** Deux défauts indépendants, chacun suffisant : ① la formule employée était celle d'un **conducteur isolé** alors que l'aller et le retour sont voisins — champ en `d/r²`, **surestimé d'un facteur 12 à 25**, et gain dérivant de **12 %/mm** d'écartement ; ② sans instrument externe (§1.3a), l'étalonnage passait par `P_méca / rendement_deviné / tension_devinée` — le « courant » n'était **que la puissance renommée**. ⚠️ Son SNR excellent la rendait d'autant plus dangereuse : elle aurait toujours produit une courbe propre et fausse. | — |
| ~~EF-617~~ | — | ~~Charge électrique du run `∫I²dt`.~~ **COUPÉE** — dépendait d'EF-616. | — |
| ~~EF-618~~ | — | ~~Séparation des deux courants moteur par moindres carrés.~~ **COUPÉE** — dépendait d'EF-616, et un moindres carrés mal conditionné produit un résultat plausible plutôt qu'aberrant. | — |
| **EF-613** | A | Chaque grandeur dérivée **DOIT** porter un **indicateur de validité** dérivé des drapeaux de qualité des entrées. Une intégration sur un segment écrêté **DOIT** être refusée et signalée. | I + T |
| **EF-614** | A | Le PC **DOIT** exporter au format colonnaire (analyse) et au format texte (dépannage). | T |
| ~~EF-619~~ | — | ~~Étalonnage indirect champ → ampères.~~ **COUPÉE** — c'est précisément l'étalonnage circulaire qui a invalidé EF-616. | — |
| **EF-620** | A | ⚠️ Le PC **NE DOIT** exprimer **aucune grandeur en ampères ni en watts électriques** en phase A. La seule puissance publiée est la **puissance mécanique** d'EF-610, issue de la chaîne aérodynamique. | I |

### 2.7 PC — alertes — EF-7xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-701** | A | Les alertes **DOIVENT** être hiérarchisées en **WARNING / CAUTION / ADVISORY**, plus un niveau STATUS. | I |
| **EF-702** | A | Chaque alerte **DOIT** porter trois éléments : **message court · cause mesurée · action suggérée**. Une alerte sans action suggérée est refusée. | I |
| **EF-703** | A | Les alertes **DOIVENT** être **inhibées par phase** (pas d'alerte impact au stand). | T |
| **EF-704** | A | L'interface **DOIT** présenter un indicateur global unique (master warning / master caution) et la liste détaillée en dessous. | D |
| **EF-705** | A | Les alertes **DOIVENT** être acquittables. | D |
| **EF-706** | A | Les niveaux WARNING et CAUTION **DOIVENT** produire une **alerte sonore distincte**. | D |
| **EF-707** | A | Les règles d'alerte et leurs seuils **DOIVENT** être définis en **données**, modifiables **sans recompilation ni reflash**. | I + D |
| **EF-708** | A | La latence perçue du dashboard **DOIT** rester < 100 ms. | T |
| **EF-709** | A | Le dashboard **DOIT** afficher en permanence : vitesse · état d'armement · état du log · qualité du fix · qualité du lien · alertes actives. | D |
| **EF-710** | A | Le dashboard **DOIT** afficher le **delta-time** de façon dominante en profil touring. | D |

### 2.8 PC — analyse et restitution — EF-8xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-801** | A | Le PC **DOIT** générer un **rapport de run** répondant aux questions de [`exploitation.md`](exploitation.md) §6. | D |
| **EF-802** | A | Le PC **DOIT** permettre la comparaison run à run et tour à tour. | D |
| **EF-803** | A | Le PC **DOIT** calculer le **tour théorique optimal** et l'écart au tour réel. | T |
| ~~EF-804~~ | — | ~~**Suggestions de pilotage** localisées.~~ **COUPÉE.** Position GNSS à 1,5 m ⇒ **37 ms à 40 m/s**. « Tu as freiné 8 m trop tôt » n'est pas défendable. Et sans la commande des gaz ni du frein (phase B), le « point de freinage » n'est qu'une décélération. ⚠️ Une suggestion fausse est **pire** qu'une absence de suggestion : le système conseille un humain qui va peut-être lui obéir. **Remplacée par EF-804b.** | — |
| **EF-804b** | A | Le PC **DOIT** afficher les **deltas par secteur** face au tour de référence, **sans formuler aucun conseil**. *(Garde l'essentiel de la valeur — savoir où le temps est perdu — sans prétendre en connaître la cause.)* | D |
| ~~EF-805~~ | — | ~~Évolution de l'**enveloppe d'adhérence** au fil d'une session.~~ **COUPÉE.** L'enveloppe ne mesure que l'adhérence **réellement utilisée**, pas celle disponible. Et le principal confondant — la **chute de tension du pack** — est monotone, reproductible et **non observable en phase A** : il produirait une fausse signature d'usure d'apparence robuste. Budget statistique insuffisant par ailleurs (12-16 événements indépendants par secteur et par demi-session). | — |
| ~~EF-806~~ | — | ~~Classification des événements de glisse, saut, tête-à-queue.~~ **COUPÉE** — exige un étiquetage manuel de dizaines d'exemples, et se substitue à une observation directe déjà disponible. | — |
| ~~EF-807~~ | — | ~~Comparaison de la signature vibratoire à une référence saine.~~ **COUPÉE sous cette forme** — la variance normale (revêtement, température, pression des pneus, charge) écrase le signal d'une anomalie naissante. **Remplacée par EF-807b.** | — |
| **EF-807b** | **exp** | Le PC **PEUT** suivre **un seul indicateur vibratoire**, défini comme un **ratio à une bande voisine** et non comme une amplitude absolue. Conditions dures : **véhicule B uniquement** · vitesse appariée à **2 %** · moyennage de puissance sur **≥ 10 s** *(pour absorber le battement des quatre roues)*. ⚠️ Compartiment expérimental (§2.10). *(Un ratio absorbe la dérive du gain de montage, là où une amplitude absolue ne le fait pas — le f_n d'une mousse dérive de 10-30 % en quelques heures.)* | T |
| ~~EF-808~~ | — | ~~Trim d'équilibrage thermique entre les deux ESC~~ **Abandonné le 2026-08-02** : la température n'arrive qu'après le run et l'usage n'est pas compétitif — la fonction ne sert à rien en pratique. Les températures restent journalisées en phase B, sans exploitation. | — |
| ~~EF-809~~ | — | ~~**Profil de lancement conseillé.**~~ **COUPÉE** — consommait le patinage, désormais en quarantaine (EF-951 l'interdit). Et sans la commande des gaz, on peut constater qu'un départ a mieux marché, pas dire pourquoi. **Remplacée par EF-809b.** | — |
| **EF-809b** | A | Le PC **DOIT** produire une **comparaison descriptive des départs** : superposition des courbes d'accélération et de vitesse, **sans aucun texte prescriptif**. ⚠️ Ne consomme que la cinématique établie. L'instant `t0` **DOIT** être défini par **rétro-extrapolation invariante à l'agressivité**, jamais par un simple franchissement de seuil *(un seuil à 0,5 g décale l'alignement de 30 à 80 ms selon le jerk de départ, soit 0,6 à 1,6 m à 2 s — du même ordre que l'écart qu'on cherche à voir)*. | D |

### 2.9 Le terrain — EF-9xx

> **Décision du 2026-08-02** : l'environnement d'usage est **répété, stable,
> connu, et déclaré à l'avance dans le logiciel**.
>
> C'est une simplification majeure et elle mérite d'être dite clairement : **le
> système n'a jamais à découvrir la géométrie du parcours.** Il ne fait que la
> lire. Toute la difficulté de la détection automatique de tours — la partie la
> plus fragile de ce type de logiciel — disparaît.

#### 2.9.1 Le terrain est un objet de configuration

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **EF-901** | A | Un **fichier de terrain DOIT** décrire le parcours, séparément du profil véhicule. Un même véhicule roule sur plusieurs terrains, un même terrain accueille les deux véhicules. | I |
| **EF-902** | A | Le fichier de terrain **DOIT** contenir au minimum : nom · type (`ligne droite` ou `circuit`) · **ligne de départ** (position + cap) · **ligne d'arrivée** · **couloir admissible** (geofence) · altitude de référence. | I |
| **EF-903** | A | Pour un terrain de type `circuit`, il **DOIT** contenir en plus : **bornes de secteurs** · **trajectoire de référence** (suite de points) · sens de rotation. | I |
| **EF-904** | A | Le système **DOIT** refuser d'armer si aucun terrain n'est chargé, ou si la position courante est hors du terrain déclaré. *(Un run enregistré sur le mauvais terrain est un run perdu à l'analyse.)* | T |
| **EF-905** | A | Le **terrain actif DOIT** figurer dans l'en-tête de run, avec son empreinte, afin que deux runs ne soient jamais comparés sur des géométries différentes. | I + T |
| **EF-906** | A | La détection de franchissement de ligne **DOIT** se faire sur la **géométrie déclarée**, jamais par une heuristique de trajectoire. *(EF-608 en découle.)* | T |
| **EF-907** | A | Le PC **DOIT** offrir un outil de **création de terrain à partir d'un log** : on roule une fois, le PC propose lignes, secteurs et couloir, l'opérateur ajuste et enregistre. | D |
| **EF-908** | A | Un **franchissement de couloir** (sortie de geofence) **DOIT** lever une alerte CAUTION et être journalisé comme événement. | T |

#### 2.9.2 Ce que le terrain déclaré débloque

| | |
|---|---|
| **Comparabilité exacte** | deux runs découpés par la même géométrie sont comparables sans réserve. Les temps par secteur cessent d'être approximatifs |
| **Speedrun aussi** | la ligne d'arrivée à 1000 m devient une **frontière déclarée**, pas un seuil de distance intégrée — donc les temps sur 400 m et 1000 m sont exacts |
| **Fin de run déterministe** | le franchissement de la ligne d'arrivée devient une source de fin de run, en plus des seuils dynamiques (EF-204) |
| **Geofence** | un couloir déclaré donne gratuitement une alerte de sortie de piste |
| **Détection de tours triviale** | plus d'heuristique, donc plus de faux tours ni de tours manqués |

#### 2.9.3 ⚠️ Ce que ça n'enlève pas

Le terrain déclaré simplifie la **géométrie**, pas la **mesure**. Trois réserves :

- La position GNSS reste précise à **~1,5 m**. Un franchissement de ligne est
  donc daté à ~15 ms près à 97 m/s. **Suffisant pour comparer des runs entre
  eux, insuffisant pour un chronométrage officiel.**
- Le couloir doit être déclaré **plus large que l'incertitude GNSS**, sinon
  l'alerte de sortie se déclenche à tort.
- Sur un terrain de type `ligne droite`, il n'y a **pas de tour de référence** :
  la comparaison se fait **run à run**, pas tour à tour.

### 2.10 Le compartiment expérimental — EF-95x

> **Décision du 2026-08-02, après audit adversarial.** Certaines fonctions ont un
> mécanisme physique réel mais un rapport signal/bruit ou un étalonnage qui ne
> tient pas l'examen. Elles ne sont **ni construites comme les autres, ni
> supprimées** : elles vivent dans un **compartiment étanche**.
>
> **La règle qui fonde tout ce paragraphe :**
>
> > Une fonction expérimentale a le droit de se tromper.
> > Elle n'a pas le droit de contaminer une fonction fiable,
> > ni de se faire passer pour une mesure.

#### 2.10.1 La cloison

| ID | Exigence | Vérif. |
|---|---|---|
| **EF-950** | Toute fonction expérimentale **DOIT** être déclarée dans un **registre**, avec son mécanisme supposé, sa condition de rupture connue, et son **critère de promotion**. | I |
| **EF-951** | ⚠️ **Cloison unidirectionnelle.** Aucune fonction établie **NE DOIT** consommer, directement ou transitivement, la sortie d'une fonction expérimentale. **Vérifié par un test automatique sur le graphe de dépendances**, pas par relecture. | **T** |
| **EF-952** | Toute grandeur expérimentale **DOIT** porter le préfixe `exp_` dans le code, le log, les exports et l'affichage. *(Un nom préfixé est visible dans tous les contextes, y compris ceux qu'on n'a pas prévus.)* | I + T |
| **EF-953** | Une fonction expérimentale **NE DOIT JAMAIS** lever d'alerte, ni contribuer à un master warning ou caution, ni influencer une décision d'armement. | I + T |
| **EF-954** | Le rendu **DOIT** séparer les grandeurs expérimentales dans une **vue distincte**, jamais mêlées aux grandeurs établies sur le même graphique ni dans le même tableau. | D |
| **EF-955** | Les exports **DOIVENT** isoler les colonnes expérimentales dans un **espace de noms distinct**, afin qu'un script d'analyse ne puisse pas les consommer par inadvertance. | T |

#### 2.10.2 L'honnêteté de sortie

Ces cinq exigences transforment une défaillance silencieuse en défaillance
bruyante. **Ce sont elles qui rendent la quarantaine acceptable.**

| ID | Exigence | Vérif. |
|---|---|---|
| **EF-956** | Toute sortie expérimentale **DOIT** porter un **drapeau explicite** parmi `VALIDE` · `RAIE_ABSENTE` · `AMBIGU` · `HORS_DOMAINE` · `SATURE`. **Une sortie sans drapeau est refusée.** | I + T |
| **EF-957** | ⚠️ Un suiveur de raie **NE DOIT JAMAIS publier le maximum d'un spectre.** Il publie une fréquence **ou `NaN`**. Critère : si le rapport pic sur plancher médian local est **< 8 dB**, la sortie est `NaN` avec le drapeau `RAIE_ABSENTE`. *(Une PLL laissée libre ne déclare jamais « pas de signal » : elle sort sa valeur d'inertie ou dérive sur la résonance structurelle la plus proche.)* | **T** |
| **EF-958** | **Rejet d'ambiguïté.** Si le pic tombe à moins de **1,5 %** d'un harmonique entier d'un autre ordre suivi, la sortie est `AMBIGU`. *(Tout est verrouillé sur un arbre commun : le spectre est un peigne harmonique, et un accrochage sur 2× renvoie exactement le double — un chiffre lisse et cohérent.)* | T |
| **EF-959** | La **borne de chirp DOIT** être publiée avec chaque estimation : la résolution atteignable est bornée par **√(df/dt)**, et **aucune longueur de fenêtre ne fait mieux**. Si l'incertitude demandée est sous cette borne, la sortie est `HORS_DOMAINE`. | T |
| **EF-960** | Toute sortie expérimentale **DOIT** porter un **indice de confiance**, jamais un nombre nu. | I |

#### 2.10.3 La promotion

| ID | Exigence | Vérif. |
|---|---|---|
| **EF-961** | Une fonction passe d'expérimental à établi **uniquement** sur : preuve documentée sur données réelles · rejeu sur le corpus de référence · **décision explicite consignée dans l'historique du CDC**. | I |
| **EF-962** | ⚠️ **La promotion est une décision, jamais un glissement.** Aucune fonction **NE DOIT** perdre son préfixe `exp_` par simple habitude d'usage ou parce que « ça a l'air de marcher ». | I |

#### 2.10.4 Ce qui est en quarantaine

| Fonctions | Motif |
|---|---|
| **D16 · D17 · D18** ordres de roue, moteur, ondulation | SNR de −35 à −21 dB sur l'ordre de roue · limite de chirp · peigne harmonique ambigu |
| **D19 · D20 · D21 · D22** vitesse de roue, rapport mesuré, patinage, rayon effectif | consommateurs des précédentes |
| **L06r** indicateur vibratoire en ratio | dépend du spectre, mais **défini comme un ratio** — ce qui absorbe la dérive du montage |

> ⚠️ **Conséquence directe de EF-951** : `L10` — profil de lancement — ne peut pas
> exister sous sa forme d'origine, puisqu'elle consommait `D21`. Elle est
> remplacée par **`L10-D`**, purement descriptive, qui ne consomme que la
> cinématique établie.

#### 2.10.5 Ce que la quarantaine coûte, et ce qu'elle rapporte

| Coût | Bénéfice |
|---|---|
| Le préfixe, le registre, la vue séparée, le test de graphe | Les 7 fonctions restent **disponibles le jour où le premier log tranchera** |
| ~4 ko/s de log supplémentaire pour le spectre | Le spectre brut est archivé : **on peut rejuger après coup, sans refaire de run** |
| Un test automatique de non-contamination | **Aucune fonction fiable ne peut être empoisonnée**, par construction et non par vigilance |

---

## 3. Exigences non fonctionnelles

### 3.1 Temps et déterminisme — ENF-1xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **ENF-101** | A | Le contexte ① **NE DOIT** effectuer **aucune allocation dynamique** après l'initialisation. | I + T |
| **ENF-102** | A | Le contexte ① **NE DOIT** effectuer **aucune écriture** sur carte SD ni en mémoire non volatile. | I |
| **ENF-103** | A | La charge processeur du contexte ① **DOIT** rester **≤ 30 % × (cadence accéléromètre réelle / 4 000 Hz)**, plafonné à 60 %, dans le pire cas mesuré. *(Amendé le 2 sept. 2026 — voir ENF-103a.)* | T |
| **ENF-103a** | A | L'amendement d'ENF-103 **NE DOIT PAS** être invoqué pour couvrir une perte : `DEBORDEMENTS_FIFO`, échantillons perdus par refus d'acquisition, `dt` aberrants et ré-ancrages **DOIVENT** rester **à zéro**. Ce sont eux, et non le pourcentage, qui prouvent que l'échéance temps réel est tenue. | T |
| **ENF-104** | A | Chaque tâche **DOIT** être surveillée par un **chien de garde** avec battement de cœur. | I + D |
| **ENF-105** | A | La marge de pile de chaque tâche **DOIT** être **≥ 30 %** (mesurée au high-water mark) et journalisée. | T |
| **ENF-106** | A | Le temps **DOIT** être représenté en `uint64_t` microsecondes dans tout le système. Toute représentation flottante du temps absolu est **interdite**. | I |
| **ENF-107** | A | Le firmware **DOIT** démarrer et être opérationnel en **≤ 10 s** hors acquisition du fix GNSS. | T |

### 3.2 Ressources et marges de croissance — ENF-2xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **ENF-201** | A | À la clôture de la phase A, **≥ 50 % de marge** **DOIT** rester sur **chacune** des ressources : charge processeur, mémoire vive, PSRAM, occupation du canal radio, débit d'écriture SD, UART disponibles. | A |
| **ENF-201b** | A | ⚠️ **Exception documentée** : en phase B, les 3 UART sont consommés — la marge tombe à 0 %. C'est **accepté**, la détection d'obstacles étant archivée (§1.3b). Si un quatrième bus série devenait nécessaire, le repli est le **périphérique RMT** ou un **transceiver CAN**, sans changer de carte. | A |
| **ENF-202** | A | Le **budget de croissance** (§4.3) **DOIT** être tenu à jour à chaque révision du CDC. | I |

### 3.3 Robustesse — ENF-3xx

Détail et bornes chiffrées dans [`robustesse.md`](robustesse.md).

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **ENF-301** | A | La donnée brute **NE DOIT JAMAIS** être écrasée, bornée ni filtrée dans le chemin d'acquisition. Elle **DOIT** être accompagnée d'un **champ de drapeaux de qualité**. | I |
| **ENF-302** | A | Les bornes de rejet **DOIVENT** être des **impossibilités physiques**, jamais des seuils statistiques. | I |
| **ENF-303** | A | Aucun contrôle de vitesse de variation **NE DOIT** être appliqué aux voies inertielles. *(Un impact réel est une marche d'un échantillon.)* | I |
| **ENF-304** | A | Le module de décodage et de validation **DOIT** résister au **fuzzing** : ≥ 10⁸ entrées sans plantage, sans lecture hors bornes, sans boucle infinie. | T |
| **ENF-305** | A | Les **13 classes de défaut** du catalogue **DOIVENT** produire, chacune, le drapeau, le mode dégradé et l'alerte attendus — **et rien d'autre**. | T |
| **ENF-306** | A | Tout mode dégradé **DOIT** être **explicite, annoncé et journalisé**. Aucune substitution silencieuse de valeur n'est admise. | I + T |
| **ENF-307** | A | Le fichier de configuration **DOIT** être protégé par CRC, avec repli documenté sur des valeurs par défaut. | T |
| **ENF-308** | A | Une baisse de tension **DOIT** déclencher la vidange d'urgence du tampon vers la carte SD. | T |

### 3.4 Sûreté et non-interférence — ENF-4xx

| ID | Ph. | Exigence | Vérif. |
|---|---|---|---|
| **ENF-401** | A | Le système **NE DOIT** être raccordé à **aucun signal du chemin de commande** (gaz, direction). | I |
| **ENF-402** | B | Toute liaison future au récepteur **DOIT** se faire sur un port de sortie dédié, **en lecture seule**, ou sur un bus de télémétrie. Un défaut du système **NE DOIT** pouvoir ni court-circuiter ni charger ce signal. | I + A |
| **ENF-403** | A | Une analyse des modes de défaillance **DOIT** démontrer qu'**aucune** défaillance du système n'affecte le contrôle du véhicule. | A |
| **ENF-404** | A | Le WiFi et le Bluetooth **DOIVENT** être coupés hors mode STAND — la liaison de commande AFHDS3 occupe la même bande 2,4 GHz. | I + D |
| **ENF-405** | A | La **désensibilisation mutuelle** entre l'émetteur 915 MHz et la liaison de commande 2,4 GHz **DOIT** être mesurée sur banc avant la première sortie. Critère : aucune dégradation mesurable de la portée de commande. | T |
| **ENF-406** | A | Les antennes 915 MHz et 2,4 GHz **DOIVENT** être séparées d'au moins 15 cm et orientées de façon croisée. | I |

---

## 4. Exigences d'extensibilité — EX

> **C'est le chapitre qui décide si la baseline vieillit bien.** Une exigence
> d'extensibilité se vérifie comme les autres : par une démonstration chronométrée.

### 4.1 Les exigences

| ID | Exigence | Vérif. |
|---|---|---|
| **EX-01** | Le protocole **DOIT** être auto-descriptif : chaque trame porte un **type** et une **longueur**. Un décodeur **DOIT** ignorer proprement un type inconnu et poursuivre la lecture sans erreur. | T |
| **EX-02** | Chaque log **DOIT** porter la **version du format**. Le PC **DOIT** lire toutes les versions ≥ 1. Une évolution de protocole **NE DOIT JAMAIS** rendre un log antérieur illisible. | T |
| **EX-03** | Ajouter une **source de mesure** **DOIT** se réduire à déclarer un **descripteur** (identifiant, cadence, taille d'échantillon, bornes de plausibilité, fonction de lecture) dans un registre. Aucune modification du tampon, du log, de la radio ni du PC. | **D — critère : ajouter une source factice en < 1 h** |
| **EX-04** | La radio **DOIT** être derrière une interface abstraite. Passer de LoRa à GFSK **DOIT** se réduire à une implémentation de cette interface. | I |
| **EX-05** | Les bus matériels (UART, RMT, CAN) **DOIVENT** être derrière une interface abstraite, afin qu'un capteur puisse changer de bus sans réécriture. | I |
| **EX-06** | Les règles d'alerte, leurs seuils et leurs inhibitions **DOIVENT** être des **données**. Ajouter une alerte **NE DOIT** exiger ni recompilation ni reflash. | **D — critère : ajouter une alerte en < 10 min** |
| **EX-07** | Chaque analyse PC **DOIT** être un **module indépendant** consommant un format canonique. Ajouter une analyse **NE DOIT** modifier aucune analyse existante. | I |
| **EX-08** | Le PC **DOIT** découvrir les sources présentes **depuis l'en-tête du log**, jamais par une liste codée en dur. Un log sans une source donnée **DOIT** se traiter sans erreur, en désactivant les analyses concernées. | T |
| **EX-09** | Toute analyse **DOIT** être **re-exécutable sur tout log antérieur**. Un corpus de logs de référence **DOIT** être maintenu et rejoué à chaque évolution. *(C'est ce qui rend une mise à jour prouvable au lieu d'être un pari.)* | T |
| **EX-10** | Les marges de ressources de **ENF-201** **DOIVENT** être tenues. | A |
| **EX-11** | Les caractéristiques véhicule (masse, Ø pneu, rapport final, seuils, géométrie de piste) **DOIVENT** être en configuration, jamais dans le code. Ajouter un troisième véhicule **DOIT** se réduire à un fichier. | **D** |
| **EX-12** | Le firmware **DOIT** publier des **grandeurs et des événements factuels**, jamais des conclusions interprétatives. Changer l'interprétation **NE DOIT JAMAIS** exiger un reflash. | I |
| **EX-13** | Toute la configuration **DOIT** être modifiable au stand, sans chaîne de compilation. | D |
| **EX-14** | Le **budget de croissance** (§4.3) **DOIT** montrer que les phases B et C entrent dans les ressources existantes, ou nommer explicitement ce qui devra changer. | A |

### 4.1b Réservation du chemin d'actionnement — phase C

> L'aéro active est confirmée comme cible. Ces trois exigences la **réservent
> dès la phase A**, à coût quasi nul aujourd'hui, et évitent une réécriture plus
> tard. Ce sont les seules exigences de ce CDC dont l'unique justification est
> une phase future.

| ID | Exigence | Vérif. |
|---|---|---|
| **EX-15** | Le contexte ① **DOIT** pouvoir accueillir une **tâche d'estimation d'état périodique à 200-500 Hz** sans restructuration. Concrètement : la file vers ② ne doit pas être le seul chemin de sortie des données — ① doit pouvoir consommer ses propres échantillons. | I |
| **EX-16** | L'**estimateur d'état causal** (attitude, vitesse de lacet, vitesse) **DOIT** être écrit en **C dans `commun/`**, sans allocation, matrices de taille fixe. Il tourne sur le PC en phase A (appelé via cffi) et **le même code se porte à bord en phase C, sans réécriture**. Le PC **PEUT** exécuter en plus un lisseur hors ligne, en Python — mais celui-ci ne remplace jamais l'estimateur causal. | I + T |
| **EX-17** | Une **sortie d'actionnement DOIT** pouvoir être ajoutée sans toucher au chemin d'acquisition. Le **budget GPIO / PWM DOIT** être suivi dans §4.3. | I + A |

**Pourquoi EX-16 est la plus importante des trois.** En phase A, l'estimation
tourne sur le PC parce que rien n'en dépend en temps réel. En phase C, elle doit
être à bord, dans une boucle à échéance dure. Si elle est écrite en Python, il
faut tout réécrire — et le réécrire, c'est repartir de zéro sur la validation.

En l'écrivant **une fois, en C, partagée**, on obtient trois choses :

1. **les logs de la phase A valident l'estimateur de la phase C** — c'est le
   même code, rejoué sur des données réelles ;
2. les écarts entre le bord et le PC deviennent impossibles par construction,
   comme pour le protocole ;
3. la phase C ne coûte plus que le câblage et la loi de commande.

**Coût aujourd'hui : écrire l'EKF en C plutôt qu'en NumPy.** C'est le seul prix,
et il est payé une fois.

### 4.1c ⚠️ La contrainte que la phase C rencontrera : les GPIO

| | |
|---|---|
| GPIO exposés sans fonction de boot | **SDA, SCL, IO2, IO21** — soit **4** |
| Consommés en phase B | SDA + SCL = le bus Qwiic, nécessaire à l'ADXL375 |
| **Restants pour la phase C** | **2** (IO2, IO21) |
| Surfaces prévues par `architecture.md` §3 | **3** — aileron, prise d'air, diffuseur |

**Il en manque une.** Deux issues, à trancher le moment venu :

| Option | Conséquence |
|---|---|
| Se limiter à **2 surfaces** | aileron + prise d'air, le diffuseur passe en fixe |
| **Contrôleur PWM sur Qwiic** (type PCA9685, 16 sorties) | zéro soudure, garde les GPIO libres, **et sa broche `OE` permet une coupure matérielle de toutes les sorties par le chien de garde** — c'est exactement le repli mécanique exigé par §1.3c |

> La seconde option est la plus propre, et elle résout au passage l'exigence de
> repli matériel. **À noter, pas à décider maintenant.**

⚠️ Rappel de `architecture.md` §7 : **BEC servos séparé de la logique**. Les pics
de courant des servos font tomber un rail partagé.

### 4.2 Ce que ces exigences interdisent, concrètement

| Pratique interdite | Exigence violée |
|---|---|
| Un `switch` sur une liste de capteurs codée en dur | EX-03, EX-08 |
| Un seuil d'alerte écrit dans le code | EX-06 |
| Une trame de taille implicite, déduite du type | EX-01 |
| Le PC qui suppose que toutes les sources sont présentes | EX-08 |
| Le firmware qui émet un booléen « patinage » | EX-12 |
| Un décodeur PC réécrit à la main | EX-02, cf. [`stack.md`](stack.md) §3 |
| Une analyse qui ne tourne que sur le format courant | EX-09 |

### 4.3 Budget de croissance

| Ressource | Capacité | Phase A | Phase B | Phase C | Marge en fin de A |
|---|---|---|---|---|---|
| Charge cœur ① | 100 % | **~3 %** | ~6 % | ~12 % *(+ boucle 500 Hz)* | **97 %** |
| Débit de log | SDIO ≫ 1 Mo/s | **~32 ko/s** | ~53 ko/s | ~55 ko/s | ≫ 90 % |
| PSRAM (tampon) | 8 Mo | **330 ko / run** | 550 ko | 570 ko | **96 %** |
| Canal radio | 100 % | **~42 %** | ⚠️ GFSK requis | GFSK | **58 %** |
| **UART** | 3 | **1** | **3** | 3 | **2 libres** |
| Ports I²C / Qwiic | 2 | 1 | 2 | 2 | 1 libre |
| **GPIO libres de boot** | **4** | **0** | 2 *(Qwiic)* | ⚠️ **4** — il en manque une, §4.1c | **4 libres** |

> **Deux points tendent, et les deux sont traités.**
>
> **Le canal radio en phase B** : le SX1262 fait du GFSK jusqu'à 300 kbps,
> derrière l'interface EX-04 — et la puissance d'émission étant libre, la marge
> de liaison paie le surcoût de sensibilité (`materiel.md` §4.1b).
>
> **Les GPIO en phase C** : 2 disponibles pour 3 surfaces. Résolu par un
> contrôleur PWM sur Qwiic, qui apporte en prime la coupure matérielle des
> sorties (§4.1c).
>
> **L'archivage de la perception a supprimé le troisième point** : le compte
> d'UART tombe juste en phase B, sans RMT ni CAN.
>
> **Aucun de ces points n'exige de changer de carte.**

---

## 5. Interfaces — IF

| ID | Interface | Définition |
|---|---|---|
| **IF-01** | Véhicule ↔ Sol | Trames binaires typées, CRC16, 915 MHz. Définition unique : `firmware/commun/` |
| **IF-02** | Sol ↔ PC | USB CDC, trames encadrées (COBS) |
| **IF-03** | Véhicule ↔ PC | WiFi, HTTP, **mode STAND uniquement** |
| **IF-04** | Configuration véhicule | Fichier texte sur carte SD, protégé par CRC |
| **IF-04b** | **Configuration terrain** | Fichier texte sur carte SD, protégé par CRC, **indépendant du profil véhicule** (§2.9) |
| **IF-05** | Log | Fichier binaire, même vocabulaire de trames que IF-01 |
| **IF-06** | Exports PC | Colonnaire (analyse) et texte (dépannage) |
| **IF-07** | Opérateur ↔ carte | OLED + bouton |
| **IF-08** `B` | Véhicule ↔ récepteur, entrée pilote | Port de sortie dédié, **lecture seule** |
| **IF-09** `B` | Véhicule ↔ récepteur, télémétrie | Bus de télémétrie ⚠️ **protocole à confirmer** — i-BUS ou i-BUS2 selon le récepteur ([`materiel.md`](materiel.md) §5) |

---

## 6. Vérification

### 6.1 Ce qui se prouve sans matériel

| Classe | Moyen | Couverture |
|---|---|---|
| Protocole, CRC, bornes | tests unitaires natifs | EF-206, ENF-301 à 303, EX-01, EX-02 |
| Résistance à l'entrée hostile | **fuzzing** | ENF-304, EF-501, EF-505 |
| Modes dégradés | **injection des 13 défauts** via le simulateur | ENF-305, ENF-306 |
| Chaîne PC complète | simulateur de véhicule | tous les EF-6xx, 7xx, 8xx |
| Non-régression | **rejeu du corpus** | EX-09 |
| Extensibilité | démonstrations chronométrées | EX-03, EX-06, EX-11, EX-13 |

> **Plus de la moitié des exigences de ce CDC se vérifient avant l'arrivée des
> cartes.** C'est un choix d'architecture, pas une commodité.

### 6.2 Ce qui exige le matériel

| Classe | Moyen |
|---|---|
| Cadences, gigue, charge processeur, marges de pile | mesure sur carte |
| Latence bout en bout | horodatage croisé |
| Portée, taux de perte, désensibilisation | essai de terrain |
| Tenue à la vibration | premier run |
| Interfaces récepteur | banc, phase B |

### 6.3 Critère de clôture de la phase A

La phase A est close lorsque :

1. toutes les exigences `A` marquées **DOIT** sont vérifiées ;
2. le budget de croissance (§4.3) est mesuré, pas estimé ;
3. un run réel produit un rapport exploitable **le jour même** ;
4. les démonstrations d'extensibilité EX-03, EX-06, EX-11 sont passées.

---

## 7. Explicitement hors périmètre

| | Statut | Pourquoi |
|---|---|---|
| Actionnement des **gaz** ou de la **direction** | **jamais** | §1.2 — la règle qui prime sur tout |
| Conduite autonome | archivé | niveau 3, exige une chaîne de sécurité indépendante |
| RTK, double antenne, cap par moving baseline | archivé | |
| Détection d'obstacles — radar, lidar | **archivé** | libère le 4ᵉ UART, §1.3b |
| Parachute, étage Tier 0 | archivé | s'il revient, il est indépendant par construction |
| ~~Mesure de courant, modèle thermique I²t~~ | **rentré dans le périmètre** | le magnétomètre embarqué fournit le courant — EF-616 à EF-618 |
| Banc à rouleaux de démarrage | archivé | remplacé par le démarreur hybride |
| **Surfaces aérodynamiques actives** | **cible — phase C** | réservé par EX-15 à EX-17, pas réalisé |
| **Pilotage de l'ESC du démarreur** | **en retrait — §8.4** | question ouverte, dépend de la mécanique |
| **Équilibrage thermique des deux ESC** | **abandonné** | la température n'arrive qu'après le run, l'usage n'est pas compétitif. ⚠️ Contredit la « fonction n° 2 » du `README.md` racine, à mettre à jour |

---

## 8. Points ouverts

Ce CDC ne peut être figé tant que ces points ne sont pas tranchés.

### 8.1 Matériel

Voir [`materiel.md`](materiel.md) §7.

**Fermés** : double moteur sur arbre commun · pack 12S · rapport final 2 à 3 ·
récepteur INr4-GYB · 915 MHz sans contrainte de puissance · runs ≤ 1000 m.

**Restent** : **M4** Ø pneu réel · **M7** masse des véhicules. Le rapport final
exact (M3) devient **mesurable par le système lui-même** (`materiel.md` §3.2) et
cesse d'être bloquant. **M6 est fermé : les moteurs sont toujours 4 pôles**, soit
2 paires — `f_électrique = 2 × f_mécanique = 1 125 à 1 688 Hz`.

### 8.2 Logiciel

| # | Question | Impacte |
|---|---|---|
| L1 | ODR maximal réel du QMI8658 | EF-101, tout le §5.1 de `signaux.md` |
| L2 | Format exact des trames, champ par champ | EF-205, EF-206 |
| L3 | Seuils par défaut des détections | EF-401 à 406 |
| L4 | Définition de la ligne de départ / arrivée et des secteurs pour la touring | EF-608 |
| L5 | Masse des véhicules | EF-610 |

### 8.3 Documentation

Tranchée le 2026-08-02. Les bandeaux de statut sont posés sur
`docs/architecture.md`, `docs/perception-obstacles.md`, `docs/demarreur.md` et
`docs/demarreur-hybride.md`. Reste à répercuter les phases dans
`README.md` racine et `docs/BUILD.md`.

### 8.4 ⚠️ Commande du démarreur — question ouverte, volontairement

> **Décision du 2026-08-02 : le logiciel reste en retrait.** Il mesure et
> affiche, il ne commande pas. La question n'est pas tranchée parce qu'elle
> **dépend d'une conception mécanique qui n'est pas figée**, et parce que sur un
> véhicule de cette puissance la priorité est la sûreté et le manuel.

La bonne question est celle qui a été posée : **si la carte plante, il se passe
quoi ?** Voici la réponse par architecture, pour le jour où le sujet reviendra.

| Architecture de commande | Si la carte plante pendant l'engagement | Verdict |
|---|---|---|
| **Interrupteur manuel** + découpleur mécanique (E2 / E5 de `demarreur-hybride.md` §7) | **rien.** La carte n'est pas dans la boucle, le découplage est mécanique et automatique | ✅ le plus sûr |
| **Bouton sur la radio → voie RC dédiée → ESC du démarreur** | **rien non plus.** C'est le récepteur qui commande, la carte n'est nulle part dans le chemin | ✅ sûr **et** pratique |
| **La carte commande l'ESC du démarreur** | l'ESC reste au dernier ordre reçu, ou part en failsafe selon son réglage. **Si le dernier ordre était plein gaz, le démarreur continue** | ⚠️ exige un failsafe câblé et un armement physique |
| **Embrayage électronique commandé par la carte** | l'embrayage reste dans son dernier état. **S'il est engagé, le moteur charbon est entraîné à 20 000 tr/min** — le mode de défaillance que `demarreur-hybride.md` §7.2 décrit comme destructeur | ❌ le pire cas |
| **Déclenchement automatique** sur détection de calage | la carte devient un actionneur autonome sur un véhicule à 350 km/h | ❌ hors de tout périmètre acceptable |

**La deuxième ligne est celle qui mérite d'être creusée le moment venu** : un
bouton sur la NB4+ pilotant une voie RC dédiée donne le confort d'une commande à
distance **sans jamais mettre la carte dans le chemin**. C'est exactement le
motif que `docs/architecture.md` §2 employait pour l'abort manuel du Tier 0.

**Ce qui décidera, et qui n'est pas décidé :**

- [ ] Embrayage **mécanique** (roue libre, débrayage centrifuge) ou **électronique** ?
- [ ] Commande **manuelle au stand**, **bouton radio**, ou **automatique** ?
- [ ] Transition hybride → moteurs principaux : **manuelle** ou **automatique** ?
- [ ] Quel est l'état sûr du démarreur, et est-il atteint **sans logiciel** ?

Tant que la première case n'est pas cochée, les trois autres n'ont pas de sens.

**Ce que le logiciel fait dès la phase A, sans rien commander** : afficher le
régime moteur en direct, enregistrer, et **mesurer `f`** — le seuil d'accrochage
sensorless — par l'ordre vibratoire ([`materiel.md`](materiel.md) §3.2). C'est
l'instrument que `docs/demarreur.md` §5 réclamait, et il ne demande aucune
décision.

---

## 9. Historique

| Rév. | Date | Objet |
|---|---|---|
| A | 2026-08-02 | Création. Périmètre phase A board only. Intègre le matériel réel et l'exigence d'extensibilité. |
| B | 2026-08-02 | Double moteur sur arbre commun, rapport final 2-3, récepteur INr4-GYB, runs ≤ 1000 m, 915 MHz sans contrainte de puissance. Trois modes radio (EF-302). Détection de désynchro board only (EF-408b, EF-612b). Prédiction de vitesse de pointe (EF-612c). |
| C | 2026-08-02 | **Phases redéfinies** : A board only · B capteurs externes · **C aéro active**. Perception, RTK et Tier 0 archivés — le 4ᵉ UART n'est plus nécessaire. Règle de sûreté étendue à la phase C (§1.3c). **Réservation du chemin d'actionnement : EX-15 à EX-17**, dont l'estimateur causal en C partagé bord/PC. Contrainte GPIO identifiée (§4.1c). Commande du démarreur : en retrait, analyse consignée (§8.4). **Magnétomètre retourné en capteur de courant et moniteur de perturbation** (EF-109b/c, EF-615 à EF-618) — le modèle thermique I²t rentre dans le périmètre. |
| D | 2026-08-02 | **Gestion d'énergie à quatre états** (EF-250 à EF-259) : VEILLE à ~10 mA avec fix GNSS conservé, SOMMEIL à ~0,25 mA avec réveil sur mouvement. ⚠️ **EF-254 — aucune économie d'énergie en état ARMÉ**, sinon le pré-déclenchement est compromis. Auto-mesure de la consommation et autonomie restante. Inventaire complet des 116 fonctions dans [`baseline.md`](baseline.md). |
| E | 2026-08-02 | **Moteurs 4 pôles confirmés** → `f_élec = 1 125 à 1 688 Hz`, fermé. **Accéléromètre tranché à 4 kHz** (EF-101), repli 8 kHz documenté et sans conséquence. ⚠️ **EF-100 — conflit mousse / analyse d'ordres** : montage réversible obligatoire, tranché par essai comparatif. **Équilibrage thermique abandonné** (EF-808) — contredit la fonction n° 2 du README racine. Pas de pince ampèremétrique : étalonnage indirect, courant présenté en **relatif** (EF-619). Saturation du magnétomètre en cas nominal à 10-15 cm (EF-109b). |
| **G** | 2026-08-02 | **Audit adversarial des 20 fonctions non-établies — 13 évaluateurs indépendants, mandat de casser.** Trois erreurs trouvées dans mes propres documents : résolution spectrale fausse d'un facteur 4 · formule du champ magnétique fausse d'un facteur 12 à 25 (dipôle, pas conducteur isolé) · **l'indice ② de la détection de désynchro se réfutait lui-même** (« persiste » dans les deux colonnes). **Chaîne courant coupée** (EF-616 à EF-619) : étalonnage circulaire, le courant n'était que la puissance renommée. **Chaîne vibratoire mise en quarantaine** dans le nouveau **§2.10 — compartiment expérimental** (EF-950 à EF-962) : cloison unidirectionnelle vérifiée par test de graphe, préfixe `exp_`, aucune alerte, sortie `NaN` plutôt qu'un maximum de spectre. **§1.3a — le principe « board only » dans sa forme stricte**, qui interdit aussi la saisie manuelle d'une mesure externe. Quatre remplaçantes honnêtes : EF-612d encoche de puissance · EF-804b deltas sans conseil · EF-807b ratio vibratoire · EF-809b comparaison descriptive des départs. EF-606b : gel du recalage de cap pendant une dérive. EF-805 et EF-806 coupées. |
| **F** | 2026-08-02 | **Audit de cohérence — 15 défauts corrigés.** Nouveau **§2.9 — le terrain est un objet de configuration** (EF-901 à EF-908) : l'environnement est répété, stable et déclaré à l'avance, donc la détection de tours cesse d'être une heuristique. Conventions de projet ajoutées (§0.1) : **langue française partout**, **git initialisé**. EF-103 précisé — la cadence est tenue par le FIFO matériel, pas par la boucle logicielle ; EF-103b ajouté (dérive d'horloge capteur vs PPS). EF-602 clarifié : le magnétomètre n'entre **jamais** dans l'estimation d'attitude. EF-612b passé à **quatre** indices. EF-306b ajouté (configuration d'installation de référence, +26 dB). ENF-201b : exception UART en phase B, documentée. Doublons, ordre et chiffres du budget corrigés. |
