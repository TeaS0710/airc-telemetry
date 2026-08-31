# CDC-H — Cahier des charges logiciel AI_RC, **révision H**

**Delta sur la révision G · 5 août 2026 · état : proposé, non gelé**

> **Ce document ne remplace pas [`CDC.md`](CDC.md).** La révision G est datée,
> gelée, et c'est elle qui a servi à construire ce qui existe. Elle reste la
> référence de tout ce que H ne mentionne pas.
>
> **H se lit à côté de G, jamais à sa place.** Une exigence absente d'ici est
> inchangée. Une exigence citée ici l'est parce qu'elle change, qu'elle se
> dédouble, ou que sa priorité s'inverse — et le pourquoi est écrit à chaque
> fois.

**Conventions identiques à G** : `DOIT` / `DEVRAIT` / `PEUT` · phases `A` `B` `C`
· vérifications `T` test exécutable, `A` analyse, `I` inspection, `D`
démonstration.

**Numérotation** : en continuité des familles existantes. Aucun numéro de G
n'est réattribué. H ajoute **29 exigences** et en modifie ou dédouble **50**.

> **Cette proportion est le résultat, pas un objectif.** Un renversement de
> priorité qui aurait exigé quatre-vingts fonctions nouvelles aurait signifié
> qu'on avait mal compris la demande. Ce que H touche massivement, ce sont des
> **seuils, des domaines d'application et des hiérarchies d'affichage** ; les
> exigences réellement nouvelles se concentrent sur trois besoins que le
> speedrun n'avait **pas** — la durée, l'interruption comme régime nominal, et
> le moment plutôt que la performance.

---

## 1. Ce qui change, en une page

### 1.1 Le renversement

La révision G est écrite pour un cas : **une rafale de ~10,3 s sur 1000 m
déclarés**. Tout en découle — les cadences, les seuils, les modes de log, la
portée, la structure du rapport, et jusqu'à la décision que la géométrie du
terrain est toujours connue à l'avance.

La révision H déclare que **le cas premier est désormais le roulage de loisir** :
rouler tranquillement, sans terrain déclaré, sans objectif chronométré, pendant
des heures. Le speedrun et le circuit chronométré deviennent des cas **seconds,
intégralement conservés et intégralement exigibles**.

### 1.2 L'axe que G confond, et que H sépare

C'est le geste structurant de cette révision. G porte un seul champ,
`AircEnteteRun.profil_vehicule`, documenté « 0 = A speedrun, 1 = B touring ». Il
mélange deux choses qui ne sont pas la même :

| Axe | Ce qu'il décrit | Valeurs |
|---|---|---|
| **Profil véhicule** | des caractéristiques **physiques** : masse, Ø pneu, rapport final, nombre de moteurs | A · B |
| **Profil d'usage** | ce que le système **sert** : cadences de log, seuils, jeu d'alertes, modèle dynamique GNSS, hiérarchie d'affichage, analyses applicables | SPEEDRUN · CIRCUIT · **LOISIR** |

Les deux axes sont **orthogonaux** : le véhicule B sert CIRCUIT *et* LOISIR, et
le véhicule A roule en LOISIR (roulage de mise au point). **LOISIR est le profil
d'usage par défaut** — sous réserve de la question ouverte H3.

### 1.3 Les trois blocages durs — vérifiés dans le code, pas supposés

Aucun des trois n'est un manque de fonctionnalité. Ce sont trois **refus actifs**
du système existant.

| # | Blocage | Preuve | Levé par |
|---|---|---|---|
| **1** | **Sans terrain, on ne peut pas armer.** Donc pas de log du tout. | `etats.cpp:623` → `REFUS_TERRAIN_ABSENT` | EF-909 + EF-904a/b |
| **2** | **Même armé, aucun run ne démarre.** Le début de run exige **1,5 g longitudinal ET 3 m/s simultanés** — 1,5 g = 14,7 m/s², soit 0→100 km/h en 1,89 s. Une conduite de loisir ne franchit jamais ce seuil. Et ces quatre seuils sont des **constantes de compilation**, absentes du schéma de `config.cpp`. | `detections.cpp:295-298` | EF-218 |
| **3** | **Au-delà de 71,58 min, la datation est fausse.** L'horodatage de bloc est **relatif sur 32 bits** — `airc_trames.h:205` l'écrit lui-même : « ce qui borne un run à 71 minutes ». `AircPiedRun.duree_us` est aussi un `uint32`. Une session loisir dépasse cet horizon **par construction**. | `airc_trames.h:205-206`, `:282` | EF-212 + ENF-108 |

> **Conséquence à énoncer sans détour : aucune session loisir ne peut être
> enregistrée aujourd'hui.** Le blocage n°2 empêche même de commencer, et le
> speedrun ne l'a jamais rencontré parce qu'un run dure 10,3 s.

### 1.4 Ce que le renversement **n'implique pas**

Quatre blocs sont **hors périmètre de H**, et pas par omission :

| Bloc | Pourquoi il ne bouge pas |
|---|---|
| **§1.2 — la règle de sûreté** | ce n'est pas une mesure proportionnée à une énergie cinétique, c'est une propriété structurelle. Elle vaut identiquement à 40 et à 350 km/h |
| **ENF-401 à ENF-406 — non-interférence** | idem. Et la même carte repart sur le véhicule A : un couplage introduit « pour le loisir » ne se retire plus |
| **§1.3a — board only strict** | inchangé, y compris l'interdiction de saisir une mesure externe |
| **§2.10 — la cloison expérimentale, EF-950 à EF-962** | **reconduite mot pour mot.** Une valeur fausse présentée comme juste est aussi nuisible sur une promenade que sur un run — elle fait simplement décider sur du faux dans un contexte plus calme |

**Aucune des sept fonctions élaguées en G ne rouvre** (EF-616 à EF-619, EF-804,
EF-805, EF-806, EF-612b, EF-808). Le raisonnement est en §5.3 : **leurs motifs de
coupure sont métrologiques, pas sécuritaires.** Rouler moins vite n'en corrige
aucun, et en aggrave plusieurs.

### 1.5 Ce qui n'est **pas** le problème, contrairement à l'intuition

**L'autonomie de la carte en session n'est pas un blocage.** Mesure de
`baseline.md` §1.1 : ~110 mA en RUN sur 3000 mAh exploitables = **~27 h de RUN
continu**. Une session de 4 h consomme 440 mAh, **15 % du pack**.

Ce qui borne réellement une session loisir, dans l'ordre :

1. le **plafond protocolaire** de 71,58 min ;
2. le **volume de log** — 34,4 ko/s mesurés sur le corpus, soit **124 Mo/h**, et
   sa vidange, dont le seul moyen existant est le retrait de la carte (D13) ;
3. la **mémoire du PC à l'analyse** — 1,83 Mo de RAM par seconde de log mesurés
   au banc, soit **6,6 Go pour 1 h**. Le mur tombe vers **55 min** sur un
   portable de 8 Go.

L'autonomie qui pose réellement problème est celle de la **VEILLE entre les
sessions** : 89 mA mesurés contre 15 mA exigés par EF-251, soit **1,4 jour au
lieu de 12**. C'est là que l'effort d'énergie doit porter — pas dans la session.

### 1.6 Le piège que le renversement **crée**

Il faut le nommer en première page parce que c'est exactement le défaut que ce
projet combat, et parce qu'il naît du changement de priorité lui-même, pas d'un
bug.

> **EF-609 identifie `CdA` et `C_rr` ensemble sur une décélération en roue
> libre.** La traînée varie en `v²` : à 11 m/s elle vaut **78 fois moins** qu'à
> 97 m/s. En loisir, `C_rr` porte tout le signal et `CdA` n'a **presque aucun
> levier** — mais un ajustement à deux paramètres ne le dit pas. Il rend un
> `CdA` propre, stable d'une session à l'autre, et **faux**. Il alimente ensuite
> EF-610 et EF-612c.
>
> **Et le déclenchement est pire que ça.** `segment_roue_libre`
> (`rapport.py:1493-1516`) prend **la première paire de marques consécutives**
> pour un segment de roue libre. En loisir, la marque devient le seul repérage
> disponible : **deux signets posés pour se souvenir de deux virages
> produiraient une chaîne aérodynamique entière, propre, cohérente et fausse.**

Deux exigences ferment ce piège, et il faut les deux : **EF-216** (la marque est
typée — un signet ne peut pas être lu comme une borne de segment) et **EF-621**
(le PC refuse de publier un paramètre dont le levier est insuffisant, plutôt que
d'en publier une valeur ajustée).

---

## 2. Les trois profils d'usage

| | **SPEEDRUN** | **CIRCUIT** | **LOISIR** *(défaut)* |
|---|---|---|---|
| **Véhicule typique** | A | B | B, et A en mise au point |
| **Ce qu'on en attend** | vitesse de pointe, profil d'accélération | temps au tour, où le temps se perd | rouler, et pouvoir **revoir** ce qui s'est passé |
| **Vitesse de travail** | 97 m/s visés | 28 – 42 m/s | 5 – 15 m/s |
| **Durée** | **10,3 s** de run | quelques minutes par run | **plusieurs heures** de session |
| **Unité d'enregistrement** | le **run** | le **run** | la **SESSION**, segmentée (EF-212) |
| **Mode de log** | **RAFALE** (PSRAM) | **CONTINU** | **CONTINU**, deux cadences (EF-214). RAFALE **interdit** |
| **Terrain** | `ligne droite` déclaré, obligatoire | `circuit` déclaré, obligatoire | **`libre`** — géométrie applicable **après** (EF-812) |
| **Affichage dominant** | vitesse | **delta-time** (EF-710) | **état d'enregistrement + durée restante**, puis vitesse (EF-711) |
| **Delta-time** | run à run | tour à tour | **absent, et il dit pourquoi** |
| **Mode radio** | CLASSIQUE (500 m) | CLASSIQUE (500 m) | **PROXIMITÉ** (300 m, EF-312) |
| **Latence d'alerte** | ≤ 50 ms p95 | ≤ 50 ms p95 | **≤ 50 ms p95 — inchangée** |
| **Cadence d'état** | ≥ 25 Hz | ≥ 25 Hz | ≥ 5 Hz, ≤ 150 ms p95 |
| **Modèle dyn. GNSS** | Airborne < 4 g | terrestre contraint | terrestre contraint |
| **PC** | au stand, à 2 m | au stand | **absent** — outil d'après-session (EF-506) |
| **Alertes dominantes** | impact, tonneau, écrêtage, lien | dérive, sortie de couloir, delta-time | **lien, autonomie, place restante, rayon d'action** |
| **Volume de log** | ~350 ko / run | 124 Mo/h | **~59 Mo/h** grâce à EF-214 |

> **Ce tableau est le cœur d'EX-18.** Chacune de ces lignes est une valeur que
> le profil d'usage sélectionne à lui seul, en configuration. Ajouter un
> quatrième profil doit se réduire à un fichier.

---

## 3. Exigences nouvelles

### 3.1 Enregistrement de session — EF-21x

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-212** | A | **Segmentation de session.** En profils LOISIR et CIRCUIT, le journal **DOIT** être segmenté en fichiers de durée bornée, chaque segment portant un en-tête complet (EF-205) et un pied (EF-208). La borne **DOIT** être strictement inférieure à l'horizon de l'horodatage relatif 32 bits. | Session simulée de 4 h : ≥ 8 segments, **aucun** dont la durée dépasse la borne configurée, et **aucun** `t0_us` de bloc supérieur à 2³² µs. Valeur proposée : **30 min** (H2) | T |
| **EF-213** | A | **Continuité de session.** Chaque segment **DOIT** porter un **identifiant de session** stable (horodatage RTC d'ouverture + compteur), **préservé à travers une coupure d'alimentation**. Deux segments qui ne peuvent pas être rattachés à la même session **DOIVENT** être présentés comme deux sessions distinctes, **jamais concaténés par proximité temporelle**. | 8 segments dont un après coupure franche : le PC reconstitue **1** session. Deux sessions écrites à 4 min d'intervalle avec des identifiants différents : le PC en publie **2**, jamais 1 | T |
| **EF-214** | A | **Journalisation à deux cadences.** En profil LOISIR, le journal **DOIT** écrire un flux inertiel continu **décimé**, et conserver la **pleine cadence** sur des fenêtres bornées autour : de chaque événement détecté (EF-401 à EF-406), de chaque marque (EF-216), et des 10 s précédant le déclenchement (EF-203). Les deux flux **DOIVENT** porter leur cadence réelle (EF-101c) et être distinguables à la lecture. ⚠️ **L'ACQUISITION reste à 4 kHz** : c'est la journalisation qui décime, jamais le capteur | Session de 4 h : débit moyen ≤ 20 ko/s **et** chaque événement détecté porte une fenêtre à 4 kHz d'au moins 10 s en amont. Un impact injecté sur une marche d'un seul échantillon **DOIT** ressortir à son amplitude exacte | T |
| **EF-215** | A | **Durée d'enregistrement restante.** Le système **DOIT** publier une durée d'enregistrement restante estimée, en minutes, calculée depuis l'espace libre **et le débit réel mesuré du segment courant**, affichée sur l'OLED, sur la station sol et sur le dashboard. Si le débit réel n'est pas encore établi, la grandeur **DOIT** être déclarée indisponible **avec sa raison**, jamais estimée depuis un débit nominal | Carte remplie à 90 % : la valeur publiée est à ± 10 % de la durée réellement atteinte. Dans les 30 premières secondes d'un segment : `indisponible` avec motif non vide | T |
| **EF-216** | A | **La marque est un objet de premier rang.** Une marque **DOIT** être un objet **typé**, **numéroté** dans la session, et **doublement daté** — instant de la pression (à la source) et instant de réception à bord, **l'écart étant publié à côté**. Types minimaux : `NEUTRE` · `DEBUT_SEGMENT` · `FIN_SEGMENT`. Elle **DOIT** être posable depuis la station sol (EF-308) **et depuis le bouton de la carte** (IF-07), et **confirmée par un retour immédiat** (bip sol et OLED). ⚠️ Aucune analyse **NE DOIT** interpréter une marque `NEUTRE` comme une borne de segment | Un run portant **deux marques `NEUTRE`** produit `CdA` **absent avec motif**, jamais une valeur. Une marque posée sans station sol est journalisée avec sa source et un écart de datation nul | T + D |
| **EF-217** | A | **Marques automatiques sur événement.** En profil LOISIR, tout événement de détection (impact EF-401, décollage EF-403, tonneau EF-402) **DOIT** engendrer automatiquement une marque au sens d'EF-216, de type `NEUTRE`, marquée « automatique » | Log contenant 5 événements : 5 marques automatiques, distinguables des marques opérateur, et **aucune** consommée comme borne de roue libre | T |
| **EF-218** | A | **Les seuils de début et de fin de run sont des données.** `seuil_debut_accel_mg`, `seuil_debut_vitesse_mms`, `seuil_fin_vitesse_mms` et `duree_fin_us` **DOIVENT** devenir des clés de la section `[detections]` du fichier de configuration véhicule, lues et validées comme les clés déjà présentes, **modifiables sans reflash** (EX-11). Un jeu de valeurs par défaut distinct **DOIT** exister par profil d'usage | Trace de conduite tranquille (pointe à 12 m/s, accélération max 0,4 g) rejouée en profil LOISIR : **au moins un** `AIRC_EVT_DEBUT_RUN` émis. La même trace en profil SPEEDRUN : **aucun**. Modification des quatre valeurs sans recompilation | T + I |

### 3.2 Liaison — EF-312

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-312** | A | **Mode radio PROXIMITÉ.** Un quatrième mode **DOIT** exister : SF7/BW500, puissance bornée **0 à +14 dBm**, état à ≥ 5 Hz, trame lente à ≥ 1 Hz, portée de recette **300 m**. Il **DOIT** être le mode par défaut du profil LOISIR | Occupation de canal **< 15 %** au banc (`test_radio.cpp`), contre 47,55 % mesurés en CLASSIQUE. Consommation radio calculée ≤ 12 mA. 300 m tenus à ≤ 5 % de perte en installation de référence | T + D |

> **Justification chiffrée.** En CLASSIQUE le SX1262 consomme ~32 mA sur les
> ~110 mA de la carte et occupe **47,55 %** du canal (`test_radio.cpp`, 46
> vérifications). Sur une session de 4 h, c'est le premier poste d'énergie
> réductible. Et sous 15 % d'occupation, le multi-véhicule cesse d'être exclu par
> le budget — voir H7.

### 3.3 Détection — EF-414

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-414** | A | **Marge minimale au seuil, et règles non exercées.** Le rapport **DOIT** publier, pour chaque règle de détection et d'alerte **active dans le profil courant**, la marge minimale atteinte entre la grandeur observée et son seuil. Une règle dont la grandeur est restée **au-delà de 50 % du seuil** sur toute la session **DOIT** être déclarée **NON EXERCÉE**, nommément | Session loisir rejouée : `survitesse` et `tonneau` apparaissent nommément comme NON EXERCÉES, avec leur marge minimale chiffrée. Aucune règle active n'est absente du tableau | T |

> **C'est la réponse générale à « une alerte qui ne se déclenche jamais n'existe
> pas ».** Plutôt que de deviner des seuils loisir, on rend visible et chiffrable
> le fait qu'une règle dort. **Cette exigence transforme un silence en donnée** —
> et c'est elle qui permettra d'établir les seuils sur les trois premières
> sessions réelles au lieu de les fixer au jugement (H9).

### 3.4 Station sol — EF-506

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-506** | A | **La station sol suffit.** En profil LOISIR, une session complète **DOIT** être réalisable **sans PC** : démarrage et arrêt de session, armement, pose de marque, lecture de l'état, de l'autonomie restante (EF-256) et de la durée d'enregistrement restante (EF-215), et alerte sonore | Session de 30 min menée de bout en bout, PC débranché, et log exploitable à la relecture | D |

### 3.5 PC — physique — EF-621

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-621** | A | **Refus d'ajuster un paramètre sans levier.** Lorsqu'une identification ajuste **plusieurs paramètres sur un même segment**, le PC **DOIT** publier le **levier** de chacun — part de la variance expliquée — et **DOIT REFUSER** de publier un paramètre dont le levier est sous un seuil déclaré, **en le nommant et en donnant sa raison**, plutôt que d'en publier une valeur ajustée | Décélération synthétique à 11 m/s : `CdA` **absent**, motif « levier insuffisant : 1,3 % de la variance », `C_rr` publié avec son intervalle. La même à 90 m/s : les deux publiés | T |

> Même discipline qu'EF-957 — publier `NaN` plutôt que le maximum d'un spectre —
> transposée de l'analyse spectrale à l'identification paramétrique.

### 3.6 PC — alertes et dashboard — EF-71x

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-711** | A | **Ce qui domine l'affichage en profil LOISIR.** L'affichage dominant **DOIT** être l'**état d'enregistrement** (actif / inactif) et la **durée d'enregistrement restante** (EF-215) ; la **vitesse** vient ensuite. L'affichage permanent **DOIT** porter en plus : temps roulé cumulé, distance parcourue **par intégration de la vitesse Doppler** (jamais des positions), nombre de marques posées, et distance au point de départ (EF-912). Le **delta-time NE DOIT PAS** occuper la place dominante : son bloc **DOIT** rester présent, **vide, et porter son motif en clair**. ⚠️ **Aucune grandeur substitutive NE DOIT occuper la place par défaut d'une autre** — une case vide qui dit pourquoi est le comportement exigé, un chiffre de remplissage est refusé | `profil_dominant == "enregistrement"` en LOISIR ; `delta_time.validite == "indisponible"` avec motif non vide ; les quatre compteurs présents et portant chacun son indicateur de validité (EF-613) | T + D |
| **EF-712** | A | **Chaque règle d'alerte porte son domaine de profil.** Toute règle du fichier d'alertes **DOIT** déclarer les profils d'usage où elle s'applique, au même titre qu'elle déclare déjà ses états (clé `etats`, EF-703). **Une règle sans domaine de profil DOIT être refusée au chargement** | `config/alertes.cfg` amputé d'une clé `profils` : le moteur refuse de démarrer et nomme la règle fautive. `log_non_arme` ne se déclenche pas à 10 m/s en LOISIR | I + T |

> **Pourquoi EF-712 n'est pas cosmétique.** Trois règles réelles de
> `config/alertes.cfg`, aujourd'hui globales : `survitesse` se déclenche à
> **105 m/s** — jamais en loisir ; `tonneau` à **400 °/s** alors qu'un
> tête-à-queue à 30 km/h sur 2 m de rayon donne **240 °/s** — jamais non plus ;
> et `log_non_arme` se déclenche à **8 m/s sans armement**, soit **la vitesse de
> croisière ordinaire du loisir** — donc en continu. Silence d'un côté, bruit de
> l'autre, avec le même fichier.

### 3.7 PC — analyse et restitution — EF-81x

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-810** | A | **Rapport de SESSION.** Le PC **DOIT** introduire un objet **SESSION** — groupe ordonné de segments partageant le même identifiant de session (EF-213) — et produire un rapport de session, **structuré sur le profil d'usage** et non sur le type de terrain. Le rapport LOISIR **DOIT** répondre à : combien de temps ai-je roulé et où · quelle a été la répartition des vitesses · quels moments ai-je marqués · quels événements ont été détectés · **le système a-t-il tout enregistré, et sinon ce qui manque et pourquoi** · combien d'énergie et de place ont été consommées. ⚠️ Il **NE DOIT** présenter ni classement, ni meilleur temps, ni écart à un objectif, ni tour théorique optimal, **sauf demande explicite** | Session de 4 h en 8 segments : **un** rapport, les six questions répondues, aucun temps aux jalons 100/400/1000 m, aucune vitesse de pointe présentée comme une performance | T + D |
| **EF-811** | A | **Extraction d'un moment, à coût borné.** Le PC **DOIT** restituer l'extrait correspondant à une marque **sans charger la session entière** | **Chronométré : extraire et tracer 60 s au sein d'une session de 4 h en ≤ 5 s**, avec un pic mémoire ≤ 500 Mo | D |
| **EF-812** | A | **Application rétroactive d'un terrain.** Le PC **DOIT** appliquer un terrain à une session **déjà enregistrée** et produire a posteriori le découpage en tours, les secteurs et le delta-time, **sans que le terrain ait été connu du véhicule au moment de l'enregistrement** | Un log enregistré en terrain `libre`, plus un terrain `circuit` déclaré après coup : tours, secteurs et delta-time produits, et **identiques** à ceux d'un log du même trajet enregistré avec ce terrain chargé | T |

> **EF-812 est l'exigence qui lève le blocage n°1.** Combinée à EF-907 (création
> de terrain à partir d'un log), elle rend l'ordre naturel : **on roule d'abord,
> on déclare la géométrie ensuite, et seulement si on la veut.** Le principe de G
> — jamais d'heuristique de trajectoire, toujours une géométrie déclarée — est
> **préservé intact** : ce qui change, c'est le **moment** où la géométrie
> arrive, pas sa nature.

### 3.8 Le terrain — EF-9xx

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-909** | A | **Le terrain libre est un état déclaré.** Le fichier de terrain **DOIT** admettre un troisième `type` : **`libre`** — identité, version, altitude de référence et CRC, mais **aucune géométrie**. En profil LOISIR, l'absence de géométrie **DOIT** être inscrite dans l'en-tête comme la valeur explicite `libre`, **jamais comme un champ vide ou une empreinte nulle**. ⚠️ Un fichier `libre` est **livré par défaut** : rien n'est à déclarer pour rouler | Armement accepté sur `terrain-LIBRE.cfg`. `crc_terrain` **non nul** dans l'en-tête. Un en-tête à `crc_terrain = 0` reste un **défaut** et interdit toute comparaison | I + T |
| **EF-910** | A | **La provenance d'un terrain est scellée.** Tout terrain issu de l'outil EF-907 **DOIT** porter dans sa **forme canonique** — celle que scelle le CRC32, donc hors commentaire — une clé `origine` de `[identite]`, à deux valeurs : `deduit` ou `declare`. Un fichier antérieur sans cette clé **DOIT** être lu comme `declare` | Une proposition écrite par `ecrire_proposition` puis rechargée porte `origine = deduit`. Modifier la clé change le CRC. Un fichier de G se charge sans anomalie bloquante | I + T |
| **EF-911** | A | **Un terrain déduit ne sert jamais en direct.** Un terrain `origine = deduit` **NE DOIT** ni autoriser l'armement, ni alimenter le delta-time live, ni le geofence, ni servir de source de fin de run — **usage réservé à l'analyse a posteriori**. Toute grandeur calculée dessus **DOIT** porter un libellé distinct (« tour déduit ») et **ne jamais être comparée** à une grandeur issue d'un terrain déclaré. Sa **promotion** en `declare` **DOIT** exiger un geste explicite qui re-signe le fichier, et l'opérateur **DOIT** être averti au moment de la promotion que le `crc_terrain` des runs antérieurs cessera de correspondre | Armement refusé sur `origine = deduit`, avec un motif dédié. Le rapport porte la réserve **en tête de section**, pas en note. La promotion affiche l'avertissement avant d'écrire | T + D |
| **EF-912** | A | **Rayon d'action.** En profil LOISIR, le système **DOIT** lever une alerte CAUTION lorsque la distance au **point de départ de la session** dépasse un rayon configurable, et **DOIT** publier cette distance en permanence | Trajectoire s'éloignant à 320 m avec un rayon déclaré à 300 m : une CAUTION, une seule, et la distance affichée en continu | T |

> **EF-912 rend à EF-908 son utilité opérationnelle** là où le couloir déclaré
> n'existe pas — ne pas perdre la voiture, rester dans la portée radio — et il ne
> demande **aucune géométrie** : le point de départ est mesuré au démarrage de
> session, le rayon est un seul nombre.

### 3.9 Compartiment expérimental — EF-963

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **EF-963** | **exp** | **Le loisir est le banc de promotion, pas une dispense.** En profil LOISIR, le PC **DOIT** identifier et archiver les segments de **vitesse quasi stationnaire** (variation ≤ 2 % pendant ≥ 10 s) comme candidats au corpus de preuve d'EF-961. ⚠️ Cette exigence **NE MODIFIE NI N'ASSOUPLIT EF-950 à EF-962** : elle alimente le dossier de promotion, elle ne le remplace pas | Session loisir : ≥ 10 segments archivés avec leur durée et leur variation. **Aucune** sortie `exp_` ne perd son préfixe, ne lève d'alerte, ni n'entre dans une grandeur établie — `test_cloison.py` reste à 0 violation | T |

> **La seule chose que le loisir desserre vraiment est physique.** La borne de
> chirp d'EF-959 dit que la résolution est bornée par `√(df/dt)`. En speedrun,
> `a ≈ 9,7 m/s²` donne `df/dt ≈ 28 Hz/s` sur l'ordre de roue, soit un plancher de
> **~5,3 Hz**. En croisière quasi stationnaire, `df/dt → 0` et la limite redevient
> `1/T`, soit **0,1 Hz sur 10 s** — un facteur 50. **C'est un desserrement de la
> physique, pas de la vigilance :** la promotion reste une décision explicite
> (EF-961, EF-962), jamais un glissement.

### 3.10 Non fonctionnel — ENF

| ID | Ph. | Exigence | Critère de recette | Vérif. |
|---|---|---|---|---|
| **ENF-108** | A | **Horizon de fonctionnement continu.** Toute représentation de temps et tout compteur **DOIVENT** être dimensionnés pour **≥ 24 h** de fonctionnement continu sans débordement non rattrapable, **ou bien** leur horizon **DOIT** être déclaré au CDC et respecté par une politique de segmentation (EF-212) | Banc à base de temps avancée rapidement : **aucun** compteur ne produit une valeur non monotone ou négative sur 24 h simulées. Les trois horizons connus — `t0_us` de bloc (32 bits), `AircPiedRun.duree_us` (uint32), numéro de séquence (16 bits) — sont **déclarés et couverts** | A + T |
| **ENF-203** | A | **L'empreinte mémoire de l'analyse est bornée indépendamment de la durée du log**, et la borne **DOIT** être déclarée et vérifiée | Banc mémoire rejoué sur un log de **4 h** : pic **sous la borne déclarée**, et **sans croissance** avec la durée au-delà d'un segment | T |
| **ENF-309** | A | **Essai d'endurance.** Le firmware véhicule, le firmware sol **et** la chaîne PC **DOIVENT** soutenir une session de **≥ 4 h** sans croissance de la mémoire occupée, sans réinitialisation par chien de garde, sans perte de trame attribuable à la durée, et sans dégradation de la latence | 4 h continues : mémoire libre stable à ± 5 % entre `t = 30 min` et `t = 4 h` sur les trois programmes ; 0 réinitialisation ; latence p95 identique au premier et au dernier quart d'heure | T |
| **ENF-310** | A | **Reprise après coupure en cours de session.** Une coupure d'alimentation **NE DOIT** faire perdre **au plus que le dernier bloc non écrit**, et le PC **DOIT** exploiter le segment tronqué sans erreur | Coupure franche injectée à mi-bloc : perte ≤ 1 bloc, `fin_normale = 0` correctement posé au redémarrage, et le PC produit un rapport de session complet à partir des segments dont un tronqué | T |

> **ENF-309 est, pour la durée, ce que le fuzzing d'ENF-304 est pour l'entrée
> hostile.** Précédent vécu qui la justifie : le défaut **D12** était un cycle de
> références dans `protocole.Analyseur` — invisible sur un run de 10 s, fatal
> sur 4 h.
>
> **ENF-203 est le vrai mur, et ce n'est pas le temps de calcul.** Mesure du banc
> (`phase-0.md` §1.3) : pic de **+1 095 Mo** pour un log de 600 s, soit **1,83 Mo
> de RAM par seconde de log** — et cette mesure ne couvre que décodage + fusion +
> dynamique. Extrapolation : 6,6 Go à 1 h, 13,2 Go à 2 h. Sur un portable de 8 Go
> (~6 Go réellement disponibles), le mur tombe vers **55 min**. En face, le temps
> d'attente : 0,0315 s d'analyse par seconde de log mesurés, soit **~7 min 30 pour
> 4 h** — désagréable, pas rédhibitoire. **Le mur mémoire arrive quatre fois plus
> tôt que le mur d'attente.**

### 3.11 Extensibilité — EX

| ID | Exigence | Critère de recette | Vérif. |
|---|---|---|---|
| **EX-18** | **Le profil d'usage est une donnée.** Le profil d'usage **DOIT** être une clé de configuration, portée dans l'en-tête de run **distinctement du profil véhicule**, et **DOIT** sélectionner à lui seul : cadences de journalisation, mode de log, modèle dynamique GNSS, seuils de détection, jeu de règles d'alerte applicables, hiérarchie d'affichage et liste des analyses applicables | **Ajouter un quatrième profil d'usage en < 1 h, sans recompilation ni reflash** | D |
| **EX-19** | **Le PC déduit de l'en-tête les analyses applicables, et nomme celles qui ne le sont pas avec leur raison.** Et il **NE DOIT** exister **qu'un seul chemin d'analyse** : l'inapplicabilité se **déclare**, elle ne se **branche** pas | Log en terrain `libre` : EF-608, EF-802, EF-803, EF-804b, EF-612c et EF-809b **nommées** inapplicables avec un motif distinct chacune. Et **aucun** `if profil ==` ni `if terrain_libre` dans `analyse/dynamique.py`, `analyse/physique.py`, `analyse/fusion.py` — vérifié par un test de cloison sur le modèle de `pc/test_cloison.py` | T + I |
| **EX-20** | **Le corpus couvre le régime loisir.** Le corpus d'EX-09 **DOIT** contenir au moins : un cas de **session dépassant 71,58 min** (donc au moins un débordement d'horodatage et une segmentation), un cas de **coupure d'alimentation en cours de session**, et un cas de **terrain `libre`** | `sim/replay.py` : les trois cas présents et rejoués **sans écart**. Les 12 cas actuels sont tous courts — aujourd'hui **rien** dans la non-régression ne couvre le régime qui devient prioritaire | T |

> **Pourquoi EX-19 interdit le second chemin.** Deux chemins divergeraient, et
> l'un des deux serait toujours moins testé que l'autre. C'est le mécanisme
> classique par lequel une grandeur devient fausse dans un mode et juste dans
> l'autre, sans que rien ne le signale.

### 3.12 Interfaces — IF-10

| ID | Interface | Définition | Vérif. |
|---|---|---|---|
| **IF-10** | **IHM embarquée autonome** | L'ensemble OLED + bouton (IF-07) et l'affichage de la station sol (EF-503) **DOIVENT** permettre, **sans PC** : démarrer et arrêter une session, poser une marque, lire l'état système, l'autonomie restante et la durée d'enregistrement restante. Conséquence directe d'EF-506 | D |

---

## 4. Exigences modifiées

> Chaque ligne : **l'ancienne** · **la nouvelle** · **pourquoi**. Une exigence
> « dédoublée par profil » reste **inchangée** dans les profils non cités.

### 4.1 Le terrain — la modification qui débloque

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **§2.9 en tête** | « l'environnement d'usage est répété, stable, connu, et **déclaré à l'avance** » | reste vrai **en SPEEDRUN et CIRCUIT**. Formulation H : **le système n'a jamais à DÉCOUVRIR une géométrie ; il peut en RECEVOIR une, avant ou après le roulage** | la détection de tours reste non heuristique dans tous les cas — elle est simplement **inapplicable** sans géométrie, et le dit (EX-19) |
| **EF-904** | « refuser d'armer si aucun terrain n'est chargé, **ou** si la position est hors du terrain déclaré » | **EF-904a** *(inchangée)* : terrain chargé + position hors terrain ⇒ refus. **EF-904b** : l'absence de **géométrie** refuse l'armement en SPEEDRUN et CIRCUIT, et **l'autorise** sur un terrain de type `libre` (EF-909). Un **nouveau motif de refus** couvre le cas EF-911 | la justification de G — « un run enregistré sur le mauvais terrain est un run perdu » — **suppose qu'on compare**. En loisir on ne compare rien : la protection ne protège contre aucune perte réelle, et son coût est absolu — elle **interdit purement et simplement l'usage** |
| **EF-905** | le terrain actif figure dans l'en-tête avec son empreinte | ajout : un terrain `libre` produit un `crc_terrain` **non nul** comme tout autre. **Un `crc_terrain` nul signifie ABSENCE et interdit toute comparaison.** Un champ absent reste un défaut | sans cette précision, `Terrain.correspond_a_entete` (`terrain.py:619`, `crc_log != 0 and …`) rendrait **False** pour tous les runs libres, et deux runs de la même session cesseraient d'être comparables **en silence** |
| **EF-907** | outil de création de terrain à partir d'un log | **texte inchangé, rôle promu.** En G c'était une commodité de mise en route ; en H c'est **la moitié du mécanisme qui rend le loisir possible**, avec EF-812 | — |
| **EF-908** | franchissement de couloir ⇒ CAUTION | **dédoublée.** SPEEDRUN et CIRCUIT : inchangée. LOISIR : **sans objet** faute de couloir, **remplacée par EF-912** | même service — ne pas perdre la voiture — sans exiger la moindre géométrie |
| **EF-608** | découpage en tours et delta-time sur géométrie déclarée | ajout : sur un terrain `libre`, **aucun découpage n'est produit et l'absence DOIT être motivée là où le découpage aurait été affiché** | le code fait **déjà** exactement cela (`rapport.py:3196`) : l'exigence rattrape le code, elle ne le contredit pas |

### 4.2 Enregistrement et acquisition

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **EF-201** | mode RAFALE : run de ≥ 30 s sans écriture SD | **dédoublée.** Disponible en SPEEDRUN. **INTERDIT en LOISIR** : le système **DOIT refuser d'armer** en RAFALE si le profil d'usage est LOISIR | 8 Mo de PSRAM contiennent **~4 min** à 34 ko/s. Le proposer pour une session de plusieurs heures, c'est offrir **une perte silencieuse des données les plus anciennes** |
| **EF-202** | mode CONTINU : sans perte pendant **≥ 30 min** | **≥ 4 h**, en segments bornés (EF-212), vérifié par un **essai d'endurance réel** (ENF-309), pas par extrapolation d'un essai de 30 min | 30 min était la borne d'un profil touring « de plusieurs minutes » |
| **EF-204** | détection automatique de début et de fin de run | **dédoublée.** SPEEDRUN, CIRCUIT : inchangée. **LOISIR** : l'unité d'enregistrement est la **SESSION**. Les seuils dynamiques **NE DOIVENT PLUS ouvrir ni fermer de fichier** ; ils produisent des **événements de début et de fin de SÉQUENCE DE ROULAGE**, horodatés, exploités à l'analyse | le loisir est fait d'arrêts fréquents. La fin de run est déclarée sous 2 m/s tenus 3 s : appliquée telle quelle, une session de 4 h se découperait en **des centaines de micro-runs**, chacun avec son en-tête, son pied et son ouverture de fichier |
| **EF-205** | en-tête de run : liste de G | **ajout** : profil d'usage *(distinct du profil véhicule)* · identifiant de session (EF-213) · numéro de segment · valeur `libre` du terrain. ⚠️ **Contrainte EX-02** : la règle d'évolution de `airc_trames.h` **interdit de faire grossir `AircEnteteRun`**. Ces champs passent par un **type de trame nouveau**, émis juste après l'en-tête, sur le modèle exact d'`AircIncert` | précédent chiffré **D9** : l'ajout de huit compteurs dans `AircPiedRun` a fait tomber le rejeu du corpus à **1 cas sur 12**. Voir **H1** |
| **EF-101** | accéléromètre ≥ 4 kHz | **INCHANGÉE dans tous les profils.** C'est **EF-214** qui décime la **journalisation**, jamais l'acquisition | arbitrage explicite de H, contre la solution intuitive. Décimer le **capteur** ferait exactement ce qu'**ENF-303** interdit — « un impact réel est une marche d'un seul échantillon » — et sous-mesurerait l'amplitude des impacts, **précisément les événements que le loisir veut capturer**. Décimer le **journal** en gardant les fenêtres pleine cadence issues du tampon tournant (EF-203) donne le même gain de volume **sans aucun risque de sous-mesure**, et sans toucher à EF-254 |
| **EF-104** | modèle dynamique GNSS **« Airborne < 4 g »** | **dédoublée.** SPEEDRUN : inchangée. CIRCUIT et LOISIR : **un modèle terrestre contraint** (H5). L'exigence de **relecture et de journalisation** reste inchangée | « Airborne < 4 g » est le modèle **le plus permissif** de la gamme u-blox : il filtre le moins. À 11 m/s avec des accélérations sous 1,5 g, il **maximise le bruit** de position et de vitesse — ce qui dégrade directement le rayon d'action (EF-912), le découpage a posteriori (EF-812) et l'ancrage de l'EKF |
| **EF-109c** | offset de champ à courant nul **avant chaque run** | LOISIR : **au moins un relevé par session**, plus une réestimation **opportuniste** sur chaque immobilité détectée ≥ 30 s, chacune journalisée | en loisir il n'y a pas d'« avant chaque run » : il y a une session continue avec des arrêts non cérémonieux. Une exigence qui suppose un rituel de stand **serait contournée** |
| **EF-210** | calibration au repos réalisable au stand | idem : obligatoire au **démarrage de session**, réestimation **opportuniste sur immobilité**, journalisée | même raison |
| **EF-408c** | spectre brut journalisé, sans condition | **dédoublée.** SPEEDRUN, CIRCUIT : **DOIT**. LOISIR : **configurable, par défaut inactif**, l'en-tête déclarant l'état (EX-08 gère l'absence sans erreur). ⚠️ Il **DOIT** rester activable à la demande | ~4 ko/s, soit **57 Mo sur 4 h**, pour alimenter une chaîne en quarantaine dont **aucune fonction établie ne dépend**. Mais il redevient précieux pour instruire **EF-963** — d'où « activable », pas « supprimé » |

### 4.3 Énergie

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **EF-254** | ⚠️ **aucune économie d'énergie en état ARMÉ** | **INCHANGÉE, dans les trois profils.** Le `static_assert(politiques_coherentes())` d'`etats.cpp` **n'est pas touché** | **arbitrage explicite de H.** La relâcher pour le loisir avait été envisagé ; le gain réel est nul : 4 h de session coûtent 440 mAh sur 3000, soit **15 % du pack**. Le vrai coût d'une immobilité prolongée est le **volume de log**, et EF-214 le traite entièrement. On ne troque pas l'une des rares propriétés **prouvées à la compilation** contre 15 % d'un pack |
| **EF-251** | VEILLE ≤ 15 mA après 2 min | **texte inchangé, priorité renversée** : de confort à **exigence portante** | le loisir est fait d'attentes : la VEILLE devient l'état **dominant** d'une journée. Mesuré : **89 mA au lieu de 15**, soit 1,4 jour au lieu de 12 (D10). Les leviers (a) GNSS power-save et (b) cœur ralenti de `baseline.md` §1.2bis ramènent à **~23 mA, ~5,4 jours** — **c'est là que l'effort d'énergie doit porter**, et non sur le SOMMEIL (état retiré, D4) |
| **EF-256 / EF-257** | autonomie restante estimée et alerte CAUTION | **texte inchangé, disponibilité à trancher (H10)** | elles deviennent des grandeurs de premier rang (EF-711) alors qu'elles ne **rendent rien** aujourd'hui : l'état de charge initial ne se lit que sous 30 mA de courant de repos, le firmware ne descend jamais sous ~88 mA, et `axp2101.cpp` pose `courant_batterie_ma` à 0 en toutes circonstances. Le comportement est **sain** — aucun pourcentage inventé — mais la fonction est vide |
| **EF-258** | l'OLED **DOIT** être éteint hors du mode STAND actif | **dédoublée.** SPEEDRUN, CIRCUIT : inchangée. LOISIR : **rallumable à la demande** (bouton), extinction automatique après un délai configurable | en loisir l'OLED n'est plus un accessoire de stand mais un **élément de l'interface principale** (EF-506, IF-10). Coût : 15 mA pendant quelques secondes, contre une session entière pilotée à l'aveugle |
| **EF-259** | le PC **NE DOIT PAS** se mettre en veille | **conditionnel à la présence d'un PC.** Le système **DOIT** être pleinement fonctionnel sans PC en LOISIR | G supposait implicitement un PC toujours présent et allumé. Vrai au stand d'un speedrun, **faux au parc** |

### 4.4 Liaison

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **EF-302** | **trois** modes radio | **quatre**, avec PROXIMITÉ (EF-312). Le **mode par défaut DOIT dépendre du profil d'usage** : CLASSIQUE en SPEEDRUN/CIRCUIT, PROXIMITÉ en LOISIR | — |
| **EF-305** | latence d'alerte ≤ **50 ms** p95 en CLASSIQUE | **la latence d'ALERTE reste ≤ 50 ms p95 dans tous les profils.** Seule la **cadence des trames d'ÉTAT périodiques** est relâchée, à ≤ 150 ms p95 en LOISIR | à 97 m/s, 50 ms valent 4,9 m ; à 11 m/s, 150 ms valent **1,65 m**, soit l'ordre de l'incertitude de position GNSS elle-même (~1,5 m). Au-delà on serait **plus précis en temps qu'en espace** : cela ne sert à rien et coûte du canal et de l'énergie. **L'alerte, elle, n'a aucune raison d'être plus lente** |
| **EF-306** | 500 m en CLASSIQUE, 1000 m en MAX | ajout de **300 m en PROXIMITÉ**, et ⚠️ **critère nouveau** : la liaison **DOIT tenir ≥ 4 h** sans redémarrage, sans dérive non rattrapée du compteur de séquence, et sans croissance mémoire côté sol (ENF-309) | la **portée** était la seule dimension de recette de la liaison. La **durée** en devient une seconde — le speedrun ne pouvait pas rencontrer une fuite lente en 10,3 s |
| **EF-307** | **DEVRAIT** adapter la puissance, bornée +10 à +22 dBm | **DOIT** en LOISIR, borne basse abaissée à **0 dBm** | en loisir on roule **près et longtemps**. La puissance d'émission est le premier poste d'énergie radio, et l'abaisser réduit aussi l'occupation de canal |
| **EF-310** | silence radio signalé au-delà d'un seuil configurable | **dédoublée** : seuil **nettement plus long** en LOISIR | la voiture s'éloigne, passe derrière des obstacles et s'arrête constamment. Le seuil actuel (400 ms en CLASSIQUE = 10 trames manquées) **crierait en permanence** — et « une alerte qui crie faux une fois est ignorée pour toujours » est déjà la doctrine du projet |

### 4.5 Détection — le fait ne change pas, sa destination change

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **EF-401** | détecter et horodater un impact | **la DÉTECTION est inchangée dans tous les profils** — c'est un fait mesuré, publié factuellement (EF-411, EX-12). C'est la **RÈGLE D'ALERTE** qui se dédouble : WARNING « arrêter et inspecter » en SPEEDRUN/CIRCUIT ; en LOISIR, **seuil relevé et niveau abaissé à ADVISORY**, l'événement engendrant surtout une **marque automatique** (EF-217) | à 12 g, sauter un trottoir ou reposer la voiture déclenche l'événement. En loisir ces événements sont **nombreux et voulus** : ce n'est pas une anomalie à corriger, **c'est le moment qu'on veut revoir**. EX-12 est respecté — le fait ne change pas de définition, il change de destination |
| **EF-402** | tonneau ou tête-à-queue hors gabarit | **dédoublée, valeur à établir.** 400 °/s en SPEEDRUN ; **nettement plus bas** en LOISIR — **~200 °/s proposés**, à confirmer sur données réelles via EF-414 | un tête-à-queue à 30 km/h sur 2 m de rayon donne `ω = v/r = 8,33/2 = 4,17 rad/s = **240 °/s**` — **sous** le seuil actuel. La détection **ne se déclencherait jamais** en loisir |
| **EF-404** | détecter et signaler l'écrêtage **sans modifier la valeur** | **la détection et le marquage sont inchangés.** En LOISIR, l'ALERTE passe de CAUTION à **ADVISORY** et le rapport publie le **taux d'écrêtage sur la session** plutôt qu'une alerte par occurrence | en roulage de loisir sur terrain irrégulier, l'écrêtage à ±16 g est un **régime nominal**. Et l'action suggérée actuelle — « passer la pleine échelle au cran supérieur » — **n'est pas réalisable en phase A** : l'ADXL375 est en phase B. Une alerte dont l'action est impossible viole EF-702 dans l'esprit |
| **EF-612d** | encoche de puissance publiée événement par événement | LOISIR : **désactivée par défaut, ou agrégée** (comptage sur la session) | en loisir on lève les gaz en permanence : la règle produirait **des centaines d'ADVISORY par session**. « Un dashboard qui crie tout le temps ne sert plus » est déjà écrit dans `exploitation.md` §7 |
| **ENF-305** | les **13 classes de défaut** produisent chacune leur drapeau, mode dégradé et alerte | **catalogue étendu** aux modes propres à la longue durée : carte pleine **en cours de session** · coupure d'alimentation franche **en cours d'écriture** · perte de fix prolongée (> 10 min) · **débordement de la base de temps relative** | aucun des quatre ne se manifeste sur un run de 10,3 s ; les quatre se manifestent en session loisir |

### 4.6 PC — physique, alertes, restitution

| ID | Révision G | Révision H | Pourquoi |
|---|---|---|---|
| **EF-609** | identifier `CdA` et `C_rr` sur **un** segment de roue libre | LOISIR : identification sur les **nombreuses** décélérations d'une session (des dizaines au lieu d'une) **avec publication d'une dispersion**, et **refus de publier `CdA`** lorsque son levier est insuffisant (EF-621) | **le piège le plus sérieux du renversement** — voir §1.6. Le loisir **améliore énormément** `C_rr` et **détruit** `CdA`. Un ajustement à deux paramètres inchangé y produirait un `CdA` propre et faux |
| **EF-605** | estimer en ligne le biais du gyro de lacet | **texte inchangé, criticité renversée** : d'utile à **indispensable** | `signaux.md` le chiffre : 0,01 à 0,06° sur un run de 10 s (sans objet), **plusieurs degrés sur 20 min**. Sur 4 h, sans cette estimation, le cap et donc l'angle de dérive n'ont plus aucun sens. Et le loisir fournit **en abondance** les segments en ligne droite stabilisée dont l'estimateur a besoin |
| **EF-601 / EF-614** | fusion et export | **DOIVENT** traiter une session de 4 h **à mémoire bornée**, indépendamment de la durée (par flux ou par segments), et l'export colonnaire **DOIT** être partitionné, avec un **plafond de mémoire déclaré** (ENF-203) | 495 Mo de log brut chargés en un seul objet ne tiennent pas le budget d'un portable. `decoupage.md` ne chiffre le traitement que jusqu'à 30 min |
| **EF-613** | indicateur de validité sur chaque grandeur dérivée | **étendue aux compteurs de session** d'EF-711 : une distance intégrée traversant un segment à drapeau bloquant **DOIT** être refusée et signalée | l'exigence existe, son domaine s'élargit — exactement comme `profil_distance` le fait déjà pour les jalons |
| **EF-608 · EF-802 · EF-803 · EF-804b · EF-809b · EF-612c** | applicables sans condition | **toutes dédoublées par applicabilité.** Inchangées en SPEEDRUN/CIRCUIT. En LOISIR sans terrain : **déclarées INAPPLICABLES, nommément et avec leur raison** (EX-19), et redevenant applicables sitôt qu'un terrain est appliqué rétroactivement (EF-812) | **un rapport qui les omet en silence laisse croire qu'elles ont été faites.** Cas particulier d'**EF-612c** (prédiction de vitesse de pointe) : **sans objet** en loisir — le véhicule n'y est pas limité par la traînée mais par la volonté du pilote, et publier une `v_max` « atteignable » y serait **un chiffre juste répondant à une question que personne ne pose** |
| **EF-703** | alertes inhibées **par phase** | ajout du **profil d'usage** comme dimension d'inhibition, en plus des états | extension directe de la discipline EF-707/EX-06 |
| **EF-709** | affichage permanent : liste fixe | la liste **DOIT dépendre du profil d'usage** et inclure en LOISIR la durée d'enregistrement restante et la distance au point de départ | — |
| **EF-710** | delta-time dominant **en profil touring** | inchangée pour **CIRCUIT sur terrain déclaré** ; explicitement **NON APPLICABLE** en LOISIR, où **EF-711** la remplace | ce n'est pas un affaiblissement : c'est **la condition de validité qui manquait**. Le mécanisme d'affichage gère déjà l'absence (`serveur.py:1680`), seule la règle de choix change |
| **EF-801** | rapport de **run** | rapport de **run OU de session** selon le profil, répondant à `exploitation.md` §6.1 (speedrun), §6.2 (circuit) ou au **nouveau §6.3** (loisir, EF-810) | aujourd'hui `est_touring = (donnees.profil == 1 or terrain.type == 'circuit')` (`rapport.py:3452`) : **un log loisir tomberait dans la branche « Speedrun »** et publierait des temps aux jalons 100/400/1000 m pour une promenade |
| **EF-503 / EF-504** | affichage et commandes locales « **pour permettre un essai sans PC** » | « **le mode nominal en profil LOISIR** » (EF-506). L'affichage local **DOIT** porter en plus : durée d'enregistrement restante, autonomie restante, distance au point de départ, **acquittement visuel de la pose d'une marque**. Les commandes **DOIVENT** couvrir démarrage/arrêt de **session** | en G, « sans PC » était un mode dégradé pour dépanner. **En loisir, personne n'emporte un portable au parc** |
| **EF-308** | voie montante : armer, désarmer, marquer, résumé | **complétée par EF-216** : la marque devient typée, numérotée, doublement datée, posable sans station sol | aujourd'hui la marque est datée **à la réception** (`principal.cpp:2647`), pas à la pression : le retard vaut au minimum un temps d'antenne (**12 864 µs** à PL = 18 o) plus l'attente du créneau, et **il n'est nulle part publié**. Le champ `t_emission_ms` existe déjà dans la charge sol (`commande_sol.h:94`) et **n'est pas exploité**. En touring cette erreur se noie dans le delta-time ; **en loisir la marque est LA référence temporelle de la session** |
| **EF-100** | montage réversible, tranché par essai comparatif | **texte inchangé, arbitrage repondéré** : l'essai comparatif **DOIT** désormais être conduit **en conditions de loisir**, pas seulement de speedrun | le renversement change le coût de chaque erreur. Une mousse coûte 7 fonctions **déjà en quarantaine** — donc dont rien d'établi ne dépend ; un montage rigide coûte un **écrêtage permanent à ±16 g dans le profil qui passe premier**, le roulage sur terrain irrégulier |
| **EF-807b** | indicateur vibratoire en ratio, expérimental | **texte inchangé, faisabilité améliorée, aucun assouplissement** | ses conditions dures — véhicule B, vitesse appariée à 2 %, moyennage ≥ 10 s — sont difficiles à réunir en speedrun et **abondantes en loisir**. Elle reste **EXPÉRIMENTALE**, sous EF-950 à EF-962 |
| **IF-04b** | fichier terrain, CRC, indépendant du profil véhicule | **rétrocompatible** : `type = libre` accepté, clé `origine = declare\|deduit` acceptée. Un fichier antérieur **sans** `origine` est lu comme `declare`. Un décodeur qui ignore `origine` continue de fonctionner (EX-01) | le parseur tolère déjà les clés inconnues avec anomalie non bloquante : **la migration ne casse rien**. Les deux clés entrent dans la forme canonique, donc sont **scellées par le CRC32** — et c'est voulu (EF-911) |
| **§4.3 budget de croissance** | 7 lignes de ressources | **ajout d'une ligne « volume de log par heure », par profil**, et de la durée de session maximale supportée par la capacité de carte de référence | chiffres à inscrire : **34,4 ko/s mesurés** (corpus) → 124 Mo/h → **495 Mo pour 4 h** ; avec EF-214, **~16 ko/s** → ~59 Mo/h → **~236 Mo pour 4 h**. Une microSD de 32 Go tient **des centaines d'heures** : **la place n'est pas le sujet, le débit de vidange l'est** (H8) |
| **`usage.md` §2** | tableau à **deux** profils | tableau à **trois**, ligne LOISIR conforme au §2 du présent document. Le §4 mentionne déjà « roulage libre — log continu sans détection de run — sessions longues » : **il devient le cas premier, pas une note** | — |
| **`decoupage.md` §5** | « session touring, 30 min, 30 Mo → quelques secondes » | **à corriger** : le volume mesuré est 34,4 ko/s, soit **62 Mo pour 30 min**, et le temps d'analyse mesuré est **~57 s**, pas « quelques secondes » | la ligne a été écrite avant le banc |

---

## 5. Exigences retirées

### 5.1 Le seul retrait qui compte

> **LA PRÉMISSE DIMENSIONNANTE DU §1.1 — RETIRÉE.**
>
> « Rafale de ~10,3 s, sur 1000 m maximum » **cesse d'être le cas qui dimensionne
> le système**. Le cas dimensionnant devient **la session de plusieurs heures,
> sans géométrie déclarée**. Le cas speedrun reste **intégralement spécifié et
> exigible** ; il n'est plus la référence de conception.
>
> **C'est ce seul retrait qui rend la révision H nécessaire. Tout le reste en
> découle.**

### 5.2 Les prémisses implicites qui tombent avec lui

| Prémisse retirée | Ce qui la remplace | Portée du retrait |
|---|---|---|
| **« un terrain est toujours déclaré avant de rouler »** — EF-904 dans sa forme inconditionnelle | EF-904a + EF-904b + EF-909 + EF-812 | **profil LOISIR seulement.** La moitié qui protège réellement — terrain chargé mais position hors terrain — est **conservée telle quelle** |
| **« un PC est toujours présent »** — sous-tendait EF-259, EF-709 et tout `exploitation.md` §7 | EF-506, IF-10, EF-711 | LOISIR. Le PC devient un outil d'**après-session**, pas un élément de la boucle |
| **« le delta-time est l'indicateur dominant dès que ce n'est pas du speedrun »** | EF-710 reste vraie en CIRCUIT sur terrain déclaré ; EF-711 désigne un autre indicateur dominant en LOISIR | LOISIR |
| **« un seul modèle dynamique GNSS »** — « Airborne < 4 g » pour tous | EF-104 dédoublée ; le modèle reste **obligatoire en SPEEDRUN** | CIRCUIT et LOISIR |
| **« l'OLED est un accessoire de stand »** — EF-258 dans sa forme absolue | extinction par défaut **avec rallumage à la demande** et temporisation | LOISIR |
| **« RAFALE est toujours disponible »** | EF-201 dédoublée, **refus d'armer** en RAFALE si le profil est LOISIR | LOISIR |

### 5.3 Ce qui n'est **pas** retiré — et pourquoi, fonction par fonction

La question « qu'est-ce qui sort de quarantaine parce que le risque baisse ? »
est légitime. **La réponse est : rien**, et pour une raison de principe :

> **Aucun des motifs de quarantaine de la révision G n'est un motif de risque.
> Ce sont tous des motifs de validité de mesure, et la vitesse du véhicule ne
> les touche pas.**

| Fonction coupée en G | Motif de G | Ce que le loisir en fait |
|---|---|---|
| **EF-616 à EF-619** chaîne courant | étalonnage **circulaire** (le courant n'était que la puissance renommée) + formule d'un **conducteur isolé** au lieu d'un dipôle | rouler moins vite ne rend pas un étalonnage circulaire moins circulaire. **Et à 40 km/h les courants sont dix fois plus faibles : le SNR est PIRE** |
| **EF-612b** désynchro d'ESC | l'indice ② **se réfutait lui-même** : `f_moteur = k·v/(π·Ø)` identiquement, entraîné ou non | **structurel** — la vitesse n'y entre pas |
| **EF-804** suggestions de pilotage | position GNSS à **1,5 m** | **ces 1,5 m sont les mêmes à 11 m/s qu'à 97 m/s**, et le loisir n'a de toute façon pas d'objectif de trajectoire |
| **EF-805** enveloppe d'adhérence | confondant dominant : la **chute de tension du pack**, monotone et non observable en phase A | le loisir multiplie le budget statistique mais **ne rend pas le confondant observable** — et une session de plusieurs heures avec changements de pack, échauffement des pneus et revêtements variés **l'aggrave** |
| **EF-806** classification d'événements | exige un **étiquetage manuel** et **se substitue à une observation directe** | en loisir sans PC, l'observation directe est le **mode nominal** : le motif de coupure est **renforcé** |
| **EF-808** trim thermique | la température n'arrive qu'après le run, l'usage n'est pas compétitif | inchangé. ⚠️ EF-211 (**journalisation** thermique) voit sa criticité monter — surveiller des heures de roulage est un besoin réel de phase B — **mais surveiller n'est pas commander** |
| **EF-408** ordre moteur · **EF-958** peigne ambigu | **informationnellement vide** sur transmission rigide · tout est verrouillé sur un arbre commun | **structurels** |

**EF-950 à EF-962 sont reconduites mot pour mot.** La cloison protège
l'intégrité des grandeurs publiées, **pas l'opérateur** : sa raison d'être ne
dépend pas de l'énergie cinétique. La seule ouverture de H est **EF-963**, qui
**alimente** le dossier de promotion sans rien assouplir.

---

## 6. Le contrat de conception de l'interface

> L'interface, en révision H, cesse d'être un confort de stand : en profil
> LOISIR elle **est** le système, puisqu'il n'y a pas de PC. Elle a donc besoin
> d'un contrat, et d'un contrat **testé automatiquement** — pas d'une
> recommandation de style.

### 6.1 Les cinq clauses

| # | Clause | Ce qu'elle interdit concrètement |
|---|---|---|
| **C1** | **La place dominante est déterminée par le profil d'usage, jamais par ce qui est disponible.** | qu'une grandeur monte d'un cran parce que celle du dessus manque |
| **C2** | **Une grandeur absente occupe sa place, vide, et porte son motif en clair.** | la case qui disparaît · le tiret muet · le zéro de remplissage |
| **C3** | **Aucun chiffre substitutif.** Une grandeur non calculable n'est jamais remplacée par une grandeur voisine, même mieux connue. | remplacer le delta-time par un « écart à la vitesse moyenne » · remplacer l'autonomie par la tension |
| **C4** | **Toute valeur affichée porte sa validité et sa cadence réelle.** | afficher une distance intégrée à travers un segment à drapeau bloquant · afficher une cadence nominale au lieu de la cadence mesurée |
| **C5** | **Un fait mesuré et son alerte sont deux objets distincts.** Le profil d'usage change l'alerte, jamais le fait. | qu'un impact cesse d'être détecté parce qu'il est devenu ordinaire |

### 6.2 Les tests automatiques qui les tiennent

| Test | Ce qu'il vérifie | Clause | Où il vit |
|---|---|---|---|
| **`test_affichage.py`** *(nouveau)* | pour chacun des trois profils, `profil_dominant` vaut exactement la valeur attendue au §2, et **aucune** permutation n'est possible en rendant une source absente | C1 | `pc/` |
| idem | **toute** grandeur d'état publiée avec `validite != valide` porte un `motif` **non vide** — balayage exhaustif de l'instantané, pas d'une liste blanche | C2 | `pc/` |
| idem | le jeu de clés de l'instantané est **identique** avec et sans terrain : seules les valeurs changent, jamais la structure | C2, C3 | `pc/` |
| **`test_conventions.py`** *(étendu)* | toute grandeur affichée est adossée à une source déclarée dans l'en-tête, et **aucune** substitution de source n'existe dans le code de rendu | C3 | existant |
| **`test_cloison.py`** *(étendu)* | **aucun** `if profil ==` ni `if terrain_libre` dans `analyse/dynamique.py`, `analyse/physique.py`, `analyse/fusion.py` — l'inapplicabilité se **déclare**, elle ne se **branche** pas (EX-19) | C1, C3 | existant |
| **chargeur d'alertes** | **refus de démarrer** si une règle n'a pas de domaine de profil (EF-712), sur le modèle exact du refus actuel pour une action vide (EF-702) | C5 | `pc/alertes/` |
| **`test_integration.py`** *(étendu)* | un log LOISIR traversant la chaîne complète produit **zéro** temps au tour et **exactement six** motifs d'inapplicabilité nommés (EF-608, EF-802, EF-803, EF-804b, EF-809b, EF-612c) | C2 | existant |
| **`sim/replay.py`** *(corpus étendu)* | les trois cas d'EX-20 rejoués **sans écart** | tout | existant |

> **Pourquoi ces tests et pas une revue.** La clause C2 est exactement le genre
> de propriété qui se perd en six mois : un jour on ajoute un champ, on oublie
> son motif, et le dashboard affiche une case vide muette. **Un balayage
> exhaustif de l'instantané ne peut pas oublier un champ ; un relecteur, si.**
> C'est le même raisonnement qui a fait d'EF-951 un test de graphe plutôt qu'une
> consigne.

---

## 7. Ce qui reste ouvert

### 7.1 Les dix décisions — chacune se tranche par un choix, pas par un essai

| # | Question | Options | Ce qui bascule | Recommandation |
|---|---|---|---|---|
| **H1** | **Comment coder le profil d'usage sans casser EX-02 ?** | **(a)** étendre l'énumération plate du `uint8 profil_vehicule` : 2 = B/loisir, 3 = A/loisir… — coût nul, mais **les deux axes restent confondus** et l'énumération grossit combinatoirement. **(b)** un **type de trame nouveau** émis juste après l'en-tête, sur le modèle d'`AircIncert`, portant les deux profils **séparément** — protocolairement propre, mais un décodeur ancien devra déclarer le profil d'usage **inconnu**. ⚠️ **Ne pas choisir (c) un codage par quartets du même octet** : `0x01` signifie déjà « B touring », un décodeur ancien lirait un profil **faux** au lieu d'un profil **inconnu** | tout EX-18, et la lisibilité de tous les logs futurs | **(b)** — « inconnu » est récupérable, « faux » ne l'est pas |
| **H2** | **Quelle valeur de segmentation ?** | 30 min · 45 min · 60 min | chaque segment repaie un en-tête et une fermeture ; trop court multiplie les fichiers, trop long approche le mur des 71,58 min | **30 min** — 41 min de marge sur le mur, 8 fichiers pour 4 h |
| **H3** | **LOISIR est-il le profil par défaut à la livraison ?** | **oui** : un véhicule A mal configuré enregistrerait un speedrun sans terrain. **non** : l'usage prioritaire exige une saisie explicite avant de pouvoir rouler tranquillement | l'ergonomie de la mise en route, et le mode de défaillance d'une config oubliée | **oui**, plus un **refus d'armer en LOISIR si la vitesse observée dépasse durablement l'enveloppe du profil** — ce qui transforme l'erreur de configuration en **fait détecté** plutôt qu'en session dégradée silencieuse |
| **H4** | **La carte est-elle alimentée par son 18650 propre, ou par le BEC du véhicule ?** | 18650 · BEC · les deux selon le véhicule | **décide à elle seule** si un démarrage à chaud du GNSS est nécessaire (changements de pack ⇒ coupures carte) et **combien** ENF-310 coûte. Sur 18650, un changement de pack ne coupe rien | à trancher **avant** d'écrire une exigence de démarrage à chaud — H ne l'a volontairement pas écrite |
| **H5** | **Quel modèle dynamique GNSS terrestre en CIRCUIT et LOISIR ?** | `Automotive` · `Portable` · autre | à vérifier sur fiche technique u-blox : les bornes de vitesse et d'altitude couvrent-elles les **42 m/s** du véhicule B ? Et le modèle retenu **conserve-t-il le fix en power-save** — condition d'EF-252 et du levier (a) d'énergie ? **Aucune mesure n'a établi ce dernier point** | choix documentaire, mesure ensuite |
| **H6** | **`CdA` sans levier : refuser, ou publier avec un intervalle énorme ?** | **refuser** (EF-621) : rien ne peut consommer une valeur absente · **publier** avec incertitude propagée : plus informatif | la sûreté de tout ce qui consomme `CdA` — EF-610, EF-612c | **refuser.** Précédent du projet : EF-957 publie `NaN` plutôt qu'un maximum de spectre |
| **H7** | **Le multi-véhicule est-il dans le périmètre, et pour combien ?** | hors périmètre · 2 · 3 ou plus | ⚠️ **chiffre dur** : deux véhicules en CLASSIQUE font **95,1 %** d'occupation (2 × 47,55 % mesurés), contre le plafond de **60 %** d'EF-304 — **EF-304 est violée dès le deuxième véhicule**. 2 véhicules tiennent en PROXIMITÉ sur un canal ; **3 exigent des canaux séparés**, donc une station sol par véhicule. Et la séparation ne peut **pas** se faire par un champ de trame (règle d'évolution d'`airc_trames.h`) : elle doit être à la **couche radio** — mot de synchronisation LoRa et/ou canal distinct, **coût protocolaire nul** | **H n'écrit aucune exigence multi-véhicule** : le besoin n'est pas exprimé, et EF-312 (PROXIMITÉ) le rend possible plus tard sans rien préempter |
| **H8** | **Quel moyen de vidange, et en combien de temps ?** | retrait de la carte microSD *(le seul existant — D13, aucune ligne de WiFi dans le firmware)* · console USB CDC · écrire le WiFi | pour **236 à 495 Mo**, la console USB CDC demanderait de plusieurs minutes à plusieurs dizaines de minutes — **jamais mesuré**. Le loisir produit 100 à 1000 fois plus de données par séance que le speedrun : la vidange passe de détail à **exigence de premier rang** | à ajouter à la campagne matérielle comme un **point U supplémentaire**, et à trancher **avant** la première session |
| **H9** | **Les seuils par défaut du profil LOISIR : les fixer maintenant, ou les établir ?** | fixer au jugement · **établir sur les trois premières sessions réelles** via EF-414 | impact (12 g est-il encore le bon fait à détecter quand sauter un trottoir le dépasse ?) · tonneau (~200 °/s proposés) · survitesse (**la reformuler en relatif** : 1,08 × une vitesse maximale déclarée par profil, plutôt qu'un absolu à 105 m/s) · `log_non_arme` (8 m/s **est** la vitesse de croisière du loisir) | **établir.** Baisser des seuils au jugement remplacerait un silence par un autre silence, plus difficile à détecter |
| **H10** | **EF-256/257 : comptage coulombmétrique, ou indisponibilité déclarée ?** | implémenter un **comptage depuis le début de session** · **maintenir** l'indisponibilité déclarée | aujourd'hui l'autonomie ne rend **rien** (état de charge initial lisible seulement sous 30 mA, firmware jamais sous ~88 mA, `courant_batterie_ma` posé à 0). EF-711 met pourtant l'autonomie à l'affichage : **une case permanente vide toute la session** | trancher avant d'écrire EF-711, sinon l'affichage dominant du profil prioritaire porte une valeur qui n'existera jamais |

### 7.2 Défauts de code constatés — **signalés, non corrigés**

> Cette phase est de conception. Les huit points ci-dessous sont des **faits de
> lecture**, vérifiés aujourd'hui, qui conditionnent l'écriture de la révision H.
> **Aucun n'a été réparé.**

| # | Constat | Fichier | Ce qu'il bloque en révision H |
|---|---|---|---|
| **1** | **Les seuils de début et de fin de run sont des constantes de compilation**, absentes du schéma de `config.cpp`. `seuil_debut_accel_mg = 1500` (1,5 g) **et** 3 m/s simultanés | `detections.cpp:295-298` · schéma `config.cpp:87-144` | **le blocage n°2 : aucun run ne démarre en loisir.** EF-218 n'a pas de support |
| **2** | Horodatage de bloc **relatif sur 32 bits** ; `AircPiedRun.duree_us` en `uint32` — « au-delà de 71 min il déborde sans rien pour le rattraper » | `airc_trames.h:205-206`, `:282` | **le blocage n°3.** EF-212 et ENF-108 |
| **3** | **Base de temps du battement** : correction écrite, **non committée**, cassant le rejeu du corpus (12/12) — **violation d'EX-02 en cours**. Or le déroulement du débordement 32 bits **dépend** du battement | `journal.cpp` (arbre de travail) | **portante pour tout le régime loisir** : sans battement juste, la datation au-delà de 71 min n'est pas rattrapable |
| **4** | `courant_batterie_ma` posé à **0 en toutes circonstances** | `capteurs/axp2101.cpp` | EF-256/EF-257 ne rendent rien — **exactement là où le loisir en a besoin** (H10) |
| **5** | `etats_cadence_imu_hz()` et `etats_cadence_gnss_hz()` **écrites, jamais appelées** : aucun mécanisme de reconfiguration de cadence n'existe | `etats.cpp` / `principal.cpp` | conditionne EF-214 côté journal, et le levier (c) d'énergie |
| **6** | `cadence_baro_hz` publie la **cadence de conversion maximale** au lieu des 10 Hz réels : le PC chiffre les pertes sur ce champ et déclarera perdues des trames **qui n'ont jamais existé** | firmware véhicule | **sur 4 h, l'erreur est multipliée par la durée.** Contredit EF-101c |
| **7** | `segment_roue_libre` prend **la première paire de marques consécutives** pour un segment de roue libre | `rapport.py:1493-1516` | **le piège de §1.6.** Fermé par EF-216 + EF-621, pas avant |
| **8** | Le corpus ne contient **aucun cas long, aucune trame radio**, et `ETAT_RUN = 5` n'y apparaît jamais (le simulateur code RUN par 4) : **les inhibitions par phase d'EF-703 ne sont évaluées en RUN par aucun cas** — et H ajoute des inhibitions par profil par-dessus | `sim/corpus/` | EX-20, et la crédibilité d'EF-712 |

> ✅ **Un défaut annoncé par `phase-0.md` §7.3 (constat 4) est en cours de
> fermeture** : `profil_vehicule` n'est plus écrit comme la constante 0 —
> `principal.cpp:2243` porte `h->profil_vehicule = (uint8_t)s_cfg.profil;` et la
> clé `profil` existe au schéma avec l'énumération `{ "A", "B" }`. La correction
> est dans l'arbre de travail, **non committée**. C'est le socle sur lequel EX-18
> ajoutera le **second** axe.

---

## 8. Historique

| Rév. | Date | Objet |
|---|---|---|
| A → G | 2026-08-02 | voir [`CDC.md`](CDC.md) §9. **G est gelée le 4 août 2026 et n'est pas réécrite.** |
| **H** | 2026-08-05 | **Renversement de l'ordre de priorité d'usage.** Le **loisir** — session de plusieurs heures, sans terrain déclaré, sans objectif chronométré — devient le cas **premier** ; speedrun et circuit deviennent des cas seconds, **intégralement conservés**. Séparation des deux axes confondus en G : **profil véhicule** (physique) et **profil d'usage** (SPEEDRUN · CIRCUIT · LOISIR, EX-18). **Trois blocages durs levés**, tous vérifiés dans le code : le refus d'armer sans terrain (EF-909, EF-904a/b, EF-812), le seuil de début de run à 1,5 g qui n'est jamais franchi en loisir (EF-218), et **le plafond protocolaire de 71,58 min** de l'horodatage relatif 32 bits (EF-212, ENF-108). La **durée** devient une dimension de recette au même titre que la portée (ENF-309, ENF-310, EF-306). **Le piège créé par le renversement est nommé et fermé** : `CdA` identifié sans levier à basse vitesse, déclenché par une paire de marques quelconque — EF-216 (marque typée) + EF-621 (refus de publier un paramètre sans levier). **Aucune fonction élaguée en G ne rouvre** : leurs motifs de coupure sont métrologiques, pas sécuritaires (§5.3). **§1.2, §1.3a, ENF-4xx et EF-950 à EF-962 sont hors périmètre et reconduits.** EF-254 et le `static_assert(politiques_coherentes())` sont **délibérément maintenus** : le gain d'énergie visé valait 15 % d'un pack, contre l'une des rares propriétés prouvées à la compilation. **29 exigences nouvelles, 50 modifiées ou dédoublées par profil, 1 prémisse retirée** — celle du §1.1, dont tout le reste découle. |
