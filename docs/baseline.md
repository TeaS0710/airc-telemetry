# Baseline — inventaire complet et budget d'énergie

> **Le maximum avec le minimum.** Une centrale 6 axes, un GPS, un baromètre, un
> magnétomètre et une radio. Ce document liste **tout** ce que la baseline
> produit, du signal brut à la fonction apprise, et ce que ça coûte en énergie.
>
> Phase A sauf mention contraire. Statuts : **✅ établi** (la physique est
> acquise, et le code existe) · **⚠️ à valider** (fondé, le rapport signal/bruit
> décidera) · **🔬 spéculatif** (ça vaut l'essai, coût nul) ·
> **❌ non réalisé** (spécifié, **aucune ligne de code** — ne pas compter dessus).
> Contextes : **①** bord temps réel · **②** bord différé · **③** station sol ·
> **④** PC.
>
> ⚠️ **Un ❌ n'est pas un aveu de faiblesse, c'est le seul statut honnête pour
> une fonction absente.** Un inventaire qui affiche ✅ sur du vide est pire
> qu'un inventaire incomplet : il fait décider sur du faux.

---

# PARTIE 1 — GESTION D'ÉNERGIE

## 1.1 L'autonomie, chiffrée

> ⚠️ **CE PARAGRAPHE A ÉTÉ CORRIGÉ — il annonçait un budget que le firmware
> écrit n'atteint pas** (`phase-0.md` §3.2 **D10**). L'ancienne version donnait
> ~10 mA en VEILLE et ~0,25 mA en SOMMEIL. **C'était la cible du CDC, pas le
> comportement du code.** Les deux colonnes sont désormais séparées : ce que le
> CDC demande, et ce que le firmware fait. Tant qu'elles diffèrent, **c'est la
> colonne de droite qui vaut** pour prévoir une journée de piste.

Consommation estimée sur le rail 3,3 V, ramenée à la batterie 1S. Ordres de
grandeur de fiche technique — **la carte mesure sa propre consommation
(§1.6)** ; après une session, ces colonnes sont remplacées par des mesures
(voir `phase-0.md` §2 **U7**, non encore exécuté).

| Poste | RUN / ARMÉ | STAND actif | VEILLE — **cible CDC** | VEILLE — **firmware écrit** |
|---|---|---|---|---|
| ESP32-S3, 2 cœurs à 240 MHz | 45 mA | 45 mA | 3 mA *(light sleep)* | **45 mA** ❌ *ni light sleep ni réduction de fréquence* |
| MAX-M10S | 28 mA | 28 mA | 5 mA *(power-save, fix conservé)* | **28 mA** ❌ *le pilote n'expose pas le power-save* |
| QMI8658 | 1,5 mA | 1,5 mA | 50 µA *(wake-on-motion)* | **1,5 mA** ❌ *ODR jamais reconfiguré après le boot* |
| QMC6310 | 0,5 mA | 0,5 mA | 0 | **0,5 mA** ❌ *jamais arrêté* |
| BME280 | ~0 | ~0 | 0 | ~0 |
| SX1262 | **~32 mA** *(47,6 % de rapport cyclique en CLASSIQUE — défaut D2 : ce n'était pas 42 %, et le même modèle donne 28 × 47,6/42 ≈ 32)* | 5 mA *(écoute)* | 0,5 mA *(balise)* | **~11 mA** ⚠️ *balise appliquée — mais elle coûte plus que l'écoute, voir ci-dessous* |
| OLED | **0** *(éteint)* | 15 mA | 0 | **0** ✅ *`setPowerSave(1)`, réellement appliqué* |
| microSD | 1 mA *(RAFALE)* | 1 mA | 0 | **1 mA** — *le log est fermé, la carte reste alimentée* |
| AXP2101 + fuites carte | 2 mA | 2 mA | 1 mA | **2 mA** |
| **Total** | **~110 mA** | **~98 mA** | *~10 mA* | **~89 mA** |

**Deux seules choses sont réellement appliquées en VEILLE** : l'écran s'éteint,
et la radio passe en balise (`principal.cpp`, `appliquer_politique`). Tout le
reste de la politique d'énergie est **décidé, journalisé, et non appliqué** —
le firmware le dit lui-même par un événement `DET_DEF_AUTONOMIE_INCONNUE`
(ENF-306 : aucune substitution silencieuse). L'écart est donc **annoncé par le
code** ; il ne l'était pas par ce document.

> ⚠️ **La balise coûte plus cher que l'écoute.** En VEILLE le SX1262 reste en
> réception permanente — il le doit, la voie montante est le seul moyen de
> réveiller ou d'armer la voiture à distance — **et** il émet à **22 dBm figés**
> toutes les 5 s (`radio.cpp`, profil BALISE : `puissance_min = puissance_max =
> 22`). Avec **4,94 %** d'occupation d'antenne — la trame lente porte désormais
> la POSITION, sans laquelle le mode BALISE ne disait jamais où était la voiture
> (défaut D3), et elle est passée de 24 o à 33 o :
> `0,0494 × 118 mA (TX 22 dBm) + 0,951 × 5 mA (RX) ≈ 10,6 mA`, contre 5 mA en
> simple écoute au STAND. **Les 15 mA gagnés en éteignant l'écran sont mangés
> aux deux tiers par la balise.** C'est le seul poste où l'application de la
> politique d'énergie coûte de l'énergie.

Sur un 18650 de 3500 mAh, en comptant **3000 mAh réellement exploitables**
(tension de coupure, rendement du convertisseur, froid) :

| État maintenu en continu | Cible CDC | **Firmware écrit** |
|---|---|---|
| RUN / ARMÉ | ~28 heures | ~28 heures |
| STAND actif | ~30 heures | ~30 heures |
| **VEILLE** | *~300 heures — 12 jours* | **~34 heures — 1,4 jour** |
| **SOMMEIL** | *> 1 an* | **sans objet — état retiré** (§1.4) |

**Écart VEILLE : ×8,8.** C'est l'ordre de grandeur prédit par `phase-0.md` §2
U7 (« on mesurera de l'ordre de 80-100 mA dans les deux états »).

## 1.2 Ce que la veille rapporte vraiment

Une journée de piste type — 8 h sur place, 3000 mAh exploitables :

| | Sans gestion d'énergie | **Cible CDC** | **Firmware écrit** |
|---|---|---|---|
| 1 h de roulage (RUN) | 106 mAh | 106 mAh | 106 mAh |
| 2 h prêt / réglages (STAND actif) | 196 mAh | 196 mAh | 196 mAh |
| 5 h d'attente | 490 mAh | 50 mAh | **440 mAh** |
| **Total par journée** | **792 mAh** | *352 mAh* | **742 mAh** |
| **Journées par charge** | **3,8** | *8,5* | **4,0** |

> ⚠️ **×1,07, pas ×2,2.** Telle qu'elle est écrite aujourd'hui, la gestion
> d'énergie rapporte **7 %** sur une journée de piste — une demi-journée de
> plus par charge, pas quatre journées et demie. Le chiffre de 8,5 journées
> était une cible ; il figurait ici comme un acquis.
>
> **Et le SOMMEIL ne rapporte plus rien du tout : l'état est retiré** (§1.4,
> `phase-0.md` §3.1 D4). On ne peut plus laisser la carte montée dans la voiture
> pendant des mois. **Il faut la débrancher entre deux sessions**, ou compter
> ~1,4 jour d'autonomie à l'arrêt.

### 1.2 bis — Ce qu'il faudrait faire pour récupérer le budget

Rien de ce qui suit n'est du logiciel pur : chacun demande soit une fonction de
pilote qui n'existe pas, soit une vérification carte en main. **Aucun ne peut
être écrit à l'aveugle** — c'est exactement le raisonnement qui a conduit à
retirer le SOMMEIL plutôt qu'à l'armer sans source de réveil vérifiée
(`etats.h` §0).

| # | Ce qu'on récupère | Ce que ça demande | Gain en VEILLE |
|---|---|---|---|
| a | **GNSS en power-save**, fix conservé | ajouter `UBX-CFG-PM2` / `CFG-PMS` à `GnssUbx` — le pilote n'a **aucune** commande d'énergie aujourd'hui | **−23 mA** *(28 → 5)* |
| b | **Cœur ralenti ou light sleep** | `setCpuFrequencyMhz` ou `esp_light_sleep_start` — à vérifier carte en main : cadences UART/SPI, réveil du FIFO IMU, réarmement du chien de garde | **−42 mA** *(45 → 3)* |
| c | **IMU à cadence réduite** | appeler `etats_cadence_imu_hz()` — **écrite, jamais appelée** — et reconfigurer l'ODR du QMI8658 à chaque transition | **−1,45 mA** |
| d | **Balise moins chère en VEILLE** | baisser la puissance ou la période tant que la voiture n'est pas déclarée perdue. ⚠️ **Contredit EF-302c** : à arbitrer au CDC, pas dans le code | **−5 mA** *(10 → 5)* |
| e | **Magnétomètre arrêté** | commande d'arrêt sur `qmc6310` | **−0,5 mA** |

**a + b seuls ramènent la VEILLE à ~23 mA, soit ~5,4 jours** — l'essentiel du
budget d'origine, sans toucher au SOMMEIL. ⚠️ **En usage loisir, c'est là qu'est
le gain** : les sessions durent des heures avec des arrêts fréquents, et c'est
la VEILLE, pas le SOMMEIL, qui est l'état dominant d'une journée de piste.

## 1.3 ⚠️ Le piège : le réveil doit ne rien coûter au run

L'idée « arrêt → veille, mouvement → réveil » est bonne, mais elle a un mode de
défaillance qui tuerait le projet si on l'appliquait bêtement.

| Réveil depuis | Latence carte | **Latence du fix GNSS** |
|---|---|---|
| VEILLE (light sleep, GPS en power-save) | ~1 ms | **0 — le fix n'a jamais été perdu** |
| ~~SOMMEIL (deep sleep, GPS en backup)~~ | ~~~250 ms~~ | ~~**1 à 5 s**~~ — **état retiré**, voir §1.4 |

> Sur un run de 10,3 s, **perdre le GPS pendant 1 à 5 s, c'est perdre la moitié
> du run.** Et un réveil qui rate le pré-déclenchement fait rater le lancement,
> qui est justement ce qu'on veut analyser.

**Deux règles qui résolvent le problème :**

1. **Aucun état d'économie ne s'applique en état ARMÉ.** L'armement réveille
   tout, immédiatement et complètement. À partir de là, le pré-déclenchement
   tourne à pleine cadence et rien ne peut être manqué.
   ✅ **Vérifié à la compilation** : `static_assert(politiques_coherentes())`
   dans `etats.cpp` refuse toute table de politiques qui autoriserait une
   économie en ARMÉ ou en RUN.
2. **La VEILLE conserve le fix GNSS.** C'est l'état de travail normal au stand.
   ✅ **Vérifié à la compilation** aussi (`mode_gnss == GNSS_ECONOMIE` en
   VEILLE). ⚠️ Mais dans le firmware écrit le fix est conservé **parce que rien
   n'est appliqué** : le module reste à 10 Hz pleine puissance, pas à 1 Hz en
   power-save (§1.1). Le résultat fonctionnel est le bon — le coût ne l'est pas.
   Le jour où (a) du §1.2 bis est écrit, il faudra vérifier que le power-save
   conserve bien le fix, ce qu'aucune mesure n'a établi ici.

## 1.4 La machine à états — **SOMMEIL est retiré**

> ⚠️ **CE PARAGRAPHE A ÉTÉ CORRIGÉ.** Il décrivait un état `SOMMEIL` atteignable
> par inactivité longue. Dans le firmware écrit, `SOMMEIL` était **un
> cul-de-sac** : aucune sortie logicielle, aucun sommeil profond armé — le
> véhicule restait allumé, bloqué et injoignable, **sans que la station sol lève
> d'alerte**, puisque l'endormissement avait été correctement annoncé (EF-255).
> Il consommait comme s'il était éveillé et répondait comme s'il était mort.
> (`phase-0.md` §3.1 **D4**.)
>
> L'état est **retiré du domaine atteignable** —
> `AIRC_ETATS_SOMMEIL_ATTEIGNABLE = 0` dans `etats.h` §0, qui porte le
> raisonnement complet et les **trois conditions de réintroduction**. En résumé :
> le pilote QMI8658 n'expose aucun réveil sur mouvement, aucune broche
> d'interruption inertielle n'est configurée, et le brochage n'est pas vérifié
> carte en main. Armer `esp_deep_sleep_start` sur une source de réveil non
> vérifiée aurait rendu la carte muette **jusqu'à une coupure physique** — le
> même défaut, en irréversible et en piste.
>
> **La valeur numérique 3 reste réservée au format** (CDC EX-02) : elle n'est
> jamais réattribuée, les décodeurs du sol et du PC continuent de la connaître.

```
   ┌──────┐  auto-test    ┌───────────────┐
   │ BOOT ├──────────────►│ STAND — actif │◄─────────────────────┐
   └──────┘               └──┬─────────┬──┘                      │
                        ▲    │         │ armement                │
        immobile > 2 min │    │         │ EXPLICITE              │
        ET non armé      │    ▼         ▼                        │
                         │ ┌───────────┐  ┌───────┐              │
      mouvement ·        │ │  VEILLE   │  │ ARMÉ  │ ← pleine     │
      commande sol ──────┘ │ ~88 mA    │  └───┬───┘   cadence,   │
                           │ fix gardé │      │      JAMAIS d'éco│
                           └───────────┘      │                  │
                        état d'économie       │ seuil accel      │
                        LE PLUS PROFOND       ▼   + vitesse      │
                        atteignable       ┌───────┐  ┌──────────┐│
                                          │  RUN  ├─►│ REFROID- ├┘
                                          └───────┘  │ ISSEMENT │
                                                     └──────────┘

   ┌ ─ ─ ─ ─ ─ ─ ┐  ❌ RETIRÉ — plus aucune transition n'y conduit.
     SOMMEIL (3)     Si la machine s'y trouvait malgré tout (état restauré,
   └ ─ ─ ─ ─ ─ ─ ┘   version future), elle en sort en un tour d'entretien.
```

| État | Réveil par | Cadence IMU | GNSS | Radio |
|---|---|---|---|---|
| STAND actif | — | 100 Hz *(cible)* · **4 kHz** *(réel)* | 10 Hz | écoute |
| **VEILLE** | mouvement · commande sol · bouton | 100 Hz *(cible)* · **4 kHz** *(réel)* | **1 Hz** *(cible)* · **10 Hz** *(réel)*, fix conservé | balise 0,2 Hz ✅ |
| ~~**SOMMEIL**~~ | — | — | — | — · **état retiré** |
| **ARMÉ / RUN** | — | **4 kHz** | 10 Hz | mode nominal |

⚠️ Les colonnes *(réel)* sont la conséquence directe de D10 : les cadences sont
fixées une seule fois au démarrage et jamais reconfigurées. `etats_cadence_imu_hz()`
et `etats_cadence_gnss_hz()`, écrites exactement pour cela, **ne sont appelées
nulle part**. Voir §1.2 bis (c).

**Ce que le retrait du SOMMEIL change en usage loisir.** Les trois sorties de
VEILLE — mouvement, commande sol, bouton — restent ouvertes en permanence, donc
**la voiture ne devient jamais injoignable**, ce qui est le point qui compte au
fond d'un terrain. En contrepartie, elle ne tient plus que ~1,4 jour à l'arrêt :
**débrancher la batterie entre deux sessions**. Rien n'est perdu en consommation
par rapport à l'ancien code — SOMMEIL et VEILLE consommaient à l'identique,
puisque aucune économie supplémentaire n'était appliquée dans l'un ni dans
l'autre. **On a perdu un état qui mentait, pas des milliampère-heures.**

## 1.5 Côté PC — et pourquoi il ne doit *pas* dormir

Tu proposais que le PC se mette aussi en veille. **Je recommande de ne pas le
faire**, pour trois raisons :

| | |
|---|---|
| Le gain est marginal | sur un portable, la consommation est dominée par l'écran, pas par notre processus Python — qui tourne à 0,5 % d'un cœur |
| Le risque est réel | une machine endormie **perd le port série** et rate le réveil du véhicule |
| Il y a mieux à faire | réduire le rendu du dashboard et couper l'écran suffit, sans jamais lâcher la liaison |

**En revanche, un point de correction important :**

> ⚠️ **Le véhicule DOIT annoncer son passage en veille avant de s'endormir.**
>
> Sans ça, la station sol lève une alerte « silence radio » **à chaque arrêt de
> la voiture**. Une alerte qui crie faux une fois est ignorée pour toujours.

Le PC, lui, adapte son comportement : il passe le dashboard en mode repos,
suspend l'attente de paquets, et affiche l'état du véhicule et son autonomie
restante.

## 1.6 La carte mesure sa propre consommation

L'AXP2101 rapporte la tension **et le courant** de la batterie. Le système logue
donc sa propre consommation dans chaque état.

> **Après une seule session, tous les chiffres du §1.1 sont remplacés par des
> mesures.** Ce sont des ordres de grandeur de fiche technique ; le seul chiffre
> qui compte est celui de la carte. Et elle sait le produire toute seule.

À en tirer : autonomie restante estimée, affichée sur l'OLED et sur le dashboard,
et une alerte CAUTION sous un seuil configurable.

> ⚠️ **Conséquence de D10 sur cette fonction : elle ne rendra probablement
> jamais de pourcentage, et c'est volontaire.**
>
> L'état de charge initial se lit sur la **tension à vide**, donc uniquement
> quand la carte est au repos. `etats.cpp` n'accepte l'OCV que si le courant est
> sous `courant_repos_max_ma` (30 mA, `etats_reglages_defaut`), et
> ce seuil avait été choisi « pour laisser passer la VEILLE (10 mA) et le
> SOMMEIL (0,25 mA) ». **Ces deux états n'existent plus à ces courants** : le
> firmware ne descend jamais sous ~88 mA. Le seuil n'est donc franchi dans aucun
> état, et `resistance_interne_mohm` vaut 0 (inconnue), donc aucune correction
> ohmique n'est possible.
>
> Résultat : `energie.valide = false` et `motif = ENERGIE_SOC_INITIAL_INCONNU`,
> en permanence. **Aucun pourcentage n'est publié — plutôt qu'un « 78 % »
> inventé.** C'est le bon comportement (ENF-306) : un défaut d'énergie qui se
> déclare vaut mille fois mieux qu'une autonomie plausible et fausse. Mais il
> faut le savoir : **tant que (a) ou (b) du §1.2 bis n'est pas fait, ou tant que
> `resistance_interne_mohm` n'est pas mesurée, l'autonomie restante n'est pas
> disponible.** Les trois issues, par ordre de coût croissant :
>
> 1. **mesurer la résistance interne du pack** et la renseigner — la correction
>    `U_vide = U + I·R` est déjà écrite et n'attend que ce nombre.
>    ⚠️ **Mais il n'y a pas de clé pour la saisir** : la section `[energie]` de
>    `config/vehicule-A.cfg` ne porte que `veille_apres_s`, `sommeil_apres_s`,
>    `oled_hors_stand` et `seuil_autonomie_pct`. `resistance_interne_mohm`,
>    `courant_repos_max_ma`, `capacite_batterie_mah`,
>    `fraction_exploitable_pmille`, `tension_ocv_mv[]` et `tension_critique_mv`
>    sont des **constantes de compilation**, alors que `etats.h` §3 les annonce
>    comme des réglages « précisément pour qu'ils se corrigent sans reflash
>    (CDC EX-11) ». **Ajouter ces clés au parseur est le préalable à cette
>    issue-là** ;
> 2. **acquérir l'OCV au tout début du boot**, avant que les périphériques ne
>    montent en charge ;
> 3. **appliquer la politique d'énergie** (§1.2 bis a et b), ce qui ramène la
>    VEILLE sous le seuil de 30 mA.
>
> ⚠️ **Ne pas « corriger » cela en relevant `courant_repos_max_ma` à 100 mA.**
> Le seuil est un critère physique — au-delà, la chute ohmique fausse la lecture
> — et non un réglage à accorder à l'état du logiciel. Le relever rendrait un
> pourcentage plausible, donc faux, donc exactement le défaut que ce projet
> combat.

## 1.7 ⚠️ Le point mécanique du 18650

| | |
|---|---|
| **Électriquement, c'est le bon choix** | il isole la logique de la masse de l'ESC. `architecture.md` §7 : « ne jamais prélever la logique sur le pack principal » |
| **Mécaniquement, c'est un point faible** | un support à ressort, sur un véhicule qui encaisse plus de 16 g. **Une perte de contact de 1 ms redémarre la carte et le run est perdu.** |

**À traiter** : calage mousse + sangle, ou contacts soudés / languettes. Ce n'est
pas du logiciel, mais c'est le mode de défaillance n° 1 de l'alimentation, et il
est silencieux jusqu'au jour où il ne l'est plus.

---

# PARTIE 2 — INVENTAIRE COMPLET DES FONCTIONS

## 2.0bis ⚠️ Révision du 2026-08-02 — après audit adversarial

Un audit adversarial de 13 évaluateurs indépendants, mandatés pour **casser** les
20 fonctions non-établies, a produit **17 verdicts « à couper »**. Le tableau des
statuts ci-dessous est révisé en conséquence.

**Trois catégories de sortie :**

| | |
|---|---|
| **✅ Établi** | inchangé — les 99 fonctions établies n'ont pas bougé d'une ligne |
| **🧪 Expérimental** | conservé mais **en quarantaine** ([`CDC.md`](CDC.md) §2.10) : préfixe `exp_`, cloison unidirectionnelle, aucune alerte, vue séparée, sortie `NaN` plutôt qu'un maximum de spectre |
| **⛔ Coupé** | supprimé du périmètre |

**Ce qui est coupé, et pourquoi**

| Fonctions | Motif décisif |
|---|---|
| **D23 · D24 · L08 · A14** — chaîne courant | formule fausse d'un facteur 12-25 *(dipôle, pas conducteur isolé)* **et** étalonnage circulaire : le courant n'était que la puissance renommée. SNR excellent ⇒ elle aurait toujours produit une courbe propre et fausse |
| **D25 · I08** — pseudo-Pitot, vent | le coefficient `k` dépend de l'aéraulique du boîtier : ni défini, ni stable |
| **E12** — désynchro *(forme d'origine)* | l'indice ② se réfutait lui-même. Sans la commande des gaz, une levée partielle produit le même événement |
| **L03 · L05** — suggestions, classification | GNSS à 1,5 m ⇒ 37 ms à 40 m/s. Une suggestion fausse est pire qu'aucune |
| **L04** — évolution de l'enveloppe | la chute de tension du pack est monotone et non observable en phase A ⇒ fausse signature d'usure d'apparence robuste |
| **L06 · L10** *(formes d'origine)* | remplacées par L06r et L10-D |

**Ce qui est mis en quarantaine** : **D16 à D22** — toute la chaîne vibratoire.
SNR de −35 à −21 dB sur l'ordre de roue, limite de chirp incontournable, peigne
harmonique ambigu. Le spectre brut reste journalisé : **on pourra rejuger après
coup, sans refaire de run.**

**Les quatre remplaçantes honnêtes** — elles n'attribuent aucune cause, donc elles
ne peuvent pas mentir :

| | À la place de | Ce qu'elle publie |
|---|---|---|
| **E12-bis** | E12 | une encoche de puissance datée, avec **la liste de ce qu'on ignore** |
| **L10-D** | L10 | la superposition des départs, sans conseil |
| **L06r** | L06 | un **ratio** vibratoire, pas une amplitude |
| **A13** *(conservée)* | D23 | le niveau de perturbation EM **relatif**, sans unité |

---

## 2.0 Comment lire les niveaux

```
BRUT      ce que le capteur sort              →  on l'enregistre tel quel
DÉRIVÉ    calcul direct, sans modèle          →  arithmétique et filtrage
INFÉRÉ    demande un modèle physique          →  peut être faux si le modèle l'est
ÉVÉNEMENT fait horodaté                       →  la colonne vertébrale de l'analyse
ANALYSÉ   un run, après coup                  →  le rapport
APPRIS    plusieurs runs                      →  l'« AI » du projet
```

## 2.1 BRUT — 15 signaux mesurés

| # | Grandeur | Capteur | Cadence | Où | |
|---|---|---|---|---|---|
| B01 | **Accélération 3 axes** ±16 g | QMI8658 | **4 kHz** | ① | ✅ |
| B02 | **Vitesse angulaire 3 axes** | QMI8658 | 1 kHz | ① | ✅ |
| B03 | Température du capteur inertiel | QMI8658 | 10 Hz | ① | ✅ compense la dérive de biais |
| B04 | **Champ magnétique 3 axes** ±30 G | QMC6310 | 200 Hz | ① | ✅ pas une boussole — §2.2 D14 |
| B05 | Position — lat, lon, alt | MAX-M10S | 10 Hz | ① | ✅ |
| B06 | **Vitesse Doppler 3D** | MAX-M10S | 10 Hz | ① | ✅ **±0,05 m/s — l'ancre du système** |
| B07 | Route sol | MAX-M10S | 10 Hz | ① | ✅ |
| B08 | **Qualité GNSS** — nsat, C/N₀, précision, type de fix | MAX-M10S | 10 Hz | ① | ✅ la qualité est une donnée |
| B09 | Impulsion PPS | MAX-M10S | 1 Hz | ① | ✅ |
| B10 | Pression atmosphérique | BME280 | 10 Hz | ① | ✅ |
| B11 | Température ambiante | BME280 | 10 Hz | ① | ✅ |
| B12 | Humidité | BME280 | 10 Hz | ① | ✅ |
| B13 | **Tension et courant de la carte** | AXP2101 | 1 Hz | ② | ✅ auto-mesure de l'autonomie |
| B14 | Horodatage absolu | PCF8563 | — | ① | ✅ |
| B15 | **RSSI, SNR, pertes** par paquet | SX1262 | par paquet | ③ | ✅ |

**Débit total : ~32 ko/s.** 330 ko par run de speedrun, sur 8 Mo de PSRAM.

## 2.2 DÉRIVÉ — 25 grandeurs calculées

| # | Grandeur | À partir de | Où | |
|---|---|---|---|---|
| D01 | Base de temps disciplinée µs | compteur + PPS | ① | ✅ |
| D02 | **Assiette** — roulis, tangage | accel + gyro | ① léger · ④ complet | ✅ |
| D03 | **Cap** — lacet | gyro intégré recalé sur la route GPS | ④ | ✅ pas de magnétomètre |
| D04 | Biais de gyro estimé en ligne | segments rectilignes stabilisés | ④ | ✅ |
| D05 | **Accélération longitudinale vraie** | force spécifique − gravité projetée | ④ | ✅ |
| D06 | **Accélération latérale vraie** | idem | ④ | ✅ |
| D07 | Vitesse haute cadence | IMU ancrée sur le Doppler | ④ | ✅ |
| D08 | Distance parcourue | ∫ Doppler, pas ∫ positions | ④ | ✅ |
| D09 | Altitude relative, pente | baromètre + GPS | ④ | ✅ |
| D10 | **Densité de l'air ρ** | P, T, humidité | ④ | ✅ rend les runs comparables |
| D11 | **Angle de dérive β** | cap − route sol | ④ | ✅ mesure directe du drift |
| D12 | **Dérivée de dérive β̇** | a_lat / v − ω_z | ④ | ✅ estimateur indépendant de D11 |
| D13 | Adhérence utilisée μ | √(a_long² + a_lat²) / g | ④ | ✅ |
| D14 | **Niveau de perturbation EM** | ‖B‖ − offset relevé au repos | ① | ✅ |
| D15 | Spectre vibratoire | FFT, esp-dsp | ② et ④ | ✅ |
| D16 | **Ordre de rotation de roue** — 14 → 281 Hz | suivi de raie | ① | ⚠️ |
| D17 | **Ordre de rotation moteur** — 563 → 844 Hz | suivi de raie | ① | ⚠️ |
| D18 | **Amplitude d'ondulation de couple** — 1,1 → 1,7 kHz | suivi de raie | ① | ⚠️ |
| D19 | **Vitesse de roue** | D16 × π × Ø_pneu | ④ | ⚠️ |
| D20 | **Rapport final mesuré** | D17 / D16 | ④ | ⚠️ supprime une inconnue de configuration |
| D21 | **Taux de patinage** | (v_roue − v_Doppler) / v_roue | ④ | ⚠️ |
| D22 | Rayon de pneu effectif | v / 2πf en roue libre | ④ | ⚠️ mesure le gonflement centrifuge |
| D23 | **Courant pack** | champ calibré | ④ | ⚠️ exige les câbles + et − séparés |
| D24 | **Courant par moteur** | 3 axes de champ, moindres carrés | ④ | 🔬 |
| D25 | Vitesse air | pression dynamique au baromètre | ④ | 🔬 |

## 2.3 INFÉRÉ — 8 modèles physiques

| # | Grandeur | Modèle | Où | |
|---|---|---|---|---|
| I01 | **CdA, C_rr** | ajustement `dv/dt = −(a₀ + b·v²)` sur décélération en roue libre | ④ | ✅ |
| I02 | **Force de traction** | `m·a + ½ρ·CdA·v² + C_rr·m·g` | ④ | ✅ |
| I03 | **Puissance mécanique** | `F × v` | ④ | ✅ **sans capteur de courant** |
| I04 | Énergie du run | ∫ P dt | ④ | ✅ proxy de charge thermique |
| I05 | **Vitesse de pointe atteignable** | `(P / ½ρ·CdA)^⅓` | ④ | ✅ le véhicule est limité par la traînée |
| I06 | Enveloppe d'adhérence | nuage g-g et son contour | ④ | ✅ |
| I07 | **Température de bobinage estimée — I²t** | modèle thermique de `architecture.md` §6.5 | ④ | ⚠️ dépend de D23 |
| I08 | Vent | v_air − v_sol | ④ | 🔬 dépend de D25 |

## 2.4 ÉVÉNEMENTS — 13 faits horodatés

> Ce sont eux qui structurent l'analyse : on découpe et on compare **autour des
> événements**, pas autour de fenêtres arbitraires.

| # | Événement | Détection | Où | |
|---|---|---|---|---|
| E01 | **Début / fin de run** | seuils accélération + vitesse | ① | ✅ |
| E02 | **Impact** | pic de ‖force spécifique‖ | ① | ✅ |
| E03 | **Décollage** | ‖f‖ ≈ 0 pendant > 50 ms | ① | ✅ |
| E04 | Atterrissage et g d'impact | pic suivant E03 | ① | ✅ |
| E05 | **Tonneau / tête-à-queue** | ∫ω_z, attitude hors gabarit | ① | ✅ |
| E06 | **Écrêtage capteur** | borne atteinte — **valeur conservée** | ① | ✅ |
| E07 | Perte ou dégradation du fix | qualité GNSS | ① | ✅ |
| E08 | **Perte du lien radio** | silence côté sol | ③ | ✅ |
| E09 | Défaut système — SD, sous-tension, capteur muet, tampon | supervision | ① | ✅ |
| E10 | Glisse, drift | β et β̇ hors gabarit | ④ | ⚠️ |
| E11 | Franchissement de ligne, tour complet | position vs ligne relevée | ④ | ✅ |
| E12 | **Désynchronisation d'ESC** | croisement de 4 indices — §2.7 | ④ | ⚠️ |
| E13 | Transitions d'état et d'énergie | machine à états | ① | ✅ |

## 2.5 ANALYSÉ — 15 sorties par run

| # | Analyse | |
|---|---|---|
| A01 | **Vitesse de pointe** horodatée, à ±0,05 m/s | ✅ |
| A02 | **Temps sur 100 / 400 / 1000 m** | ✅ |
| A03 | Courbes v(t), a(t), profil du lancement | ✅ |
| A04 | **Diagramme g-g** et taux d'exploitation de l'enveloppe | ✅ |
| A05 | Trace de trajectoire | ✅ |
| A06 | **Temps au tour, temps par secteur** | ✅ |
| A07 | **Delta-time** par rapport au tour de référence | ✅ |
| A08 | Écart latéral à la ligne de référence, virage par virage | ✅ |
| A09 | Points de freinage et de remise des gaz vs référence | ✅ |
| A10 | **FFT vibratoire** et identification des raies | ✅ |
| A11 | **Carte de rugosité** du circuit, indexée sur la position | ✅ |
| A12 | Qualité du lien vs distance | ✅ |
| A13 | **Corrélation perturbation EM ↔ C/N₀, ↔ pertes radio, ↔ erreurs de bus** | ✅ |
| A14 | Bilan énergétique et thermique du run | ⚠️ |
| A15 | **Rapport de run généré**, avec les réponses aux questions du projet | ✅ |

## 2.6 APPRIS — 10 fonctions multi-run

> Toutes tournent **sur le PC, entre les runs**, sur quelques dizaines
> d'échantillons. Le firmware n'applique jamais qu'un coefficient.

| # | Fonction | Méthode | |
|---|---|---|---|
| L01 | **Tour de référence, meilleure ligne** | sélection sur l'historique | ✅ |
| L02 | **Tour théorique optimal** | somme des meilleurs secteurs | ✅ |
| L03 | **Suggestions de pilotage localisées** | comparaison secteur par secteur | ⚠️ |
| L04 | Évolution de l'enveloppe d'adhérence | régression sur la session — proxy d'usure pneu | ⚠️ |
| L05 | Classification d'événements — glisse, saut, spin | apprentissage supervisé léger sur signature IMU + β | ⚠️ |
| L06 | **Signature vibratoire saine → anomalie mécanique** | référence + détection d'écart | ⚠️ |
| L07 | Calibration du modèle thermique | ajustement sur les pics observés | ⚠️ |
| L08 | **Calibration magnétomètre → ampères** | contre une pince DC, une fois | ⚠️ |
| L09 | Prédiction du temps au tour en cours | extrapolation du delta-time | ✅ |
| L10 | Meilleur profil de lancement | comparaison des départs enregistrés | ⚠️ |

## 2.7 Les quatre indices de la désynchronisation d'ESC

C'est la fonction n° 1 du README racine, et elle repose sur un **croisement**,
pas sur un capteur.

| Indice | Source | Un ESC décroche | Le pilote lève |
|---|---|---|---|
| Accélération longitudinale | D05 | **−50 %** | négative |
| Ordre mécanique moteur | D17 | **persiste** | persiste |
| Ondulation de couple | D18 | **÷ 2** | s'éteint |
| Champ magnétique | D14 / D23 | **rupture asymétrique** | chute franche |

> Aucun de ces indices ne suffit seul. **Les quatre ensemble ne laissent pas
> d'autre explication.** ⚠️ Les amplitudes de référence s'apprennent sur les
> premiers runs (L08), elles ne se supposent pas.

## 2.8 SOCLE — 18 fonctions système

| # | Fonction | Où | |
|---|---|---|---|
| S01 | Machine à états complète, énergie **décidée** | ① | ✅ *(voir ⁽¹⁾)* |
| S02 | Ring buffer PSRAM | ② | ✅ |
| S03 | **Mode RAFALE** — zéro écriture SD pendant le run | ② | ✅ |
| S04 | **Mode CONTINU** — sessions longues | ② | ✅ |
| S05 | **Pré-déclenchement** ≥ 10 s | ② | ✅ |
| S06 | En-tête de run complet | ② | ✅ |
| S07 | CRC + numéro de séquence + battement + pied de run | ① ② ③ | ✅ |
| S08 | Contrôles de plausibilité à 4 niveaux | ① et ④ | ✅ |
| S09 | Modes dégradés explicites et annoncés | ① et ④ | ✅ |
| S10 | **3 modes radio** — Classique, Max, Balise | ① | ✅ *(voir ⁽⁵⁾)* |
| S11 | Puissance d'émission adaptative à la distance | ① | ✅ |
| S12 | Voie montante — armer, marquer, réveiller | ③ | ✅ *(voir ⁽²⁾)* |
| S13 | Configuration sur carte SD, protégée par CRC | ② | ✅ |
| S14 | Console USB CDC | ② | ✅ |
| S15 | Auto-test au boot, bloquant | ① | ✅ |
| S16 | Chien de garde par tâche | ① | ✅ |
| S17 | **Gestion d'énergie — 6 états atteignables**, politique appliquée en partie | ① | ⚠️ *(voir ⁽³⁾)* |
| S18 | Vidange WiFi au stand | ② | ❌ *(voir ⁽⁴⁾)* |

**⁽¹⁾ S01 — la machine à états est complète et vérifiée ; la politique
d'énergie qu'elle rend n'est appliquée qu'en partie.** `etats.cpp` ne touche
aucun périphérique par construction : il *décide*, l'application *applique*.
La décision est intégralement écrite, vérifiée à la compilation
(`static_assert`) et exercée sans carte par `firmware/vehicule/tests/test_etats.cpp`
(55 vérifications, 0 échec). Ce qui manque est du côté de l'application : voir
§1.1 et §1.2 bis.

**⁽²⁾ S12 — « demander un résumé » est reporté en phase B**, et le firmware le
dit : `principal.cpp`, voie montante, `default: break; /* RESUME : phase B */`.
`RADIO_CMD_RESUME` (code 4) est défini, émis par la station sol sur appui moyen,
compté à la réception — **et non exécuté à bord**. Les trois autres commandes
sont opérationnelles. « Réveiller » n'est pas une commande dédiée : **toute**
commande montante appelle `etats_signaler_activite(ACTIVITE_COMMANDE_SOL)` et
sort donc de VEILLE.

**⁽³⁾ S17 — corrigé, ex-« 4 états » ✅.** Deux écarts, tous deux établis :
- **Le nombre d'états.** La machine en compte 7, dont **6 atteignables** :
  BOOT, STAND, VEILLE, ARMÉ, RUN, REFROIDISSEMENT. `SOMMEIL` est **retiré**
  (§1.4, `phase-0.md` §3.1 D4). Le « 4 états » de la ligne d'origine désignait
  les quatre états d'énergie STAND/VEILLE/SOMMEIL/ARMÉ ; il n'en reste **trois**.
- **L'autonomie restante estimée.** Elle est écrite et testée, mais en pratique
  elle ne publiera aucun pourcentage : le seuil de courant au repos n'est
  franchi dans aucun état atteignable (§1.6). Elle **annonce son invalidité**
  (`ENERGIE_SOC_INITIAL_INCONNU`) au lieu d'inventer un chiffre — c'est le
  comportement voulu, ce n'est pas une fonction disponible.

**⁽⁴⁾ S18 — corrigé, ex-✅ (`phase-0.md` §3.2 D13).** ⚠️ **Il n'existe aucune
ligne de code de vidange WiFi.** `grep -i wifi` sur `firmware/vehicule/src` ne
trouve que des commentaires : aucun pilote WiFi, aucun Bluetooth, aucun point
d'accès, aucun serveur HTTP. La seule trace est `etats_wifi_bt_autorises()`
(`etats.cpp`) — la fonction qui gouvernerait la politique ENF-404 / EF-209 —
qui **n'est appelée nulle part**. La vidange d'un log se fait aujourd'hui
**en retirant la carte microSD**, ou par la console USB CDC (S14).

> Ce qu'il faudrait pour passer S18 à ✅ : un AP WiFi levé **et refusé hors
> STAND**, un serveur HTTP servant les fichiers de `Journal`, et l'appel de
> `etats_wifi_bt_autorises()` à chaque transition pour couper l'AP en sortant
> de STAND. ⚠️ ENF-404 est une contrainte de **cohabitation radio** : le WiFi
> partage la bande 2,4 GHz avec la liaison de commande AFHDS3. Un AP qui reste
> levé pendant un run ne dégrade pas la télémétrie — **il dégrade le pilotage
> de la voiture.** C'est pour cela que la coupure doit être écrite en même
> temps que l'AP, jamais après.

**⁽⁵⁾ S10 — les trois modes tiennent leur cadence, et c'est maintenant
CALCULÉ** (`phase-0.md` §3.1 D2 et D3). Les trames radio portaient les charges
du journal : un paquet CHAUD de **50 o**, une demande de **68,7 %** du canal en
CLASSIQUE pour 50 % accordés au trafic périodique, donc une cadence d'état
réellement tenable de **17,3 Hz pour 25 exigés** (EF-302a) — pendant que
l'occupation *mesurée* affichait ~500 ‰, une valeur d'apparence saine. Et la
trame lente ne portait **aucune position**, y compris en BALISE où elle est la
seule émise : le mode fait pour retrouver la voiture ne disait jamais où elle
était (D3).

Les deux charges radio sont désormais des types à elles (`AircChaud` 16 o,
`AircFroid` 25 o — `airc_trames.h`), la position est dans la trame lente **dans
les trois modes**, et le plafond de trafic périodique est **par mode** (MAX
demande structurellement plus de canal que CLASSIQUE : SF8 double le temps de
symbole).

| Mode | Demande | Plafond du mode | Cadence tenue | EF-304 |
|---|---|---|---|---|
| CLASSIQUE | 47,6 % | 50 % | 25 Hz / 5 Hz | ✅ |
| MAX | 52,5 % | 56 % | 15 Hz / 3 Hz | ✅ |
| BALISE | 4,9 % | 50 % | 1 trame / 5 s, **avec position** | ✅ |

Ces chiffres ne sont pas recopiés : `firmware/vehicule/tests/test_radio.cpp`
(46 vérifications, 0 échec) les recalcule à partir des tables du firmware, fait
tourner le gestionnaire dix secondes contre une radio de banc, et **vérifie en
plus que l'ancien contenu de 50 o serait encore refusé aujourd'hui** — sans ce
témoin, rien ne prouverait que le banc mesure quelque chose.

## 2.9 RESTITUTION — 12 sorties

| # | Fonction | Où | |
|---|---|---|---|
| R01 | **Dashboard live**, latence perçue < 100 ms | ④ | ✅ |
| R02 | **Delta-time live**, affiché en grand | ④ | ✅ |
| R03 | **Alertes hiérarchisées** WARNING / CAUTION / ADVISORY | ④ | ✅ |
| R04 | Alertes sonores distinctes | ④ | ✅ |
| R05 | Master warning / caution + liste détaillée | ④ | ✅ |
| R06 | Inhibition par phase | ④ | ✅ |
| R07 | Trace en direct sur fond de tour de référence | ④ | ✅ |
| R08 | État système, qualité de lien, **autonomie restante** | ④ | ✅ |
| R09 | OLED de bord — état, erreurs, décompte | ② | ✅ |
| R10 | OLED de la station sol — essai sans PC | ③ | ✅ |
| R11 | **Résumé de run émis par radio après la ligne** | ② | ✅ |
| R12 | Export colonnaire et texte, rejeu | ④ | ✅ |

---

# PARTIE 3 — RÉCAPITULATIF

## 3.1 Le compte

**Après l'audit adversarial du 2026-08-02 :**

| Niveau | ✅ Établi | 🧪 Expérimental | ⛔ Coupé | Total |
|---|---|---|---|---|
| Signaux bruts | 15 | — | — | 15 |
| Grandeurs dérivées | 15 | **7** *(D16-D22)* | 3 *(D23-D25)* | 25 |
| Modèles inférés | 6 | — | 2 *(I07, I08)* | 8 |
| Événements | 12 *(dont E12-bis, E10 réécrite)* | — | 1 | 13 |
| Analyses par run | 14 *(dont A13)* | 1 *(spectre)* | 1 *(A14)* | 16 |
| Fonctions apprises | 3 + **L10-D** | 1 *(L06r)* | 5 | 10 |
| Socle système | 18 | — | — | 18 |
| Terrain | 5 | — | — | 5 |
| Restitution | 12 | — | — | 12 |
| **Total** | **~100** | **9** | **12** | **121** |

> **Aucune des 99 fonctions établies n'a bougé.** Ce sont les chaînes
> expérimentales qui tombent ou passent derrière la cloison — celles qui
> reposaient sur des raies spectrales et sur un étalonnage deviné.
>
> **Il ne reste plus une seule fonction « à valider » dans le périmètre
> fiable.** C'était l'objectif.

## 3.2 Ce que ça coûte

| | |
|---|---|
| Capteurs achetés en plus | **aucun** |
| Soudure | **aucune** |
| Débit de log | 32 ko/s — 330 ko par run |
| PSRAM utilisée | 4 % de 8 Mo |
| Cœur temps réel | ~3 % |
| Canal radio | **47,6 %** en CLASSIQUE · 52,5 % en MAX · 4,9 % en BALISE *(recalculé au défaut D2 ; le « 42 % » supposait une trame d'état de 18 o qui n'existait pas)* |
| UART | 1 sur 3 |
| **Autonomie** | **8 journées de piste par charge**, et des mois en sommeil |

## 3.3 Les 19 « à valider », triés par ce qui les débloque

Ce ne sont pas 19 questions ouvertes. Ce sont **trois chaînes** et un paquet de
fonctions qui attendent des données de toute façon.

### Chaîne 1 — les ordres vibratoires *(7 fonctions)*

`D16 → D19 → D21 → D22` et `D17 → D18 → D20 → E12`

| Ce qu'il faut | Qui répond |
|---|---|
| ⚠️ **Que le montage laisse passer les raies** | **un essai comparatif** — voir `materiel.md` §5bis |
| Un premier log de roulage, même lent | **les données** |
| Le Ø pneu réel, pour convertir en vitesse | **toi** |

> ⚠️ **La condition n° 1 est le montage, pas les données.** Une mousse souple
> atténue les ordres moteur de 42 à 55 dB. Vingt minutes d'essai comparatif —
> mousse puis rigide — décident du sort des sept fonctions.
>
> Ensuite, **une seule FFT sur un seul log répond pour les sept.**

### Chaîne 2 — magnétomètre → courant *(3 fonctions)*

`D14 → D23 → D24`

| Ce qu'il faut | Qui répond |
|---|---|
| Que les câbles **+ et −** soient écartés près de la carte | **toi** — c'est du cheminement, pas de la soudure |
| Que les deux faisceaux moteur aient des **chemins distincts** | **toi** |
| La masse du véhicule, pour l'étalonnage indirect | **toi** |

> ⚠️ **Le niveau 1 — moniteur de perturbation — marche sans aucune de ces
> conditions.** Elles ne conditionnent que la conversion en ampères.
>
> **Sans pince ampèremétrique**, l'étalonnage passe par la physique (§3.4) : le
> courant est présenté en **relatif**, jamais en absolu.
>
> **`I07` — modèle thermique I²t — est sorti de la chaîne** : l'équilibrage
> thermique est abandonné, et sans lui le modèle n'a plus de consommateur. La
> charge électrique du run reste journalisée, sans alerte.
>
> **`D24` garde une justification** : savoir **quel** moteur a décroché, comme
> 4ᵉ indice de la détection de désynchronisation.

### Chaîne 3 — les fonctions apprises *(7 fonctions)*

`L03 à L08, L10` — elles attendent **plusieurs runs**, par construction. Rien à
décider, rien à valider avant d'avoir des données. Elles se conçoivent maintenant
et se calibrent plus tard.

### Isolées *(3 fonctions)*

| | Ce qu'il faut |
|---|---|
| `I01` CdA identifié | une décélération en roue libre, **drag brake à 0 %** |
| `E10` glisse | des données de virage — donc la touring |
| `D25 / I08` baromètre-Pitot, vent | corrélation avec la vitesse Doppler, sur un run rapide |

## 3.4 Voie de repli si aucune pince ampèremétrique

L'étalonnage magnétomètre → ampères peut se faire **sans instrument externe**, en
bouclant sur la physique déjà en place :

```
P_mécanique = F_traction × v            ← I02, I03, déjà établis
P_électrique ≈ P_mécanique / η          ← η ≈ 0,5 au point de puissance max
I_pack ≈ P_électrique / U_pack          ← U_pack ≈ 44 V en charge
```

Précision médiocre en absolu — le rendement et la tension sous charge sont des
hypothèses — mais **le gain est linéaire, donc le relatif est bon**. Suffisant
pour l'équilibrage entre les deux moteurs et pour le suivi run à run, insuffisant
pour un modèle thermique absolu.

> Une pince DC (≥ 600 A) coûte 30 à 60 € et rend la chaîne exacte. **Sans elle,
> on garde le relatif ; on perd l'absolu.** Décision prise : on fait sans.

## 3.5 Protocole du premier essai

Premier log prévu : **des runs d'essai de speedrun tranquilles**. C'est le
meilleur cas possible — et deux choses le rendent favorable :

| | |
|---|---|
| **Les fréquences descendent** | à 150 km/h : roue 121 Hz, moteur ~300 Hz, électrique ~600 Hz. Toute la marge du monde sous Nyquist |
| **La vibration baisse** | moins d'écrêtage du ±16 g, donc les deux montages sont exploitables |

### La séance qui répond à presque tout

```
0.  STAND   auto-test · fix GNSS · calibration IMU au repos
            offset magnétomètre à courant nul
            ── note l'orientation exacte de la carte et son déport
               par rapport au centre de gravité

1.  ESSAI MOTEUR SÉPARÉ, à l'arrêt ou très lentement
            un moteur seul → relever le vecteur de champ
            l'autre seul   → relever le vecteur de champ
            ── décide D24 : les signatures sont-elles colinéaires ?
            ── 5 minutes, aucun risque

2.  RUN A — montage MOUSSE
            lancement · montée en vitesse · palier
            ── puis GAZ COUPÉS, drag brake à 0 %, laisser rouler
               jusqu'à l'arrêt ou presque
            ── la décélération en roue libre DONNE CdA ET C_rr

3.  RUN B — montage RIGIDE, même profil
            ── comparer l'amplitude des raies à 121 / 300 / 600 Hz
            ── comparer le taux d'écrêtage
            ── décide la chaîne 1 tout entière

4.  STAND   vidange WiFi · analyse
```

### Ce que cette séance tranche

| Décidé | Par quelle étape |
|---|---|
| Le montage définitif — mousse ou rigide | 2 vs 3 |
| **D16 à D22** — toute la chaîne vibratoire | 2 vs 3 |
| **D24** — séparation des deux moteurs | 1 |
| **I01, I02, I03, I05** — CdA, force, puissance, vitesse de pointe prédite | la décélération de 2 |
| **D23** — le champ suit-il le courant | 2 croisé avec I02 |
| **D25** — le baromètre voit-il la pression dynamique | 2 |
| Les cadences réelles, la gigue, la charge CPU, les marges de pile | tout le log |
| La consommation réelle dans chaque état | tout le log |

> **Deux runs et cinq minutes d'essai statique.** C'est ce qui sépare une
> conception sur le papier d'une baseline qu'on sait vraie.

⚠️ **La seule condition à ne pas oublier : drag brake à 0 % sur les deux MAX5.**
Sans ça, la décélération en roue libre est polluée par le freinage
électromagnétique, et `CdA` sort faux — donc la force, la puissance et la vitesse
de pointe prédite avec.
