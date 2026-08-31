# Robustesse — erreurs, valeurs aberrantes, modes dégradés

> Un run de speedrun dure 10,3 s et ne se rejoue pas. Une valeur fausse acceptée
> silencieusement corrompt toute l'analyse ; une valeur vraie rejetée à tort fait
> disparaître l'événement qu'on cherchait. **Les deux erreurs coûtent le run.**

---

## 1. La règle fondatrice

> **On n'écrase jamais la donnée brute. On l'accompagne d'un drapeau de qualité.**

Le filtrage, le bornage et le rejet se font **en aval**, jamais dans le chemin
d'acquisition. Toute trame logue la valeur telle qu'elle est sortie du capteur,
plus un champ de drapeaux.

Sans cette règle, on perd définitivement la capacité de distinguer :

```
« la voiture a fait quelque chose d'extraordinaire »
                    de
« le capteur a menti »
```

Sur un véhicule à 97 m/s, c'est exactement la distinction qui compte.

### Corollaire : aberrant ≠ extrême

À 350 km/h, les valeurs **sont** extrêmes. Un seuil réglé sur « inhabituel »
rejettera précisément les instants intéressants.

> **Les bornes se règlent sur l'impossibilité physique, jamais sur la
> statistique.** Un détecteur d'anomalie appris peut *signaler*, il ne doit
> jamais *filtrer*.

---

## 2. Taxonomie des défaillances

| # | Classe | Comment ça se manifeste | Détecté par |
|---|---|---|---|
| D1 | **Panne franche** | pas de réponse sur le bus, identifiant faux | lecture, `WHO_AM_I` |
| D2 | **Valeur figée** | même valeur brute répétée | détecteur de variance nulle |
| D3 | **Écrêtage** | valeur collée à la pleine échelle | contrôle de borne |
| D4 | **Hors domaine** | valeur physiquement impossible | contrôle de borne |
| D5 | **Saut** | variation impossible entre deux échantillons | contrôle de vitesse ⚠️ §4 |
| D6 | **Bruit anormal** | variance qui explose | fenêtre glissante |
| D7 | **Dérive de biais** | erreur lente, invisible à l'instant | croisement avec une autre source |
| D8 | **Défaut temporel** | échantillon manqué, gigue, horloge qui dérive | écart d'horodatage, PPS |
| D9 | **Incohérence inter-capteurs** | GPS et IMU racontent deux histoires | innovation de l'EKF |
| D10 | **Trame corrompue** | CRC faux, longueur incohérente | `commun/` — et le fuzzer |
| D11 | **Perte de lien** | silence | station sol |
| D12 | **Défaut système** | SD pleine, sous-tension, pile saturée | supervision |

---

## 3. Les quatre niveaux de validation

```
niveau 0  AU CAPTEUR       bus, identifiant, horodatage        ① temps réel
niveau 1  PLAUSIBILITÉ     bornes, vitesse, valeur figée       ① temps réel
niveau 2  COHÉRENCE        innovation EKF, croisements         ④ PC
niveau 3  HISTORIQUE       écart aux runs passés               ④ PC
```

Les niveaux 0 et 1 sont dans **`firmware/commun/plausibilite.c`** — donc le même
code s'exécute à bord, sur la station sol et sur le PC. Les trois appliquent
exactement les mêmes règles, et ces règles sont testables au fuzzer sur desktop
(cf. [`stack.md`](stack.md) §2.3).

Chaque contrôle produit un bit dans le champ de qualité de la trame. **Aucun ne
modifie la valeur.**

---

## 4. Les bornes, chiffrées

### 4.1 Bornes physiques — rejet

| Grandeur | Borne | Justification |
|---|---|---|
| Vitesse GPS | **0 – 120 m/s** | 432 km/h, au-delà de tout objectif |
| Saut de vitesse entre fixes (10 Hz) | **≤ 8 m/s** | 5 g pendant 0,1 s = 4,9 m/s, marge ×1,6 |
| Saut de position entre fixes | **≤ 20 m** | 12 m de déplacement max + précision |
| Nombre de satellites | ≥ 5 pour un fix exploitable | en dessous : donnée marquée dégradée |
| Pression | **300 – 1100 hPa** | domaine du BME280 |
| Température ambiante | −40 – +85 °C | domaine du BME280 |
| Écart d'horodatage IMU | **1000 µs ± 50 µs** | au-delà : défaut temporel |
| Dérive horloge vs PPS | **≤ 1 ms/s** | au-delà : segment marqué |
| Valeur figée | **100 échantillons identiques** (100 ms) | un capteur vivant bruite toujours |

### 4.2 ⚠️ Le contrôle de vitesse est un piège sur les voies rapides

Un impact réel fait passer l'accéléromètre de 1 g à 16 g **en un échantillon**.
Un contrôle de vitesse de variation le rejetterait — et supprimerait précisément
l'événement le plus important du run.

> **Contrôle de vitesse de variation : oui sur les voies lentes** (GPS,
> baromètre, température). **Jamais sur l'accéléromètre ni le gyroscope.**

Sur ces deux voies, le seul contrôle légitime est celui de **l'écrêtage**, et il
**signale** au lieu de rejeter :

| Voie | Seuil de drapeau | Action |
|---|---|---|
| Accéléromètre | \|a\| > 15,5 g | drapeau `CLIP` — **valeur conservée** |
| Gyroscope | \|ω\| > 2000 °/s | drapeau `CLIP` — valeur conservée |

Une intégration sur un segment marqué `CLIP` est **fausse par construction** :
le PC doit refuser d'en tirer une vitesse, et le dire.

### 4.3 Le cas du baromètre

La pression dynamique atteint **5 690 Pa à 97,2 m/s** ([`signaux.md`](signaux.md)
§5.6), soit l'équivalent de 480 m d'altitude. Un contrôle de vitesse de variation
réglé sur une altitude plausible déclencherait à chaque accélération.

> Le contrôle du baromètre doit être **fonction de la vitesse** : la variation
> admissible inclut `½ρv²`. C'est un bon exemple du fait qu'un contrôle de
> plausibilité doit connaître le contexte du véhicule, pas seulement le capteur.

---

## 5. Politique de traitement : détecter → isoler → accommoder

Le vocabulaire vient de l'aéronautique et il s'applique tel quel.

| Étape | Règle |
|---|---|
| **Détecter** | tout contrôle qui échoue lève un drapeau, toujours logué |
| **Isoler** | on identifie la source, pas seulement le symptôme |
| **Accommoder** | on dégrade **explicitement** — jamais de substitution silencieuse |
| **Annoncer** | toute dégradation remonte au dashboard **et** au log |

### 5.1 L'échelle de dégradation

| Mode | Déclencheur | Ce qui reste | Ce qui tombe | Alerte |
|---|---|---|---|---|
| **NOMINAL** | — | tout | — | — |
| **GPS_DÉGRADÉ** | fix perdu, < 5 sat, saut rejeté | IMU, vibration, chocs, log | vitesse absolue, tours, delta-time, dérive | CAUTION |
| **IMU_DÉGRADÉE** | D1/D2 sur le QMI8658 | GPS, position, vitesse | assiette, dérive, vibration, chocs | WARNING |
| **ÉCRÊTÉE** | `CLIP` prolongé | tout, marqué | intégration inertielle | ADVISORY |
| **LOG_SEUL** | lien radio perdu | acquisition, log | dashboard, alertes live | CAUTION *(levée par le sol)* |
| **SAUVEGARDE** | sous-tension, SD saturée | vidange d'urgence du tampon | acquisition | WARNING |

> **Aucun de ces modes ne met la voiture en danger.** La carte n'actionne rien :
> une dégradation coûte de la donnée, jamais le contrôle du véhicule. C'est
> exactement ce qui autorise à itérer vite sur ce logiciel — et c'est la raison
> d'être du niveau 1 posé dans le README racine.

### 5.2 Fausses alarmes — le risque réel

Une alerte qui se déclenche à tort une fois est ignorée pour toujours. Trois
garde-fous :

1. **Confirmation** — N échantillons consécutifs, jamais un seul.
2. **Hystérésis** — le seuil de retour au calme est différent du seuil de
   déclenchement.
3. **Traçabilité** — chaque alerte logue les valeurs qui l'ont déclenchée, pour
   être rejugée après coup sur le rejeu.

Et une règle d'inhibition par phase : pas d'alerte impact au stand
([`features.md`](features.md) 7.2).

---

## 6. Robustesse numérique et mémoire

| Règle | Ce qu'elle évite |
|---|---|
| **Temps en `uint64_t` µs**, jamais en `float` | un `float` perd la milliseconde après 4 h |
| Renormalisation du quaternion à chaque pas | dérive numérique du filtre d'attitude |
| Compteurs **saturants**, jamais de débordement silencieux | un compteur qui repasse à zéro ment |
| **Aucune allocation dynamique après l'initialisation** | fragmentation, échec d'allocation en run |
| Piles dimensionnées, **high-water mark** relevé et logué | débordement de pile — panne muette la plus vicieuse |
| **Chien de garde par tâche**, avec battement de cœur | une tâche bloquée n'arrête pas les autres silencieusement |
| Détection de **baisse de tension** → vidange d'urgence | perte du tampon PSRAM à la coupure |
| **CRC sur le fichier de configuration** + repli sur les valeurs par défaut | une config corrompue au boot |
| Division protégée partout où `v` peut valoir 0 | `β = f(1/v)` explose à l'arrêt |

---

## 7. Intégrité du log et du lien

| Mécanisme | Ce qu'il rend détectable |
|---|---|
| **CRC16 par trame** | corruption |
| **Numéro de séquence par trame** | trou, réordonnancement, doublon |
| **Trame de battement chaque seconde** avec compteurs cumulés | un log tronqué dit quand même **combien** d'échantillons manquent |
| **Pied de run** écrit à la fermeture | distingue « run terminé » de « carte coupée en plein run » |
| Numéro de version du format dans l'en-tête | un vieux log reste lisible après évolution du protocole |
| Aucune confiance a priori côté réception | une trame radio corrompue **ne doit jamais** faire tomber la station sol ni le PC |

> Le dernier point est ce qui justifie de **fuzzer le parseur**. La station sol
> reçoit des octets issus d'un canal radio bruité : c'est une entrée hostile au
> sens strict.

---

## 8. Stratégie de test

### 8.1 Sans matériel

| Test | Cible | Outil |
|---|---|---|
| Tests unitaires natifs | `commun/` : trames, CRC, bornes | build desktop, exécution en ms |
| **Fuzzing du parseur** | robustesse à l'octet corrompu | libFuzzer / AFL |
| Tests de propriété sur les contrôles | « aucune entrée ne fait planter, aucune valeur valide n'est rejetée » | corpus généré |
| **Injection de fautes** | toute la chaîne | simulateur, §8.2 |
| Endurance | fuites, dérives de compteur | simulateur en continu pendant des heures |
| Rejeu | non-régression des algorithmes | corpus de logs réels |

### 8.2 Catalogue des défauts injectables par le simulateur

C'est la spécification de `sim/fake_vehicule.py`, et elle sort directement de la
taxonomie du §2.

| Défaut | Paramètre |
|---|---|
| Capteur muet | à partir de t |
| Valeur figée | voie, à partir de t |
| Écrêtage accéléromètre | amplitude d'impact |
| Saut de vitesse GPS | amplitude, instant |
| Perte de fix, puis reprise | durée |
| Dégradation du nombre de satellites | profil |
| Dérive de biais gyro | °/s par minute |
| Gigue et échantillons manqués | probabilité |
| Corruption de trame | probabilité par octet |
| Perte de paquets radio | taux, rafales |
| Dérive d'horloge vs PPS | ppm |
| Baisse de tension | rampe |
| SD saturée | seuil |

> Chaque défaut du catalogue doit produire **le bon drapeau, le bon mode dégradé
> et la bonne alerte** — et rien d'autre. C'est le critère de recette de toute la
> couche de robustesse, et il se vérifie **entièrement sans la voiture.**

### 8.3 Avec matériel

| Test | Quand |
|---|---|
| Débranchement à chaud de chaque capteur | dès la réception |
| Coupure d'alimentation en plein log | dès la réception |
| Portée réelle, taux de perte vs distance | première sortie |
| Ombrage radio par la carrosserie | première sortie |
| Vibration : la carte survit-elle à un run ? | première sortie |
| Correspondance des horodatages log ↔ flux sol | première sortie |
