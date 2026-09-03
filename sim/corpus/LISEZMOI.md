# `corpus/` — les logs de référence

> **Versionné dans git, volontairement.** Le `.gitignore` exclut `*.bin` partout
> sauf ici — motif `!software/sim/corpus/**/*.bin`, vérifiable par
> `git check-ignore -v software/sim/corpus/nominal-speedrun.bin`.

## À quoi il sert

CDC **EX-09** : *« Toute analyse DOIT être re-exécutable sur tout log antérieur.
Un corpus de logs de référence DOIT être maintenu et rejoué à chaque évolution. »*

C'est ce qui rend une mise à jour **prouvable au lieu d'être un pari**. Sans
corpus versionné, « le format évolue sans casser les anciens logs » est un vœu
pieux.

## Les quatre fichiers qui font tourner tout ça

| Fichier | Rôle |
|---|---|
| `sim/generer_corpus.py` | fabrique les `.bin` et écrit `manifeste.json` |
| `manifeste.json` | pour chaque log : graine, **ligne de commande réellement exécutée**, SHA-256, et ce qu'il teste |
| `references.json` | les **résultats attendus** de la chaîne PC, indicateur par indicateur |
| `sim/replay.py` | rejoue tout, compare, et **échoue bruyamment** |

```bash
python sim/replay.py              # rejoue et compare      → 0 si rien n'a bougé
python sim/replay.py --verifier   # auto-vérification du comparateur
python sim/generer_corpus.py      # refabrique le corpus (bit pour bit identique)
python sim/generer_corpus.py lister   # le mandat de chaque cas
```

État au 2026-08-05 : **12 cas, 22 Mo, 2 906 indicateurs comparés, 0 écart**,
rejeu complet en **7 s**. Le corpus se refabrique **bit pour bit à l'identique**
(vérifié : `sha256sum -c` après regénération complète).

## Le contenu réel

Chaque entrée justifie sa présence par **ce qu'elle teste**. Le mandat complet
de chaque cas vit dans `sim/generer_corpus.py` (`CAS`) et est recopié dans
`manifeste.json` ; voici le résumé.

| Log | Graine | Ce qu'il teste — et qui ne se teste nulle part ailleurs |
|---|---|---|
| `nominal-speedrun.bin` | 1001 | Le cas de référence. Seul cas où la chaîne complète tourne, **identification aérodynamique comprise** : la roue libre est la seule phase qui sépare `CdA` de `C_rr`. |
| `nominal-touring.bin` | 1002 | Palier long (20 s) et lacet ample (25°). Le speedrun roule presque droit : c'est le **seul cas qui charge l'axe latéral** et fait travailler le recalage de cap. |
| `defaut-capteur-muet-gnss.bin` | 1003 | Classe *capteur muet*. **EX-08** : les analyses s'activent sur ce qui est réellement présent ; un log sans GNSS se traite en désactivant vitesse de pointe, distance et aéro — au lieu de publier des zéros. |
| `defaut-ecretage.bin` | 1004 | Classe *écrêtage*. **EF-613** : au-delà de la pleine échelle la valeur vraie est *supérieure* à la valeur lue, donc l'intégration est **refusée**, pas corrigée. |
| `defaut-perte-fix.bin` | 1005 | Classe *perte de fix*. 3 s sans fix (9,0–12,0 s) en plein palier : les points sont **exclus** des ancres, le pourcentage exclu est annoncé, le trou n'est pas interpolé en silence. |
| `defaut-corruption-trame.bin` | 1006 | Classe *corruption*. Le CRC16 **rejette** au lieu de livrer du plausible et faux ; **ENF-306** : 855 CRC faux, 1 716 resynchronisations, 215 449 octets rejetés — comptés et republiés. |
| `defaut-derive-horloge.bin` | 1007 | Classe *dérive d'horloge*. 500 ppm : la durée publiée est celle du **véhicule** (53,9794 s contre 53,9524 s de temps vrai), pas une durée recalée en douce sur le PC. |
| `defaut-baisse-tension.bin` | 1008 | Classe *baisse de tension*. 300 mV/s jusqu'au plancher : rien dans la chaîne ne compense ni n'écrête la mesure (**EF-254**, **ENF-301**). |
| `defaut-blocs-manques.bin` | 1009 | Classe *perte d'échantillons et gigue*. Distincte de la corruption : ici les trames sont **intègres**, c'est l'axe des temps qui est troué. 13 600 échantillons perdus, déclarés par le pied de run. |
| `defaut-derive-biais-gyro.bin` | 1010 | Classe *dérive de biais gyroscopique*, 2 °/s². Seul cas qui exerce l'**estimation en ligne du biais** de l'ESKF — la seule boucle du filtre qui corrige une erreur qui *grandit* au lieu d'osciller. Résultat figé : les recalages de gravité s'effondrent (5 327 → 289), le désaccord entre les deux estimateurs de dérive explose (4,1° → 2 058,1°) et `traj.accord` le dit — mais pas la liste d'avertissements en tête de rapport (voir les réserves). |
| `tronque-sans-pied.bin` | — | **Le cas qui distingue une fin normale d'une coupure d'alimentation.** Coupé au milieu d'une trame : la trame partielle n'est jamais émise, `crc_faux` reste **nul** (une coupure n'est pas une corruption), et l'absence de pied est **annoncée** en tête de rapport. |
| `type-inconnu.bin` | — | **EX-02.** Voir ci-dessous. |

Les deux derniers logs sont **dérivés** de `nominal-speedrun.bin` par des outils
en ligne de commande (`generer_corpus.py tronquer` et `… type-inconnu`), dont
l'invocation exacte est dans le manifeste.

## EX-02 — un décodeur doit lire toutes les versions de format ≥ 1

`type-inconnu.bin`, c'est `nominal-speedrun.bin` **augmenté de 61 trames d'un
type que ce décodeur ne connaît pas** : `0x42` (ordinaire) et `0x8F` (futur *et*
expérimental), de charges 0, 8 et 200 octets, insérées sur des frontières de
trames — **y compris avant l'en-tête de run et après le pied**.

Aucun octet du flux d'origine n'est modifié. `replay.py` peut donc exiger la
formulation la plus dure de l'exigence :

> tous les indicateurs de `type-inconnu` sont **identiques à ceux de
> `nominal-speedrun`**, sauf trois : le compteur de types inconnus, sa
> republication au niveau du log, et l'avertissement en tête de rapport.

Ni CRC faux, ni resynchronisation, ni octet rejeté, ni trame malformée : un type
non reconnu est **ignoré**, pas subi. Et le rapport le **dit** — *« 61 trame(s)
de type inconnu ignorées — log plus récent que ce décodeur »* — au lieu de le
laisser passer inaperçu (EF-411 : un fait, pas une conclusion).

C'est ce qui garantit qu'une évolution du protocole ne rendra jamais un log
antérieur illisible.

## Ce que `references.json` fige — et ce qu'il ne fige pas

⚠️ **Il fige le COMPORTEMENT, pas la vérité physique.** Une référence n'affirme
pas que `CdA` vaut 0,030 m² ; elle affirme que la chaîne, **sur ce log**, rend
ce chiffre. Si le chiffre était faux, le rejeu le figerait tel quel.

La justesse se juge ailleurs : `fake_vehicule.py` connaît la vérité terrain, et
chaque module PC porte son auto-vérification. Le rejeu, lui, juge la
**stabilité**. Les deux sont nécessaires ; aucun ne remplace l'autre.

Quelques valeurs figées de `nominal-speedrun.bin`, pour donner l'échelle — la
vérité terrain injectée par le simulateur est `CdA = 0,030 m²`, `C_rr = 0,020` :

| Grandeur | Valeur figée |
|---|---|
| `aero.cda` | 0,030 550 m² ± 0,001 07 — R² = 0,896, sur 380 points de 4,0 à 40,0 m/s |
| `aero.c_rr` | 0,019 62 ± 0,004 37 — l'incertitude vaut 22 % de la valeur (elle en valait 77 % avant que la roue libre descende jusqu'à 4 m/s : c'est le bas de la plage qui sépare le roulement de la traînée) |
| `pointe.vitesse` | 42,134 m/s |
| `air.rho` | 1,198 85 kg/m³ |
| `decode.trames_ok` | 8 207, dont 0 CRC faux et 0 malformée |

### Comment la comparaison mord

* entiers, booléens, textes : **à l'identique**. Un motif d'indisponibilité qui
  change de mot est une régression — c'est ce texte que l'opérateur lit pour
  savoir pourquoi un chiffre manque (ENF-306) ;
* `None` ≠ `0,0`, et `1` ≠ `True` : une grandeur indisponible qui devient un
  zéro est le défaut central que le CDC interdit ;
* flottants : écart **relatif** ≤ `--tolerance`, par défaut **1e-9**. Les mêmes
  octets, le même code et la même machine doivent rendre le même bit ;
* un indicateur qui **disparaît** ou qui **apparaît** est signalé : dans les
  deux cas, plus personne n'a jugé sa valeur.

`python sim/replay.py --verifier` prouve ces règles sur des cas construits — un
détecteur de régression qui ne détecte rien est pire qu'aucun détecteur.

## Quand un rejeu échoue

Trois catégories, volontairement distinguées par `replay.py` :

1. **LE RÉFÉRENTIEL A BOUGÉ** — le SHA-256 d'un `.bin` ne correspond plus au
   manifeste. Ce n'est pas une régression d'analyse : c'est le point de
   comparaison lui-même qui a changé, et plus rien n'est comparable.
2. **UNE ANALYSE A CHANGÉ DE RÉSULTAT** sur un log antérieur. C'est la
   régression que ce fichier existe pour attraper.
3. **UN INVARIANT EST VIOLÉ** — aujourd'hui EX-02, qui ne dépend d'aucune valeur
   figée.

> ⚠️ **Ne jamais refiger les références pour faire taire un écart.** Un écart
> s'explique d'abord. `--figer` réécrit `references.json` : c'est un acte
> délibéré, à faire après avoir **lu et jugé** les nouveaux chiffres.

## Réserves connues sur le contenu actuel

Le corpus est simulé. Quatre limites, à lever quand elles pourront l'être :

* **`instant_zero` (EF-809b) est désormais exercé — et il révèle un écart.**
  Depuis l'assainissement du simulateur, le lancement traverse la bande de
  rétro-extrapolation 0,30–20 m/s en **2,37 s, soit 23 points GNSS à 10 Hz**
  (il en fallait 6, il y en avait 4 : la chaîne refusait de publier et le
  chemin nominal n'était couvert par aucun log). La chaîne publie maintenant
  une origine : `t0 = 2,916 s ± 0,030 s`, montée en poussée identifiée
  (1 964 ms). **La vérité terrain est 3,000 s** : l'origine publiée est 84 ms
  trop tôt, pour une incertitude annoncée de 30 ms. Le sens de l'erreur est
  celui qu'`instant_zero` annonce comme impossible (« jamais antérieure à
  l'origine physique »). Écart figé tel quel, à instruire : le modèle ajusté
  suppose une accélération qui monte **linéairement** vers un palier, alors
  que le lancement simulé monte en demi-sinus. Le simulateur ne sera pas
  aligné sur le modèle de l'estimateur — ce serait juger la chaîne sur une
  vérité taillée pour elle.
* **6 des 13 défauts injectables de `fake_vehicule.py` n'ont pas de cas** :
  valeur figée, saut de vitesse GNSS, dégradation du nombre de satellites,
  perte de paquets radio, carte SD saturée, gigue seule. Chacun a été écarté
  pour une raison précise, pas par oubli : la perte de paquets radio
  n'affecte **pas** le log véhicule (le simulateur le vérifie lui-même) ; la
  dégradation satellites lève le même `Q_FIX_DEGRADE` que la perte de fix
  déjà présente ; la valeur figée et le saut de vitesse ne lèvent aujourd'hui
  **aucun drapeau** dans le simulateur, donc aucun cas ne saurait dire ce que
  la chaîne doit en faire. Les ajouter demande d'abord de décider ce qui est
  attendu — pas d'ajouter un `.bin`.
* **Le rejeu a mis en évidence un trou dans `rapport.avertissements()`**, et le
  corpus le fige tel quel en attendant une décision : sur
  `defaut-derive-biais-gyro.bin`, le biais non estimé produit un désaccord de
  **2 058,1°** entre les deux estimateurs de dérive,
  or la liste d'avertissements **en tête de rapport reste vide** —
  `avertissements()` ne consulte jamais `trajectoire_droite()`, et
  `inertiel.sain` reste `True`. L'information existe, mais seulement dans la
  section trajectoire, plus bas que les résultats qu'elle invalide. Le jour où
  ce sera corrigé, le rejeu signalera l'écart : c'est exactement son rôle.
* **Aucun log réel, aucun terrain.** `analyser_tours` n'est donc pas rejoué. Le
  premier roulage doit ajouter au corpus un log réel par configuration
  significative — à commencer par l'essai **mousse vs rigide**, qui tranche
  7 fonctions (`baseline.md` §3.5).

## Ce qu'on n'y met pas

Les runs ordinaires. Le corpus est une **collection de cas**, pas une archive.
Chaque entrée doit justifier sa présence par ce qu'elle teste — un log qui ne
teste rien de plus qu'un autre coûte du temps de rejeu et donne l'illusion
d'une couverture.
