# `commun/` — le noyau partagé

> **C'est le premier fichier du projet et tout en dépend.**
> Jalon **J1 — écrit le 4 août 2026**, CDC rev. G gelé.

## Ce que c'est

Un module en **C99 strict, sans aucune dépendance, sans allocation, sans
entrée/sortie, sans horloge**. Il prend des octets et rend des structures, ou une
erreur.

| Fichier | État | Rôle |
|---|---|---|
| `airc_trames.h/.c` | ✅ | protocole, sérialisation, analyseur en flux |
| `trame_lien.h/.c` | ✅ | charge de la trame LIEN (0x30) — la seule que le véhicule n'écrit pas : elle vient de la **station sol** (RSSI, SNR, pertes). Déplacée ici le 2 septembre 2026 ; tant qu'elle vivait dans `firmware/sol/src/`, le PC ne pouvait pas la lire et publiait `rssi_dbm = None` |
| `airc_crc.h/.c` | ✅ | CRC16 trames, CRC32 configuration |
| `airc_plausibilite.h/.c` | ✅ | bornes physiques, valeur figée, drapeaux de qualité |
| `airc_registre.h/.c` | ✅ | descripteurs de sources — CDC EX-03 |
| `tests/test_commun.c` | ✅ | 228 tests, 0 échec, sous ASan + UBSan |
| `tests/fuzz_analyseur.c` | ✅ | cible de fuzzing — CDC ENF-304 |
| `airc_estimateur.c` | ⏳ J3 | ⚠️ EKF causal **en C** — CDC EX-16 |

## Construire et vérifier

```bash
cd tests
make test        # 228 tests, quelques millisecondes
make fuzz        # 10^6 entrées aléatoires
make fuzz-long   # 10^8 entrées sur 10 graines — CDC ENF-304
```

Tout est compilé en `-Werror` avec `-Wconversion -Wsign-conversion`, sous
**AddressSanitizer et UndefinedBehaviorSanitizer**. Ce sont eux qui
transforment « ça n'a pas planté » en preuve.

## Pourquoi en C, et pourquoi c'est la pièce centrale

Ce même code doit compiler **à l'identique sur quatre cibles** :

| Cible | Pour |
|---|---|
| T-Beam Supreme | fabriquer les trames |
| T3-S3 station sol | vérifier ce qu'elle reçoit |
| PC, via `cffi` | les décoder |
| **un fuzzer sur desktop** | prouver qu'aucune séquence d'octets ne le fait planter |

Le C est le seul langage que ces quatre environnements parlent nativement.

**Conséquence** : il ne peut pas exister deux définitions du protocole, donc pas
de dérive silencieuse entre l'émetteur et le décodeur. C'est le bug le plus
coûteux de ce type de projet — il ne se voit qu'à l'analyse, une fois le run
passé.

## `estimateur.c` — la seule pièce qui coûte aujourd'hui pour demain

CDC **EX-16**. En phase A l'estimation d'état tourne sur le PC. En phase C
(aéro active) elle devra être à bord, dans une boucle à échéance dure. Écrite en
Python, il faudrait tout réécrire — et réécrire, c'est repartir de zéro sur la
validation.

Écrite **une fois, en C, partagée** : les logs de la phase A valident
l'estimateur de la phase C, et la phase C ne coûte plus que le câblage et la loi
de commande.

## Règles non négociables

- aucune allocation dynamique — CDC ENF-101
- aucune entrée/sortie, aucun accès à l'horloge : le module est **pur**
- temps en `uint64_t` microsecondes, **jamais** en flottant — CDC ENF-106
- toute taille de trame vérifiée par `static_assert`
- ⚠️ **pas d'accent ni de cédille dans les identifiants** (limite du C99) ;
  les commentaires acceptent l'UTF-8 — cf. `stack.md` §8bis

## Le fuzzing n'est pas optionnel

CDC **ENF-304** : ≥ 10⁸ entrées sans plantage, sans lecture hors bornes, sans
boucle infinie.

La station sol reçoit des octets issus d'un canal radio bruité. Ce n'est pas une
entrée « en général correcte », c'est une **entrée hostile**. Le faire maintenant
coûte une heure ; le faire après coup coûte une réécriture.
