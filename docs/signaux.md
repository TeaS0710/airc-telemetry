# Signaux — tout ce qu'on peut extraire de la carte seule

> Deux capteurs utiles : une centrale 6 axes à 1 kHz et un GPS à 10 Hz. Plus un
> baromètre. **C'est peu, et c'est beaucoup plus que ça n'en a l'air** — à
> condition de croiser les signaux au lieu de les lire un par un.
>
> Niveaux de confiance :
> **[établi]** la physique est acquise, il n'y a qu'à implémenter ·
> **[à valider]** fondé, mais le rapport signal/bruit réel décidera ·
> **[spéculatif]** ça vaut l'essai, ça peut ne rien donner. Coût nul.

---

## 1. Les signaux bruts

| Signal | Capteur | Cadence | Plage | Ce qui limite |
|---|---|---|---|---|
| `a_x a_y a_z` | QMI8658 | **4 kHz** | **±16 g** | écrête en speedrun, cf. §6 |
| **`Bx By Bz`** | **QMC6310** | 200 Hz | ±30 G | **capteur de courant, pas boussole — §5.7** |
| `ω_x ω_y ω_z` | QMI8658 | 1 kHz | ±2048 °/s | dérive de biais |
| `T_imu` | QMI8658 | — | — | sert à compenser la dérive de biais |
| position, altitude | MAX-M10S | 10 Hz | — | ~1,5 m |
| **vitesse Doppler 3D** | MAX-M10S | 10 Hz | — | **±0,05 m/s** — c'est l'ancre du système |
| route sol (COG) | MAX-M10S | 10 Hz | — | indéfinie à l'arrêt |
| nsat, précision estimée | MAX-M10S | 10 Hz | — | **la qualité est une donnée, pas un détail** |
| PPS | MAX-M10S | 1 Hz | — | discipline l'horloge à la µs |
| pression | BME280 | 10 Hz | 300-1100 hPa | bruit ~1,5 Pa RMS |
| T ambiante, humidité | BME280 | 10 Hz | — | densité de l'air |
| tension d'alimentation | AXP2101 | 1 Hz | — | santé de la carte |
| RSSI / SNR du lien | SX1262 | par paquet | — | portée, obstruction |

> **La vitesse Doppler est le signal le plus précieux de la carte.** ±0,05 m/s
> sans RTK, c'est une précision de référence de laboratoire. Tout le reste se
> recale dessus : le biais du gyro, le rayon de roue, la traînée, la dérive.

---

## 2. Bande passante — ce qu'on voit, et ce qui se replie dessus

À 1 kHz d'échantillonnage, la bande utile va jusqu'à **500 Hz**. Ce qui vit
dedans :

| Phénomène | Fréquence | Dans la bande ? |
|---|---|---|
| Résonance de masse suspendue | 3-8 Hz | ✅ |
| Résonance de masse non suspendue | 20-50 Hz | ✅ |
| **Rotation de roue** Ø110 mm | **14 Hz à 5 m/s · 281 Hz à 97 m/s** | ✅ **sur toute la plage de vitesse** |
| Rotation moteur (25-60 000 tr/min) | 417 – 1000 Hz | ⚠️ partiellement — se replie au-delà |
| Engrènement pignon moteur | ~20 kHz | ❌ **se replie n'importe où** |

### ⚠️ Le filtre anti-repliement n'est pas optionnel

Une raie à 20 kHz échantillonnée à 1 kHz **ne disparaît pas** : elle se replie à
une fréquence arbitraire dans la bande utile et devient indiscernable d'un signal
réel. Une résonance MEMS se situe vers 5-10 kHz et laisse passer bien plus que
500 Hz.

> **Le filtre passe-bas interne du QMI8658 doit être configuré à ~400 Hz avant
> toute analyse vibratoire.** Sans lui, tout le §5.1 est du bruit déguisé.

**Piste d'amélioration gratuite** : si l'ODR du QMI8658 peut monter à 2 kHz, la
bande passe à 1 kHz et couvre l'ordre moteur complet. À confirmer sur la fiche.

**Utiliser le FIFO du capteur, pas la lecture au coup par coup.** Le FIFO
horodate à l'intérieur du capteur : la gigue de la boucle logicielle ne pollue
plus l'axe des temps, ce qui est indispensable pour une FFT propre.

---

## 3. Niveau 1 — les grandeurs directes

| Grandeur | Méthode | Confiance |
|---|---|---|
| Assiette (roulis, tangage) | fusion gyro + accel (gravité en quasi-statique) | **[établi]** |
| Cap (lacet) | intégration `ω_z` recalée sur la route GPS | **[établi]** |
| Vitesse | **Doppler GPS** ancré, IMU intégrée entre les points | **[établi]** |
| Position | GPS + navigation à l'estime entre les fixes | **[établi]** |
| Altitude relative | baromètre (résolution ~12 cm) — GPS pour l'absolu | **[établi]** |
| **Densité de l'air** `ρ = P/(R·T)` corrigée de l'humidité | BME280 | **[établi]** |
| Distance parcourue | **intégration de la vitesse Doppler**, pas des positions | **[établi]** |

### ⚠️ L'ambiguïté fondamentale de l'accéléromètre

Un accéléromètre mesure la **force spécifique**, pas l'accélération. Sur une
pente, `f_x = a_x + g·sin(θ)`. Il est **impossible de séparer inclinaison et
accélération avec un accéléromètre seul.**

C'est le GPS qui lève l'ambiguïté : la dérivée de la vitesse Doppler donne
l'accélération vraie à 10 Hz, l'IMU fournit les hautes fréquences. C'est
exactement le rôle de l'EKF, et c'est **non négociable** — sans cette correction,
la moindre pente de 2 % fausse toute l'analyse longitudinale de 0,2 m/s².

### Biais du gyro — l'entretien permanent

Dérive de 0,01 à 0,06° sur un run de 10 s : sans objet. Sur une session touring
de 20 minutes : plusieurs degrés, et le cap devient faux.

> **Estimation en ligne du biais de `ω_z`** : pendant les segments en ligne
> droite stabilisée (route GPS constante, `a_lat ≈ 0`), le cap vrai est la route
> GPS. L'écart accumulé donne le biais. Recalage continu, coût nul.

---

## 4. Niveau 2 — la dynamique du véhicule

| Grandeur | Formule | Confiance |
|---|---|---|
| Accélération longitudinale vraie | `f_x − g·sin(tangage)`, tangage issu de l'EKF | **[établi]** |
| Accélération latérale | `f_y − g·sin(roulis)` | **[établi]** |
| Vitesse de lacet | `ω_z` en repère véhicule | **[établi]** |
| **Angle de dérive** | `β = ψ_gyro − χ_GPS` (valide au-dessus de 3 m/s) | **[établi]** |
| **Dérivée de la dérive** | `β̇ = a_lat/v − ω_z` | **[établi]** |
| Transfert de charge longitudinal | tangage dynamique | **[à valider]** |
| Transfert de charge latéral | roulis dynamique | **[à valider]** |
| Vol libre | `‖f‖ ≈ 0` pendant > 50 ms | **[établi]** |
| Impact | pic de `‖f‖` + signature large bande | **[établi]** |
| Tête-à-queue | `∫ω_z` > 180° avec vitesse effondrée | **[établi]** |

### Deux estimations indépendantes de la dérive — et pourquoi c'est précieux

```
β    = ψ_gyro − χ_GPS          ← absolue, 10 Hz, bruitée à basse vitesse
β̇    = a_lat/v − ω_z           ← relative, 1 kHz, sans dérive mais intégrable
```

Elles ne partagent **aucune source d'erreur** : la première dépend du GPS et du
biais de lacet, la seconde de l'accéléromètre latéral seul.

Trois usages du croisement :

1. **Fusionner** — la haute cadence de `β̇` avec le recalage absolu de `β`
2. **Diagnostiquer** — un désaccord persistant signale un capteur qui ment
3. **Caractériser le comportement** — le signe de `β̇` par rapport à `β` distingue
   un train avant qui glisse d'un train arrière qui part

C'est exactement le type de croisement qui rend une carte « consciente de la
situation » sans capteur supplémentaire.

---

## 5. Niveau 3 — les croisements

C'est ici que le board-only cesse d'être une limitation.

### 5.1 L'ordre de rotation de roue → vitesse roue → patinage **[à valider]**

**Le mécanisme.** Toute roue a un balourd résiduel. Il produit une force à
exactement sa fréquence de rotation, qui se transmet au châssis et donc à
l'accéléromètre. C'est une raie, et elle est dans la bande sur toute la plage de
vitesse.

```
f_roue = v_roue / (π · Ø_pneu)      →     v_roue = f_roue · π · Ø_pneu
patinage = (v_roue − v_sol) / v_roue        v_sol = Doppler GPS
```

> **On obtient une vitesse de roue sans aucun capteur de roue.** Le patinage,
> qui demandait le RPM iBUS en phase B, redevient accessible en phase A.

### ⚠️ Correction du 2026-08-02 — audit adversarial

> **Ce paragraphe corrige trois erreurs de la version précédente et reclasse
> toute la section en EXPÉRIMENTAL.** Le raisonnement ci-dessus reste exact ;
> ce sont les chiffres qui étaient faux, et ils l'étaient dans le sens
> optimiste.

**Erreur 1 — résolution spectrale, fausse d'un facteur 4.** Le tableau annonçait
« FFT 1024 pts → 0,98 Hz sur 1,02 s ». À **4 kHz**, 1024 points donnent
**3,906 Hz sur 0,256 s**. Le chiffre correspondait à 1024 points à 1 kHz.

| Outil | Résolution **réelle** à 4 kHz | Fenêtre | Verdict |
|---|---|---|---|
| FFT 1024 pts | **3,9 Hz** → ±1,4 % à 281 Hz | 0,256 s | insuffisant pour un patinage de quelques % |
| FFT 4096 pts | 0,98 Hz → ±0,35 % à 281 Hz | **1,02 s** | ⚠️ voir erreur 2 |
| Suivi d'ordre | borné par la **limite de chirp**, voir ci-dessous | — | ⚠️ |

**Erreur 2 — la limite de chirp domine, et aucune fenêtre n'y échappe.** La
fréquence balaye pendant qu'on la mesure : `df/dt = a / (π·Ø)`. La résolution
atteignable est bornée par `√(df/dt)`, **quelle que soit la longueur de fenêtre** :

| Phase | `df/dt` | Résolution plancher |
|---|---|---|
| Accélération de run (9,4 m/s²) | 27 Hz/s | **5,2 Hz** |
| Lancement (15 → 200 Hz en 2 s) | 92 Hz/s | **9,6 Hz** |
| Roue libre à 97 m/s | 70 Hz/s | **8,4 Hz** |

Allonger la fenêtre ne sert donc à rien. Et le bonus « les quatre raies mesurent
la répartition avant/arrière » exigerait de séparer 1-3 % à 281 Hz, soit 2,8 à
8,4 Hz : **sous la limite de chirp sur toute la plage. Ce bonus est
inatteignable.**

**Erreur 3 — le rapport signal/bruit.** Bilan chiffré : balourd résiduel réaliste
1-5 g·mm → 3,1 à 15,6 N par roue → transmissibilité de suspension 0,076 → **6,6
à 33 mg au châssis**, avant mousse. Face à un plancher de ~22 mg RMS par bin de
3,9 Hz, le **SNR est de −35 à −21 dB. La raie est enterrée.**

### Les trois pièges qui rendent la défaillance silencieuse

| | |
|---|---|
| **La pince fatale** | La force de balourd varie en ω². Entre 281 Hz et 15 Hz : **−51 dB**. La fonction est donc précise **là où le patinage est négligeable** et inexploitable **au lancement**, seul endroit où le patinage dépasse le budget d'erreur |
| **La circularité** | Le seul remède — moyennage cohérent — est limité par la dérive de phase due au patinage inconnu. **Il faudrait connaître le patinage pour pouvoir le mesurer** |
| **Le gate impossible** | Sans fenêtre de recherche GNSS, la PLL accroche n'importe quel harmonique du peigne. Avec une fenêtre à ±10 %, on **rejette par construction** le patinage de 10-50 % du lancement. Les deux réglages sont perdants |

Et : `r_eff` en roue libre **n'est pas exempt de glissement**. À −24 m/s², les
pneus transmettent ~42 N chacun, soit **2 à 8 % de glissement négatif** — du
même ordre que le patinage recherché.

> **Conclusion : toute cette chaîne passe en compartiment expérimental**
> ([`CDC.md`](CDC.md) §2.10). Elle continue d'être calculée et affichée, mais
> **derrière une cloison** : aucune fonction établie ne la consomme, elle ne
> lève aucune alerte, et elle publie `NaN` plutôt qu'un maximum de spectre quand
> la raie ne sort pas.
- Une raie de balourd qui **croît d'un run à l'autre** = pneu qui se délamine ou
  roue faussée. **À 350 km/h, c'est une alerte de sécurité.**

### 5.2 Décélération en roue libre → traînée → force → puissance **[établi]**

**Le mécanisme.** Gaz coupés, la seule décélération est la résistance :

```
dv/dt = −( a₀ + b·v² )        a₀ = C_rr·g + traînée transmission
                              b  = ρ·CdA / (2m)
```

Une seule décélération depuis la vitesse de pointe suffit à identifier `a₀` et
`b` : les deux termes dominent dans des plages de vitesse différentes, donc
l'ajustement est bien conditionné.

Ordre de grandeur cohérent avec `docs/architecture.md` :

| | |
|---|---|
| CdA identifié attendu | ~0,030 m² |
| Traînée à 97,2 m/s | **170 N → 16,6 kW** |
| Décélération en roue libre à 97,2 m/s | **~2,9 g** — largement mesurable |

**Et ensuite, la chaîne complète :**

```
F_traction = m·a + ½ρ·CdA·v² + C_rr·m·g
P_mécanique = F_traction · v
E_run = ∫ P dt
```

> **Une estimation de la force de traction et de la puissance délivrée, sans
> capteur de courant.** `architecture.md` §6.3 déclarait le canal courant
> « le plus difficile du projet » et hors de portée en zéro-soudure. On en obtient
> un substitut par la dynamique.

L'intégrale d'énergie est un **proxy de charge thermique** — pas le modèle I²t,
qui reste hors de portée, mais une entrée réelle et calibrable pour le jour où
les températures arriveront en phase B.

⚠️ Conditions de validité : masse connue (on pèse la voiture), **drag brake des
MAX5 à 0 %** pendant la décélération, pente compensée par l'assiette et
l'altitude GPS, et `ρ` recalculée à chaque session par le BME280 — c'est ce qui
rend deux runs de deux jours différents comparables.

### 5.3 L'enveloppe g-g → l'adhérence disponible **[établi]**

```
μ_utilisé = √( a_long² + a_lat² ) / g
```

Le nuage de points `(a_long, a_lat)` sur une session dessine le **cercle
d'adhérence**. Son rayon est une mesure de μ — valable uniquement là où le pilote
atteint réellement la limite, ce qui est la nuance à retenir.

| Ce qu'on en tire | Comment |
|---|---|
| Adhérence disponible | rayon de l'enveloppe |
| **Taux d'exploitation** | fraction du temps passée près du bord |
| **Dégradation des pneus** | rétrécissement de l'enveloppe au fil de la session |
| Asymétrie gauche/droite | déformation de l'enveloppe → réglage ou piste |
| Adhérence vs conditions | croisement avec T et humidité du BME280 |

### 5.4 Vibration ↔ limite d'adhérence **[à valider]**

C'est le croisement que tu proposais, et il repose sur un mécanisme réel : un
pneu proche de la limite passe en **glissement saccadé** (stick-slip), ce qui
enrichit son spectre — montée d'énergie large bande dans les centaines de Hz.

L'approche honnête n'est pas de modéliser ce phénomène, mais de **l'apprendre** :

```
entrées   : énergie vibratoire par bande, μ_utilisé, β, β̇, vitesse, ρ, T
sortie    : marge d'adhérence restante
méthode   : régression sur des segments étiquetés a posteriori par ce qui
            s'est réellement passé (glissade observée, sortie, temps perdu)
```

C'est de l'inférence, elle tourne **sur le PC**, et elle a besoin de plusieurs
sessions avant de dire quoi que ce soit. Mais l'entrée est gratuite et le
mécanisme physique existe.

**Le cas simple qui marchera en premier** : le patinage au lancement. Quand les
roues patinent, `a_long` **plafonne** à `μ·g` au lieu de suivre la courbe de
couple, et la signature vibratoire change brutalement. Deux indices concordants,
sur un événement bien isolé dans le temps.

### 5.5 Santé mécanique par signature vibratoire **[à valider]**

Un spectre de référence « voiture saine » établi sur quelques sessions. Ensuite,
tout écart est un signal :

| Écart observé | Cause probable |
|---|---|
| Raie d'ordre 1× de roue qui croît | balourd, pneu qui se délamine, jante faussée |
| Nouvelle raie non harmonique | roulement en cours de destruction |
| Montée large bande | pièce desserrée, jeu dans la transmission |
| Résonance de suspension qui se décale | amortisseur mort, précharge modifiée |

À 350 km/h, une détection précoce vaut une voiture.

### 5.6 Le baromètre comme pseudo-pitot **[spéculatif — mais gratuit]**

La pression dynamique à la vitesse de pointe :

```
q = ½·ρ·v² = 5 690 Pa à 97,2 m/s
             1 050 Pa à 150 km/h
```

Le bruit du BME280 est de l'ordre de **1,5 Pa**. Le signal est donc trois ordres
de grandeur au-dessus du bruit.

Si le boîtier voit une fraction stable `k` de cette pression dynamique, alors
`Δp = k·½ρv²`, et `k` s'étalonne une fois pour toutes contre la vitesse Doppler
en air calme.

> Ensuite, **`v_air` ≠ `v_sol` mesure le vent** — ce que `docs/architecture.md`
> §5 réclamait un tube de Pitot et un MS4525DO pour obtenir.

⚠️ Tout dépend de l'emplacement et de la ventilation du boîtier, et un vrai
changement d'altitude contamine la mesure (corrigé par l'altitude GPS, à 3 m près
soit ~36 Pa — négligeable devant 5 690). **Ça peut parfaitement ne pas marcher.
L'essai coûte un run.**

### 5.7 Le magnétomètre — moniteur de perturbation, **pas** capteur de courant

> ## ⚠️ Révision du 2026-08-02 — la conversion en ampères est abandonnée
>
> Cette section proposait d'estimer le **courant pack** à partir du champ.
> **L'audit adversarial l'a invalidée sur deux points indépendants, chacun
> suffisant.** Ce qui survit — et qui reste précieux — est le **niveau relatif de
> perturbation électromagnétique** (D14, A13), qui ne prétend à aucune unité.
>
> ### Erreur de formule — facteur 12 à 25
>
> Le calcul ci-dessous utilise `B = 2·10⁻⁷·I/r`, valable pour un **conducteur
> isolé**. Sur un châssis, l'aller et le retour du courant sont **voisins** :
> c'est un dipôle, et le champ décroît en `d/r²` où `d` est leur écartement.
>
> | Écartement `d` à r = 12,5 cm | Champ à 1000 A |
> |---|---|
> | 5 mm | **0,64 G** |
> | 10 mm | 1,28 G |
> | 30 mm | 3,84 G |
>
> Contre les **10 G** annoncés plus bas. Et le gain varie de **12 % par
> millimètre** d'écartement — sur un véhicule qui vibre.
>
> ### Erreur de raisonnement — l'étalonnage est circulaire
>
> Sans pince ampèremétrique, l'étalonnage passait par
> `P_méca / rendement_deviné / tension_devinée`. Le « courant » obtenu est donc
> **la puissance mécanique renommée**, à deux constantes arbitraires près.
> **Aucune information nouvelle.**
>
> ### Et c'est précisément ce qui la rendait dangereuse
>
> Le rapport signal/bruit est excellent — de l'ordre de 3-4 A RMS. La fonction
> **aurait toujours produit une courbe propre et plausible**, fausse d'un facteur
> 12 à 25, sans que rien ne le signale. C'est le cas d'école de la défaillance
> silencieuse.
>
> **Coupées** : D23 courant pack · D24 courant par moteur · L08 étalonnage ·
> A14 bilan énergétique.
> **Conservés** : D14 niveau de perturbation · A13 corrélation avec le C/N₀ GNSS,
> les pertes radio et les erreurs de bus. Ceux-là ne demandent aucun étalonnage.

Le calcul d'origine est conservé ci-dessous **à titre historique**, avec sa
formule fausse.

**Le raisonnement.** Le champ d'un conducteur droit vaut `B = 2·10⁻⁷ · I / r`.
Ce qui rendait le magnétomètre inutilisable comme boussole — un champ énorme,
proportionnel aux gaz — est exactement ce qui en fait un **capteur de courant**.

| ~~Courant~~ | ~~r = 10 cm~~ | ~~r = 20 cm~~ | ~~r = 30 cm~~ |
|---|---|---|---|
| ~~200 A~~ | ~~4 G~~ | ~~2 G~~ | ~~1,3 G~~ |
| ~~500 A~~ | ~~10 G~~ | ~~5 G~~ | ~~3,3 G~~ |
| ~~1000 A~~ | ~~20 G~~ | ~~10 G~~ | ~~6,7 G~~ |
| ~~2000 A~~ | ~~40 G~~ | ~~20 G~~ | ~~13 G~~ |

Champ terrestre : **0,5 G**. Le signal est donc 8 à 80 fois au-dessus — c'est un
excellent rapport signal sur bruit, et le champ terrestre devient un simple offset
constant, retiré par une mise à zéro avant chaque run.

Le QMC6310 en pleine échelle ±30 G, sur 16 bits, donne une résolution de l'ordre
de **quelques ampères** sur une pleine échelle de plusieurs centaines. Sa cadence
plafonne vers 200 Hz : trop lent pour la commutation, **largement suffisant pour
l'enveloppe de courant** — et c'est l'enveloppe qui compte.

#### Trois niveaux d'ambition, avec leurs conditions

**Niveau 1 — moniteur de perturbation EM.** *Aucune condition, marche tout de suite.*

Un canal « niveau de champ » devient une **covariable de qualité**. Croisé avec
le reste, il répond à des questions qu'on ne peut pas trancher autrement :

| Question | Croisement |
|---|---|
| Les ESC perturbent-ils le GPS ? | champ ↔ C/N₀ des satellites |
| Les ESC perturbent-ils le lien radio ? | champ ↔ pertes de paquets, RSSI |
| Les ESC perturbent-ils les bus I²C / SPI ? | champ ↔ erreurs de lecture capteur |
| Cette donnée est-elle fiable ? | drapeau de qualité conditionné au niveau de champ |

> Aujourd'hui, si le GPS décroche à plein gaz, on ne sait pas si c'est
> l'électronique ou la géométrie. **Avec ce canal, on sait.**

**Niveau 2 — proxy de courant.** *Demande une calibration et une géométrie stable.*

Calibré une fois contre une pince ampèremétrique DC, le champ devient un courant.
Et le courant, c'est ce qui manquait :

> **Ça ressuscite le modèle thermique I²t** — que `architecture.md` §6.5 décrit
> comme la seule protection thermique valable sur un run de 10 s, et que j'avais
> classé hors de portée faute de capteur de courant.

Deux conditions, toutes deux du câblage, aucune soudure :

- ⚠️ **Séparer le câble + du câble −** au voisinage de la carte. S'ils sont
  côte à côte, leurs champs se compensent et **on ne lit rien**
  (`architecture.md` §6.3 le disait déjà pour le tore).
- ⚠️ **Géométrie figée.** Le gain en gauss par ampère dépend du cheminement des
  câbles. Un câble qui bouge, c'est une erreur de gain directe. La mise à zéro
  avant chaque run corrige l'offset, pas le gain.

**Niveau 3 — séparer les deux moteurs.** *Demande que les deux signatures soient géométriquement distinctes.*

C'est le plus spéculatif et le plus intéressant. On a **3 axes de mesure** pour
**2 courants inconnus** plus le champ terrestre. Le système est **surdéterminé** :

```
[Bx]     [g1x  g2x]   [I1]     [Bx_terre]
[By]  =  [g1y  g2y] · [  ]  +  [By_terre]
[Bz]     [g1z  g2z]   [I2]     [Bz_terre]
```

Si les deux faisceaux de puissance ont des orientations différentes vues du
capteur, la matrice de gain `G` est de rang 2 et **les deux courants se séparent
par moindres carrés**.

> Et alors **l'équilibrage thermique des deux ESC — fonction n° 2 du README
> racine — devient board only**, sans l'iBUS : on a la charge thermique de
> chacun par `∫I²dt`.

⚠️ **La condition qui tue ou valide** : si les deux faisceaux sont symétriques et
équidistants du capteur, les deux signatures sont confondues et la matrice
dégénère. C'est une question de câblage, et **elle se teste en dix minutes** :
faire tourner un moteur seul, relever le vecteur de champ, recommencer avec
l'autre. Si les deux vecteurs ne sont pas colinéaires, ça marche.

#### Un quatrième indice pour la désynchro

Le §5.8 croisait trois indices. Le champ en apporte un quatrième, **indépendant
des trois autres** : un ESC qui décroche change brutalement sa consommation, donc
sa contribution au champ.

⚠️ **Sans présumer du sens** : un ESC désynchronisé commute à contretemps et peut
tout aussi bien **appeler plus** de courant qu'il n'en appelle moins. Ce qui est
exploitable, c'est la **rupture** et son **asymétrie entre les deux moteurs** —
pas le signe.

#### Ce que ça coûte

6 octets à 200 Hz = **1,2 ko/s**, sur 31. Le capteur est déjà sur la carte, déjà
sur le bus I²C. **Le coût est nul et la conclusion « on l'ignore » était la seule
chose à changer.**

### 5.7b Le circuit lui-même **[établi]**

| Produit | Méthode |
|---|---|
| **Carte de rugosité** | RMS vertical par bande, indexé sur la position GPS |
| Profil d'altitude et de pente | GPS + baromètre |
| Trajectoire de référence | meilleur tour |
| Découpage en secteurs | courbure de la trajectoire |
| Répétabilité virage par virage | statistiques multi-tours au même point |

La carte de rugosité sert deux fois : elle explique des pics de vibration qui ne
sont pas des défauts mécaniques (§5.5), et elle identifie les zones où la voiture
décolle.

### 5.8 Perte de traction moteur, sans l'iBUS **[spéculatif]**

Une désynchronisation d'ESC coupe la propulsion. En board-only, ça se voit :

| Indice | Signature |
|---|---|
| Marche longitudinale | `a_long` chute d'un coup, hors freinage |
| **Amplitude de la chute** | ~50 % → **un seul des deux moteurs** · 100 % → les deux, ou le pilote a levé |
| Disparition des ordres d'entraînement | les raies liées au moteur s'éteignent |

⚠️ **L'ambiguïté est réelle** : sans l'entrée gaz, on ne connaît pas l'intention
du pilote. Mais en speedrun le pilote ne lève pas, et une chute à 50 % n'a pas
d'autre explication crédible.

> Ça ne remplace pas la fonction n° 1 du README racine, qui reste en phase B.
> Ça permet d'y travailler dès maintenant, et de disposer d'un second indice
> indépendant le jour où l'iBUS arrivera.

---

## 6. Ce qu'on ne peut PAS savoir en board-only

Aussi important que le reste.

| Inconnue | Pourquoi | Levé par |
|---|---|---|
| **Gaz et direction — l'intention du pilote** | aucune source | iBUS-Servo, phase B |
| Températures moteur / ESC | aucune source | iBUS-Sensor, phase B |
| Tension du pack | aucune source | iBUS-Sensor, phase B |
| ~~Courant du pack~~ | ~~aucune source~~ | **résolu — magnétomètre, §5.7** |
| RPM moteur direct | seulement par les ordres vibratoires, indirect | iBUS-Sensor |
| Vitesse **par roue** | l'ordre donne un groupe, pas quatre voies séparées | capteurs de roue |
| **Au-delà de 16 g** | l'accéléromètre écrête | **ADXL375, phase B** |
| μ absolu quand on n'est pas à la limite | on ne mesure que ce qu'on utilise | rien |
| « Le pilote a levé » vs « l'ESC a décroché » | même signature à 100 % | iBUS-Servo |
| Position à mieux que ~1,5 m | GPS non RTK | RTK, phase C |

### ⚠️ L'écrêtage à ±16 g est une vraie limite en speedrun

Un choc, un saut, un passage sur bosse dépassent 16 g sans difficulté. Le
QMI8658 écrête alors **silencieusement**.

Deux conséquences non négociables :

1. **L'écrêtage doit être détecté et logué** (`features.md` 1.5). Une analyse qui
   intègre un signal écrêté produit une vitesse fausse sans que rien ne le dise.
2. **L'ADXL375 (±200 g) n'est pas un accessoire de confort en phase B** — c'est
   ce qui rend l'analyse de choc valide sur la speedrun.

---

## 7. Récapitulatif — quoi, avec quoi, où

| Grandeur dérivée | Entrées | Contexte | Confiance |
|---|---|---|---|
| Assiette, cap | IMU + route GPS | ① et ④ | établi |
| Vitesse haute cadence, position | IMU + Doppler | ④ | établi |
| Angle de dérive `β` | cap gyro + route GPS | ④ | établi |
| `β̇`, sous/survirage | `a_lat`, `ω_z`, v | ④ | établi |
| Enveloppe g-g, μ utilisé | `a_long`, `a_lat` | ④ | établi |
| Choc, décollage, tonneau | IMU plein débit | **①** | établi |
| Tours, secteurs, delta-time | GPS | ④ | établi |
| Densité de l'air | BME280 | ④ | établi |
| **Vitesse roue, patinage** | ordre 1× vibratoire + Doppler | **① et ②** | à valider |
| Rayon de pneu effectif | ordre 1× + Doppler en roue libre | ② et ④ | à valider |
| **CdA, C_rr** | décélération roue libre + ρ | ④ | établi |
| **Force de traction, puissance** | `a`, v, CdA, m | ④ | établi |
| Marge d'adhérence | vibration + g-g, apprise | ④ | à valider |
| Santé mécanique | spectre vs référence | ② et ④ | à valider |
| Vitesse air, vent | baromètre + Doppler | ④ | spéculatif |
| Rugosité du circuit | `a_z` + position | ④ | établi |
| Perte de traction moteur | marche de `a_long` + ordres + champ | ① | à valider |
| **Niveau de perturbation EM** | magnétomètre | ① et ④ | **établi** |
| **Courant pack** | magnétomètre calibré, câbles + et − séparés | ④ | à valider |
| **Modèle thermique I²t** | courant estimé | ④ | à valider |
| **Courant par moteur** | 3 axes de champ, 2 sources, moindres carrés | ④ | spéculatif |

> **Sept grandeurs établies, cinq à valider, deux spéculatives — avec deux
> capteurs.** Ce qui coûte cher n'est pas le capteur, c'est le croisement qu'on
> ne fait pas.
