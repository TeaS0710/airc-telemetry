/* ===========================================================================
 *  AI_RC — station sol : LE point de configuration
 *
 *  CDC EX-11 : « Aucune valeur en dur qui devrait etre configurable. »
 *
 *  ⚠️ LIMITE ASSUMEE ET DECLAREE. La station sol n'a PAS de carte microSD
 *     (releve materiel du 4 aout 2026, §3) : elle ne peut donc pas lire un
 *     fichier de configuration comme le vehicule lit `vehicule-A.cfg`. Sa
 *     configuration est donc figee a la compilation — mais elle est figee
 *     A UN SEUL ENDROIT, ce fichier, et chaque valeur est surchargeable par
 *     -D dans `platformio.ini` sans toucher une ligne de code.
 *
 *     Le jour ou une microSD est ajoutee a la station, ce fichier devient le
 *     jeu de valeurs par defaut et un analyseur de `.cfg` les remplace ; rien
 *     d'autre ne bouge, parce qu'aucun de ces nombres n'apparait ailleurs.
 *
 *  REGLE DE RELECTURE : toute constante issue d'un calcul porte son calcul.
 *  Une constante sans justification est une constante a discuter.
 *  ========================================================================= */

#ifndef AIRC_SOL_CONFIG_H
#define AIRC_SOL_CONFIG_H

#include <stdint.h>

/* ===========================================================================
 *  1. RADIO — SX1262
 *
 *  ⚠️ LES BROCHES CI-DESSOUS VIENNENT DU SCHEMA LilyGO T3-S3 V1.x, PAS D'UNE
 *     MESURE. Le releve du 4 aout a confirme la PRESENCE du SX1262
 *     (« [SX1262]:Radio Initializing ... success! ») mais pas le brochage.
 *
 *     Consequence si elles sont fausses : `radio.begin()` echoue et la station
 *     REFUSE de demarrer en affichant le code d'erreur sur l'OLED. C'est une
 *     panne bruyante, pas une valeur fausse — le seul mode de defaillance
 *     acceptable ici (CDC ENF-306).
 *
 *     A confirmer au premier flash (tutoriel.md §4.3).
 * ========================================================================= */

#ifndef AIRC_SOL_BROCHE_RADIO_SCK
#define AIRC_SOL_BROCHE_RADIO_SCK    5
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_MISO
#define AIRC_SOL_BROCHE_RADIO_MISO   3
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_MOSI
#define AIRC_SOL_BROCHE_RADIO_MOSI   6
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_CS
#define AIRC_SOL_BROCHE_RADIO_CS     7
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_RST
#define AIRC_SOL_BROCHE_RADIO_RST    8
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_BUSY
#define AIRC_SOL_BROCHE_RADIO_BUSY   34
#endif
#ifndef AIRC_SOL_BROCHE_RADIO_DIO1
#define AIRC_SOL_BROCHE_RADIO_DIO1   33
#endif

/* Vitesse du bus SPI vers le modem. 2 MHz est la valeur de reference de
 * RadioLib pour le SX126x ; le modem accepte davantage, mais le gain sur des
 * transferts de 255 octets (1 ms a 2 MHz) ne justifie aucun risque. */
#ifndef AIRC_SOL_RADIO_SPI_HZ
#define AIRC_SOL_RADIO_SPI_HZ        2000000u
#endif

/* Frequence de travail. DOIT etre identique a `bande_khz` de
 * `config/vehicule-A.cfg` — deux valeurs differentes et les cartes ne
 * s'entendent pas du tout.
 *
 * ⚠️ 922 MHz depuis le 1er septembre 2026, c'etait 915000. 915 MHz est HORS
 * de la bande ISM legale du lieu d'usage : la Coree du Sud alloue
 * 920,0-923,0 MHz (region « KR »), 23 dBm, 100 % de duty cycle. La station sol
 * n'a pas de carte SD et ne lit aucune configuration : cette constante EST sa
 * seule source. Elle ne peut donc pas etre laissee en retard sur le vehicule.
 *
 * Le materiel suit sans changement : les deux boites portent l'indication
 * 915 MHz (materiel-verifie.md §4), et le SX1262 de cette variante couvre
 * ~902-928 MHz. La puissance des trois modes (17/22 dBm) est deja sous le
 * plafond de 23 dBm. */
#ifndef AIRC_SOL_FREQ_KHZ
#define AIRC_SOL_FREQ_KHZ            922000u
#endif

/* Mot de synchronisation LoRa. 0x12 = reseau prive (valeur RadioLib par
 * defaut). DOIT etre identique cote vehicule : deux mots differents et les
 * deux cartes ne s'entendent pas du tout — panne bruyante, pas silencieuse. */
#ifndef AIRC_SOL_SYNCWORD
#define AIRC_SOL_SYNCWORD            0x12u
#endif

/* Longueur du preambule, en symboles. 8 = valeur usuelle LoRa ; DOIT etre
 * identique cote vehicule. */
#ifndef AIRC_SOL_PREAMBULE
#define AIRC_SOL_PREAMBULE           8u
#endif

/* Tension du TCXO du module, en volts. 0 = pas de TCXO (oscillateur passif).
 * ⚠️ Une valeur fausse empeche le modem de se calibrer : `begin()` rend
 * RADIOLIB_ERR_SPI_CMD_TIMEOUT et la station refuse de demarrer. */
#ifndef AIRC_SOL_TCXO_V
#define AIRC_SOL_TCXO_V              1.8f
#endif

/* Le module LilyGO commute son commutateur d'antenne par DIO2. */
#ifndef AIRC_SOL_DIO2_COMMUTE_ANTENNE
#define AIRC_SOL_DIO2_COMMUTE_ANTENNE 1
#endif

/* Amplificateur d'entree du SX1262 : ~+2 dB de sensibilite pour ~+2 mA.
 * La station est alimentee par USB : le courant n'est pas un critere ici. */
#ifndef AIRC_SOL_GAIN_RX_BOOSTE
#define AIRC_SOL_GAIN_RX_BOOSTE      1
#endif

/* CRC materiel LoRa, en octets. C'est une PREMIERE barriere, independante du
 * CRC16 des trames AI_RC : elle elimine la grande majorite des paquets
 * corrompus avant meme qu'ils n'atteignent l'analyseur. Les deux comptent
 * separement — savoir laquelle rejette renseigne sur la nature du bruit. */
#ifndef AIRC_SOL_CRC_LORA_OCTETS
#define AIRC_SOL_CRC_LORA_OCTETS     2u
#endif

/* ---------------------------------------------------------------------------
 *  Les trois modes — CDC EF-302, materiel.md §4.3
 *
 *  La station RECOIT : sa puissance d'emission ne sert qu'a la voie montante.
 *  Les couples (SF, BW) DOIVENT etre identiques a ceux du vehicule, sans quoi
 *  le lien n'existe pas.
 * ------------------------------------------------------------------------- */

/* CLASSIQUE — EF-302a : SF7 / BW500, +17 dBm, etat >= 25 Hz */
#ifndef AIRC_SOL_MODE0_SF
#define AIRC_SOL_MODE0_SF            7u
#endif
#ifndef AIRC_SOL_MODE0_BW_KHZ
#define AIRC_SOL_MODE0_BW_KHZ        500u
#endif
#ifndef AIRC_SOL_MODE0_PUISSANCE_DBM
#define AIRC_SOL_MODE0_PUISSANCE_DBM 17
#endif

/* MAX — EF-302b : SF8 / BW500, +22 dBm, etat >= 15 Hz */
#ifndef AIRC_SOL_MODE1_SF
#define AIRC_SOL_MODE1_SF            8u
#endif
#ifndef AIRC_SOL_MODE1_BW_KHZ
#define AIRC_SOL_MODE1_BW_KHZ        500u
#endif
#ifndef AIRC_SOL_MODE1_PUISSANCE_DBM
#define AIRC_SOL_MODE1_PUISSANCE_DBM 22
#endif

/* BALISE — EF-302c : SF9 / BW125, +22 dBm, un paquet toutes les 5 s */
#ifndef AIRC_SOL_MODE2_SF
#define AIRC_SOL_MODE2_SF            9u
#endif
#ifndef AIRC_SOL_MODE2_BW_KHZ
#define AIRC_SOL_MODE2_BW_KHZ        125u
#endif
#ifndef AIRC_SOL_MODE2_PUISSANCE_DBM
#define AIRC_SOL_MODE2_PUISSANCE_DBM 22
#endif

/* Taux de codage LoRa, denominateur : 5 = 4/5. Identique aux trois modes
 * (materiel.md §4.3) et DOIT etre identique cote vehicule. */
#ifndef AIRC_SOL_CODING_RATE
#define AIRC_SOL_CODING_RATE         5u
#endif

/* Mode au demarrage. `config/vehicule-A.cfg` : mode_defaut = classique. */
#ifndef AIRC_SOL_MODE_DEFAUT
#define AIRC_SOL_MODE_DEFAUT         0u   /* 0 CLASSIQUE, 1 MAX, 2 BALISE */
#endif

/* ---------------------------------------------------------------------------
 *  Balayage des modes
 *
 *  POURQUOI. La station ne peut pas DEDUIRE le mode du vehicule : pour lire
 *  l'en-tete de run qui l'annonce, il faut deja etre accorde sur le bon mode.
 *  Si le vehicule bascule en BALISE (EF-302c : « activable automatiquement a
 *  l'arret prolonge »), une station figee en CLASSIQUE devient sourde
 *  definitivement — exactement au moment ou l'on cherche la voiture.
 *
 *  Donc : apres un silence prolonge, la station BALAYE les trois modes. Des
 *  qu'un paquet valide arrive, elle se VERROUILLE sur ce mode et l'annonce.
 *  Tant qu'elle balaye, elle l'annonce aussi : l'operateur ne doit jamais
 *  croire qu'elle ecoute un mode alors qu'elle en essaie trois (ENF-306).
 * ------------------------------------------------------------------------- */

/* Silence a partir duquel le balayage demarre. Pris egal au plus grand des
 * seuils de silence (BALISE, 15 s) : en dessous, on balaierait alors qu'un
 * mode BALISE normal est simplement lent. */
#ifndef AIRC_SOL_BALAYAGE_APRES_MS
#define AIRC_SOL_BALAYAGE_APRES_MS   15000u
#endif

/* Temps passe sur chaque mode pendant le balayage.
 * Calcul : le mode le plus lent est BALISE, un paquet toutes les 5 s
 * (EF-302c). Il faut donc rester au moins 5 s pour ne pas passer entre deux
 * paquets. 6 s = 5 s + 20 % de marge. Cout : au pire 18 s pour boucler les
 * trois modes. */
#ifndef AIRC_SOL_BALAYAGE_PALIER_MS
#define AIRC_SOL_BALAYAGE_PALIER_MS  6000u
#endif

/* ===========================================================================
 *  2. SILENCE RADIO — CDC EF-310
 *
 *  Memes valeurs que `pc/ingest.py` (ConfigIngestion.silence_*_s), et pour la
 *  meme raison. Les deux doivent rester coherentes : deux seuils differents
 *  produiraient deux verdicts differents sur le meme lien.
 * ========================================================================= */

/* CLASSIQUE : trame lente >= 5 Hz (EF-302a), soit 200 ms.
 * 2000 ms = 10 trames lentes manquees d'affilee. */
#ifndef AIRC_SOL_SILENCE_CLASSIQUE_MS
#define AIRC_SOL_SILENCE_CLASSIQUE_MS 2000u
#endif
/* MAX : trame lente >= 3 Hz (EF-302b), soit 333 ms. 3000 ms = 9 manquees. */
#ifndef AIRC_SOL_SILENCE_MAX_MS
#define AIRC_SOL_SILENCE_MAX_MS       3000u
#endif
/* BALISE : un paquet toutes les 5 s (EF-302c). 15000 ms = 3 manques. */
#ifndef AIRC_SOL_SILENCE_BALISE_MS
#define AIRC_SOL_SILENCE_BALISE_MS    15000u
#endif

/* Saut de numero de sequence au-dela duquel on NE conclut PAS a des pertes.
 * Valeur alignee sur `pc/ingest.py` (saut_sequence_max = 4096) : 1/16 de la
 * plage d'un uint16. Un vrai trou de cette taille est deja un silence radio,
 * detecte par ailleurs. Compter 4000 pertes sur une resynchronisation
 * produirait un taux de perte faux et spectaculaire. */
#ifndef AIRC_SOL_SAUT_SEQUENCE_MAX
#define AIRC_SOL_SAUT_SEQUENCE_MAX   4096u
#endif

/* ===========================================================================
 *  3. AFFICHAGE LOCAL — CDC EF-503
 * ========================================================================= */

#ifndef AIRC_SOL_BROCHE_OLED_SDA
#define AIRC_SOL_BROCHE_OLED_SDA     18
#endif
#ifndef AIRC_SOL_BROCHE_OLED_SCL
#define AIRC_SOL_BROCHE_OLED_SCL     17
#endif
#ifndef AIRC_SOL_BROCHE_OLED_RST
#define AIRC_SOL_BROCHE_OLED_RST     (-1)   /* -1 = pas de broche de reset */
#endif

/* ⚠️ Le releve materiel dit « SSD1306 / SH1106 detecte a l'adresse 0x3C » :
 * les deux controleurs partagent l'adresse et ne se distinguent pas par
 * logiciel. Se tromper donne un affichage decale de 2 pixels et des colonnes
 * parasites — VISIBLE immediatement, jamais une valeur fausse.
 * 1 = SSD1306 (defaut), 0 = SH1106. */
#ifndef AIRC_SOL_OLED_EST_SSD1306
#define AIRC_SOL_OLED_EST_SSD1306    1
#endif

/* Frequence du bus I2C de l'ecran. 400 kHz = mode rapide standard.
 * Calcul du temps de transfert d'une image complete : 1024 octets de trame +
 * commandes, ~9 bits par octet sur I2C, soit ~9,5 kbit a 400 kbit/s = ~24 ms.
 * ⚠️ C'est ENORME devant la periode de 40 ms d'une trame d'etat en mode
 * CLASSIQUE. C'est precisement pour cela que l'affichage tourne sur le
 * COEUR 0, dans une tache separee : le chemin radio ne doit jamais attendre
 * l'ecran (voir decoupage.md §1 et principal.cpp). */
#ifndef AIRC_SOL_OLED_I2C_HZ
#define AIRC_SOL_OLED_I2C_HZ         400000u
#endif

/* Periode de rafraichissement. 200 ms = 5 images/s : au-dela l'oeil ne suit
 * plus des chiffres qui changent, et chaque image coute ~24 ms de bus. */
#ifndef AIRC_SOL_OLED_PERIODE_MS
#define AIRC_SOL_OLED_PERIODE_MS     200u
#endif

/* Age au-dela duquel une valeur affichee n'est plus presentee comme courante.
 * Une vitesse vieille de 2 s a 300 km/h correspond a 167 m parcourus : la
 * montrer sans la marquer serait presenter une valeur fausse comme juste.
 * Au-dela, l'affichage montre « --- » et l'age. */
#ifndef AIRC_SOL_AGE_MAX_VALEUR_MS
#define AIRC_SOL_AGE_MAX_VALEUR_MS   2000u
#endif

/* Duree d'affichage d'une alerte apres sa reception. Une alerte qui disparait
 * en 200 ms n'est jamais lue par un operateur qui regarde la voiture. */
#ifndef AIRC_SOL_ALERTE_RETENUE_MS
#define AIRC_SOL_ALERTE_RETENUE_MS   10000u
#endif

/* Periode de clignotement de l'alerte de gravite 3 (WARNING), en ms. Un demi-
 * cycle a 500 ms couvre 2-3 images a 5 Hz (AIRC_SOL_OLED_PERIODE_MS) :
 * largement perceptible sans avoir a rafraichir plus vite (ECRAN.md §6).
 * Seule l'alerte de plus haute gravite clignote — c'est la doctrine du
 * projet : un clignotement qui crie sans raison est ignore pour toujours. */
#ifndef AIRC_SOL_CLIGNOTEMENT_DEMI_PERIODE_MS
#define AIRC_SOL_CLIGNOTEMENT_DEMI_PERIODE_MS   500u
#endif

/* Plancher de sensibilite radio par mode, en dBm — materiel.md §4.2. Sert
 * uniquement a placer la barre de qualite de LIEN de l'ecran local (ECRAN.md
 * §4) : marge = RSSI mesure - plancher du mode actif. Un mode non reconnu
 * (protocole futur, EF-312) retombe sur le plancher CLASSIQUE : c'est le
 * moins sensible des trois, donc l'estimation la moins flatteuse — jamais
 * une barre plus optimiste qu'elle ne devrait l'etre pour un mode inconnu. */
#ifndef AIRC_SOL_LIEN_PLANCHER_CLA_DBM
#define AIRC_SOL_LIEN_PLANCHER_CLA_DBM   (-112)
#endif
#ifndef AIRC_SOL_LIEN_PLANCHER_MAX_DBM
#define AIRC_SOL_LIEN_PLANCHER_MAX_DBM   (-115)
#endif
#ifndef AIRC_SOL_LIEN_PLANCHER_BAL_DBM
#define AIRC_SOL_LIEN_PLANCHER_BAL_DBM   (-129)
#endif

/* Seuils de marge (RSSI - plancher, en dB) pour chacun des 5 segments de la
 * barre de LIEN. ⚠️ ECRAN.md §4 : PROPOSES, PAS MESURES — a ajuster sur des
 * sessions reelles plutot qu'a garder tels quels par confort (esprit H9,
 * CDC-H.md). Vivent ici, jamais en litteral dans presentation.cpp. */
#ifndef AIRC_SOL_LIEN_MARGE_5_DB
#define AIRC_SOL_LIEN_MARGE_5_DB   25
#endif
#ifndef AIRC_SOL_LIEN_MARGE_4_DB
#define AIRC_SOL_LIEN_MARGE_4_DB   18
#endif
#ifndef AIRC_SOL_LIEN_MARGE_3_DB
#define AIRC_SOL_LIEN_MARGE_3_DB   12
#endif
#ifndef AIRC_SOL_LIEN_MARGE_2_DB
#define AIRC_SOL_LIEN_MARGE_2_DB   6
#endif
#ifndef AIRC_SOL_LIEN_MARGE_1_DB
#define AIRC_SOL_LIEN_MARGE_1_DB   0
#endif

/* ===========================================================================
 *  4. COMMANDES PHYSIQUES — CDC EF-504
 *
 *  Le T3-S3 n'expose qu'un seul bouton utilisable de facon certaine : BOOT,
 *  sur GPIO0, actif a l'etat bas. Les trois commandes exigees (armer,
 *  marquer, demander un resume) sont donc distinguees par la DUREE d'appui.
 *
 *  Si des boutons dedies sont cables, il suffit de renseigner leurs broches :
 *  l'appui court de chacun declenche sa commande propre.
 * ========================================================================= */

#ifndef AIRC_SOL_BROCHE_BOUTON_PRINCIPAL
#define AIRC_SOL_BROCHE_BOUTON_PRINCIPAL   0     /* BOOT */
#endif
#ifndef AIRC_SOL_BOUTON_ACTIF_BAS
#define AIRC_SOL_BOUTON_ACTIF_BAS          1
#endif
/* Broches optionnelles ; -1 = absente. */
#ifndef AIRC_SOL_BROCHE_BOUTON_MARQUE
#define AIRC_SOL_BROCHE_BOUTON_MARQUE      (-1)
#endif
#ifndef AIRC_SOL_BROCHE_BOUTON_RESUME
#define AIRC_SOL_BROCHE_BOUTON_RESUME      (-1)
#endif

/* Anti-rebond. 25 ms couvre largement le rebond d'un contact tactile (< 10 ms
 * en pratique) sans etre perceptible. */
#ifndef AIRC_SOL_BOUTON_ANTIREBOND_MS
#define AIRC_SOL_BOUTON_ANTIREBOND_MS      25u
#endif
/* Frontieres des classes de duree, en millisecondes. */
#ifndef AIRC_SOL_BOUTON_COURT_MAX_MS
#define AIRC_SOL_BOUTON_COURT_MAX_MS       800u    /* < : MARQUE */
#endif
#ifndef AIRC_SOL_BOUTON_MOYEN_MAX_MS
#define AIRC_SOL_BOUTON_MOYEN_MAX_MS       2500u   /* < : RESUME */
#endif
/* Au-dela : proposition d'armement (a confirmer). */

/* Appui plus long que cela : le bouton est repute BLOQUE (coince par le
 * boitier, court-circuit). Aucune commande n'est produite et l'anomalie est
 * affichee. 30 s d'appui volontaire n'existent pas. */
#ifndef AIRC_SOL_BOUTON_BLOQUE_MS
#define AIRC_SOL_BOUTON_BLOQUE_MS          30000u
#endif

/* Fenetre de confirmation d'un armement. ARMER met le vehicule en etat de
 * declenchement : cette commande ne part JAMAIS sur un appui unique.
 * 5 s = le temps de lire la question sur l'ecran et d'appuyer. */
#ifndef AIRC_SOL_CONFIRMATION_MS
#define AIRC_SOL_CONFIRMATION_MS           5000u
#endif

/* ===========================================================================
 *  5. VOIE MONTANTE — CDC EF-308
 * ========================================================================= */

/* Nombre d'emissions d'une meme commande. Le lien est non fiable et il n'y a
 * PAS d'accuse de reception dans le protocole gele : la seule parade est la
 * repetition. Le vehicule deduplique par identifiant de commande.
 * 3 emissions a 5 % de perte unitaire : probabilite de perte totale 1,25e-4. */
#ifndef AIRC_SOL_CMD_REPETITIONS
#define AIRC_SOL_CMD_REPETITIONS     3u
#endif

/* Intervalle entre deux emissions. Pendant une emission la station est
 * SOURDE (le SX1262 est half-duplex) : 300 ms laisse passer plusieurs trames
 * d'etat entre deux repetitions au lieu de creuser un trou de reception. */
#ifndef AIRC_SOL_CMD_INTERVALLE_MS
#define AIRC_SOL_CMD_INTERVALLE_MS   300u
#endif

/* Nombre de commandes en attente que la station accepte de garder. Une file
 * de taille fixe, allouee statiquement (CDC ENF-101). 8 = bien plus qu'un
 * operateur ne peut en produire a la main entre deux emissions. */
#ifndef AIRC_SOL_CMD_FILE_TAILLE
#define AIRC_SOL_CMD_FILE_TAILLE     8u
#endif

/* ===========================================================================
 *  6. PONT USB VERS LE PC — CDC IF-02
 * ========================================================================= */

/* Delai d'attente d'ecriture USB, en millisecondes. 0 = JAMAIS bloquant.
 * ⚠️ C'est un choix de conception, pas un reglage de confort : si le PC
 * cesse de lire, la station DOIT continuer a recevoir la radio. Un bloc qui
 * ne tient pas dans le tampon est perdu ENTIER et COMPTE (jamais tronque). */
#ifndef AIRC_SOL_USB_TIMEOUT_TX_MS
#define AIRC_SOL_USB_TIMEOUT_TX_MS   0u
#endif

/* ===========================================================================
 *  7. TACHES — frontiere coeur 1 / coeur 0
 *
 *  Meme principe que le vehicule (decoupage.md §1), pour la meme raison :
 *    coeur 1  reception radio, validation, relais USB — NE BLOQUE JAMAIS
 *    coeur 0  ecran, boutons — A LE DROIT de bloquer (24 ms par image I2C)
 * ========================================================================= */

#ifndef AIRC_SOL_COEUR_RECEPTION
#define AIRC_SOL_COEUR_RECEPTION     1
#endif
#ifndef AIRC_SOL_COEUR_PRESENTATION
#define AIRC_SOL_COEUR_PRESENTATION  0
#endif
/* Piles dimensionnees en octets. La tache de reception n'appelle ni printf ni
 * bibliotheque graphique : 6 ko couvrent la pile RadioLib + l'analyseur.
 * La tache de presentation porte U8g2 et snprintf : 8 ko. Le drapeau
 * -fstack-usage de platformio.ini permet de verifier ces marges. */
#ifndef AIRC_SOL_PILE_RECEPTION
#define AIRC_SOL_PILE_RECEPTION      6144u
#endif
#ifndef AIRC_SOL_PILE_PRESENTATION
#define AIRC_SOL_PILE_PRESENTATION   8192u
#endif
#ifndef AIRC_SOL_PRIO_RECEPTION
#define AIRC_SOL_PRIO_RECEPTION      10u
#endif
#ifndef AIRC_SOL_PRIO_PRESENTATION
#define AIRC_SOL_PRIO_PRESENTATION   3u
#endif

/* Reveil periodique de la tache de reception en l'absence de paquet. Le
 * reveil sur arrivee de paquet est IMMEDIAT (interruption DIO1 -> semaphore) :
 * ce delai ne conditionne donc pas la latence de relais, seulement la
 * fraicheur de la detection de silence et le rythme de la voie montante. */
#ifndef AIRC_SOL_RECEPTION_REVEIL_MS
#define AIRC_SOL_RECEPTION_REVEIL_MS 20u
#endif

/* Periode de scrutation des boutons. 10 ms : trois fois plus rapide que
 * l'anti-rebond de 25 ms, donc la classification de duree est exacte a
 * +/- 10 ms — sans rapport avec des frontieres a 800 et 2500 ms. */
#ifndef AIRC_SOL_BOUTON_PERIODE_MS
#define AIRC_SOL_BOUTON_PERIODE_MS   10u
#endif

#endif /* AIRC_SOL_CONFIG_H */
