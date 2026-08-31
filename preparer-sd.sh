#!/usr/bin/env bash
#
# AI_RC — preparation de la carte microSD du vehicule
#
# Cree l'arborescence, copie la configuration, et POSE LES CRC32.
#
# ⚠️ POURQUOI LES CRC COMPTENT (CDC ENF-307)
#    Une carte SD dans une voiture qui vibre a 100 km/h, ca se corrompt. Un
#    fichier de configuration silencieusement altere donnerait des seuils
#    faux, donc des alertes fausses, donc plus aucune confiance dans les
#    alertes. Le firmware verifie le CRC au demarrage et REFUSE D'ARMER si
#    la configuration est corrompue.
#    Un crc32 = 0 signifie « non protege » : accepte AU STAND seulement.
#
# Usage :  ./preparer-sd.sh /media/$USER/sd
#
set -euo pipefail

CIBLE="${1:-}"
if [[ -z "$CIBLE" ]]; then
    echo "usage : $0 <point-de-montage-de-la-sd>" >&2
    echo "exemple : $0 /media/$USER/sd" >&2
    exit 2
fi
if [[ ! -d "$CIBLE" ]]; then
    echo "ERREUR : $CIBLE n'existe pas ou n'est pas monte" >&2
    exit 2
fi
if [[ ! -w "$CIBLE" ]]; then
    echo "ERREUR : $CIBLE n'est pas inscriptible" >&2
    exit 2
fi

RACINE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PYTHON="$RACINE/.venv/bin/python"
CONFIG="$RACINE/config"

echo "AI_RC — preparation de $CIBLE"
echo

# --- arborescence -----------------------------------------------------------
mkdir -p "$CIBLE/config" "$CIBLE/runs"
echo "  /config/                  cree"
echo "  /runs/                    cree"

# --- copie et signature ------------------------------------------------------
# On signe avec airc_crc32 du noyau C — le MEME code que celui qui verifiera
# a bord. Reimplementer un CRC32 en Python ici serait une deuxieme source de
# verite, donc une derive possible.

# Tableau de mappages : source -> destination
# (Les fichiers sources gardent leurs noms actuels dans software/config/ ;
#  on les renomme uniquement sur la carte)
declare -A copie_dest=(
    ["vehicule-A.cfg"]="vehicule.cfg"
    ["terrain-GABARIT.cfg"]="terrain.cfg"
    ["alertes.cfg"]="alertes.cfg"
)

for source in "${!copie_dest[@]}"; do
    [[ -f "$CONFIG/$source" ]] || { echo "  $source : ABSENT de config/, ignore"; continue; }
    dest="${copie_dest[$source]}"
    cp "$CONFIG/$source" "$CIBLE/config/$dest"
    # La signature est deleguee a signer-config.py, qui appelle lui-meme
    # signer_cfg() de terrain.py — la fonction que le VERIFICATEUR emploie.
    # Aucune canonicalisation n'est reecrite ici : ce serait une seconde
    # source de verite, donc une derive garantie.
    # ⚠️ IMPORTANT : signer-config.py est appele sur le NOM FINAL, pas sur
    # le nom source. Le CRC protege exactement ce que le firmware lira.
    crc=$("$PYTHON" "$RACINE/signer-config.py" "$CIBLE/config/$dest")
    printf "  %s -> /config/%-24s copie · CRC32 %s\n" "$source" "$dest" "$crc"
done

# --- avertissement sur les valeurs a mesurer --------------------------------
if grep -q "A_MESURER" "$CIBLE/config/vehicule.cfg" 2>/dev/null; then
    echo
    echo "  ⚠️  vehicule.cfg contient encore des valeurs A_MESURER :"
    grep -n "A_MESURER" "$CIBLE/config/vehicule.cfg" | sed 's/^/       /'
    echo "      Le firmware REFUSERA D'ARMER tant qu'elles valent 0."
    echo "      C'est voulu : sans elles, toute la chaine aerodynamique"
    echo "      produit des chiffres faux d'un facteur inconnu."
    echo "      Demarrer et essayer au stand reste possible."
fi

# --- note a bord ------------------------------------------------------------
cat > "$CIBLE/LISEZMOI.txt" <<'TXT'
AI_RC — carte du vehicule

/config/   configuration lue au demarrage, protegee par CRC32
/runs/     un dossier par run, cree par le firmware

Ne pas editer les .cfg a la main sur cette carte : le CRC ne suivrait pas et
le firmware refuserait d'armer. Editer dans software/config/ sur le PC, puis
relancer software/preparer-sd.sh.

Retirer la carte APRES extinction. Le firmware ferme le run et ecrit le pied ;
c'est ce pied qui distingue une fin normale d'une coupure d'alimentation.
TXT
echo "  /LISEZMOI.txt             ecrit"

sync
echo
echo "Carte prete. Ejecter proprement :"
echo "  udisksctl unmount -b /dev/sda1"
