#!/usr/bin/env bash
# =============================================================================
#  AI_RC — regeneration de cobs_reference.json
#
#  A relancer UNIQUEMENT si cobs.cpp change de comportement (le banc
#  tests/test_cobs/test_cobs.cpp section 4 comparerait alors ses valeurs
#  codees en dur au JSON et echouerait — c'est le signal qui rappelle de
#  regenerer, et de mettre a jour les memes valeurs dans test_cobs.cpp).
#
#  N'ecrit RIEN dans platformio.ini ni dans un .cpp existant : produit
#  uniquement ce JSON, a partir du VRAI cobs.cpp de la carte.
# =============================================================================
set -euo pipefail

ICI="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$ICI/../../src"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

cat > "$TMP/gen.cpp" << 'EOF'
#include "cobs.h"
#include <cstdio>
#include <vector>
#include <cstdint>
#include <string>

static std::string hex(const uint8_t *p, size_t n) {
    static const char *h = "0123456789abcdef";
    std::string s;
    for (size_t i = 0; i < n; ++i) { s += h[p[i] >> 4]; s += h[p[i] & 0xF]; }
    return s;
}

static void un_cas(const char *nom, const std::vector<uint8_t> &src) {
    uint8_t dst[600];
    size_t n = airc_cobs_encoder(src.empty() ? nullptr : src.data(), src.size(),
                                 dst, sizeof dst);
    printf("  {\n");
    printf("    \"nom\": \"%s\",\n", nom);
    printf("    \"source_hex\": \"%s\",\n", hex(src.data(), src.size()).c_str());
    printf("    \"encode_hex\": \"%s\"\n", hex(dst, n).c_str());
    printf("  }");
}

int main() {
    printf("[\n");
    un_cas("trame_realiste_sync_A5_5A",
          {0xA5,0x5A,0x01,0x00,0x02,0x03,0xFF,0x00,0x10,0x00,0x00,0x2A});
    printf(",\n");
    un_cas("bloc_vide", {});
    printf(",\n");
    un_cas("octet_nul_en_tete", {0x00,0x01,0x02,0x03});
    printf(",\n");
    un_cas("octet_nul_en_queue", {0x01,0x02,0x03,0x00});
    printf(",\n");
    {
        std::vector<uint8_t> v;
        for (int i = 0; i < 254; ++i) { v.push_back((uint8_t)(1 + (i % 254))); }
        un_cas("sequence_254_octets_non_nuls", v);
    }
    printf(",\n");
    {
        std::vector<uint8_t> v;
        for (int i = 0; i < 300; ++i) { v.push_back((uint8_t)((i * 7 + 1) % 251 + 1)); }
        un_cas("bloc_longueur_maximale_300", v);
    }
    printf(",\n");
    un_cas("tous_nuls", {0x00,0x00,0x00});
    printf(",\n");
    un_cas("un_seul_octet_non_nul", {0x42});
    printf("\n]\n");
    return 0;
}
EOF

g++ -std=c++17 -I "$SRC" "$TMP/gen.cpp" "$SRC/cobs.cpp" -o "$TMP/gen"
"$TMP/gen" > "$ICI/cobs_reference.json"
echo "ecrit : $ICI/cobs_reference.json"
