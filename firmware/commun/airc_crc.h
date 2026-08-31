/* ===========================================================================
 *  AI_RC — CRC16 et CRC32
 *
 *  CRC16 : trames (CDC EF-206).
 *  CRC32 : fichiers de configuration (CDC ENF-307).
 *
 *  CRC-16/CCITT-FALSE : polynome 0x1021, initialisation 0xFFFF, sans
 *  reflexion, sans XOR final. Choisi pour sa distance de Hamming sur des
 *  charges courtes et parce qu'il est trivialement implementable sans table
 *  — donc verifiable a la lecture.
 *
 *  Implementation sans table : 263 octets max par trame, 8 iterations par
 *  octet, soit ~2 kcycles. A 4 kHz de blocs de 40 echantillons, cela fait
 *  ~250 kcycles/s sur 240 MHz, soit 0,1 % d'un coeur. Une table de 512 octets
 *  ne se justifie pas.
 *  ========================================================================= */

#ifndef AIRC_CRC_H
#define AIRC_CRC_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIRC_CRC16_INIT  0xFFFFu

/* Calcule le CRC16 de `n` octets. `octets` peut etre NULL si n vaut 0. */
uint16_t airc_crc16(const uint8_t *octets, size_t n);

/* Variante incrementale, pour chainer plusieurs zones sans les concatener. */
uint16_t airc_crc16_maj(uint16_t crc, const uint8_t *octets, size_t n);

/* CRC-32 (IEEE 802.3) pour les fichiers de configuration — CDC ENF-307. */
uint32_t airc_crc32(const uint8_t *octets, size_t n);
uint32_t airc_crc32_maj(uint32_t crc, const uint8_t *octets, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_CRC_H */
