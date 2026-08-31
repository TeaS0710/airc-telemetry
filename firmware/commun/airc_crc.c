/* ===========================================================================
 *  AI_RC — CRC16 / CRC32, implementation sans table
 *  Voir airc_crc.h pour la justification du choix.
 *  ========================================================================= */

#include "airc_crc.h"

uint16_t airc_crc16_maj(uint16_t crc, const uint8_t *octets, size_t n)
{
    if (octets == NULL) {
        return crc;
    }

    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)((uint16_t)octets[i] << 8);

        for (int b = 0; b < 8; ++b) {
            if ((crc & 0x8000u) != 0u) {
                /* Le decalage se fait sur uint32 puis se retronque : eviter
                   toute promotion implicite vers int signe. */
                crc = (uint16_t)(((uint32_t)crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)((uint32_t)crc << 1);
            }
        }
    }

    return crc;
}

uint16_t airc_crc16(const uint8_t *octets, size_t n)
{
    return airc_crc16_maj(AIRC_CRC16_INIT, octets, n);
}

uint32_t airc_crc32_maj(uint32_t crc, const uint8_t *octets, size_t n)
{
    if (octets == NULL) {
        return crc;
    }

    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint32_t)octets[i];

        for (int b = 0; b < 8; ++b) {
            uint32_t masque = (uint32_t)0 - (crc & 1u);  /* 0xFFFFFFFF ou 0 */
            crc = (crc >> 1) ^ (0xEDB88320u & masque);
        }
    }

    return crc;
}

uint32_t airc_crc32(const uint8_t *octets, size_t n)
{
    return airc_crc32_maj(0xFFFFFFFFu, octets, n) ^ 0xFFFFFFFFu;
}
