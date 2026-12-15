/* sv_crc32.c — CRC-32 à table de 16 entrées (64 octets de flash), sans allocation. */
#include "sv/sv_crc32.h"

static const uint32_t k_tab[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu, 0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu, 0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu};

uint32_t sv_crc32_begin(void) { return 0xFFFFFFFFu; }

uint32_t sv_crc32_update(uint32_t crc, const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    while (len--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ k_tab[crc & 0x0Fu];
        crc = (crc >> 4) ^ k_tab[crc & 0x0Fu];
    }
    return crc;
}

uint32_t sv_crc32_end(uint32_t crc) { return crc ^ 0xFFFFFFFFu; }

uint32_t sv_crc32(const void *data, size_t len)
{
    return sv_crc32_end(sv_crc32_update(sv_crc32_begin(), data, len));
}
