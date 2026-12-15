/* sv_crc32.h — CRC-32/ISO-HDLC (polynôme 0xEDB88320 réfléchi), identique à zlib. */
#ifndef SV_CRC32_H
#define SV_CRC32_H
#include <stddef.h>
#include <stdint.h>

uint32_t sv_crc32(const void *data, size_t len);
/* Forme incrémentale : crc = begin(); crc = update(crc, ...)*; value = end(crc). */
uint32_t sv_crc32_begin(void);
uint32_t sv_crc32_update(uint32_t crc, const void *data, size_t len);
uint32_t sv_crc32_end(uint32_t crc);
#endif
