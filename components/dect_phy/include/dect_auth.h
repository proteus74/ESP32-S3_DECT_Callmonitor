/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* DECT authentication (EN 300 175-7): DSAA and the A11/A12/A21/A22 processes. Byte strings in NWK order (as in the
 * <<RAND>>, <<RS>>, <<RES>> information elements, most significant byte first). */
#ifndef DECT_AUTH_H_
#define DECT_AUTH_H_
#include <stdint.h>

void dect_dsaa(const uint8_t key[16], const uint8_t rand[8], uint8_t out[16]);
/* PIN digits to the 32-bit authentication code. */
void dect_pin_to_ac(const char *pin, uint8_t ac[4]);
/* Process B1: a key of len octets (AC, UAK) expanded to the 128-bit K. */
void dect_auth_b1(const uint8_t *v, unsigned len, uint8_t k[16]);
void dect_auth_a11(const uint8_t k[16], const uint8_t rs[8], uint8_t ks[16]);
void dect_auth_a12(const uint8_t ks[16], const uint8_t rand_f[8], uint8_t dck[8], uint8_t res1[4]);
/* KS' = A21: the new UAK in key allocation */
void dect_auth_a21(const uint8_t k[16], const uint8_t rs[8], uint8_t ks2[16]);
void dect_auth_a22(const uint8_t ks2[16], const uint8_t rand_p[8], uint8_t res2[4]);
#endif
