/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * ================================================================
 * aic_mbedtls_port_example.c - example external implementation of the mbedTLS crypto interface
 *
 * Purpose (USE_BUILTIN_MBEDTLS=0, see "mbedTLS Crypto library selection" in platform_config.mk):
 *   When the platform SDK already ships a standard mbedTLS (>=3.6), there is no need to link the built-in libaic_mbedtls.a;
 *   only the 35 aic_mbedtls_* symbols need to be provided (22 MPI + 13 ECP).
 *
 * Interface mapping (core idea):
 *   aic_mbedtls_* interfaces = the standard mbedtls API with an "aic_" prefix; the signatures are identical.
 *   Each function in this example therefore forwards directly to the standard mbedtls interface with the aic_ prefix removed:
 *     aic_mbedtls_mpi_init(X)      → mbedtls_mpi_init(X)
 *     aic_mbedtls_ecp_group_load() → mbedtls_ecp_group_load()
 *   The full contract is in host/thirdparty/mbedtls_v3_6_2/include/aic_mbedtls_crypto_if.h
 *
 * Usage:
 *   1. platform_config.mk: USE_BUILTIN_MBEDTLS=0
 *   2. SRC_PLATFORM += $(PLATFORM_PATH)/crypto/aic_mbedtls_port_example.c
 *      (with USE_BUILTIN_MBEDTLS=0 the top-level Makefile builds this file by default;
 *       AIC_MBEDTLS_FWD_EXAMPLE=0 disables it in favour of a fully custom implementation)
 *   3. EXT_INC_DIRS += <platform mbedtls header path> (so #include <mbedtls/bignum.h> works)
 *   4. Have the SDK link the platform mbedtls library (link libaic_mbedtls.a no longer)
 *
 * Note: this file targets the platform's own "standard mbedtls" (functions named mbedtls_*).
 *       The driver's vendored mbedtls (host/thirdparty/mbedtls_v3_6_2) has
 *       aic_-prefixed function names and must not be mixed with this file.
 * ================================================================
 */

#include "mbedtls/bignum.h"
#include "mbedtls/ecp.h"

/* ================================================================
 * Part 1: big number interfaces (MPI) - 22 functions
 * Each function -> the same-named standard mbedtls interface with the aic_ prefix removed
 * ================================================================ */

/* --- Lifecycle --- */

/* aic_mbedtls_mpi_init → mbedtls_mpi_init */
void aic_mbedtls_mpi_init(mbedtls_mpi *X)
{
    mbedtls_mpi_init(X);
}

/* aic_mbedtls_mpi_free → mbedtls_mpi_free */
void aic_mbedtls_mpi_free(mbedtls_mpi *X)
{
    mbedtls_mpi_free(X);
}

/* --- Copy and assignment --- */

/* aic_mbedtls_mpi_copy → mbedtls_mpi_copy */
int aic_mbedtls_mpi_copy(mbedtls_mpi *X, const mbedtls_mpi *Y)
{
    return mbedtls_mpi_copy(X, Y);
}

/* aic_mbedtls_mpi_lset → mbedtls_mpi_lset */
int aic_mbedtls_mpi_lset(mbedtls_mpi *X, mbedtls_mpi_sint z)
{
    return mbedtls_mpi_lset(X, z);
}

/* aic_mbedtls_mpi_safe_cond_assign → mbedtls_mpi_safe_cond_assign */
int aic_mbedtls_mpi_safe_cond_assign(mbedtls_mpi *X, const mbedtls_mpi *Y,
                                     unsigned char assign)
{
    return mbedtls_mpi_safe_cond_assign(X, Y, assign);
}

/* --- Serialization --- */

/* aic_mbedtls_mpi_read_binary → mbedtls_mpi_read_binary */
int aic_mbedtls_mpi_read_binary(mbedtls_mpi *X, const unsigned char *buf,
                                size_t buflen)
{
    return mbedtls_mpi_read_binary(X, buf, buflen);
}

/* aic_mbedtls_mpi_write_binary → mbedtls_mpi_write_binary */
int aic_mbedtls_mpi_write_binary(const mbedtls_mpi *X, unsigned char *buf,
                                 size_t buflen)
{
    return mbedtls_mpi_write_binary(X, buf, buflen);
}

/* --- Query --- */

/* aic_mbedtls_mpi_size → mbedtls_mpi_size */
size_t aic_mbedtls_mpi_size(const mbedtls_mpi *X)
{
    return mbedtls_mpi_size(X);
}

/* aic_mbedtls_mpi_bitlen → mbedtls_mpi_bitlen */
size_t aic_mbedtls_mpi_bitlen(const mbedtls_mpi *X)
{
    return mbedtls_mpi_bitlen(X);
}

/* --- Comparison --- */

/* aic_mbedtls_mpi_cmp_mpi → mbedtls_mpi_cmp_mpi */
int aic_mbedtls_mpi_cmp_mpi(const mbedtls_mpi *X, const mbedtls_mpi *Y)
{
    return mbedtls_mpi_cmp_mpi(X, Y);
}

/* aic_mbedtls_mpi_cmp_int → mbedtls_mpi_cmp_int */
int aic_mbedtls_mpi_cmp_int(const mbedtls_mpi *X, mbedtls_mpi_sint z)
{
    return mbedtls_mpi_cmp_int(X, z);
}

/* --- Shifts --- */

/* aic_mbedtls_mpi_shift_r → mbedtls_mpi_shift_r */
int aic_mbedtls_mpi_shift_r(mbedtls_mpi *X, size_t count)
{
    return mbedtls_mpi_shift_r(X, count);
}

/* --- Arithmetic --- */

/* aic_mbedtls_mpi_add_mpi → mbedtls_mpi_add_mpi */
int aic_mbedtls_mpi_add_mpi(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *B)
{
    return mbedtls_mpi_add_mpi(X, A, B);
}

/* aic_mbedtls_mpi_sub_mpi → mbedtls_mpi_sub_mpi */
int aic_mbedtls_mpi_sub_mpi(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *B)
{
    return mbedtls_mpi_sub_mpi(X, A, B);
}

/* aic_mbedtls_mpi_mul_mpi → mbedtls_mpi_mul_mpi */
int aic_mbedtls_mpi_mul_mpi(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *B)
{
    return mbedtls_mpi_mul_mpi(X, A, B);
}

/* aic_mbedtls_mpi_div_mpi → mbedtls_mpi_div_mpi */
int aic_mbedtls_mpi_div_mpi(mbedtls_mpi *Q, mbedtls_mpi *R,
                            const mbedtls_mpi *A, const mbedtls_mpi *B)
{
    return mbedtls_mpi_div_mpi(Q, R, A, B);
}

/* aic_mbedtls_mpi_add_int → mbedtls_mpi_add_int */
int aic_mbedtls_mpi_add_int(mbedtls_mpi *X, const mbedtls_mpi *A,
                            mbedtls_mpi_sint b)
{
    return mbedtls_mpi_add_int(X, A, b);
}

/* aic_mbedtls_mpi_sub_int → mbedtls_mpi_sub_int */
int aic_mbedtls_mpi_sub_int(mbedtls_mpi *X, const mbedtls_mpi *A,
                            mbedtls_mpi_sint b)
{
    return mbedtls_mpi_sub_int(X, A, b);
}

/* aic_mbedtls_mpi_sub_abs → mbedtls_mpi_sub_abs */
int aic_mbedtls_mpi_sub_abs(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *B)
{
    return mbedtls_mpi_sub_abs(X, A, B);
}

/* --- Modular operations --- */

/* aic_mbedtls_mpi_mod_mpi → mbedtls_mpi_mod_mpi */
int aic_mbedtls_mpi_mod_mpi(mbedtls_mpi *R, const mbedtls_mpi *A,
                            const mbedtls_mpi *B)
{
    return mbedtls_mpi_mod_mpi(R, A, B);
}

/* aic_mbedtls_mpi_exp_mod → mbedtls_mpi_exp_mod */
int aic_mbedtls_mpi_exp_mod(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *E, const mbedtls_mpi *N,
                            mbedtls_mpi *prec_RR)
{
    return mbedtls_mpi_exp_mod(X, A, E, N, prec_RR);
}

/* aic_mbedtls_mpi_inv_mod → mbedtls_mpi_inv_mod */
int aic_mbedtls_mpi_inv_mod(mbedtls_mpi *X, const mbedtls_mpi *A,
                            const mbedtls_mpi *N)
{
    return mbedtls_mpi_inv_mod(X, A, N);
}

/* ================================================================
 * Part 2: elliptic curve interfaces (ECP) - 13 functions
 * Each function -> the same-named standard mbedtls interface with the aic_ prefix removed
 * ================================================================ */

/* --- Lifecycle --- */

/* aic_mbedtls_ecp_group_init → mbedtls_ecp_group_init */
void aic_mbedtls_ecp_group_init(mbedtls_ecp_group *grp)
{
    mbedtls_ecp_group_init(grp);
}

/* aic_mbedtls_ecp_group_free → mbedtls_ecp_group_free */
void aic_mbedtls_ecp_group_free(mbedtls_ecp_group *grp)
{
    mbedtls_ecp_group_free(grp);
}

/* aic_mbedtls_ecp_group_load → mbedtls_ecp_group_load */
int aic_mbedtls_ecp_group_load(mbedtls_ecp_group *grp, mbedtls_ecp_group_id id)
{
    return mbedtls_ecp_group_load(grp, id);
}

/* aic_mbedtls_ecp_point_init → mbedtls_ecp_point_init */
void aic_mbedtls_ecp_point_init(mbedtls_ecp_point *pt)
{
    mbedtls_ecp_point_init(pt);
}

/* aic_mbedtls_ecp_point_free → mbedtls_ecp_point_free */
void aic_mbedtls_ecp_point_free(mbedtls_ecp_point *pt)
{
    mbedtls_ecp_point_free(pt);
}

/* --- Point operations --- */

/* aic_mbedtls_ecp_mul → mbedtls_ecp_mul */
int aic_mbedtls_ecp_mul(mbedtls_ecp_group *grp, mbedtls_ecp_point *R,
                        const mbedtls_mpi *m, const mbedtls_ecp_point *P,
                        int (*f_rng)(void *, unsigned char *, size_t),
                        void *p_rng)
{
    return mbedtls_ecp_mul(grp, R, m, P, f_rng, p_rng);
}

/* aic_mbedtls_ecp_muladd → mbedtls_ecp_muladd */
int aic_mbedtls_ecp_muladd(mbedtls_ecp_group *grp, mbedtls_ecp_point *R,
                           const mbedtls_mpi *m, const mbedtls_ecp_point *P,
                           const mbedtls_mpi *n, const mbedtls_ecp_point *Q)
{
    return mbedtls_ecp_muladd(grp, R, m, P, n, Q);
}

/* --- Serialization --- */

/* aic_mbedtls_ecp_point_write_binary → mbedtls_ecp_point_write_binary */
int aic_mbedtls_ecp_point_write_binary(const mbedtls_ecp_group *grp,
                                       const mbedtls_ecp_point *P,
                                       int format, size_t *olen,
                                       unsigned char *buf, size_t buflen)
{
    return mbedtls_ecp_point_write_binary(grp, P, format, olen, buf, buflen);
}

/* aic_mbedtls_ecp_point_read_binary → mbedtls_ecp_point_read_binary */
int aic_mbedtls_ecp_point_read_binary(const mbedtls_ecp_group *grp,
                                      mbedtls_ecp_point *P,
                                      const unsigned char *buf, size_t ilen)
{
    return mbedtls_ecp_point_read_binary(grp, P, buf, ilen);
}

/* --- Predicates --- */

/* aic_mbedtls_ecp_check_pubkey → mbedtls_ecp_check_pubkey */
int aic_mbedtls_ecp_check_pubkey(const mbedtls_ecp_group *grp,
                                 const mbedtls_ecp_point *pt)
{
    return mbedtls_ecp_check_pubkey(grp, pt);
}

/* aic_mbedtls_ecp_is_zero → mbedtls_ecp_is_zero */
int aic_mbedtls_ecp_is_zero(mbedtls_ecp_point *pt)
{
    return mbedtls_ecp_is_zero(pt);
}

/* aic_mbedtls_ecp_point_cmp → mbedtls_ecp_point_cmp */
int aic_mbedtls_ecp_point_cmp(const mbedtls_ecp_point *P,
                              const mbedtls_ecp_point *Q)
{
    return mbedtls_ecp_point_cmp(P, Q);
}

/* aic_mbedtls_ecp_set_zero → mbedtls_ecp_set_zero */
int aic_mbedtls_ecp_set_zero(mbedtls_ecp_point *pt)
{
    return mbedtls_ecp_set_zero(pt);
}
