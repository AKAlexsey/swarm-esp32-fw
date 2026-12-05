/* Minimal assertion helpers for the host tests. */
#pragma once
#include <stdio.h>
#include <string.h>

extern int t_checks, t_failures;

#define CHECK(c) do { t_checks++; if (!(c)) { t_failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_INT(got, want) do { long long g_ = (long long)(got), w_ = (long long)(want); t_checks++; \
    if (g_ != w_) { t_failures++; printf("  FAIL %s:%d: %s == %lld, want %lld\n", __FILE__, __LINE__, #got, g_, w_); } } while (0)
#define CHECK_STR(got, want) do { const char *g_ = (got), *w_ = (want); t_checks++; \
    if (strcmp(g_, w_) != 0) { t_failures++; printf("  FAIL %s:%d: %s\n    got:  %s\n    want: %s\n", __FILE__, __LINE__, #got, g_, w_); } } while (0)
#define RUN(fn) do { printf("%s\n", #fn); fn(); } while (0)

void test_crc(void);
void test_lp(void);
void test_mj_cmd(void);
void test_fmt(void);
void test_otl(void);
void test_nvs_policy(void);
void test_session(void);
void test_uart_v2(void);
void test_uart_v2_fuzz(void);
void test_ota_backend(void);
void test_mesh_air(void);
void test_mesh_peers(void);
void test_mesh_engine(void);
void test_mesh_sim(void);
void test_idslot(void);
void test_mesh_fuzz(void);
