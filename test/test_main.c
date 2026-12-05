#include <stdlib.h>

#include "t.h"

int t_checks, t_failures;

extern long fuzz_iterations;

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "fuzz") == 0) {   /* make fuzz [FUZZ_ITER=n]: only the fuzzers */
        if (argc > 2) {
            fuzz_iterations = atol(argv[2]);
        }
        RUN(test_mesh_fuzz);
#ifndef MESH_ONLY
        RUN(test_uart_v2_fuzz);
#endif
        printf("\n%d checks, %d failures\n", t_checks, t_failures);
        return t_failures ? 1 : 0;
    }
#ifndef MESH_ONLY   /* make coverage builds only the mesh tests */
    RUN(test_crc);
    RUN(test_lp);
    RUN(test_mj_cmd);
    RUN(test_fmt);
    RUN(test_otl);
    RUN(test_nvs_policy);
    RUN(test_session);
    RUN(test_uart_v2);
    RUN(test_ota_backend);
#endif
    RUN(test_mesh_air);
    RUN(test_mesh_peers);
    RUN(test_mesh_engine);
    RUN(test_mesh_sim);
    RUN(test_idslot);
    RUN(test_mesh_fuzz);
    printf("\n%d checks, %d failures\n", t_checks, t_failures);
    return t_failures ? 1 : 0;
}
