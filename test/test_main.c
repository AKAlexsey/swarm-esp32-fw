#include "t.h"

int t_checks, t_failures;

int main(void)
{
    RUN(test_crc);
    RUN(test_lp);
    RUN(test_mj_cmd);
    RUN(test_fmt);
    RUN(test_otl);
    RUN(test_nvs_policy);
    RUN(test_session);
    RUN(test_ota_backend);
    printf("\n%d checks, %d failures\n", t_checks, t_failures);
    return t_failures ? 1 : 0;
}
