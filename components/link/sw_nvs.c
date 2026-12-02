#include "sw_nvs.h"

bool sw_nvs_wipe_allowed(int err)
{
    return err == SW_NVS_ERR_NO_FREE_PAGES || err == SW_NVS_ERR_NEW_VERSION;
}
