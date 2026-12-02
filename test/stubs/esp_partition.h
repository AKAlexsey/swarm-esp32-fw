#pragma once
#include <stdint.h>
typedef struct esp_partition {
    char     label[17];
    uint32_t size;
} esp_partition_t;
