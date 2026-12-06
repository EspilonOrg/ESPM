#pragma once
#include <stdbool.h>
typedef struct { int id; } esp_efuse_desc_t;
bool esp_efuse_read_field_bit(const esp_efuse_desc_t *field[]);
