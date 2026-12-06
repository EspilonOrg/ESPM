/* SPDX-License-Identifier: MIT */
/*
 * Prints the offset and size of every espm_sys_t member, from the tables that
 * gen_layout.py writes into layout_data.c. Built and run by abi/run.sh.
 */
#include <stdio.h>

extern const unsigned long espm_layout_size;
extern const unsigned long espm_layout_n;
extern const char *const espm_layout_name[];
extern const unsigned long espm_layout_off[];
extern const unsigned long espm_layout_sz[];

int main(void)
{
    printf("sizeof %lu\n", espm_layout_size);
    for (unsigned long i = 0; i < espm_layout_n; i++)
        printf("%lu %s %lu %lu\n", i, espm_layout_name[i], espm_layout_off[i], espm_layout_sz[i]);
    return 0;
}
