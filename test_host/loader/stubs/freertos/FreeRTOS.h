/* SPDX-License-Identifier: MIT */
#pragma once
/* Host stub of the critical-section calls of freertos/FreeRTOS.h that espm_verify.c makes. A critical section is a
 * counter here, so that the test (verify.c) can say whether one is open at a given moment: the HMAC of a whole ELF must
 * not run inside one. Nothing here excludes anything: the test runs on one thread. */
typedef struct { int unused; } portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED { 0 }

static int stub_critical_depth;
#define portENTER_CRITICAL(mux) do { (void)(mux); stub_critical_depth++; } while (0)
#define portEXIT_CRITICAL(mux)  do { (void)(mux); stub_critical_depth--; } while (0)
