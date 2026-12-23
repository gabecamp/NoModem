/* SPDX-License-Identifier: AGPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>
bool probe_cmd(char **w, int n);
float probe_power(uint32_t len);	/* received power at the tuned point without DC, raw units; < 0: failed */
