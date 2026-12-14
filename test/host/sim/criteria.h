/* Acceptance criteria of one closed-loop run (docs/design.md#acceptance). */
#pragma once
#include <stdbool.h>
#include <stdio.h>

#include "metrics.h"

/* Nominal table: writes each failed criterion as one line to report; true when all hold. */
bool criteria_nominal(const run_metrics_t *m, FILE *report);

/* Per-run criteria of the Monte Carlo table: writes "pass_<criterion> 0|1" lines to out and each failed
   criterion as one line to report; true when all hold. */
bool criteria_dispersed(const run_metrics_t *m, FILE *out, FILE *report);
