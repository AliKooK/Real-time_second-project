#ifndef OUTPUT_H
#define OUTPUT_H

#include "building.h"
#include "input.h"
#include "simulation.h"

/* Optional export of run artifacts (summary + traces).
 * Enabled when environment variable P2RT_EXPORT is set (any value).
 * Output directory defaults to ./p2rt_output unless P2RT_OUTPUT_DIR is set.
 */
int output_should_export(void);
const char *output_get_dir(void);
int output_export_all(const char *out_dir, const Building *b, const PlannerConfig *cfg, const SimulationComparison *cmp);

#endif /* OUTPUT_H */
