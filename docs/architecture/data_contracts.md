# Data Contracts

## Spatial maneuver outcome v1

The Step 80 candidate passes immutable `ManeuverOutcome` observations to
World State Manager. Each attempt keeps its native action result, planned
poses and identity, boot and execution context, measured stop poses when
available, and explicit unknowns. Modeled footprint support and observed
occupancy are retained with their coordinate and time provenance. Task
Evaluator uses context overlap to evaluate applicability. Decision Engine
uses those evaluations to choose a strategy. A control failure does not
change occupancy. The detailed semantics and open verification bounds are
recorded in the [Step 80 handoff](../handoffs/SIE_STEP80_SPATIAL_EXPERIENCE.md).
