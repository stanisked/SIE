# Step 79 — Adaptive Autonomous Navigation

## Step 80 spatial experience checkpoint · 2026-12-05

Seventh mission `r4F1gY` remains `PASS / OPERATOR_CANCELLED`, `EXPLORATION_INCOMPLETE`. Step 80 adds an opt-in maneuver experience and departure strategy candidate. The existing NavFn + RPP runtime profile remains the default. State Lattice + reverse-capable RPP is an isolated verification profile. Pi Jazzy plugin results and physical acceptance remain open. ARCH-014 and all existing physical protections apply. [Evidence and Jazzy procedure](SIE_STEP80_SPATIAL_EXPERIENCE.md)

## Sixth mission disposition

Overall `wnvYTq` result remains **FAIL** due to `WHEEL_WRONG_DIRECTION / RIGHT`.
Step 78 Phase B was **physically demonstrated for one complete recovery cycle**.
Phase B recovery and overall mission completion have different acceptance scopes.
Mission manifest 37/37, SHA-256
`9943c77a7a9f85dac8c0a8321e461724c8f11f6065fee09987c17fb34ad486d9`.
CTRACE manifest 3/3, SHA-256
`0e367ad90fe7e3c28f34084555c58ccb2e1e71c5b5ac60060705ebbc206ed0cf`.
Both record boot `A22F846A325F765A`. Reconstructed archive for deployment
`68a08a486b260baea6b32e4caa75ac3dd6f81c47` matched the recorded digest
`420d7eaeb5f55f3be1749b7a40e250cae57e49862018d8c809c32a99313695fe`.

The RIGHT breakaway block at 750430 device ms invalidated the old epoch.
After action cancellation and a confirmed STOPPED in epoch 20 at 751131 ms,
the mission selected another observed goal, planned 0.454 m, and issued
a fresh arm and CVEL in epoch 21. FollowPath succeeded and exploration
continued. The final fault in epoch 51 is a separate event.

## 79.1 — Direction protection evidence

Recorded terminal context: RIGHT was coasting with a positive target,
latest recorded prior drive +175 PWM, and LEFT was running at −220
PWM. The last measurement reports −100 ticks/s on both wheels, consistent
with −2 ticks over 20 ms. CTRACE did not record every pin change from the
last ARMED row through FAULT. The fault snapshot retained RIGHT COASTING.
This establishes a direction disagreement under a positive target.
It does not establish a motor driven in the wrong direction or explain
what caused the encoder edges.

Commit `286b31babd1a0c8150aba2b10b678f180c96a29a` records for each wheel
in the direction-fault CSTATUS its last applied pin mode, signed PWM,
mixed-mode/direction flag and signed ticks over the sample interval.
The software-applied state comes from the same pin-write path. Intra-interval
output changes are marked mixed rather than attributed to a single drive
mode. Measurement sample, timing and interlock errors still follow their
own critical paths. The original signed-direction guard and priority
BRAKE/fault latch stay active, including in COAST. A single observed
reverse interval cannot distinguish passive recoil, ongoing uncontrolled
motion, or encoder error. A recoverable classification remains open.
The native fixed-input regression reproduced the reported terminal guard
condition and also checked DRIVE and mixed output. Native suite 25/25.
Powered trace app build passed, SHA-256
`37183f7d1f7d3704b91317b3cb3d319c170d54260a3eeab4263cf4c9d1fff38a`.
The build is stored locally in `../step79-direction-evidence-286b31b`.
No change to the traction profile or safeguards. No image was installed.

## 79.2 — Alternative approaches

The nine NO_VALID_CONTROL outcomes are goals 6–14. All had a successful
NavFn plan and the Controller Server logged collision predicted by RPP.
At goals 6, 13 and 14 the first delivered motion was a pivot request
(linear 0 m/s, angular +0.2133 rad/s, wheel targets +31/−31 ticks/s).
The six goals 7–12 share the exact same start pose and map revision.
Each produced only zero velocity and no delivered CVEL. Their first
0.30 m of path heads through the same coarse west/northwest departure
region despite differing endpoints. Goals 13–14 point initially south,
and the robot heading changed before goal 14.

The observer recorded rolling costmap and arc context for all nine.
Relative to goal 7, goals 8–9 change ten costmap cells and goals 10–12
change thirteen. Goals 8–9 share a content snapshot and goals 10–12
share another. Some arcs predate the matching plan. A controller-internal
collision cell or physical source cannot be identified from these
asynchronous observer records. Mutable costmap evidence is respected
even when the global map revision is unchanged.

The mission now remembers a failed approach by stamped planning start
pose, map content revision, observed local costmap content and the
planned departure displacement at the configured lookahead, quantized
at grid resolution. This key is a planning choice heuristic, not RPP's
trajectory or collision test. A known equivalent is deferred before
FollowPath. Changed costmap content or a different departure can be
considered. Task Evaluator also checks connectivity of a return toward a
previously observed position; Nav2 still produces and checks the new
path. This is not a forced reverse maneuver. UNKNOWN and collision
semantics are unchanged.

Sixth-mission replay pairing each plan with its recorded refusal
context deferred goals **9, 11 and 12**, and retained 8 and 10 because
their costmap contents changed. The refusal snapshots are offline
proxies for the live pre-action observations. The replay does not
predict exact live deferrals or imply a different approach would pass.
The operational mock test verifies the supervisor can request another
plan without sending the equivalent plan to FollowPath, then returns
to exploration. Host suite 214/214. No physical tests were run.

Operational code: `f7be13e6ca69db6134bf6a2819fa3e78b0c32c5f`.

Graphify used the exact operational commit. It contains 9,611 nodes and 25,863 edges. SHA-256 `8dbc6b123b8154adcef94d5e28537f84e48053f4b2da13d0c9bcb14bda3813be`. Local export `../graphify-step79-f7be13e6ca69`.
