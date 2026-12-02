# Step 75.6e — Nav2 Controller Server, recorder only

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](../handoffs/SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next task: integrate live Nav2 with the existing UnifiedUart. Historical test scopes, results and FAIL evidence below are unchanged. Independent physical stopping and navigation admission remain open.

**DECISION — scope, 2026-12-01.** Qualify execution of the Nav2
`FollowPath` action in software. Nav2 remains a replaceable navigation
capability. SIE retains decision, evidence, and execution authorization
boundaries. The mobile MVP mission is exploration and unified mapping of
all accessible rooms in the apartment. The synthetic path is a controller
test fixture and places no size limit on that mission.

The controller is Regulated Pure Pursuit, with forward tracking and
in-place heading adjustment for differential drive. Use the installed
Jazzy Nav2 1.3.14 Controller Server and its embedded Local Costmap.
The costmap parameters and physical footprint come from Step 75.6d.
The frame chain is `odom → base_link → ld19_sensor` using LD19 Mount v2.
The only controller output is `TwistStamped` on
`/sie/diagnostics/step75_6e/controller_velocity`. The process checks
that only its recorder subscribes and refuses any other velocity
publication. The recorder publishes no commands. [Jazzy Controller
Server](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/)
· [Regulated Pure Pursuit](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/)

## Pi prerequisites and commands

The launcher requires Jazzy Nav2 1.3.14 controller, Regulated Pure
Pursuit and costmap packages in `/opt/ros/jazzy`. Controller Server
was absent at the earlier dependency checkpoint. The launcher reports
the current package versions and exits on absence or mismatch. If the
controller packages are absent, the minimum installation command is:

```bash
sudo apt install ros-jazzy-nav2-controller ros-jazzy-nav2-regulated-pure-pursuit-controller
```

From the reviewed laptop checkout, run the synthetic case first.
This enters a separate localhost ROS domain 199 before device checks.
It starts synthetic LaserScan, TF and odometry plus the Controller
Server. Its plant integrates the recorded linear and angular velocities
into changing pose and odometry and feeds those values back to Nav2.
It has no serial or actuator route.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh controller-synthetic
```

The fixture expects goal success with forward and steering commands,
then a zero command. It expects Nav2 to cancel an active goal when
requested and to emit a zero command. In separate trials it withholds
odometry and scans while the other input continues. The diagnostic client
detects missing or stale input and cancels. It verifies the first
recorded zero within one second of cancellation request and no later
nonzero command in the observation window. Odometry and scan freshness
are bounded at 0.35 s and the 5 Hz costmap at 0.65 s. These bounds are
diagnostic fixture settings. Nav2 publishes the zero, and this result
does not qualify physical stopping, braking or motor safety.

Inspect the printed evidence directory for `controller_qualification.json`,
`follow_path_cases.json`, `follow_path_goals.jsonl`, `controller_velocity.jsonl`,
`synthetic_pose.jsonl`, effective parameters, graph records, logs and
`SHA256SUMS.txt`. A pass requires successful lifecycle cleanup, first
SIGINT exit code 0 and an empty final graph.

The separate live verification is an idle integration check with actual
LD19 and continuous read-only wheel odometry. Confirm that traction power
is physically disconnected, the cart is stationary, and both serial
devices and ROS domain 196 are unoccupied. The launcher obtains the boot
identity automatically and enforces the existing startup, stationary,
TF and UART checks. It submits zero FollowPath goals. The live test
verifies the input graph, current costmap and an idle recorder. It checks
that any recorded commands remain zero.

```bash
bash tools/diagnostics/step75_5a_tf_audit/launch-live-from-laptop.sh controller-live
```

Look for `input: LIVE_MOTOR_OFF_STATIONARY`, `inputs_verified: true`
and `submitted_goals: 0` in `controller_live_readiness.json`, plus
the final audit, graph and serial lease evidence. Real scan timestamps
retain LD19 driver conversion provenance. A live idle pass is separate
from synthetic FollowPath, and does not qualify real trajectory tracking.
Keep `navigation_admitted=false` and `powered_motion_authorized=false`.
The v13 braking defect remains open.

## 2026-12-01 — Step 75.6e closure

**DECISION — close Step 75.6e as recorder-only.** Pi Jazzy synthetic
FollowPath execution passed. The separate motor-off live verification
passed with the cart stationary and zero submitted goals. These
results cover synthetic tracking, terminal commands, and stationary
live interfaces. Real path tracking, traction execution and physical
braking remain unqualified.

**FACT — operator terminal evidence.** The synthetic run at
`/home/elwis/.local/state/sie/deployments/step75_5b_controller-synthetic.700mh1/controller-synthetic-evidence.5QhhVF`
reported 18/18 strict checksum results OK, successful lifecycle
transitions, exit 0 on SIGINT and an EMPTY final graph. The goal case
had 70 forward commands, 60 steering commands and 0.077376 m goal
error. The terminal zero was observed in all four cases. The three
cancellation-to-zero times derived from the supplied timestamps were
68.2 ms for explicit cancellation, 17.0 ms after odometry-loss
cancellation and 45.1 ms after scan-loss cancellation. They measure
command receipt in the recorder and exclude physical stop time.

**FACT — operator terminal evidence.** The live run at
`/home/elwis/.local/state/sie/evidence/step75_6e_controller_live_q1l_nztx`
reported 30/30 strict checksum results OK. Of 43 scans, 35 had available
scan-time TF, seven timed out and one was unresolved. The successful
readiness check does not establish uninterrupted real scan-time TF.
One velocity command was recorded and was zero. All lifecycle
transitions passed. Deployment
`/home/elwis/.local/state/sie/deployments/step75_5b_controller-live.JA5Ryo`
reported launcher and LD19 exit 0, an EMPTY final graph, and both
serial owner lists empty. Integrity verification here uses the
operator-supplied output; the original Pi artifacts remain private.

Advance to the [Step 76 mock execution handoff](continuous_motion_step76.md).
