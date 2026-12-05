#include <Arduino.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <atomic>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>

/*
 * SIE mobile base supervised UART steering candidate v1c
 *
 * Hardware validated on:
 *   ESP32 DevKit / ESP-WROOM-32
 *   ZK-5AD dual H-bridge
 *   2 x JGB37-520, 6 V, 200 rpm, quadrature encoders
 *   Wheel diameter: 67 mm
 *   Track width: 290 mm
 *
 * Safety model: motors are off at boot; bounded motion requires a UART command
 * bound to the current boot session and a unique command ID. Independent
 * feedback and encoder guards stop motion on missing updates or excess travel.
 * The Pi operator retains the physical motor-power cutoff.
 *
 * GPIO26 is intentionally unused. The tested board did not pull GPIO26
 * reliably LOW, so ZK-5AD D1 was moved to GPIO33.
 *
 * Wi-Fi and the HTTP server are not started in this build.
 */

#include "remote_stop_observer.h"
#include "command_replay_guard.h"
#include "fault_snapshot.h"
#include "brake_timing.h"
#include "wheel_encoder_telemetry.h"
#include "continuous_wheel_control.h"

#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
#include "continuous_traction_trace.h"
using TractionTrace = ContinuousTractionTrace<384>;
TractionTrace tractionTrace;
#endif

#if defined(SIE_STEP76_4_POWERED) && SIE_STEP76_4_POWERED
constexpr char FIRMWARE_BUILD_ID[] = "v4_2_uart_shadow_v16_4_velocity_smooth";
constexpr bool CONTINUOUS_DRIVE_OUTPUT_ENABLED = true;
#else
constexpr char FIRMWARE_BUILD_ID[] = "v4_2_uart_shadow_v16_1_disarmed_relocation";
// This is a motor-off qualification build. No UART command changes this.
constexpr bool CONTINUOUS_DRIVE_OUTPUT_ENABLED = false;
#endif
std::atomic<bool> continuousOwnsMotors{false};
SemaphoreHandle_t continuousMutex = nullptr;
ContinuousWheelControl::Output continuousApplied;
RemoteStopObserver remoteStop;

constexpr char FIRMWARE_ID[] = "traction_control_v4_2_bounded_motion_api";
constexpr uint32_t STEER_FEEDBACK_TIMEOUT_MS = 700;
constexpr int MAX_STEER_BIAS_PWM = 20;
constexpr float STEERED_FORWARD_MAX_DISTANCE_M = 0.300f;
// Every RESUME starts a new short bounded segment. This is not an unbounded
// motor command; the command ID survives the segment's settled brake.
constexpr float SHADOW_SEGMENT_MAX_M = 0.400f;
// Bound the chassis-center arc and heading, while allowing an outer wheel to
// travel farther than the center during a turn. These are diagnostic limits.
constexpr float STEERED_CENTER_EXTRA_M = 0.020f;
constexpr float STEERED_WHEEL_EXTRA_M = 0.075f;
// On 2026-11-17 a requested 0.042m steered FOLLOW segment entered the
// STARTING ramp and began braking at 0.0466m, hitting the unchanged 0.062m
// hard center envelope while settling. Predictively brake *only* short
// steered-forward commands on the independent motor task before the
// STARTING ramp can consume their full distance budget.
constexpr float STEERED_SHORT_FORWARD_MAX_M = 0.100f;
constexpr float STEERED_SHORT_BRAKE_RESERVE_M = 0.030f;
constexpr float STEERED_SHADOW_LONG_BRAKE_RESERVE_M = 0.045f;
static_assert(
    STEERED_SHADOW_LONG_BRAKE_RESERVE_M >
        STEERED_CENTER_EXTRA_M,
    "long brake reserve must precede hard center limit");
constexpr float STEERED_SHORT_BRAKE_MIN_TRIGGER_M = 0.005f;
static_assert(STEERED_SHORT_BRAKE_RESERVE_M > STEERED_CENTER_EXTRA_M,
              "short forward braking reserve must precede hard limit");
constexpr float STEERED_MAX_HEADING_RAD = 0.350f;
constexpr float STEERED_COMPLETION_SHORTFALL_M = 0.020f;
constexpr uint32_t STEERED_LOOP_STALL_MS = 300;
// At full camera bias, request 0.18 m of left-right travel difference per
// metre of subsequent center travel (about 7 degrees per 0.20 m).
constexpr float STEERED_WHEEL_DELTA_PER_CENTER_M = 0.18f;

// ---------------------------------------------------------------------------
// ZK-5AD control pins
// ---------------------------------------------------------------------------

constexpr uint8_t ZK_D0 = 25;  // right wheel reverse
constexpr uint8_t ZK_D1 = 33;  // right wheel forward
constexpr uint8_t ZK_D2 = 27;  // left wheel reverse
constexpr uint8_t ZK_D3 = 14;  // left wheel forward

// ---------------------------------------------------------------------------
// Encoder pins
// ---------------------------------------------------------------------------

constexpr uint8_t RIGHT_A = 18;
constexpr uint8_t RIGHT_B = 19;
constexpr uint8_t LEFT_A = 21;
constexpr uint8_t LEFT_B = 22;

// ---------------------------------------------------------------------------
// Calibrated geometry and encoder scale
// ---------------------------------------------------------------------------

// Loaded effective diameters calibrated from a measured 0.500 m floor run.
// The unloaded physical tread diameter remains approximately 67 mm.
constexpr float RIGHT_WHEEL_DIAMETER_M = 0.0646f;
constexpr float LEFT_WHEEL_DIAMETER_M = 0.0652f;
constexpr float TRACK_WIDTH_M = 0.290f;
// Loaded square tests repeatedly under-rotated by about 5 degrees per 360.
// This effective turn track captures tire scrub and caster resistance.
constexpr float TURN_EFFECTIVE_TRACK_WIDTH_M = 0.2941f;
static_assert(STEERED_WHEEL_EXTRA_M >
              STEERED_CENTER_EXTRA_M +
                  TRACK_WIDTH_M * STEERED_MAX_HEADING_RAD * 0.5f,
              "outer wheel envelope must cover permitted center and yaw");
static_assert(STEERED_LOOP_STALL_MS < STEER_FEEDBACK_TIMEOUT_MS,
              "independent motor guard must act before feedback watchdog");

// One-channel RISING decoding, measured manually at the wheel output.
constexpr float RIGHT_COUNTS_PER_REV = 205.0f;
constexpr float LEFT_COUNTS_PER_REV = 206.0f;

constexpr float RIGHT_M_PER_COUNT =
    PI * RIGHT_WHEEL_DIAMETER_M / RIGHT_COUNTS_PER_REV;

constexpr float LEFT_M_PER_COUNT =
    PI * LEFT_WHEEL_DIAMETER_M / LEFT_COUNTS_PER_REV;

// ---------------------------------------------------------------------------
// First loaded motion profile
// ---------------------------------------------------------------------------

constexpr float FORWARD_TARGET_DISTANCE_M = 0.500f;
constexpr float REVERSE_TARGET_DISTANCE_M = 0.200f;
constexpr float TURN_TARGET_ANGLE_RAD = PI * 0.5f;
constexpr float TURN_SINGLE_TARGET_WHEEL_DISTANCE_M =
    TRACK_WIDTH_M * TURN_TARGET_ANGLE_RAD * 0.5f;
constexpr float TURN_SQUARE_TARGET_WHEEL_DISTANCE_M =
    TURN_EFFECTIVE_TRACK_WIDTH_M * TURN_TARGET_ANGLE_RAD * 0.5f;
constexpr float MAX_PROFILE_SPEED_M_S = 0.140f;
constexpr float TURN_MAX_PROFILE_SPEED_M_S = 0.090f;
constexpr float ACCEL_M_S2 = 0.200f;
constexpr float DECEL_M_S2 = 0.120f;

// Loaded tests fit a constant-deceleration model: d_stop = K * speed^2.
constexpr float BRAKE_DISTANCE_GAIN_S2_PER_M = 0.460f;
constexpr float MIN_STOP_MARGIN_M = 0.010f;
constexpr float MAX_STOP_MARGIN_M = 0.035f;
constexpr float TURN_MIN_STOP_MARGIN_M = 0.002f;
constexpr float TURN_MAX_STOP_MARGIN_M = 0.025f;

constexpr uint32_t CONTROL_PERIOD_MS = 100;
constexpr uint32_t FORWARD_TIMEOUT_MS = 12000;
constexpr uint32_t REVERSE_TIMEOUT_MS = 6000;
constexpr uint32_t TURN_TIMEOUT_MS = 7000;
constexpr float BOUNDED_FORWARD_MIN_DISTANCE_M = 0.020f;
constexpr float BOUNDED_FORWARD_MAX_DISTANCE_M = 0.100f;
constexpr float BOUNDED_TURN_MIN_ANGLE_DEG = 1.0f;
constexpr float BOUNDED_TURN_MAX_ANGLE_DEG = 10.0f;
constexpr uint32_t BOUNDED_FORWARD_TIMEOUT_MS = 5000;
constexpr uint32_t BOUNDED_TURN_TIMEOUT_MS = 4000;
constexpr uint32_t BOUNDED_ACTIVE_BRAKE_HOLD_MS = 400;
constexpr uint32_t BOUNDED_SETTLE_OBSERVE_MS = 100;
constexpr uint32_t BOUNDED_MICRO_TURN_CORRECTION_PULSE_MS = 100;
// The single-pulse synchronization challenge deliberately disables blind
// post-settle correction pulses.
constexpr uint8_t BOUNDED_MICRO_TURN_MAX_CORRECTION_PULSES = 0;
constexpr uint8_t BOUNDED_SETTLED_STABLE_SAMPLES = 2;
// Bounded turns are only 1..10 degrees. Their legacy 90-degree motion profile
// starts braking too late at this scale, so reserve encoder room explicitly.
constexpr int32_t BOUNDED_MICRO_TURN_BRAKE_RESERVE_COUNTS = 6;
constexpr uint8_t COMMAND_HISTORY_CAPACITY = 16;
constexpr uint32_t ACTIVE_BRAKE_TIME_MS = 100;
constexpr uint32_t COAST_TIME_MS = 500;
constexpr uint32_t SQUARE_SETTLE_TIME_MS = 1200;
constexpr uint32_t SQUARE_TOTAL_TIMEOUT_MS = 60000;
constexpr uint8_t SQUARE_SEGMENT_COUNT = 8;

// Abort if travel exceeds the selected target by this amount.
constexpr float HARD_DISTANCE_EXTRA_M = 0.150f;
constexpr float TURN_HARD_DISTANCE_EXTRA_M = 0.060f;

// ---------------------------------------------------------------------------
// Adaptive loaded start
// ---------------------------------------------------------------------------

// Measured loaded breakaway was 215-225. Ramp from below the threshold and
// stop raising an individual wheel as soon as continuous movement is proven.
constexpr int BREAKAWAY_START_PWM = 180;
constexpr int SHADOW_TURN_BREAKAWAY_START_PWM = 205;
constexpr int BREAKAWAY_MAX_PWM = 235;
constexpr int BREAKAWAY_PWM_STEP = 5;

constexpr uint32_t BREAKAWAY_STEP_MS = 20;
constexpr uint32_t BREAKAWAY_TIMEOUT_MS = 450;

// Three counts only selected gearbox lash. Fifteen counts proved translation.
constexpr int32_t BREAKAWAY_DETECT_COUNTS = 15;

// ---------------------------------------------------------------------------
// Loaded running model and PI correction
// ---------------------------------------------------------------------------

// At approximately 0.14 m/s on the finalized three-point chassis:
//   right PWM 170 -> 67 counts / 0.5 s
//   left  PWM 135 -> 69 counts / 0.5 s
constexpr int RIGHT_RUN_PWM_AT_MAX = 170;
constexpr int LEFT_RUN_PWM_AT_MAX = 135;

// In-place turns have higher scrub resistance than straight travel.
// Keep both wheels above this loaded sustain level only during turns.
constexpr int TURN_SUSTAIN_PWM = 180;
// The previous micro-turn controller used 165 for the leading side.
constexpr int TURN_LEADING_PWM = 165;

// Approximate rolling feed-forward at very low target speed.
constexpr int RIGHT_RUN_PWM_MIN = 115;
constexpr int LEFT_RUN_PWM_MIN = 95;

constexpr int MAX_DRIVE_PWM = 235;

// PI terms operate on wheel-speed error in m/s.
constexpr float KP_SPEED = 100.0f;
constexpr float KI_SPEED = 40.0f;
constexpr float INTEGRAL_LIMIT = 0.20f;

// If a wheel is above its target by this amount, remove drive and let it coast.
constexpr float OVERSPEED_COAST_MARGIN_M_S = 0.025f;

// Cross-wheel path synchronization.
constexpr float SYNC_GAIN = 1.5f;
constexpr float MAX_SYNC_CORRECTION_M_S = 0.025f;

// The traction floor can prevent the speed loop from reducing the leading
// wheel. Add PWM only to the lagging wheel so both sides retain enough torque.
constexpr float SYNC_PWM_GAIN_PER_M = 4000.0f;
constexpr int MAX_SYNC_PWM_BOOST = 60;

// Encoder/stall watchdog during the regulated phase.
constexpr float STALL_CHECK_MIN_TARGET_M_S = 0.060f;
constexpr uint8_t STALL_CYCLES_LIMIT = 3;

// Use the measured loaded-chassis parameters already used by bounded drive.
// The physical candidate selects them without changing any bounded endpoint.
constexpr ContinuousWheelControl::LoadedProfile LOADED_CONTINUOUS_PROFILE{
    {RIGHT_M_PER_COUNT, RIGHT_RUN_PWM_MIN, RIGHT_RUN_PWM_AT_MAX},
    {LEFT_M_PER_COUNT, LEFT_RUN_PWM_MIN, LEFT_RUN_PWM_AT_MAX},
    BREAKAWAY_START_PWM, SHADOW_TURN_BREAKAWAY_START_PWM, BREAKAWAY_MAX_PWM, BREAKAWAY_PWM_STEP,
    BREAKAWAY_STEP_MS, BREAKAWAY_TIMEOUT_MS, BREAKAWAY_DETECT_COUNTS,
    TURN_SUSTAIN_PWM, TURN_LEADING_PWM, MAX_PROFILE_SPEED_M_S, TURN_MAX_PROFILE_SPEED_M_S,
    KP_SPEED, KI_SPEED, INTEGRAL_LIMIT, OVERSPEED_COAST_MARGIN_M_S,
    SYNC_GAIN, MAX_SYNC_CORRECTION_M_S, SYNC_PWM_GAIN_PER_M, MAX_SYNC_PWM_BOOST,
    CONTROL_PERIOD_MS, CONTROL_PERIOD_MS * STALL_CYCLES_LIMIT,
};
auto continuousRuntimeProfile = [] {
  auto profile = LOADED_CONTINUOUS_PROFILE;
  // Loaded operation below 170 produced audible motor noise without adequate traction.
  profile.right.rolling_min_pwm = 170;
  profile.left.rolling_min_pwm = 170;
  profile.start_pwm = 210;
  profile.adaptive_load = false;
  profile.smooth_velocity = true;
  return profile;
}();
ContinuousWheelControl continuous(CONTINUOUS_DRIVE_OUTPUT_ENABLED ? &continuousRuntimeProfile : nullptr);

// ---------------------------------------------------------------------------
// Runtime state
// ---------------------------------------------------------------------------

volatile int32_t rightRawCount = 0;
volatile int32_t leftRawCount = 0;

// Both callbacks are dispatched serially by the ESP32 GPIO ISR service.
WheelEncoderTelemetry wheelEncoderTelemetry;

WebServer server(80);

enum class MotionState : uint8_t {
  READY,
  PAUSED,
  STARTING,
  DRIVING,
  BRAKING,
  CORRECTING,
  COASTING,
  SUCCESS,
  FAULT
};

enum class MotionDirection : uint8_t {
  FORWARD,
  REVERSE,
  TURN_LEFT,
  TURN_RIGHT
};

enum class SquareState : uint8_t {
  IDLE,
  RUNNING,
  SUCCESS,
  FAULT
};

enum class CommandState : uint8_t {
  ACCEPTED,
  PAUSED,
  STARTING,
  DRIVING,
  BRAKING,
  COASTING,
  SUCCESS,
  PARTIAL_PROGRESS,
  FAULT,
  STOPPED
};

enum class BoundedMotionKind : uint8_t {
  NONE,
  LINEAR,
  TURN
};

enum class BoundedMotionProfile : uint8_t {
  NONE,
  BOUNDED_FORWARD_V1,
  BOUNDED_MICRO_TURN_V1
};

enum class BoundedStopMode : uint8_t {
  NONE,
  ACTIVE_BRAKE,
  COAST
};

struct CommandRecord {
  bool used = false;
  uint32_t shadowTransitionSeq = 0;
  String shadowLastOperation;
  float shadowLastDistanceM = 0.0f;
  float shadowLastTurnAngleDeg = 0.0f;
  String shadowLastTurnDirection;
  uint32_t shadowTurnsStarted = 0;
  uint32_t shadowSegmentsStarted = 0;
  uint32_t steerUpdateSeq = 0;
  uint32_t steerUpdateCount = 0;
  int steerBiasPwm = 0;
  int shadowLastBiasPwm = 0;
  uint32_t steerBiasedDriveCycles = 0;
  uint32_t steerFirstBiasedDriveMs = 0;
  uint32_t steerBrakeStartMs = 0;
  uint32_t steerRightPwmSum = 0;
  uint32_t steerLeftPwmSum = 0;
  int32_t steerRightCountAtFirstBiasedDrive = 0;
  int32_t steerLeftCountAtFirstBiasedDrive = 0;
  int steerFirstAppliedBiasPwm = 0;
  int steerLastAppliedBiasPwm = 0;
  int steerRightPwmAtBrake = 0;
  int steerLeftPwmAtBrake = 0;
  String commandId;
  String endpoint;
  bool hasDistance = false;
  float distanceM = 0.0f;
  bool hasAngle = false;
  float angleDeg = 0.0f;
  BoundedMotionKind boundedKind = BoundedMotionKind::NONE;
  BoundedMotionProfile boundedMotionProfile = BoundedMotionProfile::NONE;
  int32_t turnBrakeReserveCounts = 0;
  bool rightIndividualBrakeStarted = false;
  bool leftIndividualBrakeStarted = false;
  int32_t rightCountAtIndividualBrake = 0;
  int32_t leftCountAtIndividualBrake = 0;
  int rightLastAppliedPwm = 0;
  int leftLastAppliedPwm = 0;
  int32_t syncErrorCounts = 0;
  float boundedActualProgressRatio = 0.0f;
  bool reobserveRequired = false;
  int32_t rightTargetCounts = 0;
  int32_t leftTargetCounts = 0;
  int32_t rightLimitCounts = 0;
  int32_t leftLimitCounts = 0;
  int32_t rightCompletionToleranceCounts = 0;
  int32_t leftCompletionToleranceCounts = 0;
  int32_t rightMinSuccessCounts = 0;
  int32_t leftMinSuccessCounts = 0;
  int32_t rightBrakeStartCounts = 0;
  int32_t leftBrakeStartCounts = 0;
  int32_t rightCountAtBrakeStart = 0;
  int32_t leftCountAtBrakeStart = 0;
  int32_t rightFinalCount = 0;
  int32_t leftFinalCount = 0;
  int32_t rightOvershootCounts = 0;
  int32_t leftOvershootCounts = 0;
  BoundedStopMode stopMode = BoundedStopMode::NONE;
  uint32_t boundedTimeoutMs = 0;
  bool boundedInitialPulseCompleted = false;
  uint8_t boundedCorrectionPulsesUsed = 0;
  uint8_t boundedMaxCorrectionPulses = 0;
  int32_t boundedCountsBeforeCorrectionRight = 0;
  int32_t boundedCountsBeforeCorrectionLeft = 0;
  float boundedTurnMinSuccessAngleRad = 0.0f;
  float boundedTurnFinalAngleRad = 0.0f;
  int32_t boundedTurnMinWheelProgressCounts = 0;
  CommandState state = CommandState::ACCEPTED;
  uint32_t startedAtMs = 0;
  uint32_t completedAtMs = 0;
};

MotionState motionState = MotionState::READY;
MotionDirection requestedDirection = MotionDirection::FORWARD;
MotionDirection activeDirection = MotionDirection::FORWARD;

float targetDistanceM = FORWARD_TARGET_DISTANCE_M;
uint32_t motionTimeoutMs = FORWARD_TIMEOUT_MS;
float targetTurnAngleRad = TURN_TARGET_ANGLE_RAD;

bool startRequested = false;
bool stopRequested = false;
bool squareRequested = false;
bool activeTurnUsesEffectiveTrack = false;

float requestedTargetDistanceM = FORWARD_TARGET_DISTANCE_M;
uint32_t requestedTimeoutMs = FORWARD_TIMEOUT_MS;
bool requestedTurnUsesEffectiveTrack = false;
float requestedTurnAngleRad = 0.0f;
int8_t activeCommandIndex = -1;
int8_t lastCommandIndex = -1;
CommandRecord commandHistory[COMMAND_HISTORY_CAPACITY];
CommandReplayGuard acceptedCommandIds;
bool activeSteeredForward = false;
bool shadowPausePending = false;
bool shadowTurnActive = false;
// A separate FreeRTOS guard can brake a tiny SHADOW_TURN even when UART STATUS
// serialization blocks the main loop. The normal FOLLOW path stays unchanged.
constexpr uint32_t SHADOW_TURN_GUARD_MAX_DRIVE_MS = 280;
std::atomic<bool> shadowTurnGuardActive{false};
std::atomic<bool> shadowTurnGuardBrakeRequested{false};
// True from acceptance of a brake request until electrical braking finishes.
std::atomic<bool> shadowTurnBrakeInFlight{false};
std::atomic<int32_t> shadowTurnGuardRightBrakeCounts{0};
std::atomic<int32_t> shadowTurnGuardLeftBrakeCounts{0};
std::atomic<uint32_t> shadowTurnGuardStartMs{0};
portMUX_TYPE shadowTurnDiagnosticMux = portMUX_INITIALIZER_UNLOCKED;
std::atomic<uint32_t> shadowTurnGuardGeneration{0};
std::atomic<uint32_t> shadowTurnBrakePublishedGeneration{0};
// Diagnostic snapshot for the accepted brake guard generation.
// Protected by shadowTurnDiagnosticMux; not part of motor control gating.
ShadowTurnBrakeTrace shadowTurnBrakeTrace{};
// Diagnostic evidence only. Written by the independent brake guard.
// 0=NONE, 1=NEAR_TARGET, 2=TIME_BUDGET_EXPIRED, 3=BOTH_CONDITIONS.
std::atomic<int> shadowTurnBrakeTrigger{0};
std::atomic<int32_t> shadowTurnRightCountAtBrakeRequest{0};
std::atomic<int32_t> shadowTurnLeftCountAtBrakeRequest{0};
std::atomic<uint32_t> shadowTurnBrakeRequestElapsedMs{0};
String shadowTurnResult = "NONE";
String shadowPauseReason;
uint32_t steerLastUpdateMs = 0;
float steeredDesiredWheelDeltaM = 0.0f;
SemaphoreHandle_t motorWriteMutex = nullptr;
std::atomic<bool> steeredSafetyActive{false};
std::atomic<bool> steeredSafetyLatched{false};
std::atomic<int> steeredSafetyReason{0};
std::atomic<uint32_t> steeredSafetyLastServiceMs{0};
std::atomic<int32_t> steeredSafetyRightLimit{0};
std::atomic<int32_t> steeredSafetyLeftLimit{0};
std::atomic<int32_t> steeredSafetyCenterLimitSum{0};
// Independent predictive brake does NOT latch a fault. The original wheel,
// center, heading and control-loop absolute guards remain unchanged.
std::atomic<bool> steeredShortGuardActive{false};
std::atomic<bool> steeredShortBrakeRequested{false};
std::atomic<int32_t> steeredShortBrakeCenterSum{0};
std::atomic<uint32_t> steeredShortBrakeStartMs{0};
std::atomic<int32_t> steeredShortBrakeTriggerSum{0};
std::atomic<uint32_t> steeredShortBrakeTriggerElapsedMs{0};
constexpr int STEERED_SAFETY_LOOP_STALL = 1;
constexpr int STEERED_SAFETY_WHEEL_LIMIT = 2;
constexpr int STEERED_SAFETY_CENTER_LIMIT = 3;
constexpr int STEERED_SAFETY_HEADING_LIMIT = 4;
uint8_t nextReusableCommandIndex = 0;

SquareState squareState = SquareState::IDLE;
bool squareSegmentActive = false;
uint8_t squareSegmentsCompleted = 0;
uint32_t squareStartTime = 0;
uint32_t squareElapsedMs = 0;
uint32_t squarePauseStartTime = 0;
float squarePoseXM = 0.0f;
float squarePoseYM = 0.0f;
float squarePoseHeadingRad = 0.0f;
String squareFaultReason;

String faultReason;
String bootSessionId;
bool uartRequestActive = false;
bool motionOwnedByUart = false;
String uartRequestId;
void sendUartReply(int status, const String &body);
bool boundedFaultLatched = false;
String boundedFaultReason;

// Immutable first-trigger evidence for the most recent bounded fault.
// Capture before completeActiveCommand() clears active motion fields.
struct BoundedFaultSnapshot {
  bool valid = false;
  uint32_t shadowTurnGeneration = 0;
  String bootSessionId;
  String commandId;
  String reason;
  String trigger;
  uint32_t triggeredAtMs = 0;
  int32_t rightCountAtFault = 0;
  int32_t leftCountAtFault = 0;
  int32_t rightTargetCounts = 0;
  int32_t leftTargetCounts = 0;
  int32_t rightLimitCounts = 0;
  int32_t leftLimitCounts = 0;
};

BoundedFaultSnapshot boundedFaultSnapshot;
// Set only after a successful ACK_FAULT.
// Consumed by the first captured fault of the next episode.
bool newFaultEpisodePending = false;

bool activeBoundedMotion = false;
BoundedMotionKind activeBoundedKind = BoundedMotionKind::NONE;
BoundedMotionProfile activeBoundedMotionProfile =
    BoundedMotionProfile::NONE;
int32_t activeBoundedTurnBrakeReserveCounts = 0;
bool activeBoundedRightIndividualBrakeStarted = false;
bool activeBoundedLeftIndividualBrakeStarted = false;
int32_t activeBoundedRightCountAtIndividualBrake = 0;
int32_t activeBoundedLeftCountAtIndividualBrake = 0;
int activeBoundedRightLastAppliedPwm = 0;
int activeBoundedLeftLastAppliedPwm = 0;
int32_t activeBoundedSyncErrorCounts = 0;
float activeBoundedRequestedTargetM = 0.0f;
uint32_t activeBoundedTimeoutMs = 0;
int32_t activeBoundedRightTargetCounts = 0;
int32_t activeBoundedLeftTargetCounts = 0;
int32_t activeBoundedRightLimitCounts = 0;
int32_t activeBoundedLeftLimitCounts = 0;
int32_t activeBoundedRightBrakeStartCounts = 0;
int32_t activeBoundedLeftBrakeStartCounts = 0;
int32_t activeBoundedRightCountAtBrakeStart = 0;
int32_t activeBoundedLeftCountAtBrakeStart = 0;
int32_t activeBoundedRightFinalCount = 0;
int32_t activeBoundedLeftFinalCount = 0;
bool activeBoundedBrakeStarted = false;
bool activeBoundedFaultPending = false;
BoundedStopMode activeBoundedStopMode = BoundedStopMode::NONE;
uint32_t activeBoundedBrakeStartTime = 0;
bool activeBoundedTargetReached = false;
bool activeBoundedInitialPulseCompleted = false;
uint8_t activeBoundedCorrectionPulsesUsed = 0;
uint8_t activeBoundedMaxCorrectionPulses = 0;
int32_t activeBoundedCountsBeforeCorrectionRight = 0;
int32_t activeBoundedCountsBeforeCorrectionLeft = 0;
bool activeBoundedCorrectionInProgress = false;
String activeBoundedBootSessionId;
float activeBoundedTurnMinSuccessAngleRad = 0.0f;
float activeBoundedTurnFinalAngleRad = 0.0f;
int32_t activeBoundedTurnMinWheelProgressCounts = 0;
uint32_t activeBoundedCorrectionPulseStartTime = 0;
int32_t activeBoundedStableRightCount = 0;
int32_t activeBoundedStableLeftCount = 0;
uint8_t activeBoundedStableSamples = 0;

uint32_t motionStartTime = 0;
uint32_t motionElapsedMs = 0;
uint32_t phaseStartTime = 0;
uint32_t previousControlTime = 0;
uint32_t coastStartTime = 0;

int32_t previousRightCount = 0;
int32_t previousLeftCount = 0;

int32_t rightCountAtStop = 0;
int32_t leftCountAtStop = 0;

bool rightBreakawayDetected = false;
bool leftBreakawayDetected = false;

int rightBreakawayPwm = 0;
int leftBreakawayPwm = 0;

float profileSpeedMps = 0.0f;
float rightIntegral = 0.0f;
float leftIntegral = 0.0f;

float rightSpeedMps = 0.0f;
float leftSpeedMps = 0.0f;

float rightDistanceM = 0.0f;
float leftDistanceM = 0.0f;
float averageDistanceM = 0.0f;
float headingRad = 0.0f;
float stopMarginAtStopM = 0.0f;

int rightPwm = 0;
int leftPwm = 0;

int rightPwmAtStop = 0;
int leftPwmAtStop = 0;

uint8_t rightStallCycles = 0;
uint8_t leftStallCycles = 0;

int32_t lastRightDelta = 0;
int32_t lastLeftDelta = 0;

// ---------------------------------------------------------------------------
// Encoder ISRs
// ---------------------------------------------------------------------------

void IRAM_ATTR onRightEncoderA()
{
  const bool phaseBHigh = digitalRead(RIGHT_B);
  rightRawCount += phaseBHigh ? 1 : -1;
  wheelEncoderTelemetry.recordRightEdge(phaseBHigh);
}

void IRAM_ATTR onLeftEncoderA()
{
  const bool phaseBHigh = digitalRead(LEFT_B);
  leftRawCount += phaseBHigh ? 1 : -1;
  wheelEncoderTelemetry.recordLeftEdge(phaseBHigh);
}

// ---------------------------------------------------------------------------
// Motor and encoder helpers
// ---------------------------------------------------------------------------

void lockMotorOutputs()
{
  if (motorWriteMutex != nullptr) {
    xSemaphoreTake(motorWriteMutex, portMAX_DELAY);
  }
}

void unlockMotorOutputs()
{
  if (motorWriteMutex != nullptr) {
    xSemaphoreGive(motorWriteMutex);
  }
}

void stopMotors()
{
  lockMotorOutputs();
  analogWrite(ZK_D0, 0);
  analogWrite(ZK_D1, 0);
  analogWrite(ZK_D2, 0);
  analogWrite(ZK_D3, 0);
  unlockMotorOutputs();

  rightPwm = 0;
  leftPwm = 0;
}

// Capture timing only for an independent SHADOW_TURN brake request.
// Returning from analogWrite is NOT independent proof of electrical braking.
// All existing brakeMotors() callers retain exactly the same pin commands.
void brakeMotorsWithTrace(ShadowTurnBrakeTrace *trace)
{
  // TA6586 brake mode: both inputs HIGH, both bridge outputs LOW.
  lockMotorOutputs();
  if (trace != nullptr) trace->mutexAcquiredUs = micros();
  analogWrite(ZK_D0, 255);
  analogWrite(ZK_D1, 255);
  analogWrite(ZK_D2, 255);
  analogWrite(ZK_D3, 255);
  if (trace != nullptr) {
    trace->outputCommandsIssuedUs = micros();
    // Encoder observations are successive 32-bit samples, not a joint latch.
    trace->rightCountAtOutputCommands = abs(rightRawCount);
    trace->leftCountAtOutputCommands = abs(leftRawCount);
  }
  unlockMotorOutputs();

  rightPwm = 0;
  leftPwm = 0;
}

void brakeMotors()
{
  brakeMotorsWithTrace(nullptr);
}

const char* continuousPinModeName(ContinuousWheelControl::PinMode mode)
{
  using Mode = ContinuousWheelControl::PinMode;
  switch (mode) {
    case Mode::COAST: return "COAST";
    case Mode::BRAKE: return "BRAKE";
    case Mode::DRIVE: return "DRIVE";
  }
  return "UNKNOWN";
}

void writeContinuousWheel(uint8_t reversePin, uint8_t forwardPin,
                          ContinuousWheelControl::WheelOutput output,
                          ContinuousWheelControl::WheelOutput &applied)
{
  using Mode = ContinuousWheelControl::PinMode;
  if (!CONTINUOUS_DRIVE_OUTPUT_ENABLED && output.mode == Mode::DRIVE) output = {};
  if (output.mode == applied.mode && output.pwm == applied.pwm) return;
  if (output.mode == Mode::BRAKE) {
    analogWrite(reversePin, 255);
    analogWrite(forwardPin, 255);
  } else if (output.mode == Mode::DRIVE && output.pwm < 0) {
    analogWrite(forwardPin, 0);
    analogWrite(reversePin, -output.pwm);
  } else {
    analogWrite(reversePin, 0);
    analogWrite(forwardPin, output.mode == Mode::DRIVE ? output.pwm : 0);
  }
  applied = output;
}

// Called with continuousMutex held. Neither task nor UART waits for I/O
// while holding it. GPIO writes share the legacy motor-output mutex.
void applyContinuousOutputs(bool sampleBoundary)
{
  if (!continuousOwnsMotors.load()) return;
  const auto &output = continuous.output();
  lockMotorOutputs();
  writeContinuousWheel(ZK_D0, ZK_D1, output.right, continuousApplied.right);
  writeContinuousWheel(ZK_D2, ZK_D3, output.left, continuousApplied.left);
  continuous.noteAppliedOutputs(continuousApplied, sampleBoundary);
  using PinMode = ContinuousWheelControl::PinMode;
  if (continuousApplied.right.mode == PinMode::DRIVE || continuousApplied.left.mode == PinMode::DRIVE) {
    continuous.noteDriveApplied();
  }
  unlockMotorOutputs();
}

bool continuousIndependentGuardsClear()
{
  return !steeredSafetyActive.load() && !steeredSafetyLatched.load() &&
         !shadowTurnGuardActive.load() && !shadowTurnGuardBrakeRequested.load() &&
         !shadowTurnBrakeInFlight.load() &&
         !steeredShortGuardActive.load() && !steeredShortBrakeRequested.load();
}

uint64_t continuousNowMs()
{
  return esp_timer_get_time() / 1000;
}

void continuousWheelTask(void*)
{
  const TickType_t period = pdMS_TO_TICKS(ContinuousWheelControl::PERIOD_MS);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, period);
    const TickType_t current = xTaskGetTickCount();
    if (current - wake >= period) wake = current;  // Skip overdue ticks.
    if (!continuousOwnsMotors.load()) continue;
    xSemaphoreTake(continuousMutex, portMAX_DELAY);
    WheelEncoderTotals totals{};
    const bool valid = wheelEncoderTelemetry.readTotals(esp_timer_get_time, totals);
#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
    const auto priorMode = continuous.mode();
#endif
    continuous.tick(continuousNowMs(), valid ? &totals : nullptr, continuousIndependentGuardsClear());
    applyContinuousOutputs(true);
#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
    if (priorMode == ContinuousWheelControl::Mode::ARMED || priorMode != continuous.mode()) {
      tractionTrace.captureTick(esp_timer_get_time(), continuous, continuousApplied);
    }
#endif
    xSemaphoreGive(continuousMutex);
  }
}

void setDrivePwm(int requestedRightPwm, int requestedLeftPwm)
{
  if (steeredSafetyLatched.load() || shadowTurnGuardBrakeRequested.load() ||
      steeredShortBrakeRequested.load()) {
    brakeMotors();
    return;
  }
  requestedRightPwm = constrain(requestedRightPwm, 0, 255);
  requestedLeftPwm = constrain(requestedLeftPwm, 0, 255);

  const bool rightForward =
      activeDirection == MotionDirection::FORWARD ||
      activeDirection == MotionDirection::TURN_LEFT;

  const bool leftForward =
      activeDirection == MotionDirection::FORWARD ||
      activeDirection == MotionDirection::TURN_RIGHT;

  lockMotorOutputs();
  if (shadowTurnGuardBrakeRequested.load() ||
      steeredShortBrakeRequested.load()) {
    // Neither independent predictive brake may be overridden after locking.
    analogWrite(ZK_D0, 255);
    analogWrite(ZK_D1, 255);
    analogWrite(ZK_D2, 255);
    analogWrite(ZK_D3, 255);
    unlockMotorOutputs();
    rightPwm = 0;
    leftPwm = 0;
    return;
  }
  if (steeredSafetyLatched.load()) {
    unlockMotorOutputs();
    brakeMotors();
    return;
  }

  if (rightForward) {
    analogWrite(ZK_D0, 0);
    analogWrite(ZK_D1, requestedRightPwm);
  } else {
    analogWrite(ZK_D1, 0);
    analogWrite(ZK_D0, requestedRightPwm);
  }

  if (leftForward) {
    analogWrite(ZK_D2, 0);
    analogWrite(ZK_D3, requestedLeftPwm);
  } else {
    analogWrite(ZK_D3, 0);
    analogWrite(ZK_D2, requestedLeftPwm);
  }

  unlockMotorOutputs();

  rightPwm = requestedRightPwm;
  leftPwm = requestedLeftPwm;
  if (steeredSafetyLatched.load() || shadowTurnGuardBrakeRequested.load() ||
      steeredShortBrakeRequested.load()) {
    brakeMotors();
  }
}

CommandRecord* activeCommand();

void applyMicroTurnOutputs(
    int requestedRightPwm,
    int requestedLeftPwm,
    bool rightBrake,
    bool leftBrake)
{
  // Only SHADOW_TURN needs coordination with its independent fast guard.
  const bool guardScope = shadowTurnGuardActive.load() ||
                          shadowTurnGuardBrakeRequested.load();
  if (guardScope) {
    lockMotorOutputs();
    if (shadowTurnGuardBrakeRequested.load()) {
      analogWrite(ZK_D0, 255);
      analogWrite(ZK_D1, 255);
      analogWrite(ZK_D2, 255);
      analogWrite(ZK_D3, 255);
      rightPwm = 0;
      leftPwm = 0;
      unlockMotorOutputs();
      return;
    }
  }
  const int rightOutput = rightBrake ? 0 : constrain(requestedRightPwm, 0, 255);
  const int leftOutput = leftBrake ? 0 : constrain(requestedLeftPwm, 0, 255);
  const bool rightForward =
      activeDirection == MotionDirection::FORWARD ||
      activeDirection == MotionDirection::TURN_LEFT;
  const bool leftForward =
      activeDirection == MotionDirection::FORWARD ||
      activeDirection == MotionDirection::TURN_RIGHT;

  if (rightBrake) {
    // Confirmed TA6586 active brake for this motor pair: both inputs HIGH.
    analogWrite(ZK_D0, 255);
    analogWrite(ZK_D1, 255);
  } else if (rightForward) {
    analogWrite(ZK_D0, 0);
    analogWrite(ZK_D1, rightOutput);
  } else {
    analogWrite(ZK_D1, 0);
    analogWrite(ZK_D0, rightOutput);
  }

  if (leftBrake) {
    // Same confirmed active-brake combination for the left motor pair.
    analogWrite(ZK_D2, 255);
    analogWrite(ZK_D3, 255);
  } else if (leftForward) {
    analogWrite(ZK_D2, 0);
    analogWrite(ZK_D3, leftOutput);
  } else {
    analogWrite(ZK_D3, 0);
    analogWrite(ZK_D2, leftOutput);
  }

  rightPwm = rightOutput;
  leftPwm = leftOutput;
  if (guardScope) unlockMotorOutputs();
  if (shadowTurnGuardBrakeRequested.load()) {
    // Close the race with the second-core brake task before telemetry update.
    brakeMotors();
    return;
  }
  if (!rightBrake && rightOutput > 0) {
    activeBoundedRightLastAppliedPwm = rightOutput;
  }
  if (!leftBrake && leftOutput > 0) {
    activeBoundedLeftLastAppliedPwm = leftOutput;
  }
  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    if (!rightBrake && rightOutput > 0) {
      command->rightLastAppliedPwm = rightOutput;
    }
    if (!leftBrake && leftOutput > 0) {
      command->leftLastAppliedPwm = leftOutput;
    }
  }
}

void resetEncoderCounts()
{
  noInterrupts();
  rightRawCount = 0;
  leftRawCount = 0;
  interrupts();
}

void readMotionCounts(int32_t &rightMotion, int32_t &leftMotion)
{
  noInterrupts();
  const int32_t rightRaw = rightRawCount;
  const int32_t leftRaw = leftRawCount;
  interrupts();

  // Powered tests established these signs for physical forward motion.
  const int32_t rightForward = -rightRaw;
  const int32_t leftForward = leftRaw;

  const int32_t rightSign =
      (activeDirection == MotionDirection::FORWARD ||
       activeDirection == MotionDirection::TURN_LEFT) ? 1 : -1;

  const int32_t leftSign =
      (activeDirection == MotionDirection::FORWARD ||
       activeDirection == MotionDirection::TURN_RIGHT) ? 1 : -1;

  rightMotion = rightForward * rightSign;
  leftMotion = leftForward * leftSign;
}

const char* steeredSafetyReasonName(int reason)
{
  switch (reason) {
    case STEERED_SAFETY_LOOP_STALL: return "CONTROL_LOOP_STALLED";
    case STEERED_SAFETY_WHEEL_LIMIT: return "STEERED_WHEEL_LIMIT";
    case STEERED_SAFETY_CENTER_LIMIT: return "STEERED_CENTER_LIMIT";
    case STEERED_SAFETY_HEADING_LIMIT: return "STEERED_HEADING_LIMIT";
    default: return "STEERED_SAFETY_UNKNOWN";
  }
}

void steeredSafetyTask(void*)
{
  for (;;) {
    if (continuousOwnsMotors.load()) {
      vTaskDelay(1);
      continue;
    }
    if (steeredSafetyActive.load() && !steeredSafetyLatched.load()) {
      // This task is separate from WebServer.handleClient(), which may wait
      // for a network response while directed drive is still active.
      const int32_t right = -rightRawCount;
      const int32_t left = leftRawCount;
      const uint32_t now = millis();
      int reason = 0;
      if (right >= steeredSafetyRightLimit.load() ||
          left >= steeredSafetyLeftLimit.load()) {
        reason = STEERED_SAFETY_WHEEL_LIMIT;
      } else if (right + left >= steeredSafetyCenterLimitSum.load()) {
        reason = STEERED_SAFETY_CENTER_LIMIT;
      } else if (fabsf(right * RIGHT_M_PER_COUNT -
                       left * LEFT_M_PER_COUNT) >=
                 TRACK_WIDTH_M * STEERED_MAX_HEADING_RAD) {
        reason = STEERED_SAFETY_HEADING_LIMIT;
      } else if (now - steeredSafetyLastServiceMs.load() >
                 STEERED_LOOP_STALL_MS) {
        reason = STEERED_SAFETY_LOOP_STALL;
      }
      if (reason != 0) {
        steeredSafetyReason.store(reason);
        bool expected = false;
        if (steeredSafetyLatched.compare_exchange_strong(expected, true)) {
          brakeMotors();
        }
      }
    }
    // For short STEERED FORWARD segments, brake on the independent task
    // during STARTING as well as DRIVING. No positive drive PWM may re-arm
    // after the atomic request (setDrivePwm checks it under the motor mutex).
    // Hard wheel/center/heading limits above remain fully operational.
    if (steeredShortGuardActive.load() && steeredSafetyActive.load() &&
        !steeredShortBrakeRequested.load() && !steeredSafetyLatched.load()) {
      const int32_t centerSum = max(0L, static_cast<long>(-rightRawCount)) +
          max(0L, static_cast<long>(leftRawCount));
      if (centerSum >= steeredShortBrakeCenterSum.load()) {
        bool expected = false;
        if (steeredShortBrakeRequested.compare_exchange_strong(expected, true)) {
          steeredShortBrakeTriggerSum.store(centerSum);
          steeredShortBrakeTriggerElapsedMs.store(
              millis() - steeredShortBrakeStartMs.load());
          brakeMotors();
        }
      }
    }
    // The separate SHADOW_TURN guard remains unchanged.
    // Capture the generation before sampling encoder observations.
    const uint32_t observedTurnGeneration =
        shadowTurnGuardGeneration.load();
    if (shadowTurnGuardActive.load() &&
        !shadowTurnGuardBrakeRequested.load()) {
      const int32_t r = abs(rightRawCount);
      const int32_t l = abs(leftRawCount);
      const bool nearTarget =
          r >= shadowTurnGuardRightBrakeCounts.load() ||
          l >= shadowTurnGuardLeftBrakeCounts.load();
      const bool budgetExpired =
          millis() - shadowTurnGuardStartMs.load() >=
          SHADOW_TURN_GUARD_MAX_DRIVE_MS;
      if (nearTarget || budgetExpired) {
        // Accept a brake request only for the observed guard generation.
        // Keep the actual electrical brake outside this critical section.
        bool brakeAccepted = false;
        portENTER_CRITICAL(&shadowTurnDiagnosticMux);
        if (shadowTurnGuardActive.load() &&
            shadowTurnGuardGeneration.load() == observedTurnGeneration &&
            !shadowTurnGuardBrakeRequested.load()) {
          shadowTurnBrakeInFlight.store(true);
          shadowTurnGuardBrakeRequested.store(true);
          brakeAccepted = true;
        }
        portEXIT_CRITICAL(&shadowTurnDiagnosticMux);

        if (brakeAccepted) {
          const uint32_t eventGeneration =
              observedTurnGeneration;
          const uint32_t eventElapsedMs =
              millis() - shadowTurnGuardStartMs.load();

          // Timestamp after request acceptance and before waiting on
          // motorWriteMutex. No serialization in the brake-critical path.
          ShadowTurnBrakeTrace trace{};
          trace.requestSampledUs = micros();
          // Motor braking takes priority over diagnostic publication.
          brakeMotorsWithTrace(&trace);

          // The old guard may finish after a new motion starts.
          // Never publish its observations into a newer generation.
          portENTER_CRITICAL(&shadowTurnDiagnosticMux);
          // Electrical braking has completed. Publication is diagnostic only.
          shadowTurnBrakeInFlight.store(false);
          if (shadowTurnGuardGeneration.load() == eventGeneration) {
            shadowTurnBrakeTrace = trace;
            shadowTurnBrakeTrigger.store(
                nearTarget && budgetExpired ? 3 :
                nearTarget ? 1 : 2);
            shadowTurnRightCountAtBrakeRequest.store(r);
            shadowTurnLeftCountAtBrakeRequest.store(l);
            shadowTurnBrakeRequestElapsedMs.store(eventElapsedMs);
            shadowTurnBrakePublishedGeneration.store(
                eventGeneration, std::memory_order_release);
          }
          portEXIT_CRITICAL(&shadowTurnDiagnosticMux);
        }
      }
    }
    vTaskDelay(1);
  }
}

int32_t rightPhysicalSign()
{
  return (activeDirection == MotionDirection::FORWARD ||
          activeDirection == MotionDirection::TURN_LEFT) ? 1 : -1;
}

int32_t leftPhysicalSign()
{
  return (activeDirection == MotionDirection::FORWARD ||
          activeDirection == MotionDirection::TURN_RIGHT) ? 1 : -1;
}

float activeTrackWidthM()
{
  const bool turning =
      activeDirection == MotionDirection::TURN_LEFT ||
      activeDirection == MotionDirection::TURN_RIGHT;

  return turning && activeTurnUsesEffectiveTrack
             ? TURN_EFFECTIVE_TRACK_WIDTH_M
             : TRACK_WIDTH_M;
}

void updateDistancesFromEncoders()
{
  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  rightDistanceM = rightCount * RIGHT_M_PER_COUNT;
  leftDistanceM = leftCount * LEFT_M_PER_COUNT;

  averageDistanceM =
      (rightDistanceM + leftDistanceM) * 0.5f;

  const float rightPhysicalDistance =
      rightDistanceM * rightPhysicalSign();

  const float leftPhysicalDistance =
      leftDistanceM * leftPhysicalSign();

  headingRad =
      (rightPhysicalDistance - leftPhysicalDistance) / activeTrackWidthM();
}

const char* stateName()
{
  switch (motionState) {
    case MotionState::READY:    return "READY";
    case MotionState::PAUSED:   return "PAUSED";
    case MotionState::STARTING: return "STARTING";
    case MotionState::DRIVING:  return "DRIVING";
    case MotionState::BRAKING:  return "BRAKING";
    case MotionState::CORRECTING: return "CORRECTING";
    case MotionState::COASTING: return "COASTING";
    case MotionState::SUCCESS:  return "SUCCESS";
    case MotionState::FAULT:    return "FAULT";
  }

  return "UNKNOWN";
}

const char* commandStateName(CommandState state)
{
  switch (state) {
    case CommandState::ACCEPTED: return "ACCEPTED";
    case CommandState::PAUSED:   return "PAUSED";
    case CommandState::STARTING: return "STARTING";
    case CommandState::DRIVING:  return "DRIVING";
    case CommandState::BRAKING:  return "BRAKING";
    case CommandState::COASTING: return "COASTING";
    case CommandState::SUCCESS:  return "SUCCESS";
    case CommandState::PARTIAL_PROGRESS: return "PARTIAL_PROGRESS";
    case CommandState::FAULT:    return "FAULT";
    case CommandState::STOPPED:  return "STOPPED";
  }
  return "FAULT";
}

const char* boundedStopModeName(BoundedStopMode mode)
{
  switch (mode) {
    case BoundedStopMode::NONE:         return "NONE";
    case BoundedStopMode::ACTIVE_BRAKE: return "ACTIVE_BRAKE";
    case BoundedStopMode::COAST:        return "COAST";
  }
  return "NONE";
}

const char* boundedMotionProfileName(BoundedMotionProfile profile)
{
  switch (profile) {
    case BoundedMotionProfile::NONE:                   return "NONE";
    case BoundedMotionProfile::BOUNDED_FORWARD_V1:     return "BOUNDED_FORWARD_V1";
    case BoundedMotionProfile::BOUNDED_MICRO_TURN_V1:  return "BOUNDED_MICRO_TURN_V1";
  }
  return "NONE";
}

CommandRecord* activeCommand()
{
  return activeCommandIndex < 0 ? nullptr : &commandHistory[activeCommandIndex];
}

CommandRecord* lastCommand()
{
  return lastCommandIndex < 0 ? nullptr : &commandHistory[lastCommandIndex];
}

void setActiveCommandState(CommandState state)
{
  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->state = state;
  }
}

void completeActiveCommand(CommandState state)
{
  if (activeBoundedMotion && state == CommandState::FAULT) {
    boundedFaultLatched = true;
    boundedFaultReason = faultReason;
  }

  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->state = state;
    command->completedAtMs = millis();
    lastCommandIndex = activeCommandIndex;
    activeCommandIndex = -1;
  }

  activeSteeredForward = false;
  shadowPausePending = false;
  shadowTurnActive = false;
  shadowTurnGuardActive.store(false);
  shadowTurnGuardBrakeRequested.store(false);
  steeredSafetyActive.store(false);
  steerLastUpdateMs = 0;
  activeBoundedMotion = false;
  activeBoundedKind = BoundedMotionKind::NONE;
  activeBoundedMotionProfile = BoundedMotionProfile::NONE;
  activeBoundedTurnBrakeReserveCounts = 0;
  activeBoundedRightIndividualBrakeStarted = false;
  activeBoundedLeftIndividualBrakeStarted = false;
  activeBoundedRightCountAtIndividualBrake = 0;
  activeBoundedLeftCountAtIndividualBrake = 0;
  activeBoundedRightLastAppliedPwm = 0;
  activeBoundedLeftLastAppliedPwm = 0;
  activeBoundedSyncErrorCounts = 0;
  activeBoundedRequestedTargetM = 0.0f;
  activeBoundedTimeoutMs = 0;
  activeBoundedRightTargetCounts = 0;
  activeBoundedLeftTargetCounts = 0;
  activeBoundedRightLimitCounts = 0;
  activeBoundedLeftLimitCounts = 0;
  activeBoundedRightBrakeStartCounts = 0;
  activeBoundedLeftBrakeStartCounts = 0;
  activeBoundedRightCountAtBrakeStart = 0;
  activeBoundedLeftCountAtBrakeStart = 0;
  activeBoundedRightFinalCount = 0;
  activeBoundedLeftFinalCount = 0;
  activeBoundedBrakeStarted = false;
  activeBoundedFaultPending = false;
  activeBoundedStopMode = BoundedStopMode::NONE;
  activeBoundedBrakeStartTime = 0;
  activeBoundedTargetReached = false;
  activeBoundedInitialPulseCompleted = false;
  activeBoundedCorrectionPulsesUsed = 0;
  activeBoundedMaxCorrectionPulses = 0;
  activeBoundedCountsBeforeCorrectionRight = 0;
  activeBoundedCountsBeforeCorrectionLeft = 0;
  activeBoundedCorrectionInProgress = false;
  activeBoundedBootSessionId = "";
  activeBoundedCorrectionPulseStartTime = 0;
  activeBoundedStableSamples = 0;
  activeBoundedTurnMinSuccessAngleRad = 0.0f;
  activeBoundedTurnFinalAngleRad = 0.0f;
  activeBoundedTurnMinWheelProgressCounts = 0;
}

bool shadowCommandActive()
{
  const CommandRecord* command = activeCommand();
  return command != nullptr && command->endpoint == "/shadow-forward";
}

void settleShadowPause()
{
  stopMotors();
  shadowTurnGuardActive.store(false);
  steeredSafetyActive.store(false);
  activeSteeredForward = false;
  activeBoundedMotion = false;
  shadowPausePending = false;
  steerLastUpdateMs = 0;
  rightSpeedMps = leftSpeedMps = profileSpeedMps = 0.0f;
  motionState = MotionState::PAUSED;
  setActiveCommandState(CommandState::PAUSED);
}

bool commandIdIsValid(const String &commandId)
{
  if (commandId.length() < 1 || commandId.length() > 64) {
    return false;
  }

  for (size_t index = 0; index < commandId.length(); ++index) {
    const char value = commandId[index];
    const bool allowed =
        (value >= 'A' && value <= 'Z') ||
        (value >= 'a' && value <= 'z') ||
        (value >= '0' && value <= '9') ||
        value == '.' || value == '_' || value == '-';
    if (!allowed) {
      return false;
    }
  }
  return true;
}

String generateBootSessionId()
{
  const uint32_t high = esp_random();
  const uint32_t low = esp_random();
  char value[17];
  snprintf(
      value,
      sizeof(value),
      "%08lX%08lX",
      static_cast<unsigned long>(high),
      static_cast<unsigned long>(low)
  );
  return String(value);
}

bool parseFiniteFloatStrict(const String &text, float &value)
{
  if (text.length() == 0) {
    return false;
  }

  for (size_t index = 0; index < text.length(); ++index) {
    if (isspace(static_cast<unsigned char>(text[index]))) {
      return false;
    }
  }

  char *end = nullptr;
  const float parsed = strtof(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !isfinite(parsed)) {
    return false;
  }

  value = parsed;
  return true;
}

int8_t findCommand(const String &commandId)
{
  for (uint8_t index = 0; index < COMMAND_HISTORY_CAPACITY; ++index) {
    if (commandHistory[index].used &&
        commandHistory[index].commandId == commandId) {
      return static_cast<int8_t>(index);
    }
  }
  return -1;
}

bool completedCommand(const CommandRecord &command)
{
  if (!command.used) return false;
  switch (command.state) {
    case CommandState::SUCCESS:
    case CommandState::PARTIAL_PROGRESS:
    case CommandState::FAULT:
    case CommandState::STOPPED:
      return true;
    default:
      return false;
  }
}

int8_t reserveCommandRecord()
{
  for (uint8_t index = 0; index < COMMAND_HISTORY_CAPACITY; ++index) {
    if (!commandHistory[index].used) {
      commandHistory[index] = CommandRecord();
      commandHistory[index].used = true;
      return static_cast<int8_t>(index);
    }
  }

  // Keep the active command and the last completed command visible to /status.
  // Older terminal details can be reused because the replay guard remembers
  // every accepted ID independently of this small status-history window.
  const int8_t index = selectReusableCommandSlot(
      COMMAND_HISTORY_CAPACITY,
      nextReusableCommandIndex,
      activeCommandIndex,
      lastCommandIndex,
      [](uint8_t candidate) {
        return completedCommand(commandHistory[candidate]);
      });
  if (index < 0) return -1;
  commandHistory[index] = CommandRecord();
  commandHistory[index].used = true;
  nextReusableCommandIndex = (index + 1) % COMMAND_HISTORY_CAPACITY;
  return index;
}

const char* directionName()
{
  switch (activeDirection) {
    case MotionDirection::FORWARD:    return "FORWARD";
    case MotionDirection::REVERSE:    return "REVERSE";
    case MotionDirection::TURN_LEFT:  return "TURN_LEFT";
    case MotionDirection::TURN_RIGHT: return "TURN_RIGHT";
  }

  return "UNKNOWN";
}

const char* squareStateName()
{
  switch (squareState) {
    case SquareState::IDLE:    return "IDLE";
    case SquareState::RUNNING: return "RUNNING";
    case SquareState::SUCCESS: return "SUCCESS";
    case SquareState::FAULT:   return "FAULT";
  }

  return "UNKNOWN";
}

bool squareIsActive()
{
  return squareState == SquareState::RUNNING;
}

const char* squareCurrentActionName()
{
  if (squareState == SquareState::SUCCESS) {
    return "DONE";
  }

  if (squareState == SquareState::FAULT) {
    return "STOPPED";
  }

  if (!squareIsActive()) {
    return "NONE";
  }

  if (!squareSegmentActive) {
    return "SETTLING";
  }

  return directionName();
}

float normalizeAngleRad(float angle)
{
  while (angle > PI) {
    angle -= 2.0f * PI;
  }

  while (angle < -PI) {
    angle += 2.0f * PI;
  }

  return angle;
}

bool isTurnCommand()
{
  return activeDirection == MotionDirection::TURN_LEFT ||
         activeDirection == MotionDirection::TURN_RIGHT;
}

float activeMaxProfileSpeedMps()
{
  return isTurnCommand()
             ? TURN_MAX_PROFILE_SPEED_M_S
             : MAX_PROFILE_SPEED_M_S;
}

int rightSustainPwm()
{
  return isTurnCommand()
             ? TURN_SUSTAIN_PWM
             : RIGHT_RUN_PWM_AT_MAX;
}

int leftSustainPwm()
{
  return isTurnCommand()
             ? TURN_SUSTAIN_PWM
             : LEFT_RUN_PWM_AT_MAX;
}

bool motionIsActive()
{
  return motionState == MotionState::STARTING ||
         motionState == MotionState::DRIVING ||
         motionState == MotionState::CORRECTING ||
         motionState == MotionState::BRAKING ||
         motionState == MotionState::COASTING;
}

float currentStopMarginM()
{
  const float averageSpeedMps =
      (fabsf(rightSpeedMps) + fabsf(leftSpeedMps)) * 0.5f;

  return constrain(
      BRAKE_DISTANCE_GAIN_S2_PER_M *
          averageSpeedMps * averageSpeedMps,
      isTurnCommand() ? TURN_MIN_STOP_MARGIN_M : MIN_STOP_MARGIN_M,
      isTurnCommand() ? TURN_MAX_STOP_MARGIN_M : MAX_STOP_MARGIN_M
  );
}

int32_t encoderCountsForTravelM(float travelM, float metersPerCount)
{
  return max(
      static_cast<int32_t>(1),
      static_cast<int32_t>(ceilf(travelM / metersPerCount))
  );
}

int32_t boundedBrakeStartCounts(
    int32_t targetCounts,
    float metersPerCount,
    float stopMarginM)
{
  const int32_t reserveCounts = encoderCountsForTravelM(
      stopMarginM,
      metersPerCount
  );
  return max(static_cast<int32_t>(1), targetCounts - reserveCounts);
}

int32_t boundedMicroTurnBrakeReserveCounts(
    float metersPerCount,
    float stopMarginM)
{
  const int32_t dynamicReserveCounts = encoderCountsForTravelM(
      stopMarginM,
      metersPerCount
  );
  return max(
      BOUNDED_MICRO_TURN_BRAKE_RESERVE_COUNTS,
      dynamicReserveCounts
  );
}

int32_t boundedMicroTurnBrakeStartCounts(
    int32_t targetCounts,
    float metersPerCount,
    float stopMarginM)
{
  const int32_t reserveCounts = boundedMicroTurnBrakeReserveCounts(
      metersPerCount,
      stopMarginM
  );
  return max(static_cast<int32_t>(1), targetCounts - reserveCounts);
}

int32_t boundedCompletionToleranceCounts(int32_t targetCounts)
{
  const int32_t proportionalCounts = static_cast<int32_t>(ceilf(
      static_cast<float>(targetCounts) * 0.20f
  ));
  return min(
      static_cast<int32_t>(6),
      max(static_cast<int32_t>(1), proportionalCounts)
  );
}

int32_t boundedMicroTurnCompletionToleranceCounts(int32_t targetCounts)
{
  const int32_t proportionalCounts = static_cast<int32_t>(ceilf(
      static_cast<float>(targetCounts) * 0.30f
  ));
  return min(
      static_cast<int32_t>(4),
      max(static_cast<int32_t>(1), proportionalCounts)
  );
}

int boundedBreakawayPwmCeiling()
{
  if (!activeBoundedMotion) {
    return BREAKAWAY_MAX_PWM;
  }

  // A lagging micro-turn wheel may need the measured loaded breakaway
  // range. The leading wheel must be individually braked before allowing it.
  if (activeBoundedMotionProfile ==
          BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
      (activeBoundedRightIndividualBrakeStarted !=
       activeBoundedLeftIndividualBrakeStarted)) {
    return BREAKAWAY_MAX_PWM;
  }

  const int32_t smallestBrakeStart = min(
      activeBoundedRightBrakeStartCounts,
      activeBoundedLeftBrakeStartCounts
  );
  const int startPwm = shadowTurnActive
      ? SHADOW_TURN_BREAKAWAY_START_PWM : BREAKAWAY_START_PWM;
  return constrain(
      startPwm +
          static_cast<int>(smallestBrakeStart) * BREAKAWAY_PWM_STEP,
      startPwm,
      BREAKAWAY_MAX_PWM
  );
}

int32_t boundedBreakawayThresholdCounts()
{
  if (!activeBoundedMotion) {
    return BREAKAWAY_DETECT_COUNTS;
  }

  const int32_t smallestTarget = min(
      activeBoundedRightTargetCounts,
      activeBoundedLeftTargetCounts
  );
  const int32_t smallestBrakeStart = min(
      activeBoundedRightBrakeStartCounts,
      activeBoundedLeftBrakeStartCounts
  );
  // A short bounded request must leave enough encoder room for predictive
  // braking. The steered-forward endpoint also caps this threshold at the
  // translation-proven 15 counts so it can enter DRIVING during the command.
  const int32_t boundedThreshold = max(
      static_cast<int32_t>(1),
      min(smallestTarget / 2, smallestBrakeStart / 2)
  );
  // Live steering must enter DRIVING after actual wheel motion, before the
  // launch ramp consumes half of a 0.20 m command. Keep the legacy bounded
  // thresholds for all other endpoints.
  return activeSteeredForward
      ? min(boundedThreshold, BREAKAWAY_DETECT_COUNTS)
      : boundedThreshold;
}

void configureBoundedCommand(
    CommandRecord &command,
    MotionDirection direction,
    float requestedTargetM,
    uint32_t timeoutMs)
{
  command.boundedKind = direction == MotionDirection::FORWARD
      ? BoundedMotionKind::LINEAR
      : BoundedMotionKind::TURN;
  command.rightTargetCounts =
      encoderCountsForTravelM(requestedTargetM, RIGHT_M_PER_COUNT);
  command.leftTargetCounts =
      encoderCountsForTravelM(requestedTargetM, LEFT_M_PER_COUNT);
  const bool steeredForward = direction == MotionDirection::FORWARD &&
      (command.endpoint == "/move-forward-steered" ||
       command.endpoint == "/shadow-forward");
  // During a curve the outer wheel legitimately travels farther than the
  // chassis center. Bound that wheel separately, while center and heading
  // retain their own absolute limits in the fast guard below.
  command.rightLimitCounts = steeredForward
      ? encoderCountsForTravelM(requestedTargetM + STEERED_WHEEL_EXTRA_M,
                               RIGHT_M_PER_COUNT)
      : command.rightTargetCounts + 1;
  command.leftLimitCounts = steeredForward
      ? encoderCountsForTravelM(requestedTargetM + STEERED_WHEEL_EXTRA_M,
                               LEFT_M_PER_COUNT)
      : command.leftTargetCounts + 1;
  const bool turn = direction == MotionDirection::TURN_LEFT ||
                    direction == MotionDirection::TURN_RIGHT;
  command.rightCompletionToleranceCounts = turn
      ? boundedMicroTurnCompletionToleranceCounts(command.rightTargetCounts)
      : boundedCompletionToleranceCounts(command.rightTargetCounts);
  command.leftCompletionToleranceCounts = turn
      ? boundedMicroTurnCompletionToleranceCounts(command.leftTargetCounts)
      : boundedCompletionToleranceCounts(command.leftTargetCounts);
  command.rightMinSuccessCounts = command.rightTargetCounts -
      command.rightCompletionToleranceCounts;
  command.leftMinSuccessCounts = command.leftTargetCounts -
      command.leftCompletionToleranceCounts;
  command.boundedMotionProfile = turn
      ? BoundedMotionProfile::BOUNDED_MICRO_TURN_V1
      : BoundedMotionProfile::BOUNDED_FORWARD_V1;
  command.turnBrakeReserveCounts = turn
      ? BOUNDED_MICRO_TURN_BRAKE_RESERVE_COUNTS
      : 0;
  command.rightIndividualBrakeStarted = false;
  command.leftIndividualBrakeStarted = false;
  command.rightCountAtIndividualBrake = 0;
  command.leftCountAtIndividualBrake = 0;
  command.rightLastAppliedPwm = 0;
  command.leftLastAppliedPwm = 0;
  command.syncErrorCounts = 0;
  command.boundedActualProgressRatio = 0.0f;
  command.reobserveRequired = false;
  const float initialStopMarginM = turn
      ? TURN_MIN_STOP_MARGIN_M
      : MIN_STOP_MARGIN_M;
  if (turn) {
    command.rightBrakeStartCounts = boundedMicroTurnBrakeStartCounts(
        command.rightTargetCounts,
        RIGHT_M_PER_COUNT,
        initialStopMarginM
    );
    command.leftBrakeStartCounts = boundedMicroTurnBrakeStartCounts(
        command.leftTargetCounts,
        LEFT_M_PER_COUNT,
        initialStopMarginM
    );
  } else {
    command.rightBrakeStartCounts = boundedBrakeStartCounts(
        command.rightTargetCounts,
        RIGHT_M_PER_COUNT,
        initialStopMarginM
    );
    command.leftBrakeStartCounts = boundedBrakeStartCounts(
        command.leftTargetCounts,
        LEFT_M_PER_COUNT,
        initialStopMarginM
    );
  }
  command.boundedTimeoutMs = timeoutMs;
  command.boundedInitialPulseCompleted = false;
  command.boundedCorrectionPulsesUsed = 0;
  command.boundedMaxCorrectionPulses =
      command.boundedMotionProfile == BoundedMotionProfile::BOUNDED_MICRO_TURN_V1
          ? BOUNDED_MICRO_TURN_MAX_CORRECTION_PULSES
          : 0;
  command.boundedCountsBeforeCorrectionRight = 0;
  command.boundedCountsBeforeCorrectionLeft = 0;

  activeBoundedMotion = true;
  activeBoundedKind = command.boundedKind;
  activeBoundedMotionProfile = command.boundedMotionProfile;
  activeBoundedTurnBrakeReserveCounts = command.turnBrakeReserveCounts;
  activeBoundedRightIndividualBrakeStarted = false;
  activeBoundedLeftIndividualBrakeStarted = false;
  activeBoundedRightCountAtIndividualBrake = 0;
  activeBoundedLeftCountAtIndividualBrake = 0;
  activeBoundedRightLastAppliedPwm = 0;
  activeBoundedLeftLastAppliedPwm = 0;
  activeBoundedSyncErrorCounts = 0;
  activeBoundedRequestedTargetM = requestedTargetM;
  activeBoundedTimeoutMs = timeoutMs;
  activeBoundedRightTargetCounts = command.rightTargetCounts;
  activeBoundedLeftTargetCounts = command.leftTargetCounts;
  activeBoundedRightLimitCounts = command.rightLimitCounts;
  activeBoundedLeftLimitCounts = command.leftLimitCounts;
  activeBoundedRightBrakeStartCounts = command.rightBrakeStartCounts;
  activeBoundedLeftBrakeStartCounts = command.leftBrakeStartCounts;
  activeBoundedRightCountAtBrakeStart = 0;
  activeBoundedLeftCountAtBrakeStart = 0;
  activeBoundedRightFinalCount = 0;
  activeBoundedLeftFinalCount = 0;
  activeBoundedBrakeStarted = false;
  activeBoundedFaultPending = false;
  activeBoundedStopMode = BoundedStopMode::NONE;
  activeBoundedBrakeStartTime = 0;
  activeBoundedTargetReached = false;
  activeBoundedInitialPulseCompleted = false;
  activeBoundedCorrectionPulsesUsed = 0;
  activeBoundedMaxCorrectionPulses = 0;
  activeBoundedCountsBeforeCorrectionRight = 0;
  activeBoundedCountsBeforeCorrectionLeft = 0;
  activeBoundedCorrectionInProgress = false;
  activeBoundedBootSessionId = bootSessionId;
  activeBoundedCorrectionPulseStartTime = 0;
  activeBoundedStableSamples = 0;

  activeBoundedMaxCorrectionPulses = command.boundedMaxCorrectionPulses;
  activeBoundedTurnMinSuccessAngleRad = turn
      ? fabsf(requestedTargetM / (TURN_EFFECTIVE_TRACK_WIDTH_M * 0.5f)) * 0.70f
      : 0.0f;
  activeBoundedTurnFinalAngleRad = 0.0f;
  activeBoundedTurnMinWheelProgressCounts = turn
      ? max(static_cast<int32_t>(1), static_cast<int32_t>(ceilf(
            static_cast<float>(min(
                command.rightTargetCounts,
                command.leftTargetCounts
            )) * 0.50f
        )))
      : 0;
  command.boundedTurnMinSuccessAngleRad = activeBoundedTurnMinSuccessAngleRad;
  command.boundedTurnMinWheelProgressCounts =
      activeBoundedTurnMinWheelProgressCounts;
  command.boundedInitialPulseCompleted = false;
  command.boundedCorrectionPulsesUsed = 0;
  command.boundedMaxCorrectionPulses = activeBoundedMaxCorrectionPulses;
  command.boundedCountsBeforeCorrectionRight = 0;
  command.boundedCountsBeforeCorrectionLeft = 0;
  command.boundedTurnFinalAngleRad = 0.0f;
  command.boundedActualProgressRatio = 0.0f;
  command.reobserveRequired = false;
}

// ---------------------------------------------------------------------------
// Motion-state transitions
// ---------------------------------------------------------------------------

void beginBoundedBraking(bool faultPending, const String &reason);

// Record the first observed fault trigger, not subsequent settling effects.
// This function only captures evidence; it never changes motor state.
void captureBoundedFault(
    const String &trigger,
    const String &reason,
    int32_t rightCount,
    int32_t leftCount)
{
  const CommandRecord* command = activeCommand();

  const FaultCaptureDecision decision = decideFaultCapture(
      command != nullptr,
      boundedFaultSnapshot.valid,
      boundedFaultSnapshot.valid &&
          boundedFaultSnapshot.bootSessionId == bootSessionId,
      boundedFaultSnapshot.valid && command != nullptr &&
          boundedFaultSnapshot.commandId == command->commandId,
      newFaultEpisodePending);

  if (decision != FaultCaptureDecision::CAPTURE_NEW_FAULT) return;

  boundedFaultSnapshot.valid = false;

  boundedFaultSnapshot.bootSessionId = bootSessionId;
  boundedFaultSnapshot.commandId = command->commandId;
  boundedFaultSnapshot.reason = reason;
  boundedFaultSnapshot.trigger = trigger;
  boundedFaultSnapshot.triggeredAtMs = millis();
  // Zero means the fault was not captured during SHADOW_TURN.
  boundedFaultSnapshot.shadowTurnGeneration =
      shadowTurnActive ? shadowTurnGuardGeneration.load() : 0;
  boundedFaultSnapshot.rightCountAtFault = rightCount;
  boundedFaultSnapshot.leftCountAtFault = leftCount;
  boundedFaultSnapshot.rightTargetCounts = activeBoundedRightTargetCounts;
  boundedFaultSnapshot.leftTargetCounts = activeBoundedLeftTargetCounts;
  boundedFaultSnapshot.rightLimitCounts = activeBoundedRightLimitCounts;
  boundedFaultSnapshot.leftLimitCounts = activeBoundedLeftLimitCounts;

  // Mark valid only after all evidence fields have been populated.
  boundedFaultSnapshot.valid = true;
  newFaultEpisodePending = false;
}


void abortMotion(const String &reason)
{
  if (activeBoundedMotion && motionIsActive()) {
    // Every bounded fault uses the verified electrical brake before it becomes
    // terminal. This path deliberately never re-enters directed drive output.
    if (!activeBoundedFaultPending) {
      beginBoundedBraking(true, reason);
    }
    return;
  }

  rightPwmAtStop = rightPwm;
  leftPwmAtStop = leftPwm;

  stopMotors();
  updateDistancesFromEncoders();
  readMotionCounts(rightCountAtStop, leftCountAtStop);

  motionElapsedMs = motionStartTime == 0 ? 0 : millis() - motionStartTime;

  rightSpeedMps = 0.0f;
  leftSpeedMps = 0.0f;
  profileSpeedMps = 0.0f;

  faultReason = reason;
  motionState = MotionState::FAULT;
  completeActiveCommand(CommandState::FAULT);

  Serial.print("MOTION_FAULT=");
  Serial.println(reason);
}

// Quiesce the previous SHADOW_TURN guard before starting new motion.
// A prior guard iteration cannot accept braking after deactivation,
// because its generation check uses this same critical section.
// Never wait for brakeMotors() while holding the diagnostic mux.
bool shadowTurnGuardReadyForNextMotion()
{
  portENTER_CRITICAL(&shadowTurnDiagnosticMux);
  shadowTurnGuardActive.store(false);
  const bool ready = !shadowTurnBrakeInFlight.load();
  portEXIT_CRITICAL(&shadowTurnDiagnosticMux);
  return ready;
}

void startMotion(
    MotionDirection direction,
    float requestedTarget,
    uint32_t requestedTimeout,
    bool useEffectiveTurnTrack,
    float requestedTurnAngleRad)
{
  stopMotors();
  activeDirection = direction;
  activeTurnUsesEffectiveTrack = useEffectiveTurnTrack;
  targetDistanceM = requestedTarget;
  motionTimeoutMs = requestedTimeout;
  targetTurnAngleRad = requestedTurnAngleRad;

  resetEncoderCounts();

  faultReason = "";
  stopRequested = false;

  rightBreakawayDetected = false;
  leftBreakawayDetected = false;

  rightBreakawayPwm = 0;
  leftBreakawayPwm = 0;

  profileSpeedMps = 0.0f;
  rightIntegral = 0.0f;
  leftIntegral = 0.0f;
  steeredDesiredWheelDeltaM = 0.0f;

  rightSpeedMps = 0.0f;
  leftSpeedMps = 0.0f;

  rightDistanceM = 0.0f;
  leftDistanceM = 0.0f;
  averageDistanceM = 0.0f;
  headingRad = 0.0f;
  stopMarginAtStopM = 0.0f;

  previousRightCount = 0;
  previousLeftCount = 0;

  rightCountAtStop = 0;
  leftCountAtStop = 0;

  rightPwmAtStop = 0;
  leftPwmAtStop = 0;

  rightStallCycles = 0;
  leftStallCycles = 0;

  lastRightDelta = 0;
  lastLeftDelta = 0;

  motionStartTime = millis();
  motionElapsedMs = 0;
  phaseStartTime = motionStartTime;
  previousControlTime = motionStartTime;

  motionState = MotionState::STARTING;
  CommandRecord* command = activeCommand();
  activeSteeredForward = command != nullptr &&
      direction == MotionDirection::FORWARD &&
      (command->endpoint == "/move-forward-steered" ||
       command->endpoint == "/shadow-forward");
  steerLastUpdateMs = motionStartTime;
  shadowTurnGuardBrakeRequested.store(false);

  // Prepare diagnostics before enabling the next turn guard.
  // Reset and advance the diagnostic generation atomically across cores.
  portENTER_CRITICAL(&shadowTurnDiagnosticMux);
  shadowTurnBrakePublishedGeneration.store(0);
  shadowTurnBrakeTrigger.store(0);
  shadowTurnRightCountAtBrakeRequest.store(0);
  shadowTurnLeftCountAtBrakeRequest.store(0);
  shadowTurnBrakeRequestElapsedMs.store(0);
  shadowTurnBrakeTrace = ShadowTurnBrakeTrace{};

  uint32_t nextTurnGeneration =
      shadowTurnGuardGeneration.load() + 1;
  if (nextTurnGeneration == 0) nextTurnGeneration = 1;
  shadowTurnGuardGeneration.store(nextTurnGeneration);
  portEXIT_CRITICAL(&shadowTurnDiagnosticMux);

  steeredShortGuardActive.store(false);
  steeredShortBrakeRequested.store(false);
  steeredShortBrakeCenterSum.store(0);
  steeredShortBrakeStartMs.store(0);
  steeredShortBrakeTriggerSum.store(0);
  steeredShortBrakeTriggerElapsedMs.store(0);
  if (shadowTurnActive) {
    shadowTurnGuardRightBrakeCounts.store(
        activeBoundedRightBrakeStartCounts);
    shadowTurnGuardLeftBrakeCounts.store(
        activeBoundedLeftBrakeStartCounts);
    shadowTurnGuardStartMs.store(motionStartTime);
    shadowTurnGuardActive.store(true);
  } else {
    shadowTurnGuardActive.store(false);
  }
  if (activeSteeredForward) {
    steeredSafetyRightLimit.store(activeBoundedRightLimitCounts);
    steeredSafetyLeftLimit.store(activeBoundedLeftLimitCounts);
    steeredSafetyCenterLimitSum.store(
        encoderCountsForTravelM(targetDistanceM + STEERED_CENTER_EXTRA_M,
                                RIGHT_M_PER_COUNT) +
        encoderCountsForTravelM(targetDistanceM + STEERED_CENTER_EXTRA_M,
                                LEFT_M_PER_COUNT));
    steeredSafetyLastServiceMs.store(motionStartTime);
    const bool shadowLongSegment =
        command != nullptr &&
        command->endpoint == "/shadow-forward" &&
        targetDistanceM <= SHADOW_SEGMENT_MAX_M;
    if (targetDistanceM <= STEERED_SHORT_FORWARD_MAX_M ||
        shadowLongSegment) {
      const float reserveM =
          targetDistanceM <= STEERED_SHORT_FORWARD_MAX_M
              ? STEERED_SHORT_BRAKE_RESERVE_M
              : STEERED_SHADOW_LONG_BRAKE_RESERVE_M;
      const float triggerM = fmaxf(
          STEERED_SHORT_BRAKE_MIN_TRIGGER_M,
          targetDistanceM - reserveM);
      steeredShortBrakeCenterSum.store(
          encoderCountsForTravelM(triggerM, RIGHT_M_PER_COUNT) +
          encoderCountsForTravelM(triggerM, LEFT_M_PER_COUNT));
      steeredShortBrakeStartMs.store(motionStartTime);
      steeredShortGuardActive.store(true);
    }
    steeredSafetyActive.store(true);
  }
  if (command != nullptr) {
    command->startedAtMs = motionStartTime;
    setActiveCommandState(CommandState::STARTING);
  }

  Serial.print("MOTION_STARTING direction=");
  Serial.println(directionName());
}

void transitionToDriving(uint32_t now)
{
  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  previousRightCount = rightCount;
  previousLeftCount = leftCount;

  previousControlTime = now;
  phaseStartTime = now;

  // The adaptive launch has already accelerated the drivetrain. Begin close
  // to the loaded cruise region instead of restarting the ramp from zero.
  profileSpeedMps = isTurnCommand() ? 0.065f : 0.100f;

  rightIntegral = 0.0f;
  leftIntegral = 0.0f;

  rightStallCycles = 0;
  leftStallCycles = 0;

  if (activeBoundedMotionProfile ==
          BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
      (activeBoundedRightIndividualBrakeStarted ||
       activeBoundedLeftIndividualBrakeStarted)) {
    applyMicroTurnOutputs(
        max(rightSustainPwm(), rightBreakawayPwm),
        max(leftSustainPwm(), leftBreakawayPwm),
        activeBoundedRightIndividualBrakeStarted,
        activeBoundedLeftIndividualBrakeStarted
    );
  } else {
    setDrivePwm(rightSustainPwm(), leftSustainPwm());
  }

  motionState = MotionState::DRIVING;
  setActiveCommandState(CommandState::DRIVING);

  Serial.println("MOTION_DRIVING");
}

void beginCoasting()
{
  rightPwmAtStop = rightPwm;
  leftPwmAtStop = leftPwm;
  stopMarginAtStopM = currentStopMarginM();

  brakeMotors();
  readMotionCounts(rightCountAtStop, leftCountAtStop);

  rightSpeedMps = 0.0f;
  leftSpeedMps = 0.0f;
  profileSpeedMps = 0.0f;

  coastStartTime = millis();
  motionState = MotionState::COASTING;
  setActiveCommandState(CommandState::COASTING);

  Serial.println("MOTION_BRAKING");
}

void beginBoundedTargetSettling()
{
  beginBoundedBraking(false, "");
}

void beginBoundedBraking(bool faultPending, const String &reason)
{
  if (!activeBoundedMotion) {
    return;
  }

  if (shadowTurnActive) shadowTurnGuardActive.store(false);
  if (activeSteeredForward) {
    steeredShortGuardActive.store(false);
    steeredSafetyActive.store(false);
  }

  if (!activeBoundedBrakeStarted) {
    rightPwmAtStop = rightPwm;
    leftPwmAtStop = leftPwm;
    stopMarginAtStopM = currentStopMarginM();

    // The independent SHADOW_TURN guard may already have asserted BRAKE.
    // Do not release BRAKE to COAST during the main-loop handoff.
    // brakeMotors() serializes motor writes and overrides directed PWM.
    brakeMotors();
    readMotionCounts(
        activeBoundedRightCountAtBrakeStart,
        activeBoundedLeftCountAtBrakeStart
    );
    rightCountAtStop = activeBoundedRightCountAtBrakeStart;
    leftCountAtStop = activeBoundedLeftCountAtBrakeStart;

    CommandRecord* command = activeCommand();
    if (command != nullptr) {
      if (activeSteeredForward) {
        command->steerRightPwmAtBrake = rightPwmAtStop;
        command->steerLeftPwmAtBrake = leftPwmAtStop;
      }
      command->rightBrakeStartCounts = activeBoundedRightBrakeStartCounts;
      command->leftBrakeStartCounts = activeBoundedLeftBrakeStartCounts;
      command->rightCountAtBrakeStart = activeBoundedRightCountAtBrakeStart;
      command->leftCountAtBrakeStart = activeBoundedLeftCountAtBrakeStart;
      command->stopMode = BoundedStopMode::ACTIVE_BRAKE;
    }

    activeBoundedBrakeStarted = true;
    activeBoundedStopMode = BoundedStopMode::ACTIVE_BRAKE;
    activeBoundedBrakeStartTime = millis();
    if (activeSteeredForward && command != nullptr) {
      command->steerBrakeStartMs = activeBoundedBrakeStartTime;
    }
    activeBoundedStableSamples = 0;
    motionState = MotionState::BRAKING;
    setActiveCommandState(CommandState::BRAKING);
    activeBoundedTargetReached = true;
    Serial.println("BOUNDED_PREDICTIVE_ACTIVE_BRAKE");
  }

  if (faultPending) {
    // A fault observed during settle re-engages the electrical brake and
    // restarts its hold interval before terminal completion.
    brakeMotors();
    activeBoundedBrakeStartTime = millis();
    activeBoundedFaultPending = true;
    faultReason = reason;
    boundedFaultLatched = true;
    boundedFaultReason = reason;
  }
}

bool enforceBoundedEncoderLimit()
{
  if (!activeBoundedMotion || !motionIsActive()) {
    return false;
  }

  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  const bool rightLimitReached =
      rightCount >= activeBoundedRightLimitCounts;
  const bool leftLimitReached =
      leftCount >= activeBoundedLeftLimitCounts;
  if (rightLimitReached || leftLimitReached) {
    // This absolute per-wheel limit is an emergency guard, not the normal
    // stopping boundary. It is checked even while settling.
    if (!activeBoundedFaultPending) {
      beginBoundedBraking(true, "BOUNDED_DISTANCE_LIMIT");
      captureBoundedFault(
          "ENCODER_LIMIT_REACHED",
          "BOUNDED_DISTANCE_LIMIT",
          rightCount,
          leftCount);
      return true;
    }
    return false;
  }

  if (activeSteeredForward) {
    const float rightTravel = rightCount * RIGHT_M_PER_COUNT;
    const float leftTravel = leftCount * LEFT_M_PER_COUNT;
    const float centerTravel = (rightTravel + leftTravel) * 0.5f;
    const float heading = (rightTravel - leftTravel) / TRACK_WIDTH_M;
    if (centerTravel >= targetDistanceM + STEERED_CENTER_EXTRA_M ||
        fabsf(heading) >= STEERED_MAX_HEADING_RAD) {
      beginBoundedBraking(true,
          fabsf(heading) >= STEERED_MAX_HEADING_RAD
              ? "STEERED_HEADING_LIMIT" : "STEERED_CENTER_LIMIT");
      return true;
    }
  }

  // Consume independent turn brake after hard encoder limits.
  // Do not let micro-turn handling mask this brake request.
  if (shadowTurnActive &&
      shadowTurnGuardBrakeRequested.load() &&
      !activeBoundedBrakeStarted) {
    beginBoundedTargetSettling();
    return true;
  }

  if (activeBoundedBrakeStarted) {
    if (activeBoundedCorrectionInProgress) {
      const bool targetReached =
          rightCount >= activeBoundedRightTargetCounts ||
          leftCount >= activeBoundedLeftTargetCounts;
      if (targetReached) {
        // A correction may never cross either absolute target. Stop both
        // wheels immediately and send the pulse through the full settle path.
        stopMotors();
        brakeMotors();
        activeBoundedCorrectionInProgress = false;
        activeBoundedBrakeStartTime = millis();
        motionState = MotionState::BRAKING;
        setActiveCommandState(CommandState::BRAKING);
        return true;
      }
    }
    return false;
  }

  // During STARTING the breakaway ramp and its timeout belong to
  // updateStarting(). Keep the absolute encoder limit above active, but do
  // not let the micro-turn's driving output bypass the startup state machine.
  if (motionState == MotionState::STARTING) {
    return false;
  }

  if (activeBoundedMotionProfile ==
      BoundedMotionProfile::BOUNDED_MICRO_TURN_V1) {
    const bool rightAtBrakeStart =
        rightCount >= activeBoundedRightBrakeStartCounts;
    const bool leftAtBrakeStart =
        leftCount >= activeBoundedLeftBrakeStartCounts;
    if (rightAtBrakeStart && !activeBoundedRightIndividualBrakeStarted) {
      activeBoundedRightIndividualBrakeStarted = true;
      activeBoundedRightCountAtIndividualBrake = rightCount;
    }
    if (leftAtBrakeStart && !activeBoundedLeftIndividualBrakeStarted) {
      activeBoundedLeftIndividualBrakeStarted = true;
      activeBoundedLeftCountAtIndividualBrake = leftCount;
    }

    CommandRecord* command = activeCommand();
    if (command != nullptr) {
      command->rightIndividualBrakeStarted =
          activeBoundedRightIndividualBrakeStarted;
      command->leftIndividualBrakeStarted =
          activeBoundedLeftIndividualBrakeStarted;
      command->rightCountAtIndividualBrake =
          activeBoundedRightCountAtIndividualBrake;
      command->leftCountAtIndividualBrake =
          activeBoundedLeftCountAtIndividualBrake;
    }

    if (activeBoundedRightIndividualBrakeStarted &&
        activeBoundedLeftIndividualBrakeStarted) {
      beginBoundedTargetSettling();
      return true;
    }

    // When neither wheel has reached its brake point, updateDriving owns
    // the periodic encoder-progress check. Do not bypass its stall detector.
    if (!activeBoundedRightIndividualBrakeStarted &&
        !activeBoundedLeftIndividualBrakeStarted) {
      return false;
    }

    const int32_t syncErrorCounts = abs(rightCount - leftCount);
    activeBoundedSyncErrorCounts = syncErrorCounts;
    if (command != nullptr) {
      command->syncErrorCounts = syncErrorCounts;
    }
    const bool rightBrake = activeBoundedRightIndividualBrakeStarted;
    const bool leftBrake = activeBoundedLeftIndividualBrakeStarted;
    int rightOutput = TURN_SUSTAIN_PWM;
    int leftOutput = TURN_SUSTAIN_PWM;
    if (syncErrorCounts >= 2) {
      if (rightCount > leftCount) {
        rightOutput = 165;
        leftOutput = 205;
      } else {
        rightOutput = 205;
        leftOutput = 165;
      }
    }
    if (rightBrake) {
      leftOutput = max(syncErrorCounts >= 2 ? 205 : TURN_SUSTAIN_PWM,
                       leftBreakawayPwm);
    } else if (leftBrake) {
      rightOutput = max(syncErrorCounts >= 2 ? 205 : TURN_SUSTAIN_PWM,
                        rightBreakawayPwm);
    }

    // Recheck each unbraked wheel immediately before its drive output.
    readMotionCounts(rightCount, leftCount);
    if (!rightBrake && rightCount >= activeBoundedRightLimitCounts) {
      beginBoundedBraking(true, "BOUNDED_DISTANCE_LIMIT");
      captureBoundedFault(
          "ENCODER_LIMIT_REACHED",
          "BOUNDED_DISTANCE_LIMIT",
          rightCount,
          leftCount);
      return true;
    }
    if (!leftBrake && leftCount >= activeBoundedLeftLimitCounts) {
      beginBoundedBraking(true, "BOUNDED_DISTANCE_LIMIT");
      captureBoundedFault(
          "ENCODER_LIMIT_REACHED",
          "BOUNDED_DISTANCE_LIMIT",
          rightCount,
          leftCount);
      return true;
    }
    applyMicroTurnOutputs(rightOutput, leftOutput, rightBrake, leftBrake);
    return true;
  }

  const float dynamicStopMarginM = currentStopMarginM();
  if (activeBoundedMotionProfile ==
      BoundedMotionProfile::BOUNDED_MICRO_TURN_V1) {
    activeBoundedRightBrakeStartCounts = min(
        activeBoundedRightBrakeStartCounts,
        boundedMicroTurnBrakeStartCounts(
            activeBoundedRightTargetCounts,
            RIGHT_M_PER_COUNT,
            dynamicStopMarginM
        )
    );
    activeBoundedLeftBrakeStartCounts = min(
        activeBoundedLeftBrakeStartCounts,
        boundedMicroTurnBrakeStartCounts(
            activeBoundedLeftTargetCounts,
            LEFT_M_PER_COUNT,
            dynamicStopMarginM
        )
    );
  } else {
    activeBoundedRightBrakeStartCounts = min(
        activeBoundedRightBrakeStartCounts,
        boundedBrakeStartCounts(
            activeBoundedRightTargetCounts,
            RIGHT_M_PER_COUNT,
            dynamicStopMarginM
        )
    );
    activeBoundedLeftBrakeStartCounts = min(
        activeBoundedLeftBrakeStartCounts,
        boundedBrakeStartCounts(
            activeBoundedLeftTargetCounts,
            LEFT_M_PER_COUNT,
            dynamicStopMarginM
        )
    );
  }
  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->rightBrakeStartCounts = activeBoundedRightBrakeStartCounts;
    command->leftBrakeStartCounts = activeBoundedLeftBrakeStartCounts;
  }

  const float steeredCenterTravel =
      (rightCount * RIGHT_M_PER_COUNT + leftCount * LEFT_M_PER_COUNT) * 0.5f;
  const bool predictiveBrake = activeSteeredForward
      ? steeredCenterTravel >= targetDistanceM - dynamicStopMarginM
      : rightCount >= activeBoundedRightBrakeStartCounts ||
        leftCount >= activeBoundedLeftBrakeStartCounts;
  const bool targetReached = activeSteeredForward
      ? steeredCenterTravel >= targetDistanceM
      : rightCount >= activeBoundedRightTargetCounts &&
        leftCount >= activeBoundedLeftTargetCounts;
  if (predictiveBrake || targetReached) {
    beginBoundedTargetSettling();
    return true;
  }

  return false;
}

bool boundedCorrectionPreconditionsClear(
    int32_t rightCount,
    int32_t leftCount)
{
  return activeBoundedMotion &&
         activeBoundedMotionProfile ==
             BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
         activeCommand() != nullptr &&
         activeBoundedBootSessionId == bootSessionId &&
         activeBoundedCorrectionPulsesUsed <
             activeBoundedMaxCorrectionPulses &&
         rightPwm == 0 && leftPwm == 0 &&
         WiFi.status() == WL_CONNECTED &&
         !stopRequested && !boundedFaultLatched && faultReason.length() == 0 &&
         rightCount < activeBoundedRightTargetCounts &&
         leftCount < activeBoundedLeftTargetCounts;
}

bool startBoundedCorrectionPulse(
    int32_t rightCount,
    int32_t leftCount)
{
  if (!boundedCorrectionPreconditionsClear(rightCount, leftCount)) {
    return false;
  }

  activeBoundedInitialPulseCompleted = true;
  activeBoundedCorrectionPulsesUsed++;
  activeBoundedCountsBeforeCorrectionRight = rightCount;
  activeBoundedCountsBeforeCorrectionLeft = leftCount;
  activeBoundedCorrectionInProgress = true;
  activeBoundedCorrectionPulseStartTime = millis();
  activeBoundedStableSamples = 0;

  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->boundedInitialPulseCompleted = true;
    command->boundedCorrectionPulsesUsed = activeBoundedCorrectionPulsesUsed;
    command->boundedCountsBeforeCorrectionRight = rightCount;
    command->boundedCountsBeforeCorrectionLeft = leftCount;
  }

  // Recheck absolute targets immediately before the only correction PWM.
  readMotionCounts(rightCount, leftCount);
  if (!boundedCorrectionPreconditionsClear(rightCount, leftCount)) {
    activeBoundedCorrectionInProgress = false;
    return false;
  }
  setDrivePwm(TURN_SUSTAIN_PWM, TURN_SUSTAIN_PWM);
  motionState = MotionState::CORRECTING;
  setActiveCommandState(CommandState::DRIVING);
  Serial.println("BOUNDED_MICRO_TURN_CORRECTION_START");
  return true;
}

void updateBoundedCorrection(uint32_t now)
{
  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  if (rightCount < activeBoundedCountsBeforeCorrectionRight ||
      leftCount < activeBoundedCountsBeforeCorrectionLeft) {
    abortMotion("WRONG_DIRECTION");
    return;
  }

  if (now - activeBoundedCorrectionPulseStartTime >=
      BOUNDED_MICRO_TURN_CORRECTION_PULSE_MS) {
    stopMotors();
    brakeMotors();
    activeBoundedCorrectionInProgress = false;
    activeBoundedBrakeStartTime = now;
    activeBoundedStableSamples = 0;
    motionState = MotionState::BRAKING;
    setActiveCommandState(CommandState::BRAKING);
    Serial.println("BOUNDED_MICRO_TURN_CORRECTION_BRAKE");
  }
}

void finishMotion()
{
  stopMotors();
  updateDistancesFromEncoders();

  motionElapsedMs = motionStartTime == 0 ? 0 : millis() - motionStartTime;

  rightSpeedMps = 0.0f;
  leftSpeedMps = 0.0f;
  profileSpeedMps = 0.0f;

  motionState = MotionState::SUCCESS;
  completeActiveCommand(CommandState::SUCCESS);

  Serial.println("MOTION_SUCCESS");
  Serial.print("average_distance_m=");
  Serial.println(averageDistanceM, 4);
  Serial.print("heading_rad=");
  Serial.println(headingRad, 4);
}

void updateBoundedBraking(uint32_t now)
{
  // Keep the verified electrical brake asserted during the first settle hold.
  // There is deliberately no drive-PWM recovery path from BRAKING.
  if (now - activeBoundedBrakeStartTime < BOUNDED_ACTIVE_BRAKE_HOLD_MS) {
    brakeMotors();
    updateDistancesFromEncoders();
    return;
  }

  // Observe the settled encoder counts after releasing the electrical brake.
  // This records remaining mechanical coast; it does not claim that coast is
  // eliminated before a raised-wheel retest.
  stopMotors();
  updateDistancesFromEncoders();
  if (now - activeBoundedBrakeStartTime <
      BOUNDED_ACTIVE_BRAKE_HOLD_MS + BOUNDED_SETTLE_OBSERVE_MS) {
    return;
  }

  readMotionCounts(
      activeBoundedRightFinalCount,
      activeBoundedLeftFinalCount
  );
  if (activeBoundedStableSamples == 0) {
    activeBoundedStableRightCount = activeBoundedRightFinalCount;
    activeBoundedStableLeftCount = activeBoundedLeftFinalCount;
    activeBoundedStableSamples = 1;
  } else if (activeBoundedRightFinalCount == activeBoundedStableRightCount &&
             activeBoundedLeftFinalCount == activeBoundedStableLeftCount) {
    activeBoundedStableSamples++;
  } else {
    activeBoundedStableRightCount = activeBoundedRightFinalCount;
    activeBoundedStableLeftCount = activeBoundedLeftFinalCount;
    activeBoundedStableSamples = 1;
  }
  if (activeBoundedStableSamples < BOUNDED_SETTLED_STABLE_SAMPLES) {
    return;
  }

  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->rightFinalCount = activeBoundedRightFinalCount;
    command->leftFinalCount = activeBoundedLeftFinalCount;
    command->rightOvershootCounts =
        activeBoundedRightFinalCount - activeBoundedRightTargetCounts;
    command->leftOvershootCounts =
        activeBoundedLeftFinalCount - activeBoundedLeftTargetCounts;
    command->stopMode = activeBoundedStopMode;
  }

  const float steeredCenterFinalM =
      (activeBoundedRightFinalCount * RIGHT_M_PER_COUNT +
       activeBoundedLeftFinalCount * LEFT_M_PER_COUNT) * 0.5f;
  const bool steeredEnvelopeExceeded =
      steeredCenterFinalM >= targetDistanceM + STEERED_CENTER_EXTRA_M ||
      fabsf(headingRad) >= STEERED_MAX_HEADING_RAD ||
      activeBoundedRightFinalCount >= activeBoundedRightLimitCounts ||
      activeBoundedLeftFinalCount >= activeBoundedLeftLimitCounts;
  const bool positiveOvershoot = activeSteeredForward
      ? steeredEnvelopeExceeded
      : activeBoundedRightFinalCount > activeBoundedRightTargetCounts ||
        activeBoundedLeftFinalCount > activeBoundedLeftTargetCounts;
  const float steeredMinSuccessM = targetDistanceM -
      fminf(STEERED_COMPLETION_SHORTFALL_M, targetDistanceM * 0.20f);
  const bool completionWithinWindow = activeSteeredForward
      ? steeredCenterFinalM >= steeredMinSuccessM &&
        !steeredEnvelopeExceeded
      : command != nullptr &&
        activeBoundedRightFinalCount >= command->rightMinSuccessCounts &&
        activeBoundedRightFinalCount <= activeBoundedRightTargetCounts &&
        activeBoundedLeftFinalCount >= command->leftMinSuccessCounts &&
        activeBoundedLeftFinalCount <= activeBoundedLeftTargetCounts;
  activeBoundedTurnFinalAngleRad = headingRad;
  if (command != nullptr) {
    command->boundedTurnFinalAngleRad = headingRad;
  }
  const float targetHeadingRad = activeDirection == MotionDirection::TURN_LEFT
      ? targetTurnAngleRad
      : -targetTurnAngleRad;
  const bool microTurnDirectionValid =
      headingRad * targetHeadingRad >= 0.0f;
  const bool microTurnWheelProgressValid =
      activeBoundedRightFinalCount >= activeBoundedTurnMinWheelProgressCounts &&
      activeBoundedLeftFinalCount >= activeBoundedTurnMinWheelProgressCounts;
  const bool microTurnHeadingValid =
      fabsf(headingRad) >= activeBoundedTurnMinSuccessAngleRad &&
      fabsf(headingRad) <= fabsf(targetHeadingRad);
  const bool microTurnCompletionWithinWindow =
      microTurnDirectionValid &&
      microTurnWheelProgressValid &&
      microTurnHeadingValid;
  const bool completionAccepted =
      activeBoundedMotionProfile == BoundedMotionProfile::BOUNDED_MICRO_TURN_V1
          ? microTurnCompletionWithinWindow
          : completionWithinWindow;
  const float rightProgressRatio = activeBoundedRightTargetCounts > 0
      ? static_cast<float>(activeBoundedRightFinalCount) /
            static_cast<float>(activeBoundedRightTargetCounts)
      : 0.0f;
  const float leftProgressRatio = activeBoundedLeftTargetCounts > 0
      ? static_cast<float>(activeBoundedLeftFinalCount) /
            static_cast<float>(activeBoundedLeftTargetCounts)
      : 0.0f;
  const float actualProgressRatio = constrain(
      activeSteeredForward
          ? steeredCenterFinalM / fmaxf(targetDistanceM, 0.001f)
          : min(rightProgressRatio, leftProgressRatio),
      0.0f, 1.0f);
  if (command != nullptr) {
    command->boundedActualProgressRatio = actualProgressRatio;
    // The initial pulse is complete only after active braking and settled
    // encoder samples have been observed, before terminal evaluation.
    command->boundedInitialPulseCompleted = true;
  }
  activeBoundedInitialPulseCompleted = true;
  if (positiveOvershoot && !activeBoundedFaultPending) {
    // Requested distance/angle is an upper physical bound. Any settled count
    // above target is still a bounded-distance violation.
    activeBoundedFaultPending = true;
    faultReason = activeSteeredForward
        ? "STEERED_ENVELOPE_LIMIT" : "BOUNDED_DISTANCE_LIMIT";
    boundedFaultLatched = true;
    boundedFaultReason = faultReason;
    captureBoundedFault(
        activeSteeredForward
            ? "SETTLED_STEERED_ENVELOPE_EXCEEDED"
            : "SETTLED_TARGET_OVERSHOOT",
        faultReason,
        activeBoundedRightFinalCount,
        activeBoundedLeftFinalCount);
  } else if (!completionAccepted && !activeBoundedFaultPending) {
    if (activeBoundedMotionProfile == BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
        activeBoundedMaxCorrectionPulses > 0 &&
        microTurnDirectionValid && startBoundedCorrectionPulse(
            activeBoundedRightFinalCount,
            activeBoundedLeftFinalCount)) {
      return;
    }
    const bool partialMicroTurn =
        activeBoundedMotionProfile == BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
        microTurnDirectionValid && !positiveOvershoot &&
        ((activeBoundedRightIndividualBrakeStarted &&
          activeBoundedLeftIndividualBrakeStarted) ||
         (shadowCommandActive() && shadowTurnActive &&
          shadowTurnGuardBrakeRequested.load() &&
          activeBoundedRightFinalCount > 0 &&
          activeBoundedLeftFinalCount > 0));
    if (partialMicroTurn) {
      if (command != nullptr) {
        command->reobserveRequired = true;
      }
      if (shadowCommandActive() && shadowTurnActive) {
        shadowTurnResult = "PARTIAL_PROGRESS";
        shadowTurnActive = false;
        shadowPauseReason = "TURN_PARTIAL_REOBSERVE";
        settleShadowPause();
        Serial.println("SHADOW_TURN_PARTIAL_PAUSED");
        return;
      }
      motionState = MotionState::READY;
      completeActiveCommand(CommandState::PARTIAL_PROGRESS);
      Serial.println("BOUNDED_BRAKE_PARTIAL_PROGRESS");
      return;
    }
    if (activeSteeredForward && steeredCenterFinalM > 0.0f &&
        !steeredEnvelopeExceeded) {
      if (command != nullptr) {
        command->reobserveRequired = true;
      }
      if (shadowCommandActive()) {
        shadowPauseReason = "SEGMENT_PARTIAL";
        settleShadowPause();
        Serial.println("SHADOW_SEGMENT_PARTIAL_PAUSED");
        return;
      }
      motionState = MotionState::READY;
      completeActiveCommand(CommandState::PARTIAL_PROGRESS);
      Serial.println("STEERED_FORWARD_PARTIAL_PROGRESS");
      return;
    }
    // Predictive braking and the bounded correction budget may still leave an
    // under-travel. Anything below its per-wheel lower window is terminal.
    activeBoundedFaultPending = true;
    faultReason = !microTurnDirectionValid
        ? "WRONG_DIRECTION"
        : "BOUNDED_TARGET_NOT_REACHED";
    boundedFaultLatched = true;
    boundedFaultReason = faultReason;
  }

  if (command != nullptr) {
    command->boundedCorrectionPulsesUsed = activeBoundedCorrectionPulsesUsed;
  }

  motionElapsedMs = motionStartTime == 0 ? 0 : now - motionStartTime;
  rightSpeedMps = 0.0f;
  leftSpeedMps = 0.0f;
  profileSpeedMps = 0.0f;

  if (activeBoundedFaultPending) {
    motionState = MotionState::FAULT;
    completeActiveCommand(CommandState::FAULT);
    Serial.println("BOUNDED_BRAKE_FAULT_SETTLED");
    return;
  }

  // Bounded completion returns the current controller to a new-command-safe
  // READY state. The command record itself remains terminal SUCCESS.
  if (shadowCommandActive()) {
    if (shadowTurnActive) {
      shadowTurnResult = "SUCCESS";
      shadowTurnActive = false;
      shadowPauseReason = "TURN_COMPLETE";
      settleShadowPause();
      Serial.println("SHADOW_TURN_COMPLETE_PAUSED");
      return;
    }
    shadowPauseReason = "SEGMENT_COMPLETE";
    settleShadowPause();
    Serial.println("SHADOW_SEGMENT_COMPLETE_PAUSED");
    return;
  }
  motionState = MotionState::READY;
  completeActiveCommand(CommandState::SUCCESS);
  Serial.println("BOUNDED_BRAKE_SUCCESS_SETTLED");
}

// ---------------------------------------------------------------------------
// State updates
// ---------------------------------------------------------------------------

void updateStarting(uint32_t now)
{
  const uint32_t elapsed = now - phaseStartTime;

  if (elapsed >= BREAKAWAY_TIMEOUT_MS && !activeSteeredForward) {
    abortMotion("BREAKAWAY_NOT_FOUND");
    return;
  }

  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  if (rightCount < -1 || leftCount < -1) {
    abortMotion("WRONG_DIRECTION");
    return;
  }

  updateDistancesFromEncoders();

  const int32_t breakawayThreshold = boundedBreakawayThresholdCounts();
  if (!rightBreakawayDetected && rightCount >= breakawayThreshold) {
    rightBreakawayDetected = true;
    rightBreakawayPwm = rightPwm;

    Serial.print("RIGHT_BREAKAWAY_PWM=");
    Serial.println(rightBreakawayPwm);
  }

  if (!leftBreakawayDetected && leftCount >= breakawayThreshold) {
    leftBreakawayDetected = true;
    leftBreakawayPwm = leftPwm;

    Serial.print("LEFT_BREAKAWAY_PWM=");
    Serial.println(leftBreakawayPwm);
  }

  if (activeBoundedMotionProfile ==
      BoundedMotionProfile::BOUNDED_MICRO_TURN_V1) {
    // Keep the leading wheel from consuming the other wheel's startup
    // budget. This brake is preserved when the lagging wheel breaks away.
    if (rightCount >= activeBoundedRightBrakeStartCounts &&
        !activeBoundedRightIndividualBrakeStarted) {
      activeBoundedRightIndividualBrakeStarted = true;
      activeBoundedRightCountAtIndividualBrake = rightCount;
    }
    if (leftCount >= activeBoundedLeftBrakeStartCounts &&
        !activeBoundedLeftIndividualBrakeStarted) {
      activeBoundedLeftIndividualBrakeStarted = true;
      activeBoundedLeftCountAtIndividualBrake = leftCount;
    }
    CommandRecord* command = activeCommand();
    if (command != nullptr) {
      command->rightIndividualBrakeStarted =
          activeBoundedRightIndividualBrakeStarted;
      command->leftIndividualBrakeStarted =
          activeBoundedLeftIndividualBrakeStarted;
      command->rightCountAtIndividualBrake =
          activeBoundedRightCountAtIndividualBrake;
      command->leftCountAtIndividualBrake =
          activeBoundedLeftCountAtIndividualBrake;
    }
    if (activeBoundedRightIndividualBrakeStarted &&
        activeBoundedLeftIndividualBrakeStarted) {
      beginBoundedTargetSettling();
      return;
    }
  }

  if (rightBreakawayDetected && leftBreakawayDetected) {
    transitionToDriving(now);
    return;
  }

  // A final encoder sample at the deadline may prove both wheels are moving.
  // The old endpoints retain their earlier timeout order above.
  if (elapsed >= BREAKAWAY_TIMEOUT_MS) {
    abortMotion("BREAKAWAY_NOT_FOUND");
    return;
  }

  const int startPwm = shadowTurnActive
      ? SHADOW_TURN_BREAKAWAY_START_PWM : BREAKAWAY_START_PWM;

  int rampPwm =
      startPwm +
      static_cast<int>(elapsed / BREAKAWAY_STEP_MS) *
          BREAKAWAY_PWM_STEP;

  rampPwm = constrain(
      rampPwm,
      startPwm,
      boundedBreakawayPwmCeiling()
  );

  // A wheel that has already broken away moves immediately to its calibrated
  // rolling PWM while the other wheel continues its short adaptive ramp.
  const int commandRight =
      rightBreakawayDetected ? rightSustainPwm() : rampPwm;

  const int commandLeft =
      leftBreakawayDetected ? leftSustainPwm() : rampPwm;

  if (activeBoundedMotionProfile ==
      BoundedMotionProfile::BOUNDED_MICRO_TURN_V1) {
    applyMicroTurnOutputs(
        commandRight, commandLeft,
        activeBoundedRightIndividualBrakeStarted,
        activeBoundedLeftIndividualBrakeStarted
    );
  } else {
    setDrivePwm(commandRight, commandLeft);
  }
}

float loadedFeedForward(
    float targetSpeed,
    int minimumPwm,
    int pwmAtMaxSpeed)
{
  if (targetSpeed <= 0.005f) {
    return 0.0f;
  }

  const float ratio = constrain(
      targetSpeed / activeMaxProfileSpeedMps(),
      0.0f,
      1.0f
  );

  return minimumPwm +
         (pwmAtMaxSpeed - minimumPwm) * ratio;
}

int calculateWheelPwm(
    float targetSpeed,
    float measuredSpeed,
    float &integral,
    int minimumFeedForward,
    int maxSpeedFeedForward,
    float dt)
{
  if (targetSpeed <= 0.005f) {
    integral = 0.0f;
    return 0;
  }

  // During one command each wheel is driven in only one selected direction.
  // Overspeed is handled by coasting rather than applying reverse torque.
  if (measuredSpeed >
      targetSpeed + OVERSPEED_COAST_MARGIN_M_S) {
    integral *= 0.8f;
    return 0;
  }

  const float speedError = targetSpeed - measuredSpeed;

  integral += speedError * dt;
  integral = constrain(
      integral,
      -INTEGRAL_LIMIT,
      INTEGRAL_LIMIT
  );

  const float feedForward = loadedFeedForward(
      targetSpeed,
      minimumFeedForward,
      maxSpeedFeedForward
  );

  const int output = static_cast<int>(roundf(
      feedForward +
      KP_SPEED * speedError +
      KI_SPEED * integral
  ));

  return constrain(output, 0, MAX_DRIVE_PWM);
}

void updateDriving(uint32_t now)
{
  if (now - previousControlTime < CONTROL_PERIOD_MS) {
    return;
  }

  const float dt =
      (now - previousControlTime) / 1000.0f;

  previousControlTime = now;

  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  const int32_t deltaRight =
      rightCount - previousRightCount;

  const int32_t deltaLeft =
      leftCount - previousLeftCount;

  lastRightDelta = deltaRight;
  lastLeftDelta = deltaLeft;

  previousRightCount = rightCount;
  previousLeftCount = leftCount;

  if (deltaRight < -1 || deltaLeft < -1) {
    abortMotion("WRONG_DIRECTION");
    return;
  }

  rightDistanceM = rightCount * RIGHT_M_PER_COUNT;
  leftDistanceM = leftCount * LEFT_M_PER_COUNT;

  averageDistanceM =
      (rightDistanceM + leftDistanceM) * 0.5f;

  const float rightPhysicalDistance =
      rightDistanceM * rightPhysicalSign();

  const float leftPhysicalDistance =
      leftDistanceM * leftPhysicalSign();

  headingRad =
      (rightPhysicalDistance - leftPhysicalDistance) / activeTrackWidthM();

  const float remainingDistance =
      targetDistanceM - averageDistanceM;

  if (!activeBoundedMotion &&
      remainingDistance <= currentStopMarginM()) {
    beginCoasting();
    return;
  }

  if (!activeBoundedMotion) {
    const float hardDistanceExtra =
        isTurnCommand()
            ? TURN_HARD_DISTANCE_EXTRA_M
            : HARD_DISTANCE_EXTRA_M;

    if (averageDistanceM >
        targetDistanceM + hardDistanceExtra) {
      abortMotion("DISTANCE_LIMIT");
      return;
    }
  }

  const float brakingSpeed = sqrtf(
      2.0f * DECEL_M_S2 *
      fmaxf(remainingDistance, 0.0f)
  );

  const float maxProfileSpeed = activeMaxProfileSpeedMps();

  const float desiredProfileSpeed =
      fminf(maxProfileSpeed, brakingSpeed);

  if (profileSpeedMps < desiredProfileSpeed) {
    profileSpeedMps = fminf(
        desiredProfileSpeed,
        profileSpeedMps + ACCEL_M_S2 * dt
    );
  } else {
    profileSpeedMps = desiredProfileSpeed;
  }

  if (activeSteeredForward) {
    const CommandRecord* command = activeCommand();
    const int bias = command == nullptr ? 0 : command->steerBiasPwm;
    const float centerStepM = fmaxf(
        0.0f, (deltaRight * RIGHT_M_PER_COUNT +
               deltaLeft * LEFT_M_PER_COUNT) * 0.5f);
    steeredDesiredWheelDeltaM += centerStepM *
        STEERED_WHEEL_DELTA_PER_CENTER_M *
        static_cast<float>(bias) / MAX_STEER_BIAS_PWM;
  }
  // Ordinary forward movement keeps a zero delta. Steered movement tracks
  // the requested wheel difference instead of trying to equalize travel.
  const float distanceDifference =
      leftDistanceM - rightDistanceM - steeredDesiredWheelDeltaM;

  const float syncCorrection = constrain(
      SYNC_GAIN * distanceDifference,
      -MAX_SYNC_CORRECTION_M_S,
      MAX_SYNC_CORRECTION_M_S
  );

  const float rightTargetSpeed = constrain(
      profileSpeedMps + syncCorrection,
      0.0f,
      maxProfileSpeed
  );

  const float leftTargetSpeed = constrain(
      profileSpeedMps - syncCorrection,
      0.0f,
      maxProfileSpeed
  );

  rightSpeedMps =
      deltaRight * RIGHT_M_PER_COUNT / dt;

  leftSpeedMps =
      deltaLeft * LEFT_M_PER_COUNT / dt;

  rightPwm = calculateWheelPwm(
      rightTargetSpeed,
      rightSpeedMps,
      rightIntegral,
      RIGHT_RUN_PWM_MIN,
      RIGHT_RUN_PWM_AT_MAX,
      dt
  );

  leftPwm = calculateWheelPwm(
      leftTargetSpeed,
      leftSpeedMps,
      leftIntegral,
      LEFT_RUN_PWM_MIN,
      LEFT_RUN_PWM_AT_MAX,
      dt
  );

  // The loaded chassis cannot reliably restart after a controller-requested
  // coast. Preserve the PWM values proven by the loaded sustain test during
  // the whole regulated segment. The fast distance guard below remains
  // responsible for the final cutoff.
  rightPwm = rightPwm < rightSustainPwm()
                 ? rightSustainPwm()
                 : rightPwm;

  leftPwm = leftPwm < leftSustainPwm()
                ? leftSustainPwm()
                : leftPwm;

  const int syncPwmBoost = constrain(
      static_cast<int>(roundf(
          fabsf(distanceDifference) *
          SYNC_PWM_GAIN_PER_M
      )),
      0,
      MAX_SYNC_PWM_BOOST
  );

  if (distanceDifference < 0.0f) {
    leftPwm = constrain(
        leftPwm + syncPwmBoost,
        0,
        MAX_DRIVE_PWM
    );
  } else if (distanceDifference > 0.0f) {
    rightPwm = constrain(
        rightPwm + syncPwmBoost,
        0,
        MAX_DRIVE_PWM
    );
  }

  const bool microTurnBeforeBrake = activeBoundedMotion &&
      activeBoundedMotionProfile == BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
      !activeBoundedRightIndividualBrakeStarted &&
      !activeBoundedLeftIndividualBrakeStarted;
  // A 1-3 degree turn has a low target speed, so the generic speed threshold
  // would disable stall detection even while directed PWM is applied.
  if (rightTargetSpeed > STALL_CHECK_MIN_TARGET_M_S || microTurnBeforeBrake) {
    rightStallCycles =
        deltaRight <= 0 ? rightStallCycles + 1 : 0;
  } else {
    rightStallCycles = 0;
  }

  if (leftTargetSpeed > STALL_CHECK_MIN_TARGET_M_S || microTurnBeforeBrake) {
    leftStallCycles =
        deltaLeft <= 0 ? leftStallCycles + 1 : 0;
  } else {
    leftStallCycles = 0;
  }

  const bool rightStalled =
      rightStallCycles >= STALL_CYCLES_LIMIT;

  const bool leftStalled =
      leftStallCycles >= STALL_CYCLES_LIMIT;

  if (rightStalled && leftStalled) {
    abortMotion("BOTH_ENCODERS_OR_STALL");
    return;
  }

  if (rightStalled) {
    abortMotion("RIGHT_ENCODER_OR_STALL");
    return;
  }

  if (leftStalled) {
    abortMotion("LEFT_ENCODER_OR_STALL");
    return;
  }

  if (activeBoundedMotion && activeBoundedMotionProfile ==
      BoundedMotionProfile::BOUNDED_MICRO_TURN_V1) {
    // A drive write is allowed only while both wheels are still unbraked.
    // The fast encoder guard above owns the transition to individual brake.
    int32_t outputRightCount;
    int32_t outputLeftCount;
    readMotionCounts(outputRightCount, outputLeftCount);
    if (activeBoundedRightIndividualBrakeStarted ||
        activeBoundedLeftIndividualBrakeStarted ||
        outputRightCount >= activeBoundedRightBrakeStartCounts ||
        outputLeftCount >= activeBoundedLeftBrakeStartCounts ||
        outputRightCount >= activeBoundedRightLimitCounts ||
        outputLeftCount >= activeBoundedLeftLimitCounts) {
      return;
    }
    const int32_t syncErrorCounts = abs(outputRightCount - outputLeftCount);
    activeBoundedSyncErrorCounts = syncErrorCounts;
    int rightOutput = TURN_SUSTAIN_PWM;
    int leftOutput = TURN_SUSTAIN_PWM;
    if (syncErrorCounts >= 2) {
      if (outputRightCount > outputLeftCount) {
        rightOutput = 165;
        leftOutput = 205;
      } else {
        rightOutput = 205;
        leftOutput = 165;
      }
    }
    CommandRecord* command = activeCommand();
    if (command != nullptr) {
      command->syncErrorCounts = syncErrorCounts;
    }
    applyMicroTurnOutputs(rightOutput, leftOutput, false, false);
  } else {
    int appliedSteerBias = 0;
    if (activeSteeredForward) {
      const CommandRecord* command = activeCommand();
      const int bias = command == nullptr ? 0 : command->steerBiasPwm;
      appliedSteerBias = bias;
      // Positive image drift means the target moved right. Boost the left
      // forward wheel; negative drift boosts the right. Never reverse a wheel.
      if (bias > 0) {
        leftPwm = min(MAX_DRIVE_PWM, leftPwm + bias);
      } else if (bias < 0) {
        rightPwm = min(MAX_DRIVE_PWM, rightPwm - bias);
      }
    }
    setDrivePwm(rightPwm, leftPwm);
    // Record only actual, nonzero-bias drive writes. This remains integer-only
    // in the control loop; UART JSON is assembled later on STATUS requests.
    if (activeSteeredForward && appliedSteerBias != 0 &&
        !steeredSafetyLatched.load() && (rightPwm != 0 || leftPwm != 0)) {
      CommandRecord* command = activeCommand();
      if (command != nullptr) {
        if (command->steerBiasedDriveCycles == 0) {
          command->steerFirstBiasedDriveMs = now;
          command->steerRightCountAtFirstBiasedDrive = rightCount;
          command->steerLeftCountAtFirstBiasedDrive = leftCount;
          command->steerFirstAppliedBiasPwm = appliedSteerBias;
        }
        command->steerBiasedDriveCycles++;
        command->steerRightPwmSum += rightPwm;
        command->steerLeftPwmSum += leftPwm;
        command->steerLastAppliedBiasPwm = appliedSteerBias;
      }
    }
  }
}

void updateRemoteStop()
{
  // Own electrical output throughout observation, including timeout. No drive recovery.
  brakeMotors();
  updateDistancesFromEncoders();
  int32_t right, left;
  readMotionCounts(right, left);
  const bool settled = remoteStop.update(millis(), right, left);
  if (remoteStop.timed_out) {
    boundedFaultLatched = true;
    boundedFaultReason = "REMOTE_STOP_SETTLE_TIMEOUT";
    faultReason = boundedFaultReason;
  }
  if (!settled) return;

  CommandRecord* command = activeCommand();
  if (command != nullptr) {
    command->rightFinalCount = right;
    command->leftFinalCount = left;
    command->stopMode = BoundedStopMode::ACTIVE_BRAKE;
    command->reobserveRequired = true;
  }
  const bool failed = boundedFaultLatched || activeBoundedFaultPending ||
      faultReason.length() != 0;
  stopMotors();
  motionElapsedMs = motionStartTime == 0 ? 0 : millis() - motionStartTime;
  rightSpeedMps = leftSpeedMps = profileSpeedMps = 0.0f;
  if (shadowPausePending && shadowCommandActive() && !failed) {
    settleShadowPause();
    return;
  }
  motionState = failed ? MotionState::FAULT : MotionState::READY;
  completeActiveCommand(failed ? CommandState::FAULT : CommandState::STOPPED);
}

void beginShadowFeedbackPause()
{
  // The separate motor guard still latches real encoder/loop faults. Missing
  // camera feedback alone brakes to a nonterminal PAUSED state.
  steeredSafetyActive.store(false);
  shadowPausePending = true;
  shadowPauseReason = "FEEDBACK_TIMEOUT";
  stopMotors();
  brakeMotors();
  int32_t right, left;
  readMotionCounts(right, left);
  remoteStop.begin(millis(), right, left);
  motionState = MotionState::BRAKING;
  setActiveCommandState(CommandState::BRAKING);
  Serial.println("SHADOW_FEEDBACK_BRAKING");
}

void updateMotion()
{
  if (remoteStop.pending) {
    updateRemoteStop();
    return;
  }
  if (!motionIsActive()) {
    stopMotors();
    return;
  }

  if (stopRequested) {
    stopRequested = false;
    abortMotion("REMOTE_STOP");
    return;
  }

  if (!motionOwnedByUart && WiFi.status() != WL_CONNECTED) {
    abortMotion("WIFI_LOST");
    return;
  }

  const uint32_t now = millis();
  if (activeSteeredForward &&
      (motionState == MotionState::STARTING ||
       motionState == MotionState::DRIVING) &&
      now - steerLastUpdateMs > STEER_FEEDBACK_TIMEOUT_MS) {
    if (shadowCommandActive()) beginShadowFeedbackPause();
    else abortMotion("STEER_FEEDBACK_TIMEOUT");
    return;
  }
  const uint32_t activeTimeoutMs = activeBoundedMotion
      ? activeBoundedTimeoutMs
      : motionTimeoutMs;
  // The micro-turn encoder guard may handle drive outputs and return early.
  // Check the command deadline before that branch on every loop.
  if (now - motionStartTime >= activeTimeoutMs) {
    abortMotion("TIMEOUT");
    return;
  }

  // Run before the 100 ms PI cadence in STARTING, DRIVING and COASTING.
  // It owns the bounded command's terminal encoder cutoff.
  if (enforceBoundedEncoderLimit()) {
    return;
  }
  // The independent brake can fire while UART polling holds the main loop
  // inside STARTING. Complete the existing bounded BRAKING/PAUSED path.
  if (activeSteeredForward && steeredShortBrakeRequested.load() &&
      !activeBoundedBrakeStarted) {
    beginBoundedTargetSettling();
    return;
  }
  if (shadowTurnActive && shadowTurnGuardBrakeRequested.load() &&
      !activeBoundedBrakeStarted) {
    beginBoundedTargetSettling();
    return;
  }

  if (!activeBoundedMotion && motionState == MotionState::DRIVING) {
    updateDistancesFromEncoders();

    if (targetDistanceM - averageDistanceM <= currentStopMarginM()) {
      beginCoasting();
      return;
    }
  }

  switch (motionState) {
    case MotionState::STARTING:
      updateStarting(now);
      break;

    case MotionState::DRIVING:
      updateDriving(now);
      break;

    case MotionState::CORRECTING:
      updateBoundedCorrection(now);
      break;

    case MotionState::BRAKING:
      updateBoundedBraking(now);
      break;

    case MotionState::COASTING:
      if (now - coastStartTime < ACTIVE_BRAKE_TIME_MS) {
        brakeMotors();
      } else {
        stopMotors();
      }

      updateDistancesFromEncoders();

      if (now - coastStartTime >= COAST_TIME_MS) {
        finishMotion();
      }
      break;

    default:
      stopMotors();
      break;
  }
}

// ---------------------------------------------------------------------------
// Autonomous square sequence
// ---------------------------------------------------------------------------

MotionDirection squareDirectionForSegment(uint8_t segmentIndex)
{
  return segmentIndex % 2 == 0
             ? MotionDirection::FORWARD
             : MotionDirection::TURN_LEFT;
}

void accumulateSquarePose()
{
  const float rightPhysicalDistance =
      rightDistanceM * rightPhysicalSign();

  const float leftPhysicalDistance =
      leftDistanceM * leftPhysicalSign();

  const float centerDistance =
      (rightPhysicalDistance + leftPhysicalDistance) * 0.5f;

  const float headingChange =
      (rightPhysicalDistance - leftPhysicalDistance) / activeTrackWidthM();

  const float midpointHeading =
      squarePoseHeadingRad + headingChange * 0.5f;

  squarePoseXM += centerDistance * cosf(midpointHeading);
  squarePoseYM += centerDistance * sinf(midpointHeading);
  squarePoseHeadingRad += headingChange;
}

void failSquareSequence(const String &reason)
{
  stopMotors();
  squareSegmentActive = false;
  squareFaultReason = reason;
  squareElapsedMs =
      squareStartTime == 0 ? 0 : millis() - squareStartTime;
  squareState = SquareState::FAULT;

  Serial.print("SQUARE_FAULT=");
  Serial.println(reason);
}

void startSquareSequence()
{
  stopMotors();

  squareState = SquareState::RUNNING;
  squareSegmentActive = true;
  squareSegmentsCompleted = 0;
  squareStartTime = millis();
  squareElapsedMs = 0;
  squarePauseStartTime = 0;
  squarePoseXM = 0.0f;
  squarePoseYM = 0.0f;
  squarePoseHeadingRad = 0.0f;
  squareFaultReason = "";

  Serial.println("SQUARE_START segment=1/8 action=FORWARD");
  startMotion(
      MotionDirection::FORWARD,
      FORWARD_TARGET_DISTANCE_M,
      FORWARD_TIMEOUT_MS,
      false,
      0.0f
  );
}

void updateSquareSequence()
{
  if (!squareIsActive()) {
    return;
  }

  const uint32_t now = millis();

  if (WiFi.status() != WL_CONNECTED) {
    if (motionIsActive()) {
      abortMotion("WIFI_LOST");
    }
    failSquareSequence("WIFI_LOST");
    return;
  }

  if (now - squareStartTime >= SQUARE_TOTAL_TIMEOUT_MS) {
    if (motionIsActive()) {
      abortMotion("SQUARE_TIMEOUT");
    }
    failSquareSequence("SQUARE_TIMEOUT");
    return;
  }

  if (motionState == MotionState::FAULT) {
    failSquareSequence(faultReason);
    return;
  }

  if (squareSegmentActive && motionState == MotionState::SUCCESS) {
    accumulateSquarePose();
    squareSegmentsCompleted++;
    squareSegmentActive = false;
    squarePauseStartTime = now;

    Serial.print("SQUARE_SEGMENT_COMPLETE=");
    Serial.println(squareSegmentsCompleted);

    if (squareSegmentsCompleted >= SQUARE_SEGMENT_COUNT) {
      squareElapsedMs = now - squareStartTime;
      squareState = SquareState::SUCCESS;

      Serial.println("SQUARE_SUCCESS");
      return;
    }
  }

  if (!squareSegmentActive &&
      now - squarePauseStartTime >= SQUARE_SETTLE_TIME_MS &&
      shadowTurnGuardReadyForNextMotion()) {
    const MotionDirection nextDirection =
        squareDirectionForSegment(squareSegmentsCompleted);

    squareSegmentActive = true;

    Serial.print("SQUARE_START segment=");
    Serial.print(squareSegmentsCompleted + 1);
    Serial.print("/8 action=");

    activeDirection = nextDirection;
    Serial.println(directionName());

    const bool turning =
        nextDirection == MotionDirection::TURN_LEFT ||
        nextDirection == MotionDirection::TURN_RIGHT;
    startMotion(
        nextDirection,
        turning ? TURN_SQUARE_TARGET_WHEEL_DISTANCE_M
                : FORWARD_TARGET_DISTANCE_M,
        turning ? TURN_TIMEOUT_MS : FORWARD_TIMEOUT_MS,
        turning,
        turning ? TURN_TARGET_ANGLE_RAD : 0.0f
    );
  }
}

// ---------------------------------------------------------------------------
// HTTP telemetry and UI
// ---------------------------------------------------------------------------

void appendJsonNullableString(String &json, const String *value)
{
  if (value == nullptr) {
    json += "null";
    return;
  }
  json += "\"";
  json += *value;
  json += "\"";
}

void appendJsonNullableFloat(String &json, bool present, float value)
{
  if (!present) {
    json += "null";
    return;
  }
  json += String(value, 4);
}

void appendJsonNullableMillis(String &json, uint32_t value)
{
  if (value == 0) {
    json += "null";
    return;
  }
  json += String(value);
}

void appendJsonNullableInt(String &json, bool present, int32_t value)
{
  if (!present) {
    json += "null";
    return;
  }
  json += String(value);
}

String buildStatusJson()
{
  updateDistancesFromEncoders();

  int32_t rightCount;
  int32_t leftCount;
  readMotionCounts(rightCount, leftCount);

  const uint32_t elapsedMs = motionIsActive()
                                 ? millis() - motionStartTime
                                 : motionElapsedMs;

  const uint32_t currentSquareElapsedMs =
      squareIsActive()
          ? millis() - squareStartTime
          : squareElapsedMs;

  const float squareClosureErrorM =
      sqrtf(squarePoseXM * squarePoseXM +
            squarePoseYM * squarePoseYM);

  String json;
  json.reserve(1800);

  json += "{";

  json += "\"firmware\":\"";
  json += FIRMWARE_ID;
  json += "\",";

  json += "\"firmware_build_id\":\"";
  json += FIRMWARE_BUILD_ID;
  json += "\",\"remote_stop_pending\":";
  json += remoteStop.pending ? "true," : "false,";
  json += "\"remote_stop_timed_out\":";
  json += remoteStop.timed_out ? "true," : "false,";
  json += "\"remote_stop_observation_complete\":";
  json += remoteStop.complete ? "true," : "false,";
  json += "\"remote_stop_elapsed_ms\":";
  json += String(remoteStop.pending ? millis() - remoteStop.started_ms :
      (remoteStop.complete ? remoteStop.completed_ms - remoteStop.started_ms : 0));
  json += ",\"remote_stop_right_start_count\":";
  json += String(remoteStop.start_right);
  json += ",\"remote_stop_left_start_count\":";
  json += String(remoteStop.start_left);
  json += ",\"remote_stop_right_observed_count\":";
  json += String(remoteStop.final_right);
  json += ",\"remote_stop_left_observed_count\":";
  json += String(remoteStop.final_left);
  json += ",";
  json += "\"motion_api_version\":\"v2_bounded_motion_api\",";
  json += "\"steering_api_version\":\"v1_active_forward_pwm_bias\",";

  json += "\"boot_session_id\":\"";
  json += bootSessionId;
  json += "\",";

  json += "\"bounded_fault_latched\":";
  json += boundedFaultLatched ? "true," : "false,";

  json += "\"bounded_fault_reason\":";
  if (boundedFaultLatched) {
    appendJsonNullableString(json, &boundedFaultReason);
  } else {
    json += "null";
  }
  json += ",";

  json += "\"steered_safety_latched\":";
  json += steeredSafetyLatched.load() ? "true," : "false,";
  json += "\"steered_safety_reason\":";
  if (steeredSafetyLatched.load()) {
    json += "\"";
    json += steeredSafetyReasonName(steeredSafetyReason.load());
    json += "\",";
  } else {
    json += "null,";
  }

  json += "\"state\":\"";
  json += stateName();
  json += "\",";

  json += "\"direction\":\"";
  json += directionName();
  json += "\",";

  CommandRecord* active = activeCommand();
  CommandRecord* last = lastCommand();
  const String* activeId =
      active == nullptr ? nullptr : &active->commandId;
  const String* lastId =
      last == nullptr ? nullptr : &last->commandId;
  const String* lastEndpoint =
      last == nullptr ? nullptr : &last->endpoint;

  json += "\"active_command_id\":";
  appendJsonNullableString(json, activeId);
  json += ",";
  json += "\"last_command_id\":";
  appendJsonNullableString(json, lastId);
  json += ",";
  json += "\"last_command_endpoint\":";
  appendJsonNullableString(json, lastEndpoint);
  json += ",";
  json += "\"last_command_state\":";
  if (last == nullptr) {
    json += "null";
  } else {
    json += "\"";
    json += commandStateName(last->state);
    json += "\"";
  }
  json += ",";
  json += "\"last_command_distance_m\":";
  appendJsonNullableFloat(
      json,
      last != nullptr && last->hasDistance,
      last == nullptr ? 0.0f : last->distanceM
  );
  json += ",";
  json += "\"last_steer_update_seq\":";
  appendJsonNullableInt(json, last != nullptr, last == nullptr ? 0 : last->steerUpdateSeq);
  json += ",\"last_steer_update_count\":";
  appendJsonNullableInt(json, last != nullptr, last == nullptr ? 0 : last->steerUpdateCount);
  json += ",\"active_steer_bias_pwm\":";
  json += String(activeSteeredForward && active != nullptr ? active->steerBiasPwm : 0);
  json += ",\"steered_desired_wheel_delta_m\":";
  json += String(steeredDesiredWheelDeltaM, 4);
  json += ",\"last_command_angle_deg\":";
  appendJsonNullableFloat(
      json,
      last != nullptr && last->hasAngle,
      last == nullptr ? 0.0f : last->angleDeg
  );
  json += ",";
  const CommandRecord* timing = active == nullptr ? last : active;
  json += "\"command_started_at_ms\":";
  appendJsonNullableMillis(
      json,
      timing == nullptr ? 0 : timing->startedAtMs
  );
  json += ",";
  json += "\"command_completed_at_ms\":";
  appendJsonNullableMillis(
      json,
      timing == nullptr ? 0 : timing->completedAtMs
  );
  json += ",";

  const bool hasBoundedTelemetry =
      timing != nullptr && timing->boundedKind != BoundedMotionKind::NONE;
  const CommandRecord* bounded = hasBoundedTelemetry ? timing : nullptr;
  json += "\"bounded_motion_profile\":";
  if (bounded == nullptr) {
    json += "null";
  } else {
    json += "\"";
    json += boundedMotionProfileName(bounded->boundedMotionProfile);
    json += "\"";
  }
  json += ",";
  json += "\"bounded_turn_brake_reserve_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->turnBrakeReserveCounts > 0,
      bounded == nullptr ? 0 : bounded->turnBrakeReserveCounts
  );
  json += ",";
  json += "\"bounded_right_individual_brake_started\":";
  if (bounded == nullptr) {
    json += "null";
  } else {
    json += bounded->rightIndividualBrakeStarted ? "true" : "false";
  }
  json += ",";
  json += "\"bounded_left_individual_brake_started\":";
  if (bounded == nullptr) {
    json += "null";
  } else {
    json += bounded->leftIndividualBrakeStarted ? "true" : "false";
  }
  json += ",";
  json += "\"bounded_right_count_at_individual_brake\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->rightIndividualBrakeStarted,
      bounded == nullptr ? 0 : bounded->rightCountAtIndividualBrake
  );
  json += ",";
  json += "\"bounded_left_count_at_individual_brake\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->leftIndividualBrakeStarted,
      bounded == nullptr ? 0 : bounded->leftCountAtIndividualBrake
  );
  json += ",";
  json += "\"bounded_right_last_applied_pwm\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->rightLastAppliedPwm
  );
  json += ",";
  json += "\"bounded_left_last_applied_pwm\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->leftLastAppliedPwm
  );
  json += ",";
  json += "\"bounded_sync_error_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->syncErrorCounts
  );
  json += ",";
  json += "\"bounded_actual_progress_ratio\":";
  appendJsonNullableFloat(
      json,
      bounded != nullptr && bounded->completedAtMs != 0,
      bounded == nullptr ? 0.0f : bounded->boundedActualProgressRatio
  );
  json += ",";
  json += "\"reobserve_required\":";
  json += bounded != nullptr && bounded->reobserveRequired ? "true" : "false";
  json += ",";
  json += "\"bounded_correction_pulses_enabled\":false,";
  json += "\"bounded_initial_pulse_completed\":";
  if (bounded == nullptr) {
    json += "null";
  } else {
    json += bounded->boundedInitialPulseCompleted ? "true" : "false";
  }
  json += ",";
  json += "\"bounded_correction_pulses_used\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->boundedCorrectionPulsesUsed
  );
  json += ",";
  json += "\"bounded_max_correction_pulses\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->boundedMaxCorrectionPulses
  );
  json += ",";
  json += "\"bounded_counts_before_correction_right\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->boundedCorrectionPulsesUsed > 0,
      bounded == nullptr ? 0 : bounded->boundedCountsBeforeCorrectionRight
  );
  json += ",";
  json += "\"bounded_counts_before_correction_left\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->boundedCorrectionPulsesUsed > 0,
      bounded == nullptr ? 0 : bounded->boundedCountsBeforeCorrectionLeft
  );
  json += ",";
  json += "\"bounded_right_target_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->rightTargetCounts
  );
  json += ",";
  json += "\"bounded_left_target_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->leftTargetCounts
  );
  json += ",";
  json += "\"bounded_right_completion_tolerance_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->rightCompletionToleranceCounts
  );
  json += ",";
  json += "\"bounded_left_completion_tolerance_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->leftCompletionToleranceCounts
  );
  json += ",";
  json += "\"bounded_right_min_success_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->rightMinSuccessCounts
  );
  json += ",";
  json += "\"bounded_left_min_success_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->leftMinSuccessCounts
  );
  json += ",";
  json += "\"bounded_turn_min_success_angle_rad\":";
  appendJsonNullableFloat(
      json,
      bounded != nullptr && bounded->boundedMotionProfile ==
          BoundedMotionProfile::BOUNDED_MICRO_TURN_V1,
      bounded == nullptr ? 0.0f : bounded->boundedTurnMinSuccessAngleRad
  );
  json += ",";
  json += "\"bounded_turn_final_angle_rad\":";
  appendJsonNullableFloat(
      json,
      bounded != nullptr && bounded->boundedMotionProfile ==
          BoundedMotionProfile::BOUNDED_MICRO_TURN_V1 &&
          bounded->completedAtMs != 0,
      bounded == nullptr ? 0.0f : bounded->boundedTurnFinalAngleRad
  );
  json += ",";
  json += "\"bounded_turn_min_wheel_progress_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->boundedMotionProfile ==
          BoundedMotionProfile::BOUNDED_MICRO_TURN_V1,
      bounded == nullptr ? 0 : bounded->boundedTurnMinWheelProgressCounts
  );
  json += ",";
  json += "\"bounded_right_brake_start_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->rightBrakeStartCounts
  );
  json += ",";
  json += "\"bounded_left_brake_start_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr,
      bounded == nullptr ? 0 : bounded->leftBrakeStartCounts
  );
  json += ",";
  json += "\"bounded_right_count_at_brake_start\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->stopMode != BoundedStopMode::NONE,
      bounded == nullptr ? 0 : bounded->rightCountAtBrakeStart
  );
  json += ",";
  json += "\"bounded_left_count_at_brake_start\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->stopMode != BoundedStopMode::NONE,
      bounded == nullptr ? 0 : bounded->leftCountAtBrakeStart
  );
  json += ",";
  json += "\"bounded_right_final_settled_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->completedAtMs != 0,
      bounded == nullptr ? 0 : bounded->rightFinalCount
  );
  json += ",";
  json += "\"bounded_left_final_settled_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->completedAtMs != 0,
      bounded == nullptr ? 0 : bounded->leftFinalCount
  );
  json += ",";
  json += "\"bounded_right_overshoot_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->completedAtMs != 0,
      bounded == nullptr ? 0 : bounded->rightOvershootCounts
  );
  json += ",";
  json += "\"bounded_left_overshoot_counts\":";
  appendJsonNullableInt(
      json,
      bounded != nullptr && bounded->completedAtMs != 0,
      bounded == nullptr ? 0 : bounded->leftOvershootCounts
  );
  json += ",";
  json += "\"bounded_stop_mode\":";
  if (bounded == nullptr) {
    json += "null";
  } else {
    json += "\"";
    json += boundedStopModeName(bounded->stopMode);
    json += "\"";
  }
  json += ",";

  json += "\"wifi\":";
  json += (WiFi.status() == WL_CONNECTED ? "true," : "false,");

  json += "\"ip\":\"";
  json += WiFi.localIP().toString();
  json += "\",";

  json += "\"square_state\":\"";
  json += squareStateName();
  json += "\",";

  json += "\"square_segments_completed\":";
  json += String(squareSegmentsCompleted);
  json += ",";

  json += "\"square_segments_total\":";
  json += String(SQUARE_SEGMENT_COUNT);
  json += ",";

  json += "\"square_current_action\":\"";
  json += squareCurrentActionName();
  json += "\",";

  json += "\"square_pose_x_m\":";
  json += String(squarePoseXM, 4);
  json += ",";

  json += "\"square_pose_y_m\":";
  json += String(squarePoseYM, 4);
  json += ",";

  json += "\"square_heading_rad\":";
  json += String(squarePoseHeadingRad, 4);
  json += ",";

  json += "\"square_heading_error_rad\":";
  json += String(normalizeAngleRad(squarePoseHeadingRad), 4);
  json += ",";

  json += "\"square_closure_error_m\":";
  json += String(squareClosureErrorM, 4);
  json += ",";

  json += "\"square_elapsed_ms\":";
  json += String(currentSquareElapsedMs);
  json += ",";

  json += "\"square_fault\":\"";
  json += squareFaultReason;
  json += "\",";

  json += "\"right_count\":";
  json += String(rightCount);
  json += ",";

  json += "\"left_count\":";
  json += String(leftCount);
  json += ",";

  json += "\"right_distance_m\":";
  json += String(rightDistanceM, 4);
  json += ",";

  json += "\"left_distance_m\":";
  json += String(leftDistanceM, 4);
  json += ",";

  json += "\"average_distance_m\":";
  json += String(averageDistanceM, 4);
  json += ",";

  json += "\"target_distance_m\":";
  json += String(targetDistanceM, 3);
  json += ",";

  json += "\"right_speed_m_s\":";
  json += String(rightSpeedMps, 3);
  json += ",";

  json += "\"left_speed_m_s\":";
  json += String(leftSpeedMps, 3);
  json += ",";

  json += "\"profile_speed_m_s\":";
  json += String(profileSpeedMps, 3);
  json += ",";

  json += "\"turn_sustain_pwm\":";
  json += String(isTurnCommand() ? TURN_SUSTAIN_PWM : 0);
  json += ",";

  json += "\"geometric_track_width_m\":";
  json += String(TRACK_WIDTH_M, 4);
  json += ",";

  json += "\"effective_turn_track_width_m\":";
  json += String(TURN_EFFECTIVE_TRACK_WIDTH_M, 4);
  json += ",";

  json += "\"active_turn_track_width_m\":";
  json += String(isTurnCommand() ? activeTrackWidthM() : 0.0f, 4);
  json += ",";

  json += "\"right_pwm\":";
  json += String(rightPwm);
  json += ",";

  json += "\"left_pwm\":";
  json += String(leftPwm);
  json += ",";

  json += "\"heading_rad\":";
  json += String(headingRad, 4);
  json += ",";

  json += "\"target_turn_angle_rad\":";
  json += String(isTurnCommand()
                     ? (activeDirection == MotionDirection::TURN_LEFT
                            ? targetTurnAngleRad
                            : -targetTurnAngleRad)
                     : 0.0f, 4);
  json += ",";

  json += "\"turn_error_rad\":";
  json += String(isTurnCommand()
                     ? ((activeDirection == MotionDirection::TURN_LEFT
                             ? targetTurnAngleRad
                             : -targetTurnAngleRad) - headingRad)
                     : 0.0f, 4);
  json += ",";

  json += "\"right_breakaway_pwm\":";
  json += String(rightBreakawayPwm);
  json += ",";

  json += "\"left_breakaway_pwm\":";
  json += String(leftBreakawayPwm);
  json += ",";

  json += "\"right_count_at_stop\":";
  json += String(rightCountAtStop);
  json += ",";

  json += "\"left_count_at_stop\":";
  json += String(leftCountAtStop);
  json += ",";

  json += "\"right_pwm_at_stop\":";
  json += String(rightPwmAtStop);
  json += ",";

  json += "\"left_pwm_at_stop\":";
  json += String(leftPwmAtStop);
  json += ",";

  json += "\"stop_margin_at_stop_m\":";
  json += String(stopMarginAtStopM, 4);
  json += ",";

  json += "\"last_right_delta\":";
  json += String(lastRightDelta);
  json += ",";

  json += "\"last_left_delta\":";
  json += String(lastLeftDelta);
  json += ",";

  json += "\"right_stall_cycles\":";
  json += String(rightStallCycles);
  json += ",";

  json += "\"left_stall_cycles\":";
  json += String(leftStallCycles);
  json += ",";

  json += "\"elapsed_ms\":";
  json += String(elapsedMs);
  json += ",";

  json += "\"fault\":\"";
  json += faultReason;
  json += "\"";

  json += "}";

  return json;
}

void handleRoot()
{
  server.send(
      200,
      "text/html; charset=utf-8",
      R"HTML(
<!doctype html>
<html lang="ru">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>SIE Base Control</title>
  <style>
    :root { color-scheme: dark; }
    body {
      font-family: system-ui, sans-serif;
      max-width: 720px;
      margin: 24px auto;
      padding: 0 14px;
      background: #101214;
      color: #edf1f4;
    }
    .panel {
      background: #1b1f23;
      border: 1px solid #30363d;
      border-radius: 12px;
      padding: 16px;
      margin-bottom: 14px;
    }
    button {
      width: 100%;
      padding: 18px;
      margin: 7px 0;
      font-size: 19px;
      font-weight: 700;
      border: 0;
      border-radius: 10px;
      cursor: pointer;
    }
    #forward { background: #238636; color: white; }
    #reverse { background: #1f6feb; color: white; }
    #left, #right { background: #8957e5; color: white; }
    #square { background: #d29922; color: #101214; }
    #stop { background: #da3633; color: white; }
    #state { font-size: 28px; font-weight: 750; }
    pre {
      white-space: pre-wrap;
      word-break: break-word;
      margin: 0;
      font-size: 14px;
    }
    .warning { color: #f2cc60; }
  </style>
</head>
<body>
  <h1>SIE Base</h1>

  <div class="panel">
    <div id="state">Loading...</div>
    <p>Квадрат: 4 × (0,50 м вперёд + 90° влево).</p>
    <p class="warning">
      Для SQUARE освободите площадку не менее 1,2 × 1,2 м и держите STOP открытым.
    </p>
  </div>

  <button id="forward" onclick="requestMotion('/start')">
    FORWARD 0.50 m
  </button>

  <button id="reverse" onclick="requestMotion('/reverse')">
    REVERSE 0.20 m
  </button>

  <button id="left" onclick="requestMotion('/turn-left')">
    TURN LEFT 90 deg
  </button>

  <button id="right" onclick="requestMotion('/turn-right')">
    TURN RIGHT 90 deg
  </button>

  <button id="square" onclick="requestMotion('/square')">
    SQUARE 0.50 m × 4
  </button>

  <button id="stop" onclick="stopMotion()">
    EMERGENCY STOP
  </button>

  <div class="panel">
    <pre id="status">Loading...</pre>
  </div>

  <script>
    async function requestMotion(path) {
      const message = path === "/square"
        ? "Свободна площадка 1,2 × 1,2 м, STOP открыт, людей и проводов рядом нет?"
        : "Зона свободна и кнопка STOP доступна?";

      if (!confirm(message)) return;

      const response = await fetch(path, { method: "POST" });
      if (!response.ok) alert(await response.text());
      await updateStatus();
    }

    async function stopMotion() {
      await fetch("/stop", { method: "POST" });
      await updateStatus();
    }

    async function updateStatus() {
      try {
        const response = await fetch("/status?t=" + Date.now());
        const data = await response.json();

        document.getElementById("state").textContent =
          data.square_state === "RUNNING"
            ? "SQUARE " + data.square_segments_completed + "/8 · " +
                data.square_current_action
            : data.square_state === "SUCCESS"
                ? "SQUARE SUCCESS"
                : data.state;
        document.getElementById("status").textContent =
          JSON.stringify(data, null, 2);
      } catch (error) {
        document.getElementById("state").textContent = "CONNECTION LOST";
        document.getElementById("status").textContent = String(error);
      }
    }

    setInterval(updateStatus, 200);
    updateStatus();
  </script>
</body>
</html>
)HTML"
  );
}

bool motionOrSquareIsBusy()
{
  return remoteStop.pending || motionIsActive() || startRequested ||
         squareIsActive() || squareRequested || activeCommand() != nullptr;
}

bool hasExactlyArguments(const char* first, const char* second)
{
  return server.args() == 2 && server.hasArg(first) && server.hasArg(second);
}

bool hasExactlyArguments(
    const char* first,
    const char* second,
    const char* third)
{
  return server.args() == 3 && server.hasArg(first) &&
         server.hasArg(second) && server.hasArg(third);
}

void sendJson(int status, const String &body)
{
  if (uartRequestActive) sendUartReply(status, body);
  else server.send(status, "application/json", body);
}

void queueLegacyMotionRequest(MotionDirection direction)
{
  if (boundedFaultLatched) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOUNDED_FAULT_LATCHED\"}");
    return;
  }

  if (motionOrSquareIsBusy()) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"busy\"}");
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    sendJson(503, "{\"accepted\":false,\"reason\":\"wifi\"}");
    return;
  }

  requestedDirection = direction;
  if (direction == MotionDirection::FORWARD) {
    requestedTargetDistanceM = FORWARD_TARGET_DISTANCE_M;
    requestedTimeoutMs = FORWARD_TIMEOUT_MS;
    requestedTurnUsesEffectiveTrack = false;
    requestedTurnAngleRad = 0.0f;
  } else if (direction == MotionDirection::REVERSE) {
    requestedTargetDistanceM = REVERSE_TARGET_DISTANCE_M;
    requestedTimeoutMs = REVERSE_TIMEOUT_MS;
    requestedTurnUsesEffectiveTrack = false;
    requestedTurnAngleRad = 0.0f;
  } else {
    requestedTargetDistanceM = TURN_SINGLE_TARGET_WHEEL_DISTANCE_M;
    requestedTimeoutMs = TURN_TIMEOUT_MS;
    requestedTurnUsesEffectiveTrack = false;
    requestedTurnAngleRad = TURN_TARGET_ANGLE_RAD;
  }
  startRequested = true;
  sendJson(202, "{\"accepted\":true}");
}

void handleStart()
{
  queueLegacyMotionRequest(MotionDirection::FORWARD);
}

void handleReverse()
{
  queueLegacyMotionRequest(MotionDirection::REVERSE);
}

bool matchingCommand(
    const CommandRecord &record,
    const String &endpoint,
    bool hasDistance,
    float distanceM,
    bool hasAngle,
    float angleDeg)
{
  return record.endpoint == endpoint &&
         record.hasDistance == hasDistance &&
         record.hasAngle == hasAngle &&
         (!hasDistance || fabsf(record.distanceM - distanceM) <= 0.000001f) &&
         (!hasAngle || fabsf(record.angleDeg - angleDeg) <= 0.000001f);
}

void sendDuplicateCommand(const CommandRecord &record)
{
  String body = "{\"accepted\":false,\"duplicate\":true,\"command_id\":\"";
  body += record.commandId;
  body += "\",\"command_state\":\"";
  body += commandStateName(record.state);
  body += "\"}";
  sendJson(200, body);
}

void queueBoundedMotionRequest(
    const String &endpoint,
    MotionDirection direction,
    const String &requestBootSessionId,
    const String &commandId,
    bool hasDistance,
    float distanceM,
    bool hasAngle,
    float angleDeg)
{
  if (requestBootSessionId != bootSessionId) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOOT_SESSION_MISMATCH\"}");
    return;
  }

  if (!commandIdIsValid(commandId)) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_COMMAND_ID\"}");
    return;
  }

  const int8_t existingIndex = findCommand(commandId);
  if (existingIndex >= 0) {
    const CommandRecord &existing = commandHistory[existingIndex];
    if (matchingCommand(
            existing,
            endpoint,
            hasDistance,
            distanceM,
            hasAngle,
            angleDeg)) {
      sendDuplicateCommand(existing);
    } else {
      sendJson(409, "{\"accepted\":false,\"reason\":\"COMMAND_ID_CONFLICT\"}");
    }
    return;
  }

  if (acceptedCommandIds.contains(commandId.c_str(), commandId.length())) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"STALE_COMMAND_ID\"}");
    return;
  }

  if (boundedFaultLatched) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOUNDED_FAULT_LATCHED\"}");
    return;
  }

  // A bounded request may follow fault acknowledgement only after the handler
  // has restored the controller from FAULT to READY.
  if (motionState == MotionState::FAULT || faultReason.length() != 0) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"CONTROLLER_NOT_READY\"}");
    return;
  }

  if (motionOrSquareIsBusy()) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BUSY\"}");
    return;
  }

  if (!uartRequestActive && WiFi.status() != WL_CONNECTED) {
    sendJson(503, "{\"accepted\":false,\"reason\":\"wifi\"}");
    return;
  }

  if (acceptedCommandIds.full()) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"COMMAND_ID_HISTORY_EXHAUSTED\"}");
    return;
  }

  const int8_t newIndex = reserveCommandRecord();
  if (newIndex < 0) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"COMMAND_HISTORY_FULL\"}");
    return;
  }
  // Full and duplicate checks above make this insertion unconditional.
  acceptedCommandIds.remember(commandId.c_str(), commandId.length());

  CommandRecord &command = commandHistory[newIndex];
  command.commandId = commandId;
  command.endpoint = endpoint;
  command.hasDistance = hasDistance;
  command.distanceM = distanceM;
  command.hasAngle = hasAngle;
  command.angleDeg = angleDeg;
  command.state = CommandState::ACCEPTED;

  requestedDirection = direction;
  requestedTargetDistanceM = hasDistance
      ? distanceM
      : TURN_EFFECTIVE_TRACK_WIDTH_M * (angleDeg * PI / 180.0f) * 0.5f;
  requestedTimeoutMs = hasDistance
      ? BOUNDED_FORWARD_TIMEOUT_MS
      : BOUNDED_TURN_TIMEOUT_MS;
  requestedTurnUsesEffectiveTrack = !hasDistance;
  requestedTurnAngleRad = hasAngle ? angleDeg * PI / 180.0f : 0.0f;
  configureBoundedCommand(
      command,
      direction,
      requestedTargetDistanceM,
      requestedTimeoutMs
  );
  activeCommandIndex = newIndex;
  startRequested = true;
  motionOwnedByUart = uartRequestActive;

  String body = "{\"accepted\":true,\"command_id\":\"";
  body += commandId;
  body += "\",\"command_state\":\"ACCEPTED\"}";
  sendJson(202, body);
}

void handleMoveForward()
{
  if (!hasExactlyArguments(
          "boot_session_id", "command_id", "distance_m")) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_ARGUMENTS\"}");
    return;
  }

  float distanceM = 0.0f;
  if (!parseFiniteFloatStrict(server.arg("distance_m"), distanceM) ||
      distanceM < BOUNDED_FORWARD_MIN_DISTANCE_M ||
      distanceM > BOUNDED_FORWARD_MAX_DISTANCE_M) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_DISTANCE_M\"}");
    return;
  }

  queueBoundedMotionRequest(
      "/move-forward",
      MotionDirection::FORWARD,
      server.arg("boot_session_id"),
      server.arg("command_id"),
      true,
      distanceM,
      false,
      0.0f
  );
}

bool parseUint32Strict(const String &text, uint32_t &value)
{
  if (text.length() == 0 || text.length() > 10) return false;
  uint64_t parsed = 0;
  for (size_t i = 0; i < text.length(); ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    parsed = parsed * 10 + static_cast<uint8_t>(text[i] - '0');
    if (parsed > UINT32_MAX) return false;
  }
  value = static_cast<uint32_t>(parsed);
  return true;
}

void handleMoveForwardSteered()
{
  if (!hasExactlyArguments(
          "boot_session_id", "command_id", "distance_m")) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_ARGUMENTS\"}");
    return;
  }
  float distanceM = 0.0f;
  if (!parseFiniteFloatStrict(server.arg("distance_m"), distanceM) ||
      distanceM < BOUNDED_FORWARD_MIN_DISTANCE_M ||
      distanceM > STEERED_FORWARD_MAX_DISTANCE_M) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_DISTANCE_M\"}");
    return;
  }
  queueBoundedMotionRequest(
      "/move-forward-steered", MotionDirection::FORWARD,
      server.arg("boot_session_id"), server.arg("command_id"),
      true, distanceM, false, 0.0f
  );
}

bool parseShadowTransition(const String &boot, const String &id,
                           const String &seqText, uint32_t &seq)
{
  if (boot != bootSessionId) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOOT_SESSION_MISMATCH\"}");
    return false;
  }
  if (!commandIdIsValid(id) || !parseUint32Strict(seqText, seq) || seq == 0) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_SHADOW_ARGUMENTS\"}");
    return false;
  }
  return true;
}

void sendShadowResponse(int code, const char* operation, uint32_t seq,
                        bool duplicate)
{
  String body = "{\"accepted\":";
  body += duplicate ? "false" : "true";
  body += ",\"duplicate\":";
  body += duplicate ? "true" : "false";
  body += ",\"operation\":\"";
  body += operation;
  body += "\",\"transition_seq\":";
  body += String(seq);
  body += "}";
  sendJson(code, body);
}

void handleShadowStart(const String &boot, const String &id,
                       const String &seqText, const String &distanceText,
                       const String &biasText)
{
  uint32_t seq = 0;
  float distance = 0.0f;
  if (!parseShadowTransition(boot, id, seqText, seq)) return;
  if (!parseFiniteFloatStrict(distanceText, distance) ||
      distance < BOUNDED_FORWARD_MIN_DISTANCE_M ||
      distance > SHADOW_SEGMENT_MAX_M) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_SEGMENT_DISTANCE\"}");
    return;
  }
  float biasFloat = 0.0f;
  if (!parseFiniteFloatStrict(biasText, biasFloat) ||
      biasFloat < -20.0f || biasFloat > 20.0f ||
      biasFloat != truncf(biasFloat)) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_INITIAL_STEER_BIAS\"}");
    return;
  }
  const int initialBias = static_cast<int>(biasFloat);

  const int8_t index = findCommand(id);
  if (index >= 0) {
    const CommandRecord &record = commandHistory[index];
    if (record.endpoint == "/shadow-forward" &&
        record.shadowTransitionSeq == seq &&
        record.shadowLastOperation == "START" &&
        record.shadowLastBiasPwm == initialBias &&
        fabsf(record.shadowLastDistanceM - distance) < 0.000001f) {
      sendShadowResponse(200, "START", seq, true);
    } else {
      sendJson(409, "{\"accepted\":false,\"reason\":\"COMMAND_ID_CONFLICT\"}");
    }
    return;
  }
  if (seq != 1) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"INVALID_FIRST_SEQUENCE\"}");
    return;
  }
  queueBoundedMotionRequest("/shadow-forward", MotionDirection::FORWARD,
      boot, id, true, distance, false, 0.0f);
  CommandRecord* command = activeCommand();
  if (command != nullptr && command->commandId == id &&
      command->endpoint == "/shadow-forward") {
    shadowPauseReason = "";
    shadowTurnResult = "NONE";
    command->shadowTransitionSeq = seq;
    command->shadowLastOperation = "START";
    command->shadowLastDistanceM = distance;
    command->shadowSegmentsStarted = 1;
    command->steerBiasPwm = initialBias;
    command->shadowLastBiasPwm = initialBias;
  }
}

void handleShadowPause(const String &boot, const String &id,
                       const String &seqText)
{
  uint32_t seq = 0;
  if (!parseShadowTransition(boot, id, seqText, seq)) return;
  CommandRecord* command = activeCommand();
  if (command == nullptr || command->endpoint != "/shadow-forward" ||
      command->commandId != id) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"NO_ACTIVE_SHADOW\"}");
    return;
  }
  if (seq == command->shadowTransitionSeq &&
      command->shadowLastOperation == "PAUSE") {
    // An idempotent PAUSE must not leave a queued motor start.
    startRequested = false;
    sendShadowResponse(200, "PAUSE", seq, true);
    return;
  }
  if (seq <= command->shadowTransitionSeq || boundedFaultLatched ||
      steeredSafetyLatched.load() ||
      (remoteStop.pending && !shadowPausePending)) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_TRANSITION_CONFLICT\"}");
    return;
  }
  if (motionState != MotionState::PAUSED &&
      !motionIsActive() && !startRequested) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_NOT_MOVING\"}");
    return;
  }
  if (motionState == MotionState::PAUSED &&
      (rightPwm != 0 || leftPwm != 0)) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_PAUSE_OUTPUT_NOT_ZERO\"}");
    return;
  }
  command->shadowTransitionSeq = seq;
  command->shadowLastOperation = "PAUSE";

  // PAUSE cancels any queued motion, including a deferred RESUME
  // while the controller is already in PAUSED state.
  startRequested = false;

  if (shadowTurnActive) {
    shadowTurnActive = false;
    shadowTurnResult = "INTERRUPTED";
    startRequested = false;
  }
  if (remoteStop.pending && shadowPausePending) {
    sendShadowResponse(202, "PAUSE", seq, false);
    return;
  }
  if (motionState == MotionState::PAUSED) {
    sendShadowResponse(200, "PAUSE", seq, false);
    return;
  }
  // Cut directed output before replying. The brake observer owns settling.
  steeredSafetyActive.store(false);
  startRequested = false;
  stopRequested = false;
  shadowPausePending = true;
  shadowPauseReason = "HOST_REQUEST";
  brakeMotors();
  int32_t right, left;
  readMotionCounts(right, left);
  remoteStop.begin(millis(), right, left);
  motionState = MotionState::BRAKING;
  setActiveCommandState(CommandState::BRAKING);
  sendShadowResponse(202, "PAUSE", seq, false);
}

void handleStop();

void handleShadowStop(const String &boot, const String &id,
                      const String &seqText)
{
  uint32_t seq = 0;
  if (!parseShadowTransition(boot, id, seqText, seq)) return;
  CommandRecord* command = activeCommand();
  if (command == nullptr || command->endpoint != "/shadow-forward" ||
      command->commandId != id || seq <= command->shadowTransitionSeq) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_STOP_CONFLICT\"}");
    return;
  }
  command->shadowTransitionSeq = seq;
  command->shadowLastOperation = "STOP";
  handleStop();
}

void handleShadowResume(const String &boot, const String &id,
                        const String &seqText, const String &distanceText,
                        const String &biasText)
{
  uint32_t seq = 0;
  float distance = 0.0f;
  if (!parseShadowTransition(boot, id, seqText, seq)) return;
  if (!parseFiniteFloatStrict(distanceText, distance) ||
      distance < BOUNDED_FORWARD_MIN_DISTANCE_M ||
      distance > SHADOW_SEGMENT_MAX_M) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_SEGMENT_DISTANCE\"}");
    return;
  }
  float biasFloat = 0.0f;
  if (!parseFiniteFloatStrict(biasText, biasFloat) ||
      biasFloat < -20.0f || biasFloat > 20.0f ||
      biasFloat != truncf(biasFloat)) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_INITIAL_STEER_BIAS\"}");
    return;
  }
  const int initialBias = static_cast<int>(biasFloat);

  CommandRecord* command = activeCommand();
  if (command == nullptr || command->endpoint != "/shadow-forward" ||
      command->commandId != id) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"NO_ACTIVE_SHADOW\"}");
    return;
  }
  if (seq == command->shadowTransitionSeq &&
      command->shadowLastOperation == "RESUME" &&
      command->shadowLastBiasPwm == initialBias &&
      fabsf(command->shadowLastDistanceM - distance) < 0.000001f) {
    sendShadowResponse(200, "RESUME", seq, true);
    return;
  }
  if (seq <= command->shadowTransitionSeq ||
      motionState != MotionState::PAUSED || remoteStop.pending ||
      rightPwm != 0 || leftPwm != 0 || boundedFaultLatched ||
      steeredSafetyLatched.load() || faultReason.length() != 0) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_NOT_PAUSED_OR_FAULT\"}");
    return;
  }
  requestedDirection = MotionDirection::FORWARD;
  requestedTargetDistanceM = distance;
  requestedTimeoutMs = BOUNDED_FORWARD_TIMEOUT_MS;
  requestedTurnUsesEffectiveTrack = false;
  requestedTurnAngleRad = 0.0f;
  configureBoundedCommand(*command, requestedDirection, distance,
                          requestedTimeoutMs);
  command->hasDistance = true;
  command->hasAngle = false;
  command->distanceM = distance;
  command->angleDeg = 0.0f;
  command->shadowTransitionSeq = seq;
  command->shadowLastOperation = "RESUME";
  command->shadowLastDistanceM = distance;
  shadowTurnResult = "NONE";
  command->steerBiasPwm = initialBias;
  command->shadowLastBiasPwm = initialBias;
  command->shadowSegmentsStarted++;
  shadowPauseReason = "";
  setActiveCommandState(CommandState::ACCEPTED);
  startRequested = true;
  sendShadowResponse(202, "RESUME", seq, false);
}

// Versioned SHADOW in-place turn. Reuses the bounded 1..10 degree encoder
// controller without creating a second command ID or dropping the RGB track.
// TURN is accepted only from an electrically stopped PAUSED session.
void handleShadowTurn(const String &boot, const String &id,
                      const String &seqText, const String &directionText,
                      const String &angleText)
{
  uint32_t seq = 0;
  float angleDeg = 0.0f;
  if (!parseShadowTransition(boot, id, seqText, seq)) return;
  if ((directionText != "LEFT" && directionText != "RIGHT") ||
      !parseFiniteFloatStrict(angleText, angleDeg) ||
      angleDeg < BOUNDED_TURN_MIN_ANGLE_DEG ||
      angleDeg > BOUNDED_TURN_MAX_ANGLE_DEG) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_SHADOW_TURN\"}");
    return;
  }

  CommandRecord* command = activeCommand();
  if (command == nullptr || command->endpoint != "/shadow-forward" ||
      command->commandId != id) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"NO_ACTIVE_SHADOW\"}");
    return;
  }
  if (seq == command->shadowTransitionSeq &&
      command->shadowLastOperation == "TURN" &&
      command->shadowLastTurnDirection == directionText &&
      fabsf(command->shadowLastTurnAngleDeg - angleDeg) < 0.000001f) {
    sendShadowResponse(200, "TURN", seq, true);
    return;
  }
  if (seq != command->shadowTransitionSeq + 1 ||
      motionState != MotionState::PAUSED || remoteStop.pending ||
      startRequested || motionIsActive() || shadowTurnActive ||
      rightPwm != 0 || leftPwm != 0 || boundedFaultLatched ||
      steeredSafetyLatched.load() || faultReason.length() != 0) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"SHADOW_TURN_NOT_PAUSED_OR_FAULT\"}");
    return;
  }

  requestedDirection = directionText == "RIGHT"
      ? MotionDirection::TURN_RIGHT : MotionDirection::TURN_LEFT;
  requestedTargetDistanceM =
      TURN_EFFECTIVE_TRACK_WIDTH_M * (angleDeg * PI / 180.0f) * 0.5f;
  requestedTimeoutMs = BOUNDED_TURN_TIMEOUT_MS;
  requestedTurnUsesEffectiveTrack = true;
  requestedTurnAngleRad = angleDeg * PI / 180.0f;
  configureBoundedCommand(*command, requestedDirection,
                          requestedTargetDistanceM, requestedTimeoutMs);
  command->hasDistance = false;
  command->hasAngle = true;
  command->angleDeg = angleDeg;
  command->shadowTransitionSeq = seq;
  command->shadowLastOperation = "TURN";
  command->shadowLastTurnDirection = directionText;
  command->shadowLastTurnAngleDeg = angleDeg;
  command->shadowTurnsStarted++;
  shadowTurnActive = true;
  shadowTurnResult = "RUNNING";
  shadowPauseReason = "";
  setActiveCommandState(CommandState::ACCEPTED);
  startRequested = true;
  sendShadowResponse(202, "TURN", seq, false);
}

void applySteerUpdateValues(
    const String &requestBootId,
    const String &requestCommandId,
    const String &requestSeq,
    const String &requestBias)
{
  if (requestBootId != bootSessionId) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOOT_SESSION_MISMATCH\"}");
    return;
  }
  CommandRecord* command = activeCommand();
  if (!activeSteeredForward || command == nullptr ||
      (command->endpoint != "/move-forward-steered" &&
       command->endpoint != "/shadow-forward") ||
      command->commandId != requestCommandId ||
      !motionIsActive() ||
      (motionState != MotionState::STARTING &&
       motionState != MotionState::DRIVING)) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"NO_MATCHING_ACTIVE_STEERED_FORWARD\"}");
    return;
  }
  uint32_t seq = 0;
  float biasFloat = 0.0f;
  if (!parseUint32Strict(requestSeq, seq) ||
      seq == 0 || seq <= command->steerUpdateSeq ||
      !parseFiniteFloatStrict(requestBias, biasFloat) ||
      biasFloat < -MAX_STEER_BIAS_PWM ||
      biasFloat > MAX_STEER_BIAS_PWM ||
      roundf(biasFloat) != biasFloat) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_STEER_UPDATE\"}");
    return;
  }
  if (motionState == MotionState::STARTING && biasFloat != 0.0f) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"STEER_ONLY_AFTER_DRIVE_STARTED\"}");
    return;
  }
  command->steerUpdateSeq = seq;
  command->steerUpdateCount++;
  command->steerBiasPwm = static_cast<int>(biasFloat);
  steerLastUpdateMs = millis();
  String body = "{\"accepted\":true,\"command_id\":\"";
  body += command->commandId;
  body += "\",\"seq\":";
  body += String(seq);
  body += ",\"bias_pwm\":";
  body += String(command->steerBiasPwm);
  body += "}";
  sendJson(200, body);
}

void handleSteerUpdate()
{
  if (server.args() != 4 ||
      !server.hasArg("boot_session_id") ||
      !server.hasArg("command_id") ||
      !server.hasArg("seq") ||
      !server.hasArg("bias_pwm")) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_ARGUMENTS\"}");
    return;
  }
  applySteerUpdateValues(
      server.arg("boot_session_id"), server.arg("command_id"),
      server.arg("seq"), server.arg("bias_pwm"));
}

void handleTurnRequest(MotionDirection direction, const String &endpoint)
{
  if (server.args() == 0) {
    queueLegacyMotionRequest(direction);
    return;
  }

  if (!hasExactlyArguments(
          "boot_session_id", "command_id", "angle_deg")) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_ARGUMENTS\"}");
    return;
  }

  float angleDeg = 0.0f;
  if (!parseFiniteFloatStrict(server.arg("angle_deg"), angleDeg) ||
      angleDeg < BOUNDED_TURN_MIN_ANGLE_DEG ||
      angleDeg > BOUNDED_TURN_MAX_ANGLE_DEG) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_ANGLE_DEG\"}");
    return;
  }

  queueBoundedMotionRequest(
      endpoint,
      direction,
      server.arg("boot_session_id"),
      server.arg("command_id"),
      false,
      0.0f,
      true,
      angleDeg
  );
}

void handleTurnLeft()
{
  handleTurnRequest(MotionDirection::TURN_LEFT, "/turn-left");
}

void handleTurnRight()
{
  handleTurnRequest(MotionDirection::TURN_RIGHT, "/turn-right");
}

void handleSquare()
{
  if (boundedFaultLatched) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOUNDED_FAULT_LATCHED\"}");
    return;
  }

  if (motionIsActive() || startRequested ||
      squareIsActive() || squareRequested) {
    server.send(
        409,
        "application/json",
        "{\"accepted\":false,\"reason\":\"busy\"}"
    );
    return;
  }

  if (WiFi.status() != WL_CONNECTED) {
    server.send(
        503,
        "application/json",
        "{\"accepted\":false,\"reason\":\"wifi\"}"
    );
    return;
  }

  squareRequested = true;

  server.send(
      202,
      "application/json",
      "{\"accepted\":true,\"sequence\":\"square\"}"
  );
}

void handleStop()
{
  xSemaphoreTake(continuousMutex, portMAX_DELAY);
  continuous.priorityStop(continuousNowMs());
  const bool continuousStop = continuousOwnsMotors.load();
  if (continuousStop) applyContinuousOutputs(false);
#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
  if (continuousStop) tractionTrace.capture(esp_timer_get_time(), continuous, continuousApplied);
#endif
  xSemaphoreGive(continuousMutex);
  if (continuousStop) {
    sendJson(202, "{\"accepted\":true,\"stopped\":false,\"basis\":\"CONTINUOUS_STOP_REQUEST\"}");
    return;
  }
  shadowPausePending = false;  // STOP is always terminal, including from PAUSED.
  shadowTurnGuardActive.store(false);
  shadowTurnActive = false;
  if (shadowTurnResult == "RUNNING") shadowTurnResult = "INTERRUPTED";
  steeredSafetyActive.store(false);
  const bool needsObservation = remoteStop.pending || motionIsActive() ||
      startRequested || squareRequested || squareIsActive() || activeCommand() != nullptr;
  startRequested = false;
  squareRequested = false;
  stopRequested = false;
  if (squareIsActive()) failSquareSequence("REMOTE_STOP");

  if (needsObservation) {
    // Engage brake before returning; HTTP acceptance is not physical completion.
    brakeMotors();
    if (!remoteStop.pending) {
      int32_t right, left;
      readMotionCounts(right, left);
      remoteStop.begin(millis(), right, left);
      rightCountAtStop = right;
      leftCountAtStop = left;
      CommandRecord* command = activeCommand();
      if (command != nullptr) {
        command->rightCountAtBrakeStart = right;
        command->leftCountAtBrakeStart = left;
        command->stopMode = BoundedStopMode::ACTIVE_BRAKE;
      }
      motionState = MotionState::BRAKING;
      setActiveCommandState(CommandState::BRAKING);
    }
    sendJson(202, "{\"accepted\":true,\"stopped\":false,\"stop_pending\":true}");
    return;
  }
  stopMotors();
  sendJson(200,
      "{\"accepted\":true,\"stopped\":true,\"stop_pending\":false,\"basis\":\"NO_ACTIVE_MOTION\"}");
}

void handleAckFault()
{
  if (remoteStop.pending) {
    brakeMotors();
    sendJson(409, "{\"acknowledged\":false,\"reason\":\"STOP_OBSERVATION_PENDING\"}");
    return;
  }
  if (!boundedFaultLatched) {
    sendJson(409, "{\"acknowledged\":false,\"reason\":\"NO_BOUNDED_FAULT\"}");
    return;
  }

  // Assert the safe electrical output first. Recovery is only allowed when
  // there is no active bounded command, no active square sequence, and the
  // controller still represents the terminal bounded fault being acknowledged.
  stopMotors();
  if (activeBoundedMotion || activeCommand() != nullptr ||
      motionOrSquareIsBusy() || rightPwm != 0 || leftPwm != 0) {
    sendJson(409, "{\"acknowledged\":false,\"reason\":\"MOTION_NOT_STOPPED\"}");
    return;
  }

  if (motionState != MotionState::FAULT || faultReason.length() == 0) {
    sendJson(409, "{\"acknowledged\":false,\"reason\":\"RECOVERY_STATE_INVALID\"}");
    return;
  }

  // Keep command-history diagnostics, the session ID, and the idempotency
  // ledger intact. Only the current fault state is acknowledged and cleared.
  const String previousReason = boundedFaultReason;
  // The old snapshot remains readable until the next fault capture.
  newFaultEpisodePending = true;
  boundedFaultLatched = false;
  boundedFaultReason = "";
  faultReason = "";
  motionState = MotionState::READY;
  steeredSafetyLatched.store(false);
  steeredSafetyReason.store(0);

  String body = "{\"acknowledged\":true,\"previous_fault_reason\":\"";
  body += previousReason;
  body += "\"}";
  sendJson(200, body);
}

void handleStatus()
{
  server.send(
      200,
      "application/json",
      buildStatusJson()
  );
}

// ---------------------------------------------------------------------------
// Wi-Fi and Arduino lifecycle
// ---------------------------------------------------------------------------

void connectWiFi()
{
  stopMotors();
  // UART-only build: never initialize the Wi-Fi or lwIP stack.
  Serial.println("UART_ONLY_NETWORK_NOT_STARTED");
}

// UART2 framing: @1|request-id|operation|arguments|CRC16 followed by newline.
// The CRC covers every byte before the final '|'. Bad frames are silent.
uint16_t uartCrc16(const String &text)
{
  uint16_t crc = 0xffff;
  for (size_t i = 0; i < text.length(); ++i) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(text[i])) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit)
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

String uartHex16(uint16_t value)
{
  char text[5];
  snprintf(text, sizeof(text), "%04X", value);
  return String(text);
}

bool uartHexIdValid(const String &value, size_t length)
{
  if (value.length() != length) return false;
  for (size_t i = 0; i < length; ++i) {
    const char c = value[i];
    if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) return false;
  }
  return true;
}

void sendUartReply(int status, const String &body)
{
  String frame = "@1|" + uartRequestId + "|" + String(status) + "|" + body;
  Serial2.print(frame);
  Serial2.print('|');
  Serial2.println(uartHex16(uartCrc16(frame)));
}

void appendUartJsonStringOrNull(String &json, const String *value)
{
  if (value == nullptr) json += "null";
  else { json += '"'; json += *value; json += '"'; }
}

void handleFaultDiagnostics()
{
  const CommandRecord* last = lastCommand();

  // Terminal evidence is usable only for the same faulting command.
  const bool snapshotMatchesLast =
      boundedFaultSnapshot.valid &&
      boundedFaultLatched &&
      motionState == MotionState::FAULT &&
      boundedFaultSnapshot.bootSessionId == bootSessionId &&
      last != nullptr &&
      last->state == CommandState::FAULT &&
      last->commandId == boundedFaultSnapshot.commandId;

  String json;
  json.reserve(320);
  json = "{\"diagnostics_version\":\"v1\",\"boot_session_id\":\"";
  json += bootSessionId;
  json += "\",\"controller_state\":\"";
  json += stateName();
  json += "\",\"command_id\":";
  appendUartJsonStringOrNull(
      json, last == nullptr ? nullptr : &last->commandId);
  json += ",\"command_state\":";
  if (last == nullptr) json += "null";
  else {
    json += '"';
    json += commandStateName(last->state);
    json += '"';
  }
  json += ",\"fault_latched\":";
  json += boundedFaultLatched ? "true" : "false";
  json += ",\"fault_reason\":";
  appendUartJsonStringOrNull(
      json, boundedFaultReason.length() ? &boundedFaultReason : nullptr);
  json += ",\"snapshot_valid\":";
  json += boundedFaultSnapshot.valid ? "true" : "false";

  if (boundedFaultSnapshot.valid) {
    json += ",\"snapshot_boot_session_id\":";
    appendUartJsonStringOrNull(
        json, &boundedFaultSnapshot.bootSessionId);
    json += ",\"snapshot_command_id\":";
    appendUartJsonStringOrNull(
        json, &boundedFaultSnapshot.commandId);
    json += ",\"fault_trigger\":";
    appendUartJsonStringOrNull(
        json, &boundedFaultSnapshot.trigger);
    json += ",\"snapshot_fault_reason\":";
    appendUartJsonStringOrNull(
        json, &boundedFaultSnapshot.reason);
    json += ",\"triggered_at_ms\":";
    json += String(boundedFaultSnapshot.triggeredAtMs);
    json += ",\"right_count_at_fault\":";
    json += String(boundedFaultSnapshot.rightCountAtFault);
    json += ",\"left_count_at_fault\":";
    json += String(boundedFaultSnapshot.leftCountAtFault);
    json += ",\"right_target_counts\":";
    json += String(boundedFaultSnapshot.rightTargetCounts);
    json += ",\"left_target_counts\":";
    json += String(boundedFaultSnapshot.leftTargetCounts);
    json += ",\"right_limit_counts\":";
    json += String(boundedFaultSnapshot.rightLimitCounts);
    json += ",\"left_limit_counts\":";
    json += String(boundedFaultSnapshot.leftLimitCounts);
  }

  json += ",\"snapshot_matches_last_fault\":";
  json += snapshotMatchesLast ? "true" : "false";

  if (snapshotMatchesLast) {
    json += ",\"right_count_at_brake\":";
    json += String(last->rightCountAtBrakeStart);
    json += ",\"left_count_at_brake\":";
    json += String(last->leftCountAtBrakeStart);
    json += ",\"right_final_count\":";
    json += String(last->rightFinalCount);
    json += ",\"left_final_count\":";
    json += String(last->leftFinalCount);
    json += ",\"right_overshoot_counts\":";
    json += String(last->rightOvershootCounts);
    json += ",\"left_overshoot_counts\":";
    json += String(last->leftOvershootCounts);
  }

  // Copy a coherent diagnostic record. Never serialize under the spinlock.
  uint32_t turnGeneration = 0;
  uint32_t publishedGeneration = 0;
  int turnBrakeTrigger = 0;
  int32_t turnBrakeRight = 0;
  int32_t turnBrakeLeft = 0;
  uint32_t turnBrakeElapsedMs = 0;
  ShadowTurnBrakeTrace turnBrakeTrace{};

  portENTER_CRITICAL(&shadowTurnDiagnosticMux);
  turnGeneration = shadowTurnGuardGeneration.load();
  publishedGeneration = shadowTurnBrakePublishedGeneration.load();
  turnBrakeTrigger = shadowTurnBrakeTrigger.load();
  turnBrakeRight = shadowTurnRightCountAtBrakeRequest.load();
  turnBrakeLeft = shadowTurnLeftCountAtBrakeRequest.load();
  turnBrakeElapsedMs = shadowTurnBrakeRequestElapsedMs.load();
  turnBrakeTrace = shadowTurnBrakeTrace;
  portEXIT_CRITICAL(&shadowTurnDiagnosticMux);

  const bool turnBrakeValid =
      turnGeneration != 0 &&
      publishedGeneration == turnGeneration &&
      turnBrakeTrigger >= 1 && turnBrakeTrigger <= 3;

  const bool turnBrakeMatchesFault =
      snapshotMatchesLast &&
      boundedFaultSnapshot.shadowTurnGeneration != 0 &&
      turnBrakeValid &&
      boundedFaultSnapshot.shadowTurnGeneration == turnGeneration;

  json += ",\"shadow_turn_brake_matches_fault\":";
  json += turnBrakeMatchesFault ? "true" : "false";
  json += ",\"fault_shadow_turn_generation\":";
  json += String(boundedFaultSnapshot.valid
      ? boundedFaultSnapshot.shadowTurnGeneration : 0);

  json += ",\"shadow_turn_brake_valid\":";
  json += turnBrakeValid ? "true" : "false";
  json += ",\"shadow_turn_generation\":";
  json += String(turnGeneration);
  json += ",\"shadow_turn_brake_published_generation\":";
  json += String(publishedGeneration);

  if (turnBrakeValid) {
    json += ",\"shadow_turn_brake_trigger\":\"";
    json += turnBrakeTrigger == 1 ? "NEAR_TARGET" :
            turnBrakeTrigger == 2 ? "TIME_BUDGET_EXPIRED" :
                                    "BOTH_CONDITIONS";
    json += "\"";
    json += ",\"shadow_turn_right_count_at_brake_request\":";
    json += String(turnBrakeRight);
    json += ",\"shadow_turn_left_count_at_brake_request\":";
    json += String(turnBrakeLeft);
    json += ",\"shadow_turn_brake_request_elapsed_ms\":";
    json += String(turnBrakeElapsedMs);
    // Diagnostic extension only. Timestamp marks the end of software
    // analogWrite calls; it does not confirm H-bridge pin transitions.
    json += ",\"shadow_turn_brake_timing_version\":\"v1\"";
    json += ",\"shadow_turn_request_to_lock_us\":";
    json += String(brakeTimingElapsedUs(
        turnBrakeTrace.requestSampledUs,
        turnBrakeTrace.mutexAcquiredUs));
    json += ",\"shadow_turn_lock_to_write_us\":";
    json += String(brakeTimingElapsedUs(
        turnBrakeTrace.mutexAcquiredUs,
        turnBrakeTrace.outputCommandsIssuedUs));
    json += ",\"shadow_turn_request_to_write_us\":";
    json += String(brakeTimingElapsedUs(
        turnBrakeTrace.requestSampledUs,
        turnBrakeTrace.outputCommandsIssuedUs));
    json += ",\"shadow_turn_right_count_at_write\":";
    json += String(turnBrakeTrace.rightCountAtOutputCommands);
    json += ",\"shadow_turn_left_count_at_write\":";
    json += String(turnBrakeTrace.leftCountAtOutputCommands);
  }

  json += '}';

  sendJson(200, json);
}

String buildUartStatus()
{
  CommandRecord *active = activeCommand();
  CommandRecord *last = lastCommand();
  noInterrupts();
  const int32_t rightEncoderRaw = rightRawCount;
  const int32_t leftEncoderRaw = leftRawCount;
  interrupts();
  String json;
  json.reserve(650);
  json = "{\"firmware\":\"";
  json += FIRMWARE_ID;
  json += "\",\"firmware_build_id\":\"";
  json += FIRMWARE_BUILD_ID;
  json += "\",\"motion_api_version\":\"v2_bounded_motion_api\"";
  json += ",\"steering_api_version\":\"v1_active_forward_pwm_bias\"";
  json += ",\"shadow_api_version\":\"v2_paused_edge_turn\"";
  json += ",\"shadow_turn_fast_brake_requested\":";
  json += shadowTurnGuardBrakeRequested.load() ? "true" : "false";
  json += ",\"short_forward_brake_requested\":";
  json += steeredShortBrakeRequested.load() ? "true" : "false";
  json += ",\"short_forward_brake_trigger_counts\":";
  json += String(steeredShortBrakeTriggerSum.load());
  json += ",\"short_forward_brake_threshold_counts\":";
  json += String(steeredShortBrakeCenterSum.load());
  json += ",\"short_forward_brake_trigger_elapsed_ms\":";
  json += String(steeredShortBrakeTriggerElapsedMs.load());
  json += ",\"boot_session_id\":\"";
  json += bootSessionId;
  json += "\",\"state\":\"";
  json += stateName();
  json += "\",\"active_command_id\":";
  appendUartJsonStringOrNull(json, active == nullptr ? nullptr : &active->commandId);
  json += ",\"shadow_transition_seq\":";
  const CommandRecord* shadowRecord = active != nullptr ? active : last;
  if (shadowRecord != nullptr && shadowRecord->endpoint == "/shadow-forward") {
    json += String(shadowRecord->shadowTransitionSeq);
  } else {
    json += "null";
  }
  json += ",\"shadow_turns_started\":";
  json += String(active != nullptr && active->endpoint == "/shadow-forward"
                     ? active->shadowTurnsStarted : 0);
  json += ",\"shadow_turn_result\":\"";
  json += shadowTurnResult;
  json += "\"";
  json += ",\"shadow_segments_started\":";
  json += String(active != nullptr && active->endpoint == "/shadow-forward"
                     ? active->shadowSegmentsStarted : 0);
  json += ",\"shadow_pause_reason\":";
  appendUartJsonStringOrNull(json,
      active != nullptr && active->endpoint == "/shadow-forward" &&
      shadowPauseReason.length() ? &shadowPauseReason : nullptr);
  json += ",\"last_command_id\":";
  appendUartJsonStringOrNull(json, last == nullptr ? nullptr : &last->commandId);
  json += ",\"last_command_state\":";
  if (last == nullptr) json += "null";
  else { json += '"'; json += commandStateName(last->state); json += '"'; }
  json += ",\"bounded_fault_latched\":";
  json += boundedFaultLatched ? "true" : "false";
  json += ",\"bounded_fault_reason\":";
  appendUartJsonStringOrNull(json, boundedFaultReason.length() ? &boundedFaultReason : nullptr);
  json += ",\"steered_safety_latched\":";
  json += steeredSafetyLatched.load() ? "true" : "false";
  json += ",\"remote_stop_pending\":";
  json += remoteStop.pending ? "true" : "false";
  json += ",\"square_state\":\"";
  json += squareStateName();
  json += '"';
  json += ",\"fault\":";
  appendUartJsonStringOrNull(json, faultReason.length() ? &faultReason : nullptr);
  json += ",\"right_pwm\":" + String(rightPwm);
  json += ",\"left_pwm\":" + String(leftPwm);
  json += ",\"right_distance_m\":" + String(rightDistanceM, 4);
  json += ",\"left_distance_m\":" + String(leftDistanceM, 4);
  json += ",\"average_distance_m\":" + String(averageDistanceM, 4);
  json += ",\"heading_rad\":" + String(headingRad, 4);
  json += ",\"right_encoder_raw_count\":" + String(rightEncoderRaw);
  json += ",\"left_encoder_raw_count\":" + String(leftEncoderRaw);
  json += ",\"last_steer_update_seq\":";
  if (last == nullptr) json += "null";
  else json += String(last->steerUpdateSeq);
  json += ",\"active_steer_update_seq\":";
  if (active == nullptr) json += "null";
  else json += String(active->steerUpdateSeq);
  json += ",\"last_steer_biased_drive_cycles\":";
  json += String(last == nullptr ? 0 : last->steerBiasedDriveCycles);
  json += ",\"last_steer_first_biased_drive_ms\":";
  json += String(last == nullptr ? 0 : last->steerFirstBiasedDriveMs);
  json += ",\"last_steer_brake_start_ms\":";
  json += String(last == nullptr ? 0 : last->steerBrakeStartMs);
  json += ",\"last_steer_right_pwm_sum\":";
  json += String(last == nullptr ? 0 : last->steerRightPwmSum);
  json += ",\"last_steer_left_pwm_sum\":";
  json += String(last == nullptr ? 0 : last->steerLeftPwmSum);
  json += ",\"last_steer_first_applied_bias_pwm\":";
  json += String(last == nullptr ? 0 : last->steerFirstAppliedBiasPwm);
  json += ",\"last_steer_last_applied_bias_pwm\":";
  json += String(last == nullptr ? 0 : last->steerLastAppliedBiasPwm);
  json += ",\"last_steer_right_count_at_first_biased_drive\":";
  json += String(last == nullptr ? 0 : last->steerRightCountAtFirstBiasedDrive);
  json += ",\"last_steer_left_count_at_first_biased_drive\":";
  json += String(last == nullptr ? 0 : last->steerLeftCountAtFirstBiasedDrive);
  json += ",\"last_steer_right_count_at_brake\":";
  json += String(last == nullptr ? 0 : last->rightCountAtBrakeStart);
  json += ",\"last_steer_left_count_at_brake\":";
  json += String(last == nullptr ? 0 : last->leftCountAtBrakeStart);
  json += ",\"last_steer_right_pwm_at_brake\":";
  json += String(last == nullptr ? 0 : last->steerRightPwmAtBrake);
  json += ",\"last_steer_left_pwm_at_brake\":";
  json += String(last == nullptr ? 0 : last->steerLeftPwmAtBrake);
  json += '}';
  return json;
}

// STATUS_COMPACT v1 is diagnostic/control telemetry only. It does not
// change motor state, motion timers, physical limits, or command idempotency.
// Keep STATUS as the full v8-compatible wire response.
String buildUartStatusCompact()
{
  CommandRecord *active = activeCommand();
  CommandRecord *last = lastCommand();
  const CommandRecord *shadowRecord = active != nullptr ? active : last;
  noInterrupts();
  const int32_t rightCount = rightRawCount;
  const int32_t leftCount = leftRawCount;
  interrupts();

  String json;
  json.reserve(450);
  json = "{\"_\":1,\"b\":\"";
  json += FIRMWARE_BUILD_ID;
  json += "\",\"v\":\"v2_paused_edge_turn\",\"i\":\"";
  json += bootSessionId;
  json += "\",\"s\":\"";
  json += stateName();
  json += "\",\"a\":";
  appendUartJsonStringOrNull(json, active == nullptr ? nullptr : &active->commandId);
  json += ",\"j\":";
  appendUartJsonStringOrNull(json, last == nullptr ? nullptr : &last->commandId);
  json += ",\"k\":";
  if (last == nullptr) {
    json += "null";
  } else {
    json += '"';
    json += commandStateName(last->state);
    json += '"';
  }
  json += ",\"q\":";
  if (shadowRecord != nullptr && shadowRecord->endpoint == "/shadow-forward") {
    json += String(shadowRecord->shadowTransitionSeq);
  } else {
    json += "null";
  }
  json += ",\"p\":";
  appendUartJsonStringOrNull(json,
      active != nullptr && active->endpoint == "/shadow-forward" &&
      shadowPauseReason.length() ? &shadowPauseReason : nullptr);
  json += ",\"t\":\"";
  json += shadowTurnResult;
  json += "\",\"n\":";
  json += String(active != nullptr && active->endpoint == "/shadow-forward"
                   ? active->shadowSegmentsStarted : 0);
  json += ",\"u\":";
  json += String(active != nullptr && active->endpoint == "/shadow-forward"
                   ? active->shadowTurnsStarted : 0);
  json += ",\"f\":";
  json += boundedFaultLatched ? "true" : "false";
  json += ",\"g\":";
  json += steeredSafetyLatched.load() ? "true" : "false";
  json += ",\"z\":";
  json += remoteStop.pending ? "true" : "false";
  json += ",\"e\":";
  appendUartJsonStringOrNull(json, faultReason.length() ? &faultReason : nullptr);
  json += ",\"y\":";
  appendUartJsonStringOrNull(json,
      boundedFaultReason.length() ? &boundedFaultReason : nullptr);
  json += ",\"r\":";
  json += String(rightPwm);
  json += ",\"l\":";
  json += String(leftPwm);
  json += ",\"h\":";
  json += String(headingRad, 4);
  json += ",\"x\":";
  json += String(rightCount);
  json += ",\"w\":";
  json += String(leftCount);
  json += ",\"d\":";
  json += String(rightDistanceM, 4);
  json += ",\"o\":";
  json += String(leftDistanceM, 4);
  json += ",\"m\":";
  json += String(averageDistanceM, 4);
  json += ",\"c\":";
  if (last == nullptr) json += "null";
  else json += String(last->steerUpdateSeq);
  json += ",\"A\":";
  if (active == nullptr) json += "null";
  else json += String(active->steerUpdateSeq);
  json += "}";
  return json;
}

bool sampleWheelEncoderTelemetry(WheelEncoderSample &sample)
{
  return wheelEncoderTelemetry.snapshot(esp_timer_get_time, sample);
}

const char* continuousEncoderState()
{
  using Mode = ContinuousWheelControl::Mode;
  switch (continuous.mode()) {
    case Mode::ARMED: return "DRIVING";
    case Mode::BRAKING: return "BRAKING";
    case Mode::COAST_SETTLING: return "COASTING";
    case Mode::FAULT: return "FAULT";
    case Mode::STOPPED: return "READY";
    case Mode::LEGACY: return stateName();
  }
  return "FAULT";
}

void sendContinuousStatus()
{
  xSemaphoreTake(continuousMutex, portMAX_DELAY);
  const auto controller = continuous;
  const auto applied = continuousApplied;
  const uint64_t now = continuousNowMs();
  xSemaphoreGive(continuousMutex);

  char body[1536];
  int length = snprintf(
      body, sizeof(body),
      "{\"version\":1,\"boot_session_id\":\"%.16s\",\"mode\":\"%s\","
      "\"epoch\":%" PRIu32 ",\"last_sequence\":%" PRIu32 ",\"device_ms\":\"%" PRIu64 "\","
      "\"deadline_ms\":\"%" PRIu64 "\",\"reason\":\"%s\","
      "\"continuous_drive_output_enabled\":%s,\"physical_stop_verified\":false,"
      "\"legacy_state\":\"%s\",\"bounded_fault_latched\":%s,\"steered_safety_latched\":%s,"
      "\"encoder_sample_valid\":%s,\"arm_ready\":%s,\"encoder_sample_us\":\"%" PRId64 "\","
      "\"right_target_ticks_s\":%" PRId32 ",\"left_target_ticks_s\":%" PRId32 ","
      "\"right_measured_ticks_s\":%.3f,\"left_measured_ticks_s\":%.3f,"
      "\"right_requested_pwm\":%d,\"left_requested_pwm\":%d,"
      "\"right_applied_mode\":\"%s\",\"left_applied_mode\":\"%s\","
      "\"right_applied_pwm\":%d,\"left_applied_pwm\":%d}",
      bootSessionId.c_str(), controller.modeName(), controller.epoch(), controller.sequence(), now,
      controller.deadline(), controller.reason(), CONTINUOUS_DRIVE_OUTPUT_ENABLED ? "true" : "false",
      stateName(), boundedFaultLatched ? "true" : "false", steeredSafetyLatched.load() ? "true" : "false",
      controller.ratesCurrent(now) ? "true" : "false", controller.armReady(now) ? "true" : "false",
      controller.sampleTimeUs(),
      controller.rightTarget(), controller.leftTarget(), controller.rightRate(), controller.leftRate(),
      controller.output().right.pwm, controller.output().left.pwm,
      continuousPinModeName(applied.right.mode), continuousPinModeName(applied.left.mode),
      applied.right.pwm, applied.left.pwm);
  if (length < 0 || length >= static_cast<int>(sizeof(body))) {
    sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
    return;
  }
  {
    const size_t remaining = sizeof(body) - static_cast<size_t>(length - 1);
    const int extra = snprintf(
        body + length - 1, remaining,
        ",\"direct_pwm_mode\":%s,\"right_direct_pwm\":%" PRId32
        ",\"left_direct_pwm\":%" PRId32 "}",
        controller.directPwm() ? "true" : "false",
        controller.rightDirectPwm(),
        controller.leftDirectPwm());

    if (extra < 0 || static_cast<size_t>(extra) >= remaining) {
      sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
      return;
    }
    length += extra - 1;
  }
  if (CONTINUOUS_DRIVE_OUTPUT_ENABLED && controller.mode() != ContinuousWheelControl::Mode::ARMED) {
    const size_t remaining = sizeof(body) - static_cast<size_t>(length - 1);
    const int extra = snprintf(body + length - 1, remaining, ",\"manual_recovery_v1\":true}");
    if (extra < 0 || static_cast<size_t>(extra) >= remaining) {
      sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
      return;
    }
    length += extra - 1;
  }
  const bool blocked = controller.blockedReason() &&
      controller.mode() != ContinuousWheelControl::Mode::FAULT;
  if (blocked) {
    const size_t remaining = sizeof(body) - static_cast<size_t>(length - 1);
    const int extra = snprintf(body + length - 1, remaining,
        ",\"blocked_reason\":\"%s\",\"blocked_epoch\":%" PRIu32 "}",
        controller.blockedReason(), controller.blockedEpoch());
    if (extra < 0 || static_cast<size_t>(extra) >= remaining) {
      sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
      return;
    }
    length += extra - 1;
  }
  if (blocked || controller.mode() == ContinuousWheelControl::Mode::FAULT) {
    // Preserve the measurements captured before clearing the wheel targets.
    const auto &fault = controller.faultSnapshot();
    const auto &r = fault.right;
    const auto &l = fault.left;
    const size_t remaining = sizeof(body) - static_cast<size_t>(length - 1);
    const int extra = snprintf(body + length - 1, remaining,
        ",\"fault_wheel\":\"%s\",\"fault_device_ms\":\"%" PRIu64 "\",\"fault_right\":{\"traction\":\"%s\","
        "\"recovering\":%s,\"last_drive_pwm\":%d,\"filtered_mps\":%.5f,\"no_progress_ms\":\"%" PRIu64 "\"},"
        "\"fault_left\":{\"traction\":\"%s\",\"recovering\":%s,\"last_drive_pwm\":%d,"
        "\"filtered_mps\":%.5f,\"no_progress_ms\":\"%" PRIu64 "\"}}",
        controller.faultWheel(), fault.device_ms, r.traction, r.recovering ? "true" : "false", r.last_drive_pwm,
        r.filtered_mps, r.no_progress_ms, l.traction, l.recovering ? "true" : "false",
        l.last_drive_pwm, l.filtered_mps, l.no_progress_ms);
    if (extra < 0 || static_cast<size_t>(extra) >= remaining) {
      sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
      return;
    }
  }
  if (controller.mode() == ContinuousWheelControl::Mode::FAULT &&
      strcmp(controller.reason(), "WHEEL_WRONG_DIRECTION") == 0) {
    const auto &r = controller.rightDirectionEvidence();
    const auto &l = controller.leftDirectionEvidence();
    const size_t used = strlen(body) - 1;
    const size_t remaining = sizeof(body) - used;
    const int extra = snprintf(body + used, remaining,
        ",\"direction_right\":[\"%s\",%d,%s,%" PRId32 "],"
        "\"direction_left\":[\"%s\",%d,%s,%" PRId32 "]}",
        continuousPinModeName(r.applied.mode), r.applied.pwm, r.mixed ? "true" : "false", r.ticks,
        continuousPinModeName(l.applied.mode), l.applied.pwm, l.mixed ? "true" : "false", l.ticks);
    if (extra < 0 || static_cast<size_t>(extra) >= remaining) {
      sendJson(500, "{\"reason\":\"CONTINUOUS_STATUS_FORMAT_ERROR\"}");
      return;
    }
  }
  sendJson(200, String(body));
}

bool parseContinuousTarget(const String &text, int32_t &value)
{
  const bool negative = text.startsWith("-");
  uint32_t magnitude = 0;
  if (!parseUint32Strict(negative ? text.substring(1) : text, magnitude) ||
      magnitude > static_cast<uint32_t>(ContinuousWheelControl::MAX_TARGET_TICKS_S)) return false;
  value = static_cast<int32_t>(magnitude) * (negative ? -1 : 1);
  return true;
}

bool parseContinuousDeadline(const String &text, uint64_t &deadline)
{
  if (text.length() == 0 || text.length() > 20) return false;
  deadline = 0;
  for (size_t i = 0; i < text.length(); ++i) {
    if (text[i] < '0' || text[i] > '9') return false;
    const auto digit = static_cast<uint8_t>(text[i] - '0');
    if (deadline > (UINT64_MAX - digit) / 10) return false;
    deadline = deadline * 10 + digit;
  }
  return true;
}

void handleContinuousRequest(const String (&fields)[9], uint8_t count)
{
  const bool enter = fields[2] == "CENTRY_V1";
  const bool arm = fields[2] == "CARM_V1";
  const bool manualRecovery = arm && count == 7 && fields[6] == "MANUAL_RECOVERY";
  const bool direct = fields[2] == "CPWM_DRIVE_V1";
  uint32_t epoch = 0, seq = 0;
  uint64_t deadline = 0;
  int32_t right = 0, left = 0;
  if (count != (enter || arm ? 6 : 9) && !manualRecovery) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_CONTINUOUS_ARGUMENTS\"}");
    return;
  }
  if (fields[3] != bootSessionId) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"BOOT_SESSION_MISMATCH\"}");
    return;
  }
  if (!parseUint32Strict(fields[4], epoch) || !parseContinuousDeadline(fields[5], deadline) ||
      (!enter && !arm && (!parseUint32Strict(fields[6], seq) ||
                         !parseContinuousTarget(fields[7], right) ||
                         !parseContinuousTarget(fields[8], left)))) {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_CONTINUOUS_ARGUMENTS\"}");
    return;
  }

  xSemaphoreTake(continuousMutex, portMAX_DELAY);
  const uint64_t now = continuousNowMs();
  bool accepted = false;
  const char *targetRefusal = "CONTINUOUS_INTERLOCK_OR_NOT_OWNED";
  if (enter) {
    if (!continuousOwnsMotors.load() && motionState == MotionState::READY &&
        !motionOrSquareIsBusy() && !stopRequested && !activeBoundedMotion && !shadowTurnActive &&
        !boundedFaultLatched && faultReason.length() == 0 &&
        rightPwm == 0 && leftPwm == 0 && continuousIndependentGuardsClear()) {
      accepted = continuous.enter(now, epoch, deadline);
      if (accepted) continuousOwnsMotors.store(true);
    }
  } else if (continuousOwnsMotors.load() && continuousIndependentGuardsClear()) {
    if (arm) accepted = continuous.arm(now, epoch, deadline, manualRecovery);
    else {
      accepted = continuous.target(
          now, epoch, seq, deadline, right, left, direct);
      if (!accepted) targetRefusal = continuous.targetRefusal();
    }
  }
  const char *controllerReason = continuous.reason();
  const char *mode = continuous.modeName();
  const uint32_t controllerEpoch = continuous.epoch();
  if (continuousOwnsMotors.load()) applyContinuousOutputs(false);
  xSemaphoreGive(continuousMutex);
  if (accepted) sendJson(202, "{\"accepted\":true}");
  else if (CONTINUOUS_DRIVE_OUTPUT_ENABLED && !enter && !arm) {
    char body[256];
    snprintf(body, sizeof(body),
             "{\"accepted\":false,\"reason\":\"%s\",\"controller_reason\":\"%s\","
             "\"mode\":\"%s\",\"epoch\":%" PRIu32 ",\"device_ms\":\"%" PRIu64 "\"}",
             targetRefusal, controllerReason, mode, controllerEpoch, now);
    sendJson(409, String(body));
  }
  else sendJson(409, "{\"accepted\":false,\"reason\":\"CONTINUOUS_GUARD_REFUSED\"}");
}

void sendWheelEncoderTelemetry()
{
  WheelEncoderSample sample{};
  if (!sampleWheelEncoderTelemetry(sample)) {
    sendJson(503, "{\"reason\":\"WHEEL_ENCODER_SNAPSHOT_UNAVAILABLE\"}");
    return;
  }
  // Motion state and bounded fault latch are owned by the loop dispatching
  // this request. The independent safety task owns its separate atomic latch.
  char body[WHEEL_ENCODER_JSON_CAPACITY];
  xSemaphoreTake(continuousMutex, portMAX_DELAY);
  const char *state = continuousOwnsMotors.load() ? continuousEncoderState() : stateName();
  const bool fault = boundedFaultLatched || continuous.mode() == ContinuousWheelControl::Mode::FAULT;
  xSemaphoreGive(continuousMutex);
  const int length = formatWheelEncoderSample(
      body, sample, bootSessionId.c_str(), state, fault, steeredSafetyLatched.load());
  if (length < 0 || length >= static_cast<int>(sizeof(body))) {
    sendJson(500, "{\"reason\":\"WHEEL_ENCODER_FORMAT_ERROR\"}");
    return;
  }
  sendJson(200, String(body));
}

void handleContinuousPwm(const String (&fields)[9], uint8_t count)
{
  const bool write = fields[2] == "CPWM_SET_V1";
  uint32_t epoch = 0, forward = 0, turn = 0;
  uint64_t deadline = 0;

  if (write &&
      (count != 8 ||
       fields[3] != bootSessionId ||
       !parseUint32Strict(fields[4], epoch) ||
       !parseContinuousDeadline(fields[5], deadline) ||
       !parseUint32Strict(fields[6], forward) ||
       !parseUint32Strict(fields[7], turn) ||
       forward < BREAKAWAY_START_PWM ||
       turn < SHADOW_TURN_BREAKAWAY_START_PWM ||
       forward > BREAKAWAY_MAX_PWM ||
       turn > BREAKAWAY_MAX_PWM)) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"INVALID_PWM_CONFIG\"}");
    return;
  }

  xSemaphoreTake(continuousMutex, portMAX_DELAY);

  const uint64_t now = continuousNowMs();

  const bool allowed =
      CONTINUOUS_DRIVE_OUTPUT_ENABLED &&
      continuousOwnsMotors.load() &&
      continuousIndependentGuardsClear() &&
      continuous.armReady(now) &&
      continuous.epoch() == epoch &&
      ContinuousWheelControl::fresh(now, deadline) &&
      continuousApplied.right.mode == ContinuousWheelControl::PinMode::COAST &&
      continuousApplied.left.mode == ContinuousWheelControl::PinMode::COAST &&
      continuousApplied.right.pwm == 0 &&
      continuousApplied.left.pwm == 0;

  if (write && allowed) {
    continuousRuntimeProfile.start_pwm = static_cast<int>(forward);
    continuousRuntimeProfile.turn_start_pwm = static_cast<int>(turn);
  }

  const int currentForward = continuousRuntimeProfile.start_pwm;
  const int currentTurn = continuousRuntimeProfile.turn_start_pwm;

  xSemaphoreGive(continuousMutex);

  if (write && !allowed) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"PWM_CONFIG_REQUIRES_STOPPED\"}");
    return;
  }

  char body[160];
  snprintf(body, sizeof(body),
      "{\"accepted\":true,\"start_pwm\":%d,\"turn_start_pwm\":%d,\"maximum_pwm\":%d}",
      currentForward, currentTurn, BREAKAWAY_MAX_PWM);

  sendJson(write ? 202 : 200, String(body));
}

#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
void sendTractionTrace(const String &cursorText)
{
  uint64_t requested = 0;
  if (cursorText != "0" && !parseContinuousDeadline(cursorText, requested)) {
    sendJson(400, "{\"reason\":\"INVALID_TRACE_CURSOR\"}");
    return;
  }
  TractionTrace::Record row{};
  xSemaphoreTake(continuousMutex, portMAX_DELAY);
  const auto mode = continuous.mode();
  const bool stable = mode == ContinuousWheelControl::Mode::STOPPED ||
      mode == ContinuousWheelControl::Mode::FAULT;
  const uint64_t oldest = tractionTrace.oldest();
  const uint64_t next = tractionTrace.next();
  const uint64_t cursor = requested < oldest ? oldest : requested;
  const bool present = stable && tractionTrace.read(cursor, row);
  xSemaphoreGive(continuousMutex);

  // The UART reader is deliberately off the motion path. The motor task
  // never reads or formats this journal, and replies are bounded to one row.
  if (!stable) {
    sendJson(409, "{\"reason\":\"TRACTION_TRACE_READ_REQUIRES_DISARMED_STABLE_STATE\"}");
    return;
  }
  char body[768];
  const int header = snprintf(body, sizeof(body),
      "{\"version\":1,\"boot_session_id\":\"%.16s\",\"oldest\":\"%" PRIu64
      "\",\"next\":\"%" PRIu64 "\",\"cursor\":\"%" PRIu64 "\",\"record\":",
      bootSessionId.c_str(), oldest, next, cursor);
  if (header < 0 || static_cast<size_t>(header) >= sizeof(body)) {
    sendJson(500, "{\"reason\":\"TRACTION_TRACE_FORMAT_ERROR\"}");
    return;
  }
  const auto &r = row.right;
  const auto &l = row.left;
  const auto remaining = sizeof(body) - static_cast<size_t>(header);
  const int tail = present ? snprintf(body + header, remaining,
      "{\"encoder_us\":\"%" PRId64 "\",\"applied_us\":\"%" PRIu64
      "\",\"epoch\":%" PRIu32 ",\"sequence\":%" PRIu32 ",\"mode\":%u,"
      "\"sync_active\":%s,\"path_error_m\":%.7g,"
      "\"right\":[%u,%u,%" PRId32 ",%u,%.7g,%d,%u,%d],"
      "\"left\":[%u,%u,%" PRId32 ",%u,%.7g,%d,%u,%d]}}",
      row.encoder_us, row.applied_us, row.epoch, row.command_sequence, static_cast<unsigned>(row.mode),
      row.sync_active ? "true" : "false", row.path_error_m,
      static_cast<unsigned>(r.state.traction), static_cast<unsigned>(r.state.recovering),
      r.state.launch_ticks, static_cast<unsigned>(r.state.filtered_valid), r.state.filtered_mps,
      r.target_ticks_s, static_cast<unsigned>(r.applied_mode), r.applied_pwm,
      static_cast<unsigned>(l.state.traction), static_cast<unsigned>(l.state.recovering),
      l.state.launch_ticks, static_cast<unsigned>(l.state.filtered_valid), l.state.filtered_mps,
      l.target_ticks_s, static_cast<unsigned>(l.applied_mode), l.applied_pwm)
      : snprintf(body + header, remaining, "null}");
  if (tail < 0 || static_cast<size_t>(tail) >= remaining) {
    sendJson(500, "{\"reason\":\"TRACTION_TRACE_FORMAT_ERROR\"}");
    return;
  }
  sendJson(200, String(body));
}
#endif

void handleUartFrame(const String &line)
{
  const int lastPipe = line.lastIndexOf('|');
  if (lastPipe < 0 || line.length() - lastPipe != 5) return;
  const String core = line.substring(0, lastPipe);
  if (uartHex16(uartCrc16(core)) != line.substring(lastPipe + 1)) return;
  String fields[9];
  uint8_t count = 0;
  int begin = 0;
  for (size_t i = 0; i <= core.length(); ++i) {
    if (i == core.length() || core[i] == '|') {
      if (count >= 9) return;
      fields[count++] = core.substring(begin, i);
      begin = static_cast<int>(i) + 1;
    }
  }
  if (count < 3 || fields[0] != "@1" || !uartHexIdValid(fields[1], 8)) return;
  uartRequestId = fields[1];
  uartRequestActive = true;
  if (fields[2] == "STATUS" && count == 3) {
    sendJson(200, buildUartStatus());
  } else if (fields[2] == "STATUS_COMPACT" && count == 3) {
    sendJson(200, buildUartStatusCompact());
  } else if (fields[2] == "WHEEL_ENCODERS_V1" && count == 3) {
    sendWheelEncoderTelemetry();
  } else if (fields[2] == "FAULT_DIAGNOSTICS" && count == 3) {
    handleFaultDiagnostics();
  } else if (fields[2] == "STOP" && count == 3) {
    handleStop();
#if defined(SIE_STEP77_6_TRACTION_TRACE) && SIE_STEP77_6_TRACTION_TRACE
  } else if (fields[2] == "CTRACE_V1" && count == 4) {
    sendTractionTrace(fields[3]);
#endif
  } else if ((fields[2] == "CPWM_GET_V1" && count == 3) ||
             fields[2] == "CPWM_SET_V1") {
    handleContinuousPwm(fields, count);
  } else if (fields[2] == "CSTATUS_V1" && count == 3) {
    sendContinuousStatus();
  } else if (fields[2] == "CENTRY_V1" || fields[2] == "CARM_V1" || fields[2] == "CVEL_V1" ||
             fields[2] == "CPWM_DRIVE_V1") {
    handleContinuousRequest(fields, count);
  } else if (continuousOwnsMotors.load()) {
    sendJson(409, "{\"accepted\":false,\"reason\":\"CONTINUOUS_OWNS_MOTORS\"}");
  } else if (fields[2] == "MOVE" && count == 6) {
    float distanceM = 0.0f;
    if (!parseFiniteFloatStrict(fields[5], distanceM) ||
        distanceM < BOUNDED_FORWARD_MIN_DISTANCE_M ||
        distanceM > STEERED_FORWARD_MAX_DISTANCE_M) {
      sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_DISTANCE_M\"}");
    } else {
      queueBoundedMotionRequest("/move-forward-steered",
          MotionDirection::FORWARD, fields[3], fields[4],
          true, distanceM, false, 0.0f);
    }
  } else if (fields[2] == "STEER" && count == 7) {
    applySteerUpdateValues(fields[3], fields[4], fields[5], fields[6]);
  } else if (fields[2] == "SHADOW_START" && count == 8) {
    handleShadowStart(fields[3], fields[4], fields[5], fields[6], fields[7]);
  } else if (fields[2] == "SHADOW_PAUSE" && count == 6) {
    handleShadowPause(fields[3], fields[4], fields[5]);
  } else if (fields[2] == "SHADOW_RESUME" && count == 8) {
    handleShadowResume(fields[3], fields[4], fields[5], fields[6], fields[7]);
  } else if (fields[2] == "SHADOW_TURN" && count == 8) {
    handleShadowTurn(fields[3], fields[4], fields[5], fields[6], fields[7]);
  } else if (fields[2] == "SHADOW_STOP" && count == 6) {
    handleShadowStop(fields[3], fields[4], fields[5]);
  } else {
    sendJson(400, "{\"accepted\":false,\"reason\":\"INVALID_UART_OPERATION\"}");
  }
  uartRequestActive = false;
}

void pollUart()
{
  static char bytes[256] = {};
  static uint8_t length = 0;
  static bool discard = false;
  uint8_t budget = 32;
  while (budget-- > 0 && Serial2.available() > 0) {
    const int value = Serial2.read();
    if (value < 0) break;
    if (value == '\n') {
      if (!discard) handleUartFrame(String(bytes).substring(0, length));
      length = 0;
      discard = false;
      bytes[0] = '\0';
    } else if (value == '\r') {
      continue;
    } else if (!discard) {
      if (length + 1 < sizeof(bytes)) {
        bytes[length++] = static_cast<char>(value);
        bytes[length] = '\0';
      } else discard = true;
    }
  }
}

void handleHttpMotionDisabled()
{
  sendJson(423, "{\"accepted\":false,\"reason\":\"UART_OWNS_MOTION\"}");
}

void setup()
{
  // Establish a safe motor state before starting Serial or Wi-Fi.
  pinMode(ZK_D0, OUTPUT);
  pinMode(ZK_D1, OUTPUT);
  pinMode(ZK_D2, OUTPUT);
  pinMode(ZK_D3, OUTPUT);
  stopMotors();
  motorWriteMutex = xSemaphoreCreateMutex();
  continuousMutex = xSemaphoreCreateMutex();
  if (motorWriteMutex == nullptr || continuousMutex == nullptr) {
    // Never make a network-controlled motor command without the independent
    // brake task's synchronized output path.
    while (true) { delay(1000); }
  }

  pinMode(RIGHT_A, INPUT_PULLUP);
  pinMode(RIGHT_B, INPUT_PULLUP);
  pinMode(LEFT_A, INPUT_PULLUP);
  pinMode(LEFT_B, INPUT_PULLUP);

  attachInterrupt(
      digitalPinToInterrupt(RIGHT_A),
      onRightEncoderA,
      RISING
  );

  attachInterrupt(
      digitalPinToInterrupt(LEFT_A),
      onLeftEncoderA,
      RISING
  );

  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, 16, 17);
  delay(500);

  bootSessionId = generateBootSessionId();

  Serial.print("FIRMWARE=");
  Serial.println(FIRMWARE_ID);
  Serial.print("FIRMWARE_BUILD_ID=");
  Serial.println(FIRMWARE_BUILD_ID);

  connectWiFi();

  if (xTaskCreatePinnedToCore(steeredSafetyTask, "steered_safety",
                              4096, nullptr, 3, nullptr, 1) != pdPASS) {
    stopMotors();
    while (true) { delay(1000); }
  }

  if (xTaskCreatePinnedToCore(continuousWheelTask, "continuous_wheels",
                              4096, nullptr, 4, nullptr, 1) != pdPASS) {
    stopMotors();
    while (true) { delay(1000); }
  }
  Serial.println("SIE_UART_READY");
}

void loop()
{
  pollUart();

  if (continuousOwnsMotors.load()) {
    delay(1);
    return;
  }

  if (steeredSafetyLatched.load() && activeSteeredForward &&
      motionIsActive() && !activeBoundedFaultPending) {
    steeredSafetyActive.store(false);
    beginBoundedBraking(true,
        steeredSafetyReasonName(steeredSafetyReason.load()));
  }

  if (startRequested && !motionIsActive() &&
      shadowTurnGuardReadyForNextMotion()) {
    startRequested = false;

    {
      const bool requestedIsTurn =
          requestedDirection == MotionDirection::TURN_LEFT ||
          requestedDirection == MotionDirection::TURN_RIGHT;
      startMotion(
          requestedDirection,
          requestedTargetDistanceM,
          requestedTimeoutMs,
          requestedTurnUsesEffectiveTrack,
          requestedIsTurn ? requestedTurnAngleRad : 0.0f
      );
    }
  }

  if (squareRequested && !motionIsActive() &&
      !squareIsActive() &&
      shadowTurnGuardReadyForNextMotion()) {
    squareRequested = false;

    {
      startSquareSequence();
    }
  }

  updateMotion();
  updateSquareSequence();
  steeredSafetyLastServiceMs.store(millis());
  delay(1);
}
