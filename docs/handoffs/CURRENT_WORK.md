# Current bounded-motion MVP handoff

**CURRENT CONTINUATION — 2026-12-02.** [Nav2 integration handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next: Nav2 integration and autonomous LiDAR/SLAM exploration of the entire accessible apartment, then return RGB/stereo object detection and distance measurement after confident autonomous movement. Historical checkpoints, original failures and qualification limits below remain unchanged. No general navigation or powered-motion admission.

## 2026-10-26: active V7 turn-only checkpoint

Use branch `codex/sie-ros2-integration-v1`, latest pre-handoff commit
`6578a71`. The separate V7 supervised approach runner requires `--execute`;
`--diagnostic-turn-only --max-steps 1` permits at most one bounded turn and no
forward POST. The latest two attempts made no motion POST because preliminary
`GET /status` timed out after 573 ms (former 500 ms limit) and 1.121 s (1 s
limit). The cart stayed in place. A single read-only retry now uses 1 s then
2 s, logging both attempts in `turn_01_preflight.json`. After success the
runner captures a new frame and rechecks the same target, direction and age
before its one possible POST. It never retries a motion POST.

Firmware `v4_2_micro_turn_watchdog_v3` contains the timeout/stall-path fix,
but its physical behavior remains unverified. Earlier turn trials at PWM 180
showed negligible encoder progress and no observed chassis turn. Seven local
tests passed for the status retry; a new Pi/controller run is still pending.
Continue with one supervised turn-only diagnostic after checking branch and
build identities. Review `summary.json`, `turn_01_preflight.json`, turn HTTP
journal, terminal status and direct motion observation. Diagnose repeated
read-only timeouts before changing motor behavior or attempting forward motion.
See [micro-turn evidence](../diagnostics/v7_micro_turn_20261026.md) and the
[approach runbook](../diagnostics/v7_supervised_approach.md).

## 2026-10-26: актуальное подключение Pi и контекст накопителя

Оператор подтвердил SSH с Kestabor на Pi через обычный OpenSSH поверх Tailscale: `ssh elwis@100.70.100.29` (PASS). Ноутбук `kestabor-hn-wx9x` имеет Tailscale IP `100.96.180.119`; Pi `piecake` работает в `SIE-Mobile`. Одна физическая Wi-Fi-сеть не требуется; доступ к ESP32 через Tailscale этим не подтверждён. После задержки подключения 26 октября SSH восстановился самостоятельно. Причина задержки не установлена: возможные проблемы control-plane/порта 80 остаются гипотезой. Решено наблюдать, не менять сетевые настройки; возвращаться к журналам текущей загрузки при повторяющемся ожидании дольше 2–3 минут при наличии интернета. NVMe APST отключён аргументом `nvme_core.default_ps_max_latency_us=0` и остаётся отключённым; первоначальная причина старых ошибок не доказана. Во время сетевой диагностики моторы не запускать. [Подробный сетевой handoff](../diagnostics/network_infrastructure_20261026.md).


## Supervised metric person-approach navigation MVP

`vision_core/tools/run_sie_person_approach_demo_mvp.py` добавляет отдельную
supervised session, не изменяя existing static-target one-step runner. YOLO
`SINGLE_TARGET` остаётся primary AR0234 evidence и источником ROI для metric
stereo. Решение использует shared five-cycle metric window в
`rectified_left_optical_frame`: `x_m`, `z_m` и
`bearing_deg = degrees(atan2(x_m, z_m))`.

- Image centre не является gate. Он может оставаться диагностическим evidence,
  но не запрещает человека слева или справа.
- Вне явно заданного `--bearing-deadband-deg` session создаёт один existing
  bounded `/turn-left` или `/turn-right` в диапазоне API `1..10 deg`, затем
  обязательно получает новый full window.
- Внутри deadband и пока `median_z_m > --safe-distance-m` выполняется один
  bounded `/move-forward` на `0.10 m`, затем обязательное новое наблюдение.
- `--safe-distance-m` является явной дистанцией прибытия, а не границей
  initial detection range. `ARRIVED` возможен только после valid fresh metric
  observation с `median_z_m <= safe distance`.
- Выполнение доступно только с `--execute --authorization-mode
  SUPERVISED_PERSON_APPROACH_SESSION`. В начале нужен один explicit local
  session confirmation. Он связывается с generated `session_id` и покрывает
  только последовательность `TURN -> REOBSERVE -> FORWARD_0.10M -> REOBSERVE`
  для одного наблюдаемого человека. Каждый bounded command получает новый
  cryptographically random `command_id`; между шагами нового prompt нет, POST
  ровно один раз для команды. Fault, invalid/stale metric, target loss,
  non-READY status, HTTP error или unknown terminal status завершают session
  без следующей команды.
- Каждый JSONL и final record содержит `authorization_mode`, `session_id`,
  `operator_session_confirmation`, `action_command_ids`,
  `execution_scope=SUPERVISED_PERSON_APPROACH_SESSION` и
  `automatic_capability_qualification_changed=false`. Это не меняет current
  capability qualification. `SUPERVISED_EXPERIMENTAL_TRIAL` остаётся режимом
  existing static-target one-step runner и не принимается navigation runner.
- Это supervised MVP, не autonomous approval. Нет retry POST, correction,
  ack-fault, reverse, изменения PWM или image-centre navigation gate.

## Supervised motion executor MVP

Ветка `codex/sie-supervised-motion-executor-mvp-v1` добавляет отдельный
supervised executor для демонстрационного цикла SIE. Он не делает perception,
depth, decision или planning заново: входом служит только готовый
`PLANNED_BOUNDED_COMMAND` из existing bridge.

- по умолчанию CLI печатает `AWAIT_OPERATOR_CONFIRMATION` и не открывает сеть;
- режим `--execute` требует explicit `http://` адрес ESP32,
  `SUPERVISED_EXPERIMENTAL_TRIAL` и непустую причину; после fresh window
  runner сам получает session, печатает generated `command_id` и ждёт его
  точный ввод в том же процессе;
- до preflight deadline executor повторяет только read-only `GET /status`:
  timeout, transport error, non-200 или невалидный ответ не меняют command ID
  и не создают POST; только валидный `READY` без latch и с совпадающим fresh
  `boot_session_id` разрешает ровно один `POST`;
- после принятия команды он до общего deadline повторяет только read-only
  `GET /status`: timeout, transport error, non-200 или временно невалидный
  ответ не создают второй `POST`; terminal state даёт
  `AWAIT_REOBSERVATION`, а deadline без terminal record даёт
  `TERMINAL_STATUS_UNKNOWN`; retries команд, correction commands, `/stop` и
  `/ack-fault` не вызываются автоматически;
- `SUPERVISED_EXPERIMENTAL_TRIAL` является явно записанным операторским
  разрешением на один trial. Оно не меняет `NOT_QUALIFIED` capability profile и
  не делает adapter автоматически qualified.

Первый показ предназначен для статичной добровольно участвующей персоны и
одного короткого bounded шага. Current source adapter распознаёт только
`entity_type=person`; произвольные объекты этим change set не заявляются.
Запуск камеры, сеть к ESP32 и физическое движение выполняет
только оператор. Успех trial не является calibration или operational approval:
после terminal result нужен новый observation/decision cycle.

`vision_core/tools/run_sie_static_target_mvp.py` собирает один общий
five-cycle window через existing live runtime, передаёт exact window и metric
`ADVANCE` в existing bridge, а затем вызывает executor. Он не подставляет
старые JSONL, не создаёт decision math и не собирает command ID вручную.
Переход к HTTP доступен только с `--execute`; CLI сам читает boot session,
показывает generated command ID и ждёт его точный ручной ввод перед POST.

Bridge freshness оценивает latest measurement по host UTC в точке завершения
текущей shared-window evaluation, до status HTTP. Это сохраняет TTL `1.0 s` и
reject действительно stale/future evidence, но не позволяет задержке preflight
GET искусственно состарить тот же только что сформированный live window.
`bridge_plan.freshness_diagnostics` хранит clock basis, measured age, latest
cycle/measurement timestamps, freshness reference и фактическое bridge check
time. Это observability, не ослабление motion или capability semantics.

## Надёжность metric-depth acquisition в static-target runner

YOLO primary observation и stereo metric depth остаются co-temporal внутри
одного shared five-cycle window. На live hardware иногда пять таких циклов
содержат zero valid metric measurements, хотя следующий самостоятельный run
успешно получает пять и даёт `ADVANCE`.

- `run_sie_static_target_mvp.py` теперь после первого окна без valid current
  metric decision снимает ровно один новый полный five-cycle window. Cycle IDs
  attempt-scoped, старые frames, cycles и evidence не переиспользуются и не
  смешиваются со вторым окном.
- Final JSON добавляет `metric_acquisition`: для каждого attempt в нём есть
  source cycle IDs, число valid metric measurements, а для каждого invalid
  cycle компактные `cycle_status`, `measurement_status` и concrete `reason`.
  Raw pixels, disparity и depth arrays не логируются.
- Только окно с valid current metric decision допускает existing bridge,
  preflight и supervised one POST flow. Если второе окно тоже не даёт decision,
  runner возвращает existing `RANGE_ACQUISITION_REQUIRED` без plan, command ID,
  network или motor action.
- Это acquisition retry, не изменение stereo policy, freshness TTL, YOLO,
  capability, PWM, firmware или motion semantics. Камеры, ESP32 и моторы не
  запускались при этой реализации.

## Actuator Capability Gate dry-run

Ветка `feature/sie-actuator-capability-gate-dry-run-v1` добавляет универсальный
JSON-safe contract `sie.actuator_capability.v1` и детерминированный dry-run
gate между Decision/Planner и любым будущим execution layer. Contract содержит
только `adapter_id`, `capability_id`, `qualification_status`, `reason`,
`evidence_ids`, timestamp и schema version. Он не содержит control constants,
encoder/PWM, firmware path, IP или свойства человека и цели.

Gate сохраняет planned action, source decision и source evidence. Он никогда
не выполняет сеть или motor command. `QUALIFIED` возвращает
`DRY_RUN_ACTION_ALLOWED`; `NOT_QUALIFIED` возвращает
`BLOCKED_ACTUATOR_CAPABILITY_NOT_QUALIFIED`; `UNKNOWN`, некорректный или
несовместимый capability record fail-closed как
`BLOCKED_ACTUATOR_CAPABILITY_UNKNOWN`.

Версионированный профиль текущей платформы:

- `adapter_id`: `esp32_zk5ad_sgm37_520`;
- `capability_id`: `bounded_forward_0.10_m`;
- `qualification_status`: `NOT_QUALIFIED`;
- reason: repeatable underreach/overshoot trade-off and asymmetric low-speed
  response;
- evidence: `git_commit:77dd01bfe2e0256b6f03029f0cec01576b42f9da`.

Metric-first supervisor применяет gate только к metric `ADVANCE` плану
`POST /move-forward`. Decision `ADVANCE` и measurement provenance остаются
доступными, однако current profile переводит final result в
`BLOCKED_ACTUATOR_CAPABILITY_NOT_QUALIFIED`. Turn semantics не расширялись.

Это qualification конкретного actuator adapter, не правило SIE и не свойство
perception, человека или цели. Текущая база не квалифицирована для
автоматического короткого движения вперёд; это не блокирует perception или
metric decision SIE. HTTP,
executor, ESP32 client, camera, depth capture, retries и motor actions не
добавлены.

## Следующий этап: dry-run bridge

Эта branch-local рабочая копия содержит dry-run bridge между `person_approach`
decision layer и bounded v4.2 API. Bridge формирует только JSON-safe план или
явный block result. Сетевые вызовы и motor commands не добавлены.

- branch: `feature/person-approach-bounded-bridge-dry-run-v1`
- base HEAD: `da3273a8fbd553483293c0af0b5468aaee23315c`
- статус: offline implementation complete, профильные проверки пройдены
- production integration: запрещена до отдельного review и физического approval

## Цель

Зафиксировать экспериментальный безопасный MVP bounded ESP32 motion API v4.2
для stop-and-measure интеграции. Это не operational motion approval.

## Revision

- branch: `feature/esp32-bounded-motion-api-v1`
- final HEAD before this handoff commit: `e6c3806fb9da372d0a188c1aa60e4d4848963545`
- firmware SHA-256: `19d2bac0f8f46f53e34fcd46f78ea8ca3aadd0985c3ef1de95a5bc7ecb06c28a`

## Зафиксированная семантика

- bounded forward: `0.02..0.10 m`;
- bounded turn: `1..10°`;
- положительный encoder overshoot: `BOUNDED_DISTANCE_LIMIT`, `FAULT`, fault latch;
- micro-turn correction pulses и автоматические retries отключены;
- безопасный недобор может завершиться `PARTIAL_PROGRESS` только после
  остановки моторов и settle;
- `PARTIAL_PROGRESS` возвращает controller в `READY`, не устанавливает latch,
  сохраняет counts/heading и требует нового perception/decision cycle;
- `SUCCESS` не используется для явно недовыполненного поворота;
- `/stop`, `/ack-fault`, `boot_session_id` и idempotency сохраняют прежние
  safety guarantees.

## Физически подтверждено

- bounded forward `0.10 m`: measured `0.100 m`, `SUCCESS`, без overshoot;
- latest `TURN_RIGHT` requested `4°`: один synchronized pulse, около `2°`,
  `PARTIAL_PROGRESS`, `reobserve_required=true`, без overshoot;
- latest `TURN_LEFT` requested `4°`: один synchronized pulse, около `3°`,
  `PARTIAL_PROGRESS`, `reobserve_required=true`, без overshoot;
- clean reboot: `READY`, PWM `0/0`, counts `0/0`, без fault/latch;
- exact 4° micro-turn не заявляется.

Forward evidence относится к более раннему floor test и не объявляется
отдельной validation текущего firmware SHA, если forward-path после теста
изменялся.

## Не подтверждено и ограничения

- operational accuracy bounded micro-turn не подтверждена;
- механическое поведение требует отдельного Arduino compile и финального
  физического retest;
- `PARTIAL_PROGRESS` требует повторного perception measurement до следующей
  команды движения;
- реальные Wi-Fi credentials не входят в Git.

## Следующий безопасный этап

Отдельный change set для интеграции person-approach decision с bounded API,
без автоматического запуска моторов и без нового tuning micro-turn.

## Contracts, которые bridge обязан соблюдать

- `person_approach` принимает JSON-safe cycle records и выдаёт только
  `PersonApproachDecision` с явными единицами и `reference_frame`;
- окно решения: последние 5 циклов, latest `SUCCESS`, минимум 4/5 success,
  без `MULTIPLE_PERSONS`, монотонные timestamps, age последнего measurement
  не более 1 секунды;
- `BLOCKED_*` и `HOLD_*` никогда не содержат turn или forward step;
- `ADVANCE` ограничен максимумом `0.10 m`, turn максимумом `10°`;
- bounded API требует свежий `boot_session_id` и новый `command_id`, сохраняет
  idempotency и fault-latch semantics;
- `PARTIAL_PROGRESS` означает остановленные моторы, `READY`, latch false и
  обязательное новое perception/decision cycle до следующей команды;
- bridge остаётся dry-run: не импортирует ROS/Wi-Fi/ESP32 motor control и не
  отправляет сетевые запросы.

## Реализованный dry-run bridge

- planner: `vision_core/person_approach/bounded_bridge.py`;
- локальный CLI: `vision_core/tools/run_person_approach_bounded_bridge_dry_run.py`;
- вход: одно decision, ровно пять live cycle records, обязательный
  `boot_session_id`, опциональный previous terminal outcome;
- выход: только `PLANNED_BOUNDED_COMMAND` или `BLOCKED_NO_COMMAND`, всегда с
  `network_performed=false`;
- `command_id` детерминирован из decision ID, endpoint, canonical parameter и
  boot session. Формат: `pa-` + первые 61 hex-символа SHA-256, ровно 64 ASCII
  символа, что соответствует v4.2 contract `1..64`;
- `PARTIAL_PROGRESS` с `reobserve_required=true` блокирует следующий план;
- firmware, perception, stereo, ROS и live runtime не изменялись.

Локальный Blocker/High review завершён. Найден и закрыт один High: bridge теперь
проверяет соответствие знака `turn_angle_deg` направлению `TURN_LEFT` или
`TURN_RIGHT` до преобразования величины в положительный API-параметр.

Отдельный corrective High закрыт: generation `command_id` ограничен длиной
ровно 64 символа, а unit test проверяет prefix, фактическую длину, ASCII charset
и соответствие firmware pattern.

Пример planned command:

```json
{"result":"PLANNED_BOUNDED_COMMAND","method":"POST","endpoint":"/move-forward","query":{"boot_session_id":"0123456789ABCDEF","command_id":"pa-5db5618d3f15a65991d8f0cc504b46f7e6beec9498a5aac7c7d42f532df6f","distance_m":"0.1"},"network_performed":false}
```

Проверено offline:

- профильные bridge и decision tests: `29 passed`;
- `py_compile` для всех изменённых Python-файлов;
- `git diff --check`;
- JSON serialization с `allow_nan=false`;
- source и credential scan;
- firmware v4.2 не изменён, SHA-256 `.ino` остался
  `19d2bac0f8f46f53e34fcd46f78ea8ca3aadd0985c3ef1de95a5bc7ecb06c28a`.

Следующий gate: отдельный review production integration и физическое approval.
До него bridge нельзя превращать в HTTP client или executor.

## SIE MVP demo v0: supervised composition

Ветка `feature/sie-supervised-person-approach-demo-v0` добавляет только
supervised demo runner поверх существующих person-depth live runtime,
`PersonApproachDecisionEngine` и bounded dry-run planner. Он не дублирует
perception, temporal stabilization или command planner.

- live runtime открывается только при явном пользовательском запуске CLI;
- runner формирует один JSONL demo record без raw pixels;
- `boot_session_id` передаётся аргументом и всегда содержит
  `boot_session_freshness_verified=false`;
- demo v0 допускает только `ADVANCE`; оба turn status дают
  `TURN_NOT_ENABLED_IN_SUPERVISED_DEMO_V0`;
- первый planned `ADVANCE` переводит runner в
  `AWAITING_OPERATOR_CONFIRMATION`; новых plans и retries нет;
- `network_performed=false` и `motor_command_performed=false` в каждом record;
- каждый финальный record содержит `evidence_window_summary` ровно из пяти
  JSON-safe entries с `cycle_id`, `cycle_status`, `person_status` и
  `measurement_status`, без raw pixels и числовой depth-геометрии;
- HTTP client, socket, executor и firmware changes не добавлены.

Это демонстрационный supervised слой, не operational approval. Следующий gate:
review demo evidence и отдельное явное решение о любой future execution layer.

## Far-field alignment v1

Добавлена offline-only 2D policy для одного человека в
`ar0234_image_frame`. Она принимает explicit `center_tolerance_px`, вычисляет
только image-space offset относительно explicit optical axis и возвращает
`ALIGN_TOWARD_IMAGE_LEFT`, `ALIGN_TOWARD_IMAGE_RIGHT` или
`READY_FOR_RANGE_ACQUISITION`. Zero/multiple/invalid/non-finite/frame-unit
cases дают явный `BLOCKED_NO_ALIGNMENT`.

Policy не содержит depth, метров, base-turn mapping, HTTP, сети, ESP32 или
моторов. Image-left/right остаются семантикой изображения.

## AR0234 alignment preview для yaw-mapping gate

`vision_core/tools/run_ar0234_alignment_preview.py` открывает только approved
AR0234 checked capture в режиме `1920x1200`, `30 FPS`, `MJPG`, buffer `1` при
явном запуске пользователя. Preview валидирует AR intrinsic `camera_matrix`,
principal point и resolution, рисует overlay только на копии кадра и не пишет
frames. `IMAGE_LEFT`, `CENTER_BAND` и `IMAGE_RIGHT` описывают только положение
в image frame, не направление поворота базы. При `PERSON_LOST` или
`MULTIPLE_PERSONS` rolling median очищается и старый bbox не остаётся актуальным.
Для validated OpenCV 4.14 headless runtime окно использует tkinter fallback
с raw PPM byte data;
отсутствие и HighGUI, и tkinter/display даёт явную fail-closed GUI error.

### YAW_MAPPING_RIGHT: PASS

Зафиксирован один физический right-side gate:

- image semantic: `IMAGE_RIGHT`;
- firmware endpoint: `POST /turn-right`;
- requested angle: `4°`;
- terminal state: `PARTIAL_PROGRESS`;
- firmware state after terminal: `READY`;
- `bounded_fault_latched`: `false`;
- `reobserve_required`: `true`;
- motor PWM after terminal: `0`;
- AR0234 optical axis: `cx=997.365537 px`;
- BEFORE rolling median `center_x`: `1353.0 px`, offset `+355.6 px`;
- AFTER rolling median `center_x`: `1256.5 px`, offset `+259.1 px`;
- observed delta: `-96.5 px`.

Conclusion: `IMAGE_RIGHT → firmware TURN_RIGHT` moves the detected person
toward the optical axis.

Evidence limits: this is one physical right-side gate; exact `4°` accuracy was
not confirmed; `IMAGE_LEFT` mapping remains unconfirmed. Policy is not yet
linked to real endpoints. Forward, HTTP executor and autonomous motion remain
absent.

### YAW_MAPPING_BILATERAL: PASS

Physical calibration now confirms bilateral image-to-firmware yaw endpoint
mapping:

RIGHT:

- `IMAGE_RIGHT → POST /turn-right`;
- requested angle: `4°`;
- rolling median `center_x`: `1353.0 → 1256.5 px`;
- delta: `-96.5 px`, toward the optical axis;
- terminal: `PARTIAL_PROGRESS`, then `READY`, `latch=false`, `PWM=0`.

LEFT:

- `IMAGE_LEFT → POST /turn-left`;
- requested angle: `4°`;
- rolling median `center_x`: `608.0 → 721.5 px`;
- delta: `+113.5 px`, toward the optical axis;
- terminal: `PARTIAL_PROGRESS`, then `READY`, `latch=false`, `PWM=0`.

Interpretation: image-frame semantics now have confirmed firmware yaw endpoint
mapping. Every turn still requires a complete stop and re-observation. Exact
angle accuracy is not confirmed. No forward, HTTP executor or autonomous motor
loop is approved.

## Temporal 2D yaw-alignment dry-run v1

`YAW_MAPPING_BILATERAL: PASS` is the physical sign-mapping evidence for this
planner: `IMAGE_RIGHT → /turn-right` and `IMAGE_LEFT → /turn-left`. The new
planner consumes only a local JSONL window of up to five AR0234 image-frame
observations, requires at least four valid `SINGLE_PERSON` records, and uses
the robust median image offset plus MAD. Invalid, multiple, frame/unit mismatch
or unstable windows fail closed with `BLOCKED_NO_TURN`.

Rule clarification from physical evidence, not a threshold change: one
intermediate `PERSON_LOST` is an allowed missing sample when the latest
observation is `SINGLE_PERSON` and at least four valid single-person samples
remain. More than one `PERSON_LOST`, any `MULTIPLE_PERSONS`, or latest
`PERSON_LOST` remains `BLOCKED_NO_TURN`. Median and MAD use only valid
single-person samples; the result exposes their counts, latest status, used
evidence IDs and complete window evidence IDs.

The planner emits only a dry-run semantic `POST` endpoint and `angle_deg=4`.
After a planned turn it enters `AWAIT_REOBSERVATION` and refuses a repeat of
the same evidence window. This does not claim exact `4°` accuracy and adds no
HTTP executor, forward motion, autonomous motor loop, network or device access.

Next physical gate: observe a person at several natural left, center and right
positions. For each position, use only one manually confirmed turn, complete
stop, then a new observation before any further decision.

## AR0234 localization-to-yaw observation adapter

`prepare_ar0234_yaw_observations.py` converts local JSONL from
`run_person_localization_ar0234.py` into the temporal planner input. It derives
the optical axis from AR intrinsic `K` (or the existing `camera_matrix` form),
derives deterministic evidence IDs when absent, and emits no offset for lost,
multiple or invalid-bbox records. Output creation is exclusive by default;
`--overwrite` is explicit.

Physical gate:

1. Record five raw AR0234 frames with a person in a natural position.
2. Run the adapter.
3. Run the temporal yaw dry-run planner.
4. Only for one planned turn, manually verify ESP32 status and manually issue
   exactly that bounded turn.
5. Confirm complete stop, `READY` and `PWM=0`.
6. Record five new frames and repeat observation then planning.
7. No retries, forward motion, correction loop or executor.

### TEMPORAL_YAW_ALIGNMENT_SUPERVISED_CYCLE_001: PASS

One supervised observe-plan-turn-reobserve cycle produced this physical
evidence:

- initial normalized window: four valid `SINGLE_PERSON`, one intermediate
  `PERSON_LOST`, latest `SINGLE_PERSON`;
- initial robust median offset: `-364.115537 px`; MAD: `1.25 px`;
- dry planner selected `POST /turn-left`, `angle_deg=4`,
  `AWAIT_REOBSERVATION`;
- manual bounded command ID: `tempyaw-left-20260907-02`;
- terminal firmware state: `PARTIAL_PROGRESS`, then `READY`,
  `bounded_fault_latched=false`, `PWM=0`, `reobserve_required=true`;
- firmware heading: `+0.0304 rad`, approximately `+1.74 degrees`; exact
  `4-degree` accuracy is not claimed;
- after window: five valid `SINGLE_PERSON`, median offset `-343.365537 px`,
  MAD `12.5 px`;
- observed delta: `+20.75 px`, toward the optical axis;
- the planner still selected `/turn-left`, correctly, because the person
  remained left of center.

`PASS` is only one supervised observe-plan-turn-reobserve sign/effect cycle.
It is not yaw-gain calibration, operational approval, an automatic correction
loop, forward approval or executor approval. The participant may naturally
move, so this is evidence rather than a fixed-pose benchmark.

Next gate: collect bounded evidence from several natural left/right trials
before considering any automatic execution layer.

### TEMPORAL_YAW_ALIGNMENT_SUPERVISED_CYCLE_002_RIGHT: PASS

One supervised right-side observe-plan-single-turn-reobserve cycle produced:

- before window: `5/5 SINGLE_PERSON`, median offset `+249.1344628 px`, MAD
  `2.0 px`;
- dry plan: `POST /turn-right`, `angle_deg=4`, `AWAIT_REOBSERVATION`;
- manual bounded command ID: `tempyaw-right-20260907-01`;
- terminal: `PARTIAL_PROGRESS`, then `READY`,
  `bounded_fault_latched=false`, active command `null`, `PWM=0`,
  `reobserve_required=true`;
- firmware heading: `-0.0405 rad`, approximately `-2.32 degrees`;
- after window: `5/5 SINGLE_PERSON`, median offset `+195.1344628 px`, MAD
  `4.5 px`;
- observed delta: `-54.0 px`, toward the optical axis.

### TEMPORAL_YAW_ALIGNMENT_BILATERAL_SUPERVISED: PASS

Left and right full observe-plan-single-turn-reobserve cycles both produced
image displacement toward center. There was no `FAULT`, no latch and no
nonzero final PWM. Exact yaw gain and `4-degree` accuracy are not calibrated.
There is no auto-loop, forward motion, executor or operational approval. The
current planner correctly keeps proposing a turn while the person remains
outside the `±40 px` center band.

Next software gate: a separate dry-run supervised state machine that joins
far-field 2D alignment to `RANGE_ACQUISITION_REQUIRED` when centered, then to
the existing stereo-depth decision. This documentation commit adds no executor,
HTTP, ESP32 or forward behavior.

## Supervised acquire-range dry-run v1

`TEMPORAL_YAW_ALIGNMENT_BILATERAL_SUPERVISED: PASS` remains the physical
alignment sign/effect evidence. The new offline-only coordinator orchestrates
stages only: existing temporal planned turns become
`AWAIT_OPERATOR_TURN_AND_REOBSERVATION`; centered observations become
`RANGE_ACQUISITION_REQUIRED` until a current valid person-depth record is
available, then `DEPTH_APPROACH_DECISION_REQUIRED` for the existing decision
layer. It does not create a turn, forward command, executor, HTTP request or
device action.

Far-field forward without valid depth provenance remains intentionally
unsupported. Next physical gate: manually align a person to center, then
observe whether Stereo V6 depth becomes valid before any advance planning.

### Shared live-cycle yaw/depth evidence clarification

A sequential depth capture followed by a separate AR capture was correctly
blocked by the coordinator: the latest depth cycle at
`2026-09-07T14:52:26.539039+00:00` was `6.40 s` older than the temporal result
at `2026-09-07T14:52:32.935537+00:00`. The accepted fix is shared
`sie.person_depth_live_cycle.v1` evidence through the yaw adapter, not a
relaxation of freshness policy.

Next physical gate: run one five-cycle person-depth-live capture, adapt it with
`--source-kind person-depth-live-cycle`, run the temporal planner, then pass
the latest depth record and temporal result to the coordinator. This adds no
executor, network, hardware or forward behavior.

## Unified supervised target demo dry-run v1

The runner keeps one existing person-depth live runtime for a single shared
five-cycle window, derives temporal 2D observations through the shared adapter,
then routes only existing temporal, coordinator and approach-decision outputs.
Core stages and records use `target`, `entity`, `observation` and
`measurement`; the current source adapter explicitly declares
`entity_type="person"`. It does not claim arbitrary-object recognition.

Existing centered live-decision evidence is: median `z=2.23577 m`, range
`2.24435 m`, `x=0.02854 m`, with result `ADVANCE 0.10 m`. This remains dry-run
evidence only; no motor command was performed.

Next physical gate after commit: collect one integrated runner output for each
of off-center turn, centered range-required, centered advance and centered
hold cases. Review a separate executor proposal before any physical forward
command.

The first integrated physical runner was safely blocked with
`TEMPORAL_UNSTABLE_EVIDENCE_WINDOW`. This is valid safety evidence: the new
`alignment_summary` exposes the existing temporal diagnostics without changing
thresholds, window size, freshness, planner semantics or motion behavior.

## Metric-first target supervisor dry-run v1

Physical post-turn image medians of `+40.13 px`, `+53.63 px` and `+42.63 px`,
with MAD values `6.5 px`, `6 px` and `8 px`, were all safely blocked by the
current image-only path. This motivates metric-depth evidence priority, not a
relaxation of the image center band, MAD gate, freshness or window rules.

The new supervisor evaluates the same shared five-cycle window through both
temporal image alignment and existing metric approach decision. A fresh,
same-window metric decision with explicit metres and reference frame wins;
otherwise the unchanged image alignment remains the fallback. It creates only
dry-run handoffs, never HTTP, ESP32, executor or motor activity.

Next physical gate: one unified run where valid metric depth produces a
dry-run `ADVANCE` even when the 2D alignment is near or beyond the image band.

## Live end-to-end SIE evidence run 2026-09-08

Пять стабильных metric measurements от текущего person adapter прошли через
generic core gate. `metric_decision.status=ADVANCE`; медианы составили
`median_z_m=2.4246366024017334`, `median_range_m=2.42767376321023` и
`median_x_m=0.012261714243294601` при `target_z_m=2.0`.

Планируемое действие: `POST /move-forward`, `distance_m=0.1`. Temporal image
alignment одновременно дал `PLANNED_TURN` с endpoint `/turn-left`, но
победивший путь был `metric_depth`.

Actuator capability: `adapter_id=esp32_zk5ad_sgm37_520`,
`capability_id=bounded_forward_0.10_m`, `qualification_status=NOT_QUALIFIED`.
Итог: `BLOCKED_ACTUATOR_CAPABILITY_NOT_QUALIFIED`,
`network_performed=false`, `motor_command_performed=false`.

Текущая платформа заблокировала выполнение из-за qualification конкретного
actuator adapter. Это не блокирует perception, measurement или decision.
Run не является доказательством qualified execution или физического движения.

## Stereo V6: temperature bridge отключён для supervised MVP

Temperature bridge для OV9281 был экспериментом по наблюдению влияния
температуры. Для отдельного supervised MVP добавлен явный policy v3
`stereo_calibration_v6_runtime_policy_v3_temperature_disabled_mvp.json`.
В этом режиме bridge не запускается, `/tmp/sie_h05b_temperature_state.json` не
читается, а guard возвращает `temperature_monitoring.status=DISABLED` с
причиной `temperature_monitoring_disabled_for_supervised_mvp`.

Это не меняет и не заменяет `ACTIVE_CONDITIONAL` policy v2: его temperature
envelope, state-file gate и существующая activation evidence остаются
нетронутыми. Новый режим разрешён только для supervised experimental MVP; он
не является новой валидацией температуры, расширением диапазона глубины или
операционным разрешением автономного движения.

### MP-PersonDet runtime prerequisite

MP PersonDet ONNX содержит трёхвходовой `Clip`; системный OpenCV `4.6.0` его
не импортирует. Supervised MVP должен запускаться через проверенное окружение
`/home/stanislav/dev_ws/runtime_envs/sie_mp_persondet_cv414/bin/python` с
OpenCV `4.14`. Detector теперь fail-closed выдаёт короткую понятную ошибку до
ONNX importer, если OpenCV старее `4.14`.

### Capability gate не обходит supervised executor

Live run от `2026-09-11` подтвердил стабильный metric `ADVANCE` на расстоянии
около `2.37 m`, но `bounded_forward_0.10_m` для
`esp32_zk5ad_sgm37_520` остаётся `NOT_QUALIFIED`. Исправлен outer
`run_sie_static_target_mvp.py`: такой результат теперь терминально блокирует
создание bridge plan, получение boot session и любой HTTP путь. Это не меняет
perception, metric decision или qualification record.

### Supervised demo one-step exception

`bounded_forward_0.10_m` остаётся `NOT_QUALIFIED` для автономной работы на
`esp32_zk5ad_sgm37_520`. Для одной демонстрационной петли разрешён только
явный `SUPERVISED_DEMO_ONE_STEP`: `--execute`,
`--authorization-mode SUPERVISED_EXPERIMENTAL_TRIAL` и непустая причина.
После fresh observation runner сам читает текущий `/status`, строит plan,
выводит generated `command_id` и ждёт его точный ввод в том же процессе.
Исключение допускает только `POST /move-forward` с `distance_m=0.10` и только
для текущего capability profile.
Оно не изменяет qualification status, не создаёт retry/correction command и
после terminal state требует re-observation. Это не operational approval.

## Supervised physical SIE demo: first successful one-step evidence

Зафиксирован первый успешный supervised physical SIE demo step. Цепочка была
следующей: текущий `person` perception adapter обнаружил человека, общий live
runtime сформировал depth measurement, metric-first decision выбрал
`ADVANCE`, capability gate пропустил только явно подтверждённый supervised
trial, executor отправил один bounded action, а затем прочитал terminal
record и вернул `AWAIT_REOBSERVATION`.

Факты одного запуска:

- action: `POST /move-forward`, `distance_m=0.1`;
- terminal firmware state: `SUCCESS`;
- `average_distance_m=0.0982`;
- final encoder counts: `left/right=99/99`;
- `elapsed_ms=1380`;
- `heading_rad=-0.0015`;
- brake trigger: `SHORT_STEP_ENVELOPE`;
- `bounded_fault_latched=false`;
- executor result: `AWAIT_REOBSERVATION`;
- `execution_scope=SUPERVISED_DEMO_ONE_STEP`.

Physical reference for this evidence: человек находился примерно на `2.5 m`,
тогда как SIE выдала `median_z=2.1498 m`. Это не точная дальномерная
валидация. Статус наблюдения: preliminary far-range observation. Решение
`ADVANCE` было верным по знаку и выбранному действию, но абсолютная ошибка
глубины требует отдельной проверки на измеренной дистанции.

Область применимости строго ограничена одним supervised one-step demo. Это
evidence рабочей цепочки perception -> depth -> decision -> bounded action ->
stop, а не разрешение автономной работы. Capability
`esp32_zk5ad_sgm37_520 / bounded_forward_0.10_m` остаётся
`NOT_QUALIFIED` для autonomous execution.

AR image alignment в этом запуске предложил `TURN_RIGHT`, но turn execution в
текущем MVP не включён. Этот факт не расширяет turn semantics и не означает,
что поворот был выполнен.

Relevant implementation references: `5b58220` (integrated supervised target
runner), `257f245` (capability gate), `278dfca` (one-step supervised demo
exception), `d6b0e3a` (reliable terminal `GET /status` polling). Calibration
references остаются внешними и неизменными: AR0234 intrinsic v5
`/home/stanislav/sie_rgb_stereo_fusion/ar0234_intrinsic/ar0234_intrinsic_v5_final_20260910/final/calibration_fullres.json`
и supervised V6 policy
`vision_core/config/runtime/stereo_calibration_v6_runtime_policy_v3_temperature_disabled_mvp.json`.

Следующий шаг: выполнить новое observation после этого действия и прогнать
следующие decision cycle. Autonomous loop, retries, correction movement и
forward executor approval из этого единичного результата не следуют.

## Close-range AR0234 visual locator

Текущий MP-PersonDet остаётся source adapter для существующего full-body
person-depth pipeline. На близкой дистанции обрезанный силуэт может растянуть
его full-body bbox на фон и исказить `center_x`, поэтому он не используется
как единственный источник будущего close-range yaw alignment.

Локальный audit без загрузок подтвердил validated OpenCV `4.14` runtime и его
bundled модели `haarcascade_frontalface_default.xml`, `haarcascade_upperbody.xml`
и `haarcascade_fullbody.xml`. Для отдельного close-range locator выбран
`haarcascade_frontalface_default.xml`: это самый простой уже локальный
face detector без ONNX/DNN зависимости. Он выдаёт JSON-safe observation с
`SINGLE_TARGET`, `NO_TARGET` или `MULTIPLE_TARGETS`, `center_x_px`, bbox,
uncalibrated classifier confidence, `reference_frame=ar0234_image_frame` и
`units=px`; raw frames/pixels в record не входят.

`run_ar0234_close_range_locator_preview.py` использует только approved
`AR0234_BY_ID` path и проверенный `1920x1200`, `30 FPS`, `MJPG`, buffer `1`
capture adapter. Preview рисует overlay на копии frame и ничего не сохраняет.
Он является positioning/observation aid, не заменяет person-depth pipeline,
не создаёт yaw plan и не включает HTTP, ESP32, turn или forward motion.
Его physical accuracy и устойчивость к частично видимому лицу ещё не
подтверждены: до подключения к temporal yaw planner нужен отдельный visual
observation gate без движения.

Поверх сырых Haar candidates добавлен отдельный temporal слой из пяти кадров.
Candidate становится persistent только после как минимум трёх согласованных
наблюдений с проверкой IoU и близости обоих координат центра. Одиночный ложный
bbox больше не становится target: при отсутствии persistent track результат
`NO_TARGET`. Ровно один persistent track даёт `SINGLE_TARGET`; два и более
дают `MULTIPLE_TARGETS`, без выбора самого большого bbox. Record явно несёт
`raw_detection_count`, `persistent_track_count` и `selected_track_id`; bbox,
`center_x_px` и confidence присутствуют только у `SINGLE_TARGET`.

Preview показывает сырые Haar bbox тонким серым, persistent tracks зелёным, а
выбранный target толстым зелёным. Это по-прежнему visual-only experimental
locator, не qualified для yaw alignment и не подключён к temporal planner,
turn или motion control.

## Dataset capture pack: AR0234 close-range person alignment v1

Подготовлен отдельный offline capture pack
`ar0234_close_range_person_alignment_v1` для будущего fine-tune одного класса
`person_upper_body`. Frozen capture snapshot содержит 394 кадра из 18
sessions. Кадры ещё НЕ размечены, модель НЕ обучалась. Pack не меняет
existing person-depth pipeline, close-range Haar locator, stereo/depth,
calibration, ESP32, network, motor или turn/yaw logic.

Capture tool использует только approved AR0234 by-id path с `1920x1200`,
`MJPG`, `30 FPS`, buffer `1`; он не запускает model inference. Raw lossless
PNG сохраняется только по `SPACE` или `S`, без overlay, и не перезаписывает
существующие кадры. Dataset layout содержит `raw/`, `images/`, `labels/`,
`manifests/`, `splits/` и `reports/`; `images/` получает hardlink к canonical
raw PNG для совместимости с LabelImg. Первая физическая съёмка остаётся
отдельным действием оператора.

До разметки split не создаётся. После ручной LabelImg YOLO-разметки validator
проверяет единственный class id `0`, bbox и соответствие stem. Создание
`train/val/test` разрешено только по полным session_id, не по соседним кадрам.
Никакой qualification для yaw или движения из подготовки dataset не следует.

Read-only `DATASET_AUDIT_v2` подтвердил 394/394 целостных PNG `1920x1200`,
нулевые exact duplicate groups и 45 диагностических near-duplicate пар по
thumbnail-критерию. Frozen inventory
`ar0234-close-range-person-alignment-v1-7ca5104ddcd29e22` фиксирует SHA-256
каждого raw PNG и каждого manifest file. Capture package имеет статус
`FROZEN_PENDING_ANNOTATION`.

Подготовлен локальный LabelMe -> YOLO annotation workflow для frozen snapshot.
LabelMe принимает только exact `person_upper_body`, `rectangle` и не встраивает
`imageData`; JSON хранится отдельно в `annotations_labelme/`. Converter
проверяет snapshot ID, SHA raw PNG, `imagePath`, `1920x1200` и правило одного
bbox для 305 positive кадров. 89 negative кадров могут законно не иметь JSON
и YOLO bbox. `labels/` не перезаписывается без явного `--overwrite`; split пока
не создаётся. `raw/`, `images/`, manifests и frozen inventory неизменяемы.
Модель по-прежнему не обучалась и не qualified для yaw или движения.
Read-only validator обнаружил уже существующий
`labels/hard-negative-room-objects-artificial-01_000001.json`. Он не удалён,
не перемещён и не использован как YOLO label; дальнейший apply fail-closed,
пока этот файл не пройдет отдельный явный аудит.

Read-only audit подтвердил, что это JSON-массив из одного record:
`image=hard-negative-room-objects-artificial-01_000001.png` и пустой
`annotations=[]`. Полей LabelMe (`imagePath`, `imageWidth`, `imageHeight`,
`shapes`, `imageData`) нет, YOLO `.txt` в нём тоже нет. Stem относится к
существующему `1920x1200` raw/images PNG в session
`hard-negative-room-objects-artificial-01`, у которой
`contains_person=false`; запись создана позже capture и по структуре похожа
на прежний standalone negative-annotation export. Это только origin clue, не
доказательство инструмента или автора. SHA-256 файла:
`c08682b3c588da771658c802dcb36f7919358c046da47d751108b099932a2b84`.

Рекомендованное безопасное действие, пока не выполненное: по отдельной явной
команде сначала сохранить SHA-256 в audit record, затем переместить этот
не-LabelMe JSON без изменения байтов из `labels/` в отдельный
`annotations_legacy/` и повторно запустить validator. До такого решения
исходный файл остаётся неизменным на месте.

Annotation protocol уточнён: единственный class остаётся
`person_upper_body`; bbox идёт от верхней границы головы до пояса или верхних
бёдер, всегда исключает ноги и ступни, а нижней границы изображения касается
только при реально обрезанном торсе.

Read-only LabelMe consistency audit v1 выполнен для 305 positive JSON и 305
shapes: все имеют `person_upper_body`, один `rectangle`, разрешимый `imagePath`
к существующему PNG и корректную геометрию после нормализации порядка точек.
Нет proven impossible bbox, wrong label, multiple shape или image mismatch.
Диагностически отмечены 43 reversed-X point order, 23 top-edge и 103
bottom-edge bbox. Edge-touch не является доказательством ошибки, но эти
подмножества требуют ручной проверки по уточнённому upper-body protocol.
Aspect-ratio extremes коррелируют с sitting pose, а не сами по себе с ошибкой.

Work-preserving решение audit: сохранить semantics `person_upper_body`.
Не менять её на `person` без перерисовки и не делать bulk rewrite bbox;
точечный review допустим только для кандидатов. Отдельно обнаружен workflow
mismatch: все LabelMe `imagePath` корректно разрешаются как `../images/...`,
но предыдущий converter требовал basename, а текущий несохранённый config
содержал `labels: [person]` вместо `person_upper_body`. Эти finding были
отмечены для отдельной compatibility-правки до YOLO conversion.

Compatibility-правка выполнена: config восстановлен к единственному exact
class `person_upper_body`; converter теперь принимает `../images/<name>.png`
только если canonical resolve остаётся внутри dataset `images/`, файл есть,
stem и `1920x1200` совпадают. Path traversal остаётся fail-closed. Порядок
двух rectangle points нормализуется через min/max; микродопуск
`1e-9 px` допускает только floating-point след границы `-2.84e-14`, а не
реальный выход bbox за кадр. Report явно несёт
`normalized_point_order_records`.

Actual dry-run прошёл: `305` positive LabelMe JSON готовы к conversion,
`89` negative без JSON допустимы, `43` records нормализовали point order,
`failure_count=0`, `labels/*.txt` осталось `0 -> 0`. Apply/YOLO conversion,
split и model artifacts по-прежнему не выполнялись.

Controlled apply выполнен после подтверждения: source snapshot ID точно
`ar0234-close-range-person-alignment-v1-7ca5104ddcd29e22`, overwrite не
использовался. Созданы только `305` derived `labels/*.txt` с одним bbox класса
`0`; `89` negative изображений законно остались без `.txt`. Immediate validator
вернул `VALID`, `positive_pending_annotation=0`, `failure_count=0`, split не
создан и training не запускался. Derived inventory с SHA-256 каждого `.txt`,
source snapshot, converter commit
`f8db449958ddee58f71a044b57ebe98a264bd3aa` и timestamp находится в
`docs/datasets/ar0234_close_range_person_alignment_v1/yolo_derived_labels_v1/`.

Deterministic session-isolated split создан для того же frozen snapshot с
strategy `deterministic_session_stratified_pair_holdout_v1` и seed `20260915`.
Распределение: train `268` images (`221` positive, `47` negative), val `63`
(`42` positive, `21` negative), test `63` (`42` positive, `21` negative).
Каждый split содержит positive и negative evidence, daylight и artificial
sessions; все `394` images распределены ровно один раз, session overlap и
image overlap отсутствуют. `splits/` содержит lists, `dataset.yaml`, manifest,
SHA-256 split files и report. Это internal held-out split одного capture
environment, не доказательство generalization, training quality, yaw или
motion qualification. Training/model creation не выполнялись.

## AR0234 `person_upper_body` ONNX visual preview

Добавлен отдельный local visual-only preview для обученного one-class
`YOLO11n` ONNX artifact
`/home/stanislav/dev_ws/model_artifacts/ar0234_person_upper_body_yolo11n_v1/best.onnx`.
Перед inference runner проверяет SHA-256
`dde42238b5742f9c0b79c29863c44bc97b678aa75b86a4db5bb602a2d72c259c`.
Он использует только approved AR0234 stable by-id path, `1920x1200`, `MJPG`,
`30 FPS`, buffer `1`, делает letterbox в `640x640`, one-class YOLO11 decode и
NMS. Candidate confidence threshold по умолчанию `0.40`.

Каждый preview frame печатается как JSON-safe JSONL record без raw pixels:
model SHA, image size, threshold, class `person_upper_body`, bbox,
`center_x_px`, confidence, `reference_frame=ar0234_image_frame` и `units=px`.
Overlay существует только в памяти и ничего не сохраняет. Инструмент не
использует Haar locator, не меняет person-depth pipeline и не создаёт yaw,
turn, motor, ESP32, HTTP или network action.

`onnxruntime` намеренно вынесен в отдельный preview venv; setup и точная
команда находятся в
`docs/datasets/ar0234_close_range_person_alignment_v1/ONNX_PREVIEW_SETUP.md`.
Этот preview не квалифицирует yaw или движение.

### Первый AR0234 YOLO11 `person_upper_body` visual-only live replay

Первый live replay зафиксирован как visual-only evidence для
`best.onnx` с SHA-256
`dde42238b5742f9c0b79c29863c44bc97b678aa75b86a4db5bb602a2d72c259c`.
Это YOLO11n с единственным class `person_upper_body` и candidate confidence
threshold `0.40`. Внутренний Colab test сообщил precision `0.99755`, recall
`1.0`, mAP50 `0.995`, mAP50-95 `0.89608`; эти метрики относятся к этому
internal test, а не к квалификации SIE runtime.

В live human center replay все `33` присланных JSONL frames имели
`detection_count=1`, mean `center_x_px=995.104` и mean confidence `0.933`.
В live left replay `center_x_px` был около `541 px`, confidence `0.945..0.954`;
в live right replay `center_x_px=1457..1475 px`, confidence `0.896..0.953`.
При AR0234 intrinsic `cx` около `941 px` это подтверждает detection и
корректный horizontal image-space ordering left/center/right. В отдельном
live Teddy placement все присланные JSONL frames имели `detection_count=0`.

Preview record теперь несёт у каждого bbox evidence-only поля
`truncated_left`, `truncated_right`, `truncated_top`, `truncated_bottom`.
Они отмечают касание bbox границы `1920x1200`, не блокируют detection и не
являются gate. В текущих human replay bbox часто `truncated_bottom`, поэтому
этот факт должен сохраняться как quality provenance, а не скрываться.

Модель остаётся visual-only. Этот replay не доказывает точность yaw,
autonomy или qualification движения. Следующий этап: stationary
robot-mounted visual replay, без подключения модели к yaw, turn или motion.

### YOLO11 primary AR0234 evidence в supervised one-step demo

Для следующего supervised physical `ADVANCE 0.10 m` actual
`run_sie_static_target_mvp.py` использует локальный YOLO11n
`person_upper_body` как primary AR0234 image-space evidence. На каждом из
пяти общих live cycles YOLO получает тот же AR0234 frame, что и прежний
person-depth adapter, и сохраняет JSON-safe observation с
`SINGLE_TARGET`/`NO_TARGET`/`MULTIPLE_TARGETS`, bbox, `center_x_px`,
confidence, truncation metadata, model SHA и `source_cycle_id`.

Роли намеренно разделены: YOLO отвечает только за person image-space
observation/alignment evidence; существующий MP-PersonDet остаётся внутри
person-depth pipeline только как ROI source для текущего stereo metric
measurement; metric decision и bounded plan остаются существующими слоями.
YOLO target status использует тот же общий five-cycle evidence rule: latest
должен быть `SINGLE_TARGET`, требуется минимум четыре single targets, а
`MULTIPLE_TARGETS` блокирует действие. `NO_TARGET` не создаёт bridge plan,
HTTP request или motor command. `truncated_*` остаются quality metadata и
никогда не образуют новый hard gate.

Final JSON теперь несёт `yolo_primary_evidence`, metric measurement/decision
в `supervision`, generated `command_id`, `bridge_plan`, `terminal_esp32_record`
и `reobserve_required`. Для явно подтверждённого one-step trial execution
scope равен `SUPERVISED_DEMO_ONE_STEP_YOLO_PRIMARY`; это не меняет
`NOT_QUALIFIED` capability и не означает autonomy или motion qualification.

Минимально совместимый способ запуска описан в
`docs/datasets/ar0234_close_range_person_alignment_v1/ONNX_PREVIEW_SETUP.md`:
создаётся отдельный companion venv с OpenCV 4.14 и ONNX Runtime, а validated
MP-PersonDet environment не модифицируется. Камеры, ESP32, сеть и моторы при
этой разработке не запускались.
Отчёт и contact sheet:
`docs/datasets/ar0234_close_range_person_alignment_v1/labelme_consistency_audit_v1/`.
Отчёты находятся в
`docs/datasets/ar0234_close_range_person_alignment_v1/audit_v2/` и
`docs/datasets/ar0234_close_range_person_alignment_v1/frozen_capture_inventory_v1/`.


## 2026-10-16 remote-stop observation candidate

Prepared `v4_2_remote_stop_observed_v1`, source/observer hashes in `firmware/esp32/traction_control_v4_2_bounded_motion_api/remote_stop_candidate_manifest_v1.json`. This candidate changes `/stop` to immediate active braking with asynchronous encoder observation before terminal STOPPED; repeated stop does not restart observation, faults remain faults. Active requests return HTTP 202, so client compatibility must be reviewed. Host regression passes; ESP32 compilation, deployment and physical stopping bounds remain pending. Earlier physical evidence does not validate this changed path. See `docs/diagnostics/remote_stop_observed_candidate_v1.md`. No camera admission, range or motor authorization changes. Next: matching board build and stop-client review before arranging deployment.



### Remote-stop client/build preparation

Added a compile-only helper at `firmware/esp32/tools/build_remote_stop_candidate.py`, requiring an explicit FQBN and recording toolchain/source/binary provenance without upload. Reviewed bounded executor: no /stop sender exists in that module; matching STOPPED completion already leads to reobservation. New offline regression covers BRAKING through terminal STOPPED. Host checks pass; actual ESP32 compilation remains blocked by absent arduino-cli in the editing environment. Inventory the operator's laptop toolchain, then compile before deployment. Details and exact verification scope are in `docs/diagnostics/remote_stop_observed_candidate_v1.md`.


### 2026-10-16 deployed label verified; single remote-stop trial prepared

Operator reported Arduino IDE compile success (Flash 1,018,379 bytes; global RAM 53,740 bytes) and uploaded the candidate. Read-only status now reports build label v4_2_remote_stop_observed_v1, boot 2C0A9781CCBA9BD2, READY/no active command/no latch/zero PWM. Actual binary hash and toolchain metadata are not established by the label. Added `firmware/esp32/tools/run_remote_stop_trial.py`: read-only by default, explicit --execute performs one 0.10 m forward request followed by one stop and records current-session terminal/encoder evidence. Eight offline runner tests pass. Next: one operator-supervised stop trial, inspect its saved summary, then assess independent physical stopping measurements. Camera admission and capability qualification remain unchanged.


### First floor trial reviewed; remove telemetry wait before stop

First trial remote_stop_trial_20261016_180046_220e99d6 moved normally about 10 cm by operator report (95.2 mm encoder mean). It ended BOUNDED_TARGET_NOT_REACHED because left 94 was below lower bound 95 by one count. /stop arrived after natural braking/completion and returned NO_ACTIVE_MOTION; the remote-stop observation was not exercised. Status requests took 205/197/479 ms. Corrected runner now schedules stop 300 ms from movement POST start without intermediate status GETs; ten offline tests pass. Firmware and all distance/quality tolerances remain unchanged. Next: explicit stationary fault acknowledgement, then one corrected operator-supervised interruption trial. This does not resolve the measured status-channel latency for future camera-driven control. See remote_stop_trial_v1.md and its hashed first-trial review.


### 2026-10-16 interrupted stop confirmed; partial front geometry added

Corrected trial remote_stop_trial_20261016_181217_a36eace3 ended STOPPED/READY without latch; both wheels moved before stop, encoder mean final progress 14.4 mm and additional mean after brake onset 3.97 mm. The 602 ms observation is not a physical stop-time measurement. See hashed interrupted review. Operator confirmed lens front rim 210 mm behind robot front and block pitched 15 degrees upward. Added opt-in current-frame front geometry diagnostic: reconstruct selected points, undo R1, project forward and subtract 210 mm as a known term. Optical-to-rim forward offset remains unknown and full distance stays null; roll/yaw are unsurveyed assumptions. No admission, range or motor permissions change. Nine math/binding tests pass; actual Pi check and latency measurement pending. Use run_control_preview_front_geometry.sh with motors disabled; see robot_front_geometry_operator_v1.md. Do not repeat a board series for this calculation.


### Single physical front-plane comparison prepared

Front-geometry Pi run 20261016_184327: 96 target frames with coherent depth and partial front geometry, K median 2.4427 m, additional processing median 1.03 ms; 95/95 steady driver-declared frame ages within 250 ms (not exposure-to-command validation). Operator now placed a vertical 9x6/25 mm board 1500 mm horizontally from robot front. Added check_robot_front_board_distance.py to collect three frames, compare dense LR-consistent half-resolution board-plane points and matched corners against that reference, with no lateral/optical-normal pose gates and no fitted correction. Fourteen offline tests pass; actual capture pending. Reference uncertainty remains null. See front_board_distance_single_point_v1.md. This is one physical comparison, not a renewed distance sweep or a range activation.


### First front-board capture: supplementary corner gate blocked dense calculation

Operator report received 2026-10-16 19:11 Moscow: eight CORNER_EPIPOLAR_ERROR_EXCEEDED refusals, no dense frames. The initial runner gated both estimates and omitted rejected source images/residual numbers. Corrected the experiment tool to keep supplementary corner refusal separate, retain its unchanged 1.5 px threshold, compute dense board LR samples independently, expose a corner geometry warning and save all valid captured attempts/maps. Sixteen offline tests pass. One capture of the same unchanged 1500 mm setup is needed; no prior image exists for offline recomputation. No claim of valid calibration or physical accuracy is made from a dense-only numerical screen.


## 2026-10-16: physical-front comparison and original/current v7 geometry

The operator confirmed a 210 mm lens-rim setback and 15-degree upward block pitch. The stationary 1500 mm front-to-board comparison (9x6 inner corners, 25 mm squares) produced three nominal known terms with median 1.512272 m and frame-median span 5.49 mm, using 403–621 dense samples. This is not a physical depth error bound or offset calibration. The later approximate caliper estimate of 12.3–12.5 mm to a presumed optical centre is operator evidence only; its direction/projection and uncertainty remain unresolved.

All three corner comparisons refused: median rectified vertical residuals 2.10–2.14 full-resolution px. Offline independent coordinate recomputation and two corner detectors reproduced the mismatch. The original 15 holdout pairs, reprocessed with the byte-identical active v7, gave typical/worst pair medians 0.103/0.215 px. Source metadata and all 30 old image hashes matched. Partial spatial overlap also retained low old residuals (86 nearby old corners, median absolute residual 0.091 px). Thus current images agree with v7 substantially worse than the original images; the physical cause remains unproven.

The operator explicitly clarified that lens unscrewing/focus adjustment occurred BEFORE the 2026-09-28 source capture, not after. Do not attribute this mismatch to later lens adjustment. Next: test a small relative-rotation hypothesis offline on saved current pairs with held-out checks. Preserve active v7, thresholds, Measurement and motor boundaries. Full evidence: [v7 original/current comparison](../diagnostics/ov9281_v7_epipolar_comparison_20261016.md).


## 2026-10-21: current-cycle control-input shadow binding

Closed an actual wiring gap: the live node's generic no-input STOP now carries the existing draft assessment recomputed from the same current camera audit. Added control_input_shadow and per-cycle failed/missing checks; no threshold, calibration, activated range, Measurement or motor permission changes. Existing task-budget fields and old refusals remain; legacy admission_blockers are labelled separately. The offline analyzer uses the same binding. Nine host tests passed, four changed Python files compiled; ROS/Pi live integration and added latency remain unverified. Next: run the existing run_depth_admission_draft_replay.sh on the saved 91-cycle journal, inspect concrete reasons without another capture. See [control input shadow binding](../diagnostics/control_input_shadow_binding.md).

Operator continues with v7 and periodic checks. Offline small-rotation/vertical-shift hypotheses are compatible with the saved local residual but do not identify a physical cause or authorize correction. Wi-Fi migration confirmed by operator GET from Pi: SIE-Mobile, ESP32 http://10.138.186.229 (DHCP), build v4_2_remote_stop_observed_v1, boot DB48F24762C93392, READY/no latch/no active command/zero PWM. No motion command was sent.


## 2026-10-21: reviewed existing static 0.5–4.5 m v2 diagnostic mode

Operator verified v1 SHA 11b6ba36bf9a6ac1ec15f7156c6696b4c67d710023de62112343ca4625c37d0a and uploaded v2 SHA c835a304cc2758843747400c30f09a567b5ac74ebfd7908ea8ee14a013f519d9; both bind the same v7/AR calibration and matching extrinsic. The 99-cycle live v1 preview has correct per-cycle STOP binding, added assessment median/max 0.208/0.306 ms; 98/98 steady coherent driver ages within 250 ms and host median/max 195.3/242.2 ms. All 99 range refusals arose from selected v1 versus optical Z ~3.1484 m. This does not establish physical error or command age.

Found diagnostic subclasses intentionally skip static policy interpretation. Added a separate SHA-pinned v2 diagnostic launcher and gate BEFORE current-target stereo: single target, top/left/right complete, two observations, <=12 px centre and <=10% area change, <=5 s gap. No frontend selection relaxation. First/pending/motion/invalid/lost-source conditions cannot admit; all control previews remain STOP. Original v1 launch remains default. Added counterfactual offline replay on saved 99 cycles, preserving sources and recorded calibration bindings. Sixteen tests pass, including comparison with existing static producer's actual temporal method; actual uploaded v2 hash/policy verified. Python compilation and shell syntax pass. Next: run run_existing_static_v2_replay.sh on Pi, without cameras; review STATIC_V2_REPLAY before arranging a live v2 check. See [existing static v2 preview](../diagnostics/existing_static_v2_preview.md). PROJECT_CONTEXT and activation/calibration files unchanged.


## 2026-10-21: live static-v2 preview and late terminal stop review

Live explicit static-v2 preview produced 100 records: initial PENDING/TARGET_UNAVAILABLE, 98 masked-depth diagnostics/static-gate PASS, one cancelled shutdown. No MOTION_DETECTED event was recorded, so the instructed physical movement/refusal branch is not field-confirmed. All previews STOP; active-range failures disappeared. Steady host median/max 195.9/242.2 ms, driver age <=250 ms in 97/98 (AR maximum255.4 ms); added control assessment median/max0.206/0.240 ms. Median optical Z3.4137 m, span19.3 mm, partial front known term3.1505 m. This is stability and conditional diagnostic range, not physical accuracy or motion admission.

Separately authorized supervised drivetrain trial remote_stop_trial_20261021_120454_e8ea9e7f requested0.10 m and one stop on SIE-Mobile. Operator observed straight ~50 mm travel then rest. Both POSTs accepted; stop dispatched after300.065 ms. A subsequent status read timed out, saved UNKNOWN preserved. Later read-only GET matched same boot DB48F24762C93392 and command remote-stop-b2eb02a4c0224985ad236d4d33dcb7e4: STOPPED/READY/no active command/no latch/zeroPWM, observation complete. Encoder total47.6 mm; post-brake proxy mean21.3303 mm (22right/21left counts), not a physical post-request bound. Observation608 ms is not stop time. Source-hashed review: remote_stop_trial_20261021_late_terminal_review.json.

Fixed only post-stop status observation in runner: retry direct/wrapped TimeoutError reads within unchanged5 s overall deadline, cap remaining read time; never retry either POST.13 host tests pass and2 files compile. Firmware, actuation thresholds and camera admission unchanged. Do not repeat movement solely to reproduce the recovered timeout. Next work remains the camera-to-control admission/experimental connection; current camera preview stillSTOP and is not the trigger of this standalone drivetrain trial.


## 2026-10-21: operator-selected experimental 500 ms freshness limit

Operator explicitly selected a 500 ms experimental limit. Current control preview now declares experimental_freshness_500ms_v1 and 0.5 s; a separate non-actuating draft policy uses the same limit. The original 250 ms policy remains unchanged and historical unlabelled audits continue to use it. Reports retain within_250ms as a comparison and add within_500ms_experimental. Driver-to-result age remains a prerequisite, not exposure-to-command certification; command-age check remains UNKNOWN with explicit 0.5 s requirement. All physical, local-quality, obstacle, range, static and authorization checks remain; STOP and disabled motors preserved. At 0.15 m/s, 500 ms corresponds to 75 mm cart travel (37.5 mm more than 250 ms), excluding target motion. Twelve host unit tests pass, three Python files compile and shell syntax passes. No camera or motor run performed. Next: use the existing static-v2 diagnostic launcher with this explicitly labelled limit; do not infer motion admission from freshness alone.


## 2026-10-21: separate operator-confirmed V7 one-step experiment

Implemented run_v7_supervised_one_step.py/.sh: no execution by default; explicit one-use local confirmation precedes new camera frames; optional existing static-v2 launcher; volatile depth-one topic; pinned source/profile/model identities and selected-instance binding; recomputed diagnostics and legacy coherent-MAD veto. Independent operator action is logged separately from unchanged camera STOP/unknown Measurement admission. Operator supplies front clearance and confirms stationary/facing/clear-path/cutoff conditions; no fabricated physical validation. Existing controller preflight then last-moment <=500 ms driver-age check precedes a single 0.10 m POST and existing mandatory stop-attempt/terminal observation. Slow preflight yields no POST. No subsequent step, turn or retry movement. Existing remote-stop runner gained an optional pre-move veto and READY/zero-PWM terminal confirmation. 32 offline tests pass; four Python files compile; shell syntax passes. Hardware/ROS validation pending. Do not claim guaranteed physical stop or <=500 ms ESP32 acceptance: blocking POST/network/host failure limits remain explicit. See docs/diagnostics/v7_supervised_one_step.md for exact launch and scope. PROJECT_CONTEXT and canonical admission unchanged.
