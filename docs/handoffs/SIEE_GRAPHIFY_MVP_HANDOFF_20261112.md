# SIEE / Fast Shadow / Graphify: технический контекст и журнал продолжения

**Current continuation — 2026-12-03.** ARCH-014 audit completed, remediation partial, compliance open. Executable revision `9df383751ea2cc8e06eee274b28ba8a2239b09bc` passed 130/130 software tests, including the m2Z9MY mock regression. This revision has no Pi deployment or physical validation. Firmware and Precision Approach are unchanged. [Current handoff](SIEE_ARCH014_HANDOFF_20261203.md)

**FACT — 2026-12-03 extraction.** The current local AST snapshot is based on
executable revision `9df383751ea2cc8e06eee274b28ba8a2239b09bc`. It has
9,311 nodes and 25,014 edges. See the [current handoff](SIEE_ARCH014_HANDOFF_20261203.md#graphify)
for the digest, artifact path and extractor coverage limits.

**Historical continuation — 2026-12-02.** [Nav2 integration handoff](SIEE_NAV2_UNIFIED_UART_HANDOFF_20261202.md). Velocity Smooth is the owner-accepted working baseline (source `445c994854cc44f06ec1ca7056e12a3408d489d5`). Next: Nav2 integration and autonomous LiDAR/SLAM exploration of the entire accessible apartment, then return RGB/stereo object detection and distance measurement after confident autonomous movement. Historical checkpoints, original failures and qualification limits below remain unchanged. No general navigation or powered-motion admission.

**Актуальная точка 2026-12-02:** см. новый Nav2 integration handoff выше. Предыдущие срезы исторические; AST не обновлялся.

**Версия документа:** 1.5  
**Срез знаний:** 2026-11-23 (ESP32 v11-v13 brake evidence; Graphify AST last extracted 2026-11-16/db8097e)
**Проект:** Spatial Intelligence Evidence Engine (SIEE; технические идентификаторы `sie` сохраняются)  
**Историческая ветка восстановления:** `codex/shadow-turtlesim-follow-20261111`; **предыдущая ветка Face/Body:** `codex/siee-live-identity-preview-v1-20261119`; **текущая FAST MVP checkpoint:** `codex/siee-person-follow-mvp-20261120` (никакого неявного merge в main)  
**Назначение:** передача накопленного инженерного контекста между ChatGPT, Codex и другими LLM; сохранение истории проверенных решений и экспериментов; использование Graphify для ускорения разработки мобильного MVP.  
**Статус:** рабочий handoff, **не** Engineering Specification, не разрешение на физическое движение и не замена `PROJECT_CONTEXT.md`.  
**Репозиторий:** `https://github.com/stanisked/SIE`  
**Связанный основной чат:** `https://chatgpt.com/share/6af5d654-c47c-83ed-8615-e224c3f8ae10` (в момент подготовки ссылка не открывалась; содержание этого чата не считалось независимо прочитанным).

**Продолжение от 13 ноября:** результаты текущего Fast Shadow и границы успеха добавлены в §11. Пункты §0 и §13 сохраняют исторический срез 12 ноября.

**Актуальный результат 15 ноября:** motor-off Fast Shadow удерживает диагностический ID движущегося человека при видимом торсе и обрезании изображения сверху; OV9281 даёт текущую глубину торсовой поверхности. После долгого выхода из кадра новый ID появляется после двух текущих RGB/маска/торс циклов `PAUSE`, затем сохраняется 102 цикла. Подробный первичный разбор: `docs/diagnostics/shadow_fast_moving_person_track_20261115.md`, код `d00d4e0949c291ae86b45f80c5c7c0a49ce1b472`. Ранее выполненные калибровка и физические тесты стерео остаются основой оценки расстояния для MVP. По решению оператора допустима погрешность порядка нескольких сантиметров; планируется дополнение LiDAR. Следующий шаг: соединить текущую RGB-цель и глубину с существующим UART управлением моторами и подруливанием, затем проверить движение тележки по этой цели под наблюдением. Текущий прогон сам по себе не подтверждает motor-on following или канонический `Measurement`.

> **Принцип документа:** писать только то, что подтверждено конкретным исходником, тестом, журналом или сообщением оператора. Разделять **ФАКТ**, **ГИПОТЕЗА**, **РЕШЕНИЕ** и **НЕ ПРОВЕРЕНО**. Указывать источник и состояние кода, к которому относится утверждение. Не переписывать прошлое задним числом: новые результаты добавлять в журнал изменений.

---

## 2026-11-26: Step 57 diagnostic freeze (FACT / DECISION / OPEN)

**FACT** The local November 16 `graph.json`, `GRAPH_REPORT.md` and
`graph.html` matched their recorded SHA-256 values. The graph represents
`db8097ea4239dcf45ef7598c831a45648d2498fd` with 4,599 nodes, 13,658 edges
and 300 communities. Step 57 performed no extraction or indexing. Use the
live monitor, Vision Core and ROS launch sources for current dependencies.

**DECISION** `TEMPORAL_ASSOCIATION_DIAGNOSTIC_COMPLETE` closes the diagnostic
timing milestone. **OPEN** The next source audit traces the spatial transform
chain and calibration provenance. [Step 57 evidence](SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md#step-57-diagnostic-baseline-freeze-2026-11-26) ·
[Spatial Association v1](SIEE_THREE_SENSOR_SPATIAL_ASSOCIATION_HANDOFF_20261126.md).

## 2026-11-25: Temporal Association three-sensor / Pi (ФАКТ / РЕШЕНИЕ / ОТКРЫТО)

**Новый основной handoff для перехода между чатами:** [SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md](SIEE_TEMPORAL_ASSOCIATION_HANDOFF_20261125.md). Он хранит полную последовательность шагов 29, 33–46, SHA256 первичных приватных Pi-артефактов, точное состояние Гитхаб веток и один следующий тест. Настоящий журнал Graphify остаётся историческим и **не заменяет** указанный handoff.

**ФАКТ / Git:** рабочая диагностическая ветка `codex/siee-ld19-observation-diagnostic-v0-20261125` оформлена PR #13 `OPEN DRAFT` на `codex/siee-person-follow-mvp-20261120`, не слита с `main`. Последний известный Graphify AST от **2026-11-16** `db8097ea4239dcf45ef7598c831a45648d2498fd` (4599 узлов / 13658 рёбер / 300 сообществ); новый Graphify-скан НЕ производился. Не утверждать, что новые файлы появились в этом графе.

**ФАКТ / поток:** у LD19 `LaserScan.header.stamp` является ROS-меткой конвертации/публикации, **не** физического времени сканирования. После прогрева подписки Pi получил 30/30 LD19 ROS заголовков и callbacks в интервале ~3.012с одновременно с AR0234 1920×1200 MJPG и OV9281 2560×800 MJPG. Same-boot Host Timebase Bridge диагностически сопоставил V4L2 MONOTONIC метки драйвера с host REALTIME. Оригинал `three_sensor_warmed_20261125T161626Z_2035.json` приватный на Pi, SHA256 `6a12065b778f3e3476e8fab4286f542d0dfa6c7bbe9d79f227002817fe22f836`.

**ФАКТ / алгоритм:** при RGB-anchored replay 44/44 RGB-кадров имеют уникальные Stereo-метки и 44/44 независимые ссылки на 30 LD19 ROS заголовков; SHA derived `ad0864c74d8998d67ca8eee57bb8a462e0dc4620c048e9e0cb5ec8f0c0e7a213`. Результат обязательной тройки 43/44 был обусловлен избыточной проверкой Stereo↔LD19, не ошибкой пары RGB↔Stereo. Explicit-time историческая проверка свежести: 44 записи, из них 3 одновременно свежи в выбранный момент на 10мс после окна при *испытательном* пороге 250мс; SHA `65449331056ce5e2ad25c300c6403fb8ac6f4b7087db639452fc867bbea9b381`. Causal-availability аудит шаг 46 подтвердил 44/44 пары уже доступных кадров в момент получения RGB и 44/44 отдельных LiDAR-header links при 0мс ожидания. Плюс 20мс ожидания не добавили пары, а увеличили возраст. Эти 44/44 относятся к **сохранённым выбранным latest-V4L2 кадрам**, а не к live end-to-end YOLO циклу.

**ФАКТ / зависимости нового исходного кода:** `ros2/sie_ros2/sie_ros2/host_timebase_bridge_v1.py` → `temporal_association_diagnostic_v1.py` (offline independent RGB↔Stereo and RGB↔LD19) → `temporal_association_freshness_v1.py` (явное время оценки, возраста, устаревшие/будущие метки, отказ при expired bridge). CLI `temporal_association_offline_probe_v1.py` и `temporal_association_freshness_offline_v1.py` используют приватные SHA-verified JSON. Потенциальное live подключение должно учитывать `latest_v4l2_capture.py` и `ar0234_ov9281_control_preview_node.py`, где уже есть разные семантики `select_latest_pair()` и `select_stereo_during_rgb()`; не заменять их без отдельного испытания. Это карта **по чтению исходников**, НЕ результат Graphify extraction.

**РЕШЕНИЕ / proposal только диагностическое:** использовать RGB как temporal anchor для текущей цели и Stereo, LD19 привязывать отдельно по ROS *conversion/publication* времени; сохранять source/cycle/evidence, units/reference_frame только где подтверждены. `reference_frame=UNVERIFIED_IN_CAPTURE` у камер, `confidence=None`; сопоставление по времени не даёт метрического `Measurement`. Все `Measurement/World State/motor` admission false, пороги 25/50/250мс экспериментальные. Публичная ветка содержит summary/код/docs, приватные исходные данные остаются на Pi.

**ОТКРЫТО:** live Shadow Timing Monitor (read-only), реальный receipt/processing/result-ready age, ROS clock `use_sim_time` в работающем драйвере, физическое laser acquisition timing, camera optical frame и extrinsic calibration applicability. **Отдельно** действует ESP32 v13 FAULT от 2026-11-23, питание приводов после него не подтверждено как OFF. Новая работа не должна запускать моторы/ESP32; проверить физическое питание до эксперимента.

**Следующий проверяемый шаг:** один opt-in motor-off live Shadow Temporal Association monitor, записывающий receipt/selection/processing timestamps и причины отказов без изменения `Vision Core` target/depth/control и без разрешения UART команд; синхронно сверить SHA и статус private evidence в GitHub PR #13. Не запускать новую Graphify extraction и не обещать обновлённый граф без отдельной реальной операции.

---




## 2026-11-23: ESP32 brake continuity dependencies (FACT / OPEN)

**Current source commits:** v11 `b07fbd9c`, v12 `1de64385`, v13 `77067e47` in `codex/siee-person-follow-mvp-20261120`; no automatic merge to main. UART `vision_core/tools/uart_http_transport.py` → ESP32 `handleUartFrame()` / `handleShadowTurn()`; independent `steeredSafetyTask()` → `brakeMotorsWithTrace()` → `GET /fault-diagnostics`; main loop `updateMotion()` / `enforceBoundedEncoderLimit()` → `beginBoundedBraking()` / `updateBoundedBraking()`. v13 removes Coast prior to Brake in the bounded handoff, but remains FAULT on one raised-wheel 8° trial (R/L 15/13 at brake, 27/25 final; +12/+12, request-to-write 38 µs). v12 likewise FAULT (+13/+13, 37 µs); no material improvement proven. Read [current handoff](docs/handoffs/SIEE_PERSON_FOLLOW_V13_BRAKE_CONTINUITY_HANDOFF_20261123.md) and [diagnostic report](docs/diagnostics/siee_esp32_brake_v11_v13_20261123.md). Do not infer actual TA6586 electrical outputs from software calls; operator has no oscilloscope. Proposed v14 encoder-time/mode instrumentation has NOT been implemented, built or tested. v13 archive/off-Pi backup and physical power-off after the trial require confirmation.

**Graphify provenance:** this dependency description is from source inspection, not a new Graphify scan. The latest confirmed AST remains 2026-11-16 `db8097ea4239dcf45ef7598c831a45648d2498fd` (4599 nodes, 13658 edges, 300 communities). Existing FAST floor follow results and canonical Measurements remain separate.

---

## 2026-11-20: FAST V4L2 and supervised moving-person floor checkpoint (ФАКТ / РЕШЕНИЕ / OPEN)

**Revision history:** 2026-11-20: appended verified camera-capture comparison, v10 UART preflight behavior, physical steering trial, source/evidence checkpoints, integrity and handoff boundaries. The previous 2026-11-19 live Face/Body / ReID results remain intact and are not declared resolved.

**Current source and provenance:** Pi checkout `/home/elwis/dev_ws/sie_live_identity_20261119`; Git branch `codex/siee-person-follow-mvp-20261120`, source checkpoint `cc64873d766ee8ab77df54ca071aa4cce931e3c8` and evidence checkpoint `315d61c5b76c4a25a4f68fc9c3d206b732dbc775`. GitHub remote SHA matched the latter on 2026-11-20 (operator output). The remote is PUBLIC. Do not assume these commits are in main; local Pi after push tracks the corresponding `origin/` branch. Keep `.before_*` backups and ephemeral launchers out of the public Git tree.

**Exact runtime dependency map:**
- `vision_core/tools/run_shadow_fast_preview.sh`: switches `SHADOW_FAST_RUNTIME_PROFILE` between `baseline` (YOLO 256x384, one V4L2 buffer) and opt-in `fast_192x320_4buf` (YOLO 192x320, four V4L2 buffers). It leaves v3 detector and existing activated/calibrated sources unchanged unless separately overridden.
- `vision_core/tools/stream_v4l2_mjpeg.c`: `SIE_V4L2_BUFFER_COUNT=1|4` controls `VIDIOC_REQBUFS`; driver-reported actual allocation is included in frame provenance. Capture copies the dequeued MJPEG payload and requeues the driver buffer before pipe output. One-buffer native capture delivered ~half the driver sequence rate, while four buffers delivered essentially full RGB/stereo rates, without changing driver timestamp offset substantially.
- `vision_core/tools/uart_http_transport.py`: maps read-only `/status-compact` to UART `STATUS_COMPACT`. Its transport intentionally does not retry motion requests.
- `vision_core/tools/shadow_uart_compact_status.py`: NEW REQUIRED source file; `expand_status()` maps compact v9/v10 wire status into full status keys for the existing Shadow supervisor contract. Without this file `run_shadow_uart.py` import fails; include it in any restore.
- `vision_core/tools/run_shadow_uart.py`: recognizes ESP32 `v4_2_uart_shadow_v10_turn_guard_settle`, negotiates compact status after full initial status; keeps full final STOP proof. New one-time retry applies **only** to first `GET /status` after `UART_REPLY_TIMEOUT` (not `UART_SEND_TIMEOUT`, not POST commands, not in-motion status errors). Existing readiness and safety checks remain enforced.
- Control-preview ROS, segmentation worker, range gate, UART shadow bridge, ShadowSupervisor and calibration files were not modified in the two 20-Nov source/evidence checkpoint commits; their preexisting behavior, including the 500 ms age gate and diagnostic-only depth semantics, remains in force.

**20-Nov captures, motor-OFF independent evidence:** Initial 256x384/1-buffer run (`shadow_fast_20261119_224755`, 31.35 s) RGB/stereo native 15.54/30.15 FPS, median processing 264.8 ms, p95 processing 318.4 ms, derived stale share 23.1% and max stale gap 151.1 ms. `192x320/4-buffer` (`shadow_fast_20261120_105226`, 40.37 s) verified shape `(1,3,192,320)` and four allocated buffers on both sensors in 163 analysed JSON files; RGB/stereo native ~29.98/59.98 FPS, median processing 240.45 ms, stale share 7.2%, max stale gap 53.1 ms. Launcher summary counted 161 camera cycles / 157 FOLLOW_ELIGIBLE / 4 PAUSE / 0 dropped journal / 0 errors. `256x384/4-buffer` control (`shadow_fast_20261120_104214`, 40.37 s) had median processing 291.3 ms and stale share 34.4%. The comparisons span different scenes and resolutions; they support *candidate selection*, not isolated causality. Per-cycle age is driver-declared SOE, not independently verified physical exposure timing. Increased native FPS is not itself proof of lower motion PAUSE probability.

**UART first-connect retry tests:** Software mock: initial `UART_REPLY_TIMEOUT` then success => two GETs and `SESSION_ENDED`; two reply timeouts => `STOPPED_ON_REFUSAL`; `UART_SEND_TIMEOUT` => no retry; no motor commands in any test. Real UART status-only run `uart_initial_status_real_bx4bqfyx`: HTTP 200, v10 firmware, `READY`, left/right PWM=0/0, no FAULT, one GET and zero retries. An earlier attempted FAST physical session `shadow_fast_20261120_110052` failed before commands due UART_REPLY_TIMEOUT, and ROS shutdown reported an invalid context; no motion result can be inferred from that failed session.

**Supervised physical floor test 20-Nov:** `shadow_fast_20261120_111329/bridge.jsonl`, 1118 records. Supervised `--execute --supervised-experimental --edge-turn`, FAST profile, segmentation_mask, 0.300-m segment request. Outcome `SESSION_ENDED`, 19 START/RESUME, 41 STEER, eight PAUSE, zero edge-turn operations, zero feedback-timeout PAUSE, terminal controller READY, PWM 0/0, no fault. Encoder-derived first five intervals ~0.267-0.287 m, median over 19 intervals 0.0841 m, aggregate encoder interval total ~2.77 m (not displacement ground truth). OPERATOR OBSERVATION: the cart initially traveled in longer segments and visibly steered toward the person following left and right lateral steps; when separation approached ~1 m it transitioned to short steps and stopped at ~0.60 m physical gap between base front edge and leg, while a wall prevented the person from stepping back. This demonstrates bilateral on-floor follow/steer for *this supervised bounded scene*, not an independently validated heading, physical stereo-frame accuracy or sustained safe autonomous trajectory.

**Evidence inventory and public/private boundary (updated 20-Nov):** Primary raw `bridge.jsonl` SHA-256 `2525732072d85c2ecb10182af751a7190ae116449374c85eff50ac2f84af0302`; public `docs/evidence/20261120/SHA256SUMS.txt` contains hashes of 816 files in five experimental run directories; `docs/diagnostics/siee_person_follow_physical_mvp_20261120.md` is the short review. Private evidence archive on Pi `/home/elwis/.local/state/sie/checkpoints/siee_person_follow_evidence_20261120.tar.gz` SHA-256 `25025941d2bbf93708838461ba39cafbdc28aa185f90bef581d2ff0eee6c5376` was copied to `/home/kestabor/siee_private_backups/siee_person_follow_evidence_20261120.tar.gz` on the laptop, and the operator verified the exact same SHA-256 (`SIEE_PRIVATE_EVIDENCE_BACKUP: PASS`, `-rw-------` permissions). Raw logs remain outside public Git; this verifies a second copy of the 20-Nov archive, not a recurring backup. The v10 firmware *source* was separately recovered and committed, but the flashed binary digest remains unverified. Do not mistake a Graphify graph or diagnostic control-preview `motors=DISABLED` for a live admitted SIEE Actuator Decision.

**ESP32 v10 source and Git dependency closure (FACT, 2026-11-20):** After recovering the matching Arduino sketch on laptop, the operator copied exactly three files (excluding `.ino.before_turn_start_pwm`) to Pi and verified SHA-256 twice, then committed and pushed them to the public working branch as `d6ad93c848e73d9459ee3ea76c7b4e3a909c88e8` (local/remote Git HEAD equal; `ESP32_V10_GITHUB_CHECKPOINT: PASS`). Restore path `firmware/esp32/traction_control_v4_2_uart_shadow_v10_turn_guard_settle/`:

- `traction_control_v4_2_uart_shadow_v10_turn_guard_settle.ino` SHA-256 `7fd5433b6157b5f8664834d6c26a3df11b4c39c8d8bd2abc83bc02a07c7adde4`
- `command_replay_guard.h` SHA-256 `be68d55c7052fc836780000ba7604164a9d5b43b3714f270ec94a7b27244e3d4`
- `remote_stop_observer.h` SHA-256 `b67dc0dda8702b30852723469fcc7db8440e354c76ace3e2bd7ccbfc59e641e3`

The `.ino` contains `FIRMWARE_BUILD_ID=v4_2_uart_shadow_v10_turn_guard_settle`, `STATUS_COMPACT`, `SHADOW_TURN_GUARD_MAX_DRIVE_MS` and `REMOTE_STOP_SETTLE_TIMEOUT`, and includes both headers. A v9-v10 main-sketch diff showed 20 inserted / 5 deleted lines; this is not a complete binary diff. **Unverified:** compilation of this restored tree into the exact installed binary or a flash readback/hash. No ESP32 flash, motor activation, canonical contract change, calibration change or Graphify AST regeneration occurred during source preservation. Recover a build/flash provenance hash later if needed, without claiming source-build equivalence now.

**DECISION / OPEN:** `fast_192x320_4buf` is the next supervised MVP candidate, `baseline` is preserved and regressed; active calibration and SIE canonical contracts unchanged. The optional async Face/Body identity preview still suffers 18/18 late in its separate 19-Nov run, so it is not authorized for motion. Next practical test: more open floor with safe drive power cutoff and person moving continuously ~1.5-2.0 m ahead, including bearing reversal and fresh paired RGB/depth, measure duration and PAUSE/STEER alongside physical trajectory. Separately verify fresh target-loss STOP and safe re-entry. LiDAR D500 sensor fusion, accepted canonical Measurement, accurate independent yaw, and unsupervised collision safety are OPEN. The latest verified Graphify AST remains dated 2026-11-16 at `db8097ea4239dcf45ef7598c831a45648d2498fd` (4599 nodes / 13658 edges / 300 communities); no new AST extraction was performed on the 20-Nov branch.

---

## 2026-11-19: Live Face/Body and physical floor FOLLOW/STEER (ФАКТ / РЕШЕНИЕ / OPEN)

**Первичный отчёт:** `docs/diagnostics/siee_floor_follow_face_body_status_20261119.md`; новый чат: `docs/handoffs/SIEE_PERSON_FOLLOWING_CHAT_HANDOFF_20261119.md`; текущая Git ветка `codex/siee-live-identity-preview-v1-20261119`. Изменение касается инженерного журнала, не расширяет Data Contracts, диапазон применимости калибровки или автономный motor admission.

**Код:** `control_preview_mask_worker.py` + `preview_mask_surface.py` → `preview_mask_client.py` → `ar0234_ov9281_control_preview_node.py` получают exact-cycle выбранную маску и исходный RGB crop. `shadow_live_identity.py` запускает асинхронный latest-wins YuNet/SFace + OSNet и existing `FaceAnchoredTarget` как отдельный диагностический поток (`SHADOW_IDENTITY_PREVIEW=1`, `/sie/diagnostics/ar0234_ov9281/identity_preview`). Синхронный UART `shadow_live_bridge.py`/`run_shadow_uart.py` не читает identity decisions; `person_001` не подтверждается по некалиброванным cosine. Git кодовый checkpoint до обновления документов `8e079a97c37db9f78e614f9e165b3639180954b0`.

**Off-line source:** 143 camera cycles, 11 retained snapshot inputs, 7 later face appearances. Track `:1` lost at 34 and new `:2` at 73. ReID cross-Track OSNet masked cosine median 0.77758, positive-only. 23/23 targeted coordinator+replay tests PASS; replay `TARGET_LOST=132` означает **нет сохранённой картинки на этом цикле**, не физическую потерю человека.

**Live worker с моторами OFF:** 18 исходных записей `identity-preview.jsonl` SHA256 `6b9f570222c98647eeffeae3daef65dfc7cebeb3b49aa7b10fe788868e7b210e`, 15 SFace лиц и 3 no face, треки 12/1/5 для `:1`/`:2`/`:3`. Все 18 `LATE_DIAGNOSTIC`, задержка median 625.605 мс (min 546.61/max 762.86), coordinator 18/18 `STALE_OR_UNBOUND_RGB_MASK`, `identity_supported=false` и `motor_authorized=false`. Камерный summary при Worker ON: 112 циклов, 67 FOLLOW_ELIGIBLE, 45 PAUSE, 19 driver-age >500 ms, host max 696.76 ms. CPU contention остаётся **ГИПОТЕЗОЙ**, не доказанной профилированием.

**Floor trial с Worker OFF:** `/home/elwis/.local/state/sie/evidence/shadow_fast_20261119_181125/bridge.jsonl`, копия `bridge(20261119-151320).jsonl` SHA256 `e48fa59526e2f882649156036f89537a425c943dbf1e73fbc3794615c24476e6`; 281 JSONL records. 6 supervised forward segments (START + 5 RESUME), 3 PAUSE, 12 STEER attempts (10 accepted 200, 2 rejected 409). ESP32 firmware reported `v4_2_uart_shadow_v8_short_forward_completion`, applied biased driving 34 cycles; final STOP, READY/STOPPED/PWM0/0/fault=null. `single_person_reacquires=0`; `edge_turns_started=0`. Оператор видел, что тележка подошла к нему и **физически подруливала к человеку**, когда он шагнул влево относительно себя (вправо на изображении камеры). Факт подтверждает движение вперёд и подруливание **в одну сторону**, но не обе стороны, не точность остановки, не непрерывную автономность и не сохранение person_001 после потери.

**NEXT:** supervised bounded loss → STOP → fresh RGB/depth re-entry на работающем `SHADOW_IDENTITY_PREVIEW=0` с доступным аппаратным отключением приводов; все командные статусы, terminal PWM и fault сохранять. Отдельно motor-off оптимизация worker latency, отрицательные Face/Body контрпримеры. Не повторять статические проверки и поднятые колёса, которые уже закрыты.

**Graphify provenance unchanged:** последняя AST `extract --code-only` сделана 2026-11-16 на `db8097ea4239dcf45ef7598c831a45648d2498fd` (4599 nodes, 13658 edges, 300 communities), никакой новой AST extract для 19-Nov ветки не выполнено.

---

## 2026-11-17: экспериментальная ветка и проверенный физический контур (FACT / OPEN)

**Источник точного итогового checkpoint:** `docs/diagnostics/siee_status_20261117.md`, идентичный файл в восстановительной baseline-ветке и ветке v7. При восстановлении сравнивать со свежим `PROJECT_CONTEXT.md`; здесь записаны зависимости, результаты и ограничения для работы с Graphify и кодом. Не подменять этим подтверждённые калибровки и Data Contracts.

**Ветки:** `codex/shadow-turtlesim-follow-20261111` остаётся назначенной исходной точкой восстановления. Код RGB Edge Recovery и timing replay находится в `codex/shadow-rgb-edge-recovery-20261117`. Её descendant `codex/shadow-short-segment-brake-v7-20261117` содержит актуальную v7 firmware и Python UART compatibility, но сама baseline-ветка 20261111 не получила скрытого слияния этих исполняемых изменений. После синхронизации документа обе ветки содержат этот журнал продолжения.

**Физический FOLLOW/STEER:** `bridge(3).jsonl` (157 JSONL сообщений, операторское напольное испытание 17-Nov) содержит 6 моторных сегментов, 4 STEER, один идентификатор AR0234 `ar0234-audit-track:8144989e0438cf10:1`, последовательно измеренную экспериментальную person-depth от ~1.740 м до ~0.732 м. Оператор видел реальную смену ориентации у края RGB кадра уже после остановки движения вперёд. Но ни одного `/shadow-turn` в журнале нет; `shadow_turns_started=0`. Записывать физическое подруливание как успешный independent `RGB Edge Recovery TURN` запрещено без нового измерения.

**ESP32 v5 короткий сегмент:** команда 0.042 м, начало BRAKING при 0.0466 м, финиш по энкодерам 0.0635 м, `STEERED_CENTER_LIMIT` после прежнего hard envelope 0.062 м. Fail-safe остановка PWM 0/0 не означает успешного follow standoff.

**Edge Recovery software:** same-ID RGB edge hint + prior associated depth для одного bounded paused turn <=8°, 3.0 с maximum age **только для TURN**, fresh paired RGB/Depth mandatory before forward; different or reidentified ID refuses cached edge; 13/13 targeted tests PASS. Отдельный физический turn и post-turn continued follow OPEN.

**ESP32 v7:** `firmware/esp32/traction_control_v4_2_uart_shadow_v7_short_forward_brake/` включает independent early brake на 0.100-м-и-короче steered-forward сегментах в STARTING, без увеличения hard wheel/center/heading limits. Четыре targeted tests PASS. Собрана/записана через ноутбук и Arduino IDE 2.3.11, `ESP32 Dev Module`, `/dev/ttyUSB0`: 508199 B flash, 72320 B globals, `Hash of data verified`. После подключения обратно к Pi через `/dev/ttyAMA0`: UART GET /status HTTP 200, `firmware_build_id=v4_2_uart_shadow_v7_short_forward_brake`, READY/fault=None/PWM0/0.

**Сравнимые одиночные v7 тесты 0.042 м:** raised wheels: ранний trigger=26 counts при threshold=26, settled travel=0.0193 м, `PARTIAL_PROGRESS`, no fault. На полу: trigger=27/26, settled travel=0.0228 м, `PARTIAL_PROGRESS`, no fault. Это подтверждает раннее электрическое торможение, **но не завершение требуемого 42-мм движения**. В реально прошитой v7 `STEERED_SHORT_BRAKE_RESERVE_M=0.030f`; значение `0.017f` обсуждалось как **ГИПОТЕЗА для следующей ревизии**, не записано в бинарник и не тестировалось. Не считать прогноз ~35 мм физическим замером.

**Обязательная проверка при продолжении:** следующее действие — отдельная, явно различимая ревизия для настройки short forward brake, Arduino IDE Verify/Upload по уже установленному маршруту (Pi scp → ноутбук → IDE), один поднятый и один напольный bounded test с журналом PWM, fault, final encoder counts и terminal `SUCCESS`/`PARTIAL_PROGRESS`. Только после повторно проверенного короткого сегмента можно возвращаться к отдельному `SHADOW_TURN` / fresh RGB-OV9281 pair / `RESUME`. Диапазон диагностической дальности 0.5–4.5 м, цель остановки 0.5 м от переднего борта, LiDAR D500 fusion ещё OPEN.

**Graphify snapshot boundary:** приватная папка `Graphify_AST_db8097e_20261116` (`graph.json`, `graph.html`, `GRAPH_REPORT.md`) отражает только commit `db8097ea4239dcf45ef7598c831a45648d2498fd`, 4599 nodes / 13658 edges / 300 communities. Инкрементальная индексация исходников 17-Nov **не проводилась**; граф 16-Nov остаётся историческим, даже после сегодняшних правок Markdown. Не переписывать его `GRAPH_REPORT.md` как будто он построен по v7.

## 2026-11-16: ESP32 UART v2 Initial Bias and bilateral physical steering (FACT / OPEN)

**FACT — implemented local runtime:** The operator built and flashed ESP32 `v4_2_uart_shadow_v2_initial_bias` using Arduino IDE 2.3.10 on the Ubuntu laptop. Successful compilation: 504463 program bytes (38%) and 71880 global bytes (21%). Flash write hash verified; Raspberry Pi 5 `/dev/ttyAMA0` preflight reported HTTP 200, `firmware_build_id=v4_2_uart_shadow_v2_initial_bias`, `shadow_api_version=v1_paused_segment`, READY, PWM=0/0, no faults. The v1 firmware directory was preserved. The current working Pi source changes for firmware, `vision_core/tools/uart_http_transport.py` and `vision_core/tools/run_shadow_uart.py` have **not** been independently verified as committed to GitHub; the documentation update is not an executable-code deployment.

**FACT — control mechanism:** UART SHADOW_START/SHADOW_RESUME accepts a fifth command argument `bias_pwm` (eight core UART fields before CRC), validated as integral in [-20,+20] and saved into the ESP32 `CommandRecord` before `startMotion()`; `shadowLastBiasPwm` preserves initial values for duplicate checks. `pollUart()` runs before the loop's `startRequested` handler; STARTING uses `updateStarting()` and only DRIVING's `updateDriving()` applies nonzero steering bias to PWM. Python START/RESUME now sends bias in the same UART command, eliminating dependence on a late separate STEER packet. UART five-operation field test and Python static checks passed. Standalone mid-segment STEER remains implemented but was not proven applied in these runs (`last_steer_update_seq=0`).

**FACT — raised wheels 2026-11-16:** `shadow_fast_20261116_194409`: 9 accepted requested 0.100-m START/RESUME segments, each `bias_pwm=-20` and HTTP 202, terminal SESSION_ENDED, READY, STOPPED, PWM=0/0 and no faults; last command shows 9 biased drive cycles, first/last applied bias -20, right/left PWM sums 2016/1215. Last-command encoder distance is not total session travel.

**FACT — floor steering:** `shadow_fast_20261116_195100`: operator visually observed a slight left turn in one segment; right/left encoder distances 0.1198/0.1094 m, `heading_rad=+0.0359` (~+2.06°), applied bias -20; READY, PWM 0/0. `shadow_fast_20261116_195358`: person right, bias +20 applied, but right/left distances 0.1000/0.0994 m and `heading_rad=+0.0019` do **not** prove a rightward turn alone. `shadow_fast_20261116_195714`: operator visually observed rightward steering over three accepted 0.100-m START/RESUME segments, all bias +20; last-segment distances 0.0950/0.0964 m, `heading_rad=-0.0049` (~-0.28°), 3 biased cycles, READY/PWM=0/0. Encoder heading is not an independent measurement of chassis yaw.

**FACT — dynamic moving-person, raised wheels:** `shadow_fast_20261116_200624`: first Shadow session transmitted 14 accepted START/RESUME commands at biases `+20,+20,+20,+20,+20,+11,-15,-18,-20,-20,-20,-20,-13,+2`; two sign changes within the same command session (segments 7 and 14). On a new RGB Track ID the runner recorded `NEW_TRACK_REQUIRES_NEW_SESSION` and STOP, then started a second Shadow session. Second session reported 19 segments, terminal SESSION_ENDED and READY/PWM=0/0; final record has 17 biased drive cycles and first/last applied bias +20/-20. Do not mistake the first session's 14-segment sequence for the second session's 19-segment sequence. The complete per-segment bias history of the second session and exact track continuity require further primary-journal inspection.

**OPEN / boundaries:** The camera node continues reporting frequent `DEPTH_MAD_EXCEEDED`; its diagnostic-only `motors=DISABLED` is not a statement about the independent supervised Shadow UART actuator path. The experimental torso/front range is **not** an admitted canonical SIE Measurement or independently verified moving-person physical distance. No approved LiDAR fusion, independent total yaw/trajectory measurement, robust identity through full crossing, verified dynamic target-loss STOP on the floor, obstacle clearance, or reliable autonomous moving-person following has been demonstrated. Do not change active calibration or Engineering Specifications based on these trials.

**Primary evidence on Pi:** `/home/elwis/.local/state/sie/evidence/shadow_fast_20261116_194409/bridge.jsonl`, `shadow_fast_20261116_195100/bridge.jsonl`, `shadow_fast_20261116_195358/bridge.jsonl`, `shadow_fast_20261116_195714/bridge.jsonl`, `shadow_fast_20261116_200624/bridge.jsonl` (new session 2 also reported by launcher). See `docs/diagnostics/siee_uart_v2_initial_bias_steering_20261116.md` for detailed evidence and runtime boundaries.

**NEXT verifiable MVP step:** supervised and bounded floor-follow experiment with moving person and synchronized RGB `track_id`, bearing, OV9281 range provenance, accepted per-segment bias, wheel odometry, independently measured chassis heading and verified terminal motor-off. Test target loss/reacquisition and maintain physical motor cutoff; no new firmware tuning until behavior is measured.

**Graphify provenance:** This is a runtime/documentation update; no graph extraction, regeneration, or proof of a current Pi graph snapshot was performed. Existing static graphs retain their original source commit and historical timestamp.


## 0. Прочитать за 2 минуты: где остановились

1. **Цель пользователя:** работающий мобильный MVP SIEE, а не бесконечный архитектурный аудит. Текущий ближайший сценарий: RGB-выбор человека, stereo-геометрия, актуальное сопоставление цели, решение `FOLLOW_ELIGIBLE`/`PAUSE`, затем отдельная проверка связи с базой. Новые ограничения и бюрократические барьеры без измеримой пользы пользователь не поддержал. Не отменять уже существующие аппаратные защиты и отказ при потере цели.
2. **Актуальная рабочая реализация для продолжения:** Fast Shadow из `sie_shadow_follow_tools`, а не октябрьская V6 и не медленный полноразмерный Dynamic Audit. Используется AR0234 RGB, OV9281 stereo, однокадровая сегментация COCO, детектор верхней части тела v3, exact-cycle binding, front geometry diagnostics и Shadow adapter. `run_shadow_fast_preview.sh` предназначен для camera-only диагностики, запуск двигателей в нём исключён.
3. **Последний известный Pi-полевой журнал:** `shadow_fast_20261112_122628/bridge.jsonl`. Описан в `docs/diagnostics/shadow_uart_candidate_20261029.md`. **117 camera cycles** за ~76 секунд после запуска, **1672** no-new-frame polls, двигатели не запускались; 0 dropped journal records и 0 write errors по отчёту.
4. **Цель была выбрана** в 87/117 циклах (три серии 6, 25, 56; между ними два интервала по 15 `TARGET_UNAVAILABLE`). В 60/87 выбранных циклов масочная глубина проходила диагностическую проверку; 27/87 отказов по MAD.
5. **Блокер №1:** во **всех 87** циклах с выбранной целью YOLO v3 выдал **две рамки выше порога**, тогда как COCO instance selector дал **одного пригодного человека**. Текущий `v3_mask_binding` отказал корректно по своей логике. Не известно, это дублирующая рамка, фон или второй реальный человек. **Все 117 решений Bridge были `PAUSE`; `FOLLOW_ELIGIBLE` не получен.** Исчезновение/возврат выбора маски ещё не означает доказанный reacquisition Shadow-трека.
6. **Блокер №2:** для новой связки v3 + mask возраст от driver-declared SOE до решения превышал **500 мс на всех циклах**: AR median/max **668/757 мс**, OV **668/769 мс**. Host-processing selected-target median **676 мс** (594–771), no-target median **567 мс** (507–658). Это **другая конфигурация**, не опровержение прежних sub-500ms результатов оптимизированного preview.
7. **Ближайший полезный шаг:** взять **этот** последний Fast Shadow pipeline, сохранять в каждом цикле compact v3 boxes/confidence и v3 inference duration, различить duplicate/false positive/second person, затем измерить вклад v3 и выбрать **одно** изменение, снижающее возраст решения. Не повторять механически 30-секундный Dynamic Audit, который уже дал ответ о медленной реализации. Не включать физическое следование на основании журнала с 117 `PAUSE`.
8. **Graphify уже поставлен и проверен локально:** GitHub-граф 4500 nodes / 13379 edges / 290 communities; Pi V6-граф 4286 / 12706 / 257. Это **граф исходного кода**, а не канонический SIEE Evidence Graph.

**Перед следующим экспериментом:** сверить `git status`, актуальный commit, наличие v3 ONNX с нужным SHA, реальный launcher и текущие журналы на Pi. Информация ниже относится к срезу 12 ноября и не доказывает, что в более поздней сборке всё неизменно.

---

## 1. Приоритеты, полномочия и ограничения источников

### 1.1. Иерархия для LLM

Сначала читать:

1. `AI_CONTEXT.md` (version 0.2), прежде всего иерархию источников.
2. `PROJECT_CONTEXT.md` (официальный cross-project snapshot; на 12 ноября техническая сводка охватывала состояние до 10 ноября, с последующим уточнением порядка хранения).
3. Релевантные документы `docs/architecture/` (нормативный статус определять **по заголовку**, а не по имени файла).
4. `AGENTS.md` (операционные правила, не переписывать генератором инструментов).
5. `docs/diagnostics/shadow_uart_candidate_20261029.md` и текущие handoff/журналы для Shadow.
6. Точные файлы реализации, тесты, runtime evidence и выводы оператора.
7. Настоящий Graphify handoff как **навигационную карту, индекс проверок и хронологию**, но не самостоятельное доказательство runtime-состояния.

**Единое правило обновления (2026-11-14):** команды пользователя **`обнови документ`** и **`обновить документ`** равнозначны и обновляют **оба** документа в одной операции: `PROJECT_CONTEXT.md` (срез проекта) **и** этот `docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md` (Graphify, история экспериментов, ссылки на evidence, контекст для LLM). Для каждого синхронизировать GitHub с существующей приватной Google Drive-копией:

- `PROJECT_CONTEXT.md`: https://drive.google.com/file/d/1mRj9UluoMptShOMPMz4h_MbCFczlVn0o/view
- Graphify handoff: https://drive.google.com/file/d/1LcviPpSIXe5U26ugRF6PkCTq2Rr2_x6M/view

Перед записью перечитать последние версии и сохранить новые подтверждённые результаты; не переписывать старые этапы задним числом. Добавить датированную запись о содержательных изменениях в оба журнала и сверить итоговую идентичность каждой пары GitHub/Drive. ChatGPT Library необязательна. Graphify AST-графы не перестраиваются автоматически: обновлять их только при доступе к исходникам и необходимости, иначе оставить точный commit и дату последнего графа. **Эта команда обновляет документацию, но сама по себе не запускает Pi, камеры, двигатели и не меняет калибровку.** При частичной неудаче явно назвать несинхронизированные копии.

**Команда восстановления инженерной памяти (2026-11-14):** сообщение пользователя **`восстанови память SIEE`** запускает **только чтение** актуальных источников, а не обновление документов. Новая LLM должна открыть `AI_CONTEXT.md`, текущий `PROJECT_CONTEXT.md`, применимые ES / Data Contracts, `AGENTS.md`, `docs/handoffs/WORKING_BASELINE.md`, этот Graphify handoff, `docs/diagnostics/shadow_uart_candidate_20261029.md`, свежие первичные результаты, затем проверить актуальную ветку и коммит, если доступно. GitHub-ветка для начала: `codex/shadow-turtlesim-follow-20261111`; проверенные Drive-копии указаны выше. Исторические Graphify-снимки нельзя выдавать за актуальное содержимое Pi. При расхождении версий указывать источники и даты, не додумывать.

**Ожидаемый ответ на команду:** краткая сводка на русском: цель MVP, что реализовано, последние доказанные результаты с источниками, принятые решения, гипотезы/непроверенное, обнаруженные расхождения и **один** следующий проверяемый шаг. Если часть источников недоступна, прямо назвать её и запросить актуальный файл. Команда **не** запускает камеры, двигатели, ROS 2, Graphify, не меняет код и не сохраняет файлы; запись изменений делается отдельно по `обнови документ` / `обновить документ`.

### 1.2. Нормативные ориентиры

- `docs/architecture/DOCUMENTATION_STANDARD.md`: ES-000, Approved.
- `docs/architecture/SIE_ARCHITECTURE.md`: конституция архитектуры; в просмотренном файле заголовок `Architecture Foundation (Draft)`; не переименовывать этот статус по предположению.
- `docs/architecture/SIE_RULES.md`: ES-002, Approved; в частности `ARCH-001` (Data Contracts), `ARCH-002` (Vision Core не принимает engineering decisions), `ARCH-006` (Decision Engine использует World State, Knowledge Engine, Task Evaluator), `ARCH-013` (traceability).
- `docs/architecture/SIE_ENGINEERING_PRINCIPLES.md`: ES-003, Approved.
- `docs/architecture/SIE_DATA_MODEL.md`: ES-004, Approved.
- `docs/architecture/SIE_SPATIAL_MODEL.md`: ES-005, Approved.
- `docs/architecture/SIE_EVIDENCE_GRAPH.md`: ES-006, Approved.
- `docs/architecture/data_contracts.md` в проверенном снимке является короткой заглушкой, не считать её исчерпывающим каталогом контрактов.

Канонический поток: `Raw Observation → Observation → Measurement → Interpretation → Fact → World State → Decision → Action`. Экспериментальные Shadow данные **не выдавать** за admitted `Measurement` или автономное решение SIEE. При этом **отдельные операторские эксперименты уже существуют**; не делать из одного `execution_authorized=False` утверждение, будто любой независимо инициированный оператором опыт принципиально запрещён.

### 1.3. Что именно не удалось получить

Ссылка на основной ChatGPT shared thread `6af5d654-c47c-83ed-8615-e224c3f8ae10` **не была доступна для чтения** при подготовке этого файла. Контекст восстановлен по текущей ветке обсуждения, GitHub-снимкам и указанным инженерным handoff. **Не представлять этот документ как полную стенограмму основного чата.** При появлении нового evidence дополнять журнал, а не додумывать пропуски.

---

## 2. Источники кода: три разных состояния, не смешивать

| Метка | Где | Подтверждённое состояние на 2026-11-12 | Роль |
|---|---|---|---|
| `GITHUB_GRAPH` | Ноутбук: `~/dev_ws/sie_graphify_audit` | Ветка `codex/shadow-turtlesim-follow-20261111`, commit `60eeade6472d744868fbce24b2b885586d5034f2`; чистая отдельная копия при создании | Актуальный на момент проверки GitHub-снимок для AST-аудита |
| `PI_V6_SOURCE` | Pi: `/home/elwis/dev_ws/sie_v6_temperature_disabled_mvp` | `codex/sie-ros2-integration-v1`, `591c1e9`, отставание от remote на 6 коммитов; есть локально изменённые и неотслеживаемые файлы | Историческая октябрьская реализация, существующий `install/sie_ros2`; **не** весь ноябрьский Fast Shadow |
| `PI_SHADOW_TOOLS` | Pi: `/home/elwis/dev_ws/sie_shadow_follow_tools` | `codex/shadow-turtlesim-follow-20261111`, `f630eb1` 12 ноября, чистая при проверке | Ноябрьские Shadow-скрипты, launcher, тесты и handoff для MVP |
| `PI_BACKUP_TOOLS` | Pi: `/home/elwis/dev_ws/sie_backup_tools` | `codex/shadow-rgb-detector-20261030`, `dca064f` 11 ноября | Вспомогательная snapshot-копия; не считать активной по названию |

Код на Pi не обязан совпадать с GitHub `60eeade`: на Pi был указан `f630eb1`. Перед сравнением смотреть commit и `git status`, а для локальных незакоммиченных файлов сравнивать **содержимое**, не только commit SHA. `install/sie_ros2` в V6 доказывает наличие сборки, но **не** версию реально запущенного процесса. Во время предварительной диагностики SIEE/ROS процессов в `ps` не было; это не доказывает, что их не запускали раньше.

### 2.1. Скопированные Pi-исходники на ноутбуке

Локально создана отдельная read-only по отношению к Pi копия:

`~/graphify_pi_sources/sie_v6_temperature_disabled_mvp/`

Скопировано `rsync` около **10 480 877 байт** из исходной Pi V6 директории. Перед копированием проверили имена файлов: обнаружили 8 `wifi_credentials.example.h`; все `wifi_credentials*.h` исключены вместе с `.git`, `build`, `install`, `log`, `runtime_artifacts`, `.venv`, `__pycache__`, `.env*`, ключами и бинарниками. **Это не является полным секрет-сканированием содержимого**. Копию не публиковать и не отправлять в Graphify Cloud без отдельной проверки.

---

## 3. Graphify: зачем и что реально сделали

### 3.1. Инструмент

- Установлен `uv` 0.13.7, исполняемый файл `~/.local/bin/uv`.
- Установлен пакет **`graphifyy`**, CLI `~/.local/bin/graphify` и `~/.local/bin/graphify-mcp`.
- Проверенная версия CLI Graphify: **0.9.107**.
- Использован **локальный AST extraction `--code-only`**, без LLM extraction и без Graphify Cloud.
- Не выполнялся `graphify install`, поскольку он может менять агентские инструкции/`AGENTS.md`.

### 3.2. Команды, уже выполненные на ноутбуке

```bash
~/.local/bin/graphify extract \
  "$HOME/dev_ws/sie_graphify_audit" \
  --code-only --out "$HOME/graphify_sie_audit" --max-workers 2
~/.local/bin/graphify cluster-only "$HOME/graphify_sie_audit" --no-label

~/.local/bin/graphify extract \
  "$HOME/graphify_pi_sources/sie_v6_temperature_disabled_mvp" \
  --code-only --out "$HOME/graphify_pi_v6_audit" --max-workers 2
~/.local/bin/graphify cluster-only "$HOME/graphify_pi_v6_audit" --no-label
```

Артефакты:

```text
~/graphify_sie_audit/graphify-out/graph.json
~/graphify_sie_audit/graphify-out/GRAPH_REPORT.md
~/graphify_sie_audit/graphify-out/graph.html

~/graphify_pi_v6_audit/graphify-out/graph.json
~/graphify_pi_v6_audit/graphify-out/GRAPH_REPORT.md
~/graphify_pi_v6_audit/graphify-out/graph.html
```

**Важно:** `graph.html` локальный обзор кода; `GRAPH_REPORT.md` с кластеризацией не заменяет ручную проверку архитектурных инвариантов, runtime-тестов и исходников.

### 3.3. Численные результаты

| Метрика | GitHub graph (`60eeade`) | Pi V6 snapshot (`591c1e9` + local) |
|---|---:|---:|
| Nodes | **4500** | **4286** |
| Edges | **13379** | **12706** |
| Communities | **290** | **257** |
| Поддержанные файлы Pi V6 | — | **489 code files** |
| Неклассифицированные Pi V6 | — | **57**, включая `package.xml`, `setup.cfg`, `.patch` |
| Code files без символов Pi V6 | — | **57** |
| Частично разобранные `remote_stop_observer.h` | **8** | **8** |

Ошибки AST затрагивают `firmware/esp32/.../remote_stop_observer.h` (в том числе строку 19). **Не выводить из отсутствия Graphify-ребра отсутствие C++-поведения или аппаратной защиты.** Парсер мог пропустить часть firmware. Разница 214 узлов/673 связей не равна перечню отсутствующих функций и не показывает качество MVP.

### 3.4. Проанализированный узел и конкретный результат

Проверен узел `Ar0234Ov9281DynamicAssociationAuditNode`:

```bash
~/.local/bin/graphify explain \
  "Ar0234Ov9281DynamicAssociationAuditNode" --all \
  --graph "$HOME/graphify_sie_audit/graphify-out/graph.json"
~/.local/bin/graphify explain \
  "Ar0234Ov9281DynamicAssociationAuditNode" --all \
  --graph "$HOME/graphify_pi_v6_audit/graphify-out/graph.json"
```

- GitHub: **46** непосредственных связей.
- Pi V6: **44** непосредственных связи.
- GitHub-снимок добавил два видимых метода относительно Pi V6: `_association_range()` и `_prepare_stereo_pair()`.
- Сравнение исходников `git diff --no-index` подтвердило детали, не только графовые рёбра.

**Что изменилось в коде:**

1. `shadow_association_range_mode` выбирает `activated` или `diagnostic` для диагностической ассоциации. В `diagnostic` используется отдельный `shadow_diagnostic_range` (в wrapper 0.5–4.5 м), **не меняя** activated Measurement range.
2. `_prepare_stereo_pair()` сохраняет rectified stereo/disparity на opt-in evidence-cycles **до** RGB target selection, поэтому при отказе выбора цели остаётся stereo-evidence.
3. При успешной цели заранее вычисленные disparity и LR-consistency переиспользуются, без второго matching в том же цикле.
4. Добавлена обработка `ExternalShutdownException` при завершении ROS.
5. Старый комментарий о frustum `0.5–4.5 m` остаётся статичным при параметризованном диапазоне: комментарий не использовать как runtime-политику.

**ФАКТ, выявленный через Graphify + исходники:**

```text
Ar0234Ov9281MetricMeasurementNode
    -> Ar0234Ov9281DynamicAssociationAuditNode
        -> Ar0234Ov9281ControlPreviewNode
```

Базовый конструктор создаёт `measurement_publisher` на `/sie/perception/raw_measurement` и `observation_publisher`; диагностический дочерний класс создаёт `audit_publisher`, а `ControlPreviewNode` создаёт `preview_publisher`. В просмотренных переопределённых диагностических `_cycle()` нет вызова `_publish_success()`/`_publish_refusal()` базового класса и не обнаружена прямая команда ESP32. **Наличие унаследованного publisher само по себе не доказывает фактическую публикацию Measurement.**

**Тестовые границы:**

- `vision_core/tests/test_shadow_stereo_before_target.py`: AST-извлечение `_cycle`, `_prepare_stereo_pair`, `_frustum_associate`; проверены сохранение stereo до отказа цели и отсутствие повторного matching.
- `vision_core/tests/test_live_shadow_local_surfaces.py`: AST-извлечение отдельных методов, diagnostic-only flags, timing/refusals.
- Проверка этих методов **не** эквивалентна полной инициализации настоящего ROS Node; в просмотренных файлах нет отдельного интеграционного теста наличия/отсутствия publisher на реальном ROS graph. Это **возможный пробел**, не текущий главный MVP-блокер.

### 3.5. Как использовать Graphify дальше, а как нельзя

**Использовать:** поиск зависимостей и потребителей, impact analysis перед точечным ускорением pipeline, выделение циклических зависимостей, проверка мест повторного вычисления disparity/segmentation, сравнение исходников разных коммитов.

**Не использовать:** как источник истины о работающей версии на Pi, качестве калибровки, безопасности ESP32, количестве ROS subscribers в runtime или канонической SIEE Evidence Graph. Статический граф не показывает динамические строки топиков, shell launch, UART POST, ROS runtime без дополнительного чтения кода и журналов.

**Новый полезный аудит в будущем:** построить **третий** граф именно по checkout `PI_SHADOW_TOOLS` (после выяснения commit/status), затем связать изменившиеся области со свежими Fast Shadow runtime-journals. Уже построенные два графа не надо строить заново без новой причины.

---

## 4. Реальная архитектура Fast Shadow MVP на 12 ноября

### 4.1. Camera-only передний контур

```text
AR0234 RGB (1920×1200)
    | current frame / timestamp / provenance
    +--> segmentation COCO YOLO11n-seg (bbox + actual instance mask)
    +--> independently pinned YOLO11 upper-body v3 boxes
              |
              +--> v3-to-instance binding (unique match, same RGB/cycle)
                             |
OV9281 stereo (combined 2560×800, physical right first)
    --> calibrated physical-left/right rectification
    --> disparity + LR consistency / mask-owned depth
                             |
              exact-cycle stereo + RGB/mask binding
                             |
              front geometry / freshness / quality diagnostic
                             |
              Shadow adapter -> FOLLOW_ELIGIBLE or PAUSE (diagnostic)
                             |
              camera-only journal (no UART/motor commands)
```

**AR0234** единственный semantic target source для нового pipeline. **OV9281** отвечает за геометрию. Нельзя подменять физическую маску прямоугольником детектора. При двух пригодных людях или неоднозначном сопоставлении адаптер отказывает. Цель MVP сейчас: получить стабильное владение целью, пригодную глубину и своевременное решение; другие классы объектов добавляются сменным адаптером позже.

### 4.2. Основные файлы

| Назначение | Файл / модуль |
|---|---|
| Полный diagnostic audit | `ros2/sie_ros2/sie_ros2/ar0234_ov9281_dynamic_association_audit_node.py` |
| Оптимизированный preview | `ros2/sie_ros2/sie_ros2/ar0234_ov9281_control_preview_node.py` |
| Camera-only Fast Shadow launcher | `vision_core/tools/run_shadow_fast_preview.sh` |
| Bridge из diagnostic topics | `vision_core/tools/shadow_live_bridge.py` |
| Связка Fast Shadow → experimental observation | `vision_core/tools/shadow_fast_adapter.py` |
| Сводка JSONL | `vision_core/tools/summarize_shadow_fast_preview.py` |
| Проверка свежести/дальности цели | `vision_core/tools/shadow_range_gate.py` |
| Сегментный state machine | `vision_core/tools/shadow_supervisor.py` |
| Отдельный экспериментальный UART runner | `vision_core/tools/run_shadow_uart.py` |
| UART транспорт к ESP32 | `vision_core/tools/uart_http_transport.py` |
| Full-resolution Shadow bridge launcher | `vision_core/tools/run_shadow_live_follow.sh` |
| Тесты точного связывания | `vision_core/tests/test_shadow_fast_adapter.py` |
| Тесты live bridge | `vision_core/tests/test_shadow_live_bridge.py` |
| Тесты stereo-before-target | `vision_core/tests/test_shadow_stereo_before_target.py` |
| Основной экспериментальный handoff | `docs/diagnostics/shadow_uart_candidate_20261029.md` |

В `run_shadow_fast_preview.sh` используются native V4L2 latest-frame capture, half-resolution stereo `640x400`, target crop, single-segmentation backend, v3 match или segmentation semantic-source, ONNX Runtime, deferred/local diagnostic options и bridge-решения. Shell wrapper **отвергает** `--execute`; сам bridge для `--source fast_mask --execute` также завершает работу с отказом. Эти проверки подтверждены просмотренным кодом, но не являются результатом аппаратного измерения.

### 4.3. Исполнительный контур: отделять от camera-only измерений

Отдельный `run_shadow_live_follow.sh` запускает `DynamicAssociationAuditNode` и `shadow_live_bridge.py`, передавая `"$@"`. По умолчанию Bridge только выводит диагностические решения, **без** UART. В режиме `--execute` и `--source dynamic_audit` программный путь может открыть UART и передать сессию в `run_shadow_uart.py`; доступность этого пути **не** равна факту физического запуска, валидности человека или допуска canonical Measurement. `max_segments` там необязателен, а в отличие от V7 One Step одноразовый interactive token не запрашивается. Это различие исследовано, но пользователь отверг предложение отвлекаться сейчас на новые бюрократические ограничения.

Отдельный операторский `run_v7_supervised_one_step.py` использует `control_preview`, требует явный `--execute` плюс token оператора, заявленный front clearance, повторную проверку 500-ms age, один 0.1-m request и stop attempt. **Не смешивать** с Shadow Fast pipeline и не переносить его показатели на другой эксперимент.

Обязательное различение: **канонический** профиль `runtime_artifacts/ar0234_ov9281_decision_chain_v1/.../activation.json` на Pi прочитан оператором и содержит:

```json
{
  "status": "ACTIVE_CONDITIONAL_SUPERVISED_DECISION_RECOMMENDATION_ONLY",
  "authorization": {
    "execution_authorized": false,
    "actuator_bridge": "DISABLED_PHASE_1",
    "metric_measurement_range_m": [0.5, 2.0]
  }
}
```

Это **выжимка прочитанных полей**, не полный JSON. Canonical Measurement/execution profile **не расширен** диагностическим диапазоном 0.5–4.5 м. Отдельный операторский trial не следует автоматически объявлять нарушением только на основании этого поля. Текущее направление работы: **не превращать Graphify в кампанию за новые запреты**, а измерять реальный pipeline, сохраняя уже имеющиеся fail-closed условия.

---

## 5. Проверенная калибровка и аппаратура

| Объект | Подтверждённая привязка |
|---|---|
| Хост | Raspberry Pi 5, hostname `piecake`, ROS 2 Jazzy, headless |
| RGB | AR0234 UVC 1920×1200; AR0234 v5 intrinsic SHA-256 `e9454ed3d93ab36a6b159aa8c8e2356353cca8a6b0480e73c371199937ae7096` |
| Stereo | Dual OV9281 UVC combined 2560×800; активная Pi v7 SHA-256 `39e1520efd2c589009426312c6968c79cc9c3896e6c3a2c7e044686106eb7d52` |
| Экстинсика | AR0234 → OV9281 physical-left SHA-256 `10b5fdd9b3467ba5e04a8bd6d2daad8440382798374c39bfd4b9037c2bf5b9cc` |
| Семантика потоков OV9281 | Первая половина combined-frame = **physical right**, вторая = **physical left** |
| Источник семантики | AR0234, а не отдельный MediaPipe на OV9281 |
| Диапазон v1 Measurement на Pi | **0.5–2.0 м**, `execution_authorized=False` |
| Расширенный Shadow frustum | **0.5–4.5 м**, диагностический; не автоматическая активация Measurement |
| Front geometry | В Shadow-пробах использованы операторский pitch +15°, setback 0.210 м и отдельный оценочный optical-to-rim компонент ~0.0123–0.0125 м. Эти значения не образуют доказанной физической границы ошибки |
| ESP32 | Отдельная firmware `v4_2_uart_shadow_v1_candidate`, UART HTTP facade, bounded segment/PAUSE/RESUME/STOP; физические испытания подтверждают отдельные команды, **не** законченный person-following loop |

V8 и v8b OV9281 были отвергнуты как замена активной v7. Не подменять калибровку и не вводить эмпирический масштаб только ради красивого числа глубины. Термодрейф disparity на старте наблюдался ранее и не устранён простой сменой модели.

Контекст также включает планируемый LiDAR D500 (STL-19P) для локализации/пространственных ограничений и позднее IMU/VIO. **Наличие LiDAR в планах не означает работающий fused runtime.**

---

## 6. Хронология подтверждённых экспериментов, важная для MVP

### 6.1. До ноября: база для сравнения

- **2026-10-09 — 2026-10-11:** stereo v7 относительная/временная проверка и отдельные 25 live shadow mask cycles; 22/22 масок сохранены для кадров с целью, три цикла `NO_TARGET`. При active 0.5–2.0 м все 22 первоначальных ассоциации отказали по range при глубине около 2.3 м; offline diagnostic 0.5–4.5 м дал **16/22** coherent masked-depth, 6 MAD refusals. Это не доказательство физической точности 5%.
- **2026-10-14/15:** создан оптимизированный control-input preview с half-resolution stereo, segmentation-mask depth и native capture. Отдельные прежние замеры fast path в документации: run `20261015_190656` driver-to-result median/max AR **266.59/275.70 мс**, OV **266.79/287.59 мс**; host cycle **263.54/299.43 мс**. Более поздний 99-cycle control preview: **98/98** steady coherent driver-age до 250 мс, host median/max **195.3/242.2 мс**. **Важно:** эти показатели получены **до** текущего дополнительного v3-to-mask binding и не переносить их на финальный Fast Shadow.
- **2026-10-29:** flashed Shadow UART candidate и lifted-wheel PAUSE/RESUME, завершающий STOP. Проверены отдельные механизмы ограниченного движения и остановки; не доказано сопровождение человека.
- **2026-11-10:** independent reviewed sampled RGB dataset: **120** AR0234 frames (32 empty, 26 single, 62 two-person; 150 labelled persons), v2/v3 обнаружили человека на всех **88** positive и 0 из 32 empty. На 62 two-person кадрах v2 дала ≥2 boxes на **56/62**, v3 на **60/62**. Это **другая** серия, не 117-cycle live test. Отдельная двухчеловеческая stereo-серия: 29 RGB frames с двумя v3 detections, из них 19 имеют disparity; нельзя утверждать стабильную отдельную depth surface для обоих людей по всей серии.

### 6.2. 11 ноября: Shadow UART и медленный Bridge

- **Операторский короткий floor step:** firmware `v4_2_uart_shadow_v1_candidate`, одна команда `SHADOW_START` на **0.020 м**; encoder наблюдал приблизительно **0.0179 м left / 0.0148 м right** при остановке, PWM=0 и terminal STOP; это не независимая калибровка stopping distance.
- **Первый full-resolution Dynamic Audit → Bridge:** 13 циклов примерно за 30 с; все `ASSOCIATION_UNAVAILABLE`, processing около **1.5–1.8 с**, parallel matching около **1.0–1.2 с**; UART не открывался. Первоначальное отображение Bridge скрывало исходную причину отказа.
- **Четырёхцикловая диагностика range:** текущий RGB-объект есть; 5 183–5 700 LR-consistent samples, но ни одного sample внутри **activated 0.5–2.0 м**; stereo central depth ~3.2–3.7 м. Причина `FRUSTUM_DEPTH_SAMPLES_OUT_OF_RANGE`, не отсутствие RGB или disparity. Capture-to-bridge возраст **1.39–1.66 с**.
- **Отдельный 0.5–4.5-м диагностический range:** 4 текущие RGB-цели, одна plausible spatial component и один depth cluster; **1/4** `ASSOCIATED_DIAGNOSTIC_ONLY`, остальные три отказа MAD **0.0799 / 0.0623 / 0.0561 м**. Bridge `PAUSE` даже при одной ассоциации из-за возраста **1.29–1.37 с**. Исполнение не запускалось.
- **Из этого следует:** не повторять медленный full-resolution bridge в надежде получить <500 мс без изменения вычислительного пути. Уже существующий optimized Fast Preview должен быть точкой продолжения.

### 6.3. 12 ноября: первый Fast Shadow Pi camera-only field journal

**Сводка из `docs/diagnostics/shadow_uart_candidate_20261029.md`, привязанная к операторскому файлу:**

`/home/elwis/.local/state/sie/evidence/shadow_fast_20261112_122628/bridge.jsonl`

| Показатель | Подтверждённый результат |
|---|---:|
| Camera cycles | **117** |
| Длительность после startup | **~76 с** |
| Polls без нового camera cycle | **1672** |
| Сохранённых target-selected cycles | **87** |
| Три target-selected серии | **6, 25, 56** |
| Два интервала `TARGET_UNAVAILABLE` | **15 + 15** циклов |
| Mask-depth coherent из выбранных | **60/87** |
| Mask-depth MAD refusal | **27/87** |
| V3 detections при выбранной цели | **2 boxes на каждом из 87** |
| COCO eligible person instances | **1** в тех же 87 циклах |
| Bridge `FOLLOW_ELIGIBLE` | **0** |
| Bridge `PAUSE` | **117** |
| AR declared SOE-to-decision median/max | **668 / 757 мс** |
| OV declared SOE-to-decision median/max | **668 / 769 мс** |
| Host processing selected median (range) | **676 мс (594–771)** |
| Host processing no-target median (range) | **567 мс (507–658)** |
| Upstream journal drops / write errors | **0 / 0** |
| Motor execution | **Нет** |

**Интерпретация:** segmentation вновь находила цель после пропаданий, но Shadow target ownership/reacquisition не подтверждён: v3-to-COCO binding отказал во всех выбранных циклах, и последующая логика не сформировала `FOLLOW_ELIGIBLE`. Нельзя автоматически записывать три серии как один успешный трек.

**Неизвестно:** почему v3 выдал две рамки при одном COCO instance; в сохранённом Bridge JSONL **нет** достаточных координат и confidence каждой v3 рамки для такого вывода. Возможно, это duplicate detection, background false positive или второй человек, но **ни один вариант не подтверждён**. Операторские фазы видео/сцен могут быть нужны для интерпретации.

**Тайминг:** 500 мс это экспериментальный бюджет driver-declared SOE→Bridge decision, не физически измеренная exposure→ESP32 acceptance. Его превышение в этом прогоне подтверждено, но нельзя распространять его на прежние fast-preview конфигурации без v3.

---

## 7. Что мы узнали в ходе Graphify-расследования потребителей топиков

Статический граф наследования не показал всю runtime-цепочку, поэтому проверили строки ROS-топиков и shell-wrapper.

**Публикуемые диагностические темы:**

- `/sie/diagnostics/ar0234_ov9281/dynamic_association`
- `/sie/diagnostics/ar0234_ov9281/control_preview`
- опционально `/sie/diagnostics/ar0234_ov9281/local_surface_async`

**Потребители `control_preview`:**

- `vision_core/tools/run_v7_supervised_one_step.py`
- `vision_core/tools/shadow_live_bridge.py` при `--source fast_mask` (но engine execution для fast_mask явно заблокирован).

**Потребитель `dynamic_association`:** `vision_core/tools/shadow_live_bridge.py` при `--source dynamic_audit`.

**Скрипты запуска:** `run_shadow_fast_preview.sh` и `run_shadow_live_follow.sh` являются **разными** окружениями и путями. Упоминание `--execute` в Bridge не означает, что fast-preview launcher его пропускает. А `run_v7_supervised_one_step.py` использует отдельное операторское подтверждение и отдельный сценарий.

**Наблюдение аудита:** `DynamicAssociationAuditNode` и `ControlPreviewNode` технически наследуют base Measurement publisher. В просмотренном коде они публикуют диагностические объекты; факт запрещённого Measurement не установлен. В конце аудита обнаружили возможность отдельного экспериментального Shadow `--execute`, но сделали важную корректировку: каноническое `execution_authorized=False` и существование независимо авторизованного операторского trial не являются автоматически противоречием. Новых административных барьеров без доказанной пользы для MVP не вводить.

**Подтверждение на Pi:** wrapper `run_shadow_live_follow.sh` существует в `PI_SHADOW_TOOLS`, но не найден `shadow_live_bridge.py` в `PI_V6_SOURCE`. В обоих присутствует `run_v7_supervised_one_step.py`. Сверять с конкретным checkout, а не с общим названием `SIE`.

---

## 8. Текущие блокеры и приоритетная последовательность

### P0 — V3 duplicate/ambiguous detections

**ФАКТ:** у single COCO eligible instance было две v3 boxes в каждом из 87 selected-target циклов; Bridge отказал по binding. В `vision_core/tools/summarize_shadow_fast_preview.py` уже предусмотрен подсчёт `v3_detection_counts`, `v3_raw_detection_counts`, `v3_inference`, `driver_age_to_decision_ms`. В `shadow_live_bridge.py` имеются поля `v3_detections` и `v3_inference_s` для preview row, но журнал рассмотренного прогона не содержал нужных box coordinates/confidence.

**Следующее действие:** проверить на текущем Pi checkout, записываются ли полные compact boxes и runtime в **каждую** строку нового JSONL, не включая двигатели. Сравнить эти рамки с COCO instance bbox и операторскими интервалами (один человек / ушёл / вернулся / двое). Результат классифицировать:

- `DUPLICATE_BOX_OF_SAME_PERSON` — если пересечение/координаты и видео подтверждают одну физическую цель;
- `FALSE_POSITIVE_BACKGROUND` — если подтверждён фон;
- `SECOND_PHYSICAL_PERSON` — если есть второй человек;
- `UNDETERMINED` — если данных недостаточно.

**Не предлагать вслепую:** ослабить правило двух лиц, автоматически отбросить вторую рамку, поменять NMS/threshold или считать единственную COCO-маску доказательством отсутствия второго человека. Сначала измерить причину на сырых boxes.

### P0 — Latency after adding V3

**ФАКТ:** median declared SOE-to-decision 668 мс, host selected processing 676 мс; все циклы превысили 500 мс. Но предыдущий pipeline без нового v3 сочетания был быстрее.

**Следующее действие:** получить per-cycle `v3_inference_s`, segmenter/RGB/decode/stereo timing и сопоставить с текущим timeline; построить распределения по target/no-target. Потом проверить **одно** изменение с измеримым прогнозом: параллельность/повторное использование декодированного RGB, inference backend, постпроцессинг или устранение лишнего синхронного ожидания. Нельзя заранее назначать bottleneck без профиля.

### P1 — Target ownership и reacquisition

Подтверждение выбора сегментационной цели после исчезновения **не равно** связному Shadow track. После устранения ambiguous v3 binding проверить exact same-cycle ownership и причины переходов `FOLLOW_ELIGIBLE ↔ PAUSE`, отдельно по сценам с одним и двумя людьми и реальным re-entry.

### P1 — Stereo surfaces and front distance

Сохранить отдельное рассмотрение MAD refusals **27/87**, connected components и depth-layer ownership. Не интерпретировать MAD как абсолютную ошибку дальности. Не считать операторские геометрические offsets полностью измеренными. Для мобильного сценария понадобится LiDAR/odometry fusion, но это не повод останавливать диагностику RGB/Stereo.

### Не P0 на данном этапе

- Создание дополнительных ADR ради уже известного кода.
- Перестройка наследования MeasurementNode без установленного runtime regression.
- Повторение старых 1.5–4.0 м checkerboard sweep без нового проверяемого вопроса.
- Установка Graphify Cloud, автоматическое изменение `AGENTS.md`.
- Полный рефакторинг runtime до получения работающего `FOLLOW/PAUSE` на камерах.

---

## 9. Рекомендуемый цикл работы с кодом и evidence

1. **Одна проблема за раз.** Сначала коротко формулировать измеримую гипотезу и какой результат отличит её от альтернативы.
2. **Сверить код и оборудование.** `git status --short --branch`, commit SHA, используемый launcher, exact ONNX SHA, calibrated artifact SHA, ROS/Pi окружение, текущие devices. Не делать `git pull`, rebuild или change active Pi silently.
3. **Read-only анализ перед тестом.** Graphify (`explain`, `affected`, source diff), `rg`, чтение существующего JSONL, тестов и prior evidence. Не просить пользователя повторить уже выполненный эксперимент.
4. **Минимальный тест без движений.** Сохранить raw audit и компактный Bridge journal, frame ids/cycle ids/hashes. Не смешивать данные с разных конфигураций.
5. **Сравнение до/после.** Отдельно upstream camera processing, driver-to-decision age, v3 stage, segmentation mask, binding refusals, stereo depth support, target continuity, `FOLLOW/PAUSE`.
6. **Запись в этот handoff.** Append new journal record, источники, конфигурацию, подлинный commit и решение. Не формулировать гипотезу как принятую политику.
7. **Не менять `PROJECT_CONTEXT.md` без пользовательской команды.** Если изменение реально затронуло approved contract, обсуждать отдельно; этот файл сам по себе не меняет статус архитектуры.

### Метрики, которые сравнивать по каждому будущему журналу

```text
session_id / exact source journal / commit / launcher / model SHA
camera_cycles / elapsed_s / no_new_frame_ticks
selected_eligible_count / single / multiple / unavailable
v3_count_distribution / v3 box coords+scores / match status
mask-depth coherent / refused / reason histogram
AR and OV driver-SOE -> Bridge decision p50/p95/max
host processing p50/p95/max; v3 inference p50/p95/max
FOLLOW_ELIGIBLE / PAUSE / other decisions
track IDs and changes across loss/reacquisition
journal drops/write_errors / controller_enabled / motor command count
```

**Никогда** не считать два значения age эквивалентными, если одно `driver-declared SOE→bridge decision`, а другое `host start→result ready` или `exposure→ESP32`. В документах указывать измерительную точку и конфигурацию.

---

## 10. Как другие LLM должны пользоваться и пополнять этот документ

### 10.1. Инструкция при открытии новой сессии

> По команде `восстанови память SIEE` прочитай текущие `AI_CONTEXT.md`, `PROJECT_CONTEXT.md`, применимые ES / Data Contracts, `AGENTS.md`, `docs/handoffs/WORKING_BASELINE.md`, этот Graphify handoff и `docs/diagnostics/shadow_uart_candidate_20261029.md`. Сначала учитывай самые свежие датированные разделы и первичные доказательства, а не устаревший snapshot от 12 ноября в §0/§13. По состоянию на 13 ноября есть motor-off run 64/64 `FOLLOW_ELIGIBLE`; нельзя заново называть старую проблему v3 обязательным P0 блокером без проверки нового pipeline. Уточни последние доступные branch/commit, текущую калибровку/activation, состояние Pi только при наличии свежих данных, перечисли факты, решения, гипотезы, неизвестное и один следующий шаг MVP. Работай по одному шагу. Это только восстановление контекста: не меняй файлы, код, настройки и не запускай оборудование. Если первичный источник недоступен, отмечай это прямо. Для записи изменений используй отдельные команды `обнови документ` / `обновить документ`.

### 10.2. Где хранить и как сохранять историю

**Рекомендуемое место в repo:** `docs/handoffs/SIEE_GRAPHIFY_MVP_HANDOFF_20261112.md`. При последующих обновлениях сохранять **одно и то же имя/ID**, не плодить разрозненные `FINAL_v2` и `latest2`. При долгом развитии можно переименовать в нейтральное `SIEE_GRAPHIFY_MVP_HANDOFF.md` **явным отдельным изменением**, оставив историю Git.

В конце файла поддерживать **append-only журнал**. Основные sections 0/8 допускается обновлять как текущий digest, **но** сначала добавить событие с точным evidence и не удалять старые результаты. Фиксировать commit SHA файла и все source SHA при доступности. Текст в markdown должен оставаться читаемым без Graphify, ChatGPT или внешнего сервиса.

**Правило неопределённости:** если нет оригинального JSONL, написано `по сводке ...`, а не `самостоятельно перепроверен raw journal`. Если модель не может прочитать первичный файл, явно отмечать, что результат взят из проверенного handoff. Не выдумывать отсутствующие метрики, timestamp и filenames.

### 10.3. Шаблон одной записи журнала

```markdown
### YYYY-MM-DD HH:MM [Europe/Moscow] — Короткий заголовок
- **Цель:** ...
- **Источник:** repo/branch/commit; Pi checkout; launcher/args; source journal path + SHA-256, если известен.
- **Проверено:** ...
- **Метрики:** denominator, count, p50/p95/max, exact timing definition.
- **ФАКТ:** ...
- **ГИПОТЕЗА:** ...
- **РЕШЕНИЕ оператора:** ... / не принято.
- **Оставшийся вопрос:** ...
- **Следующий один проверяемый шаг:** ...
- **Изменены файлы:** ... / нет.
- **Влияние на калибровку/Measurement/motors:** ... / без изменений.
```

### 10.4. Правило ответственности за обновление

LLM должна предлагать запись после завершения осмысленного эксперимента и **вносить её по любой из двух общих команд** `обнови документ` / `обновить документ` **вместе с `PROJECT_CONTEXT.md`**. Отдельный явный запрос обновить только Graphify handoff меняет только этот handoff. Обычная переписка сама по себе не гарантирует сохранения Markdown в GitHub/Drive. В новом чате надо открыть актуальный файл и подтвердить дату/commit; фраза `используй handoff` не является командой синхронизации.

---

## 11. Журнал развития этого handoff (append-only)

### 2026-11-16 — GitHub MVP source preservation and refreshed Graphify AST

**FACT (2026-11-16, source-code checkpoint):** The operator committed the Fast Shadow Python/UART runtime and ESP32 source `v4_2_uart_shadow_v2_initial_bias` as `a815c262dc71c95a99e4280792e39a89bbf31933`, merged the 16 November documentation, and pushed the result to GitHub branch `codex/shadow-turtlesim-follow-20261111`. The Pi local and remote Git heads matched exactly at `db8097ea4239dcf45ef7598c831a45648d2498fd`. An independent clean detached Git worktree on the laptop was checked at this SHA. This is source preservation, not a rerun of physical following or proof that a flash binary/calibration/evidence is backed up. The non-versioned `.before_*` files, patch and helper remain outside Git; a 57 KB worktree archive was copied from Pi to laptop and both copies had SHA-256 `a5a81a6b462c34ff0e939e9bbf05765037aae32e80ef8aa8299f08df84da61a8`.

**FACT (Graphify AST rebuilt locally):** Graphify CLI `0.9.107`, `extract --code-only` on the exact clean checkout `db8097ea4239dcf45ef7598c831a45648d2498fd` (535 code files, no Graphify Cloud/LLM extraction), followed by `cluster-only --no-label`: **4,599 nodes, 13,658 edges, 300 communities**. Historical GitHub-code graph at `60eeade`: 4,500 nodes, 13,379 edges, 290 communities; deltas are +99/+279/+10, not a direct quality or complexity measure. Graphify reported 9 files with partial syntax extraction (including ESP32 `remote_stop_observer.h` variants), 65 code files without symbols, and 750 inferred edges; this is not evidence of a firmware compilation failure.

**Graph provenance (operator SHA-256, laptop local files only):** `~/graphify_sie_mvp_20261116/graphify-out/graph.json` = `9e068e27a46cfca02382370cb21465c749a3e6ad35fc1d16e948ab96e04c4e93`; `GRAPH_REPORT.md` = `0ef3a084d0089913ddf06dd6a7ddd174b303d3c77b24c16aaf0c03ad85cfdf29`; `graph.html` = `570c285102b1a798d1e933c417214abef21ab883866687c23a5a1267e78ba636`. The graph files were **not yet copied to GitHub or Drive**; these hashes are provenance, not remote-backup verification.


### 2026-11-15 — Движущийся человек: RGB ID и текущая stereo-глубина торса

- **ФАКТ, источник:** `/home/elwis/.local/state/sie/evidence/shadow_fast_20261115_134056`, архив `shadow_fast_20261115_134056_review.tar.gz` SHA-256 `4d85b02bf2efe3f9e26545aee62c2a8b58e7fa10afd6839ea223419e876db5f1`. Проверены Bridge JSONL, точные audit JSON и 15 source bundles. Журнал: dropped=0, errors=0; snapshots 15/15. Код на Pi: ветка `codex/shadow-turtlesim-follow-20261111`, коммит `d00d4e0949c291ae86b45f80c5c7c0a49ce1b472`.
- **ФАКТ:** 215 camera cycles: 143 `FOLLOW_ELIGIBLE`, 72 `PAUSE`. Циклы 1–41 сохранили ID `:1`, 42–111 дали 70 пауз при уходе цели к правому краю (61 без instance, девять с непригодным raw instance); 112–113 зафиксировали два текущих RGB/mask/torso bootstrap цикла без расстояния, 114–215 сохранили новый ID `:2` все 102 цикла. Даже цикл 114 при `DEPTH_MAD_EXCEEDED` уже получил текущую торсовую поверхность. В 32 eligible циклах рамка человека касалась верхней границы изображения, но видимый торс и ID сохранялись. Из 24 циклов с `DEPTH_MAD_EXCEEDED` 22 были eligible, два оставались bootstrap `PAUSE`. Двух одновременно eligible людей в прогоне не было.
- **ВЫВОД:** текущая RGB instance mask удерживает цель при движении, включая верхнее обрезание человека с видимым торсом, и связывает её с текущими OV9281 stereo-точками для диагностической оценки глубины торса. После долгого исчезновения цель возвращается с новым ID за два bootstrap цикла; ID не должен сохраняться сквозь 70 циклов отсутствия. Это закрытый вопрос для camera-only preview. Не представлять depth diagnostic как проверенную физическую ошибку расстояния или admitted `Measurement`.
- **РЕШЕНИЕ оператора:** для мобильного MVP принять ранее проверенную калибровкой и физическими тестами стерео основу расстояния на рабочем участке 0,5–4,5 м; погрешность в несколько сантиметров допустима, LiDAR планируется как дополнительный источник. Критерии результата: RGB находит и удерживает движущуюся цель, depth выдаёт связанное с ней расстояние, моторы двигают тележку, тележка подруливает к этой цели. Первые два пункта показаны в этом motor-off прогоне; моторы и подруливание уже испытывались отдельно, но ещё не от текущего Fast Shadow потока.
- **СЛЕДУЮЩИЙ ШАГ:** связать Fast Shadow с существующим ограниченным UART управлением, проверить под наблюдением короткий участок движения и подруливания по текущей цели, с паузой при её потере. Повтор калибровки, неподвижного человека и прямолинейного движения не является условием этого шага.
- **ГРАНИЦА ДОКАЗАТЕЛЬСТВ:** текущий прогон проходил с выключенными моторами; физическая ошибка именно новой оценки по торсу отдельно не измерена, двухчеловечная принадлежность и независимая синхронизация экспозиций не проверены. Это не отменяет прежних результатов стерео. Полный разбор и первичные указатели: `docs/diagnostics/shadow_fast_moving_person_track_20261115.md`.

### 2026-11-14 — Единая команда read-only восстановления памяти SIEE

- **РЕШЕНИЕ оператора:** `восстанови память SIEE` является отдельной командой для нового чата и существующей сессии: открыть текущие проектные документы и связанный Graphify handoff, проверить первичные источники и кратко восстановить точку продолжения.
- **ОТЛИЧИЕ:** `обнови документ` / `обновить документ` записывают оба документа и синхронизируют GitHub/Drive; `восстанови память SIEE` ничего не записывает и не запускает, а только читает и формирует резюме. Не считать старый AST-граф свежим без новой extraction.
- **ВАЖНО:** стартовый prompt §10.1 приведён в соответствие с успешным motor-off 64/64 `FOLLOW_ELIGIBLE` от 13 ноября, чтобы следующая LLM не начинала с уже устаревшего диагноза v3 без проверки новой ветки.
- **Влияние на физический MVP:** отсутствует, это изменение лишь документации и протокола передачи контекста.

### 2026-11-14 — Единая команда синхронизации контекста

- **РЕШЕНИЕ оператора:** `обнови документ` и `обновить документ` теперь обновляют **оба** документа: `PROJECT_CONTEXT.md` и Graphify handoff, с проверкой исходных GitHub и приватных Drive-копий.
- **ФАКТ:** при сверке текущая GitHub-версия этого handoff содержала две записи 13 ноября, отсутствовавшие в старой Drive-копии; при синхронизации они сохранены полностью.
- **Область изменения:** только правило поддержки контекста и выравнивание истории. Никаких новых экспериментов, аппаратных действий, изменённых калибровок или допусков к движению.

### 2026-11-12 — Первая фиксация Graphify-аудита и состояния Fast Shadow MVP

- **Создан документ** для передачи контекста между LLM в основной ветке `codex/shadow-turtlesim-follow-20261111`.
- **ФАКТ:** локальная установка Graphify 0.9.107, два построенных AST-графа: GitHub 4500/13379/290 и Pi V6 4286/12706/257.
- **ФАКТ:** сравнение `Ar0234Ov9281DynamicAssociationAuditNode` выявило `_association_range` и `_prepare_stereo_pair`, разделение diagnostic/activated диапазонов и сохранение stereo evidence при RGB refusal.
- **ФАКТ:** исходники показывают наследование MetricMeasurement → DynamicAudit → ControlPreview и отдельные скрипты-потребители диагностических ROS topics. Из этого **не** следует, что запрещённый Measurement реально публиковался.
- **ФАКТ:** на Pi профиле 0.5–2.0 м `execution_authorized=False`, `actuator_bridge=DISABLED_PHASE_1`; экспериментальный Shadow bridge отдельный путь. Пользователь отклонил предложения превращать MVP-работу в дополнительные барьеры и поддержал фокус на pipeline/timing/real experiments.
- **ФАКТ по инженерному журналу:** 117-cycle Fast Shadow camera-only test показал 87 selected-target frames, 60 coherent mask-depth, 117 `PAUSE`, конфликт 2 v3 boxes vs 1 COCO eligible instance и >500-ms decision age.
- **ГИПОТЕЗЫ:** дублирующие v3 boxes либо false positives/second person; дополнительное v3 inference или синхронное ожидание создаёт latency. Ни одна не принята без raw per-cycle evidence.
- **Следующий шаг:** собрать компактные v3 boxes/confidence и per-cycle `v3_inference_s`, локализовать конкретное узкое место Fast Shadow, измерить одно улучшение.
- **Ограничение источника:** исходная shared ChatGPT conversation по URL не была прочитана; документ не заменяет её стенограмму. Raw `shadow_fast_20261112_122628/bridge.jsonl` в текущем рабочем контексте не был заново перечитан; числа получены из `docs/diagnostics/shadow_uart_candidate_20261029.md`.

### 2026-11-13 — Локальная поверхность проходит решение текущего кадра

- **ФАКТ, источник:** Pi evidence `/home/elwis/.local/state/sie/evidence/shadow_fast_20261113_181718`, архив оператора `shadow_fast_20261113_181718_review.tar.gz` (Library `libfile_47c6587477708191a824fbb039ae0067`) с `bridge.jsonl` и 64 точными audit JSON. Прогон `MOTOR_OFF_DIAGNOSTIC`, без команды моторам.
- **ФАКТ:** все 64 camera cycles дали `FOLLOW_ELIGIBLE`: 31 `CURRENT_FAST_MASK_OBSERVATION` при когерентном общем MAD и 33 `CURRENT_STABLE_LOCAL_PREVIEW` при `DEPTH_MAD_EXCEEDED`. Во всех 33 последних audit содержит текущий `shadow_target_bearing_deg` и однозначный совпавший RGB track. Один track ID на все 64 цикла; ни исчезновения цели, ни сцены с двумя людьми в этом прогоне нет.
- **ФАКТ:** максимальный возраст по driver timestamp до решения: AR0234 337.188 мс, OV9281 333.264 мс; физическое время экспозиции независимо не проверено. Локальный stable-front имел 2619–4008 точек, оценка расстояния от фронта в Bridge 2.174–2.613 м. Это диагностическая оценка, а не измеренный допуск физической поверхности человека.
- **РЕШЕНИЕ:** этап MVP «решение по текущему кадру с локальной поверхностью вместо общего MAD как единственного блокирующего признака» признан успешным для motor-off Fast Shadow. Это не допуск `Measurement` и не разрешение на движение.
- **Уточнение диапазона:** расширенный условный supervised-профиль v2 имеет `[0.5, 4.5]` м, SHA-256 `c835a304cc2758843747400c30f09a567b5ac74ebfd7908ea8ee14a013f519d9`; он уже зафиксирован в `PROJECT_CONTEXT.md` и не разрешает динамическое движение сам по себе. Однако Fast Shadow launcher в этом прогоне загрузил старый v1 с `[0.5, 2.0]` м, а диапазон preview установил `[0.5, 4.5]` м. Поэтому `activated_measurement_range_m` ошибочно показывал `[0.5, 4.5]`, тогда как сохранённый `activated_depth_range_m` равен `[0.5, 2.0]`. Все 64 оценки 2.174–2.613 м лежат внутри диапазона v2 и вне загруженного v1. Коммит `f25a8aba6ffceff8556c2dcfc6d4a2a549f39e44` исправляет только запись первого поля, не меняя профиль. Предыдущий коммит `04ada455c5d57fbb2454abfe1194e88e3bad1022` обеспечил вычисление угла на MAD-кадрах. Новое поле после `f25a8aba` на Pi ещё не проверялось.
- **Следующий шаг MVP:** сопоставить локальную глубину с реальным зазором от фронта тележки на рабочем расстоянии около 2.5–2.65 м, затем явно увязать Fast Shadow с условным v2 диапазоном 0.5–4.5 м и отдельно решить применимость профиля к динамическому следованию. Не возвращаться к подбору общего MAD или повторной проверке скорости уже работающего motor-off контура.

### 2026-11-13 — Mask-only launcher больше не зависит от неиспользуемой YOLO v3

- **Источник:** branch `codex/shadow-turtlesim-follow-20261111`, implementation commit `fcb1959fc637e6cfdbec3659edb1d1d6a650c0b2`; исходный отказ оператора при подготовке v2-прогона: проверенная v3 с SHA-256 `fccd45fbcf490134eb786ab3b38cf115dd03466edd85801ad44c8353f38549f5` отсутствовала на Pi, а неаутентифицированная Drive-загрузка вернула 920419 байт с SHA-256 `efecc7c072e7b9fd598cd44099c078e7f641859c8e882de35cdf9fb845dc9588` и была корректно отвергнута до установки.
- **ФАКТ:** прогон `shadow_fast_20261113_181718` использовал `semantic_source=segmentation_mask`; во всех 64 camera rows поля v3 отсутствуют, `rgb_detector_s=0`, семантика и track получены из текущей COCO instance mask с SHA-256 модели `2f6ce726f47b7d0eb276d29e11df9fc181758a8f8eb2fb38d13558f64b62bdbf`.
- **Изменение:** диагностический mask-only launcher явно отключает базовый AR v3 detector и больше не требует `SHADOW_RGB_MODEL_PATH`. Строгий `v3_mask_binding` путь по-прежнему требует модель v3 и проверяет точный SHA-256. Базовый MeasurementNode и DynamicAudit сохраняют detector включённым по умолчанию; отключение разрешено только явно обозначенному diagnostic subclass.
- **Проверка:** `py_compile` двух изменённых ROS-модулей, `bash -n` обоих Fast Shadow launcher, две новые launcher contract-проверки и `git diff --check` прошли. Полный pytest в рабочей среде не запускался: модуль `pytest` отсутствует.
- **Влияние:** калибровка, v2 activation profile, mask/stereo алгоритм, решения `FOLLOW_ELIGIBLE`/`PAUSE`, Measurement и motor boundary не изменены. Следующий Pi-прогон остаётся motor-off и проверяет профиль v2 на уже работающем segmentation-mask пути без фиктивной зависимости от v3.

---

### 2026-11-15: Fast Shadow physical motion, asynchronous UART/vision and applied steering (confirmed)

**FACT — physical motion:** Raspberry Pi 5 → ESP32 over UART `/dev/ttyAMA0` issued finite `START`/`RESUME` segments from Fast Shadow, with operator-observed motion on the floor. `shadow_fast_20261115_200627/bridge.jsonl` completed 6 segments and ended at `READY`, PWM 0/0, STOPPED. A subsequent run `shadow_fast_20261115_204105` completed 4 segments under the first Track ID and 6 under the next command session; the previous command was stopped before the new command ID was started. The off-centre floor test initially drifted right even though the operator stood left; there was *no applied steering* in those runs, so the sign was not established.

**FACT — identified bottleneck and local implementation:** While `run_shadow_uart.py` synchronously awaited ESP32 statuses, consuming the `shadow_live_bridge.py` observation generator stopped. Real UART logs showed STARTING at ~128–297 ms, DRIVING at ~455–592 ms, BRAKING at ~736–770 ms after command acceptance. Short segments left fresh target bearing unavailable for steering; one attempted ordinary STEER returned `NO_MATCHING_ACTIVE_STEERED_FORWARD` and completed safe STOP. Locally applied asynchronous producer/latest-observation buffer decoupled ROS camera updates from sequential UART motion; steering during STARTING selects a fresh observation of the same Track ID. The operator reported local tests `PASS async producer continues during slow consumer, latest-wins`, `simulation SESSION_ENDED ['START', 'STEER'] [20, 20, 20] None`, and `PASS fresh steering dispatched during STARTING and STOP confirmed`. The runtime patch is **working-tree evidence only**, not a verified GitHub code commit.

**FACT — ESP32 steering actually applied:** Lifted-wheel live experiment, 9 finite segments; `last_steer_update_seq=5`, `last_steer_biased_drive_cycles=3`, `last_steer_first_applied_bias_pwm=-20`, `last_steer_last_applied_bias_pwm=-20`, right/left steering PWM sums `666/405`; final `READY`, STOPPED, PWM 0/0, no faults. Person was **left of cameras**. This is direct telemetry of applied steering, not only an accepted UART call. No physical ground-track left-turn confirmation yet.

**OPEN:** Test real chassis turning toward the left-side target on an unobstructed floor; verify stopping after target loss and final no-fault zero PWM. Maintain diagnostic-only torso depth semantics; these motor tests do not certify physical-free-space clearance, arbitrary autonomous navigation, a new calibrated measurement, or proven reliable Follow Person. Do not count per-segment odometry as cumulative traveled distance.

**Evidence:** `/home/elwis/.local/state/sie/evidence/shadow_fast_20261115_200627/bridge.jsonl`, `.../shadow_fast_20261115_201443/bridge.jsonl`, `.../shadow_fast_20261115_204105/bridge.jsonl` and `bridge.session-002.jsonl`, plus final lifted-wheel operator terminal log dated 2026-11-15. The current repo branch `codex/shadow-turtlesim-follow-20261111` contains historical code; the asynchronous runtime changes are reported locally applied and should not be attributed to this documentation commit.


---

## 12. Первичные указатели, проверенные ссылки и provenance

### Source-of-truth и нормативные документы

- `AI_CONTEXT.md` (version 0.2): `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/AI_CONTEXT.md`
- `PROJECT_CONTEXT.md`: `https://github.com/stanisked/SIE/blob/f630eb1/PROJECT_CONTEXT.md`
- Приватная текущая Drive-копия `PROJECT_CONTEXT.md`: `https://drive.google.com/file/d/1mRj9UluoMptShOMPMz4h_MbCFczlVn0o/view`
- `AGENTS.md`: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/AGENTS.md`
- ES-002 `SIE_RULES.md`: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/docs/architecture/SIE_RULES.md`
- ES-006 `SIE_EVIDENCE_GRAPH.md`: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/docs/architecture/SIE_EVIDENCE_GRAPH.md`

### Shadow и recent experiment

- Shadow handoff `docs/diagnostics/shadow_uart_candidate_20261029.md`: `https://github.com/stanisked/SIE/blob/f630eb1/docs/diagnostics/shadow_uart_candidate_20261029.md`
- `run_shadow_fast_preview.sh`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tools/run_shadow_fast_preview.sh`
- `shadow_live_bridge.py`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tools/shadow_live_bridge.py`
- `shadow_fast_adapter.py`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tools/shadow_fast_adapter.py`
- `run_shadow_uart.py`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tools/run_shadow_uart.py`
- `summarize_shadow_fast_preview.py`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tools/summarize_shadow_fast_preview.py`
- `test_shadow_fast_adapter.py`: `https://github.com/stanisked/SIE/blob/f630eb1/vision_core/tests/test_shadow_fast_adapter.py`
- Raw Pi journal, **не загружен сюда**: `/home/elwis/.local/state/sie/evidence/shadow_fast_20261112_122628/bridge.jsonl`

### Graphify investigations

- Base metric node: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/ros2/sie_ros2/sie_ros2/ar0234_ov9281_metric_measurement_node.py`
- Dynamic audit: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/ros2/sie_ros2/sie_ros2/ar0234_ov9281_dynamic_association_audit_node.py`
- Control preview: `https://github.com/stanisked/SIE/blob/60eeade6472d744868fbce24b2b885586d5034f2/ros2/sie_ros2/sie_ros2/ar0234_ov9281_control_preview_node.py`
- ROS integration tests: `vision_core/tests/test_shadow_stereo_before_target.py`, `vision_core/tests/test_live_shadow_local_surfaces.py`, `vision_core/tests/test_shadow_live_bridge.py`.
- Исходный пользовательский shared chat (недоступен при составлении): `https://chatgpt.com/share/6af5d654-c47c-83ed-8615-e224c3f8ae10`.

**Проверка источника перед использованием:** ссылки с фиксированными commit идентификаторами не меняются при дальнейших коммитах. `f630eb1` и `60eeade...` являются разными срезами. Если новый checkout имеет другой hash, нужно читать новый код и добавлять отдельную запись, не подменять старое доказательство.

---

## 13. Критерий полезного следующего результата

Этот документ не требует нового фреймворка или рефакторинга ради самого рефакторинга. Следующий реальный прирост для MVP будет, если новый **camera-only** журнал покажет:

1. **Почему** на single-person сцене возникает `v3_count=2` и какие именно boxes/score отличают дубликат от второго человека.
2. На каких стадиях теряются ~**168 мс сверх** экспериментального бюджета 500 мс по медиане driver-to-decision (668 − 500); учитывать, что это арифметическая разница двух метрик одной конфигурации, не готовое объяснение причины.
3. После точечного исправления: измеренные доли успешного exact-cycle binding, своевременного `FOLLOW_ELIGIBLE` и корректного `PAUSE` при отсутствии/неоднозначности цели, с сохранением подлинных cycle IDs и полных таймингов.

**На этом этапе не требуются новые P0-процедуры согласования. Требуется работающий, измеримый MVP.**

---

## 2026-11-30 — Журнал продолжения: автономное исследование квартиры

**РЕШЕНИЕ владельца:** первая полноценная миссия мобильного MVP — самостоятельно исследовать всю квартиру и построить единую карту всех доступных помещений. Ограничение первого маршрута 1–2 м отклонено. Длина маршрута определяется целью и пространством. Frontier-based exploration — предложенный механизм выбора кандидатов целей, не замороженный контракт. Decision Engine, World State, Data Contracts, Evidence Graph и существующие ограничения безопасности сохраняются.

**ФАКТЫ (отчёты оператора):** LD19 Mount v2: 40 базовых сканов без ближних возвратов, sweep 706 сканов, 321469 валидных точек, 0 возвратов ≤0.45 м. TF [-0.225, 0, 0.430] м, RPY 0. Карта motor-off PASS: 2574 скана, 1830/1830 полная цепочка TF в движении, 206×105 ячеек по 0.05 м. Step 75.6c PASS: commit 70e95ca85d5177e54caff5f55e30446ac7a74ad1, evidence `/home/elwis/.local/state/sie/evidence/step75_6c_v2_recorded_ce64lkr7`, маршрут 1.014219517 м из фактической позиции, swept footprint collision null, 35 исходных контрольных сумм проверены.

**ФАКТ / OPEN:** Step 75.6d source 4c7a0cfbf3fe16f5ea77025b28878a2f71a5fd67, evidence `/home/elwis/.local/state/sie/evidence/step75_6d_local_costmap_0uslxv__`. 772 скана, 771 входной TF, 16 FREE→LETHAL, 11 обратно FREE, 5 остались LETHAL (без доказанной привязки к мишени). Lifecycle FINALIZED, но зависание процесса и SIGKILL -9; общий FAIL CHILD_SHUTDOWN_NOT_CLEAN, launcher exit 1. LD19 exit 0, граф EMPTY, оба serial-порта свободны. Последняя строка о Destroying bond не доказывает первопричину. Частные файлы ещё не изучены непосредственно в ChatGPT; Codex запросил интерактивное копирование, завершение копирования не подтверждено. Исправление не опубликовано, лимит Codex исчерпан.

**Следующая проверяемая точка (01.12):** сверить локальный и GitHub HEAD, сохранить незавершённую работу Codex; восстановить доступ к evidence, исправить завершение standalone Costmap, провести синтетический тест на Pi Jazzy без сенсоров/UART/актуаторов. Не повторять физическое испытание с мишенью без регрессии. Затем Controller Server recorder-only, проверка исполнительного контура и торможения, затем автономное исследование. V13 fault открыт; navigation_admitted=false, powered_motion_authorized=false. Низкие препятствия ниже 465 мм требуют покрытия другими средствами. PR #13, калибровки, firmware, odometry и исходные evidence сохраняются.

Полная запись с SHA и ограничениями: [Spatial navigation handoff](SIE_SPATIAL_NAVIGATION_HANDOFF_20261127.md#2026-11-30--apartment-exploration-mvp-continuation-checkpoint). Graphify не пересчитывался при обновлении документов, свежий AST не заявляется.

## 2026-12-01 — Step 76.4 consolidated traction continuation

**FACT / CANDIDATE / OPEN.** Step 76.3 closed with 93 accepted commands, 86 odometry publications and three verified evidence files. Both physical Step 76.4 runs remain FAIL. The v16.3 journal confirms `WHEEL_PROGRESS_MISSING` during pivot, not a UART or odometry computation defect. Historical loaded traction knowledge must be reused. The v16.4 patch is available as a ChatGPT artifact, SHA-256 `5dfafd642b8d32d0b708a17c3cff73391acb88bc45cb917a0b73fc79327ba9f6`; it has not been published as executable source or built/flashed on the operator's laptop according to the available record. The owner requests work without Codex, one checkable step at a time. Preserve ARCH-014 NO RESTRICTIONS and essential physical safety. Read the [current handoff](https://github.com/stanisked/SIE/blob/codex/siee-three-sensor-spatial-association-v1-20261126/docs/handoffs/SIEE_STEP76_4_CONTINUOUS_TRACTION_HANDOFF_20261201.md) for evidence, exact recovery workflow and ESP32 app-only upload procedure. This documentation commit does not change any firmware, calibration, geometry, original evidence, Graphify AST or PR #13. Do not repeat closed experiments without regression evidence.
