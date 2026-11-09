# Управление воротами Nice SPIN: план реализации этапа 1

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Стенд, на котором устройство на XIAO ESP32-S3 (затем XIAO ESP32-C6) через Matter управляет имитатором блока Nice SNA2 и показывает в Apple Home настоящий статус ворот.

**Architecture:** Вся логика лежит в чистых C-компонентах без ESP-IDF и проверяется тестами на компьютере. `gate_core` распознаёт сигнал FLASH, ведёт команды и выбирает сигнал светодиода. `nice_core` моделирует блок Nice. Один и тот же `nice_core` работает в имитаторе на ESP32-WROOM-32 и в custom chip для Wokwi. Прошивка устройства и имитатора — тонкие слои над этими компонентами.

**Tech Stack:** C11, C++17, ESP-IDF v6.0.2, esp-matter `release/v1.6.1` (закреплённые коммиты как в `../toggle-gate/docs/toolchain.md`), CMake и CTest для тестов на компьютере, Wokwi (custom chip API, `wokwi-cli`).

**Spec:** [docs/superpowers/specs/2026-11-08-gate-controller-design.md](../specs/2026-11-08-gate-controller-design.md)

## Global Constraints

- Matter поверх Wi-Fi 2,4 ГГц, добавление в Home по BLE. Thread выключен. Test VID `0xFFF1`, test PID `0x8000`, test DAC.
- В Home только ворота: команда открыть и закрыть, статус «открыто» или «закрыто», видимая ошибка команды. Других endpoint нет, веб-интерфейса нет, обновления по сети нет.
- Стенд: XIAO ESP32-S3. К воротам едет XIAO ESP32-C6, перед отправкой все проверки повторяются на ней. Прошивка собирается для обоих target из одних исходников.
- Поддерживается только пошаговый режим Nice «открыть – стоп – закрыть – стоп».
- Импульс реле 0,5 с, пауза между импульсами не меньше 1 с, не больше 3 импульсов на команду.
- Импульс реле формирует только RMT, вывод реле трогает только `relay_out`. Сторожевой таймер задачи реле: перезагрузка, таймаут не больше 1 с; сторожевые таймеры прерываний и RTC включены. Вывод реле с резистором 10 кОм к земле, модуль реле включается высоким уровнем. Аналогового ограничителя нет (решение владельца от 2026-11-09). Замыкание при зависании, сбросе, прошивке по USB и переходах питания не дольше 1,5 с. Замыкание дольше 3 с включает у Nice «всегда открыто».
- Ни одного импульса без команды из Home: при включении, перезагрузке, сбросе, потере Wi-Fi, сбое прошивки.
- Изменение, пришедшее не из Home, отражается в Home сразу после распознавания, цель не позже 2 с после смены сигнала FLASH.
- «Горит» читается как ровное при амплитуде 17–36 В, рубке от 50 Гц, заполнении не меньше 30 %, провале не длиннее 10 мс.
- Все тайминги живут в `shared/include/flash_timing.h` и `firmware/components/gate_core/include/gate_config.h`.
- Ток A4988 не выше 0,7 А, выставлен и замерен до первого запуска мотора.
- Комментарии в коде и названия тестов на английском. Документы на русском.
- Работа идёт в ветке `feat/gate-stage1`, созданной от `main` без отслеживания (`git switch -c feat/gate-stage1 --no-track main`). Коммиты в формате Conventional Commits, без строк об авторстве Claude.
- После каждой задачи результат показывается владельцу, вопросы о следующей задаются до её начала. Новые решения сначала вносятся в спецификацию и этот план.

## Обязательные навыки

Требование владельца из спецификации: весь код без исключений пишется и проверяется с навыками, относящимися к этому коду и типу разработки. Навык загружается заново в начале каждой задачи, а не применяется по памяти.

| Работа | Навыки |
|---|---|
| Любая новая логика | `superpowers:test-driven-development` |
| Прошивка ESP32, ESP-IDF, Matter, FreeRTOS, GPIO, таймеры, сторожевые таймеры | `esp32-firmware-engineer` и его справочники по теме |
| Код на C и C++, включая Wokwi custom chip | `cpp-coding-standards`, `modern-cpp` |
| Проверки на стенде и сценарии Wokwi | `robotics-testing` (hardware-in-the-loop, детерминированные сценарии) |
| Скрипты на Python, если появятся | `python-testing-patterns`, `python-anti-patterns` |
| Инструкция для человека у ворот | `humanizer-ru` |
| Ошибки и падения | `superpowers:systematic-debugging` |
| Завершение задачи, до отправки на ревью | `simplify` на изменённом коде, затем `superpowers:verification-before-completion` (решение владельца от 2026-11-09: упрощение всегда до ревью) |
| Завершённая задача и вся ветка | `superpowers:requesting-code-review`, `code-review` |
| Независимая проверка кода, схем и решений | `second-opinion` через Codex, только чтение, на каждой завершённой задаче |
| Ответы на замечания ревью | `superpowers:receiving-code-review` |
| Завершение ветки | `superpowers:finishing-a-development-branch` |
| Задача, для которой нет подходящего навыка | `find-skills` до начала работы |

В сообщении о завершении задачи указывается, какие навыки применены и что они изменили.

## Review Focus

- Двойное нажатие в Home или «открыть», а сразу за ним «закрыть»: новая команда заменяет текущую, пауза между импульсами не нарушается, лишнего импульса нет. Тест в Task 3.
- Кнопку на стене нажали во время нашей команды: команда завершается ошибкой без новых импульсов, статус следует за FLASH. Тест в Task 3.
- Устройство включилось, когда ворота уже едут: состояние «неизвестно» до распознавания, импульсов нет, команда ждёт не дольше двух медленных периодов. Тесты в Task 2 и Task 3.
- Одиночная помеха или рубленый сигнал у границы допусков: состояние не мигает между «закрыто» и «не закрыто». Тест в Task 2.
- Переполнение счётчика миллисекунд (`uint32_t`, примерно через 49,7 суток): распознавание и таймауты работают через границу. Тесты в Task 2 и Task 3.

## Структура файлов

```
shared/include/flash_timing.h     периоды мигания FLASH, общие для устройства и имитатора
firmware/                         прошивка устройства, ESP-IDF + esp-matter
  CMakeLists.txt, partitions.csv
  sdkconfig.defaults              общее, рабочий журнал урезан
  sdkconfig.defaults.esp32s3      XIAO ESP32-S3, flash 8 МБ
  sdkconfig.defaults.esp32c6      XIAO ESP32-C6, flash 4 МБ
  sdkconfig.debug                 полный журнал
  sdkconfig.sim                   сборка для Wokwi: без Matter, команды из консоли
  main/
    app_main.cpp                  запуск и связывание модулей
    board_config.h                выводы для S3 и C6
    relay_out.h/.cpp              импульс реле, сторожевой таймер задачи
    flash_in.h/.cpp               фронты FLASH с отметками времени
    gate_task.h/.cpp              цикл 10 мс: декодер, контроллер, публикация состояния
    matter_app.h/.cpp             узел Matter, выбранный тип устройства, ошибка в Home
    demo_gate.h/.cpp              ворота внутри прошивки на nice_core, для проверки Home без стенда
    sim_console.h/.cpp            команды open, close, status в сборке для Wokwi
    status_led.h/.cpp, boot_button.h/.cpp
    Kconfig.projbuild             GATE_ENDPOINT_KIND, GATE_DEMO, GATE_SIM
  components/gate_core/           чистый C: gate_config.h, flash_decoder, gate_controller, status_policy
  test_host/                      тесты gate_core и nice_core на компьютере, minitest.h
emulator/                         имитатор блока Nice, ESP-IDF без Matter, target esp32
  main/ app_main.c, stepper.c, pp_input.c, flash_out.c, emu_console.c, emu_board.h
  components/nice_core/           чистый C: модель блока Nice SNA2
virtual/wokwi/                    diagram.json, wokwi.toml, nice-sna2.chip.c/.json, scenarios/*.yaml
docs/wiring.md                    соединения стенда, расчёт входа FLASH, подключение модуля реле
docs/site-check.md                инструкция для человека у ворот (шаг 0 спецификации)
docs/toolchain.md                 версии инструментов
docs/bringup-log.md               результаты проверок на железе
README.md                         сборка, прошивка, добавление в Home
```

Выводы (XIAO, одинаковые подписи на обеих платах):

| Назначение | Подпись | ESP32-S3 | ESP32-C6 |
|---|---|---|---|
| Реле, вход модуля с высоким активным уровнем, 10 кОм к земле | D1 | GPIO2 | GPIO1 |
| Вход FLASH от оптопары, активный низкий | D3 | GPIO4 | GPIO21 |
| Кнопка BOOT | — | GPIO0 | GPIO9 |
| Светодиод платы, активный низкий | — | GPIO21 | GPIO15 |

На S3 strapping-выводы GPIO0, GPIO3, GPIO45, GPIO46, на C6 — GPIO4, GPIO5, GPIO8, GPIO9, GPIO15. Реле и FLASH на них не ставятся. На C6 GPIO3 и GPIO14 заняты переключателем антенны.

---

### Task 1: Репозиторий, инструменты, схема соединений и заказ

**Files:**
- Create: `docs/toolchain.md`, `docs/wiring.md`, `docs/bringup-log.md`, `README.md` (заготовка), `firmware/test_host/minitest.h` (копия из `../toggle-gate/firmware/test_host/minitest.h`)
- Create: `docs/site-check.md`

**Interfaces:**
- Produces: выводы из таблицы выше; номиналы входа FLASH и подключение модуля реле в `docs/wiring.md`.

- [ ] **Step 1: Ветка.** `git switch -c feat/gate-stage1 --no-track main`, затем `git branch -vv`: у ветки нет upstream.
- [ ] **Step 2: `docs/toolchain.md`.** Перенести версии и пути из `../toggle-gate/docs/toolchain.md`: ESP-IDF v6.0.2 `7101770d`, esp-matter `1a1b29e`. Проверить, что `source ~/esp/esp-idf/export.sh && source ~/esp/esp-matter/export.sh` проходит.
- [ ] **Step 3: `docs/wiring.md`, стенд.** Таблица соединений XIAO ↔ модуль реле (COM/NO) ↔ вход PP имитатора; выход FLASH имитатора → NPN-транзистор, коммутирующий 12 В → вход FLASH устройства; A4988 ↔ ESP32-WROOM-32 ↔ 17HS4023; кнопки «стена» (параллельно PP на землю) и «препятствие»; общая земля. Выводы имитатора выбрать вне strapping-выводов ESP32 (GPIO0, 2, 5, 12, 15) и вне GPIO6–11.
- [ ] **Step 4: `docs/wiring.md`, вход FLASH.** Дискретные детали: PC817, резистор 3,9 кОм 0,5 Вт, 1N4148 встречно-параллельно светодиоду, подтяжка выхода 22 кОм к 3,3 В (решение R5 от 2026-11-09: больше запас по CTR). Записать расчёт: ток светодиода при 17 В около 4,1 мА, при 36 В около 8,9 мА и 0,31 Вт на резисторе, при 12 В на стенде около 2,8 мА; CTR PC817 не меньше 50 % даёт ток выхода с запасом над 0,33 мА подтяжки. Если выбран готовый модуль, приложить его схему и тот же расчёт.
- [ ] **Step 5: `docs/wiring.md`, модуль реле.** D1 → вход IN модуля реле в режиме высокого активного уровня, резистор 10 кОм от D1 к земле. Катушка от 5 В USB. Показать, что при отпущенном D1 (в том числе с внутренней подтяжкой ESP около 45 кОм) реле выключено, а 3,3 В на IN надёжно включают модуль; проверка модуля из набора владельца.
- [ ] **Step 6: Списки заказа.** В `docs/bringup-log.md` две таблицы лотов с ценами. Заказ для стенда: блок питания 12 В от 1 А, конденсатор 100 мкФ от 25 В, модуль реле на 1 канал от 3,3 В с контактами COM/NO, детали входа FLASH. Заказ для ворот: XIAO ESP32-C6, ещё по одному модулю реле и комплекту входа FLASH. Порядок владельца от 2026-11-09: заказ для стенда только после проверки в Wokwi (Task 7), заказ для ворот только после проверки на стенде (Task 11). Каждый заказ оформляет владелец.
- [ ] **Step 7: `docs/site-check.md`.** Инструкция для человека у ворот по шагу 0 спецификации, дословно в порядке пунктов 1–6, с фото кнопок платы и последовательностью нажатий для параметров второго уровня: удерживать Set около 3 с, отпустить, когда мигает L1; стрелками перейти на L2 (пошаговый режим) или L4 (FLASH); удерживать Set, через 3 с загорается текущее значение; стрелками выбрать значение (L1 для обоих); отпустить Set. Между нажатиями не больше 10 с. Перед отключением лампы от FLASH выключить питание привода.
- [ ] **Step 8: Проверка и коммит.** Codex (`second-opinion`) проверяет расчёты в `docs/wiring.md`. Коммит: `docs: add wiring, toolchain and site check`.

### Task 2: Распознавание сигнала FLASH

**Files:**
- Create: `shared/include/flash_timing.h`
- Create: `firmware/components/gate_core/include/gate_config.h`, `firmware/components/gate_core/include/flash_decoder.h`, `firmware/components/gate_core/flash_decoder.c`, `firmware/components/gate_core/CMakeLists.txt`
- Create: `firmware/test_host/CMakeLists.txt`, `firmware/test_host/test_flash_decoder.c`

**Interfaces:**
- Produces:
```c
// shared/include/flash_timing.h — bench values until the site measurement (spec step 0)
#define FLASH_SLOW_PERIOD_MS 1000u      /* opening */
#define FLASH_FAST_PERIOD_MS 400u       /* closing */
#define FLASH_BLINK_DUTY_PCT 50u
#define FLASH_PERIOD_TOLERANCE_PCT 25u
#define FLASH_GLITCH_MS 15u             /* low gaps up to this length are ignored */

typedef enum { GATE_STATE_UNKNOWN, GATE_STATE_CLOSED, GATE_STATE_NOT_CLOSED,
               GATE_STATE_OPENING, GATE_STATE_CLOSING } gate_state_t;
typedef enum { GATE_MOTION_NONE, GATE_MOTION_OPENING, GATE_MOTION_CLOSING } gate_motion_t;

typedef struct flash_decoder flash_decoder_t;   /* struct body in the header, no heap */
void flash_decoder_init(flash_decoder_t *d, uint32_t now_ms);
void flash_decoder_on_level(flash_decoder_t *d, bool lit, uint32_t now_ms);   /* every raw edge */
void flash_decoder_tick(flash_decoder_t *d, uint32_t now_ms);                 /* every 10 ms */
gate_state_t flash_decoder_state(const flash_decoder_t *d);
gate_motion_t flash_decoder_last_motion(const flash_decoder_t *d);  /* last motion before the current stationary state */
```
- `gate_config.h` выводит из `flash_timing.h`: `GATE_STEADY_AFTER_MS` = 1,5 × самый длинный полупериод с допуском (на стенде 938 мс).

- [ ] **Step 1: Тесты.** В `test_flash_decoder.c`, все времена через переменную `t0`, которую тест прогоняет дважды: с `0` и с `UINT32_MAX - 3000`.
  - `test_starts_unknown`: сразу после init `GATE_STATE_UNKNOWN`.
  - `test_steady_low_becomes_closed`: низкий уровень, через `GATE_STEADY_AFTER_MS + 10` — `CLOSED`, раньше — `UNKNOWN`.
  - `test_steady_high_becomes_not_closed`: то же для высокого, `NOT_CLOSED`.
  - `test_slow_blink_is_opening` и `test_fast_blink_is_closing`: мигание с номинальным периодом; состояние появляется не позже 2000 мс от первого фронта.
  - `test_period_at_tolerance_edges`: периоды ×0,75 и ×1,25 распознаются, ×1,6 и ×0,5 дают `UNKNOWN`.
  - `test_single_off_phase_is_not_closed`: во время медленного мигания состояние ни разу не становится `CLOSED`.
  - `test_chopped_high_reads_steady`: высокий уровень, рубленый 100 Гц с заполнением 30 % (провалы 7 мс), и 50 Гц с 50 % (провалы 10 мс) — `NOT_CLOSED`, без промежуточного `CLOSED`.
  - `test_single_glitch_ignored`: один провал 5 мс в высоком уровне не меняет `NOT_CLOSED`.
  - `test_last_motion_after_stop`: мигание быстрое, затем ровный высокий — `NOT_CLOSED`, `last_motion == GATE_MOTION_CLOSING`.
  - `test_change_reflected_within_2s`: из `CLOSED` начинается медленное мигание с любой фазы (сдвиг 0, 250, 500, 750 мс) — `OPENING` не позже 2000 мс.
- [ ] **Step 2:** `cmake -S firmware/test_host -B build/test_host && cmake --build build/test_host && ctest --test-dir build/test_host --output-on-failure` — FAIL, нет `flash_decoder`.
- [ ] **Step 3: Реализация** `flash_decoder.c`: интервалы между фронтами после фильтра провалов не длиннее `FLASH_GLITCH_MS`; период мигания по двум последним однонаправленным фронтам; сравнение времени только через `(uint32_t)(now - then)`. Сборка тестов с `-Wall -Wextra -Wpedantic -Werror -fsanitize=address,undefined`, как в `../toggle-gate/firmware/test_host/CMakeLists.txt`.
- [ ] **Step 4:** тот же `ctest` — PASS.
- [ ] **Step 5: Коммит** `feat: decode the Nice FLASH open-gate indicator`.

### Task 3: Ведение команд

**Files:**
- Create: `firmware/components/gate_core/include/gate_controller.h`, `firmware/components/gate_core/gate_controller.c`
- Modify: `firmware/components/gate_core/include/gate_config.h`
- Test: `firmware/test_host/test_gate_controller.c`

**Interfaces:**
- Consumes: `gate_state_t`, `gate_motion_t` из Task 2.
- Produces:
```c
typedef enum { GATE_CMD_OPEN, GATE_CMD_CLOSE } gate_cmd_t;
typedef enum { GATE_ERR_NONE, GATE_ERR_UNKNOWN_STATE, GATE_ERR_NO_CONFIRM,
               GATE_ERR_WRONG_DIRECTION, GATE_ERR_OBSTACLE, GATE_ERR_UNEXPECTED_STOP,
               GATE_ERR_TRAVEL_TIMEOUT } gate_error_t;
typedef struct gate_controller gate_controller_t;
void gate_controller_init(gate_controller_t *c, uint32_t now_ms);
void gate_controller_command(gate_controller_t *c, gate_cmd_t cmd, uint32_t now_ms);   /* replaces an active command */
bool gate_controller_step(gate_controller_t *c, gate_state_t state, gate_motion_t last_motion,
                          uint32_t now_ms);   /* true = start one relay pulse now */
bool gate_controller_busy(const gate_controller_t *c);
gate_error_t gate_controller_last_error(const gate_controller_t *c);   /* cleared when a new command starts */
```
- Значения в `gate_config.h`: `GATE_PULSE_MS 500`, `GATE_PULSE_GAP_MS 1000`, `GATE_MAX_PULSES 3`, `GATE_UNKNOWN_WAIT_MS` = 2 × `FLASH_SLOW_PERIOD_MS`, `GATE_CONFIRM_TIMEOUT_MS 3000`, `GATE_MAX_TRAVEL_MS 60000`.

Правила, которые тесты закрепляют (спецификация, раздел «Команды»):

| Команда | Состояние | Импульсы и ожидание |
|---|---|---|
| OPEN | CLOSED | импульс → OPENING → NOT_CLOSED = готово |
| OPEN | CLOSING | импульс → NOT_CLOSED (стоп) → импульс → OPENING → NOT_CLOSED |
| OPEN | NOT_CLOSED | без импульсов, готово |
| OPEN | OPENING | без импульсов, ждать NOT_CLOSED (фаза хода: препятствие, остановка и таймаут дают ошибку) |
| CLOSE | NOT_CLOSED, last_motion ≠ CLOSING | импульс → CLOSING → CLOSED |
| CLOSE | NOT_CLOSED, last_motion = CLOSING | импульс → OPENING (ожидаемо) → импульс → NOT_CLOSED → импульс → CLOSING → CLOSED |
| CLOSE | OPENING | импульс → NOT_CLOSED → импульс → CLOSING → CLOSED |
| CLOSE | CLOSED | без импульсов, готово |
| CLOSE | CLOSING | без импульсов, ждать CLOSED (фаза хода: препятствие даёт `GATE_ERR_OBSTACLE`; исправлено по итоговому ревью 2026-11-09) |
| любая | UNKNOWN | ждать распознавания не дольше `GATE_UNKNOWN_WAIT_MS`, иначе `GATE_ERR_UNKNOWN_STATE` |

- OPEN: если после импульса пошло CLOSING, один импульс на остановку (бюджет всегда оставлен), затем `GATE_ERR_WRONG_DIRECTION`.
- CLOSE: OPENING, которое не ожидалось по таблице, в любой момент, в том числе до распознавания CLOSING, — `GATE_ERR_OBSTACLE` и больше ни одного импульса.
- Ожидаемое не наступило за `GATE_CONFIRM_TIMEOUT_MS` — `GATE_ERR_NO_CONFIRM`. Остановка не в целевом положении без нашего импульса — `GATE_ERR_UNEXPECTED_STOP`. Движение дольше `GATE_MAX_TRAVEL_MS` — `GATE_ERR_TRAVEL_TIMEOUT`. Во всех случаях без новых импульсов.

Дополнено по независимой проверке 2026-11-09 (спецификация, «Поведение устройства»):
- Импульс «стоп» даётся, только когда движение распознано без перерыва дольше `GATE_STEADY_AFTER_MS` и свежее: `flash_decoder_motion_fresh()` (последний фронт не старше `GATE_FRESH_EDGE_MS` своего типа мигания, `gate_config.h`; на стенде 680 и 305 мс). `gate_controller_step(c, state, last_motion, motion_fresh, now)`. Импульсу из CLOSED или NOT_CLOSED фронт не нужен.
- Импульс подаётся через функцию, переданную в `gate_controller_init`. Если реле отказало, импульс остаётся в ожидании и повторяется на следующем шаге без расхода бюджета. `GATE_ERR_WRONG_DIRECTION` ставится после принятого импульса «стоп» или без импульса, когда ворота уже не закрываются.
- Запланированный импульс ждёт не дольше `GATE_CONFIRM_TIMEOUT_MS` от момента плана: отказы реле, неподходящее состояние, неподтверждённое движение. Потом `GATE_ERR_NO_CONFIRM`, без импульса. Исключение: «стоп» при неверном направлении не ограничен этим сроком и выходом по `UNKNOWN`: он остаётся в ожидании, пока ворота закрываются против OPEN, и даётся только при подтверждённом CLOSING со свежим фронтом. Команда кончается `GATE_ERR_WRONG_DIRECTION` после принятого «стопа» или без импульса, когда видно известное состояние, отличное от CLOSING; иначе `GATE_ERR_TRAVEL_TIMEOUT` через `GATE_MAX_TRAVEL_MS` от плана.
- Контроллер разносит начала импульсов на `GATE_PULSE_MS + GATE_PULSE_GAP_MS + GATE_PULSE_SPACING_MARGIN_MS` (1520 мс). `relay_out` сам отказывает, если от фактического начала предыдущего импульса прошло меньше 1500 мс (`pulse_spacing`).
- FLASH: период засчитывается как мигание, только если в полосу одного типа попадают период и обе его половины. Полосы расширены на `FLASH_GLITCH_MS`.

- [ ] **Step 1: Тесты** в `test_gate_controller.c`. Тест подаёт последовательность состояний и проверяет моменты `step() == true`. Время, как в Task 2, прогоняется с `t0 = 0` и `t0 = UINT32_MAX - 3000`.
  - По тесту на каждую строку таблицы: `test_open_from_closed`, `test_open_from_closing`, `test_open_when_not_closed_is_noop`, `test_close_from_not_closed`, `test_close_after_stopped_closing`, `test_close_from_opening`, `test_close_when_closed_is_noop`.
  - `test_unknown_waits_then_acts` и `test_unknown_times_out`: без импульса в `UNKNOWN`; ошибка через `GATE_UNKNOWN_WAIT_MS`.
  - `test_open_wrong_direction_stops_once`: после импульса CLOSING — ровно один импульс, затем `GATE_ERR_WRONG_DIRECTION`, всего импульсов не больше 3.
  - `test_close_obstacle_cancels`: после CLOSING пришло OPENING — `GATE_ERR_OBSTACLE`, ни одного импульса после.
  - `test_close_obstacle_before_closing_recognized`: сразу после импульса OPENING, без CLOSING — та же ошибка, ни одного импульса.
  - `test_short_reversal_then_stop`: CLOSING → OPENING на 1 с → NOT_CLOSED — `GATE_ERR_OBSTACLE`, импульсов нет.
  - `test_no_confirm`: после импульса состояние не меняется — `GATE_ERR_NO_CONFIRM` через `GATE_CONFIRM_TIMEOUT_MS`.
  - `test_wall_button_during_command`: OPEN из CLOSED, OPENING, затем NOT_CLOSED раньше конца хода и CLOSING без нашего импульса — команда завершается ошибкой без импульсов.
  - `test_new_command_replaces_active`: OPEN, через 200 мс после импульса CLOSE — следующий импульс не раньше `GATE_PULSE_GAP_MS` после окончания предыдущего.
  - `test_pulse_gap_and_budget`: в любом сценарии между началами импульсов не меньше `GATE_PULSE_MS + GATE_PULSE_GAP_MS`, импульсов не больше 3.
  - `test_no_pulse_without_command`: 10 минут случайных состояний без команды — ни одного импульса.
- [ ] **Step 2:** `ctest` — FAIL.
- [ ] **Step 3: Реализация** `gate_controller.c`: явный конечный автомат по таблице, без динамической памяти.
- [ ] **Step 4:** `ctest` — PASS.
- [ ] **Step 5: Коммит** `feat: drive open and close commands through the step-by-step input`.

### Task 4: Сигнал светодиода

**Files:**
- Create: `firmware/components/gate_core/include/status_policy.h`, `firmware/components/gate_core/status_policy.c`
- Test: `firmware/test_host/test_status_policy.c`

**Interfaces:**
- Produces:
```c
typedef enum { LED_RESETTING, LED_COMMAND_ERROR, LED_NO_WIFI, LED_AWAITING_COMMISSIONING,
               LED_STARTING, LED_OK } led_pattern_t;
typedef struct { bool resetting; bool command_error; bool commissioned; bool wifi_connected;
                 bool started; } status_inputs_t;
led_pattern_t status_policy_select(const status_inputs_t *in);
```

- [ ] **Step 1: Тесты:** `test_priority_order` проверяет порядок спецификации: сброс > ошибка команды > добавлено без Wi-Fi > ждёт добавления > запуск > всё работает; `test_error_wins_over_no_wifi`.
- [ ] **Step 2:** `ctest` — FAIL. **Step 3:** реализация. **Step 4:** `ctest` — PASS.
- [ ] **Step 5: Коммит** `feat: select the status LED pattern`.

### Task 5: Модель блока Nice

**Files:**
- Create: `emulator/components/nice_core/include/nice_sim.h`, `emulator/components/nice_core/nice_sim.c`, `emulator/components/nice_core/CMakeLists.txt`
- Test: `firmware/test_host/test_nice_sim.c`, `firmware/test_host/test_bench_round_trip.c`

**Interfaces:**
- Consumes: `flash_timing.h`.
- Produces:
```c
typedef struct { uint32_t travel_ms; uint16_t chop_hz; uint8_t chop_duty_pct; } nice_sim_config_t;  /* chop_hz 0 = steady */
typedef struct nice_sim nice_sim_t;
void nice_sim_init(nice_sim_t *s, const nice_sim_config_t *cfg, uint32_t now_ms);   /* starts closed */
void nice_sim_set_pp(nice_sim_t *s, bool closed, uint32_t now_ms);   /* contact level, relay or wall button */
void nice_sim_obstacle(nice_sim_t *s, uint32_t now_ms);
void nice_sim_tick(nice_sim_t *s, uint32_t now_ms);
bool nice_sim_flash(const nice_sim_t *s, uint32_t now_ms);
int32_t nice_sim_position_permille(const nice_sim_t *s);   /* 0 closed, 1000 open */
uint32_t nice_sim_last_pp_closure_ms(const nice_sim_t *s);  /* measured length of the last contact closure */
```
- По умолчанию `travel_ms 15000`.

- [ ] **Step 1: Тесты** `test_nice_sim.c`: `test_step_sequence_open_stop_close_stop`; `test_flash_patterns` (закрыто — низкий, открыто или стоп — высокий, открытие — `FLASH_SLOW_PERIOD_MS`, закрытие — `FLASH_FAST_PERIOD_MS`); `test_hold_over_3s_is_always_open` (замыкание 3100 мс при закрытии даёт открытие); `test_hold_1500ms_is_normal_step`; `test_obstacle_reverses_1s_then_stops` (во время закрытия: открытие 1000 мс, затем стоп, FLASH высокий); `test_chopped_flash` (`chop_hz 100`, `chop_duty_pct 30`: высокие фазы рублены); `test_closure_length_measured`.
- [ ] **Step 2: Сквозной тест** `test_bench_round_trip.c`: `nice_sim` + `flash_decoder` + `gate_controller` в одном цикле по 10 мс. Сценарии: OPEN и CLOSE из каждого положения, препятствие, кнопка на стене, рубленый FLASH. Проверка: конечное положение по `nice_sim_position_permille`, ни одного «всегда открыто».
- [ ] **Step 3:** `ctest` — FAIL. **Step 4:** реализация `nice_sim.c`. **Step 5:** `ctest` — PASS.
- [ ] **Step 6: Коммит** `feat: model the Nice SNA2 control unit`.

### Task 6: Прошивка устройства без Matter

**Files:**
- Create: `firmware/CMakeLists.txt`, `firmware/partitions.csv`, `firmware/sdkconfig.defaults`, `firmware/sdkconfig.defaults.esp32s3`, `firmware/sdkconfig.defaults.esp32c6`, `firmware/sdkconfig.debug`, `firmware/sdkconfig.sim`
- Create: `firmware/main/CMakeLists.txt`, `firmware/main/Kconfig.projbuild`, `firmware/main/app_main.cpp`, `firmware/main/board_config.h`, `firmware/main/relay_out.h/.cpp`, `firmware/main/flash_in.h/.cpp`, `firmware/main/gate_task.h/.cpp`, `firmware/main/sim_console.h/.cpp`, `firmware/main/status_led.h/.cpp`, `firmware/main/boot_button.h/.cpp`

**Interfaces:**
- Consumes: Task 2–4.
- Produces:
```cpp
esp_err_t relay_out_init();              // pin low, then task watchdog subscription
bool relay_out_pulse(uint32_t ms);       // false if a pulse is active
esp_err_t flash_in_init();               // GPIO ISR, edges with esp_timer time into a queue
using gate_state_listener = void (*)(gate_state_t state, bool busy, gate_error_t error);
esp_err_t gate_task_start(gate_state_listener on_change);
void gate_task_command(gate_cmd_t cmd);  // thread-safe, from Matter or console
```
- Kconfig: `GATE_SIM` (без Matter, консоль `open`, `close`, `status`), `GATE_DEMO` (ворота внутри прошивки на `nice_sim`, без стенда), `GATE_ENDPOINT_KIND` = `CLOSURE` | `WINDOW_COVERING` | `DOOR_LOCK`.
- Сторожевые таймеры: `CONFIG_ESP_TASK_WDT_PANIC=y`, таймаут 1 с, задача реле подписана; `CONFIG_ESP_INT_WDT=y`, сторожевой таймер RTC настроен и обслуживается явно. Импульс через RMT целиком помещается в память канала RMT, без подкачки из прерывания и без DMA, иначе зависшие прерывания могут растянуть импульс. Путь паники ограничен: без записи core dump во flash, журнал паники короткий, так что сброс наступает не позже 1,5 с от начала импульса. Вывод реле настраивается только в `relay_out_init`. Разметка: на C6 копия `../toggle-gate/firmware/partitions.csv`, на S3 своя для 8 МБ.

- [ ] **Step 1:** `idf.py set-target esp32s3 build` и `idf.py set-target esp32c6 build` с `SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.sim"` — обе сборки проходят без предупреждений.
- [ ] **Step 2:** Прошить S3 со `sdkconfig.sim`. Логическим анализатором или осциллографом на D1: при подаче питания, кнопке RESET и прошивке по USB нет ни одного высокого уровня длиннее 1 мс. Команда `open` в консоли даёт высокий уровень 500 ± 10 мс. Результат в `docs/bringup-log.md`. Если анализатора и осциллографа нет, эта проверка переносится в Task 9 Step 4: там каждое замыкание печатает имитатор.
- [ ] **Step 3:** Отладочная команда консоли `hang` (только в `GATE_SIM`) зависает с включённым реле: перезагрузка не позже 1,5 с от начала импульса, в журнале причина task watchdog.
- [ ] **Step 4: Коммит** `feat: add device firmware without Matter for S3 and C6`.

### Task 7: Wokwi

**Files:**
- Create: `virtual/wokwi/diagram.json`, `virtual/wokwi/wokwi.toml`, `virtual/wokwi/nice-sna2.chip.c`, `virtual/wokwi/nice-sna2.chip.json`, `virtual/wokwi/scenarios/*.yaml`, `virtual/wokwi/README.md`

**Interfaces:**
- Consumes: `nice_sim` (Task 5) внутри custom chip, сборка `GATE_SIM` (Task 6) для XIAO ESP32-S3.

- [ ] **Step 1: Схема.** XIAO ESP32-S3, D1 → вход PP чипа `nice-sna2` (в симуляции без реле), выход FLASH чипа → D3, кнопки «стена» и «препятствие» на чип, A4988 и шаговик на выходах STEP/DIR чипа. Чип собирается из `nice_sim.c` по [Wokwi Chips API](https://docs.wokwi.com/chips-api/getting-started).
- [ ] **Step 2: Сценарии** для `wokwi-cli`: команда в консоли устройства → ожидаемая строка `status` и положение. По сценарию на OPEN и CLOSE из каждого положения, препятствие, кнопку на стене, рубленый FLASH, перезагрузку устройства во время движения.
- [ ] **Step 3: Запуск.** `wokwi-cli --scenario ...` для каждого сценария — все проходят. Токен Wokwi владельца лежит в `~/.config/wokwi/token` (права 600, вне репозитория). Запуск: `WOKWI_CLI_TOKEN="$(cat ~/.config/wokwi/token)" ~/.wokwi/bin/wokwi-cli ...` (установлен 2026-11-09, версия 0.29.1, без изменения `~/.zshrc`). Токен никогда не записывается в файлы репозитория, журналы и сообщения коммитов.
- [ ] **Step 4: Коммит** `test: add Wokwi bench with the Nice model chip`.

Wokwi не проверяет напряжения, модуль реле, оптопару, Matter и Home.

### Task 8: Проверка Apple Home на iPhone (шаг 2 спецификации)

**Files:**
- Create: `firmware/main/matter_app.h/.cpp`, `firmware/main/demo_gate.h/.cpp`
- Modify: `firmware/main/app_main.cpp`, `docs/superpowers/specs/2026-11-08-gate-controller-design.md` (раздел «Устройство в Matter»), `docs/bringup-log.md`

**Interfaces:**
- Consumes: `gate_task_command`, `gate_state_listener`.
- Produces:
```cpp
esp_err_t matter_app_start(void (*on_command)(gate_cmd_t));
void matter_app_publish(gate_state_t state, bool busy, gate_error_t error);
```

- [ ] **Step 1:** Узел Matter с одним endpoint выбранного `GATE_ENDPOINT_KIND`, VID `0xFFF1`, PID `0x8000`, test DAC. Соответствие: `CLOSED` → закрыто, `NOT_CLOSED` → открыто, `OPENING`/`CLOSING` → движение, если тип это умеет, ошибка → средство типа (для Closure — список ошибок, для Window Covering — `SafetyStatus`, для Door Lock — событие тревоги). В сборке `GATE_DEMO` ворота изображает `demo_gate` на `nice_sim`.
- [ ] **Step 2:** Для каждого кандидата по порядку (Closure, Window Covering, Door Lock): сборка `GATE_DEMO` на S3, добавление в Home на iPhone владельца, затем проверить и записать: как выглядит плитка, работают ли открыть и закрыть, меняется ли статус при «кнопке на стене» в `demo_gate` (короткое нажатие BOOT в демо-сборке), как видна ошибка, сколько плиток. Ручной шаг владельца, исполнитель готовит сборки и чек-лист.
- [ ] **Step 3:** Выбрать первый кандидат, у которого работают команды, статус и видна ошибка. Записать выбор и наблюдения в спецификацию и `docs/bringup-log.md`. Если ни один не подходит, работа останавливается до решения с владельцем.
- [ ] **Step 4: Коммит** `feat: expose the gate in Matter` и `docs: record the Matter device type chosen on iOS 27`.

### Task 9: Имитатор на ESP32-WROOM-32 и сборка стенда

**Files:**
- Create: `emulator/CMakeLists.txt`, `emulator/sdkconfig.defaults`, `emulator/main/CMakeLists.txt`, `emulator/main/app_main.c`, `emulator/main/stepper.c`, `emulator/main/pp_input.c`, `emulator/main/flash_out.c`, `emulator/main/emu_console.c`, `emulator/main/emu_board.h`

**Interfaces:**
- Consumes: `nice_sim` из Task 5.
- Консоль имитатора: `chop <hz> <duty>` (0 — ровно), `travel <ms>`, `status`; каждое замыкание PP печатается строкой `pp_closure_ms=<n>`.

- [ ] **Step 1:** `idf.py set-target esp32 build` — проходит.
- [ ] **Step 2: Ток A4988 до подключения мотора.** Прочитать маркировку токоизмерительных резисторов драйвера, посчитать `VREF = 0,7 А × 8 × Rs` (для R100 это 0,56 В), выставить, замерить мультиметром, записать в `docs/bringup-log.md`. Конденсатор 100 мкФ у входа питания драйвера. Мотор подключать и отключать только без питания.
- [ ] **Step 3:** Собрать стенд по `docs/wiring.md`. Проверить: 12 В на входе FLASH устройства только при высоком выходе имитатора; на выходе оптопары 3,3 В при низком и около 0 В при высоком уровне.
- [ ] **Step 4: Реле и защита от лишних замыканий.** На XIAO в `GATE_SIM` команда `open`: имитатор печатает `pp_closure_ms` от 450 до 550. Команда `hang` во время импульса: `pp_closure_ms` не больше 1500, имитатор не уходит в «всегда открыто». При подаче питания, RESET и прошивке XIAO по USB имитатор не печатает ни одного `pp_closure_ms`. Пять повторов каждого, результаты в `docs/bringup-log.md`.
- [ ] **Step 5: Коммит** `feat: add the Nice emulator firmware for the bench`.

### Task 10: Рабочая прошивка

**Files:**
- Modify: `firmware/main/app_main.cpp`, `firmware/main/matter_app.cpp`, `firmware/main/status_led.cpp`, `firmware/main/boot_button.cpp`

- [ ] **Step 1:** Рабочая сборка без `GATE_SIM` и `GATE_DEMO`: Matter + `gate_task` + светодиод по `status_policy` + BOOT (длинное нажатие — сброс к заводским настройкам Matter, короткое — состояние на 3 с) + журнал по USB.
- [ ] **Step 2:** После потери и возвращения Wi-Fi устройство само возвращается в Home и публикует текущее состояние. Команда, начатая до потери Wi-Fi, доводится до конца или до ошибки без лишних импульсов.
- [ ] **Step 3:** Обе сборки (S3 и C6) проходят. Записать размер образа C6 и свободное место в разделе.
- [ ] **Step 4: Коммит** `feat: complete the gate firmware`.

### Task 11: Проверка на стенде по критериям готовности

**Files:**
- Modify: `docs/bringup-log.md`, `README.md`

- [ ] **Step 1:** На XIAO ESP32-S3 со стендом пройти каждый критерий готовности этапа 1 из спецификации. По каждому записать в `docs/bringup-log.md`, как проверено и результат:
  - команды из каждого состояния, включая «неизвестно» и остановку на полпути;
  - кнопка «стена» на разных фазах мигания;
  - препятствие сразу после импульса, во время закрытия, короткий откат с остановкой;
  - рубленый FLASH: `chop 100 30`, `chop 50 50`, `chop 0`;
  - выключение питания, RESET во время импульса, `hang`, потеря Wi-Fi;
  - реле и защита от лишних замыканий из Task 9.
- [ ] **Step 2:** `README.md`: сборка для S3 и C6, прошивка, добавление в Home, где лежат тайминги.
- [ ] **Step 3: Коммит** `docs: record stage 1 bench results on ESP32-S3`.

### Task 12: Повтор на XIAO ESP32-C6

**Files:**
- Modify: `docs/bringup-log.md`

- [ ] **Step 1:** Когда придёт XIAO ESP32-C6: проверка D1 из Task 6 Step 2, реле из Task 9 Step 4, затем все пункты Task 11 Step 1 на C6.
- [ ] **Step 2:** Записать результаты. Все пункты пройдены — условие отправки устройства выполнено; иначе работа останавливается до решения с владельцем.
- [ ] **Step 3: Коммит** `docs: record stage 1 bench results on ESP32-C6`.

Шаг 0 спецификации (проверка на месте) идёт параллельно по `docs/site-check.md` из Task 1. Его результаты (полярность, скорость мигания, пошаговый режим, занятость FLASH) вносятся в спецификацию, а скорость мигания — в `shared/include/flash_timing.h`, после чего Task 2, Task 5 и Task 11 перепроверяются с новыми значениями.
