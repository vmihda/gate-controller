# Ворота Alutech Levigato LG-800 через Matter: план реализации

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Устройство на XIAO ESP32-C6 открывает и закрывает секционные ворота с приводом LG-800 из Apple Home одним импульсом на SBS, знает положение ворот по двум герконам, показывает состояние, журнал и настройки на своей странице, собирается в напечатанный корпус и проходит приёмку у ворот. Прошивка обновляется только по USB (решение владельца 2026-12-04).

**Architecture:** Вся логика в чистом C11 без ESP-IDF и проверяется тестами на компьютере: `gate_core` (фильтр герконов, модель ворот, ведение команд, настройки, статус, отображение для Home, журнал, ответы страницы) и `lg_core` (модель привода LG-800, общая для тестов, имитатора и демо). Прошивка в `firmware/main` и имитатор в `emulator/main` остаются тонкими слоями над ними. Корпус: параметрическая модель CadQuery с тестами на pytest.

**Tech Stack:** C11, C++17, ESP-IDF v6.0.2 (`7101770d`), esp-matter `release/v1.6.1` (`1a1b29e`), CMake и CTest с `minitest.h`, ASan и UBSan; HTML и JavaScript без библиотек; Python, CadQuery 2.8.0, pytest 9.2.0.

**Spec:** [docs/superpowers/specs/2026-12-02-alutech-gate-design.md](../specs/2026-12-02-alutech-gate-design.md), коммит `197cf19`. Спецификация главная: где план расходится с ней, прав спецификация, а расхождение записывается в «Вопросы к спецификации».

## Global Constraints

- Цель только LG-800. Команда: сухой контакт реле, COM на GND привода, NO на SBS, кнопка на стене параллельно. Цепи 230 В и SL/LL не используются, питание от USB-адаптера.
- Плата у ворот и на стенде XIAO ESP32-C6. XIAO ESP32-S3 запасная: `board_config` её сохраняет, сборка для S3 собирается, приёмка только на C6.
- Выводы: реле D1 (C6 GPIO1, S3 GPIO2); геркон «закрыто» D3 (C6 GPIO21, S3 GPIO4); геркон «открыто» D4 (C6 GPIO22, S3 GPIO5); низкий уровень = магнит рядом; внутренние подтяжки на D3 и D4 выключены.
- Matter по Wi-Fi, Thread выключен, OTA Requestor выключен, test VID `0xFFF1`, PID `0x8000`, test DAC. Антенна встроенная (`CONFIG_GATE_EXTERNAL_ANTENNA` выключен); внешняя на U.FL ставится и включается, только если замер на месте показал сигнал хуже −70 дБм.
- Обновления прошивки по сети нет: ни OTA Requestor, ни загрузки через страницу, ни `ota_guard`, ни загрузчика с откатом, ни метки сборки в образе. Прошивка обновляется только по USB по разделу «Обновление прошивки» спецификации: собирает и прошивает владелец, без `erase-flash` (сохраняются добавление в Home и настройки). Перед каждой сборкой для ворот поднимается `PROJECT_VER` (`firmware/CMakeLists.txt:3`): страница показывает версию. Таблица разделов `firmware/partitions.csv` не меняется; прошивка по USB пишется в `ota_0`.
- Плата устройства: двусторонняя монтажная плата 5×7 см, все детали с выводами, пайка обычным паяльником: XIAO, R1 10 кОм, R2 22 кОм, C1 1 мкФ 63 В плёночный (CBB, шаг выводов 5 мм) на каждый вход, 10 кОм от D1 на землю, три пары винтовых клемм KF301 шагом 5,0 мм («ЗАКРЫТО», «ОТКРЫТО», «РЕЛЕ»); выводы с шагом 5 мм в отверстия через одно (5,08 мм).
- На одну команду из Home не больше одного импульса (`GATE_MAX_PULSES` = 1). Импульс только в установившемся `CLOSED` или `OPEN` или в `PARTIAL`. Ни одного импульса без команды: при включении, перезагрузке, обновлении, потере Wi-Fi, сбое, неисправности датчиков.
- Защита реле без изменений: импульс 500 мс через RMT, начала импульсов не ближе 1500 мс, контакт не дольше 1,5 с ни при каком сбое, сторожевые таймеры задачи 1 с, прерываний 300 мс, RTC 1,2 с.
- Home показывает «закрыто» только в `CLOSED`. Изменение не из Home видно в Home не позже 2 с после срабатывания геркона.
- Тайминги: `REED_STABLE_MS` 300, `DOOR_FAULT_MS` 1000, `DOOR_END_SETTLE_MS` 3000, `DOOR_DEPART_MARGIN_MS` 3000 (константы в `shared/include/door_timing.h`); T_откр и T_закр 5…90 с, по умолчанию 30 с; D 0…10 с, по умолчанию 10 с; демо-сборка 15, 15 и 2 с. Окна только в `gate_settings`: W = 2 × D + 1,2 × (T_откр + T_закр) + 5 с; подтверждение = 500 мс + D + `DOOR_DEPART_MARGIN_MS`; время установки на обоих герконах = `DOOR_END_SETTLE_MS` + D + `DOOR_REVERSE_MARGIN_MS` (2000, `door_timing.h`), заново после импульса без ухода с геркона; наибольшее ожидание = подтверждение + W + время установки (125,5 с, демо 57,5 с); наибольшая длина команды = наибольшее ожидание + 2 × подтверждение + W + время установки (264,5 с, демо 120,5 с).
- `gate_core` и `lg_core`: C11, без кучи, без ESP-IDF; время `uint32_t` мс с переполнением, сравнение только вычитанием.
- Страница: пароль Basic на всех путях (`401`, после неверного пароля задержка 500 мс), POST без заголовка `X-Gate-Request` даёт `403`; пустой пароль выключает страницу; только домашняя сеть и HTTP; на странице нет команд воротам; ответы собираются в буфер не больше 1024 байт; журнал 100 записей, в ответе до 20.
- Образ не больше 1785 КиБ (1827840 байт, 90 % `ota_0` 0x1F0000); наименьший свободный объём кучи не меньше 20 КиБ.
- Сборки прошивки не собираются от Task 2 до Task 11, сборка имитатора от Task 2 до Task 19: удалённые модули заменяются по одному. Тесты на компьютере проходят после каждой задачи; тесты переписываемых модулей возвращаются в CTest в задаче, которая их переписывает.
- Комментарии в коде, имена тестов и проверки на английском. Документы на русском.
- Ветка `feat/alutech-gate` уже создана и выбрана. Conventional Commits, без строк об авторстве Claude или Anthropic и без «Generated with». Задача кончается коммитом в эту ветку.
- После каждой задачи результат показывается владельцу, вопросы о следующей задаются до её начала. Новые решения сначала вносятся в спецификацию и этот план.
- Файлы `firmware/units/*.defaults`, `build-*/sdkconfig` и `sdkconfig.local` не печатаются и не читаются агентами: в них код подключения и пароль страницы. Пароль в командах берётся из переменной окружения, которую задаёт владелец.

## Обязательные навыки

Требование владельца (спецификация, «Обязательные навыки при разработке»): весь код пишется и проверяется с навыками для этого кода. Каждая задача в начале загружает свои навыки через Skill tool заново, а не применяет их по памяти; строка «Навыки» у задачи перечисляет их по этой таблице. В отчёте о задаче указывается, какие навыки применены и что они изменили.

| Работа | Навыки |
|---|---|
| Любая новая логика, на C и на Python | `superpowers:test-driven-development` |
| Прошивка ESP32: ESP-IDF, Matter, FreeRTOS, GPIO, RMT, сторожевые таймеры, NVS, HTTP-сервер, прошивка по USB, размер образа и память | `esp32-firmware-engineer` и его справочники по теме |
| Код на C и C++: `gate_core`, `lg_core`, `firmware/main`, `emulator/main`, тесты на компьютере | `cpp-coding-standards`, `modern-cpp` |
| Замкнутый контур, случайные сценарии с инвариантами, стенд и его сценарии | `robotics-testing` |
| Страница устройства: HTML, JavaScript, вид на телефоне установщика | `modern-javascript-patterns`, `responsive-design`, `ui-ux-pro-max`, `frontend-design` |
| Пароль, заголовок запроса, разбор запросов, страница целиком | `security-best-practices` |
| HTTP-запросы страницы и их ответы как контракт (`/api/*`), описание в документах | `documenting-contracts`, `technical-writing` |
| Модель корпуса на build123d и её тесты на pytest | `cad` (модель, просмотрщик, проверка на печать `cad model dfm --process printing --technology fdm --build-volume 180x180x180`), `enclosure-designer` (список проверок: замеры, зазоры, вводы, вентиляция, защита от влаги), `python-testing-patterns`, `python-anti-patterns` |
| Скрипты на Python (`gzip_file.py`, проверка образа) | `python-anti-patterns` |
| Раскладка платы устройства на монтажной плате, порядок пайки, проверка мультиметром до включения | `esp32-firmware-engineer` (подключение платы), `technical-writing`, `humanize` (ru); до начала `find-skills` по разводке монтажных плат |
| Документы для владельца, хозяина ворот и установщика: `docs/site-check.md`, `docs/install.md`, `docs/home-check.md`, `docs/wiring.md`, `README.md`, `docs/bringup-log.md`, `enclosure/dimensions.md` | `technical-writing`, `reviewing-technical-prose`, последним `humanize` (ru) |
| Ошибки и падения | `superpowers:systematic-debugging` |
| Задача готова, до ревью | `superpowers:verification-before-completion`; `simplify` запускает контроллер на изменениях ветки перед финальным ревью (навык запускает агентов, исполнителям это запрещено) |
| Завершённая задача и вся ветка | `superpowers:requesting-code-review`, `code-review`; независимая проверка `second-opinion` через Codex только на чтение, сначала `codex-review.sh --base` без подсказок |
| Ответ на замечания ревью | `superpowers:receiving-code-review` |
| Завершение ветки | `superpowers:finishing-a-development-branch` |
| Работа, для которой нет подходящего навыка | `find-skills` до начала |

Навыков для пайки и раскладки монтажных плат в реестре навыков нет (поиск `npx skills find`, 2026-12-04): Task 20 опирается на руководства производителей и проверенные гайды и записывает источники. Для корпуса (Task 23) установлен навык `cad` (`earthtojake/text-to-cad`, с согласия владельца 2026-12-04; прежний `dfm` влит в него). Его проверке нужен инструмент `cad` (`uv tool install cad`); установка инструмента на компьютер владельца спрашивается у него в начале Task 23.

## Review Focus

- Быстрые чередующиеся команды из Home (двойные нажатия, «открыть», «закрыть», «открыть» за одну секунду в задержке перед движением): не больше одного импульса на всю серию, пока ворота не встали. Тест `test_alternating_commands_during_delay_give_one_pulse` в Task 6.
- Переполнение счётчика миллисекунд (около 49,7 суток): окна, установка, сроки команды и окно ложных отклонений работают через границу. Тесты `door_model`, `gate_controller`, окна отклонений и `test_round_trip` прогоняются с `t0 = 0` и `t0 = UINT32_MAX - 3000` (Task 3, 5, 6, 10).
- Форма настроек с повтором поля, лишним полем, пустым значением, знаком, ведущими нулями, экспонентой, пробелами: отклоняется целиком, текущие настройки не меняются. Тест `test_form_rejects_duplicate_unknown_and_odd_numbers` в Task 4.
- `/api/log?from=` без параметра, с мусором, с номером старше вытесненных записей, с номером из будущего: ответ без ошибки, с самой старой записи, пустой список для будущего. Тесты `test_parse_from_*` и `test_read_from_*` в Task 8.
- Запись настроек в NVS, которая не проходит проверку (обнулённая, со значениями вне диапазона после пропадания питания при записи, другого размера): при старте значения по умолчанию и событие `EVENT_SETTINGS_DEFAULTED`, задача ворот работает. Тест `test_validate_rejects_zeroed_and_out_of_range` в Task 4; путь «не прочитались» на плате проверяет первый старт после `erase-flash` в Task 14.

## Структура файлов

```
shared/include/door_timing.h          REED_STABLE_MS, DOOR_FAULT_MS, DOOR_END_SETTLE_MS, DOOR_DEPART_MARGIN_MS
firmware/components/gate_core/        чистый C
  reed_filter, gate_settings, door_model, gate_controller, gate_status, gate_view,
  event_log, web_json, status_policy, button_press, pulse_spacing; include/gate_config.h
emulator/components/lg_core/          lg_sim: модель привода LG-800 (вместо nice_core)
firmware/main/
  reed_in          входы D3, D4 (вместо flash_in)
  event_store      журнал под блокировкой, общий для всех задач
  settings_store   настройки и номер старта в NVS
  web_ui, web_ui_page.html, gzip_file.py   страница без загрузки прошивки
  gate_task, matter_app, demo_gate, sim_console, app_main, board_config   меняются
firmware/test_host/                   test_reed_filter, test_gate_settings, test_door_model, test_gate_controller,
                                      test_gate_status, test_gate_view, test_event_log, test_web_json,
                                      test_lg_sim, test_round_trip, test_emu_logic, остальные без изменений
emulator/main/                        app_main, sbs_input (вместо pp_input), reed_out (вместо flash_out), emu_console, emu_logic
enclosure/                            enclosure.py, test_enclosure.py, dimensions.md, requirements.txt; out/ не в git
docs/                                 site-check, install (новый), home-check, wiring, bringup-log; README.md в корне
```

## Команды

Из корня репозитория, тесты на компьютере (дальше «`ctest` всех тестов»):

```bash
cmake -S firmware/test_host -B build/test_host && cmake --build build/test_host && ctest --test-dir build/test_host --output-on-failure
```

Один тест: тот же `cmake --build`, затем `ctest --test-dir build/test_host -R <имя> --output-on-failure`.

Прошивка, из `firmware/` после `source ~/esp/esp-idf/export.sh && source ~/esp/esp-matter/export.sh`; у каждого набора свой каталог, `set-target` только для нового каталога:

| Сборка | `SDKCONFIG_DEFAULTS` | Каталог, target |
|---|---|---|
| консоль без Matter | `sdkconfig.defaults;sdkconfig.sim` | `build-c6-sim`, esp32c6 |
| рабочая | `sdkconfig.defaults;sdkconfig.matter;units/gate-c6.defaults` | `build-c6-matter`, esp32c6 |
| рабочая, запасная плата | `sdkconfig.defaults;sdkconfig.matter;units/bench-s3.defaults` | `build-s3-matter`, esp32s3 |
| демо | `sdkconfig.defaults;sdkconfig.matter;sdkconfig.demo;units/gate-c6.defaults` | `build-c6-demo-closure`, esp32c6 |
| другой тип Matter | добавить `sdkconfig.window-covering` или `sdkconfig.door-lock` перед `units/…` | `…-window-covering`, `…-door-lock` |

```bash
export SDKCONFIG_DEFAULTS="…"
idf.py -B <каталог> -D SDKCONFIG=<каталог>/sdkconfig set-target <target> build
```

Имитатор: `cd emulator && idf.py set-target esp32 build`. Корпус: `python3 -m venv .venv && .venv/bin/pip install -r enclosure/requirements.txt && .venv/bin/pytest enclosure -v`.

---

### Task 1: Проверка на месте и заказ деталей (шаг 0)

**Навыки:** `technical-writing`, `reviewing-technical-prose`, `humanize` (ru).

**Files:**
- Modify: `docs/site-check.md` (переписать целиком)

**Interfaces:**
- Produces: результаты проверки на месте, которые закрывают строки таблицы «Неизвестные» спецификации; по ним меняются `DOOR_END_SETTLE_MS` (Task 4) и варианты `lg_sim` по умолчанию (Task 9).

- [ ] **Step 1: `docs/site-check.md`.** Пункты 1-9 спецификации («Проверка на месте до установки») по порядку. В начале: делается после установки привода, ничего не подключать, перед крышкой привода вынуть вилку из розетки (в ряду клемм SL/LL на 230 В). Каждый пункт кончается списком «что прислать владельцу». Пункт 5 только с согласия хозяина ворот; пункт 6: стоять вне проёма, под ворота не заходить. Без упоминаний Nice.
- [ ] **Step 2: Проверка текста.** `reviewing-technical-prose`, затем `humanize` (ru). Проверка: `grep -n -i "nice\|flash" docs/site-check.md` пусто.
- [ ] **Step 3: Коммит** `docs: rewrite the site check for the Alutech LG-800`.
- [ ] **Step 4 (владелец):** отправить `docs/site-check.md` хозяину ворот. Владелец заказывает то, что лежит в корзине (спецификация, «Детали»): два RC-51, плёночные 1 мкФ 63 В (CBB, шаг 5 мм), две монтажные платы 5×7 см, десять клемм KF301 шагом 5,0 мм. Скотч у владельца есть. Антенна не заказывается до замера Wi-Fi (Step 5). Шаг закрыт, когда владелец подтвердил отправку и заказ.
- [ ] **Step 5 (по приходу результатов, параллельно с остальными задачами):** записать результаты в спецификацию (после согласия владельца); время от подъезда к концу до остановки мотора плюс 1 с, если оно больше 3000 мс, становится `DOOR_END_SETTLE_MS` в `door_timing.h` с источником в комментарии; поведение SBS из пункта 5 становится вариантом `lg_sim` по умолчанию; `ctest` всех тестов проходит. Если пункт 7 показал сигнал хуже −70 дБм, владелец заказывает антенну 2,4 ГГц U.FL и при сборке включает `CONFIG_GATE_EXTERNAL_ANTENNA` в `units/gate-c6.defaults`; иначе антенна не покупается. Коммит `docs: record the site check results`.

### Task 2: Удаление FLASH, Nice, Wokwi и шаговика (шаг 1)

**Навыки:** `cpp-coding-standards`, `modern-cpp`, `technical-writing`, `humanize` (ru), `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Delete (`git rm`): `firmware/components/gate_core/flash_decoder.c`, `include/flash_decoder.h`, `firmware/main/flash_in.cpp`, `flash_in.h`, `shared/include/flash_timing.h`, `emulator/components/nice_core/` целиком, `virtual/wokwi/` целиком, `firmware/test_host/test_flash_decoder.c`, `test_nice_sim.c`, `test_bench_round_trip.c`, `emulator/main/stepper.c`, `emulator/main/flash_out.c`
- Modify: `firmware/components/gate_core/include/gate_config.h`, `firmware/components/gate_core/CMakeLists.txt`, `firmware/test_host/CMakeLists.txt`, `firmware/main/CMakeLists.txt:27` (`nice_core` из REQUIRES убрать; `lg_core` добавляет Task 13), `emulator/main/emu_logic.h/.c`, `emulator/main/emu_board.h`, `emulator/main/CMakeLists.txt:2-4`, `emulator/CMakeLists.txt:1, 8`, `firmware/main/Kconfig.projbuild:8, 11, 17`, `firmware/main/sim_console.h:1`, `firmware/main/sim_console.cpp:40`, `firmware/test_host/test_emu_logic.c`, `README.md`, `docs/toolchain.md` (раздел «Имитатор и Wokwi»), `docs/bringup-log.md`

**Interfaces:**
- Produces: `gate_config.h` без `#include "flash_timing.h"` и без констант мигания (`GATE_PERIOD_*`, `GATE_EDGE_JITTER_MS`, `GATE_LONGEST_PHASE_PCT`, `GATE_STEADY_AFTER_MS`, `GATE_FRESH_EDGE_MS`, `GATE_UNKNOWN_WAIT_MS`, `GATE_CONFIRM_TIMEOUT_MS`, `GATE_MAX_TRAVEL_MS`); `GATE_MAX_PULSES 1u`; остаются `GATE_STEP_MS 10u`, `GATE_PULSE_MS 500u`, `GATE_PULSE_GAP_MS`, `GATE_PULSE_SPACING_MS`, `GATE_PULSE_SPACING_MARGIN_MS`, константы кнопки и светодиода.
- В `gate_core/CMakeLists.txt` пока остаются только `button_press.c`, `pulse_spacing.c`, `status_policy.c`; остальные возвращаются в своих задачах.

- [ ] **Step 1: Удалить файлы** списком выше через `git rm`.
- [ ] **Step 2: `firmware/test_host/CMakeLists.txt`.** Убрать `NICE_CORE_DIR` и тесты `test_flash_decoder`, `test_nice_sim`, `test_bench_round_trip`; `test_gate_controller`, `test_gate_status`, `test_gate_view` убрать до Task 6 и Task 7. Остаются `test_status_policy`, `test_button_press`, `test_pulse_spacing`, `test_emu_logic`.
- [ ] **Step 3: `emu_logic`.** Убрать `emu_parse_travel`, `emu_parse_chop`, `emu_chop_effective`, константы шаговика и рубки и их тесты в `test_emu_logic.c`; разбор входа, счётчики и проверка переконфигурации остаются.
- [ ] **Step 4: Подписи.** Kconfig: режим продукта «Matter, relay and reed switch inputs», `GATE_SIM` «commands from the console (bench checks)», `GATE_DEMO` «gate simulated inside the firmware on lg_core»; `sim_console.h:1` и `sim_console.cpp:40` без Wokwi; `emulator/CMakeLists.txt` проект `lg_emulator`, подпись «LG-800 drive».
- [ ] **Step 5: Документы.** `README.md`: цель LG-800, XIAO ESP32-C6, без Nice, Wokwi и шаговика, ссылка на новую спецификацию и этот план. `docs/bringup-log.md`: оставить инструменты, размер образа C6 2026-11-09 и окружение; заказ Nice и прогон Wokwi убрать (они в метке `nice-sna2-final`); добавить пустые таблицы «Сценарии стенда 1-15» и «Размер и память». `docs/toolchain.md`: раздел имитатора без Wokwi.
- [ ] **Step 6: Проверка.** `ctest` всех тестов: 4 теста, PASS. `git grep -n -i -E "wokwi|a4988|stepper|17hs|nice_sim|nice_core|flash_timing" -- . ':!docs/superpowers'` выдаёт только `firmware/main` (переписывается в Task 11-13) и `docs/wiring.md`, `docs/home-check.md` (Task 18-20).
- [ ] **Step 7: Коммит** `refactor: remove the Nice FLASH decoder, the Nice model, Wokwi and the stepper`.

### Task 3: Фильтр герконов `reed_filter` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `shared/include/door_timing.h`, `firmware/components/gate_core/include/reed_filter.h`, `firmware/components/gate_core/reed_filter.c`
- Modify: `gate_core/CMakeLists.txt`, `firmware/test_host/CMakeLists.txt`
- Test: `firmware/test_host/test_reed_filter.c`

**Interfaces:**
- Produces:

```c
/* shared/include/door_timing.h: values until the site measurement (spec, "Тайминги") */
#define REED_STABLE_MS 300u
#define DOOR_FAULT_MS 1000u
#define DOOR_END_SETTLE_MS 3000u
#define DOOR_DEPART_MARGIN_MS 3000u

/* reed_filter.h */
#define REED_FILTER_MAX (REED_STABLE_MS / GATE_STEP_MS)   /* 30 */
#define REED_UNSTABLE_PER_MIN 5u                          /* more than this per minute: event */
typedef enum { REED_EVENT_NONE, REED_EVENT_CHANGED, REED_EVENT_DEVIATION } reed_event_t;
typedef struct reed_filter { uint8_t count; bool known; bool active; bool off_edge; } reed_filter_t;
void reed_filter_init(reed_filter_t *f);                       /* count at REED_FILTER_MAX / 2, level unknown */
reed_event_t reed_filter_sample(reed_filter_t *f, bool raw_active);   /* every GATE_STEP_MS */
bool reed_filter_known(const reed_filter_t *f);
bool reed_filter_active(const reed_filter_t *f);
/* 60 one-second buckets; bucket_ms is the start of the newest bucket and advances in 1000 ms steps by
 * subtraction only, so the window survives the uint32_t wrap (2^32 ms is not a whole number of seconds). */
typedef struct reed_glitch_window { uint8_t per_s[60]; uint8_t newest; uint32_t bucket_ms; bool above; } reed_glitch_window_t;
void reed_glitch_init(reed_glitch_window_t *w, uint32_t now_ms);
bool reed_glitch_add(reed_glitch_window_t *w, uint32_t now_ms);   /* true once when the count goes above REED_UNSTABLE_PER_MIN */
uint16_t reed_glitch_count(reed_glitch_window_t *w, uint32_t now_ms);  /* deviations in the last 60 s */
```

- Интегратор: +1 за «замкнут», −1 за «разомкнут», в пределах 0…`REED_FILTER_MAX`; уровень меняется на краю; первый известный уровень тоже `REED_EVENT_CHANGED`. Отклонение: счётчик ушёл от края и вернулся к тому же краю. `gate_config.h` включает `door_timing.h`.

- [ ] **Step 1: Тесты** в `test_reed_filter.c`:
  - `test_first_level_needs_half_the_window`: после init 14 отсчётов «замкнут» дают `known == false`, 15-й даёт `REED_EVENT_CHANGED`, `active == true`.
  - `test_change_takes_the_stable_window`: от известного «разомкнут» 29 отсчётов «замкнут» без смены, 30-й `REED_EVENT_CHANGED`.
  - `test_single_glitch_delays_change_by_20ms`: одна помеха посередине смены: смена на 32-м отсчёте, не сброс к началу.
  - `test_bounce_on_change_is_not_a_deviation`: смена с дребезгом 5 отсчётов на обоих краях: одна смена, ни одного `REED_EVENT_DEVIATION`.
  - `test_excursion_without_change_is_one_deviation`: от края 8 отсчётов против, затем обратно: ровно одно `REED_EVENT_DEVIATION`, уровень прежний.
  - `test_slow_magnet_at_zone_edge`: повтор «3 замкнут, 2 разомкнут»: уровень становится «замкнут» не позже 150 отсчётов и больше не меняется.
  - `test_glitch_window_counts_the_last_minute`: 6 отклонений за 10 с: `reed_glitch_add` вернул `true` ровно на 6-м, счёт 6; через 61 с счёт 0; ещё 6: снова `true` один раз.
  - Тест окна прогоняется дважды, с `t0 = 0` и `t0 = UINT32_MAX - 3000`; `test_glitch_window_keeps_counts_across_the_wrap`: 3 отклонения за 2 с до переполнения и 3 через 2 с после: счёт 6, `true` на 6-м.
- [ ] **Step 2:** `ctest -R test_reed_filter`: FAIL, нет `reed_filter.h`.
- [ ] **Step 3: Реализация** `reed_filter.c` по интерфейсу.
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: filter the reed switch inputs`.

### Task 4: Настройки `gate_settings` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/components/gate_core/include/gate_settings.h`, `firmware/components/gate_core/gate_settings.c`
- Test: `firmware/test_host/test_gate_settings.c`
- Образец: `../toggle-gate/firmware/components/aq_core/aq_settings.c` и `test_aq_settings.c` (только чтение)

**Interfaces:**
- Produces:

```c
#define GATE_TRAVEL_MIN_S 5u
#define GATE_TRAVEL_MAX_S 90u
#define GATE_DELAY_MAX_S 10u
typedef struct gate_settings { uint16_t open_s; uint16_t close_s; uint16_t delay_s; } gate_settings_t;
void gate_settings_defaults(gate_settings_t *s);       /* 30, 30, 10 */
void gate_settings_demo_defaults(gate_settings_t *s);  /* 15, 15, 2 */
bool gate_settings_validate(const gate_settings_t *s);
/* application/x-www-form-urlencoded "open_s=..&close_s=..&delay_s=..": every field exactly once, plain
 * decimal digits only, no other field; validated. *out is untouched on failure. */
bool gate_settings_from_form(const char *body, gate_settings_t *out);
uint32_t gate_settings_window_ms(const gate_settings_t *s);       /* 2D + 1.2(To + Tc) + 5 s */
uint32_t gate_settings_confirm_ms(const gate_settings_t *s);      /* GATE_PULSE_MS + D + DOOR_DEPART_MARGIN_MS */
uint32_t gate_settings_max_wait_ms(const gate_settings_t *s);     /* confirm + W + DOOR_END_SETTLE_MS */
uint32_t gate_settings_max_command_ms(const gate_settings_t *s);  /* max wait + 2 x confirm + W + DOOR_END_SETTLE_MS */
bool gate_settings_travel_over(const gate_settings_t *s, bool opening, uint32_t measured_ms);  /* measured > T */
```

- [ ] **Step 1: Тесты** в `test_gate_settings.c`:
  - `test_defaults_pass_validation` (30, 30, 10) и `test_demo_defaults` (15, 15, 2, окно 45000).
  - `test_validate_rejects_zeroed_and_out_of_range` (Review Focus): обнулённая структура и (0, 200, 65535) не проходят.
  - `test_each_range_bound_and_one_past_it`: `open_s` и `close_s` 5 и 90 проходят, 4 и 91 нет; `delay_s` 0 и 10 проходят, 11 нет.
  - `test_form_requires_every_field`: без любого одного поля `false`, `out` не изменён.
  - `test_form_rejects_garbage_and_overflow`: `3x`, пустое, `-5`, `99999999999999999999`, тело без `=`: `false`.
  - `test_form_rejects_duplicate_unknown_and_odd_numbers` (Review Focus): повтор поля, лишнее поле `x=1`, `+5`, `1e1`, ` 5`, `%35`: `false`; `030` тоже `false` (ведущий ноль у многозначного числа не принимается, `delay_s=0` принимается).
  - `test_windows_by_formula`: (30, 30, 10): окно 97000, подтверждение 13500, ожидание 113500, длина 240500; (5, 5, 0): 17000, 3500, 23500, 50500; (90, 90, 10): 241000, 13500, 257500, 528500; демо: 45000, 5500, 53500, 112500.
  - `test_travel_over_setting`: `open_s` 30: 30000 не больше, 30001 больше; то же для закрытия.
- [ ] **Step 2:** `ctest -R test_gate_settings`: FAIL.
- [ ] **Step 3: Реализация** `gate_settings.c`. Разбор формы проходит все пары, разделённые `&`, и отклоняет повтор, незнакомое имя, пустое значение, не-цифры и ведущий ноль; без `sscanf` и `strtoul`. `aq_settings_from_form` в `../toggle-gate` берёт первое совпадение имени и `strtoul`, поэтому повтор, лишнее поле и `030` пропускает: образцом служит только его форма функций и тестов, не разбор.
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: add gate settings and the travel windows derived from them`.

### Task 5: Модель ворот `door_model` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/components/gate_core/include/door_model.h`, `firmware/components/gate_core/door_model.c`
- Test: `firmware/test_host/test_door_model.c`

**Interfaces:**
- Consumes: `gate_settings_t`, окна из Task 4; `door_timing.h`.
- Produces:

```c
typedef enum { GATE_STATE_UNKNOWN, GATE_STATE_CLOSED, GATE_STATE_OPEN, GATE_STATE_OPENING,
               GATE_STATE_CLOSING, GATE_STATE_MOVING, GATE_STATE_PARTIAL, GATE_STATE_FAULT } gate_state_t;
typedef struct door_snapshot {
    gate_state_t state;
    bool settled;             /* CLOSED or OPEN held for DOOR_END_SETTLE_MS */
    bool awaiting_departure;  /* our pulse from an end position, the reed not left yet */
    uint32_t departures;      /* grows at every real opening of an end reed */
    uint32_t window_end_ms;   /* travel window end; valid in OPENING, CLOSING, MOVING */
    uint32_t open_travel_ms, close_travel_ms;  /* last full travel, reed to reed; 0 = none yet */
    uint32_t depart_ms;       /* last time from our pulse to leaving the reed; 0 = none yet */
    uint32_t travels;         /* grows at every reed-to-reed travel; not on a return to the reed it left */
} door_snapshot_t;
void door_model_init(door_model_t *m, const gate_settings_t *s, uint32_t now_ms);
/* Call every step once both reed filters know their level; UNKNOWN until the first call. */
void door_model_on_reeds(door_model_t *m, bool closed_active, bool open_active, uint32_t now_ms);
void door_model_on_pulse(door_model_t *m, uint32_t now_ms);           /* a pulse relay_out accepted */
void door_model_set_settings(door_model_t *m, const gate_settings_t *s);  /* from the next motion */
void door_model_tick(door_model_t *m, uint32_t now_ms);
door_snapshot_t door_model_snapshot(const door_model_t *m);
bool door_snapshot_at_rest(const door_snapshot_t *s);   /* settled CLOSED or OPEN, or PARTIAL */
```

- Переходы по таблице «Модель ворот» спецификации и пунктам под ней. Окна считаются по настройкам в момент ухода с геркона или импульса.

- [ ] **Step 1: Тесты** в `test_door_model.c` (настройки по умолчанию, если не сказано иное; весь файл прогоняется с `t0 = 0` и `t0 = UINT32_MAX - 3000`):
  - `test_unknown_until_first_levels`.
  - `test_end_position_published_before_settle`: `CLOSED` сразу на первом вызове, `settled` ложно до 2990 мс и истинно с 3000 мс; то же для `OPEN`.
  - `test_pulse_from_closed_is_opening_at_once`: `OPENING`, `awaiting_departure`; уход с «закрыто» на 9 с: `departures` +1, окно 97000 от ухода, `depart_ms` 9000.
  - `test_no_departure_within_confirm_returns_to_closed`: геркон держится 13500 мс после импульса: снова `CLOSED`, `settled` истинно.
  - `test_remote_departure_is_opening_until_the_window`: уход без импульса: `OPENING`; через 97000 мс без геркона `PARTIAL`.
  - `test_arrival_at_open_is_open_and_measures_travel`: `open_travel_ms` от ухода до прихода, `travels` +1.
  - `test_return_to_the_same_reed_counts_as_arrival`: из `OPEN` ушли и вернулись: `OPEN`; `travels`, `open_travel_ms` и `close_travel_ms` не меняются.
  - `test_pulse_from_partial_is_moving_with_window_from_pulse`.
  - `test_start_between_reeds_is_moving_then_partial`.
  - `test_both_reeds_shorter_than_fault_is_moving`: 990 мс: `MOVING`, затем по уровням, установка от момента размыкания.
  - `test_both_reeds_for_fault_ms_is_fault` (1000 мс); `test_fault_clears_by_levels_without_unknown`: один геркон разомкнут 1000 мс: `CLOSED` с установкой от выхода или `MOVING` с окном от выхода.
  - `test_window_follows_settings`: (5, 5, 0): окно 17000; (90, 90, 10): 241000.
  - `test_settings_change_applies_from_next_motion`: смена во время `OPENING` не меняет `window_end_ms`, следующий уход берёт новое окно.
  - `test_at_rest`: `door_snapshot_at_rest` истинно только для установившегося `CLOSED`/`OPEN` и `PARTIAL`.
- [ ] **Step 2:** `ctest -R test_door_model`: FAIL.
- [ ] **Step 3: Реализация** `door_model.c`: явный автомат по таблице спецификации, без кучи.
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: model the door position from two reed switches`.

### Task 6: Ведение команд `gate_controller` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Modify: `firmware/components/gate_core/include/gate_controller.h`, `firmware/components/gate_core/gate_controller.c` (переписать), `gate_core/CMakeLists.txt`, `firmware/test_host/CMakeLists.txt`
- Test: `firmware/test_host/test_gate_controller.c` (переписать)

**Interfaces:**
- Consumes: `door_snapshot_t`, `door_snapshot_at_rest`, `gate_settings_*_ms` (Task 4, 5).
- Produces:

```c
typedef enum { GATE_CMD_OPEN, GATE_CMD_CLOSE } gate_cmd_t;
typedef enum { GATE_ERR_NONE, GATE_ERR_NO_CONFIRM, GATE_ERR_OBSTACLE, GATE_ERR_WRONG_DIRECTION,
               GATE_ERR_TRAVEL_TIMEOUT, GATE_ERR_SENSOR_FAULT } gate_error_t;
typedef enum { GATE_TARGET_NONE, GATE_TARGET_OPEN, GATE_TARGET_CLOSED } gate_target_t;
typedef bool (*gate_pulse_fn)(void *ctx);
void gate_controller_init(gate_controller_t *c, uint32_t now_ms, gate_pulse_fn pulse, void *ctx);  /* default settings */
void gate_controller_set_settings(gate_controller_t *c, const gate_settings_t *s);  /* not for the running command */
void gate_controller_command(gate_controller_t *c, gate_cmd_t cmd, uint32_t now_ms);
bool gate_controller_step(gate_controller_t *c, const door_snapshot_t *door, uint32_t now_ms);  /* true: pulse started */
bool gate_controller_busy(const gate_controller_t *c);
gate_target_t gate_controller_target(const gate_controller_t *c);
gate_error_t gate_controller_last_error(const gate_controller_t *c);
```

- Команда запоминает время прихода, дала ли импульс, состояние в момент импульса, `departures` в момент импульса и сроки по настройкам на момент прихода. Правила: таблица «Команды» и раздел «Ошибки и неисправности» спецификации. `_Static_assert(GATE_MAX_PULSES == 1u, ...)`; разнос начал импульсов `GATE_PULSE_SPACING_MS + GATE_PULSE_SPACING_MARGIN_MS` остаётся.

- [ ] **Step 1: Тесты** в `test_gate_controller.c`. Тест подаёт снимки модели по 10 мс и записывает импульсы; весь файл с `t0 = 0` и `t0 = UINT32_MAX - 3000`.
  - По тесту на клетку таблицы команд: `test_open_from_settled_closed_pulses_once`, `test_close_from_settled_closed_succeeds_without_pulse`, `test_close_from_settled_open_pulses_once`, `test_open_from_settled_open_succeeds_without_pulse`, `test_commands_wait_before_settle_and_while_opening_closing_moving_unknown`, `test_partial_pulses_once_for_both_commands`, `test_fault_refuses_with_sensor_fault`.
  - `test_close_right_after_open_waits_through_delay`: «открыть» из `CLOSED`, через 200 мс «закрыть»: ни успеха в `CLOSED`, ни импульса, пока модель не в установившемся `OPEN`; затем один импульс.
  - `test_wait_longer_than_max_wait_is_travel_timeout_without_pulse` (113500 мс).
  - `test_leaving_target_during_settle_until_max_length_is_travel_timeout` (240500 мс от прихода).
  - `test_close_from_open_touch_closed_and_back_is_obstacle`: «закрыто» на 2000 мс (короче установки), возврат на «открыто» и установка: `OBSTACLE`, импульсов 1.
  - `test_command_without_own_pulse_follows_the_table_on_return`: «закрыть», ждавшее во время закрытия от пульта, после возврата на «открыто» даёт один импульс, не `OBSTACLE`.
  - `test_no_confirm_when_departures_do_not_grow` (13500 мс); `test_wrong_direction_from_partial`; `test_travel_timeout_when_window_expires_after_pulse`.
  - `test_fault_clears_error_without_new_command`; `test_obstacle_then_fault_then_clear_leaves_no_error`.
  - `test_new_command_replaces_without_error_and_same_command_changes_nothing`; `test_replaced_command_after_its_pulse_waits_and_pulses_at_most_once`.
  - `test_refused_pulse_is_retried_then_no_confirm`: реле отказывает всё время подтверждения: `NO_CONFIRM`, импульсов 0.
  - `test_settings_change_does_not_change_the_running_command`.
  - `test_alternating_commands_during_delay_give_one_pulse` (Review Focus): 5 чередующихся команд за 1 с после первого импульса: всего 1 импульс до установившегося положения.
  - `test_no_pulse_without_command`: 10 минут случайных снимков с зерном `0x2545F491`: импульсов 0.
  - `test_target_is_the_running_command`: `GATE_TARGET_NONE` без команды.
- [ ] **Step 2:** вернуть `test_gate_controller` в CTest, `gate_controller.c` в `gate_core/CMakeLists.txt`; `ctest -R test_gate_controller`: FAIL.
- [ ] **Step 3: Реализация** `gate_controller.c`: явный автомат без кучи.
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: give at most one pulse per Home command`.

### Task 7: Статус и отображение для Home `gate_status`, `gate_view` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Modify: `gate_core/include/gate_status.h`, `gate_status.c`, `gate_core/include/gate_view.h`, `gate_view.c`, `gate_core/CMakeLists.txt`, `firmware/test_host/CMakeLists.txt`
- Test: `firmware/test_host/test_gate_status.c`, `firmware/test_host/test_gate_view.c` (переписать)

**Interfaces:**
- Consumes: Task 5, 6.
- Produces:

```c
typedef struct gate_status { gate_state_t state; bool busy; gate_error_t error; gate_target_t target; } gate_status_t;
gate_status_t gate_status_make(const door_snapshot_t *door, const gate_controller_t *c);
bool gate_status_publish_due(const gate_status_t *published, const gate_status_t *now, bool command_taken);  /* also on target */
const char *gate_state_name(gate_state_t s);  const char *gate_error_name(gate_error_t e);  const char *gate_target_name(gate_target_t t);

typedef enum { GATE_POSITION_UNKNOWN, GATE_POSITION_CLOSED, GATE_POSITION_OPEN, GATE_POSITION_PARTIAL } gate_position_t;
typedef enum { GATE_MOTION_NONE, GATE_MOTION_OPENING, GATE_MOTION_CLOSING, GATE_MOTION_UNKNOWN } gate_motion_t;
typedef struct gate_view { gate_position_t position; gate_motion_t motion; bool fault; bool busy;
                           gate_error_t error; gate_target_t target; } gate_view_t;
void gate_view_init(gate_view_t *v);
void gate_view_update(gate_view_t *v, const gate_status_t *s);
bool gate_view_active(const gate_view_t *v);                       /* busy or motion */
typedef enum { GATE_GOAL_KEEP, GATE_GOAL_NULL, GATE_GOAL_OPEN, GATE_GOAL_CLOSED } gate_goal_t;
gate_goal_t gate_view_closure_target(const gate_view_t *v);
gate_goal_t gate_view_wc_target(const gate_view_t *v);             /* never KEEP */
gate_goal_t gate_view_wc_position(const gate_view_t *v);           /* OPEN for PARTIAL, NULL in UNKNOWN and FAULT */
typedef enum { GATE_OP_LEAVE, GATE_OP_STALL, GATE_OP_OPENING, GATE_OP_CLOSING } gate_op_t;
gate_op_t gate_view_wc_operation(const gate_view_t *v);
typedef enum { GATE_LOCK_NULL, GATE_LOCK_LOCKED, GATE_LOCK_UNLOCKED } gate_lock_t;
gate_lock_t gate_view_lock_state(const gate_view_t *v);
typedef enum { GATE_FAILURE_NONE, GATE_FAILURE_OBSTACLE, GATE_FAILURE_POSITION, GATE_FAILURE_SENSORS } gate_failure_t;
gate_failure_t gate_view_failure(const gate_view_t *v);
```

- Всё по таблице «Состояние в Home» и пунктам под ней: `OPENING`, `CLOSING`, `MOVING` дают положение `PARTIAL`; `FAULT` даёт `UNKNOWN`, движение `NONE`, `fault`.

- [ ] **Step 1: Тесты.** `test_gate_status.c`: `test_make_takes_error_and_target_from_controller`, `test_publish_due_on_new_states_and_target_change`, `test_names_cover_every_value` (ни одного `"?"`). `test_gate_view.c`:
  - `test_each_state_gives_position_motion_fault` (8 строк таблицы).
  - `test_closure_target_with_and_without_command`: команда даёт свою цель; без команды `OPENING` даёт `OPEN`, `CLOSING` `CLOSED`, `CLOSED`/`OPEN` своё положение, `PARTIAL`, `MOVING`, `UNKNOWN`, `FAULT` дают `KEEP`.
  - `test_wc_target_and_position`: положение `CLOSED` 10000 (`GOAL_CLOSED`), всё между герконами `GOAL_OPEN`, `UNKNOWN` и `FAULT` `GOAL_NULL`; цель без команды равна положению, кроме направления в `OPENING`/`CLOSING`.
  - `test_wc_operation`: `OPENING` и `CLOSING` по направлению; `MOVING` по цели команды, без команды `STALL`; стоящие ворота с командой `LEAVE`, без команды `STALL`.
  - `test_lock_state_in_every_state`: `LOCKED` только в `CLOSED`, `NULL` в `UNKNOWN` и `FAULT`.
  - `test_failure_kind`: `OBSTACLE` → препятствие, `SENSOR_FAULT` → отказ датчиков, остальные ошибки → ошибка положения.
- [ ] **Step 2:** вернуть оба теста в CTest и исходники в `gate_core`; `ctest -R "test_gate_status|test_gate_view"`: FAIL.
- [ ] **Step 3: Реализация** по интерфейсу.
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: publish the door model state and map it for Home`.

### Task 8: Журнал и ответы страницы `event_log`, `web_json` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `security-best-practices`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `gate_core/include/event_log.h`, `event_log.c`, `gate_core/include/web_json.h`, `web_json.c`
- Test: `firmware/test_host/test_event_log.c`, `firmware/test_host/test_web_json.c`

**Interfaces:**
- Consumes: Task 4-7.
- Produces:

```c
#define EVENT_LOG_CAPACITY 100u
typedef enum {  /* explicit values: the page keeps the names */
    EVENT_BOOT = 1, EVENT_REED_CLOSED, EVENT_REED_OPEN, EVENT_COMMAND, EVENT_PULSE, EVENT_COMMAND_END,
    EVENT_FAULT_ENTER, EVENT_FAULT_EXIT, EVENT_REED_UNSTABLE, EVENT_TRAVEL_OVER_SETTING, EVENT_WIFI_LOST,
    EVENT_WIFI_BACK, EVENT_SETTING_OPEN_S, EVENT_SETTING_CLOSE_S, EVENT_SETTING_DELAY_S, EVENT_SETTINGS_DEFAULTED
} event_kind_t;
typedef struct event_rec { uint32_t at_ms; uint8_t kind; int32_t data; } event_rec_t;
void event_log_init(event_log_t *l);
void event_log_add(event_log_t *l, uint32_t at_ms, event_kind_t kind, int32_t data);
/* Copies up to max records from sequence number `from` on (from the oldest kept if `from` is older);
 * sets *first and *next to the oldest kept and the next sequence number. */
size_t event_log_read(const event_log_t *l, uint32_t from, event_rec_t *out, size_t max, uint32_t *first, uint32_t *next);

#define WEB_JSON_BYTES 1024u
#define WEB_LOG_MAX_ITEMS 20u
typedef struct web_reed { bool raw; bool known; bool active; uint16_t glitches_per_min; } web_reed_t;
typedef struct web_gate { gate_status_t status; bool settled; web_reed_t closed, open;
                          uint32_t open_travel_ms, close_travel_ms, depart_ms; } web_gate_t;
typedef struct web_device { uint32_t uptime_s, boots, min_free_heap, server_stack_free; int32_t reset_reason;
                            bool has_rssi; int8_t rssi_dbm; const char *version; } web_device_t;
typedef struct web_demo { bool photocell, stop_input; uint8_t reed_fault; } web_demo_t;
/* Each returns the length written (NUL-terminated) or -1 when it does not fit in cap. */
int web_json_status(const web_gate_t *g, const web_device_t *d, const web_demo_t *demo_or_null, char *buf, size_t cap);
int web_json_settings(const gate_settings_t *current, const gate_settings_t *defaults, char *buf, size_t cap);
int web_json_log(const event_rec_t *items, size_t n, uint32_t first, uint32_t next, char *buf, size_t cap);
uint32_t web_json_parse_from(const char *query);   /* "from=N"; missing, garbage or overflow: 0 */
```

- Ключи `/api/status`: `state`, `settled`, `busy`, `target`, `error`, `home` (`position`, `motion`, `fault` через `gate_view`), `reeds` (`closed`, `open`, в каждом `raw`, `known`, `level`, `glitches`), `measured` (`open_ms`, `close_ms`, `depart_ms`), `uptime_s`, `boots`, `reset`, `version`, `rssi` (число или `null`), `heap_min`, `stack_free`, `demo` (объект или `null`). Ключи `/api/settings`: `open_s`, `close_s`, `delay_s`, `window_ms`, `confirm_ms`, `max_wait_ms`, `max_command_ms` (из `gate_settings_*_ms`), `defaults` (`open_s`, `close_s`, `delay_s`). `/api/log`: `{"first":F,"next":N,"items":[[t,k,d],…]}`. Страница (Task 16) и замеры (Task 17, 22) читают эти ключи.
- `test_web_json` в `firmware/test_host/CMakeLists.txt` собирается с `web_json.c`, `gate_view.c`, `gate_status.c`, `gate_controller.c`, `door_model.c`, `gate_settings.c`; `test_event_log` с `event_log.c`.

- [ ] **Step 1: Тесты.** `test_event_log.c`: `test_add_and_read_in_order`, `test_overflow_keeps_the_last_100` (150 записей: `first` 50, чтение с 0 начинается с 50), `test_read_from_the_middle`, `test_read_from_older_than_kept_starts_at_oldest`, `test_read_from_the_future_is_empty`, `test_read_stops_at_max`, `test_times_across_the_wrap_keep_sequence_order`. `test_web_json.c`:
  - `test_status_with_longest_values_fits_1024`: версия 31 знак, все `uint32_t` наибольшие, `rssi` −128, самые длинные имена состояния и ошибки, объект `demo`.
  - `test_settings_at_largest_values_fits_1024`.
  - `test_log_of_20_largest_records_fits_1024`: 20 записей `[4294967295,255,-2147483648]`.
  - `test_log_exact_text`: две записи дают ровно `{"first":0,"next":2,"items":[[10,1,0],[20,2,-1]]}`.
  - `test_each_builder_refuses_a_short_buffer`: `cap` на 1 меньше нужного: −1, буфер оканчивается NUL.
  - `test_parse_from_valid_missing_garbage_overflow` (Review Focus): `from=5` 5; пусто 0; `from=abc` 0; `from=99999999999` 0.
- [ ] **Step 2:** `ctest -R "test_event_log|test_web_json"`: FAIL.
- [ ] **Step 3: Реализация**; строки JSON без управляющих символов, версия экранируется (`"` и `\`).
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: add the event log and the device page responses`.

### Task 9: Модель привода `lg_sim` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `cpp-coding-standards`, `modern-cpp`, `robotics-testing`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `emulator/components/lg_core/CMakeLists.txt`, `emulator/components/lg_core/include/lg_sim.h`, `emulator/components/lg_core/lg_sim.c`
- Modify: `firmware/CMakeLists.txt:26-27` (подпись `lg_core`), `firmware/test_host/CMakeLists.txt` (`LG_CORE_DIR`)
- Test: `firmware/test_host/test_lg_sim.c`

**Interfaces:**
- Consumes: `door_timing.h` не нужен; модель самостоятельна.
- Produces:

```c
typedef enum { LG_DELAY_PULSE_IGNORED, LG_DELAY_PULSE_STOPS, LG_DELAY_PULSE_NEXT_STEP } lg_delay_pulse_t;
typedef enum { LG_PAUSE_PULSE_CLOSES, LG_PAUSE_PULSE_RESTARTS_PAUSE, LG_PAUSE_PULSE_STOPS } lg_pause_pulse_t;
typedef enum { LG_POWER_UP_OPENS, LG_POWER_UP_CLOSES } lg_power_up_t;
typedef enum { LG_HOMING_SAME, LG_HOMING_SLOW, LG_HOMING_SHIFTED } lg_homing_t;
typedef enum { LG_AFTER_OPEN_STOP_CLOSES, LG_AFTER_OPEN_STOP_OPENS } lg_after_open_stop_t;
typedef enum { LG_PHOTOCELL_START_REFUSED, LG_PHOTOCELL_START_THEN_REVERSE } lg_photocell_start_t;
typedef enum { LG_REED_OK, LG_REED_BOTH_CLOSED, LG_REED_CLOSED_STUCK, LG_REED_CLOSED_CUT, LG_REED_OPEN_CUT } lg_reed_fault_t;
typedef struct lg_sim_config {
    uint32_t open_ms, close_ms, delay_ms, autoclose_ms /* 0: off */, reverse_pause_ms;
    uint16_t closed_zone_permille, open_zone_permille, soft_stop_permille;
    lg_delay_pulse_t delay_pulse; lg_pause_pulse_t pause_pulse; lg_power_up_t power_up; lg_homing_t homing;
    lg_after_open_stop_t after_open_stop; lg_photocell_start_t photocell_start; bool delay_before_reverse;
} lg_sim_config_t;
void lg_sim_default_config(lg_sim_config_t *cfg);      /* 30 s, 36 s closing, 10 s delay, variants per site check */
void lg_sim_init(lg_sim_t *s, const lg_sim_config_t *cfg, int32_t position_permille, uint32_t now_ms);  /* 0 closed */
void lg_sim_set_sbs(lg_sim_t *s, bool closed, uint32_t now_ms);   /* relay or remote or wall button */
void lg_sim_obstacle(lg_sim_t *s, uint32_t now_ms);
void lg_sim_set_photocell(lg_sim_t *s, bool blocked, uint32_t now_ms);
void lg_sim_set_stop_input(lg_sim_t *s, bool active, uint32_t now_ms);
void lg_sim_set_power(lg_sim_t *s, bool on, uint32_t now_ms);
void lg_sim_set_reed_fault(lg_sim_t *s, lg_reed_fault_t fault);
void lg_sim_tick(lg_sim_t *s, uint32_t now_ms);
bool lg_sim_reed_closed(const lg_sim_t *s);  bool lg_sim_reed_open(const lg_sim_t *s);
int32_t lg_sim_position_permille(const lg_sim_t *s);
bool lg_sim_moving(const lg_sim_t *s);         /* includes the pre-move delay and the pause before a reversal */
typedef struct lg_sim_oracle { uint32_t closures, last_closure_ms, longest_closure_ms, pulses_while_moving;
                               bool closure_over_1500_seen; } lg_sim_oracle_t;
lg_sim_oracle_t lg_sim_oracle(const lg_sim_t *s);
```

- [ ] **Step 1: Тесты** `test_lg_sim.c` против фактов инструкции (спецификация, «Привод Alutech Levigato LG-800»): `test_sbs_sequence_open_stop_close_stop`; `test_pre_move_delay_holds_position`; `test_obstacle_on_opening_stops`; `test_obstacle_on_closing_stops_then_fully_opens` (пауза `reverse_pause_ms`, задержка перед возвратом по `delay_before_reverse`); `test_photocell_on_closing_reverses_only_when_closing`; `test_stop_input_stops_and_prevents_start`; `test_autoclose_after_pause`; `test_power_off_stops_and_power_up_first_step_follows_variant`; `test_reeds_follow_zones_and_soft_stop`; `test_reed_faults`; `test_oracle_closure_lengths_and_1500_flag`; `test_oracle_counts_pulses_into_a_moving_drive`; `test_each_unknown_variant_changes_behaviour_as_named` (по варианту на значение каждого перечисления).
- [ ] **Step 2:** `ctest -R test_lg_sim`: FAIL.
- [ ] **Step 3: Реализация** `lg_sim.c`; `lg_core/CMakeLists.txt` по образцу удалённого `nice_core` (`INCLUDE_DIRS "include"`).
- [ ] **Step 4:** `ctest` всех тестов: PASS.
- [ ] **Step 5: Коммит** `feat: model the Alutech LG-800 drive`.

### Task 10: Замкнутый контур `test_round_trip` (шаг 2)

**Навыки:** `superpowers:test-driven-development`, `robotics-testing`, `cpp-coding-standards`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Test: `firmware/test_host/test_round_trip.c`; Modify: `firmware/test_host/CMakeLists.txt` (`reed_filter.c door_model.c gate_controller.c gate_status.c gate_view.c gate_settings.c pulse_spacing.c lg_sim.c`)

**Interfaces:**
- Consumes: все модули Task 3-9. Контур по 10 мс: `lg_sim` → `reed_filter` ×2 → `door_model` → `gate_controller` → импульс: `pulse_spacing`, затем SBS `lg_sim` замкнут на `GATE_PULSE_MS` и `door_model_on_pulse` в том же шаге → `gate_status_make` → `gate_view_update`.

- [ ] **Step 1: Тесты.** Сценарии стенда 1-12 по одному тесту (`test_scenario_01_commands_from_end_positions` … `test_scenario_12_both_reeds_and_cut_line`) с ожидаемым итогом и счётом замыканий из спецификации. `test_random_sequences_hold_invariants`: зерно `0x5EED0001`, команды Home, невидимые нажатия, препятствия, фотоэлемент, перезагрузки устройства (новая инициализация всех модулей `gate_core`) и привода, все варианты `lg_sim`, сетка настроек D ∈ {0, 5, 10} с, T ∈ {5, 30, 90} с, ход `lg_sim` ×0,8, ×1,0 и ×1,2 от настройки. Весь файл с `t0 = 0` и `t0 = UINT32_MAX - 3000`. После каждого шага проверяются инварианты 1-9 из раздела «Тесты на компьютере» спецификации, дословно, с двумя уточнениями: инвариант 8: замыкание SBS не длиннее `GATE_PULSE_MS + GATE_STEP_MS`; инвариант 7, как и инвариант 1, проверяется в последовательностях без невидимых нажатий (вопрос 1 к спецификации). Неисправности герконов в случайные последовательности не входят (как в списке спецификации), они проверяются сценарием 12. Нарушение печатает зерно, номер последовательности и шаг.
- [ ] **Step 2:** `ctest -R test_round_trip`: падает только там, где модули расходятся со спецификацией; каждое расхождение исправляется в модуле с новым тестом в его файле (`superpowers:systematic-debugging`).
- [ ] **Step 3:** `ctest` всех тестов: PASS; время прогона `test_round_trip` записать в коммит.
- [ ] **Step 4: Коммит** `test: run the closed loop with invariants over a settings grid`.

### Task 11: Прошивка: герконы и задача ворот (шаг 3)

**Навыки:** `esp32-firmware-engineer`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/main/reed_in.h/.cpp`, `firmware/main/event_store.h/.cpp`
- Modify: `firmware/main/board_config.h`, `gate_task.h/.cpp`, `app_main.cpp`, `sim_console.h/.cpp`, `firmware/main/CMakeLists.txt` (`event_store.cpp` в общий список `srcs`, строки 1-6, для всех сборок; строки 11 и 15: `flash_in.cpp` → `reed_in.cpp`), `firmware/components/gate_core/CMakeLists.txt` (все модули `gate_core`)

**Interfaces:**
- Consumes: Task 3-8.
- Produces:

```cpp
// board_config.h: reed_closed_pin GPIO21 (C6) / GPIO4 (S3), reed_open_pin GPIO22 / GPIO5; flash_pin removed
struct reed_levels { bool closed_active; bool open_active; };  // true: magnet near, input low
[[nodiscard]] esp_err_t reed_in_init();                          // inputs, no pulls, no interrupts
[[nodiscard]] reed_levels reed_in_read();
void event_store_add(event_kind_t kind, int32_t data);           // any task; stamped with clock_ms()
size_t event_store_read(uint32_t from, event_rec_t *out, size_t max, uint32_t *first, uint32_t *next);
inline constexpr unsigned gate_task_priority = 10;
using gate_state_listener = void (*)(const gate_status_t &status);
[[nodiscard]] esp_err_t gate_task_start(gate_state_listener on_change, const gate_settings_t &settings);
[[nodiscard]] bool gate_task_command(gate_cmd_t cmd);   // false when the last published state is FAULT or the queue is full
[[nodiscard]] gate_status_t gate_task_status();
void gate_task_set_settings(const gate_settings_t &settings);   // from the next motion
[[nodiscard]] web_gate_t gate_task_page_snapshot();               // under the status lock
void sim_console_report(const gate_status_t &status);
```

- Шаг задачи: `reed_in_read` → два `reed_filter_sample` → при обоих известных `door_model_on_reeds` → `door_model_tick` → команды → `gate_controller_step` → при `true` `door_model_on_pulse`, затем новый `door_model_snapshot` → `gate_status_make` → публикация (так `OPENING` публикуется в том же шаге, что и импульс). События: смены отфильтрованных уровней; команды; конец команды с ошибкой, когда после шага `busy` ложно, а до шага было истинно или в этом шаге взята команда (команда, выполненная без импульса, тоже пишется); `EVENT_PULSE` с 1 на принятый импульс и с 0 один раз на серию отказов (до следующего принятого импульса или новой команды), а не на каждый повтор раз в 10 мс; вход и выход из `FAULT`; отклонения через `reed_glitch_add` только при `door_snapshot_at_rest`; ход дольше настройки при росте `travels`. Консоль `GATE_SIM`: новая команда `reeds` печатает сырые и отфильтрованные уровни и `settled` из `gate_task_page_snapshot`; `status` печатает `gate_status_t`; `hang` и `restart` остаются. До Task 14 `app_main` передаёт `gate_settings_defaults`.

- [ ] **Step 1:** сборка консоли без Matter (таблица «Команды»): проходит без предупреждений; рабочая сборка C6 и S3 пока не собирается (Task 12).
- [ ] **Step 2 (железо, XIAO ESP32-C6 по USB):** прошить консольную сборку. Перемычкой D3 на GND: `status` даёт `CLOSED`, через 3 с `reeds` показывает `settled=1`; перемычка снята (уход с «закрыто» без импульса): `OPENING`, через 97 с `PARTIAL`; старт платы без перемычек: `MOVING`, через 97 с `PARTIAL`; D3 и D4 на GND дольше 1 с: `FAULT`, `open` отклоняется с сообщением, светодиод быстро мигает; `reeds` показывает уровни. `open` из установившегося `CLOSED` даёт один импульс (щелчок реле). Записать в `docs/bringup-log.md`.
- [ ] **Step 3: Коммит** `feat: read the reed switches in the gate task`.

### Task 12: Отображение в Matter и выбор антенны (шаг 3)

**Навыки:** `esp32-firmware-engineer`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Modify: `firmware/main/matter_app.h/.cpp`, `app_main.cpp:48-57, 108`, `firmware/main/Kconfig.projbuild`, `firmware/units/unit.defaults.example`, `firmware/main/CMakeLists.txt:25-28` (`esp_wifi` в REQUIRES по `GATE_WITH_MATTER`)

**Interfaces:**
- Consumes: `gate_view_*` (Task 7), `gate_task_*`, `event_store_add` (Task 11).
- Produces:

```cpp
void matter_app_publish(const gate_status_t &status);    // matches gate_state_listener
[[nodiscard]] bool matter_app_is_wifi_connected();       // for the page status and the Wi-Fi log events
// Kconfig: GATE_EXTERNAL_ANTENNA (bool, default n): RF switch power pin low, select pin high.
// Set only in units/<unit>.defaults of a unit with an antenna on U.FL (site Wi-Fi worse than -70 dBm).
```

- `show()` каждого типа строится только на функциях `gate_view`: Closure (null в `UNKNOWN` и `FAULT`, `kPartiallyOpened` между герконами, цель по `gate_view_closure_target`, `kInternalInterference` для отказа датчиков); Window Covering (сначала цель, потом положение, `gate_view_wc_operation`, `SafetyStatus` с `kHardwareFailure` для отказа датчиков); Door Lock (LockState null через атрибут в `FAULT`, `kLockJammed` на каждую новую ошибку). На `kWiFiConnectivityChange` событие пишется только при смене состояния после первого подключения: `EVENT_WIFI_LOST` с данными 0, `EVENT_WIFI_BACK` с уровнем сигнала из `esp_wifi_sta_get_ap_info` (0, если он не прочитался); старт без сети события не даёт.

- [ ] **Step 1:** рабочие сборки C6 для трёх типов и S3 для Closure: проходят. Записать размер образа C6 Closure из вывода сборки.
- [ ] **Step 2 (железо, C6, рабочая сборка с перемычками на D3, D4):** добавить в Home на iPhone владельца (владелец); перемычка D3: «закрыто»; снять: «приоткрыто» без ложного «закрыто»; D3 и D4: неисправность; «открыть» в неисправности: Home сообщает об ошибке, импульса нет. Полный выбор типа в Task 18.
- [ ] **Step 3: Коммит** `feat: show the door model in Matter and select the antenna`.

### Task 13: Демо-сборка на `lg_sim` (шаг 3)

**Навыки:** `esp32-firmware-engineer`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Modify: `firmware/main/demo_gate.h/.cpp`, `firmware/main/CMakeLists.txt` (`lg_core` в REQUIRES по `GATE_WITH_MATTER`, где до Task 2 стоял `nice_core`; в `GATE_DEMO` `demo_gate.cpp` вместо `reed_in.cpp` и `relay_out.cpp`), `firmware/sdkconfig.demo`

**Interfaces:**
- Consumes: `lg_sim` (Task 9), интерфейсы `reed_in.h` и `relay_out.h`.
- Produces:

```cpp
void demo_gate_press_wall_button();                 // short BOOT press
void demo_gate_obstacle();
void demo_gate_set_photocell(bool blocked);
void demo_gate_set_stop_input(bool active);
void demo_gate_set_reed_fault(lg_reed_fault_t fault);
[[nodiscard]] web_demo_t demo_gate_state();
```

- Модель с `open_ms` 15000, `close_ms` 15000, `delay_ms` 2000; `app_main` в демо передаёт `gate_settings_demo_defaults` (окно 45 с); с Task 14 значения по умолчанию демо даёт `settings_store`.

- [ ] **Step 1:** демо-сборки C6 для трёх типов: проходят.
- [ ] **Step 2 (железо, C6, демо Closure с `sdkconfig.debug`):** короткое нажатие BOOT: журнал USB показывает `OPENING`, затем `OPEN` через 15-17 с; ещё нажатие: `CLOSING`, `CLOSED`.
- [ ] **Step 3: Коммит** `feat: run the demo build on the LG-800 model`.

### Task 14: Настройки в NVS (шаг 4)

**Навыки:** `esp32-firmware-engineer`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/main/settings_store.h/.cpp`
- Modify: `firmware/main/Kconfig.projbuild`, `firmware/units/unit.defaults.example`, `firmware/sdkconfig.matter:19-20` (OTA Requestor выключен; комментарий ссылается на раздел «Вне рамок» новой спецификации), `firmware/main/CMakeLists.txt` (`settings_store.cpp` в общий список `srcs`; `esp_netif` в REQUIRES по `GATE_WITH_MATTER` для имени в сети), `app_main.cpp`
- Образец: `../toggle-gate/firmware/main/settings_store.cpp:17-78`, `app_main.cpp:65-105` (только чтение)

**Interfaces:**
- Consumes: `gate_settings_*` (Task 4), `gate_task_set_settings`, `event_store_add` (Task 11).
- Produces:

```cpp
// NVS "gate_settings"/"v1". When the blob is missing, of another size or fails gate_settings_validate:
// gate_settings_demo_defaults under CONFIG_GATE_DEMO, else gate_settings_defaults, and EVENT_SETTINGS_DEFAULTED.
// Also counts the boot and stores it with esp_reset_reason() in NVS "gate_boot"; logs the boot number with ESP_LOGW.
[[nodiscard]] esp_err_t settings_store_init();
void settings_store_get(gate_settings_t *out);
void settings_store_defaults(gate_settings_t *out);     // the defaults of this build, for /api/settings
[[nodiscard]] esp_err_t settings_store_set(const gate_settings_t *s);   // ESP_ERR_INVALID_ARG if invalid
[[nodiscard]] uint32_t settings_store_boot_count();
[[nodiscard]] int32_t settings_store_reset_reason();     // as stored for this boot
// Kconfig: GATE_WEB_PASSWORD (string, "", page off while empty), GATE_DEVICE_NAME (string, "gate")
```

- `app_main` после `init_nvs`: сначала `event_store_add(EVENT_BOOT, esp_reset_reason())`, потом `settings_store_init` (так `EVENT_SETTINGS_DEFAULTED` идёт после записи о старте), `gate_task_start` с `settings_store_get` во всех сборках; имя в сети `CONFIG_GATE_DEVICE_NAME` после запуска Matter, как `apply_device_name` в `../toggle-gate`. Сброс Matter (BOOT 5 с) настройки не стирает: своё пространство NVS.

- [ ] **Step 1:** все сборки из таблицы «Команды» проходят.
- [ ] **Step 2 (владелец):** добавить `CONFIG_GATE_WEB_PASSWORD` и `CONFIG_GATE_DEVICE_NAME` в `units/gate-c6.defaults` и `units/bench-s3.defaults`; исполнитель эти файлы не открывает.
- [ ] **Step 3 (железо, C6, консольная сборка; обе записи идут через `ESP_LOGW`, видны при уровне журнала `WARN` из `sdkconfig.defaults:12`):** первый старт после `erase-flash` пишет в журнал USB, что взяты настройки по умолчанию, и номер старта 1; после перезагрузки номер 2, а записи о настройках по умолчанию нет. Сохранение настроек проверяется через страницу в Task 15.
- [ ] **Step 4: Коммит** `feat: store settings and the boot count in NVS`.

### Task 15: Запросы страницы `web_ui` (шаг 4)

**Навыки:** `esp32-firmware-engineer`, `security-best-practices`, `cpp-coding-standards`, `modern-cpp`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/main/web_ui.h/.cpp`
- Modify: `firmware/main/CMakeLists.txt` (`web_ui.cpp` в ветке с Matter; `esp_http_server esp_app_format mbedtls` в REQUIRES по `GATE_WITH_MATTER`, `esp_netif` там уже с Task 14), `app_main.cpp`
- Образец: `../toggle-gate/firmware/main/web_ui.cpp` (только чтение)

**Interfaces:**
- Consumes: Task 8, 11-14.
- Produces: `[[nodiscard]] esp_err_t web_ui_start();` (пустой пароль: страница выключена, `ESP_OK`).

| Метод, путь | Ответ | Ошибки |
|---|---|---|
| GET `/api/status` | `web_json_status` | `401` |
| GET `/api/settings` | `web_json_settings` с `settings_store_get` и `settings_store_defaults` | `401` |
| POST `/api/settings` | `ok`; затем `settings_store_set`, `gate_task_set_settings`, событие на каждое изменённое поле | `400`, `500` |
| GET `/api/log?from=N` | `web_json_log`, до 20 записей | `401` |
| POST `/api/demo/*` | `ok` в `GATE_DEMO`: `obstacle`, `photocell-on`, `photocell-off`, `stop-on`, `stop-off`, `fault-both`, `fault-cut`, `fault-off` | `404` после проверки пароля в других сборках |

- Путь `GET /` со сжатой страницей добавляет Task 16 вместе со страницей и её сборкой: без них символы `_binary_web_ui_page_html_gz_*` не компонуются.
- Берётся из `../toggle-gate`: Basic с проверкой за постоянное время и задержкой 500 мс, обязательный заголовок (здесь `X-Gate-Request`), realm `Gate controller`, страница выключена без пароля, `log_if_failed` в `app_main` (ошибка страницы не останавливает ворота). Загрузки прошивки и её путей нет. Сервер: стек 8192, 3 сокета, `uri_match_fn = httpd_uri_match_wildcard`, `task_priority` 5 и `static_assert` меньше `gate_task_priority`. Все ответы в буфере `WEB_JSON_BYTES` на стеке; версия из `esp_app_get_description()->version`, `server_stack_free` из `uxTaskGetStackHighWaterMark` и уровень Wi-Fi из `esp_wifi_sta_get_ap_info` в `/api/status`.

- [ ] **Step 1:** рабочие и демо-сборки C6 проходят.
- [ ] **Step 2 (железо, C6 в Home, тот же компьютер в домашней сети; `GATE_PW` задаёт владелец, команды его не печатают):** `curl -s -o /dev/null -w "%{http_code}" http://IP/api/status` даёт `401`; с `-u admin:"$GATE_PW"` даёт `200` и JSON; POST `/api/settings` без заголовка `403`; с заголовком и `open_s=4&close_s=30&delay_s=10` `400`; верная форма `ok`, GET `/api/settings` показывает новое окно; после выключения питания настройки те же; `/api/log?from=0` содержит события; POST `/api/firmware` даёт `404`. Результаты в `docs/bringup-log.md`.
- [ ] **Step 3: Коммит** `feat: serve the device page API with a password`.

### Task 16: Страница `web_ui_page.html` (шаг 4)

**Навыки:** `modern-javascript-patterns`, `responsive-design`, `security-best-practices`, `esp32-firmware-engineer`, `python-anti-patterns`, `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `firmware/main/web_ui_page.html`, `firmware/main/gzip_file.py` (копия из `../toggle-gate`)
- Modify: `firmware/main/CMakeLists.txt` (после `idf_component_register`, под `GATE_WITH_MATTER`: `add_custom_command` и `target_add_binary_data(${COMPONENT_LIB} … BINARY)`, как `../toggle-gate/firmware/main/CMakeLists.txt:28-38`), `firmware/main/web_ui.cpp` (путь `GET /`: сжатая страница, `Content-Encoding: gzip`, `X-Frame-Options: DENY`, пароль как у остальных путей)

**Interfaces:**
- Consumes: ответы и ключи Task 8, пути Task 15.

- Разделы по спецификации («Что на странице»): состояние с ошибкой словами, герконы, замеры, журнал (время от старта пересчитано в часы браузера, названия видов, ошибок и причин сброса словами на странице, ключи по числам `event_kind_t`), настройки с окнами из ответа и кнопкой «по умолчанию» (берёт `defaults` из ответа), версия прошивки. Выбора файла прошивки и ожидания перезапуска нет. Демо-управление только при `demo != null`. Кнопок «открыть» и «закрыть» нет. Весь текст из устройства выводится через `textContent`. Язык русский.

- [ ] **Step 1:** рабочая и демо-сборки C6 проходят; размер сжатой страницы из `build-c6-matter/esp-idf/main/web_ui_page.html.gz` записать.
- [ ] **Step 2 (железо, браузер на ноутбуке и на телефоне):** страница просит пароль; состояние и уровни меняются раз в секунду при снятии и установке перемычек; журнал дописывается без повторов; сохранение настроек меняет окна; «по умолчанию» заполняет форму; после перезагрузки платы страница снова отвечает и журнал начинается со старта; в демо-сборке кнопки модели вызывают препятствие и неисправность. Снимки экрана владельцу.
- [ ] **Step 3: Коммит** `feat: add the device page`.

### Task 17: Размер прошивки и память на C6 (шаг 4)

**Навыки:** `esp32-firmware-engineer`, `technical-writing`, `superpowers:verification-before-completion`.

**Files:**
- Modify: `docs/bringup-log.md` (таблица «Размер и память»)

- [ ] **Step 1:** рабочие сборки C6 трёх типов: `stat -f%z build-c6-matter/gate_controller.bin` и для двух других каталогов не больше 1827840.
- [ ] **Step 2 (железо, C6, рабочая сборка):** добавление в Home, открытая страница, частый опрос журнала (две вкладки); затем `heap_min` и `stack_free` из `/api/status`. Условие: `heap_min` не меньше 20480.
- [ ] **Step 3:** записать размеры, свободное место в `ota_0`, `heap_min`, `stack_free`. Если образ больше порога: сжать страницу и выключить ненужное в HTTP-сервере; если и так больше, по спецификации («Размер прошивки и память», п. 2) `ota_0` и `ota_1` в `partitions.csv` заменяются одним `factory` со смещением 0x20000 и размером 0x3DA000, остальные строки без изменений, плата прошивается по USB целиком; показать владельцу до коммита. Если куча меньше 20 КиБ: один сокет и меньший стек сервера, повторить замер.
- [ ] **Step 4: Коммит** `docs: record the C6 image size and heap`.

### Task 18: Проверка в Home (шаг 5)

**Навыки:** `technical-writing`, `reviewing-technical-prose`, `humanize` (ru), `esp32-firmware-engineer`.

**Files:**
- Modify: `docs/home-check.md` (переписать), `docs/bringup-log.md`; после проверки спецификация, раздел «Устройство в Matter» (с согласия владельца)

- [ ] **Step 1: `docs/home-check.md`.** XIAO ESP32-C6, `units/gate-c6.defaults` с паролем страницы (подготовка), демо-сборки трёх типов по таблице «Команды», последовательность LG, неисправность и препятствие с демо-страницы. Таблица результатов с новыми строками: «как Home показывает приоткрытые ворота», «движение без направления», «неисправность датчиков». Без Nice и S3.
- [ ] **Step 2: Коммит** `docs: rewrite the Home check for the XIAO ESP32-C6 demo`.
- [ ] **Step 3 (владелец, iPhone):** по `docs/home-check.md` каждый кандидат по порядку: плитка, команды, «стена» (BOOT), приоткрытые ворота, движение без направления, препятствие, неисправность. Исполнитель готовит сборки и прошивает. Шаг закрыт заполненной таблицей.
- [ ] **Step 4:** выбрать первый кандидат, у которого работают команды, статус, ошибка и неисправность; записать в спецификацию и `docs/bringup-log.md`. Если ни один не подходит, работа останавливается до решения владельца.
- [ ] **Step 5: Коммит** `docs: record the Matter device type chosen on iOS 27`.

### Task 19: Имитатор на `lg_sim` и схема стенда (шаг 6)

**Навыки:** `superpowers:test-driven-development`, `esp32-firmware-engineer`, `cpp-coding-standards`, `modern-cpp`, `robotics-testing`, `technical-writing`, `humanize` (ru), `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `emulator/main/sbs_input.c` (вместо `pp_input.c`), `emulator/main/reed_out.c`
- Modify: `emulator/main/app_main.c`, `emu_console.c`, `emu_logic.h/.c`, `emu_board.h`, `emulator/main/CMakeLists.txt`, `firmware/test_host/test_emu_logic.c`, `docs/wiring.md` (разделы 1-3 переписать; раздел 5 под LG: `:179`, `:203`, а в п. 5.5 `pp_closure_ms` (`:209`) и `PP`, `pp_closures`, `pp_edges`, `pp_glitches` (`:215`) на SBS и счётчики консоли имитатора; раздел 4 в Task 20)

**Interfaces:**
- Consumes: `lg_sim` (Task 9).
- Produces: выводы имитатора `EMU_PIN_SBS 27`, `EMU_PIN_REED_CLOSED 26`, `EMU_PIN_REED_OPEN 32`, `EMU_PIN_OBSTACLE 25`, `EMU_PIN_PHOTOCELL 33`. Разбор консоли в `emu_logic`:

```c
bool emu_parse_times(const char *open_s, const char *close_s, const char *delay_s, lg_sim_config_t *cfg);  /* 5..90, 5..90, 0..10 */
bool emu_parse_autoclose(const char *seconds, lg_sim_config_t *cfg);   /* 0..99 */
bool emu_parse_variant(const char *name, const char *value, lg_sim_config_t *cfg);
bool emu_parse_reed_fault(const char *name, lg_reed_fault_t *out);    /* none, both, closed-stuck, closed-cut, open-cut */
```

- Консоль: `status` (состояние, положение, `sbs_closures`, `sbs_edges`, `sbs_glitches`, длина последнего и самого длинного замыкания, флаг больше 1,5 с, импульсы в движущийся привод), `times`, `autoclose`, `variant`, `stop on|off`, `power on|off`, `fault`. Каждое замыкание SBS печатается строкой `sbs_closure_ms=<n>`.

- [ ] **Step 1: Тесты** в `test_emu_logic.c`: `test_times_accepts_bounds_and_rejects_past_them`, `test_autoclose_bounds`, `test_variant_names_and_values`, `test_reed_fault_names`; на ошибке `cfg` не меняется. `ctest`: FAIL, затем реализация, затем PASS.
- [ ] **Step 2:** `cd emulator && idf.py set-target esp32 build`: проходит.
- [ ] **Step 3: `docs/wiring.md`.** Раздел 1 выводы по таблице спецификации; 2-3 схема и таблицы стенда (выход геркона имитатора: GPIO → 470 Ом → светодиод PC817 → GND, 100 кОм от GPIO на землю; коллектор на клемму «+» входа устройства, эмиттер на «−»; вход SBS имитатора с подтяжкой 10 кОм); 5: COM на GND привода, NO на SBS, причина предела 1,5 с для LG. `reviewing-technical-prose`, `humanize` (ru).
- [ ] **Step 4: Коммит** `feat: drive the bench emulator with the LG-800 model`.

### Task 20: Плата устройства: раскладка, пайка, проверка; сборка стенда (шаг 6)

**Навыки:** `find-skills` (разводка монтажных плат), `esp32-firmware-engineer`, `technical-writing`, `reviewing-technical-prose`, `humanize` (ru).

**Files:**
- Create: `docs/device-board.svg`
- Modify: `docs/wiring.md` (раздел 4 «Вход геркона и плата устройства»), `docs/bringup-log.md`

**Interfaces:**
- Consumes: схема входа из спецификации («Вход геркона»), реле из `docs/wiring.md` раздел 5, выводы из Global Constraints.
- Produces: цепи платы: `3V3`, `GND`, `5V`, `D1`, `D3`, `D4`, «+ ЗАКРЫТО», «+ ОТКРЫТО», «РЕЛЕ COM», «РЕЛЕ NO»; по ним собирается плата (здесь) и считаются оболочки корпуса (Task 23).

- [ ] **Step 1: `docs/device-board.svg`.** Монтажная плата 5×7 см в масштабе, отверстия сеткой 2,54 мм с подписями столбцов (буквы) и строк (числа); число отверстий по краям сверить с купленной платой (типично 18 × 24, оценка). Два вида: сверху (детали) и снизу, зеркально (перемычки припоем и проводом). На виде сверху: XIAO (14 выводов, USB-C к краю платы, светодиод и BOOT не закрыты), R1 и R2 на каждый вход, C1 (выводы через одно отверстие, 5,08 мм) у вывода D3 и у вывода D4, 10 кОм от D1 на GND, три пары KF301 по одному краю (ножки через одно отверстие), подписи «ЗАКРЫТО», «ОТКРЫТО», «РЕЛЕ» у клемм, точки выхода проводов к модулю реле (`D1` → IN, `5V` → VCC, `GND` → GND) и от «РЕЛЕ» к COM и NO модуля. Каждая цепь своим цветом; каждое соединение на виде снизу проходит по отверстиям, названным в таблице.
- [ ] **Step 2: `docs/wiring.md`, раздел 4.** Расчёт входа из спецификации (R1 10 кОм, R2 22 кОм, C1 1 мкФ 63 В плёночный CBB; годится керамика X7R от 10 В, не Y5V); таблица цепей «цепь → отверстия»; ссылка на `docs/device-board.svg`. Порядок пайки и проверки:
  1. Резисторы, затем C1, затем перемычки снизу; после каждой детали осмотр на мостики припоя.
  2. До XIAO (её входы и конденсаторы иначе стоят параллельно резисторам и искажают замер): сопротивления по отверстиям из таблицы: «+» «ЗАКРЫТО» до отверстия `3V3` около 10 кОм, до отверстия `D3` около 22 кОм; то же «ОТКРЫТО» и `D4`; от отверстия `D1` до `GND` около 10 кОм; `3V3`, `GND`, `D1`, `D3`, `D4` попарно без замыкания.
  3. XIAO, затем клеммы KF301 последними (самые высокие); осмотр на мостики.
  4. Мультиметр до первого включения, XIAO без USB: прозвонка каждой цепи из таблицы от конца до конца, «−» каждой клеммы геркона звонится с `GND`; нет замыкания `3V3` и `GND`, `5V` и `GND`, `5V` и `3V3`, `D1`, `D3`, `D4` между собой и на `GND`; «РЕЛЕ COM» и «РЕЛЕ NO» между собой при выключенном реле и ни на одну цепь платы (сухой контакт).
  5. Первое включение от USB: на `3V3` 3,2-3,4 В; без геркона `D3` и `D4` около 3,3 В; перемычка на клеммах «ЗАКРЫТО» даёт на `D3` меньше 0,3 В.
  `reviewing-technical-prose`, `humanize` (ru).
- [ ] **Step 3:** показать владельцу рисунок и раздел 4 до пайки; шаг закрыт, когда владелец подтвердил, что по ним можно паять.
- [ ] **Step 4: Коммит** `docs: draw the device board and its solder and test steps`.
- [ ] **Step 5 (владелец, железо, когда пришли монтажные платы, KF301 и плёночные конденсаторы):** спаять плату по рисунку и порядку, пройти проверку мультиметром до включения; затем собрать стенд по `docs/wiring.md` (выходы PC817 имитатора на клеммы «ЗАКРЫТО» и «ОТКРЫТО», реле на SBS имитатора). Проверить: D3 около 0 В при включённом выходе имитатора и около 3,3 В при выключенном; то же D4. Результаты и замеры записать в `docs/bringup-log.md`, коммит `docs: record the device board checks`.

### Task 21: Сценарии стенда 1-13 и 15 (шаг 6)

**Навыки:** `robotics-testing`, `esp32-firmware-engineer`, `superpowers:systematic-debugging`, `technical-writing`.

**Files:**
- Modify: `docs/bringup-log.md`

- [ ] **Step 1 (владелец и исполнитель, стенд на XIAO ESP32-C6, рабочая сборка выбранного типа):** сценарии 1-12 и 15 из спецификации («Стенд»), по каждому ожидаемый итог из спецификации, счёт `sbs_closure_ms` имитатора и снимок Home. Сценарий 13 на консольной сборке: `sbs_closure_ms` 450-550; `hang` не дольше 1500; сброс в середине импульса, 20 циклов питания, прошивка по USB: ни одного замыкания; пороги IN модуля по `docs/wiring.md` п. 5.5.
- [ ] **Step 2:** каждый сценарий записан в таблицу `docs/bringup-log.md`: как проверено, итог, замыкания. Расхождение разбирается (`superpowers:systematic-debugging`), исправление получает тест в своём модуле и свою задачу-коммит до повтора сценария.
- [ ] **Step 3: Коммит** `docs: record the bench scenarios on the XIAO ESP32-C6`.

### Task 22: Сценарий стенда 14: страница (шаг 6)

**Навыки:** `robotics-testing`, `esp32-firmware-engineer`, `security-best-practices`, `technical-writing`.

**Files:**
- Modify: `docs/bringup-log.md`

- [ ] **Step 1 (стенд, C6):** пункты сценария 14 спецификации, которые остаются без загрузки прошивки: без пароля и с неверным паролем отказ; настройки сохраняются, переживают выключение питания и меняют окна, видные на странице, неверные значения отклоняются; журнал показывает события сценариев 1-13; прошивка по USB поверх рабочей по разделу «Обновление прошивки» спецификации (`PROJECT_VER` поднят, `flash` без `erase-flash`): устройство само возвращается в Home без нового добавления, настройки сохранены, на странице новая версия, импульсов нет (`sbs_closure_ms` не печатается).
- [ ] **Step 2:** записать итог каждого пункта и `heap_min` после всего.
- [ ] **Step 3: Коммит** `docs: record the device page checks on the bench`.

### Task 23: Корпус (шаг 7)

**Указания владельца (2026-12-04), обязательны:**
- Модель корпуса делается навыком `cad` целиком: build123d, его просмотрщик и его проверка на печать (владелец 2026-12-04: «можешь и проектировать через него»). Интерфейсы ниже, написанные под CadQuery (`cq.Workplane`), переводятся на build123d в начале задачи с теми же функциями, константами и тестами pytest; `requirements.txt` по навыку `cad`.
- В начале задачи найти и загрузить навыки для проектирования корпусов под 3D-печать (`find-skills`: корпуса электроники, CadQuery, допуски FDM-печати); если навыка нет, опираться на руководства производителей и проверенные гайды (допуски посадок, толщина стенок, стойки, защёлки, вводы), источники записать в `dimensions.md`.
- Размеры каждой детали сверить по чертежу производителя и по линейке, когда детали придут; модель и `dimensions.md` до печати отдать на независимую проверку Gemini (`second-opinion`, agy, только чтение), замечания сверить с источниками.
- Тепло: посчитать нагрев внутри корпуса (катушка реле около 0,36 Вт, XIAO, адаптер снаружи) при +50 °C в гараже и решить, нужны ли вентиляционные щели, термопрокладка или теплоотвод; решение с расчётом записать в `dimensions.md` и README.
- Провода внутри: раскладка по руководствам (длины с запасом, радиус изгиба, крепление стяжками, разведение слаботочных линий герконов и линии реле, без натяжения на клеммах и разъёме USB-C); раскладка входит в модель как оболочки проводов и проверяется тестами.
- Готовую модель опубликовать владельцу как артефакт с 3D-просмотром (сборка, основание, крышка), как страница `virtual/3d-layout.html` в `../toggle-gate`.

**Навыки:** `superpowers:test-driven-development`, `python-testing-patterns`, `python-anti-patterns`, `technical-writing`, `humanize` (ru), `simplify`, `superpowers:verification-before-completion`.

**Files:**
- Create: `enclosure/enclosure.py`, `enclosure/test_enclosure.py`, `enclosure/dimensions.md`, `enclosure/requirements.txt` (`cadquery==2.8.0`, `pytest==9.2.0`)
- Modify: `README.md` (раздел «Корпус»)
- Образец: `../toggle-gate/enclosure/` (только чтение)

**Interfaces:**
- Produces в `enclosure.py`: константы размеров деталей в начале файла; `PRINT_LIMIT_MM = 170.0`; `build_base()`, `build_lid()`, `component_envelopes() -> dict[str, cq.Workplane]` (плата устройства 70 × 50 мм по `docs/device-board.svg`: XIAO, штекер USB-C, C1, три пары KF301, выводы и припой снизу, модуль реле, провода между ними; внешняя антенна с кабелем отдельной оболочкой под флагом `EXTERNAL_ANTENNA`, по умолчанию `False`), `cable_entries() -> dict[str, Entry]` (три кабеля и USB, снизу; у ввода USB разгрузка кабеля), `tie_anchors() -> dict[str, Box]` (крепление стяжкой внутри у каждого ввода), `led_window()`, `boot_hole()`, `sticker_pad()` с `MIN_STICKER_MM`, `antenna_zone()`, `back_tape_area_mm2()`, `MIN_TAPE_AREA_MM2`, `screw_holes()` (два, в задней стенке), `drain_opening()` (щель или отверстие внизу); запуск файла пишет `out/base.stl`, `out/lid.stl`, `out/base.step`, `out/lid.step`, `out/assembly.step` (каталог в `.gitignore`).

- [ ] **Step 1: Тесты** в `test_enclosure.py`, по списку спецификации («Тесты модели»): `test_outer_size_within_agreed_limits`, `test_printed_part_fits_170_by_170`, `test_printed_part_is_one_valid_solid`, `test_lid_closes_without_colliding_with_base`, `test_component_fits_without_touching_plastic`, `test_components_do_not_collide`, `test_cable_entry_not_smaller_than_cable_with_margin`, `test_terminals_reachable_from_above_without_lid`, `test_led_window_above_led`, `test_boot_hole_above_button`, `test_back_tape_area_not_below_minimum`, `test_antenna_zone_is_clear` (зона встроенной антенны XIAO; с `EXTERNAL_ANTENNA` ещё и зона внешней), `test_terminal_labels_present` («ЗАКРЫТО», «ОТКРЫТО», «РЕЛЕ» рядом со своими KF301). Дальше по пунктам «Что внутри и снаружи» спецификации, которых нет в её списке тестов: `test_usb_entry_has_strain_relief` (рывок кабеля приходит на разгрузку, между ней и разъёмом XIAO свободная петля), `test_each_entry_has_a_tie_anchor_inside`, `test_sticker_pad_is_flat_and_large_enough`, `test_two_screw_holes_in_back_wall_clear_of_parts`, `test_drain_opening_at_the_lowest_point`.
- [ ] **Step 2:** `.venv/bin/pytest enclosure -v`: FAIL. **Step 3:** модель. **Step 4:** pytest PASS; `.venv/bin/python enclosure/enclosure.py` пишет пять файлов.
- [ ] **Step 5: `dimensions.md`.** Размер каждой детали с источником; монтажная плата 70 × 50 мм и шаг KF301 5,0 мм из описания лота; неизмеренные (модуль реле около 50 × 26 × 19 мм, XIAO с компонентами, светодиод и BOOT, высота KF301 и C1, толщина платы, внешняя антенна, диаметры кабелей 4-6 мм) помечены «оценка». README: PETG, ориентация на столе наружной стороной вниз, без поддержек, масса, порядок сборки, сопло 0,4 мм до подтверждения.
- [ ] **Step 6: Коммит** `feat: add the printed enclosure model`.
- [ ] **Step 7 (владелец, когда детали пришли):** размеры по линейке в `dimensions.md` и константы модели, тесты проходят, коммит `fix: size the enclosure from measured parts`. Сопло уточнить у хозяина ворот. Хозяин ворот печатает файлы из `out/`; плата собирается в корпус на стенде, крышка закрывается, светодиод виден, BOOT нажимается. Фото владельцу.

### Task 24: Комплект, наклейка, инструкция установщику, отправка (шаг 7)

**Навыки:** `technical-writing`, `reviewing-technical-prose`, `humanize` (ru), `esp32-firmware-engineer`, `superpowers:verification-before-completion`.

**Files:**
- Create: `docs/install.md`
- Modify: `README.md`, `docs/bringup-log.md`

- [ ] **Step 1: `docs/install.md`** по спецификации («Инструкция установщику», «Приёмка у ворот»): комплект (внешняя антенна только если куплена по замеру), инструменты, безопасность (вилка привода вынута), крепление на скотч (обезжирить, не ниже +10 °C, прижать 30 с), подключение, добавление в Home телефоном хозяина ворот, вход на страницу с паролем от владельца, зазор по живым уровням, ввод замеренных T и D, приёмка пп. 1-11, обновление прошивки по разделу «Обновление прошивки» спецификации (кто прошивает, отсоединение проводов с подписанных клемм, кабель ноутбука вместо адаптера, без `erase-flash`, проверка после). Каждый шаг кончается проверкой без приборов и списком «что прислать владельцу». Предупреждение: удержание BOOT 5 с убирает устройство из Home и стирает Wi-Fi, настройки времени хода сохраняются.
- [ ] **Step 2: README.** Сборки по таблице «Команды», подъём `PROJECT_VER` перед сборкой для ворот, страница, ссылка на обновление прошивки в `docs/install.md`, внешняя антенна только по замеру, корпус, ссылки на документы; без повторов из других документов.
- [ ] **Step 3: Проверка документов.** `git grep -n -i -E "nice|wokwi|a4988|stepper|17hs|flash_(in|decoder|timing|out)" -- . ':!docs/superpowers'` и `git grep -n -w FLASH -- . ':!docs/superpowers'`: пусто.
- [ ] **Step 4: Коммит** `docs: add the installer guide and the shipping steps`.
- [ ] **Step 5 (владелец):** пройти `docs/install.md` на стенде буквально по тексту; исправления текста отдельным коммитом. Удалить демо-устройство из Home. Наклейка: QR и цифровой код из `setup_code_print` консоли платы. Поднять `PROJECT_VER`, прошивка по USB с `erase-flash`: `idf.py -B build-c6-matter -p PORT erase-flash flash`. Комплект собирается по списку из `docs/install.md` (антенна только если куплена по замеру).

### Task 25: Установка и приёмка у ворот (шаг 8)

**Навыки:** `technical-writing`, `robotics-testing`, `esp32-firmware-engineer`, `superpowers:verification-before-completion`, `superpowers:finishing-a-development-branch`.

**Files:**
- Modify: `docs/bringup-log.md`, `shared/include/door_timing.h` (если замер требует), спецификация («Критерии готовности», «Неизвестные») с согласия владельца

- [ ] **Step 1 (установщик на месте, владелец по видеосвязи):** установка и приёмка по `docs/install.md`, пп. 1-11 приёмки спецификации. Шаг закрыт, когда каждый пункт отмечен с фото или снимком экрана.
- [ ] **Step 2:** если замер на странице (время от импульса до ухода с геркона минус D больше 2 с, или от геркона до остановки мотора плюс 1 с больше `DOOR_END_SETTLE_MS`) требует новых констант: изменить `door_timing.h` с источником, `ctest` всех тестов PASS, поднять `PROJECT_VER`, рабочая сборка; владелец прошивает устройство по USB по разделу «Обновление прошивки» спецификации (`idf.py -B build-c6-matter -p PORT flash`, без `erase-flash`), затем проверка оттуда же и приёмка пп. 2-5.
- [ ] **Step 3:** записать в `docs/bringup-log.md` и спецификацию: замеренные T_откр, T_закр, D, `DOOR_END_SETTLE_MS`, источник каждого значения, итог приёмки.
- [ ] **Step 4: Коммит** `docs: record the installation and acceptance`.
- [ ] **Step 5:** итоговое ревью ветки (`superpowers:requesting-code-review`, `code-review`, `second-opinion`), затем `superpowers:finishing-a-development-branch`.

## Вопросы к спецификации

Оба прежних вопроса закрыты правкой спецификации `996fd95`: в разделе «Корпус» одна плата устройства 5×7 см (XIAO, R1, R2, C1, клеммы KF301), антенна по умолчанию встроенная, место под внешнюю остаётся. План уже следует этому (Task 20, 23).

1. **Инвариант 7 `test_round_trip` при невидимых нажатиях.** Закрыт правкой спецификации `197cf19`: инвариант 7 проверяется в последовательностях без невидимых нажатий, как инвариант 1.

Решения плана там, где спецификация оставляет выбор исполнителю, записаны в задачах: начальное значение счётчика фильтра (середина, первый уровень через 150 мс, в пределах «до 300 мс»), коды и имена видов журнала, имена действий демо-страницы, `404` демо-путей после проверки пароля (так выполняются оба правила: «все пути требуют пароль» и «`404` в других сборках»), счёт номера старта в NVS в `settings_store`.
