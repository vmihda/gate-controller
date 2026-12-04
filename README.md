# Управление гаражными воротами Alutech LG-800 через Matter

Устройство на Seeed XIAO ESP32-C6 управляет приводом Alutech Levigato LG-800 через реле, подключённое к входу SBS, и определяет положение ворот по двум герконам: «закрыто» и «открыто». Приёмка идёт только на C6; XIAO ESP32-S3 запасная, прошивка под неё собирается. Привод на стенде заменяет имитатор на ESP32-WROOM-32 (`emulator/`).

## Сборка и прошивка

Собирается в каталоге `firmware`, в окружении `source ~/esp/esp-idf/export.sh && source ~/esp/esp-matter/export.sh`.

Код для добавления в Home у каждой платы свой. Скопируйте `firmware/units/unit.defaults.example` в `firmware/units/<плата>.defaults` и впишите passcode и discriminator, как сказано в самом файле. Эти файлы в git не попадают. При запуске плата печатает код в консоль строками `Matter setup code`, `Manual pairing code` и `QR code`.

XIAO ESP32-C6 у ворот:

```bash
export SDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.matter;units/gate-c6.defaults"
idf.py -B build-c6-matter -D SDKCONFIG=build-c6-matter/sdkconfig set-target esp32c6
idf.py -B build-c6-matter -D SDKCONFIG=build-c6-matter/sdkconfig -p PORT build erase-flash flash monitor
```

Запасная XIAO ESP32-S3: те же команды с `units/bench-s3.defaults`, каталогом `build-s3-matter` и `set-target esp32s3`.

- У каждого набора настроек свой каталог сборки. Каталог при первой настройке запоминает, есть ли в сборке Matter, и сборку без Matter в нём уже не собрать. Рабочую и демо-сборку эта проверка не различает, поэтому для демо всегда свой каталог.
- `set-target` нужен только для нового каталога: он пересоздаёт настройки сборки.
- `erase-flash` нужен при первой прошивке платы. Он стирает всю память, в том числе прошлое добавление в Home. Дальше прошивайте без него.
- В Home устройство по умолчанию выходит как Closure. Какой тип оставить, решает проверка в `docs/home-check.md`.

**`sdkconfig.demo` на плату у ворот не ставить.** В демо-сборке нет реле: привод там моделируется внутри платы, и настоящими воротами она не управляет. `sdkconfig.sim` собирает консольную сборку без Matter для проверок на стенде.

- Проверка кандидатов в Home и демо-сборки: `docs/home-check.md`

## Документы

- Спецификация: `docs/superpowers/specs/2026-12-02-alutech-gate-design.md`
- План: `docs/superpowers/plans/2026-12-04-alutech-gate.md`
- Инструменты: `docs/toolchain.md`
- Соединения и расчёты: `docs/wiring.md`
- Проверка у ворот: `docs/site-check.md`
- Журнал проверок и заказ: `docs/bringup-log.md`
