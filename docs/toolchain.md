# Инструменты сборки

Версии и пути те же, что в проекте датчика воздуха (`../toggle-gate/docs/toolchain.md`).

| Инструмент | Версия | Путь |
|---|---|---|
| ESP-IDF | v6.0.2 | `~/esp/esp-idf` |
| esp-matter | ветка `release/v1.6.1` | `~/esp/esp-matter` |
| CMake, Ninja, dfu-util, ccache | из Homebrew | |

## Окружение

```bash
source ~/esp/esp-idf/export.sh
source ~/esp/esp-matter/export.sh
```

Проверка одной командой:

```bash
bash -lc 'source ~/esp/esp-idf/export.sh >/dev/null && source ~/esp/esp-matter/export.sh >/dev/null && idf.py --version'
```

Результат на 2026-11-09: `ESP-IDF v6.0.2`, оба `export.sh` отработали без ошибок.

## Закреплённые версии

- esp-matter: `1a1b29e`
- ESP-IDF: `7101770d`

Коммиты в `~/esp` сверены командой `git rev-parse` 2026-11-09: ESP-IDF `7101770d`, esp-matter `1a1b29e`.

## Установка

ESP-IDF и esp-matter клонируются с неполной историей для экономии места: `--depth 1` и `checkout_submodules.py --platform esp32 darwin --shallow`. На 2026-11-06 они заняли 7,2 ГБ в `~/esp` и 3,4 ГБ в `~/.espressif`. Одна сборка каркаса занимает 1,9 ГБ в `firmware/build`.

## Имитатор и Wokwi

Имитатор блока Nice собирается тем же ESP-IDF для target `esp32` (ESP32-WROOM-32), без Matter. Виртуальная проверка идёт в Wokwi через `wokwi-cli`; токен Wokwi лежит в `~/.config/wokwi/token` и в репозиторий не попадает.
