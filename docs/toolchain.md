# Інструменти збирання

Версії та шляхи ті самі, що в проєкті датчика повітря (`../toggle-gate/docs/toolchain.md`).

| Інструмент | Версія | Шлях |
|---|---|---|
| ESP-IDF | v6.0.2 | `~/esp/esp-idf` |
| esp-matter | гілка `release/v1.6.1` | `~/esp/esp-matter` |
| CMake, Ninja, dfu-util, ccache | з Homebrew | |

## Середовище

```bash
source ~/esp/esp-idf/export.sh
source ~/esp/esp-matter/export.sh
```

Перевірка однією командою:

```bash
bash -lc 'source ~/esp/esp-idf/export.sh >/dev/null && source ~/esp/esp-matter/export.sh >/dev/null && idf.py --version'
```

Результат на 2026-11-09: `ESP-IDF v6.0.2`, обидва `export.sh` відпрацювали без помилок.

## Закріплені версії

- esp-matter: `1a1b29e`
- ESP-IDF: `7101770d`

Коміти в `~/esp` звірено командою `git rev-parse` 2026-11-09: ESP-IDF `7101770d`, esp-matter `1a1b29e`.

## Встановлення

ESP-IDF та esp-matter клонуються з неповною історією для економії місця: `--depth 1` і `checkout_submodules.py --platform esp32 darwin --shallow`. На 2026-11-06 вони зайняли 7,2 ГБ у `~/esp` і 3,4 ГБ у `~/.espressif`. Одна збірка каркаса займає 1,9 ГБ у `firmware/build`.

## Імітатор

Імітатор приводу LG-800 збирається тим самим ESP-IDF для target `esp32` (ESP32-WROOM-32), без Matter: `cd emulator && idf.py set-target esp32 build`.
