# Діагностика запису MAVLink

## Задача

Два модулі (SYSID 11 і 22) в одній термокамері іноді показують різну температуру. Є запис `bench.csv`: час отримання пакета `rx_ms` і сирий кадр MAVLink 2 `frame_hex` з повідомленням `SCALED_PRESSURE`.

Що робить програма:
- розбирає кадри (pymavlink, з перевіркою CRC) і бере поле `temperature` (соті частки градуса, тобто °C × 100)
- рахує унікальні вимірювання і дублікати для кожного модуля
- шукає **GAP**, тобто точки, де немає виміру модуля, і **DIFF**, де різниця температур ≥ порогу (за замовчуванням 2 °C). Сусідні точки однієї події об'єднуються в інтервал `[початок, кінець)`
- зберігає журнал подій у CSV і будує графік, на якому видно розриви та проблемні інтервали

## Встановлення

Потрібен Python 3.12+.

```bash
git clone git@github.com:khlivniukoleksandr/Parse_mavlink_thermal_modules.git
cd Parse_mavlink_thermal_modules
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Запуск

```bash
python3 mav_parse.py bench.csv
```

Результат:
- `out/events.csv` — журнал подій
- `out/plot.png` — графік
- у терміналі лог: значення по точках сітки, кількість унікальних вимірів і дублікатів, список подій

Тести:

```bash
python3 -m pytest -q
```

> Якщо на комп'ютері встановлено ROS 2, pytest може впасти через його `PYTHONPATH`. Тоді: `env -u PYTHONPATH python3 -m pytest -q`

## Параметри

```bash
python3 mav_parse.py bench.csv
python3 mav_parse.py bench.csv --threshold 1.5
python3 mav_parse.py bench.csv --step-ms 1000
python3 mav_parse.py bench.csv --end-ms 60000
python3 mav_parse.py bench.csv --step-ms 1000 --end-ms 60000
python3 mav_parse.py bench.csv --sysids 11 22
python3 mav_parse.py bench.csv --sysids 11 22 33
python3 mav_parse.py bench.csv --events res/events.csv
python3 mav_parse.py bench.csv --plot res/plot.png
python3 mav_parse.py bench.csv --log-level debug
python3 mav_parse.py bench.csv --log-level info
python3 mav_parse.py bench.csv --log-level warning
python3 mav_parse.py bench.csv --log-level error
python3 mav_parse.py bench.csv --threshold 1.5 --step-ms 500 --end-ms 80000 --sysids 11 22 --events out/events.csv --plot out/plot.png --log-level info
python3 mav_parse.py -h
```

| Параметр | За замовчуванням | Опис |
|---|---|---|
| `CSV_PATH` | — | шлях до CSV з колонками `rx_ms,frame_hex`, обов'язковий |
| `--threshold` | `2.0` | поріг DIFF в °C, не менше 0. DIFF фіксується, коли різниця ≥ порогу |
| `--step-ms` | `500` | крок вимірювань у мс, більше 0 |
| `--end-ms` | `80000` | час останнього виміру в мс (включно), має ділитися на `--step-ms` |
| `--sysids` | усі з файлу | які модулі аналізувати, скільки завгодно; модуль без пакетів дасть суцільний GAP |
| `--events` | `out/events.csv` | куди зберегти журнал подій |
| `--plot` | `out/plot.png` | куди зберегти графік |
| `--log-level` | `INFO` | `DEBUG`, `INFO`, `WARNING` або `ERROR` (регістр не важливий) |
| `-h`, `--help` | | довідка |

Рівні логування:
- `DEBUG` — кожен розібраний вимір і traceback при помилці
- `INFO` — значення по точках сітки, підсумки, події
- `WARNING` — тільки проблеми: відхилені кадри (битий CRC тощо), виміри поза сіткою, невідомі SYSID
- `ERROR` — тільки фатальні помилки

Коди виходу:
- `0` — все ок
- `1` — файл не читається, неправильний формат CSV, вимкнено перевірку CRC (`MAV_IGNORE_CRC`) або не вдалося записати результат
- `2` — у файлі немає жодного валідного кадру, або неправильні параметри запуску (так завершується argparse)

Формат журналу подій:

```
event,start_s,end_s,sysid,max_abs_diff_c
GAP,12.0,16.0,11,
DIFF,26.0,32.0,,3.00
```

`sysid` заповнюється тільки для GAP, `max_abs_diff_c` — тільки для DIFF.

## Повідомлення для партнера
Проаналізувавши дані отримані з двох датчиків, є підозра, що модуль SYSID 11 не відкалібрований або має внутрішній зсув на 0.10 градуси. 
Усі анамолії виявлені в результаті замірів стосуються саме його.

Необхідно порівняти параметри та внутрішні налаштування чутливості, параметрів обох датчиків, щоб впевнитись ,що вони налаштовані ідентично.
Для остаточного вердикту необхідно провести тестування, помінявши місцями конфігурації на датчиках, та змінити їх місцями в термокамері. 
Якщо ж результати вимірювання мають схожі аномалії з попередніми замірами, то проблема не на стороні самого заліза, а в конфігурації та налаштуваннях модуля.