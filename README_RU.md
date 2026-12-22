# Chopper Autotune

[English](README.md) · [Установка](#установка) · [Быстрый старт](#использование) · [Инструменты Advanced](#инструменты-advanced) · [Диагностика](docs/CHECK_RU.md) · [Команды](docs/COMMANDS_RU.md) · [![Тесты](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

Chopper Autotune подбирает регистры `spreadCycle` драйверов TMC на принтере с Klipper или Kalico по реальной вибрации печатающей головы. Инструмент находит резонансную скорость каждого мотора и штрафует щелчки и высокочастотный писк. Файл `printer.cfg` остаётся нетронутым, пока вы не проверите и не подтвердите результат.

| KlipperScreen (`More → Chopper`) | Кривая резонанса и выбранный пик |
| --- | --- |
| [![Панель Chopper в KlipperScreen с подобранными регистрами и снижением вибрации](docs/images/panel-main.png)](docs/images/panel-main.png) | [![Отчёт сканирования скоростей с пиками вибрации ремня](docs/images/report-speed.png)](docs/images/report-speed.png) |

*Снимки получены на [детерминированном симуляторе CoreXY](docs/IMAGES.md). Нажмите на изображение, чтобы открыть его крупно.*

## Зачем мерить на самом принтере

Паспорт мотора не учитывает натяжение ремней, резонансы портала и пульсации блока питания конкретного станка. Chopper Autotune измеряет вибрацию прямо на печатающей голове и сравнивает найденные регистры с вашими на рабочих скоростях до записи в конфиг.

| Подход | Откуда берутся регистры | Время и участие | Контроль результата |
| --- | --- | --- | --- |
| [`klipper_tmc_autotune`](docs/SETUP_RU.md#вместе-с-klipper_tmc_autotune) | ❌ **Без замера принтера**<br>Расчёт по паспортной таблице мотора | ✅ **Без участия**<br>Срабатывает автоматически при каждом старте Klipper | ❌ **Нет обратной связи**<br>Не учитывает резонансы рамы, натяжение ремней и питание |
| Полный перебор сетки CSV | ✅ **Замер на принтере**<br>Около 7000 комбинаций по акселерометру | ❌ **Долго и вручную**<br>Около 2 часов движения и ручной разбор графиков | ❌ **Риск писка и щелчков**<br>Нет отсева по звуку и проверки соседних скоростей |
| **Chopper Autotune** | ✅ **Замер на принтере**<br>Многостартовый спуск по потоку с акселерометра | ✅ **Быстро и автоматически**<br>20–30 минут с экрана или из консоли | ✅ **Проверка до сохранения**<br>Штрафует щелчки и писк, сверяет 4 парных раунда, проверяет скорости в `Verify` и откатывает в один шаг |

<a name="пререквизиты"></a>

## Что понадобится

Chopper Autotune использует штатный акселерометр Klipper и ставит зависимости в отдельное окружение `.venv`, не трогая `klippy-env`.

- **Прошивка и хост:** один экземпляр Klipper `v0.13+` или Kalico `v2026.08.00+`, Moonraker, Python `3.9+`, Git и конфигурация в `~/printer_data/config`.
- **Драйверы TMC:** `TMC2209`, `TMC2240`, `TMC5160`, `TMC2130`, `TMC2208` и `TMC2660` (при `TMC2660` на оси X или Y команды `Verify` и `Repeatability` недоступны).
- **Акселерометр на голове:** [жёстко закреплённый](docs/SETUP_RU.md#пререквизиты) `ADXL345`, `LIS2DW`, `LIS3DH`, `MPU-9250`, `ICM-20948`, `BMI160`, `Beacon RevH` или датчик на USB/CAN-плате головы (`EBB36/42`, `SB2209`, `KUSBA`). Команда `ACCELEROMETER_QUERY` должна возвращать отсчёты, а `MEASURE_AXES_NOISE` — держаться около `100` или ниже.
- **Кинематика:** `CoreXY`, `Cartesian`, Kalico `limited_*` и двухмоторные [оси AWD](docs/AWD_RU.md). Кинематика `CoreXZ` не поддерживается.

## Установка

Выполните одну команду по SSH от имени пользователя принтера в простое (печать на паузе тоже считается занятой):

```sh
curl -fsSL https://raw.githubusercontent.com/anton-vinogradov/chopper-autotune/main/scripts/get.sh | bash
```

Установщик создаст `~/chopper-autotune/.venv` и подключит макросы Klipper, панель **KlipperScreen** и обновления в **Mainsail / Fluidd**. Он проверит хост и спросит согласие на перезапуск активных служб, после которого интеграция вступит в силу. Флаг ` -s -- --no-restart` после `bash` откладывает перезапуск, а разбор ошибок описан в [руководстве по установке](docs/SETUP_RU.md#если-установка-прервалась).

<a name="проверка-до-установки"></a>

<details>
<summary>Ручная установка через git clone, проверка без изменений, обновление, KIAUH v6 и удаление</summary>

- **Установка через `git clone`:**
  ```sh
  git clone https://github.com/anton-vinogradov/chopper-autotune.git ~/chopper-autotune && bash ~/chopper-autotune/install.sh
  ```
- **Проверка принтера до установки:** склонируйте репозиторий командой выше и запустите диагностику по SSH — скрипт ничего не меняет и не двигает моторы:
  ```sh
  python3 ~/chopper-autotune/check.py
  ```
  Подробности разобраны в [инструкции по диагностике](docs/CHECK_RU.md). До первого замера строка `No saved runs found` ожидаема.
- **Обновление установленной копии:** выполните `bash ~/chopper-autotune/scripts/get.sh` по SSH или повторите команду `curl | bash` выше. После обновления через [менеджер обновлений Moonraker](docs/SETUP_RU.md#обновление) в Mainsail или Fluidd один раз запустите `bash ~/chopper-autotune/install.sh` в простое. Старые копии без `scripts/get.sh` обновляются через команду `curl | bash` или через Moonraker.
- **Расширение меню KIAUH v6:** подключается по инструкции [`contrib/kiauh/README.md`](contrib/kiauh/README.md) в отдельной копии KIAUH v6.
- **Удаление:** выполните `bash ~/chopper-autotune/uninstall.sh` в простое. Сохранённые замеры и резервные копии конфига останутся в `~/printer_data/config/chopper-autotune/`.

</details>

## Использование

> [!IMPORTANT]
> После запуска Klipper подождите 10 секунд до любой команды Chopper. При предупреждении `Clash` сначала [устраните конфликт имён макросов](docs/SETUP_RU.md#конфликт-имён-макросов-macro-name-conflicts). Освободите стол, обнулите смещения X/Y, выполните `G28` и оставайтесь рядом. `Tune` и `Verify` меняют регистры только в памяти драйвера и не трогают `printer.cfg`. Кнопка **Stop** / `CHOPPER_STOP` возвращает настройки и паркует голову; при опасности жмите Emergency Stop.

<a name="review"></a>
<a name="проверка-результата-и-сохранение"></a>

### Подбор, проверка и сохранение за 4 шага

| Шаг | На экране KlipperScreen (`More → Chopper`) | В консоли Mainsail / Fluidd |
| --- | --- | --- |
| **1. План** | Нажмите **Tune**, чтобы проверить условия перед началом движения. | Выполните `CHOPPER_TUNE DRY_RUN=1`, чтобы увидеть длину ходов и время без движения (`MOTOR=A` или `MOTOR=B` выбирает один мотор). |
| **2. Подбор** | Подтвердите **Tune** для сканирования резонансов и поиска регистров моторов A и B. | Выполните `CHOPPER_TUNE` (**движение начнётся сразу**). Ход замера показывает `CHOPPER_STATUS`. |
| **3. Проверка** | Откройте **Results**, затем нажмите **Verify A** и **Verify B** для сравнения на нескольких скоростях. | Выполните [`CHOPPER_VERIFY MOTOR=A`](docs/COMMANDS_RU.md#chopper_verify) (при необходимости добавьте `SPEEDS=25,50`), запустите напечатанную команду с кодом `REVIEW=…` и повторите для `MOTOR=B`. |
| **4. Запись или откат** | Нажмите **Save AB** (сохранит резервную копию и перезапустит Klipper) либо **Keep settings**, чтобы оставить прежний конфиг. | Выполните готовую команду [`CHOPPER_SAVE`](docs/COMMANDS_RU.md#chopper_save) с точными `MOTOR` и `REVIEW` (`DRY_RUN=1` покажет план; запись перезапустит Klipper). Откат — **Restore → Backup** или [`CHOPPER_RESTORE BACKUP=1`](docs/COMMANDS_RU.md#chopper_restore). |

По окончании `Tune` сверьте строку `vs yours` на экране **Results** или в консоли Klipper:

```text
Chopper: A 1/4/5/0 at 96 mm/s only, 1.1 A. Vibration vs yours (Klipper defaults) -41.7% (4/4).
Chopper:   Mean vs yours by direction: forward -42.0%, reverse -41.4%.
Chopper: Preview multi-speed check: CHOPPER_VERIFY MOTOR=A
Chopper: Save reviewed settings:    CHOPPER_SAVE MOTOR=AB REVIEW=97afb399df35fb14
```

Отрицательные проценты означают снижение вибрации. Проверьте прямой (`forward`) и обратный (`reverse`) ход отдельно. Если на рабочей скорости вибрация выросла хотя бы в одну сторону или `Tune` вывел `unchanged`, оставьте свои настройки.

| Экран Results после Tune и Verify | Карта регистров в `report.html` |
| --- | --- |
| [![Экран Results с итогами Verify и кнопкой Save AB](docs/images/panel-results.png)](docs/images/panel-results.png) | [![Тепловая карта вибрации по регистрам TBL и TOFF](docs/images/report-registers.png)](docs/images/report-registers.png) |

Команда [`CHOPPER_ANALYZE MOTOR=A`](docs/COMMANDS_RU.md#chopper_analyze) собирает интерактивный HTML-отчёт по сохранённому прогону. Скачайте `report.html` в Mainsail или Fluidd из каталога `config/chopper-autotune/datasets/`.

> [!NOTE]
> **Звук моторов и проверочная печать:** акселерометр измеряет вибрацию головы примерно до 1.6 кГц, а писк лежит выше. После сохранения выполните `G28` и сравните звук кнопкой **Show** (`CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2`). Напечатайте прежний тестовый G-код на том же токе и сравните детали. При высокочастотном писке повторите подбор со [`SKIP_AUDIBLE=1` или большим `AUDIBLE_KHZ`](docs/COMMANDS_RU.md#chopper_tune). Откат серии сохранений — **Restore → Undo all** или `CHOPPER_RESTORE ALL=1`.

<a name="инструменты-advanced"></a>

## Инструменты Advanced

Откройте меню **Advanced** на экране KlipperScreen или запустите нужный макрос в консоли для полной проверки механики.

[<img src="docs/images/panel-advanced.png" alt="Меню Advanced в KlipperScreen: Belts, Current, Extruder, Envelope и Map" width="430">](docs/images/panel-advanced.png)

| Инструмент | Макрос / команда | Назначение |
| --- | --- | --- |
| **Belts** | [`CHOPPER_BELTS`](docs/COMMANDS_RU.md#chopper_belts) | Измерить и сравнить частоты щипка ремней A и B. |
| **Current** | [`CHOPPER_CURRENT`](docs/COMMANDS_RU.md#chopper_current) | Найти минимальный `run_current` без пропуска шагов по двум физическим концевикам до подбора регистров. |
| **Extruder** | [`CHOPPER_EXTRUDER`](docs/COMMANDS_RU.md#chopper_extruder) | Нагреть хотэнд до 200 °C, погонять заправленный филамент вперёд-назад и подобрать регистры экструдера. Оставайтесь рядом и убедитесь, что нагрев выключился. |
| **Envelope** | [`CHOPPER_ENVELOPE`](docs/COMMANDS_RU.md#chopper_envelope) | Проверить предельный запас скорости и ускорения по физическим концевикам. |
| **Map** | [`CHOPPER_MAP`](docs/COMMANDS_RU.md#chopper_map) | Построить карту тихих и резонансных скоростей мотора A или B на текущих регистрах. |
| **Check** | [`check.py --offline`](docs/CHECK_RU.md) | Проверить сохранённые прогоны по SSH и собрать архив `--report` для разбора. |

<details>
<summary>Особые сборки принтеров, разброс замеров и защита от перегрева</summary>

- **Два мотора на одной оси (AWD):** `Tune` и `Find Speed` крутят спаренные моторы синхронно. Для `Verify` на проверяемой оси должен быть один мотор. Подробности — в [инструкции по AWD](docs/AWD_RU.md).
- **Связка с `klipper_tmc_autotune`:** модуль `klipper_tmc_autotune` перезаписывает регистры чоппера при каждом старте Klipper, поэтому на его моторах `Verify` и `Save` заблокированы. Порядок переноса настроек описан в [разделе о совместимости](docs/SETUP_RU.md#вместе-с-klipper_tmc_autotune).
- **Свои макросы `G28`, смещения и повторяемость:** проверьте [особенности парковки и контроля температуры драйверов](docs/SETUP_RU.md#парковка-осей-и-температура-драйверов) и [требования к нулевым смещениям X/Y](docs/COMMANDS_RU.md#chopper_demo). При заметном разбросе между раундами проверьте одну скорость командой [`CHOPPER_REPEATABILITY`](docs/COMMANDS_RU.md#chopper_repeatability).
- **Прерванный замер или перегрев:** после сбоя или тепловой остановки сначала дайте драйверам остыть. Проверьте `~/printer_data/config/chopper-autotune/<команда>.log`, вывод `DUMP_TMC` и положение осей до следующего `G28`.

</details>

## Документация

<a name="справочник-команд"></a>
<a name="конфликт-имён-макросов-macro-name-conflicts"></a>
<a name="вместе-с-klipper_tmc_autotune"></a>
<a name="два-мотора-на-оси-awd"></a>
<a name="план--как-выжать-максимум-из-принтера"></a>
<a name="простой-путь--одна-команда"></a>
<a name="с-сенсорного-экрана--klipperscreen"></a>
<a name="ручной-путь--по-шагам"></a>
<a name="если-mainsail-долго-загружается"></a>
<a name="какие-команды-сохраняют-исходные-замеры"></a>
<a name="два-запуска-by-design"></a>
<a name="зачем"></a>
<a name="проблема"></a>
<a name="подход"></a>
<a name="как-это-работает-сейчас"></a>
<a name="оценка-по-даташитам-а-не-только-по-измерениям"></a>
<a name="наука"></a>
<a name="стек"></a>
<a name="дорожная-карта"></a>
<a name="предшественники-и-благодарности"></a>
<a name="даташиты"></a>

| Раздел | О чём внутри |
| --- | --- |
| [Порядок настройки](docs/WORKFLOW_RU.md) | Полный цикл (`Belts → Current → Tune → Extruder → Input Shaper`), [работа с KlipperScreen](docs/WORKFLOW_RU.md#с-сенсорного-экрана--klipperscreen), [пошаговый ручной режим](docs/WORKFLOW_RU.md#ручной-путь--по-шагам), [долгий старт Mainsail](docs/WORKFLOW_RU.md#если-mainsail-долго-загружается) и [исходные выборки](docs/WORKFLOW_RU.md#какие-команды-сохраняют-исходные-замеры) |
| [Справочник команд](docs/COMMANDS_RU.md) | Все макросы `CHOPPER_*`, значения параметров по умолчанию, [`CHOPPER_STOP`](docs/COMMANDS_RU.md#chopper_stop) и [`CHOPPER_RESTORE`](docs/COMMANDS_RU.md#chopper_restore) |
| [Подготовка и особые сборки](docs/SETUP_RU.md) | [Конфликты имён макросов](docs/SETUP_RU.md#конфликт-имён-макросов-macro-name-conflicts), [работа вместе с `klipper_tmc_autotune`](docs/SETUP_RU.md#вместе-с-klipper_tmc_autotune), [двухмоторные оси AWD](docs/AWD_RU.md) и [диагностика `check.py`](docs/CHECK_RU.md) |
| [Методика и эксперименты](docs/METHOD_RU.md) | [Алгоритм поиска и штрафы](docs/METHOD_RU.md), [даташиты драйверов](docs/METHOD_RU.md#даташиты), [замеры на стенде CoreXY](docs/SCIENCE_RU.md) и [хроника исследований](docs/CHRONICLE_RU.md) |

## Лицензия

[MIT](LICENSE.TXT)
