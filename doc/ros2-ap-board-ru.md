# ROS2-AP Board — Спецификация аппаратного обеспечения

## Обзор

ROS2-AP (ROS2 Autonomous Platform) — плата-мост между управляющим компьютером ROS2 и исполнительными механизмами/датчиками робота. Мультиплексирует команды от мастера ROS2 (через USB) и RC-приёмника (через SBUS/CRSF/PWM), формируя единый управляющий поток к актуаторам по PWM или CAN.

Плата также предоставляет универсальный последовательный порт (TTL/RS-232/RS-485) и 7-контактный GPIO-разъём для пользовательской периферии.

## Целевые платформы

- **Рулевое управление Аккермана** — 2 канала: ESC газа + сервопривод руля
- **Дифференциальный привод** — 2 канала: левый мотор + правый мотор
- **Mecanum/всенаправленные колёса** — 4 канала: один мотор на колесо

## Микроконтроллер

**Модуль:** ESP32-S3-WROOM-1-N16R8

| Параметр | Значение |
|---|---|
| CPU | Двухъядерный Xtensa LX7 @ 240 МГц |
| SRAM | 512 КБ |
| PSRAM | 8 МБ (OPI) |
| Flash | 16 МБ |
| USB | Встроенный USB OTG 1.1 (GPIO19, GPIO20 — фиксированные) |
| WiFi | 802.11 b/g/n, 2.4 ГГц |
| BLE | 5.0 |
| Антенна | Разъём U.FL (вариант с внешней антенной) |
| Диапазон температур | -40 ... +85 °C |

**Примечание:** Модуль N16R8 использует Octal SPI для flash/PSRAM, занимая GPIO26-GPIO37 внутренне. Эти GPIO недоступны. Из 33 GPIO, выведенных на модуле, 29 пригодны для использования (25 безопасных + 4 strapping-пина, используемых с осторожностью).

# Архитектура системы

## Сценарий 1: Конверсия RC-платформы

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In              PWM Out ch1 ───────▶ Steering Servo/M1
                                         │   (SBUS/CRSF/PWM)    PWM Out ch2 ───────▶ Throttle ESC/M2
                                         │                      PWM Out ch3 ───────▶ Aux 1/M3
                                         │                      PWM Out ch4 ───────▶ Aux 2/M4
                                         │                                     │
                         ROS2 Master ◀─────▶ USB (OTG)                         │
                        (RPi / Jetson)   │                                     │
                                         └─────────────────────────────────────┘
```

## Сценарий 2: Новая сборка с моторконтроллерами VESC

```
                                         ┌─────────────────────────────────────┐
                                         │            ROS2-AP Board            │
                                         │                                     │      ┌──────────┐
RC Transmitter ─radio─▶ RC Receiver ───────▶ RC In                             │  ┌──▶│ VESC #1  │──▶ Motor L
                                         │  (SBUS/CRSF/PWM)  CAN Bus ─────────────┤   └──────────┘
                                         │                    (TWAI)           │  │   ┌──────────┐
                                         │                                     │  └──▶│ VESC #2  │──▶ Motor R
                         ROS2 Master ◀─────▶ USB (OTG)                         │      └──────────┘
                        (RPi / Jetson)   │                                     │
                                         │                                     │
                                         └─────────────────────────────────────┘
```

## Детальные схемы компонентов

### 1. Система питания и USB

```mermaid
graph LR
    BAT["🔋 АКБ<br/>7–60 В"] -->|"+ / −"| J9

    subgraph BOARD [" Плата ROS2-AP "]
        subgraph POWER [" Система питания "]
            J9["<b>J9</b> XT30<br/>Вход питания<br/>7–60 В / 30 А"]
            RPOL["N-FET RPP<br/><i>SQJ482EP</i><br/>≥100 В V_DS"]
            BUCK["Buck-преобразователь<br/><i>TPS54560</i><br/>7–60 В → 5 В / 5 А"]
            ORING["ORing диод<br/><i>Шоттки</i><br/>Выбор USB / Buck"]
            LDO["LDO 3.3 В<br/><i>AMS1117-3.3</i><br/>500 мА"]
            VDIV["Резистивный делитель<br/>190 кОм + 10 кОм<br/>(20:1 → 0–3 В)"]
            SJ_SERVO["<b>Паяемая перемычка</b><br/>Изоляция 5 В серво"]
            LED_PWR["🟢 LED питания<br/>На шине"]
        end

        subgraph CPU [" МК "]
            MCU["<b>ESP32-S3-WROOM-1-N16R8</b><br/>Dual-core LX7 @ 240 МГц<br/>16 МБ Flash · 8 МБ PSRAM"]
        end

        subgraph USB_IF [" Интерфейс USB "]
            J1["<b>J1</b> USB-C<br/>Данные + 5 В питание"]
        end
    end

    USB_HOST["💻 ROS2 мастер<br/>RPi / Jetson"] <-->|"USB CDC"| J1
    SERVO_RAIL["Шина серво<br/>J3–J6"]

    J9 -->|"2 трассы"| RPOL
    RPOL -->|"Шина V_BAT"| BUCK
    RPOL -->|"V_BAT"| VDIV
    VDIV -->|"ADC1_CH0<br/>GPIO1"| MCU
    BUCK -->|"5 В"| ORING
    J1 -->|"5 В_USB"| ORING
    ORING -->|"Шина 5 В"| LDO
    ORING -->|"Шина 5 В"| LED_PWR
    ORING -.->|"5 В через SJ"| SJ_SERVO
    SJ_SERVO -->|"5 В серво"| SERVO_RAIL
    LDO -->|"Шина 3.3 В"| MCU
    J1 <-->|"USB D±<br/>GPIO19 GPIO20<br/>(фикс.)"| MCU

    classDef mcu fill:#1a5276,stroke:#154360,color:#fff,stroke-width:3px
    classDef conn fill:#2e86c1,stroke:#1b4f72,color:#fff
    classDef pwr fill:#d4ac0d,stroke:#7d6608,color:#000
    classDef led fill:#27ae60,stroke:#1e8449,color:#fff
    classDef ext fill:#95a5a6,stroke:#7f8c8d,color:#000
    class MCU mcu
    class J1,J9 conn
    class RPOL,BUCK,ORING,LDO,VDIV,SJ_SERVO pwr
    class LED_PWR led
    class BAT,USB_HOST,SERVO_RAIL ext
    style BOARD fill:#0d1b2a,stroke:#1b263b,color:#e0e1dd,stroke-width:2px
    style POWER fill:#1b1b2f,stroke:#d4ac0d,color:#e0e1dd
    style CPU fill:#0a2239,stroke:#1a5276,color:#e0e1dd,stroke-width:2px
    style USB_IF fill:#162447,stroke:#2e86c1,color:#e0e1dd
```

### 2. RC-вход и PWM-выходы актуаторов

```mermaid
graph LR
    RC_RX["📡 RC-приёмник"] -->|"Сигнал"| J2

    subgraph BOARD [" Плата ROS2-AP "]
        subgraph RC_IN [" RC-вход "]
            J2["<b>J2a–J2d</b><br/>4× JR 3-pin<br/>RC-вход"]
            DIP["<b>DIP-переключатель</b> 2-бит<br/>Выбор режима RC<br/>00=SBUS 01=CRSF<br/>10=PWM 11=Резерв"]
        end

        subgraph CPU [" МК "]
            MCU["<b>ESP32-S3-WROOM-1-N16R8</b><br/>Dual-core LX7 @ 240 МГц<br/>16 МБ Flash · 8 МБ PSRAM"]
        end

        subgraph PWM_OUT [" PWM-выходы актуаторов "]
            J3["<b>J3</b> JR 3-pin<br/>PWM ch1"]
            J4["<b>J4</b> JR 3-pin<br/>PWM ch2"]
            J5["<b>J5</b> JR 3-pin<br/>PWM ch3"]
            J6["<b>J6</b> JR 3-pin<br/>PWM ch4"]
        end
    end

    SERVO1["Серво / ESC #1"]
    SERVO2["Серво / ESC #2"]
    SERVO3["Доп. / Мотор #3"]
    SERVO4["Доп. / Мотор #4"]

    J2 -->|"4 трассы<br/>GPIO4–7<br/>(UART1 / RMT)"| MCU
    DIP -->|"2 трассы<br/>GPIO21 GPIO46"| MCU

    MCU -->|"MCPWM0<br/>GPIO2"| J3
    MCU -->|"MCPWM0<br/>GPIO11"| J4
    MCU -->|"MCPWM1<br/>GPIO12"| J5
    MCU -->|"MCPWM1<br/>GPIO13"| J6
    J3 -->|"PWM"| SERVO1
    J4 -->|"PWM"| SERVO2
    J5 -->|"PWM"| SERVO3
    J6 -->|"PWM"| SERVO4

    classDef mcu fill:#1a5276,stroke:#154360,color:#fff,stroke-width:3px
    classDef conn fill:#2e86c1,stroke:#1b4f72,color:#fff
    classDef ctrl fill:#e67e22,stroke:#a04000,color:#fff
    classDef ext fill:#95a5a6,stroke:#7f8c8d,color:#000
    class MCU mcu
    class J2,J3,J4,J5,J6 conn
    class DIP ctrl
    class RC_RX,SERVO1,SERVO2,SERVO3,SERVO4 ext
    style BOARD fill:#0d1b2a,stroke:#1b263b,color:#e0e1dd,stroke-width:2px
    style RC_IN fill:#162447,stroke:#e67e22,color:#e0e1dd
    style CPU fill:#0a2239,stroke:#1a5276,color:#e0e1dd,stroke-width:2px
    style PWM_OUT fill:#162447,stroke:#2e86c1,color:#e0e1dd
```

### 3. Шина CAN

```mermaid
graph LR
    subgraph BOARD [" Плата ROS2-AP "]
        subgraph CPU [" МК "]
            MCU["<b>ESP32-S3-WROOM-1-N16R8</b><br/>Dual-core LX7 @ 240 МГц<br/>16 МБ Flash · 8 МБ PSRAM"]
        end

        subgraph CAN_IF [" Шина CAN "]
            CAN_TX["CAN-трансивер<br/><i>SN65HVD230</i><br/>3.3 В, 1 Мбит/с"]
            J7["<b>J7</b> JST-GH 4-pin<br/>Шина CAN"]
        end
    end

    VESC["Контроллеры VESC<br/>(CAN multi-drop)"]

    MCU -->|"TWAI_TX<br/>GPIO9"| CAN_TX
    CAN_TX -->|"TWAI_RX<br/>GPIO10"| MCU
    CAN_TX <-->|"CANH / CANL<br/>+ 5 В + GND"| J7
    J7 <-->|"CAN"| VESC

    classDef mcu fill:#1a5276,stroke:#154360,color:#fff,stroke-width:3px
    classDef conn fill:#2e86c1,stroke:#1b4f72,color:#fff
    classDef ic fill:#7d3c98,stroke:#512e5f,color:#fff
    classDef ext fill:#95a5a6,stroke:#7f8c8d,color:#000
    class MCU mcu
    class J7 conn
    class CAN_TX ic
    class VESC ext
    style BOARD fill:#0d1b2a,stroke:#1b263b,color:#e0e1dd,stroke-width:2px
    style CPU fill:#0a2239,stroke:#1a5276,color:#e0e1dd,stroke-width:2px
    style CAN_IF fill:#1b1b2f,stroke:#7d3c98,color:#e0e1dd
```

### 4. Последовательный порт (UART2)

```mermaid
graph LR
    subgraph BOARD [" Плата ROS2-AP "]
        subgraph CPU [" МК "]
            MCU["<b>ESP32-S3-WROOM-1-N16R8</b><br/>Dual-core LX7 @ 240 МГц<br/>16 МБ Flash · 8 МБ PSRAM"]
        end

        subgraph SERIAL_IF [" Последовательный порт "]
            MAX3232["RS-232 трансивер<br/><i>MAX3232 / SP3232</i>"]
            MAX485["RS-485 трансивер<br/><i>MAX485 / SP3485</i>"]
            JUMPER["<b>Джампер</b> 3-поз.<br/>Выбор режима serial<br/>TTL / RS-232 / RS-485"]
            SJ_485["<b>Паяемая перемычка</b><br/>RS-485 120 Ом терм."]
            J8["<b>J8</b> JST-GH 5-pin<br/>Последовательный порт"]
        end
    end

    SER_DEV["Устройство serial<br/>GPS / Modbus / …"]

    MCU -->|"UART2_TX<br/>GPIO17"| MAX3232
    MCU -->|"UART2_TX<br/>GPIO17"| MAX485
    MCU -->|"UART2_RX<br/>GPIO18"| MAX3232
    MCU -->|"UART2_RX<br/>GPIO18"| MAX485
    MCU -->|"DE/RE<br/>GPIO8"| MAX485
    MAX3232 ---|"TX / RX"| JUMPER
    MAX485 ---|"A / B"| JUMPER
    MCU -.->|"TTL напрямую"| JUMPER
    JUMPER -->|"выбранный"| J8
    SJ_485 -.-|"120 Ом терм."| J8
    J8 <-->|"Serial"| SER_DEV

    classDef mcu fill:#1a5276,stroke:#154360,color:#fff,stroke-width:3px
    classDef conn fill:#2e86c1,stroke:#1b4f72,color:#fff
    classDef ic fill:#7d3c98,stroke:#512e5f,color:#fff
    classDef pwr fill:#d4ac0d,stroke:#7d6608,color:#000
    classDef ctrl fill:#e67e22,stroke:#a04000,color:#fff
    classDef ext fill:#95a5a6,stroke:#7f8c8d,color:#000
    class MCU mcu
    class J8 conn
    class MAX3232,MAX485 ic
    class SJ_485 pwr
    class JUMPER ctrl
    class SER_DEV ext
    style BOARD fill:#0d1b2a,stroke:#1b263b,color:#e0e1dd,stroke-width:2px
    style CPU fill:#0a2239,stroke:#1a5276,color:#e0e1dd,stroke-width:2px
    style SERIAL_IF fill:#1b1b2f,stroke:#7d3c98,color:#e0e1dd
```

### 5. GPIO Breakout, кнопки и светодиоды

```mermaid
graph LR
    subgraph BOARD [" Плата ROS2-AP "]
        subgraph CPU [" МК "]
            MCU["<b>ESP32-S3-WROOM-1-N16R8</b><br/>Dual-core LX7 @ 240 МГц<br/>16 МБ Flash · 8 МБ PSRAM"]
        end

        subgraph GPIO_IF [" GPIO Breakout "]
            J10["<b>J10</b> 2×5 header<br/>7 GPIOs + 3.3 В + 5 В + GND"]
        end

        subgraph HMI [" Кнопки и светодиоды "]
            BTN_RST["<b>RESET</b> Кнопка<br/>EN (10 кОм↑ + 100 нФ)"]
            BTN_BOOT["<b>BOOT</b> Кнопка<br/>GPIO0 (10 кОм↑ + 100 нФ)"]
            LED_TXRX["🔵 LED TX/RX<br/>GPIO42"]
            LED_STAT["🔴🟢 LED Статус<br/>Двухцвет. · GPIO47"]
        end
    end

    USER_IO["Периферия<br/>I²C / SPI / ADC / …"]

    MCU -->|"7 GPIOs<br/>GPIO14–16<br/>GPIO38–41"| J10
    J10 --> USER_IO
    BTN_RST -->|"EN"| MCU
    BTN_BOOT -->|"GPIO0"| MCU
    MCU -->|"GPIO42"| LED_TXRX
    MCU -->|"GPIO47"| LED_STAT

    classDef mcu fill:#1a5276,stroke:#154360,color:#fff,stroke-width:3px
    classDef conn fill:#2e86c1,stroke:#1b4f72,color:#fff
    classDef ctrl fill:#e67e22,stroke:#a04000,color:#fff
    classDef led fill:#27ae60,stroke:#1e8449,color:#fff
    classDef ext fill:#95a5a6,stroke:#7f8c8d,color:#000
    class MCU mcu
    class J10 conn
    class BTN_RST,BTN_BOOT ctrl
    class LED_TXRX,LED_STAT led
    class USER_IO ext
    style BOARD fill:#0d1b2a,stroke:#1b263b,color:#e0e1dd,stroke-width:2px
    style CPU fill:#0a2239,stroke:#1a5276,color:#e0e1dd,stroke-width:2px
    style GPIO_IF fill:#162447,stroke:#2e86c1,color:#e0e1dd
    style HMI fill:#1b1b2f,stroke:#27ae60,color:#e0e1dd
```

## Общая схема подключений — упрощённая ASCII-схема

Не все интерфейсы используются одновременно — набор зависит от конфигурации сборки.

```
                              ┌─────────────────────────────────────────────────────┐
                              │          ROS2-AP Board (ESP32-S3)                   │
                              │                                                     │
                              │ SBUS/CRSF/PWM In             PWM ch1-ch4            │      Servos / ESCs
RC Receiver ────────────────────▶                                      ──────────────────▶ (drive motors)
                              │ (UART1/RMT) [J2a-d]          [J3-J6]                │
                              │                                                     │
                              │ USB OTG                                             │      VESC motor
ROS2 Master   ◀─────────────────▶                           CAN Bus (TWAI) ──────────────▶ controllers
(RPi / Jetson)                │ (CDC serial) [J1]           [J7]                    │
                              │                                                     │
                              │ Serial Port (UART2)                                 │
Serial Device ◀─────────────────▶                           GPIO Breakout ───────────────▶ (7 GPIOs)
(GPS/Modbus/…)                │ (TTL/232/485) [J8]          [J10]                   │
                              │                                                     │
                              │ XT30 Power In                                       │
Battery  ───────────────────────▶                                                   │
(7-60V)                       │ [J9]                                                │
                              │                                                     │
                              │ 5V also via USB-C [J1]                              │
                              │ (dev / bench power)                                 │
                              │                                                     │
                              │ Internal: MUX logic, DIP switch (RC mode),          │
                              │ pin jumper (serial mode), 2x status LEDs,           │
                              │ RESET + BOOT buttons, ADC (V_BAT),                  │
                              │ Buck (7-60V to 5V), LDO (3.3V)                      │
                              │                                                     │
                              └─────────────────────────────────────────────────────┘
```

## Логика мультиплексирования (прошивка)

- **ROS2 мастер активен** — команды от USB передаются на актуаторы
- **RC-перехват** — выделенный RC-канал (переключатель на пульте) мгновенно переключает на RC-управление
- **Failsafe** — при потере USB и RC-сигнала выводится безопасное состояние (газ = 0, руль = нейтраль)

# Интерфейсы

## RC-вход — SBUS / CRSF / PWM

Поддерживаются три протокола, один активен в каждый момент, выбирается 2-битным DIP-переключателем:

| Протокол | Электрика | Скорость / Частота | Проводов | Периферия |
|---|---|---|---|---|
| SBUS | Инвертированный UART | 100 кбод | 1 (только RX) | UART1 (аппаратная инверсия) |
| CRSF | UART | 420 кбод | 2 (TX + RX) | UART1 |
| PWM Input | Импульс 50-400 Гц, 1-2 мс | — | До 4 | RMT (4 RX-канала, разрешение 12.5 нс) |

### Кодировка DIP-переключателя

| DIP [1:0] | Режим | Активные пины |
|---|---|---|
| `00` | SBUS | GPIO4 |
| `01` | CRSF | GPIO4, GPIO5 |
| `10` | PWM Input | GPIO4, GPIO5, GPIO6, GPIO7 |
| `11` | Резерв | — |

### Схема разделения GPIO

4 GPIO данных разделяются между UART1 и RMT через GPIO-матрицу ESP32-S3 (переназначение в рантайме):

| Физический GPIO | Режим SBUS | Режим CRSF | Режим PWM Input | Разъём |
|---|---|---|---|---|
| GPIO4 | UART1_RX (инверт.) | UART1_RX | RMT_RX_CH0 | J2a signal |
| GPIO5 | не используется | UART1_TX | RMT_RX_CH1 | J2b signal |
| GPIO6 | не используется | не используется | RMT_RX_CH2 | J2c signal |
| GPIO7 | не используется | не используется | RMT_RX_CH3 | J2d signal |

**Количество GPIO:** 4 данных + 2 DIP-переключатель = 6 GPIO всего.

## PWM-выходы (актуаторы)

4 канала, стандартный PWM-сигнал для сервоприводов/ESC.

| Параметр | Значение |
|---|---|
| Каналы | 4 (ch1-ch4) |
| Сигнал | 50-400 Гц, импульс 1-2 мс |
| Периферия | MCPWM (2 группы × 3 таймера × 2 оператора = 12 доступно) |
| GPIO | 4 |

## Шина CAN

| Параметр | Значение |
|---|---|
| Контроллер | Встроенный TWAI ESP32-S3 (CAN 2.0) |
| Трансивер | Внешний — SN65HVD230 или MCP2551 |
| GPIO | 2 (TX + RX) |
| Основное применение | Моторконтроллеры VESC (multi-drop, уникальные ID) |

## Последовательный порт (UART2 — TTL / RS-232 / RS-485)

Выбор физического уровня через джампер. Все три цепи трансиверов распаяны на плате; джампер подключает одну из них к разъёму J8.

| Режим | Микросхема трансивера | Электрика |
|---|---|---|
| TTL (3.3В) | Нет (прямое подключение) | 3.3В логика, TX + RX |
| RS-232 | MAX3232 / SP3232 | ±3-12В, TX + RX |
| RS-485 | MAX485 / SP3485 | Дифференциальный A + B (полудуплекс) |

### Маршрутизация сигналов

```
ESP32-S3 UART2
    │
    ├─ TX ──┬── [direct] ─────────────────── TTL TX  (3.3V)
    │       ├── [MAX3232 T_IN → T_OUT] ───── RS-232 TX (±12V)
    │       └── [MAX485 DI] ──────────────── RS-485 A/B (via DE)
    │            Selected by pin jumper
    │
    ├─ RX ──┬── [direct] ─────────────────── TTL RX  (3.3V)
    │       ├── [MAX3232 R_OUT ← R_IN] ───── RS-232 RX (±12V)
    │       └── [MAX485 RO] ──────────────── RS-485 A/B (via RE)
    │            Selected by pin jumper
    │
    └─ DE/RE GPIO ──▶ MAX485 DE + RE pins (active only in RS-485 mode)
```

### Управление направлением RS-485

DE и RE объединены, управляются одним GPIO:
- **High** → передача (драйвер включён)
- **Low** → приём (приёмник включён)

**Количество GPIO:** 2 (UART2 TX + RX) + 1 (DE/RE) = 3 GPIO. Джампер не требует GPIO.

## USB OTG

| Параметр | Значение |
|---|---|
| Функция | Связь с ROS2 мастером (USB CDC serial / micro-ROS) + прошивка |
| GPIO | 2 (GPIO19, GPIO20 — фиксированные) |
| Скорость | USB 1.1 Full Speed (12 Мбит/с) |

# Бюджет GPIO

| # | Интерфейс | GPIO | Примечания |
|---|---|---|---|
| 1 | USB OTG | 2 | GPIO19, GPIO20 (фиксированные) |
| 2 | UART0 (отладка) | 2 | GPIO43, GPIO44 (фиксированные) |
| 3 | RC-вход, линии данных | 4 | Разделение UART1/RMT через GPIO-матрицу |
| 4 | Выбор режима RC (DIP) | 2 | GPIO21 + GPIO46 (strapping, input-only) |
| 5 | UART2 (последовательный порт) | 2 | TX + RX через трансивер |
| 6 | RS-485 DE/RE | 1 | Управление направлением MAX485 |
| 7 | Шина CAN (TWAI) | 2 | TX + RX к трансиверу |
| 8 | PWM-выходы актуаторов | 4 | ch1-ch4 |
| 9 | LED TX/RX | 1 | Активность USB |
| 10 | LED статус | 1 | Двухцветный светодиод |
| 11 | ADC напряжение АКБ | 1 | Вход резистивного делителя |
| | **Итого выделено** | **22** | |
| | **Доступно на модуле** | **29** | 25 безопасных + 4 strapping |
| | **GPIO breakout (J10)** | **7** | Свободные — назначаются пользователем |

## Назначение выводов МК

Рекомендуемое распределение GPIO. GPIO-матрица ESP32-S3 позволяет переназначать UART, MCPWM, RMT, TWAI, I2C и SPI на любой GPIO в рантайме — только USB (GPIO19/20) жёстко привязан. Назначения ниже выбраны с учётом ограничений strapping-пинов и конфликта ADC2/WiFi.

**Strapping-пины** (активны только при загрузке, после загрузки используются как обычные GPIO):
- GPIO0 — выбор режима загрузки (1=нормальный, 0=прошивка). Используется для кнопки BOOT.
- GPIO3 — источник JTAG-сигнала (по умолчанию high=отключён). Оставить свободным или подтянуть к high.
- GPIO45 — напряжение VDD_SPI (должен быть low для 3.3В на N16R8). Подтянуть к low внешне.
- GPIO46 — детализация boot-лога (input-only). Безопасен для DIP-переключателя.

**Примечание по ADC:** ADC2 (GPIO11-20) не работает при активном WiFi. Измерение напряжения АКБ использует ADC1 (GPIO1-10).

| GPIO | Функция на плате | Напр. | Периферия | Разъём / компонент |
|---|---|---|---|---|
| GPIO0 | Кнопка BOOT | Вход | Strapping | Тактовая кнопка (10k pull-up, 100nF) |
| GPIO1 | ADC напряжение АКБ | Вход | ADC1_CH0 | Резистивный делитель от V_BAT |
| GPIO2 | PWM ch1 | Выход | MCPWM0 | J3 signal |
| GPIO3 | (резерв) | — | Strapping | NC — подтяжка к high (10k) для отключения JTAG |
| GPIO4 | RC данные A | I/O | UART1_RX / RMT_CH0 | J2a signal |
| GPIO5 | RC данные B | I/O | UART1_TX / RMT_CH1 | J2b signal |
| GPIO6 | RC данные C | Вход | RMT_CH2 | J2c signal |
| GPIO7 | RC данные D | Вход | RMT_CH3 | J2d signal |
| GPIO8 | RS-485 DE/RE | Выход | GPIO | MAX485 DE+RE (активен в режиме RS-485) |
| GPIO9 | CAN TX | Выход | TWAI_TX | Трансивер CAN TXD → J7 |
| GPIO10 | CAN RX | Вход | TWAI_RX | Трансивер CAN RXD → J7 |
| GPIO11 | PWM ch2 | Выход | MCPWM0 | J4 signal |
| GPIO12 | PWM ch3 | Выход | MCPWM1 | J5 signal |
| GPIO13 | PWM ch4 | Выход | MCPWM1 | J6 signal |
| GPIO14 | GPIO breakout 1 | I/O | Определяется пользователем | J10 pin 1 |
| GPIO15 | GPIO breakout 2 | I/O | Определяется пользователем | J10 pin 2 |
| GPIO16 | GPIO breakout 3 | I/O | Определяется пользователем | J10 pin 3 |
| GPIO17 | UART2 TX | Выход | UART2_TX | Трансивер → J8 |
| GPIO18 | UART2 RX | Вход | UART2_RX | Трансивер → J8 |
| GPIO19 | USB D− | I/O | USB_OTG | J1 USB-C (фиксированный) |
| GPIO20 | USB D+ | I/O | USB_OTG | J1 USB-C (фиксированный) |
| GPIO21 | DIP-переключатель бит 1 | Вход | GPIO | DIP (выбор режима RC) |
| GPIO26-37 | — | — | Octal SPI | Внутренние flash/PSRAM (N16R8) — недоступны |
| GPIO38 | GPIO breakout 4 | I/O | Определяется пользователем | J10 pin 4 |
| GPIO39 | GPIO breakout 5 | I/O | Определяется пользователем | J10 pin 5 |
| GPIO40 | GPIO breakout 6 | I/O | Определяется пользователем | J10 pin 6 |
| GPIO41 | GPIO breakout 7 | I/O | Определяется пользователем | J10 pin 7 |
| GPIO42 | LED TX/RX | Выход | GPIO | Синий LED (активность USB) |
| GPIO43 | UART0 TX | Выход | UART0_TX | Отладочная консоль (фиксированный) |
| GPIO44 | UART0 RX | Вход | UART0_RX | Отладочная консоль (фиксированный) |
| GPIO45 | (резерв) | — | Strapping | NC — подтяжка к low (10k) для 3.3В VDD_SPI |
| GPIO46 | DIP-переключатель бит 0 | Вход | GPIO | DIP (выбор режима RC). Input-only. |
| GPIO47 | LED статус | Выход | GPIO | Двухцветный LED (heartbeat / fault) |
| GPIO48 | (резерв) | — | — | NC или тестовая площадка |

**Итого:** 22 выделено + 7 breakout (J10) + 1 BOOT + 3 резерв = 33 вывода модуля.

## Бюджет UART

| UART | Назначение |
|---|---|
| UART0 | Отладочная консоль / прошивка |
| UART1 | RC-вход — SBUS или CRSF (GPIO разделяются с RMT в режиме PWM) |
| UART2 | Последовательный порт (J8) — TTL / RS-232 / RS-485 |

# Разъёмы

## Сводная таблица

| Разъём | Тип | Контактов | Назначение |
|---|---|---|---|
| J1 | USB-C | — | ROS2 мастер + питание 5В + прошивка |
| J2a-J2d | 4× 3-pin JR (2.54 мм) | 3 каждый | RC-вход (SBUS/CRSF/PWM) |
| J3-J6 | 3-pin JR (2.54 мм) | 3 каждый | PWM-выходы актуаторов ch1-ch4 |
| J7 | JST-GH 4-pin (1.25 мм) | 4 | Шина CAN |
| J8 | JST-GH 5-pin (1.25 мм) | 5 | Последовательный порт (TTL/RS-232/RS-485) |
| J9 | XT30 male | 2 | Вход питания от АКБ |
| J10 | 2×5 pin header (2.54 мм) | 10 | GPIO breakout |

## J1 — USB-C

USB CDC serial для связи с ROS2 мастером. Также обеспечивает:
- Вход питания 5В при разработке (от USB хоста)
- Прошивку и отладочную консоль (UART0)

При подключённой АКБ (J9) USB работает только как канал данных. Схема ORing предотвращает конфликты (см. раздел Питание).

## J2a-J2d — RC-вход (4× разъёма JR)

Порядок контактов: Signal / +5V / GND (стандарт JR/Hitec). Все четыре разъёма объединены по +5V и GND.

| Режим | Используемые разъёмы | Маршрутизация сигнала |
|---|---|---|
| SBUS | Только J2a | J2a signal → UART1_RX (инвертированный) |
| CRSF | J2a + J2b | J2a signal → UART1_RX, J2b signal → UART1_TX |
| PWM | J2a-J2d | J2a-J2d signals → RMT_RX_CH0-CH3 |

2-битный DIP-переключатель рядом с J2a-J2d выбирает режим.

## J3-J6 — PWM-выходы актуаторов (разъёмы JR)

Порядок контактов: Signal / +5V / GND. Четыре идентичных выхода для сервоприводов/ESC.

Шина +5V на J3-J6 объединена. Питание от регулятора платы или внешнего BEC. **Паяемая перемычка** для изоляции шины +5V сервоприводов от +5V платы (предотвращает обратное питание от внешнего BEC).

## J7 — Шина CAN (JST-GH 4-pin)

| Контакт | Сигнал |
|---|---|
| 1 | +5V |
| 2 | CANH |
| 3 | CANL |
| 4 | GND |

## J8 — Последовательный порт (JST-GH 5-pin)

Сигналы на контактах 1-2 зависят от выбранного физического уровня (джампер):

| Контакт | Режим TTL | Режим RS-232 | Режим RS-485 |
|---|---|---|---|
| 1 | TX (3.3В) | TX (±12В) | A (дифф. +) |
| 2 | RX (3.3В) | RX (±12В) | B (дифф. −) |
| 3 | +5V | +5V | +5V |
| 4 | +3.3V | — | — |
| 5 | GND | GND | GND |

**Терминация RS-485:** паяемая перемычка 120 Ом между контактами 1 и 2 (A/B) для терминации конца шины.

## J9 — Вход питания от АКБ (XT30)

| Параметр | Значение |
|---|---|
| Разъём | XT30 male |
| Входное напряжение | 7-60В (от 2S LiPo до 13S Li-ion) |
| Целевая АКБ | 48В номинал (13S Li-ion, реально 39-55В) |
| Номинальный ток | 30А непрерывно |

Силовое питание моторов подаётся напрямую на VESC, а не через эту плату.

## J10 — GPIO Breakout (2×5 pin header)

| Контакт | Сигнал |
|---|---|
| 1-7 | GPIO 1-7 (свободные) |
| 8 | +3.3V |
| 9 | +5V |
| 10 | GND |

# Компоненты на плате

## Светодиоды индикации

| LED | Цвет | Функция | GPIO |
|---|---|---|---|
| Power | Зелёный | Плата запитана. Подключён к шине питания через резистор. | Нет |
| TX/RX | Синий | Активность обмена по USB | 1 |
| Status | Красный/зелёный | Зелёное мигание = heartbeat. Красный = ошибка. | 1 (двухцветный LED) |

## Кнопки

| Кнопка | Подключение | Функция |
|---|---|---|
| RESET | Пин EN (active low, 10k pull-up к 3.3В, 100 нФ) | Сброс платы |
| BOOT | GPIO0 (active low, 10k pull-up к 3.3В, 100 нФ) | Удерживать при RESET → режим прошивки USB |

GPIO0 — strapping-пин, не расходует бюджет GPIO приложения.

## DIP-переключатель (2-бит)

Рядом с J2a-J2d. Выбирает протокол RC-входа (см. раздел RC-вход). 2 GPIO, считывается при загрузке.

## Джампер выбора режима (3 позиции)

Выбирает физический уровень последовательного порта: TTL / RS-232 / RS-485 (см. раздел Последовательный порт). GPIO не требуется.

# Система питания

## Архитектура питания

```
                    ┌─────────────────────────────────────────────────────┐
                    │                  ROS2-AP Board                      │
                    │                                                     │
 Battery ──XT30──▶  │ ─▶ Reverse polarity protection ─▶ V_BAT bus         │
 (7-60V)            │                                      │              │
                    │                                      │              │
                    │                                      ▼              │
                    │                                Buck converter       │
                    │                                (7-60V → 5V)         │
                    │                                      │              │
                    │                                      ▼              │
 USB-C ──────────▶  │ ─▶ 5V_USB ──▶ OR gate ──▶ 5V rail                   │
 (5V, data+power)   │                              │                      │
                    │                    ┌─────────┤                      │
                    │                    ▼         ▼                      │
                    │               LDO (3.3V)  Servo rail (J3-J6)        │
                    │                    │        (isolatable via         │
                    │                    ▼         solder jumper)         │
                    │              3.3V rail                              │
                    │              (ESP32-S3, serial port, GPIO breakout) │
                    │                                                     │
                    │   ADC ◀── resistor divider ◀── V_BAT                │
                    └─────────────────────────────────────────────────────┘
```

## Шины питания

| Шина | Напряжение | Источник | Потребители |
|---|---|---|---|
| V_BAT | 7-60В | J9 (XT30) | Только ADC-измерение |
| 5V | 5.0В | Buck от V_BAT или USB 5В (ORing) | ESP32-S3, шина сервоприводов, RC-приёмник (J2), CAN-трансивер, трансиверы serial |
| 3.3V | 3.3В | LDO от 5В | Ядро ESP32-S3, TTL serial, периферия GPIO breakout |

## Бюджет тока 5В

| Потребитель | Типичный | Пиковый |
|---|---|---|
| Модуль ESP32-S3 | 250 мА | 500 мА |
| RC-приёмник (J2 +5V) | 50 мА | 100 мА |
| CAN-трансивер | 50 мА | 75 мА |
| Трансиверы serial (MAX3232 + MAX485) | 20 мА | 30 мА |
| LED индикации | 20 мА | 40 мА |
| Периферия GPIO breakout (через LDO 3.3В) | 50 мА | 150 мА |
| **Итого плата (без сервоприводов)** | **~440 мА** | **~895 мА** |
| Сервоприводы (если на шине платы) | 500 мА | 3 A+ |
| **Итого плата (с сервоприводами)** | **~1 А** | **~4 А** |

## Buck-преобразователь (V_BAT → 5В)

| Параметр | Спецификация |
|---|---|
| Входное напряжение | 7-60В |
| Выходное напряжение | 5.0В |
| Выходной ток | Минимум 3А (рекомендуется 5А с запасом для сервоприводов) |
| КПД | >85% во всём диапазоне нагрузок |
| Частота коммутации | 500 кГц+ |

Кандидаты:

| Микросхема | Производитель | V_in макс | I_out |
|---|---|---|---|
| TPS54560 | TI | 60В | 5А |
| MP9486 | MPS | 80В | 3.5А |
| LMR36015 | TI | 60В | 1.5А |

## LDO 3.3В (5В → 3.3В)

| Параметр | Спецификация |
|---|---|
| Вход | Шина 5В |
| Выход | 3.3В |
| Ток | Минимум 500 мА |
| Dropout | <500 мВ |

Внешний LDO питает шину 3.3В для периферии — разгружает внутренний регулятор модуля.

Кандидаты: AMS1117-3.3 или AP2112K-3.3.

## ORing USB-питания

Диод Шоттки или контроллер идеального диода выбирает между USB 5В и 5В от buck-преобразователя:

- **АКБ подключена:** Buck питает шину 5В. Диод предотвращает обратное питание USB-хоста.
- **Только USB:** USB 5В питает плату для разработки/прошивки. Сервоприводы недоступны (недостаточный ток).
- **Оба подключены:** Buck выигрывает (более высокое напряжение после падения на диоде).

## Защита от обратной полярности

N-канальный MOSFET в цепи земли, затвор управляется V_BAT.

| Параметр | Требование |
|---|---|
| V_DS | ≥100В |
| R_DS(on) | Низкое (минимизировать падение и нагрев) |
| Кандидат | SQJ482EP или аналог |

## Измерение напряжения АКБ

| Параметр | Значение |
|---|---|
| Метод | Резистивный делитель → ADC ESP32-S3 (12 бит, 0-3.3В) |
| Коэффициент деления | 20:1 (190к + 10к) — отображает 0-60В в 0-3В |
| Фильтрация | 100 нФ на входе ADC |
