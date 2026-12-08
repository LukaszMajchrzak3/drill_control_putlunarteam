# ICD_DRILL — Interface Control Document (FROZEN v1.0)

## 1. Parametry warstwy fizycznej i łącza danych
- **Protokół:** Classic CAN 2.0A (Standard 11-bit Identifier)
- **Przepływność (Bitrate):** `500 000 bps` (`500 kbps`)
- **Kolejność bajtów (Endianness):** `Little-Endian` (LSB first)
- **Interfejs Linux:** `SocketCAN` (`can0` na łaziku, `vcan0` w testach)
- **Okres nadawania komend (`0x201`):** `50 ms` (`20 Hz`)
- **Okres nadawania telemetrii (`0x210`, `0x211`):** `50 ms` (`20 Hz`)
- **Watchdog magistrali po stronie PC:** `500 ms` (brak ramek `0x210`/`0x211` wywołuje `BUS_TIMEOUT`)
- **Watchdog trybu manualnego po stronie PC:** `200 ms` (zanik `/drill/cmd_manual` wymusza `IDLE`)

---

## 2. Mapa ramek CAN (11-bit ID)

### 2.1. `0x001` — `GLOBAL_ESTOP` (PC -> STM32, DLC = 1)
Ramka najwyższego priorytetu wymuszająca natychmiastowe odcięcie zasilania napędów przez STM32.

| Bajt | Typ | Nazwa | Opis |
| :---: | :---: | :--- | :--- |
| `0` | `uint8` | `estop_active` | `0x01` = Aktywny E-STOP (natychmiastowy stop), `0x00` = Brak blokady |

---

### 2.2. `0x201` — `DRILL_CMD` (PC -> STM32, DLC = 8)
Cykliczna ramka sterująca wysyłana przez `drill_driver_node` co `50 ms`.

| Bajty | Typ | Nazwa | Jednostka / Wartości |
| :---: | :---: | :--- | :--- |
| `0` | `uint8` | `command` | `0=IDLE`, `1=MANUAL`, `2=AUTO_DRILL`, `3=RETRACT`, `4=RESET_ERROR` |
| `1` | `uint8` | `seq_id` | Numer sekwencyjny komendy / akcji (`0..255`) |
| `2..3` | `int16` | `target_rpm` | Zadana prędkość obrotowa wrzeciona (`RPM`, znak określa kierunek) |
| `4..5` | `int16` | `target_feed_mm_s` | Zadany posuw osi wiertła `Z1` (`mm/s`, wartość ujemna = wysuw/powrót) |
| `6..7` | `int16` | `target_module_feed_mm_s` | Zadany posuw modułu `Z2` (`mm/s`) |

---

### 2.3. `0x210` — `DRILL_STATUS` (STM32 -> PC, DLC = 8)
Główna ramka stanu maszyny stanów wiertła oraz odczytów z enkodera i czujnika prądu.

| Bajty | Typ | Nazwa | Jednostka / Wartości |
| :---: | :---: | :--- | :--- |
| `0` | `uint8` | `status` | `0=IDLE`, `1=IN_PROGRESS`, `2=DONE`, `3=ERROR` |
| `1` | `uint8` | `error_code` | `0=OK`, `1=TIMEOUT`, `2=OVERCURRENT`, `3=STALL`, `4=LIMIT_HIT`, `5=ESTOP` |
| `2` | `uint8` | `limit_switches` | Maska bitowa krańcówek (`bit0`: góra Z1, `bit1`: dół Z1, `bit2`: góra Z2, `bit3`: dół Z2) |
| `3` | `uint8` | `seq_id` | Echo `seq_id` aktualnie realizowanej komendy |
| `4..5` | `int16` | `depth_mm` | Aktualna głębokość odwiertu w `mm` (`depth_m = depth_mm / 1000.0`) |
| `6..7` | `uint16` | `current_ma` | Pobór prądu napędu wrzeciona/posuwu w `mA` |

---

### 2.4. `0x211` — `PAYLOAD_SENSORS` (STM32 -> PC, DLC = 6)
Ramka telemetryczna z tensometru (HX711) oraz czujnika temperatury silnika.

| Bajty | Typ | Nazwa | Jednostka / Wartości |
| :---: | :---: | :--- | :--- |
| `0..3` | `float32` | `sample_weight_g` | Masa pobranej próbki w gramach (`g`, IEEE-754 Little-Endian) |
| `4..5` | `int16` | `motor_temp_deci_c` | Temperatura silnika w `0.1 °C` (np. `365` = `36.5 °C`) |

---

## 3. Interfejs ROS 2 (`ctr_drill`)

| Kierunek | Nazwa (domyślna / monorepo) | Typ ROS 2 | Opis |
| :--- | :--- | :--- | :--- |
| **Action Server** | `/drill/execute` | `ambition_interfaces/action/DrillExecute` | Realizacja sekwencji `AUTO_DRILL` / `RETRACT` / `RESET_ERROR` z timeoutem |
| **Sub (Safety)** | `/estop_lock` (remap z `/estop`) | `std_msgs/msg/Bool` | Zatrzask E-STOP (`true` -> wysyła `0x001#01` i odrzuca cele) |
| **Sub (Manual)** | `/drill/cmd_manual` | `geometry_msgs/msg/Twist` | `linear.x` = posuw Z1 (`mm/s`), `linear.z` = posuw Z2 (`mm/s`), `angular.z` = obroty (`RPM`) |
| **Pub (State)** | `/drill/state` | `diagnostic_msgs/msg/DiagnosticStatus` | Stan maszyny stanów MCU, kody błędów, prąd i krańcówki |
| **Pub (Depth)** | `/drill/depth` | `std_msgs/msg/Float32` | Aktualna głębokość odwiertu w metrach (`m`) |
| **Pub (Weight)** | `/weight` (remap z `/drill/weight`) | `std_msgs/msg/Float32` | Masa próbki z wagi HX711 w gramach (`g`) |
