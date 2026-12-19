# ICD_DRILL — Interface Control Document (`FROZEN v1.0`)

- **Status:** `FROZEN v1.0` (zgodny z `ICD_DRILL_sygnaly_CAN_ROS2-v4.xlsx` oraz `ICD_DRILL.md` — wiążący kontrakt nadrzędny względem notatek i transkrypcji ze spotkań)
- **Właściciel (Software):** Wookie / PUTLunarTeam Software
- **Interfejs sprzętowy (Hardware):** Sekcja Wiertła / Elektronika (STM32)
- **Kontekst ERC:** Deep/Surface Sampling — wymóg odwiertu >= 300 mm (0.30 m) oraz pokładowego pomiaru masy próbki (> 100 g).

---

## 1. Parametry globalne magistrali CAN (Warstwa fizyczna i łącza)

| Parametr | Wymagana wartość | Uwagi |
| :--- | :--- | :--- |
| Standard | Classic CAN 2.0A | Max 8 bajtów payloadu na ramkę (DLC 0–8) |
| Prędkość (Bitrate) | **500 kbps** (`500 000 bps`) | Standard dla całego łazika |
| Format ID | **11-bit (Standard ID)** | Niższe ID = wyższy priorytet arbitrażu |
| Kolejność bajtów | **Little-Endian** (LSB first) | Natywne dla STM32 i PC (x86/ARM) |
| Terminacja | 120 Ω na obu końcach magistrali | Po stronie hardware |
| Watchdog (MCU) | **500 ms** | Brak ramki `DRILL_CMD` (`0x201`) przez 500 ms -> natychmiastowy STOP napędów wiertła |
| Watchdog (PC) | **500 ms** | Brak ramek `0x210`/`0x211` przez 500 ms -> stan `BUS_TIMEOUT` w `/drill/state` i logach |
| Okres komend (`0x201`) | **50 ms (20 Hz)** | Podtrzymuje watchdog MCU (10× szybciej niż próg 500 ms) |
| Okres `DRILL_STATUS` (`0x210`) | **50 ms (20 Hz)** | Zalecany okres nadawania z STM32 |
| Okres `PAYLOAD_SENSORS` (`0x211`) | **200 ms (5 Hz)** | Odczyt masy z HX711 i temperatury silnika |
| Interfejs na PC | Natywny **SocketCAN** (`can0` / `vcan0`) | Adapter USB-CAN ze sterownikiem `gs_usb` (np. CANable / PCAN-USB); bez konwersji UART-CAN po stronie PC |

### Rezerwacja puli CAN ID dla całego łazika
- `0x000–0x0FF` — System globalny, E-Stop, Heartbeat
- `0x100–0x1FF` — Jazda / Napęd
- **`0x200–0x2FF` — Wiertło i Ładunek (ten dokument)**
- `0x300–0x3FF` — Ramię robotyczne

---

## 2. Tabela ramek CAN 2.0A (`FROZEN v1.0`)

| CAN ID (hex) | CAN ID (dec) | Priorytet | Kierunek | Nazwa ramki | DLC [B] | Częstotliwość [Hz] | Rozmiar ramki CAN [bit] (nom / worst) | Obciążenie @ 500 kbps (worst) |
| :--- | :---: | :---: | :--- | :--- | :---: | :---: | :---: | :---: |
| `0x001` | 1 | Krytyczny | PC -> ALL | `GLOBAL_ESTOP` | 1 | zdarzeniowo | 55 / 65 | zdarzeniowo |
| `0x201` | 513 | Wysoki | PC -> STM32 | `DRILL_CMD` | 6 | 20 Hz (`50 ms`) | 95 / 115 | 0.460% |
| `0x210` | 528 | Średni | STM32 -> PC | `DRILL_STATUS` | 8 | 20 Hz (`50 ms`) | 111 / 135 | 0.540% |
| `0x211` | 529 | Niski | STM32 -> PC | `PAYLOAD_SENSORS` | 6 | 5 Hz (`200 ms`) | 95 / 115 | 0.115% |
| **SUMA** | — | — | Ruch cykliczny | — | — | — | — | **1.115%** (nom. **0.919%**, < 1.5%) |

---

## 3. Szczegółowa mapa bajtów (Little-Endian)

### 3.1. `0x001` — `GLOBAL_ESTOP` (PC -> ALL, DLC = 1)
| Bajty | Rozmiar | Nazwa pola | Typ | Jednostka | Wartości |
| :---: | :---: | :--- | :--- | :--- | :--- |
| `B0` | 1 B | `estop_trigger` | `uint8_t` | flaga | `0x01` = natychmiastowe zatrzymanie awaryjne wszystkich napędów (STM32 przechodzi w stan `ERROR`, `error_code = 4 ESTOP`) |

*Uwaga dotycząca zwolnienia E-Stop:* `ICD_DRILL v1.0` definiuje wyłącznie flagę wyzwolenia `0x01` na `0x001`. Opublikowanie `false` na `/estop` zdejmuje lokalny zatrzask w `drill_driver_node` i wysyła ramkę `0x201 IDLE` (bez niedokumentowanej ramki `0x001#00`).

### 3.2. `0x201` — `DRILL_CMD` (PC -> STM32, DLC = 6, 20 Hz)
| Bajty | Rozmiar | Nazwa pola | Typ | Jednostka | Wartości / Enumeracja |
| :---: | :---: | :--- | :--- | :--- | :--- |
| `B0` | 1 B | `command` | `uint8_t` (`DrillCommand`) | enum | `0 = IDLE`, `1 = MANUAL`, `2 = AUTO_DRILL`, `3 = RETRACT`, `4 = TARE_SCALE` |
| `B1` | 1 B | `seq_id` | `uint8_t` | licznik | ID żądania (`1..255`), inkrementowane przy każdej nowej akcji (parowanie z `last_seq_id` w `0x210`) |
| `B2–B3` | 2 B | `target_rpm` | `int16_t` LE | RPM | Zadana prędkość obrotowa wrzeciona `[-32768 .. +32767 RPM]` (znak określa kierunek) |
| `B4–B5` | 2 B | `target_feed_mm_s` | `int16_t` LE | mm/s | Zadana prędkość posuwu liniowego osi Z `[-32768 .. +32767 mm/s]` (`+` w dół / wiercenie, `-` w górę / wyciąganie) |

### 3.3. `0x210` — `DRILL_STATUS` (STM32 -> PC, DLC = 8, 20 Hz)
| Bajty | Rozmiar | Nazwa pola | Typ | Jednostka | Wartości / Enumeracja |
| :---: | :---: | :--- | :--- | :--- | :--- |
| `B0` | 1 B | `exec_state` | `uint8_t` (`DrillExecState`) | enum | `0 = IDLE`, `1 = IN_PROGRESS`, `2 = DONE`, `3 = ERROR` |
| `B1` | 1 B | `last_seq_id` | `uint8_t` | licznik | Echo `seq_id` ostatniej odebranej przez STM32 komendy z ramki `0x201` |
| `B2` | 1 B | `error_code` | `uint8_t` (`DrillErrorCode`) | enum | `0 = OK`, `1 = TIMEOUT`, `2 = OVERCURRENT`, `3 = LIMIT_HIT`, `4 = ESTOP` |
| `B3` | 1 B | `limit_switches` | `uint8_t` (bitmask) | maska bitowa | `bit0 (0x01) = LIMIT_TOP_BIT` (góra), `bit1 (0x02) = LIMIT_BOTTOM_BIT` (dół) |
| `B4–B5` | 2 B | `current_depth_mm` | `int16_t` LE | mm | Aktualna głębokość / pozycja liniowa w `mm` (w układzie open-loop estymowana z kroków napędu; w ROS 2 przeliczana na `[m]`: `* 0.001`) |
| `B6–B7` | 2 B | `motor_current_ma` | `uint16_t` LE | mA | Aktualny pobór prądu silnika głównego `[0 .. 65535 mA]` |

### 3.4. `0x211` — `PAYLOAD_SENSORS` (STM32 -> PC, DLC = 6, 5 Hz)
| Bajty | Rozmiar | Nazwa pola | Typ | Jednostka | Opis |
| :---: | :---: | :--- | :--- | :--- | :--- |
| `B0–B3` | 4 B | `sample_weight_g` | `float` (IEEE-754 32-bit) LE | g | Masa pobranej próbki z tensometru HX711 (wymóg ERC > 100 g) |
| `B4–B5` | 2 B | `motor_temp_deci_c` | `int16_t` LE | `0.1 °C` | Temperatura silnika w dziesiątych częściach °C (np. `345` = `34.5 °C`) |

*Kontrola sumy DLC:* `0x001` (1 B) + `0x201` (6 B) + `0x210` (8 B) + `0x211` (6 B) = **21 B**.

### Mechanizm potwierdzania wykonania (Handshake)
1. Każda nowa akcja `/drill/execute` inkrementuje licznik `seq_id` (`1..255`).
2. Podczas wykonywania akcji STM32 okresowo wysyła `DRILL_STATUS` (`0x210`) z `exec_state = IN_PROGRESS (1)` oraz `last_seq_id == seq_id`.
3. Po zakończeniu STM32 wysyła `DONE (2)` albo `ERROR (3)` (z niezerowym `error_code`).
4. Po stronie ROS 2 obowiązuje konfigurowalny `action_timeout_sec` (domyślnie `30.0 s`, może być nadpisany per `Goal.timeout_sec`).

---

## 4. Kontrakt po stronie ROS 2 (Architektura Black-Box)

- **Docelowy katalog PR:** `software/drill/`
- **Pakiet ROS 2:** `drill_control` (ROS 2 Humble, zgodny źródłowo C++17 z Jazzy)
- **Główny węzeł:** `drill_driver_node`

### Interfejs ROS 2 (domyślny, `monorepo_remaps:=false`)

| Kategoria | Kanał ROS 2 | Kierunek | Typ | Powiązana ramka CAN | Jednostka / Pola |
| :--- | :--- | :---: | :--- | :--- | :--- |
| Topic (Telemetria) | `/drill/state` | OUT | `diagnostic_msgs/msg/DiagnosticStatus` | `0x210` + `0x211` + `/estop` | `level` (`OK`/`ERROR`), `message` (`IDLE`/`IN_PROGRESS`/`DONE`/`ERROR`/`ESTOP`/`BUS_TIMEOUT`), KeyValue: `state`, `seq_id`, `error_code`, `limit_top`, `limit_bottom`, `current_ma`, `depth_m`, `sample_weight_g`, `motor_temp_c` |
| Topic (Telemetria) | `/drill/depth` | OUT | `std_msgs/msg/Float32` | `0x210` (`B4–B5`) | metry `[m]` (`mm * 0.001`, wymóg ERC >= `0.30 m`) |
| Topic (Telemetria) | `/drill/weight` | OUT | `std_msgs/msg/Float32` | `0x211` (`B0–B3`) | gramy `[g]` (HX711, publikowany przy każdej ramce `0x211`) |
| Topic (Bezpieczeństwo) | `/estop` | IN | `std_msgs/msg/Bool` | `0x001` (`B0=0x01`) | `true`: wysyła `0x001#01`, abortuje akcję (`ESTOP`, code `4`), blokuje nowe cele i wysyła `IDLE`; `false`: zwalnia zatrzask |
| ROS 2 Action | `/drill/execute` | Server | `drill_control/action/DrillExecute` | TX `0x201` / RX `0x210` | Goal: `command`, `target_rpm`, `target_feed_mm_s`, `timeout_sec`; Result: `success`, `final_status`, `status_text`, `error_code`, `final_depth_m`, `sample_weight_g`; Feedback: `status`, `status_text`, `seq_id`, `current_depth_m`, `current_ma`, `limit_switches` |
| Rozszerzenie opcjonalne | `/drill/cmd_manual` | IN | `geometry_msgs/msg/Twist` | TX `0x201` (`MANUAL=1`) | `linear.x` = posuw osi Z `[mm/s]`, `angular.z` = obroty `[RPM]` (dla opcjonalnego `drill_teleop_node`, watchdog `manual_timeout_ms = 200 ms`) |

*Opcjonalne flagi uruchomieniowe (`drill_bringup.launch.py`):*
- `monorepo_remaps:=true` (domyślnie `false`) — remapuje `/estop -> /estop_lock` oraz `/drill/weight -> /weight` w przypadku integracji ze szyną zewnętrznego monorepo.
- `enable_teleop:=true` (domyślnie `false`) — uruchamia pomocniczy węzeł `drill_teleop_node` do sterowania z pada (`/joy`), spójnie dziedziczący `monorepo_remaps`.

### Parametry konfiguracyjne (`config/drill_config.yaml` / env)

| Parametr ROS 2 | Zmienna środowiskowa | Typ | Domyślna | Testowa (DoD) | Opis |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `can_interface` | `CAN_INTERFACE` | `string` | `"can0"` | `"vcan0"` | Nazwa natywnego interfejsu SocketCAN |
| `action_timeout_sec` | `ACTION_TIMEOUT_SEC` | `double` | `30.0` | `5.0` (lub per Goal) | Maksymalny czas oczekiwania na `DONE`/`ERROR` z STM32 |
| `log_file_path` | `LOG_FILE_PATH` | `string` | `"/tmp/drill_driver.log"` | `"/tmp/drill_dod_icd_test_*.log"` | Ścieżka pliku logów audytowych |
| `cmd_period_ms` | — | `int` | `50` | `50` | Okres cyklicznej wysyłki `0x201` (20 Hz) i diagnostyki `/drill/state` |
| `bus_watchdog_ms` | — | `int` | `500` | `500` | Próg ciszy na magistrali CAN (`BUS_TIMEOUT`) |
| `manual_timeout_ms` | — | `int` | `200` | `200` | Czas zaniku `/drill/cmd_manual` do powrotu do `IDLE` (rozszerzenie teleop) |

### Format logów zdarzeń
```text
[YYYY-MM-DD HH:MM:SS.mmm] [EVENT] <szczegóły>
```
Rejestrowane zdarzenia m.in.: `START`, `CMD`, `STATE`, `DONE`, `ERROR`, `ESTOP`, `ESTOP_RELEASE`, `CANCEL`, `TIMEOUT`, `BUS_TIMEOUT`, `RECOVERED`, `REJECT`, `MANUAL_START`, `MANUAL_TIMEOUT`, `STOP`.

---

## 5. Konteneryzacja i kryteria odbioru (DoD)

1. Samodzielny obraz Docker (`software/drill/Dockerfile`, kontekst budowania `software/drill/`, `network_mode: host`) — czysty `docker build` bez zewnętrznych zależności na hoście.
2. Skrypt testowy `software/drill/scripts/run_dod_tests.py` na `vcan0` weryfikuje m.in.:
   - poprawny cykl `AUTO_DRILL` (`IN_PROGRESS` Feedback -> `DONE`, `depth >= 0.30 m`, `weight > 100 g`, komplet kluczy `/drill/state`),
   - błąd MCU (`OVERCURRENT` -> `ERROR`, `error_code = 2`),
   - ciszę na magistrali (`BUS_TIMEOUT` na `/drill/state` + `TIMEOUT` akcji po stronie PC, `error_code = 1`),
   - zatrzymanie awaryjne `/estop` (surowa ramka `0x001` DLC=1 `B0=0x01` na CAN + abort akcji z `error_code = 4`),
   - blokadę/zwolnienie `/estop` i `RETRACT` (`command = 3`),
   - tarowanie wagi `TARE_SCALE` (`command = 4`),
   - anulowanie `CANCEL` (`0x201 IDLE`),
   - sterowanie ręczne `/drill/cmd_manual` (`MANUAL` -> `MANUAL_TIMEOUT` -> `IDLE`),
   - poprawność `drill_bringup.launch.py`, format logów, wartości DLC wszystkich ramek (`0x001=1`, `0x201=6`, `0x210=8`, `0x211=6`) oraz częstotliwość `0x211` (~5 Hz).
