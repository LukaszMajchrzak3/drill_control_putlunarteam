# PUTLunarTeam — Moduł Wiertła i Wagi (`drill_control`)

Samodzielny, skonteneryzowany sterownik modułu wiertła i wagi HX711 (**architektura Black-Box: natywny SocketCAN <-> ROS 2**) zgodny z **`ICD_DRILL v1.0 (FROZEN)`**.

## Hierarchia źródeł i zmiany względem wersji v9

Zgodnie z hierarchią źródeł (dokumentacja `ICD_DRILL v1.0 FROZEN` w arkuszu `ICD_DRILL_sygnaly_CAN_ROS2-v4.xlsx` oraz `ICD_DRILL.md` mają najwyższy priorytet; transkrypcje ze spotkań mają najniższy priorytet; projekt `Control/` dla STM32 nie był modyfikowany):

1. **Pełna zgodność ramek CAN 2.0A z `ICD_DRILL v1.0 (FROZEN)` (500 kbps, 11-bit, Little-Endian):**
   - `0x001 GLOBAL_ESTOP` (`DLC = 1`): `B0 = 0x01` (usunięto niedokumentowaną ramkę `0x001#00` przy zwolnieniu).
   - `0x201 DRILL_CMD` (`DLC = 6`, 20 Hz): usunięto pozaspecyfikacyjną oś `Z2` (`target_module_feed_mm_s`); `command=4` to **`TARE_SCALE`** (zamiast `RESET_ERROR`).
   - `0x210 DRILL_STATUS` (`DLC = 8`, 20 Hz): przywrócono kolejność bajtów `B0=exec_state`, `B1=last_seq_id`, `B2=error_code` (`0=OK, 1=TIMEOUT, 2=OVERCURRENT, 3=LIMIT_HIT, 4=ESTOP`), `B3=limit_switches` (`LIMIT_TOP_BIT=0x01`, `LIMIT_BOTTOM_BIT=0x02`).
   - `0x211 PAYLOAD_SENSORS` (`DLC = 6`, **5 Hz / 200 ms**): `sample_weight_g` (`float32`), `motor_temp_deci_c` (`int16`, `0.1 °C`).
2. **Samodzielny pakiet `software/drill/` (`drill_control`):**
   - Definicja akcji `DrillExecute.action` została przeniesiona do `software/drill/action/` (`drill_control/action/DrillExecute`, bez pola `target_module_feed_mm_s`).
   - Usunięto wydzielony pakiet `software/ambition_interfaces/` oraz zduplikowany `software/docker-compose.yml`, dzięki czemu `docker build` działa czysto bezpośrednio w `software/drill/`.
3. **Domyślne topiki i parametry zgodne z `ICD_DRILL v1.0 (FROZEN)`:**
   - `monorepo_remaps` ma teraz wartość domyślną **`false`** (`/estop`, `/drill/weight`, `/drill/depth`, `/drill/state`, `/drill/execute`). Flaga `monorepo_remaps:=true` pozostaje dostępna opcjonalnie (spójnie dla `drill_driver_node` i `drill_teleop_node`).
   - Domyślny `action_timeout_sec` ustawiony na **`30.0 s`** (z możliwością nadpisania per Goal, w YAML lub przez zmienną środowiskową `ACTION_TIMEOUT_SEC`).
4. **Poprawki niezawodności i bezpieczeństwa:**
   - Okresowa publikacja `/drill/state` co `50 ms` (20 Hz), dzięki czemu `BUS_TIMEOUT` i `ESTOP` są widoczne nawet podczas ciszy na magistrali CAN.
   - Publikacja `/drill/weight` natychmiast po odebraniu każdej ramki `0x211`, komplet kluczy diagnostycznych (`state`, `seq_id`, `error_code`, `limit_top`, `limit_bottom`, `current_ma`, `depth_m`, `sample_weight_g`, `motor_temp_c`).
   - Usunięto wyścig danych (odczyt `last_sensors_` poza `state_mutex_` w `controlLoop()`).
   - Dodano obsługę błędów `write()`, `std::clamp` + `std::isfinite` dla komend manualnych, tworzenie katalogu logów, obsługę zmiennych środowiskowych (`CAN_INTERFACE`, `ACTION_TIMEOUT_SEC`, `LOG_FILE_PATH`) oraz `trap` sprzątający w `run_tests.sh`.
   - Rozszerzony `drill_teleop_node` (opcjonalny, `enable_teleop:=false`): brak osi `Z2`, obsługa `RETRACT` i `TARE_SCALE`, nieblokujące wywołania klienta akcji oraz wysyłka ramki zerującej `Twist` po puszczeniu drążków.
   - Zaktualizowano `virtual_stm32.py` (m.in. watchdog MCU 500 ms, `0x211` 5 Hz, `ESTOP -> ERROR/4`, `TARE_SCALE`, krańcówki `LIMIT_TOP_BIT`/`LIMIT_BOTTOM_BIT`) oraz `run_dod_tests.py` (9 asercji z podsłuchem surowego SocketCAN).
   - Usunięto katalogi `__pycache__/` i pliki `.pyc`.

## Struktura repozytorium

```text
drill_control_repo_v10/
├── .gitignore
├── README.md
├── docs/
│   └── icd/
│       └── ICD_DRILL.md                       # Zamrożony kontrakt CAN i ROS 2 (FROZEN v1.0)
└── software/
    └── drill/                                 # Samodzielny pakiet drill_control (docelowa ścieżka PR)
        ├── .dockerignore
        ├── CMakeLists.txt
        ├── Dockerfile
        ├── docker-compose.yml
        ├── package.xml
        ├── action/
        │   └── DrillExecute.action
        ├── config/
        │   └── drill_config.yaml
        ├── include/
        │   └── drill_control/
        │       └── drill_protocol.hpp
        ├── launch/
        │   └── drill_bringup.launch.py
        ├── scripts/
        │   ├── setup_can.sh
        │   ├── virtual_stm32.py
        │   ├── run_dod_tests.py
        │   └── run_tests.sh
        └── src/
            ├── drill_driver_node.cpp
            └── drill_teleop_node.cpp
```

## Budowanie i uruchamianie (Docker)

### Budowanie czystego obrazu (z katalogu `software/drill/`)
```bash
cd software/drill
docker build -t drill_driver:humble .
```

### Uruchomienie na interfejsie `vcan0` lub `can0`
```bash
# Test na vcan0
./scripts/setup_can.sh vcan0
docker run --rm --network=host \
  -e CAN_INTERFACE=vcan0 \
  -e ACTION_TIMEOUT_SEC=5.0 \
  -e LOG_FILE_PATH=/tmp/drill_driver.log \
  -v /tmp:/tmp \
  drill_driver:humble

# Praca na komputerze pokładowym (can0 500 kbps)
./scripts/setup_can.sh can0 500000
docker compose up -d --build
```

## Testy odbiorowe (DoD na `vcan0`)

```bash
cd software/drill
./scripts/setup_can.sh vcan0
./scripts/run_tests.sh vcan0 --docker   # lub --native przy lokalnym ROS 2 Humble
```

Opcjonalna zgodność ze szyną zewnętrznego monorepo (`/estop_lock`, `/weight`):
```bash
MONOREPO_REMAPS=true docker compose up -d
# lub:
ros2 launch drill_control drill_bringup.launch.py monorepo_remaps:=true
```
