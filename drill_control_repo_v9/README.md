# Sterownik Modułu Wiertła i Wagi (`ctr_drill` / `drill_control`)

Skonteneryzowany podsystem **ROS 2 Humble** realizujący komunikację oraz nadzór bezpieczeństwa między komputerem pokładowym łazika a mikrokontrolerem **STM32L432KCUx (Nucleo-L432KC)** za pośrednictwem magistrali **SocketCAN** (specyfikacja `ICD_DRILL v1.0`).

---

## 1. Architektura i konteneryzacja

* **Środowisko uruchomieniowe:** Docker (`ros:humble-ros-base`) uruchamiany przez `docker compose` w trybie `network_mode: host` (bezpośredni dostęp do interfejsu SocketCAN jądra Linux oraz natywna komunikacja DDS bez flagi `--privileged`).
* **Pakiety wewnątrz obrazu (`Dockerfile`):**
  * `ambition_interfaces` — definicja akcji `DrillExecute.action`.
  * `drill_control` — węzeł sterownika `drill_driver_node` oraz opcjonalny węzeł teleoperacji `drill_teleop_node`.
* **Trwałość logów:** katalog `/tmp` kontenera jest zamontowany do `/tmp` hosta, dzięki czemu plik zdarzeń `/tmp/drill_driver.log` jest dostępny bezpośrednio w systemie bazowym łazika.

---

## 2. Specyfikacja protokołu CAN (`ICD_DRILL v1.0` / `drill_protocol.hpp`)

* **Warstwa fizyczna i łącza:** Classic CAN 2.0A (**11-bit Standard ID**), przepływność **500 kbps**, kolejność bajtów **Little-Endian**, terminacja $120\ \Omega$ na obu końcach magistrali.

| CAN ID | Nazwa ramki | Kierunek | DLC | Mapowanie bajtów (Little-Endian) |
| :--- | :--- | :--- | :---: | :--- |
| `0x001` | `GLOBAL_ESTOP` | PC $\rightarrow$ ALL | `1` | `B0`: `0x01` = aktywacja zatrzymania awaryjnego (`ESTOP`), `0x00` = zwolnienie blokady |
| `0x201` | `DRILL_CMD` | PC $\rightarrow$ STM32 | `8` | `B0`: komenda (`0`=`IDLE`, `1`=`MANUAL`, `2`=`AUTO_DRILL`, `3`=`RETRACT`, `4`=`RESET_ERROR`)<br>`B1`: `seq_id` (`uint8`, licznik `1..250`)<br>`B2–B3`: `target_rpm` (`int16`, obroty wrzeciona \[RPM\])<br>`B4–B5`: `target_feed_mm_s` (`int16`, posuw osi wiertła $Z_1$ \[mm/s\])<br>`B6–B7`: `target_module_feed_mm_s` (`int16`, posuw całego modułu $Z_2$ \[mm/s\]) |
| `0x210` | `DRILL_STATUS` | STM32 $\rightarrow$ PC | `8` | `B0`: stan (`0`=`IDLE`, `1`=`IN_PROGRESS`, `2`=`DONE`, `3`=`ERROR`)<br>`B1`: `error_code` (`0`=`OK`, `1`=`TIMEOUT`, `2`=`OVERCURRENT`, `3`=`STALL`, `4`=`LIMIT_HIT`, `5`=`ESTOP`)<br>`B2`: `limit_switches` (`uint8`, maska bitowa krańcówek)<br>`B3`: `seq_id` (`uint8`, potwierdzany identyfikator żądania)<br>`B4–B5`: `depth_mm` (`int16`, głębokość odwiertu \[mm\])<br>`B6–B7`: `current_ma` (`uint16`, prąd silnika \[mA\]) |
| `0x211` | `PAYLOAD_SENSORS` | STM32 $\rightarrow$ PC | `6` | `B0–B3`: `sample_weight_g` (`float32` IEEE-754, masa próbki z HX711 \[g\])<br>`B4–B5`: `motor_temp_deci_c` (`int16`, temperatura silnika \[$0.1\,^\circ\text{C}$\]) |

### Nadzór czasowy (Watchdogi)
* **Cykl sterowania PC $\rightarrow$ STM32 (`cmd_period_ms`):** `50 ms` — ciągłe podtrzymanie watchdoga sprzętowego MCU (`500 ms`).
* **Watchdog magistrali STM32 $\rightarrow$ PC (`bus_watchdog_ms`):** `500 ms` — brak ramek `0x210`/`0x211` rejestruje zdarzenie `BUS_TIMEOUT`.
* **Deadman sterowania ręcznego (`manual_timeout_ms`):** `200 ms` — zanik wiadomości na `/drill/cmd_manual` wymusza powrót do `IDLE`.

---

## 3. Interfejs ROS 2 (`drill_bringup.launch.py`)

* **Serwer akcji:** `/drill/execute` (`ambition_interfaces/action/DrillExecute`) — obsługa sekwencji z feedbackiem (`status`, `seq_id`, `current_depth_m`, `current_ma`, `limit_switches`) oraz konfigurowalnym timeoutem.
* **Publikowane topiki:**
  * `/drill/state` (`diagnostic_msgs/msg/DiagnosticStatus`) — stan maszyny, kod błędu, prąd, krańcówki, głębokość i masa próbki.
  * `/drill/depth` (`std_msgs/msg/Float32`) — aktualna głębokość odwiertu przeliczona na metry (`depth_mm / 1000.0`).
  * `/weight` (`std_msgs/msg/Float32`) — odczyt masy próbki w gramach (przy `monorepo_remaps:=false`: `/drill/weight`).
* **Subskrybowane topiki:**
  * `/estop_lock` (`std_msgs/msg/Bool`) — blokada bezpieczeństwa (`true` wysyła `0x001#01` i przerywa akcje; przy `monorepo_remaps:=false`: `/estop`).
  * `/drill/cmd_manual` (`geometry_msgs/msg/Twist`) — sterowanie ręczne (`angular.z` = RPM, `linear.x` = posuw $Z_1$ \[mm/s\], `linear.z` = posuw modułu $Z_2$ \[mm/s\]).

---

## 4. Uruchomienie na komputerze pokładowym łazika (Docker)

### Krok 1: Konfiguracja fizycznego interfejsu `can0` na hoście
Kontener używa sieci hosta (`network_mode: host`), dlatego interfejs SocketCAN należy podnieść w systemie operacyjnym łazika przed startem kontenera:

```bash
cd software/drill
./scripts/setup_can.sh can0 500000
```

> **Weryfikacja:** Polecenie `ip -details link show can0` powinno pokazać flagę `UP` oraz stan kontrolera `ERROR-ACTIVE`.

### Krok 2: Budowa obrazu i uruchomienie kontenera `ctr_drill`
Z katalogu `software/drill` (lub bezpośrednio z `software/`):

```bash
docker compose up -d --build
```

Domyślne zmienne środowiskowe w `docker-compose.yml` (możesz je nadpisać przed wywołaniem `docker compose up`):
* `CAN_INTERFACE=can0`
* `ACTION_TIMEOUT_SEC=5.0`
* `LOG_FILE_PATH=/tmp/drill_driver.log`
* `ROS_DOMAIN_ID=0`

Przykład uruchomienia z innym identyfikatorem domeny ROS 2:
```bash
ROS_DOMAIN_ID=42 docker compose up -d
```

### Krok 3: Weryfikacja działania i wymiany ramek CAN
Podgląd logów kontenera oraz pliku zdarzeń na hoście:
```bash
docker logs -f ctr_drill
tail -f /tmp/drill_driver.log
```

Podgląd surowego ruchu na magistrali `can0` (powinny pojawiać się ramki `201#...` co `50 ms` oraz `210#...` i `211#...` z STM32):
```bash
candump can0
```

### Krok 4: Zdalne wyzwolenie testowej akcji (z kontenera lub stacji operatora)
Zwolnienie blokady `/estop_lock` i wywołanie bezpiecznego powrotu wiertła (`RETRACT`, `command: 3`):
```bash
docker exec -it ctr_drill bash -c "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && \
  ros2 topic pub --once /estop_lock std_msgs/msg/Bool '{data: false}' && \
  ros2 action send_goal /drill/execute ambition_interfaces/action/DrillExecute \
  '{command: 3, target_rpm: 0, target_feed_mm_s: -15, target_module_feed_mm_s: 0, timeout_sec: 5.0}' --feedback"
```

---

## 5. Sterowanie ręczne z pada (`drill_teleop_node`)

Węzeł `drill_teleop_node` domyślnie uruchamia się na stacji operatora (parametr `enable_teleop` w `drill_bringup.launch.py` ma wartość `false`). Jeśli pad (`joy_node`) jest wpięty bezpośrednio do komputera łazika, można uruchomić kontener z teleoperacją:

```bash
docker compose run --rm --name ctr_drill ctr_drill \
  bash -c "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && \
  ros2 launch drill_control drill_bringup.launch.py can_interface:=can0 enable_teleop:=true"
```

Mapowanie kontrolera (`sensor_msgs/msg/Joy`, układ XInput z `config/drill_config.yaml`):

| Kontrolka pada | Indeks (`Joy`) | Akcja / Sygnał | Interfejs ROS 2 |
| :--- | :--- | :--- | :--- |
| **A** | `buttons[0]` | Włączenie / wyłączenie wrzeciona | `/drill/cmd_manual` |
| **B** | `buttons[1]` | Zmiana kierunku obrotów wrzeciona | `/drill/cmd_manual` |
| **X** | `buttons[2]` | Anulowanie bieżącej akcji (`CANCEL` $\rightarrow$ `IDLE`) | `/drill/execute` |
| **Y** | `buttons[3]` | Start sekwencji automatycznej `AUTO_DRILL` | `/drill/execute` |
| **LB / RB** | `buttons[4]` / `buttons[5]` | Ciągły posuw modułu $Z_2$ w dół / w górę (przy przytrzymaniu) | `/drill/cmd_manual` |
| **Back** | `buttons[6]` | Zwolnienie blokady bezpieczeństwa (`ESTOP_RELEASE`) | `/estop_lock` (`false`) |
| **Start** | `buttons[7]` | Zatrzymanie awaryjne (`GLOBAL_ESTOP`, `0x001#01`) | `/estop_lock` (`true`) |
| **Lewy drążek (pion)** | `axes[1]` | Płynna regulacja obrotów wrzeciona (`rpm`) | `/drill/cmd_manual` |
| **Prawy drążek (pion)** | `axes[4]` | Płynne sterowanie posuwem modułu $Z_2$ | `/drill/cmd_manual` |
| **D-Pad (pion)** | `axes[7]` | Sterowanie posuwem osi wiertła $Z_1$ | `/drill/cmd_manual` |

---

## 6. Testy odbiorowe DoD na wirtualnym interfejsie `vcan0`

Skrypt `scripts/run_tests.sh` buduje obraz Dockera i uruchamia 8 testów automatycznych (`run_dod_tests.py` + `virtual_stm32.py`) weryfikujących pełny cykl wiercenia (`DONE`), obsługę błędu `OVERCURRENT`, ciszę na magistrali (`BUS_TIMEOUT` `500 ms`), zatrzask `ESTOP`, `CANCEL`, `MANUAL` oraz format pliku logów:

```bash
cd software/drill
./scripts/setup_can.sh vcan0
./scripts/run_tests.sh vcan0 --docker
```
