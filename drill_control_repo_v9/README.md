# Sterownik Modułu Wiertła i Wagi (`drill_control`)

Pakiet ROS 2 Humble realizujący wysokopoziomową komunikację oraz nadzór bezpieczeństwa między komputerem pokładowym łazika a mikrokontrolerem **STM32L432KCUx (Nucleo-L432KC)** za pośrednictwem magistrali **SocketCAN** (kontrakt binarny `ICD_DRILL v1.0`).

---

## 1. Architektura i kontrakty komunikacyjne

* **Magistrala CAN:** Classic CAN 2.0A (11-bit Standard ID), prędkość **500 kbps**, kolejność bajtów **Little-Endian**.
* **Ramki CAN (`drill_protocol.hpp`):**
  * `0x001` (`GLOBAL_ESTOP`, PC $\rightarrow$ ALL, DLC 1): `B0=0x01` zatrzymanie awaryjne, `B0=0x00` zwolnienie blokady.
  * `0x201` (`DRILL_CMD`, PC $\rightarrow$ STM32, DLC 8): komenda (`0`=IDLE, `1`=MANUAL, `2`=AUTO_DRILL, `3`=RETRACT, `4`=RESET_ERROR), `seq_id`, obroty wrzeciona (`int16` RPM), posuw osi wiertła $Z_1$ (`int16` mm/s) oraz posuw modułu $Z_2$ (`int16` mm/s).
  * `0x210` (`DRILL_STATUS`, STM32 $\rightarrow$ PC, DLC 8): stan maszyny (`0`=IDLE, `1`=IN_PROGRESS, `2`=DONE, `3`=ERROR), kod błędu (`0`=OK, `1`=TIMEOUT, `2`=OVERCURRENT, `3`=STALL, `4`=LIMIT_HIT, `5`=ESTOP), krańcówki, `seq_id`, głębokość (`int16` mm) oraz prąd silnika (`uint16` mA).
  * `0x211` (`PAYLOAD_SENSORS`, STM32 $\rightarrow$ PC, DLC 6): masa próbki z tensometru HX711 (`float32` g) oraz temperatura silnika (`int16` $0.1\,^\circ\text{C}$).
* **Interfejs ROS 2 (z domyślnym mapowaniem monorepo `monorepo_remaps:=true`):**
  * **Akcja:** `/drill/execute` (`ambition_interfaces/action/DrillExecute`) — obsługa sekwencji z feedbackiem i konfigurowalnym timeoutem.
  * **Publikowane topiki:** `/drill/state` (`diagnostic_msgs/DiagnosticStatus`), `/drill/depth` (`std_msgs/Float32` [m]), `/weight` (`std_msgs/Float32` [g]).
  * **Subskrybowane topiki:** `/estop_lock` (`std_msgs/Bool`), `/drill/cmd_manual` (`geometry_msgs/Twist`).
* **Mechanizmy bezpieczeństwa (Watchdogi):**
  * Okres wysyłania ramek sterujących `0x201`: **50 ms** (podtrzymanie watchdoga sprzętowego MCU ustawionego na **500 ms**).
  * Detekcja ciszy na magistrali (`bus_watchdog_ms`): **500 ms** (zdarzenie `BUS_TIMEOUT`).
  * Wygaśnięcie sterowania ręcznego (`manual_timeout_ms`): **200 ms** po zaniku komunikatów z pada.

---

## 2. Konfiguracja interfejsu fizycznego `can0` na hoście

Przed uruchomieniem węzłów ROS 2 należy podnieść fizyczny interfejs SocketCAN w systemie Linux z przepływnością **500 kbps** i automatycznym wznawianiem po błędach magistrali:

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000 restart-ms 100
sudo ip link set can0 up
```

Sprawdzenie stanu kontrolera CAN:

```bash
ip -details link show can0
```

> **Weryfikacja:** Interfejs musi posiadać flagę `UP` oraz stan `can state ERROR-ACTIVE` (a nie `STOPPED` lub `BUS-OFF`). Na obu końcach magistrali (`CAN_H` / `CAN_L`) muszą znajdować się rezystory terminujące $120\ \Omega$.

---

## 3. Kompilacja pakietów w środowisku ROS 2 Humble

W katalogu przestrzeni roboczej (np. `~/ros2_ws`) zbuduj pakiet definicji interfejsów oraz sterownik wiertła:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select ambition_interfaces drill_control --symlink-install
source install/setup.bash
```

---

## 4. Uruchomienie na komputerze pokładowym łazika

### Tryb produkcyjny (pad podpięty do stacji operatora)
Domyślna konfiguracja korzysta z interfejsu `can0` oraz włącza mapowanie topików monorepo (`/estop` $\rightarrow$ `/estop_lock`, `/drill/weight` $\rightarrow$ `/weight`):

```bash
ros2 launch drill_control drill_bringup.launch.py
```

### Tryb z lokalnym padem na komputerze łazika
Jeśli kontroler gry (`joy_node`) jest podłączony bezpośrednio do komputera pokładowego, uruchom dodatkowo węzeł `drill_teleop_node`:

```bash
ros2 launch drill_control drill_bringup.launch.py enable_teleop:=true
```

### Parametry uruchomieniowe (`drill_bringup.launch.py`)

| Parametr | Domyślna wartość | Opis |
| :--- | :--- | :--- |
| `can_interface` | `can0` | Nazwa interfejsu SocketCAN (`can0` lub `vcan0`) |
| `action_timeout_sec` | `5.0` | Domyślny limit czasu wykonania akcji `/drill/execute` [s] |
| `cmd_period_ms` | `50` | Okres cyklicznego nadawania ramki `0x201` [ms] |
| `bus_watchdog_ms` | `500` | Próg zgłoszenia ciszy od STM32 (`BUS_TIMEOUT`) [ms] |
| `manual_timeout_ms` | `200` | Czas zaniku komend `/drill/cmd_manual` do powrotu w `IDLE` [ms] |
| `log_file_path` | `/tmp/drill_driver.log` | Ścieżka pliku logów zdarzeń `[YYYY-MM-DD HH:MM:SS.mmm] [EVENT]` |
| `monorepo_remaps` | `true` | Mapuje `/estop` $\rightarrow$ `/estop_lock` i `/drill/weight` $\rightarrow$ `/weight` |
| `enable_teleop` | `false` | Uruchamia lokalny węzeł teleoperacji `drill_teleop_node` |

---

## 5. Sterowanie ręczne z pada (`drill_teleop_node`)

Mapowanie wejść kontrolera (`sensor_msgs/msg/Joy`, układ XInput) zdefiniowane w `config/drill_config.yaml`:

| Kontrolka pada | Indeks (`Joy`) | Akcja / Sygnał | Interfejs ROS 2 |
| :--- | :--- | :--- | :--- |
| **A** | `buttons[0]` | Włączenie / wyłączenie wrzeciona | `/drill/cmd_manual` |
| **B** | `buttons[1]` | Zmiana kierunku obrotów wrzeciona | `/drill/cmd_manual` |
| **X** | `buttons[2]` | Anulowanie bieżącej akcji (`CANCEL` $\rightarrow$ `IDLE`) | `/drill/execute` |
| **Y** | `buttons[3]` | Start sekwencji automatycznej `AUTO_DRILL` | `/drill/execute` |
| **LB / RB** | `buttons[4]` / `buttons[5]` | Ciągły posuw modułu $Z_2$ w dół / w górę (przy przytrzymaniu) | `/drill/cmd_manual` |
| **Back** | `buttons[6]` | Zwolnienie blokady bezpieczeństwa (`ESTOP_RELEASE`) | `/estop_lock` (`false`) |
| **Start** | `buttons[7]` | Zatrzymanie awaryjne (`GLOBAL_ESTOP`, `0x001#01`) | `/estop_lock` (`true`) |
| **Lewy drążek (pion)** | `axes[1]` | Płynna regulacja prędkości obrotowej wrzeciona (`rpm`) | `/drill/cmd_manual` |
| **Prawy drążek (pion)** | `axes[4]` | Płynne sterowanie posuwem modułu $Z_2$ | `/drill/cmd_manual` |
| **D-Pad (pion)** | `axes[7]` | Sterowanie posuwem osi wiertła $Z_1$ | `/drill/cmd_manual` |

---

## 6. Weryfikacja komunikacji CAN i testy odbiorowe

### Podgląd ruchu na fizycznej magistrali `can0`
W osobnym terminalu sprawdź dwukierunkową wymianę ramek oraz status diagnostyczny węzła:

```bash
candump can0
ros2 topic echo /drill/state
```

### Ręczne zwolnienie blokady E-Stop i test powrotu (`RETRACT`)
```bash
ros2 topic pub --once /estop_lock std_msgs/msg/Bool "{data: false}"
ros2 action send_goal /drill/execute ambition_interfaces/action/DrillExecute \
  "{command: 3, target_rpm: 0, target_feed_mm_s: -15, target_module_feed_mm_s: 0, timeout_sec: 5.0}" --feedback
```

### Automatyczne testy odbiorowe (DoD) na wirtualnym `vcan0`
Przed podłączeniem docelowego sprzętu można zweryfikować kompletną maszynę stanów (cykl `DONE`, błąd `OVERCURRENT`, watchdog `500 ms`, `ESTOP`, `CANCEL`, `MANUAL`) bez mikrokontrolera STM32:

```bash
./scripts/setup_can.sh vcan0
./scripts/run_tests.sh vcan0 --docker
```
