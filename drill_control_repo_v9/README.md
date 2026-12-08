# PUTLunarTeam — Moduł Wiertła i Wagi (`ambition_interfaces` + `drill_control`)

Repozytorium podsystemu **T1 (`ctr_drill`)** w architekturze monorepo łazika Ambition (ROS 2 + Docker + SocketCAN), zaktualizowane pod kątem wymagań integracyjnych `ROADMAP_MVR.md` oraz `SOFTWARE_ARCHITECTURE.md`.

## Wprowadzone zmiany integracyjne (v9)

1. **Wydzielony pakiet kontraktów `ambition_interfaces` (`software/ambition_interfaces`):**
   - Definicja akcji `DrillExecute.action` została przeniesiona z `drill_control` do współdzielonego pakietu `ambition_interfaces`.
   - Pakiet `drill_control` korzysta z wygenerowanego nagłówka `ambition_interfaces/action/drill_execute.hpp`.
2. **Mapowanie topików pod szynę monorepo (`drill_bringup.launch.py`):**
   - Domyślnie aktywne (`monorepo_remaps:=true`) mapowania:
     - `/estop` -> `/estop_lock` (wspólna szyna zatrzymania awaryjnego z `ctr_core` / `twist_mux` / `Ambition_GUI`)
     - `/drill/weight` -> `/weight` (zgodnie ze schematem `SOFTWARE_ARCHITECTURE.md`)
3. **Przypięta dystrybucja bazowa ROS 2 (`ROS_DISTRO=humble`):**
   - Kontener `ctr_drill` buduje oba pakiety (`ambition_interfaces` i `drill_control`) na obrazie `ros:humble-ros-base` z zachowaniem zgodności źródłowej C++17 z `ROS 2 Jazzy`.

## Struktura repozytorium

```text
drill_control_repo_v9/
├── README.md
├── docs/
│   └── icd/
│       └── ICD_DRILL.md                 # Zamrożony kontrakt CAN (v1.0)
└── software/
    ├── docker-compose.yml               # Uruchomienie kontenera ctr_drill (network_mode: host)
    ├── ambition_interfaces/             # Wspólny pakiet kontraktów ROS 2 (.action)
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   └── action/
    │       └── DrillExecute.action
    └── drill/                           # Sterownik wiertła i wagi (ctr_drill)
        ├── CMakeLists.txt
        ├── package.xml
        ├── Dockerfile
        ├── .dockerignore
        ├── docker-compose.yml
        ├── config/
        │   └── drill_config.yaml
        ├── launch/
        │   └── drill_bringup.launch.py
        ├── include/
        │   └── drill_control/
        │       └── drill_protocol.hpp
        ├── src/
        │   ├── drill_driver_node.cpp
        │   └── drill_teleop_node.cpp
        └── scripts/
            ├── setup_can.sh
            ├── virtual_stm32.py
            ├── run_dod_tests.py
            └── run_tests.sh
```

## Szybki start i testy odbiorowe (DoD)

### 1. Testy na wirtualnym interfejsie `vcan0` (Docker)
```bash
cd software/drill
./scripts/setup_can.sh vcan0
./scripts/run_tests.sh vcan0 --docker
```

### 2. Uruchomienie na komputerze pokładowym łazika (`can0` 500 kbps)
```bash
cd software/drill
./scripts/setup_can.sh can0 500000
docker compose up -d --build
```
