# ELE340 Distance Servo – Group E

Project files for ELE340 (Elektronikkutvikling og systemkonstruksjon, UiS), Group E: the hardware, firmware and PC
application of the distance servo, which keeps a sensor on a linear motor at a set distance from a moving target.
The design, the tests and their results are described in the project report.

Group: Roman Kozlov, Ivan Krasilnyi, Artem Nykyforov, Artur Vasylkov.

## Contents

```
├── hardware/
│   ├── ELE340_project_Roman/   interface board ELE340_GRSN, layout by Roman Kozlov: KiCad project
│   │                           (.kicad_pro/.kicad_sch/.kicad_pcb) and production/ (Gerbers, drill files, 1:1 prints)
│   ├── ELE340_GRSN_Artem_PCB/  interface board ELE340_GRSN, layout by Artem Nykyforov: kicad/, gerbers/, print/
│   │                           and its own README
│   └── common/                 shared schematic sheet, symbols, footprints and design rules (used by Roman's project)
├── firmware/
│   ├── sensor-node/            STM32F3 firmware of the sensor node (STM32CubeIDE project)
│   ├── control-node/           STM32F3 firmware of the control node (STM32CubeIDE project)
│   └── common/                 code shared by both nodes
└── pc-app/                     Python PC application (operation, measurements, step response, calibration)
```

Each part has its own README: [firmware/README.md](firmware/README.md) and [pc-app/README.md](pc-app/README.md).
Open a KiCad project with KiCad 10.

## Building and running

- **Firmware:** import `firmware/control-node` and `firmware/sensor-node` into STM32CubeIDE (the folders are the
  projects) and build the Debug configuration; flash each node over its ST-LINK. The command-line build and the test
  configurations are in the firmware README.
- **PC application:** Python 3.10 or newer.

      cd pc-app
      pip install -r requirements.txt
      python pid_app.py            # connects to the control node's USB port by itself
      python pid_app.py --sim      # simulator, no rig needed

- **Without the PC:** power on, home the LinMot drive, hold the sensor node's USER button for 3 s (takes the zero),
  then click the control node's USER button to start or stop. SW1 on the control node stops the motion at once.

## Conventions used in the repository

- Branches `<area>/<task id>-short-name` (`area` = `hardware`, `firmware` or `pc-app`), commits
  `#<task id> <imperative title>`.
- Commit `.project`, `.cproject` and `.ioc` of the STM32CubeIDE projects (build output `Debug/`, `Release/` is
  ignored), and `.kicad_pro`, `.kicad_sch`, `.kicad_pcb` with the project's libraries (KiCad backups and lock files
  are ignored). Generated Gerbers are ignored except the released production sets.
