# ELE340 Distance Servo – Group E

Project materials for ELE340 (Elektronikkutvikling og systemkonstruksjon, UiS), Group E: hardware, firmware and PC application for the distance servo.

Group: Roman Kozlov, Ivan Krasilnyi, Artem Nykyforov, Artur Vasylkov.

## Repository structure

```
ele340-distance-servo/
├── hardware/            KiCad schematics and PCB layouts
├── firmware/
│   ├── sensor-node/     STM32F3 firmware for the sensor node
│   ├── control-node/    STM32F3 firmware for the control node
│   └── common/          Code shared by both nodes (see firmware/README.md)
├── pc-app/              Python supervisory application
└── docs/                Protocol description, pinout and other documentation
```

## How to contribute

1. Don't commit directly to `main`; that is for exceptional cases only. Create a branch for your ClickUp task, named as described in [Naming conventions](#naming-conventions).
2. Keep one change in one folder. If a change needs two areas (for example a protocol change in `firmware/` and `pc-app/`), say so in the pull request.
3. Push the branch and open a pull request on GitHub. Pull requests are merged with **Squash and merge**, so each pull request becomes one commit on `main`.
4. After merging, the branch is deleted automatically. Update your local `main` before you start the next change.

Typical workflow:

```bash
git checkout main
git pull
git checkout -b firmware/123y1w8d9e6-uart-comm   # new branch for your task
# ... edit files ...
git add firmware/
git commit -m "#123y1w8d9e6 Added uart comm to firmware"
git push
# then open a pull request on GitHub
```

On the first `git push` of a new branch, git asks you to set the upstream branch; run the command it suggests. To skip this step for good, run once: `git config --global push.autoSetupRemote true`.

## Naming conventions

`xxxx` is the ID of the ClickUp task the change belongs to. To copy it, open the task in ClickUp and click the **ID** button next to the task type (for example `123y1w8d9e6`).

![Copying the task ID in ClickUp](docs/images/clickup-task-id.png)

| What | Format | Example |
|---|---|---|
| Branch | `<area>/xxxx-short-name` | `firmware/123y1w8d9e6-uart-comm` |
| Commit | `#xxxx <what was done>` | `#123y1w8d9e6 Added uart comm to firmware` |
| Pull request title | `#xxxx <what was done>` | `#123y1w8d9e6 Added uart comm to firmware` |

- `<area>` is the top-level folder the change belongs to: `hardware`, `firmware`, `pc-app` or `docs`.
- The pull request title becomes the commit message on `main` when the pull request is squash-merged, so it must follow the same format.
- Write commit messages with `git commit -m "..."`. In the editor that opens with a plain `git commit`, lines starting with `#` are treated as comments and removed, so the ticket ID would be lost.

## What to commit

The `.gitignore` files in the repository are already set up for this, so `git add` skips the ignored files automatically.

- **STM32CubeIDE:** commit `.project`, `.cproject` and the `.ioc` file, otherwise the project cannot be opened by others. Build output (`Debug/`, `Release/`) is ignored.
- **KiCad:** backups, autosave and lock files are ignored. Commit the `.kicad_pro`, `.kicad_sch` and `.kicad_pcb` files and the project's symbol and footprint libraries.
- **Python:** use a virtual environment (`.venv/`, ignored) and list dependencies in `pc-app/requirements.txt`.
