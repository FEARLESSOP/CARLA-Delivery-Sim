# Car skill roles / 車スキルの役割

The agent team of [[Skills/carla-car-importer/SKILL|the car skill]], in workflow order.
Skill overview: [[Skills/carla-car-importer/README|README]]; guide: [[Skills/carla-car-importer/car_guide/README|car guide index]].
車スキルのエージェント（作業順）。各段階の後に car-checker のゲート。

| Stage / 段階 | Role / 役割 | Job / 仕事 |
|---|---|---|
| 1 | [[Skills/carla-car-importer/agents/car-surveyor\|car-surveyor]] | unpack safely, survey in Blender, cars.json entry, dry-run, previews / 調査 |
| gate | [[Skills/carla-car-importer/agents/car-checker\|car-checker]] | reviews the survey (before the build) and the live evidence (after) / 審査 |
| 2 | [[Skills/carla-car-importer/agents/car-builder\|car-builder]] | build and install all cars, check every step, live checks, eye tuning / 組立・導入 |

Back to [[00 Start here]].
