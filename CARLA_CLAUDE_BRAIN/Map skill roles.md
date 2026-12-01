# Map skill roles / マップスキルの役割

The agent team of [[Skills/carla-map-generator/SKILL|the map skill]] (one Markdown file per role), in workflow order.
Skill overview: [[Skills/carla-map-generator/README|README]]; guide: [[Skills/carla-map-generator/map_guide/README|map guide index]].
マップスキルのエージェント（役割ごとに 1 ファイル、作業順）。各段階の後に agent-checker のゲート。

| Stage / 段階 | Role / 役割 | Job / 仕事 |
|---|---|---|
| 2 | [[Skills/carla-map-generator/agents/road-builder\|road-builder]] | road logic from OSM, lanes, terrain, bridges, dividers, bus bays / 道路 |
| 3 | [[Skills/carla-map-generator/agents/road-painter\|road-painter]] | markings per country, asphalt / kerb / pavement materials / 路面標示・材質 |
| 3 | [[Skills/carla-map-generator/agents/road-sign-creator\|road-sign-creator]] | real signs (JARTIC, OSM), CARLA signs, Japanese plates, signal timing / 標識 |
| 3 | [[Skills/carla-map-generator/agents/signal-builder\|signal-builder]] | the country's signal model as a CARLA TrafficLight BP / 信号機 |
| 3 | [[Skills/carla-map-generator/agents/traffic-rules-builder\|traffic-rules-builder]] | NPCs follow the country's rules (per-country TM profile) / 交通規則 |
| 4 | [[Skills/carla-map-generator/agents/general-builder\|general-builder]] | non-landmark buildings in the local style, on terrain, off roads / 一般建物 |
| 4 | [[Skills/carla-map-generator/agents/general-painter\|general-painter]] | per-building textures and colours, weathering / 建物の色・質感 |
| 5 | [[Skills/carla-map-generator/agents/photo-getter\|photo-getter]] | satellite tiles, Street View, Earth orbits, plans for a landmark / 写真収集 |
| 5 | [[Skills/carla-map-generator/agents/building-builder\|building-builder]] | landmark trace and module, previews / ランドマーク建物 |
| 6 | [[Skills/carla-map-generator/agents/road-checker\|road-checker]] | nothing on or over a road; PASS / FAIL / 道路上の障害物検査 |
| 6 | [[Skills/carla-map-generator/agents/charge-station-builder\|charge-station-builder]] | LastMile charging-station spots and live charge checks / 充電所 |
| gate | [[Skills/carla-map-generator/agents/agent-checker\|agent-checker]] | the gate after every stage: APPROVED / REJECTED / 各段階の審査 |

Back to [[00 Start here]].
