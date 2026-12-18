# L2 simulator seeds

[seeds.json](seeds.json) fixes the KSC terrain inputs for H0.6. Each
entry has an integer `seed` and optional nested `terrain` overrides that
use the generator's names and units. Omit `terrain` for the defaults.
The seed belongs to the terrain. Record the chosen starting heading
separately so a case can be replayed at the same heading.

| Suite | Seeds | Coverage |
| --- | --- | --- |
| `smoke` | 0–4 | Five smoke cases, including low rocks on 4 |
| `nightly` | 100–129 | Low rocks on 113–114 and a minimum route detour ratio of 1.2 on 115–129 |
| `faults` | 200–209 | Ten fixed backgrounds for fault trials and their no-fault controls |

A low-rock case sets `rocks.height` to [0.10, 0.15] m. The detour ratio
is the generator's route-length test. KSC's divider can already force a
detour of that length. It does not guarantee a particular slalom shape.
Fault events and their timing are separate from terrain generation.

To inspect one case with the LunaSIM submodule installed, run from the
LANCE workspace root. Use the generated KSC layout so the seed and
overrides control the obstacles.

```sh
src/luna-sim/.venv/bin/lunasim layout src/luna-sim/runs/seed-4 --layout ksc --seed 4 --set 'rocks.height=[0.10,0.15]'
src/luna-sim/.venv/bin/lunasim layout src/luna-sim/runs/seed-115 --layout ksc --seed 115 --set traversal.min_detour_ratio=1.2
```

The initial 45 terrains generated successfully with LunaSIM `457587d`
and LANCE-2. Each admitted a start at 0°, 90°, 180° and 270°. These
checks cover terrain and spawn feasibility. The autonomy scorecard
requires separate runs.
