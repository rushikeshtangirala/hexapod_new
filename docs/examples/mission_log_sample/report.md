# Mission report: 20261001_100000_red

- target: **red** weeds, frame `map`
- final state: **DONE**, duration 69.2 s (sim time), path 4.071 m
- weeds in the world: 2; found 2, sprayed **2**, skipped 0, not reached 0
- missed (never found): 0 ; false weeds: 0
- heading error when spraying: mean 4.55 deg, max 4.8 deg
- safety stops: 0

| weed | status | mapped (x, y) | true plant | error | found at range | found → sprayed | spray heading err |
|---|---|---|---|---|---|---|---|
| W1 | sprayed | (2.40, -0.02) | decoy (2.40, -0.02) | 0.0 cm | 2.40 m | 32.7 s | -4.8 |
| W2 | sprayed | (3.30, 0.05) | decoy2 (3.30, 0.05) | 0.0 cm | 3.30 m | 51.2 s | -4.3 |

Mapped position error: mean 0.0 cm, max 0.0 cm.

## Timeline

| t (s) | event | detail |
|---|---|---|
| 0.0 | START | 5 waypoints |
| 0.2 | WEED_FOUND | at (2.40, -0.02) |
| 0.2 | WEED_FOUND | at (3.30, 0.05) |
| 29.3 | FACE | weed at (2.40, -0.02) in reach, 0.60 m away; turning -62 deg to point camera and lidar at it |
| 32.9 | SPRAY | facing weed (-4.8 deg off), 0.60 m away, camera saw it 31x while turning, lidar arc clear |
| 35.9 | SPRAYED |  |
| 48.4 | FACE | weed at (3.30, 0.05) in reach, 0.60 m away; turning -51 deg to point camera and lidar at it |
| 51.4 | SPRAY | facing weed (-4.3 deg off), 0.60 m away, camera saw it 30x while turning, lidar arc clear |
| 54.4 | SPRAYED |  |
| 69.2 | DONE | complete: 2 weeds found, 2 treated |
