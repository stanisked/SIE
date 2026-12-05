# Ke9vNP primary evidence audit

All 138 manifest entries verified. Commit bf3bf6a92f4c9cf20525e6407a827ce7907c6316. R/L means right/left, targets in signed ticks/s. All executed cases reached a terminal action state and passed final mock STOP with valid quiet encoders, zero applied PWM, and both wheels in COAST. Planner/native wall time, ACK latencies are ms. CPU planner/controller cumulative seconds; RSS planner/controller MiB. Yaw and yaw error are signed, degrees. Successful plan has code 0; explicit paths have no planner outcome.

## rpp

| Case | Plan / FollowPath | Plan ms / wall ms | Net m / yaw ° | XY mm / yaw ° error | CVEL R/L range; sign runs | CVEL epochs → STOP epoch | Reversal STOP/rearms | Sweep plan/actual | ACK p50/max | CPU P/C | RSS P/C |
|---|---|---|---|---|---|---|---|---|---|---|---|
| forward | OK / 0 | 10.112 / 13.198 | 0.735 / -0.0 | 15.3 / -0.0 | 45: 0…254 / 0…252; ++×44 00×1 | 3 → 4 | 0/0 | clear/clear | 12.8/38.6 | 4.49 / 0.26 | 56.31 / 48.51 |
| arc | OK / 0 | 4.765 / 7.386 | 0.728 / 45.4 | 10.4 / 0.4 | 46: 71…300 / 62…227; ++×46 | 5 → 6 | 0/0 | clear/clear | 12.9/51.1 | 4.51 / 0.34 | 56.49 / 48.60 |
| reverse | OK / 0 | 3.062 / 5.409 | 0.639 / -0.0 | 10.6 / -0.0 | 40: -253…-70 / -253…-70; --×40 | 7 → 8 | 0/0 | clear/clear | 13.4/52.3 | 4.53 / 0.40 | 56.66 / 48.60 |
| pivot | OK / 105 | 0.388 / 3.267 | 0.009 / -0.0 | 8.9 / -90.0 | 14: -71…71 / -70…70; --×2 ++×4 --×4 ++×4 | 9,11,13,15 → 18 | 4/4 | clear/clear | 18.0/34.3 | 4.55 / 0.47 | 56.66 / 48.67 |
| unknown | abort 206 / — | — / 3.375 | — | — | — | — | — | — | — | 4.55 / 0.48 | 56.69 / 48.67 |
| cusp | explicit / 0 | — | 0.158 / -0.1 | 8.2 / -0.1 | 9: -255…-188 / -252…-186; --×9 | 19 → 20 | 0/0 | clear/clear | 17.5/51.8 | 4.56 / 0.50 | 56.69 / 48.67 |
| pure_rotation | explicit / 105 | — | 0.007 / -0.2 | 7.4 / -90.2 | 14: -71…71 / -70…70; ++×2 --×4 ++×4 --×4 | 21,23,25,27 → 29 | 4/3 | clear/clear | 19.8/41.6 | 4.57 / 0.56 | 56.69 / 48.68 |
| embedded_rotation | explicit / 105 | — | 0.633 / 143.2 | 28.7 / 53.2 | 81: -253…300 / -251…252; ++×65 --×4 ++×4 --×4 ++×4 | 30,32,34,36,38 → 39 | 4/4 | clear/clear | 13.3/37.1 | 4.61 / 0.73 | 56.69 / 48.69 |

## shim

| Case | Plan / FollowPath | Plan ms / wall ms | Net m / yaw ° | XY mm / yaw ° error | CVEL R/L range; sign runs | CVEL epochs → STOP epoch | Reversal STOP/rearms | Sweep plan/actual | ACK p50/max | CPU P/C | RSS P/C |
|---|---|---|---|---|---|---|---|---|---|---|---|
| forward | OK / 0 | 9.923 / 12.888 | 0.735 / -0.0 | 15.3 / -0.0 | 36: 0…253 / 0…252; ++×35 00×1 | 3 → 4 | 0/0 | clear/clear | 11.9/34.3 | 4.51 / 0.28 | 56.28 / 48.88 |
| arc | OK / 0 | 4.935 / 7.801 | 0.729 / 44.4 | 10.0 / -0.6 | 37: 71…300 / 67…228; ++×37 | 5 → 6 | 0/0 | clear/clear | 12.4/35.4 | 4.53 / 0.36 | 56.47 / 48.94 |
| reverse | OK / 0 | 3.335 / 5.724 | 0.635 / -0.0 | 14.5 / -0.0 | 31: -254…-70 / -252…-71; --×31 | 7 → 8 | 0/0 | clear/clear | 12.3/35.0 | 4.55 / 0.42 | 56.64 / 48.95 |
| pivot | OK / 105 | 0.387 / 3.413 | 0.001 / -0.0 | 1.0 / -90.0 | 5: -71…71 / -70…70; ++×1 --×1 ++×1 --×1 ++×1 | 9,11,13,15,17 → 19 | 5/4 | clear/clear | 70.1/73.2 | 4.57 / 0.49 | 56.64 / 49.02 |
| unknown | abort 206 / — | — / 3.612 | — | — | — | — | — | — | — | 4.57 / 0.50 | 56.66 / 49.02 |
| cusp | explicit / 0 | — | 0.160 / -0.1 | 10.2 / -0.1 | 7: -254…-250 / -254…-250; --×7 | 20 → 21 | 0/0 | clear/clear | 11.6/31.2 | 4.58 / 0.53 | 56.66 / 49.02 |
| pure_rotation | explicit / 105 | — | 0.001 / 34.3 | 0.7 / -55.7 | 21: -71…71 / -70…70; +-×17 --×1 ++×1 --×2 | 22,24,26,28,30 → 32 | 5/4 | clear/clear | 15.0/82.2 | 4.60 / 0.64 | 56.66 / 49.03 |
| embedded_rotation | explicit / 105 | — | 0.643 / 120.7 | 22.2 / 30.7 | 91: -300…300 / -251…178; -+×31 ++×56 --×4 | 33,35,37,39,41,43 → 45 | 6/5 | clear/clear | 12.5/75.9 | 4.65 / 0.87 | 56.66 / 49.06 |

## mppi

| Case | Plan / FollowPath | Plan ms / wall ms | Net m / yaw ° | XY mm / yaw ° error | CVEL R/L range; sign runs | CVEL epochs → STOP epoch | Reversal STOP/rearms | Sweep plan/actual | ACK p50/max | CPU P/C | RSS P/C |
|---|---|---|---|---|---|---|---|---|---|---|---|
| forward | OK / 0 | 8.893 / 13.853 | 0.744 / -1.0 | 6.1 / -1.0 | 45: 0…259 / 0…257; ++×44 00×1 | 3 → 4 | 0/0 | clear/clear | 13.4/34.0 | 4.50 / 0.63 | 56.29 / 54.23 |
| arc | OK / 105 | 5.318 / 7.992 | 0.731 / 46.4 | 25.3 / 1.4 | 104: -15…300 / -6…217; ++×65 0+×1 --×19 -0×3 --×1 -0×4 --×1 -0×1 --×6 0-×2 00×1 | 5,7 → 8 | 1/1 | clear/clear | 13.5/73.9 | 4.54 / 1.69 | 56.48 / 54.81 |
| reverse | OK / 105 | 3.127 / 5.439 | 0.612 / -2.0 | 41.0 / -2.0 | 90: -260…5 / -249…8; --×61 -0×1 ++×25 0+×3 | 9,11 → 12 | 1/1 | clear/clear | 13.6/117.0 | 4.58 / 2.52 | 56.64 / 54.58 |
| pivot | OK / 0 | 0.374 / 3.169 | 0.007 / 83.7 | 6.7 / -6.3 | 52: 0…84 / -70…0; +-×51 00×1 | 13 → 14 | 0/0 | clear/clear | 12.9/51.9 | 4.60 / 3.03 | 56.65 / 54.58 |
| unknown | abort 206 / — | — / 3.221 | — | — | — | — | — | — | — | 4.60 / 3.04 | 56.67 / 54.58 |
| cusp | explicit / 0 | — | 0.134 / 0.5 | 16.1 / 0.5 | 27: -96…0 / -99…0; --×26 00×1 | 15 → 16 | 0/0 | clear/clear | 13.5/68.8 | 4.62 / 3.30 | 56.67 / 54.58 |
| pure_rotation | explicit / 0 | — | 0.011 / 82.5 | 11.1 / -7.5 | 59: 0…76 / -81…0; +-×58 00×1 | 17 → 18 | 0/0 | clear/clear | 14.8/73.1 | 4.64 / 3.83 | 56.67 / 54.58 |
| embedded_rotation | explicit / 105 | — | 0.685 / 90.5 | 53.1 / 0.5 | 119: -10…247 / -4…155; ++×89 -+×17 -0×3 --×10 | 19,21,23 → 24 | 2/2 | clear/clear | 13.5/74.1 | 4.68 / 5.10 | 56.67 / 55.44 |

## Recorded state 303

| Planner profile | Full path global sweep | Full path local sweep |
|---|---|---|
| navfn | {'path_pose': 2, 'cell': [68, 121], 'occupancy': 100} | {'path_pose': 2, 'cell': [42, 35], 'occupancy': 254} |
| rpp | clear | clear |
| shim | clear | clear |
| mppi | clear | clear |
