# Controller design 2026-11-26

Plant K e^(-tau s)/s: K = 1.080; dead time after the pulses 48.0 ± 13.6 ms (mean ± std). Design dead time = mean + 1 std + Ts/2 = **66.6 ms**. Simulation plant: dead time 48.0 ms (the hold of the controller output is in the simulation itself).

| Var | Controller | Kp [1/s] | Ti [s] | Td [ms] | ωc [rad/s] | PM design | GM | DM [ms] | PM at 80 ms | PM at 103 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| A | SIMC PI, Tc = tau, k1 = 4 (standard) | 6.95 | 0.533 | 0.0 | 7.7 | 46.9° | 2.96 | 106 | 40.8° | 30.9° |
| B | SIMC PI, Tc = tau, k1 = 1.44 | 6.95 | 0.192 | 0.0 | 8.7 | 25.8° | 2.54 | 52 | 19.0° | 7.8° |
| C | SIMC PI, Tc = 2 tau (calm) | 4.63 | 0.799 | 0.0 | 5.1 | 56.7° | 4.54 | 192 | 52.7° | 46.1° |
| D | SIMC PI, Tc = 0.8 tau (fastest) | 7.72 | 0.480 | 0.0 | 8.6 | 43.6° | 2.65 | 89 | 36.9° | 25.9° |
| E | P only, Kp of A | 6.95 | 0.000 | 0.0 | 7.5 | 61.4° | 3.14 | 143 | 55.5° | 45.9° |
| Fast | SIMC PI, Tc = 0.6 tau: faster, small overshoot, more jitter | 8.69 | 0.426 | 0.0 | 9.7 | 39.5° | 2.33 | 71 | 32.0° | 19.5° |
| Calm | P only, Tc = 3 tau: calm at standstill, no overshoot, lags a moving target | 3.47 | 0.000 | 0.0 | 3.8 | 75.7° | 6.28 | 352 | 72.8° | 67.9° |
| F | PID: A + Td = tau/2 (series), parallel form | 7.38 | 0.566 | 31.4 | 8.8 | 58.0° | 2.31 | 115 | 51.2° | 39.9° |
| P | pole placement PID, triple Pade pole at -13.9 1/s | 13.15 | 0.250 | 25.4 | 14.2 | 40.2° | 1.89 | 49 | 29.1° | 10.8° |
| Pred | PID with predictor, P only (Kp 6) | 6.00 | 0.000 | 0.0 | 6.5 | 87.2° | 32.32 | 235 | 79.8° | 79.8° |

Simulated (firmware algorithm, speed ±500 mm/s, acceleration 5000 mm/s², plant dead time = mean):

| Var | 10 mm step: overshoot, rise, settling ±1 mm | 50 mm step: overshoot, rise, settling ±5 mm | target at 100 mm/s: max error | standstill: std of speed cmd, of distance | poles (Padé) |
|---|---|---|---|---|---|
| A | 22 %, 120 ms, 759 ms | 28 %, 120 ms, 1069 ms | 12.1 mm | 23 mm/s, 3.3 mm | -9.9+7.7j, -9.9-7.7j, -2.7 |
| B | 53 %, 80 ms, 549 ms | 72 %, 120 ms, 909 ms | 11.2 mm | 26 mm/s, 3.6 mm | -15.4, -3.6+8.0j, -3.6-8.0j |
| C | 17 %, 190 ms, 1149 ms | 19 %, 190 ms, 1609 ms | 16.4 mm | 15 mm/s, 3.2 mm | -17.3, -5.8, -1.9 |
| D | 25 %, 80 ms, 679 ms | 36 %, 120 ms, 939 ms | 11.3 mm | 26 mm/s, 3.4 mm | -9.4+9.5j, -9.4-9.5j, -2.9 |
| E | 0 %, 120 ms, 199 ms | 1 %, 160 ms, 269 ms | 13.3 mm | 22 mm/s, 3.2 mm | -11.3+9.9j, -11.3-9.9j |
| Fast | 31 %, 80 ms, 589 ms | 46 %, 120 ms, 829 ms | 10.6 mm | 30 mm/s, 3.4 mm | -8.7+11.3j, -8.7-11.3j, -3.3 |
| Calm | 0 %, 470 ms, 549 ms | 0 %, 470 ms, 679 ms | 26.4 mm | 11 mm/s, 3.1 mm | -20.9, -5.4 |
| F | 17 %, 120 ms, 909 ms | 20 %, 120 ms, 1229 ms | 10.3 mm | 35 mm/s, 3.3 mm | -30.0, -6.5, -2.9 |
| P | 78 %, 40 ms, 299 ms | 63 %, 120 ms, 1109 ms | 8.6 mm | 112 mm/s, 4.2 mm | -13.9+0.0j, -13.9-0.0j, -13.9 |
| Pred | 4 %, 40 ms, 119 ms | 2 %, 120 ms, 269 ms | 36.8 mm | 0 mm/s, 3.0 mm | -11.8+7.5j, -11.8-7.5j |
