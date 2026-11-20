# Controller design 2026-11-20

Plant K e^(-tau s)/s: K = 1.017; dead time after the pulses 48.0 ± 13.6 ms (mean ± std). Design dead time = mean + 1 std + Ts/2 = **66.6 ms**. Simulation plant: dead time 48.0 ms (the hold of the controller output is in the simulation itself).

| Var | Controller | Kp [1/s] | Ti [s] | Td [ms] | ωc [rad/s] | PM design | GM | DM [ms] | PM at 72 ms | PM at 103 ms |
|---|---|---|---|---|---|---|---|---|---|---|
| A | SIMC PI, Tc = tau, k1 = 4 (standard) | 7.38 | 0.533 | 0.0 | 7.7 | 46.9° | 2.96 | 106 | 44.3° | 30.9° |
| B | SIMC PI, Tc = tau, k1 = 1.44 | 7.38 | 0.192 | 0.0 | 8.7 | 25.8° | 2.54 | 52 | 22.9° | 7.8° |
| C | SIMC PI, Tc = 2 tau (calm) | 4.92 | 0.799 | 0.0 | 5.1 | 56.7° | 4.54 | 192 | 55.0° | 46.1° |
| D | SIMC PI, Tc = 0.8 tau (fastest) | 8.20 | 0.480 | 0.0 | 8.6 | 43.6° | 2.65 | 89 | 40.7° | 25.9° |
| E | P only, Kp of A | 7.38 | 0.000 | 0.0 | 7.5 | 61.4° | 3.14 | 143 | 58.8° | 45.9° |
| Fast | SIMC PI, Tc = 0.6 tau: faster, small overshoot, more jitter | 9.23 | 0.426 | 0.0 | 9.7 | 39.5° | 2.33 | 71 | 36.3° | 19.5° |
| Calm | P only, Tc = 3 tau: calm at standstill, no overshoot, lags a moving target | 3.69 | 0.000 | 0.0 | 3.8 | 75.7° | 6.28 | 352 | 74.4° | 67.9° |
| F | PID: A + Td = tau/2 (series), parallel form | 7.84 | 0.566 | 31.4 | 8.8 | 58.0° | 2.31 | 115 | 55.1° | 39.9° |
| P | pole placement PID, triple Pade pole at -13.9 1/s | 13.97 | 0.250 | 25.4 | 14.2 | 40.2° | 1.89 | 49 | 35.4° | 10.8° |
| Pred | PID with predictor, P only (Kp 12) | 12.00 | 0.000 | 0.0 | 12.2 | 84.8° | 17.16 | 121 | 70.8° | 70.8° |

Simulated (firmware algorithm, speed ±500 mm/s, acceleration 5000 mm/s², plant dead time = mean):

| Var | 10 mm step: overshoot, rise, settling ±1 mm | 50 mm step: overshoot, rise, settling ±5 mm | target at 100 mm/s: max error | standstill: std of speed cmd, of distance | poles (Padé) |
|---|---|---|---|---|---|
| A | 22 %, 120 ms, 759 ms | 28 %, 120 ms, 1069 ms | 12.1 mm | 24 mm/s, 3.3 mm | -9.9+7.7j, -9.9-7.7j, -2.7 |
| B | 53 %, 80 ms, 549 ms | 64 %, 120 ms, 909 ms | 11.2 mm | 28 mm/s, 3.6 mm | -15.4, -3.6+8.0j, -3.6-8.0j |
| C | 17 %, 190 ms, 1149 ms | 19 %, 190 ms, 1609 ms | 16.4 mm | 16 mm/s, 3.2 mm | -17.3, -5.8, -1.9 |
| D | 25 %, 80 ms, 679 ms | 37 %, 120 ms, 989 ms | 11.3 mm | 28 mm/s, 3.4 mm | -9.4+9.5j, -9.4-9.5j, -2.9 |
| E | 0 %, 120 ms, 199 ms | 1 %, 160 ms, 269 ms | 13.3 mm | 23 mm/s, 3.2 mm | -11.3+9.9j, -11.3-9.9j |
| Fast | 31 %, 80 ms, 589 ms | 38 %, 120 ms, 719 ms | 10.6 mm | 32 mm/s, 3.4 mm | -8.7+11.3j, -8.7-11.3j, -3.3 |
| Calm | 0 %, 470 ms, 549 ms | 0 %, 470 ms, 679 ms | 26.4 mm | 11 mm/s, 3.1 mm | -20.9, -5.4 |
| F | 17 %, 120 ms, 909 ms | 20 %, 120 ms, 1229 ms | 10.4 mm | 37 mm/s, 3.3 mm | -30.0, -6.5, -2.9 |
| P | 79 %, 40 ms, 299 ms | 59 %, 120 ms, 1109 ms | 8.7 mm | 118 mm/s, 4.2 mm | -13.9+0.0j, -13.9-0.0j, -13.9 |
| Pred | 0 %, 160 ms, 239 ms | 0 %, 190 ms, 339 ms | 12.2 mm | 23 mm/s, 3.4 mm | -8.9+16.9j, -8.9-16.9j |
