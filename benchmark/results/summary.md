## Steady-state tick timing, qpOASES (production back-end), median µs [p99]

runs: source 15, pip 15; p = permutation test on per-run medians

| scenario | phase | source | pip | pip/source (95% CI) | p | Cohen d |
|---|---|---:|---:|---|---:|---:|
| hold | stack | 796 [925] | 786 [947] | 0.988 (0.972–1.003) | 6.9e-02 | -0.7 |
| hold | solve | 335 [455] | 342 [499] | 1.019 (1.000–1.035) | 7.5e-02 | 0.7 |
| hold | total | 1170 [1437] | 1161 [1508] | 0.993 (0.975–1.012) | 2.6e-01 | -0.4 |
| reach | stack | 782 [914] | 768 [876] | 0.982 (0.971–0.993) | 6.0e-03 | -1.0 |
| reach | solve | 332 [488] | 336 [475] | 1.013 (0.996–1.025) | 2.6e-01 | 0.4 |
| reach | total | 1146 [1431] | 1133 [1367] | 0.989 (0.975–1.002) | 7.3e-02 | -0.7 |
| circle | stack | 783 [975] | 766 [875] | 0.979 (0.964–0.992) | 2.5e-03 | -1.2 |
| circle | solve | 333 [530] | 336 [449] | 1.010 (0.992–1.024) | 7.2e-01 | 0.1 |
| circle | total | 1147 [1564] | 1131 [1356] | 0.986 (0.970–1.000) | 2.9e-02 | -0.8 |
| self_collision | stack | 784 [931] | 767 [921] | 0.979 (0.969–0.991) | 2.7e-03 | -1.2 |
| self_collision | solve | 339 [491] | 342 [507] | 1.009 (0.994–1.021) | 8.2e-01 | 0.1 |
| self_collision | total | 1157 [1462] | 1140 [1481] | 0.985 (0.970–1.000) | 2.3e-02 | -0.8 |
| obstacle | stack | 789 [927] | 774 [879] | 0.980 (0.965–0.995) | 1.2e-02 | -1.0 |
| obstacle | solve | 332 [473] | 337 [442] | 1.015 (1.001–1.028) | 1.3e-01 | 0.6 |
| obstacle | total | 1152 [1458] | 1139 [1355] | 0.989 (0.970–1.004) | 1.1e-01 | -0.6 |
| base_drive | stack | 779 [1020] | 771 [891] | 0.990 (0.974–1.004) | 1.3e-01 | -0.6 |
| base_drive | solve | 332 [554] | 339 [474] | 1.020 (1.002–1.037) | 5.0e-01 | 0.3 |
| base_drive | total | 1144 [1592] | 1139 [1419] | 0.996 (0.977–1.015) | 4.2e-01 | -0.3 |
| ALL | stack | 784 [945] | 770 [892] | 0.982 (0.971–0.993) | 5.6e-03 | -1.1 |
| ALL | solve | 334 [501] | 338 [472] | 1.013 (0.999–1.026) | 1.9e-01 | 0.5 |
| ALL | total | 1150 [1493] | 1137 [1400] | 0.989 (0.975–1.001) | 6.4e-02 | -0.7 |

## Back-ends, all scenarios, median µs

| back-end | solve src | solve pip | ratio | tick src | tick pip | ratio | fails src/pip |
|---|---:|---:|---|---:|---:|---|---|
| qpOASES | 334 | 338 | 1.013 | 1150 | 1137 | 0.989 | 0/0 |
| OSQP | 8034 | 8068 | 1.004 | 8846 | 8870 | 1.003 | 0/0 |
| eiQuadProg | 407 | 409 | 1.004 | 1223 | 1212 | 0.992 | 0/0 |

## Paced at 100 Hz (like the node), qpOASES, all scenarios, median µs

- stack: source 752, pip 751 (ratio 1.000)
- solve: source 318, pip 322 (ratio 1.015)
- total: source 1123, pip 1126 (ratio 1.002)

## Cold start (qpOASES)

- source: import 35 ms, model load 4.3 ms, stack+solver build 10.7 ms, first solve 463 µs
- pip: import 14 ms, model load 2.4 ms, stack+solver build 9.1 ms, first solve 464 µs

## Equivalence (max |q_pip − q_src| over the trajectory)

- qpOASES|free: hold 4.4e-15, reach 2.7e-13, circle 7.0e-14, self_collision 3.6e-13, obstacle 6.1e-14, base_drive 4.5e-14
- qpOASES|paced: hold 4.4e-15, reach 2.7e-13, circle 7.0e-14, self_collision 3.6e-13, obstacle 6.1e-14, base_drive 4.5e-14
- OSQP|free: hold 1.1e-13, reach 6.1e-05, circle 1.7e-12, self_collision 4.2e-10, obstacle 7.1e-12, base_drive 6.0e-12
- eiQuadProg|free: hold 2.2e-16, reach 1.1e-16, circle 1.1e-16, self_collision 2.2e-16, obstacle 9.0e-13, base_drive 2.2e-16
