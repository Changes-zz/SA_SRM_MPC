# Crossing seeds 4402 and 4403: forensic audit

Generated from the trial files by `python3 benchmarks/risk_measures/forensics_crossing_4402_4403.py`. ROS timestamps are simulation seconds; elapsed times are relative to each trial’s first request. North is yaw π/2. All headings use simulator odometry.

## Controller and launch parity

- `config.yaml`: parsed YAML identical across all three roots: **True**; byte-identical: **False**. SHA-256 (88, 89, benchmark): de0b0d550de33c9b, 71c0149383dbbf45, 71c0149383dbbf45.
- `integration_config.yaml`: parsed YAML identical across all three roots: **True**; byte-identical: **False**. SHA-256 (88, 89, benchmark): f751feb2e7fd184a, caafedb1efa49d05, caafedb1efa49d05.
- `environment`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/environment`: **True**.
- `integration`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/integration`: **True**.
- `mpc`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/mpc`: **True**.
- `prediction`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/prediction`: **True**.
- `risk`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/risk`: **True**.
- `sa_srm_mpc_gazebo`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_gazebo`: **True**.
- `sa_srm_mpc_ros`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros`: **True**.
- `settings.py`: all symlinks resolve to `/home/changes/Research/SA_SRM_MPC/settings.py`: **True**.

These symlinks establish current filesystem identity, not a historical code snapshot; there is no independent proof of code bytes at execution time.

Exact recorded crossing launches (the raw argv is preserved here; flag order has no inferred effect):

- 88 seed 1: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/trials/N0_AB1_anchor_crossing_nominal --mpc-root /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --scan-noise-std 0 --scan-delay 0 --scan-seed 1 --speed-limit 0.28 --domain 230 --port 11473`
- 88 seed 4401: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/trials/N0_AB1_anchor_crossing_impaired --mpc-root /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4401 --speed-limit 0.28 --domain 230 --port 11474`
- 88 seed 4402: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/trials/N0_AB1_anchor_crossing_impaired_s4402 --mpc-root /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4402 --speed-limit 0.28 --domain 230 --port 11473`
- 88 seed 4403: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/trials/N0_AB1_anchor_crossing_impaired_s4403 --mpc-root /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4403 --speed-limit 0.28 --domain 230 --port 11474`
- 88 seed 4404: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/trials/N0_AB1_anchor_crossing_impaired_s4404 --mpc-root /home/changes/Research/SA_SRM_MPC/results/88_ab1_neighborhood_and_multiseed/mpc_roots/N0_AB1_anchor --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4404 --speed-limit 0.28 --domain 230 --port 11475`
- 89/90 seed 1: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/trials/SA_SRM_MPC_crossing_nominal --mpc-root /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/mpc_roots/SA_SRM_MPC --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --speed-limit 0.28 --scan-noise-std 0 --scan-delay 0 --scan-seed 1 --domain 230 --port 11473`
- 89/90 seed 4401: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/trials/SA_SRM_MPC_crossing_impaired --mpc-root /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/mpc_roots/SA_SRM_MPC --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --speed-limit 0.28 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4401 --domain 230 --port 11473`
- 89/90 seed 4402: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/90_multiseed_and_stress_comparison/trials/SA_SRM_MPC_crossing_impaired_4402 --mpc-root /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/mpc_roots/SA_SRM_MPC --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --speed-limit 0.28 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4402 --domain 230 --port 11473`
- 89/90 seed 4403: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/90_multiseed_and_stress_comparison/trials/SA_SRM_MPC_crossing_impaired_4403 --mpc-root /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/mpc_roots/SA_SRM_MPC --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --speed-limit 0.28 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4403 --domain 230 --port 11474`
- 89/90 seed 4404: `/usr/bin/python3 /home/changes/Research/SA_SRM_MPC/sa_srm_mpc_ros/tools/run_wall_smoke.py --output /home/changes/Research/SA_SRM_MPC/results/90_multiseed_and_stress_comparison/trials/SA_SRM_MPC_crossing_impaired_4404 --mpc-root /home/changes/Research/SA_SRM_MPC/results/89_risk_measure_comparison/mpc_roots/SA_SRM_MPC --scene scene1 --scenario crossing --mode motion --seconds 90 --post-goal-seconds 0 --speed-limit 0.28 --scan-noise-std 0.01 --scan-delay 0.05 --scan-seed 4404 --domain 230 --port 11474`

Compare paired argv directly above: output and MPC-root paths, port, and flag order may differ; domain, scenario, speed, noise, delay, seed, duration and post-goal settings are visible.

## Ten-trial comparison

Crossing yaw is the maximum signed wrapped odometry heading relative to north before the first y > 1.2 m, matching the benchmark publication metric. Active RTF is the watchdog ROS/steady-clock ratio from the first request to the last watchdog tick. Dynamic present is the first request containing at least one obstacle, not proof of correct identity matching.

| Experiment seed | First ROS | Arrival s | Crossing yaw ° | Circle gap m | Wall gap m | Low-speed s | Raw success | Worker p95 ms | RTF | Track first ROS |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 88 1 | 2.93 | 18.94 | 3.0 | 0.327 | 1.699 | 0.53 | 0.995 | 39.8 | 1.000 | 2.93 |
| 88 4401 | 3.50 | 19.15 | 3.5 | 0.336 | 1.696 | 0.57 | 0.995 | 39.3 | 0.999 | 3.50 |
| 88 4402 | 2.85 | 19.21 | 3.4 | 0.337 | 1.694 | 0.56 | 0.995 | 38.4 | 1.000 | 2.85 |
| 88 4403 | 3.60 | 18.96 | 4.1 | 0.307 | 1.692 | 0.11 | 0.995 | 37.4 | 1.000 | 3.60 |
| 88 4404 | 3.60 | 19.74 | 4.3 | 0.315 | 1.694 | 0.20 | 0.995 | 38.7 | 1.000 | 3.60 |
| 89/90 1 | 3.79 | 18.53 | 2.5 | 0.343 | 1.697 | 0.09 | 1.000 | 37.6 | 1.000 | 3.79 |
| 89/90 4401 | 3.94 | 19.59 | 3.1 | 0.340 | 1.696 | 0.28 | 0.995 | 37.9 | 1.000 | 3.94 |
| 89/90 4402 | 3.62 | 26.16 | 178.2 | 0.213 | 1.162 | 2.08 | 0.977 | 51.0 | 0.999 | 3.62 |
| 89/90 4403 | 3.62 | 25.18 | 178.9 | 0.208 | 1.113 | 0.68 | 1.000 | 43.0 | 1.000 | 3.62 |
| 89/90 4404 | 3.63 | 18.68 | 4.0 | 0.314 | 1.694 | 0.09 | 0.995 | 38.7 | 1.000 | 3.63 |

Initial robot and interpolated obstacle truth at each first request: robot `(x, y, yaw rad, v)`; truth `(x, y, vx, vy)`; velocities are centered 0.2 s position differences (or shorter at recording boundaries), reducing repeated-sample artifacts.

| Trial | Robot | Obstacle truth |
|---|---|---|
| 88 1 | 0.0001, -0.9998, 1.5710, 0.0001 | 1.1355, 1.2000, -0.2101, 0.0000 |
| 88 4401 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.1465, 1.2000, -0.2089, 0.0000 |
| 88 4402 | 0.0001, -0.9998, 1.5710, 0.0001 | 1.1538, 1.2000, -0.2081, 0.0000 |
| 88 4403 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.1276, 1.2000, -0.2110, 0.0000 |
| 88 4404 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.1276, 1.2000, -0.2110, 0.0000 |
| 89/90 1 | 0.0001, -0.9997, 1.5711, 0.0001 | 1.0027, 1.2000, -0.2232, 0.0000 |
| 89/90 4401 | 0.0001, -0.9997, 1.5711, 0.0001 | 1.0650, 1.2000, -0.2175, 0.0000 |
| 89/90 4402 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.3293, 1.2000, -0.1844, 0.0000 |
| 89/90 4403 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.3275, 1.2000, -0.1846, 0.0000 |
| 89/90 4404 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.1313, 1.2000, -0.2106, 0.0000 |

## Cycle traces and turn onset

The first literal numerical difference is cycle 1: independent runs have distinct input states, measurements and timings, so exact equality is not expected. The operational turn-onset marker below is the first request with |yaw − north| ≥ 5°, not a claim of a unique causal bifurcation. Results are joined by plan ID; tick omega is the closest tick in ROS time, not necessarily the command produced by that result. Obstacle truth is interpolated at request time; estimate is the first requested dynamic track. Theta is first prediction element; `warm_started` is logged, but preset seed selection and full warm-start buffers are not logged.

### Seed 4402

| Trial / marker | Plan | Request ROS | Robot x,y,yaw,v | Truth x,y,vx,vy | Estimate x,y,vx,vy | Planned / nearest tick ω | Costs goal,control,risk,slack | Status / success / fallback | Warm | θ first |
|---|---:|---:|---|---|---|---|---|---|---|---:|
| 88 first | 1 | 2.85 | 0.0001, -0.9998, 1.5710, 0.0001 | 1.1538, 1.2000, -0.2081, 0.0000 | 1.1733, 1.1973, -0.1861, 0.0009 | -0.0000 / 0.0000 | 3626.3602, 0.2998, 0.5909, 0.0000 | 0 / True /  | False | 0.6118 |
| 88 adjacent | 37 | 6.45 | -0.0055, -0.1646, 1.4975, 0.2856 | 0.3020, 1.2000, -0.2498, 0.0000 | 0.3185, 1.1842, -0.2479, -0.0020 | -0.2745 / -0.3428 | 2448.7687, 1.4035, 8.3038, 3.6625 | 0 / True /  | True | 0.5859 |
| 88 onset | 38 | 6.55 | -0.0046, -0.1362, 1.4725, 0.2833 | 0.2771, 1.2000, -0.2497, 0.0000 | 0.2942, 1.1880, -0.2473, 0.0037 | -0.1809 / -0.1830 | 2415.7420, 1.3493, 8.4126, 3.5433 | 0 / True /  | True | 0.5875 |
| 88 adjacent | 39 | 6.65 | -0.0026, -0.1077, 1.4553, 0.2830 | 0.2521, 1.2000, -0.2494, 0.0000 | 0.2687, 1.1866, -0.2483, 0.0012 | -0.2041 / -0.1452 | 2386.6526, 1.2639, 8.7511, 3.4426 | 0 / True /  | True | 0.5892 |
| 89/90 first | 1 | 3.62 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.3293, 1.2000, -0.1844, 0.0000 | 1.3348, 1.1871, -0.1646, -0.0042 | -0.0011 / 0.0000 | 3626.2710, 0.2998, 0.3982, 0.0000 | 0 / True /  | False | 0.6544 |
| 89/90 adjacent | 33 | 6.83 | -0.0029, -0.1568, 1.6518, 0.2784 | 0.6235, 1.2000, -0.2455, 0.0000 | 0.6327, 1.1838, -0.2355, -0.0012 | 0.1951 / 0.1247 | 2441.9004, 1.5366, 7.4855, 5.6468 | 0 / True /  | True | 0.6228 |
| 89/90 onset | 34 | 6.92 | -0.0039, -0.1378, 1.6588, 0.2803 | 0.5989, 1.2000, -0.2463, 0.0000 | 0.6090, 1.1836, -0.2358, -0.0013 | 0.2074 / 0.1951 | 2422.9567, 1.5745, 7.6744, 5.8106 | 0 / True /  | True | 0.5957 |
| 89/90 adjacent | 35 | 7.02 | -0.0059, -0.1092, 1.6742, 0.2805 | 0.5743, 1.2000, -0.2470, 0.0000 | 0.5829, 1.1840, -0.2394, -0.0006 | 0.1825 / 0.1540 | 2399.8635, 1.6676, 7.8003, 6.4020 | 0 / True /  | True | 0.5974 |

First 40 request cycles (logged input and output, paired by cycle index, not synchronized physical time):

| Cycle | Exp 88 ROS; state x,y,yaw,v; planned ω; status/fallback | Exp 90 ROS; state x,y,yaw,v; planned ω; status/fallback |
|---:|---|---|
| 1 | 2.85; (0.0001, -0.9998, 1.5710, 0.0001); -0.0000; 0/ | 3.62; (0.0001, -0.9998, 1.5711, 0.0001); -0.0011; 0/ |
| 2 | 2.95; (0.0001, -0.9998, 1.5710, 0.0001); 0.0014; 0/ | 3.72; (0.0001, -0.9988, 1.5710, 0.0507); 0.0013; 0/ |
| 3 | 3.05; (0.0001, -0.9998, 1.5710, 0.0001); 0.0014; 0/ | 3.82; (0.0001, -0.9890, 1.5710, 0.1503); 0.0014; 0/ |
| 4 | 3.15; (0.0001, -0.9998, 1.5710, 0.0001); 0.0014; 0/ | 3.92; (0.0001, -0.9691, 1.5711, 0.2380); 0.0022; 0/ |
| 5 | 3.25; (0.0001, -0.9998, 1.5710, 0.0001); 0.0014; 0/ | 4.02; (0.0001, -0.9432, 1.5712, 0.2679); 0.0018; 0/ |
| 6 | 3.35; (0.0001, -0.9998, 1.5710, 0.0001); 0.0012; 0/ | 4.12; (0.0001, -0.9158, 1.5712, 0.2723); 0.0017; 0/ |
| 7 | 3.46; (0.0001, -0.9921, 1.5711, 0.2408); 0.0014; 0/ | 4.22; (0.0001, -0.8879, 1.5713, 0.2748); 0.0030; 0/ |
| 8 | 3.55; (0.0000, -0.9732, 1.5712, 0.2801); 0.0016; 0/ | 4.32; (0.0001, -0.8598, 1.5713, 0.2772); 0.0018; 0/ |
| 9 | 3.65; (0.0000, -0.9446, 1.5712, 0.2800); 0.0015; 0/ | 4.42; (0.0001, -0.8314, 1.5713, 0.2796); 0.0043; 0/ |
| 10 | 3.75; (0.0000, -0.9161, 1.5712, 0.2800); 0.0019; 0/ | 4.52; (0.0001, -0.8030, 1.5714, 0.2789); 0.0038; 0/ |
| 11 | 3.85; (0.0000, -0.8875, 1.5712, 0.2811); 0.0020; 0/ | 4.62; (0.0001, -0.7746, 1.5714, 0.2793); 0.0037; 0/ |
| 12 | 3.95; (0.0000, -0.8590, 1.5713, 0.2794); 0.0020; 0/ | 4.72; (0.0000, -0.7556, 1.5714, 0.2797); 0.0031; 0/ |
| 13 | 4.05; (0.0000, -0.8304, 1.5713, 0.2800); 0.0024; 0/ | 4.82; (0.0000, -0.7271, 1.5714, 0.2798); 0.0027; 0/ |
| 14 | 4.15; (-0.0000, -0.8019, 1.5713, 0.2800); 0.0068; 0/ | 4.92; (0.0000, -0.6985, 1.5714, 0.2800); 0.0078; 0/ |
| 15 | 4.25; (-0.0000, -0.7734, 1.5714, 0.2798); 0.0056; 0/ | 5.02; (0.0000, -0.6700, 1.5716, 0.2797); 0.0064; 0/ |
| 16 | 4.35; (-0.0000, -0.7448, 1.5714, 0.2799); 0.0038; 0/ | 5.12; (-0.0000, -0.6415, 1.5716, 0.2798); 0.0075; 0/ |
| 17 | 4.46; (-0.0001, -0.7163, 1.5714, 0.2800); 0.0035; 0/ | 5.22; (-0.0000, -0.6129, 1.5717, 0.2798); 0.0062; 0/ |
| 18 | 4.55; (-0.0001, -0.6877, 1.5714, 0.2800); 0.0025; 0/ | 5.32; (-0.0001, -0.5844, 1.5717, 0.2799); 0.0058; 0/ |
| 19 | 4.65; (-0.0001, -0.6591, 1.5714, 0.2800); 0.0054; 0/ | 5.42; (-0.0001, -0.5559, 1.5717, 0.2799); 0.0096; 0/ |
| 20 | 4.75; (-0.0001, -0.6401, 1.5715, 0.2800); 0.0046; 0/ | 5.52; (-0.0001, -0.5273, 1.5718, 0.2799); 0.0072; 0/ |
| 21 | 4.85; (-0.0001, -0.6115, 1.5715, 0.2800); 0.0036; 0/ | 5.62; (-0.0001, -0.4987, 1.5718, 0.2800); 0.0090; 0/ |
| 22 | 4.95; (-0.0001, -0.5830, 1.5715, 0.2800); 0.0025; 0/ | 5.72; (-0.0002, -0.4702, 1.5719, 0.2800); 0.0076; 0/ |
| 23 | 5.05; (-0.0002, -0.5544, 1.5715, 0.2800); 0.0030; 0/ | 5.82; (-0.0002, -0.4416, 1.5719, 0.2800); 0.0103; 0/ |
| 24 | 5.15; (-0.0002, -0.5259, 1.5715, 0.2800); 0.0026; 0/ | 5.93; (-0.0002, -0.4131, 1.5720, 0.2800); 0.0266; 0/ |
| 25 | 5.25; (-0.0002, -0.4973, 1.5715, 0.2800); 0.0021; 0/ | 6.02; (-0.0003, -0.3845, 1.5723, 0.2800); 0.1161; 0/ |
| 26 | 5.35; (-0.0002, -0.4687, 1.5715, 0.2800); 0.0021; 0/ | 6.12; (-0.0003, -0.3561, 1.5751, 0.2802); 0.1723; 0/ |
| 27 | 5.45; (-0.0002, -0.4402, 1.5716, 0.2801); 0.0294; 0/ | 6.22; (-0.0002, -0.3275, 1.5830, 0.2798); 0.1919; 0/ |
| 28 | 5.56; (-0.0002, -0.4116, 1.5718, 0.2800); 0.0371; 0/ | 6.32; (-0.0002, -0.2989, 1.5942, 0.2808); 0.1792; 0/ |
| 29 | 5.65; (-0.0003, -0.3831, 1.5724, 0.2818); 0.0267; 0/ | 6.42; (-0.0002, -0.2798, 1.6019, 0.2765); 0.1768; 0/ |
| 30 | 5.75; (-0.0003, -0.3545, 1.5726, 0.2802); 0.0183; 0/ | 6.52; (-0.0010, -0.2513, 1.6138, 0.2822); 0.1757; 0/ |
| 31 | 5.85; (-0.0004, -0.3259, 1.5726, 0.2803); -0.0226; 0/ | 6.62; (-0.0015, -0.2228, 1.6257, 0.2775); 0.1824; 0/ |
| 32 | 5.95; (-0.0004, -0.2973, 1.5720, 0.2800); -0.1133; 0/ | 6.72; (-0.0018, -0.1945, 1.6369, 0.2770); 0.1742; 0/ |
| 33 | 6.05; (-0.0006, -0.2688, 1.5693, 0.2804); -0.2329; 0/ | 6.83; (-0.0029, -0.1568, 1.6518, 0.2784); 0.1951; 0/ |
| 34 | 6.15; (-0.0014, -0.2402, 1.5601, 0.2782); -0.3132; 9/escape_candidate | 6.92; (-0.0039, -0.1378, 1.6588, 0.2803); 0.2074; 0/ |
| 35 | 6.25; (-0.0027, -0.2118, 1.5422, 0.2776); -0.3645; 0/ | 7.02; (-0.0059, -0.1092, 1.6742, 0.2805); 0.1825; 0/ |
| 36 | 6.35; (-0.0046, -0.1836, 1.5160, 0.2795); -0.3428; 0/ | 7.12; (-0.0085, -0.0807, 1.6882, 0.2803); 0.1623; 0/ |
| 37 | 6.45; (-0.0055, -0.1646, 1.4975, 0.2856); -0.2745; 0/ | 7.22; (-0.0117, -0.0522, 1.7005, 0.2806); 0.1500; 0/ |
| 38 | 6.55; (-0.0046, -0.1362, 1.4725, 0.2833); -0.1809; 0/ | 7.32; (-0.0152, -0.0239, 1.7107, 0.2796); 0.1847; 0/ |
| 39 | 6.65; (-0.0026, -0.1077, 1.4553, 0.2830); -0.2041; 0/ | 7.42; (-0.0191, 0.0044, 1.7218, 0.2802); 0.2239; 0/ |
| 40 | 6.75; (0.0004, -0.0792, 1.4430, 0.2792); -0.3404; 0/ | 7.51; (-0.0230, 0.0327, 1.7365, 0.2804); 0.2695; 0/ |

88 near onset ±1 s: 6.22 result escape_candidate escape candidate; Iteration limit reached

89/90 near onset ±1 s: none of the specified logged events/fallbacks.
### Seed 4403

| Trial / marker | Plan | Request ROS | Robot x,y,yaw,v | Truth x,y,vx,vy | Estimate x,y,vx,vy | Planned / nearest tick ω | Costs goal,control,risk,slack | Status / success / fallback | Warm | θ first |
|---|---:|---:|---|---|---|---|---|---|---|---:|
| 88 first | 1 | 3.60 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.1276, 1.2000, -0.2110, 0.0000 | 1.1398, 1.1881, -0.1858, 0.0009 | -0.0009 / 0.0000 | 3626.2710, 0.2998, 0.5641, 0.0000 | 0 / True /  | False | 0.5980 |
| 88 adjacent | 35 | 7.00 | -0.0071, -0.1019, 1.4856, 0.2790 | 0.3208, 1.2000, -0.2499, 0.0000 | 0.3301, 1.1842, -0.2475, -0.0007 | -0.3765 / -0.3342 | 2391.8836, 1.4187, 8.6282, 4.0660 | 0 / True /  | True | 0.5974 |
| 88 onset | 36 | 7.10 | -0.0073, -0.0735, 1.4511, 0.2732 | 0.2958, 1.2000, -0.2498, 0.0000 | 0.3059, 1.1816, -0.2467, -0.0042 | -0.3571 / -0.2794 | 2367.8476, 1.3263, 8.9054, 4.1459 | 0 / True /  | True | 0.5990 |
| 88 adjacent | 37 | 7.20 | -0.0050, -0.0453, 1.4258, 0.2800 | 0.2708, 1.2000, -0.2496, 0.0000 | 0.2815, 1.1842, -0.2464, 0.0000 | -0.3506 / -0.2954 | 2336.7803, 1.2293, 9.0884, 4.1510 | 0 / True /  | True | 0.6007 |
| 89/90 first | 1 | 3.62 | 0.0001, -0.9998, 1.5711, 0.0001 | 1.3275, 1.2000, -0.1846, 0.0000 | 1.3381, 1.2013, -0.1705, 0.0030 | -0.0009 / 0.0000 | 3626.2710, 0.2998, 0.4212, 0.0000 | 0 / True /  | False | 0.6544 |
| 89/90 adjacent | 33 | 6.82 | -0.0007, -0.1593, 1.6529, 0.2720 | 0.6211, 1.2000, -0.2456, 0.0000 | 0.6271, 1.1818, -0.2379, 0.0000 | 0.1532 / 0.1004 | 2441.3597, 1.5022, 7.4197, 5.4704 | 0 / True /  | True | 0.5941 |
| 89/90 onset | 34 | 6.92 | -0.0024, -0.1308, 1.6605, 0.2775 | 0.5965, 1.2000, -0.2464, 0.0000 | 0.6036, 1.1833, -0.2375, 0.0020 | 0.1833 / 0.1305 | 2415.4830, 1.5835, 7.6211, 5.8160 | 0 / True /  | True | 0.5957 |
| 89/90 adjacent | 35 | 7.02 | -0.0040, -0.1025, 1.6697, 0.2775 | 0.5718, 1.2000, -0.2470, 0.0000 | 0.5800, 1.1831, -0.2373, 0.0016 | 0.2074 / 0.1504 | 2392.3187, 1.6714, 7.9877, 6.3833 | 0 / True /  | True | 0.5974 |

First 40 request cycles (logged input and output, paired by cycle index, not synchronized physical time):

| Cycle | Exp 88 ROS; state x,y,yaw,v; planned ω; status/fallback | Exp 90 ROS; state x,y,yaw,v; planned ω; status/fallback |
|---:|---|---|
| 1 | 3.60; (0.0001, -0.9998, 1.5711, 0.0001); -0.0009; 0/ | 3.62; (0.0001, -0.9998, 1.5711, 0.0001); -0.0009; 0/ |
| 2 | 3.70; (0.0001, -0.9983, 1.5711, 0.0502); 0.0014; 0/ | 3.72; (0.0001, -0.9983, 1.5711, 0.0502); 0.0013; 0/ |
| 3 | 3.80; (0.0001, -0.9875, 1.5711, 0.1501); 0.0018; 0/ | 3.82; (0.0001, -0.9875, 1.5711, 0.1501); 0.0014; 0/ |
| 4 | 3.90; (0.0001, -0.9664, 1.5711, 0.2490); 0.0019; 0/ | 3.92; (0.0001, -0.9659, 1.5712, 0.2501); 0.0017; 0/ |
| 5 | 4.00; (0.0001, -0.9391, 1.5711, 0.2797); 0.0020; 0/ | 4.02; (0.0001, -0.9385, 1.5713, 0.2801); 0.0007; 0/ |
| 6 | 4.10; (0.0001, -0.9106, 1.5711, 0.2799); 0.0019; 0/ | 4.12; (0.0001, -0.9100, 1.5713, 0.2797); 0.0003; 0/ |
| 7 | 4.20; (0.0001, -0.8820, 1.5712, 0.2801); 0.0039; 0/ | 4.22; (0.0000, -0.8814, 1.5713, 0.2798); 0.0005; 0/ |
| 8 | 4.30; (0.0001, -0.8534, 1.5712, 0.2802); 0.0050; 0/ | 4.32; (0.0000, -0.8529, 1.5714, 0.2798); 0.0007; 0/ |
| 9 | 4.40; (0.0001, -0.8344, 1.5713, 0.2801); 0.0034; 0/ | 4.42; (0.0000, -0.8243, 1.5714, 0.2796); 0.0010; 0/ |
| 10 | 4.50; (0.0000, -0.8058, 1.5713, 0.2798); 0.0024; 0/ | 4.52; (0.0000, -0.7958, 1.5714, 0.2801); 0.0011; 0/ |
| 11 | 4.60; (0.0000, -0.7773, 1.5713, 0.2799); 0.0066; 0/ | 4.62; (-0.0000, -0.7672, 1.5715, 0.2800); 0.0016; 0/ |
| 12 | 4.70; (0.0000, -0.7487, 1.5714, 0.2800); 0.0053; 0/ | 4.72; (-0.0000, -0.7386, 1.5715, 0.2808); 0.0019; 0/ |
| 13 | 4.80; (-0.0000, -0.7202, 1.5714, 0.2800); 0.0041; 0/ | 4.82; (-0.0000, -0.7196, 1.5715, 0.2791); 0.0086; 0/ |
| 14 | 4.90; (-0.0000, -0.6916, 1.5714, 0.2800); 0.0033; 0/ | 4.92; (-0.0000, -0.6911, 1.5717, 0.2795); 0.0075; 0/ |
| 15 | 5.00; (-0.0000, -0.6631, 1.5714, 0.2800); 0.0069; 0/ | 5.02; (-0.0001, -0.6626, 1.5718, 0.2797); 0.0059; 0/ |
| 16 | 5.10; (-0.0001, -0.6345, 1.5715, 0.2800); 0.0058; 0/ | 5.12; (-0.0001, -0.6340, 1.5718, 0.2798); 0.0048; 0/ |
| 17 | 5.20; (-0.0001, -0.6059, 1.5715, 0.2800); 0.0049; 0/ | 5.22; (-0.0001, -0.6055, 1.5718, 0.2799); 0.0083; 0/ |
| 18 | 5.30; (-0.0001, -0.5774, 1.5715, 0.2800); 0.0039; 0/ | 5.32; (-0.0002, -0.5770, 1.5719, 0.2799); 0.0068; 0/ |
| 19 | 5.40; (-0.0001, -0.5488, 1.5715, 0.2800); 0.0069; 0/ | 5.42; (-0.0002, -0.5484, 1.5719, 0.2800); 0.0087; 0/ |
| 20 | 5.50; (-0.0001, -0.5203, 1.5716, 0.2800); 0.0054; 0/ | 5.52; (-0.0002, -0.5198, 1.5720, 0.2800); 0.0079; 0/ |
| 21 | 5.60; (-0.0002, -0.4917, 1.5716, 0.2800); 0.0143; 0/ | 5.62; (-0.0003, -0.4913, 1.5720, 0.2800); 0.0064; 0/ |
| 22 | 5.70; (-0.0002, -0.4631, 1.5718, 0.2800); 0.0477; 0/ | 5.72; (-0.0003, -0.4627, 1.5720, 0.2800); 0.0095; 0/ |
| 23 | 5.80; (-0.0002, -0.4346, 1.5725, 0.2790); 0.0664; 0/ | 5.82; (-0.0003, -0.4342, 1.5721, 0.2800); 0.0076; 0/ |
| 24 | 5.90; (-0.0002, -0.4061, 1.5737, 0.2805); 0.0749; 0/ | 5.92; (-0.0004, -0.4056, 1.5721, 0.2800); 0.0754; 0/ |
| 25 | 6.00; (-0.0003, -0.3775, 1.5767, 0.2798); 0.0709; 0/ | 6.02; (-0.0004, -0.3770, 1.5731, 0.2808); 0.1452; 0/ |
| 26 | 6.10; (-0.0004, -0.3583, 1.5791, 0.2787); 0.0610; 0/ | 6.12; (-0.0003, -0.3485, 1.5783, 0.2813); 0.1785; 0/ |
| 27 | 6.20; (-0.0005, -0.3297, 1.5827, 0.2793); 0.0451; 0/ | 6.22; (0.0002, -0.3200, 1.5877, 0.2780); 0.2121; 0/ |
| 28 | 6.30; (-0.0008, -0.3012, 1.5834, 0.2787); 0.0151; 0/ | 6.32; (0.0009, -0.2915, 1.6011, 0.2860); 0.2112; 0/ |
| 29 | 6.40; (-0.0012, -0.2727, 1.5832, 0.2797); -0.0179; 0/ | 6.42; (0.0017, -0.2631, 1.6165, 0.2760); 0.1932; 0/ |
| 30 | 6.50; (-0.0015, -0.2442, 1.5828, 0.2793); -0.1096; 0/ | 6.52; (0.0020, -0.2443, 1.6262, 0.2769); 0.1708; 0/ |
| 31 | 6.60; (-0.0019, -0.2156, 1.5824, 0.2804); -0.3249; 0/ | 6.62; (0.0019, -0.2159, 1.6390, 0.2787); 0.1152; 0/ |
| 32 | 6.70; (-0.0024, -0.1871, 1.5755, 0.2765); -0.4523; 9/escape_candidate | 6.72; (0.0008, -0.1875, 1.6467, 0.2782); 0.1269; 0/ |
| 33 | 6.80; (-0.0038, -0.1586, 1.5539, 0.2786); -0.4987; 0/ | 6.82; (-0.0007, -0.1593, 1.6529, 0.2720); 0.1532; 0/ |
| 34 | 6.90; (-0.0058, -0.1304, 1.5219, 0.2829); -0.4643; 0/ | 6.92; (-0.0024, -0.1308, 1.6605, 0.2775); 0.1833; 0/ |
| 35 | 7.00; (-0.0071, -0.1019, 1.4856, 0.2790); -0.3765; 0/ | 7.02; (-0.0040, -0.1025, 1.6697, 0.2775); 0.2074; 0/ |
| 36 | 7.10; (-0.0073, -0.0735, 1.4511, 0.2732); -0.3571; 0/ | 7.12; (-0.0057, -0.0742, 1.6817, 0.2791); 0.1681; 0/ |
| 37 | 7.20; (-0.0050, -0.0453, 1.4258, 0.2800); -0.3506; 0/ | 7.22; (-0.0078, -0.0457, 1.6954, 0.2769); 0.1352; 0/ |
| 38 | 7.30; (-0.0015, -0.0169, 1.4022, 0.2776); -0.4457; 0/ | 7.32; (-0.0103, -0.0173, 1.7044, 0.2875); 0.1773; 0/ |
| 39 | 7.40; (0.0027, 0.0112, 1.3769, 0.2800); -0.4733; 0/ | 7.42; (-0.0131, 0.0109, 1.7144, 0.2770); 0.1995; 0/ |
| 40 | 7.50; (0.0074, 0.0395, 1.3425, 0.2779); -0.4415; 0/ | 7.52; (-0.0158, 0.0392, 1.7273, 0.2767); 0.2323; 0/ |

88 near onset ±1 s: 6.77 result escape_candidate escape candidate; Iteration limit reached

89/90 near onset ±1 s: none of the specified logged events/fallbacks.

## Offline controlled probes

The worker request is reconstructed from the logged request, using state_stamp, configured sampling seed + plan_id, and logged lidar inputs, including the logged acceleration standard deviation. Peer estimates are retimed by the state-stamp difference to preserve their original age. Each run below clears warm controls/slack, and removes the wall-clock solve deadline to make a repeatable cold-start diagnostic; this is **not** a replay of the hidden warm-start history or the online budget. Thus it cannot establish the exact online counterfactual or prove the cause of the original branch. `sigma` is available from offline predictions; online result records do not contain the full sigma array.

### Seed 4402, request 34 at ROS 6.92 s

| Input | Run | ω rad/s | Status | Success | Fallback | Cost total | σ first |
|---|---:|---:|---:|---|---|---:|---:|
| recorded | 1 | 0.21449 | 0 | True |  | 2438.016 | 0.05957 |
| recorded | 2 | 0.21449 | 0 | True |  | 2438.016 | 0.05957 |
| peer estimate, retimed | 1 | -0.85893 | 9 | False | escape_candidate | 2445.854 | 0.06091 |
| peer estimate, retimed | 2 | -0.85893 | 9 | False | escape_candidate | 2445.854 | 0.06091 |
| estimate x + 1 cm | 1 | 0.21302 | 9 | False | escape_candidate | 2436.649 | 0.05957 |
| estimate x + 1 cm | 2 | 0.21302 | 9 | False | escape_candidate | 2436.649 | 0.05957 |
### Seed 4403, request 34 at ROS 6.92 s

| Input | Run | ω rad/s | Status | Success | Fallback | Cost total | σ first |
|---|---:|---:|---:|---|---|---:|---:|
| recorded | 1 | 0.18759 | 9 | False | escape_candidate | 2430.504 | 0.05957 |
| recorded | 2 | 0.18759 | 9 | False | escape_candidate | 2430.504 | 0.05957 |
| peer estimate, retimed | 1 | -0.96543 | 0 | True |  | 2440.068 | 0.05957 |
| peer estimate, retimed | 2 | -0.96543 | 0 | True |  | 2440.068 | 0.05957 |
| estimate x + 1 cm | 1 | 0.19390 | 0 | True |  | 2429.150 | 0.05957 |
| estimate x + 1 cm | 2 | 0.19390 | 0 | True |  | 2429.150 | 0.05957 |

At the first request, the obstacle is approximately 0.18–0.20 m farther along +x in Exp 90 than in the matched Exp 88 runs; this is also true for seed 4403 despite only a 0.02 s difference in first-request ROS time. At the 5° onset, both Exp 90 requests have positive planned yaw rates and the corresponding Exp 88 requests have negative rates. The probe holds the selected Exp 90 robot state fixed: substituting the retimed reference estimate reverses the cold-start steering sign in both seeds. This establishes sensitivity to those combined estimate differences in the probe, not that any single estimate component or timing shift caused the original closed-loop detour.

## Interpretation and reporting language

The recorded trajectories show different steering histories for the paired seeds under the same parsed configuration and nominal launch settings. The inputs already differ at the first request; the timed sensor/estimator sequence and any solver warm-start history therefore cannot be held fixed by comparing these runs alone. The logs and cold-start probes do not isolate one change as the root cause of the turn; a stateful replay or controlled rerun would be needed to establish that causal counterfactual.

Suggested paper wording: “Two impaired crossing trials in the risk-comparison experiment took substantially longer and executed large heading excursions, despite using the same parsed controller configuration as the smooth anchor trials. Their recorded initial times and perception inputs differed; these observations do not isolate a unique cause or demonstrate a controller-code difference.”
