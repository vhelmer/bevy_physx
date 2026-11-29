# CPU, CUDA and Direct GPU synchronization benchmark

Measured on 2026-11-29 with an AMD Ryzen 5 7600X and an NVIDIA GeForce RTX
5060 Ti, using Linux, PhysX 5.13.0 in release configuration, and CUDA 12.9.1.
All modes used the PGS solver and six PhysX dispatcher workers. The benchmark
spins boxes on a grid without contacts, so every body stays active. It reports
means across 200 steps after a 60-step warm-up, at a fixed 64 Hz timestep.

| Active bodies | Backend | Step (ms) | Sync (ms) | Total (ms) |
|---:|:---|---:|---:|---:|
| 10,000 | CPU | 0.831 | 0.489 | 1.320 |
| 10,000 | Standard GPU | 1.012 | 0.484 | 1.497 |
| 10,000 | Direct GPU | 0.815 | 0.708 | 1.523 |
| 30,000 | CPU | 4.904 | 1.950 | 6.854 |
| 30,000 | Standard GPU | 2.364 | 1.863 | 4.227 |
| 30,000 | Direct GPU | 1.403 | 2.334 | 3.736 |
| 100,000 | CPU | 21.334 | 7.670 | 29.003 |
| 100,000 | Standard GPU | 10.220 | 7.971 | 18.191 |
| 100,000 | Direct GPU | 5.022 | 8.491 | 13.513 |

Step includes `simulate` and `fetchResults`. Sync is the difference between
the full schedule and the native step. The Direct GPU gathers and download are
part of sync, along with ECS writeback. In this run Direct GPU reduced the
total time by 26% at 100,000 bodies and took about the same time as standard
GPU at 10,000. Direct GPU disables sleeping, so the results apply to scenes
where all bodies remain awake.

```sh
CUDAARCHS=120 cargo bench -p bevy_physx5 --features gpu --bench sync -- --gpu
```
