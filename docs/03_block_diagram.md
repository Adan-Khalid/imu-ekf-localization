# 3. Block diagram

```mermaid
flowchart LR
    subgraph IN[Sensors]
        G[Gyro]
        A[Accelerometer]
        M[Magnetometer]
        W[Wheel odometry]
        L[Landmark range and bearing]
    end
    subgraph NOISE[Noise model]
        AV[Allan deviation<br/>fuse.allan]
        DC[Design calculations<br/>design/]
    end
    subgraph ATT[Attitude]
        GO[Gyro only<br/>baseline]
        CF[Complementary]
        MW[Madgwick]
        EK[Attitude EKF<br/>quaternion error state]
    end
    subgraph ROB[Robot localization]
        DR[Odometry only<br/>baseline]
        RE[Robot EKF<br/>x, y, heading, gyro bias]
    end
    subgraph EV[Evaluation]
        ER[Orientation and position error]
        NE[NEES and NIS<br/>chi-square bands]
    end
    G --> AV
    A --> AV
    AV --> DC
    DC --> CF & MW & EK & RE
    G --> GO & CF & MW & EK
    A --> CF & MW & EK
    M --> CF & MW & EK
    W --> DR & RE
    G --> RE
    L --> RE
    GO & CF & MW & EK --> ER
    DR & RE --> ER
    EK & RE --> NE
```

| Block | Package or file | Input | Output |
|---|---|---|---|
| Quaternion algebra | `src/+fuse/+quat/` | quaternions, rotation vectors | products, rotations, conversions |
| Allan deviation | `src/+fuse/+allan/` | static rate samples | `σ(τ)`, noise terms N, B, K |
| Design calculations | `design/design_calculations.m` | `design/problem_statement.json`, measured noise | design table |
| Attitude filters | `src/+fuse/+att/` | gyro, accelerometer, magnetometer | orientation (and covariance for the EKF) |
| Robot filters | `src/+fuse/+robot/` | wheel speed, gyro, landmark measurements | pose (and covariance for the EKF) |
| Simulation | `src/+fuse/+sim/` | config files, seed | sensor data with exact truth |
| Data readers | `src/+fuse/+data/` | BROAD `.mat`, TUM VI `.npy` and tar files (byte ranges), UTIAS text files | the same structures the filters take |
| Evaluation | `src/+fuse/+eval/` | estimates, covariances, truth | errors, NEES, chi-square bands |
| Figures | `src/+fuse/+report/` | tables | 150 dpi PNGs in one style |

The studies in `experiments/` connect these blocks; `run_all.m` runs them in order and can resume after a stop.
