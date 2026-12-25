English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: One node, `imu_merge`. It reads several `sensor_msgs/Imu` topics and the static TF, and publishes one `imu/data`. Parameters and topics are in [imu_merge](imu_merge.md).

## Parts

```mermaid
flowchart LR
    A["phone/imu"] --> IN
    B["imu"] --> IN
    T["tf_static"] --> IN
    subgraph N["imu_merge"]
        IN["turn into output_frame<br/>keep about 1 s"] --> CHK["check the inputs<br/>against each other"]
        CHK --> AVG["weighted average"]
    end
    AVG --> OUT["imu/data"]
    N --> D["diagnostics"]
```

| Part | Code | What it does |
|---|---|---|
| turn | `on_imu`, `mount` | Rotates each sample by the static TF and keeps the samples of the last 1 s + `timeout_sec` |
| reference | `reference` | The first input of `input_topics` that is alive and whose gyro is not left out: its stamps are the output stamps |
| check | `check` | Compares the inputs with their median, leaves a wrong one out |
| average | `read`, `average` | Interpolates to the reference time, removes the learned offset, weights by 1/variance |

## Threads

The node starts no thread. All its callbacks (the inputs, `tf_static`, the diagnostics timer) run one after another on the node's strand, on the executor of srf-engine, so its members need no lock.

## Flow

One output sample, with two inputs:

```mermaid
sequenceDiagram
    participant P as phone/imu (reference)
    participant M as imu_merge
    participant B as imu
    participant E as ekf
    P->>M: sample at t
    Note over M: waits: the angular acceleration at t<br/>needs the next reference sample
    P->>M: sample at t + 20 ms
    Note over M: waits: imu has nothing after t yet
    B->>M: sample after t
    Note over M: interpolate imu to t, check, average
    M->>E: imu/data at t
    alt imu is silent for timeout_sec
        M->>E: imu/data from phone/imu alone
    else phone/imu is silent for timeout_sec
        M->>E: imu/data with the stamps of imu
    end
```

With one entry in `input_topics` there is no waiting: each sample is rotated and goes out at once.

## States

Each input has this state twice, once for angular velocity and once for linear acceleration:

```mermaid
stateDiagram-v2
    [*] --> Learning: first sample with a static TF
    Learning --> Used: offset from the merged value is known
    Used --> Learning: silent for timeout_sec, then back
    Used --> Doubted: off by more than the tolerance, no majority
    Doubted --> Used: agreed for 10 s while moving
    Used --> LeftOut: off by more than the tolerance, a minority of three or more
    LeftOut --> Learning: agreed for 10 s while moving
```

- **Doubted**: with two inputs (or no clear minority) nobody can tell which is wrong. All stay in the average and `diagnostics` warns (level 1).
- **LeftOut**: not in the average, `diagnostics` reports an error (level 2) with what is off and by how much.

## Messages

This repository defines no message. It uses `sensor_msgs/Imu`, `tf2_msgs/TFMessage` and `diagnostic_msgs/DiagnosticArray` of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf_engine/msgs.hpp`), which have the fields of the ROS 2 messages.
