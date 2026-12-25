English · [한국어](imu_merge_KO.md)

# imu_merge — several IMUs into one

> **Summary**: At every sample of the reference input, the other inputs are interpolated to that time, turned into `output_frame` and averaged.

## How it works

1. **Frame**: angular velocity, linear acceleration and their covariances are rotated by the static TF; orientation becomes `q · R⁻¹` and keeps its covariance (as `imu_transformer` in `imu_pipeline` does). An input without a **static** TF is not used, and `diagnostics` says so.
2. **Time**: the reference is the first input of `input_topics` that is alive; the output has its stamps and rate. If it stops, the next one takes over. The others are interpolated linearly, so the node waits for their next sample.
3. **Angular velocity**: average weighted by 1/variance. The error linear interpolation makes on a slow input is added to its variance.
4. **Linear acceleration**: the part caused by the mounting position, `α×r + ω×(ω×r)`, is removed first, so the result is that of the `output_frame` origin. Only values with gravity (REP 145): covariance `[0] = -1` means "do not use".
5. **Biases**: the offset of each input from the merged value is learned and removed before averaging, so nothing jumps when an input leaves or returns. The merged bias moves slowly (10 s) to the weighted mean of the inputs present. It is not zero: estimate it downstream as with any IMU.
6. **Disagreement**: with three or more inputs, a minority far from the median is left out until it has agreed for 10 s *while moving* (at rest, a gyro with a wrong unit also reads 0). With two inputs nobody can tell which is wrong: both stay in, and `diagnostics` warns.
7. **Orientation** is never averaged: `orientation_topic`, or none (`orientation_covariance[0] = -1`).

With a single entry in `input_topics` the message is only rotated and passed on at once — no lever arm, so the acceleration is still that of the IMU's own position.

## Topics

| Direction | Topic | Type |
|---|---|---|
| in | `input_topics` | `sensor_msgs/Imu` |
| in | `tf_static` | `tf2_msgs/TFMessage` |
| out | `output_topic` | `sensor_msgs/Imu`. Covariances are 0 (unknown) unless the noise of every input used is known |
| out | `diagnostics` | one status for the output (reference, rate, `latency_ms`, `latency_max_ms`) and one per input |

## Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `input_topics` | (required) | Topics to merge, preferred reference first (read-only) |
| `output_topic` | `imu/data` | (read-only) |
| `output_frame` | `base_link` | (read-only) |
| `orientation_topic` | `""` | The input whose orientation is used (read-only) |
| `timeout_sec` | 0.1 | An input silent for this long is gone. About twice the period of the slowest input |
| `enable_imu` | true | Switch the output off and on |
| `angular_velocity_stddev` | `[]` | rad/s, one per input, **including the bias it may have left**. Empty: the message covariance; if that is 0 too, 0.005 is assumed |
| `linear_acceleration_stddev` | `[]` | m/s², the same; 0.05 assumed |
| `angular_velocity_tolerance` | 0.3 | rad/s; 10 % of the value is added |
| `linear_acceleration_tolerance` | 1.5 | m/s²; 10 % of the value and the lever arm part are added |
| `diagnostics_period` | 1.0 | s |

## Latency

About one period of the slowest input plus its transport delay: see the table below. When an input stops, up to `timeout_sec` more, once.

## Measured

From `srf_imu_tests` on a laptop, 2026-12-23: a known hand-held motion, measured by simulated IMUs (phone 50 Hz with 4 ms delay, board 20 Hz with 15 ms, another phone 100 Hz with 8 ms). Errors are RMS per axis against the truth. **Not measured yet on a robot or with real IMUs**, nor its CPU load.

| Case | Angular velocity (rad/s) | Linear acceleration (m/s²) | Latency (ms) |
|---|---|---|---|
| No noise, two inputs: what interpolation leaves | 0.0002 | 0.0024 | |
| Phone + board, walking (40 runs) | 0.0027, best single 0.0029 | 0.048, best single 0.053 | 40, at most 59 |
| Phone + board, twice the motion (40 runs) | 0.0027, best single 0.0029 | 0.050, best single 0.053 | 40, at most 59 |
| Phone + board, at rest (40 runs) | 0.0025, best single 0.0029 | 0.046, best single 0.053 | 40, at most 59 |
| All three, walking (40 runs) | 0.0021, best single 0.0029 | 0.034, best single 0.053 | 40, at most 59 |
| An input leaves and returns: largest step | 0.0014 | 0.015 | at most 128 |
| One of three has a wrong unit or sign (7 kinds) | at most 0.0023 | at most 0.039 | |
| The board stamps 10 ms late, no noise | **0.0089** | **0.061** | |

The gain over the best single input is small with two inputs (5–13 %), larger with three (27 % and 36 %). A late stamp costs more than the noise: the last row.

## Caveats and limitations

- The average is only as good as the weights. Drivers that send no covariance get equal weights: give `*_stddev` when one IMU is clearly better.
- All inputs must be stamped on one clock (iphone-srf and android-srf convert the phone's time to the PC's).
- Stamps are trusted. A driver that stamps on arrival is late by its transport delay (last row of [Measured](#measured)).
- At start, until a second input has arrived, the first one goes out unchecked.
- With three inputs of which two are wrong in the same way, the good one is left out.

## Related docs

- [Architecture](architecture.md) — parts, flow and the states of an input

## Source locations

- [`include/srf_imu/nodes/imu_merge_node.hpp`](../include/srf_imu/nodes/imu_merge_node.hpp)
- [`src/nodes/imu_merge_node.cpp`](../src/nodes/imu_merge_node.cpp)
