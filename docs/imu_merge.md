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

About one period of the slowest input plus its transport delay. In the tests (50 Hz with 4 ms delay + 20 Hz with 15 ms): 40 ms on average, 59 ms at most. When an input stops, up to `timeout_sec` more, once.

## Caveats and limitations

- The average is only as good as the weights. Drivers that send no covariance get equal weights: give `*_stddev` when one IMU is clearly better.
- All inputs must be stamped on one clock (iphone-srf and android-srf convert the phone's time to the PC's).
- Stamps are trusted. A driver that stamps on arrival is late by its transport delay; at 10 ms the merged error grew to about 0.009 rad/s and 0.06 m/s² in a hand-held motion without noise.
- At start, until a second input has arrived, the first one goes out unchecked.
- With three inputs of which two are wrong in the same way, the good one is left out.

## Source locations

- [`include/srf_imu/nodes/imu_merge_node.hpp`](../include/srf_imu/nodes/imu_merge_node.hpp)
- [`src/nodes/imu_merge_node.cpp`](../src/nodes/imu_merge_node.cpp)
