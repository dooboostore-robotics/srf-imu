English · [한국어](README_KO.md)

# srf-imu — one IMU out of several

**One drops out. The motion does not.** It makes one IMU out of several: the board of the robot, a phone, another phone. [See it on the site](https://dooboostore-robotics.github.io/package/srf-imu).

![Turning speed from three sensors and the merged value; one sensor stops and comes back](docs/images/front/hero.gif)

*Cyan: phone. Orange: board. Red-orange: another phone. White: the merged value. The board drops out and comes back. Simulation.*

| One topic to read | Each where it sits | A wrong one is left out |
|---|---|---|
| The EKF and visual odometry read `imu/data` and need not know how many sensors there are. | The sensors may be mounted in different places and directions. TF tells where. | With three or more, a sensor that disagrees with the others is left out, and `diagnostics` names it. |

## Try it: pull a cable

Two sensors send the same turn. After one second the board falls silent, and the merged IMU goes on:

```text
sample 50: turning 0.50 rad/s
sample 100: turning 0.50 rad/s
sample 150: turning 0.50 rad/s
sample 200: turning 0.50 rad/s
```

```cpp
#include <cstdio>
#include <thread>
#include "srf_imu/nodes/imu_merge_node.hpp"

int main() {
  using srf_engine::msgs::Imu;
  srf_engine::Context context;
  srf_imu::ImuMergeNode merge(context, "imu_merge",
      {{"input_topics", std::vector<std::string>{"phone/imu", "board/imu"}}});
  srf_engine::Node node(context, "sensors");
  int count = 0;
  node.subscribe<Imu>("imu/data", [&](const Imu& imu) {
    if (++count % 50 == 0)
      std::printf("sample %d: turning %.2f rad/s\n", count, imu.angular_velocity.z);
  });
  for (int i = 0; i < 220; ++i) {
    Imu imu;
    imu.header = {node.now(), "base_link"};
    imu.angular_velocity.z = 0.5;
    imu.linear_acceleration.z = 9.8;
    node.publish("phone/imu", imu);
    if (i < 100) node.publish("board/imu", imu);  // then its cable comes off
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}
```

The two sensors are made up here. Errors measured with simulated IMUs are in [imu_merge](docs/imu_merge.md#measured); real ones have not been measured yet. Build it as in [Build](#build).

## What is inside

> **Summary**: Takes the IMUs of several sensors and makes one new IMU. **imu_merge** turns them (the robot's board, a phone, …) into one `imu/data` in one frame, so that the EKF and visual odometry read a single topic. It takes a weighted average; [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud) does the same for point clouds, and there the points are collected. It keeps publishing when an input stops, does not jump when it returns, and with three or more inputs leaves out one with a wrong unit or sign.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_imu` (CMake target `srf_imu::srf_imu`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf).

| Header | Contents |
|---|---|
| `srf_imu/nodes/imu_merge_node.hpp` | `ImuMergeNode` — [docs](docs/imu_merge.md) |

## Flow

```mermaid
flowchart LR
    A["phone<br/>phone/imu"] --> M["imu_merge<br/>same frame · same time<br/>weighted average"]
    B["robot board<br/>imu"] --> M
    T["tf_static<br/>where each IMU is mounted"] --> M
    M -->|imu/data| E["ekf"]
    M -->|imu/data| V["visual_odometry"]
    M -->|diagnostics| D["which input is wrong"]
```

Parts, one sample from start to end, and the states of an input: [architecture](docs/architecture.md). Measured errors and latency: [imu_merge](docs/imu_merge.md#measured).

## Build

Put srf-engine and srf-tf next to this repo (or pass `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; without either they are fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-imu.git && cd srf-imu
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_imu_tests
```

In your project, after srf-engine and srf-tf:

```cmake
add_subdirectory(../srf-imu srf_imu)
target_link_libraries(my_robot PRIVATE srf_imu::srf_imu)
```

## Usage

Each IMU needs a static TF from `output_frame` (`base_link`) to its frame.

```cpp
#include "srf_imu/nodes/imu_merge_node.hpp"

nodes.push_back(std::make_unique<srf_imu::ImuMergeNode>(
    context, "imu_merge",
    std::map<std::string, srf_engine::ParamValue>{{"input_topics", std::vector<std::string>{"phone/imu", "imu"}}}));  // → imu/data
```

## License

MIT — see [LICENSE](LICENSE).
