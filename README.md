English · [한국어](README_KO.md)

# srf-imu — one IMU out of several

> **Summary**: **imu_merge** turns several IMUs (the robot's board, a phone, …) into one `imu/data` in one frame, so that the EKF and visual odometry read a single topic. It keeps publishing when an input stops, does not jump when it returns, and with three or more inputs leaves out one with a wrong unit or sign.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_imu` (CMake target `srf_imu::srf_imu`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine) and [srf-tf](https://github.com/dooboostore-robotics/srf-tf).

| Header | Contents |
|---|---|
| `srf_imu/nodes/imu_merge_node.hpp` | `ImuMergeNode` — [docs](docs/imu_merge.md) |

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
