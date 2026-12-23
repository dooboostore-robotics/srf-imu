[English](README.md) · 한국어

# srf-imu — IMU 여럿을 하나로

> **요약**: **imu_merge** 는 IMU 여럿 (로봇의 보드 · 폰 …) 을 한 프레임의 `imu/data` 하나로 낸다. EKF 와 visual odometry 는 토픽 하나만 본다. 한 입력이 끊겨도 이어 내고, 돌아와도 값이 튀지 않으며, 입력이 셋 이상이면 단위 · 부호가 틀린 것을 뺀다.

[srf 가족](https://github.com/dooboostore-robotics/srf#the-srf-family) 의 하나: 정적 라이브러리 `srf_imu` (CMake 타깃 `srf_imu::srf_imu`) 하나로, [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 선다.

| 헤더 | 내용 |
|---|---|
| `srf_imu/nodes/imu_merge_node.hpp` | `ImuMergeNode` — [문서](docs/imu_merge.md) |

## 빌드

srf-engine 과 srf-tf 를 이 저장소 옆에 둔다 (또는 `-DSRF_ENGINE_DIR=` / `-DSRF_TF_DIR=`; 둘 다 없으면 GitHub 에서 한 번 받는다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-tf.git
git clone https://github.com/dooboostore-robotics/srf-imu.git && cd srf-imu
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_imu_tests
```

쓰는 프로젝트에서는 srf-engine · srf-tf 뒤에:

```cmake
add_subdirectory(../srf-imu srf_imu)
target_link_libraries(my_robot PRIVATE srf_imu::srf_imu)
```

## 쓰기

IMU 마다 `output_frame` (`base_link`) 에서 그 프레임까지 고정 TF 가 있어야 한다.

```cpp
#include "srf_imu/nodes/imu_merge_node.hpp"

nodes.push_back(std::make_unique<srf_imu::ImuMergeNode>(
    context, "imu_merge",
    std::map<std::string, srf_engine::ParamValue>{{"input_topics", std::vector<std::string>{"phone/imu", "imu"}}}));  // → imu/data
```

## 라이선스

MIT — [LICENSE](LICENSE).
