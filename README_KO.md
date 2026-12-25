[English](README.md) · 한국어

# srf-imu — IMU 여럿을 하나로

**하나가 끊겨도, 움직임은 이어진다.** 로봇 보드, 폰, 또 다른 폰의 IMU 여럿을 하나로 만든다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-imu).

![센서 셋의 도는 빠르기와 합친 값. 센서 하나가 멈췄다가 돌아온다](docs/images/front/hero.gif)

*청록: 폰. 주황: 보드. 붉은 주황: 다른 폰. 흰색: 합친 값. 보드가 끊겼다가 돌아온다. 시뮬레이션.*

| 읽을 토픽은 하나 | 어디에 달려 있든 | 틀린 것은 뺀다 |
|---|---|---|
| EKF와 visual odometry는 `imu/data`만 읽는다. 센서가 몇 개인지 몰라도 된다. | 센서마다 자리와 방향이 달라도 된다. 어디 있는지는 TF가 알려 준다. | 셋 이상이면 나머지와 어긋나는 센서를 빼고, 어느 것인지 `diagnostics`에 적는다. |

## 해 보기: 케이블을 뽑는다

두 센서가 같은 회전을 보낸다. 1초 뒤 보드가 조용해져도 합친 IMU는 이어진다:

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

여기서는 두 센서를 지어냈다. 시뮬레이션 IMU로 잰 오차는 [imu_merge](docs/imu_merge_KO.md#잰-값)에 있고, 진짜 IMU로는 아직 재지 않았다. [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: 여러 센서의 IMU 를 받아 새 IMU 하나를 만든다. **imu_merge** 가 (로봇의 보드 · 폰 …) 한 프레임의 `imu/data` 하나로 내므로, EKF 와 visual odometry 는 토픽 하나만 본다. 값은 무게 평균을 낸다. 점구름은 [srf-point-cloud](https://github.com/dooboostore-robotics/srf-point-cloud/blob/main/README_KO.md) 가 같은 일을 하고, 거기서는 점을 모은다. 한 입력이 끊겨도 이어 내고, 돌아와도 값이 튀지 않으며, 입력이 셋 이상이면 단위 · 부호가 틀린 것을 뺀다.

[srf 가족](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리) 의 하나: 정적 라이브러리 `srf_imu` (CMake 타깃 `srf_imu::srf_imu`) 하나로, [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 과 [srf-tf](https://github.com/dooboostore-robotics/srf-tf) 위에 선다.

| 헤더 | 내용 |
|---|---|
| `srf_imu/nodes/imu_merge_node.hpp` | `ImuMergeNode` — [문서](docs/imu_merge_KO.md) |

## 흐름

```mermaid
flowchart LR
    A["폰<br/>phone/imu"] --> M["imu_merge<br/>같은 프레임<br/>같은 시각<br/>무게 평균"]
    B["로봇의 보드<br/>imu"] --> M
    T["tf_static<br/>IMU 마다<br/>붙은 자리"] --> M
    M -->|imu/data| E["ekf"]
    M -->|imu/data| V["visual_odometry"]
    M -->|diagnostics| D["틀린 입력<br/>알림"]
```

짜임 · 샘플 하나가 가는 차례 · 입력의 상태: [architecture](docs/architecture_KO.md). 잰 오차와 늦음: [imu_merge](docs/imu_merge_KO.md#잰-값).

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
