[English](architecture.md) · 한국어

# 구조

> **요약**: 노드는 `imu_merge` 하나다. `sensor_msgs/Imu` 토픽 여럿과 고정 TF 를 읽어 `imu/data` 하나를 낸다. 파라미터와 토픽은 [imu_merge](imu_merge_KO.md) 에 있다.

## 부분

```mermaid
flowchart LR
    A["phone/imu"] --> IN
    B["imu"] --> IN
    T["tf_static"] --> IN
    subgraph N["imu_merge"]
        IN["output_frame 으로 돌리고<br/>약 1 초 보관"] --> CHK["입력끼리<br/>견주기"]
        CHK --> AVG["무게 평균"]
    end
    AVG --> OUT["imu/data"]
    N --> D["diagnostics"]
```

| 부분 | 코드 | 하는 일 |
|---|---|---|
| 돌리기 | `on_imu`, `mount` | 샘플마다 고정 TF 로 돌리고, 지난 1 초 + `timeout_sec` 만큼의 샘플을 갖고 있는다 |
| 기준 | `reference` | `input_topics` 에서 살아 있고 자이로가 빠지지 않은 첫 입력. 그 스탬프가 출력의 스탬프다 |
| 확인 | `check` | 입력들을 가운데값과 견주어 틀린 것을 뺀다 |
| 평균 | `read`, `average` | 기준 시각으로 보간하고, 배운 치우침을 빼고, 1/분산으로 무게를 준다 |

## 스레드

이 노드는 스레드를 만들지 않는다. 콜백 (입력들, `tf_static`, 진단 타이머) 은 모두 srf-engine 의 executor 위, 노드의 strand 에서 하나씩 차례로 돈다. 그래서 멤버에 잠금이 필요 없다.

## 흐름

입력이 둘일 때 출력 샘플 하나가 나오기까지:

```mermaid
sequenceDiagram
    participant P as phone/imu (기준)
    participant M as imu_merge
    participant B as imu
    participant E as ekf
    P->>M: t 의 샘플
    Note over M: 기다린다: t 의 각가속도를 구하려면<br/>기준의 다음 샘플이 있어야 한다
    P->>M: t + 20 ms 의 샘플
    Note over M: 기다린다: imu 에 t 뒤의 것이 아직 없다
    B->>M: t 뒤의 샘플
    Note over M: imu 를 t 로 보간, 확인, 평균
    M->>E: t 의 imu/data
    alt imu 가 timeout_sec 동안 조용함
        M->>E: phone/imu 만으로 만든 imu/data
    else phone/imu 가 timeout_sec 동안 조용함
        M->>E: imu 의 스탬프로 나가는 imu/data
    end
```

`input_topics` 에 하나만 있으면 기다리지 않는다. 샘플마다 돌려서 바로 내보낸다.

## 상태

입력마다 이 상태를 둘 갖는다. 하나는 각속도, 하나는 선가속도의 것이다:

```mermaid
stateDiagram-v2
    state "배우는 중" as Learning
    state "쓰는 중" as Used
    state "의심" as Doubted
    state "빠짐" as LeftOut
    [*] --> Learning: 고정 TF 가 있는 첫 샘플
    Learning --> Used: 합친 값과의 치우침을 알았다
    Used --> Learning: timeout_sec 동안 조용하다 돌아옴
    Used --> Doubted: 허용보다 많이 다르나 다수가 없음
    Doubted --> Used: 움직이며 10 초 동안 맞음
    Used --> LeftOut: 허용보다 많이 다르고, 셋 이상 중 소수
    LeftOut --> Learning: 움직이며 10 초 동안 맞음
```

- **의심 (Doubted)**: 입력이 둘이면 (또는 소수가 뚜렷하지 않으면) 어느 쪽이 틀렸는지 알 수 없다. 모두 평균에 남고 `diagnostics` 가 경고한다 (level 1).
- **빠짐 (LeftOut)**: 평균에 들지 않는다. `diagnostics` 가 무엇이 얼마나 다른지와 함께 오류로 알린다 (level 2).

## 메시지

이 저장소는 메시지를 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 의 `sensor_msgs/Imu`, `tf2_msgs/TFMessage`, `diagnostic_msgs/DiagnosticArray` (`srf_engine/msgs.hpp`) 를 쓰고, 필드는 ROS 2 메시지와 같다.
