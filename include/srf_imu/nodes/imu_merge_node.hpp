#pragma once

// imu_merge: IMU 여럿 (로봇의 보드 · 폰 …) 을 하나의 imu/data 로 낸다. 받는 쪽 (EKF · visual_odometry) 은 IMU 토픽 하나만 본다.
//   ROS 2 에 같은 일을 하는 표준 패키지는 없다. 좌표를 돌리는 법은 imu_transformer (imu_pipeline) 의 tf2_sensor_msgs 와 같다:
//   각속도 · 가속도와 그 공분산은 R 로 돌리고, 방향은 q · R⁻¹ (세계에서 본 output_frame), 방향의 공분산은 그대로.
//
//   시각: 기준 입력 (input_topics 의 차례로 처음 살아 있는 것) 이 잰 때마다 하나를 낸다. 다른 입력은 그 시각으로 곧게 보간한다 — 뒤 샘플이 올 때까지
//     기다리니 늦음은 대략 "가장 느린 입력의 주기 + 그 지연" 이다 (빠른 것을 앞에 적어도 줄지 않는다: diagnostics 의 latency_ms). 기준이 끊기면 다음 것이 잇는다.
//   각속도: 잡음 (+ 보간이 놓친 굽음) 의 역분산 무게 평균.
//   가속도: 붙은 자리의 몫 (α×r + ω×(ω×r)) 을 빼 output_frame 원점의 것으로 만든 뒤 같은 평균. 중력이 든 값 (REP 145) 만: 공분산 [0] = -1 은 안 쓴다.
//   남은 bias: 입력마다 합친 값과의 차이를 배워 빼고 평균한다 — 한 입력이 빠지거나 돌아와도 값이 튀지 않는다. 합친 값의 bias 는 지금 있는
//     입력들의 무게 평균으로 천천히 (10 s) 옮겨 간다. 새로 온 (돌아온) 입력은 차이를 배우고 나서 든다.
//   어긋남: 입력이 셋 이상이면 가운데 값에서 tolerance 넘게 벗어난 소수를 빼고, 움직임 속에서 10 s 맞아야 다시 쓴다. 둘이면 누가 틀렸는지 모르니 알리기만 한다.
//   방향: 평균하지 않는다. orientation_topic 의 것만.
//   입력을 하나만 적으면 좌표만 돌려 온 대로 바로 낸다 (자리의 몫도 안 뺀다: 가속도는 그 IMU 자리의 것이다).
//
//   받는 것   input_topics 의 Imu · tf_static (output_frame ← 그 IMU 의 frame. 고정 TF 가 없으면 그 입력은 안 쓴다)
//   내는 것   <output_topic> Imu — frame <output_frame>, stamp = 기준 입력의 시각. 공분산은 쓴 입력의 잡음을 모두 알 때만 (모르면 0)
//             diagnostics — 합친 것 하나 (기준 · 빈도 · 늦음) + 입력마다 하나
//
// Parameters (defaults; 토픽 · 프레임은 읽기 전용):
//   input_topics (필수, 문자열 목록), output_topic "imu/data", output_frame "base_link", orientation_topic "" (없음),
//   timeout_sec 0.1 (이만큼 안 오면 없는 것으로 본다: 가장 느린 입력 주기의 두 배쯤), enable_imu true,
//   angular_velocity_stddev [] (rad/s) · linear_acceleration_stddev [] (m/s²): 입력마다의 σ (남은 bias 까지 넣은 믿음). 비면 메시지의 공분산,
//     그것도 0 (모름) 이면 0.005 · 0.05 로 친다,
//   angular_velocity_tolerance 0.3 (rad/s) · linear_acceleration_tolerance 1.5 (m/s²): 여기에 값 크기의 10 % 를 더한 만큼까지는 맞는 것으로 본다,
//   diagnostics_period 1.0 (s)
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"

namespace srf_imu {

class ImuMergeNode final : public srf_engine::Node {
 public:
  explicit ImuMergeNode(srf_engine::Context& context, std::string name = "imu_merge", std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~ImuMergeNode() override;

 private:
  using Vector3 = srf_engine::msgs::Vector3;
  static constexpr double kNever = -std::numeric_limits<double>::infinity();
  static constexpr std::size_t kGyro = 0, kAccel = 1;  // 아래 [2] 의 차례

  struct Sample {  // output_frame 으로 돌린 것 (가속도는 아직 IMU 자리의 것)
    double stamp = 0.0;
    std::array<std::optional<Vector3>, 2> value;
    std::array<double, 2> variance{};  // 축 하나의 분산, 0 = 모름
    std::optional<srf_engine::msgs::Quaternion> orientation;
    std::array<double, 9> orientation_covariance{};
  };
  struct Channel {  // 입력 하나의 각속도 또는 가속도
    double bend = 0.0;       // 이웃 세 샘플의 굽음 |x₊ - 2x + x₋|² 의 평균: 곧은 보간이 놓치는 크기
    double seen = kNever;    // 마지막으로 합칠 때 있었던 시각
    double learned = 0.0;    // 차이를 배운 샘플 수 (0 이면 아직 평균에 안 든다)
    Vector3 offset;          // 합친 값과의 차이 (남은 bias)
    double error = -1.0;     // (어긋남 / 허용)² 의 짧은 평균, 음수 = 아직
    double distrust = 0.0;   // 어긋난 뒤 더 맞아야 하는 시간
    bool excluded = false;   // 틀렸다고 가려서 뺐다 (distrust 가 끝날 때까지)
    std::string complaint;   // 무엇이 얼마나 어긋났나
  };
  struct Input {
    std::string topic;
    std::optional<Vector3> lever;  // output_frame 에서 본 IMU 자리. 없음 = 고정 TF 가 없다
    std::string tf_error;
    std::deque<Sample> samples;
    double arrived = kNever;  // 마지막으로 새 샘플이 온 노드 시각
    std::array<Channel, 2> channels;
    bool no_acceleration = false;
    std::uint64_t received = 0, merged = 0, received_at_report = 0, merged_at_report = 0;
  };
  struct Reading {  // 한 시각의 값
    Input* input;
    Vector3 value;
    double variance, noise;  // 보간 오차까지 · 잡음만
    bool known;              // 잡음을 안다 (아니면 가정한 값)
  };
  struct Merged {
    Vector3 value;
    double variance;  // 0 = 모름
  };

  void on_imu(std::size_t input, const srf_engine::msgs::Imu& imu);
  std::optional<srf_engine::msgs::Transform> mount(Input& input, const std::string& frame);
  void merge_ready();
  Input* reference();
  [[nodiscard]] std::optional<Reading> read(Input& input, std::size_t quantity, double stamp) const;
  void check(const std::vector<Reading>& readings, std::size_t quantity, double dt, double slack);
  std::optional<Merged> average(std::vector<Reading>& readings, std::size_t quantity, double stamp, double dt, double slack = 0.0);
  void publish_diagnostics();

  std::string output_topic_, output_frame_, orientation_topic_;
  srf_engine::Parameter<double> timeout_;
  std::array<srf_engine::Parameter<std::vector<double>>, 2> stddev_;
  std::array<srf_engine::Parameter<double>, 2> tolerance_;
  srf_tf::Buffer static_tf_;  // tf_static 만: 움직이는 TF 로 이어진 IMU 는 자리의 몫을 뺄 수 없다
  std::vector<Input> inputs_;
  double published_stamp_ = kNever;
  std::string reference_topic_;
  std::uint64_t published_ = 0, published_at_report_ = 0;
  double latency_sum_ = 0.0, latency_max_ = 0.0, reported_at_ = -1.0;
  srf_engine::Publisher<srf_engine::msgs::Imu> publisher_;
  srf_engine::Timer diagnostics_timer_;
};

}  // namespace srf_imu
