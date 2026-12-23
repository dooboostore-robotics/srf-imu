// ImuMergeNode (imu_merge): 알려진 움직임 (손에 든 몸) 을 자리 · 각도 · 빈도 · 잡음 · bias · 늦음이 다른 IMU 여럿이 잰 것으로 만들어 넣고, 나온 것을 참값과 견준다
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/time/time.hpp"
#include "srf_imu/nodes/imu_merge_node.hpp"
#include "srf_tf/tf_topics.hpp"
#include "test_framework.hpp"

namespace {
using namespace srf_engine;
using msgs::Vector3;
using Params = std::map<std::string, ParamValue>;
constexpr double kG = 9.80665;

Vector3 minus(const Vector3& a, const Vector3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
double norm(const Vector3& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

msgs::Transform mount(double x, double y, double z, double roll, double pitch, double yaw) { return {{x, y, z}, math::from_rpy(roll, pitch, yaw)}; }

// 몸의 움직임 (world ← base_link). size 1 = 손에 들고 걷기 (1–2 rad/s · 몇 m/s²), 0 = 가만히
msgs::Transform body(double t, double size) {
  const auto s = [t, size](double a, double hz, double p) { return size * a * std::sin(2.0 * math::kPi * hz * t + p); };
  return {{s(0.8, 0.2, 0.0) + s(0.02, 1.8, 1.0), s(0.5, 0.3, 0.5), 1.2 + s(0.03, 1.9, 0.2)}, math::from_rpy(s(0.15, 0.9, 0.3), s(0.12, 1.3, 1.1), s(1.2, 0.15, 0.0) + s(0.1, 1.1, 0.4))};
}
struct Truth {
  Vector3 gyro, accel;  // 그 자리의 IMU 가 읽어야 하는 값 (중력 포함)
  msgs::Quaternion orientation;
};
Truth truth(double t, double size, const msgs::Transform& at = {}) {
  constexpr double h = 1e-3;
  const auto pose = [&](double when) { return math::compose(body(when, size), at); };
  const auto a = pose(t - h), b = pose(t), c = pose(t + h);
  auto q = math::multiply(math::conjugate(a.rotation), c.rotation);
  if (q.w < 0.0) q = {-q.x, -q.y, -q.z, -q.w};
  const double k = 2.0 / (2.0 * h);
  const Vector3 acceleration{(c.translation.x - 2 * b.translation.x + a.translation.x) / (h * h), (c.translation.y - 2 * b.translation.y + a.translation.y) / (h * h),
                             (c.translation.z - 2 * b.translation.z + a.translation.z) / (h * h) + kG};
  return {{k * q.x, k * q.y, k * q.z}, math::rotate(math::conjugate(b.rotation), acceleration), b.rotation};
}

struct Sensor {
  std::string name;  // 토픽 <이름>/imu, 프레임 <이름>_link
  msgs::Transform at;
  double rate = 50.0, delay = 0.003;
  double gyro_noise = 0.0, accel_noise = 0.0;
  Vector3 gyro_bias{}, accel_bias{};
  double gyro_scale = 1.0, accel_scale = 1.0, motion_scale = 1.0;  // motion: 가속도에서 중력을 뺀 몫만
  double off_from = 1e9, off_until = 1e9;  // 이 사이에는 안 온다
  double stamp_error = 0.0;  // 시각을 이만큼 늦게 적는다 (받은 때를 적는 드라이버)
  double gyro_variance = 0.0, accel_variance = 0.0;  // 메시지의 공분산 (0 = 모름)
};
struct Output {
  double at;  // 온 때
  msgs::Imu imu;
};

struct Rig {
  std::shared_ptr<SimulatedTimeSource> clock = std::make_shared<SimulatedTimeSource>(10.0);
  Context context{[this] {
    Context::Options o;
    o.time_source = clock;
    return o;
  }()};
  Node io{context, "io"};
  srf_tf::StaticTransformBroadcaster statics{io};
  std::mt19937 random{7};
  std::vector<Output> out;
  std::map<std::string, msgs::DiagnosticStatus> status, worst;  // worst: 지금까지 가장 나빴던 것
  Subscription<msgs::Imu> sub = io.subscribe<msgs::Imu>("imu/data", [this](const msgs::Imu& m) { out.push_back({clock->now(), m}); });
  Subscription<msgs::DiagnosticArray> diagnostics = io.subscribe<msgs::DiagnosticArray>("diagnostics", [this](const msgs::DiagnosticArray& m) {
    for (const auto& s : m.status) {
      status[s.name] = s;
      if (!worst.contains(s.name) || worst[s.name].level < s.level) worst[s.name] = s;
    }
  });

  void place(const Sensor& s) {
    msgs::TransformStamped tf;
    tf.header.frame_id = "base_link", tf.child_frame_id = s.name + "_link", tf.transform = s.at;
    statics.send_transform(tf);
  }
  msgs::Imu measure(const Sensor& s, double t, double size) {
    std::normal_distribution<double> normal;
    auto real = truth(t, size, s.at);
    const auto gravity = math::rotate(math::conjugate(real.orientation), {0, 0, kG});
    const auto motion = minus(real.accel, gravity);
    real.accel = {gravity.x + s.motion_scale * motion.x, gravity.y + s.motion_scale * motion.y, gravity.z + s.motion_scale * motion.z};
    const auto noisy = [&](const Vector3& v, const Vector3& bias, double sigma, double scale) {
      return Vector3{scale * v.x + bias.x + sigma * normal(random), scale * v.y + bias.y + sigma * normal(random), scale * v.z + bias.z + sigma * normal(random)};
    };
    msgs::Imu imu;
    imu.header = {t + s.stamp_error, s.name + "_link"};
    imu.angular_velocity = noisy(real.gyro, s.gyro_bias, s.gyro_noise, s.gyro_scale);
    imu.linear_acceleration = noisy(real.accel, s.accel_bias, s.accel_noise, s.accel_scale);
    imu.orientation = real.orientation;
    for (std::size_t k : {0, 4, 8}) imu.angular_velocity_covariance[k] = s.gyro_variance, imu.linear_acceleration_covariance[k] = s.accel_variance;
    return imu;
  }
  // from – until 초 동안 센서들이 잰 것을 닿는 차례로 보낸다
  void run(const std::vector<Sensor>& sensors, double from, double until, double size = 1.0) {
    struct Sent {
      double arrival;
      std::string topic;
      msgs::Imu imu;
    };
    std::vector<Sent> all;
    for (const auto& s : sensors)
      for (double t = from + 0.0037 * static_cast<double>(&s - sensors.data() + 1); t < until; t += 1.0 / s.rate)
        if (t < s.off_from || t >= s.off_until) all.push_back({t + s.delay, s.name + "/imu", measure(s, t, size)});
    std::stable_sort(all.begin(), all.end(), [](const Sent& a, const Sent& b) { return a.arrival < b.arrival; });
    for (const auto& one : all) {
      clock->set(std::max(clock->now(), one.arrival));
      io.publish(one.topic, one.imu);
    }
  }
};

struct Error {
  double gyro = 0.0, accel = 0.0;  // 축 하나의 RMS
  std::size_t count = 0;
};
Error error(const std::vector<Output>& out, double from, double until, double size = 1.0) {
  Error e;
  for (const auto& o : out) {
    if (o.imu.header.stamp < from || o.imu.header.stamp >= until) continue;
    const auto real = truth(o.imu.header.stamp, size);
    e.gyro += std::pow(norm(minus(o.imu.angular_velocity, real.gyro)), 2) / 3.0;
    e.accel += std::pow(norm(minus(o.imu.linear_acceleration, real.accel)), 2) / 3.0;
    ++e.count;
  }
  if (e.count > 0) e.gyro = std::sqrt(e.gyro / static_cast<double>(e.count)), e.accel = std::sqrt(e.accel / static_cast<double>(e.count));
  return e;
}
// 이어진 두 출력 사이에서 (출력 - 참값) 이 가장 크게 바뀐 것
Error worst_step(const std::vector<Output>& out, double from, double until, double size = 1.0) {
  Error e;
  for (std::size_t i = 1; i < out.size(); ++i) {
    if (out[i].imu.header.stamp < from || out[i].imu.header.stamp >= until) continue;
    const auto real = truth(out[i].imu.header.stamp, size), before = truth(out[i - 1].imu.header.stamp, size);
    e.gyro = std::max(e.gyro, norm(minus(minus(out[i].imu.angular_velocity, real.gyro), minus(out[i - 1].imu.angular_velocity, before.gyro))));
    e.accel = std::max(e.accel, norm(minus(minus(out[i].imu.linear_acceleration, real.accel), minus(out[i - 1].imu.linear_acceleration, before.accel))));
    ++e.count;
  }
  return e;
}

// 폰 50 Hz (로봇 앞 위), 로봇의 보드 20 Hz (가운데 아래), 다른 폰 100 Hz (뒤)
Sensor phone() { return {.name = "phone", .at = mount(0.25, 0.05, 0.10, 1.2, -0.3, 0.7), .rate = 50.0, .delay = 0.004}; }
Sensor board() { return {.name = "board", .at = mount(-0.03, 0.0, -0.08, 0.0, 0.0, 1.5708), .rate = 20.0, .delay = 0.015}; }
Sensor other() { return {.name = "other", .at = mount(-0.20, -0.10, 0.15, -0.5, 0.4, -2.0), .rate = 100.0, .delay = 0.008}; }
Params topics(const std::vector<std::string>& names) {
  std::vector<std::string> all;
  for (const auto& n : names) all.push_back(n + "/imu");
  return {{"input_topics", all}};
}
bool says(const msgs::DiagnosticStatus& s, const std::string& text) { return s.message.find(text) != std::string::npos; }
}  // namespace

SRF_TEST(imu_merge_turns_a_single_input_into_the_output_frame_at_once) {
  Rig rig;
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone"}));
  msgs::TransformStamped tf;
  tf.header.frame_id = "base_link", tf.child_frame_id = "phone_link", tf.transform = mount(0.3, 0, 0, 0, 0, math::kPi / 2);  // 폰의 x = 몸의 y
  rig.statics.send_transform(tf);
  msgs::Imu imu;
  imu.header = {9.99, "phone_link"};
  imu.angular_velocity = {1, 2, 3}, imu.linear_acceleration = {4, 5, 6};
  imu.angular_velocity_covariance = {1, 0.5, 0, 0.5, 2, 0, 0, 0, 3};
  imu.linear_acceleration_covariance[0] = -1.0;  // 모른다는 표시는 그대로 간다
  imu.orientation = math::from_yaw(math::kPi / 2);  // 폰이 세계에서 90° → 몸은 0°
  rig.io.publish("phone/imu", imu);
  CHECK_EQ(1u, rig.out.size());  // 기다리지 않는다
  if (rig.out.empty()) return;
  const auto& got = rig.out[0].imu;
  CHECK_EQ(std::string("base_link"), got.header.frame_id);
  CHECK_NEAR(9.99, got.header.stamp, 1e-12);
  CHECK(norm(minus(got.angular_velocity, {-2, 1, 3})) < 1e-9);
  CHECK(norm(minus(got.linear_acceleration, {-5, 4, 6})) < 1e-9);
  const std::array<double, 9> turned{2, -0.5, 0, -0.5, 1, 0, 0, 0, 3};
  for (std::size_t k = 0; k < 9; ++k) CHECK_NEAR(turned[k], got.angular_velocity_covariance[k], 1e-9);
  CHECK_EQ(-1.0, got.linear_acceleration_covariance[0]);
  CHECK_NEAR(0.0, math::yaw_of(got.orientation), 1e-9);
}

SRF_TEST(imu_merge_removes_the_mount_position_and_angle) {
  Rig rig;
  auto params = topics({"phone", "other"});
  params["orientation_topic"] = std::string("other/imu");
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", params);
  const std::vector<Sensor> sensors{phone(), other()};  // 잡음 · bias 없음: 남는 것은 보간 · 미분의 오차
  for (const auto& s : sensors) rig.place(s);
  rig.run(sensors, 10.0, 20.0);
  const auto e = error(rig.out, 10.5, 20.0);
  std::printf("    자리 · 각도 (잡음 없음): 각속도 %.4f rad/s · 가속도 %.4f m/s² (%zu 개)\n", e.gyro, e.accel, e.count);
  CHECK(e.count > 460);
  CHECK(e.gyro < 0.003);
  CHECK(e.accel < 0.02);
  double worst = 0.0;
  for (const auto& o : rig.out) {
    if (o.imu.orientation_covariance[0] < 0.0) continue;
    const auto q = math::multiply(math::conjugate(truth(o.imu.header.stamp, 1.0).orientation), o.imu.orientation);
    worst = std::max(worst, 2.0 * std::hypot(q.x, q.y, q.z));
  }
  CHECK(rig.out.back().imu.orientation_covariance[0] >= 0.0);
  CHECK(worst < 0.002);  // rad
}

// 여러 번 (bias 를 새로 뽑아) 돌려: 합친 것 ≤ 가장 좋은 하나. 하나의 오차 = 그 IMU 의 잡음 + bias (자리 · 각도는 완벽히 안다고 친다)
SRF_TEST(imu_merge_is_no_worse_than_the_best_input) {
  struct Case {
    const char* name;
    std::vector<Sensor> sensors;
    double size;
  };
  auto p = phone(), b = board(), o = other();
  p.gyro_noise = 0.002, p.accel_noise = 0.02;  // 폰
  b.gyro_noise = 0.004, b.accel_noise = 0.05;  // MPU-9250 급
  o.gyro_noise = 0.003, o.accel_noise = 0.03;
  const std::map<std::string, std::pair<double, double>> bias{{"phone", {0.002, 0.05}}, {"board", {0.004, 0.08}}, {"other", {0.002, 0.05}}};
  for (Sensor* s : {&p, &b, &o}) {
    s->gyro_variance = std::pow(s->gyro_noise, 2) + std::pow(bias.at(s->name).first, 2);
    s->accel_variance = std::pow(s->accel_noise, 2) + std::pow(bias.at(s->name).second, 2);
  }
  const std::vector<Case> cases{{"폰 + 보드, 걷기", {p, b}, 1.0}, {"폰 + 보드, 세게", {p, b}, 2.0}, {"셋, 걷기", {p, b, o}, 1.0}, {"폰 + 보드, 가만히", {p, b}, 0.0}};
  for (const auto& c : cases) {
    std::vector<std::string> names;
    for (const auto& s : c.sensors) names.push_back(s.name);
    constexpr int kRuns = 40;
    Error merged;
    std::map<std::string, Error> alone;
    double latency = 0.0, latency_max = 0.0;
    std::size_t outputs = 0;
    for (int run = 0; run < kRuns; ++run) {
      Rig rig;
      rig.random.seed(static_cast<unsigned>(100 + run));
      std::normal_distribution<double> normal;
      auto sensors = c.sensors;
      for (auto& s : sensors) {
        const auto [g, a] = bias.at(s.name);
        s.gyro_bias = {g * normal(rig.random), g * normal(rig.random), g * normal(rig.random)};
        s.accel_bias = {a * normal(rig.random), a * normal(rig.random), a * normal(rig.random)};
        alone[s.name].gyro += (std::pow(norm(s.gyro_bias), 2) / 3.0 + std::pow(s.gyro_noise, 2)) / kRuns;
        alone[s.name].accel += (std::pow(norm(s.accel_bias), 2) / 3.0 + std::pow(s.accel_noise, 2)) / kRuns;
        rig.place(s);
      }
      srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics(names));
      rig.run(sensors, 10.0, 50.0, c.size);
      const auto e = error(rig.out, 35.0, 49.8, c.size);  // 차이를 다 배운 뒤
      merged.gyro += e.gyro * e.gyro / kRuns, merged.accel += e.accel * e.accel / kRuns, merged.count += e.count;
      for (const auto& one : rig.out) latency += one.at - one.imu.header.stamp, latency_max = std::max(latency_max, one.at - one.imu.header.stamp), ++outputs;
    }
    double best_gyro = 1e9, best_accel = 1e9;
    for (const auto& [name, e] : alone) best_gyro = std::min(best_gyro, std::sqrt(e.gyro)), best_accel = std::min(best_accel, std::sqrt(e.accel));
    std::printf("    %s: 각속도 %.5f (가장 좋은 하나 %.5f) rad/s · 가속도 %.4f (%.4f) m/s² · 늦음 평균 %.0f 최대 %.0f ms\n", c.name, std::sqrt(merged.gyro), best_gyro,
                std::sqrt(merged.accel), best_accel, 1e3 * latency / static_cast<double>(outputs), 1e3 * latency_max);
    CHECK(merged.count > 40 * 14 * 48);
    CHECK(std::sqrt(merged.gyro) <= best_gyro);
    CHECK(std::sqrt(merged.accel) <= best_accel);
    CHECK(latency_max < 0.09);
  }
}

// 남은 bias 가 크게 다른 입력이 끊기고 돌아와도 값이 튀지 않는다. 기준 입력이 끊겨도 이어 낸다
SRF_TEST(imu_merge_does_not_jump_when_an_input_leaves_and_returns) {
  for (const bool main_leaves : {false, true}) {
    Rig rig;
    auto p = phone(), o = other();
    p.gyro_bias = {0.05, 0.0, -0.04}, p.accel_bias = {0.0, 0.3, 0.0};
    o.gyro_bias = {-0.05, 0.03, 0.0}, o.accel_bias = {0.2, -0.3, 0.1};
    auto& gone = main_leaves ? p : o;
    gone.off_from = 25.0, gone.off_until = 40.0;
    const std::vector<Sensor> sensors{p, o};
    for (const auto& s : sensors) rig.place(s);
    srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "other"}));
    rig.run(sensors, 10.0, 55.0);
    const auto step = worst_step(rig.out, 10.5, 54.0);
    double gap = 0.0, wait = 0.0;
    for (std::size_t i = 1; i < rig.out.size(); ++i) {
      CHECK(rig.out[i].imu.header.stamp > rig.out[i - 1].imu.header.stamp);
      gap = std::max(gap, rig.out[i].imu.header.stamp - rig.out[i - 1].imu.header.stamp);
      wait = std::max(wait, rig.out[i].at - rig.out[i].imu.header.stamp);
    }
    std::printf("    %s 입력이 끊김 · 돌아옴: 한 번에 튄 것 최대 각속도 %.4f rad/s (bias 차이 0.11) · 가속도 %.4f m/s² (0.64), 시각의 빈틈 최대 %.0f ms, 늦음 최대 %.0f ms\n",
                main_leaves ? "기준" : "다른", step.gyro, step.accel, 1e3 * gap, 1e3 * wait);
    CHECK(step.gyro < 0.01);
    CHECK(step.accel < 0.06);
    CHECK(gap < 0.03);
    CHECK(wait < 0.16);  // 끊긴 순간 timeout_sec 만큼
    CHECK_EQ(1, static_cast<int>(rig.worst["imu_merge: " + gone.name + "/imu"].level));  // 끊겼다고 알린다
    // 혼자 남은 15 초 뒤에는 남은 것의 bias 로 옮겨 갔다
    const auto alone = error(rig.out, 38.0, 40.0);
    CHECK(alone.gyro > 0.02);
  }
}

SRF_TEST(imu_merge_leaves_out_a_wrong_unit_or_sign_and_says_so) {
  struct Case {
    const char* name;
    double gyro_scale, accel_scale, motion_scale;
    const char* what;
  };
  for (const auto& c : {Case{"각속도 9.8 배", 9.80665, 1.0, 1.0, "angular_velocity"}, Case{"가속도 1/9.8 (g)", 1.0, 1.0 / 9.80665, 1.0, "0.10x of the others"},
                        Case{"가속도 9.8 배", 1.0, 9.80665, 1.0, "9.81x of the others"}, Case{"가속도 부호 반대", 1.0, -1.0, 1.0, "-1.00x of the others"},
                        Case{"각속도 부호 반대", -1.0, 1.0, 1.0, "angular_velocity"}, Case{"가속도의 움직임 몫만 9.8 배", 1.0, 1.0, 9.80665, "linear_acceleration"},
                        Case{"가속도의 움직임 몫만 부호 반대", 1.0, 1.0, -1.0, "linear_acceleration"}})
    for (const bool first : {false, true}) {  // 틀린 것이 기준 입력일 때도
      Rig rig;
      auto wrong = phone(), b = board(), o = other();
      wrong.gyro_scale = c.gyro_scale, wrong.accel_scale = c.accel_scale, wrong.motion_scale = c.motion_scale;
      const std::vector<Sensor> sensors{wrong, b, o};
      for (const auto& s : sensors) rig.place(s);
      srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics(first ? std::vector<std::string>{"phone", "board", "other"} : std::vector<std::string>{"other", "board", "phone"}));
      rig.run(sensors, 10.0, 12.0, 0.0);  // 가만히 있다가 움직인다 (가만히 있으면 각속도의 단위는 알 수 없다)
      rig.run(sensors, 12.0, 30.0);
      const auto e = error(rig.out, 13.0, 29.0);
      const auto& status = rig.status["imu_merge: phone/imu"];
      std::printf("    %s%s: 각속도 %.4f · 가속도 %.4f — [%d] %s\n", c.name, first ? " (기준)" : "", e.gyro, e.accel, static_cast<int>(status.level), status.message.c_str());
      CHECK(e.count > 300);  // 기준이 빠지면 다음 것 (보드, 20 Hz) 의 빈도로
      CHECK(e.gyro < 0.02);
      CHECK(e.accel < 0.1);
      CHECK_EQ(2, static_cast<int>(status.level));
      CHECK(says(status, c.what) && says(status, "left out"));
      CHECK_EQ(0, static_cast<int>(rig.worst["imu_merge: other/imu"].level));  // 멀쩡한 것은 의심하지 않는다
      CHECK_EQ(0, static_cast<int>(rig.worst["imu_merge: board/imu"].level));
    }
}

// 가만히 있을 때 맞는 것은 증거가 아니다: 단위가 틀린 자이로를 다시 믿지 않는다. 처음부터 움직이고 있어도 틀린 기준의 각가속도가 섞이지 않는다
SRF_TEST(imu_merge_does_not_trust_a_wrong_gyro_again_at_rest) {
  Rig rig;
  auto wrong = phone(), b = board(), o = other();
  wrong.gyro_scale = 9.80665;
  const std::vector<Sensor> sensors{wrong, b, o};
  for (const auto& s : sensors) rig.place(s);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "other", "board"}));
  rig.run(sensors, 10.0, 15.0);
  double worst = 0.0;
  for (const auto& one : rig.out)
    if (one.imu.header.stamp > 10.02) worst = std::max(worst, norm(minus(one.imu.linear_acceleration, truth(one.imu.header.stamp, 1.0).accel)));  // 그 앞은 아직 틀린 것 하나만 왔다
  CHECK(worst < 0.3);
  rig.run(sensors, 15.0, 35.0, 0.0);
  CHECK_EQ(2, static_cast<int>(rig.status["imu_merge: phone/imu"].level));
}

SRF_TEST(imu_merge_with_two_inputs_only_reports_the_disagreement) {
  Rig rig;
  auto wrong = phone(), o = other();
  wrong.accel_scale = -1.0;
  const std::vector<Sensor> sensors{wrong, o};
  for (const auto& s : sensors) rig.place(s);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"other", "phone"}));
  rig.run(sensors, 10.0, 15.0);
  CHECK(rig.out.size() > 400);
  for (const char* name : {"imu_merge: phone/imu", "imu_merge: other/imu"}) {
    CHECK_EQ(1, static_cast<int>(rig.status[name].level));
    CHECK(says(rig.status[name], "linear_acceleration") && says(rig.status[name], "cannot tell which one is wrong"));
  }
}

SRF_TEST(imu_merge_skips_acceleration_without_gravity_and_inputs_without_static_tf) {
  Rig rig;
  auto p = phone(), o = other(), loose = board();
  p.accel_variance = -1.0, p.accel_scale = 0.0;  // 중력 없음 (모름) 표시
  loose.gyro_bias = {5, 5, 5};                   // 쓰면 바로 드러난다
  const std::vector<Sensor> sensors{p, o, loose};
  rig.place(p), rig.place(o);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "other", "board"}));
  srf_tf::TransformBroadcaster moving{rig.io};  // 움직이는 TF 로만 이어져 있다
  msgs::TransformStamped tf;
  tf.header = {10.0, "base_link"}, tf.child_frame_id = "board_link", tf.transform = loose.at;
  moving.send_transform(tf);
  rig.run(sensors, 10.0, 14.0);
  const auto e = error(rig.out, 10.5, 14.0);
  CHECK(e.count > 150 && e.gyro < 0.01 && e.accel < 0.05);
  CHECK(says(rig.status["imu_merge: phone/imu"], "linear_acceleration not used"));
  CHECK_EQ(1, static_cast<int>(rig.status["imu_merge: board/imu"].level));
  CHECK(says(rig.status["imu_merge: board/imu"], "no static TF base_link <- board_link"));
  CHECK_EQ(-1.0, rig.out.back().imu.orientation_covariance[0]);  // orientation_topic 이 없다

  // 가속도를 가진 것이 끊기면: 각속도만, 가속도는 모른다 (-1)
  rig.run({p}, 14.0, 15.0);
  CHECK_NEAR(14.9, rig.out.back().imu.header.stamp, 0.1);
  CHECK_EQ(-1.0, rig.out.back().imu.linear_acceleration_covariance[0]);
}

SRF_TEST(imu_merge_can_be_switched_off_and_on) {
  Rig rig;
  const std::vector<Sensor> sensors{phone(), other()};
  for (const auto& s : sensors) rig.place(s);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "other"}));
  rig.run(sensors, 10.0, 11.0);
  const auto before = rig.out.size();
  CHECK(before > 40);
  node.set_parameter("enable_imu", ParamValue(false));
  rig.run(sensors, 11.0, 13.0);
  CHECK_EQ(before, rig.out.size());
  CHECK(says(rig.status["imu_merge"], "off"));
  node.set_parameter("enable_imu", ParamValue(true));
  rig.run(sensors, 13.0, 14.0);
  CHECK(rig.out.size() > before + 40);
  if (rig.out.size() > before) CHECK(rig.out[before].imu.header.stamp >= 13.0);  // 꺼진 동안의 것을 몰아 내지 않는다
}

// 시뮬레이터를 다시 시작하면 (시각이 뒤로) 처음부터 이어 낸다
SRF_TEST(imu_merge_starts_over_when_the_clock_goes_back) {
  Rig rig;
  const std::vector<Sensor> sensors{phone(), other()};
  for (const auto& s : sensors) rig.place(s);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "other"}));
  rig.run(sensors, 20.0, 22.0);
  const auto before = rig.out.size();
  rig.run(sensors, 10.0, 12.0);
  CHECK(rig.out.size() > before + 80);
  CHECK_NEAR(12.0, rig.out.back().imu.header.stamp, 0.1);
}

// 받은 때를 시각으로 적는 드라이버 (opencr): 그만큼의 오차는 노드가 고치지 못한다 — 틀렸다고 의심하지는 않는다
SRF_TEST(imu_merge_tolerates_a_late_stamp) {
  Rig rig;
  auto b = board();
  b.stamp_error = 0.010;
  const std::vector<Sensor> sensors{phone(), b, other()};
  for (const auto& s : sensors) rig.place(s);
  srf_imu::ImuMergeNode node(rig.context, "imu_merge", topics({"phone", "board", "other"}));
  rig.run(sensors, 10.0, 30.0);
  const auto e = error(rig.out, 11.0, 29.0);
  std::printf("    보드의 시각이 10 ms 늦음 (잡음 · bias 없음): 각속도 %.4f rad/s · 가속도 %.4f m/s²\n", e.gyro, e.accel);
  for (const auto& s : sensors) CHECK_EQ(0, static_cast<int>(rig.worst["imu_merge: " + s.name + "/imu"].level));
}

SRF_TEST(imu_merge_refuses_a_wrong_setup) {
  Rig rig;
  CHECK_THROWS_AS(srf_imu::ImuMergeNode(rig.context, "a"), std::invalid_argument);
  auto params = topics({"phone"});
  params["orientation_topic"] = std::string("else/imu");
  CHECK_THROWS_AS(srf_imu::ImuMergeNode(rig.context, "b", params), std::invalid_argument);
  params = topics({"phone"}), params["output_topic"] = std::string("phone/imu");
  CHECK_THROWS_AS(srf_imu::ImuMergeNode(rig.context, "c", params), std::invalid_argument);
}
