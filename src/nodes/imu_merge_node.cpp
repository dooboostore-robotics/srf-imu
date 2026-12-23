#include "srf_imu/nodes/imu_merge_node.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_engine/util/strings.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_imu {

using namespace srf_engine;
using msgs::Vector3;

namespace {
constexpr std::array<const char*, 2> kNames{"angular_velocity", "linear_acceleration"};
constexpr std::array<const char*, 2> kUnits{"rad/s", "m/s²"};
constexpr std::array<double, 2> kAssumedStddev{0.005, 0.05};  // 잡음을 모르는 입력 (남은 bias 까지 친 값)
constexpr double kKeep = 1.0;          // s: 입력마다 들고 있는 샘플 (timeout_sec 에 더한다). 시각이 이만큼 뒤로 가면 처음부터 (시뮬레이터 리셋 · bag 되감기)
constexpr double kBendTime = 0.5;      // s
constexpr double kCheckTime = 0.2;     // s: 어긋남을 재는 폭
constexpr double kRelative = 0.1;      // 값 크기에 따라 더 봐주는 몫 (붙인 각도 · 눈금의 오차)
constexpr double kOffsetTime = 10.0;   // s: 차이가 변하는 것을 따라가는 시간
constexpr double kDistrustTime = 10.0; // s

Vector3 add(const Vector3& a, const Vector3& b, double scale = 1.0) { return {a.x + scale * b.x, a.y + scale * b.y, a.z + scale * b.z}; }
double dot(const Vector3& a, const Vector3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double norm(const Vector3& a) { return std::sqrt(dot(a, a)); }
Vector3 cross(const Vector3& a, const Vector3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
bool finite(const Vector3& a) { return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z); }

Vector3 median(const std::vector<Vector3>& all) {
  const auto middle = [&all](double Vector3::*axis) {
    std::vector<double> v;
    for (const auto& one : all) v.push_back(one.*axis);
    std::sort(v.begin(), v.end());
    return 0.5 * (v[(v.size() - 1) / 2] + v[v.size() / 2]);
  };
  return {middle(&Vector3::x), middle(&Vector3::y), middle(&Vector3::z)};
}

// R C Rᵀ. [0] = -1 (모름) 은 그대로
std::array<double, 9> turn(const msgs::Quaternion& r, std::array<double, 9> c) {
  if (c[0] < 0.0) return c;
  for (int pass = 0; pass < 2; ++pass) {  // 열을 돌리고 뒤집기를 두 번: (R (R C)ᵀ)ᵀ... = R C Rᵀ (C 는 대칭)
    std::array<double, 9> next{};
    for (std::size_t k = 0; k < 3; ++k) {
      const auto v = math::rotate(r, Vector3{c[k], c[3 + k], c[6 + k]});
      next[3 * k] = v.x, next[3 * k + 1] = v.y, next[3 * k + 2] = v.z;
    }
    c = next;
  }
  return c;
}
}  // namespace

ImuMergeNode::ImuMergeNode(Context& context, std::string name, std::map<std::string, ParamValue> parameters)
    : Node(context, std::move(name), std::move(parameters)) {
  msgs::rcl_interfaces::ParameterDescriptor read_only;
  read_only.read_only = true;
  const std::vector<std::string> topics = declare_parameter<std::vector<std::string>>("input_topics", std::vector<std::string>{}, read_only);
  output_topic_ = declare_parameter<std::string>("output_topic", "imu/data", read_only);
  output_frame_ = declare_parameter<std::string>("output_frame", "base_link", read_only);
  orientation_topic_ = declare_parameter<std::string>("orientation_topic", "", read_only);
  const auto positive = [](const double& v) { return v > 0.0; };
  timeout_ = declare_parameter<double>("timeout_sec", 0.1, positive);
  const std::array<double, 2> tolerance{0.3, 1.5};
  for (std::size_t q = 0; q < 2; ++q) {
    stddev_[q] = declare_parameter<std::vector<double>>(std::string(kNames[q]) + "_stddev", std::vector<double>{}, [count = topics.size()](const std::vector<double>& v) {
      return v.empty() || (v.size() == count && std::all_of(v.begin(), v.end(), [](double s) { return s > 0.0; }));
    });
    tolerance_[q] = declare_parameter<double>(std::string(kNames[q]) + "_tolerance", tolerance[q], positive);
  }
  const double diagnostics_period = declare_parameter<double>("diagnostics_period", 1.0, positive, [this](const double& period) {
    diagnostics_timer_.cancel();
    diagnostics_timer_ = create_timer(period, [this] { publish_diagnostics(); });
  });
  if (topics.empty()) throw std::invalid_argument("ImuMergeNode: input_topics 가 비었다 — 합칠 IMU 토픽을 적는다");
  if (std::find(topics.begin(), topics.end(), output_topic_) != topics.end()) throw std::invalid_argument("ImuMergeNode: output_topic 이 input_topics 에도 있다: " + output_topic_);
  if (output_frame_.empty()) throw std::invalid_argument("ImuMergeNode: output_frame 이 비었다");
  if (!orientation_topic_.empty() && std::find(topics.begin(), topics.end(), orientation_topic_) == topics.end())
    throw std::invalid_argument("ImuMergeNode: orientation_topic 이 input_topics 에 없다: " + orientation_topic_);

  switch_topic(output_topic_, {.parameter = "enable_imu", .warning = "EKF · SLAM 이 IMU 를 못 받는다"});
  publisher_ = create_publisher<msgs::Imu>(output_topic_, QOS_SENSOR_DATA);
  for (const auto& topic : topics) inputs_.emplace_back().topic = topic;
  diagnostics_timer_ = create_timer(diagnostics_period, [this] { publish_diagnostics(); });
  subscribe<msgs::TFMessage>(srf_tf::TF_STATIC_TOPIC_NAME, [this](const msgs::TFMessage& message) {
    for (const auto& one : message.transforms) {
      try {
        static_tf_.set_transform(one, true);
      } catch (const std::exception& e) {  // 잘못된 변환 하나가 나머지를 막지 않게
        logger().warn("ImuMergeNode: 고정 TF %s → %s 를 못 쓴다: %s", one.header.frame_id.c_str(), one.child_frame_id.c_str(), e.what());
      }
    }
  }, QOS_TF_STATIC);
  for (std::size_t i = 0; i < topics.size(); ++i)
    subscribe<msgs::Imu>(topics[i], [this, i](const msgs::Imu& imu) { on_imu(i, imu); }, QOS_SENSOR_DATA);
  logger().info("ImuMergeNode: %zu 입력 → %s (%s, 방향 %s)", topics.size(), output_topic_.c_str(), output_frame_.c_str(),
                orientation_topic_.empty() ? "없음" : orientation_topic_.c_str());
}

ImuMergeNode::~ImuMergeNode() {
  shutdown();  // 구독 · 타이머가 멤버를 더 만지지 못하게
}

std::optional<msgs::Transform> ImuMergeNode::mount(Input& input, const std::string& frame) {
  try {
    const auto found = frame == output_frame_ ? math::kIdentity : static_tf_.lookup_transform(output_frame_, frame).transform;
    input.lever = found.translation;
    return found;
  } catch (const srf_tf::TransformException& e) {
    input.lever.reset(), input.samples.clear();
    input.tf_error = "no static TF " + output_frame_ + " <- " + frame + ": not used";
    logger().warn_throttle(5.0, "ImuMergeNode: %s 를 안 쓴다 — 고정 TF 가 없다: %s", input.topic.c_str(), e.what());
    return std::nullopt;
  }
}

void ImuMergeNode::on_imu(std::size_t index, const msgs::Imu& imu) {
  Input& input = inputs_[index];
  ++input.received;
  if (!std::isfinite(imu.header.stamp) || !finite(imu.angular_velocity) || !finite(imu.linear_acceleration)) {
    logger().warn_throttle(5.0, "ImuMergeNode: %s 에 숫자가 아닌 값이 왔다: 버린다", input.topic.c_str());
    return;
  }
  const auto move = mount(input, imu.header.frame_id);
  if (!move) return;
  input.no_acceleration = imu.linear_acceleration_covariance[0] < 0.0;
  if (!publishes(output_topic_)) {
    for (auto& in : inputs_) in.samples.clear();  // 다시 켤 때 옛 것을 내지 않게
    return;
  }
  const auto& r = move->rotation;
  const auto &w = imu.angular_velocity_covariance, &a = imu.linear_acceleration_covariance;
  const auto& q = imu.orientation;
  const double length = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  std::optional<msgs::Quaternion> orientation;
  if (imu.orientation_covariance[0] >= 0.0 && std::isfinite(length) && length > 0.25) orientation = math::normalize(math::multiply(q, math::conjugate(r)));

  if (inputs_.size() == 1) {
    msgs::Imu out = imu;
    out.header.frame_id = output_frame_;
    out.angular_velocity = math::rotate(r, imu.angular_velocity);
    out.linear_acceleration = math::rotate(r, imu.linear_acceleration);
    out.angular_velocity_covariance = turn(r, w);
    out.linear_acceleration_covariance = turn(r, a);
    out.orientation = orientation.value_or(msgs::Quaternion{});
    if (!orientation) out.orientation_covariance[0] = -1.0;
    const double latency = now() - imu.header.stamp;
    latency_sum_ += latency, latency_max_ = std::max(latency_max_, latency);
    ++published_, ++input.merged;
    publisher_.publish(std::move(out));
    return;
  }

  Sample sample;
  sample.stamp = imu.header.stamp;
  if (w[0] >= 0.0) sample.value[kGyro] = math::rotate(r, imu.angular_velocity), sample.variance[kGyro] = (w[0] + w[4] + w[8]) / 3.0;
  if (a[0] >= 0.0) sample.value[kAccel] = math::rotate(r, imu.linear_acceleration), sample.variance[kAccel] = (a[0] + a[4] + a[8]) / 3.0;
  sample.orientation = orientation, sample.orientation_covariance = imu.orientation_covariance;

  auto& samples = input.samples;
  if (!samples.empty() && sample.stamp < samples.back().stamp - kKeep) {
    logger().warn("ImuMergeNode: %s 의 시각이 %.2f s 뒤로 갔다: 처음부터 다시", input.topic.c_str(), samples.back().stamp - sample.stamp);
    for (auto& in : inputs_) in.samples.clear(), in.channels = {};
    published_stamp_ = kNever;
  }
  if (!samples.empty() && sample.stamp <= samples.back().stamp) return;  // 같은 것이 또 왔거나 차례가 뒤집혔다
  const std::size_t have = samples.size();
  const bool joined = have >= 2 && sample.stamp - samples[have - 1].stamp <= timeout_.value() && samples[have - 1].stamp - samples[have - 2].stamp <= timeout_.value();
  for (std::size_t k = 0; k < 2 && joined; ++k) {
    const auto &x0 = samples[have - 2].value[k], &x1 = samples[have - 1].value[k], &x2 = sample.value[k];
    if (!x0 || !x1 || !x2) continue;
    const auto bend = add(add(*x2, *x1, -2.0), *x0);
    input.channels[k].bend += (1.0 - std::exp(-(sample.stamp - samples.back().stamp) / kBendTime)) * (dot(bend, bend) - input.channels[k].bend);
  }
  samples.push_back(std::move(sample));
  while (samples.front().stamp < samples.back().stamp - kKeep - timeout_.value()) samples.pop_front();
  input.arrived = now();
  merge_ready();
}

// 시각의 기준: 적은 차례로, 끊기지 않고 오며 (이어진 샘플 셋: 각가속도에 앞뒤가 있어야 한다) 각속도가 멀쩡한 첫 입력
ImuMergeNode::Input* ImuMergeNode::reference() {
  const double timeout = timeout_.value();
  for (auto& in : inputs_) {
    const auto& s = in.samples;
    const std::size_t n = s.size();
    if (n >= 3 && now() - in.arrived <= timeout && s[n - 1].stamp - s[n - 2].stamp <= timeout && s[n - 2].stamp - s[n - 3].stamp <= timeout &&
        s[n - 1].value[kGyro] && !in.channels[kGyro].excluded)
      return &in;
  }
  return nullptr;
}

std::optional<ImuMergeNode::Reading> ImuMergeNode::read(Input& input, std::size_t quantity, double stamp) const {
  const auto& samples = input.samples;
  const auto after = std::lower_bound(samples.begin(), samples.end(), stamp, [](const Sample& s, double t) { return s.stamp < t; });
  if (after == samples.end() || !after->value[quantity]) return std::nullopt;
  const std::vector<double> stddev = stddev_[quantity].value();
  double noise = stddev.empty() ? after->variance[quantity] : std::pow(stddev[static_cast<std::size_t>(&input - inputs_.data())], 2);
  const bool known = noise > 0.0;
  if (!known) noise = std::pow(kAssumedStddev[quantity], 2);
  if (after->stamp == stamp) return Reading{&input, *after->value[quantity], noise, noise, known};
  if (after == samples.begin()) return std::nullopt;
  const auto before = std::prev(after);
  const double gap = after->stamp - before->stamp;
  if (!before->value[quantity] || gap > timeout_.value()) return std::nullopt;
  const double part = (stamp - before->stamp) / gap;
  // 곧은 보간의 오차 = ½ p (1-p) × 굽음
  return Reading{&input, add(*before->value[quantity], add(*after->value[quantity], *before->value[quantity], -1.0), part),
                 noise + std::pow(0.5 * part * (1.0 - part), 2) * input.channels[quantity].bend / 3.0, noise, known};
}

// 서로 견줘 틀린 입력을 가린다
void ImuMergeNode::check(const std::vector<Reading>& readings, std::size_t quantity, double dt, double slack) {
  const std::size_t count = readings.size();
  if (count < 2) return;
  std::vector<Vector3> values;
  for (const auto& r : readings) values.push_back(r.value);
  const Vector3 middle = median(values);
  const double tolerance = tolerance_[quantity].value();
  std::vector<Vector3> others(count, middle);
  if (count == 2) others = {values[1], values[0]};
  std::size_t wrong = 0;
  for (std::size_t i = 0; i < count; ++i) {
    Channel& c = readings[i].input->channels[quantity];
    const double off = norm(add(values[i], others[i], -1.0)) / (tolerance + slack + kRelative * std::min(norm(values[i]), norm(others[i])));
    c.error = c.error < 0.0 ? off * off : c.error + (1.0 - std::exp(-dt / kCheckTime)) * (off * off - c.error);
    if (c.error > 1.0) ++wrong;
  }
  const bool majority = count >= 3 && 2 * wrong < count;
  for (std::size_t i = 0; i < count; ++i) {
    Channel& c = readings[i].input->channels[quantity];
    if (c.error <= 1.0) {
      if (c.distrust > 0.0 && norm(others[i]) > tolerance) c.distrust -= dt;  // 가만히 있을 때 맞는 것은 증거가 아니다 (눈금이 틀려도 0 은 0)
      if (c.distrust <= 0.0) c.excluded = false;
      continue;
    }
    const bool news = c.distrust <= 0.0 || (majority && !c.excluded);
    c.distrust = kDistrustTime;
    if (majority) c.excluded = true;
    if (!news) continue;
    c.complaint = std::string(kNames[quantity]) + " is off by " + strings::fixed(norm(add(values[i], others[i], -1.0)), 2) + " " + kUnits[quantity] + " (" +
                  strings::fixed(dot(values[i], others[i]) / std::max(1e-12, dot(others[i], others[i])), 2) + "x of the other" + (count == 2 ? ")" : "s)");
    logger().warn("ImuMergeNode: %s — %s%s", readings[i].input->topic.c_str(), c.complaint.c_str(),
                  c.excluded ? ": 뺀다 (단위 · 부호 · 붙인 각도를 본다)" : ": 누가 틀렸는지 가릴 수 없다 — 그대로 쓴다");
  }
}

std::optional<ImuMergeNode::Merged> ImuMergeNode::average(std::vector<Reading>& readings, std::size_t quantity, double stamp, double dt, double slack) {
  check(readings, quantity, dt, slack);
  const auto channel = [quantity](const Reading& r) -> Channel& { return r.input->channels[quantity]; };
  for (auto& r : readings) {
    Channel& c = channel(r);
    if (c.excluded || stamp - c.seen > timeout_.value()) c.learned = 0.0;  // 새로 왔거나 돌아왔다: 차이부터 배운다
    c.seen = stamp;
  }
  std::erase_if(readings, [&](const Reading& r) { return channel(r).excluded; });
  if (readings.empty()) return std::nullopt;
  const bool fresh = std::all_of(readings.begin(), readings.end(), [&](const Reading& r) { return channel(r).learned == 0.0; });  // 견줄 것이 없다 (시작): 있는 것으로 낸다

  Merged out{{}, 0.0};
  double weights = 0.0;
  bool known = true;
  for (const auto& r : readings) {
    if (channel(r).learned == 0.0 && !fresh) continue;
    out.value = add(out.value, add(r.value, channel(r).offset, -1.0), 1.0 / r.variance);
    weights += 1.0 / r.variance, known = known && r.known;
  }
  out.value = {out.value.x / weights, out.value.y / weights, out.value.z / weights};
  if (known) out.variance = 1.0 / weights;

  Vector3 shared;  // 차이들의 무게 평균: 0 으로 천천히 → 합친 값의 bias = 지금 있는 입력들의 평균
  double total = 0.0;
  for (const auto& r : readings) {
    Channel& c = channel(r);
    c.learned += 1.0;
    c.offset = add(c.offset, add(add(r.value, c.offset, -1.0), out.value, -1.0), std::min(1.0, std::max(dt / kOffsetTime, 1.0 / c.learned)));
    shared = add(shared, c.offset, 1.0 / r.noise), total += 1.0 / r.noise;
  }
  for (const auto& r : readings) channel(r).offset = add(channel(r).offset, shared, -std::min(1.0, dt / kOffsetTime) / total);
  return out;
}

void ImuMergeNode::merge_ready() {
  while (Input* main = reference()) {
    const auto& samples = main->samples;
    const auto next = std::upper_bound(samples.begin(), samples.end(), published_stamp_, [](double t, const Sample& s) { return t < s.stamp; });
    if (next == samples.end() || std::next(next) == samples.end()) return;  // 각가속도 (앞뒤 샘플의 차이) 에 다음 것이 있어야 한다
    const double stamp = next->stamp;
    for (const auto& in : inputs_)  // 살아 있는 입력의 뒤 샘플을 기다린다
      if (!in.samples.empty() && in.samples.back().stamp < stamp && now() - in.arrived <= timeout_.value() && stamp - in.samples.back().stamp <= timeout_.value()) return;
    const double dt = std::clamp(stamp - published_stamp_, 0.0, timeout_.value());
    published_stamp_ = stamp;
    reference_topic_ = main->topic;

    const auto later = std::next(next);
    const auto earlier = next != samples.begin() && stamp - std::prev(next)->stamp <= timeout_.value() ? std::prev(next) : next;
    Vector3 turning_up;  // α
    if (later->value[kGyro] && earlier->value[kGyro]) {
      const double span = later->stamp - earlier->stamp;
      turning_up = add({}, add(*later->value[kGyro], *earlier->value[kGyro], -1.0), 1.0 / span);
    }

    std::vector<Reading> gyros, accels;
    for (auto& in : inputs_)
      if (const auto r = read(in, kGyro, stamp)) gyros.push_back(*r), ++in.merged;
    const auto gyro = average(gyros, kGyro, stamp, dt);
    if (!gyro || main->channels[kGyro].excluded) continue;  // 기준이 방금 틀린 것으로 가려졌다: 그 각가속도도 못 쓴다 — 다음 것은 다른 기준으로
    const Vector3& w = gyro->value;
    double slack = 0.0;  // α 는 미분이라 가장 못 믿는다 (기준의 각속도가 막 틀리기 시작했을 수도): 그 몫만큼 어긋난 것은 가속도계 탓이 아니다
    for (auto& in : inputs_)
      if (auto r = read(in, kAccel, stamp)) {
        const auto swing = cross(turning_up, *in.lever);
        slack = std::max(slack, norm(swing));
        r->value = add(add(r->value, swing, -1.0), cross(w, cross(w, *in.lever)), -1.0);
        accels.push_back(*r);
      }
    const auto accel = average(accels, kAccel, stamp, dt, slack);

    msgs::Imu out;
    out.header = {stamp, output_frame_};
    out.angular_velocity = w;
    out.angular_velocity_covariance = {gyro->variance, 0, 0, 0, gyro->variance, 0, 0, 0, gyro->variance};
    if (accel) out.linear_acceleration = accel->value, out.linear_acceleration_covariance = {accel->variance, 0, 0, 0, accel->variance, 0, 0, 0, accel->variance};
    else out.linear_acceleration_covariance[0] = -1.0;
    out.orientation_covariance[0] = -1.0;
    for (const auto& in : inputs_) {
      if (in.topic != orientation_topic_) continue;
      const auto after = std::lower_bound(in.samples.begin(), in.samples.end(), stamp, [](const Sample& s, double t) { return s.stamp < t; });
      if (after == in.samples.end() || !after->orientation) break;
      const auto before = after->stamp == stamp ? after : after == in.samples.begin() ? in.samples.end() : std::prev(after);
      if (before == in.samples.end() || !before->orientation || after->stamp - before->stamp > timeout_.value()) break;
      out.orientation = before == after ? *after->orientation : math::slerp(*before->orientation, *after->orientation, (stamp - before->stamp) / (after->stamp - before->stamp));
      out.orientation_covariance = after->orientation_covariance;
    }
    const double latency = now() - stamp;
    latency_sum_ += latency, latency_max_ = std::max(latency_max_, latency);
    ++published_;
    publisher_.publish(std::move(out));
  }
}

void ImuMergeNode::publish_diagnostics() {
  msgs::DiagnosticArray array;
  const double t = now(), span = reported_at_ >= 0.0 ? t - reported_at_ : 0.0;
  array.header.stamp = reported_at_ = t;
  const auto hz = [span](std::uint64_t fresh) { return strings::fixed(span > 0.0 ? static_cast<double>(fresh) / span : 0.0); };

  msgs::DiagnosticStatus whole;
  whole.name = whole.hardware_id = name();
  const std::uint64_t made = published_ - published_at_report_;
  published_at_report_ = published_;
  if (!publishes(output_topic_)) whole.message = "off (enable_imu)";
  else if (made == 0) whole.level = 2, whole.message = "no output since the last report";
  else whole.message = "ok";
  whole.values = {{"rate_hz", hz(made)}, {"reference", inputs_.size() == 1 ? inputs_[0].topic : reference_topic_},
                  {"latency_ms", strings::fixed(made > 0 ? 1e3 * latency_sum_ / static_cast<double>(made) : 0.0, 1)}, {"latency_max_ms", strings::fixed(1e3 * latency_max_, 1)}};
  latency_sum_ = latency_max_ = 0.0;
  array.status.push_back(std::move(whole));

  for (auto& in : inputs_) {
    msgs::DiagnosticStatus status;
    status.name = name() + ": " + in.topic;
    status.hardware_id = name();
    const std::uint64_t fresh = in.received - in.received_at_report, merged = in.merged - in.merged_at_report;
    in.received_at_report = in.received, in.merged_at_report = in.merged;
    const auto doubted = std::find_if(in.channels.begin(), in.channels.end(), [](const Channel& c) { return c.distrust > 0.0; });
    if (in.received == 0) status.level = 1, status.message = "no imu yet";
    else if (fresh == 0) status.level = 1, status.message = "no imu since the last report";
    else if (!in.lever) status.level = 1, status.message = in.tf_error;
    else if (doubted != in.channels.end()) status.level = doubted->excluded ? 2 : 1, status.message = doubted->complaint + (doubted->excluded ? ": left out" : ": cannot tell which one is wrong");
    else if (merged == 0 && publishes(output_topic_)) status.level = 1, status.message = "not used: its stamps do not meet those of the reference";
    else if (in.no_acceleration) status.level = 1, status.message = "linear_acceleration not used (covariance -1: unknown or without gravity)";
    else status.message = "ok";
    status.values = {{"rate_hz", hz(fresh)}, {"messages", std::to_string(in.received)}, {"merged", std::to_string(in.merged)},
                     {"angular_velocity_offset", strings::fixed(norm(in.channels[kGyro].offset), 4)}, {"linear_acceleration_offset", strings::fixed(norm(in.channels[kAccel].offset), 3)}};
    array.status.push_back(std::move(status));
  }
  publish(DIAGNOSTICS_TOPIC_NAME, std::move(array));
}

}  // namespace srf_imu
