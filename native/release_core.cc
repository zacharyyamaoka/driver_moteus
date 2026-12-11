// A thin C ABI over moteus's own BldcServoControl (fw/bldc_servo_control.h), compiled UNMODIFIED from a moteus release
// checkout, so the firmware twin's control tick can run the release's code instead of driver_moteus's Python port.
//
// What is the release's code here (compiled from MOTEUS_SRC, never copied): BldcServoControl<Impl> whole - PrepareCommand,
// ISR_CalculateDerivedQuantities, ISR_DoControl with its mode machine, persistent-fault checks, ISR_DoPositionCommon,
// BldcServoPosition::UpdateCommand (fw/bldc_servo_position.h), PID::Apply (fw/pid.h), TorqueModel, ISR_DoCurrent with its
// current / velocity / position-bound / temperature / power limits, the dq PI, the voltage and PWM computation - and
// mjlib (base/assert.cc). The config structs are the release's (BldcServoConfig, BldcServoPositionConfig,
// BldcServoMotor, MotorPosition::Config) with their release defaults; a conf key is written into them by name through
// their own Serialize() visitors.
//
// What this shim supplies (the board-support parts of fw/bldc_servo.cc, which needs the STM32 HAL and does not build on
// a host), each a paraphrase with its line in that file:
//  - UpdateConfig (bldc_servo.cc ~280-333): RateConfig, flux-brake / derate temperatures, filters, torque constant from
//    Kv, UpdateDerivedMotorConstants. The sensable-current clamp is the caller's (it passes max_current_A already
//    clamped); the CSA settling time is taken as kIsrSampleTime.
//  - max_power_W (bldc_servo.cc ~1025): the board's power curve (moteus_hw.cc power_V_l/h, power_P_l/h_W) given per
//    board family by the caller.
//  - calibration (bldc_servo.cc ISR_DoCalibrating ~1081): 256 ISR samples of ideal ADC offsets (2048), then
//    kCalibrationComplete. PollMillisecond's kEnabling -> kCalibrating step (DRV8323 enable) is immediate here.
//  - the hardware the ISR reads: the encoder (position, velocity, electrical theta from the joint model, never noisy),
//    and the phase currents of an IDEAL current loop (last tick's commanded i_d/i_q through InverseDqTransform).
//    The torque the joint gets is the torque the release's commanded q current makes (TorqueModel), output frame.
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <type_traits>

#include "fw/bldc_servo_control.h"

using namespace moteus;

// moteus_hw.cc's board detection result, read by BldcServoConfig's defaults (bldc_servo_structs.h 497-516); rc_new sets
// it to the board being modelled before constructing (r4.11: family 0 rev 8; c1: family 2 rev 0).
namespace moteus {
volatile uint8_t g_measured_hw_family = 0;
volatile uint8_t g_measured_hw_rev = 0;
}

namespace {

template <typename T> struct IsStdArray : std::false_type {};
template <typename T, std::size_t N> struct IsStdArray<std::array<T, N>> : std::true_type {};

// Writes / reads one dotted conf key ("pid_position.kp", "output.sign") in a release struct by walking its Serialize().
struct NameVisitor {
  std::string key;
  std::string prefix;
  bool write = false;
  double value = 0.0;
  bool found = false;

  template <typename NVP>
  void Visit(const NVP& nvp) {
    if (found) { return; }
    Do(nvp.value(), prefix + nvp.name());
  }

  template <typename T>
  void Do(T* v, const std::string& name) {
    if constexpr (mjlib::base::IsNativeSerializable<T>()) {
      if (key.rfind(name + ".", 0) == 0) {
        NameVisitor sub{key, name + ".", write, value, false};
        v->Serialize(&sub);
        found = sub.found;
        value = sub.value;
      }
    } else if constexpr (IsStdArray<T>::value) {
      for (std::size_t i = 0; i < v->size() && !found; i++) {
        const std::string element = name + "." + std::to_string(i);
        if (key == element || key.rfind(element + ".", 0) == 0) { Do(&(*v)[i], element); }
      }
    } else if constexpr (std::is_enum_v<T>) {
      if (name == key) {
        if (write) { *v = static_cast<T>(static_cast<int>(value)); } else { value = static_cast<int>(*v); }
        found = true;
      }
    } else if constexpr (std::is_arithmetic_v<T>) {
      if (name == key) {
        if (write) { *v = static_cast<T>(value); } else { value = static_cast<double>(*v); }
        found = true;
      }
    }
  }
};

constexpr int kCalibrateCount = 256;  // bldc_servo.cc kCalibrateCount

struct Board : public BldcServoControl<Board> {
  BldcServoStatus status_;
  BldcServoControl_Control control_;
  BldcServoConfig config_;
  BldcServoPositionConfig position_config_;
  MotorPosition::Status position_;
  BldcServoMotor motor_;
  MotorPosition::Config motor_position_config_val;

  SimplePI pid_d_{&pid_d_config_, &status_.pid_d};
  SimplePI pid_q_{&pid_q_config_, &status_.pid_q};
  PID pid_position_{&config_.pid_position, &status_.pid_position};  // bldc_servo.cc 1416

  RateConfig rate_config_;
  int calibrate_count = 0;
  float power_V_l = 30.0f, power_P_l_W = 900.0f, power_V_h = 38.0f, power_P_h_W = 400.0f;
  float pwm_derate = 1.0f;
  // bldc_servo.cc current_data_: the command the ISR operates on (PrepareCommand'ed), held by the board so a clone
  // carries it.
  BldcServoCommandData current_data;

  Board() = default;
  // WHY a hand-written copy: SimplePI / PID hold pointers into their owner, so a clone must rebind them to itself.
  Board(const Board& o)
      : BldcServoControl<Board>(o), status_(o.status_), control_(o.control_), config_(o.config_),
        position_config_(o.position_config_), position_(o.position_), motor_(o.motor_),
        motor_position_config_val(o.motor_position_config_val), rate_config_(o.rate_config_),
        calibrate_count(o.calibrate_count), power_V_l(o.power_V_l), power_P_l_W(o.power_P_l_W),
        power_V_h(o.power_V_h), power_P_h_W(o.power_P_h_W), pwm_derate(o.pwm_derate),
        current_data(o.current_data) {}
  Board& operator=(const Board&) = delete;

  void DoPwmControl(const Vec3&) {}
  void DoHardStop() {}
  void DoBrake() {}
  void DoHiz() {}
  void StartCalibrating() {  // PollMillisecond's kEnabling -> kCalibrating, immediate on the twin
    calibrate_count = 0;
    status_.mode = kCalibrating;
  }
  void DoCalibrating() {  // ISR_DoCalibrating with ideal offsets
    if (++calibrate_count >= kCalibrateCount) {
      status_.adc_cur1_offset = status_.adc_cur2_offset = status_.adc_cur3_offset = 2048;
      status_.mode = kCalibrationComplete;
    }
  }
  bool motor_driver_fault() const { return false; }
  SinCos cordic(int32_t radians_q31) const {
    const float theta = static_cast<float>(radians_q31) * kPi * (1.0f / 2147483648.0f);
    SinCos r;
    r.s = std::sin(theta);
    r.c = std::cos(theta);
    return r;
  }
  const MotorPosition::Config* motor_position_config() const { return &motor_position_config_val; }
  int64_t absolute_relative_delta() const { return 0; }

  void UpdateConfig() {  // bldc_servo.cc UpdateConfig, the parts that are not peripheral setup
    rate_config_ = RateConfig(config_.pwm_rate_hz, 15000, kIsrSampleTime);
    config_.pwm_rate_hz = rate_config_.pwm_rate_hz;
    flux_brake_min_voltage_ = config_.max_voltage - config_.flux_brake_margin_voltage;
    derate_temperature_ = config_.fault_temperature - config_.temperature_margin;
    motor_derate_temperature_ = config_.motor_fault_temperature - config_.motor_temperature_margin;
    InitControlFilters(rate_config_.pwm_rate_hz);
    constexpr float kTorqueFactor = (3.0f / 2.0f) * (1.0f / kSqrt3) * (60.0f / k2Pi);
    torque_constant_ = is_torque_constant_configured() ? kTorqueFactor / motor_.Kv : kDefaultTorqueConstant;
    pwm_derate = static_cast<float>(config_.pwm_rate_hz) / 30000.0f;
    UpdateDerivedMotorConstants();
    UpdateFieldWeakeningIdChar();
  }

  float output_torque() const {
    return current_to_torque(control_.i_q_A) * inv_rotor_to_output_ratio_;
  }
};

}  // namespace

extern "C" {

struct rc_command_in {
  int mode;
  float position, velocity, max_torque_Nm, feedforward_Nm, kp_scale, kd_scale, ilimit_scale;
  float velocity_limit, accel_limit, timeout_s;
  int ignore_position_bounds;
};

struct rc_tick_in {
  double position_rev, velocity_rev_s;
  float bus_V, fet_temp_C, motor_temp_C;
};

struct rc_tick_out {
  float torque_Nm;  // what the joint gets: TorqueModel of the commanded q current, output frame
  float control_torque_Nm, i_q_A, i_d_A;
  int mode, fault;
  int has_control_position;
  double control_position_rev;
  float control_velocity_rev_s;
};

void* rc_new(int hw_family, int hw_rev) {
  g_measured_hw_family = static_cast<uint8_t>(hw_family);
  g_measured_hw_rev = static_cast<uint8_t>(hw_rev);
  auto* b = new Board();
  b->status_.filt_bus_V = b->status_.filt_1ms_bus_V = std::numeric_limits<float>::quiet_NaN();
  b->UpdateConfig();
  return b;
}

void rc_free(void* h) { delete static_cast<Board*>(h); }

// 1 when the key names a field of the release's servo / servopos / motor / motor_position structs, else 0.
int rc_set(void* h, const char* key_c, double value) {
  auto* b = static_cast<Board*>(h);
  const std::string key(key_c);
  auto apply = [&](auto* object, const char* group) {
    const std::string g = std::string(group) + ".";
    if (key.rfind(g, 0) != 0) { return false; }
    NameVisitor v{key.substr(g.size()), "", true, value, false};
    object->Serialize(&v);
    return v.found;
  };
  const bool ok = apply(&b->config_, "servo") || apply(&b->position_config_, "servopos") ||
                  apply(&b->motor_, "motor") || apply(&b->motor_position_config_val, "motor_position");
  return ok ? 1 : 0;
}

int rc_get(void* h, const char* key_c, double* out) {
  auto* b = static_cast<Board*>(h);
  const std::string key(key_c);
  auto read = [&](auto* object, const char* group) {
    const std::string g = std::string(group) + ".";
    if (key.rfind(g, 0) != 0) { return false; }
    NameVisitor v{key.substr(g.size()), "", false, 0.0, false};
    object->Serialize(&v);
    if (v.found) { *out = v.value; }
    return v.found;
  };
  return (read(&b->config_, "servo") || read(&b->position_config_, "servopos") || read(&b->motor_, "motor") ||
          read(&b->motor_position_config_val, "motor_position")) ? 1 : 0;
}

void rc_set_power_curve(void* h, float v_l, float p_l, float v_h, float p_h) {
  auto* b = static_cast<Board*>(h);
  b->power_V_l = v_l; b->power_P_l_W = p_l; b->power_V_h = v_h; b->power_P_h_W = p_h;
}

void rc_update_config(void* h) { static_cast<Board*>(h)->UpdateConfig(); }

float rc_period_s(void* h) { return static_cast<Board*>(h)->rate_config_.period_s; }

// BldcServo::Impl::Command (bldc_servo.cc 222-250): PrepareCommand into `data_out` (the next current_data, which the
// caller hands to the tick that should first see it); a refused command faults the board at once, as the main loop
// does. Returns 1 for a mode the firmware ignores (nothing to queue), else 0, with *errc_out PrepareCommand's code.
int rc_command(void* h, rc_command_in* c, void* data_out, int* errc_out) {
  auto* b = static_cast<Board*>(h);
  auto* d = static_cast<BldcServoCommandData*>(data_out);
  *d = BldcServoCommandData();
  d->mode = static_cast<BldcServoMode>(c->mode);
  *errc_out = 0;
  if (d->mode == kFault || d->mode == kEnabling || d->mode == kCalibrating || d->mode == kCalibrationComplete) {
    return 1;
  }
  d->position = c->position; d->velocity = c->velocity; d->max_torque_Nm = c->max_torque_Nm;
  d->feedforward_Nm = c->feedforward_Nm; d->kp_scale = c->kp_scale; d->kd_scale = c->kd_scale;
  d->ilimit_scale = c->ilimit_scale; d->velocity_limit = c->velocity_limit; d->accel_limit = c->accel_limit;
  d->timeout_s = c->timeout_s; d->ignore_position_bounds = c->ignore_position_bounds != 0;
  const errc err = b->PrepareCommand(d);
  *errc_out = static_cast<int>(err);
  if (err != errc::kSuccess) {
    b->status_.fault = err;
    b->status_.mode = kFault;
  }
  return 0;
}

size_t rc_command_size() { return sizeof(BldcServoCommandData); }

void* rc_clone(void* h) { return new Board(*static_cast<Board*>(h)); }

// A motor_position.* conf change: MotorPosition bumps its epoch, which ISR_CalculatePhaseVoltage checks.
void rc_bump_epoch(void* h) { static_cast<Board*>(h)->position_.epoch++; }

int rc_mode(void* h) { return static_cast<int>(static_cast<Board*>(h)->status_.mode); }
int rc_fault(void* h) { return static_cast<int>(static_cast<Board*>(h)->status_.fault); }

// One ISR: ISR_DoSense's inputs (encoder, bus, temperatures, ideal phase currents), the derived quantities, the board's
// power limit, then ISR_DoControl on `data` (a prepared command; the same object every tick until the next one).
void rc_tick(void* h, const void* new_data, const rc_tick_in* in, rc_tick_out* out) {
  auto* b = static_cast<Board*>(h);
  if (new_data != nullptr) {  // Command's swap(current_data_, next_data_), seen from this ISR on
    b->current_data = *static_cast<const BldcServoCommandData*>(new_data);
  }
  BldcServoCommandData* data = &b->current_data;
  if (std::isnan(data->timeout_s) || data->timeout_s != 0.0f) {  // ISR_DoSense (bldc_servo.cc 890-893)
    b->status_.timeout_s = data->timeout_s;
    data->timeout_s = 0.0f;
  }
  auto& pos = b->position_;
  const auto& mpc = b->motor_position_config_val;
  pos.position = static_cast<float>(in->position_rev);
  pos.position_raw = static_cast<int64_t>(std::llround(in->position_rev * 281474976710656.0));  // 2^48
  pos.position_relative_raw = pos.position_raw;
  pos.position_relative = pos.position;
  pos.velocity = static_cast<float>(in->velocity_rev_s);
  pos.position_relative_valid = pos.position_relative_ever_valid = true;
  pos.theta_valid = true;
  pos.error = MotorPosition::Status::kNone;
  const double rotor_rev = mpc.output.sign * in->position_rev /
      (mpc.rotor_to_output_ratio != 0.0f ? mpc.rotor_to_output_ratio : 1.0f);
  pos.electrical_theta = WrapZeroToTwoPi(static_cast<float>(std::fmod(rotor_rev * b->motor_.poles * 0.5, 1.0) * k2Pi));
  b->status_.bus_V = in->bus_V;
  b->status_.filt_fet_temp_C = in->fet_temp_C;
  b->status_.filt_motor_temp_C = in->motor_temp_C;
  // the ideal current loop: the phase currents are last tick's commanded d/q at this tick's theta
  const SinCos sc0 = b->cordic(RadiansToQ31(pos.electrical_theta));
  const InverseDqTransform idq(sc0, b->control_.i_d_A, mpc.output.sign * b->control_.i_q_A);
  const SinCos sc = b->ISR_CalculateDerivedQuantities(idq.a, idq.b, idq.c, false);
  b->status_.max_power_W = [&]() {  // bldc_servo.cc ~1025
    if (b->config_.override_board_max_power && std::isfinite(b->config_.max_power_W)) { return b->config_.max_power_W; }
    const float board = Limit(Interpolate(b->status_.filt_bus_V, b->power_V_l, b->power_V_h, b->power_P_l_W,
                                          b->power_P_h_W), b->power_P_h_W, b->power_P_l_W) * b->pwm_derate;
    return std::isfinite(b->config_.max_power_W) ? std::min(b->config_.max_power_W, board) : board;
  }();
  b->ISR_DoControl(sc, data);
  out->torque_Nm = b->torque_on() ? b->output_torque() : 0.0f;
  out->control_torque_Nm = b->control_.torque_Nm;
  out->i_q_A = b->control_.i_q_A;
  out->i_d_A = b->control_.i_d_A;
  out->mode = static_cast<int>(b->status_.mode);
  out->fault = static_cast<int>(b->status_.fault);
  out->has_control_position = b->status_.control_position_raw.has_value() ? 1 : 0;
  out->control_position_rev = out->has_control_position ?
      static_cast<double>(*b->status_.control_position_raw) / 281474976710656.0 : 0.0;
  out->control_velocity_rev_s = b->status_.control_velocity.value_or(std::numeric_limits<float>::quiet_NaN());
}

}  // extern "C"
