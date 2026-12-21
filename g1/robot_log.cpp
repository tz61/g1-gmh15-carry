// Records the state of the G1 to a CSV file until it gets SIGTERM. Read only: it publishes nothing.
//     robot_log FILE.csv RATE_HZ INTERFACE|--dry
// Started and stopped by hands.py record. Kept apart from armd, so a full disk or a crash here cannot touch the arms.
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/hg/IMUState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
using Imu = unitree_hg::msg::dds_::IMUState_;
using Bms = unitree_hg::msg::dds_::BmsState_;
using Odom = unitree_go::msg::dds_::SportModeState_;

const char* JOINTS[29] = {
    "l_hip_pitch", "l_hip_roll", "l_hip_yaw", "l_knee", "l_ankle_pitch", "l_ankle_roll",
    "r_hip_pitch", "r_hip_roll", "r_hip_yaw", "r_knee", "r_ankle_pitch", "r_ankle_roll",
    "waist_yaw", "waist_roll", "waist_pitch",
    "l_shoulder_pitch", "l_shoulder_roll", "l_shoulder_yaw", "l_elbow", "l_wrist_roll", "l_wrist_pitch", "l_wrist_yaw",
    "r_shoulder_pitch", "r_shoulder_roll", "r_shoulder_yaw", "r_elbow", "r_wrist_roll", "r_wrist_pitch", "r_wrist_yaw"};

static volatile sig_atomic_t g_stop = 0;

double mono() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
double wall() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }

template <class T>
struct Latest {                    // the last message of a topic
  std::mutex m;
  T msg;
  double t = 0;
  void set(const void* p) { std::lock_guard<std::mutex> g(m); msg = *static_cast<const T*>(p); t = mono(); }
  T get(double* age) { std::lock_guard<std::mutex> g(m); *age = t > 0 ? mono() - t : -1; return msg; }
};

void imu_header(FILE* f, const char* n) {
  fprintf(f, ",%s_qw,%s_qx,%s_qy,%s_qz,%s_gx,%s_gy,%s_gz,%s_ax,%s_ay,%s_az,%s_roll,%s_pitch,%s_yaw,%s_temp", n, n, n, n, n, n, n, n, n, n, n, n, n, n);
}

void imu_row(FILE* f, const Imu& i) {
  for (float v : i.quaternion()) fprintf(f, ",%.5f", v);
  for (float v : i.gyroscope()) fprintf(f, ",%.4f", v);
  for (float v : i.accelerometer()) fprintf(f, ",%.4f", v);
  for (float v : i.rpy()) fprintf(f, ",%.5f", v);
  fprintf(f, ",%d", i.temperature());
}

int main(int argc, char** argv) {
  if (argc < 4) { fprintf(stderr, "usage: robot_log FILE.csv RATE_HZ INTERFACE|--dry\n"); return 1; }
  signal(SIGTERM, [](int) { g_stop = 1; });
  signal(SIGINT, SIG_IGN);
  signal(SIGHUP, SIG_IGN);
  const double period = 1.0 / std::stod(argv[2]);
  const bool dry = std::string(argv[3]) == "--dry";
  FILE* f = fopen(argv[1], "w");
  if (!f) { perror(argv[1]); return 1; }
  static char buffer[1 << 20];
  setvbuf(f, buffer, _IOFBF, sizeof buffer);

  static Latest<LowState> state;
  static Latest<LowCmd> cmd;
  static Latest<Imu> torso;
  static Latest<Bms> bms;
  static Latest<Odom> odom;
  static std::atomic<int> fsm{-1};
  if (!dry) {
    using namespace unitree::robot;
    ChannelFactory::Instance()->Init(0, argv[3]);
    (new ChannelSubscriber<LowState>("rt/lowstate"))->InitChannel([](const void* p) { state.set(p); }, 1);
    (new ChannelSubscriber<LowCmd>("rt/lowcmd"))->InitChannel([](const void* p) { cmd.set(p); }, 1);
    (new ChannelSubscriber<Imu>("rt/secondary_imu"))->InitChannel([](const void* p) { torso.set(p); }, 1);
    (new ChannelSubscriber<Bms>("rt/lf/bmsstate"))->InitChannel([](const void* p) { bms.set(p); }, 1);
    (new ChannelSubscriber<Odom>("rt/odommodestate"))->InitChannel([](const void* p) { odom.set(p); }, 1);
    std::thread([] {
      g1::LocoClient loco;
      loco.Init();
      loco.SetTimeout(0.5f);
      for (;; std::this_thread::sleep_for(std::chrono::milliseconds(200))) {
        int id = -1;
        fsm = loco.GetFsmId(id) == 0 ? id : -1;
      }
    }).detach();
    double age = -1;
    for (double t = mono(); mono() - t < 5 && age < 0;) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); state.get(&age); }
    if (age < 0) { fprintf(stderr, "no rt/lowstate from the robot\n"); return 1; }
  }

  fprintf(f, "time,mono,state_age,fsm,mode_machine,tick,keys,stick_lx,stick_ly,stick_rx,stick_ry");
  imu_header(f, "pelvis");
  imu_header(f, "torso");
  fprintf(f, ",odom_x,odom_y,odom_z,odom_vx,odom_vy,odom_vz,odom_yaw_speed,battery_soc,battery_current,battery_voltage,battery_temp");
  for (const char* j : JOINTS)
    fprintf(f, ",%s_q,%s_dq,%s_tau,%s_temp_shell,%s_temp_winding,%s_voltage,%s_error,%s_cmd_q,%s_cmd_dq,%s_cmd_kp,%s_cmd_kd,%s_cmd_tau", j, j, j, j, j, j, j, j, j, j, j, j);
  fputc('\n', f);

  double next = mono(), flushed = next;
  while (!g_stop) {
    double age, x;
    LowState s = state.get(&age);
    LowCmd c = cmd.get(&x);
    Imu i2 = torso.get(&x);
    Bms b = bms.get(&x);
    Odom o = odom.get(&x);
    float stick[4];                // lx, rx, ry, ly at bytes 4, 8, 12, 20
    const auto& w = s.wireless_remote();
    memcpy(&stick[0], &w[4], 4);
    memcpy(&stick[1], &w[8], 4);
    memcpy(&stick[2], &w[12], 4);
    memcpy(&stick[3], &w[20], 4);
    fprintf(f, "%.6f,%.6f,%.4f,%d,%d,%u,%d,%.3f,%.3f,%.3f,%.3f", wall(), mono(), age, fsm.load(), s.mode_machine(), s.tick(), w[2] | w[3] << 8, stick[0], stick[3], stick[1], stick[2]);
    imu_row(f, s.imu_state());
    imu_row(f, i2);
    for (float v : o.position()) fprintf(f, ",%.4f", v);
    for (float v : o.velocity()) fprintf(f, ",%.4f", v);
    fprintf(f, ",%.4f,%d,%d,%u,%d", o.yaw_speed(), b.soc(), b.current(), b.bmsvoltage()[0], b.temperature()[0]);
    for (int j = 0; j < 29; j++) {
      const auto& m = s.motor_state()[j];
      const auto& k = c.motor_cmd()[j];
      fprintf(f, ",%.5f,%.4f,%.3f,%d,%d,%.1f,%u,%.5f,%.4f,%.2f,%.3f,%.3f", m.q(), m.dq(), m.tau_est(), m.temperature()[0], m.temperature()[1], m.vol(), m.motorstate(),
              k.q(), k.dq(), k.kp(), k.kd(), k.tau());
    }
    if (fputc('\n', f) == EOF) { perror("write"); break; }
    if (mono() - flushed > 1) { fflush(f); flushed = mono(); }
    next = std::max(next + period, mono() - period);      // after a stall go on at the rate, no burst
    std::this_thread::sleep_for(std::chrono::duration<double>(std::max(0.0, next - mono())));
  }
  bool ok = fclose(f) == 0;
  printf("robot_log stopped\n");
  fflush(stdout);
  _exit(ok ? 0 : 1);
}
