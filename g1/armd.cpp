// Keeps both G1 arms in a fixed pose through Unitree's arm_sdk while the stock controller walks (gamepad).
// Runs on the G1 in the background, started by hands.py. Commands arrive on run/arms.sock, one line each,
// the reply is one line of JSON:
//     status | raise K <7K angles> | lower K <7K angles> | quit
// K waypoints of the left arm in rad; the right arm mirrors them. raise follows the waypoints and holds the last
// one, lower goes back the same way to the stock standing posture and returns the arms to the stock controller.
//
// arm_sdk also takes over the waist (measured on the robot, FSM 501), so the waist must always be commanded.
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/g1/loco/g1_loco_client.hpp>

using LowState = unitree_hg::msg::dds_::LowState_;
using LowCmd = unitree_hg::msg::dds_::LowCmd_;
constexpr int N = 14, ARM = 15, WAIST = 12, WEIGHT = 29;
constexpr double DT = 0.02;
using Arms = std::array<float, N>;

// Per joint: shoulder pitch, roll, yaw, elbow, wrist roll, pitch, yaw. Left arm, then right.
constexpr float KP[7] = {90, 60, 20, 60, 40, 40, 40}, KD[7] = {2, 1, 0.4, 1, 1.5, 1.5, 1.5};   // stock gains, stiffer wrist
constexpr float WAIST_KP = 199, WAIST_KD = 5;      // stock is 200; 199 marks commands as ours in rt/lowcmd
constexpr float SPEED = 0.5;                       // peak joint speed of a move, rad/s
constexpr float BLOCKED = 0.2;                     // rad off target for 0.3 s: something is in the way
const float LO[N] = {-3.0892, -1.5882, -2.618, -1.0472, -1.9722, -1.6144, -1.6144, -3.0892, -2.2515, -2.618, -1.0472, -1.9722, -1.6144, -1.6144};
const float HI[N] = {2.6704, 2.2515, 2.618, 2.0944, 1.9722, 1.6144, 1.6144, 2.6704, 1.5882, 2.618, 2.0944, 1.9722, 1.6144, 1.6144};
const Arms HOME = {0.3, 0.25, 0, 0.97, 0.15, 0, 0, 0.3, -0.25, 0, 0.97, -0.15, 0, 0};   // stock standing posture
const float MIRROR[7] = {1, -1, -1, 1, -1, 1, -1};

double now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
float clamp(float v, int j) { return std::min(std::max(v, LO[j] + 0.05f), HI[j] - 0.05f); }
double smooth(double u) { return 0.5 - 0.5 * std::cos(M_PI * std::min(1.0, std::max(0.0, u))); }

struct View {                      // what the robot reports
  Arms q{}, cmd{};                 // measured; commanded by the controller (rt/lowcmd)
  float waist[3]{}, waist_kp = 0, rpy[3]{}, gyro = 0;
  int fsm = -1;
  double age = 1e9;
};

struct Robot {
  virtual View read() = 0;
  virtual void write(const Arms& q, const float waist[3], float weight) = 0;
  virtual ~Robot() = default;
};

struct RealRobot : Robot {
  std::mutex m;
  LowState s;
  LowCmd c, out;
  double ts = 0, tc = 0, tf = 0;
  std::atomic<int> fsm{-1};
  unitree::robot::ChannelSubscriber<LowState> ss{"rt/lowstate"};
  unitree::robot::ChannelSubscriber<LowCmd> sc{"rt/lowcmd"};
  unitree::robot::ChannelPublisher<LowCmd> pub{"rt/arm_sdk"};
  unitree::robot::g1::LocoClient loco;

  RealRobot() {
    ss.InitChannel([this](const void* p) { std::lock_guard<std::mutex> g(m); s = *static_cast<const LowState*>(p); ts = now(); }, 1);
    sc.InitChannel([this](const void* p) { std::lock_guard<std::mutex> g(m); c = *static_cast<const LowCmd*>(p); tc = now(); }, 1);
    pub.InitChannel();
    loco.Init();
    loco.SetTimeout(1.f);
    std::thread([this] {
      for (;; std::this_thread::sleep_for(std::chrono::milliseconds(200))) {
        int id = -1;
        if (loco.GetFsmId(id) == 0) { fsm = id; std::lock_guard<std::mutex> g(m); tf = now(); }
      }
    }).detach();
  }
  View read() override {
    std::lock_guard<std::mutex> g(m);
    View v;
    for (int j = 0; j < N; j++) { v.q[j] = s.motor_state()[ARM + j].q(); v.cmd[j] = c.motor_cmd()[ARM + j].q(); }
    for (int i = 0; i < 3; i++) {
      v.waist[i] = c.motor_cmd()[WAIST + i].q();
      v.rpy[i] = s.imu_state().rpy()[i];
      v.gyro = std::max(v.gyro, std::fabs(s.imu_state().gyroscope()[i]));
    }
    v.waist_kp = c.motor_cmd()[WAIST].kp();
    double t = now();
    v.fsm = t - tf < 3 ? fsm.load() : -1;
    v.age = t - std::min(ts, tc);
    return v;
  }
  void write(const Arms& q, const float waist[3], float weight) override {
    auto set = [&](int i, float qd, float kp, float kd) { auto& k = out.motor_cmd()[i]; k.mode(1); k.q(qd); k.dq(0); k.tau(0); k.kp(kp); k.kd(kd); };
    for (int i = 0; i < 3; i++) set(WAIST + i, waist[i], WAIST_KP, WAIST_KD);
    for (int j = 0; j < N; j++) set(ARM + j, q[j], KP[j % 7], KD[j % 7]);
    out.motor_cmd()[WEIGHT].q(weight);
    pub.Write(out);
  }
};

struct DryRobot : Robot {          // no robot: run/arms.dry holds "fsm load0 ... load13", external load in Nm
  std::string file;
  View v;
  explicit DryRobot(std::string f) : file(std::move(f)) { v.q = v.cmd = HOME; v.waist_kp = 200; v.fsm = 501; v.age = 0; }
  View read() override { return v; }
  void write(const Arms& q, const float*, float w) override {
    float load[N] = {0};
    std::ifstream f(file);
    if (f >> v.fsm) for (float& p : load) f >> p;
    for (int j = 0; j < N; j++) {
      v.cmd[j] = w * q[j] + (1 - w) * HOME[j];
      v.q[j] += 0.3f * (v.cmd[j] + load[j] / KP[j % 7] - v.q[j]);
    }
    v.waist_kp = w * WAIST_KP + (1 - w) * 200;
  }
};

struct Controller {
  enum State { OFF, TAKING, MOVING, HOLDING, BLENDING_OUT } state = OFF;
  Robot& robot;
  View v;
  Arms q = HOME, from{}, goal{};
  std::vector<Arms> path, todo;    // the waypoints; the ones still ahead, next one last
  bool lowering = false;
  float waist[3]{}, weight = 0;
  double t0 = 0, duration = 0, t_blocked = 0;
  std::string error;

  explicit Controller(Robot& r) : robot(r) {}
  const char* name() const {
    switch (state) {
      case OFF: return "off";
      case TAKING: return "taking";
      case MOVING: return lowering ? "lowering" : "raising";
      case HOLDING: return "holding";
      default: return "releasing";
    }
  }
  bool walking_mode() const { return v.fsm == 500 || v.fsm == 501; }
  void enter(State s, double t) { state = s; t0 = t; t_blocked = 0; }
  void next(double t) {
    if (todo.empty()) return enter(lowering ? BLENDING_OUT : HOLDING, t);
    from = q; goal = todo.back(); todo.pop_back();
    float d = 0;
    for (int j = 0; j < N; j++) d = std::max(d, std::fabs(goal[j] - from[j]));
    duration = std::max(0.5, d * M_PI / 2 / SPEED);
    enter(MOVING, t);
  }
  void take(double t) {
    if (v.age > 0.2) throw std::runtime_error("no data from the robot");
    if (!walking_mode()) throw std::runtime_error("robot is not in walking mode (R1+X or R1+Y), FSM " + std::to_string(v.fsm));
    if (v.gyro > 0.3) throw std::runtime_error("let the robot stand still first");
    q = v.cmd;                     // continue exactly what the motors get now, also after a restart of this program
    std::copy(v.waist, v.waist + 3, waist);
    weight = std::fabs(v.waist_kp - WAIST_KP) < 0.05 ? 1 : 0;
    error.clear();
    enter(TAKING, t);
  }
  void plan(bool lower) {          // from the waypoint nearest to where the arms are (-1: standing posture)
    auto dist = [&](const Arms& a) { float d = 0; for (int j = 0; j < N; j++) d += (a[j] - q[j]) * (a[j] - q[j]); return d; };
    int n = path.size(), at = -1;
    float best = dist(HOME);
    for (int i = 0; i < n; i++) if (dist(path[i]) < best) { best = dist(path[i]); at = i; }
    lowering = lower;
    todo.clear();
    if (lower) { todo.push_back(HOME); for (int i = 0; i < at; i++) todo.push_back(path[i]); }
    else { for (int i = n - 1; i > at; i--) todo.push_back(path[i]); if (todo.empty()) todo.push_back(path[n - 1]); }
  }
  void command(const std::string& line, double t) {
    std::istringstream in(line);
    std::string op;
    in >> op;
    if (op == "status") return;
    if (op != "raise" && op != "lower") throw std::runtime_error("unknown command " + op);
    int k = 0;
    if (!(in >> k) || k < 1 || k > 10) throw std::runtime_error("bad number of waypoints");
    std::vector<Arms> p(k);
    for (Arms& a : p)
      for (int j = 0; j < 7; j++) {
        if (!(in >> a[j]) || !std::isfinite(a[j]) || a[j] < LO[j] + 0.05 || a[j] > HI[j] - 0.05) throw std::runtime_error("bad angle for joint " + std::to_string(j));
        a[7 + j] = MIRROR[j] * a[j];
      }
    if (state == TAKING || state == BLENDING_OUT) throw std::runtime_error("busy, try again");
    if (op == "lower" && state == OFF) return;
    path = p;
    if (state == OFF) { take(t); plan(false); }
    else { plan(op == "lower"); next(t); }
  }
  void drop(const std::string& why) {
    error = why;
    state = OFF;
    weight = 0;
    robot.write(q, waist, 0);
    printf("dropped the arms: %s\n", why.c_str());
  }
  void tick(double t) {
    v = robot.read();
    if (state == OFF) { if (dynamic_cast<DryRobot*>(&robot)) robot.write(q, waist, 0); return; }
    if (v.age > 0.3) return drop("no data from the robot");
    if (v.fsm != -1 && !walking_mode()) return drop("robot left walking mode, FSM " + std::to_string(v.fsm));
    if (state == TAKING) {
      weight = std::max(weight, float(smooth((t - t0) / 2)));
      if (weight >= 0.9999f) { weight = 1; next(t); }
    } else if (state == BLENDING_OUT) {
      weight = 1 - smooth((t - t0) / 2);
      if (t - t0 >= 2) { weight = 0; state = OFF; }
    } else if (state == MOVING) {
      double u = (t - t0) / duration;
      for (int j = 0; j < N; j++) q[j] = from[j] + smooth(u) * (goal[j] - from[j]);
      float e = 0;
      int worst = 0;
      for (int j = 0; j < N; j++) if (std::fabs(v.q[j] - q[j]) > e) { e = std::fabs(v.q[j] - q[j]); worst = j; }
      if (e < BLOCKED) t_blocked = 0;
      else if (t_blocked == 0) t_blocked = t;
      else if (t - t_blocked > 0.3) {
        for (int j = 0; j < N; j++) q[j] = clamp(v.q[j], j);      // stop pushing
        enter(HOLDING, t);
        error = "something is in the way of joint " + std::to_string(worst) + ", stopped here";
        printf("%s\n", error.c_str());
      }
      if (state == MOVING && u >= 1) { if (todo.empty()) error.clear(); next(t); }
    }
    robot.write(q, waist, weight);
  }
  std::string json(bool ok, const std::string& why) const {
    std::ostringstream o;
    o.precision(4);
    o << "{\"ok\":" << (ok ? "true" : "false") << ",\"why\":\"" << why << "\",\"state\":\"" << name() << "\",\"error\":\"" << error
      << "\",\"weight\":" << weight << ",\"fsm\":" << v.fsm << ",\"age\":" << std::min(v.age, 999.0) << ",\"tilt\":[" << v.rpy[0] << "," << v.rpy[1] << "],\"pid\":" << getpid();
    auto list = [&](const char* k, const Arms& a) { o << ",\"" << k << "\":["; for (int j = 0; j < N; j++) o << (j ? "," : "") << a[j]; o << "]"; };
    list("target", q);
    list("q", v.q);
    o << "}\n";
    return o.str();
  }
};

static volatile sig_atomic_t g_term = 0;

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: armd RUN_DIR INTERFACE|--dry\n"); return 1; }
  setvbuf(stdout, nullptr, _IOLBF, 0);
  std::string dir = argv[1], sock = dir + "/arms.sock";
  int lock = open((dir + "/arms.lock").c_str(), O_CREAT | O_RDWR, 0600);
  if (flock(lock, LOCK_EX | LOCK_NB)) { fprintf(stderr, "armd is already running\n"); return 1; }
  signal(SIGHUP, SIG_IGN);
  signal(SIGINT, SIG_IGN);
  signal(SIGPIPE, SIG_IGN);
  signal(SIGTERM, [](int) { g_term = 1; });

  std::unique_ptr<Robot> robot;
  if (std::string(argv[2]) == "--dry") robot = std::make_unique<DryRobot>(dir + "/arms.dry");
  else { unitree::robot::ChannelFactory::Instance()->Init(0, argv[2]); robot = std::make_unique<RealRobot>(); }
  Controller ctl(*robot);

  unlink(sock.c_str());
  int srv = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  if (sock.size() >= sizeof(addr.sun_path)) { fprintf(stderr, "socket path too long\n"); return 1; }
  strcpy(addr.sun_path, sock.c_str());
  if (bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof addr) || listen(srv, 8)) { perror("socket"); return 1; }
  chmod(sock.c_str(), 0600);
  printf("armd ready\n");

  bool quit = false;
  for (double t_next = now(); !(quit && ctl.state == Controller::OFF);) {
    pollfd p{srv, POLLIN, 0};
    int wait = std::max(0, int(std::ceil((t_next - now()) * 1000)));
    if (poll(&p, 1, wait) > 0) {
      int c = accept(srv, nullptr, nullptr);
      timeval tv{0, 20000};        // a slow client must not hold up the control loop
      setsockopt(c, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
      setsockopt(c, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
      std::string line;
      char buf[1024];
      ssize_t n;
      while (line.find('\n') == std::string::npos && line.size() < 4096 && (n = read(c, buf, sizeof buf)) > 0) line.append(buf, n);
      if (line.find('\n') != std::string::npos) {
        line.resize(line.find('\n'));
        bool ok = true;
        std::string why;
        try {
          if (line == "quit") { if (ctl.state != Controller::OFF) throw std::runtime_error("arms are up, lower them first"); quit = true; }
          else ctl.command(line, now());
        } catch (const std::exception& e) { ok = false; why = e.what(); }
        if (line != "status") printf("%s -> %s %s\n", line.substr(0, 20).c_str(), ok ? "ok" : "refused:", why.c_str());
        std::string r = ctl.json(ok, why);
        if (write(c, r.data(), r.size()) < 0) perror("reply");
      }
      close(c);
    }
    if (g_term && !quit) {         // system shutdown or kill: put the arms down first
      quit = true;
      if (ctl.state != Controller::OFF && !ctl.path.empty()) { ctl.plan(true); ctl.next(now()); }
    }
    double t = now();
    if (t >= t_next) { ctl.tick(t); t_next = std::max(t_next + DT, t); }
  }
  unlink(sock.c_str());
  printf("armd stopped\n");
  fflush(stdout);
  _exit(0);
}
