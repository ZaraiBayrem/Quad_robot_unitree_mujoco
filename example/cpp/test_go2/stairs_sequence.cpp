// Go2 low-level sequence for unitree_mujoco (scene.xml with stairs):
//   stand up -> walk forward 30 s (climbs the stairs when it reaches them) -> turn right 5 s
//   -> walk forward 30 s -> turn right 5 s -> walk forward 5 s -> turn right 5 s
//   -> walk backward 3 s -> lie down.
// Uses only rt/lowcmd / rt/lowstate / rt/sportmodestate (the simulator has no sport service).
// Walking is an open-loop trot (2-link IK) with heading hold from the IMU yaw.
// The simulator has no camera: "stairs found" = the pose from rt/sportmodestate shows the robot is
// heading at the stair block (STAIR_X0..STAIR_X1 in scene.xml) -> switch to a high-step climbing gait.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <unistd.h>
#include <vector>
#include <iostream>
#include <stdint.h>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <unitree/common/thread/thread.hpp>

using namespace unitree::common;
using namespace unitree::robot;

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_SPORTSTATE "rt/sportmodestate"

constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);

constexpr double L_THIGH = 0.213;
constexpr double L_CALF = 0.213;

static double envd(const char *n, double d)
{
    const char *v = getenv(n);
    return v ? atof(v) : d;
}

// ---- flat-ground gait (proven in walk_sequence.cpp) ----------------------------------
static const double STAND_HEIGHT = envd("G_H", 0.30);
static const double GAIT_PERIOD = envd("G_T", 0.50);
static const double STEP_HEIGHT = envd("G_LIFT", 0.06);
static const double FWD_STRIDE = envd("G_STRIDE", 0.20);
static const double BACK_STRIDE = envd("G_BACK_STRIDE", 0.14);
static const double TURN_STRIDE = envd("G_TURN", 0.18);
static const double SWING_FRAC = envd("G_SWING", 0.40);
static const double GAIT_KP = envd("G_KP", 60.0);
static const double GAIT_KD = envd("G_KD", 3.5);
static const double YAW_KP = envd("G_YAW_KP", 0.002);  // stride difference (m) per degree of heading error
static const double YAW_MAX = envd("G_YAW_MAX", 0.06);

// ---- stair gait -----------------------------------------------------------------------
static const double STAIR_X0 = envd("STAIR_X0", 1.1);    // first bump starts here (scene.xml)
static const double STAIR_X1 = envd("STAIR_X1", 3.66);   // end of the top step
static const double STAIR_Y = envd("STAIR_Y", 1.9);      // half width of the stairs
static const double STAIR_LOOK = envd("STAIR_LOOK", 0.45);  // look-ahead distance (m)
static const double S_H = envd("S_H", 0.32);            // body height on stairs
static const double S_LIFT = envd("S_LIFT", 0.13);      // foot lift on stairs
static const double S_STRIDE = envd("S_STRIDE", 0.20);
static const double S_T = envd("S_T", 0.80);
static const double S_SWING = envd("S_SWING", 0.40);
static const double S_KP = envd("S_KP", 70.0);
static const double S_KD = envd("S_KD", 4.0);
static const double S_DZF = envd("S_DZF", 0.0);        // front legs shortened (nose up)
static const double S_DZR = envd("S_DZR", 0.0);        // rear legs extended
static const double S_XOFF = envd("S_XOFF", 0.06);      // foot centre shifted forward on stairs
static const double TOP_Z = envd("TOP_Z", 1.0);         // base height above which we are on the top step

// ---- sequence durations (s) ------------------------------------------------------------
static const double D_WALK1 = envd("G_W1", 30.0);
static const double D_TURN = envd("G_TURN_T", 5.0);
static const double D_WALK2 = envd("G_W2", 30.0);
static const double D_WALK3 = envd("G_W3", 5.0);
static const double D_BACK = envd("G_BACKWARD_T", 3.0);

enum SegType { STAND, IDLE, WALK, TURN_R, BACK, LIE };
struct Seg
{
    const char *name;
    double dur;
    SegType type;
};

static inline double clamp(double v, double lo, double hi) { return std::max(lo, std::min(v, hi)); }
static inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
static inline double smoothstep(double x)
{
    x = clamp(x, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}
static inline double wrap180(double a)
{
    while (a > 180.0) a -= 360.0;
    while (a < -180.0) a += 360.0;
    return a;
}

class StairsSequence
{
public:
    void Init();
    bool Done() const { return done.load(); }

private:
    void InitLowCmd();
    void LowStateHandler(const void *message);
    void SportStateHandler(const void *message);
    void LowCmdWrite();
    static uint32_t crc32_core(uint32_t *ptr, uint32_t len);
    static void LegIK(double x, double z, double &thigh, double &calf);
    void SetLeg(int leg, double thigh, double calf, double kp, double kd);
    bool StairsAhead(double dir) const;
    bool EdgeAhead(double dir) const;

private:
    double stand_up_joint_pos[12] = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                     0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
    double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375, 0.0473455,
                                       1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};

    std::vector<Seg> segs;
    std::vector<double> seg_end;

    double dt = 0.002;
    double elapsed = 0.0;
    double gait_phase = 0.0;
    double amp = 0.0, stride_f = 0.0, turn_f = 0.0, sb = 0.0;  // filtered gait state
    int cur_seg = -1;
    double yaw_ref = 0.0;
    bool stair_msg = false, top_msg = false, edge_msg = false;
    std::atomic<bool> done{false};

    // state from the simulator
    volatile double yaw_deg = 0.0, px = 0.0, py = 0.0, pz = 0.0;
    volatile bool pose_ok = false;

    unitree_go::msg::dds_::LowCmd_ low_cmd{};
    ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;
    ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;
    ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> sport_subscriber;
    ThreadPtr lowCmdWriteThreadPtr;
};

uint32_t StairsSequence::crc32_core(uint32_t *ptr, uint32_t len)
{
    unsigned int xbit = 0;
    unsigned int data = 0;
    unsigned int CRC32 = 0xFFFFFFFF;
    const unsigned int dwPolynomial = 0x04c11db7;
    for (unsigned int i = 0; i < len; i++)
    {
        xbit = 1 << 31;
        data = ptr[i];
        for (unsigned int bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
            {
                CRC32 <<= 1;
            }
            if (data & xbit)
                CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }
    return CRC32;
}

void StairsSequence::Init()
{
    segs = {{"1/9 - stand up", 3.0, STAND},
            {"(settling)", 1.0, IDLE},
            {"2/9 - walk forward (climb stairs if found)", D_WALK1, WALK},
            {"3/9 - turn right", D_TURN, TURN_R},
            {"4/9 - walk forward", D_WALK2, WALK},
            {"5/9 - turn right", D_TURN, TURN_R},
            {"6/9 - walk forward", D_WALK3, WALK},
            {"7/9 - turn right", D_TURN, TURN_R},
            {"8/9 - walk backward", D_BACK, BACK},
            {"(stopping)", 1.5, IDLE},
            {"9/9 - lie down", 3.0, LIE}};
    double t = 0;
    for (auto &s : segs)
    {
        t += s.dur;
        seg_end.push_back(t);
    }

    InitLowCmd();
    lowcmd_publisher.reset(new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    lowcmd_publisher->InitChannel();
    lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&StairsSequence::LowStateHandler, this, std::placeholders::_1), 1);
    sport_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>(TOPIC_SPORTSTATE));
    sport_subscriber->InitChannel(std::bind(&StairsSequence::SportStateHandler, this, std::placeholders::_1), 1);

    lowCmdWriteThreadPtr = CreateRecurrentThreadEx("stairseq", UT_CPU_ID_NONE, int(dt * 1000000), &StairsSequence::LowCmdWrite, this);
}

void StairsSequence::InitLowCmd()
{
    low_cmd.head()[0] = 0xFE;
    low_cmd.head()[1] = 0xEF;
    low_cmd.level_flag() = 0xFF;
    low_cmd.gpio() = 0;
    for (int i = 0; i < 20; i++)
    {
        low_cmd.motor_cmd()[i].mode() = (0x01);
        low_cmd.motor_cmd()[i].q() = (PosStopF);
        low_cmd.motor_cmd()[i].kp() = (0);
        low_cmd.motor_cmd()[i].dq() = (VelStopF);
        low_cmd.motor_cmd()[i].kd() = (0);
        low_cmd.motor_cmd()[i].tau() = (0);
    }
}

void StairsSequence::LowStateHandler(const void *message)
{
    auto *s = (const unitree_go::msg::dds_::LowState_ *)message;
    double w = s->imu_state().quaternion()[0], x = s->imu_state().quaternion()[1];
    double y = s->imu_state().quaternion()[2], z = s->imu_state().quaternion()[3];
    yaw_deg = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * 180.0 / M_PI;
}

void StairsSequence::SportStateHandler(const void *message)
{
    auto *s = (const unitree_go::msg::dds_::SportModeState_ *)message;
    px = s->position()[0];
    py = s->position()[1];
    pz = s->position()[2];
    pose_ok = true;
}

// Is the stair block in front of (dir=+1) / behind (dir=-1) the robot, or is the robot on it?
bool StairsSequence::StairsAhead(double dir) const
{
    if (!pose_ok) return false;
    double yr = yaw_deg * M_PI / 180.0;
    double ax = px + dir * STAIR_LOOK * std::cos(yr), ay = py + dir * STAIR_LOOK * std::sin(yr);
    auto inside = [](double x, double y) { return x > STAIR_X0 && x < STAIR_X1 && std::fabs(y) < STAIR_Y; };
    return inside(ax, ay) || inside(px, py);
}

// On the top step and about to step off the edge?
bool StairsSequence::EdgeAhead(double dir) const
{
    if (!pose_ok || pz < TOP_Z) return false;
    double yr = yaw_deg * M_PI / 180.0;
    double ax = px + dir * 0.3 * std::cos(yr), ay = py + dir * 0.3 * std::sin(yr);
    return !(ax > 3.2 && ax < STAIR_X1 - 0.08 && std::fabs(ay) < STAIR_Y - 0.1);
}

void StairsSequence::LegIK(double x, double z, double &thigh, double &calf)
{
    double d = std::sqrt(x * x + z * z);
    d = clamp(d, 0.12, L_THIGH + L_CALF - 0.005);
    double cos_knee = (L_THIGH * L_THIGH + L_CALF * L_CALF - d * d) / (2.0 * L_THIGH * L_CALF);
    double knee_inner = std::acos(clamp(cos_knee, -1.0, 1.0));
    calf = -(M_PI - knee_inner);
    double alpha = std::atan2(-x, z);
    thigh = alpha - calf / 2.0;
}

void StairsSequence::SetLeg(int leg, double thigh, double calf, double kp, double kd)
{
    int base = leg * 3;
    low_cmd.motor_cmd()[base + 1].q() = thigh;
    low_cmd.motor_cmd()[base + 2].q() = calf;
    for (int j = 0; j < 3; j++)
    {
        low_cmd.motor_cmd()[base + j].dq() = 0;
        low_cmd.motor_cmd()[base + j].kp() = kp;
        low_cmd.motor_cmd()[base + j].kd() = kd;
        low_cmd.motor_cmd()[base + j].tau() = 0;
    }
}

void StairsSequence::LowCmdWrite()
{
    elapsed += dt;
    const double t = elapsed;

    int seg = 0;
    while (seg < (int)segs.size() && t >= seg_end[seg]) seg++;
    if (seg >= (int)segs.size())
    {
        if (!done)
            std::cout << "sequence finished" << std::endl;
        done = true;
        return;
    }
    const double seg_t0 = seg == 0 ? 0.0 : seg_end[seg - 1];
    if (seg != cur_seg)
    {
        cur_seg = seg;
        yaw_ref = yaw_deg;
        stair_msg = top_msg = edge_msg = false;
        std::cout << segs[seg].name << std::endl;
    }
    const SegType type = segs[seg].type;

    if (type == STAND)
    {
        double phase = std::tanh(t / 1.2);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = phase * stand_up_joint_pos[i] + (1 - phase) * stand_down_joint_pos[i];
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = phase * 50.0 + (1 - phase) * 20.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
    }
    else if (type == LIE)
    {
        double phase = std::tanh((t - seg_t0) / 1.2);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = phase * stand_down_joint_pos[i] + (1 - phase) * stand_up_joint_pos[i];
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
    }
    else
    {
        double stride_cmd = 0.0, turn_cmd = 0.0, amp_cmd = 0.0, sb_cmd = 0.0;
        if (type == WALK || type == BACK)
        {
            const double dir = (type == WALK) ? 1.0 : -1.0;
            stride_cmd = dir * (type == WALK ? FWD_STRIDE : BACK_STRIDE);
            amp_cmd = 1.0;
            if (type == WALK && StairsAhead(dir))
            {
                sb_cmd = 1.0;
                stride_cmd = S_STRIDE;
                if (!stair_msg)
                {
                    std::cout << "  stairs found -> climbing gait (x=" << px << ")" << std::endl;
                    stair_msg = true;
                }
            }
            if (pose_ok && pz > TOP_Z && !top_msg)
            {
                std::cout << "  reached the top step (z=" << pz << ")" << std::endl;
                top_msg = true;
            }
            if (EdgeAhead(dir))
            {
                stride_cmd = 0.0;
                amp_cmd = 0.0;
                if (!edge_msg)
                {
                    std::cout << "  edge of the top step ahead -> stop" << std::endl;
                    edge_msg = true;
                }
            }
            // heading hold (positive error -> turn left)
            double err = wrap180(yaw_ref - yaw_deg);
            turn_cmd = clamp(YAW_KP * err, -YAW_MAX, YAW_MAX);
        }
        else if (type == TURN_R)
        {
            turn_cmd = -TURN_STRIDE;
            amp_cmd = 1.0;
        }

        const double a = dt / 0.4;
        stride_f += (stride_cmd - stride_f) * a;
        turn_f += (turn_cmd - turn_f) * a;
        amp += (amp_cmd - amp) * a;
        sb += (sb_cmd - sb) * (dt / 0.3);

        const double period = lerp(GAIT_PERIOD, S_T, sb);
        const double swing_frac = lerp(SWING_FRAC, S_SWING, sb);
        const double lift_max = lerp(STEP_HEIGHT, S_LIFT, sb);
        const double kp = lerp(GAIT_KP, S_KP, sb), kd = lerp(GAIT_KD, S_KD, sb);

        if (amp > 0.005)
            gait_phase = std::fmod(gait_phase + dt / period, 1.0);

        const double stand_z = L_THIGH * std::cos(stand_up_joint_pos[1]) +
                               L_CALF * std::cos(stand_up_joint_pos[1] + stand_up_joint_pos[2]);
        const double z_walk = lerp(STAND_HEIGHT, S_H, sb);
        const double z0 = lerp(stand_z, z_walk, smoothstep(amp));

        const double leg_offset[4] = {0.0, 0.5, 0.5, 0.0};
        const bool leg_is_left[4] = {false, true, false, true};
        const bool leg_is_front[4] = {true, true, false, false};

        for (int leg = 0; leg < 4; leg++)
        {
            double L = stride_f + (leg_is_left[leg] ? -turn_f : turn_f);
            double p = std::fmod(gait_phase + leg_offset[leg], 1.0);
            double x, lift;
            if (p < swing_frac)
            {
                double s = p / swing_frac;
                double xs_flat = s - std::sin(2.0 * M_PI * s) / (2.0 * M_PI);
                double xs_stair = smoothstep((s - 0.2) / 0.8);  // go up first, then forward
                x = -L / 2.0 + L * lerp(xs_flat, xs_stair, sb);
                double lift_flat = 0.5 * (1.0 - std::cos(2.0 * M_PI * s));
                double lift_stair = std::sin(M_PI * std::pow(s, 0.6));  // peak at ~30 % of the swing
                lift = lift_max * amp * lerp(lift_flat, lift_stair, sb);
            }
            else
            {
                double s = (p - swing_frac) / (1.0 - swing_frac);
                x = L / 2.0 - L * s;
                lift = 0.0;
            }
            double zl = z0 + sb * (leg_is_front[leg] ? -S_DZF : S_DZR);
            double thigh, calf;
            LegIK(x + sb * S_XOFF, zl - lift, thigh, calf);
            SetLeg(leg, thigh, calf, kp, kd);
            low_cmd.motor_cmd()[leg * 3].q() = stand_up_joint_pos[leg * 3];
        }
    }

    low_cmd.crc() = crc32_core((uint32_t *)&low_cmd, (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    lowcmd_publisher->Write(low_cmd);
}

int main(int argc, const char **argv)
{
    ChannelFactory::Instance()->Init(1, argc < 2 ? "lo" : argv[1]);

    std::cout << "Press enter to start\n";
    std::cin.get();

    StairsSequence seq;
    seq.Init();
    while (!seq.Done())
        usleep(100000);
    usleep(200000);
    // Exit without running DDS destructors (CycloneDDS asserts while the control thread is still alive).
    std::cout.flush();
    _exit(0);
}
