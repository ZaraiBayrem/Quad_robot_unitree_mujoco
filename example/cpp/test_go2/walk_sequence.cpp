// Go2 low-level sequence for unitree_mujoco: stand up -> walk forward -> turn left -> lie down.
// Uses only rt/lowcmd (the simulator does not provide the sport service).
// Walking is an open-loop trot: foot trajectories in the leg plane + 2-link inverse kinematics.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <unistd.h>
#include <iostream>
#include <stdint.h>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <unitree/common/thread/thread.hpp>

using namespace unitree::common;
using namespace unitree::robot;

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"

constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);

// ---- Go2 geometry / gait parameters -------------------------------------------------
constexpr double L_THIGH = 0.213;
constexpr double L_CALF = 0.213;
static double envd(const char *n, double d)
{
    const char *v = getenv(n);
    return v ? atof(v) : d;
}
static const double STAND_HEIGHT = envd("G_H", 0.30);       // body height while walking (stand pose ~0.35)
static const double GAIT_PERIOD = envd("G_T", 0.50);        // seconds per full trot cycle
static const double STEP_HEIGHT = envd("G_LIFT", 0.06);     // foot lift during swing (m)
static const double FWD_STRIDE = envd("G_STRIDE", 0.20);    // stride length for forward walking (m)
static const double TURN_STRIDE = envd("G_TURN", 0.18);     // differential stride used for turning (m)
static const double SWING_FRAC = envd("G_SWING", 0.40);     // fraction of the cycle a foot is in the air
static const double GAIT_KP = envd("G_KP", 60.0);
static const double GAIT_KD = envd("G_KD", 3.5);
static const double WALK_DIR = envd("G_DIR", 1.0);               // +1 / -1 flips walking direction

// ---- Sequence timeline (seconds) ----------------------------------------------------
constexpr double T_STAND_END = 3.0;
constexpr double T_SETTLE_END = 4.0;
constexpr double T_WALK_END = 10.0;
constexpr double T_TURN_END = 15.0;
constexpr double T_STOP_END = 16.5;
constexpr double T_LIE_END = 19.5;

static inline double clamp(double v, double lo, double hi) { return std::max(lo, std::min(v, hi)); }
static inline double lerp(double a, double b, double t) { return a + (b - a) * t; }
static inline double smoothstep(double x)
{
    x = clamp(x, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

class LowLevelSequence
{
public:
    void Init();
    bool Done() const { return done.load(); }
    void Shutdown()
    {
        // Stop the recurrent function before destroying any DDS entities.
        lowCmdWriteThreadPtr.reset();
        usleep(100000);
        lowstate_subscriber.reset();
        usleep(100000);
        lowcmd_publisher.reset();
        usleep(100000);
    }

private:
    void InitLowCmd();
    void LowStateMessageHandler(const void *message);
    void LowCmdWrite();
    static uint32_t crc32_core(uint32_t *ptr, uint32_t len);

    // Leg IK in the sagittal plane. x forward, z = height of hip above foot (positive).
    static void LegIK(double x, double z, double &thigh, double &calf);
    void SetLeg(int leg, double thigh, double calf, double kp, double kd);

private:
    // order: FR, FL, RR, RL ; each (hip, thigh, calf)
    double stand_up_joint_pos[12] = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                     0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
    double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375, 0.0473455,
                                       1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};

    double dt = 0.002;
    double elapsed = 0.0;
    double gait_phase = 0.0;  // 0..1
    double amp = 0.0;         // gait activity 0..1 (filtered)
    double stride_f = 0.0;    // filtered forward stride
    double turn_f = 0.0;      // filtered turn stride
    int printed_stage = -1;
    std::atomic<bool> done{false};

    unitree_go::msg::dds_::LowCmd_ low_cmd{};
    unitree_go::msg::dds_::LowState_ low_state{};

    ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;
    ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;
    ThreadPtr lowCmdWriteThreadPtr;
};

uint32_t LowLevelSequence::crc32_core(uint32_t *ptr, uint32_t len)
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

void LowLevelSequence::Init()
{
    InitLowCmd();
    lowcmd_publisher.reset(new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    lowcmd_publisher->InitChannel();

    lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&LowLevelSequence::LowStateMessageHandler, this, std::placeholders::_1), 1);

    lowCmdWriteThreadPtr = CreateRecurrentThreadEx("lowlevelseq", UT_CPU_ID_NONE, int(dt * 1000000), &LowLevelSequence::LowCmdWrite, this);
}

void LowLevelSequence::InitLowCmd()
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

void LowLevelSequence::LowStateMessageHandler(const void *message)
{
    low_state = *(unitree_go::msg::dds_::LowState_ *)message;
}

// Foot position (x forward, z down distance) -> thigh/calf angles (Go2 convention:
// positive thigh swings the foot backward, calf is negative).
void LowLevelSequence::LegIK(double x, double z, double &thigh, double &calf)
{
    double d = std::sqrt(x * x + z * z);
    d = clamp(d, 0.12, L_THIGH + L_CALF - 0.005);
    double cos_knee = (L_THIGH * L_THIGH + L_CALF * L_CALF - d * d) / (2.0 * L_THIGH * L_CALF);
    double knee_inner = std::acos(clamp(cos_knee, -1.0, 1.0));  // interior angle at the knee
    calf = -(M_PI - knee_inner);
    double alpha = std::atan2(-x, z);  // angle of hip->foot line from straight down (backward = +)
    thigh = alpha - calf / 2.0;        // equal link lengths -> isosceles triangle
}

void LowLevelSequence::SetLeg(int leg, double thigh, double calf, double kp, double kd)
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

void LowLevelSequence::LowCmdWrite()
{
    elapsed += dt;
    const double t = elapsed;

    int stage;
    if (t < T_STAND_END) stage = 0;
    else if (t < T_SETTLE_END) stage = 1;
    else if (t < T_WALK_END) stage = 2;
    else if (t < T_TURN_END) stage = 3;
    else if (t < T_STOP_END) stage = 4;
    else if (t < T_LIE_END) stage = 5;
    else stage = 6;

    if (stage != printed_stage)
    {
        static const char *names[] = {"1/4 - stand up", "(settling)", "2/4 - walk forward", "3/4 - turn left",
                                      "(stopping)", "4/4 - lie down", "sequence finished"};
        std::cout << names[stage] << std::endl;
        printed_stage = stage;
    }
    if (stage == 6)
    {
        done = true;
        return;
    }

    // --- stand up / lie down: same interpolation as the proven example/cpp/stand_go2.cpp ---
    if (stage == 0)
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
    else if (stage == 5)
    {
        double phase = std::tanh((t - T_STOP_END) / 1.2);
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
        // --- stages 1..4: gait generator (stage 1 and 4 have zero command -> standing) ---
        double stride_cmd = (stage == 2) ? FWD_STRIDE : 0.0;
        double turn_cmd = (stage == 3) ? TURN_STRIDE : 0.0;
        double amp_cmd = (stage == 2 || stage == 3) ? 1.0 : 0.0;

        const double a = dt / 0.4;  // first-order filter, tau = 0.4 s
        stride_f += (stride_cmd - stride_f) * a;
        turn_f += (turn_cmd - turn_f) * a;
        amp += (amp_cmd - amp) * a;

        if (amp > 0.005)
            gait_phase = std::fmod(gait_phase + dt / GAIT_PERIOD, 1.0);

        // lower the body from the stand pose height towards walking height while active
        const double stand_z = L_THIGH * std::cos(stand_up_joint_pos[1]) +
                               L_CALF * std::cos(stand_up_joint_pos[1] + stand_up_joint_pos[2]);
        const double z0 = lerp(stand_z, STAND_HEIGHT, smoothstep(amp));

        // legs: 0 FR, 1 FL, 2 RR, 3 RL. Diagonal pairs (FR+RL) and (FL+RR) move together.
        const double leg_offset[4] = {0.0, 0.5, 0.5, 0.0};  // swing windows [0,SWING) and [0.5,0.5+SWING)
        const bool leg_is_left[4] = {false, true, false, true};

        for (int leg = 0; leg < 4; leg++)
        {
            // turning left: right-side feet take longer strides, left-side feet shorter/backward
            double L = WALK_DIR * (stride_f + (leg_is_left[leg] ? -turn_f : turn_f));
            double p = std::fmod(gait_phase + leg_offset[leg], 1.0);

            double x, lift;
            if (p < SWING_FRAC)  // swing: foot moves backward->forward along a cycloid and lifts
            {
                double s = p / SWING_FRAC;
                x = -L / 2.0 + L * (s - std::sin(2.0 * M_PI * s) / (2.0 * M_PI));
                lift = STEP_HEIGHT * amp * 0.5 * (1.0 - std::cos(2.0 * M_PI * s));
            }
            else  // stance: foot slides backward relative to the body
            {
                double s = (p - SWING_FRAC) / (1.0 - SWING_FRAC);
                x = L / 2.0 - L * s;
                lift = 0.0;
            }

            double thigh, calf;
            LegIK(x, z0 - lift, thigh, calf);
            SetLeg(leg, thigh, calf, GAIT_KP, GAIT_KD);
            // keep the proven hip (abduction) angle
            low_cmd.motor_cmd()[leg * 3].q() = stand_up_joint_pos[leg * 3];
        }
    }

    low_cmd.crc() = crc32_core((uint32_t *)&low_cmd, (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    lowcmd_publisher->Write(low_cmd);
}

int main(int argc, const char **argv)
{
    // The simulator uses domain_id 1 (simulate/config.yaml), so always use 1 here.
    ChannelFactory::Instance()->Init(1, argc < 2 ? "lo" : argv[1]);

    std::cout << "Press enter to start\n";
    std::cin.get();

    LowLevelSequence seq;
    seq.Init();

    while (!seq.Done())
    {
        usleep(100000);
    }
    seq.Shutdown();
    usleep(10000);
    return 0;
}
