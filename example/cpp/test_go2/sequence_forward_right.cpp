// Four repetitions of the Go2 low-level sequence:
// stand up -> walk forward -> turn right -> lie down.
// Uses only rt/lowcmd (the simulator does not provide the sport service).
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
#include <unitree/common/thread/thread.hpp>

using namespace unitree::common;
using namespace unitree::robot;

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"

constexpr double PosStopF = 2.146E+9;
constexpr double VelStopF = 16000.0;
constexpr int REPEAT_COUNT = 4;

constexpr double L_THIGH = 0.213;
constexpr double L_CALF = 0.213;

static double envd(const char *name, double default_value)
{
    const char *value = getenv(name);
    return value ? atof(value) : default_value;
}

static const double STAND_HEIGHT = envd("G_H", 0.30);
static const double GAIT_PERIOD = envd("G_T", 0.50);
static const double STEP_HEIGHT = envd("G_LIFT", 0.06);
static const double FWD_STRIDE = envd("G_STRIDE", 0.20);
static const double TURN_STRIDE = envd("G_TURN", 0.18);
static const double SWING_FRAC = envd("G_SWING", 0.40);
static const double GAIT_KP = envd("G_KP", 60.0);
static const double GAIT_KD = envd("G_KD", 3.5);
static const double WALK_DIR = envd("G_DIR", 1.0);

constexpr double T_STAND_END = 3.0;
constexpr double T_SETTLE_END = 4.0;
constexpr double T_WALK_END = 10.0;
constexpr double T_TURN_END = 15.0;
constexpr double T_STOP_END = 16.5;
constexpr double T_LIE_END = 19.5;

static inline double clamp(double v, double lo, double hi)
{
    return std::max(lo, std::min(v, hi));
}

static inline double lerp(double a, double b, double t)
{
    return a + (b - a) * t;
}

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
    static void LegIK(double x, double z, double &thigh, double &calf);
    void SetLeg(int leg, double thigh, double calf, double kp, double kd);

    double stand_up_joint_pos[12] = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                     0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
    double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375,
                                       0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};

    double dt = 0.002;
    double elapsed = 0.0;
    double gait_phase = 0.0;
    double amp = 0.0;
    double stride_f = 0.0;
    double turn_f = 0.0;
    int printed_stage = -1;
    int printed_cycle = -1;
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
    lowstate_subscriber->InitChannel(
        std::bind(&LowLevelSequence::LowStateMessageHandler, this, std::placeholders::_1), 1);

    lowCmdWriteThreadPtr = CreateRecurrentThreadEx(
        "sequence_forward_right", UT_CPU_ID_NONE, int(dt * 1000000),
        &LowLevelSequence::LowCmdWrite, this);
}

void LowLevelSequence::InitLowCmd()
{
    low_cmd.head()[0] = 0xFE;
    low_cmd.head()[1] = 0xEF;
    low_cmd.level_flag() = 0xFF;
    low_cmd.gpio() = 0;

    for (int i = 0; i < 20; i++)
    {
        low_cmd.motor_cmd()[i].mode() = 0x01;
        low_cmd.motor_cmd()[i].q() = PosStopF;
        low_cmd.motor_cmd()[i].kp() = 0;
        low_cmd.motor_cmd()[i].dq() = VelStopF;
        low_cmd.motor_cmd()[i].kd() = 0;
        low_cmd.motor_cmd()[i].tau() = 0;
    }
}

void LowLevelSequence::LowStateMessageHandler(const void *message)
{
    low_state = *(unitree_go::msg::dds_::LowState_ *)message;
}

void LowLevelSequence::LegIK(double x, double z, double &thigh, double &calf)
{
    double d = std::sqrt(x * x + z * z);
    d = clamp(d, 0.12, L_THIGH + L_CALF - 0.005);
    double cos_knee = (L_THIGH * L_THIGH + L_CALF * L_CALF - d * d) /
                       (2.0 * L_THIGH * L_CALF);
    double knee_inner = std::acos(clamp(cos_knee, -1.0, 1.0));
    calf = -(M_PI - knee_inner);
    double alpha = std::atan2(-x, z);
    thigh = alpha - calf / 2.0;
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

    if (elapsed >= REPEAT_COUNT * T_LIE_END)
    {
        if (!done.exchange(true))
        {
            std::cout << "sequence finished (4/4)" << std::endl;
        }
        return;
    }

    int cycle = static_cast<int>(elapsed / T_LIE_END);
    double t = elapsed - cycle * T_LIE_END;

    int stage;
    if (t < T_STAND_END) stage = 0;
    else if (t < T_SETTLE_END) stage = 1;
    else if (t < T_WALK_END) stage = 2;
    else if (t < T_TURN_END) stage = 3;
    else if (t < T_STOP_END) stage = 4;
    else stage = 5;

    if (stage != printed_stage || cycle != printed_cycle)
    {
        static const char *names[] = {
            " - stand up", " - settling", " - walk forward",
            " - turn right", " - stopping", " - lie down"};
        std::cout << cycle + 1 << "/" << REPEAT_COUNT << names[stage] << std::endl;
        printed_stage = stage;
        printed_cycle = cycle;
    }

    if (stage == 0)
    {
        double phase = std::tanh(t / 1.2);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = phase * stand_up_joint_pos[i] +
                                         (1.0 - phase) * stand_down_joint_pos[i];
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = phase * 50.0 + (1.0 - phase) * 20.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
    }
    else if (stage == 5)
    {
        double phase = std::tanh((t - T_STOP_END) / 1.2);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = phase * stand_down_joint_pos[i] +
                                         (1.0 - phase) * stand_up_joint_pos[i];
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
    }
    else
    {
        double stride_cmd = (stage == 2) ? FWD_STRIDE : 0.0;
        double turn_cmd = (stage == 3) ? TURN_STRIDE : 0.0;
        double amp_cmd = (stage == 2 || stage == 3) ? 1.0 : 0.0;

        const double a = dt / 0.4;
        stride_f += (stride_cmd - stride_f) * a;
        turn_f += (turn_cmd - turn_f) * a;
        amp += (amp_cmd - amp) * a;

        if (amp > 0.005)
            gait_phase = std::fmod(gait_phase + dt / GAIT_PERIOD, 1.0);

        const double stand_z = L_THIGH * std::cos(stand_up_joint_pos[1]) +
                               L_CALF * std::cos(stand_up_joint_pos[1] + stand_up_joint_pos[2]);
        const double z0 = lerp(stand_z, STAND_HEIGHT, smoothstep(amp));

        const double leg_offset[4] = {0.0, 0.5, 0.5, 0.0};
        const bool leg_is_left[4] = {false, true, false, true};

        for (int leg = 0; leg < 4; leg++)
        {
            double L = WALK_DIR * (stride_f + (leg_is_left[leg] ? turn_f : -turn_f));
            double p = std::fmod(gait_phase + leg_offset[leg], 1.0);

            double x, lift;
            if (p < SWING_FRAC)
            {
                double s = p / SWING_FRAC;
                x = -L / 2.0 + L * (s - std::sin(2.0 * M_PI * s) / (2.0 * M_PI));
                lift = STEP_HEIGHT * amp * 0.5 * (1.0 - std::cos(2.0 * M_PI * s));
            }
            else
            {
                double s = (p - SWING_FRAC) / (1.0 - SWING_FRAC);
                x = L / 2.0 - L * s;
                lift = 0.0;
            }

            double thigh, calf;
            LegIK(x, z0 - lift, thigh, calf);
            SetLeg(leg, thigh, calf, GAIT_KP, GAIT_KD);
            low_cmd.motor_cmd()[leg * 3].q() = stand_up_joint_pos[leg * 3];
        }
    }

    low_cmd.crc() = crc32_core((uint32_t *)&low_cmd,
                               (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    lowcmd_publisher->Write(low_cmd);
}

int main(int argc, const char **argv)
{
    ChannelFactory::Instance()->Init(1, argc < 2 ? "lo" : argv[1]);

    std::cout << "Sequence: 4 x (forward, turn right)" << std::endl;
    std::cout << "Press enter to start" << std::endl;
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
