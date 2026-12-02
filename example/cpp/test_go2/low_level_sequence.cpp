#include <iostream>
#include <stdio.h>
#include <stdint.h>
#include <math.h>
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

static inline double clamp(double v, double lo, double hi)
{
    return std::max(lo, std::min(v, hi));
}

static inline double lerp(double a, double b, double t)
{
    return a + (b - a) * t;
}

static inline double smoothstep(double edge0, double edge1, double x)
{
    x = clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

class LowLevelSequence
{
public:
    void Init();

private:
    void InitLowCmd();
    void LowStateMessageHandler(const void *message);
    void LowCmdWrite();
    uint32_t crc32_core(uint32_t *ptr, uint32_t len);

private:
    double stand_up_joint_pos[12] = {0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763,
                                     0.00571868, 0.608813, -1.21763, -0.00571868, 0.608813, -1.21763};
    double stand_down_joint_pos[12] = {0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375, 0.0473455,
                                       1.22187, -2.44375, -0.0473455, 1.22187, -2.44375};

    double dt = 0.002;
    double elapsed = 0.0;
    int state = 0;
    int printed_state = -1;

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

void LowLevelSequence::LowCmdWrite()
{
    elapsed += dt;

    double t = elapsed;

    if (state != printed_state)
    {
        static const char *names[] = {"1/4 - standing up", "2/4 - move forward", "3/4 - turn left", "4/4 - lying down"};
        std::cout << names[state] << std::endl;
        printed_state = state;
    }

    if (state == 0)
    {
        double alpha = smoothstep(0.0, 3.0, t);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = lerp(stand_down_joint_pos[i], stand_up_joint_pos[i], alpha);
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
        if (t > 3.0)
        {
            state = 1;
            elapsed = 0.0;
        }
    }
    else if (state == 1)
    {
        double phase = smoothstep(0.0, 2.0, t);
        for (int i = 0; i < 12; i++)
        {
            double offset = 0.0;
            if (i < 3 || (i >= 6 && i < 9))
            {
                offset = 0.08 * sin(phase * 2.0 * M_PI);
            }
            low_cmd.motor_cmd()[i].q() = stand_up_joint_pos[i] + offset;
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
        if (t > 2.0)
        {
            state = 2;
            elapsed = 0.0;
        }
    }
    else if (state == 2)
    {
        double phase = smoothstep(0.0, 2.0, t);
        for (int i = 0; i < 12; i++)
        {
            double offset = 0.0;
            if (i < 3 || (i >= 6 && i < 9))
            {
                offset = 0.12 * sin(phase * 2.0 * M_PI);
            }
            low_cmd.motor_cmd()[i].q() = stand_up_joint_pos[i] + offset * ((i % 3 == 0) ? -1.0 : 1.0);
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
        if (t > 2.0)
        {
            state = 3;
            elapsed = 0.0;
        }
    }
    else if (state == 3)
    {
        double alpha = smoothstep(0.0, 3.0, t);
        for (int i = 0; i < 12; i++)
        {
            low_cmd.motor_cmd()[i].q() = lerp(stand_up_joint_pos[i], stand_down_joint_pos[i], alpha);
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 50.0;
            low_cmd.motor_cmd()[i].kd() = 3.5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
        if (t > 3.0)
        {
            std::cout << "sequence finished\n";
            exit(0);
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

    while (1)
    {
        sleep(10);
    }

    return 0;
}
