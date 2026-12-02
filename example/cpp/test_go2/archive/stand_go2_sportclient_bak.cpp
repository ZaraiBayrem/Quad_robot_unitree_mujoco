#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <thread>

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

void HandleSignal(int)
{
    stop_requested = 1;
}

bool CheckResult(const char *action, int32_t result)
{
    if (result == 0)
    {
        return true;
    }

    std::cerr << action << " a échoué (code SDK " << result << ")\n";
    return false;
}

bool WaitFor(double seconds)
{
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(seconds);

    while (!stop_requested && Clock::now() < deadline)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    return !stop_requested;
}

bool MoveFor(unitree::robot::go2::SportClient &client,
             float vx, float vy, float yaw_rate, double seconds)
{
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(seconds);
    auto next_command = Clock::now();

    while (!stop_requested && Clock::now() < deadline)
    {
        if (!CheckResult("Move", client.Move(vx, vy, yaw_rate)))
        {
            client.StopMove();
            return false;
        }

        next_command += std::chrono::milliseconds(50);
        std::this_thread::sleep_until(next_command);
    }

    return CheckResult("StopMove", client.StopMove());
}
} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <interface-reseau>\n"
                  << "Exemple simulateur: " << argv[0] << " lo\n";
        return 1;
    }

    std::signal(SIGINT, HandleSignal);

    // Le template fourni configure le simulateur avec domain_id: 1.
    unitree::robot::ChannelFactory::Instance()->Init(1, argv[1]);

    unitree::robot::go2::SportClient client;
    client.SetTimeout(10.0f);
    client.Init();

    std::cout << "Vérifiez que la zone est dégagée et que le robot est stable.\n"
              << "Appuyez sur Entrée pour lancer la séquence, Ctrl+C pour arrêter.\n";
    std::cin.get();

    if (stop_requested)
    {
        return 0;
    }

    std::cout << "1/4 - Se mettre debout\n";
    if (!CheckResult("StandUp", client.StandUp()) || !WaitFor(5.0))
    {
        client.StopMove();
        return 1;
    }

    std::cout << "2/4 - Marcher en avant\n";
    if (!MoveFor(client, 0.15f, 0.0f, 0.0f, 2.0))
    {
        client.StopMove();
        return 1;
    }

    if (stop_requested)
    {
        client.StopMove();
        return 0;
    }

    std::cout << "3/4 - Tourner à gauche\n";
    if (!MoveFor(client, 0.0f, 0.0f, 0.25f, 1.5))
    {
        client.StopMove();
        return 1;
    }

    if (stop_requested)
    {
        client.StopMove();
        return 0;
    }

    std::cout << "4/4 - Se coucher\n";
    if (!CheckResult("StandDown", client.StandDown()) || !WaitFor(5.0))
    {
        client.StopMove();
        return 1;
    }

    std::cout << "Séquence terminée. Le robot reste dans sa posture basse.\n";
    return 0;
}