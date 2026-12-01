// Kinova application as a state machine (see include/StateMachine.hpp and panel/PROTOCOL.md).
//
//   liralab_state_machine [port] [urdf]
//   default port 5026, default URDF the ESAOTE probe + F/T sensor one.

#include "KinovaLiralab.hpp"
#include <TerminationHandler.hpp>
#include <StateMachine.hpp>

#include <atomic>
#include <cstdlib>
#include <memory>
#include <string>

int main(int argc, char** argv)
{
    uint16_t port = argc > 1 ? static_cast<uint16_t>(std::stoi(argv[1])) : 5026;
    std::string urdf = argc > 2 ? argv[2]
                                : "/home/legion/ROS/kinova_ws/src/liralab_kinova/urdf/gen3_ESAOTE_FTSense.urdf";

    // Ctrl-C: the state machine leaves its state (robot thread stopped, files closed) and ends.
    // Before the state machine exists (e.g. while connecting to the robot) nothing is running: quit at once.
    static std::atomic<KinovaLiralab::StateMachine*> machinePtr{nullptr};
    TerminationHandler t;
    TerminationHandler::RegisterCallback([]() {
        if (auto m = machinePtr.load()) m->RequestExit();
        else std::_Exit(130);
    });

    std::cout << "Connecting to the Kinova..." << std::endl;
    auto robot = std::make_unique<KinovaLiralab::Robot>(urdf);
    KinovaLiralab::CommandServer server(port);
    KinovaLiralab::StateMachine machine(robot.get(), &server);
    machinePtr = &machine;

    machine.Run();
    machinePtr = nullptr;
    server.Close();
    return 0;
}
