#pragma once
// State machine of the Kinova application, driven by text commands on a CommandServer.
//
//                 REGISTER <name>                      FORCE
//   REGISTER_EPISODE <──────────────── START ────────────────> Z_FORCE_CONTROL
//          │                         ▲     ▲                   │        ▲
//          └── QUIT / STOP_RECORD ───┘     └────── QUIT ───────┤        │ RESUME
//                                          ▲                   ▼        │
//                                          └────── QUIT ────── RECOVERY ┘
//
// QUIT (or the client disconnecting) always goes back to START, with the robot thread stopped and the
// recorder / force sensor closed. EXIT (or Ctrl-C) ends the program from any state.
//
// Protocol: one line per message, see panel/PROTOCOL.md.
//   client -> C++ : REGISTER <name> | FORCE | RECORD [samples] | STOP_RECORD | RUN | TARGET x;y;z;fz
//                   | TARE | RECOVERY | RESUME | QUIT | EXIT
//   C++ -> client : STATE <name> | ROBOT <12 pose values>;[fx;fy;fz;] | INFO <text> | ERROR <text>
//   (during hand guidance the pose is also sent every 200 ms, without forces)
//
// Include this header in one translation unit only (like DatasetRecorder.hpp and zForceControl.hpp).

#include <KinovaLiralab.hpp>
#include <ftSenseHandler.hpp>
#include <zForceControl.hpp>
#include <DatasetRecorder.hpp>
#include <CommandServer.hpp>

#include <atomic>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace KinovaLiralab
{
    enum class State { START, REGISTER_EPISODE, Z_FORCE_CONTROL, RECOVERY, EXIT };

    inline const char* ToString(State s)
    {
        switch (s)
        {
            case State::START:            return "START";
            case State::REGISTER_EPISODE: return "REGISTER_EPISODE";
            case State::Z_FORCE_CONTROL:  return "Z_FORCE_CONTROL";
            case State::RECOVERY:         return "RECOVERY";
            case State::EXIT:             return "EXIT";
        }
        return "?";
    }

    class StateMachine
    {
    public:
        StateMachine(Robot* robot, CommandServer* server) : _robot{robot}, _server{server} {}

        // Runs until EXIT or RequestExit().
        void Run()
        {
            State state = State::START;
            while (state != State::EXIT)
            {
                _state = state;
                std::cout << "\n========== STATE " << ToString(state) << " ==========" << std::endl;
                _server->Send(std::string("STATE ") + ToString(state));

                State next = State::START;
                try
                {
                    switch (state)
                    {
                        case State::START:            next = RunStart(); break;
                        case State::REGISTER_EPISODE: next = RunRegisterEpisode(); break;
                        case State::Z_FORCE_CONTROL:  next = RunZForceControl(); break;
                        case State::RECOVERY:         next = RunRecovery(); break;
                        case State::EXIT:             break;
                    }
                }
                catch (const std::exception& e) { Error(std::string("exception in ") + ToString(state) + ": " + e.what()); }
                catch (...)                     { Error(std::string("unknown exception in ") + ToString(state)); }

                if (_exitRequested) next = State::EXIT;
                // Back to START (or out): everything of the previous block is stopped and closed.
                if (next == State::START || next == State::EXIT) Leave();
                state = next;
            }
            _server->Send("STATE EXIT");
            std::cout << "State machine stopped." << std::endl;
        }

        // Safe from a signal handler: only sets a flag, checked at least every 100 ms.
        void RequestExit() { _exitRequested = true; }

    private:
        // ------------------------------------------------------------------ START
        State RunStart()
        {
            Info("Waiting: REGISTER <dataset name> | FORCE | EXIT");
            while (true)
            {
                auto [cmd, arg] = Split(WaitCommand());
                if (cmd == "EXIT") return State::EXIT;
                if (cmd == "REGISTER")
                {
                    if (arg.empty()) { Error("REGISTER needs a dataset name"); continue; }
                    _datasetName = arg;
                    return State::REGISTER_EPISODE;
                }
                if (cmd == "FORCE") return State::Z_FORCE_CONTROL;
                if (cmd == "CONNECTED") { _server->Send("STATE START"); continue; }
                if (cmd == "QUIT" || cmd == "DISCONNECTED") continue;
                Error("unknown command in START: " + cmd);
            }
        }

        // ------------------------------------------------------- REGISTER_EPISODE
        // Former "REGISTER NEW EPISODES" block of main.cpp: hand guidance + DatasetRecorder.
        State RunRegisterEpisode()
        {
            Info("Opening dataset '" + _datasetName + "' (camera + force sensor)");
            _recorder = std::make_unique<DatasetRecorder>(_datasetName, _robot);
            _robot->StartHandGuidance();
            Info("Hand guidance on. RECORD [samples] to start recording, STOP_RECORD to save, QUIT to leave");

            while (true)
            {
                auto [cmd, arg] = Split(WaitCommand(true));
                if (cmd == "EXIT") return State::EXIT;
                if (IsQuit(cmd)) return State::START;
                if (cmd == "RECORD")
                {
                    if (_recording) { Error("already recording"); continue; }
                    int samples = DEFAULT_SAMPLES;
                    if (!arg.empty())
                    {
                        try { samples = std::stoi(arg); }
                        catch (...) { Error("RECORD: '" + arg + "' is not a number"); continue; }
                    }
                    _recorder->StartRecord(samples);
                    _recording = true;
                    Info("Recording " + (samples > 0 ? std::to_string(samples) + " samples" : std::string("until STOP_RECORD")));
                    continue;
                }
                if (cmd == "STOP_RECORD")
                {
                    if (!_recording) { Error("not recording"); continue; }
                    _recorder->StopRecord();   // writes the CSV
                    _recording = false;
                    Info("Episode saved in '" + _datasetName + "'");
                    return State::START;
                }
                Error("unknown command in REGISTER_EPISODE: " + cmd);
            }
        }

        // -------------------------------------------------------- Z_FORCE_CONTROL
        // Former "Z FORCE CONTROL" block of main.cpp. Coming from START it does the set-up (hand guidance,
        // RUN, torque control, force sensor); coming back from RECOVERY it goes straight to the loop.
        State RunZForceControl()
        {
            if (!_zForce)
            {
                _robot->StartHandGuidance();
                Info("Hand guidance on: position the probe on the belly, then RUN");
                while (true)
                {
                    auto [cmd, arg] = Split(WaitCommand(true));
                    if (cmd == "EXIT") return State::EXIT;
                    if (IsQuit(cmd)) return State::START;
                    if (cmd == "RUN") break;
                    Error("unknown command in Z_FORCE_CONTROL (waiting for RUN): " + cmd);
                }

                // Initial pose, so the client can express its targets from here
                std::this_thread::sleep_for(std::chrono::milliseconds(1000));
                SendRobotState(_robot->GetRobotState(), nullptr);

                _robot->StopApp();
                _robot->TorqueControl();
                Info("Torque control: settling for 3 s");
                for (int i = 0; i < 30 && !_exitRequested; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if (_exitRequested) return State::EXIT;
                _robot->StopApp();

                _forceSensor = std::make_unique<CanDevice>();
                _zForce = std::make_unique<ZForceControl>(_robot, _forceSensor.get());  // opens CAN, compensation, tare
                _robot->TorqueControl();
                _setTare = true;
                Info("Force control ready: one ROBOT line is sent for every command (TARGET x;y;z;fz | TARE | RECOVERY | QUIT)");
            }

            double wrench[6] = {0, 0, 0, 0, 0, 0};
            while (true)
            {
                if (_setTare) { _setTare = false; _forceSensor->SetTare(); }

                RobotState state = _robot->GetRobotState();
                _forceSensor->ReceiveAllForceAndTorque();
                _forceSensor->GetWrenchCompensated(wrench, state);

                if (NeedsRecovery(state, wrench)) return State::RECOVERY;

                SendRobotState(state, wrench);

                auto [cmd, arg] = Split(WaitCommand());
                if (cmd == "EXIT") return State::EXIT;
                if (IsQuit(cmd)) return State::START;
                if (cmd == "RECOVERY") return State::RECOVERY;
                if (cmd == "TARE") { _setTare = true; continue; }
                if (cmd == "TARGET")
                {
                    double x, y, z, fz;
                    if (!ParseTarget(arg, x, y, z, fz)) { Error("TARGET needs x;y;z;fz, got: " + arg); continue; }
                    _zForce->RunControlHybrid(x, y, fz);   // z comes from the force PID
                    continue;
                }
                Error("unknown command in Z_FORCE_CONTROL: " + cmd);
            }
        }

        // Automatic switch to RECOVERY. TODO: define the conditions (e.g. |Fz| over a limit, contact lost,
        // tip close to the safety box). For now RECOVERY is entered only with the RECOVERY command.
        bool NeedsRecovery(const RobotState& /*state*/, const double* /*wrench*/) { return false; }

        // ---------------------------------------------------------------- RECOVERY
        // TODO: recovery strategy. For now the torque control keeps the last equilibrium pose (the robot holds
        // its position) until RESUME or QUIT.
        State RunRecovery()
        {
            Info("RECOVERY (not implemented yet): holding position. RESUME to go back to force control, QUIT to stop");
            while (true)
            {
                auto [cmd, arg] = Split(WaitCommand());
                if (cmd == "EXIT") return State::EXIT;
                if (IsQuit(cmd)) return State::START;
                if (cmd == "RESUME") return _zForce ? State::Z_FORCE_CONTROL : State::START;
                Error("unknown command in RECOVERY: " + cmd);
            }
        }

        // ------------------------------------------------------------------ helpers
        // Stops whatever the previous block left running. Safe to call more than once.
        void Leave()
        {
            if (_recorder)
            {
                if (_recording) { _recorder->StopRecord(); Info("Recording stopped, partial episode saved"); }
                _recording = false;
                _recorder.reset();
            }
            _robot->StopApp();
            _zForce.reset();
            _forceSensor.reset();
            _setTare = false;
        }

        // Blocks until a command arrives; returns "EXIT" if an exit was requested meanwhile.
        // streamPose: while waiting, send the tool pose (ROBOT, 12 values) every 200 ms. Used during hand
        // guidance, when the robot thread is running and the pose is up to date.
        std::string WaitCommand(bool streamPose = false)
        {
            auto lastPose = std::chrono::steady_clock::now();
            while (!_exitRequested)
            {
                auto line = _server->Pop(std::chrono::milliseconds(100));
                if (line)
                {
                    std::cout << "<<< " << *line << std::endl;
                    return *line;
                }
                if (streamPose && std::chrono::steady_clock::now() - lastPose > std::chrono::milliseconds(200))
                {
                    SendRobotState(_robot->GetRobotState(), nullptr);
                    lastPose = std::chrono::steady_clock::now();
                }
            }
            return "EXIT";
        }

        static bool IsQuit(const std::string& cmd) { return cmd == "QUIT" || cmd == "DISCONNECTED"; }

        static std::pair<std::string, std::string> Split(const std::string& line)
        {
            size_t sp = line.find(' ');
            if (sp == std::string::npos) return {line, ""};
            size_t start = line.find_first_not_of(' ', sp);
            return {line.substr(0, sp), start == std::string::npos ? "" : line.substr(start)};
        }

        static bool ParseTarget(const std::string& arg, double& x, double& y, double& z, double& fz)
        {
            std::vector<double> v;
            std::stringstream ss(arg);
            std::string token;
            try
            {
                while (std::getline(ss, token, ';'))
                    if (!token.empty()) v.push_back(std::stod(token));
            }
            catch (...) { return false; }
            if (v.size() != 4) return false;
            x = v[0]; y = v[1]; z = v[2]; fz = v[3];
            return true;
        }

        // ROBOT <x;y;z;r11;...;r33;>[fx;fy;fz;]  (same values and order as SocketLiralab::WriteRobotState)
        void SendRobotState(const RobotState& state, const double* wrench)
        {
            std::string msg = "ROBOT ";
            for (float f : state._eePose) { msg += std::to_string(f); msg += ';'; }
            if (wrench)
                for (int i = 0; i < 3; i++) { msg += std::to_string(wrench[i]); msg += ';'; }
            _server->Send(msg);
        }

        void Info(const std::string& text)
        {
            std::cout << "[" << ToString(_state) << "] " << text << std::endl;
            _server->Send("INFO " + text);
        }

        void Error(const std::string& text)
        {
            std::cerr << "[" << ToString(_state) << "] ERROR " << text << std::endl;
            _server->Send("ERROR " + text);
        }

        static constexpr int DEFAULT_SAMPLES = 600;   // 60 s at 10 Hz, as in the old main.cpp

        Robot* _robot;
        CommandServer* _server;
        std::atomic<bool> _exitRequested{false};
        State _state = State::START;

        // REGISTER_EPISODE
        std::string _datasetName;
        std::unique_ptr<DatasetRecorder> _recorder;
        bool _recording = false;

        // Z_FORCE_CONTROL (kept while in RECOVERY). _forceSensor is declared first so it outlives _zForce.
        std::unique_ptr<CanDevice> _forceSensor;
        std::unique_ptr<ZForceControl> _zForce;
        bool _setTare = false;
    };
}
