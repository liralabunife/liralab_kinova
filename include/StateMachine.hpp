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
// MANUAL (from START, back with QUIT): arm only, see RunManual().
//
//   client -> C++ : MANUAL | JOG joint;deg;speed | MOVE q1;...;q7;speed | HAND ON/OFF | HALT | CLEAR_FAULTS
//                   | REGISTER <name> | FORCE | RECORD [samples] | STOP_RECORD | RUN | TARGET x;y;z;fz
//                   | TARE | RECOVERY | RESUME | QUIT | EXIT
//   C++ -> client : JOINTS q1;...;q7;moving;hand;fault (MANUAL) | STATE <name> | ROBOT <12 pose values>;[fx;fy;fz;] | INFO <text> | ERROR <text>
//   (during hand guidance the pose is also sent every 200 ms, without forces)
//
// Include this header in one translation unit only (like DatasetRecorder.hpp and zForceControl.hpp).

#include <KinovaLiralab.hpp>
#include <ftSenseHandler.hpp>
#include <zForceControl.hpp>
#include <DatasetRecorder.hpp>
#include <CommandServer.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace KinovaLiralab
{
    enum class State { START, REGISTER_EPISODE, Z_FORCE_CONTROL, RECOVERY, MANUAL, EXIT };

    inline const char* ToString(State s)
    {
        switch (s)
        {
            case State::START:            return "START";
            case State::REGISTER_EPISODE: return "REGISTER_EPISODE";
            case State::Z_FORCE_CONTROL:  return "Z_FORCE_CONTROL";
            case State::RECOVERY:         return "RECOVERY";
            case State::MANUAL:           return "MANUAL";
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
                        case State::MANUAL:           next = RunManual(); break;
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
            Info("Waiting: REGISTER <dataset name> | FORCE | MANUAL | EXIT");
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
                if (cmd == "MANUAL") return State::MANUAL;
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

        // ------------------------------------------------------------------ MANUAL
        // Arm only: one joint at a time (JOG), saved points (MOVE), hand guidance with the wrist button (HAND ON).
        // Same rules as the KELO + Kinova demo panel: chosen peak speed, tip kept in a box, joint limits. The robot
        // runs the move itself (reach joint angles with a duration), the loop here checks it and stops it:
        //   - a joint off the straight path to the target, or faster than expected
        //   - tip out of the box
        //   - no progress (move refused or aborted by the robot)
        // HAND ON: no moves are accepted, so that the arm stays free for the wrist button.
        using Joints = std::array<double, 7>;

        State RunManual()
        {
            _robot->StartManual();
            Joints q{}, qVel{};
            bool fault = _robot->ReadManual(q, qVel);
            bool hand = false;
            _manual = true;        // Leave() stops the robot whatever happens below
            bool moving = false;
            Joints q0{}, delta{};
            double speed = 0, startExcess = 0;
            auto t0 = std::chrono::steady_clock::now(), lastProgress = t0, lastSent = t0 - std::chrono::seconds(1);
            double seconds = 0;
            Info("Manual control: JOG, MOVE, HAND ON (wrist button), QUIT to leave");

            auto halt = [&](const std::string& why) { _robot->StopMove(); moving = false; Error("move stopped: " + why); };

            while (!_exitRequested)
            {
                auto line = _server->Pop(std::chrono::milliseconds(moving ? 20 : 50));
                fault = _robot->ReadManual(q, qVel);
                auto now = std::chrono::steady_clock::now();

                if (line)
                {
                    std::cout << "<<< " << *line << std::endl;
                    auto [cmd, arg] = Split(*line);
                    if (cmd == "EXIT") return State::EXIT;
                    if (IsQuit(cmd)) return State::START;
                    if (cmd == "HALT") { _robot->StopMove(); if (moving) Info("Move stopped"); moving = false; }
                    else if (cmd == "HAND" && (arg == "ON" || arg == "OFF"))
                    {
                        if (arg == "ON" && moving) { _robot->StopMove(); moving = false; }
                        hand = arg == "ON";
                        Info(hand ? "Hand guidance on: hold the button on the wrist and move the arm"
                                  : "Hand guidance off: the arm holds this pose");
                    }
                    else if (cmd == "CLEAR_FAULTS") { _robot->ClearFaults(); Info("Faults cleared"); }
                    else if (cmd == "JOG" || cmd == "MOVE")
                    {
                        std::string err;
                        std::vector<double> v;
                        Joints target = q;
                        if (hand) err = "hand guidance is on";
                        else if (moving) err = "a move is running";
                        else if (fault) err = "the robot is in fault: clear it first";
                        else if (!ParseNumbers(arg, v) || v.size() != (cmd == "JOG" ? 3u : 8u)) err = "wrong numbers: " + arg;
                        else if (cmd == "JOG")
                        {
                            int j = static_cast<int>(v[0]) - 1;
                            if (j < 0 || j > 6 || std::abs(v[1]) > JOG_MAX_DEG) err = "joint 1-7, at most " + std::to_string(int(JOG_MAX_DEG)) + " deg";
                            else target[j] += v[1];
                        }
                        else for (int i = 0; i < 7; i++) target[i] = v[i];

                        if (err.empty())
                        {
                            speed = std::clamp(v.back(), 1.0, MANUAL_MAX_SPEED);
                            double largest = 0;
                            for (int i = 0; i < 7; i++)
                            {
                                // joints 1, 3, 5, 7 have no limits: shortest way round
                                delta[i] = JOINT_LIMIT[i] > 0 ? target[i] - q[i] : std::remainder(target[i] - q[i], 360.0);
                                target[i] = JOINT_LIMIT[i] > 0 ? target[i] : std::remainder(target[i], 360.0);
                                largest = std::max(largest, std::abs(delta[i]));
                                if (JOINT_LIMIT[i] > 0 && std::abs(target[i]) > JOINT_LIMIT[i] && std::abs(target[i]) > std::abs(q[i]) + 0.1)
                                    err = "joint " + std::to_string(i + 1) + " too close to its limit";
                            }
                            q0 = q;
                            startExcess = BoxExcess(_robot->TipPosition(q0));
                            if (err.empty()) err = CheckPath(q0, delta);
                            if (err.empty() && largest < 0.05) { Info("Already there"); continue; }
                            seconds = std::max(1.0, PEAK * largest / speed);   // all joints together, the fastest one peaks at "speed"
                        }
                        if (!err.empty()) { Error(cmd + " refused: " + err); }
                        else
                        {
                            try
                            {
                                _robot->MoveJoints(target, seconds);
                                moving = true;
                                t0 = lastProgress = now;
                            }
                            catch (const std::exception& e) { halt(e.what()); }
                        }
                    }
                    else Error("unknown command in MANUAL: " + cmd);
                }
                else if (moving)
                {
                    double worst = 0, fastest = 0;
                    std::string why;
                    for (int i = 0; i < 7; i++)
                    {
                        double done = std::remainder(q[i] - q0[i], 360.0);
                        if (std::abs(delta[i]) > 170.0 && done * delta[i] < 0 && std::abs(done) > 90.0)
                            done += delta[i] > 0 ? 360.0 : -360.0;             // about half a turn: same side as delta
                        double lo = std::min(0.0, delta[i]) - PATH_TOL_DEG, hi = std::max(0.0, delta[i]) + PATH_TOL_DEG;
                        if (done < lo || done > hi) why = "joint " + std::to_string(i + 1) + " off its path";
                        worst = std::max(worst, std::abs(delta[i] - done));
                        fastest = std::max(fastest, std::abs(qVel[i]));
                    }
                    if (fastest > 1.5 * speed + 3.0) why = "faster than the chosen speed";
                    if (BoxExcess(_robot->TipPosition(q)) > std::max(startExcess, 0.0) + 0.01) why = "tip out of the safety box";
                    if (fault) why = "robot in fault";
                    if (fastest > 0.3) lastProgress = now;
                    double elapsed = std::chrono::duration<double>(now - t0).count();
                    if (!why.empty()) halt(why);
                    else if (worst < 0.3 && fastest < 0.3) { moving = false; Info("Move done"); }
                    else if (now - lastProgress > std::chrono::milliseconds(1500)) halt("the robot is not moving");
                    else if (elapsed > 1.5 * seconds + 5.0) halt("too slow");
                }

                if (now - lastSent > std::chrono::milliseconds(150))
                {
                    lastSent = now;
                    std::string msg = "JOINTS ";
                    for (double a : q) { msg += std::to_string(a); msg += ';'; }
                    msg += std::to_string(moving) + ";" + std::to_string(hand) + ";" + std::to_string(fault) + ";";
                    _server->Send(msg);
                    SendRobotState(_robot->GetRobotState(), nullptr);
                }
            }
            return State::EXIT;
        }

        // How far the tip is outside the manual box [m], 0 inside. Arm base frame, z without upper limit.
        static double BoxExcess(const KDL::Vector& p)
        {
            return std::max({0.0, 0.00 - p.x(), p.x() - 0.60, -0.60 - p.y(), p.y() - 0.60, 0.20 - p.z()});
        }

        // Straight joint path: "" if the tip stays in the box or, starting outside, only comes closer to it.
        std::string CheckPath(const Joints& q0, const Joints& delta)
        {
            double start = BoxExcess(_robot->TipPosition(q0)), prev = start;
            for (int k = 1; k <= 40; k++)
            {
                Joints q = q0;
                for (int i = 0; i < 7; i++) q[i] += delta[i] * k / 40.0;
                KDL::Vector p = _robot->TipPosition(q);
                double ex = BoxExcess(p);
                if (ex > 1e-3 && (start <= 1e-3 || ex > prev + 1e-4))
                {
                    char buf[120];
                    snprintf(buf, sizeof(buf), "the tip would leave the safety box (x %.1f y %.1f z %.1f cm)", p.x() * 100, p.y() * 100, p.z() * 100);
                    return buf;
                }
                prev = ex;
            }
            return "";
        }

        // ------------------------------------------------------------------ helpers
        // Stops whatever the previous block left running. Safe to call more than once.
        void Leave()
        {
            if (_manual) { _robot->StopMove(); _manual = false; }
            if (_recorder) _recorder->RequestStop();
            _robot->StopApp();                  // the arm first: nothing below may keep it free
            if (_recorder)
            {
                if (_recording) { _recorder->StopRecord(); Info("Recording stopped, partial episode saved"); }
                _recording = false;
                _recorder.reset();
            }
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

        static bool ParseNumbers(const std::string& arg, std::vector<double>& v)
        {
            std::stringstream ss(arg);
            std::string token;
            try
            {
                while (std::getline(ss, token, ';'))
                    if (!token.empty()) v.push_back(std::stod(token));
            }
            catch (...) { return false; }
            return std::all_of(v.begin(), v.end(), [](double x) { return std::isfinite(x); });
        }

        static bool ParseTarget(const std::string& arg, double& x, double& y, double& z, double& fz)
        {
            std::vector<double> v;
            if (!ParseNumbers(arg, v) || v.size() != 4) return false;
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

        // MANUAL (degrees, deg/s)
        static constexpr double JOG_MAX_DEG = 10.0;
        static constexpr double MANUAL_MAX_SPEED = 30.0;
        static constexpr double PATH_TOL_DEG = 3.0;
        static constexpr double PEAK = 1.5;                                       // peak / average speed of a move
        static constexpr double JOINT_LIMIT[7] = {0, 125.5, 0, 144.4, 0, 116.9, 0};   // URDF limit - 3 deg, 0 = continuous

        Robot* _robot;
        CommandServer* _server;
        bool _manual = false;      // MANUAL entered: Leave() sends a stop to the robot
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
