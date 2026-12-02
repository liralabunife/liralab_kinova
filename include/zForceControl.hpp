#pragma once
#include <string>
#include <stdexcept>
#include <stdio.h>
#include <fstream>
#include <iostream>
#include "ftSenseHandler.hpp"
#include <KinovaLiralab.hpp>

class ZForceControl
{
    public:
        ZForceControl(KinovaLiralab::Robot* robot, CanDevice* forceSensor);
        ~ZForceControl() { if (_csvFile) { _csvFile->close(); delete _csvFile; } }
        void RunControl(double fzRef);
        void RunControlHybrid_test(double fzRef, const KDL::Frame& policyTargetFrame);
        void RunControlHybrid(double xTarget, double yTarget, double fzTarget);
    private:
        KinovaLiralab::Robot* _robot;
        CanDevice* _forceSensor;
        double _wrench[6];

        // PID
        double _kP = 0.003;
        double _kI = 0.02;
        double _kD = 0.0;

        double _integral = 0.0;
        double _previousError = 0.0;

        // PID output limits
        double _dzMax = 0.02;   // [m] oppure [m/s], a seconda del comando
        double _dzMin = -0.02;

        // Anti-windup
        double _integralMin = -0.05;
        double _integralMax = 0.05;

        // Keeping initial rotation
        KDL::Rotation _heldRotation;
        bool _rotationInitialized = false;

        std::chrono::steady_clock::time_point _lastTime;
        int frame_to_save = 200;
        std::ofstream* _csvFile = nullptr;
        KDL::Frame z_delta_world;
};

ZForceControl::ZForceControl(KinovaLiralab::Robot* robot, CanDevice* forceSensor) : _robot{robot}
{
    _forceSensor = forceSensor;

    if(!_forceSensor->Open(CanDevice::DefaultInterface()))
        throw std::runtime_error("F/T sensor not answering on " + CanDevice::DefaultInterface());   // -> START

    _forceSensor->InitCompensation();
    _lastTime = std::chrono::steady_clock::now();

    _forceSensor->SetTare();
    std::cout << "Opening file" << std::endl;
    _csvFile = new std::ofstream("sensor_data.csv");
    *_csvFile << "timestamp,z_current,z_target,fz_current,fz_target\n";
    std::cout << "File opened" << std::endl;
}

void ZForceControl::RunControlHybrid_test(double fzRef, const KDL::Frame& xyFrame)
{
    while (!_forceSensor->IsWrenchReady())
        _forceSensor->Receive();

    KinovaLiralab::RobotState newState = _robot->GetRobotState();
    _forceSensor->ReceiveAllForceAndTorque();
    _forceSensor->GetWrenchCompensated(_wrench, newState);

    double error = fzRef - _wrench[2];

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - _lastTime).count();
    _lastTime = now;
    if (dt <= 0.0) dt = 1e-3;

    double P = _kP * error;
    double integralCandidate = _integral + error * dt;
    double derivative = (error - _previousError) / dt;
    double D = _kD * derivative;

    double dzUnsaturated = P + _kI * integralCandidate + D;
    double dz = std::clamp(dzUnsaturated, _dzMin, _dzMax);

    bool saturatedHigh = dzUnsaturated > _dzMax;
    bool saturatedLow  = dzUnsaturated < _dzMin;
    bool errorWouldIncreaseSaturation = (saturatedHigh && error > 0.0) || (saturatedLow && error < 0.0);
    if (!errorWouldIncreaseSaturation)
        _integral = std::clamp(integralCandidate, _integralMin, _integralMax);

    _previousError = error;

    // --- x,y e orientazione: ANCORA FISSA a xyFrame (non ri-basata sulla posa attuale) ---
    // --- z: offset calcolato dal PID, applicato nel frame locale corrente ---
    KDL::Frame T_w_ee(
        KDL::Rotation(
            newState._eePose[3], newState._eePose[4], newState._eePose[5],
            newState._eePose[6], newState._eePose[7], newState._eePose[8],
            newState._eePose[9], newState._eePose[10], newState._eePose[11]
        ),
        KDL::Vector(newState._eePose[0], newState._eePose[1], newState._eePose[2])
    );

    KDL::Frame T_w_target = xyFrame;                 // x, y, rotazione: fissi
    KDL::Frame ee_offset = KDL::Frame::Identity();
    ee_offset.p[2] = -dz;
    KDL::Frame z_delta_world = T_w_ee * ee_offset;
    T_w_target.p[2] = z_delta_world.p[2];             // solo z segue il PID di forza

    std::cout << "target z: " << T_w_target.p[2] << " | fz: " << _wrench[2] << " | dz: " << dz << std::endl;

    _robot->SetEquilibriumPose(T_w_target);

    *_csvFile << std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() << ","
              << _wrench[2] << "," << dz << "\n";
    frame_to_save--;
    if(frame_to_save == 0) _csvFile->close();
}

void ZForceControl::RunControlHybrid(double xTarget, double yTarget, double fzTarget)
{
    while (!_forceSensor->IsWrenchReady())
        _forceSensor->Receive();

    KinovaLiralab::RobotState newState = _robot->GetRobotState();
    _forceSensor->ReceiveAllForceAndTorque();
    _forceSensor->GetWrenchCompensated(_wrench, newState);
    // First call: there is no previous z target yet. Start from the current z, otherwise z_delta_world = 0 gives an error
    // of about -45 N and a 2 cm step down whatever the target force is.
    if (!_rotationInitialized) z_delta_world.p[2] = newState._eePose[2];
    //std::cout << (fzTarget - 50.0 * (newState._eePose[2] - z_delta_world.p[2])) << std::endl;
    double error = fzTarget - _wrench[2]- 100.0 * (newState._eePose[2] - z_delta_world.p[2]);

    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - _lastTime).count();
    _lastTime = now;
    if (dt <= 0.0) dt = 1e-3;

    double P = _kP * error;
    double integralCandidate = _integral + error * dt;
    double derivative = (error - _previousError) / dt;
    double D = _kD * derivative;

    double dzUnsaturated = P + _kI * integralCandidate + D;
    double dz = std::clamp(dzUnsaturated, _dzMin, _dzMax);

    bool saturatedHigh = dzUnsaturated > _dzMax;
    bool saturatedLow  = dzUnsaturated < _dzMin;
    bool errorWouldIncreaseSaturation = (saturatedHigh && error > 0.0) || (saturatedLow && error < 0.0);
    if (!errorWouldIncreaseSaturation)
        _integral = std::clamp(integralCandidate, _integralMin, _integralMax);

    _previousError = error;

    KDL::Rotation currentRot(
        newState._eePose[3], newState._eePose[4], newState._eePose[5],
        newState._eePose[6], newState._eePose[7], newState._eePose[8],
        newState._eePose[9], newState._eePose[10], newState._eePose[11]
    );
    KDL::Frame T_w_ee(
        currentRot,
        KDL::Vector(newState._eePose[0], newState._eePose[1], newState._eePose[2])
    );

    // Orientazione: congelata alla prima chiamata, poi tenuta fissa
    if (!_rotationInitialized)
    {
        _heldRotation = currentRot;
        _rotationInitialized = true;
    }

    // z: offset del PID di forza, applicato nel frame locale corrente
    KDL::Frame ee_offset = KDL::Frame::Identity();
    ee_offset.p[2] = -dz;

    z_delta_world = T_w_ee * ee_offset;

    // x,y dai target, z dal PID di forza, rotazione tenuta fissa
    KDL::Frame T_w_target(
        _heldRotation,
        KDL::Vector(xTarget, yTarget, z_delta_world.p[2])
    );

    std::cout << "target z: " << T_w_target.p[2] << " | current z: " << T_w_ee.p.z() << " | fz: " << _wrench[2] << " | dz: " << dz << " | target force: " << fzTarget << std::endl;

    _robot->SetEquilibriumPose(T_w_target);

    *_csvFile << std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() << ","
              << T_w_ee.p.z() << "," << T_w_target.p[2] << "," <<_wrench[2] << "," << fzTarget <<"\n";
    frame_to_save--;
    if (frame_to_save == 0) 
    {
        std::cout << "FILE SAVED <<<<<<<<<<<" << std::endl;
        _csvFile->close();
    }
}

void ZForceControl::RunControl(double fzRef)
{
    while (!_forceSensor->IsWrenchReady())
    {
        _forceSensor->Receive();
    }

    KinovaLiralab::RobotState newState = _robot->GetRobotState();
    _forceSensor->ReceiveAllForceAndTorque();
    _forceSensor->GetWrenchCompensated(_wrench, newState);

    // --------------------------------------------------
    // ERROR
    // --------------------------------------------------

    double error = fzRef - _wrench[2];

    // --------------------------------------------------
    // DT
    // --------------------------------------------------

    auto now = std::chrono::steady_clock::now();

    double dt = std::chrono::duration<double>(now - _lastTime).count();
    _lastTime = now;

    // Protezione da dt non valido
    if (dt <= 0.0)
        dt = 1e-3;

    // --------------------------------------------------
    // PROPORTIONAL
    // --------------------------------------------------

    double P = _kP * error;

    // --------------------------------------------------
    // INTEGRAL
    // --------------------------------------------------

    double integralCandidate = _integral + error * dt;

    // --------------------------------------------------
    // DERIVATIVE
    // --------------------------------------------------

    double derivative = (error - _previousError) / dt;
    double D = _kD * derivative;

    // --------------------------------------------------
    // PID NON SATURATO
    // --------------------------------------------------

    double dzUnsaturated =
        P +
        _kI * integralCandidate +
        D;

    // --------------------------------------------------
    // SATURATION
    // --------------------------------------------------

    double dz = std::clamp(
        dzUnsaturated,
        _dzMin,
        _dzMax
    );


    // --------------------------------------------------
    // ANTI-WINDUP
    // --------------------------------------------------

    bool saturatedHigh = dzUnsaturated > _dzMax;
    bool saturatedLow  = dzUnsaturated < _dzMin;

    bool errorWouldIncreaseSaturation =
        (saturatedHigh && error > 0.0) ||
        (saturatedLow  && error < 0.0);

    if (!errorWouldIncreaseSaturation)
    {
        _integral = integralCandidate;

        _integral = std::clamp(
            _integral,
            _integralMin,
            _integralMax
        );
    }


    _previousError = error;

    KDL::Frame T_ee_target = KDL::Frame::Identity();
    T_ee_target.p[2] = -dz;

    KDL::Frame T_w_ee(
        KDL::Rotation(
            newState._eePose[3], newState._eePose[4], newState._eePose[5],
            newState._eePose[6], newState._eePose[7], newState._eePose[8],
            newState._eePose[9], newState._eePose[10], newState._eePose[11]
        ),
        KDL::Vector(newState._eePose[0], newState._eePose[1], newState._eePose[2])
    );

    KDL::Frame T_w_target = T_w_ee * T_ee_target;


    std::cout << _wrench[2] << std::endl;
    std::cout << " ----- " << std::endl;

    _robot->SetEquilibriumPose(T_w_target);
    *_csvFile << std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count() << ","
    << _wrench[2] << "," << dz <<"\n";
    frame_to_save--;
    std::cout << frame_to_save << "\n" << std::endl;
    if(frame_to_save == 0)
    {
        _csvFile->close();
    }
}