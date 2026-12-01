#pragma once
#include <iostream>
#include <cstring>
#include <cstdlib>
#include <string>
#include <stdint.h>
#include <stdio.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <iomanip>
#include <unistd.h>
#include <math.h>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include "RobotState.hpp"

/*

    Bisogna abilitare SocketCAN per vedere CAN0:
    - sudo rmmod pcan
    - sudo modprobe peak_usb
    - sudo ip link set can0 up type can bitrate 1000000
*/

class CanDevice
{
    public: /* PUBLIC METHODS */
    /* CAN interface of the F/T sensor: $FT_CAN_INTERFACE, default "can0" (on the Jetson the PCAN-USB is "pcan0",
       can0 there is the Jetson's own CAN controller) */
    static std::string DefaultInterface()
    {
        const char* e = std::getenv("FT_CAN_INTERFACE");
        return (e && *e) ? std::string(e) : std::string("can0");
    }
    /* Force/torque transmission period set at Open [ms], 1..210 (STRAIN manual, CAN_CMD_SET_CANDATARATE) */
    static constexpr int DATA_RATE_MS = 10;
    /* Open: false if the interface is missing or the sensor does not answer within ~ANSWER_TIMEOUT_MS per command */
    static constexpr int ANSWER_TIMEOUT_MS = 2000;
    bool Open(const std::string& interfaceName);
    bool Send(uint32_t id, uint8_t b0, uint8_t b1);
    int Receive();
    int ReceiveAllForceAndTorque();
    bool BlockTransmission();
    bool StartTransmission();
    bool SetDataRate(int dataRateMs);
    bool GetFullScale();
    ~CanDevice();
    can_frame GetInFrame();
    bool IsWrenchReady();
    void GetWrench(double* wrench);
    void GetWrenchCompensated(double* wrench, KinovaLiralab::RobotState robotState, bool subtract_gravity=true);
    void SetTare();
    void InitCompensation();
    void PrintCurrentTare();

    private: /* PRIVATE METHODS */
    bool WaitAnswer(int wanted);              // Receive() until it returns 'wanted', at most ANSWER_TIMEOUT_MS
    void GetValues(unsigned short int *value);
    void PrintSuggestions();

    /* PRIVATE VARIABLES */
    bool force_readed = false;
    bool torque_readed = false;
    int fd = -1;
    uint16_t in_force_pre_scale[3];
    uint16_t in_torque_pre_scale[3];
    unsigned short scales_vect[6];
    can_frame in_frame;
    unsigned short in_value;
    double current_tare[6];
    bool set_tare = false;

    const uint32_t COMMAND_ID = 0x20D;

    // For gravity compensation
    bool compensationIsReady = false;
    const Eigen::Vector3d g_world{0.0, 0.0, -9.81};
    double payload_mass;                                // Payload mass after the sensor
    Eigen::Vector3d com_sensor_payload;          // Payload CoM wrt force sensor [m]
    Eigen::Isometry3d T_ee_sensor;               // sensor pose wrt EE
};