// Test for the steadywin2 library. Talks ONLY to the motor with CAN ID 1.
//
//   ./stw2_test              read-only: version, fault, config, indicators
//   ./stw2_test move <deg>   also starts the motor, moves it <deg> relative to
//                            where it is (max 30), returns, and stops it

#include "socketcan.h"
#include "steadywin2.h"

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>

using namespace steadywin2;

static constexpr uint32_t kMotorId = 1; // only motor 1 is used by this test

static bool check(const char* what, Result r)
{
    std::cout << "  " << what << ": " << to_string(r) << "\n";
    return ok(r);
}

static void print_feedback(const Motor& m)
{
    Feedback fb = m.feedback();
    std::cout << "    feedback: pos " << fb.position << " rad, speed " << fb.speed
              << " rad/s, torque " << fb.torque << " N.m, temp " << fb.temperature << "\n";
}

int main(int argc, char** argv)
{
    bool do_move = argc >= 3 && std::strcmp(argv[1], "move") == 0;
    float move_deg = do_move ? std::strtof(argv[2], nullptr) : 0.0f;
    if (std::fabs(move_deg) > 30.0f)
    {
        std::cerr << "Refusing to move more than 30 deg\n";
        return 1;
    }

    SocketCAN can("can0");
    if (!can.open())
    {
        std::cerr << "Could not open can0\n";
        return 1;
    }

    Motor m(&can, kMotorId);
    std::cout << "Motor " << kMotorId << "\n";

    if (!m.init())
    {
        std::cerr << "init failed (no reply from motor " << kMotorId << ")\n";
        return 1;
    }
    std::cout << "  gear ratio " << m.gear_ratio() << ":1, torque constant "
              << m.torque_constant() << " N.m/A\n";

    uint32_t version = 0;
    if (check("get_version", m.get_version(version)))
        std::cout << "    version 0x" << std::hex << version << std::dec << "\n";

    uint8_t faults = 0;
    if (check("get_fault", m.get_fault(faults)))
        std::cout << "    " << fault_to_string(faults) << "\n";

    int32_t iv = 0;
    if (check("CAN ID", m.retrieve_config(ConfInt::CanId, iv)))          std::cout << "    " << iv << "\n";
    if (check("host CAN ID", m.retrieve_config(ConfInt::HostCanId, iv))) std::cout << "    " << iv << "\n";
    if (check("CAN protocol", m.retrieve_config(ConfInt::CanProtocol, iv))) std::cout << "    " << iv << "\n";
    if (check("pole pairs", m.retrieve_config(ConfInt::PolePairs, iv)))  std::cout << "    " << iv << "\n";
    if (check("zero position", m.retrieve_config(ConfInt::ZeroPosition, iv))) std::cout << "    " << iv << "\n";

    uint32_t uv = 0;
    if (check("runtime KP position", m.retrieve_param(Param::KpPosition, uv))) std::cout << "    " << uv << "\n";
    if (check("runtime KD position", m.retrieve_param(Param::KdPosition, uv))) std::cout << "    " << uv << "\n";

    float f = 0.0f;
    if (check("bus voltage", m.bus_voltage(f)))      std::cout << "    " << f << " V\n";
    if (check("motor temp", m.retrieve_indicator(Indicator::MotorTemp, f))) std::cout << "    " << f << "\n";
    float start_deg = 0.0f;
    if (check("position", m.position_deg(start_deg))) std::cout << "    " << start_deg << " deg\n";
    if (check("speed", m.speed_rpm(f)))               std::cout << "    " << f << " RPM\n";

    if (!do_move) return 0;

    std::cout << "Moving " << move_deg << " deg and back\n";
    if (!check("start", m.start())) return 1;

    if (check("position_control_deg", m.position_control_deg(start_deg + move_deg, 500)))
        print_feedback(m);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    if (check("position", m.position_deg(f))) std::cout << "    " << f << " deg\n";

    if (check("position_control_deg", m.position_control_deg(start_deg, 500)))
        print_feedback(m);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    if (check("position", m.position_deg(f))) std::cout << "    " << f << " deg\n";

    check("stop", m.stop());
    return 0;
}
