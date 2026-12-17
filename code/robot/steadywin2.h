// SteadyWin GIM motor driver, CAN protocol (spec rev 2.2).
//
// Every command is one 8-byte standard data frame sent to the motor's CAN ID.
// The driver answers with a frame whose first byte echoes the command.
// Multi-byte values are little-endian; floats are IEEE-754.
//
// Everything lives in namespace steadywin2 so this header can be included
// next to the old steadywin.h without name clashes.

#ifndef STEADYWIN2_H
#define STEADYWIN2_H

#include "socketcan.h"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>

namespace steadywin2 {

// ------------------------------------------------------------------ Table 4
enum class Command : uint8_t
{
    ResetConfig    = 0x81,
    RefreshConfig  = 0x82,
    ModifyConfig   = 0x83,
    RetrieveConfig = 0x84,

    StartMotor      = 0x91,
    StopMotor       = 0x92,
    TorqueControl   = 0x93,
    SpeedControl    = 0x94,
    PositionControl = 0x95,
    PtsControl      = 0x96, // "Not supported" by the spec
    StopControl     = 0x97,

    ModifyParam   = 0xA1,
    RetrieveParam = 0xA2,

    GetVersion        = 0xB1,
    GetFault          = 0xB2,
    AckFault          = 0xB3,
    RetrieveIndicator = 0xB4,
    Calibrate         = 0xB5,

    UpdateFirmware = 0xC1,
};

// ------------------------------------------------------------------ Table 5
// Codes 0x00..0x0B come from the motor. Negative values are produced by
// this library when no usable reply was received.
enum class Result : int
{
    Success          = 0x00,
    Failure          = 0x01,
    UnknownCommand   = 0x02,
    UnknownId        = 0x03,
    ReadOnly         = 0x04,
    UnknownRegister  = 0x05,
    StringFormat     = 0x06,
    DataFormat       = 0x07,
    WriteOnly        = 0x0B,

    Timeout  = -1, // no reply within the timeout
    BusError = -2, // CAN bus not open, or a send-only frame failed
};

const char* to_string(Result r);
inline bool ok(Result r) { return r == Result::Success; }

// ------------------------------------------------------------- Tables 6 / 7
enum class ConfType : uint8_t
{
    Int32 = 0x00,
    Float = 0x01,
};

// Configuration items of type Int32.
enum class ConfInt : uint8_t
{
    PolePairs            = 0x00,
    RatedCurrent         = 0x01, // A
    MaxSpeed             = 0x02, // RPM
    RatedVoltage         = 0x06, // V
    PwmFrequency         = 0x07, // Hz, effective after reboot
    DefaultKpCurrent     = 0x08,
    DefaultKiCurrent     = 0x09,
    DefaultKpSpeed       = 0x0C,
    DefaultKiSpeed       = 0x0D,
    DefaultKpPosition    = 0x0E,
    DefaultKiPosition    = 0x0F,
    DefaultKdPosition    = 0x10,
    GearRatio            = 0x11,
    CanId                = 0x12,
    HostCanId            = 0x13,
    ZeroPosition         = 0x14, // 16-bit angle in one revolution, 65536 = 2*pi
    PowerOffPosition     = 0x15, // read-only, same unit as ZeroPosition
    OverVoltage          = 0x16, // V
    UnderVoltage         = 0x17, // V
    CanBaudRate          = 0x18,
    DefaultKpFluxWeaken  = 0x19,
    DefaultKiFluxWeaken  = 0x1A,
    CanProtocol          = 0x1C, // 0 = SteadyWin GIM (default), 1 = MIT
    OverTemperature      = 0x20,
};

// Configuration items of type Float.
enum class ConfFloat : uint8_t
{
    Rs                 = 0x00, // ohm
    Ls                 = 0x01, // H
    BackEmfConstant    = 0x02, // Vrms/kRPM
    TorqueConstant     = 0x03, // N.m/A
    SamplingResistor   = 0x04, // ohm
    AmplificationGain  = 0x05,
};

// ------------------------------------------------------------------ Table 8
// Runtime parameters (not persisted), 32-bit unsigned.
enum class Param : uint8_t
{
    KpCurrent    = 0x00,
    KiCurrent    = 0x01,
    KpSpeed      = 0x02,
    KiSpeed      = 0x03,
    KpPosition   = 0x04,
    KiPosition   = 0x05,
    KdPosition   = 0x06,
    KpFluxWeaken = 0x07,
    KiFluxWeaken = 0x08,
};

// ------------------------------------------------------------------ Table 9
// Fault bits as returned by Get Fault (may be OR-ed together).
enum Fault : uint8_t
{
    FaultNone              = 0x00,
    FaultFocFrequency      = 0x01,
    FaultOverVoltage       = 0x02,
    FaultUnderVoltage      = 0x04,
    FaultOverTemperature   = 0x08,
    FaultStartFailure      = 0x10,
    FaultOverCurrent       = 0x40,
    FaultSoftwareException = 0x80,
};

std::string fault_to_string(uint8_t faults);

// ----------------------------------------------------------------- Table 10
enum class Indicator : uint8_t
{
    BusVoltage        = 0x00, // V
    DriverBoardTemp   = 0x01,
    MotorTemp         = 0x02,
    Power             = 0x03, // W
    Ia                = 0x04, // A
    Ib                = 0x05,
    Ic                = 0x06,
    Ialpha            = 0x07,
    Ibeta             = 0x08,
    Iq                = 0x09,
    Id                = 0x0A,
    TargetIq          = 0x0B,
    TargetId          = 0x0C,
    Vq                = 0x0D, // V
    Vd                = 0x0E,
    Valpha            = 0x0F,
    Vbeta             = 0x10,
    RotorElecAngle    = 0x11, // rad
    RotorMechAngle    = 0x12, // rad
    OutputMechAngle   = 0x13, // rad, output shaft
    OutputSpeed       = 0x14, // RPM, output shaft
    OutputPower       = 0x15, // W
};

// ----------------------------------------------------------------- Table 11
enum class Calibration : uint8_t
{
    PhaseOrder = 0x00,
    Encoder    = 0x01,
};

// Feedback returned by Torque / Speed / Position Control (3.2.7).
struct Feedback
{
    bool  valid = false;    // false until the first control reply arrives
    int   temperature = 0;  // motor or board temperature, whichever is higher
    float position = 0.0f;  // rad, output shaft, range [-12.5, 12.5]
    float speed = 0.0f;     // rad/s, range [-65, 65]
    float torque = 0.0f;    // N.m, needs init() for torque constant and gear ratio
};

// Encoding helpers, exposed for testing.
namespace codec {
    void  put_u32(uint8_t* p, uint32_t v);
    void  put_u24(uint8_t* p, uint32_t v);  // clamps to 0xFFFFFF
    void  put_f32(uint8_t* p, float v);
    uint32_t get_u32(const uint8_t* p);
    float    get_f32(const uint8_t* p);
    // Decodes bytes 2..7 of a control reply.
    Feedback decode_feedback(const uint8_t data[8], float torque_constant, int32_t gear_ratio);
}

class Motor
{
public:
    static constexpr int kDefaultTimeoutMs = 20;
    // Used when a control command is given duration_ms = 0: the drivers
    // misbehave when sent a zero duration, so 0 is never put on the bus.
    static constexpr uint32_t kDefaultDurationMs = 50;

    // Does not talk to the motor. Call init() once the bus is up.
    Motor(SocketCAN* can, uint32_t can_id, int timeout_ms = kDefaultTimeoutMs);

    Motor(const Motor&) = delete;
    Motor& operator=(const Motor&) = delete;

    // Reads gear ratio and torque constant (needed to decode torque).
    // Returns true if both were read.
    bool init();

    uint32_t can_id() const { return id_; }
    // True if the most recent command got a reply.
    bool online() const;

    // ---------------------------------------------------- configuration
    Result reset_config();
    Result refresh_config();
    Result modify_config(ConfInt item, int32_t value);
    Result modify_config(ConfFloat item, float value);
    Result retrieve_config(ConfInt item, int32_t& value);
    Result retrieve_config(ConfFloat item, float& value);

    // ---------------------------------------------------------- control
    Result start();
    Result stop();
    // duration_ms is the execution time (24-bit, ms) from the spec.
    // 0 means "use default_duration_ms()" (a zero duration is never sent).
    Result torque_control(float torque_nm, uint32_t duration_ms = 0);
    Result speed_control(float speed_rpm, uint32_t duration_ms = 0);
    Result position_control(float position_rad, uint32_t duration_ms = 0);
    Result position_control_deg(float position_deg, uint32_t duration_ms = 0);
    Result stop_control();

    // Feedback from the latest Torque / Speed / Position Control reply.
    Feedback feedback() const;

    // -------------------------------------------------------- parameters
    Result modify_param(Param p, uint32_t value);
    Result retrieve_param(Param p, uint32_t& value);

    // ------------------------------------------------------------ status
    Result get_version(uint32_t& version);
    Result get_fault(uint8_t& faults);
    Result ack_fault();
    Result retrieve_indicator(Indicator ind, float& value);
    // The driver moves the motor during calibration.
    Result calibrate(Calibration type);
    // Puts the driver into firmware-update mode. No reply is sent and the
    // motor stops answering normal commands. Returns Success if sent.
    Result enter_firmware_update();

    // ------------------------------------------------------ convenience
    // Output shaft angle and speed via Retrieve Indicator.
    Result position_rad(float& rad);
    Result position_deg(float& deg);
    // Same, for a value shared with other threads. Stored only on success.
    Result position_rad(std::atomic<float>& rad);
    Result position_deg(std::atomic<float>& deg);
    Result speed_rpm(float& rpm);
    Result speed_rad_s(float& rad_s);
    Result bus_voltage(float& volts);

    // Protocol over CAN (config 0x1C). Takes effect immediately: after
    // switching to MIT the motor no longer answers these commands.
    Result set_can_protocol_mit(bool mit);

    void     set_default_duration_ms(uint32_t ms);  // 0 is ignored
    uint32_t default_duration_ms() const;

    float   torque_constant() const { return torque_constant_; }
    int32_t gear_ratio() const { return gear_ratio_; }

private:
    SocketCAN* can_;
    uint32_t   id_;
    int        timeout_ms_;

    mutable std::mutex mtx_; // guards the cached values below
    bool     online_ = false;
    float    torque_constant_ = 0.0f;
    int32_t  gear_ratio_ = 1;
    Feedback feedback_;
    uint32_t default_duration_ms_ = kDefaultDurationMs;

    // Sends data[0..7] and waits for the reply. `echo` lists bytes 1.. of
    // the request that the reply must repeat (0 = only the command byte).
    Result transact(const uint8_t (&req)[8], uint8_t (&reply)[8], int echo = 0);
    // For commands whose reply is [cmd, RES, ...].
    Result simple(Command cmd, uint8_t arg = 0);
    Result control(Command cmd, float value, uint32_t duration_ms);
};

} // namespace steadywin2

#endif // STEADYWIN2_H
