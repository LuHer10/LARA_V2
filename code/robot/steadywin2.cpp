#include "steadywin2.h"

#include <cmath>
#include <cstring>
#include <iostream>

namespace steadywin2 {

// ------------------------------------------------------------------ strings

const char* to_string(Result r)
{
    switch (r)
    {
    case Result::Success:         return "success";
    case Result::Failure:         return "failure";
    case Result::UnknownCommand:  return "unknown command";
    case Result::UnknownId:       return "unknown ID";
    case Result::ReadOnly:        return "read-only register";
    case Result::UnknownRegister: return "unknown register";
    case Result::StringFormat:    return "string format";
    case Result::DataFormat:      return "data format error";
    case Result::WriteOnly:       return "write-only register";
    case Result::Timeout:         return "no reply";
    case Result::BusError:        return "CAN bus not open";
    }
    return "unknown result code";
}

std::string fault_to_string(uint8_t faults)
{
    if (faults == FaultNone) return "no fault";
    static const struct { uint8_t bit; const char* name; } names[] = {
        {FaultFocFrequency,      "FOC frequency too high"},
        {FaultOverVoltage,       "over voltage"},
        {FaultUnderVoltage,      "under voltage"},
        {FaultOverTemperature,   "over temperature"},
        {FaultStartFailure,      "start failure"},
        {FaultOverCurrent,       "over current"},
        {FaultSoftwareException, "software exception"},
    };
    std::string s;
    uint8_t known = 0;
    for (const auto& n : names)
    {
        if (faults & n.bit)
        {
            if (!s.empty()) s += ", ";
            s += n.name;
            known |= n.bit;
        }
    }
    if (faults & ~known)
    {
        if (!s.empty()) s += ", ";
        s += "unknown bits 0x";
        static const char hex[] = "0123456789ABCDEF";
        uint8_t rest = faults & ~known;
        s += hex[rest >> 4];
        s += hex[rest & 0xF];
    }
    return s;
}

// -------------------------------------------------------------------- codec

namespace codec {

void put_u32(uint8_t* p, uint32_t v)
{
    p[0] = v & 0xFF;
    p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF;
    p[3] = (v >> 24) & 0xFF;
}

void put_u24(uint8_t* p, uint32_t v)
{
    if (v > 0xFFFFFF) v = 0xFFFFFF;
    p[0] = v & 0xFF;
    p[1] = (v >> 8) & 0xFF;
    p[2] = (v >> 16) & 0xFF;
}

void put_f32(uint8_t* p, float v)
{
    uint32_t bits;
    std::memcpy(&bits, &v, sizeof bits);
    put_u32(p, bits);
}

uint32_t get_u32(const uint8_t* p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

float get_f32(const uint8_t* p)
{
    uint32_t bits = get_u32(p);
    float v;
    std::memcpy(&v, &bits, sizeof v);
    return v;
}

Feedback decode_feedback(const uint8_t d[8], float torque_constant, int32_t gear_ratio)
{
    // [cmd, RES, Temp, Pos0, Pos1, ST0, ST1, ST2]
    Feedback fb;
    fb.valid = true;
    fb.temperature = (int8_t)d[2];

    uint32_t pos_int = (uint32_t)d[3] | ((uint32_t)d[4] << 8);
    fb.position = pos_int * 25.0f / 65535.0f - 12.5f;

    // speed: ST0 = high 8 bits, ST1[7:4] = low 4 bits
    uint32_t speed_int = ((uint32_t)d[5] << 4) | (d[6] >> 4);
    fb.speed = speed_int * 130.0f / 4095.0f - 65.0f;

    // torque: ST1[3:0] = high 4 bits, ST2 = low 8 bits
    uint32_t torque_int = ((uint32_t)(d[6] & 0x0F) << 8) | d[7];
    float range = 225.0f * torque_constant * (float)gear_ratio; // +/- full scale
    fb.torque = torque_int * (2.0f * range) / 4095.0f - range;
    return fb;
}

} // namespace codec

// -------------------------------------------------------------------- Motor

Motor::Motor(SocketCAN* can, uint32_t can_id, int timeout_ms)
    : can_(can), id_(can_id & CAN_SFF_MASK), timeout_ms_(timeout_ms)
{
}

bool Motor::online() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return online_;
}

Feedback Motor::feedback() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return feedback_;
}

bool Motor::init()
{
    int32_t gr = 0;
    float kt = 0.0f;
    bool got_gr = ok(retrieve_config(ConfInt::GearRatio, gr)) && gr > 0;
    bool got_kt = ok(retrieve_config(ConfFloat::TorqueConstant, kt));

    std::lock_guard<std::mutex> lock(mtx_);
    if (got_gr) gear_ratio_ = gr;
    if (got_kt) torque_constant_ = kt;
    return got_gr && got_kt;
}

Result Motor::transact(const uint8_t (&req)[8], uint8_t (&reply)[8], int echo)
{
    if (!can_ || !can_->isOpen())
    {
        std::lock_guard<std::mutex> lock(mtx_);
        online_ = false;
        return Result::BusError;
    }

    struct can_frame tx {};
    tx.can_id = id_;
    tx.can_dlc = 8;
    std::memcpy(tx.data, req, 8);

    // SocketCAN::request holds the bus for the whole exchange, so only one
    // request is outstanding. A reply is accepted if it is a standard data
    // frame that echoes the command byte and the first `echo` argument bytes.
    struct can_frame rx {};
    const uint8_t cmd = req[0];
    bool got = can_->request(tx, rx,
        [&req, cmd, echo](const struct can_frame& f) {
            if (f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) return false;
            if (f.can_dlc < 2) return false;
            // The spec's Calibration reply lists 0xB4 in byte 0; accept both.
            bool cmd_ok = f.data[0] == cmd ||
                (cmd == (uint8_t)Command::Calibrate && f.data[0] == (uint8_t)Command::RetrieveIndicator);
            if (!cmd_ok) return false;
            for (int i = 1; i <= echo; ++i)
                if (f.data[i] != req[i]) return false;
            return true;
        }, timeout_ms_);

    {
        std::lock_guard<std::mutex> lock(mtx_);
        online_ = got;
    }
    if (!got) return Result::Timeout;

    std::memset(reply, 0, 8);
    std::memcpy(reply, rx.data, rx.can_dlc > 8 ? 8 : rx.can_dlc);
    return Result::Success; // transport-level success; caller reads RES
}

Result Motor::simple(Command cmd, uint8_t arg)
{
    uint8_t req[8] = {(uint8_t)cmd, arg};
    uint8_t rep[8];
    Result r = transact(req, rep);
    if (r != Result::Success) return r;
    return (Result)rep[1];
}

// ------------------------------------------------------------ configuration

Result Motor::reset_config()   { return simple(Command::ResetConfig); }
Result Motor::refresh_config() { return simple(Command::RefreshConfig); }

Result Motor::modify_config(ConfInt item, int32_t value)
{
    uint8_t req[8] = {(uint8_t)Command::ModifyConfig, (uint8_t)ConfType::Int32, (uint8_t)item};
    codec::put_u32(&req[4], (uint32_t)value);
    uint8_t rep[8];
    Result r = transact(req, rep, 2);
    return r == Result::Success ? (Result)rep[3] : r;
}

Result Motor::modify_config(ConfFloat item, float value)
{
    uint8_t req[8] = {(uint8_t)Command::ModifyConfig, (uint8_t)ConfType::Float, (uint8_t)item};
    codec::put_f32(&req[4], value);
    uint8_t rep[8];
    Result r = transact(req, rep, 2);
    return r == Result::Success ? (Result)rep[3] : r;
}

Result Motor::retrieve_config(ConfInt item, int32_t& value)
{
    uint8_t req[8] = {(uint8_t)Command::RetrieveConfig, (uint8_t)ConfType::Int32, (uint8_t)item};
    uint8_t rep[8];
    Result r = transact(req, rep, 2);
    if (r != Result::Success) return r;
    r = (Result)rep[3];
    if (ok(r)) value = (int32_t)codec::get_u32(&rep[4]);
    return r;
}

Result Motor::retrieve_config(ConfFloat item, float& value)
{
    uint8_t req[8] = {(uint8_t)Command::RetrieveConfig, (uint8_t)ConfType::Float, (uint8_t)item};
    uint8_t rep[8];
    Result r = transact(req, rep, 2);
    if (r != Result::Success) return r;
    r = (Result)rep[3];
    if (ok(r)) value = codec::get_f32(&rep[4]);
    return r;
}

Result Motor::set_can_protocol_mit(bool mit)
{
    return modify_config(ConfInt::CanProtocol, mit ? 1 : 0);
}

// ------------------------------------------------------------------ control

Result Motor::start()        { return simple(Command::StartMotor); }
Result Motor::stop()         { return simple(Command::StopMotor); }
Result Motor::stop_control() { return simple(Command::StopControl); }

Result Motor::control(Command cmd, float value, uint32_t duration_ms)
{
    uint8_t req[8] = {(uint8_t)cmd};
    codec::put_f32(&req[1], value);
    if (duration_ms == 0) duration_ms = default_duration_ms();
    codec::put_u24(&req[5], duration_ms);
    uint8_t rep[8];
    Result r = transact(req, rep);
    if (r != Result::Success) return r;

    r = (Result)rep[1];
    if (ok(r))
    {
        std::lock_guard<std::mutex> lock(mtx_);
        feedback_ = codec::decode_feedback(rep, torque_constant_, gear_ratio_);
    }
    return r;
}

void Motor::set_default_duration_ms(uint32_t ms)
{
    if (ms == 0) return;
    std::lock_guard<std::mutex> lock(mtx_);
    default_duration_ms_ = ms > 0xFFFFFF ? 0xFFFFFF : ms;
}

uint32_t Motor::default_duration_ms() const
{
    std::lock_guard<std::mutex> lock(mtx_);
    return default_duration_ms_;
}

Result Motor::torque_control(float torque_nm, uint32_t duration_ms)
{
    return control(Command::TorqueControl, torque_nm, duration_ms);
}

Result Motor::speed_control(float speed_rpm, uint32_t duration_ms)
{
    return control(Command::SpeedControl, speed_rpm, duration_ms);
}

Result Motor::position_control(float position_rad, uint32_t duration_ms)
{
    return control(Command::PositionControl, position_rad, duration_ms);
}

Result Motor::position_control_deg(float position_deg, uint32_t duration_ms)
{
    return position_control(position_deg * (float)M_PI / 180.0f, duration_ms);
}

// --------------------------------------------------------------- parameters

Result Motor::modify_param(Param p, uint32_t value)
{
    uint8_t req[8] = {(uint8_t)Command::ModifyParam, (uint8_t)p};
    codec::put_u32(&req[4], value);
    uint8_t rep[8];
    Result r = transact(req, rep, 1);
    return r == Result::Success ? (Result)rep[2] : r;
}

Result Motor::retrieve_param(Param p, uint32_t& value)
{
    uint8_t req[8] = {(uint8_t)Command::RetrieveParam, (uint8_t)p};
    uint8_t rep[8];
    Result r = transact(req, rep, 1);
    if (r != Result::Success) return r;
    r = (Result)rep[2];
    if (ok(r)) value = codec::get_u32(&rep[4]);
    return r;
}

// ------------------------------------------------------------------- status

Result Motor::get_version(uint32_t& version)
{
    uint8_t req[8] = {(uint8_t)Command::GetVersion};
    uint8_t rep[8];
    Result r = transact(req, rep);
    if (r != Result::Success) return r;
    r = (Result)rep[1];
    if (ok(r)) version = codec::get_u32(&rep[4]);
    return r;
}

Result Motor::get_fault(uint8_t& faults)
{
    uint8_t req[8] = {(uint8_t)Command::GetFault};
    uint8_t rep[8];
    Result r = transact(req, rep);
    if (r != Result::Success) return r;
    r = (Result)rep[1];
    if (ok(r)) faults = rep[2];
    return r;
}

Result Motor::ack_fault() { return simple(Command::AckFault); }

Result Motor::retrieve_indicator(Indicator ind, float& value)
{
    uint8_t req[8] = {(uint8_t)Command::RetrieveIndicator, (uint8_t)ind};
    uint8_t rep[8];
    Result r = transact(req, rep, 1);
    if (r != Result::Success) return r;
    r = (Result)rep[2];
    if (ok(r)) value = codec::get_f32(&rep[4]);
    return r;
}

Result Motor::calibrate(Calibration type)
{
    // Reply: [0xB5 (0xB4 in the spec), CaliType, RES, ...]
    uint8_t req[8] = {(uint8_t)Command::Calibrate, (uint8_t)type};
    uint8_t rep[8];
    Result r = transact(req, rep, 1);
    return r == Result::Success ? (Result)rep[2] : r;
}

Result Motor::enter_firmware_update()
{
    if (!can_ || !can_->isOpen()) return Result::BusError;
    struct can_frame tx {};
    tx.can_id = id_;
    tx.can_dlc = 8;
    tx.data[0] = (uint8_t)Command::UpdateFirmware;
    return can_->sendFrame(tx) ? Result::Success : Result::BusError;
}

// -------------------------------------------------------------- convenience

Result Motor::position_rad(float& rad)
{
    return retrieve_indicator(Indicator::OutputMechAngle, rad);
}

Result Motor::position_deg(float& deg)
{
    float rad;
    Result r = position_rad(rad);
    if (ok(r)) deg = rad * 180.0f / (float)M_PI;
    return r;
}

Result Motor::position_rad(std::atomic<float>& rad)
{
    float v;
    Result r = position_rad(v);
    if (ok(r)) rad.store(v);
    return r;
}

Result Motor::position_deg(std::atomic<float>& deg)
{
    float v;
    Result r = position_deg(v);
    if (ok(r)) deg.store(v);
    return r;
}

Result Motor::speed_rpm(float& rpm)
{
    return retrieve_indicator(Indicator::OutputSpeed, rpm);
}

Result Motor::speed_rad_s(float& rad_s)
{
    float rpm;
    Result r = speed_rpm(rpm);
    if (ok(r)) rad_s = rpm * 2.0f * (float)M_PI / 60.0f;
    return r;
}

Result Motor::bus_voltage(float& volts)
{
    return retrieve_indicator(Indicator::BusVoltage, volts);
}

} // namespace steadywin2
