// Host harness for the exact same virtual bus and Rust ABI used on FMU-v5.
#include "VirtualDrive.hpp"
#include "Odometry.hpp"
static ron::VirtualDrive bus;
extern "C" void virtual_step(uint8_t *packet)
{

    static uint32_t state[17];
    bus.step(state, packet);
}

// Host capture of the firmware publication, using only decoded CAN and IMU inputs.
static int odometry(uint32_t seq, float pitch, float yaw, float *out, uint8_t *wire)
{
    static ron::Odometry odom;
    if (!seq) { odom = {}; }
    const auto &r = bus.wheels[0];
    const auto &l = bus.wheels[1];
    const uint64_t now = 1 + uint64_t(seq) * 4000;
    const ron::OdomSample sample{r.encoder_timestamp, l.encoder_timestamp, now,
        r.encoder.position_turns, l.encoder.position_turns, pitch, yaw, .0885f, .235f,
        1, -1, 0, uint32_t(!bus.cause[0] && !bus.cause[1])};
    struct {
        uint64_t timestamp, timestamp_sample, segment_start;
        float x_m, y_m, yaw_rad, speed_m_s, yaw_rate_rad_s, wheel_yaw_delta_rad, yaw_residual_rad;
        bool valid;
    } m{};
    const bool updated = odom.update(now, sample, m);
    m.timestamp = now;
    if (wire) { ron::encode_odom(m, wire); }
    if (!updated || !m.valid || m.timestamp_sample != now || m.segment_start != 1) {
        return 0;
    }
    out[0] = m.x_m;
    out[1] = m.y_m;
    out[2] = m.yaw_rad;
    return 1;
}

extern "C" int virtual_odometry(uint32_t seq, float pitch, float yaw, float *out)
{
    return odometry(seq, pitch, yaw, out, nullptr);
}

extern "C" void virtual_reply(uint8_t *p)
{
    uint32_t seq;
    float lean, yaw, xyz[3];
    memcpy(&seq, p + 4, 4);
    memcpy(&lean, p + 8, 4);
    memcpy(&yaw, p + 92, 4);
    virtual_step(p);
    memcpy(p, "RVO2", 4);
    odometry(seq, -lean, yaw, xyz, p + 56);
}
