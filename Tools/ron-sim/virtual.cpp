// Host harness for the exact same virtual bus and Rust ABI used on FMU-v5.
#include "VirtualDrive.hpp"
extern "C" void virtual_step(uint8_t *packet)
{
    static ron::VirtualDrive bus;
    static uint32_t state[17];
    bus.step(state, packet);
}
