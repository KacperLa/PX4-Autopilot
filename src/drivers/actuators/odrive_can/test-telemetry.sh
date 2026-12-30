#!/usr/bin/env bash
# Run the production stream against independent fake topics and serial backpressure.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat >"$work/test.cpp" <<'CPP'
#include <cassert>
#include <cstdint>
#include <cstring>
#include <vector>
#define CONFIG_BOARD_SERIAL_TEL1 "telemetry"
#define MAVLINK_MSG_ID_TUNNEL 385
#define MAVLINK_MSG_ID_TUNNEL_LEN 133
#define MAVLINK_NUM_NON_PAYLOAD_BYTES 12
#define ORB_ID(x) x
enum Topic {ron_balance_status,ron_drive_status,ron_balance_trace,ron_odometry,wheel_encoders};
bool pending[5]{};
struct Sample {uint64_t timestamp{1000000};uint16_t capture_ms{};uint8_t capture_phase{};};
using ron_balance_status_s=Sample; using ron_drive_status_s=Sample;
using ron_balance_trace_s=Sample; using ron_odometry_s=Sample; using wheel_encoders_s=Sample;
uint64_t now=1000000;
uint64_t hrt_elapsed_time(uint64_t *t){return now-*t;}
namespace uORB {
struct Subscription {
 Topic id;
 bool advertised() const {return true;}
 bool updated() const {return pending[id];}
 bool update(Sample *s){return updated() && copy(s);}
 bool copy(Sample *s){pending[id]=false; *s=Sample{}; return true;}
};
}
struct mavlink_tunnel_t {unsigned target_system,target_component,payload_length;uint8_t payload[128];};
namespace ron {
constexpr unsigned Companion=191,StatusLength=72,DriveLength=120,TraceLength=124,WheelsLength=28;
void encode(const Sample &,uint8_t*){}
void encode_drive(const Sample &,unsigned side,uint8_t*p){*p=side;}
void encode_trace(const Sample &,uint8_t*){}
void encode_odom(const Sample &,uint8_t*){}
void encode_wheels(const Sample &,uint8_t*){}
}
enum class Protocol {SERIAL};
struct Mavlink {
 const char *_device_name=CONFIG_BOARD_SERIAL_TEL1;
 int slots=0;
 Protocol get_protocol(){return Protocol::SERIAL;}
 int getProtocolVersion(){return 2;}
 int get_system_id(){return 1;}
 int get_free_tx_buf(){return slots*145;}
 Mavlink *get_channel(){return this;}
};
struct MavlinkStream {
 Mavlink *_mavlink;
 MavlinkStream(Mavlink*m):_mavlink(m){}
 virtual ~MavlinkStream()=default;
 virtual const char* get_name() const=0;
 virtual uint16_t get_id()=0;
 virtual unsigned get_size()=0;
 virtual bool send()=0;
};
std::vector<unsigned> sent;
void mavlink_msg_tunnel_send_struct(Mavlink*m,mavlink_tunnel_t*p){
 assert(m->slots>0); --m->slots;
 sent.push_back(p->payload_length==120?120+p->payload[0]:p->payload_length);
}
CPP
sed -n '/^class MavlinkStreamRonBalance/,$p' ../../../../src/modules/mavlink/streams/RON_BALANCE.hpp >>"$work/test.cpp"
cat >>"$work/test.cpp" <<'CPP'
int main(){
 Mavlink m;
 auto *stream=MavlinkStreamRonBalance::new_instance(&m);
 // Bench publishes trace without balance status. Recovery then needs both sides.
 pending[ron_balance_trace]=pending[ron_drive_status]=true;
 m.slots=1; assert(stream->send() && sent.back()==120);
 pending[ron_drive_status]=true;
 m.slots=1; assert(stream->send() && sent.back()==121);
 m.slots=1; assert(stream->send() && sent.back()==124);
 assert(!stream->send());
 pending[ron_balance_trace]=pending[ron_drive_status]=true;
 m.slots=0; assert(!stream->send());
 now+=200000;
 m.slots=2; assert(stream->send() && sent.back()==120 && m.slots==1);
 for(auto &p:pending)p=true;
 now=1000000;
 m.slots=5; assert(stream->send() && m.slots==0);
 pending[ron_balance_trace]=true; m.slots=2; assert(stream->send() && sent.back()==15);
 delete stream;
}
CPP
g++ -Wall -Wextra -Werror -std=c++17 "$work/test.cpp" -o "$work/test"
ulimit -c 0
"$work/test"
