#!/usr/bin/env bash
# Compile the production diagnostics routine with fake uORB, time and CAN.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
cat > "$work/test.cpp" <<'CPP'
#include "Session.hpp"
#include "BalanceCg.hpp"
#include "DriveLink.hpp"
#include "DriveDiagnostics.hpp"
#include "DiagnosticRequest.hpp"
#include <cassert>
#include <initializer_list>
using hrt_abstime = uint64_t;
static uint64_t now_us = 1000000;
static uint64_t hrt_absolute_time() { return now_us; }
CPP
for msg in RonDriveClear RonDriveStatus; do
    [[ "$msg" == RonDriveClear ]] && name=ron_drive_clear_s || name=ron_drive_status_s
    echo "struct $name {"
    sed -nE 's/^(uint[0-9]+|float32)(\[[0-9]+\])? ([a-z0-9_]+).*/\1_t \3\2{};/p' "../../../../msg/$msg.msg" | sed 's/float32_t/float/'
    echo '};'
done >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'
struct ron_drive_command_s {
    uint64_t timestamp{}, session{};
    uint8_t state{},fault{},gate{};
    bool authorized{};
    struct {unsigned inhibits{};} trace;
};
struct ODriveCAN {
    bool disarmed=true, _boot_wait{}, _saw_disarm=true;
    struct {bool changed{}; bool updated(){return changed;}} _parameter_update_sub;
    struct {ron_drive_command_s cmd{}; void copy(ron_drive_command_s *p){*p=cmd;}} _command_sub;
    uint64_t _session_id=1,_last_command=1,_first_feedback=1,_last_control_update=1,_last_output_update=1,_last_idle_command=1;
    unsigned snapshots{};
    bool configuration_changed(){return _config_changed;}
    bool session_disarmed(){return disarmed;}
    bool axes_ready(uint64_t){return _axes[0].heartbeat.healthy() && _axes[1].heartbeat.healthy();}
    void publish_snapshot(uint64_t){snapshots++;}
    bool balance_clear_ready(uint64_t);
    void restart_disarmed(uint64_t);
    enum class DriverState {Disarmed, Waiting, Active, FaultLatched};
    DriverState _state{DriverState::Disarmed};
    ron::Session _session{ron::Session::Recover};
    static constexpr unsigned AxisCount=2;
    struct { int get() const {return 300;} } _param_heartbeat_timeout_ms;
    struct Axis {
        float applied_setpoint{};
        odrive_can::Heartbeat heartbeat{};
        odrive_can::EncoderEstimates encoder{};
        uint64_t heartbeat_timestamp{}, encoder_timestamp{};
    } _axes[2];
    ron::DriveDetail _detail[2]{};
    ron::DriveLink _link[2]{};
    ron::ClearGuard _clear{};
    ron_drive_clear_s _pending_clear{};
    ron_drive_status_s _diag{};
    struct { void publish(const ron_drive_status_s &){} } _diag_pub;
    struct {
        ron_drive_clear_s req{};
        bool update(ron_drive_clear_s *r) { *r=req; req={}; return r->timestamp!=0; }
    } _clear_sub;
    uint8_t _fault_id{},_poll_index{};
    char _fault_reason[64]{};
    uint64_t _last_detail_request{};
    uint32_t _rx_frame_count{},_tx_error_count{};
    bool _clear_window{},write_ok{true};
    unsigned clears{}, details{};
    bool _details_requested{}, _revoked{}, _config_changed{};
    uint64_t _details_until{};
    uint8_t configured_node(unsigned i){return i;}
    bool transmit(const odrive_can::Frame &f){
        if (_clear_window) {
            assert(f.id==0x18 && !f.remote_request && !f.length);
            ++clears;
            return write_ok;
        }
        assert(ron::diagnostic_request(f,0,1)); ++details;
        return true;
    }
    struct Param {int v; int get() const {return v;}} _param_balance{1}, _param_control_mode{1};
    bool configuration_valid() const {return true;}
    bool watchdog_pair(uint64_t,bool *waiting=nullptr) const;
    void diagnostics(uint64_t,bool);
    void hb(unsigned i, uint32_t error=0){
        auto &a=_axes[i];
        a.heartbeat.axis_error=error;
        a.heartbeat.axis_state=1;
        a.heartbeat_timestamp=now_us;
        _detail[i].heartbeat(now_us,a.heartbeat);
    }
    void tick(bool safe=true){
        diagnostics(now_us,safe);
        assert(!_clear_window && (_state==DriverState::Disarmed || _state==DriverState::FaultLatched));
        now_us+=4000;
    }
    void request(){
        _clear_sub.req={now_us,_diag.timestamp,0,1};
    }
};
CPP
sed -n '/^bool ODriveCAN::watchdog_pair(/,/^}/p; /^bool ODriveCAN::balance_clear_ready(/,/^}/p; /^void ODriveCAN::restart_disarmed(/,/^}/p' ODriveCAN.cpp >> "$work/test.cpp"
sed -n '/^void ODriveCAN::diagnostics(/,/^}/p' Balance.cpp >> "$work/test.cpp"
cat >> "$work/test.cpp" <<'CPP'
int main(){
    using State=ODriveCAN::DriverState;
    for(uint8_t id:{1,2,3,4,5,6,7,8,9,11,12,13}) {
        ODriveCAN d;
        d._state=State::FaultLatched; d._session=ron::Session::Hardware;
        d._revoked=true; d._fault_id=id; d._clear.sent=1; d._clear.result=2;
        d._command_sub.cmd={now_us,1,3,id,0,false,{}};
        for(auto &link:d._link){link.requested=now_us-500;link.reply(now_us);}
        for(auto &a:d._axes)a.encoder_timestamp=now_us;
        d.hb(0); d.hb(1); d.tick(false); assert(d._diag.clear_ready && d._revoked);
        d.request();
        for(int i=0;i<24;i++){
            auto b=d;
            if(i==0)b._fault_id=255;
            if(i==1)b.disarmed=false;
            if(i==2)b._link[1].isolated=true;
            if(i==3)b._link[0].stopping=1;
            if(i==4)b._command_sub.cmd.timestamp=1;
            if(i==5)b._command_sub.cmd.trace.inhibits=64;
            if(i==6)b._command_sub.cmd.authorized=true;
            if(i==7)b._axes[1].encoder.velocity_turns_s=0.04f;
            if(i==8)b._axes[0].heartbeat.axis_state=8;
            if(i==9)b.hb(0,2048);
            if(i==10)b._clear_sub.req.echo--;
            if(i==11)b._parameter_update_sub.changed=true;
            if(i==12)b._clear_sub.req.left=0;
            if(i==13)b._command_sub.cmd.session++;
            if(i==14)b._axes[1].encoder_timestamp=1;
            if(i==15)b._link[1].answered=1;
            if(i==16)b._axes[0].applied_setpoint=0.01f;
            if(i==17)b._command_sub.cmd.gate=2;
            if(i==18)b._config_changed=true;
            if(i==19)b._boot_wait=true;
            if(i==20)b._command_sub.cmd.fault=id==5?13:5;
            if(i==21)b._diag.fault=id==5?13:5;
            if(i==22)b._fault_id=b._diag.fault=b._command_sub.cmd.fault=10;
            if(i==23)b._link[0].failed_at=now_us;
            b.diagnostics(now_us,false);
            assert(b._revoked && b._state==State::FaultLatched && !b.clears && !b.snapshots);
        }
        d.diagnostics(now_us,false);
        assert(!d._revoked && !d._saw_disarm && !d._fault_id && d._state==State::Disarmed);
        assert(d._session_id==now_us && !d._last_command && !d._first_feedback && d.snapshots==1);
        assert(!d.clears && !d.details && d._clear.sent==1 && !d._diag.clear_ready);
        d.request(); d.tick(false); assert(d.snapshots==1 && !d.clears);
    }
    for (unsigned side:{0u,1u}) {
        ODriveCAN d;
        d._session=ron::Session::Hardware;
        for(auto &link:d._link){link.requested=now_us-500;link.reply(now_us);}
        for(auto &a:d._axes)a.encoder_timestamp=now_us;
        d.hb(side,2048); d.hb(1-side);
        assert(d.watchdog_pair(now_us));
        d.tick(); assert(!d.clears && d._diag.clear_ready);
        for(int i=0;i<12;i++){
            auto bad=d;
            if(i==0) bad._revoked=true;
            if(i==1) bad._config_changed=true;
            if(i==2) bad._axes[side].encoder_timestamp=1;
            if(i==3) bad._axes[side].encoder.velocity_turns_s=__builtin_nanf("");
            if(i==4) bad._axes[side].heartbeat.axis_state=8;
            if(i==5) bad._link[side].isolated=true;
            if(i==6) bad._axes[side].heartbeat.motor_flags=1;
            if(i==7) {bad.hb(side,2049); bad.hb(side,2048);}
            if(i==8) bad._state=State::Active;
            if(i==9) bad._param_balance.v=0;
            if(i==10) bad._detail[side].value[0]=2;
            if(i==11) bad._axes[side].heartbeat_timestamp=1;
            bool waiting=true;
            assert(!bad.watchdog_pair(now_us,&waiting));
            assert(waiting==(i==2 || i==11));
            if(waiting){
                bad._clear.sent=now_us;
                assert(!bad.watchdog_pair(now_us,&waiting) && !waiting);
            }
            bad.request(); bad.diagnostics(now_us,false); assert(!bad.clears);
        }
        for(float v:{-0.03f,0.03f,-0.25f,0.25f}){
            auto moving=d;
            moving._axes[side].encoder.velocity_turns_s=v;
            bool waiting=true;
            assert(moving.watchdog_pair(now_us,&waiting) && !waiting);
        }
        d._axes[side].encoder.velocity_turns_s=-0.25f;
        d.request(); d.tick(d.watchdog_pair(now_us)); assert(d.clears==1);
        d.hb(side); d.tick(d.watchdog_pair(now_us)); assert(d._clear.result==1);
        d.hb(1-side); d.tick(d.watchdog_pair(now_us));
        assert(d._clear.result==2 && d._state==State::Disarmed);
        d.hb(side,2048); d.request(); d.tick(d.watchdog_pair(now_us)); assert(d.clears==1);
    }
    char start[]="start", recover[]="recover", confirm[]="confirm";
    char *args[]={start,recover,confirm};
    assert(ron::select_session(2,args)==ron::Session::Off);
    const auto session=ron::select_session(3,args);
    assert(session==ron::Session::Recover && !ron::can_write(session));
    assert(ron::telemetry(session) && ron::compatible(session,0,0));
    assert(!ron::compatible(session,1,0) && !ron::compatible(session,0,1));
    for(auto mode:{ron::Session::Query,ron::Session::Recover,ron::Session::Monitor}) {
        ODriveCAN d;
        d._session=mode;
        for(auto &l:d._link){l.requested=now_us-500; l.reply(now_us);}
        for(unsigned n=0;n<1000;n++){
            d.hb(0);d.hb(1);
            if(n==300 || n==700) d._details_requested=true;
            d.tick();
            for(unsigned i:{0u,1u}) {
                assert(!(d._diag.valid[i]&16) && d._diag.bus_ms[i]==UINT16_MAX);
                assert(std::isnan(d._diag.voltage[i]) && std::isnan(d._diag.current[i]));
            }
            if(n<300) assert(!d.details);
            if(n==699) assert(d.details==(mode==ron::Session::Monitor ? 0u:4u));
        }
        assert(!d.clears && d.details==(mode==ron::Session::Monitor ? 0u:8u));
    }
    for(unsigned side:{0u,1u}) for(unsigned fault:{2048u,256u,0x80000000u}){
        ODriveCAN d;
        d.tick();
        for(auto &link:d._link){link.requested=now_us-500;link.reply(now_us);}
        d.hb(side,fault); d.hb(1-side); d.tick();
        assert(d._diag.clear_ready && d._state==State::FaultLatched && !d.clears);
        d.request();
        for(int i=0;i<6;++i){
            auto bad=d;
            if(i==0) bad._clear_sub.req.left=2;
            if(i==1) bad.hb(side,42);
            if(i==2) bad._axes[0].heartbeat_timestamp=1;
            if(i==3) bad._clear_sub.req.echo--;
            if(i==5) bad._link[side].answered=0;
            bad.tick(i!=4);
            assert(!bad.clears && bad._state==State::FaultLatched);
        }
        // A normal health poll starts between the ready report and operator request.
        now_us=d._clear_sub.req.timestamp;
        auto polling=d;
        polling._link[side].query(now_us,now_us,false);
        polling.tick();
        assert(!polling.clears);
        auto delayed=polling;
        delayed._link[side].reply(now_us);
        delayed.tick();
        assert(delayed.clears==1 && delayed._clear.result==1);
        delayed.tick(); assert(delayed.clears==1);
        for(int n=0;n<6;++n){
            auto blocked=polling;
            auto &link=blocked._link[side];
            if(n==0) blocked.hb(side,42);
            if(n==1) link.isolated=true;
            if(n==2) blocked._axes[side].heartbeat_timestamp=1;
            if(n==3) blocked.hb(side);
            if(n==4) now_us+=24000;
            if(n==4) link.reply(now_us);
            blocked.tick(n!=5);
            assert(!blocked.clears && blocked._clear.result==3 && !blocked._pending_clear.timestamp);
            link.isolated=false; link.reply(now_us);
            blocked.tick(); assert(!blocked.clears);
        }
        // Give the original independent cases a fresh clock.
        now_us=d._clear_sub.req.timestamp;
        auto timeout=polling;
        for(int n=0;n<7;++n){timeout.request();timeout.tick();}
        assert(!timeout.clears && timeout._clear.result==3 && !timeout._pending_clear.timestamp);
        now_us=d._clear_sub.req.timestamp;
        auto failed=d; failed.write_ok=false; failed.tick();
        failed.hb(0);failed.hb(1);failed.tick();
        assert(failed._clear.result==4 && failed._state==State::FaultLatched);
        d.tick();assert(d.clears==1 && d._clear.result==1);
        auto missing=d; now_us+=310000; missing.tick();
        assert(missing._clear.result==5 && missing._state==State::FaultLatched);
        now_us-=314000;
        d.hb(side); d.tick();
        assert(d._clear.result==1 && d._state==State::FaultLatched);
        auto transient=d; transient.hb(side,1);transient.hb(side);transient.hb(1-side);transient.tick();
        assert(transient._clear.result==5 && transient._state==State::FaultLatched);
        d.hb(1-side);d.tick();
        assert(d._clear.result==2 && d._state==State::Disarmed && d._diag.fault==0);
        assert(d._diag.last_axis[side]==fault && d._diag.last_fault==3);
        d.hb(side,fault); d.tick(); d.request(); d.tick();
        assert(d._state==State::FaultLatched && d._clear.result==5 && d.clears==1);
        d.hb(0); d.hb(1);d.tick();assert(d._state==State::FaultLatched);
    }
}
CPP
g++ -std=c++17 -DRON_UNIFIED -Wall -Wextra -Werror -I. "$work/test.cpp" -o "$work/test"
"$work/test"
