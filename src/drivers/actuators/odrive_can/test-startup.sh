#!/usr/bin/env bash
# Exercise the board hook and the actual CAN startup gate without hardware.
set -euo pipefail
cd "$(dirname "$0")"
work=$(mktemp -d)
trap 'rm -rf -- "$work"' EXIT
param() { case "$*" in
  "compare -s ODRV_BAL_SHDW 0") [[ $shadow == 0 ]] ;;
  "compare SYS_HITL 0") [[ $hil == 0 ]] ;;
  "compare COM_ARM_ON_BOOT 0") [[ $autoarm == 0 ]] ;;
  *) exit 2 ;;
esac; }
# NSH uses set NAME VALUE, unlike the host shell.
set() { [[ $1 == RON_BOOT ]] && printf -v RON_BOOT '%s' "$2"; }
ron_estimator() { calls+=" estimator:$*"; [[ $fail != estimator ]]; }
ron_mixer() { calls+=" mixer:$*"; [[ $fail != mixer ]]; }
ron_controller() { calls+=" controller:$*"; [[ $fail != controller ]]; }
odrive_can() { calls+=" can:$*"; }
check() {
  shadow=$1 hil=$2 autoarm=$3 fail=$4 calls=""
  source ../../../../boards/px4/fmu-v5/init/rc.board_extras
  [[ "$calls" == "$5" ]]
}
check 0 0 0 none ' estimator:start mixer:start controller:start can:start boot confirm'
check 0 1 0 none ''
check 1 0 0 none ''
check 0 0 1 none ''
check 0 0 0 estimator ' estimator:start'
check 0 0 0 mixer ' estimator:start mixer:start'
check 0 0 0 controller ' estimator:start mixer:start controller:start'
cat >"$work/boot.cpp" <<'CPP'
#include "Session.hpp"
#include "CANSimple.hpp"
#include <cassert>
#include <initializer_list>
struct Driver {
 bool _boot_poll=false; struct {int result=0;} _clear; struct {bool isolated=false; uint64_t requested{}; bool confirmed(uint64_t) const{return requested!=0;}} _link[2];
 uint64_t _boot_gap{};
 struct {uint64_t timestamp{};bool clear_ready{};} _diag;
 struct {uint64_t timestamp{};} _pending_clear;
 bool stale=false;
 bool expired=false;
 bool watchdog_pair(uint64_t,bool *waiting) const {*waiting=stale && expired;return !stale && (expired || _clear.result==1);}
 bool _boot_wait=true, _revoked=false, changed=false, disarmed=true, healthy=true;
 int _fault_id=0, reports=0, links=0;
 struct {bool trip=false;} _detail[2]{};
 struct {odrive_can::Heartbeat heartbeat{}; uint64_t encoder_timestamp{},heartbeat_timestamp{};} _axes[2]{};
 bool session_disarmed(){return disarmed;}
 bool configuration_changed(){return changed;}
 bool axes_ready(uint64_t){return healthy;}
 void diagnostics(uint64_t,bool clear){assert(clear==(_boot_poll && !_revoked && !_boot_gap));reports++;}
 void report_feedback(uint64_t){}
 void service_links(uint64_t){links++;}
 void tick(uint64_t now){
CPP
sed -n '/A separately powered controller/,/^	service_links(now);/p' ODriveCAN.cpp >> "$work/boot.cpp"
cat >>"$work/boot.cpp" <<'CPP'
 }
};
int main(){
 using namespace ron;
 assert(boot_session(0,0,false)==Session::Monitor);
 assert(boot_session(0,0,true)==Session::Monitor);
 assert(boot_session(1,0,true)==Session::Hardware);
 assert(boot_session(1,0,false)==Session::Off);
 assert(boot_session(1,1,true)==Session::Off);
 assert(boot_session(2,0,true)==Session::Off);
 Driver d;
 d.tick(1000000);d.tick(100000000);
 assert(d._boot_wait && !d.links && d.reports==2);
 for(auto &axis:d._axes){axis.heartbeat.axis_state=1;axis.encoder_timestamp=100000000;}
 for(int i=0;i<6;i++){
   auto test=d;
   if(i==0)test.disarmed=false;
   if(i==1)test.changed=true;
   if(i==2)test.healthy=false;
   if(i==3)test._axes[0].heartbeat.axis_state=8;
   if(i==4)test._axes[1].encoder_timestamp=1;
   if(i==5)test._detail[0].trip=true;
   test.tick(100001000);
   assert(test._boot_wait && !test.links && test._revoked==(i<2));
 }
 auto recovering=d;
 recovering.expired=true;recovering.healthy=false;
 recovering.tick(100001000);
 assert(recovering._boot_wait && recovering._boot_poll && recovering.links==1);
 for(int i=0;i<4;++i){
   auto blocked=recovering;
   if(i==0)blocked.disarmed=false;
   if(i==1)blocked.changed=true;
   if(i>=2){blocked.expired=false;blocked.healthy=true;blocked._clear.result=i==2?0:5;}
   blocked.tick(100002000);
   assert(blocked._revoked && blocked._boot_wait && blocked.links==1);
 }
 {
   auto gap=recovering;
   gap._pending_clear.timestamp=100000000;
   gap._diag={100000000,true};
   gap.stale=true;
   gap.tick(100002000);
   assert(gap._boot_wait && gap._boot_gap && !gap._revoked && gap.links==1);
   assert(!gap._pending_clear.timestamp && !gap._diag.timestamp);
   gap.stale=false;
   for(auto &axis:gap._axes)axis.encoder_timestamp=axis.heartbeat_timestamp=100003000;
   gap._link[0].requested=100003000;
   gap.tick(100004000);
   assert(gap._boot_gap && !gap._revoked && gap._boot_wait);
   gap._link[1].requested=100005000;
   gap.tick(100006000);
   assert(!gap._boot_gap && !gap._revoked && gap._boot_wait && gap._boot_poll);
 }
 recovering.expired=false;recovering.healthy=true;recovering._clear.result=1;
 recovering.tick(100002000);
 assert(recovering._boot_wait && recovering._boot_poll);
 recovering._clear.result=2;
 recovering.tick(100003000);
 assert(!recovering._boot_wait && !recovering._boot_poll && !recovering._revoked);
 d.tick(100001000);
 assert(!d._boot_wait && d.links==1);
 d.healthy=false;d.tick(200000000);
 assert(!d._boot_wait && d.links==2);
}
CPP
g++ -I. -std=c++17 -Wall -Wextra -Werror "$work/boot.cpp" -o "$work/boot"
"$work/boot"
echo 'Startup checks passed'

# Include the two active conditions at the actual source location in rcS.
build=../../../../build/px4_fmu-v5_ron
depth=$(sed -n 's/^CONFIG_NSH_NESTDEPTH=//p' "$build"/ron-os-*/nuttx/.config)
awk -v limit="$depth" '
 FNR==NR {
   if ($1=="if") level++
   if ($1=="fi") level--
   if ($1=="." && $2=="$BOARD_RC_EXTRAS") base=level
   next
 }
 $1=="if" {nested++; if(nested+base>=limit) bad=1}
 $1=="fi" {nested--}
 END {if (!limit || !base || nested || bad) exit 1}
' "$build/etc/init.d/rcS" "$build/etc/init.d/rc.board_extras"
echo 'NSH combined nesting verified'
