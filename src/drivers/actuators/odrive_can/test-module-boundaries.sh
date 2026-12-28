#!/usr/bin/env bash
# Run after linking the unified FMUv5 image. Check compiled topic dependencies.
set -euo pipefail
cd "$(dirname "$0")"
build=${1:-../../../../build/px4_fmu-v5_ron}
libs="$build/src/drivers/actuators/odrive_can"
topics() {
    arm-none-eabi-nm -u "$libs/lib$1.a" | awk '$2 ~ /^__orb_/ {print substr($2,7)}' | LC_ALL=C sort -u
}
driver=$(topics drivers__actuators__odrive_can)
controller=$(topics modules__ron_controller)
if grep -qx battery_status <<<"$driver"; then echo "Unexpected battery publisher in CAN driver" >&2; exit 1; fi
for topic in ron_odometry ron_control_sample ron_sim_reply vehicle_attitude vehicle_angular_velocity manual_control_setpoint ron_balance_cg; do
    if grep -qx "$topic" <<<"$driver"; then echo "CAN driver depends on $topic" >&2; exit 1; fi
    grep -qx "$topic" <<<"$controller"
done
for topic in ron_drive_command ron_drive_feedback actuator_armed vehicle_status; do
    grep -qx "$topic" <<<"$driver"
    grep -qx "$topic" <<<"$controller"
done
diff -u <(printf '%s\n' ron_effort ron_wheel_demand) <(topics modules__ron_mixer)
diff -u <(printf '%s\n' ron_drive_feedback ron_odometry vehicle_attitude vehicle_visual_odometry) <(topics modules__ron_estimator)
symbols=$(arm-none-eabi-nm "$build/px4_fmu-v5_ron.elf")
for module in ron_controller ron_estimator ron_mixer odrive_can; do
    grep -q " ${module}_main$" <<<"$symbols"
done
echo 'Unified module boundaries verified'
