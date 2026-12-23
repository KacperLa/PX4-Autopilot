// Host-only extension of the simulated CAN harness using generated PX4 topics.
#include "DriveContract.hpp"
#include <uORB/topics/ron_drive_command.h>
#include <uORB/topics/ron_drive_feedback.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/actuator_armed.h>
template<class T> struct TestTopic {
	T sample{};
	bool updated{};
	void copy(T *m) { *m = sample; }
	bool update(T *m) { copy(m); bool r = updated; updated = false; return r; }
	void publish(const T &m) { sample = m; updated = true; }
};
