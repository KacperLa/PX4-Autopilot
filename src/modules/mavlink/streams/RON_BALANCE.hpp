#pragma once
#include <uORB/topics/wheel_encoders.h>
#include <uORB/topics/ron_odometry.h>
#include <drivers/actuators/odrive_can/Odometry.hpp>
#include <uORB/topics/ron_balance_trace.h>
#include <uORB/topics/ron_drive_status.h>

#include <uORB/topics/ron_balance_status.h>
#include <drivers/actuators/odrive_can/BalanceWire.hpp>

class MavlinkStreamRonBalance : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *link) { return new MavlinkStreamRonBalance(link); }
	static constexpr const char *get_name_static() { return "RON_BALANCE"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_TUNNEL; }
	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }
	unsigned get_size() override
	{
		const unsigned packets = unsigned(_sub.advertised()) + unsigned(_trace.advertised()) + unsigned(_drive.advertised())
					 + unsigned(_odom.advertised()) + unsigned(_wheels.advertised());
		return packets * (MAVLINK_MSG_ID_TUNNEL_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES);
	}

private:
	explicit MavlinkStreamRonBalance(Mavlink *link) : MavlinkStream(link) {}
	uORB::Subscription _sub{ORB_ID(ron_balance_status)};

	uORB::Subscription _drive{ORB_ID(ron_drive_status)};
	uORB::Subscription _odom{ORB_ID(ron_odometry)};
	uORB::Subscription _wheels{ORB_ID(wheel_encoders)};
	unsigned _side{0};
	uint64_t _capture_report{};
	uORB::Subscription _trace{ORB_ID(ron_balance_trace)};

	bool send() override
	{
		ron_balance_status_s status{};

		if (_mavlink->get_protocol() != Protocol::SERIAL || strcmp(_mavlink->_device_name, CONFIG_BOARD_SERIAL_TEL1) != 0
		    || _mavlink->getProtocolVersion() != 2) {
			return false;
		}

		mavlink_tunnel_t packet{};
		packet.target_system = _mavlink->get_system_id();
		packet.target_component = ron::Companion;
		bool sent = false;
		// A bench session can publish traces without any balance status.
		// Prioritize alternating drive reports, even with just one free slot.
		const auto available = [this]() {
			return _mavlink->get_free_tx_buf() >= MAVLINK_MSG_ID_TUNNEL_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
		};
		ron_drive_status_s drive{};

		if (available() && _drive.update(&drive)) {
			packet.payload_length = ron::DriveLength;
			ron::encode_drive(drive, _side, packet.payload);
			_side ^= 1;
			mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
			sent = true;
		}

		if (available() && _sub.update(&status)) {
			memset(packet.payload, 0, sizeof(packet.payload));
			packet.payload_length = ron::StatusLength;
			ron::encode(status, packet.payload);
			mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
			sent = true;
		}

		ron_odometry_s odom{};
		if (available()
		    && _odom.update(&odom) && hrt_elapsed_time(&odom.timestamp) < 120000) {
			memset(packet.payload, 0, sizeof(packet.payload));
			packet.payload_length = 60;
			ron::encode_odom(odom, packet.payload);
			sent = true;
			mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
		}
		wheel_encoders_s wheels{};
		if (available()
		    && _wheels.update(&wheels) && wheels.timestamp && hrt_elapsed_time(&wheels.timestamp) < 120000) {
			memset(packet.payload, 0, sizeof(packet.payload));
			packet.payload_length = ron::WheelsLength;
			ron::encode_wheels(wheels, packet.payload);
			mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
			sent = true;
		}


		ron_balance_trace_s trace{};

		if (available() && _trace.updated() && _trace.copy(&trace) && trace.timestamp
		    && hrt_elapsed_time(&trace.timestamp) < 120000) {
			memset(packet.payload, 0, sizeof(packet.payload));
			packet.payload_length = ron::TraceLength;
			ron::encode_trace(trace, packet.payload);
			mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);

			if (available() && trace.timestamp - _capture_report >= 100000) {
				_capture_report = trace.timestamp;
				memset(packet.payload, 0, sizeof(packet.payload));
				packet.payload_length = 15;
				memcpy(packet.payload, "RBI1", 4);
				memcpy(packet.payload + 4, &trace.timestamp, 8);
				memcpy(packet.payload + 12, &trace.capture_ms, 2);
				packet.payload[14] = trace.capture_phase;
				mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
			}
			sent = true;
		}

		return sent;
	}
};
