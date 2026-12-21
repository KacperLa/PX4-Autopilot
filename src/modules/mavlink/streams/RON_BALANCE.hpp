#pragma once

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
		return _sub.advertised() ? MAVLINK_MSG_ID_TUNNEL_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamRonBalance(Mavlink *link) : MavlinkStream(link) {}
	uORB::Subscription _sub{ORB_ID(ron_balance_status)};

	bool send() override
	{
		ron_balance_status_s status{};

		if (_mavlink->get_protocol() != Protocol::SERIAL || strcmp(_mavlink->_device_name, CONFIG_BOARD_SERIAL_TEL1) != 0
		    || _mavlink->getProtocolVersion() != 2 || !_sub.update(&status)) {
			return false;
		}

		mavlink_tunnel_t packet{};
		packet.target_system = _mavlink->get_system_id();
		packet.target_component = ron::Companion;
		packet.payload_length = ron::StatusLength;
		ron::encode(status, packet.payload);
		mavlink_msg_tunnel_send_struct(_mavlink->get_channel(), &packet);
		return true;
	}
};
