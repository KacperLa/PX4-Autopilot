/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "CANSimple.hpp"

#include <gtest/gtest.h>

using namespace odrive_can;

TEST(CANSimple, StandardIdentifier)
{
	EXPECT_EQ(make_id(3, Command::SetInputVelocity), 0x6d);
	EXPECT_EQ(node_id(0x6d), 3);
	EXPECT_EQ(command(0x6d), Command::SetInputVelocity);
}

TEST(CANSimple, VelocityEncoding)
{
	const Frame frame = set_input_velocity(1, -2.5f, 0.125f);
	EXPECT_EQ(frame.id, 0x2d);
	EXPECT_EQ(frame.length, 8);
	EXPECT_FLOAT_EQ(get_le<float>(&frame.data[0]), -2.5f);
	EXPECT_FLOAT_EQ(get_le<float>(&frame.data[4]), 0.125f);
}

TEST(CANSimple, TorqueEncoding)
{
	const Frame frame = set_input_torque(2, 0.75f);
	EXPECT_EQ(frame.id, 0x4e);
	EXPECT_EQ(frame.length, 4);
	EXPECT_FLOAT_EQ(get_le<float>(&frame.data[0]), 0.75f);
}

TEST(CANSimple, PositionEncoding)
{
	const Frame frame = set_input_position(2, 4.0f, -0.25f, 0.125f);
	EXPECT_EQ(frame.id, 0x4c);
	EXPECT_EQ(frame.length, 8);
	EXPECT_FLOAT_EQ(get_le<float>(&frame.data[0]), 4.0f);
	EXPECT_EQ(get_le<int16_t>(&frame.data[4]), -250);
	EXPECT_EQ(get_le<int16_t>(&frame.data[6]), 125);
}

TEST(CANSimple, HeartbeatParsingAndHealth)
{
	Frame frame{make_id(1, Command::Heartbeat), 8, {}};
	put_le<uint32_t>(&frame.data[0], 0u);
	frame.data[4] = static_cast<uint8_t>(AxisState::ClosedLoopControl);
	frame.data[7] = 0x80; // trajectory_done is not an error

	Heartbeat heartbeat{};
	ASSERT_TRUE(parse_heartbeat(frame, heartbeat));
	EXPECT_TRUE(heartbeat.healthy());
	EXPECT_EQ(heartbeat.axis_state, static_cast<uint8_t>(AxisState::ClosedLoopControl));

	frame.data[6] = 1;
	ASSERT_TRUE(parse_heartbeat(frame, heartbeat));
	EXPECT_FALSE(heartbeat.healthy());
}

TEST(CANSimple, EncoderParsing)
{
	Frame frame{make_id(0, Command::GetEncoderEstimates), 8, {}};
	put_le<float>(&frame.data[0], 12.25f);
	put_le<float>(&frame.data[4], -1.5f);

	EncoderEstimates estimates{};
	ASSERT_TRUE(parse_encoder_estimates(frame, estimates));
	EXPECT_FLOAT_EQ(estimates.position_turns, 12.25f);
	EXPECT_FLOAT_EQ(estimates.velocity_turns_s, -1.5f);
}
