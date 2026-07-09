// MAVLink телеметрия и команды

#include <MAVLink.h>
#include "core.h"

extern float stickTime;
extern float batteryV;

int mavSysId = 1;
Throttle mavSlow(2);
Throttle mavAtt(20);
Throttle mavRC(10);
Throttle mavMot(10);
Throttle mavIMU(15);

bool mavLinked = false;
String mavShellBuf;

void handleMavlink() {
	txMavlink();
	rxMavlink();
}

void txMavlink() {
	flushMavShell();
	mavlink_message_t msg;
	uint32_t ms = t * 1000;

	if (mavSlow) {
		mavlink_msg_heartbeat_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, MAV_TYPE_QUADROTOR, MAV_AUTOPILOT_GENERIC,
			(armed ? MAV_MODE_FLAG_SAFETY_ARMED : 0) |
			((flightMode == MODE_STAB) ? MAV_MODE_FLAG_STABILIZE_ENABLED : 0) |
			((flightMode == MODE_AUTO) ? MAV_MODE_FLAG_AUTO_ENABLED : MAV_MODE_FLAG_MANUAL_INPUT_ENABLED),
			flightMode, MAV_STATE_STANDBY);
		enqueueMav(&msg);
	}

	if (!mavLinked) return;

	if (mavSlow) {
		mavlink_msg_extended_sys_state_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg,
			MAV_VTOL_STATE_UNDEFINED, onGround ? MAV_LANDED_STATE_ON_GROUND : MAV_LANDED_STATE_IN_AIR);
		enqueueMav(&msg);
	}

	if (mavSlow && ok(batteryV)) {
		uint16_t cells[] = {(uint16_t)(batteryV * 1000), UINT16_MAX, UINT16_MAX, UINT16_MAX,
			UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX, UINT16_MAX};
		uint16_t ext[] = {0, 0, 0, 0};
		float pct = constrain(remap(batteryV, 3.4f, 4.2f, 0, 1), 0.f, 1.f);
		mavlink_msg_battery_status_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, 0, MAV_BATTERY_FUNCTION_ALL,
			MAV_BATTERY_TYPE_LIPO, INT16_MAX, cells, -1, -1, -1, pct * 100, 0, MAV_BATTERY_CHARGE_STATE_OK, ext, 0, 0);
		enqueueMav(&msg);
	}

	if (mavAtt) {
		const float off[] = {0, 0, 0, 0};
		mavlink_msg_attitude_quaternion_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, ms,
			orientation.w, orientation.x, -orientation.y, -orientation.z,
			bodyRates.x, -bodyRates.y, -bodyRates.z, off);
		enqueueMav(&msg);
	}

	if (mavRC && rcRaw[0]) {
		mavlink_msg_rc_channels_raw_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, stickTime * 1000, 0,
			rcRaw[0], rcRaw[1], rcRaw[2], rcRaw[3], rcRaw[4], rcRaw[5], rcRaw[6], rcRaw[7], UINT8_MAX);
		enqueueMav(&msg);
	}

	if (mavMot) {
		float out[8];
		memcpy(out, motorOut, sizeof(motorOut));
		mavlink_msg_actuator_control_target_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, ms, 0, out);
		enqueueMav(&msg);
	}

	if (mavIMU) {
		mavlink_msg_scaled_imu_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, ms,
			acc.x / GRAVITY * 1000, -acc.y / GRAVITY * 1000, -acc.z / GRAVITY * 1000,
			gyro.x * 1000, -gyro.y * 1000, -gyro.z * 1000, 0, 0, 0, 0);
		enqueueMav(&msg);
	}
}

void enqueueMav(const void* msg) {
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	int n = mavlink_msg_to_send_buffer(buf, (mavlink_message_t*)msg);
	sendRadio(buf, n);
}

void rxMavlink() {
	uint8_t buf[MAVLINK_MAX_PACKET_LEN];
	int n = recvRadio(buf, MAVLINK_MAX_PACKET_LEN);
	mavlink_message_t msg;
	mavlink_status_t st;
	for (int i = 0; i < n; i++) {
		if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &st)) {
			mavLinked = true;
			onMavlink(&msg);
		}
	}
}

void onMavlink(const void* raw) {
	const mavlink_message_t& msg = *(mavlink_message_t*)raw;

	if (msg.msgid == MAVLINK_MSG_ID_MANUAL_CONTROL) {
		mavlink_manual_control_t m;
		mavlink_msg_manual_control_decode(&msg, &m);
		if (m.target && m.target != mavSysId) return;
		stickThrottle = m.z / 1000.f;
		stickPitch = m.x / 1000.f;
		stickRoll = m.y / 1000.f;
		stickYaw = m.r / 1000.f;
		stickMode = NAN;
		stickTime = t;
	}

	if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_LIST) {
		mavlink_param_request_list_t m;
		mavlink_msg_param_request_list_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		mavlink_message_t out;
		for (int i = 0; i < paramCount(); i++) {
			mavlink_msg_param_value_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &out,
				paramName(i), paramGet(i), MAV_PARAM_TYPE_REAL32, paramCount(), i);
			enqueueMav(&out);
		}
	}

	if (msg.msgid == MAVLINK_MSG_ID_PARAM_REQUEST_READ) {
		mavlink_param_request_read_t m;
		mavlink_msg_param_request_read_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		char name[MAVLINK_MSG_PARAM_REQUEST_READ_FIELD_PARAM_ID_LEN + 1];
		strlcpy(name, m.param_id, sizeof(name));
		float val = strlen(name) == 0 ? paramGet(m.param_index) : paramGet(name);
		if (m.param_index != -1) memcpy(name, paramName(m.param_index), 16);
		mavlink_message_t out;
		mavlink_msg_param_value_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &out,
			name, val, MAV_PARAM_TYPE_REAL32, paramCount(), m.param_index);
		enqueueMav(&out);
	}

	if (msg.msgid == MAVLINK_MSG_ID_PARAM_SET) {
		mavlink_param_set_t m;
		mavlink_msg_param_set_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		char name[MAVLINK_MSG_PARAM_SET_FIELD_PARAM_ID_LEN + 1];
		strlcpy(name, m.param_id, sizeof(name));
		if (!paramSet(name, m.param_value)) return;
		mavlink_message_t out;
		mavlink_msg_param_value_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &out,
			m.param_id, paramGet(name), MAV_PARAM_TYPE_REAL32, paramCount(), 0);
		enqueueMav(&out);
	}

	if (msg.msgid == MAVLINK_MSG_ID_MISSION_REQUEST_LIST) {
		mavlink_mission_request_list_t m;
		mavlink_msg_mission_request_list_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		mavlink_message_t out;
		mavlink_msg_mission_count_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &out, 0, 0, 0, MAV_MISSION_TYPE_MISSION, 0);
		enqueueMav(&out);
	}

	if (msg.msgid == MAVLINK_MSG_ID_SERIAL_CONTROL) {
		mavlink_serial_control_t m;
		mavlink_msg_serial_control_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		char data[MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN + 1];
		strlcpy(data, (const char*)m.data, m.count);
		runCommand(data, true);
	}

	if (msg.msgid == MAVLINK_MSG_ID_SET_ATTITUDE_TARGET) {
		if (flightMode != MODE_AUTO) return;
		mavlink_set_attitude_target_t m;
		mavlink_msg_set_attitude_target_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		targetRates.x = m.body_roll_rate;
		targetRates.y = -m.body_pitch_rate;
		targetRates.z = -m.body_yaw_rate;
		targetAtt.w = m.q[0]; targetAtt.x = m.q[1];
		targetAtt.y = -m.q[2]; targetAtt.z = -m.q[3];
		targetThrust = m.thrust;
		yawFeed = Vec3(0, 0, 0);
		if (m.type_mask & ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE) targetAtt.invalidate();
		armed = m.thrust > 0;
	}

	if (msg.msgid == MAVLINK_MSG_ID_SET_ACTUATOR_CONTROL_TARGET) {
		if (flightMode != MODE_AUTO) return;
		mavlink_set_actuator_control_target_t m;
		mavlink_msg_set_actuator_control_target_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		targetAtt.invalidate();
		targetRates.invalidate();
		targetTorque.invalidate();
		memcpy(motorOut, m.controls, sizeof(motorOut));
		armed = motorOut[0] > 0 || motorOut[1] > 0 || motorOut[2] > 0 || motorOut[3] > 0;
	}

	if (msg.msgid == MAVLINK_MSG_ID_LOG_REQUEST_DATA) {
		mavlink_log_request_data_t m;
		mavlink_msg_log_request_data_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		for (int i = 0; i < (int)(sizeof(logRing) / sizeof(logRing[0])); i++) {
			mavlink_message_t out;
			mavlink_msg_log_data_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &out, 0, i,
				sizeof(logRing[0]), (uint8_t*)logRing[i]);
			enqueueMav(&out);
		}
	}

	if (msg.msgid == MAVLINK_MSG_ID_COMMAND_LONG) {
		mavlink_command_long_t m;
		mavlink_msg_command_long_decode(&msg, &m);
		if (m.target_system && m.target_system != mavSysId) return;
		mavlink_message_t resp;
		bool okCmd = false;

		if (m.command == MAV_CMD_REQUEST_MESSAGE && m.param1 == MAVLINK_MSG_ID_AUTOPILOT_VERSION) {
			okCmd = true;
			mavlink_msg_autopilot_version_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &resp,
				MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT | MAV_PROTOCOL_CAPABILITY_MAVLINK2, 1, 0, 1, 1, 0, 0, 0, 0, 0, 0, 0);
			enqueueMav(&resp);
		}

		if (m.command == MAV_CMD_COMPONENT_ARM_DISARM) {
			if (m.param1 == 1 && stickThrottle > 0.05f) return;
			okCmd = true;
			armed = m.param1 == 1;
		}

		if (m.command == MAV_CMD_DO_SET_MODE) {
			if (m.param2 < 0 || m.param2 > MODE_AUTO) return;
			okCmd = true;
			flightMode = m.param2;
		}

		mavlink_message_t ack;
		mavlink_msg_command_ack_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &ack, m.command,
			okCmd ? MAV_RESULT_ACCEPTED : MAV_RESULT_UNSUPPORTED, UINT8_MAX, 0, msg.sysid, msg.compid);
		enqueueMav(&ack);
	}
}

void mavShellOut(const char* s) { mavShellBuf += s; }

void flushMavShell() {
	const char* s = mavShellBuf.c_str();
	for (int i = 0; i < (int)strlen(s); i += MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN) {
		char chunk[MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN + 1];
		strlcpy(chunk, s + i, sizeof(chunk));
		mavlink_message_t msg;
		mavlink_msg_serial_control_pack(mavSysId, MAV_COMP_ID_AUTOPILOT1, &msg, SERIAL_CONTROL_DEV_SHELL,
			i + MAVLINK_MSG_SERIAL_CONTROL_FIELD_DATA_LEN < (int)strlen(s) ? SERIAL_CONTROL_FLAG_MULTI : 0,
			0, 0, strlen(chunk), (uint8_t*)chunk, 0, 0);
		enqueueMav(&msg);
	}
	mavShellBuf.clear();
}
