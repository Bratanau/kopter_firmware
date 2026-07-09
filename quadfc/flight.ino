// Контур управления полётом

#include "vec3.h"
#include "quat.h"
#include "pid.h"
#include "core.h"

#define RATE_P  0.05f
#define RATE_I  0.20f
#define RATE_D  0.001f
#define RATE_IL 0.30f
#define YAW_P   0.30f
#define ANG_P   6.0f
#define YAW_ANG 3.0f
#define RATE_LIM_X radians(360)
#define RATE_LIM_Y radians(360)
#define RATE_LIM_Z radians(300)
#define TILT_LIM radians(30)
#define D_LPF   0.2f

const int MODE_RAW = 0, MODE_ACRO = 1, MODE_STAB = 2, MODE_AUTO = 3;
int flightMode = MODE_STAB;
bool armed = false;

Quat targetAtt;
Vec3 targetRates;
Vec3 yawFeed;
Vec3 targetTorque;
float targetThrust;

PID rollRatePID(RATE_P, RATE_I, RATE_D, RATE_IL, D_LPF);
PID pitchRatePID(RATE_P, RATE_I, RATE_D, RATE_IL, D_LPF);
PID yawRatePID(YAW_P, 0, 0);
PID rollAnglePID(ANG_P, 0, 0);
PID pitchAnglePID(ANG_P, 0, 0);
PID yawAnglePID(YAW_ANG, 0, 0);
Vec3 maxRates(RATE_LIM_X, RATE_LIM_Y, RATE_LIM_Z);
float maxTilt = TILT_LIM;
int modeMap[3] = {MODE_STAB, MODE_STAB, MODE_STAB};

extern const int M_RL, M_RR, M_FR, M_FL;
extern float stickRoll, stickPitch, stickThrottle, stickYaw, stickMode;

void runFlightControl() {
	readSticks();
	checkFailsafe();
	angleLoop();
	rateLoop();
	mixer();
}

void readSticks() {
	if (stickMode < 0.25f) flightMode = modeMap[0];
	else if (stickMode <= 0.75f) flightMode = modeMap[1];
	else if (stickMode > 0.75f) flightMode = modeMap[2];

	if (flightMode == MODE_AUTO) return;

	if (stickThrottle < 0.05f && stickYaw > 0.95f) armed = true;
	if (stickThrottle < 0.05f && stickYaw < -0.95f) armed = false;
	if (fabsf(stickYaw) < 0.1f) stickYaw = 0;

	targetThrust = stickThrottle;

	if (flightMode == MODE_STAB) {
		float yawHold = targetAtt.yaw();
		if (!armed || bad(yawHold) || stickYaw != 0) yawHold = orientation.yaw();
		targetAtt = Quat::fromEuler(Vec3(stickRoll * maxTilt, stickPitch * maxTilt, yawHold));
		yawFeed = Vec3(0, 0, -stickYaw * maxRates.z);
	}

	if (flightMode == MODE_ACRO) {
		targetAtt.invalidate();
		targetRates.x = stickRoll * maxRates.x;
		targetRates.y = stickPitch * maxRates.y;
		targetRates.z = -stickYaw * maxRates.z;
	}

	if (flightMode == MODE_RAW) {
		targetAtt.invalidate();
		targetRates.invalidate();
		targetTorque = Vec3(stickRoll, stickPitch, -stickYaw) * 0.1f;
	}
}

void angleLoop() {
	if (!armed || targetAtt.bad() || targetThrust < 0.1f) return;

	Vec3 upBody = Quat::apply(Vec3(0, 0, 1), orientation);
	Vec3 upTarget = Quat::apply(Vec3(0, 0, 1), targetAtt);
	Vec3 err = Vec3::rotationBetween(upTarget, upBody);

	targetRates.x = rollAnglePID.step(err.x) + yawFeed.x;
	targetRates.y = pitchAnglePID.step(err.y) + yawFeed.y;
	targetRates.z = yawAnglePID.step(wrapRad(targetAtt.yaw() - orientation.yaw())) + yawFeed.z;
}

void rateLoop() {
	if (!armed || targetRates.bad() || targetThrust < 0.1f) return;
	Vec3 err = targetRates - bodyRates;
	targetTorque.x = rollRatePID.step(err.x);
	targetTorque.y = pitchRatePID.step(err.y);
	targetTorque.z = yawRatePID.step(err.z);
}

void mixer() {
	if (!targetTorque.ok()) return;

	if (!armed) {
		memset(motorOut, 0, sizeof(motorOut));
		return;
	}

	if (targetThrust < 0.1f) {
		motorOut[0] = motorOut[1] = motorOut[2] = motorOut[3] = 0.1f;
		return;
	}

	motorOut[M_FL] = targetThrust + targetTorque.x - targetTorque.y + targetTorque.z;
	motorOut[M_FR] = targetThrust - targetTorque.x - targetTorque.y - targetTorque.z;
	motorOut[M_RL] = targetThrust + targetTorque.x + targetTorque.y - targetTorque.z;
	motorOut[M_RR] = targetThrust - targetTorque.x + targetTorque.y + targetTorque.z;

	limitMotors(motorOut[M_FL], motorOut[M_FR], motorOut[M_RL], motorOut[M_RR]);

	for (int i = 0; i < 4; i++) motorOut[i] = constrain(motorOut[i], 0.f, 1.f);
}

void limitMotors(float& a, float& b, float& c, float& d) {
	float peak = max(max(a, b), max(c, d));
	if (peak > 1) {
		float cut = peak - 1;
		a -= cut; b -= cut; c -= cut; d -= cut;
	}
}

const char* modeName() {
	switch (flightMode) {
		case MODE_RAW: return "RAW";
		case MODE_ACRO: return "ACRO";
		case MODE_STAB: return "STAB";
		case MODE_AUTO: return "AUTO";
		default: return "?";
	}
}
