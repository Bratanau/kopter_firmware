// Параметры во flash (NVS)

#include <Preferences.h>
#include "core.h"

extern int rcZero[16], rcMax[16];
extern int chRoll, chPitch, chThrottle, chYaw, chMode;
extern int rcRxPin, batteryPin;
extern int netMode, netLongRange, udpPortLocal, udpPortRemote, espChannel;
extern float linkTimeout, landDuration;
extern float batteryScale;
extern LPF<float> batteryLpf;

Preferences nvs;

struct Param {
	const char* key;
	bool integer;
	union { float* f; int* i; };
	float saved;
	void (*onChange)();
	Param(const char* key, float* v, void (*cb)() = nullptr) : key(key), integer(false), f(v), onChange(cb) {}
	Param(const char* key, int* v, void (*cb)() = nullptr) : key(key), integer(true), i(v), onChange(cb) {}
	float read() const { return integer ? *i : *f; }
	void write(float v) { if (integer) *i = v; else *f = v; }
};

Param cfg[] = {
	{"CTL_RR_P", &rollRatePID.kp},
	{"CTL_RR_I", &rollRatePID.ki},
	{"CTL_RR_D", &rollRatePID.kd},
	{"CTL_RR_IL", &rollRatePID.iLimit},
	{"CTL_RR_DA", &rollRatePID.dFilter.alpha},
	{"CTL_PR_P", &pitchRatePID.kp},
	{"CTL_PR_I", &pitchRatePID.ki},
	{"CTL_PR_D", &pitchRatePID.kd},
	{"CTL_PR_IL", &pitchRatePID.iLimit},
	{"CTL_PR_DA", &pitchRatePID.dFilter.alpha},
	{"CTL_YR_P", &yawRatePID.kp},
	{"CTL_YR_I", &yawRatePID.ki},
	{"CTL_YR_D", &yawRatePID.kd},
	{"CTL_YR_DA", &yawRatePID.dFilter.alpha},
	{"CTL_RA_P", &rollAnglePID.kp},
	{"CTL_PA_P", &pitchAnglePID.kp},
	{"CTL_YA_P", &yawAnglePID.kp},
	{"CTL_R_MAX", &maxRates.x},
	{"CTL_P_MAX", &maxRates.y},
	{"CTL_Y_MAX", &maxRates.z},
	{"CTL_TILT", &maxTilt},
	{"CTL_MAP0", &modeMap[0]},
	{"CTL_MAP1", &modeMap[1]},
	{"CTL_MAP2", &modeMap[2]},
	{"IMU_R", &imuMount.x},
	{"IMU_P", &imuMount.y},
	{"IMU_Y", &imuMount.z},
	{"IMU_ABX", &accOffset.x},
	{"IMU_ABY", &accOffset.y},
	{"IMU_ABZ", &accOffset.z},
	{"IMU_ASX", &accScale.x},
	{"IMU_ASY", &accScale.y},
	{"IMU_ASZ", &accScale.z},
	{"IMU_GBA", &gyroOffsetLpf.alpha},
	{"EST_AW", &accTrust},
	{"EST_LW", &levelTrust},
	{"EST_RL", &ratesLpf.alpha},
	{"MOT_FL", &motorPins[M_FL], initMotors},
	{"MOT_FR", &motorPins[M_FR], initMotors},
	{"MOT_RL", &motorPins[M_RL], initMotors},
	{"MOT_RR", &motorPins[M_RR], initMotors},
	{"MOT_FREQ", &pwmFreq, initMotors},
	{"MOT_BITS", &pwmBits, initMotors},
	{"MOT_IDLE", &pwmIdle},
	{"MOT_MIN", &pwmMin},
	{"MOT_MAX", &pwmMax},
	{"RC_PIN", &rcRxPin, initRC},
	{"RC_Z0", &rcZero[0]}, {"RC_Z1", &rcZero[1]}, {"RC_Z2", &rcZero[2]}, {"RC_Z3", &rcZero[3]},
	{"RC_Z4", &rcZero[4]}, {"RC_Z5", &rcZero[5]}, {"RC_Z6", &rcZero[6]}, {"RC_Z7", &rcZero[7]},
	{"RC_M0", &rcMax[0]}, {"RC_M1", &rcMax[1]}, {"RC_M2", &rcMax[2]}, {"RC_M3", &rcMax[3]},
	{"RC_M4", &rcMax[4]}, {"RC_M5", &rcMax[5]}, {"RC_M6", &rcMax[6]}, {"RC_M7", &rcMax[7]},
	{"RC_ROLL", &chRoll}, {"RC_PITCH", &chPitch}, {"RC_THR", &chThrottle},
	{"RC_YAW", &chYaw}, {"RC_MODE", &chMode},
	{"NET_MODE", &netMode},
	{"NET_PORT_L", &udpPortLocal},
	{"NET_PORT_R", &udpPortRemote},
	{"NET_LR", &netLongRange},
	{"ESP_CH", &espChannel},
	{"MAV_ID", &mavSysId},
	{"MAV_RS", &mavSlow.hz},
	{"MAV_RA", &mavAtt.hz},
	{"MAV_RR", &mavRC.hz},
	{"MAV_RM", &mavMot.hz},
	{"MAV_RI", &mavIMU.hz},
	{"BAT_PIN", &batteryPin, initPower},
	{"BAT_SCALE", &batteryScale},
	{"BAT_LPF", &batteryLpf.alpha},
	{"FS_TIMEOUT", &linkTimeout},
	{"FS_LAND", &landDuration},
};

void initParams() {
	print("Параметры: загрузка\n");
	nvs.begin("quadfc");
	for (auto& p : cfg) {
		if (!nvs.isKey(p.key)) nvs.putFloat(p.key, p.read());
		p.write(nvs.getFloat(p.key, 0));
		p.saved = p.read();
	}
}

int paramCount() { return sizeof(cfg) / sizeof(cfg[0]); }

const char* paramName(int i) {
	if (i < 0 || i >= paramCount()) return "";
	return cfg[i].key;
}

float paramGet(int i) {
	if (i < 0 || i >= paramCount()) return NAN;
	return cfg[i].read();
}

float paramGet(const char* key) {
	for (auto& p : cfg) if (strcasecmp(p.key, key) == 0) return p.read();
	return NAN;
}

bool paramSet(const char* key, float val) {
	for (auto& p : cfg) {
		if (strcasecmp(p.key, key) != 0) continue;
		if (p.integer && !isfinite(val)) return false;
		p.write(val);
		if (p.onChange) p.onChange();
		return true;
	}
	return false;
}

void flushParams() {
	static Throttle once(1);
	if (!once || motorsSpinning()) return;
	for (auto& p : cfg) {
		if (p.read() == p.saved) continue;
		if (isnan(p.read()) && isnan(p.saved)) continue;
		nvs.putFloat(p.key, p.read());
		p.saved = p.read();
	}
}

void listParams(const char* prefix) {
	for (auto& p : cfg) {
		if (strncasecmp(p.key, prefix, strlen(prefix))) continue;
		print("%s = %g\n", p.key, p.read());
	}
}

void resetParams() {
	nvs.clear();
	ESP.restart();
}
