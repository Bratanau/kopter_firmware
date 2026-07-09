// Общие утилиты и вспомогательные классы

#pragma once

#include <math.h>
#include <ESP32_NOW_Serial.h>

#ifndef USE_SBUS_RC
#define USE_PWM_RC
#endif

const float GRAVITY = 9.80665f;
extern float t;

inline float remap(float x, float inMin, float inMax, float outMin, float outMax) {
	return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}

inline bool bad(float x) { return !isfinite(x); }
inline bool ok(float x) { return isfinite(x); }

inline float wrapRad(float angle) {
	angle = fmodf(angle, 2 * PI);
	if (angle > PI) angle -= 2 * PI;
	else if (angle < -PI) angle += 2 * PI;
	return angle;
}

void parseTokens(String& str, String& a, String& b, String& c) {
	str.trim();
	if (str.isEmpty()) return;
	char buf[str.length() + 1];
	str.toCharArray(buf, str.length() + 1);
	a = strtok(buf, " ");
	b = strtok(NULL, " ");
	c = strtok(NULL, "");
	if (b.c_str() == NULL) b = "";
	if (c.c_str() == NULL) c = "";
}

class EspNowLink : public ESP_NOW_Serial_Class {
public:
	int dropped = 0;
	using ESP_NOW_Serial_Class::ESP_NOW_Serial_Class;
	void onSent(bool success) override {
		if (!success) dropped++;
		ESP_NOW_Serial_Class::onSent(true);
	}
};

class Throttle {
public:
	float hz;
	float last = 0;
	Throttle(float hz) : hz(hz) {}
	operator bool() {
		if (t == last) return true;
		if (t - last >= 1 / hz) {
			last = t;
			return true;
		}
		return false;
	}
};

class HoldSignal {
public:
	float minTime;
	float since = NAN;
	HoldSignal(float minTime) : minTime(minTime) {}
	bool update(bool active) {
		if (!active) {
			since = NAN;
			return false;
		}
		if (isnan(since)) since = t;
		return t - since >= minTime;
	}
};
