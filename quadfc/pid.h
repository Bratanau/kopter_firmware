// PID-регулятор

#pragma once

#include "lpf.h"

class PID {
public:
	float kp, ki, kd;
	float iLimit;
	float dtMax;
	float iTerm = 0;
	float dTerm = 0;
	LPF<float> dFilter;

	PID(float kp, float ki, float kd, float iLimit = 0, float dAlpha = 1, float dtMax = 0.1f)
		: kp(kp), ki(ki), kd(kd), iLimit(iLimit), dFilter(dAlpha), dtMax(dtMax) {}

	float step(float error) {
		float dt = t - prevT;
		if (dt > 0 && dt < dtMax) {
			iTerm += error * dt;
			dTerm = dFilter.update((error - prevErr) / dt);
		} else {
			iTerm = 0;
			dTerm = 0;
		}
		prevErr = error;
		prevT = t;
		return kp * error + constrain(ki * iTerm, -iLimit, iLimit) + kd * dTerm;
	}

	void reset() {
		prevErr = NAN;
		prevT = NAN;
		iTerm = dTerm = 0;
		dFilter.reset();
	}

private:
	float prevErr = NAN;
	float prevT = NAN;
};
