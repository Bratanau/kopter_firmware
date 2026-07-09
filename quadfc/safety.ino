// Failsafe при потере связи

extern float stickTime;
extern float stickRoll, stickPitch, stickThrottle, stickYaw;

float linkTimeout = 1;
float landDuration = 10;

void checkFailsafe() {
	if (!armed) return;
	if (t - stickTime > linkTimeout) gentleLand();
	overrideAuto();
}

void gentleLand() {
	flightMode = MODE_AUTO;
	targetAtt = Quat();
	targetThrust -= dt / landDuration;
	if (targetThrust < 0) {
		targetThrust = 0;
		armed = false;
	}
}

void overrideAuto() {
	static float r, p, y, th;
	if (r != stickRoll || p != stickPitch || y != stickYaw || fabsf(th - stickThrottle) > 0.05f) {
		if (flightMode == MODE_AUTO && bad(stickMode)) flightMode = MODE_STAB;
	}
	r = stickRoll; p = stickPitch; y = stickYaw; th = stickThrottle;
}
