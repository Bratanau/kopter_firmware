// Оценка ориентации по гироскопу и акселерометру

#include "quat.h"
#include "vec3.h"
#include "lpf.h"
#include "core.h"

Vec3 bodyRates;
Quat orientation;
bool onGround;

float accTrust = 0.003f;
float levelTrust = 0.0002f;
LPF<Vec3> ratesLpf(0.2f);

void updateEstimate() {
	fuseGyro();
	fuseAccel();
	fuseLevelHint();
}

void fuseGyro() {
	bodyRates = ratesLpf.update(gyro);
	orientation = Quat::integrate(orientation, Quat::fromRotVec(bodyRates * dt));
}

void fuseAccel() {
	onGround = !motorsSpinning() && fabsf(acc.length() - GRAVITY) < GRAVITY * 0.1f;
	if (!onGround) return;

	Vec3 up = Quat::apply(Vec3(0, 0, 1), orientation);
	Vec3 fix = Vec3::rotationBetween(acc, up) * accTrust;
	orientation = Quat::integrate(orientation, Quat::fromRotVec(fix));
}

void fuseLevelHint() {
	if (onGround || targetThrust < 0.1f) return;
	Vec3 up = Quat::apply(Vec3(0, 0, 1), orientation);
	Vec3 fix = Vec3::rotationBetween(Vec3(0, 0, 1), up) * levelTrust;
	orientation = Quat::integrate(orientation, Quat::fromRotVec(fix));
}
