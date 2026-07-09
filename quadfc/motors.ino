// ШИМ-управление моторами

#include "core.h"

float motorOut[4];

int motorPins[4] = {16, 17, 18, 19};
int pwmFreq = 78000;
int pwmBits = 10;
int pwmIdle = 0;
int pwmMin = 0;
int pwmMax = -1;

const int M_RL = 0, M_RR = 1, M_FR = 2, M_FL = 3;

void initMotors() {
	print("Моторы: настройка\n");
	for (int i = 0; i < 4; i++) {
		if (motorPins[i] < 0) continue;
		ledcAttach(motorPins[i], pwmFreq, pwmBits);
		pwmFreq = ledcChangeFrequency(motorPins[i], pwmFreq, pwmBits);
	}
	writeMotors();
}

void writeMotors() {
	for (int i = 0; i < 4; i++) {
		if (motorPins[i] < 0) continue;
		ledcWrite(motorPins[i], thrustToPwm(motorOut[i]));
	}
}

int thrustToPwm(float thrust) {
	thrust = constrain(thrust, 0.f, 1.f);
	if (pwmMax >= 0) {
		float pulse = remap(thrust, 0, 1, pwmMin, pwmMax);
		if (thrust == 0) pulse = pwmIdle;
		return roundf(remap(pulse, 0, 1000000.f / pwmFreq, 0, (1 << pwmBits) - 1));
	}
	return roundf(thrust * ((1 << pwmBits) - 1));
}

bool motorsSpinning() {
	return motorOut[0] || motorOut[1] || motorOut[2] || motorOut[3];
}

void spinMotor(int n) {
	print("Тест мотора %d (снимите пропеллеры!)\n", n);
	motorOut[n] = 0.2f;
	delay(50);
	writeMotors();
	waitSec(3);
	motorOut[n] = 0;
	writeMotors();
	print("Готово\n");
}
