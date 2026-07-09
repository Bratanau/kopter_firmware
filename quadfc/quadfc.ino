// QuadFC — прошивка квадрокоптера на ESP32

#include "vec3.h"
#include "quat.h"
#include "core.h"

extern float t, dt;
extern float stickRoll, stickPitch, stickYaw, stickThrottle, stickMode;
extern Vec3 gyro, acc;
extern Vec3 bodyRates;
extern Quat orientation;
extern bool onGround;
extern float motorOut[4];

void setup() {
	Serial.begin(115200);
	print("QuadFC: инициализация\n");
	initParams();
	initPower();
	initLED();
	setLED(true);
	initMotors();
	initRadio();
	initIMU();
	initRC();
	setLED(false);
	print("QuadFC: готово\n");
}

void loop() {
	readIMU();
	tickTime();
	readRC();
	updateEstimate();
	runFlightControl();
	writeMotors();
	handleSerial();
	handleMavlink();
	readBattery();
	recordLog();
	flushParams();
}
