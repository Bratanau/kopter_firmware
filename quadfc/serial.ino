// Консоль по Serial и MAVLink

#include "pid.h"
#include "vec3.h"
#include "core.h"
#include "lpf.h"

extern const int M_RL, M_RR, M_FR, M_FL;
extern const int MODE_RAW, MODE_ACRO, MODE_STAB, MODE_AUTO;
extern const int NET_AP, NET_STA, NET_ESPNOW;
extern float t, dt, loopHz;
extern uint16_t rcRaw[16];
extern float stickTime;
extern int flightMode;
extern bool armed;
extern LPF<Vec3> gyroOffsetLpf;
extern float batteryV;

const char* banner =
"  ___        _  _____ ____\n"
" / _ \\ _   _| |/ /_ _/ ___|\n"
"| | | | | | | ' / | | |\n"
"| |_| | |_| | . \\ | | |___\n"
" \\__\\_\\\\__,_|_|\\_\\___\\____|\n\n"
"QuadFC — ESP32 flight controller\n\n"
"help     справка\n"
"p        параметры\n"
"time     время / частота цикла\n"
"imu      данные IMU\n"
"ca       калибровка акселерометра\n"
"st       оценка ориентации\n"
"arm/disarm\n"
"raw/stab/acro/auto\n"
"rc/cr    каналы / калибровка RC\n"
"net      сеть\n"
"mot      выход моторов\n"
"log dump буфер лога\n"
"mfr/mfl/mrr/mrl  тест мотора\n"
"sys      система\n"
"reset/reboot\n";

void print(const char* fmt, ...) {
	char buf[3000];
	va_list args;
	va_start(args, fmt);
	vsnprintf(buf, sizeof(buf), fmt, args);
	va_end(args);
	Serial.print(buf);
	mavShellOut(buf);
}

void waitSec(float sec) {
	float start = t;
	while (t - start < sec) {
		tickTime();
		handleSerial();
		handleMavlink();
		delay(50);
	}
}

void runCommand(String line, bool echo = false) {
	String cmd, a, b;
	parseTokens(line, cmd, a, b);
	if (cmd.isEmpty()) return;
	if (echo) print("> %s\n", line.c_str());
	cmd.toLowerCase();

	if (cmd == "help" || cmd == "motd") print("%s\n", banner);
	else if (cmd == "p" && b == "") listParams(a.c_str());
	else if (cmd == "p") {
		if (paramSet(a.c_str(), b.toFloat()))
			print("%s = %g\n", a.c_str(), paramGet(a.c_str()));
		else print("Не найден: %s\n", a.c_str());
	} else if (cmd == "preset") resetParams();
	else if (cmd == "time") print("t=%f  dt=%f  loop=%.0f Hz\n", t, dt, loopHz);
	else if (cmd == "imu") { dumpIMU(); dumpIMUCal(); print("ground: %d\n", onGround); }
	else if (cmd == "st") {
		print("rates: %g %g %g\n", bodyRates.x, bodyRates.y, bodyRates.z);
		print("quat: %g %g %g %g\n", orientation.w, orientation.x, orientation.y, orientation.z);
		print("rpy: %g %g %g deg\n", degrees(orientation.roll()), degrees(orientation.pitch()), degrees(orientation.yaw()));
		print("ground: %d\n", onGround);
	} else if (cmd == "arm") armed = true;
	else if (cmd == "disarm") armed = false;
	else if (cmd == "raw") flightMode = MODE_RAW;
	else if (cmd == "stab") flightMode = MODE_STAB;
	else if (cmd == "acro") flightMode = MODE_ACRO;
	else if (cmd == "auto") flightMode = MODE_AUTO;
	else if (cmd == "rc") {
		print("raw: ");
		for (int i = 0; i < 16; i++) print("%u ", rcRaw[i]);
		print("\nsticks: r=%g p=%g y=%g t=%g mode=%g\n", stickRoll, stickPitch, stickYaw, stickThrottle, stickMode);
		print("mode=%s armed=%d t=%.1f\n", modeName(), armed, stickTime);
	} else if (cmd == "pw") print("battery: %.2f V\n", batteryV);
	else if (cmd == "net" && a == "") dumpNetwork();
	else if (cmd == "net") setNetMode(a);
	else if (cmd == "ap") saveNetwork(NET_AP, a.c_str(), b.c_str());
	else if (cmd == "sta") saveNetwork(NET_STA, a.c_str(), b.c_str());
	else if (cmd == "espnow") saveNetwork(NET_ESPNOW, a.c_str(), b.c_str());
	else if (cmd == "mot") print("FR=%g FL=%g RR=%g RL=%g\n", motorOut[M_FR], motorOut[M_FL], motorOut[M_RR], motorOut[M_RL]);
	else if (cmd == "log") { printLogHeader(); if (a == "dump") printLogBody(); }
	else if (cmd == "cr") calibrateRC();
	else if (cmd == "ca") calibrateAccel();
	else if (cmd == "mfr") spinMotor(M_FR);
	else if (cmd == "mfl") spinMotor(M_FL);
	else if (cmd == "mrr") spinMotor(M_RR);
	else if (cmd == "mrl") spinMotor(M_RL);
	else if (cmd == "sys") {
#ifdef ESP32
		print("chip: %s\n", ESP.getChipModel());
		print("heap: %d / %d KB\n", ESP.getFreeHeap() / 1024, ESP.getHeapSize() / 1024);
		print("build: " __DATE__ " " __TIME__ "\n");
#endif
	} else if (cmd == "reset") { orientation = Quat(); gyroOffsetLpf.reset(); }
	else if (cmd == "reboot") ESP.restart();
	else print("Неизвестная команда: %s\n", cmd.c_str());
}

void handleSerial() {
	static bool greeted = false;
	static String line;
	if (!greeted) { print("%s\n", banner); greeted = true; }
	while (Serial.available()) {
		char c = Serial.read();
		if (c == '\n' || c == '\r') { runCommand(line); line.clear(); }
		else line += c;
	}
}
