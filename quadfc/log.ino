// Буфер телеметрии в RAM

#include "vec3.h"
#include "core.h"

#define LOG_HZ 100
#define LOG_SEC 10
#define LOG_LEN (LOG_SEC * LOG_HZ)

Vec3 logAtt, logAttTarget;

struct LogField {
	const char* tag;
	float* ptr;
};

LogField logMap[] = {
	{"t", &t},
	{"rates.x", &bodyRates.x},
	{"rates.y", &bodyRates.y},
	{"rates.z", &bodyRates.z},
	{"ratesT.x", &targetRates.x},
	{"ratesT.y", &targetRates.y},
	{"ratesT.z", &targetRates.z},
	{"att.x", &logAtt.x},
	{"att.y", &logAtt.y},
	{"att.z", &logAtt.z},
	{"attT.x", &logAttTarget.x},
	{"attT.y", &logAttTarget.y},
	{"attT.z", &logAttTarget.z},
	{"thrust", &targetThrust}
};

const int logCols = sizeof(logMap) / sizeof(logMap[0]);
float logRing[LOG_LEN][logCols];

void packLog() {
	logAtt = orientation.toEuler();
	logAttTarget = targetAtt.toEuler();
}

void recordLog() {
	if (!armed) return;
	static int head = 0;
	static Throttle pace(LOG_HZ);
	if (!pace) return;
	packLog();
	for (int i = 0; i < logCols; i++) logRing[head][i] = *logMap[i].ptr;
	if (++head >= LOG_LEN) head = 0;
}

void printLogHeader() {
	for (int i = 0; i < logCols; i++)
		print("%s%s", logMap[i].tag, i < logCols - 1 ? "," : "\n");
}

void printLogBody() {
	for (int i = 0; i < LOG_LEN; i++) {
		if (logRing[i][0] == 0) continue;
		for (int j = 0; j < logCols; j++)
			print("%g%s", logRing[i][j], j < logCols - 1 ? "," : "\n");
	}
}
