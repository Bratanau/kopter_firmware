// Приёмник PWM (отдельный пин на канал)

#include "core.h"

#ifdef USE_PWM_RC
int rcPins[6] = {35, 34, 39, 36, 4, 5};

uint16_t rcRaw[16];
int rcZero[16];
int rcMax[16];

float stickRoll, stickPitch, stickYaw, stickThrottle;
float stickMode = NAN;
float stickTime = NAN;

int chRoll = -1, chPitch = -1, chThrottle = -1, chYaw = -1, chMode = -1;

void initRC() {
	print("RC: PWM режим\n");
	for (int i = 0; i < 6; i++) {
		if (rcPins[i] >= 0) pinMode(rcPins[i], INPUT);
	}
}

bool readRC() {
	for (int i = 0; i < 6; i++) {
		if (rcPins[i] < 0) {
			rcRaw[i] = 1500;
			continue;
		}
		uint32_t pulse = pulseIn(rcPins[i], HIGH, 25000);
		if (pulse > 0) rcRaw[i] = pulse;
	}
	decodeRC();
	stickTime = t;
	return true;
}

void decodeRC() {
	float norm[16];
	for (int i = 0; i < 16; i++) norm[i] = remap(rcRaw[i], rcZero[i], rcMax[i], 0, 1);
	stickRoll = chRoll < 0 ? 0 : norm[chRoll];
	stickPitch = chPitch < 0 ? 0 : norm[chPitch];
	stickYaw = chYaw < 0 ? 0 : norm[chYaw];
	stickThrottle = chThrottle < 0 ? 0 : norm[chThrottle];
	stickMode = chMode < 0 ? NAN : norm[chMode];
}

void calibrateRC() {
	bool configured = false;
	for (int i = 0; i < 6; i++) if (rcPins[i] >= 0) configured = true;
	if (!configured) {
		print("Массив rcPins пуст\n");
		return;
	}

	uint16_t base[16], mid[16], tmp[16];
	print("1/8 Стики в нейтрали [3 сек]\n");
	waitSec(3);
	sampleRC();
	for (int i = 0; i < 16; i++) base[i] = rcRaw[i];

	mapRCChannel(NULL, tmp, base, "2/8 Движение стиков\n...     ...\n...     .o.\n.o.     ...\n");
	mapRCChannel(&chThrottle, base, tmp, "3/8 Движение стиков\n.o.     ...\n...     .o.\n...     ...\n");
	sampleRC();
	for (int i = 0; i < 16; i++) mid[i] = rcRaw[i];
	mapRCChannel(NULL, tmp, mid, "4/8 Центр стиков\n...     ...\n.o.     .o.\n...     ...\n");
	mapRCChannel(&chYaw, mid, tmp, "5/8 Рыскание\n...     ...\n..o     .o.\n...     ...\n");
	mapRCChannel(&chPitch, base, tmp, "6/8 Тангаж\n...     .o.\n...     ...\n.o.     ...\n");
	mapRCChannel(&chRoll, base, tmp, "7/8 Крен\n...     ...\n...     ..o\n.o.     ...\n");
	mapRCChannel(&chMode, base, tmp, "8/8 Переключатель режима\n");
	dumpRCCal();
}

void sampleRC() {
	for (int j = 0; j < 5; j++) {
		readRC();
		delayMicroseconds(100);
	}
}

void mapRCChannel(int* outCh, uint16_t before[16], uint16_t after[16], const char* hint) {
	print("%s", hint);
	waitSec(3);
	sampleRC();
	memcpy(after, rcRaw, sizeof(rcRaw));
	if (!outCh) return;
	int best = -1, delta = 0;
	for (int i = 0; i < 16; i++) {
		int d = abs((int)after[i] - (int)before[i]);
		if (d > delta) { best = i; delta = d; }
	}
	if (best >= 0 && delta > 10) {
		*outCh = best;
		rcZero[best] = before[best];
		rcMax[best] = after[best];
	} else {
		*outCh = -1;
	}
}

void dumpRCCal() {
	print("Control   Ch   Zero  Max\n");
	print("Roll      %-5d%-6d%-6d\n", chRoll, chRoll < 0 ? 0 : rcZero[chRoll], chRoll < 0 ? 0 : rcMax[chRoll]);
	print("Pitch     %-5d%-6d%-6d\n", chPitch, chPitch < 0 ? 0 : rcZero[chPitch], chPitch < 0 ? 0 : rcMax[chPitch]);
	print("Yaw       %-5d%-6d%-6d\n", chYaw, chYaw < 0 ? 0 : rcZero[chYaw], chYaw < 0 ? 0 : rcMax[chYaw]);
	print("Throttle  %-5d%-6d%-6d\n", chThrottle, chThrottle < 0 ? 0 : rcZero[chThrottle], chThrottle < 0 ? 0 : rcMax[chThrottle]);
	print("Mode      %-5d%-6d%-6d\n", chMode, chMode < 0 ? 0 : rcZero[chMode], chMode < 0 ? 0 : rcMax[chMode]);
}
#endif
