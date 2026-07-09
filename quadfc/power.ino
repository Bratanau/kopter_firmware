// Мониторинг питания

#include <soc/soc.h>
#include <soc/rtc_cntl_reg.h>
#include "lpf.h"
#include "core.h"

float batteryV = NAN;
LPF<float> batteryLpf(0.2f);
int batteryPin = -1;
float batteryScale = 2;

void initPower() {
	REG_CLR_BIT(RTC_CNTL_BROWN_OUT_REG, RTC_CNTL_BROWN_OUT_ENA);
	if (digitalPinToAnalogChannel(batteryPin) == -1) batteryPin = -1;
}

void readBattery() {
	if (batteryPin < 0) return;
	static Throttle rate(10);
	if (!rate) return;
	float v = analogReadMilliVolts(batteryPin) * batteryScale / 1000.f;
	batteryV = batteryLpf.update(v);
}
