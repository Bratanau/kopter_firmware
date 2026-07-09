// Светодиод на плате

#define BLINK_US 500000

#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif

void initLED() { pinMode(LED_BUILTIN, OUTPUT); }

void setLED(bool on) {
	static bool state = false;
	if (on == state) return;
	digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
	state = on;
}

void blinkLED() { setLED(micros() / BLINK_US % 2); }
