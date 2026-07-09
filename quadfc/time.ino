// Время и частота главного цикла

float t = NAN;
float dt;
float loopHz;

void tickTime() {
	float now = micros() / 1000000.f;
	dt = now - t;
	t = now;
	if (!(dt > 0)) dt = 0;
	measureLoopHz();
}

void measureLoopHz() {
	static float window = 0;
	static uint32_t count = 0;
	count++;
	if (t - window >= 1) {
		loopHz = count;
		window = t;
		count = 0;
	}
}
