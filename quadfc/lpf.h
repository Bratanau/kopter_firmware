// НЧ-фильтр

#pragma once

template <typename T>
class LPF {
public:
	float alpha;
	T value;

	LPF(float alpha) : alpha(alpha) {}

	T update(T input) {
		if (!ready) {
			ready = true;
			return value = input;
		}
		return value += alpha * (input - value);
	}

	void setCutoff(float freq, float dt) {
		alpha = 1 - expf(-2 * PI * freq * dt);
	}

	void reset() { ready = false; }

private:
	bool ready = false;
};
