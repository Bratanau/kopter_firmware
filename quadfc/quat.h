// Кватернион для ориентации

#pragma once

#include "vec3.h"

class Quat : public Printable {
public:
	float w, x, y, z;

	Quat() : w(1), x(0), y(0), z(0) {}
	Quat(float w, float x, float y, float z) : w(w), x(x), y(y), z(z) {}

	static Quat fromAxisAngle(const Vec3& axis, float angle) {
		float h = angle * 0.5f;
		float s = sinf(h) / axis.length();
		return Quat(cosf(h), axis.x * s, axis.y * s, axis.z * s);
	}

	static Quat fromRotVec(const Vec3& r) {
		return r.isZero() ? Quat() : fromAxisAngle(r, r.length());
	}

	static Quat fromEuler(const Vec3& e) {
		float cx = cosf(e.x / 2), cy = cosf(e.y / 2), cz = cosf(e.z / 2);
		float sx = sinf(e.x / 2), sy = sinf(e.y / 2), sz = sinf(e.z / 2);
		return Quat(
			cx * cy * cz + sx * sy * sz,
			sx * cy * cz - cx * sy * sz,
			cx * sy * cz + sx * cy * sz,
			cx * cy * sz - sx * sy * cz);
	}

	bool ok() const { return isfinite(w) && isfinite(x) && isfinite(y) && isfinite(z); }
	bool bad() const { return !ok(); }
	void invalidate() { w = x = y = z = NAN; }

	float length() const { return sqrtf(w * w + x * x + y * y + z * z); }

	void normalize() {
		float n = length();
		w /= n; x /= n; y /= n; z /= n;
	}

	Vec3 toEuler() const {
		Vec3 e;
		float sqx = x * x, sqy = y * y, sqz = z * z, sqw = w * w;
		float sarg = -2 * (x * z - w * y) / (sqx + sqy + sqz + sqw);
		if (sarg <= -0.99999f) {
			e = Vec3(0, -PI / 2, -2 * atan2f(y, x));
		} else if (sarg >= 0.99999f) {
			e = Vec3(0, PI / 2, 2 * atan2f(y, x));
		} else {
			e.x = atan2f(2 * (y * z + w * x), sqw - sqx - sqy + sqz);
			e.y = asinf(sarg);
			e.z = atan2f(2 * (x * y + w * z), sqw + sqx - sqy - sqz);
		}
		return e;
	}

	float roll() const { return toEuler().x; }
	float pitch() const { return toEuler().y; }
	float yaw() const { return toEuler().z; }

	Quat operator*(const Quat& q) const {
		return Quat(
			w * q.w - x * q.x - y * q.y - z * q.z,
			w * q.x + x * q.w + y * q.z - z * q.y,
			w * q.y + y * q.w + z * q.x - x * q.z,
			w * q.z + z * q.w + x * q.y - y * q.x);
	}

	Quat inverse() const {
		float k = 1 / (w * w + x * x + y * y + z * z);
		return Quat(w * k, -x * k, -y * k, -z * k);
	}

	Vec3 rotate(const Vec3& v) const {
		Quat qv(0, v.x, v.y, v.z);
		Quat r = inverse() * qv * *this;
		return Vec3(r.x, r.y, r.z);
	}

	static Quat integrate(const Quat& q, const Quat& dq, bool norm = true) {
		Quat out = q * dq;
		if (norm) out.normalize();
		return out;
	}

	static Vec3 apply(const Vec3& v, const Quat& q) { return q.rotate(v); }

	size_t printTo(Print& p) const {
		return p.print(w, 6) + p.print(" ") + p.print(x, 6) + p.print(" ")
			+ p.print(y, 6) + p.print(" ") + p.print(z, 6);
	}
};
