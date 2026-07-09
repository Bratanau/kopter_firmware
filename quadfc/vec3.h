// Трёхмерный вектор

#pragma once

class Vec3 : public Printable {
public:
	float x, y, z;

	Vec3() : x(0), y(0), z(0) {}
	Vec3(float x, float y, float z) : x(x), y(y), z(z) {}

	bool isZero() const { return x == 0 && y == 0 && z == 0; }
	bool ok() const { return isfinite(x) && isfinite(y) && isfinite(z); }
	bool bad() const { return !ok(); }
	void invalidate() { x = y = z = NAN; }

	float length() const { return sqrtf(x * x + y * y + z * z); }

	void normalize() {
		float n = length();
		x /= n; y /= n; z /= n;
	}

	Vec3 operator+(float s) const { return Vec3(x + s, y + s, z + s); }
	Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
	Vec3 operator/(float s) const { return Vec3(x / s, y / s, z / s); }
	Vec3 operator+(const Vec3& v) const { return Vec3(x + v.x, y + v.y, z + v.z); }
	Vec3 operator-(const Vec3& v) const { return Vec3(x - v.x, y - v.y, z - v.z); }
	Vec3& operator+=(const Vec3& v) { return *this = *this + v; }
	Vec3& operator-=(const Vec3& v) { return *this = *this - v; }
	Vec3 operator*(const Vec3& v) const { return Vec3(x * v.x, y * v.y, z * v.z); }
	Vec3 operator/(const Vec3& v) const { return Vec3(x / v.x, y / v.y, z / v.z); }
	bool operator==(const Vec3& v) const { return x == v.x && y == v.y && z == v.z; }
	bool operator!=(const Vec3& v) const { return !(*this == v); }

	static float dot(const Vec3& a, const Vec3& b) {
		return a.x * b.x + a.y * b.y + a.z * b.z;
	}

	static Vec3 cross(const Vec3& a, const Vec3& b) {
		return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
	}

	static float angleBetween(const Vec3& a, const Vec3& b) {
		return acosf(constrain(dot(a, b) / (a.length() * b.length()), -1.f, 1.f));
	}

	static Vec3 rotationBetween(const Vec3& from, const Vec3& to) {
		float fn = from.length(), tn = to.length();
		if (fn < 1e-6f || tn < 1e-6f) return Vec3(0, 0, 0);
		Vec3 axis = cross(from, to);
		if (axis.length() < 1e-6f) {
			if (dot(from, to) > 0) return Vec3(0, 0, 0);
			Vec3 perp = cross(from, Vec3(1, 0, 0));
			if (perp.length() < 1e-6f) perp = cross(from, Vec3(0, 1, 0));
			perp.normalize();
			return perp * PI;
		}
		axis.normalize();
		return axis * angleBetween(from, to);
	}

	size_t printTo(Print& p) const {
		return p.print(x, 6) + p.print(" ") + p.print(y, 6) + p.print(" ") + p.print(z, 6);
	}
};

inline Vec3 operator*(float s, const Vec3& v) { return v * s; }
inline Vec3 operator+(float s, const Vec3& v) { return v + s; }
