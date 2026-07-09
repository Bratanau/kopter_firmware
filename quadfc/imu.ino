// IMU (MPU9250 и совместимые)

#include <SPI.h>
#include <FlixPeriph.h>
#include "vec3.h"
#include "lpf.h"
#include "core.h"

MPU9250 imu(SPI);
Vec3 imuMount(0, 0, PI / 2);

Vec3 gyro;
Vec3 gyroOffset;
Vec3 acc;
Vec3 accOffset;
Vec3 accScale(1, 1, 1);
LPF<Vec3> gyroOffsetLpf(0.001f);

void initIMU() {
	print("IMU: настройка\n");
	imu.begin();
	applyIMUConfig();
}

void applyIMUConfig() {
	imu.setAccelRange(imu.ACCEL_RANGE_4G);
	imu.setGyroRange(imu.GYRO_RANGE_2000DPS);
	imu.setDLPF(imu.DLPF_MAX);
	imu.setRate(imu.RATE_1KHZ_APPROX);
	imu.setupInterrupt();
}

void readIMU() {
	imu.waitForData();
	imu.getGyro(gyro.x, gyro.y, gyro.z);
	imu.getAccel(acc.x, acc.y, acc.z);
	trackGyroOffset();

	acc = (acc - accOffset) / accScale;
	gyro = gyro - gyroOffset;

	Quat mount = Quat::fromEuler(imuMount);
	acc = mount.rotate(acc);
	gyro = mount.rotate(gyro);
}

void trackGyroOffset() {
	static HoldSignal still(2);
	if (!still.update(onGround)) return;
	gyroOffset = gyroOffsetLpf.update(gyro);
}

void calibrateAccel() {
	print("Калибровка акселерометра\n");
	imu.setAccelRange(imu.ACCEL_RANGE_2G);

	const char* steps[] = {
		"1/6 Положите горизонтально [8 сек]",
		"2/6 Нос вверх [8 сек]",
		"3/6 Нос вниз [8 сек]",
		"4/6 Правый борт [8 сек]",
		"5/6 Левый борт [8 сек]",
		"6/6 Перевёрнуто [8 сек]"
	};

	static Vec3 accMax(-INFINITY, -INFINITY, -INFINITY);
	static Vec3 accMin(INFINITY, INFINITY, INFINITY);

	for (int s = 0; s < 6; s++) {
		print("%s\n", steps[s]);
		waitSec(8);
		acc = Vec3(0, 0, 0);
		for (int i = 0; i < 1000; i++) {
			imu.waitForData();
			Vec3 sample;
			imu.getAccel(sample.x, sample.y, sample.z);
			acc += sample;
		}
		acc = acc / 1000.f;
		if (acc.x > accMax.x) accMax.x = acc.x;
		if (acc.y > accMax.y) accMax.y = acc.y;
		if (acc.z > accMax.z) accMax.z = acc.z;
		if (acc.x < accMin.x) accMin.x = acc.x;
		if (acc.y < accMin.y) accMin.y = acc.y;
		if (acc.z < accMin.z) accMin.z = acc.z;
	}

	accScale = (accMax - accMin) / 2 / GRAVITY;
	accOffset = (accMax + accMin) / 2;
	dumpIMUCal();
	print("Калибровка завершена\n");
	applyIMUConfig();
}

void dumpIMUCal() {
	print("gyro offset: %f %f %f\n", gyroOffset.x, gyroOffset.y, gyroOffset.z);
	print("acc offset:  %f %f %f\n", accOffset.x, accOffset.y, accOffset.z);
	print("acc scale:   %f %f %f\n", accScale.x, accScale.y, accScale.z);
}

void dumpIMU() {
	imu.status() ? print("status: ERROR %d\n", imu.status()) : print("status: OK\n");
	print("model: %s\n", imu.getModel());
	print("rate: %.0f Hz\n", loopHz);
	print("temp: %.1f C\n", imu.getTemp());
	print("gyro: %f %f %f\n", gyro.x, gyro.y, gyro.z);
	print("acc:  %f %f %f\n", acc.x, acc.y, acc.z);
}
