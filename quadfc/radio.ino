// Wi-Fi / ESP-NOW / UDP

#include <WiFi.h>
#include <WiFiAP.h>
#include <WiFiUdp.h>
#include <MacAddress.h>
#include <ESP32_NOW_Serial.h>
#include <Preferences.h>
#include "core.h"

extern Preferences nvs;

const int NET_OFF = 0, NET_AP = 1, NET_STA = 2, NET_ESPNOW = 3;
int netMode = NET_AP;
int netLongRange = 0;
int udpPortLocal = 14550;
int udpPortRemote = 14550;
IPAddress udpPeer = "255.255.255.255";
WiFiUDP udp;

EspNowLink espLink(NULL, 0, WIFI_IF_AP);
EspNowLink espBeacon(ESP_NOW.BROADCAST_ADDR, 0, WIFI_IF_AP);
int espChannel = 6;

void initRadio() {
	print("Сеть: настройка\n");
	WiFi.enableLongRange(netLongRange);

	if (netMode == NET_AP) {
		WiFi.softAP(nvs.getString("AP_SSID", "QuadFC").c_str(), nvs.getString("AP_PASS", "quadfc123").c_str());
		udp.begin(udpPortLocal);
	}

	if (netMode == NET_STA) {
		WiFi.begin(nvs.getString("STA_SSID", "").c_str(), nvs.getString("STA_PASS", "").c_str());
		udp.begin(udpPortLocal);
	}

	if (netMode == NET_ESPNOW) {
		WiFi.mode(WIFI_AP);
		WiFi.setChannel(espChannel);
		espLink.addr(MacAddress(nvs.getString("ESPNOW_MAC", "FF:FF:FF:FF:FF:FF").c_str()));
		String key = nvs.getString("ESPNOW_KEY", "");
		espLink.setKey(key.isEmpty() ? nullptr : (const uint8_t*)key.c_str());
		espLink.begin();
		espBeacon.begin();
	}

	WiFi.setSleep(false);
}

void sendRadio(const uint8_t* buf, int len) {
	if (espLink) {
		espLink.write(buf, len);
		static Throttle ping(2);
		if (ping) espBeacon.write((const uint8_t*)"qfc", 3);
		return;
	}
	if (WiFi.softAPgetStationNum() == 0 && !WiFi.isConnected()) return;
	udp.beginPacket(udpPeer, udpPortRemote);
	udp.write(buf, len);
	udp.endPacket();
}

int recvRadio(uint8_t* buf, int len) {
	if (espLink) return espLink.read(buf, len);
	if (WiFi.softAPgetStationNum() == 0 && !WiFi.isConnected()) return 0;
	udp.parsePacket();
	if (udp.remoteIP()) udpPeer = udp.remoteIP();
	return udp.read(buf, len);
}

void dumpNetwork() {
	if (espLink) {
		print("Режим: ESP-NOW\n");
		print("MAC: %s\n", WiFi.softAPmacAddress().c_str());
		print("Peer: %s\n", MacAddress(espLink.addr()).toString().c_str());
		print("Потери: %d\n", espLink.dropped);
	} else if (WiFi.getMode() == WIFI_MODE_AP) {
		print("Режим: точка доступа\n");
		print("SSID: %s\n", WiFi.softAPSSID().c_str());
		print("IP: %s\n", WiFi.softAPIP().toString().c_str());
		print("Клиентов: %d\n", WiFi.softAPgetStationNum());
	} else if (WiFi.getMode() == WIFI_MODE_STA) {
		print("Режим: клиент\n");
		print("Подключён: %d\n", WiFi.isConnected());
		print("IP: %s\n", WiFi.localIP().toString().c_str());
	} else {
		print("Режим: выключен\n");
	}
	print("MAVLink: %d\n", mavLinked);
}

void saveNetwork(int mode, const char* a, const char* b) {
	MacAddress mac;
	if (mode == NET_AP && strlen(a) > 0 && strlen(b) >= 8) {
		nvs.putString("AP_SSID", a);
		nvs.putString("AP_PASS", b);
	} else if (mode == NET_STA && strlen(a) > 0 && strlen(b) >= 8) {
		nvs.putString("STA_SSID", a);
		nvs.putString("STA_PASS", b);
	} else if (mode == NET_ESPNOW && mac.fromString(a)) {
		nvs.putString("ESPNOW_MAC", a);
		nvs.putString("ESPNOW_KEY", strlen(b) == ESP_NOW_KEY_LEN ? b : "");
	} else {
		print("Неверные параметры\n");
		return;
	}
	print("Перезагрузите плату\n");
}

void setNetMode(const String& mode) {
	if (mode == "ap") netMode = NET_AP;
	else if (mode == "sta") netMode = NET_STA;
	else if (mode == "espnow") netMode = NET_ESPNOW;
	else if (mode == "off") netMode = NET_OFF;
	else { print("Неизвестный режим\n"); return; }
	static const char* names[] = {"выкл", "AP", "STA", "ESP-NOW"};
	print("Сеть: %s (нужна перезагрузка)\n", names[netMode]);
}
