BOARD = esp32:esp32:d1_mini32:DebugLevel=error
PORT := $(strip $(wildcard /dev/serial/by-id/usb-Silicon_Labs_CP21* /dev/serial/by-id/usb-1a86_USB_Single_Serial_* /dev/cu.usbserial-* /dev/cu.usbmodem* COM*))

export ARDUINO_NETWORK_CONNECTION_TIMEOUT := 1h

build: .core .libs
	arduino-cli compile --fqbn $(BOARD) quadfc

upload: build
	arduino-cli upload --fqbn $(BOARD) -p "$(PORT)" quadfc

monitor:
	arduino-cli monitor -p "$(PORT)" -c baudrate=115200

.core:
	arduino-cli core update-index --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
	arduino-cli core install esp32:esp32@3.3.10 --additional-urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
	touch .core

.libs:
	arduino-cli lib update-index
	arduino-cli lib install "FlixPeriph"
	arduino-cli lib install "MAVLink"@2.0.25
	touch .libs

clean:
	rm -rf quadfc/build quadfc/cache .core .libs

.PHONY: build upload monitor clean
