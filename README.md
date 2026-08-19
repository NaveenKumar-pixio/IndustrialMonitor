# 🚀 IndusTrack: IoT Industrial Monitor

## 📝 Overview
✨ **AI Generated** ✨

**IndusTrack v3** is a robust, high-performance IoT industrial monitoring system built on the ESP8266. Designed for factory floors, heavy machinery, or critical infrastructure, it provides real-time telemetry to prevent equipment failure and ensure operational safety.

The system continuously samples three critical domains:
1. **Environmental:** Ambient temperature and humidity (via DHT11) to detect overheating.
2. **Electrical:** True RMS AC voltage (via ZMPT101B) with advanced auto-calibration and clipping detection to monitor power stability.
3. **Mechanical:** 6-axis vibration, shock, and orientation (via MPU6050 Accelerometer/Gyroscope) to detect anomalous machine vibrations.

Data is displayed locally on a 16x2 I2C LCD, and critical threshold breaches instantly trigger a local hardware buzzer. To ensure seamless remote monitoring, IndusTrack v3 ditches traditional HTTP polling in favor of **Server-Sent Events (SSE)**. This allows the ESP8266 to push live, high-frequency telemetry to a stunning, dark-themed, sci-fi inspired web dashboard without bogging down the microcontroller's network stack.

## 🛠️ Tech Stack
- **Type:** Industrial IoT / Condition Monitoring
- **Microcontroller:** ESP8266 (NodeMCU/Wemos D1 Mini)
- **Sensors:** 
  - DHT11 (Temperature & Humidity)
  - MPU6050 (3-Axis Accelerometer & 3-Axis Gyroscope via I2C)
  - ZMPT101B (Analog AC Voltage Transformer)
- **Hardware:** 16x2 I2C LCD, Active Buzzer
- **Libraries:** `ESP8266WiFi`, `ESPAsyncWebServer`, `Adafruit_Sensor`, `DHT`, `Adafruit_MPU6050`, `LiquidCrystal_I2C`
- **Web UI:** Embedded HTML/CSS/JS featuring animated gauges, dynamic sparkline charts, and real-time SSE updates.

## ⚙️ Setup & Usage
- **Hardware Wiring:**
  - **DHT11:** Data \u2192 D4 (GPIO 2)
  - **Buzzer:** \u2192 D3 (GPIO 0)
  - **ZMPT101B:** Analog Out \u2192 A0
  - **MPU6050 & LCD (I2C):** SDA \u2192 D2 (GPIO 4), SCL \u2192 D1 (GPIO 5) *(Note: Ensure stable 3.3V/5V power depending on module requirements).*
- **Voltage Calibration (Crucial):**
  1. In the code, set `CALIB_FACTOR = 1.0;`. Compile and upload.
  2. With *no* AC connected, let the system boot (it auto-calibrates the DC offset).
  3. Connect a known AC mains voltage (e.g., 230V). Open the Serial Monitor and note the printed `rmsRaw` value.
  4. Calculate the true factor: `New CALIB_FACTOR = Known Voltage / rmsRaw`.
  5. Update the `CALIB_FACTOR` variable in the code and re-upload.
- **Operation:**
  1. Update `ssid` and `password` with your network credentials.
  2. Boot the device. The LCD will display the local IP address upon connecting to WiFi.
  3. Access the IP address in a modern web browser to view the IndusTrack Dashboard.
  4. The system will automatically flash warning banners and sound the physical buzzer if Voltage, Temperature, or Vibration (Accel magnitude) thresholds are exceeded.

---
<div align="center">
  <h3>Developed by <b>Pixio Innovation</b></h3>
  <p><i>Coded By Navii</i></p>
</div>
