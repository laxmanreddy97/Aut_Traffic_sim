#include <WiFi.h>
#include <WebServer.h>

// Fill these in with your actual Wi-Fi credentials before upload.
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const int APPROACH_1_LED = 13;
const int APPROACH_2_LED = 17;
const int APPROACH_3_LED = 21;
const int APPROACH_4_LED = 25;

const int LED_BRIGHTNESS = 5;  // 0-255; ~2% duty cycle
const int PWM_FREQUENCY = 5000;
const int PWM_RESOLUTION = 8;

WebServer server(80);

void allRed() {
  analogWrite(APPROACH_1_LED, 0);
  analogWrite(APPROACH_2_LED, 0);
  analogWrite(APPROACH_3_LED, 0);
  analogWrite(APPROACH_4_LED, 0);
}

void handleRoot() {
  server.send(200, "text/plain", "ESP32 traffic controller online");
}

void handleSignal() {
  String phase = server.arg("phase");
  String road = server.arg("road");

  allRed();

  if (phase == "GREEN") {
    if (road == "approach_1") {
      analogWrite(APPROACH_1_LED, LED_BRIGHTNESS);
    } else if (road == "approach_2") {
      analogWrite(APPROACH_2_LED, LED_BRIGHTNESS);
    } else if (road == "approach_3") {
      analogWrite(APPROACH_3_LED, LED_BRIGHTNESS);
    } else if (road == "approach_4") {
      analogWrite(APPROACH_4_LED, LED_BRIGHTNESS);
    } else {
      server.send(400, "text/plain", "Invalid approach");
      return;
    }
  } else if (phase != "YELLOW" && phase != "ALL_RED") {
    server.send(400, "text/plain", "Invalid phase");
    return;
  }

  Serial.printf("Signal phase: %s | Road: %s\n", phase.c_str(), road.c_str());
  server.send(200, "application/json", "{\"message\":\"Signal state applied\"}");
}

void setup() {
  Serial.begin(115200);

  pinMode(APPROACH_1_LED, OUTPUT);
  pinMode(APPROACH_2_LED, OUTPUT);
  pinMode(APPROACH_3_LED, OUTPUT);
  pinMode(APPROACH_4_LED, OUTPUT);

  analogWriteResolution(APPROACH_1_LED, PWM_RESOLUTION);
  analogWriteResolution(APPROACH_2_LED, PWM_RESOLUTION);
  analogWriteResolution(APPROACH_3_LED, PWM_RESOLUTION);
  analogWriteResolution(APPROACH_4_LED, PWM_RESOLUTION);

  analogWriteFrequency(APPROACH_1_LED, PWM_FREQUENCY);
  analogWriteFrequency(APPROACH_2_LED, PWM_FREQUENCY);
  analogWriteFrequency(APPROACH_3_LED, PWM_FREQUENCY);
  analogWriteFrequency(APPROACH_4_LED, PWM_FREQUENCY);

  allRed();

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nWi-Fi connected");
  Serial.print("ESP32 IP: ");
  Serial.println(WiFi.localIP());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/signal", HTTP_GET, handleSignal);
  server.begin();

  Serial.println("Signal server ready");
}

void loop() {
  server.handleClient();
}
