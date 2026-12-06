#include <WiFi.h>
#include <Keypad.h>

// -------- WIFI CONFIG --------
const char* ssid = "Galaxy s22 ultra";
const char* password = "0123456789";

const char* host = "10.189.156.50";   // 🔥 your PC IP
const int port = 5000;

WiFiClient client;

// -------- KEYPAD CONFIG --------
const byte ROWS = 4;
const byte COLS = 4;

char keys[ROWS][COLS] = {
  {'1','2','3','4'},
  {'5','6','7','8'},
  {'9','A','B','C'},
  {'D','E','F','G'}
};

byte rowPins[ROWS] = {27, 14, 12, 13};
byte colPins[COLS] = {26, 25, 33, 32};

Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);


float latitude = 19.0760;
float longitude = 72.8777;

float stepSize = 0.01;

unsigned long lastUpdate = 0;
unsigned long lastPrint = 0;

char activeKey = NO_KEY;   

void setup() {
  Serial.begin(115200);
  Serial.println("GPS Control Stable");

 
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nConnected to WiFi");

  while (!client.connect(host, port)) {
    Serial.println("Connecting to PC...");
    delay(1000);
  }

  Serial.println("Connected to PC server");
}

void loop() {

  char key = keypad.getKey();


  if (key) {
    activeKey = key;
  }


  if (!keypad.getState()) {
    activeKey = NO_KEY;
  }


  if (millis() - lastUpdate > 100) {
    lastUpdate = millis();

    switch (activeKey) {
      case '1': latitude += stepSize; break;
      case '2': longitude += stepSize; break;
      case '3': latitude -= stepSize; break;
      case '4': longitude -= stepSize; break;
    }

    latitude = constrain(latitude, -90.0, 90.0);
    longitude = constrain(longitude, -180.0, 180.0);
  }


  if (activeKey == 'F') {
    if (millis() - lastPrint > 300) {
      lastPrint = millis();

      Serial.print("Current Location → Lat: ");
      Serial.print(latitude, 6);
      Serial.print(" | Lon: ");
      Serial.println(longitude, 6);

  
      client.print("Current Location → Lat: ");
      client.print(latitude, 6);
      client.print(" | Lon: ");
      client.println(longitude, 6);
    }
  }


  if (key == 'G') {

    float noisyLat = latitude + random(-5, 5) / 100000.0;
    float noisyLon = longitude + random(-5, 5) / 100000.0;

    Serial.print("New location logged: ");
    Serial.print(noisyLat, 6);
    Serial.print(", ");
    Serial.println(noisyLon, 6);

    // 🔥 MIRROR TO WIFI
    client.print("New location logged: ");
    client.print(noisyLat, 6);
    client.print(", ");
    client.println(noisyLon, 6);
  }

  // -------- AUTO RECONNECT --------
  if (!client.connected()) {
    client.connect(host, port);
  }
}