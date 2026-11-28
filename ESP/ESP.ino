#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <FS.h>

const char* ssid = "Titenet-IoT";
const char* password = "7kDtaphg";

ESP8266WebServer server(80);


void setup() {
  Serial.begin(9600);

  if (!SPIFFS.begin()) {
    Serial.println("Error while mounting SPIFFS");
    return;
  }

  Serial.print("\nConnecting to " + String(ssid));
  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("\nIP address: " +
                 WiFi.localIP().toString());

  server.serveStatic("/", SPIFFS, "/index.html");
  server.serveStatic("/style.css", SPIFFS, "/style.css");
  server.serveStatic("/script.js", SPIFFS, "/script.js");
  server.serveStatic("/favicon.ico", SPIFFS, "/favicon.png");

  server.on("/forwards10", []() {
    handleMove(10);
  });

  server.on("/forwards50", []() {
    handleMove(50);
  });

  server.on("/backwards10", []() {
    handleMove(-10);
  });

  server.on("/backwards50", []() {
    handleMove(-50);
  });

  server.on("/compass", handleCompass);

  server.on("/findDirection", []() {
    if (!server.hasArg("direction")) {
      server.send(400, "text/plain", "Missing direction");
      return;
    }

  String direction = server.arg("direction");

  if (direction != "North" &&
      direction != "East" &&
      direction != "South" &&
      direction != "West") {
    server.send(400, "text/plain", "Invalid direction");
    return;
  }

  Serial.println("find:" + direction);
  server.send(200, "text/plain", "OK");
});

  server.on("/speed", handleSpeed);

  server.onNotFound(handleNotFound);

  server.begin();
}


void loop() {
  // Handle incoming webpage requests
  server.handleClient();
}


// MOVEMENT

void handleMove(int distance) {
  // Send movement command to Arduino Mega
  Serial.println("Move:" + String(distance));

  // Confirm request
  server.send(200, "text/plain", "OK");
}


// COMPASS

void handleCompass() {
  if (server.hasArg("value")) {
    String valueString = server.arg("value");

    // Send relative turning command to Mega
    Serial.println("Turn:" + valueString);
  }

  server.send(200, "text/plain", "OK");
}


// SPEED CONTROL

void handleSpeed() {
  if (!server.hasArg("value")) {
    server.send(400, "text/plain", "Missing speed");
    return;
  }

  String speedText = server.arg("value");

  if (speedText.length() == 0 ||
      speedText.length() > 3) {
    server.send(400, "text/plain", "Invalid speed");
    return;
  }

  for (unsigned int i = 0; i < speedText.length(); i++) {
    if (!isDigit(speedText[i])) {
      server.send(400, "text/plain", "Invalid speed");
      return;
    }
  }

  int speed = speedText.toInt();

  if (speed < 0 || speed > 255) {
    server.send(400, "text/plain",
                "Speed must be between 0 and 255");
    return;
  }

  Serial.println("Speed:" + String(speed));

  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  server.send(404, "text/plain", "404: Not Found");
}
