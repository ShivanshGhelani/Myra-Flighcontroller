/**
 * ESP32-S3 XIAO - WiFi Only Test (No USB Serial)
 * Disables USB CDC to avoid power conflicts with WiFi
 * LED blinks = alive, Fast blinks = client connected, Solid = serving request
 */

#include <Arduino.h>
#include <WiFi.h>

const char* ssid = "FlightController";
const char* password = "12345678";

WiFiServer server(80);
unsigned long requestCount = 0;

void blinkLED(int times, int delayMs) {
    for (int i = 0; i < times; i++) {
        digitalWrite(21, HIGH);
        delay(delayMs);
        digitalWrite(21, LOW);
        delay(delayMs);
    }
}

void setup() {
    // Configure LED FIRST
    pinMode(21, OUTPUT);
    
    // Startup blink pattern: 5 fast blinks
    for (int i = 0; i < 5; i++) {
        digitalWrite(21, HIGH);
        delay(100);
        digitalWrite(21, LOW);
        delay(100);
    }
    delay(1000);
    
    // CRITICAL: Reduce WiFi power to minimum
    WiFi.setTxPower(WIFI_POWER_2dBm); // Minimum power
    
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(500);
    
    // Configure AP with minimal settings
    WiFi.mode(WIFI_AP);
    delay(200);
    
    IPAddress local_IP(192, 168, 4, 1);
    IPAddress gateway(192, 168, 4, 1);
    IPAddress subnet(255, 255, 255, 0);
    
    WiFi.softAPConfig(local_IP, gateway, subnet);
    
    // Start AP with minimal connections
    if (WiFi.softAP(ssid, password, 1, 0, 1)) {
        // Success: 3 long blinks
        for (int i = 0; i < 3; i++) {
            digitalWrite(21, HIGH);
            delay(500);
            digitalWrite(21, LOW);
            delay(300);
        }
    } else {
        // Failed: rapid blinks forever
        while(1) {
            digitalWrite(21, !digitalRead(21));
            delay(50);
        }
    }
    
    delay(1000);
    
    // Start server
    server.begin();
    
    // Ready: solid LED for 2 seconds
    digitalWrite(21, HIGH);
    delay(2000);
    digitalWrite(21, LOW);
}

void loop() {
    // Heartbeat: 1 blink per second when idle
    static unsigned long lastBlink = 0;
    static bool ledState = false;
    
    if (millis() - lastBlink >= 1000) {
        lastBlink = millis();
        ledState = !ledState;
        digitalWrite(21, ledState);
    }
    
    // Check for client
    WiFiClient client = server.available();
    
    if (client) {
        requestCount++;
        
        // Client connected: solid LED
        digitalWrite(21, HIGH);
        
        String request = "";
        unsigned long timeout = millis();
        
        // Read request with timeout
        while (client.connected() && (millis() - timeout < 1000)) {
            if (client.available()) {
                char c = client.read();
                request += c;
                if (request.endsWith("\r\n\r\n")) {
                    break;
                }
            }
            delayMicroseconds(100);
        }
        
        // Send minimal response
        client.print("HTTP/1.1 200 OK\r\n");
        client.print("Content-Type: text/html\r\n");
        client.print("Connection: close\r\n\r\n");
        client.print("<!DOCTYPE html><html><head>");
        client.print("<meta name='viewport' content='width=device-width'>");
        client.print("<title>FC</title></head><body>");
        client.print("<h1>ESP32 Works!</h1>");
        client.print("<p>Requests: ");
        client.print(requestCount);
        client.print("</p>");
        client.print("<p>Clients: ");
        client.print(WiFi.softAPgetStationNum());
        client.print("</p>");
        client.print("<p><a href='/'>Refresh</a></p>");
        client.print("</body></html>");
        
        delay(10);
        client.stop();
        
        // Request served: 2 fast blinks
        blinkLED(2, 100);
        
        lastBlink = millis(); // Reset heartbeat
    }
    
    yield();
}
