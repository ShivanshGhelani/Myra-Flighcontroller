/**
 * ESP32-S3 XIAO - Web Server Diagnostic Test
 * Minimal test to verify WiFi AP and web server work
 */

#include <Arduino.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPAsyncWebServer.h>

const char* ssid = "FlightController";
const char* password = "12345678";

AsyncWebServer server(80);
DNSServer dnsServer;
const byte DNS_PORT = 53;

unsigned long requestCount = 0;

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n=== ESP32-S3 XIAO Web Server Test ===\n");
    
    // Configure LED
    pinMode(21, OUTPUT);
    
    // Stop any existing WiFi
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(500);
    
    // Configure AP
    Serial.println("[WiFi] Starting AP...");
    WiFi.mode(WIFI_AP);
    delay(100);
    
    IPAddress local_IP(192, 168, 4, 1);
    IPAddress gateway(192, 168, 4, 1);
    IPAddress subnet(255, 255, 255, 0);
    
    WiFi.softAPConfig(local_IP, gateway, subnet);
    
    if (!WiFi.softAP(ssid, password, 1, 0, 4)) {
        Serial.println("  ERROR: AP failed!");
        while(1) { delay(1000); }
    }
    
    delay(500);
    Serial.print("  IP: ");
    Serial.println(WiFi.softAPIP());
    
    // Start DNS server
    dnsServer.start(DNS_PORT, "*", local_IP);
    Serial.println("✓ DNS server started");
    
    // Setup routes - respond to EVERYTHING
    server.onNotFound([](AsyncWebServerRequest *request){
        requestCount++;
        Serial.printf("[%lu] Request from %s: %s\n", 
                      requestCount, 
                      request->client()->remoteIP().toString().c_str(),
                      request->url().c_str());
        
        String html = "<!DOCTYPE html><html><head><title>TEST</title></head>";
        html += "<body><h1>ESP32 Web Server Works!</h1>";
        html += "<p>Request count: " + String(requestCount) + "</p>";
        html += "<p>IP: " + WiFi.softAPIP().toString() + "</p>";
        html += "<p>Clients: " + String(WiFi.softAPgetStationNum()) + "</p>";
        html += "</body></html>";
        
        request->send(200, "text/html", html);
    });
    
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        requestCount++;
        Serial.printf("[%lu] Root request\n", requestCount);
        
        String html = "<!DOCTYPE html><html><head><title>TEST</title></head>";
        html += "<body><h1>ESP32 Web Server Works!</h1>";
        html += "<p>Request count: " + String(requestCount) + "</p>";
        html += "</body></html>";
        
        request->send(200, "text/html", html);
    });
    
    server.begin();
    Serial.println("✓ Web server started");
    Serial.println("\nConnect to: FlightController");
    Serial.println("Then open: http://192.168.4.1\n");
}

void loop() {
    dnsServer.processNextRequest();
    
    // LED heartbeat
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink >= 500) {
        lastBlink = millis();
        digitalWrite(21, !digitalRead(21));
    }
    
    // Status every 5 seconds
    static unsigned long lastStatus = 0;
    if (millis() - lastStatus >= 5000) {
        lastStatus = millis();
        Serial.printf("Status: Clients=%d, Requests=%lu\n", 
                      WiFi.softAPgetStationNum(), requestCount);
    }
    
    yield();
}
