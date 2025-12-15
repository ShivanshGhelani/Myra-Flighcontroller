/**
 * ESP32-S3 XIAO - Synchronous Web Server Test
 * Uses built-in WiFiServer instead of AsyncWebServer
 * This is more stable for XIAO ESP32-S3
 */

#include <Arduino.h>
#include <WiFi.h>
#include <DNSServer.h>

const char* ssid = "FlightController";
const char* password = "12345678";

WiFiServer server(80);
DNSServer dnsServer;
const byte DNS_PORT = 53;

unsigned long requestCount = 0;

void setup() {
    Serial.begin(115200);
    delay(2000);
    
    Serial.println("\n=== ESP32-S3 XIAO Sync Web Server Test ===\n");
    
    // Configure LED
    pinMode(21, OUTPUT);
    digitalWrite(21, LOW);
    
    // Reduce WiFi TX power to avoid brownout
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    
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
    Serial.print("  TX Power: 8.5dBm (reduced for stability)\n");
    
    // Start DNS server
    dnsServer.start(DNS_PORT, "*", local_IP);
    Serial.println("✓ DNS server started");
    
    // Start web server
    server.begin();
    Serial.println("✓ Web server started");
    Serial.println("\nConnect to: FlightController");
    Serial.println("Then open: http://192.168.4.1\n");
}

void loop() {
    dnsServer.processNextRequest();
    
    // Check for client connections
    WiFiClient client = server.available();
    
    if (client) {
        requestCount++;
        Serial.printf("[%lu] New client from: %s\n", 
                      requestCount, 
                      client.remoteIP().toString().c_str());
        
        digitalWrite(21, HIGH); // LED on during request
        
        String request = "";
        unsigned long timeout = millis();
        
        // Read request (with timeout)
        while (client.connected() && (millis() - timeout < 2000)) {
            if (client.available()) {
                char c = client.read();
                request += c;
                if (request.endsWith("\r\n\r\n")) {
                    break; // End of HTTP headers
                }
            }
            yield();
        }
        
        Serial.println("Request received:");
        Serial.println(request.substring(0, 100)); // Print first 100 chars
        
        // Send HTTP response
        client.println("HTTP/1.1 200 OK");
        client.println("Content-Type: text/html");
        client.println("Connection: close");
        client.println();
        
        // HTML content
        client.println("<!DOCTYPE html>");
        client.println("<html><head><title>Flight Controller</title>");
        client.println("<meta name='viewport' content='width=device-width, initial-scale=1'>");
        client.println("<style>");
        client.println("body { font-family: Arial; text-align: center; margin: 50px; }");
        client.println("h1 { color: #4CAF50; }");
        client.println(".box { background: #f0f0f0; padding: 20px; border-radius: 10px; }");
        client.println("</style></head><body>");
        client.println("<h1>✓ ESP32-S3 Web Server Works!</h1>");
        client.println("<div class='box'>");
        client.println("<p><strong>Request Count:</strong> " + String(requestCount) + "</p>");
        client.println("<p><strong>IP Address:</strong> " + WiFi.softAPIP().toString() + "</p>");
        client.println("<p><strong>Connected Clients:</strong> " + String(WiFi.softAPgetStationNum()) + "</p>");
        client.println("<p><strong>Uptime:</strong> " + String(millis() / 1000) + " seconds</p>");
        client.println("</div>");
        client.println("<p><a href='/'>Refresh</a></p>");
        client.println("</body></html>");
        
        delay(10);
        client.stop();
        
        digitalWrite(21, LOW);
        Serial.println("Response sent, client disconnected\n");
    }
    
    // LED heartbeat when idle
    static unsigned long lastBlink = 0;
    if (millis() - lastBlink >= 1000) {
        lastBlink = millis();
        if (!client) {
            digitalWrite(21, !digitalRead(21));
        }
    }
    
    // Status every 10 seconds
    static unsigned long lastStatus = 0;
    if (millis() - lastStatus >= 10000) {
        lastStatus = millis();
        Serial.printf("Status: Clients=%d, Requests=%lu, Uptime=%lu sec\n", 
                      WiFi.softAPgetStationNum(), requestCount, millis()/1000);
    }
    
    yield();
}
