/**
 * Web Server Module - Header
 * Simple PID tuning interface
 */

#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include <Arduino.h>
#include <WiFi.h>
#include <DNSServer.h>
#include <ESPAsyncWebServer.h>
#include "Config.h"

// Current PID parameters
extern PIDParams currentPID;

// Initialize web server and WiFi AP
void setupWebServer();

// Process DNS requests (call in loop)
void handleWebServer();

// Get HTML page content
String getHTMLPage();
String getSimpleHTML();

// Handle GET /pid endpoint
String getPIDJSON();

// Handle POST /pid endpoint
void handlePIDUpdate(AsyncWebServerRequest *request);

// Handle POST /save endpoint
void handleSaveRequest(AsyncWebServerRequest *request);

#endif // WEB_SERVER_H
