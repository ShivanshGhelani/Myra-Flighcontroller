/**
 * Web Server Module - Implementation
 * Simple PID tuning interface
 */

#include "WebServer.h"
#include "I2CComm.h"

AsyncWebServer server(WEB_SERVER_PORT);
DNSServer dnsServer;
PIDParams currentPID;

const byte DNS_PORT = 53;

String getSimpleHTML() {
    return getHTMLPage();  // Use full HTML (ESP32-S3 can handle it fine)
}

void setupWebServer() {
    DEBUG_SERIAL.println("[WiFi] Starting Access Point...");
    
    // Disconnect any existing connections (critical for XIAO ESP32-S3)
    WiFi.disconnect(true);
    delay(100);
    
    // Configure AP with specific settings for XIAO ESP32-S3
    WiFi.mode(WIFI_AP);
    delay(100);
    
    // Start WiFi in AP mode with manual IP configuration
    IPAddress local_IP(192, 168, 4, 1);
    IPAddress gateway(192, 168, 4, 1);
    IPAddress subnet(255, 255, 255, 0);
    
    WiFi.softAPConfig(local_IP, gateway, subnet);
    
    bool apStarted = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 1, 0, 4); // Channel 1, hidden=0, max_conn=4
    
    if (!apStarted) {
        DEBUG_SERIAL.println("  ERROR: Failed to start AP!");
        return;
    }
    
    delay(500); // Give AP time to stabilize
    
    IPAddress IP = WiFi.softAPIP();
    DEBUG_SERIAL.print("  SSID: ");
    DEBUG_SERIAL.println(WIFI_AP_SSID);
    DEBUG_SERIAL.print("  Password: ");
    DEBUG_SERIAL.println(WIFI_AP_PASSWORD);
    DEBUG_SERIAL.print("  IP Address: ");
    DEBUG_SERIAL.println(IP);
    DEBUG_SERIAL.print("  Clients: ");
    DEBUG_SERIAL.println(WiFi.softAPgetStationNum());
    
    // Initialize default cascaded PID values
    currentPID.angle_kp = DEFAULT_ANGLE_KP;
    currentPID.angle_ki = DEFAULT_ANGLE_KI;
    currentPID.rate_kp_roll_pitch = DEFAULT_RATE_KP_ROLL_PITCH;
    currentPID.rate_ki_roll_pitch = DEFAULT_RATE_KI_ROLL_PITCH;
    currentPID.rate_kd_roll_pitch = DEFAULT_RATE_KD_ROLL_PITCH;
    currentPID.yaw_rate_kp = DEFAULT_YAW_RATE_KP;
    currentPID.yaw_rate_ki = DEFAULT_YAW_RATE_KI;
    currentPID.yaw_rate_kd = DEFAULT_YAW_RATE_KD;
    currentPID.dt = DEFAULT_DT;
    
    DEBUG_SERIAL.println("  Using default PID values (will sync from Teensy on page load)");
    
    // Route: Main page - serve full HTML
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/html", getSimpleHTML());
    });
    
    // Route: Get current PID values (JSON) - returns current values only (no I2C fetch)
    server.on("/pid", HTTP_GET, [](AsyncWebServerRequest *request){
        // Just return current PID (defaults or last applied)
        // User must click "Reload" button to fetch from Teensy
        request->send(200, "application/json", getPIDJSON());
    });
    
    // Route: Reload PID from Teensy
    server.on("/reload", HTTP_GET, [](AsyncWebServerRequest *request){
        PIDParams params;
        I2CResult result = requestPIDValues(params);
        if (result == I2C_OK || result == I2C_CACHED) {
            // CRITICAL FIX: Update currentPID with values from Teensy!
            currentPID = params;
            DEBUG_SERIAL.println("[Web] PID values reloaded from Teensy");
            request->send(200, "application/json", getPIDJSON());
        } else {
            request->send(500, "application/json", "{\"error\":\"Failed to read from Teensy\"}");
        }
    });
    
    // Route: Get armed/disarmed status (JSON)
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
        TelemetryStatus status;
        requestTelemetryStatus(status);
        String json = String("{\"armed\":") + (status.armed ? "true" : "false") + "}";
        request->send(200, "application/json", json);
    });
    
    // Route: Get telemetry status (ATOMIC - SINGLE SOURCE OF TRUTH for all UI indicators)
    server.on("/telemetry", HTTP_GET, [](AsyncWebServerRequest *request){
        TelemetryStatus status;
        I2CResult result = requestTelemetryStatus(status);
        String json = String("{\"result\":\"") + (result == I2C_FAIL ? "error" : "ok") + "\"," +
                      "\"armed\":" + (status.armed ? "true" : "false") + "," +
                      "\"ahrs\":" + (status.ahrs_ok ? "true" : "false") + "," +
                      "\"rc\":" + (status.rc_ok ? "true" : "false") + "," +
                      "\"gps\":" + (status.gps_valid ? "true" : "false") + "}";
        request->send(200, "application/json", json);
    });
    
    // Route: Get sensor data (GPS, altitude, temperature)
    server.on("/sensors", HTTP_GET, [](AsyncWebServerRequest *request){
        SensorData sensors;
        I2CResult result = requestSensorData(sensors);
        char json[300];
        snprintf(json, sizeof(json),
            "{\"result\":\"%s\",\"gps_valid\":%s,\"latitude\":%.6f,\"longitude\":%.6f,"
            "\"gps_altitude\":%.1f,\"satellites\":%d,\"baro_altitude\":%.1f,"
            "\"altitude_agl\":%.1f,\"temperature\":%.1f,\"pressure\":%.1f}",
            result == I2C_FAIL ? "error" : "ok",
            sensors.gps_valid ? "true" : "false",
            sensors.latitude, sensors.longitude,
            sensors.gps_altitude, sensors.satellites,
            sensors.baro_altitude, sensors.altitude_agl,
            sensors.temperature, sensors.pressure);
        request->send(200, "application/json", String(json));
    });
    
    // Route: Update PID values
    server.on("/pid", HTTP_POST, [](AsyncWebServerRequest *request){
        handlePIDUpdate(request);
    });
    
    // Route: Save to SD card (accepts form parameters OR uses currentPID)
    server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request){
        // Check if form parameters were sent (direct save from form)
        if (request->hasParam("angle_kp", true)) {
            // Apply values first, then save
            handlePIDUpdate(request);
            // Don't return here - continue to save below
        }
        handleSaveRequest(request);
    });
    
    // Captive portal handlers - redirect all requests to main page
    server.onNotFound([](AsyncWebServerRequest *request){
        DEBUG_SERIAL.println("[Web] Captive portal redirect: " + request->url());
        request->send(200, "text/html", getHTMLPage());
    });
    
    // Handle common captive portal detection URLs
    server.on("/generate_204", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/html", getHTMLPage());
    });
    server.on("/gen_204", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/html", getHTMLPage());
    });
    server.on("/hotspot-detect.html", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/html", getHTMLPage());
    });
    server.on("/connecttest.txt", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/plain", "Microsoft Connect Test");
    });
    
    // Configure default headers for CORS
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Origin", "*");
    DefaultHeaders::Instance().addHeader("Access-Control-Allow-Methods", "GET, POST, OPTIONS");
    DefaultHeaders::Instance().addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
    
    // Start DNS server for captive portal - DISABLED (causes NULL pointer crash at 0x00000050)
    // dnsServer.start(DNS_PORT, "*", local_IP);
    // DEBUG_SERIAL.println("✓ DNS server started (captive portal)");
    
    // Start web server
    server.begin();
    DEBUG_SERIAL.println("[Web] Server started on port 80");
    DEBUG_SERIAL.println("  Access at: http://192.168.4.1");
    DEBUG_SERIAL.println("  Captive portal enabled");
    DEBUG_SERIAL.println("  Using default PID values (will fetch from Teensy on page load)");
}

// Old large HTML (causes ESP32 crash - too big for RAM)
String getHTMLPage() {
    return R"rawliteral(
<!DOCTYPE html>
<html>
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>PID Tuning - Flight Controller</title>
    <style>
        body {
            font-family: Arial, sans-serif;
            max-width: 600px;
            margin: 50px auto;
            padding: 20px;
            background-color: #f0f0f0;
        }
        h1 {
            text-align: center;
            color: #333;
        }
        .container {
            background-color: white;
            padding: 30px;
            border-radius: 10px;
            box-shadow: 0 2px 10px rgba(0,0,0,0.1);
        }
        .param-group {
            margin-bottom: 25px;
            padding: 15px;
            background-color: #f9f9f9;
            border-radius: 5px;
        }
        .param-group h3 {
            margin-top: 0;
            color: #555;
            border-bottom: 2px solid #ddd;
            padding-bottom: 10px;
        }
        .param-row {
            display: flex;
            gap: 15px;
            margin-bottom: 15px;
        }
        .param-item {
            flex: 1;
        }
        label {
            display: block;
            font-weight: bold;
            margin-bottom: 5px;
            color: #666;
            font-size: 14px;
        }
        input[type="number"] {
            width: 100%;
            padding: 10px;
            font-size: 16px;
            border: 2px solid #ddd;
            border-radius: 5px;
            box-sizing: border-box;
        }
        input[type="number"]:focus {
            outline: none;
            border-color: #4CAF50;
        }
        .button-group {
            display: flex;
            gap: 15px;
            margin-top: 25px;
        }
        button {
            flex: 1;
            padding: 15px;
            font-size: 16px;
            font-weight: bold;
            border: none;
            border-radius: 5px;
            cursor: pointer;
            transition: background-color 0.3s;
        }
        .btn-apply {
            background-color: #4CAF50;
            color: white;
        }
        .btn-apply:hover {
            background-color: #45a049;
        }
        .btn-save {
            background-color: #2196F3;
            color: white;
        }
        .btn-save:hover {
            background-color: #0b7dda;
        }
        .btn-reload {
            background-color: #ff9800;
            color: white;
        }
        .btn-reload:hover {
            background-color: #e68900;
        }
        button:disabled {
            background-color: #cccccc;
            cursor: not-allowed;
            opacity: 0.6;
        }
        button:disabled:hover {
            background-color: #cccccc;
        }
        .armed-status {
            margin-bottom: 20px;
            padding: 15px;
            border-radius: 5px;
            text-align: center;
            font-weight: bold;
            font-size: 18px;
        }
        .armed-status.armed {
            background-color: #ff4444;
            color: white;
            border: 3px solid #cc0000;
        }
        .armed-status.disarmed {
            background-color: #4CAF50;
            color: white;
            border: 3px solid #2e7d32;
        }
        .health-indicators {
            display: flex;
            gap: 10px;
            margin-bottom: 20px;
            justify-content: center;
        }
        .health-item {
            padding: 10px 15px;
            border-radius: 5px;
            font-weight: bold;
            font-size: 14px;
            display: flex;
            align-items: center;
            gap: 8px;
        }
        .health-item.ok {
            background-color: #d4edda;
            color: #155724;
            border: 2px solid #28a745;
        }
        .health-item.error {
            background-color: #f8d7da;
            color: #721c24;
            border: 2px solid #dc3545;
        }
        .health-item .indicator {
            width: 10px;
            height: 10px;
            border-radius: 50%;
        }
        .health-item.ok .indicator {
            background-color: #28a745;
            box-shadow: 0 0 8px #28a745;
        }
        .health-item.error .indicator {
            background-color: #dc3545;
            box-shadow: 0 0 8px #dc3545;
        }
        .status {
            margin-top: 20px;
            padding: 15px;
            border-radius: 5px;
            text-align: center;
            font-weight: bold;
            display: none;
        }
        .status.success {
            background-color: #d4edda;
            color: #155724;
            display: block;
        }
        .status.error {
            background-color: #f8d7da;
            color: #721c24;
            display: block;
        }
    </style>
</head>
<body>
    <h1>🚁 PID Tuning</h1>
    <div class="container">
        <div id="armedStatus" class="armed-status disarmed">🛑 DISARMED</div>
        
        <div class="health-indicators">
            <div id="ahrsHealth" class="health-item ok">
                <span class="indicator"></span>
                <span>IMU: OK</span>
            </div>
            <div id="rcHealth" class="health-item ok">
                <span class="indicator"></span>
                <span>RC: OK</span>
            </div>
            <div id="gpsHealth" class="health-item error">
                <span class="indicator"></span>
                <span>GPS: No Fix</span>
            </div>
        </div>
        
        <div class="param-group">
            <h3>📡 Sensor Data</h3>
            <div style="display: grid; grid-template-columns: 1fr 1fr; gap: 15px; font-size: 14px;">
                <div><strong>GPS:</strong> <span id="gpsCoords">--</span></div>
                <div><strong>Satellites:</strong> <span id="gpsSats">--</span></div>
                <div><strong>GPS Alt:</strong> <span id="gpsAlt">-- m</span></div>
                <div><strong>Baro Alt:</strong> <span id="baroAlt">-- m</span></div>
                <div><strong>Temperature:</strong> <span id="temp">-- °C</span></div>
                <div><strong>Pressure:</strong> <span id="pressure">-- hPa</span></div>
            </div>
        </div>
        
        <div class="param-group">
            <h3>🎯 Angle Loop (Outer) - Roll/Pitch</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="angle_kp">Kp (deg/s per deg)</label>
                    <input type="number" id="angle_kp" step="0.1" value="4.0">
                </div>
                <div class="param-item">
                    <label for="angle_ki">Ki (optional)</label>
                    <input type="number" id="angle_ki" step="0.01" value="0.0">
                </div>
            </div>
        </div>
        
        <div class="param-group">
            <h3>⚡ Rate Loop (Inner) - Roll/Pitch</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="rate_kp">Kp</label>
                    <input type="number" id="rate_kp" step="0.001" value="0.100">
                </div>
                <div class="param-item">
                    <label for="rate_ki">Ki</label>
                    <input type="number" id="rate_ki" step="0.001" value="0.020">
                </div>
                <div class="param-item">
                    <label for="rate_kd">Kd</label>
                    <input type="number" id="rate_kd" step="0.0001" value="0.003">
                </div>
            </div>
        </div>
        
        <div class="param-group">
            <h3>🔄 Yaw Rate</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="yaw_kp">Kp</label>
                    <input type="number" id="yaw_kp" step="0.001" value="0.150">
                </div>
                <div class="param-item">
                    <label for="yaw_ki">Ki</label>
                    <input type="number" id="yaw_ki" step="0.001" value="0.020">
                </div>
                <div class="param-item">
                    <label for="yaw_kd">Kd</label>
                    <input type="number" id="yaw_kd" step="0.001" value="0.000">
                </div>
            </div>
        </div>
        
        <div class="param-group">
            <h3>Control Loop Timing</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="dt">dt (seconds) - e.g., 0.01 = 100Hz</label>
                    <input type="number" id="dt" step="0.001" value="0.010">
                </div>
            </div>
        </div>
        
        <div class="button-group">
            <button class="btn-apply" onclick="applyPID()">Apply</button>
            <button class="btn-save" onclick="savePID()">Save to SD</button>
            <button class="btn-reload" onclick="loadPID()">Reload</button>
        </div>
        
        <div id="status" class="status"></div>
    </div>
    
    <script>
        // NO DEBOUNCING NEEDED - Real data is truth, cached data is frozen
        // FreeRTOS mutex prevents I2C collisions
        // Single /telemetry endpoint is atomic
        
        // Store latest altitude (AGL - height above ground) for GPS status display
        let lastAGLAltitude = 0.0;
        
        // Load current PID values on page load (STAGGERED to prevent ESP32 overload)
        window.onload = function() {
            // Stagger requests: 500ms apart to prevent I2C contention
            setTimeout(loadPID, 500);        // Load PID at 500ms
            setTimeout(updateHealth, 1000);   // Health at 1s
            setTimeout(updateSensors, 1500);  // Sensors at 1.5s
            setTimeout(checkArmedStatus, 2000); // Check armed status at 2s
            
            // Start polling after initial load completes
            setTimeout(function() {
                // Telemetry polling: 5 seconds (status indicators)
                setInterval(updateHealth, 5000);
                // Sensor polling: 5 seconds (GPS coords, altitude, temp)
                setInterval(updateSensors, 5000);
                // CRITICAL: Poll armed status every 1 second to disable form when armed
                setInterval(checkArmedStatus, 1000);
            }, 2000); // Start polling at 2 seconds
        };
        
        function checkArmedStatus() {
            fetch('/status')
                .then(response => response.json())
                .then(data => {
                    const isArmed = data.armed;
                    const inputs = document.querySelectorAll('input[type=\"number\"]');
                    const applyBtn = document.querySelector('.btn-apply');
                    const saveBtn = document.querySelector('.btn-save');
                    
                    // CRITICAL SAFETY: Disable all inputs and buttons when armed
                    inputs.forEach(input => {
                        input.disabled = isArmed;
                        if (isArmed) {
                            input.style.backgroundColor = '#f8d7da';
                            input.style.cursor = 'not-allowed';
                        } else {
                            input.style.backgroundColor = '';
                            input.style.cursor = '';
                        }
                    });
                    
                    applyBtn.disabled = isArmed;
                    saveBtn.disabled = isArmed;
                    
                    if (isArmed) {
                        applyBtn.style.opacity = '0.5';
                        applyBtn.style.cursor = 'not-allowed';
                        saveBtn.style.opacity = '0.5';
                        saveBtn.style.cursor = 'not-allowed';
                        showStatus('⚠️ PID tuning disabled while ARMED', 'error');
                    } else {
                        applyBtn.style.opacity = '';
                        applyBtn.style.cursor = '';
                        saveBtn.style.opacity = '';
                        saveBtn.style.cursor = '';
                    }
                })
                .catch(error => console.error('Error checking armed status:', error));
        }
        
        function updateHealth() {
            fetch('/telemetry')
                .then(response => response.json())
                .then(data => {
                    // Skip UI update if cached data (prevents flicker from stale data)
                    if (data.result === 'cached') {
                        console.log('Cached telemetry, UI frozen (prevents false transitions)');
                        return; // DO NOT update UI - maintain last known good state
                    }
                    
                    // If link lost, show error state (FAIL-SAFE: force DISARMED + errors)
                    if (data.result === 'fail') {
                        const statusDiv = document.getElementById('armedStatus');
                        statusDiv.textContent = '❌ LINK LOST - DISARMED';
                        statusDiv.className = 'armed-status disarmed';
                        document.querySelector('.btn-apply').disabled = false;
                        document.querySelector('.btn-save').disabled = false;
                        
                        const ahrsDiv = document.getElementById('ahrsHealth');
                        ahrsDiv.className = 'health-item error';
                        ahrsDiv.innerHTML = '<span class=\"indicator\"></span><span>IMU: Link Lost</span>';
                        
                        const rcDiv = document.getElementById('rcHealth');
                        rcDiv.className = 'health-item error';
                        rcDiv.innerHTML = '<span class=\"indicator\"></span><span>RC: Link Lost</span>';
                        
                        const gpsDiv = document.getElementById('gpsHealth');
                        gpsDiv.className = 'health-item error';
                        gpsDiv.innerHTML = '<span class=\"indicator\"></span><span>GPS: Link Lost</span>';
                        return;
                    }
                    
                    // Real data (result === 'ok') - SINGLE SOURCE OF TRUTH
                    console.log('Telemetry OK:', data);
                    
                    const statusDiv = document.getElementById('armedStatus');
                    const applyBtn = document.querySelector('.btn-apply');
                    const saveBtn = document.querySelector('.btn-save');
                    
                    if (data.armed) {
                        statusDiv.textContent = '⚠️ ARMED - PID LOCKED';
                        statusDiv.className = 'armed-status armed';
                        applyBtn.disabled = true;
                        saveBtn.disabled = true;
                    } else {
                        statusDiv.textContent = '🛑 DISARMED - PID UNLOCKED';
                        statusDiv.className = 'armed-status disarmed';
                        applyBtn.disabled = false;
                        saveBtn.disabled = false;
                    }
                    
                    // Update AHRS/IMU status
                    const ahrsDiv = document.getElementById('ahrsHealth');
                    if (data.ahrs) {
                        ahrsDiv.className = 'health-item ok';
                        ahrsDiv.innerHTML = '<span class=\"indicator\"></span><span>IMU: Connected</span>';
                    } else {
                        ahrsDiv.className = 'health-item error';
                        ahrsDiv.innerHTML = '<span class=\"indicator\"></span><span>IMU: Disconnected</span>';
                    }
                    
                    // Update RC status
                    const rcDiv = document.getElementById('rcHealth');
                    if (data.rc) {
                        rcDiv.className = 'health-item ok';
                        rcDiv.innerHTML = '<span class=\"indicator\"></span><span>RC: Connected</span>';
                    } else {
                        rcDiv.className = 'health-item error';
                        rcDiv.innerHTML = '<span class=\"indicator\"></span><span>RC: Disconnected</span>';
                    }
                    
                    // Update GPS status from telemetry (SINGLE SOURCE)
                    const gpsDiv = document.getElementById('gpsHealth');
                    if (data.gps) {
                        gpsDiv.className = 'health-item ok';
                        gpsDiv.innerHTML = '<span class=\"indicator\"></span><span>GPS: ' + lastAGLAltitude.toFixed(1) + 'm AGL</span>';
                    } else {
                        gpsDiv.className = 'health-item error';
                        gpsDiv.innerHTML = '<span class=\"indicator\"></span><span>GPS: No Fix</span>';
                    }
                })
                .catch(error => {
                    console.error('Telemetry error:', error);
                    // On network error, force DISARMED
                    const statusDiv = document.getElementById('armedStatus');
                    statusDiv.textContent = '❌ NETWORK ERROR';
                    statusDiv.className = 'armed-status disarmed';
                });
        }
        
        function updateSensors() {
            fetch('/sensors')
                .then(response => response.json())
                .then(data => {
                    // Skip UI update if cached data (prevents flicker)
                    if (data.result === 'cached') {
                        console.log('Cached sensor data, UI frozen');
                        return; // DO NOT update UI - maintain last known state
                    }
                    
                    // If link lost, clear sensor data (but DON'T touch GPS status - that's from /telemetry)
                    if (data.result === 'fail') {
                        document.getElementById('gpsCoords').textContent = '--';
                        document.getElementById('gpsAlt').textContent = '-- m';
                        document.getElementById('gpsSats').textContent = '--';
                        document.getElementById('baroAlt').textContent = '-- m';
                        document.getElementById('temp').textContent = '-- °C';
                        document.getElementById('pressure').textContent = '-- hPa';
                        return;
                    }
                    
                    // Real data (result === 'ok') - update SENSOR DATA ONLY (not status)
                    console.log('Real sensor data:', data);
                    
                    // Store AGL altitude (height above ground) for GPS status display
                    lastAGLAltitude = data.altitude_agl;
                    
                    // DO NOT update GPS health indicator - that comes from /telemetry ONLY
                    // Sensors are DATA, not STATE
                    
                    // Update GPS coordinates
                    if (data.gps_valid) {
                        document.getElementById('gpsCoords').textContent = 
                            data.latitude.toFixed(6) + ', ' + data.longitude.toFixed(6);
                        document.getElementById('gpsAlt').textContent = data.gps_altitude.toFixed(1) + ' m';
                    } else {
                        document.getElementById('gpsCoords').textContent = '--';
                        document.getElementById('gpsAlt').textContent = '-- m';
                    }
                    
                    // Update satellite count
                    document.getElementById('gpsSats').textContent = data.satellites;
                    
                    // Update barometer data
                    document.getElementById('baroAlt').textContent = data.baro_altitude.toFixed(2) + ' m';
                    document.getElementById('temp').textContent = data.temperature.toFixed(1) + ' °C';
                    document.getElementById('pressure').textContent = data.pressure.toFixed(2) + ' hPa';
                })
                .catch(error => {
                    console.error('Sensor data error:', error);
                    // On network error, show link lost
                    document.getElementById('gpsHealth').innerHTML = '<span class=\"indicator\"></span><span>GPS: Network Error</span>';
                });
        }
        
        function loadPID() {
            // Use /reload endpoint to explicitly fetch from Teensy
            fetch('/reload')
                .then(response => response.json())
                .then(data => {
                    if (data.error) {
                        showStatus('Error: ' + data.error, 'error');
                        return;
                    }
                    document.getElementById('angle_kp').value = data.angle_kp.toFixed(2);
                    document.getElementById('angle_ki').value = data.angle_ki.toFixed(3);
                    document.getElementById('rate_kp').value = data.rate_kp_roll_pitch.toFixed(3);
                    document.getElementById('rate_ki').value = data.rate_ki_roll_pitch.toFixed(3);
                    document.getElementById('rate_kd').value = data.rate_kd_roll_pitch.toFixed(4);
                    document.getElementById('yaw_kp').value = data.yaw_rate_kp.toFixed(3);
                    document.getElementById('yaw_ki').value = data.yaw_rate_ki.toFixed(3);
                    document.getElementById('yaw_kd').value = data.yaw_rate_kd.toFixed(4);
                    document.getElementById('dt').value = data.dt.toFixed(3);
                    showStatus('Values loaded from Teensy', 'success');
                })
                .catch(error => {
                    showStatus('Error loading values', 'error');
                });
        }
        
        function applyPID() {
            const params = new URLSearchParams();
            params.append('angle_kp', document.getElementById('angle_kp').value);
            params.append('angle_ki', document.getElementById('angle_ki').value);
            params.append('rate_kp', document.getElementById('rate_kp').value);
            params.append('rate_ki', document.getElementById('rate_ki').value);
            params.append('rate_kd', document.getElementById('rate_kd').value);
            params.append('yaw_kp', document.getElementById('yaw_kp').value);
            params.append('yaw_ki', document.getElementById('yaw_ki').value);
            params.append('yaw_kd', document.getElementById('yaw_kd').value);
            params.append('dt', document.getElementById('dt').value);
            
            fetch('/pid', {
                method: 'POST',
                body: params
            })
            .then(response => response.text())
            .then(data => {
                showStatus('PID values applied!', 'success');
            })
            .catch(error => {
                showStatus('Error applying values', 'error');
            });
        }
        
        function savePID() {
            // Send form values directly to /save endpoint
            // Backend will apply them first, then save
            const params = new URLSearchParams();
            params.append('angle_kp', document.getElementById('angle_kp').value);
            params.append('angle_ki', document.getElementById('angle_ki').value);
            params.append('rate_kp', document.getElementById('rate_kp').value);
            params.append('rate_ki', document.getElementById('rate_ki').value);
            params.append('rate_kd', document.getElementById('rate_kd').value);
            params.append('yaw_kp', document.getElementById('yaw_kp').value);
            params.append('yaw_ki', document.getElementById('yaw_ki').value);
            params.append('yaw_kd', document.getElementById('yaw_kd').value);
            params.append('dt', document.getElementById('dt').value);
            
            fetch('/save', {
                method: 'POST',
                body: params
            })
            .then(response => response.text())
            .then(data => {
                showStatus('PID saved to SD card!', 'success');
            })
            .catch(error => {
                showStatus('Error saving to SD card', 'error');
            });
        }
        
        function showStatus(message, type) {
            const statusDiv = document.getElementById('status');
            statusDiv.textContent = message;
            statusDiv.className = 'status ' + type;
            setTimeout(() => {
                statusDiv.className = 'status';
            }, 3000);
        }
    </script>
</body>
</html>
)rawliteral";
}

String getPIDJSON() {
    // Static is OK here - not in lambda, single-threaded access via mutex
    static char json[256];
    snprintf(json, sizeof(json),
        "{\"angle_kp\":%.2f,\"angle_ki\":%.3f,"
        "\"rate_kp_roll_pitch\":%.3f,\"rate_ki_roll_pitch\":%.3f,\"rate_kd_roll_pitch\":%.4f,"
        "\"yaw_rate_kp\":%.3f,\"yaw_rate_ki\":%.3f,\"yaw_rate_kd\":%.4f,"
        "\"dt\":%.3f}",
        currentPID.angle_kp, currentPID.angle_ki,
        currentPID.rate_kp_roll_pitch, currentPID.rate_ki_roll_pitch, currentPID.rate_kd_roll_pitch,
        currentPID.yaw_rate_kp, currentPID.yaw_rate_ki, currentPID.yaw_rate_kd,
        currentPID.dt);
    return String(json);
}

void handlePIDUpdate(AsyncWebServerRequest *request) {
    // Parse and VALIDATE parameters (CRITICAL SAFETY)
    if (request->hasParam("angle_kp", true)) {
        float val = request->getParam("angle_kp", true)->value().toFloat();
        currentPID.angle_kp = constrain(val, ANGLE_KP_MIN, ANGLE_KP_MAX);
        if (val != currentPID.angle_kp) {
            DEBUG_SERIAL.printf("[Web] Clamped Angle Kp: %.2f -> %.2f\n", val, currentPID.angle_kp);
        }
    }
    if (request->hasParam("angle_ki", true)) {
        float val = request->getParam("angle_ki", true)->value().toFloat();
        currentPID.angle_ki = constrain(val, ANGLE_KI_MIN, ANGLE_KI_MAX);
        if (val != currentPID.angle_ki) {
            DEBUG_SERIAL.printf("[Web] Clamped Angle Ki: %.3f -> %.3f\n", val, currentPID.angle_ki);
        }
    }
    if (request->hasParam("rate_kp", true)) {
        float val = request->getParam("rate_kp", true)->value().toFloat();
        currentPID.rate_kp_roll_pitch = constrain(val, RATE_KP_MIN, RATE_KP_MAX);
        if (val != currentPID.rate_kp_roll_pitch) {
            DEBUG_SERIAL.printf("[Web] Clamped Rate Kp: %.3f -> %.3f\n", val, currentPID.rate_kp_roll_pitch);
        }
    }
    if (request->hasParam("rate_ki", true)) {
        float val = request->getParam("rate_ki", true)->value().toFloat();
        currentPID.rate_ki_roll_pitch = constrain(val, RATE_KI_MIN, RATE_KI_MAX);
        if (val != currentPID.rate_ki_roll_pitch) {
            DEBUG_SERIAL.printf("[Web] Clamped Rate Ki: %.3f -> %.3f\n", val, currentPID.rate_ki_roll_pitch);
        }
    }
    if (request->hasParam("rate_kd", true)) {
        float val = request->getParam("rate_kd", true)->value().toFloat();
        currentPID.rate_kd_roll_pitch = constrain(val, RATE_KD_MIN, RATE_KD_MAX);
        if (val != currentPID.rate_kd_roll_pitch) {
            DEBUG_SERIAL.printf("[Web] Clamped Rate Kd: %.4f -> %.4f\n", val, currentPID.rate_kd_roll_pitch);
        }
    }
    if (request->hasParam("yaw_kp", true)) {
        float val = request->getParam("yaw_kp", true)->value().toFloat();
        currentPID.yaw_rate_kp = constrain(val, RATE_KP_MIN, RATE_KP_MAX);
        if (val != currentPID.yaw_rate_kp) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Kp: %.3f -> %.3f\n", val, currentPID.yaw_rate_kp);
        }
    }
    if (request->hasParam("yaw_ki", true)) {
        float val = request->getParam("yaw_ki", true)->value().toFloat();
        currentPID.yaw_rate_ki = constrain(val, RATE_KI_MIN, RATE_KI_MAX);
        if (val != currentPID.yaw_rate_ki) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Ki: %.3f -> %.3f\n", val, currentPID.yaw_rate_ki);
        }
    }
    if (request->hasParam("yaw_kd", true)) {
        float val = request->getParam("yaw_kd", true)->value().toFloat();
        currentPID.yaw_rate_kd = constrain(val, RATE_KD_MIN, RATE_KD_MAX);
        if (val != currentPID.yaw_rate_kd) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Kd: %.4f -> %.4f\n", val, currentPID.yaw_rate_kd);
        }
    }
    if (request->hasParam("dt", true)) {
        float val = request->getParam("dt", true)->value().toFloat();
        currentPID.dt = constrain(val, PID_DT_MIN, PID_DT_MAX);
        if (val != currentPID.dt) {
            DEBUG_SERIAL.printf("[Web] Clamped dt: %.3f -> %.3f\n", val, currentPID.dt);
        }
    }
    
    // Check for NaN (corrupted input)
    if (isnan(currentPID.angle_kp) || isnan(currentPID.angle_ki) || 
        isnan(currentPID.rate_kp_roll_pitch) || isnan(currentPID.rate_ki_roll_pitch) || 
        isnan(currentPID.rate_kd_roll_pitch) || isnan(currentPID.yaw_rate_kp) || 
        isnan(currentPID.yaw_rate_ki) || isnan(currentPID.yaw_rate_kd) || isnan(currentPID.dt)) {
        DEBUG_SERIAL.println("[Web] REJECTED: NaN detected in PID values");
        request->send(400, "text/plain", "Invalid values (NaN)");
        return;
    }
    
    // Print values being sent
    DEBUG_SERIAL.println("\n╔══════════════════════════════════════════════════════════╗");
    DEBUG_SERIAL.println("║          APPLYING PID VALUES TO TEENSY                 ║");
    DEBUG_SERIAL.println("╚══════════════════════════════════════════════════════════╝");
    DEBUG_SERIAL.printf("  Angle: Kp=%.2f Ki=%.3f\n", currentPID.angle_kp, currentPID.angle_ki);
    DEBUG_SERIAL.printf("  Rate R/P: Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       currentPID.rate_kp_roll_pitch, currentPID.rate_ki_roll_pitch, currentPID.rate_kd_roll_pitch);
    DEBUG_SERIAL.printf("  Rate Yaw: Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       currentPID.yaw_rate_kp, currentPID.yaw_rate_ki, currentPID.yaw_rate_kd);
    DEBUG_SERIAL.printf("  dt: %.3f\n", currentPID.dt);
    
    // Send to Teensy via I2C
    bool success = sendPIDValues(currentPID);
    
    if (success) {
        DEBUG_SERIAL.println("[Web] ✓ PID values sent to Teensy successfully!");
        DEBUG_SERIAL.println("[Web] Values are now active in RAM. Click SAVE to persist to SD card.\n");
        request->send(200, "text/plain", "OK");
    } else {
        DEBUG_SERIAL.println("[Web] ✗ Failed to send PID values (I2C Error or NACK)");
        DEBUG_SERIAL.println("[Web] Teensy may be armed or I2C communication failed.\n");
        request->send(500, "text/plain", "Failed: Armed or I2C Error");
    }
}

void handleSaveRequest(AsyncWebServerRequest *request) {
    DEBUG_SERIAL.println("\n╔═══════════════════════════════════════════════════════════╗");
    DEBUG_SERIAL.println("║              SAVE PID TO SD CARD REQUEST                 ║");
    DEBUG_SERIAL.println("╚═══════════════════════════════════════════════════════════╝");
    DEBUG_SERIAL.println("[Web] Step 1: Sending current PID values to Teensy RAM...");
    DEBUG_SERIAL.printf("  Angle: Kp=%.2f Ki=%.3f\n", currentPID.angle_kp, currentPID.angle_ki);
    DEBUG_SERIAL.printf("  Rate R/P: Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       currentPID.rate_kp_roll_pitch, currentPID.rate_ki_roll_pitch, currentPID.rate_kd_roll_pitch);
    DEBUG_SERIAL.printf("  Rate Yaw: Kp=%.3f Ki=%.3f Kd=%.4f\n", 
                       currentPID.yaw_rate_kp, currentPID.yaw_rate_ki, currentPID.yaw_rate_kd);
    
    // CRITICAL: Send current ESP32 PID values to Teensy BEFORE saving
    // Otherwise it saves whatever old values Teensy has in RAM from boot
    bool sendSuccess = sendPIDValues(currentPID);
    
    if (!sendSuccess) {
        DEBUG_SERIAL.println("[Web] ✗ Step 1 FAILED: Could not send PID values to Teensy");
        DEBUG_SERIAL.println("[Web] Teensy may be armed or I2C communication failed.\n");
        request->send(500, "text/plain", "Save Failed: Could not send values");
        return;
    }
    
    DEBUG_SERIAL.println("[Web] ✓ Step 1 SUCCESS: Values sent to Teensy RAM");
    DEBUG_SERIAL.println("[Web] Step 2: Commanding Teensy to save to SD card...");
    
    // Now save to SD card
    bool saveSuccess = savePIDToTeensy();
    
    if (saveSuccess) {
        DEBUG_SERIAL.println("[Web] ✓ Step 2 SUCCESS: Teensy acknowledged save command");
        DEBUG_SERIAL.println("[Web] ✓✓✓ SAVE COMPLETE! PID values persisted to SD card.");
        DEBUG_SERIAL.println("[Web] These values will be loaded on next boot.\n");
        request->send(200, "text/plain", "Saved");
    } else {
        DEBUG_SERIAL.println("[Web] ✗ Step 2 FAILED: Teensy did not acknowledge save");
        DEBUG_SERIAL.println("[Web] Check Teensy serial output for SD card errors.\n");
        request->send(500, "text/plain", "Save Failed");
    }
}

void handleWebServer() {
    // DNS server DISABLED to debug crash
    // dnsServer.processNextRequest();
}
