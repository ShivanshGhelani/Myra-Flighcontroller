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
    
    // Initialize default PID values
    currentPID.pitch_roll_kp = DEFAULT_PR_KP;
    currentPID.pitch_roll_ki = DEFAULT_PR_KI;
    currentPID.pitch_roll_kd = DEFAULT_PR_KD;
    currentPID.yaw_kp = DEFAULT_YAW_KP;
    currentPID.yaw_ki = DEFAULT_YAW_KI;
    currentPID.yaw_kd = DEFAULT_YAW_KD;
    currentPID.dt = DEFAULT_DT;
    
    // Route: Main page
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "text/html", getHTMLPage());
    });
    
    // Route: Get current PID values (JSON)
    server.on("/pid", HTTP_GET, [](AsyncWebServerRequest *request){
        request->send(200, "application/json", getPIDJSON());
    });
    
    // Route: Get armed/disarmed status (JSON)
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
        bool isArmed = false;
        if (requestArmedStatus(isArmed)) {
            String json = "{\"armed\":" + String(isArmed ? "true" : "false") + "}";
            request->send(200, "application/json", json);
        } else {
            request->send(500, "application/json", "{\"error\":\"I2C Error\"}");
        }
    });
    
    // Route: Get telemetry status (ATOMIC - SINGLE SOURCE OF TRUTH for all UI indicators)
    server.on("/telemetry", HTTP_GET, [](AsyncWebServerRequest *request){
        TelemetryStatus status;
        I2CResult result = requestTelemetryStatus(status);
        
        if (result == I2C_OK) {
            // Real data received - update UI
            String json = "{";
            json += "\"result\":\"ok\",";
            json += "\"armed\":" + String(status.armed ? "true" : "false") + ",";
            json += "\"ahrs\":" + String(status.ahrs_ok ? "true" : "false") + ",";
            json += "\"rc\":" + String(status.rc_ok ? "true" : "false") + ",";
            json += "\"gps\":" + String(status.gps_valid ? "true" : "false");
            json += "}";
            request->send(200, "application/json", json);
        } else if (result == I2C_CACHED) {
            // Cached data - tell UI to NOT update (prevents flicker)
            String json = "{";
            json += "\"result\":\"cached\",";
            json += "\"armed\":" + String(status.armed ? "true" : "false") + ",";
            json += "\"ahrs\":" + String(status.ahrs_ok ? "true" : "false") + ",";
            json += "\"rc\":" + String(status.rc_ok ? "true" : "false") + ",";
            json += "\"gps\":" + String(status.gps_valid ? "true" : "false");
            json += "}";
            request->send(200, "application/json", json);
        } else {
            // I2C_FAIL - link lost
            request->send(503, "application/json", "{\"result\":\"fail\",\"error\":\"LINK LOST\"}");
        }
    });
    
    // Route: Get sensor data (GPS, altitude, temperature)
    server.on("/sensors", HTTP_GET, [](AsyncWebServerRequest *request){
        SensorData sensors;
        I2CResult result = requestSensorData(sensors);
        
        if (result == I2C_OK) {
            // Real data received - update UI
            String json = "{";
            json += "\"result\":\"ok\",";
            json += "\"gps_valid\":" + String(sensors.gps_valid ? "true" : "false") + ",";
            json += "\"latitude\":" + String(sensors.latitude, 6) + ",";
            json += "\"longitude\":" + String(sensors.longitude, 6) + ",";
            json += "\"gps_altitude\":" + String(sensors.gps_altitude, 1) + ",";
            json += "\"satellites\":" + String(sensors.satellites) + ",";
            json += "\"baro_altitude\":" + String(sensors.baro_altitude, 2) + ",";
            json += "\"altitude_agl\":" + String(sensors.altitude_agl, 2) + ",";
            json += "\"temperature\":" + String(sensors.temperature, 1) + ",";
            json += "\"pressure\":" + String(sensors.pressure, 2);
            json += "}";
            request->send(200, "application/json", json);
        } else if (result == I2C_CACHED) {
            // Cached data - tell UI to NOT update
            String json = "{";
            json += "\"result\":\"cached\",";
            json += "\"gps_valid\":" + String(sensors.gps_valid ? "true" : "false") + ",";
            json += "\"latitude\":" + String(sensors.latitude, 6) + ",";
            json += "\"longitude\":" + String(sensors.longitude, 6) + ",";
            json += "\"gps_altitude\":" + String(sensors.gps_altitude, 1) + ",";
            json += "\"satellites\":" + String(sensors.satellites) + ",";
            json += "\"baro_altitude\":" + String(sensors.baro_altitude, 2) + ",";
            json += "\"altitude_agl\":" + String(sensors.altitude_agl, 2) + ",";
            json += "\"temperature\":" + String(sensors.temperature, 1) + ",";
            json += "\"pressure\":" + String(sensors.pressure, 2);
            json += "}";
            request->send(200, "application/json", json);
        } else {
            // I2C_FAIL - link lost
            request->send(503, "application/json", "{\"result\":\"fail\",\"error\":\"LINK LOST\"}");
        }
    });
    
    // Route: Update PID values
    server.on("/pid", HTTP_POST, [](AsyncWebServerRequest *request){
        handlePIDUpdate(request);
    });
    
    // Route: Save to SD card
    server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request){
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
    
    // Start DNS server for captive portal
    dnsServer.start(DNS_PORT, "*", local_IP);
    DEBUG_SERIAL.println("✓ DNS server started (captive portal)");
    
    // Start web server
    server.begin();
    DEBUG_SERIAL.println("[Web] Server started on port 80");
    DEBUG_SERIAL.println("  Access at: http://192.168.4.1");
    DEBUG_SERIAL.println("  Captive portal enabled");
    DEBUG_SERIAL.println("  Waiting for client connections...");
}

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
            <h3>Pitch & Roll PID</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="pr_kp">Kp (Proportional)</label>
                    <input type="number" id="pr_kp" step="0.01" value="1.50">
                </div>
                <div class="param-item">
                    <label for="pr_ki">Ki (Integral)</label>
                    <input type="number" id="pr_ki" step="0.01" value="0.05">
                </div>
                <div class="param-item">
                    <label for="pr_kd">Kd (Derivative)</label>
                    <input type="number" id="pr_kd" step="0.01" value="0.80">
                </div>
            </div>
        </div>
        
        <div class="param-group">
            <h3>Yaw PID</h3>
            <div class="param-row">
                <div class="param-item">
                    <label for="yaw_kp">Kp (Proportional)</label>
                    <input type="number" id="yaw_kp" step="0.01" value="2.00">
                </div>
                <div class="param-item">
                    <label for="yaw_ki">Ki (Integral)</label>
                    <input type="number" id="yaw_ki" step="0.01" value="0.10">
                </div>
                <div class="param-item">
                    <label for="yaw_kd">Kd (Derivative)</label>
                    <input type="number" id="yaw_kd" step="0.01" value="0.50">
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
        
        // Load current PID values on page load
        window.onload = function() {
            loadPID();
            updateHealth();
            updateSensors();
            // Telemetry polling: 5 seconds (status indicators)
            setInterval(updateHealth, 5000);
            // Sensor polling: 5 seconds (GPS coords, altitude, temp)
            setInterval(updateSensors, 5000);
        };
        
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
            fetch('/pid')
                .then(response => response.json())
                .then(data => {
                    document.getElementById('pr_kp').value = data.pitch_roll_kp.toFixed(2);
                    document.getElementById('pr_ki').value = data.pitch_roll_ki.toFixed(2);
                    document.getElementById('pr_kd').value = data.pitch_roll_kd.toFixed(2);
                    document.getElementById('yaw_kp').value = data.yaw_kp.toFixed(2);
                    document.getElementById('yaw_ki').value = data.yaw_ki.toFixed(2);
                    document.getElementById('yaw_kd').value = data.yaw_kd.toFixed(2);
                    document.getElementById('dt').value = data.dt.toFixed(3);
                    showStatus('Values loaded from Teensy', 'success');
                })
                .catch(error => {
                    showStatus('Error loading values', 'error');
                });
        }
        
        function applyPID() {
            const params = new URLSearchParams();
            params.append('pr_kp', document.getElementById('pr_kp').value);
            params.append('pr_ki', document.getElementById('pr_ki').value);
            params.append('pr_kd', document.getElementById('pr_kd').value);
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
            fetch('/save', {
                method: 'POST'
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
    String json = "{";
    json += "\"pitch_roll_kp\":" + String(currentPID.pitch_roll_kp, 2) + ",";
    json += "\"pitch_roll_ki\":" + String(currentPID.pitch_roll_ki, 2) + ",";
    json += "\"pitch_roll_kd\":" + String(currentPID.pitch_roll_kd, 2) + ",";
    json += "\"yaw_kp\":" + String(currentPID.yaw_kp, 2) + ",";
    json += "\"yaw_ki\":" + String(currentPID.yaw_ki, 2) + ",";
    json += "\"yaw_kd\":" + String(currentPID.yaw_kd, 2) + ",";
    json += "\"dt\":" + String(currentPID.dt, 3);
    json += "}";
    return json;
}

void handlePIDUpdate(AsyncWebServerRequest *request) {
    // Parse and VALIDATE parameters (CRITICAL SAFETY)
    if (request->hasParam("pr_kp", true)) {
        float val = request->getParam("pr_kp", true)->value().toFloat();
        currentPID.pitch_roll_kp = constrain(val, PID_KP_MIN, PID_KP_MAX);
        if (val != currentPID.pitch_roll_kp) {
            DEBUG_SERIAL.printf("[Web] Clamped Kp: %.2f -> %.2f\n", val, currentPID.pitch_roll_kp);
        }
    }
    if (request->hasParam("pr_ki", true)) {
        float val = request->getParam("pr_ki", true)->value().toFloat();
        currentPID.pitch_roll_ki = constrain(val, PID_KI_MIN, PID_KI_MAX);
        if (val != currentPID.pitch_roll_ki) {
            DEBUG_SERIAL.printf("[Web] Clamped Ki: %.2f -> %.2f\n", val, currentPID.pitch_roll_ki);
        }
    }
    if (request->hasParam("pr_kd", true)) {
        float val = request->getParam("pr_kd", true)->value().toFloat();
        currentPID.pitch_roll_kd = constrain(val, PID_KD_MIN, PID_KD_MAX);
        if (val != currentPID.pitch_roll_kd) {
            DEBUG_SERIAL.printf("[Web] Clamped Kd: %.2f -> %.2f\n", val, currentPID.pitch_roll_kd);
        }
    }
    if (request->hasParam("yaw_kp", true)) {
        float val = request->getParam("yaw_kp", true)->value().toFloat();
        currentPID.yaw_kp = constrain(val, PID_KP_MIN, PID_KP_MAX);
        if (val != currentPID.yaw_kp) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Kp: %.2f -> %.2f\n", val, currentPID.yaw_kp);
        }
    }
    if (request->hasParam("yaw_ki", true)) {
        float val = request->getParam("yaw_ki", true)->value().toFloat();
        currentPID.yaw_ki = constrain(val, PID_KI_MIN, PID_KI_MAX);
        if (val != currentPID.yaw_ki) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Ki: %.2f -> %.2f\n", val, currentPID.yaw_ki);
        }
    }
    if (request->hasParam("yaw_kd", true)) {
        float val = request->getParam("yaw_kd", true)->value().toFloat();
        currentPID.yaw_kd = constrain(val, PID_KD_MIN, PID_KD_MAX);
        if (val != currentPID.yaw_kd) {
            DEBUG_SERIAL.printf("[Web] Clamped Yaw Kd: %.2f -> %.2f\n", val, currentPID.yaw_kd);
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
    if (isnan(currentPID.pitch_roll_kp) || isnan(currentPID.pitch_roll_ki) || 
        isnan(currentPID.pitch_roll_kd) || isnan(currentPID.yaw_kp) || 
        isnan(currentPID.yaw_ki) || isnan(currentPID.yaw_kd) || isnan(currentPID.dt)) {
        DEBUG_SERIAL.println("[Web] REJECTED: NaN detected in PID values");
        request->send(400, "text/plain", "Invalid values (NaN)");
        return;
    }
    
    // Send to Teensy via I2C
    bool success = sendPIDValues(currentPID);
    
    if (success) {
        DEBUG_SERIAL.println("[Web] PID values sent to Teensy successfully");
        request->send(200, "text/plain", "OK");
    } else {
        DEBUG_SERIAL.println("[Web] Failed to send PID values (I2C Error or NACK)");
        request->send(500, "text/plain", "Failed: Armed or I2C Error");
    }
}

void handleSaveRequest(AsyncWebServerRequest *request) {
    bool success = savePIDToTeensy();
    
    if (success) {
        request->send(200, "text/plain", "Saved");
    } else {
        request->send(500, "text/plain", "Save Failed");
    }
}

void handleWebServer() {
    // Process DNS requests for captive portal
    dnsServer.processNextRequest();
}
