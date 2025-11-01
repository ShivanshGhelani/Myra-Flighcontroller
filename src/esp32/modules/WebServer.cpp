/**
 * Web Server Module - Implementation
 * Simple PID tuning interface
 */

#include "WebServer.h"
#include "I2CComm.h"

AsyncWebServer server(WEB_SERVER_PORT);
PIDParams currentPID;

void setupWebServer() {
    DEBUG_SERIAL.println("[WiFi] Starting Access Point...");
    
    // Start WiFi in AP mode
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
    
    IPAddress IP = WiFi.softAPIP();
    DEBUG_SERIAL.print("  SSID: ");
    DEBUG_SERIAL.println(WIFI_AP_SSID);
    DEBUG_SERIAL.print("  Password: ");
    DEBUG_SERIAL.println(WIFI_AP_PASSWORD);
    DEBUG_SERIAL.print("  IP Address: ");
    DEBUG_SERIAL.println(IP);
    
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
    
    // Route: Get system health (IMU, RC, Armed status)
    server.on("/health", HTTP_GET, [](AsyncWebServerRequest *request){
        SystemHealth health;
        if (requestSystemHealth(health)) {
            String json = "{";
            json += "\"armed\":" + String(health.armed ? "true" : "false") + ",";
            json += "\"ahrs\":" + String(health.ahrs_ok ? "true" : "false") + ",";
            json += "\"rc\":" + String(health.rc_ok ? "true" : "false");
            json += "}";
            request->send(200, "application/json", json);
        } else {
            request->send(500, "application/json", "{\"error\":\"I2C Error\"}");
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
    
    // Start server
    server.begin();
    DEBUG_SERIAL.println("[Web] Server started on port 80");
    DEBUG_SERIAL.println("  Access at: http://192.168.4.1");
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
        // Load current PID values on page load
        window.onload = function() {
            loadPID();
            updateHealth();
            // Update health status every 1 second for real-time monitoring
            setInterval(updateHealth, 1000);
        };
        
        function updateHealth() {
            fetch('/health')
                .then(response => response.json())
                .then(data => {
                    // Update armed status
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
                        ahrsDiv.innerHTML = '<span class="indicator"></span><span>IMU: Connected</span>';
                    } else {
                        ahrsDiv.className = 'health-item error';
                        ahrsDiv.innerHTML = '<span class="indicator"></span><span>IMU: Disconnected</span>';
                    }
                })
                .catch(error => {
                    console.error('Health check error:', error);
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
    // Parse parameters
    if (request->hasParam("pr_kp", true)) {
        currentPID.pitch_roll_kp = request->getParam("pr_kp", true)->value().toFloat();
    }
    if (request->hasParam("pr_ki", true)) {
        currentPID.pitch_roll_ki = request->getParam("pr_ki", true)->value().toFloat();
    }
    if (request->hasParam("pr_kd", true)) {
        currentPID.pitch_roll_kd = request->getParam("pr_kd", true)->value().toFloat();
    }
    if (request->hasParam("yaw_kp", true)) {
        currentPID.yaw_kp = request->getParam("yaw_kp", true)->value().toFloat();
    }
    if (request->hasParam("yaw_ki", true)) {
        currentPID.yaw_ki = request->getParam("yaw_ki", true)->value().toFloat();
    }
    if (request->hasParam("yaw_kd", true)) {
        currentPID.yaw_kd = request->getParam("yaw_kd", true)->value().toFloat();
    }
    if (request->hasParam("dt", true)) {
        currentPID.dt = request->getParam("dt", true)->value().toFloat();
    }
    
    // Send to Teensy via I2C
    bool success = sendPIDValues(currentPID);
    
    if (success) {
        request->send(200, "text/plain", "OK");
    } else {
        request->send(500, "text/plain", "I2C Error");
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
