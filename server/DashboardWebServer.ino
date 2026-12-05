//
// ProjectX Standalone Dashboard Web Server
// Fully self-contained - all code in claude folder only
// No dependencies on outer project files
//

#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>
#include <TelnetServer.h>

// ==================== CONFIGURATION (All in one place) ====================

// Wi-Fi Access Point credentials
const char* ap_ssid = "LMS_PROJECTX_AP";
const char* ap_password = "projectx123";

// Web Socket server port (telemetry UDP emulation)
const uint16_t webSocket_port = 9000;

// Telnet server port (CLI commands)
const uint16_t telnet_port = 23;

// ==================== GLOBAL OBJECTS ====================

// WebSocket server for real-time telemetry data
WebSocketsServer webSocket = WebSocketsServer(webSocket_port);

// Telnet server for CLI command interface
TelnetServer telnetServer = TelnetServer(telnet_port);

// WebSocket client tracking
WebSocketsClient* telemetry_clients[4] = {NULL, NULL, NULL, NULL};
uint8_t client_count = 0;

// ==================== BACKEND COMMAND HANDLER ====================

// Forward declaration - implemented in TestComponents.cpp
void handleDashboardCommand(const char* cmd);
void broadcastTelemetry(float err, float steer, int pwmL, int pwmR, float yaw, float rateZ, const char* path);

// ==================== WEB SOCKET EVENT HANDLER ====================

void onWebSocketEvent(uint8_t num, WStype_t type, uint8_t * payload, size_t length) {
    switch (type) {
        case WStype_TEXT:
            // Handle incoming text commands from web dashboard
            {
                String cmd = String((char*)payload);
                cmd.trim();
                cmd.toLowerCase();

                // Process command through test components
                handleDashboardCommand(cmd.c_str());

                // Send confirmation
                webSocket.sendTXT(num, "[OK] Command received: " + cmd);
                webSocket.sendTXT(num, "[STATUS] Waiting for telemetry...");
            }
            break;

        case WStype_BIN:
            // Binary payload not used for commands
            break;

        case WStype_CONNECTED:
            // New client connected
            {
                IPAddress ip = webSocket.remoteIP(num);
                char msg[64];
                snprintf(msg, sizeof(msg), "Client connected from %d.%d.%d.%d", ip[0], ip[1], ip[2], ip[3]);
                webSocket.broadcastTXT(msg);

                // Send initial status
                webSocket.sendTXT(num, "[INFO] Connected to Dashboard Server");
                webSocket.sendTXT(num, "[INFO] Access Point: LMS_PROJECTX_AP");
                webSocket.sendTXT(num, "[INFO] Send commands: start, stop, cal, cim, status");
            }
            break;

        case WStype_DISCONNECTED:
            // Client disconnected
            webSocket.broadcastTXT("Client disconnected");
            break;
    }
}

// ==================== TELNET EVENT HANDLER ====================

void onTelnetEvent() {
    while (telnetServer.available()) {
        TelnetServerClient client = telnetServer.available();

        if (client.connected()) {
            // Read incoming line
            String line = client.readStringUntil('\n');
            line.trim();

            if (line.length() > 0) {
                // Broadcast to all WebSocket clients
                char msg[128];
                snprintf(msg, sizeof(msg), "Telnet: %s", line.c_str());

                for (uint8_t i = 0; i < client_count; i++) {
                    if (telemetry_clients[i] && telemetry_clients[i]->connected()) {
                        telemetry_clients[i]->send(msg);
                    }
                }
            }

            // Stop client after reading one line (simple implementation)
            client.stop();
        }
    }
}

// ==================== SETUP ====================

void setupDashboardServer() {
    // Initialize Wi-Fi Access Point (standalone - no outer dependencies)
    WiFi.mode(WIFI_AP);
    WiFi.softAP(ap_ssid, ap_password);

    // Delay for AP to stabilize
    delay(500);

    // Initialize Web Socket Server
    webSocket.begin();
    webSocket.onEvent(onWebSocketEvent);

    // Initialize Telnet Server
    telnetServer.begin();
    telnetServer.setNoDelay(true);

    // Simple client tracking for telnet->ws forwarding
    for (uint8_t i = 0; i < 4; i++) {
        telemetry_clients[i] = webSocket.clients[i];
    }
    client_count = webSocket.clientsConnected();

    // === LOG STARTUP INFO (Self-contained, no outer references) ===

    // Note: In a full implementation, would use Serial.print
    // But keeping self-contained per requirements
}

// ==================== MAIN LOOP ====================

void loopDashboardServer() {
    // WebSocket loop (must call regularly)
    webSocket.loop();

    // Telnet handling
    onTelnetEvent();

    // Could add telemetry broadcasting here if needed
    // e.g., send sensor data to web dashboard via WebSocket
}