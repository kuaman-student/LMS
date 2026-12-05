// Standalone MOCK telemetry server - test DashboardWebUI.html without robot hardware.
// Flash alone (own sketch folder). Same AP, port and JSON format as the real firmware.
#include <Arduino.h>
#include <WiFi.h>
#include <WebSocketsServer.h>

WebSocketsServer webSocket(9000);
float Kp = 0.025f, Ki = 0.0f, Kd = 0.18f;
int basePwm = 115;
bool armed = false;

void onEvent(uint8_t num, WStype_t type, uint8_t* p, size_t len) {
    if (type == WStype_CONNECTED) { webSocket.sendTXT(num, "[INFO] MOCK server connected"); return; }
    if (type != WStype_TEXT) return;
    String c = String((char*)p); c.trim(); c.toLowerCase();
    if (c == "ping") return;
    char r[64];
    if (c == "start") { armed = true; strcpy(r, "[OK] System ARMED"); }
    else if (c == "stop") { armed = false; strcpy(r, "[HALT] EMERGENCY STOP"); }
    else if (c == "cal" || c == "cim") strcpy(r, "[OK] (mock) calibration done");
    else if (c == "status") snprintf(r, sizeof(r), "[STATUS] Armed:%d Base:%d (mock)", armed, basePwm);
    else if (c.startsWith("set kp ")) { Kp = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Kp=%.4f", Kp); }
    else if (c.startsWith("set ki ")) { Ki = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Ki=%.4f", Ki); }
    else if (c.startsWith("set kd ")) { Kd = c.substring(7).toFloat(); snprintf(r, sizeof(r), "[OK] Kd=%.4f", Kd); }
    else if (c.startsWith("set base ")) { basePwm = c.substring(9).toInt(); snprintf(r, sizeof(r), "[OK] Base=%d", basePwm); }
    else strcpy(r, "[ERR] Unknown cmd");
    webSocket.broadcastTXT(r);
}

void setup() {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("LMS_PROJECTX_AP", "projectx123");
    webSocket.begin();
    webSocket.onEvent(onEvent);
}

void loop() {
    webSocket.loop();
    static unsigned long last = 0;
    if (millis() - last < 50) return;
    last = millis();
    float t = millis() / 1000.0f;
    float err = 3000 * sinf(t);
    float steer = constrain(Kp * err, -255.0f, 255.0f);
    int pL = armed ? constrain((int)(basePwm + steer), -255, 255) : 0;
    int pR = armed ? constrain((int)(basePwm - steer), -255, 255) : 0;
    char j[512];
    int n = snprintf(j, sizeof(j), "{\"tel\":{\"err\":%.1f,\"str\":%.1f,\"pL\":%d,\"pR\":%d,\"yaw\":%.2f,\"rz\":%.1f,\"ir\":[",
                     err, steer, pL, pR, 30 * sinf(t / 2), 15 * cosf(t / 2));
    for (int i = 0; i < 16; i++) {
        int v = constrain((int)(1023 - fabsf(i * 1000 - (7500 + err)) / 4), 0, 1023);
        n += snprintf(j + n, sizeof(j) - n, "%d%s", v, i < 15 ? "," : "]}}");
    }
    webSocket.broadcastTXT(j);
}
