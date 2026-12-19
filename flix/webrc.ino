// Copyright (c) 2026 Pavel Arkhipov
// Repository: https://github.com/okalachev/flix

// Web remote control: phone/browser joystick page + telemetry + console
// Served at http://192.168.4.1/ while the drone runs as a Wi-Fi access point.
//
// The HTTP server runs in its own FreeRTOS task on core 0, so slow clients never stall
// the flight loop (core 1). The task only stores the latest stick values and queued
// requests; loopWebRC() applies them inside the main loop.

#include <WiFi.h>
#include <WebServer.h>
#include "quaternion.h"
#include "util.h"
#include "webrc_page.h"

extern float t, loopRate, voltage, voltageLow;
extern float controlRoll, controlPitch, controlYaw, controlThrottle, controlMode, controlTime;
extern float motors[4];
extern Quaternion attitude;
extern int mode;
extern bool armed;
extern const int RAW, ACRO, STAB, AUTO, ALT;
extern const int W_AP, W_STA;
extern int wifiMode;
extern bool batteryLow;
extern float altitude, altitudeTarget, hoverEstimate;

float webrcTime = NAN; // time of the last request from the web remote page

static WebServer webServer(80);

// Requests from the page, written by the web task, applied by the main loop (protected by webLock)
static float webRoll, webPitch, webYaw, webThrottle;
static uint32_t webSeq; // incremented on every stick update
static uint32_t webRequests; // incremented on every webQueue (link alive)
static int webRequest = 0; // 1 - arm, 2 - disarm, 3 - takeoff, 4 - land
static int webMode = -1; // requested flight mode
static String webCommand; // console command waiting for the main loop
static SemaphoreHandle_t webLock;

// Console output ring for the page (filled by print())
static const int WEB_LOG_SIZE = 4096;
static char *webLog; // allocated in setupWebRC (heap, to keep static RAM free on ESP32)
static uint32_t webLogHead = 0; // total bytes ever written

void webrcPrint(const char *str) {
	if (!webLock || !webLog) return;
	xSemaphoreTake(webLock, portMAX_DELAY);
	for (const char *c = str; *c; c++) webLog[webLogHead++ % WEB_LOG_SIZE] = *c;
	xSemaphoreGive(webLock);
}

static void webLockTake() { xSemaphoreTake(webLock, portMAX_DELAY); }
static void webLockGive() { xSemaphoreGive(webLock); }

static void webQueue(int req) {
	webLockTake();
	webRequest = req;
	webRequests++;
	webLockGive();
	webServer.send(200, "text/plain", "ok");
}

static float webArgFloat(const char *name, float def) {
	if (!webServer.hasArg(name)) return def;
	float value = webServer.arg(name).toFloat();
	if (!isfinite(value)) return NAN; // "nan", "inf": the caller drops the whole update
	return constrain(value, -1.0f, 1.0f);
}

static const char *webModeName(int m) {
	if (m == RAW) return "RAW";
	if (m == ACRO) return "ACRO";
	if (m == STAB) return "STAB";
	if (m == AUTO) return "AUTO";
	if (m == ALT) return "ALT";
	return "?";
}

static float webFin(float x) { return isfinite(x) ? x : 0; } // JSON has no nan

static void webSendStatus() {
	webLockTake();
	webRequests++;
	webLockGive();
	Vector e = attitude.toEuler();
	e = Vector(webFin(e.x), webFin(e.y), webFin(e.z));
	char alt[16], altTarget[16];
	if (isfinite(altitude)) snprintf(alt, sizeof(alt), "%.3f", altitude); else strcpy(alt, "null");
	if (isfinite(altitudeTarget)) snprintf(altTarget, sizeof(altTarget), "%.3f", altitudeTarget); else strcpy(altTarget, "null");
	char buf[420];
	snprintf(buf, sizeof(buf),
		"{\"armed\":%d,\"mode\":\"%s\",\"v\":%.2f,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,"
		"\"thr\":%.2f,\"mot\":[%.2f,%.2f,%.2f,%.2f],\"hz\":%.0f,\"t\":%.1f,\"low\":%d,\"vlow\":%.2f,"
		"\"alt\":%s,\"alt_t\":%s,\"auto\":%d}",
		armed, webModeName(mode), webFin(voltage), degrees(e.x), degrees(e.y), degrees(e.z),
		webFin(controlThrottle), webFin(motors[0]), webFin(motors[1]), webFin(motors[2]), webFin(motors[3]), webFin(loopRate), webFin(t), batteryLow, voltageLow,
		alt, altTarget, automaticFlight());
	webServer.send(200, "application/json", buf);
}

static void webHandleRC() {
	// r, p, y in [-1, 1], th in [0, 1]
	float roll = webArgFloat("r", 0);
	float pitch = webArgFloat("p", 0);
	float yaw = webArgFloat("y", 0);
	float throttle = webArgFloat("th", 0);
	if (!isfinite(roll) || !isfinite(pitch) || !isfinite(yaw) || !isfinite(throttle)) { // malformed request: keep the last sticks
		webServer.send(400, "text/plain", "bad value");
		return;
	}
	throttle = constrain(throttle, 0.0f, 1.0f);
	webLockTake();
	webRoll = roll;
	webPitch = pitch;
	webYaw = yaw;
	webThrottle = throttle;
	webSeq++;
	webLockGive();
	webSendStatus();
}

static void webHandleMode() {
	String m = webServer.arg("m");
	int requested = m == "raw" ? RAW : m == "acro" ? ACRO : m == "stab" ? STAB : m == "alt" ? ALT : -1;
	webLockTake();
	webMode = requested;
	webRequests++;
	webLockGive();
	webServer.send(200, "text/plain", "ok");
}

static void webHandleConsole() {
	webLockTake();
	webRequests++;
	if (webServer.hasArg("cmd")) webCommand = webServer.arg("cmd");
	webLockGive();
	// return log since the given position
	uint32_t since = webServer.hasArg("since") ? webServer.arg("since").toInt() : 0;
	webLockTake();
	uint32_t head = webLogHead;
	if (head - since > WEB_LOG_SIZE - 1 || since > head) since = head > WEB_LOG_SIZE - 1 ? head - (WEB_LOG_SIZE - 1) : 0;
	String out;
	out.reserve(head - since + 16);
	char headStr[16];
	snprintf(headStr, sizeof(headStr), "%u\n", (unsigned)head);
	out += headStr;
	for (uint32_t i = since; i < head; i++) out += webLog[i % WEB_LOG_SIZE];
	webLockGive();
	webServer.send(200, "text/plain; charset=utf-8", out);
}

static void webServerTask(void *) {
	while (true) {
		webServer.handleClient();
		vTaskDelay(2);
	}
}

void setupWebRC() {
	if (wifiMode != W_AP && wifiMode != W_STA) return; // no IP network (disabled or ESP-NOW)
	print("Setup Web RC\n");
	webLog = (char *)malloc(WEB_LOG_SIZE);
	if (!webLog) {
		print("Web RC: not enough memory\n");
		return;
	}
	webLock = xSemaphoreCreateMutex();
	webServer.on("/", [] { webServer.send_P(200, "text/html", WEBRC_PAGE); });
	webServer.on("/rc", webHandleRC);
	webServer.on("/status", webSendStatus);
	webServer.on("/arm", [] { webQueue(1); });
	webServer.on("/disarm", [] { webQueue(2); });
	webServer.on("/takeoff", [] { webQueue(3); });
	webServer.on("/land", [] { webQueue(4); });
	webServer.on("/mode", webHandleMode);
	webServer.on("/console", webHandleConsole);
	webServer.onNotFound([] { webServer.send(404, "text/plain", "not found"); });
	webServer.begin();
	xTaskCreatePinnedToCore(webServerTask, "webrc", 6144, NULL, 1, NULL, 0);
	if (wifiMode == W_AP) print("Web RC: http://%s/\n", WiFi.softAPIP().toString().c_str());
	else print("Web RC: http://<drone IP>/ (see 'wifi' command)\n");
}

// Called from the main loop
void loopWebRC() {
	static uint32_t seq = 0, requests = 0;
	if (!webLock) return;

	// take everything the web task stored, under the lock, so the values are consistent
	webLockTake();
	bool sticks = webSeq != seq;
	seq = webSeq;
	float roll = webRoll, pitch = webPitch, yaw = webYaw, throttle = webThrottle;
	bool alive = webRequests != requests;
	requests = webRequests;
	int req = webRequest;
	webRequest = 0;
	int newMode = webMode;
	webMode = -1;
	String cmd = webCommand;
	webCommand = "";
	webLockGive();

	if (alive) webrcTime = t;

	if (sticks) {
		controlRoll = roll;
		controlPitch = pitch;
		controlYaw = yaw;
		controlThrottle = throttle;
		controlMode = NAN; // mode is set by the page buttons
		controlTime = t;
	}

	if (req == 1) {
		if (controlThrottle < 0.05) armed = true;
		else print("Web RC: lower the throttle to arm\n");
	} else if (req == 2) {
		armed = false;
	} else if (req == 3) {
		takeoff(NAN); // default altitude (CTL_ALT_TKOFF)
	} else if (req == 4) {
		land();
	}

	if (newMode >= 0 && newMode != mode) {
		// Leaving ALT in the air: in the other modes the throttle stick sets the thrust directly,
		// so with the stick low (as after an automatic takeoff) the drone would fall
		if (armed && mode == ALT && valid(hoverEstimate) && controlThrottle < hoverEstimate - 0.15f) {
			print("Web RC: raise the throttle close to hover (%.0f%%) before leaving ALT\n", hoverEstimate * 100);
		} else {
			mode = newMode;
		}
	}

	if (cmd.length()) {
		print("> %s\n", cmd.c_str());
		doCommand(cmd, false);
	}
}
