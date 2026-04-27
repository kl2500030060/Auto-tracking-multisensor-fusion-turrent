#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <ESP32Servo.h>
#include <esp_now.h>
#include <WiFi.h>

Adafruit_AMG88xx amg;
float pixels[64]; 
Servo panServo, tiltServo;
const int panPin = 15, tiltPin = 2; 

const int PAN_CENTER = 90, TILT_CENTER = 90;
const int PAN_MIN = 15, PAN_MAX = 170, TILT_MIN = 15, TILT_MAX = 120; 

enum ControlMode { MODE_STOP, MODE_MANUAL, MODE_CENTERING, MODE_GYRO, MODE_AUTO };
ControlMode currentMode = MODE_STOP;

float currentPan = 90.0, currentTilt = 90.0;
float targetPan = 90.0, targetTilt = 90.0;
int lidarDist = 0;
float gPitch = 0.0, gRoll = 0.0;

float centroidX = 3.5, centroidY = 3.5;
int isLocked = 0;
float pGain = 1.8;   
float deadZone = 0.3;

typedef struct struct_message { float pitch; float roll; } struct_message;
struct_message incoming;

void OnDataRecv(const esp_now_recv_info *info, const uint8_t *data, int len) {
    memcpy(&incoming, data, sizeof(incoming));
    gPitch = incoming.pitch; gRoll = incoming.roll;
}

void setup() {
    Serial.begin(115200); 
    Serial2.begin(115200, SERIAL_8N1, 16, 17);
    panServo.attach(panPin, 500, 2400); tiltServo.attach(tiltPin, 500, 2400);
    if (!amg.begin()) { Serial.println("AMG Failed"); }
    WiFi.mode(WIFI_STA);
    esp_now_init();
    esp_now_register_recv_cb(OnDataRecv);
}

void loop() {
    if (Serial.available()) {
        String cmd = Serial.readStringUntil('\n');
        int c1 = cmd.indexOf(','), c2 = cmd.lastIndexOf(',');
        if (c1 > 0 && c2 > c1) {
            int m = cmd.substring(0, c1).toInt();
            if (m == 0) currentMode = MODE_STOP;
            else if (m == 1) { currentMode = MODE_MANUAL; targetPan = cmd.substring(c1+1, c2).toFloat(); targetTilt = cmd.substring(c2+1).toFloat(); }
            else if (m == 2) currentMode = MODE_CENTERING;
            else if (m == 4) currentMode = MODE_AUTO;
        }
    }

    amg.readPixels(pixels);
    while (Serial2.available() >= 9) {
        if (Serial2.read() == 0x59 && Serial2.read() == 0x59) {
            lidarDist = Serial2.read() + (Serial2.read() * 256);
            for(int i=0; i<5; i++) Serial2.read();
        }
    }

    float sumTemp = 0, sumX = 0, sumY = 0, weightTotal = 0;
    for(int i=0; i<64; i++) sumTemp += pixels[i];
    float threshold = max(26.0f, (sumTemp / 64.0f) + 2.0f);
    for(int i=0; i<64; i++) {
        if(pixels[i] > threshold) {
            float w = pixels[i] - threshold;
            sumX += (i % 8) * w; sumY += (i / 8) * w; weightTotal += w;
        }
    }
    if (weightTotal > 1.5) { isLocked = 1; centroidX = sumX / weightTotal; centroidY = sumY / weightTotal; } 
    else { isLocked = 0; }

    float speed = 0.08; 
    
    if (currentMode == MODE_CENTERING) {
        targetPan = 90; targetTilt = 90; speed = 0.02; 
        if (abs(currentPan-90) < 1 && abs(currentTilt-90) < 1) currentMode = MODE_GYRO;
    } 
    else if (currentMode == MODE_GYRO) {
        float gyroDeadzone = 15.0;  // ✅ REDUCED TO 15 DEGREES
        float sweepMultiplier = 0.15; 
        bool movePan = false; bool moveTilt = false;

        if (abs(gRoll) > gyroDeadzone && abs(gRoll) > abs(gPitch)) movePan = true;
        else if (abs(gPitch) > gyroDeadzone && abs(gPitch) > abs(gRoll)) moveTilt = true;

        if (movePan) {
            if (gRoll > gyroDeadzone) targetPan -= sweepMultiplier * (gRoll - gyroDeadzone);
            else if (gRoll < -gyroDeadzone) targetPan += sweepMultiplier * (abs(gRoll) - gyroDeadzone);
        }
        if (moveTilt) {
            if (gPitch > gyroDeadzone) targetTilt += sweepMultiplier * (gPitch - gyroDeadzone);
            else if (gPitch < -gyroDeadzone) targetTilt -= sweepMultiplier * (abs(gPitch) - gyroDeadzone);
        }
        speed = 0.40; 
    } 
    else if (currentMode == MODE_AUTO && isLocked) {
        float errX = 3.5 - centroidX; float errY = 3.5 - centroidY;
        if (abs(errX) > deadZone) targetPan -= (errX * pGain);  
        if (abs(errY) > deadZone) targetTilt += (errY * pGain); 
        speed = 0.25; 
    }
    else if (currentMode == MODE_MANUAL) { speed = 0.15; }

    // ANTI-WINDUP LOCKS
    targetPan = constrain(targetPan, PAN_MIN, PAN_MAX);
    targetTilt = constrain(targetTilt, TILT_MIN, TILT_MAX);

    // Motor Execution
    if (currentMode != MODE_STOP) {
        currentPan = (speed * targetPan) + ((1.0 - speed) * currentPan);
        currentTilt = (speed * targetTilt) + ((1.0 - speed) * currentTilt);
        panServo.write((int)currentPan);
        tiltServo.write((int)currentTilt);
    }

    for(int i=0; i<64; i++){ Serial.print(pixels[i]); Serial.print(","); }
    Serial.printf("%d,%d,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%d\n", 
                  lidarDist, isLocked, centroidX, centroidY, currentPan, currentTilt, gPitch, gRoll, currentMode);
    delay(30);
}
