#include <ESP8266WiFi.h>
#include <espnow.h>
#include <Wire.h>

// ✅ YOUR TURRET'S MAC ADDRESS
uint8_t broadcastAddress[] = {0x00, 0x70, 0x07, 0x2D, 0x31, 0x88}; 

const int buttonPin = D3; 
float pitchOffset = 0;
float rollOffset = 0;

// Must match the ESP32 struct exactly
typedef struct struct_message {
    float pitch;
    float roll;
} struct_message;

struct_message myData;

void setup() {
    Serial.begin(115200);
    pinMode(buttonPin, INPUT_PULLUP);
    
    // 1. Initialize I2C (SDA=D2, SCL=D1)
    Wire.begin(4, 5); 
    delay(100);

    // 2. RAW I2C WAKE-UP (Bypasses picky libraries to prevent freezing)
    Wire.beginTransmission(0x68);
    Wire.write(0x6B);  // Power Management Register
    Wire.write(0);     // Write 0 to wake it up
    Wire.endTransmission(true);
    
    Serial.println("✅ MPU6050 AWAKE (RAW I2C)!");

    // 3. Init ESP-NOW
    WiFi.mode(WIFI_STA);
    if (esp_now_init() != 0) {
        Serial.println("❌ ESP-NOW Init Failed");
        return;
    }
    esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);
    esp_now_add_peer(broadcastAddress, ESP_NOW_ROLE_SLAVE, 1, NULL, 0);
}

void loop() {
    // Read 6 registers of acceleration data directly from the chip
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);  
    Wire.endTransmission(false);
    Wire.requestFrom((uint16_t)0x68, (uint8_t)6, true); 

    int16_t ax = Wire.read() << 8 | Wire.read();
    int16_t ay = Wire.read() << 8 | Wire.read();
    int16_t az = Wire.read() << 8 | Wire.read();

    // Convert raw gravity vectors to Pitch/Roll degrees
    float rawPitch = (atan2(ay, az) * 180.0) / PI;
    float rawRoll  = (atan2(ax, az) * 180.0) / PI;

    // Tare Button Logic (Sets the "Flat" point for your joystick deadzone)
    if (digitalRead(buttonPin) == LOW) {
        pitchOffset = rawPitch;
        rollOffset = rawRoll;
        Serial.println("🎯 JOYSTICK ZEROED!");
        delay(500); // Debounce
    }

    // Apply offsets (UNLOCKED for continuous Kinematic Sweep Mode)
    myData.pitch = rawPitch - pitchOffset;
    myData.roll  = rawRoll - rollOffset;

    // Blast data to Turret
    esp_now_send(broadcastAddress, (uint8_t *) &myData, sizeof(myData));
    
    // Print to monitor so you can visually verify it!
    Serial.print("P: ");
    Serial.print(myData.pitch);
    Serial.print(" | R: ");
    Serial.println(myData.roll);
    
    delay(30); 
}
