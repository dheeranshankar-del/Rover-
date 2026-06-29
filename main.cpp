
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include "protocol.h"

#define HC_SR04_TRIG_PIN    9 //ultrasonic sensor Triggr pin
#define HC_SR04_ECHO_PIN    8 //ultrasonic sensor Echo pin
#define LM35_ADC_PIN        A0 //Temperature sensor analog pin
#define ENCODER_FL_PIN      2   // INT0 wheel encodr front left
#define ENCODER_FR_PIN      3   // INT1 wheel encodr front right
#define PACKET_INTERVAL_MS  50      // 20 Hz transmit rate
#define UART_BAUD           115200 //baud rate for UART 

// sensor read time under 6 ms
// However obstacles beyond 1m will not be detected
#define ULTRASONIC_TIMEOUT_US  6000UL

Adafruit_BNO055 bno = Adafruit_BNO055(55, BNO055_ADDRESS_A); // IMU Sensor BNO055


volatile int16_t g_encFL = 0; //Front left encoder count
volatile int16_t g_encFR = 0; // Front right encoder count


static uint8_t       g_seqNum       = 0; //keeps track of the number of packets sent
static unsigned long g_lastPacketMs = 0; //keeps track of the last time a packet was sent

// All of these are function prototypes
void isrEncoderFL();
void isrEncoderFR();
uint16_t readUltrasonic();
float    readLM35();
void     buildAndSendPacket();

//setup starts here
void setup() {
    
    Serial.begin(UART_BAUD); //start UART communication with ESP32-C3

    Wire.begin(); // I2C for IMU BNO055

    // Configuring All ultrasonic sensor pins
    pinMode(HC_SR04_TRIG_PIN, OUTPUT);
    pinMode(HC_SR04_ECHO_PIN, INPUT);
    digitalWrite(HC_SR04_TRIG_PIN, LOW);

    // Encoder interrupt pins (internal pull-up; encoder pulls low on each tick)
    pinMode(ENCODER_FL_PIN, INPUT_PULLUP);
    pinMode(ENCODER_FR_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_FL_PIN), isrEncoderFL, RISING);
    attachInterrupt(digitalPinToInterrupt(ENCODER_FR_PIN), isrEncoderFR, RISING);

    // IMU initialisation
    if (!bno.begin()) {
        
        //If there is a fault  the onboard LED (pin 13) will blink rapidly.
        pinMode(LED_BUILTIN, OUTPUT);
        while (true) {
            digitalWrite(LED_BUILTIN, HIGH); delay(100);
            digitalWrite(LED_BUILTIN, LOW);  delay(100);
        }
    }
// this part uses the onboard crystal oscillator of the IMU for better accuracy 
    bno.setExtCrystalUse(true);

    // Warm-up delay BNO055 takes up to 400 ms to complete calibration
    delay(500);

    g_lastPacketMs = millis();
}

void loop() {
    unsigned long now = millis();

    if (now - g_lastPacketMs >= PACKET_INTERVAL_MS) {
        g_lastPacketMs = now;
        buildAndSendPacket();
    }

    // The Uno is idle between packet transmissions if nothing else is happening.
    
}

// this increases the front-left encoder count by 1 every time the interrupt is triggered
void isrEncoderFL() { g_encFL++; }
void isrEncoderFR() { g_encFR++; }


uint16_t readUltrasonic() {
    //sets trigger to Low but 2µs delay to ensure sensor is ready
    digitalWrite(HC_SR04_TRIG_PIN, LOW);
    delayMicroseconds(2);

    // 10 µs HIGH pulse triggers the burst measurement 
    digitalWrite(HC_SR04_TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(HC_SR04_TRIG_PIN, LOW);

    // Measures pulse width until it times out
    unsigned long duration = pulseIn(HC_SR04_ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);

    if (duration == 0) return 0;                    // timeout = out of range
    return (uint16_t)(duration / 58UL);             // µs → cm
}

//This is reading the Temperature sensor
float readLM35() {
    int   raw = analogRead(LM35_ADC_PIN);
    float mV  = raw * (5000.0f / 1024.0f);   // converts ADC reading to millivolts
    return mV / 10.0f;                         // converts millivolts to °C  
}



//This part reads all sensors and writes raw bytes to Serial -> Esp32-C3
void buildAndSendPacket() {
    SensorPacket_t pkt;

    //These are all packet headers 
    pkt.header[0] = PKT_HEADER_0;
    pkt.header[1] = PKT_HEADER_1;
    pkt.seq       = g_seqNum++;
    pkt.len       = sizeof(SensorPayload_t);

    
    pkt.payload.timestamp_ms = millis(); // sets time-stamp

  // Euler Orientation from IMU 
    imu::Vector<3> euler = bno.getVector(Adafruit_BNO055::VECTOR_EULER);
    pkt.payload.heading = (float)euler.x();   
    pkt.payload.roll    = (float)euler.y();  
    pkt.payload.pitch   = (float)euler.z();  

    // Gyroscope readings from IMU
    imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    pkt.payload.gyro_x = (float)gyro.x();
    pkt.payload.gyro_y = (float)gyro.y();
    pkt.payload.gyro_z = (float)gyro.z();

    // Linear acceleration readings from IMU 
    imu::Vector<3> laccel = bno.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
    pkt.payload.accel_x = (float)laccel.x();
    pkt.payload.accel_y = (float)laccel.y();
    pkt.payload.accel_z = (float)laccel.z();

    
    pkt.payload.distance_cm = readUltrasonic(); //stores ultrasonic reading into packet
    pkt.payload.temperature_c = readLM35(); //stores temperature reading into packet

    //copies the encoder counts into the packet while disabling interrupts
    noInterrupts();
    pkt.payload.enc_fl = g_encFL;
    pkt.payload.enc_fr = g_encFR;
    interrupts();
    pkt.payload.enc_rl = 0;   // not used
    pkt.payload.enc_rr = 0; // not used

    // checksum is utilized here to detect whether data was corrupted during transmission 
    pkt.checksum = computeChecksum(
        reinterpret_cast<const uint8_t*>(&pkt.payload),
        sizeof(SensorPayload_t)
    );

  // sends completed packet to ESP32-C3 via UART
    Serial.write(reinterpret_cast<const uint8_t*>(&pkt), sizeof(SensorPacket_t));
}
