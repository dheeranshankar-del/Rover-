

#include "motor_control.h"
// For each motor, these are its hardware pins and PWM channel
static const MotorDef_t kMotors[MOTOR_COUNT] = {
    { FL_IN1, FL_IN2, FL_EN, LEDC_CH_FL },
    { FR_IN1, FR_IN2, FR_EN, LEDC_CH_FR },
    { RL_IN1, RL_IN2, RL_EN, LEDC_CH_RL },
    { RR_IN1, RR_IN2, RR_EN, LEDC_CH_RR },
};

void motorsInit() { // initialize GPIO pins for all four motors
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) { // goes through every motor with same code instead of repeating it 4 times
        const MotorDef_t& m = kMotors[i];

        // Direction pins since each motor has 2, configure outputs for ESP32 to drive the signal
        pinMode(m.in1,    OUTPUT);
        pinMode(m.in2,    OUTPUT);
        digitalWrite(m.in1, LOW); // start both of them on LOW so they don't move imediately
        digitalWrite(m.in2, LOW);

        // Configure ESP32's Hardware channels
        ledcSetup(m.ledc_ch, PWM_FREQ_HZ, PWM_RESOLUTION);

        // Attach the physical GPIO pin to that LEDC channel
        ledcAttachPin(m.en_pin, m.ledc_ch);

        //motor off at boot
        ledcWrite(m.ledc_ch, PWM_MIN);
    }
}

void setMotor(MotorId_t id, int16_t speed) {
    const MotorDef_t& m = kMotors[id];// finds configuration for one motor



    if (speed >  (int16_t)PWM_MAX) speed =  (int16_t)PWM_MAX; //prevents impossible speeds like 1000 from being set
    if (speed < -(int16_t)PWM_MAX) speed = -(int16_t)PWM_MAX;

    uint8_t duty = (uint8_t)abs(speed); // extracts magnitude of speed
    

    if (speed > 0) { // moving forward
        digitalWrite(m.in1, HIGH);
        digitalWrite(m.in2, LOW);
    } else if (speed < 0) {
                        // Reversing
        digitalWrite(m.in1, LOW);
        digitalWrite(m.in2, HIGH);
    } else {
        //idling or stopped
        digitalWrite(m.in1, LOW);
        digitalWrite(m.in2, LOW);
        duty = 0;
    }
    // sends PWM to motors
    ledcWrite(m.ledc_ch, duty);
}

// converts inputs into indivudal wheel speeds 
void mecanumDrive(int16_t vx, int16_t vy, int16_t vrot) {
    /*
     * Mecanum kinematic equations:
     *   FL =  vy + vx + vrot
     *   FR =  vy - vx - vrot
     *   RL =  vy - vx + vrot
     *   RR =  vy + vx - vrot
     */

    int16_t raw[MOTOR_COUNT]; //array to store calcualted speed for each wheel
    raw[MOTOR_FL] =  vy + vx + vrot;
    raw[MOTOR_FR] =  vy - vx - vrot;
    raw[MOTOR_RL] =  vy - vx + vrot;
    raw[MOTOR_RR] =  vy + vx - vrot;

    // Finds the largest absolute value across all four wheels
    int16_t maxAbs = 1;   // avoid division-by-zero
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        int16_t a = abs(raw[i]);
        if (a > maxAbs) maxAbs = a;
    }

    // Scale down all four motors if any are above Max PWM value
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        int16_t scaled = (maxAbs > PWM_MAX) //calculate speed we're actaully gonna use
            ? (int16_t)((int32_t)raw[i] * PWM_MAX / maxAbs)
            : raw[i];
        setMotor((MotorId_t)i, scaled);
    }
}

// wrapper functions to provide simple interfaces 

void moveForward (uint8_t speed) { mecanumDrive(0,              (int16_t)speed,  0); }
void moveBackward(uint8_t speed) { mecanumDrive(0,             -(int16_t)speed,  0); }
void strafeLeft  (uint8_t speed) { mecanumDrive(-(int16_t)speed, 0,              0); }
void strafeRight (uint8_t speed) { mecanumDrive( (int16_t)speed, 0,              0); }
void rotateLeft  (uint8_t speed) { mecanumDrive(0,              0,  (int16_t)speed); }  // CCW
void rotateRight (uint8_t speed) { mecanumDrive(0,              0, -(int16_t)speed); }  // CW
void stopAll     ()              { mecanumDrive(0,              0,  0);               }
