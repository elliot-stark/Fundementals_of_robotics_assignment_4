
#include <PID_v1.h>
#include <stdlib.h>
#include <math.h>

// ==========================================
// Arduino Pro Micro pin definitions
// ==========================================

#define PWM_L 9
#define PWM_R 6

#define DIR_L 15
#define DIR_R 16

#define ENC_L 2
#define ENC_R 3

#define ENC_L_B 4
#define ENC_R_B 5

// ==========================================
// Motor direction configuration
// ==========================================

#define LEFT_FORWARD HIGH
#define RIGHT_FORWARD LOW

// ==========================================
// Encoder configuration
// ==========================================

const double COUNTS_PER_REV = 385.0;
const double TWO_PI_VALUE = 6.283185307;

volatile long left_encoder_counter = 0;
volatile long right_encoder_counter = 0;

volatile char left_wheel_sign = 'p';
volatile char right_wheel_sign = 'p';

// ==========================================
// Motor velocities and PWM outputs
// ==========================================

double left_wheel_des_vel = 0.0;
double right_wheel_des_vel = 0.0;

double left_wheel_meas_vel = 0.0;
double right_wheel_meas_vel = 0.0;

double left_pwm = 0.0;
double right_pwm = 0.0;

// ==========================================
// PID constants
// ==========================================

double Kp_R = 11.5;
double Ki_R = 7.5;
double Kd_R = 0.1;

double Kp_L = 12.8;
double Ki_L = 8.3;
double Kd_L = 0.1;

PID rightMotor(
    &right_wheel_meas_vel,
    &right_pwm,
    &right_wheel_des_vel,
    Kp_R, Ki_R, Kd_R,
    DIRECT
);

PID leftMotor(
    &left_wheel_meas_vel,
    &left_pwm,
    &left_wheel_des_vel,
    Kp_L, Ki_L, Kd_L,
    DIRECT
);

// ==========================================
// Timing and serial variables
// ==========================================

unsigned long previous_time = 0;
unsigned long last_command_time = 0;

const unsigned long sample_time = 100;
const unsigned long command_timeout = 500;

char serial_buffer[20];
int serial_index = 0;

bool received_right = false;
bool received_left = false;

// ==========================================
// Encoder interrupt functions
// ==========================================

void rightEncoder()
{
    right_encoder_counter++;

    if (digitalRead(ENC_R_B) == HIGH)
    {
        right_wheel_sign = 'p';
    }
    else
    {
        right_wheel_sign = 'n';
    }
}

void leftEncoder()
{
    left_encoder_counter++;

    if (digitalRead(ENC_L_B) == HIGH)
    {
        left_wheel_sign = 'n';
    }
    else
    {
        left_wheel_sign = 'p';
    }
}

// ==========================================
// Setup
// ==========================================

void setup()
{
    // Motor pins
    pinMode(PWM_L, OUTPUT);
    pinMode(PWM_R, OUTPUT);

    pinMode(DIR_L, OUTPUT);
    pinMode(DIR_R, OUTPUT);

    // Encoder pins
    pinMode(ENC_L, INPUT_PULLUP);
    pinMode(ENC_R, INPUT_PULLUP);

    pinMode(ENC_L_B, INPUT_PULLUP);
    pinMode(ENC_R_B, INPUT_PULLUP);

    // Initial motor direction
    digitalWrite(DIR_L, LEFT_FORWARD);
    digitalWrite(DIR_R, RIGHT_FORWARD);

    // Initially stop both motors
    analogWrite(PWM_L, 0);
    analogWrite(PWM_R, 0);

    // Encoder interrupts
    attachInterrupt(
        digitalPinToInterrupt(ENC_L),
        leftEncoder,
        RISING
    );

    attachInterrupt(
        digitalPinToInterrupt(ENC_R),
        rightEncoder,
        RISING
    );

    // PID configuration
    leftMotor.SetOutputLimits(0, 255);
    rightMotor.SetOutputLimits(0, 255);

    leftMotor.SetSampleTime(sample_time);
    rightMotor.SetSampleTime(sample_time);

    leftMotor.SetMode(AUTOMATIC);
    rightMotor.SetMode(AUTOMATIC);

    // Serial communication with Raspberry Pi
    Serial.begin(115200);

    previous_time = millis();
    last_command_time = millis();
}

// ==========================================
// Process individual motor commands
// Example: rp03.25 or ln02.50
// ==========================================

void processCommand(char *command)
{
    if (strlen(command) < 3)
    {
        return;
    }

    char motor = command[0];
    char direction = command[1];

    if (direction != 'p' && direction != 'n')
    {
        return;
    }

    char *end;
    double velocity = strtod(command + 2, &end);

    if (end == command + 2 || *end != '\0' ||
        !isfinite(velocity) || velocity < 0.0)
    {
        return;
    }

    // Right motor
    if (motor == 'r')
    {
        right_wheel_des_vel = velocity;

        if (direction == 'p')
        {
            digitalWrite(DIR_R, RIGHT_FORWARD);
        }
        else
        {
            digitalWrite(DIR_R, !RIGHT_FORWARD);
        }

        received_right = true;
    }

    // Left motor
    else if (motor == 'l')
    {
        left_wheel_des_vel = velocity;

        if (direction == 'p')
        {
            digitalWrite(DIR_L, LEFT_FORWARD);
        }
        else
        {
            digitalWrite(DIR_L, !LEFT_FORWARD);
        }

        received_left = true;
    }

    if (received_right && received_left)
    {
        last_command_time = millis();

        received_right = false;
        received_left = false;
    }
}

// ==========================================
// Read serial commands
// Example: rp03.25,lp03.25,
// ==========================================

void readSerial()
{
    while (Serial.available() > 0)
    {
        char incoming = Serial.read();

        if (incoming == 'r' || incoming == 'l')
        {
            serial_index = 0;
            serial_buffer[serial_index++] = incoming;
        }
        else if (incoming == ',')
        {
            serial_buffer[serial_index] = '\0';

            processCommand(serial_buffer);

            serial_index = 0;
        }
        else if (serial_index > 0 &&
                 serial_index < sizeof(serial_buffer) - 1)
        {
            serial_buffer[serial_index++] = incoming;
        }
        else
        {
            serial_index = 0;
        }
    }
}

// ==========================================
// Main loop
// ==========================================

void loop()
{
    readSerial();

    unsigned long current_time = millis();

    // Stop motors if ROS commands stop arriving
    if (current_time - last_command_time > command_timeout)
    {
        left_wheel_des_vel = 0.0;
        right_wheel_des_vel = 0.0;

        analogWrite(PWM_L, 0);
        analogWrite(PWM_R, 0);
    }

    // Update wheel velocities every 100 ms
    if (current_time - previous_time >= sample_time)
    {
        double dt =
            (current_time - previous_time) / 1000.0;

        previous_time = current_time;

        // Safely copy encoder values
        noInterrupts();

        long right_count = right_encoder_counter;
        long left_count = left_encoder_counter;

        char right_sign = right_wheel_sign;
        char left_sign = left_wheel_sign;

        right_encoder_counter = 0;
        left_encoder_counter = 0;

        interrupts();

        // Convert encoder counts to rad/s
        right_wheel_meas_vel =
            (right_count / COUNTS_PER_REV)
            * TWO_PI_VALUE / dt;

        left_wheel_meas_vel =
            (left_count / COUNTS_PER_REV)
            * TWO_PI_VALUE / dt;

        // Right motor PID
        if (right_wheel_des_vel == 0.0)
        {
            rightMotor.SetMode(MANUAL);
            right_pwm = 0.0;
        }
        else
        {
            rightMotor.SetMode(AUTOMATIC);
            rightMotor.Compute();
        }

        // Left motor PID
        if (left_wheel_des_vel == 0.0)
        {
            leftMotor.SetMode(MANUAL);
            left_pwm = 0.0;
        }
        else
        {
            leftMotor.SetMode(AUTOMATIC);
            leftMotor.Compute();
        }

        // Apply PWM to motor controller
        analogWrite(PWM_R, (int)right_pwm);
        analogWrite(PWM_L, (int)left_pwm);

        // Send encoder feedback to Raspberry Pi
        Serial.print("r");
        Serial.print(right_sign);
        Serial.print(right_wheel_meas_vel, 2);
        Serial.print(",");

        Serial.print("l");
        Serial.print(left_sign);
        Serial.print(left_wheel_meas_vel, 2);
        Serial.println(",");
    }
}
