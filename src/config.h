#ifndef CONFIG_H
#define CONFIG_H
#include <Wire.h>
#include <Arduino.h>
#include <SimpleFOC.h>
#include <tuple>
//----------------PIN DEFINITIONS----------------

// Motor 1-> Yaw
#define M1_A 26
#define M1_B 27
#define M1_C 14
#define M1_ENABLE 12
constexpr uint8_t M1_POLE_PAIRS = 7;
// Motor 2-> Pitch
#define M2_A 32
#define M2_B 33
#define M2_C 25
#define M2_ENABLE 23
constexpr uint8_t M2_POLE_PAIRS = 7;

//----------------ENCODER SETUP----------------

#define TCA_ADDR 0x70
#define ENCODER_TYPE AS5600_I2C
constexpr uint8_t ENCODER_CHANNEL_M1 = 7;
constexpr uint8_t ENCODER_CHANNEL_M2 = 6;
constexpr uint8_t ENCODER_CHANNEL_YAW = 3;
constexpr uint8_t ENCODER_CHANNEL_PITCH = 2;
constexpr int SERIAL_BAUD = 9600;

constexpr float YAW_OFFSET   = 3.87f;
constexpr float PITCH_OFFSET = 0.95f;

#define MOTOR_VOLTAGE_SUPPLY 24.0
#define MOTOR_VOLTAGE_LIMIT 24.0
#define MOTOR_VOLTAGE_SENSOR_ALIGN 12.0
#define MOTOR_FOC_MODULATION FOCModulationType::SpaceVectorPWM

// ==================== Struct for motor controller ====================
struct MotorControlConfig
{
    MotionControlType controller;
    float pid_P;
    float pid_I;
    float pid_D;
    float pid_output_ramp;
    float lpf_Tf;
};

// ==================== Yaw Motor Controller ====================
constexpr MotorControlConfig YAW_MOTOR_CTRL_CONFIG = {
    MotionControlType::velocity,
    0.8,  // P
    0.4,  // I
    0.05, // D
    10.0, // ramp
    0.3   // lpf
};

// ==================== Pitch Motor Controller ====================
constexpr MotorControlConfig PITCH_MOTOR_CTRL_CONFIG = {
    MotionControlType::velocity,
    0.8,  // P
    0.4,  // I
    0.05, // D
    10.0, // ramp
    0.3   // lpf
};

#endif