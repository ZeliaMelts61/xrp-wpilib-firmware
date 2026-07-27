#pragma once

#include <Arduino.h>
#include <vector>
#include <pins.h>
#include "leds.h"


namespace xrp {

void robotInit();
bool robotInitialized();
uint8_t robotPeriodic();

// Robot control
void robotSetEnabled(bool enabled);

// Power
float getInputVoltage();

// Encoder Related
void configureEncoder(int deviceId, int chA, int chB);
int readEncoderRaw(int rawDeviceId);
uint readEncoderPeriod(int rawDeviceId);

// PWM Related
void setPwmValue(int wpilibChannel, double value);

// DIO Related
bool isUserButtonPressed();
const bool* getDigitalIn();
void setDigitalOutput(int channel, bool value);

// Line/Reflectance Sensing Related
void reflectanceInit();
bool reflectanceInitialized();
float getReflectanceLeft5V();
float getReflectanceRight5V();

// Rangefinder
void rangefinderInit();
bool rangefinderInitialized();
float getRangefinderDistance5V();
void rangefinderPollForData();
void rangefinderPeriodic();

//leds
void ledsInit();
void setLedBuffer(const std::vector<xrp::Color>&);


} // namespace xrp
