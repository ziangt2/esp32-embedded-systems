# Autonomous Cat Care System

A Python-free embedded systems project built on the ESP32-S3 for automated cat feeding and litter box cleaning.

This system combines interrupt-driven sensing, timer-based scheduling, and state-machine motor control to automate routine cat care tasks with reliable real-time behavior.

## Features

- Interrupt-driven ultrasonic sensor detection
- Hardware timer configuration for deterministic sampling
- State-machine-based motor control for feeding and cleaning cycles
- Circular buffer design to prevent sensor data overwrite
- Race condition prevention using volatile variables and critical sections

## Hardware

- ESP32-S3 microcontroller
- Ultrasonic sensor
- Motor driver
- Feeding and cleaning actuation components

## Software

- Embedded C
- Interrupt Service Routines (ISR)
- Hardware timers
- Finite state machine control
- Real-time sensor processing

## Project Goals

- Automate feeding and cleaning actions
- Improve reliability of sensor-triggered behavior
- Maintain safe and predictable embedded control flow
- Demonstrate practical real-time firmware design on ESP32-S3

## Repository Structure

```text
autonomous-cat-care-system/
├── src/
├── include/
├── docs/
└── README.md
