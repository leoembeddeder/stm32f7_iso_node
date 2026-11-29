/**
 * @file syntropic.h
 * @brief SyntropicOS umbrella header.
 *
 * Include this single header to pull in all enabled SyntropicOS modules.
 * Module selection is driven by syn_config.h (see syn_config_template.h).
 *
 * You can also include individual module headers directly for finer
 * control over what gets pulled in.
 *
 * @defgroup syn_core Core & Utilities
 * @brief Core types, status codes, and utility helpers.
 *
 * @defgroup syn_sched Scheduling
 * @brief Protothreads, task management, cooperative scheduler, timers, and mailboxes.
 *
 * @defgroup syn_drivers Drivers
 * @brief Hardware peripheral driver interfaces (GPIO, UART, I2C, SPI, EXTI, CAN, RTC).
 *
 * @defgroup syn_io Input / Output
 * @brief LED, button, and encoder interfaces.
 *
 * @defgroup syn_input Input Devices
 * @brief Keypads, buttons, joysticks, touch sensors, and switches.
 *
 * @defgroup syn_output Output Devices
 * @brief Buzzers, LEDs, addressable smart LED strips, and actuators.
 *
 * @defgroup syn_sensor Sensors
 * @brief Environmental, power, distance, load cell, biometric, and light sensors.
 *
 * @defgroup syn_motor Motor & Control
 * @brief DC motor, servo, stepper, actuator, and PID control algorithms.
 *
 * @defgroup syn_display Display & UI
 * @brief Canvas graphics primitives and immediate-mode GUI components.
 *
 * @defgroup syn_net Networking
 * @brief Packet router, transports, DNS, HTTP, WebSocket, CoAP, and MQTT protocols.
 *
 * @defgroup syn_protocol Protocols
 * @brief COBS framing, Modbus, CBOR, and JSON serialization.
 *
 * @defgroup syn_storage Storage
 * @brief Virtual Filesystem (VFS) abstraction, settings, and logging.
 *
 * @defgroup syn_system System
 * @brief Bootloader integration, power management, watchdog, faults, and system templates.
 *
 * @defgroup syn_dsp DSP & Filters
 * @brief Signal filters, FFT, and data structures.
 *
 * @defgroup syn_crypto Cryptography
 * @brief SHA256, ChaCha20Poly1305, Curve25519, and Blake2s primitives.
 *
 * @defgroup syn_util Utilities
 * @brief String, math, metrics, and helper utilities.
 *
 * @defgroup syn_debug Debug & Diagnostics
 * @brief Logging, profiler, runtime tracing, and CLI commands.
 */

#ifndef SYN_H
#define SYN_H

/* ── Try to include user config; fall back to defaults ──────────────────── */
#if __has_include("syn_config.h")
#include "syn_config.h"
#endif

/* ── Common (always included) ───────────────────────────────────────────── */

#include "syn_compiler.h"
#include "syn_defs.h"

/* ── Utilities — always included (header-only, zero cost) ───────────────── */

#include "syn_assert.h"
#include "syn_crc.h"
#include "syn_uds.h"
#include "syn_param.h"


#endif /* SYN_H */
