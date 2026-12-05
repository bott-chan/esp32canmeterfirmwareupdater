#ifndef VEHICLE_CONFIG_H
#define VEHICLE_CONFIG_H

// ============================================================================
// Vehicle Customization Template Header
// Edit ONLY this file + vehicle_can_decoder.h to adapt this meter to any car.
// ============================================================================

// 1. Vehicle Branding & NVS Storage Namespace (max 15 chars for NVS namespace)
#define VEHICLE_NAME_HEADER         "ESP32 CAN METER"
#define VEHICLE_SUB_LABEL           "OBD-II 500k"
#define VEHICLE_NVS_NAMESPACE       "canmeter_cfg"
#define VEHICLE_TORQUE_TAG          "ENG TORQUE"

// 2. Engine Type & Scale Settings
//   1 = Turbo / Supercharged (-1.0 to +2.0 bar boost scale)
//   0 = Naturally Aspirated   (-1.0 to +0.5 bar intake vacuum scale)
#define VEHICLE_IS_TURBO            1

#define VEHICLE_MAX_RPM             8000    // Set 8000 or 9000 depending on redline
#define VEHICLE_REDLINE_RPM         7000
#define VEHICLE_REV_LIMIT_RPM       7500
#define VEHICLE_SPEED_MAX_KMH       180     // Set 180 or 240
#define VEHICLE_TORQUE_MAX_NM       200

// 3. Shift Lamp & Warning Thresholds
#define VEHICLE_SHIFT_RPM_START     5500
#define VEHICLE_SHIFT_RPM_GREEN     6000
#define VEHICLE_SHIFT_RPM_YELLOW    6500
#define VEHICLE_R35_SHIFT_PILL_RPM  6800
#define VEHICLE_SHIFT_RPM_RED_FLASH 7000

#define VEHICLE_COLD_COOLANT_LIMIT_C 65.0f
#define VEHICLE_COLD_SHIFT_START    3800
#define VEHICLE_COLD_SHIFT_RPM      4500

#define VEHICLE_WARN_COOLANT_WARN_C 98.0f
#define VEHICLE_WARN_COOLANT_CRIT_C 108.0f
#define VEHICLE_WARN_OIL_WARN_C     115.0f
#define VEHICLE_WARN_OIL_CRIT_C     125.0f
#define VEHICLE_WARN_IAT_WARN_C     60.0f
#define VEHICLE_WARN_IAT_CRIT_C     70.0f

#if VEHICLE_IS_TURBO
  #define VEHICLE_WARN_BOOST_WARN_BAR 1.20f
  #define VEHICLE_WARN_BOOST_CRIT_BAR 1.50f
  #define VEHICLE_BOOST_MAX_BAR       2.0f
  #define VEHICLE_MAP_MAX_KPA         260.0f
#else
  #define VEHICLE_WARN_BOOST_WARN_BAR 0.05f
  #define VEHICLE_WARN_BOOST_CRIT_BAR 0.20f
  #define VEHICLE_BOOST_MAX_BAR       0.5f
  #define VEHICLE_MAP_MAX_KPA         130.0f
#endif

// 4. Default Custom Slots (indices match enum SensorId in main.cpp)
// 0:RPM, 1:BOOST, 2:ACCEL, 3:BRAKE, 4:WATER, 5:OIL, 6:IAT, 7:SPEED,
// 8:STEER, 9:LAT_G, 10:LON_G, 11:TORQUE, 12:IGN, 13:MAP, 14:BATT, 15:SLIP
#define VEHICLE_DEFAULT_SPORT_SLOTS        { 0, 1, 2, 3, 4, 6 }
#define VEHICLE_DEFAULT_ANALOG_SLOTS       { 1, 4, 6 }
#define VEHICLE_DEFAULT_STREET_TACHO_SLOTS { 5 }
#define VEHICLE_DEFAULT_STREET_MULTI_SLOTS { 0, 6, 14, 2, 12 }
#define VEHICLE_DEFAULT_CIRCUIT_SLOTS      { 14, 2, 6, 1 }

#endif // VEHICLE_CONFIG_H
