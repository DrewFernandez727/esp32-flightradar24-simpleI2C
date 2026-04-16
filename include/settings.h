#pragma once

#define APP_TITLE "FlightRadar"
#define APP_VERSION "1.2"

#define WIFI_SSID "FlightRadar"
#define WIFI_PASSWORD nullptr
// CONFIG_VERSION may be overridden per build environment via -D so IotWebConf
// invalidates stale NVS when the param schema changes between builds.
#ifndef CONFIG_VERSION
#define CONFIG_VERSION "1.5"
#endif

// One degree is 110.567 km (69.091 miles)

#define DEGREES_TO_KM 110.567
#define DEGREES_TO_MI 69.091

// Time servers
#define NTP_SERVER_1 "nl.pool.ntp.org"
#define NTP_SERVER_2 "europe.pool.ntp.org"
#define NTP_SERVER_3 "time.nist.gov"
#define NTP_SERVERS NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3

// Amsterdam Airport Schiphol
#define DEFAULT_LOCATION "Amsterdam Schiphol Airport"
#define DEFAULT_LATITUDE 52.308601
#define DEFAULT_LONGITUDE 4.76389
#define DEFAULT_AIR true
#define DEFAULT_GROUND false
#define DEFAULT_GLIDERS true
#define DEFAULT_VEHICLES false
#define DEFAULT_TIMEZONE "Europe/Amsterdam"
#define DEFAULT_METRIC true
// By default take a 10km range
#define DEFAULT_RANGE_LATITUDE 0.1
#define DEFAULT_RANGE_LONGITUDE 0.1

// Charles de Gaulle International Airport
//#define DEFAULT_LOCATION "Charles de Gaulle International"
//#define DEFAULT_LATITUDE 49.012798
//#define DEFAULT_LONGITUDE 2.55000
//#define DEFAULT_AIR true
//#define DEFAULT_GROUND false
//#define DEFAULT_GLIDERS true
//#define DEFAULT_VEHICLES false
//#define DEFAULT_TIMEZONE "Europe/Paris"
//#define DEFAULT_METRIC true
// By default take a 10km range
//#define DEFAULT_RANGE_LATITUDE 0.1
//#define DEFAULT_RANGE_LONGITUDE 0.1

// Venice Marco Polo Airport
//#define DEFAULT_LOCATION "Venice Marco Polo Airport"
//#define DEFAULT_LATITUDE 45.50299
//#define DEFAULT_LONGITUDE 12.3519
//#define DEFAULT_AIR true
//#define DEFAULT_GROUND false
//#define DEFAULT_GLIDERS true
//#define DEFAULT_VEHICLES false
//#define DEFAULT_TIMEZONE "Europe/Rome"
//#define DEFAULT_METRIC true
// By default take a 10km range
//#define DEFAULT_RANGE_LATITUDE 0.1
//#define DEFAULT_RANGE_LONGITUDE 0.1

// JFK Airport
//#define DEFAULT_LOCATION "John F Kennedy International"
//#define DEFAULT_LATITUDE 40.639801
//#define DEFAULT_LONGITUDE -73.7789
//#define DEFAULT_AIR true
//#define DEFAULT_GROUND false
//#define DEFAULT_GLIDERS true
//#define DEFAULT_VEHICLES false
//#define DEFAULT_TIMEZONE "America/New_York"
//#define DEFAULT_METRIC false
// By default take a 5mile range
//#define DEFAULT_RANGE_LATITUDE 0.05
#//define DEFAULT_RANGE_LONGITUDE 0.05

// LAX Airport:
//#define DEFAULT_LOCATION "Los Angeles International"
//#define DEFAULT_LATITUDE 33.942501
//#define DEFAULT_LONGITUDE -118.407997
//#define DEFAULT_AIR true
//#define DEFAULT_GROUND false
//#define DEFAULT_GLIDERS true
//#define DEFAULT_TIMEZONE "America/Los_Angeles"
//#define DEFAULT_METRIC false
// By default take a 5mile range
//#define DEFAULT_RANGE_LATITUDE 0.05
//#define DEFAULT_RANGE_LONGITUDE 0.05

// --- LCD I2C + Servo build settings ---
// I2C LCD (16x2 with PCF8574 backpack)
#define LCD_I2C_ADDRESS 0x27
#define GPIO_LCD_SDA    21
#define GPIO_LCD_SCL    22

// Servo GPIO pin (standard 180° servo, e.g. SG90)
#define GPIO_SERVO 13

// Home heading: compass direction the servo's physical "centre" (90°) faces.
// 0 = North, 90 = East, 180 = South, 270 = West.
// Configurable at runtime via the web UI.
#define DEFAULT_HOME_HEADING 0

// Refresh screen every 10 seconds
constexpr auto flight_milliseconds = 10 * 1000ul;
constexpr auto flight_milliseconds_error = 60 * 1000ul;
constexpr auto  flight_milliseconds_noflights= 30 * 1000ul;
// Allow 4 cycles of each flight
constexpr auto display_cycles = 4;