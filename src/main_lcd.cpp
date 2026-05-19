// main_lcd.cpp — FlightRadar24 display for 16x2 I2C LCD + servo pointer.
// Build with the [env:esp32-lcd-servo] PlatformIO environment.
// Replaces main.cpp for that environment; the original TTGO/TFT build is unaffected.

#include <settings.h>

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>

#include <flight_info.h>  // LCD_BUILD is defined by the build env, strips LVGL deps

#include <time.h>
#include <math.h>

#include <IotWebConf.h>
#include <IotWebConfTParameter.h>

#include <moustache.h>
#include <format_number.h>
#include <format_duration.h>
#include <timezonedb_lookup.h>

// Embedded web assets (shared with original build)
extern const uint8_t binary_html_bootstrap_min_css_gz_start[] asm("_binary_html_bootstrap_min_css_gz_start");
extern const uint8_t binary_html_bootstrap_min_css_gz_end[]   asm("_binary_html_bootstrap_min_css_gz_end");
extern const char    text_html_index_html[]                    asm("_binary_html_index_html_start");

// ---------------------------------------------------------------------------
// Hardware
// ---------------------------------------------------------------------------

LiquidCrystal_I2C lcd(LCD_I2C_ADDRESS, 16, 2);
Servo flight_servo;

// ---------------------------------------------------------------------------
// IotWebConf — WiFi + web configuration
// ---------------------------------------------------------------------------

DNSServer  dnsServer;
WebServer  server(80);
auto deviceName = String(WIFI_SSID) + "-" + String(ESP.getEfuseMac(), 16);
IotWebConf iotWebConf(deviceName.c_str(), &dnsServer, &server, WIFI_PASSWORD, CONFIG_VERSION);

auto param_group = iotwebconf::ParameterGroup("flightradar", "Flight radar");

auto iotWebParamLocation =
    iotwebconf::Builder<iotwebconf::TextTParameter<32>>("location")
        .label("Location").defaultValue(DEFAULT_LOCATION).build();
auto iotWebParamLatitude =
    iotwebconf::Builder<iotwebconf::FloatTParameter>("lat")
        .label("Latitude").min(-90.0).max(90.0).defaultValue(DEFAULT_LATITUDE).step(0.01).placeholder("e.g. 52.3").build();
auto iotWebParamLongitude =
    iotwebconf::Builder<iotwebconf::FloatTParameter>("lon")
        .label("Longitude").min(-180.0).max(180.0).defaultValue(DEFAULT_LONGITUDE).step(0.01).placeholder("e.g. 4.76").build();
auto iotWebParamLatitudeRange =
    iotwebconf::Builder<iotwebconf::FloatTParameter>("lat_range")
        .label("Latitude range (degrees)").defaultValue(DEFAULT_RANGE_LATITUDE).step(0.01).placeholder("e.g. 0.1").build();
auto iotWebParamLongitudeRange =
    iotwebconf::Builder<iotwebconf::FloatTParameter>("lon_range")
        .label("Longitude range (degrees)").defaultValue(DEFAULT_RANGE_LONGITUDE).step(0.01).placeholder("e.g. 0.1").build();
auto iotWebParamAirborne =
    iotwebconf::Builder<iotwebconf::CheckboxTParameter>("air")
        .label("Include airborne").defaultValue(DEFAULT_AIR).build();
auto iotWebParamGrounded =
    iotwebconf::Builder<iotwebconf::CheckboxTParameter>("ground")
        .label("Include grounded").defaultValue(DEFAULT_GROUND).build();
auto iotWebParamGliders =
    iotwebconf::Builder<iotwebconf::CheckboxTParameter>("gliders")
        .label("Include gliders").defaultValue(DEFAULT_GLIDERS).build();
auto iotWebParamVehicles =
    iotwebconf::Builder<iotwebconf::CheckboxTParameter>("vehicles")
        .label("Include vehicles").defaultValue(DEFAULT_VEHICLES).build();
auto iotWebParamTimeZone =
    iotwebconf::Builder<iotwebconf::SelectTParameter<sizeof(posix_timezone_tz_t)>>("timezone")
        .label("Choose timezone")
        .optionValues(posix_timezone_tzs->zone_name)
        .optionNames(posix_timezone_tzs->zone_name)
        .optionCount(sizeof(posix_timezone_tzs) / sizeof(posix_timezone_tzs[0]))
        .nameLength(sizeof(timezone_name))
        .defaultValue(DEFAULT_TIMEZONE).build();
auto iotWebParamMetric =
    iotwebconf::Builder<iotwebconf::CheckboxTParameter>("metric")
        .label("Use metric units").defaultValue(DEFAULT_METRIC).build();

// Servo home heading — the compass direction that the servo's physical centre
// (90°) is pointed at.  0 = North, 90 = East, 180 = South, 270 = West.
auto iotWebParamHomeHeading =
    iotwebconf::Builder<iotwebconf::IntTParameter<int>>("home_hdg")
        .label("Home heading (0=N 90=E 180=S 270=W)")
        .min(0).max(359)
        .defaultValue(DEFAULT_HOME_HEADING).build();

// ---------------------------------------------------------------------------
// Flight state
// ---------------------------------------------------------------------------

unsigned long next_update = 0;
std::list<flight_info> flights;
std::list<flight_info>::const_iterator it = flights.cbegin();

// ---------------------------------------------------------------------------
// Time helpers
// ---------------------------------------------------------------------------

bool time_valid()
{
    constexpr time_t epoch_2000_01_01 = 946684800;
    return time(nullptr) > epoch_2000_01_01;
}

String get_localtime(const char *format)
{
    if (!time_valid())
        return "No time";
    struct tm timeinfo;
    getLocalTime(&timeinfo);
    char buf[32];
    strftime(buf, sizeof(buf), format, &timeinfo);
    return buf;
}

// ---------------------------------------------------------------------------
// Bearing / distance / servo math
// ---------------------------------------------------------------------------

// Returns bearing in degrees [0, 360) from (from_lat, from_lon) to (to_lat, to_lon).
float calculate_bearing(float from_lat, float from_lon, float to_lat, float to_lon)
{
    float lat1  = radians(from_lat);
    float lat2  = radians(to_lat);
    float dLon  = radians(to_lon - from_lon);
    float y     = sinf(dLon) * cosf(lat2);
    float x     = cosf(lat1) * sinf(lat2) - sinf(lat1) * cosf(lat2) * cosf(dLon);
    float b     = degrees(atan2f(y, x));
    return fmodf(b + 360.0f, 360.0f);
}

// Returns great-circle distance in km using the Haversine formula.
float calculate_distance_km(float lat1, float lon1, float lat2, float lon2)
{
    float dLat = radians(lat2 - lat1);
    float dLon = radians(lon2 - lon1);
    float a    = sinf(dLat / 2) * sinf(dLat / 2)
               + cosf(radians(lat1)) * cosf(radians(lat2))
               * sinf(dLon / 2) * sinf(dLon / 2);
    return 6371.0f * 2.0f * atan2f(sqrtf(a), sqrtf(1.0f - a));
}

// Maps an absolute bearing + home heading to a servo angle in [0, 180].
// Servo centre (90°) points in the home_heading direction.
// Flights ±90° from home_heading map linearly; beyond that the servo is clamped.
int bearing_to_servo_angle(float bearing, int home_heading)
{
    float relative = bearing - (float)home_heading;
    // Normalise to (-180, +180]
    while (relative >  180.0f) relative -= 360.0f;
    while (relative <= -180.0f) relative += 360.0f;
    return constrain((int)(90.0f + relative), 0, 180);
}

// Move the servo to point toward the given flight position.
void update_servo(float flight_lat, float flight_lon)
{
    float bearing  = calculate_bearing(iotWebParamLatitude.value(), iotWebParamLongitude.value(),
                                       flight_lat, flight_lon);
    float dist_km  = calculate_distance_km(iotWebParamLatitude.value(), iotWebParamLongitude.value(),
                                           flight_lat, flight_lon);
    int   angle    = bearing_to_servo_angle(bearing, iotWebParamHomeHeading.value());
    log_i("Servo: bearing=%.1f deg, dist=%.1f km, home_hdg=%d, angle=%d",
          bearing, dist_km, iotWebParamHomeHeading.value(), angle);
    flight_servo.write(angle);
}

// ---------------------------------------------------------------------------
// LCD helpers
// ---------------------------------------------------------------------------

// Write a fixed 16-char string to a row, padding with spaces to clear old text.
static void lcd_row(uint8_t row, const char *text)
{
    lcd.setCursor(0, row);
    char buf[17];
    snprintf(buf, sizeof(buf), "%-16s", text);
    lcd.print(buf);
}

// Convenience: set both rows at once.
static void lcd_print(const char *row0, const char *row1)
{
    lcd_row(0, row0);
    lcd_row(1, row1);
}

// ---------------------------------------------------------------------------
// Flight display
// ---------------------------------------------------------------------------

// Display one flight on the 16x2 LCD (single-page, 10 s refresh).
//
// Row 0: <flight#> <ORIG-DEST>      e.g. "BA0019  LHR-JFK "
// Row 1: <alt>ft <airline> <idx>    e.g. "35000ft BAW  1/5"
//
// Airline shown as the 3-char ICAO code (icao_airline field) — the full airline
// name database (airlines.cpp) is excluded from this build because it carries
// LVGL image data.  The flight number prefix already encodes the IATA code.
void display_flight_lcd(std::list<flight_info>::const_iterator flight_it)
{
    const flight_info &f = *flight_it;
    log_i("%s", f.toString().c_str());

    // --- Row 0: flight number + route ---
    // Layout: left-justify flight# (up to 7 chars), then "ORIG-DEST" right-aligned.
    // Total budget: 16 chars.
    char row0[17];
    {
        // Origin and destination (3-char IATA each, may be empty)
        char route[8] = "";
        if (f.iata_origin_airport.length() || f.iata_destination_airport.length())
            snprintf(route, sizeof(route), "%s-%s",
                     f.iata_origin_airport.c_str(),
                     f.iata_destination_airport.c_str());

        // flight# truncated to 7 chars so "ORIG-DEST" (7 chars) fits on the right
        snprintf(row0, sizeof(row0), "%-7.7s %-7.7s",
                 f.flight.isEmpty() ? f.call_sign.c_str() : f.flight.c_str(),
                 route);
    }

    // --- Row 1: altitude + ICAO airline code + index ---
    char row1[17];
    {
        auto index = (int)(std::distance(flights.cbegin(), flight_it) + 1);
        auto total = (int)flights.size();

        // Altitude: show in ft (imperial default) or m (metric)
        char alt_str[9];
        if (iotWebParamMetric.value())
            snprintf(alt_str, sizeof(alt_str), "%dm", f.altitude_metric());
        else
            snprintf(alt_str, sizeof(alt_str), "%dft", f.altitude);

        // ICAO airline code (3 chars max), fall back to "   " if unknown
        const char *airline_code = f.icao_airline.isEmpty() ? "---" : f.icao_airline.c_str();

        // Index: up to "99/99" = 5 chars
        char idx_str[7];
        snprintf(idx_str, sizeof(idx_str), "%d/%d", index, total);

        // Pack into 16 chars: alt (7, left) | space | airline (3) | idx (5, right)
        //   "35000ft BAW  1/5"   (7+1+3+5 = 16)
        //   "35000ft BAW10/15"   (index can widen to 5 without truncation)
        snprintf(row1, sizeof(row1), "%-7.7s %-3.3s%5.5s", alt_str, airline_code, idx_str);
    }

    lcd_print(row0, row1);

    // Move the servo to point toward this flight
    update_servo(f.latitude, f.longitude);
}

// ---------------------------------------------------------------------------
// Network-state display
// ---------------------------------------------------------------------------

void display_network_state(iotwebconf::NetworkState state)
{
    log_i("Network state: %d", state);
    flight_servo.write(90);  // Centre servo when not displaying flights

    switch (state)
    {
    case iotwebconf::NotConfigured:
        lcd_print("FlightRadar     ", ("Connect: " + String(iotWebConf.getThingName())).c_str());
        break;
    case iotwebconf::ApMode:
        lcd_print("Setup AP mode   ", ("WiFi: " + String(iotWebConf.getThingName())).c_str());
        break;
    case iotwebconf::Connecting:
        lcd_print("FlightRadar v" APP_VERSION "  ", "Connecting...   ");
        break;
    case iotwebconf::OffLine:
        lcd_print("No Internet     ", "Check WiFi      ");
        break;
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Flight fetch + display cycle (mirrors original display_flights() logic)
// ---------------------------------------------------------------------------

void display_flights()
{
    auto now = millis();
    if (now <= next_update)
        return;

    if (it == flights.cend())
    {
        // Time to refresh the flight list from the API
        lcd_print("Updating...     ", "                ");
        log_i("Updating flights");

        String error_message;
        if (!get_flights(iotWebParamLatitude.value(), iotWebParamLongitude.value(),
                         iotWebParamLatitudeRange.value(), iotWebParamLongitudeRange.value(),
                         iotWebParamAirborne.value(), iotWebParamGrounded.value(),
                         iotWebParamGliders.value(), iotWebParamVehicles.value(),
                         flights, error_message))
        {
            log_e("Error getting flights: %s", error_message.c_str());
            char err_row[17];
            snprintf(err_row, sizeof(err_row), "%-16.16s", error_message.c_str());
            lcd_print("API Error:      ", err_row);
            next_update = now + flight_milliseconds_error;
            return;
        }

        log_i("Number of flights: %u", (unsigned)flights.size());

        if (flights.empty())
        {
            log_d("No flights in range");
            char time_row[17];
            snprintf(time_row, sizeof(time_row), "%-16.16s", get_localtime("%H:%M %d-%m-%y").c_str());
            lcd_print("No flights near ", time_row);
            flight_servo.write(90);
            next_update = now + flight_milliseconds_noflights;
            return;
        }

        it = flights.cbegin();
    }

    display_flight_lcd(it++);
    next_update = now + flight_milliseconds;
}

// ---------------------------------------------------------------------------
// Web server
// ---------------------------------------------------------------------------

void send_content_gzip(const unsigned char *content, size_t length, const char *mime_type)
{
    server.sendHeader("Content-encoding", "gzip");
    server.setContentLength(length);
    server.send(200, mime_type, "");
    server.sendContent(reinterpret_cast<const char *>(content), length);
}

void handleRoot()
{
    log_v("Handle root");
    if (iotWebConf.handleCaptivePortal())
        return;

    auto tz = lookup_posix_timezone_tz(iotWebParamTimeZone.value());
    if (tz == nullptr)
        tz = "Unknown";

    auto hostname = "esp32-" + WiFi.macAddress() + ".local";
    hostname.replace(":", "");
    hostname.toLowerCase();

    const char *wifi_modes[] = {"NULL", "STA", "AP", "STA+AP"};

    moustache_variable_t substitutions[] = {
        {"AppTitle",      APP_TITLE},
        {"AppVersion",    APP_VERSION},
        {"ThingName",     iotWebConf.getThingName()},
        {"ChipModel",     ESP.getChipModel()},
        {"ChipRevision",  String(ESP.getChipRevision())},
        {"CpuFreqMHz",    String(ESP.getCpuFreqMHz())},
        {"CpuCores",      String(ESP.getChipCores())},
        {"FlashSize",     format_memory(ESP.getFlashChipSize(), 0)},
        {"HeapSize",      format_memory(ESP.getHeapSize())},
        {"Uptime",        String(format_duration(millis() / 1000))},
        {"FreeHeap",      format_memory(ESP.getFreeHeap())},
        {"MaxAllocHeap",  format_memory(ESP.getMaxAllocHeap())},
        {"LocalTime",     get_localtime("%F - %T")},
        {"HostName",      hostname},
        {"MacAddress",    WiFi.macAddress()},
        {"AccessPoint",   WiFi.SSID()},
        {"SignalStrength", String(WiFi.RSSI())},
        {"IpV4",          WiFi.localIP().toString()},
        {"IpV6",          WiFi.localIPv6().toString()},
        {"WifiMode",      wifi_modes[WiFi.getMode()]},
        {"NetworkState.ApMode", String(iotWebConf.getState() == iotwebconf::NetworkState::ApMode)},
        {"NetworkState.OnLine", String(iotWebConf.getState() == iotwebconf::NetworkState::OnLine)},
        {"Location",      iotWebParamLocation.value()},
        {"Lat",           String(iotWebParamLatitude.value())},
        {"Lon",           String(iotWebParamLongitude.value())},
        {"LatLon",        String(iotWebParamLatitude.value()) + ", " + String(iotWebParamLongitude.value())},
        {"LatLongRanges", String(iotWebParamLatitudeRange.value()) + " / " + String(iotWebParamLongitudeRange.value())},
        {"Airborne",      iotWebParamAirborne.value()  ? "Yes" : "No"},
        {"Grounded",      iotWebParamGrounded.value()  ? "Yes" : "No"},
        {"Gliders",       iotWebParamGliders.value()   ? "Yes" : "No"},
        {"Vehicles",      iotWebParamVehicles.value()  ? "Yes" : "No"},
        {"Timezone",      iotWebParamTimeZone.value()},
        {"TZ",            tz},
        {"Units",         iotWebParamMetric.value() ? "Metric" : "Imperial"},
    };

    server.sendHeader("Cache-Control", "no-cache, no-store, must-revalidate");
    server.send(200, "text/html", moustache_render(text_html_index_html, substitutions));
}

void update_runtime_config()
{
    log_v("update_runtime_config");
    auto tz = lookup_posix_timezone_tz(iotWebParamTimeZone.value());
    if (tz != nullptr)
    {
        setenv("TZ", tz, 1);
        tzset();
        log_i("Timezone set to %s (%s)", iotWebParamTimeZone.value(), tz);
    }
    else
        log_e("Timezone %s not found!", iotWebParamTimeZone.value());
}

// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------

void setup()
{
    log_i("CPU Freq = %d MHz", getCpuFrequencyMhz());
    log_i("Starting " APP_TITLE " (LCD build)...");

    // I2C + LCD
    Wire.begin(GPIO_LCD_SDA, GPIO_LCD_SCL);
    lcd.init();
    lcd.backlight();
    lcd_print("FlightRadar     ", "Initialising... ");

    // Servo — attach and centre
    flight_servo.attach(GPIO_SERVO);
    flight_servo.write(90);

    // IotWebConf parameters
    param_group.addItem(&iotWebParamLocation);
    param_group.addItem(&iotWebParamLatitude);
    param_group.addItem(&iotWebParamLongitude);
    param_group.addItem(&iotWebParamLatitudeRange);
    param_group.addItem(&iotWebParamLongitudeRange);
    param_group.addItem(&iotWebParamAirborne);
    param_group.addItem(&iotWebParamGrounded);
    param_group.addItem(&iotWebParamGliders);
    param_group.addItem(&iotWebParamVehicles);
    param_group.addItem(&iotWebParamTimeZone);
    param_group.addItem(&iotWebParamMetric);
    param_group.addItem(&iotWebParamHomeHeading);
    iotWebConf.addParameterGroup(&param_group);

    iotWebConf.getApTimeoutParameter()->visible = true;
    iotWebConf.setWifiConnectionCallback(update_runtime_config);

    iotWebConf.init();

    // Web server routes
    server.on("/", HTTP_GET, handleRoot);
    server.on("/config", []{ iotWebConf.handleConfig(); });
    server.on("/bootstrap.min.css", HTTP_GET, [](){
        server.sendHeader("Cache-Control", "max-age=86400");
        send_content_gzip(binary_html_bootstrap_min_css_gz_start,
                          binary_html_bootstrap_min_css_gz_end - binary_html_bootstrap_min_css_gz_start,
                          "text/css");
    });
    server.onNotFound([]{ iotWebConf.handleNotFound(); });

    // NTP + timezone
    configTime(0, 0, NTP_SERVERS);
    auto tz = lookup_posix_timezone_tz(iotWebParamTimeZone.value());
    if (tz != nullptr)
    {
        setenv("TZ", tz, 1);
        tzset();
        log_i("Timezone set to %s (%s)", iotWebParamTimeZone.value(), tz);
    }
}

void loop()
{
    iotWebConf.doLoop();

    static auto last_network_state = iotwebconf::NetworkState::Boot;
    auto network_state = iotWebConf.getState();

    if (network_state != last_network_state)
    {
        last_network_state = network_state;
        display_network_state(network_state);
    }

    switch (network_state)
    {
    case iotwebconf::NetworkState::OffLine:
        next_update = 0ul;
        break;
    case iotwebconf::NetworkState::OnLine:
        display_flights();
        break;
    default:
        break;
    }

    yield();
}
