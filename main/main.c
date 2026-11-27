#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <dirent.h>
#include <sys/stat.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_http_server.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "esp_wifi.h"
#include "esp_crt_bundle.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "cJSON.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdmmc_cmd.h"
#include "globe_points.h"

#define LCD_H_RES 800
#define LCD_V_RES 480
#define LCD_PCLK_HZ (15 * 1000 * 1000)
#define LCD_DRAW_BUFFER_LINES 64
#define LCD_BOUNCE_BUFFER_LINES 8

#define LCD_GPIO_B0 15
#define LCD_GPIO_B1 7
#define LCD_GPIO_B2 6
#define LCD_GPIO_B3 5
#define LCD_GPIO_B4 4
#define LCD_GPIO_G0 9
#define LCD_GPIO_G1 46
#define LCD_GPIO_G2 3
#define LCD_GPIO_G3 8
#define LCD_GPIO_G4 16
#define LCD_GPIO_G5 1
#define LCD_GPIO_R0 14
#define LCD_GPIO_R1 21
#define LCD_GPIO_R2 47
#define LCD_GPIO_R3 48
#define LCD_GPIO_R4 45
#define LCD_GPIO_DE 41
#define LCD_GPIO_VSYNC 40
#define LCD_GPIO_HSYNC 39
#define LCD_GPIO_PCLK 0
#define LCD_GPIO_BACKLIGHT 2

#define SD_MOUNT_POINT "/sdcard"
#define SD_SPI_HOST SPI2_HOST
#define SD_GPIO_MOSI 11
#define SD_GPIO_MISO 13
#define SD_GPIO_SCLK 12
#define SD_GPIO_CS 10
#define SD_CACHE_DIR SD_MOUNT_POINT "/radar"
#define SD_CATALOG_DIR SD_CACHE_DIR "/catalog"
#define SD_ROUTE_CACHE_PATH SD_CACHE_DIR "/routes.json"
#define SD_AIRCRAFT_SNAPSHOT_PATH SD_CACHE_DIR "/aircraft_latest.json"
#define SD_SATELLITE_SNAPSHOT_PATH SD_CACHE_DIR "/satellites_latest.json"
#define SD_AIRCRAFT_WEEK_PATH SD_CATALOG_DIR "/aircraft_uk_week.json"
#define SD_OPERATORS_PATH SD_CATALOG_DIR "/operators.json"
#define SD_STARLINK_PATH SD_CATALOG_DIR "/starlink.json"
#define SD_STARLINK_TLE_PATH SD_CATALOG_DIR "/tle_starlink.txt"
#define SD_LOGO_DIR SD_CATALOG_DIR "/logos/icao"
#define SD_UI_LOGO_DIR SD_CATALOG_DIR "/logos/ui/icao"
#define SD_LOGO_MANIFEST_PATH SD_CATALOG_DIR "/logos.json"
#define SD_AIRPORTS_PATH SD_CATALOG_DIR "/airports.json"
#define SD_FLAG_DIR SD_CATALOG_DIR "/flags"
#define SD_UI_FLAG_DIR SD_CATALOG_DIR "/flags/ui"
#define LVGL_SD_PREFIX "S:" SD_MOUNT_POINT

#define TOUCH_I2C_PORT 0
#define TOUCH_GPIO_SDA 19
#define TOUCH_GPIO_SCL 20
#define PCA9557_ADDR 0x18
#define PCA9557_REG_OUTPUT 0x01
#define PCA9557_REG_CONFIG 0x03

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define WIFI_MAX_RETRIES 8
#define WIFI_CONNECT_TIMEOUT_MS 20000
#define WIFI_SCAN_MAX_APS 16
#define WIFI_SCAN_OPTIONS_SIZE 4096
#define WEB_PAGE_SIZE 7168
#define MAX_POST_BODY_SIZE 1024
#define POSTCODE_RESPONSE_SIZE 6144
#define SATELLITE_RESPONSE_SIZE (64 * 1024)
#define AIRCRAFT_RESPONSE_SIZE (96 * 1024)
#define FLIGHT_INFO_RESPONSE_SIZE (16 * 1024)
#define STARLINK_TLE_RESPONSE_SIZE (3 * 1024 * 1024)
#define SETUP_AP_SSID "RadarGlobeSetup"
#define SETUP_AP_PASSWORD "12345678"

#define GLOBE_SIZE 360
#define GLOBE_RADIUS 168
#define GLOBE_Q15_SCALE (1.0f / 32767.0f)
#define SATELLITE_MAX_TRACKS 12
#define SATELLITE_TRAIL_POINTS 30
#define STARLINK_MAX_RENDERED 240
#define SATELLITE_POSITION_SECONDS 300
#define SATELLITE_SAMPLE_SECONDS 10
#define SATELLITE_REFRESH_MS (4 * 60 * 1000)
#define ISS_NORAD_ID 25544
#define TIANGONG_NORAD_ID 48274
#define AIRCRAFT_MAX 40
#define AIRCRAFT_REFRESH_MS 15000
#define AIRCRAFT_TRACK_MAX 48
#define AIRCRAFT_TRACK_POINTS 24
#define AIRCRAFT_TRACK_MIN_INTERVAL_US 14000000LL
#define AIRCRAFT_TRACK_MAX_AGE_US (5LL * 60LL * 1000000LL)
#define AIRCRAFT_TRACK_SAVE_INTERVAL_US 120000000LL
#define SD_TRACK_DIR SD_CACHE_DIR "/history/tracks"
#define SD_AIRCRAFT_TRACKS_PATH SD_TRACK_DIR "/aircraft_tracks.json"
#define SATELLITE_TASK_STACK 24576
#define AIRCRAFT_TASK_STACK 12288
#define FLIGHT_INFO_TASK_STACK 8192
#define STARLINK_REFRESH_TASK_STACK 12288
#define STARLINK_REFRESH_INITIAL_DELAY_MS (2 * 60 * 1000)
#define STARLINK_REFRESH_INTERVAL_MS (6LL * 60LL * 60LL * 1000LL)
#define ROUTE_NEGATIVE_CACHE_MAX 16
#define ROUTE_NEGATIVE_CACHE_TTL_US (6LL * 60LL * 60LL * 1000000LL)
#define RADAR_RADIUS 168
#define RADAR_CENTRE (GLOBE_SIZE / 2)
#define TOUCH_SELECT_RADIUS 22
#define RADAR_PING_HOLD_US 1500000LL
#define RADAR_PING_FADE_US 3000000LL
#define RADAR_PING_DURATION_US (RADAR_PING_HOLD_US + RADAR_PING_FADE_US)
#define RADAR_AIRCRAFT_DARK_MIX 24
#define RADAR_SWEEP_TRAIL_DEGREES 24.0f
#define RADAR_SWEEP_ANGLE_STEP 0.5f
#define DETAIL_AUTO_HIDE_MS 15000

#define UI_CANVAS_X 388
#define UI_CANVAS_Y 52
#define UI_TOP_BAR_HEIGHT 44
#define UI_BOTTOM_NAV_Y 420

#define UI_COLOR_BACKGROUND 0x01070C
#define UI_COLOR_PANEL 0x06141C
#define UI_COLOR_PANEL_ALT 0x081B25
#define UI_COLOR_BORDER 0x123A46
#define UI_COLOR_CYAN 0x19E3E6
#define UI_COLOR_CYAN_DIM 0x087783
#define UI_COLOR_GREEN 0x42E66C
#define UI_COLOR_RADAR_GRID 0x4A9F6D
#define UI_COLOR_RADAR_SWEEP 0x96F97B
#define UI_COLOR_AMBER 0xFF991F
#define UI_COLOR_PURPLE 0xB66CFF
#define UI_COLOR_TEXT 0xEAFBFF
#define UI_COLOR_TEXT_SECONDARY 0x94B4BE
#define UI_COLOR_TEXT_MUTED 0x55747E

static const char *TAG = "crowpanel_test";

static const char POSTCODES_IO_CA[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIICnzCCAiWgAwIBAgIQf/MZd5csIkp2FV0TttaF4zAKBggqhkjOPQQDAzBHMQsw\n"
    "CQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEU\n"
    "MBIGA1UEAxMLR1RTIFJvb3QgUjQwHhcNMjMxMjEzMDkwMDAwWhcNMjkwMjIwMTQw\n"
    "MDAwWjA7MQswCQYDVQQGEwJVUzEeMBwGA1UEChMVR29vZ2xlIFRydXN0IFNlcnZp\n"
    "Y2VzMQwwCgYDVQQDEwNXRTEwWTATBgcqhkjOPQIBBggqhkjOPQMBBwNCAARvzTr+\n"
    "Z1dHTCEDhUDCR127WEcPQMFcF4XGGTfn1XzthkubgdnXGhOlCgP4mMTG6J7/EFmP\n"
    "LCaY9eYmJbsPAvpWo4H+MIH7MA4GA1UdDwEB/wQEAwIBhjAdBgNVHSUEFjAUBggr\n"
    "BgEFBQcDAQYIKwYBBQUHAwIwEgYDVR0TAQH/BAgwBgEB/wIBADAdBgNVHQ4EFgQU\n"
    "kHeSNWfE/6jMqeZ72YB5e8yT+TgwHwYDVR0jBBgwFoAUgEzW63T/STaj1dj8tT7F\n"
    "avCUHYwwNAYIKwYBBQUHAQEEKDAmMCQGCCsGAQUFBzAChhhodHRwOi8vaS5wa2ku\n"
    "Z29vZy9yNC5jcnQwKwYDVR0fBCQwIjAgoB6gHIYaaHR0cDovL2MucGtpLmdvb2cv\n"
    "ci9yNC5jcmwwEwYDVR0gBAwwCjAIBgZngQwBAgEwCgYIKoZIzj0EAwMDaAAwZQIx\n"
    "AOcCq1HW90OVznX+0RGU1cxAQXomvtgM8zItPZCuFQ8jSBJSjz5keROv9aYsAm5V\n"
    "sQIwJonMaAFi54mrfhfoFNZEfuNMSQ6/bIBiNLiyoX46FohQvKeIoJ99cx7sUkFN\n"
    "7uJW\n"
    "-----END CERTIFICATE-----\n";

/* N2YO and adsb.lol are validated against the ESP-IDF CA bundle
   (esp_crt_bundle_attach) instead of a pinned intermediate, since a
   pinned intermediate breaks whenever the issuing CA rotates. Both hosts'
   current chains terminate in roots the bundle already trusts.

   flagcdn.com cannot use the bundle: like the old airplanes.live chain, its
   server sends a legacy cross-signed root (self-signed by the now-dropped
   "GlobalSign Root CA") instead of the self-signed GTS Root R4 that
   ESP-IDF's bundle actually carries, so esp_crt_bundle_attach can't build a
   trust path even though the same key is trusted either way. Pinning GTS
   Root R4's self-signed cert directly (valid until 2036, identical key to
   the bundle's copy) verifies the leaf regardless of which chain variant
   the server happens to send. */
static const char GTS_ROOT_R4_CA[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIICCTCCAY6gAwIBAgINAgPlwGjvYxqccpBQUjAKBggqhkjOPQQDAzBHMQswCQYD\n"
    "VQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2VzIExMQzEUMBIG\n"
    "A1UEAxMLR1RTIFJvb3QgUjQwHhcNMTYwNjIyMDAwMDAwWhcNMzYwNjIyMDAwMDAw\n"
    "WjBHMQswCQYDVQQGEwJVUzEiMCAGA1UEChMZR29vZ2xlIFRydXN0IFNlcnZpY2Vz\n"
    "IExMQzEUMBIGA1UEAxMLR1RTIFJvb3QgUjQwdjAQBgcqhkjOPQIBBgUrgQQAIgNi\n"
    "AATzdHOnaItgrkO4NcWBMHtLSZ37wWHO5t5GvWvVYRg1rkDdc/eJkTBa6zzuhXyi\n"
    "QHY7qca4R9gq55KRanPpsXI5nymfopjTX15YhmUPoYRlBtHci8nHc8iMai/lxKvR\n"
    "HYqjQjBAMA4GA1UdDwEB/wQEAwIBhjAPBgNVHRMBAf8EBTADAQH/MB0GA1UdDgQW\n"
    "BBSATNbrdP9JNqPV2Py1PsVq8JQdjDAKBggqhkjOPQQDAwNpADBmAjEA6ED/g94D\n"
    "9J+uHXqnLrmvT/aDHQ4thQEd0dlq7A/Cr8deVl5c1RxYIigL9zC2L7F8AjEA8GE8\n"
    "p/SgguMh1YQdc4acLa/KNJvxn7kjNuK8YAOdgLOaVsjh4rsUecrNIdSUtUlD\n"
    "-----END CERTIFICATE-----\n";

/* celestrak.org (used for the on-device Starlink orbital-element refresh)
   has the same cross-signed-root problem: it sends a legacy cross-signed
   copy of its own root rather than the self-signed one ESP-IDF's bundle
   carries, so esp_crt_bundle_attach can't build a trust path. Pinning the
   self-signed root directly (identical key to the bundle's copy) fixes it
   the same way as GTS_ROOT_R4_CA above. */
static const char SECTIGO_SPA_ROOT_R46_CA[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIFijCCA3KgAwIBAgIQdY39i658BwD6qSWn4cetFDANBgkqhkiG9w0BAQwFADBf\n"
    "MQswCQYDVQQGEwJHQjEYMBYGA1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQD\n"
    "Ey1TZWN0aWdvIFB1YmxpYyBTZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBSNDYw\n"
    "HhcNMjEwMzIyMDAwMDAwWhcNNDYwMzIxMjM1OTU5WjBfMQswCQYDVQQGEwJHQjEY\n"
    "MBYGA1UEChMPU2VjdGlnbyBMaW1pdGVkMTYwNAYDVQQDEy1TZWN0aWdvIFB1Ymxp\n"
    "YyBTZXJ2ZXIgQXV0aGVudGljYXRpb24gUm9vdCBSNDYwggIiMA0GCSqGSIb3DQEB\n"
    "AQUAA4ICDwAwggIKAoICAQCTvtU2UnXYASOgHEdCSe5jtrch/cSV1UgrJnwUUxDa\n"
    "ef0rty2k1Cz66jLdScK5vQ9IPXtamFSvnl0xdE8H/FAh3aTPaE8bEmNtJZlMKpnz\n"
    "SDBh+oF8HqcIStw+KxwfGExxqjWMrfhu6DtK2eWUAtaJhBOqbchPM8xQljeSM9xf\n"
    "iOefVNlI8JhD1mb9nxc4Q8UBUQvX4yMPFF1bFOdLvt30yNoDN9HWOaEhUTCDsG3X\n"
    "ME6WW5HwcCSrv0WBZEMNvSE6Lzzpng3LILVCJ8zab5vuZDCQOc2TZYEhMbUjUDM3\n"
    "IuM47fgxMMxF/mL50V0yeUKH32rMVhlATc6qu/m1dkmU8Sf4kaWD5QazYw6A3OAS\n"
    "VYCmO2a0OYctyPDQ0RTp5A1NDvZdV3LFOxxHVp3i1fuBYYzMTYCQNFu31xR13NgE\n"
    "SJ/AwSiItOkcyqex8Va3e0lMWeUgFaiEAin6OJRpmkkGj80feRQXEgyDet4fsZfu\n"
    "+Zd4KKTIRJLpfSYFplhym3kT2BFfrsU4YjRosoYwjviQYZ4ybPUHNs2iTG7sijbt\n"
    "8uaZFURww3y8nDnAtOFr94MlI1fZEoDlSfB1D++N6xybVCi0ITz8fAr/73trdf+L\n"
    "HaAZBav6+CuBQug4urv7qv094PPK306Xlynt8xhW6aWWrL3DkJiy4Pmi1KZHQ3xt\n"
    "zwIDAQABo0IwQDAdBgNVHQ4EFgQUVnNYZJX5khqwEioEYnmhQBWIIUkwDgYDVR0P\n"
    "AQH/BAQDAgGGMA8GA1UdEwEB/wQFMAMBAf8wDQYJKoZIhvcNAQEMBQADggIBAC9c\n"
    "mTz8Bl6MlC5w6tIyMY208FHVvArzZJ8HXtXBc2hkeqK5Duj5XYUtqDdFqij0lgVQ\n"
    "YKlJfp/imTYpE0RHap1VIDzYm/EDMrraQKFz6oOht0SmDpkBm+S8f74TlH7Kph52\n"
    "gDY9hAaLMyZlbcp+nv4fjFg4exqDsQ+8FxG75gbMY/qB8oFM2gsQa6H61SilzwZA\n"
    "Fv97fRheORKkU55+MkIQpiGRqRxOF3yEvJ+M0ejf5lG5Nkc/kLnHvALcWxxPDkjB\n"
    "JYOcCj+esQMzEhonrPcibCTRAUH4WAP+JWgiH5paPHxsnnVI84HxZmduTILA7rpX\n"
    "DhjvLpr3Etiga+kFpaHpaPi8TD8SHkXoUsCjvxInebnMMTzD9joiFgOgyY9mpFui\n"
    "TdaBJQbpdqQACj7LzTWb4OE4y2BThihCQRxEV+ioratF4yUQvNs+ZUH7G6aXD+u5\n"
    "dHn5HrwdVw1Hr8Mvn4dGp+smWg9WY7ViYG4A++MnESLn/pmPNPW56MORcr3Ywx65\n"
    "LvKRRFHQV80MNNVIIb/bE/FmJUNS0nAiNs2fxBx1IK1jcmMGDw4nztJqDby1ORrp\n"
    "0XZ60Vzk50lJLVU3aPAaOpg+VBeHVOmmJ1CJeyAvP/+/oYtKR5j/K3tJPsMpRmAY\n"
    "QqszKbrAKbkTidOIijlBO8n9pu0f9GBj39ItVQGL\n"
    "-----END CERTIFICATE-----\n";

typedef struct {
    char ssid[33];
    char password[65];
    char postcode[9];
    char n2yo_key[48];
    char aviationstack_key[48];
    int32_t latitude_e6;
    int32_t longitude_e6;
    bool location_valid;
} app_config_t;

typedef struct {
    int32_t latitude_e6;
    int32_t longitude_e6;
    int32_t altitude_m;
} geo_sample_t;

typedef struct {
    int32_t norad_id;
    char name[24];
    bool is_iss;
    bool is_tiangong;
    uint8_t point_count;
    geo_sample_t points[SATELLITE_TRAIL_POINTS];
} satellite_track_t;

typedef enum {
    VIEW_GLOBE,
    VIEW_RADAR,
} view_mode_t;

typedef enum {
    AIRCRAFT_PRIVATE,
    AIRCRAFT_COMMERCIAL,
    AIRCRAFT_MILITARY,
    AIRCRAFT_POLICE,
    AIRCRAFT_AIR_AMBULANCE,
    AIRCRAFT_HELICOPTER,
} aircraft_class_t;

typedef struct {
    char callsign[16];
    char registration[16];
    char type_code[12];
    double latitude;
    double longitude;
    double altitude_m;
    double velocity_ms;
    double heading_deg;
    double distance_km;
    double bearing_deg;
    aircraft_class_t aircraft_class;
    int screen_x;
    int screen_y;
    int64_t glow_until_us;
} aircraft_t;

typedef struct {
    aircraft_t items[AIRCRAFT_MAX];
    uint8_t count;
    bool valid;
} aircraft_list_t;

typedef struct {
    double latitude;
    double longitude;
    double altitude_m;
    double velocity_ms;
    double heading_deg;
    double distance_km;
    double bearing_deg;
    int64_t timestamp_us;
} aircraft_track_point_t;

typedef struct {
    bool valid;
    bool dirty;
    char callsign[16];
    char registration[16];
    char type_code[12];
    aircraft_class_t aircraft_class;
    uint8_t count;
    uint8_t next;
    int64_t last_sample_us;
    aircraft_track_point_t points[AIRCRAFT_TRACK_POINTS];
} aircraft_track_t;

typedef struct {
    bool visible;
    int x;
    int y;
    int32_t norad_id;
    char name[24];
    bool is_iss;
    bool is_tiangong;
    float latitude;
    float longitude;
    float altitude_miles;
    float speed_mph;
} satellite_hit_t;

typedef struct {
    char callsign[16];
    bool priority;
} flight_info_request_t;

typedef struct {
    char departure_code[8];
    char departure_name[64];
    char arrival_code[8];
    char arrival_name[64];
} flight_route_info_t;

typedef struct {
    char prefix[4];
    char name[28];
    uint32_t background;
    uint32_t primary;
    uint32_t secondary;
    uint32_t text;
} airline_theme_t;

typedef struct {
    bool valid;
    char callsign[16];
    flight_route_info_t route;
    char footer[112];
} flight_route_cache_t;

typedef struct {
    bool valid;
    char callsign[16];
    int64_t expires_us;
} flight_route_negative_cache_t;

typedef struct {
    bool valid;
    int32_t norad_id;
    char name[24];
    float inclination_deg;
    float raan_deg;
    float arg_perigee_deg;
    float mean_anomaly_deg;
    float mean_motion_rev_day;
    int64_t epoch_unix;
} starlink_sample_t;

static app_config_t s_config;
static EventGroupHandle_t s_wifi_events;
static httpd_handle_t s_httpd;
static bool s_sta_connected;
static bool s_sta_join_enabled;
static int s_wifi_retry;
static char s_ip_addr[16] = "0.0.0.0";
static SemaphoreHandle_t s_satellite_mutex;
static SemaphoreHandle_t s_starlink_mutex;
static SemaphoreHandle_t s_http_mutex;
static SemaphoreHandle_t s_sd_mutex;
static sdmmc_card_t *s_sd_card;
static bool s_sd_available;
static satellite_track_t s_satellite_tracks[SATELLITE_MAX_TRACKS];
static uint8_t s_satellite_track_count;
static int64_t s_satellite_updated_us;
static int64_t s_n2yo_epoch_utc;
static int64_t s_n2yo_epoch_us;
static int64_t s_iss_pass_start_utc;
static int64_t s_iss_pass_end_utc;
static float s_iss_pass_max_elevation;
static bool s_iss_pass_checked;
static SemaphoreHandle_t s_aircraft_mutex;
static aircraft_list_t s_aircraft;
static int64_t s_aircraft_updated_us;
static aircraft_track_t s_aircraft_tracks[AIRCRAFT_TRACK_MAX];
static int64_t s_aircraft_tracks_saved_us;
static QueueHandle_t s_flight_info_queue;

static i2c_master_bus_handle_t s_i2c_bus;
static esp_lcd_panel_handle_t s_lcd_panel;
static esp_lcd_touch_handle_t s_touch;
static lv_disp_t *s_display;
static lv_indev_drv_t s_touch_driver;
static lv_obj_t *s_wifi_label;
static lv_obj_t *s_globe;
static lv_obj_t *s_radar;
static lv_obj_t *s_home_label;
static lv_obj_t *s_iss_label;
static lv_obj_t *s_tiangong_label;
static lv_obj_t *s_satellite_label;
static lv_obj_t *s_iss_pass_label;
static lv_obj_t *s_aircraft_label;
static lv_obj_t *s_mode_label;
static lv_obj_t *s_title_label;
static lv_obj_t *s_hint_label;
static lv_obj_t *s_home_button;
static lv_obj_t *s_iss_button;
static lv_obj_t *s_tiangong_button;
static lv_obj_t *s_starlink_button;
static lv_obj_t *s_starlink_button_label;
static lv_obj_t *s_trails_button;
static lv_obj_t *s_trails_button_label;
static lv_obj_t *s_minus_button;
static lv_obj_t *s_plus_button;
static lv_obj_t *s_detail_panel;
static lv_obj_t *s_detail_title;
static lv_obj_t *s_detail_subtitle;
static lv_obj_t *s_detail_field_labels[3];
static lv_obj_t *s_detail_field_values[3];
static lv_obj_t *s_detail_route_label;
static lv_obj_t *s_detail_route_kind[2];
static lv_obj_t *s_detail_route_code[2];
static lv_obj_t *s_detail_route_name[2];
static lv_obj_t *s_detail_logo_frame;
static lv_obj_t *s_detail_logo_img;
static lv_obj_t *s_detail_logo_label;
static lv_obj_t *s_detail_route_flag_frame[2];
static lv_obj_t *s_detail_route_flag_img[2];
static lv_obj_t *s_detail_route_flag_label[2];
static lv_obj_t *s_detail_footer;
static lv_timer_t *s_detail_hide_timer;
static lv_obj_t *s_radar_north_label;
static lv_obj_t *s_radar_east_label;
static lv_obj_t *s_radar_south_label;
static lv_obj_t *s_radar_west_label;
static lv_obj_t *s_status_label;
static lv_obj_t *s_object_count_label;
static lv_obj_t *s_update_label;
static lv_obj_t *s_live_dot;
static lv_obj_t *s_live_dot_glow;
static lv_obj_t *s_summary_header_label;
static lv_obj_t *s_globe_tab;
static lv_obj_t *s_radar_tab;
static lv_obj_t *s_wifi_bars[4];
static lv_obj_t *s_wifi_settings_overlay;
static lv_obj_t *s_wifi_network_dropdown;
static lv_obj_t *s_wifi_password_textarea;
static lv_obj_t *s_wifi_postcode_textarea;
static lv_obj_t *s_wifi_keyboard;
static lv_obj_t *s_wifi_keyboard_target;
static lv_obj_t *s_wifi_keyboard_input_panel;
static lv_obj_t *s_wifi_keyboard_input_label;
static lv_obj_t *s_wifi_keyboard_value_label;
static lv_obj_t *s_wifi_scan_status;
static lv_obj_t *s_wifi_scan_button;
static lv_obj_t *s_wifi_save_button;
static lv_obj_t *s_aircraft_plot_labels[6];
static uint8_t s_aircraft_plot_indices[6];
static char s_wifi_scan_ssids[WIFI_SCAN_MAX_APS][33];
static uint8_t s_wifi_scan_count;
static bool s_wifi_scan_running;
static lv_color_t *s_globe_buffer;
static lv_color_t *s_globe_base_buffer;
static lv_color_t *s_radar_buffer;
static float s_globe_yaw = -0.45f;
static float s_globe_pitch = -0.18f;
static float s_globe_zoom = 1.0f;
static double s_radar_range_miles = 20.0;
static float s_radar_sweep;
static view_mode_t s_view_mode = VIEW_GLOBE;
static bool s_globe_dragging;
static bool s_globe_drag_moved;
static lv_point_t s_globe_drag_last;
static lv_point_t s_globe_press_point;
static bool s_multitouch_active;
static float s_pinch_last_distance;
static bool s_dismiss_touch_block;
static bool s_globe_base_dirty = true;
static satellite_hit_t s_satellite_hits[SATELLITE_MAX_TRACKS];
static starlink_sample_t s_starlinks[STARLINK_MAX_RENDERED];
static uint16_t s_starlink_count;
static int s_starlink_catalog_count = -1;
static bool s_starlink_visible;
static bool s_aircraft_trails_visible = true;
static char s_detail_aircraft_callsign[16];
static char s_detail_logo_src[96];
static char s_detail_flag_src[2][96];
static const airline_theme_t *s_detail_airline_theme;
static flight_route_cache_t s_route_cache[12];
static flight_route_negative_cache_t s_route_negative_cache[ROUTE_NEGATIVE_CACHE_MAX];

static void control_button_cb(lv_event_t *event);
static void view_button_cb(lv_event_t *event);
static void satellite_label_cb(lv_event_t *event);
static void aircraft_label_touch_cb(lv_event_t *event);
static void format_integer_grouped(int64_t value, char *output, size_t output_size);
static const airline_theme_t *airline_theme_for_callsign(const char *callsign);
static void apply_detail_theme(const airline_theme_t *theme);
static void update_detail_logo(const char *callsign);
static void update_detail_route_flags(const flight_route_info_t *route);
static void style_glass_panel(lv_obj_t *object, uint32_t background, uint32_t border,
                              int radius);
static void style_nav_button(lv_obj_t *button, bool active);
static void style_starlink_toggle(void);
static void style_trails_toggle(void);
static void status_timer_cb(lv_timer_t *timer);
static void save_config(void);
static void wifi_settings_button_cb(lv_event_t *event);
static void wifi_settings_close_cb(lv_event_t *event);
static void wifi_settings_save_cb(lv_event_t *event);
static void wifi_network_changed_cb(lv_event_t *event);
static void wifi_password_textarea_cb(lv_event_t *event);
static void wifi_postcode_textarea_cb(lv_event_t *event);
static void wifi_keyboard_cb(lv_event_t *event);
static void wifi_keyboard_draw_cb(lv_event_t *event);
static void wifi_scan_button_cb(lv_event_t *event);
static void wifi_scan_task(void *argument);
static void show_wifi_settings(void);
static void show_wifi_keyboard(lv_obj_t *textarea, bool uppercase);
static void dismiss_wifi_keyboard(void);
static void update_wifi_keyboard_preview(void);
static bool normalize_postcode(char *postcode);
static const char *json_string(cJSON *object, const char *name);
static char *sd_cache_read_file(const char *path);
static bool sd_cache_write_json(const char *path, cJSON *root);
static void aircraft_tracks_save_if_due(bool force);
static void queue_flight_info_request(const char *callsign, bool priority);

enum {
    CONTROL_HOME = 0,
    CONTROL_ZOOM_IN = 1,
    CONTROL_ZOOM_OUT = -1,
    CONTROL_ISS = 2,
    CONTROL_TIANGONG = 3,
    CONTROL_STARLINK = 4,
    CONTROL_TRAILS = 5,
};

static void set_aircraft_summary(uint8_t count)
{
    if (!s_aircraft_label) {
        return;
    }
    char status[128];
    snprintf(status, sizeof(status),
             "AIRCRAFT  %u LIVE\nRANGE  %.0f MI\n#42E66C LOCAL TRAFFIC ACTIVE#",
             count, s_radar_range_miles);
    lv_label_set_text(s_aircraft_label, status);
}

static esp_err_t pca9557_write_device(uint8_t reg, uint8_t value)
{
    i2c_master_dev_handle_t device = NULL;
    const i2c_device_config_t device_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PCA9557_ADDR,
        .scl_speed_hz = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_i2c_bus, &device_cfg, &device), TAG,
                        "PCA9557 add failed");
    uint8_t data[] = {reg, value};
    esp_err_t err = i2c_master_transmit(device, data, sizeof(data), 100);
    i2c_master_bus_rm_device(device);
    return err;
}

static esp_err_t touch_reset_v3(void)
{
    ESP_LOGI(TAG, "Applying DIS08070H V3.0 touch reset sequence");
    ESP_RETURN_ON_ERROR(pca9557_write_device(PCA9557_REG_CONFIG, 0xFC), TAG,
                        "PCA9557 output mode failed");
    ESP_RETURN_ON_ERROR(pca9557_write_device(PCA9557_REG_OUTPUT, 0xFC), TAG,
                        "PCA9557 reset low failed");
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_RETURN_ON_ERROR(pca9557_write_device(PCA9557_REG_OUTPUT, 0xFD), TAG,
                        "PCA9557 reset high failed");
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_RETURN_ON_ERROR(pca9557_write_device(PCA9557_REG_CONFIG, 0xFE), TAG,
                        "PCA9557 interrupt input failed");
    return ESP_OK;
}

static esp_err_t display_init(void)
{
    gpio_config_t backlight_cfg = {
        .pin_bit_mask = 1ULL << LCD_GPIO_BACKLIGHT,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&backlight_cfg), TAG, "Backlight GPIO failed");
    gpio_set_level(LCD_GPIO_BACKLIGHT, 0);

    esp_lcd_rgb_panel_config_t panel_cfg = {
        .clk_src = LCD_CLK_SRC_PLL160M,
#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 3, 0)
        .psram_trans_align = 64,
#else
        .dma_burst_size = 64,
#endif
        .data_width = 16,
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
        .in_color_format = LCD_COLOR_FMT_RGB565,
#else
        .bits_per_pixel = 16,
#endif
        .num_fbs = 1,
        .bounce_buffer_size_px = LCD_H_RES * LCD_BOUNCE_BUFFER_LINES,
        .de_gpio_num = LCD_GPIO_DE,
        .pclk_gpio_num = LCD_GPIO_PCLK,
        .vsync_gpio_num = LCD_GPIO_VSYNC,
        .hsync_gpio_num = LCD_GPIO_HSYNC,
        .disp_gpio_num = GPIO_NUM_NC,
        .data_gpio_nums = {
            LCD_GPIO_B0, LCD_GPIO_B1, LCD_GPIO_B2, LCD_GPIO_B3, LCD_GPIO_B4,
            LCD_GPIO_G0, LCD_GPIO_G1, LCD_GPIO_G2, LCD_GPIO_G3, LCD_GPIO_G4,
            LCD_GPIO_G5, LCD_GPIO_R0, LCD_GPIO_R1, LCD_GPIO_R2, LCD_GPIO_R3,
            LCD_GPIO_R4,
        },
        .timings = {
            .pclk_hz = LCD_PCLK_HZ,
            .h_res = LCD_H_RES,
            .v_res = LCD_V_RES,
            .hsync_pulse_width = 48,
            .hsync_back_porch = 40,
            .hsync_front_porch = 40,
            .vsync_pulse_width = 31,
            .vsync_back_porch = 13,
            .vsync_front_porch = 1,
            .flags.pclk_active_neg = true,
        },
        .flags.fb_in_psram = true,
    };
    int bounce_lines[] = {LCD_BOUNCE_BUFFER_LINES, 4, 0};
    esp_err_t err = ESP_ERR_NO_MEM;
    for (size_t i = 0; i < sizeof(bounce_lines) / sizeof(bounce_lines[0]); ++i) {
        panel_cfg.bounce_buffer_size_px = LCD_H_RES * bounce_lines[i];
        err = esp_lcd_new_rgb_panel(&panel_cfg, &s_lcd_panel);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "RGB panel created with %d bounce lines", bounce_lines[i]);
            break;
        }
        ESP_LOGW(TAG, "RGB panel allocation failed with %d bounce lines: %s",
                 bounce_lines[i], esp_err_to_name(err));
    }
    ESP_RETURN_ON_ERROR(err, TAG, "RGB panel creation failed");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_lcd_panel), TAG, "RGB panel init failed");
    return ESP_OK;
}

static esp_err_t touch_init(void)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = TOUCH_I2C_PORT,
        .sda_io_num = TOUCH_GPIO_SDA,
        .scl_io_num = TOUCH_GPIO_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "I2C init failed");
    ESP_RETURN_ON_ERROR(touch_reset_v3(), TAG, "Touch reset failed");

    const esp_lcd_touch_config_t touch_cfg = {
        .x_max = LCD_H_RES,
        .y_max = LCD_V_RES,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
        .levels = {
            .reset = 0,
            .interrupt = 0,
        },
        .flags = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        },
    };
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.scl_speed_hz = 100000;
    esp_lcd_panel_io_handle_t touch_io = NULL;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i2c(s_i2c_bus, &io_cfg, &touch_io), TAG,
                        "GT911 panel IO failed");
    return esp_lcd_touch_new_i2c_gt911(touch_io, &touch_cfg, &s_touch);
}

static inline void globe_set_pixel(int x, int y, lv_color_t color)
{
    if ((unsigned)x >= GLOBE_SIZE || (unsigned)y >= GLOBE_SIZE) {
        return;
    }
    s_globe_buffer[y * GLOBE_SIZE + x] = color;
}

static inline uint8_t aa_coverage(float fraction)
{
    if (fraction < 0.0f) fraction = 0.0f;
    if (fraction > 1.0f) fraction = 1.0f;
    return (uint8_t)lroundf(fraction * 255.0f);
}

static inline void globe_blend_pixel(int x, int y, lv_color_t color, uint8_t coverage)
{
    if ((unsigned)x >= GLOBE_SIZE || (unsigned)y >= GLOBE_SIZE) {
        return;
    }
    lv_color_t *pixel = &s_globe_buffer[y * GLOBE_SIZE + x];
    *pixel = lv_color_mix(color, *pixel, coverage);
}

static inline void radar_blend_pixel(int x, int y, lv_color_t color, uint8_t coverage)
{
    if ((unsigned)x >= GLOBE_SIZE || (unsigned)y >= GLOBE_SIZE) {
        return;
    }
    lv_color_t *pixel = &s_radar_buffer[y * GLOBE_SIZE + x];
    *pixel = lv_color_mix(color, *pixel, coverage);
}

static inline int fast_round_to_int(float value)
{
    return (int)(value + (value >= 0.0f ? 0.5f : -0.5f));
}

static bool project_location(float latitude, float longitude, int *x, int *y)
{
    float lat = latitude * 0.01745329252f;
    float lon = longitude * 0.01745329252f;
    float cos_lat = cosf(lat);
    float point_x = cos_lat * sinf(lon);
    float point_y = sinf(lat);
    float point_z = cos_lat * cosf(lon);
    float sin_yaw = sinf(s_globe_yaw);
    float cos_yaw = cosf(s_globe_yaw);
    float sin_pitch = sinf(s_globe_pitch);
    float cos_pitch = cosf(s_globe_pitch);
    float rotated_x = cos_yaw * point_x + sin_yaw * point_z;
    float z_yaw = -sin_yaw * point_x + cos_yaw * point_z;
    float rotated_y = cos_pitch * point_y - sin_pitch * z_yaw;
    float rotated_z = sin_pitch * point_y + cos_pitch * z_yaw;
    float radius = GLOBE_RADIUS * s_globe_zoom;
    *x = GLOBE_SIZE / 2 + fast_round_to_int(rotated_x * radius);
    *y = GLOBE_SIZE / 2 - fast_round_to_int(rotated_y * radius);
    return rotated_z > 0.0f;
}

static void render_point_layer(const globe_point_q15_t *points, uint16_t count,
                               bool coastline, float sin_yaw, float cos_yaw,
                               float sin_pitch, float cos_pitch)
{
    const float horizon_cutoff = coastline ? 0.12f : 0.18f;
    const float inverse_visible_depth = 1.0f / (1.0f - horizon_cutoff);
    const float radius = GLOBE_RADIUS * s_globe_zoom;
    for (uint16_t i = 0; i < count; ++i) {
        const globe_point_q15_t *point = &points[i];
        float point_x = point->x * GLOBE_Q15_SCALE;
        float point_y = point->y * GLOBE_Q15_SCALE;
        float point_z = point->z * GLOBE_Q15_SCALE;
        float x = cos_yaw * point_x + sin_yaw * point_z;
        float z_yaw = -sin_yaw * point_x + cos_yaw * point_z;
        float y = cos_pitch * point_y - sin_pitch * z_yaw;
        float z = sin_pitch * point_y + cos_pitch * z_yaw;
        if (z <= horizon_cutoff) {
            continue;
        }

        float depth = (z - horizon_cutoff) * inverse_visible_depth;
        int brightness = coastline ? 130 + (int)(125.0f * depth)
                                   : 75 + (int)(125.0f * depth);
        int px = GLOBE_SIZE / 2 + fast_round_to_int(x * radius);
        int py = GLOBE_SIZE / 2 - fast_round_to_int(y * radius);
        lv_color_t color = coastline
            ? lv_color_make(8, brightness, brightness)
            : lv_color_make(5, brightness, brightness);
        globe_set_pixel(px, py, color);
        if (coastline && z > 0.55f) {
            globe_set_pixel(px + 1, py, color);
        } else if (!coastline && z > 0.82f) {
            globe_set_pixel(px + 1, py, color);
        }
    }
}

static void globe_draw_line(int x0, int y0, int x1, int y1, lv_color_t color)
{
    bool steep = abs(y1 - y0) > abs(x1 - x0);
    if (steep) {
        int tmp = x0; x0 = y0; y0 = tmp;
        tmp = x1; x1 = y1; y1 = tmp;
    }
    if (x0 > x1) {
        int tmp = x0; x0 = x1; x1 = tmp;
        tmp = y0; y0 = y1; y1 = tmp;
    }
    float dx = (float)(x1 - x0);
    float dy = (float)(y1 - y0);
    float gradient = dx != 0.0f ? dy / dx : 0.0f;

    float y = (float)y0;
    for (int x = x0; x <= x1; ++x) {
        int y_floor = (int)floorf(y);
        float frac = y - (float)y_floor;
        uint8_t cov_near = aa_coverage(1.0f - frac);
        uint8_t cov_far = aa_coverage(frac);
        if (steep) {
            globe_blend_pixel(y_floor, x, color, cov_near);
            globe_blend_pixel(y_floor + 1, x, color, cov_far);
        } else {
            globe_blend_pixel(x, y_floor, color, cov_near);
            globe_blend_pixel(x, y_floor + 1, color, cov_far);
        }
        y += gradient;
    }
}

static inline void radar_set_pixel(int x, int y, lv_color_t color)
{
    if ((unsigned)x < GLOBE_SIZE && (unsigned)y < GLOBE_SIZE) {
        s_radar_buffer[y * GLOBE_SIZE + x] = color;
    }
}

static void radar_draw_line(int x0, int y0, int x1, int y1, lv_color_t color)
{
    bool steep = abs(y1 - y0) > abs(x1 - x0);
    if (steep) {
        int tmp = x0; x0 = y0; y0 = tmp;
        tmp = x1; x1 = y1; y1 = tmp;
    }
    if (x0 > x1) {
        int tmp = x0; x0 = x1; x1 = tmp;
        tmp = y0; y0 = y1; y1 = tmp;
    }
    float dx = (float)(x1 - x0);
    float dy = (float)(y1 - y0);
    float gradient = dx != 0.0f ? dy / dx : 0.0f;

    float y = (float)y0;
    for (int x = x0; x <= x1; ++x) {
        int y_floor = (int)floorf(y);
        float frac = y - (float)y_floor;
        uint8_t cov_near = aa_coverage(1.0f - frac);
        uint8_t cov_far = aa_coverage(frac);
        if (steep) {
            radar_blend_pixel(y_floor, x, color, cov_near);
            radar_blend_pixel(y_floor + 1, x, color, cov_far);
        } else {
            radar_blend_pixel(x, y_floor, color, cov_near);
            radar_blend_pixel(x, y_floor + 1, color, cov_far);
        }
        y += gradient;
    }
}

static void radar_draw_circle(int centre_x, int centre_y, int radius, lv_color_t color)
{
    if (radius <= 0) {
        return;
    }
    float radius_f = (float)radius;
    int limit = (int)(radius_f * 0.70710678f);
    for (int y = 0; y <= limit; ++y) {
        float x_exact = sqrtf(radius_f * radius_f - (float)(y * y));
        int x_floor = (int)floorf(x_exact);
        float frac = x_exact - (float)x_floor;
        int xs[2] = {x_floor, x_floor + 1};
        uint8_t covs[2] = {aa_coverage(1.0f - frac), aa_coverage(frac)};
        for (int i = 0; i < 2; ++i) {
            int x = xs[i];
            uint8_t cov = covs[i];
            radar_blend_pixel(centre_x + x, centre_y + y, color, cov);
            radar_blend_pixel(centre_x - x, centre_y + y, color, cov);
            radar_blend_pixel(centre_x + x, centre_y - y, color, cov);
            radar_blend_pixel(centre_x - x, centre_y - y, color, cov);
            radar_blend_pixel(centre_x + y, centre_y + x, color, cov);
            radar_blend_pixel(centre_x - y, centre_y + x, color, cov);
            radar_blend_pixel(centre_x + y, centre_y - x, color, cov);
            radar_blend_pixel(centre_x - y, centre_y - x, color, cov);
        }
    }
}

static void globe_draw_circle(int centre_x, int centre_y, int radius, lv_color_t color)
{
    if (radius <= 0) {
        return;
    }
    float radius_f = (float)radius;
    int limit = (int)(radius_f * 0.70710678f);
    for (int y = 0; y <= limit; ++y) {
        float x_exact = sqrtf(radius_f * radius_f - (float)(y * y));
        int x_floor = (int)floorf(x_exact);
        float frac = x_exact - (float)x_floor;
        int xs[2] = {x_floor, x_floor + 1};
        uint8_t covs[2] = {aa_coverage(1.0f - frac), aa_coverage(frac)};
        for (int i = 0; i < 2; ++i) {
            int x = xs[i];
            uint8_t cov = covs[i];
            globe_blend_pixel(centre_x + x, centre_y + y, color, cov);
            globe_blend_pixel(centre_x - x, centre_y + y, color, cov);
            globe_blend_pixel(centre_x + x, centre_y - y, color, cov);
            globe_blend_pixel(centre_x - x, centre_y - y, color, cov);
            globe_blend_pixel(centre_x + y, centre_y + x, color, cov);
            globe_blend_pixel(centre_x - y, centre_y + x, color, cov);
            globe_blend_pixel(centre_x + y, centre_y - x, color, cov);
            globe_blend_pixel(centre_x - y, centre_y - x, color, cov);
        }
    }
}

static void radar_fill_circle(int centre_x, int centre_y, int radius, lv_color_t color)
{
    for (int y = -radius; y <= radius; ++y) {
        int extent = (int)sqrtf((float)(radius * radius - y * y));
        for (int x = -extent; x <= extent; ++x) {
            radar_set_pixel(centre_x + x, centre_y + y, color);
        }
    }
}

static lv_color_t aircraft_color(aircraft_class_t aircraft_class)
{
    switch (aircraft_class) {
        case AIRCRAFT_COMMERCIAL: return lv_color_hex(0x16D8D1);
        case AIRCRAFT_MILITARY: return lv_color_hex(0x42E66C);
        case AIRCRAFT_POLICE: return lv_color_hex(0x2495FF);
        case AIRCRAFT_AIR_AMBULANCE: return lv_color_hex(0xFF4FA3);
        case AIRCRAFT_HELICOPTER: return lv_color_hex(0xFF8A3D);
        default: return lv_color_hex(0xFFD166);
    }
}

static const char *aircraft_class_name(aircraft_class_t aircraft_class)
{
    switch (aircraft_class) {
        case AIRCRAFT_COMMERCIAL: return "COMMERCIAL";
        case AIRCRAFT_MILITARY: return "MILITARY";
        case AIRCRAFT_POLICE: return "POLICE";
        case AIRCRAFT_AIR_AMBULANCE: return "AIR AMB";
        case AIRCRAFT_HELICOPTER: return "HELICOPTER";
        default: return "PRIVATE";
    }
}

static void radar_draw_sweep_line(float angle_degrees, lv_color_t color)
{
    float radians = angle_degrees * (float)M_PI / 180.0f;
    int x = RADAR_CENTRE + (int)lroundf(sinf(radians) * RADAR_RADIUS);
    int y = RADAR_CENTRE - (int)lroundf(cosf(radians) * RADAR_RADIUS);
    radar_draw_line(RADAR_CENTRE, RADAR_CENTRE, x, y, color);
}

static void radar_draw_sweep_sector(float angle_degrees, lv_color_t sweep,
                                    lv_color_t background)
{
    for (float offset = RADAR_SWEEP_TRAIL_DEGREES;
         offset > 0.0f; offset -= RADAR_SWEEP_ANGLE_STEP) {
        float progress = 1.0f - offset / RADAR_SWEEP_TRAIL_DEGREES;
        float intensity = progress * progress;
        uint8_t mix = (uint8_t)lroundf(4.0f + intensity * 118.0f);
        radar_draw_sweep_line(angle_degrees - offset,
                              lv_color_mix(sweep, background, mix));
    }

    lv_color_t shoulder = lv_color_mix(sweep, background, LV_OPA_70);
    radar_draw_sweep_line(angle_degrees - 0.45f, shoulder);
    radar_draw_sweep_line(angle_degrees, sweep);
    radar_draw_sweep_line(angle_degrees + 0.45f, shoulder);
}

static aircraft_track_t *aircraft_track_for(const aircraft_t *aircraft, int64_t now_us)
{
    aircraft_track_t *oldest = NULL;
    aircraft_track_t *empty = NULL;
    for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
        aircraft_track_t *track = &s_aircraft_tracks[i];
        if (track->valid && strcmp(track->callsign, aircraft->callsign) == 0) {
            return track;
        }
        if (!track->valid && !empty) {
            empty = track;
        }
        if (track->valid &&
            (!oldest || track->last_sample_us < oldest->last_sample_us)) {
            oldest = track;
        }
    }
    aircraft_track_t *track = empty ? empty : oldest;
    if (!track) {
        return NULL;
    }
    memset(track, 0, sizeof(*track));
    track->valid = true;
    track->last_sample_us = now_us;
    strlcpy(track->callsign, aircraft->callsign, sizeof(track->callsign));
    return track;
}

static void aircraft_tracks_update(const aircraft_list_t *list, int64_t now_us)
{
    if (!list) {
        return;
    }
    for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
        aircraft_track_t *track = &s_aircraft_tracks[i];
        if (track->valid &&
            now_us - track->last_sample_us > AIRCRAFT_TRACK_MAX_AGE_US) {
            memset(track, 0, sizeof(*track));
        }
    }
    for (uint8_t i = 0; i < list->count; ++i) {
        const aircraft_t *aircraft = &list->items[i];
        if (!aircraft->callsign[0] || aircraft->latitude == 0.0 ||
            aircraft->longitude == 0.0) {
            continue;
        }
        aircraft_track_t *track = aircraft_track_for(aircraft, now_us);
        if (!track) {
            continue;
        }
        if (track->count > 0 &&
            now_us - track->last_sample_us < AIRCRAFT_TRACK_MIN_INTERVAL_US) {
            continue;
        }
        uint8_t index = track->next;
        aircraft_track_point_t *point = &track->points[index];
        point->latitude = aircraft->latitude;
        point->longitude = aircraft->longitude;
        point->altitude_m = aircraft->altitude_m;
        point->velocity_ms = aircraft->velocity_ms;
        point->heading_deg = aircraft->heading_deg;
        point->distance_km = aircraft->distance_km;
        point->bearing_deg = aircraft->bearing_deg;
        point->timestamp_us = now_us;
        track->next = (uint8_t)((track->next + 1) % AIRCRAFT_TRACK_POINTS);
        if (track->count < AIRCRAFT_TRACK_POINTS) {
            track->count++;
        }
        track->last_sample_us = now_us;
        track->dirty = true;
        strlcpy(track->registration, aircraft->registration, sizeof(track->registration));
        strlcpy(track->type_code, aircraft->type_code, sizeof(track->type_code));
        track->aircraft_class = aircraft->aircraft_class;
    }
}

static bool radar_project_track_point(const aircraft_track_point_t *point,
                                      double range_km, int *x, int *y)
{
    if (!point || point->distance_km < 0.0 || point->distance_km > range_km) {
        return false;
    }
    double fraction = point->distance_km / range_km;
    double bearing = point->bearing_deg * M_PI / 180.0;
    double radius = fraction * RADAR_RADIUS;
    *x = RADAR_CENTRE + (int)lround(sin(bearing) * radius);
    *y = RADAR_CENTRE - (int)lround(cos(bearing) * radius);
    return true;
}

static void radar_draw_aircraft_track(const aircraft_track_t *track,
                                      double range_km, lv_color_t background,
                                      int64_t now_us)
{
    if (!track || !track->valid || track->count < 2) {
        return;
    }
    lv_color_t base = aircraft_color(track->aircraft_class);
    int previous_x = 0;
    int previous_y = 0;
    bool have_previous = false;
    for (uint8_t step = 0; step < track->count; ++step) {
        uint8_t point_index = track->count == AIRCRAFT_TRACK_POINTS
            ? (uint8_t)((track->next + step) % AIRCRAFT_TRACK_POINTS)
            : step;
        const aircraft_track_point_t *point = &track->points[point_index];
        if (now_us - point->timestamp_us > AIRCRAFT_TRACK_MAX_AGE_US) {
            have_previous = false;
            continue;
        }
        int x = 0;
        int y = 0;
        bool visible = radar_project_track_point(point, range_km, &x, &y);
        if (visible && have_previous) {
            uint8_t mix = (uint8_t)(42 + (step * 95) / track->count);
            lv_color_t color = lv_color_mix(base, background, mix);
            radar_draw_line(previous_x, previous_y, x, y, color);
            if (step + 1 == track->count) {
                radar_fill_circle(x, y, 2, color);
            }
        }
        have_previous = visible;
        previous_x = x;
        previous_y = y;
    }
}

static void render_radar(void)
{
    if (!s_radar_buffer || !s_radar) {
        return;
    }
    lv_color_t background = lv_color_hex(UI_COLOR_BACKGROUND);
    lv_color_t grid = lv_color_hex(UI_COLOR_RADAR_GRID);
    lv_color_t minor_grid = lv_color_hex(0x24583F);
    lv_color_t sweep = lv_color_hex(UI_COLOR_RADAR_SWEEP);
    for (int i = 0; i < GLOBE_SIZE * GLOBE_SIZE; ++i) {
        s_radar_buffer[i] = background;
    }

    radar_draw_sweep_sector(s_radar_sweep, sweep, background);

    for (int miles = 5; miles < (int)s_radar_range_miles; miles += 5) {
        int radius = (int)lround((miles / s_radar_range_miles) * RADAR_RADIUS);
        radar_draw_circle(RADAR_CENTRE, RADAR_CENTRE, radius, grid);
    }
    for (int angle = 30; angle < 360; angle += 30) {
        if (angle % 90 == 0) {
            continue;
        }
        float radians = angle * (float)M_PI / 180.0f;
        int x = RADAR_CENTRE + (int)lroundf(sinf(radians) * RADAR_RADIUS);
        int y = RADAR_CENTRE - (int)lroundf(cosf(radians) * RADAR_RADIUS);
        radar_draw_line(RADAR_CENTRE, RADAR_CENTRE, x, y, minor_grid);
    }
    radar_draw_circle(RADAR_CENTRE, RADAR_CENTRE, RADAR_RADIUS, grid);
    radar_draw_circle(RADAR_CENTRE, RADAR_CENTRE, RADAR_RADIUS - 1, grid);
    radar_draw_line(RADAR_CENTRE - RADAR_RADIUS, RADAR_CENTRE,
                    RADAR_CENTRE + RADAR_RADIUS, RADAR_CENTRE, grid);
    radar_draw_line(RADAR_CENTRE, RADAR_CENTRE - RADAR_RADIUS,
                    RADAR_CENTRE, RADAR_CENTRE + RADAR_RADIUS, grid);
    radar_draw_circle(RADAR_CENTRE, RADAR_CENTRE, 8, minor_grid);
    radar_fill_circle(RADAR_CENTRE, RADAR_CENTRE, 4, sweep);

    for (int i = 0; i < 6; ++i) {
        if (s_aircraft_plot_labels[i]) {
            lv_obj_add_flag(s_aircraft_plot_labels[i], LV_OBJ_FLAG_HIDDEN);
        }
        s_aircraft_plot_indices[i] = UINT8_MAX;
    }
    uint8_t label_index = 0;
    if (s_aircraft_mutex && xSemaphoreTake(s_aircraft_mutex, 0) == pdTRUE) {
        double range_km = s_radar_range_miles * 1.609344;
        int64_t now = esp_timer_get_time();
        if (s_aircraft_trails_visible) {
            for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
                radar_draw_aircraft_track(
                    &s_aircraft_tracks[i], range_km, background, now);
            }
        }
        for (uint8_t i = 0; i < s_aircraft.count; ++i) {
            aircraft_t *aircraft = &s_aircraft.items[i];
            double fraction = aircraft->distance_km / range_km;
            if (fraction > 1.0) {
                aircraft->screen_x = -100;
                aircraft->screen_y = -100;
                continue;
            }
            double bearing = aircraft->bearing_deg * M_PI / 180.0;
            double radius = fraction * RADAR_RADIUS;
            aircraft->screen_x = RADAR_CENTRE + (int)lround(sin(bearing) * radius);
            aircraft->screen_y = RADAR_CENTRE - (int)lround(cos(bearing) * radius);
            lv_color_t full_color = aircraft_color(aircraft->aircraft_class);
            int64_t remaining_us = aircraft->glow_until_us - now;
            float fade = remaining_us > RADAR_PING_FADE_US
                ? 1.0f
                : (remaining_us > 0
                    ? (float)remaining_us / (float)RADAR_PING_FADE_US
                    : 0.0f);
            if (fade > 1.0f) fade = 1.0f;
            fade = fade * fade * (3.0f - 2.0f * fade);
            uint8_t brightness = (uint8_t)lroundf(
                RADAR_AIRCRAFT_DARK_MIX +
                (255 - RADAR_AIRCRAFT_DARK_MIX) * fade);
            lv_color_t color = lv_color_mix(full_color, background, brightness);
            if (remaining_us > 0) {
                uint8_t outer_mix = (uint8_t)lroundf(12.0f + 55.0f * fade);
                uint8_t inner_mix = (uint8_t)lroundf(18.0f + 105.0f * fade);
                lv_color_t outer_glow =
                    lv_color_mix(full_color, background, outer_mix);
                lv_color_t inner_glow =
                    lv_color_mix(full_color, background, inner_mix);
                radar_draw_circle(aircraft->screen_x, aircraft->screen_y, 11, outer_glow);
                radar_draw_circle(aircraft->screen_x, aircraft->screen_y, 8, inner_glow);
            }
            radar_fill_circle(aircraft->screen_x, aircraft->screen_y, 4, color);
            if (aircraft->heading_deg >= 0.0) {
                double heading = aircraft->heading_deg * M_PI / 180.0;
                int length = 9;
                if (aircraft->velocity_ms >= 0.0) {
                    double speed_mph = aircraft->velocity_ms * 2.23694;
                    length = 8 + (int)lround(speed_mph / 18.0);
                    if (length < 8) length = 8;
                    if (length > 38) length = 38;
                }
                int nose_x = aircraft->screen_x + (int)lround(sin(heading) * length);
                int nose_y = aircraft->screen_y - (int)lround(cos(heading) * length);
                radar_draw_line(aircraft->screen_x, aircraft->screen_y,
                                nose_x, nose_y, color);
                if (length >= 18) {
                    double left = heading - 0.45;
                    double right = heading + 0.45;
                    int wing = length >= 30 ? 8 : 6;
                    radar_draw_line(
                        nose_x, nose_y,
                        nose_x - (int)lround(sin(left) * wing),
                        nose_y + (int)lround(cos(left) * wing), color);
                    radar_draw_line(
                        nose_x, nose_y,
                        nose_x - (int)lround(sin(right) * wing),
                        nose_y + (int)lround(cos(right) * wing), color);
                }
            }
            if (s_view_mode == VIEW_RADAR && label_index < 6 &&
                s_aircraft_plot_labels[label_index]) {
                uint8_t slot = label_index++;
                lv_obj_t *label = s_aircraft_plot_labels[slot];
                s_aircraft_plot_indices[slot] = i;
                char text[64];
                if (aircraft->altitude_m >= 0.0) {
                    char altitude[24];
                    format_integer_grouped(
                        (int64_t)llround(aircraft->altitude_m * 3.28084),
                        altitude, sizeof(altitude));
                    snprintf(text, sizeof(text), "%s\n%s FT  %.1f MI",
                             aircraft->callsign, altitude,
                             aircraft->distance_km * 0.621371);
                } else {
                    snprintf(text, sizeof(text), "%s\n%.1f MI",
                             aircraft->callsign,
                             aircraft->distance_km * 0.621371);
                }
                if (strcmp(lv_label_get_text(label), text) != 0) {
                    lv_label_set_text(label, text);
                }
                int label_x = UI_CANVAS_X + aircraft->screen_x +
                              (aircraft->screen_x > RADAR_CENTRE ? 9 : -105);
                int label_y = UI_CANVAS_Y + aircraft->screen_y - 13;
                if (label_x < 326) label_x = 326;
                if (label_x > 628) label_x = 628;
                if (label_y < 52) label_y = 52;
                if (label_y > 370) label_y = 370;
                lv_obj_set_pos(label, label_x, label_y);
                lv_obj_set_style_text_color(label, color, 0);
                lv_obj_clear_flag(label, LV_OBJ_FLAG_HIDDEN);
            }
        }
        xSemaphoreGive(s_aircraft_mutex);
    }
    lv_obj_invalidate(s_radar);
}

static void update_radar_pings(float previous_sweep, float current_sweep)
{
    if (!s_aircraft_mutex || xSemaphoreTake(s_aircraft_mutex, 0) != pdTRUE) {
        return;
    }
    int64_t glow_until = esp_timer_get_time() + RADAR_PING_DURATION_US;
    for (uint8_t i = 0; i < s_aircraft.count; ++i) {
        float bearing = (float)s_aircraft.items[i].bearing_deg;
        bool crossed = previous_sweep <= current_sweep
            ? bearing > previous_sweep && bearing <= current_sweep
            : bearing > previous_sweep || bearing <= current_sweep;
        if (crossed) {
            s_aircraft.items[i].glow_until_us = glow_until;
        }
    }
    xSemaphoreGive(s_aircraft_mutex);
}

static void render_satellite_marker(int x, int y, bool is_iss, bool is_tiangong)
{
    lv_color_t color = is_iss
        ? lv_color_hex(0xFFD166)
        : is_tiangong ? lv_color_hex(UI_COLOR_PURPLE) : lv_color_hex(0xFF4FA3);
    int radius = (is_iss || is_tiangong) ? 5 : 3;
    for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
            int distance = dx * dx + dy * dy;
            if (distance <= radius * radius && distance >= (radius - 2) * (radius - 2)) {
                globe_set_pixel(x + dx, y + dy, color);
            }
        }
    }
    globe_set_pixel(x, y, lv_color_white());
}

/* Days since 1970-01-01 for a proleptic-Gregorian civil date (Howard
 * Hinnant's days_from_civil algorithm) -- used to turn TLE/OMM epochs into
 * real Unix time so orbits propagate from their actual epoch instead of
 * from device boot time. */
static int64_t days_from_civil(int64_t y, unsigned m, unsigned d)
{
    y -= m <= 2;
    int64_t era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? (unsigned)-3 : 9)) + 2) / 5 + d - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

/* TLE epoch: 2-digit year (57-99 => 1957-1999, 00-56 => 2000-2056) plus a
 * 1-based fractional day-of-year. */
static int64_t tle_epoch_to_unix(int year2, double day_of_year)
{
    int year = (year2 < 57) ? (2000 + year2) : (1900 + year2);
    int64_t days_jan1 = days_from_civil(year, 1, 1);
    double total_days = (double)days_jan1 + (day_of_year - 1.0);
    return (int64_t)llround(total_days * 86400.0);
}

/* Celestrak OMM JSON epoch: "YYYY-MM-DDTHH:MM:SS.ffffff", implicitly UTC. */
static int64_t iso_epoch_to_unix(const char *iso)
{
    int y = 0, mo = 0, d = 0, h = 0, mi = 0;
    double s = 0.0;
    if (!iso || sscanf(iso, "%d-%d-%dT%d:%d:%lf", &y, &mo, &d, &h, &mi, &s) < 6) {
        return 0;
    }
    int64_t days = days_from_civil(y, (unsigned)mo, (unsigned)d);
    double seconds = (double)days * 86400.0 + h * 3600.0 + mi * 60.0 + s;
    return (int64_t)llround(seconds);
}

/* TLEs go stale fast (Starlink stationkeeps and deorbits constantly); past
 * this many days since epoch the propagated position is no longer
 * meaningful, so the satellite is treated as invalid rather than plotted
 * somewhere misleading. */
#define STARLINK_MAX_EPOCH_AGE_DAYS 21.0

static bool starlink_project_position(const starlink_sample_t *sample, int64_t now_unix,
                                      int *x, int *y)
{
    if (!sample || !sample->valid || sample->mean_motion_rev_day <= 0.0f ||
        sample->epoch_unix <= 0) {
        return false;
    }
    double elapsed_days = (double)(now_unix - sample->epoch_unix) / 86400.0;
    if (fabs(elapsed_days) > STARLINK_MAX_EPOCH_AGE_DAYS) {
        return false;
    }
    double mean_anomaly = (sample->mean_anomaly_deg +
                           sample->mean_motion_rev_day * 360.0 * elapsed_days) *
                          M_PI / 180.0;
    double arg_perigee = sample->arg_perigee_deg * M_PI / 180.0;
    double inclination = sample->inclination_deg * M_PI / 180.0;
    double raan = sample->raan_deg * M_PI / 180.0;
    double argument_latitude = mean_anomaly + arg_perigee;
    double latitude = asin(sin(inclination) * sin(argument_latitude));
    double longitude = raan +
        atan2(cos(inclination) * sin(argument_latitude), cos(argument_latitude)) -
        elapsed_days * 2.0 * M_PI;
    while (longitude > M_PI) longitude -= 2.0 * M_PI;
    while (longitude < -M_PI) longitude += 2.0 * M_PI;
    return project_location((float)(latitude * 180.0 / M_PI),
                            (float)(longitude * 180.0 / M_PI), x, y);
}

/* SNTP (UDP/123) is blocked on some networks, so time(NULL) can never sync
 * there and would leave Starlink permanently unable to render (age check
 * always rejects). N2YO's API already hands back a wall-clock timestamp
 * with every satellite-position request (over HTTPS, which works even when
 * NTP doesn't) -- satellite_task anchors that against esp_timer_get_time()
 * in s_n2yo_epoch_utc/s_n2yo_epoch_us for exactly this purpose (see
 * update_iss_pass_countdown). Reuse that anchor as a fallback so Starlink
 * still gets a real clock on those networks. */
static int64_t starlink_current_unix_time(void)
{
    time_t now = time(NULL);
    if (now > 1700000000) {
        return (int64_t)now;
    }
    if (!s_satellite_mutex || xSemaphoreTake(s_satellite_mutex, 0) != pdTRUE) {
        return 0;
    }
    int64_t epoch_utc = s_n2yo_epoch_utc;
    int64_t epoch_us = s_n2yo_epoch_us;
    xSemaphoreGive(s_satellite_mutex);
    if (epoch_utc <= 0) {
        return 0;
    }
    return epoch_utc + (esp_timer_get_time() - epoch_us) / 1000000;
}

static void render_starlink_layer(void)
{
    if (!s_starlink_visible || s_starlink_count == 0) {
        return;
    }
    if (!s_starlink_mutex || xSemaphoreTake(s_starlink_mutex, 0) != pdTRUE) {
        return;
    }
    int64_t now_unix = starlink_current_unix_time();
    if (now_unix <= 0) {
        xSemaphoreGive(s_starlink_mutex);
        return;
    }
    static int64_t s_last_diag_us = 0;
    int64_t now_us = esp_timer_get_time();
    bool diag = (now_us - s_last_diag_us) > 5000000;
    if (diag) {
        s_last_diag_us = now_us;
        ESP_LOGI(TAG, "STARLINK-DIAG now_unix=%lld count=%u", (long long)now_unix, s_starlink_count);
    }
    lv_color_t core = lv_color_hex(0xFFE36E);
    lv_color_t halo = lv_color_hex(0x8C3DFF);
    lv_color_t outer = lv_color_hex(0x321A55);
    for (uint16_t i = 0; i < s_starlink_count; ++i) {
        int x = 0;
        int y = 0;
        bool vis = starlink_project_position(&s_starlinks[i], now_unix, &x, &y);
        if (diag && i < 5) {
            const starlink_sample_t *s = &s_starlinks[i];
            ESP_LOGI(TAG, "  [%u] %s incl=%.3f raan=%.3f argp=%.3f ma=%.3f mm=%.5f age_days=%.2f -> x=%d y=%d vis=%d",
                     i, s->name, s->inclination_deg, s->raan_deg, s->arg_perigee_deg,
                     s->mean_anomaly_deg, s->mean_motion_rev_day,
                     (double)(now_unix - s->epoch_unix) / 86400.0, x, y, vis);
        }
        if (vis) {
            globe_set_pixel(x - 2, y, outer);
            globe_set_pixel(x + 2, y, outer);
            globe_set_pixel(x, y - 2, outer);
            globe_set_pixel(x, y + 2, outer);
            globe_set_pixel(x - 1, y - 1, halo);
            globe_set_pixel(x + 1, y - 1, halo);
            globe_set_pixel(x - 1, y + 1, halo);
            globe_set_pixel(x + 1, y + 1, halo);
            globe_set_pixel(x - 1, y, halo);
            globe_set_pixel(x + 1, y, halo);
            globe_set_pixel(x, y - 1, halo);
            globe_set_pixel(x, y + 1, halo);
            globe_set_pixel(x, y, core);
        }
    }
    xSemaphoreGive(s_starlink_mutex);
}

static float satellite_speed_mph(const satellite_track_t *track, int current)
{
    if (!track || track->point_count < 2 || current < 0) {
        return 0.0f;
    }
    int other = current + 1 < track->point_count ? current + 1 : current - 1;
    if (other < 0 || other >= track->point_count) {
        return 0.0f;
    }
    const geo_sample_t *a = &track->points[current];
    const geo_sample_t *b = &track->points[other];
    double lat_a = a->latitude_e6 / 1000000.0 * M_PI / 180.0;
    double lat_b = b->latitude_e6 / 1000000.0 * M_PI / 180.0;
    double delta_lat = lat_b - lat_a;
    double delta_lon =
        (b->longitude_e6 - a->longitude_e6) / 1000000.0 * M_PI / 180.0;
    double haversine = sin(delta_lat / 2.0) * sin(delta_lat / 2.0) +
        cos(lat_a) * cos(lat_b) *
        sin(delta_lon / 2.0) * sin(delta_lon / 2.0);
    if (haversine > 1.0) haversine = 1.0;
    double central_angle = 2.0 * atan2(sqrt(haversine), sqrt(1.0 - haversine));
    double altitude_a = a->altitude_m * 0.000621371;
    double altitude_b = b->altitude_m * 0.000621371;
    double orbital_radius = 3958.7613 + (altitude_a + altitude_b) / 2.0;
    double horizontal_miles = central_angle * orbital_radius;
    double vertical_miles = altitude_b - altitude_a;
    double distance_miles = hypot(horizontal_miles, vertical_miles);
    return (float)(distance_miles * 3600.0 / SATELLITE_SAMPLE_SECONDS);
}

static void render_satellites(void)
{
    memset(s_satellite_hits, 0, sizeof(s_satellite_hits));
    if (s_iss_label) {
        lv_obj_add_flag(s_iss_label, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_tiangong_label) {
        lv_obj_add_flag(s_tiangong_label, LV_OBJ_FLAG_HIDDEN);
    }
    if (!s_satellite_mutex || xSemaphoreTake(s_satellite_mutex, 0) != pdTRUE) {
        return;
    }
    int elapsed_seconds = s_satellite_updated_us
        ? (int)((esp_timer_get_time() - s_satellite_updated_us) / 1000000)
        : 0;
    for (uint8_t track_index = 0; track_index < s_satellite_track_count; ++track_index) {
        satellite_track_t *track = &s_satellite_tracks[track_index];
        lv_color_t trail_color = track->is_iss
            ? lv_color_hex(0xA06A28)
            : track->is_tiangong ? lv_color_hex(0x61399A)
                                 : lv_color_hex(0x6A2459);
        int previous_x = 0;
        int previous_y = 0;
        bool previous_visible = false;
        for (uint8_t i = 0; i < track->point_count; ++i) {
            int x;
            int y;
            bool visible = project_location(
                track->points[i].latitude_e6 / 1000000.0f,
                track->points[i].longitude_e6 / 1000000.0f, &x, &y);
            if (visible && previous_visible &&
                abs(x - previous_x) < 60 && abs(y - previous_y) < 60) {
                globe_draw_line(previous_x, previous_y, x, y, trail_color);
            }
            previous_x = x;
            previous_y = y;
            previous_visible = visible;
        }
        int current = elapsed_seconds / SATELLITE_SAMPLE_SECONDS;
        if (current >= track->point_count) {
            current = track->point_count - 1;
        }
        if (current >= 0 && track->point_count > 0) {
            int x;
            int y;
            float latitude = track->points[current].latitude_e6 / 1000000.0f;
            float longitude = track->points[current].longitude_e6 / 1000000.0f;
            if (project_location(latitude, longitude, &x, &y)) {
                render_satellite_marker(x, y, track->is_iss, track->is_tiangong);
                satellite_hit_t *hit = &s_satellite_hits[track_index];
                hit->visible = true;
                hit->x = x;
                hit->y = y;
                hit->norad_id = track->norad_id;
                hit->is_iss = track->is_iss;
                hit->is_tiangong = track->is_tiangong;
                hit->latitude = latitude;
                hit->longitude = longitude;
                hit->altitude_miles =
                    track->points[current].altitude_m * 0.000621371f;
                hit->speed_mph = satellite_speed_mph(track, current);
                strlcpy(hit->name, track->name, sizeof(hit->name));
                if (track->is_iss && s_iss_label && s_view_mode == VIEW_GLOBE) {
                    lv_obj_clear_flag(s_iss_label, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_set_pos(s_iss_label, UI_CANVAS_X + x + 9,
                                   UI_CANVAS_Y + y - 10);
                } else if (track->is_tiangong && s_tiangong_label &&
                           s_view_mode == VIEW_GLOBE) {
                    lv_obj_clear_flag(s_tiangong_label, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_set_pos(s_tiangong_label, UI_CANVAS_X + x + 9,
                                   UI_CANVAS_Y + y - 10);
                }
            }
        }
    }
    xSemaphoreGive(s_satellite_mutex);
}

static void rebuild_globe_base(void)
{
    if (!s_globe_base_buffer) {
        return;
    }
    const lv_color_t background = lv_color_hex(UI_COLOR_BACKGROUND);
    int radius = (int)lroundf(GLOBE_RADIUS * s_globe_zoom);
    for (int y = 0; y < GLOBE_SIZE; ++y) {
        int dy = y - GLOBE_SIZE / 2;
        for (int x = 0; x < GLOBE_SIZE; ++x) {
            int dx = x - GLOBE_SIZE / 2;
            int distance_sq = dx * dx + dy * dy;
            if (distance_sq <= radius * radius) {
                int light = ((-dx - dy + radius * 2) * 10) / (radius * 4);
                if (light < 0) light = 0;
                if (light > 10) light = 10;
                s_globe_base_buffer[y * GLOBE_SIZE + x] =
                    lv_color_make(3, 16 + light, 24 + light * 2);
            } else {
                s_globe_base_buffer[y * GLOBE_SIZE + x] = background;
            }
        }
    }
    s_globe_base_dirty = false;
}

static void render_globe(void)
{
    if (!s_globe_buffer || !s_globe_base_buffer) {
        return;
    }
    if (s_globe_base_dirty) {
        rebuild_globe_base();
    }
    memcpy(s_globe_buffer, s_globe_base_buffer,
           GLOBE_SIZE * GLOBE_SIZE * sizeof(lv_color_t));
    int radius = (int)lroundf(GLOBE_RADIUS * s_globe_zoom);

    float sin_yaw = sinf(s_globe_yaw);
    float cos_yaw = cosf(s_globe_yaw);
    float sin_pitch = sinf(s_globe_pitch);
    float cos_pitch = cosf(s_globe_pitch);

    render_point_layer(s_globe_land_points, GLOBE_LAND_POINT_COUNT, false,
                       sin_yaw, cos_yaw, sin_pitch, cos_pitch);
    render_point_layer(s_globe_coast_points, GLOBE_COAST_POINT_COUNT, true,
                       sin_yaw, cos_yaw, sin_pitch, cos_pitch);
    if (radius > 2) {
        globe_draw_circle(GLOBE_SIZE / 2, GLOBE_SIZE / 2, radius,
                          lv_color_hex(0x0D8491));
        globe_draw_circle(GLOBE_SIZE / 2, GLOBE_SIZE / 2, radius - 1,
                          lv_color_hex(0x074A58));
    }
    render_satellites();
    render_starlink_layer();

    if (s_config.location_valid) {
        int home_x;
        int home_y;
        bool visible = project_location(
            s_config.latitude_e6 / 1000000.0f,
            s_config.longitude_e6 / 1000000.0f,
            &home_x, &home_y);
        if (visible) {
            lv_color_t orange = lv_color_hex(UI_COLOR_AMBER);
            globe_draw_circle(home_x, home_y, 10, lv_color_hex(0x5A2D08));
            globe_draw_circle(home_x, home_y, 7, lv_color_hex(0xB85D0D));
            for (int dy = -4; dy <= 4; ++dy) {
                for (int dx = -4; dx <= 4; ++dx) {
                    if (dx * dx + dy * dy <= 16) {
                        globe_set_pixel(home_x + dx, home_y + dy, orange);
                    }
                }
            }
            globe_set_pixel(home_x, home_y, lv_color_white());
            globe_draw_line(home_x + 5, home_y, home_x + 14, home_y, orange);
            if (s_home_label && s_view_mode == VIEW_GLOBE) {
                lv_obj_clear_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
                lv_obj_set_pos(s_home_label, UI_CANVAS_X + home_x + 16,
                               UI_CANVAS_Y + home_y - 12);
            } else if (s_home_label) {
                lv_obj_add_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
            }
        } else if (s_home_label) {
            lv_obj_add_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
        }
    } else if (s_home_label) {
        lv_obj_add_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
    }
    lv_obj_invalidate(s_globe);
}

static void format_integer_grouped(int64_t value, char *output, size_t output_size)
{
    char digits[32];
    snprintf(digits, sizeof(digits), "%" PRId64, value);
    size_t source_length = strlen(digits);
    bool negative = digits[0] == '-';
    size_t digit_count = source_length - (negative ? 1 : 0);
    size_t commas = digit_count > 0 ? (digit_count - 1) / 3 : 0;
    if (source_length + commas + 1 > output_size) {
        strlcpy(output, digits, output_size);
        return;
    }
    size_t source = 0;
    size_t destination = 0;
    if (negative) {
        output[destination++] = digits[source++];
    }
    for (size_t remaining = digit_count; remaining > 0; --remaining) {
        output[destination++] = digits[source++];
        if (remaining > 1 && (remaining - 1) % 3 == 0) {
            output[destination++] = ',';
        }
    }
    output[destination] = '\0';
}

#define DETAIL_CARD_SLIDE_PX 14
#define DETAIL_CARD_ANIM_MS 190

static void obj_opa_anim_cb(void *obj, int32_t value)
{
    lv_obj_set_style_opa((lv_obj_t *)obj, (lv_opa_t)value, 0);
}

static void detail_card_y_anim_cb(void *obj, int32_t value)
{
    lv_obj_set_y((lv_obj_t *)obj, value);
}

static void detail_card_hide_ready_cb(lv_anim_t *anim)
{
    lv_obj_add_flag((lv_obj_t *)anim->var, LV_OBJ_FLAG_HIDDEN);
}

/* Called once by each detail-card presenter after it has finished setting
 * the panel's final position/size and content, so the slide distance is
 * always measured from wherever that specific card type ends up resting. */
static void present_detail_card(void)
{
    if (!s_detail_panel) {
        return;
    }
    lv_obj_move_foreground(s_detail_panel);
    int final_y = lv_obj_get_y(s_detail_panel);
    lv_obj_set_style_opa(s_detail_panel, LV_OPA_TRANSP, 0);
    lv_obj_set_y(s_detail_panel, final_y - DETAIL_CARD_SLIDE_PX);
    lv_obj_clear_flag(s_detail_panel, LV_OBJ_FLAG_HIDDEN);

    lv_anim_t opa_anim;
    lv_anim_init(&opa_anim);
    lv_anim_set_var(&opa_anim, s_detail_panel);
    lv_anim_set_values(&opa_anim, LV_OPA_TRANSP, LV_OPA_COVER);
    lv_anim_set_exec_cb(&opa_anim, obj_opa_anim_cb);
    lv_anim_set_time(&opa_anim, DETAIL_CARD_ANIM_MS);
    lv_anim_set_path_cb(&opa_anim, lv_anim_path_ease_out);
    lv_anim_start(&opa_anim);

    lv_anim_t y_anim;
    lv_anim_init(&y_anim);
    lv_anim_set_var(&y_anim, s_detail_panel);
    lv_anim_set_values(&y_anim, final_y - DETAIL_CARD_SLIDE_PX, final_y);
    lv_anim_set_exec_cb(&y_anim, detail_card_y_anim_cb);
    lv_anim_set_time(&y_anim, DETAIL_CARD_ANIM_MS);
    lv_anim_set_path_cb(&y_anim, lv_anim_path_ease_out);
    lv_anim_start(&y_anim);
}

static void hide_detail_card(void)
{
    if (s_detail_panel && !lv_obj_has_flag(s_detail_panel, LV_OBJ_FLAG_HIDDEN)) {
        lv_anim_t anim;
        lv_anim_init(&anim);
        lv_anim_set_var(&anim, s_detail_panel);
        lv_anim_set_values(&anim, lv_obj_get_style_opa(s_detail_panel, 0), LV_OPA_TRANSP);
        lv_anim_set_exec_cb(&anim, obj_opa_anim_cb);
        lv_anim_set_ready_cb(&anim, detail_card_hide_ready_cb);
        lv_anim_set_time(&anim, DETAIL_CARD_ANIM_MS);
        lv_anim_set_path_cb(&anim, lv_anim_path_ease_in);
        lv_anim_start(&anim);
    }
    if (s_detail_logo_frame) {
        lv_obj_add_flag(s_detail_logo_frame, LV_OBJ_FLAG_HIDDEN);
    }
    for (int i = 0; i < 2; ++i) {
        if (s_detail_route_flag_frame[i]) {
            lv_obj_add_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    s_detail_aircraft_callsign[0] = '\0';
    if (s_detail_hide_timer) {
        lv_timer_pause(s_detail_hide_timer);
    }
}

static void detail_hide_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    hide_detail_card();
}

static void show_detail_card(const char *title, const char *subtitle,
                             const char *label_1, const char *value_1,
                             const char *label_2, const char *value_2,
                             const char *label_3, const char *value_3)
{
    if (!s_detail_panel || !s_detail_title || !s_detail_subtitle) {
        return;
    }
    s_detail_airline_theme = NULL;
    apply_detail_theme(NULL);
    const char *labels[] = {label_1, label_2, label_3};
    const char *values[] = {value_1, value_2, value_3};
    lv_label_set_text(s_detail_title, title);
    lv_label_set_text(s_detail_subtitle, subtitle);
    for (int i = 0; i < 3; ++i) {
        lv_label_set_text(s_detail_field_labels[i], labels[i]);
        lv_label_set_text(s_detail_field_values[i], values[i]);
    }
    lv_obj_set_pos(s_detail_panel, 140, 126);
    lv_obj_set_size(s_detail_panel, 520, 202);
    lv_obj_add_flag(s_detail_route_label, LV_OBJ_FLAG_HIDDEN);
    if (s_detail_logo_frame) {
        lv_obj_add_flag(s_detail_logo_frame, LV_OBJ_FLAG_HIDDEN);
    }
    for (int i = 0; i < 2; ++i) {
        lv_obj_add_flag(s_detail_route_kind[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_detail_route_code[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_detail_route_name[i], LV_OBJ_FLAG_HIDDEN);
        if (s_detail_route_flag_frame[i]) {
            lv_obj_add_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    lv_obj_set_y(s_detail_footer, 166);
    lv_label_set_text(s_detail_footer, "TAP TO CLOSE  |  AUTO CLOSE 15 SEC");
    if (s_detail_hide_timer) {
        lv_timer_reset(s_detail_hide_timer);
        lv_timer_resume(s_detail_hide_timer);
    }
}

static void detail_panel_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_CLICKED) {
        hide_detail_card();
    }
}

static const char *infer_satellite_purpose(const satellite_hit_t *hit)
{
    if (hit->is_iss || hit->is_tiangong) {
        return "CREWED SPACE STATION";
    }

    char name[sizeof(hit->name)] = {0};
    for (size_t i = 0; i + 1 < sizeof(name) && hit->name[i]; ++i) {
        name[i] = (char)toupper((unsigned char)hit->name[i]);
    }
    if (strstr(name, "DEB")) {
        return "ORBITAL DEBRIS";
    }
    if (strstr(name, "R/B") || strstr(name, "ROCKET")) {
        return "ROCKET BODY";
    }
    if (strstr(name, "NOAA") || strstr(name, "METEOR") ||
        strstr(name, "METOP") || strstr(name, "GOES") ||
        strstr(name, "SUOMI")) {
        return "WEATHER";
    }
    if (strstr(name, "LANDSAT") || strstr(name, "SENTINEL") ||
        strstr(name, "TERRA") || strstr(name, "AQUA") ||
        strstr(name, "NISAR")) {
        return "EARTH OBSERVATION";
    }
    if (strstr(name, "NAVSTAR") || strstr(name, "GPS") ||
        strstr(name, "GLONASS") || strstr(name, "GALILEO") ||
        strstr(name, "BEIDOU") || strstr(name, "MICHIBIKI") ||
        strstr(name, "QZS")) {
        return "NAVIGATION";
    }
    if (strstr(name, "STARLINK") || strstr(name, "ONEWEB") ||
        strstr(name, "IRIDIUM") || strstr(name, "GLOBALSTAR") ||
        strstr(name, "ORBCOMM") || strstr(name, "INTELSAT") ||
        strstr(name, "EUTELSAT") || strstr(name, "INMARSAT") ||
        strstr(name, "ASIASAT") || strstr(name, "SES ")) {
        return "COMMUNICATIONS";
    }
    if (strstr(name, "OSCAR") || strstr(name, "AMSAT") ||
        strstr(name, "AO-") || strstr(name, "SO-") ||
        strstr(name, "FOX-")) {
        return "AMATEUR RADIO";
    }
    if (strstr(name, "HUBBLE") || strstr(name, "HST") ||
        strstr(name, "JWST") || strstr(name, "SWIFT") ||
        strstr(name, "FERMI")) {
        return "SPACE SCIENCE";
    }
    if (strncmp(name, "USA ", 4) == 0 || strstr(name, "NROL") ||
        strstr(name, "YAOGAN")) {
        return "DEFENCE / GOVERNMENT";
    }
    return "PURPOSE UNKNOWN";
}

static void show_satellite_hit(const satellite_hit_t *hit)
{
    char subtitle[64];
    char norad[24];
    char latitude[24];
    char longitude[24];
    char altitude[32];
    char speed[32];
    char grouped_altitude[24];
    char grouped_speed[24];
    format_integer_grouped(hit->norad_id, norad, sizeof(norad));
    snprintf(subtitle, sizeof(subtitle), "%s  /  NORAD %s",
             infer_satellite_purpose(hit), norad);
    snprintf(latitude, sizeof(latitude), "%.2f DEG", hit->latitude);
    snprintf(longitude, sizeof(longitude), "%.2f DEG", hit->longitude);
    format_integer_grouped((int64_t)llround(hit->altitude_miles),
                           grouped_altitude, sizeof(grouped_altitude));
    snprintf(altitude, sizeof(altitude), "%s MI", grouped_altitude);
    format_integer_grouped((int64_t)llround(hit->speed_mph),
                           grouped_speed, sizeof(grouped_speed));
    snprintf(speed, sizeof(speed), "%s MPH", grouped_speed);
    char position[56];
    snprintf(position, sizeof(position), "%s / %s", latitude, longitude);
    show_detail_card(hit->is_iss ? "ISS"
                                 : hit->is_tiangong ? "TIANGONG" : hit->name,
                     subtitle,
                     "POSITION", position,
                     "ALTITUDE", altitude,
                     "ORBIT SPEED", speed);
    present_detail_card();
}

static void show_satellite_by_norad(int32_t norad_id)
{
    for (int i = 0; i < SATELLITE_MAX_TRACKS; ++i) {
        if (s_satellite_hits[i].visible && s_satellite_hits[i].norad_id == norad_id) {
            show_satellite_hit(&s_satellite_hits[i]);
            return;
        }
    }
}

static void show_satellite_at(int canvas_x, int canvas_y)
{
    int best = -1;
    int best_distance = TOUCH_SELECT_RADIUS * TOUCH_SELECT_RADIUS;
    for (int i = 0; i < SATELLITE_MAX_TRACKS; ++i) {
        if (!s_satellite_hits[i].visible) {
            continue;
        }
        int dx = canvas_x - s_satellite_hits[i].x;
        int dy = canvas_y - s_satellite_hits[i].y;
        int distance = dx * dx + dy * dy;
        if (distance <= best_distance) {
            best = i;
            best_distance = distance;
        }
    }
    if (best >= 0) {
        show_satellite_hit(&s_satellite_hits[best]);
    }
}

static void satellite_label_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    show_satellite_by_norad((int32_t)(intptr_t)lv_event_get_user_data(event));
}

static void show_aircraft_detail(uint8_t aircraft_index)
{
    if (!s_aircraft_mutex ||
        xSemaphoreTake(s_aircraft_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }
    aircraft_t selected = {0};
    bool found = aircraft_index < s_aircraft.count;
    if (found) {
        selected = s_aircraft.items[aircraft_index];
    }
    xSemaphoreGive(s_aircraft_mutex);
    if (!found) {
        return;
    }

    char subtitle[64];
    char altitude[32] = "UNKNOWN";
    char speed[32] = "UNKNOWN";
    char distance[24];
    const airline_theme_t *theme = airline_theme_for_callsign(selected.callsign);
    if (selected.altitude_m >= 0.0) {
        char grouped[24];
        format_integer_grouped((int64_t)llround(selected.altitude_m * 3.28084),
                               grouped, sizeof(grouped));
        snprintf(altitude, sizeof(altitude), "%s FT", grouped);
    }
    if (selected.velocity_ms >= 0.0) {
        char grouped[24];
        format_integer_grouped((int64_t)llround(selected.velocity_ms * 2.23694),
                               grouped, sizeof(grouped));
        snprintf(speed, sizeof(speed), "%s MPH", grouped);
    }
    snprintf(distance, sizeof(distance), "%.1f MI",
             selected.distance_km * 0.621371);
    const char *type_display = strcmp(selected.type_code, "NOID") == 0
        ? "UNKNOWN" : selected.type_code;
    if (theme) {
        snprintf(subtitle, sizeof(subtitle), "%s  /  %s  /  %s",
                 theme->name, type_display,
                 aircraft_class_name(selected.aircraft_class));
    } else {
        snprintf(subtitle, sizeof(subtitle), "%s  /  %s",
                 type_display, aircraft_class_name(selected.aircraft_class));
    }
    strlcpy(s_detail_aircraft_callsign, selected.callsign,
            sizeof(s_detail_aircraft_callsign));
    show_detail_card(selected.callsign, subtitle,
                     "ALTITUDE", altitude,
                     "DISTANCE", distance,
                     "GROUND SPEED", speed);
    s_detail_airline_theme = theme;
    apply_detail_theme(s_detail_airline_theme);
    update_detail_logo(selected.callsign);
    lv_obj_set_pos(s_detail_panel, 140, 100);
    lv_obj_set_size(s_detail_panel, 520, 270);
    lv_obj_clear_flag(s_detail_route_label, LV_OBJ_FLAG_HIDDEN);
    lv_label_set_text(s_detail_route_kind[0], "DEPARTURE");
    lv_label_set_text(s_detail_route_kind[1], "ARRIVAL");
    lv_label_set_text(s_detail_route_code[0], "---");
    lv_label_set_text(s_detail_route_code[1], "---");
    lv_label_set_text(s_detail_route_name[0], "Route loading...");
    lv_label_set_text(s_detail_route_name[1], "Route loading...");
    for (int i = 0; i < 2; ++i) {
        lv_obj_clear_flag(s_detail_route_kind[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_detail_route_code[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_detail_route_name[i], LV_OBJ_FLAG_HIDDEN);
    }
    update_detail_route_flags(NULL);
    lv_obj_set_y(s_detail_footer, 238);
    lv_label_set_text(s_detail_footer,
                      "ROUTE + TIMES LOADING  |  AUTO CLOSE 15 SEC");
    present_detail_card();
    queue_flight_info_request(selected.callsign, true);
}

static void show_aircraft_at(int canvas_x, int canvas_y)
{
    if (!s_aircraft_mutex ||
        xSemaphoreTake(s_aircraft_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }
    int best = -1;
    int best_distance = TOUCH_SELECT_RADIUS * TOUCH_SELECT_RADIUS;
    for (uint8_t i = 0; i < s_aircraft.count; ++i) {
        int dx = canvas_x - s_aircraft.items[i].screen_x;
        int dy = canvas_y - s_aircraft.items[i].screen_y;
        int distance = dx * dx + dy * dy;
        if (distance <= best_distance) {
            best = i;
            best_distance = distance;
        }
    }
    xSemaphoreGive(s_aircraft_mutex);
    if (best >= 0) {
        show_aircraft_detail((uint8_t)best);
    }
}

static void aircraft_label_touch_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    intptr_t slot = (intptr_t)lv_event_get_user_data(event);
    if (slot >= 0 && slot < 6 && s_aircraft_plot_indices[slot] != UINT8_MAX) {
        show_aircraft_detail(s_aircraft_plot_indices[slot]);
    }
}

static void radar_touch_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev) {
        return;
    }
    lv_point_t point;
    lv_indev_get_point(indev, &point);
    show_aircraft_at(point.x - UI_CANVAS_X, point.y - UI_CANVAS_Y);
}

static void globe_touch_cb(lv_event_t *event)
{
    lv_event_code_t code = lv_event_get_code(event);
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev) {
        return;
    }
    lv_point_t point;
    lv_indev_get_point(indev, &point);
    if (code == LV_EVENT_PRESSED) {
        s_globe_dragging = true;
        s_globe_drag_moved = false;
        s_globe_drag_last = point;
        s_globe_press_point = point;
    } else if (code == LV_EVENT_PRESSING && s_globe_dragging) {
        int delta_x = point.x - s_globe_drag_last.x;
        int delta_y = point.y - s_globe_drag_last.y;
        if (abs(point.x - s_globe_press_point.x) > 5 ||
            abs(point.y - s_globe_press_point.y) > 5) {
            s_globe_drag_moved = true;
        }
        s_globe_yaw += delta_x * 0.009f;
        s_globe_pitch += delta_y * 0.009f;
        if (s_globe_pitch > 1.1f) s_globe_pitch = 1.1f;
        if (s_globe_pitch < -1.1f) s_globe_pitch = -1.1f;
        s_globe_drag_last = point;
        lv_obj_invalidate(s_globe);
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        if (code == LV_EVENT_RELEASED && !s_globe_drag_moved &&
            !s_multitouch_active) {
            show_satellite_at(point.x - UI_CANVAS_X, point.y - UI_CANVAS_Y);
        }
        s_globe_dragging = false;
    }
}

static void apply_zoom_step(int direction)
{
    if (s_view_mode == VIEW_GLOBE) {
        s_globe_zoom += direction * 0.15f;
        if (s_globe_zoom < 0.65f) s_globe_zoom = 0.65f;
        if (s_globe_zoom > 1.75f) s_globe_zoom = 1.75f;
        s_globe_base_dirty = true;
        render_globe();
        return;
    }
    static const double ranges[] = {5.0, 10.0, 15.0, 20.0};
    int closest = 0;
    for (int i = 1; i < 4; ++i) {
        if (fabs(ranges[i] - s_radar_range_miles) <
            fabs(ranges[closest] - s_radar_range_miles)) {
            closest = i;
        }
    }
    closest += direction;
    if (closest < 0) closest = 0;
    if (closest > 3) closest = 3;
    s_radar_range_miles = ranges[closest];
    set_aircraft_summary(s_aircraft.count);
    render_radar();
}

static void centre_globe_on(float latitude, float longitude)
{
    s_globe_yaw = -longitude * (float)M_PI / 180.0f;
    s_globe_pitch = latitude * (float)M_PI / 180.0f;
    if (s_globe_pitch > 1.1f) s_globe_pitch = 1.1f;
    if (s_globe_pitch < -1.1f) s_globe_pitch = -1.1f;
    s_globe_zoom = 1.0f;
    s_globe_base_dirty = true;
    render_globe();
}

static void centre_globe_on_satellite(int32_t norad_id)
{
    if (!s_satellite_mutex ||
        xSemaphoreTake(s_satellite_mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return;
    }
    int elapsed_seconds = s_satellite_updated_us
        ? (int)((esp_timer_get_time() - s_satellite_updated_us) / 1000000)
        : 0;
    bool found = false;
    float latitude = 0.0f;
    float longitude = 0.0f;
    for (uint8_t i = 0; i < s_satellite_track_count; ++i) {
        satellite_track_t *track = &s_satellite_tracks[i];
        if (track->norad_id != norad_id || track->point_count == 0) {
            continue;
        }
        int current = elapsed_seconds / SATELLITE_SAMPLE_SECONDS;
        if (current >= track->point_count) current = track->point_count - 1;
        latitude = track->points[current].latitude_e6 / 1000000.0f;
        longitude = track->points[current].longitude_e6 / 1000000.0f;
        found = true;
        break;
    }
    xSemaphoreGive(s_satellite_mutex);
    if (found) {
        centre_globe_on(latitude, longitude);
    }
}

static void control_button_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_CLICKED) {
        return;
    }
    intptr_t action = (intptr_t)lv_event_get_user_data(event);
    if (action == CONTROL_HOME) {
        if (s_config.location_valid) {
            centre_globe_on(s_config.latitude_e6 / 1000000.0f,
                            s_config.longitude_e6 / 1000000.0f);
        } else {
            centre_globe_on(-10.0f, 25.0f);
        }
    } else if (action == CONTROL_ISS) {
        centre_globe_on_satellite(ISS_NORAD_ID);
    } else if (action == CONTROL_TIANGONG) {
        centre_globe_on_satellite(TIANGONG_NORAD_ID);
    } else if (action == CONTROL_STARLINK) {
        if (s_starlink_count == 0) {
            style_starlink_toggle();
            return;
        }
        s_starlink_visible = !s_starlink_visible;
        style_starlink_toggle();
        render_globe();
    } else if (action == CONTROL_TRAILS) {
        s_aircraft_trails_visible = !s_aircraft_trails_visible;
        style_trails_toggle();
        render_radar();
    } else {
        apply_zoom_step(action > 0 ? 1 : -1);
    }
}

#define VIEW_CROSSFADE_MS 220

static void view_canvas_hide_ready_cb(lv_anim_t *anim)
{
    lv_obj_add_flag((lv_obj_t *)anim->var, LV_OBJ_FLAG_HIDDEN);
}

/* Globe and radar canvases occupy the same screen rect, so cross-fading
 * them (both visible briefly, opacities swapping) reads as a smooth
 * transition instead of the previous instant swap. */
static void crossfade_canvas(lv_obj_t *show_obj, lv_obj_t *hide_obj)
{
    if (show_obj) {
        lv_obj_set_style_opa(show_obj, LV_OPA_TRANSP, 0);
        lv_obj_clear_flag(show_obj, LV_OBJ_FLAG_HIDDEN);
        lv_anim_t in_anim;
        lv_anim_init(&in_anim);
        lv_anim_set_var(&in_anim, show_obj);
        lv_anim_set_values(&in_anim, LV_OPA_TRANSP, LV_OPA_COVER);
        lv_anim_set_exec_cb(&in_anim, obj_opa_anim_cb);
        lv_anim_set_time(&in_anim, VIEW_CROSSFADE_MS);
        lv_anim_set_path_cb(&in_anim, lv_anim_path_ease_out);
        lv_anim_start(&in_anim);
    }
    if (hide_obj && !lv_obj_has_flag(hide_obj, LV_OBJ_FLAG_HIDDEN)) {
        lv_anim_t out_anim;
        lv_anim_init(&out_anim);
        lv_anim_set_var(&out_anim, hide_obj);
        lv_anim_set_values(&out_anim, lv_obj_get_style_opa(hide_obj, 0), LV_OPA_TRANSP);
        lv_anim_set_exec_cb(&out_anim, obj_opa_anim_cb);
        lv_anim_set_ready_cb(&out_anim, view_canvas_hide_ready_cb);
        lv_anim_set_time(&out_anim, VIEW_CROSSFADE_MS);
        lv_anim_set_path_cb(&out_anim, lv_anim_path_ease_in);
        lv_anim_start(&out_anim);
    }
}

static void set_view_mode(view_mode_t mode)
{
    s_view_mode = mode;
    bool globe = mode == VIEW_GLOBE;
    style_nav_button(s_globe_tab, globe);
    style_nav_button(s_radar_tab, !globe);
    if (globe) {
        crossfade_canvas(s_globe, s_radar);
        lv_obj_clear_flag(s_satellite_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_aircraft_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_home_button, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_iss_button, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_tiangong_button, LV_OBJ_FLAG_HIDDEN);
        if (s_starlink_button) {
            lv_obj_clear_flag(s_starlink_button, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_trails_button) {
            lv_obj_add_flag(s_trails_button, LV_OBJ_FLAG_HIDDEN);
        }
        lv_obj_clear_flag(s_iss_pass_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_radar_north_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_radar_east_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_radar_south_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_radar_west_label, LV_OBJ_FLAG_HIDDEN);
        for (int i = 0; i < 6; ++i) {
            lv_obj_add_flag(s_aircraft_plot_labels[i], LV_OBJ_FLAG_HIDDEN);
        }
        lv_label_set_text(s_mode_label, "ORBITAL VIEW / LIVE");
        lv_label_set_text(s_title_label, "SATELLITES");
        lv_label_set_text(s_hint_label, "DRAG TO ROTATE\nPINCH OR +/- TO ZOOM");
        lv_label_set_text(s_summary_header_label, "LIVE SATELLITE TRACKING");
        render_globe();
    } else {
        crossfade_canvas(s_radar, s_globe);
        lv_obj_add_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_iss_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_tiangong_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_satellite_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_aircraft_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_home_button, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_iss_button, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_tiangong_button, LV_OBJ_FLAG_HIDDEN);
        if (s_starlink_button) {
            lv_obj_add_flag(s_starlink_button, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_trails_button) {
            lv_obj_clear_flag(s_trails_button, LV_OBJ_FLAG_HIDDEN);
        }
        lv_obj_add_flag(s_iss_pass_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_radar_north_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_radar_east_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_radar_south_label, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_radar_west_label, LV_OBJ_FLAG_HIDDEN);
        lv_label_set_text(s_mode_label, "LOCAL AIRSPACE / LIVE");
        lv_label_set_text(s_title_label, "RADAR");
        lv_label_set_text(s_hint_label, "TAP AIRCRAFT FOR DETAILS\n+/- CHANGES RADAR RANGE");
        lv_label_set_text(s_summary_header_label, "LIVE LOCAL TRAFFIC");
        render_radar();
    }
    status_timer_cb(NULL);
}

static void view_button_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_CLICKED) {
        set_view_mode((view_mode_t)(intptr_t)lv_event_get_user_data(event));
    }
}

static void globe_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (s_wifi_settings_overlay &&
        !lv_obj_has_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    if (s_view_mode == VIEW_GLOBE) {
        if (!s_globe_dragging && !s_multitouch_active) {
            s_globe_yaw += 0.0030f;
        }
        render_globe();
    } else {
        float previous_sweep = s_radar_sweep;
        s_radar_sweep += 1.2f;
        if (s_radar_sweep >= 360.0f) {
            s_radar_sweep -= 360.0f;
        }
        update_radar_pings(previous_sweep, s_radar_sweep);
        render_radar();
    }
}

static void touchpad_read(lv_indev_drv_t *driver, lv_indev_data_t *data)
{
    (void)driver;
    esp_lcd_touch_point_data_t points[2] = {0};
    uint8_t count = 0;
    esp_lcd_touch_read_data(s_touch);
    bool pressed =
        esp_lcd_touch_get_data(s_touch, points, &count, 2) == ESP_OK && count > 0;
    uint16_t x[2] = {points[0].x, points[1].x};
    uint16_t y[2] = {points[0].y, points[1].y};
    if (s_dismiss_touch_block) {
        data->state = LV_INDEV_STATE_RELEASED;
        if (!pressed || count == 0) {
            s_dismiss_touch_block = false;
        }
        return;
    }
    if (pressed && count > 0 && s_detail_panel &&
        !lv_obj_has_flag(s_detail_panel, LV_OBJ_FLAG_HIDDEN)) {
        hide_detail_card();
        s_dismiss_touch_block = true;
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    if (pressed && count >= 2) {
        float delta_x = (float)x[1] - x[0];
        float delta_y = (float)y[1] - y[0];
        float distance = sqrtf(delta_x * delta_x + delta_y * delta_y);
        if (s_view_mode == VIEW_GLOBE && s_pinch_last_distance > 10.0f) {
            s_globe_zoom *= distance / s_pinch_last_distance;
            if (s_globe_zoom < 0.65f) s_globe_zoom = 0.65f;
            if (s_globe_zoom > 1.75f) s_globe_zoom = 1.75f;
            s_globe_base_dirty = true;
        }
        s_pinch_last_distance = distance;
        s_multitouch_active = true;
        s_globe_dragging = false;
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    if (s_multitouch_active) {
        data->state = LV_INDEV_STATE_RELEASED;
        if (!pressed || count == 0) {
            s_multitouch_active = false;
            s_pinch_last_distance = 0.0f;
        }
        return;
    }
    if (pressed && count > 0) {
        data->point.x = x[0];
        data->point.y = y[0];
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static void ui_set_wifi(const char *headline, const char *detail)
{
    if (!s_status_label) {
        return;
    }
    lvgl_port_lock(0);
    lv_label_set_text_fmt(s_status_label, "%s  %s", headline, detail);
    lvgl_port_unlock();
}

static const airline_theme_t AIRLINE_THEMES[] = {
    {.prefix = "EZY", .name = "easyJet", .background = 0x241007,
     .primary = 0xFF7A1A, .secondary = 0xFFFFFF, .text = 0xFFF3E8},
    {.prefix = "EJU", .name = "easyJet Europe", .background = 0x241007,
     .primary = 0xFF7A1A, .secondary = 0xFFFFFF, .text = 0xFFF3E8},
    {.prefix = "BAW", .name = "British Airways", .background = 0x061423,
     .primary = 0x2E7BE0, .secondary = 0xE31937, .text = 0xF4FAFF},
    {.prefix = "SHT", .name = "BA Shuttle", .background = 0x061423,
     .primary = 0x2E7BE0, .secondary = 0xE31937, .text = 0xF4FAFF},
    {.prefix = "RYR", .name = "Ryanair", .background = 0x06112A,
     .primary = 0xFFD500, .secondary = 0x1450C4, .text = 0xF5FAFF},
    {.prefix = "VIR", .name = "Virgin Atlantic", .background = 0x20070C,
     .primary = 0xFF1F3D, .secondary = 0xFFFFFF, .text = 0xFFF4F5},
    {.prefix = "KLM", .name = "KLM", .background = 0x061A22,
     .primary = 0x1AB8FF, .secondary = 0xFFFFFF, .text = 0xEFFBFF},
    {.prefix = "DLH", .name = "Lufthansa", .background = 0x071224,
     .primary = 0xFFC72C, .secondary = 0x4C7FE0, .text = 0xF6F9FF},
    {.prefix = "AFR", .name = "Air France", .background = 0x071225,
     .primary = 0xFF3B4E, .secondary = 0x3E6FD9, .text = 0xF7FAFF},
    {.prefix = "TOM", .name = "TUI", .background = 0x061B23,
     .primary = 0x4FC3F7, .secondary = 0xFF2731, .text = 0xF4FCFF},
    {.prefix = "EXS", .name = "Jet2", .background = 0x21090B,
     .primary = 0xFF1A2E, .secondary = 0xFFFFFF, .text = 0xFFF5F5},
    {.prefix = "WZZ", .name = "Wizz Air", .background = 0x21061E,
     .primary = 0xE6008A, .secondary = 0x22C7FF, .text = 0xFFF2FC},
    {.prefix = "AAL", .name = "American Airlines", .background = 0x07111E,
     .primary = 0x1E90FF, .secondary = 0xFF2245, .text = 0xF5F9FF},
    {.prefix = "UAL", .name = "United", .background = 0x061329,
     .primary = 0x2C86E8, .secondary = 0xFFFFFF, .text = 0xF4F8FF},
};

static const airline_theme_t *airline_theme_for_callsign(const char *callsign)
{
    if (!callsign || strlen(callsign) < 3) {
        return NULL;
    }
    char prefix[4] = {0};
    for (int i = 0; i < 3; ++i) {
        if (!isalpha((unsigned char)callsign[i])) {
            return NULL;
        }
        prefix[i] = (char)toupper((unsigned char)callsign[i]);
    }
    for (size_t i = 0; i < sizeof(AIRLINE_THEMES) / sizeof(AIRLINE_THEMES[0]); ++i) {
        if (strcmp(prefix, AIRLINE_THEMES[i].prefix) == 0) {
            return &AIRLINE_THEMES[i];
        }
    }
    return NULL;
}

static bool callsign_prefix(const char *callsign, char *prefix, size_t prefix_size)
{
    if (!callsign || prefix_size < 4 || strlen(callsign) < 3) {
        return false;
    }
    for (int i = 0; i < 3; ++i) {
        if (!isalpha((unsigned char)callsign[i])) {
            return false;
        }
        prefix[i] = (char)toupper((unsigned char)callsign[i]);
    }
    prefix[3] = '\0';
    return true;
}

static const char *logo_alias_for_prefix(const char *prefix)
{
    if (strcmp(prefix, "SHT") == 0) return "BAW";
    if (strcmp(prefix, "RUK") == 0) return "RYR";
    if (strcmp(prefix, "WUK") == 0 || strcmp(prefix, "WMT") == 0) return "WZZ";
    if (strcmp(prefix, "EAI") == 0) return "EIN";
    if (strcmp(prefix, "LHX") == 0) return "DLH";
    return prefix;
}

static bool sd_png_exists(const char *path)
{
    struct stat file_stat = {0};
    return path && stat(path, &file_stat) == 0 && file_stat.st_size > 0;
}

static void apply_image_fit(lv_obj_t *img, int target_w, int target_h)
{
    if (!img) {
        return;
    }
    lv_img_header_t header = {0};
    const void *src = lv_img_get_src(img);
    if (!src || lv_img_decoder_get_info(src, &header) != LV_RES_OK ||
        header.w == 0 || header.h == 0) {
        lv_img_set_zoom(img, LV_IMG_ZOOM_NONE);
        lv_obj_center(img);
        return;
    }
    float scale_w = (float)target_w / (float)header.w;
    float scale_h = (float)target_h / (float)header.h;
    float scale = scale_w < scale_h ? scale_w : scale_h;
    int zoom = (int)lroundf(scale * 256.0f);
    if (zoom < 1) zoom = 1;
    if (zoom > 4096) zoom = 4096;
    lv_img_set_antialias(img, true);
    lv_img_set_zoom(img, (uint16_t)zoom);
    lv_obj_center(img);
}

static void update_detail_logo(const char *callsign)
{
    if (!s_detail_logo_frame || !s_detail_logo_label) {
        return;
    }
    lv_obj_add_flag(s_detail_logo_frame, LV_OBJ_FLAG_HIDDEN);
    char prefix[4];
    if (!callsign_prefix(callsign, prefix, sizeof(prefix))) {
        return;
    }
    const char *logo_code = logo_alias_for_prefix(prefix);
    lv_label_set_text(s_detail_logo_label, logo_code);
    const airline_theme_t *theme = airline_theme_for_callsign(callsign);
    uint32_t primary = theme ? theme->primary : UI_COLOR_CYAN;
    uint32_t background = theme ? theme->background : 0x0E1822;
    uint32_t text = theme ? theme->text : UI_COLOR_TEXT;
    lv_obj_set_style_bg_color(s_detail_logo_frame, lv_color_hex(background), 0);
    lv_obj_set_style_border_color(s_detail_logo_frame, lv_color_hex(primary), 0);
    lv_obj_set_style_shadow_color(s_detail_logo_frame, lv_color_hex(primary), 0);
    lv_obj_set_style_text_color(s_detail_logo_label, lv_color_hex(text), 0);
    if (s_detail_logo_img) {
        char sd_path[96];
        snprintf(sd_path, sizeof(sd_path), SD_UI_LOGO_DIR "/%s.png", logo_code);
        if (s_sd_available && sd_png_exists(sd_path)) {
            snprintf(s_detail_logo_src, sizeof(s_detail_logo_src),
                     LVGL_SD_PREFIX "/radar/catalog/logos/ui/icao/%s.png", logo_code);
            lv_img_set_src(s_detail_logo_img, s_detail_logo_src);
            apply_image_fit(s_detail_logo_img, 72, 34);
            lv_obj_clear_flag(s_detail_logo_img, LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(s_detail_logo_label, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_detail_logo_img, LV_OBJ_FLAG_HIDDEN);
            lv_obj_clear_flag(s_detail_logo_label, LV_OBJ_FLAG_HIDDEN);
        }
    }
    lv_obj_clear_flag(s_detail_logo_frame, LV_OBJ_FLAG_HIDDEN);
}

typedef struct {
    const char *code;
    const char *country;
} code_country_map_t;

/* Built-in fallback so common routes resolve a flag even before the SD
 * airports.json catalog (built on a PC from OurAirports) has ever been
 * generated. Not exhaustive -- covers the airports a UK-based tracker is
 * realistically going to see. */
static const code_country_map_t IATA_COUNTRY_MAP[] = {
    {"LHR","GB"},{"LGW","GB"},{"STN","GB"},{"LTN","GB"},{"LCY","GB"},{"MAN","GB"},
    {"EDI","GB"},{"GLA","GB"},{"BHX","GB"},{"BRS","GB"},{"NCL","GB"},{"LPL","GB"},
    {"CWL","GB"},{"BFS","GB"},{"BHD","GB"},{"ABZ","GB"},{"EMA","GB"},{"NWI","GB"},
    {"SOU","GB"},{"BOH","GB"},{"INV","GB"},{"EXT","GB"},{"LBA","GB"},{"HUY","GB"},
    {"DUB","IE"},{"ORK","IE"},{"SNN","IE"},{"NOC","IE"},
    {"CDG","FR"},{"ORY","FR"},{"NCE","FR"},{"LYS","FR"},{"MRS","FR"},{"TLS","FR"},
    {"BOD","FR"},{"NTE","FR"},{"BVA","FR"},
    {"FRA","DE"},{"MUC","DE"},{"BER","DE"},{"DUS","DE"},{"HAM","DE"},{"CGN","DE"},
    {"STR","DE"},{"HAJ","DE"},{"NUE","DE"},
    {"AMS","NL"},{"EIN","NL"},
    {"BRU","BE"},{"CRL","BE"},
    {"MAD","ES"},{"BCN","ES"},{"AGP","ES"},{"PMI","ES"},{"ALC","ES"},{"VLC","ES"},
    {"SVQ","ES"},{"IBZ","ES"},{"LPA","ES"},{"TFS","ES"},{"BIO","ES"},{"ACE","ES"},
    {"FUE","ES"},
    {"LIS","PT"},{"OPO","PT"},{"FAO","PT"},{"FNC","PT"},{"PDL","PT"},
    {"FCO","IT"},{"MXP","IT"},{"LIN","IT"},{"VCE","IT"},{"NAP","IT"},{"BLQ","IT"},
    {"CTA","IT"},{"PSA","IT"},{"BGY","IT"},{"PMO","IT"},{"CAG","IT"},
    {"ZRH","CH"},{"GVA","CH"},{"BSL","CH"},
    {"VIE","AT"},{"SZG","AT"},
    {"ATH","GR"},{"SKG","GR"},{"HER","GR"},{"RHO","GR"},{"CFU","GR"},{"CHQ","GR"},
    {"ZTH","GR"},{"JMK","GR"},{"JTR","GR"},{"KGS","GR"},
    {"IST","TR"},{"SAW","TR"},{"AYT","TR"},{"ADB","TR"},{"DLM","TR"},{"BJV","TR"},
    {"WAW","PL"},{"KRK","PL"},{"GDN","PL"},{"WRO","PL"},{"POZ","PL"},
    {"PRG","CZ"},
    {"BUD","HU"},
    {"CPH","DK"},{"BLL","DK"},
    {"OSL","NO"},{"BGO","NO"},{"TRD","NO"},{"SVG","NO"},
    {"ARN","SE"},{"GOT","SE"},{"MMX","SE"},
    {"HEL","FI"},
    {"KEF","IS"},
    {"DBV","HR"},{"SPU","HR"},{"ZAG","HR"},{"ZAD","HR"},
    {"LCA","CY"},{"PFO","CY"},
    {"MLA","MT"},
    {"OTP","RO"},
    {"SOF","BG"},{"BOJ","BG"},{"VAR","BG"},
    {"LJU","SI"},
    {"BEG","RS"},
    {"SJJ","BA"},
    {"TIA","AL"},
    {"RIX","LV"},{"TLL","EE"},{"VNO","LT"},
    {"KBP","UA"},{"KIV","MD"},
    {"CAI","EG"},{"HRG","EG"},{"SSH","EG"},{"LXR","EG"},
    {"RAK","MA"},{"CMN","MA"},{"AGA","MA"},{"FEZ","MA"},
    {"TUN","TN"},{"DJE","TN"},
    {"ALG","DZ"},
    {"DXB","AE"},{"AUH","AE"},{"SHJ","AE"},{"RKT","AE"},
    {"DOH","QA"},
    {"JED","SA"},{"RUH","SA"},{"DMM","SA"},{"MED","SA"},
    {"BAH","BH"},
    {"KWI","KW"},
    {"MCT","OM"},
    {"AMM","JO"},{"AQJ","JO"},
    {"TLV","IL"},
    {"BEY","LB"},
    {"DEL","IN"},{"BOM","IN"},{"BLR","IN"},{"MAA","IN"},{"HYD","IN"},{"CCU","IN"},
    {"GOI","IN"},{"COK","IN"},{"AMD","IN"},
    {"CMB","LK"},
    {"KHI","PK"},{"LHE","PK"},{"ISB","PK"},
    {"DAC","BD"},
    {"KTM","NP"},
    {"BKK","TH"},{"HKT","TH"},{"CNX","TH"},
    {"SIN","SG"},
    {"KUL","MY"},{"PEN","MY"},
    {"DPS","ID"},{"CGK","ID"},
    {"HKG","HK"},
    {"MFM","MO"},
    {"PVG","CN"},{"PEK","CN"},{"SHA","CN"},{"CAN","CN"},{"SZX","CN"},{"CTU","CN"},
    {"PKX","CN"},
    {"NRT","JP"},{"HND","JP"},{"KIX","JP"},{"NGO","JP"},{"FUK","JP"},{"CTS","JP"},
    {"ICN","KR"},{"GMP","KR"},
    {"TPE","TW"},{"KHH","TW"},
    {"MNL","PH"},{"CEB","PH"},
    {"SGN","VN"},{"HAN","VN"},
    {"RGN","MM"},
    {"PNH","KH"},
    {"VTE","LA"},
    {"SYD","AU"},{"MEL","AU"},{"BNE","AU"},{"PER","AU"},{"ADL","AU"},{"OOL","AU"},
    {"CNS","AU"},{"DRW","AU"},
    {"AKL","NZ"},{"CHC","NZ"},{"WLG","NZ"},{"ZQN","NZ"},
    {"JNB","ZA"},{"CPT","ZA"},{"DUR","ZA"},
    {"NBO","KE"},{"MBA","KE"},
    {"LOS","NG"},{"ABV","NG"},
    {"ACC","GH"},
    {"ADD","ET"},
    {"DAR","TZ"},{"ZNZ","TZ"},
    {"MRU","MU"},{"SEZ","SC"},
    {"JFK","US"},{"LAX","US"},{"ORD","US"},{"ATL","US"},{"DFW","US"},{"SFO","US"},
    {"MIA","US"},{"BOS","US"},{"IAD","US"},{"EWR","US"},{"SEA","US"},{"LAS","US"},
    {"DEN","US"},{"PHX","US"},{"IAH","US"},{"MCO","US"},{"CLT","US"},{"MSP","US"},
    {"DTW","US"},{"PHL","US"},{"LGA","US"},{"SAN","US"},{"TPA","US"},{"PDX","US"},
    {"AUS","US"},{"BWI","US"},{"SLC","US"},{"STL","US"},{"RDU","US"},{"SJC","US"},
    {"OAK","US"},{"HNL","US"},{"MSY","US"},{"PIT","US"},{"CVG","US"},{"IND","US"},
    {"YYZ","CA"},{"YVR","CA"},{"YUL","CA"},{"YYC","CA"},{"YOW","CA"},{"YEG","CA"},
    {"YHZ","CA"},{"YWG","CA"},
    {"MEX","MX"},{"CUN","MX"},{"GDL","MX"},{"SJD","MX"},
    {"NAS","BS"},{"MBJ","JM"},{"PUJ","DO"},{"SJU","PR"},{"BGI","BB"},{"AUA","AW"},
    {"CUR","CW"},{"POS","TT"},
    {"GRU","BR"},{"GIG","BR"},{"BSB","BR"},{"EZE","AR"},{"SCL","CL"},{"BOG","CO"},
    {"LIM","PE"},{"UIO","EC"},{"MVD","UY"},{"ASU","PY"},{"CCS","VE"},
    {"SVO","RU"},{"DME","RU"},{"LED","RU"},
};

static const code_country_map_t ICAO_PREFIX_COUNTRY_MAP[] = {
    {"EG","GB"},{"EI","IE"},{"EH","NL"},{"EB","BE"},{"EL","LU"},{"ED","DE"},{"ET","DE"},
    {"LF","FR"},{"LE","ES"},{"LP","PT"},{"LI","IT"},{"LM","MT"},{"LS","CH"},{"LO","AT"},
    {"LK","CZ"},{"LZ","SK"},{"LH","HU"},{"LR","RO"},{"LB","BG"},{"LG","GR"},{"LT","TR"},
    {"LC","CY"},{"LJ","SI"},{"LD","HR"},{"LQ","BA"},{"LY","RS"},{"LA","AL"},{"LW","MK"},
    {"EK","DK"},{"EN","NO"},{"ES","SE"},{"EF","FI"},{"BI","IS"},{"EP","PL"},{"EV","LV"},
    {"EY","LT"},{"EE","EE"},{"UK","UA"},
    {"OM","AE"},{"OT","QA"},{"OB","BH"},{"OK","KW"},{"OO","OM"},{"OE","SA"},{"OJ","JO"},
    {"LL","IL"},
    {"VA","IN"},{"VE","IN"},{"VI","IN"},{"VO","IN"},{"VT","TH"},{"WM","MY"},{"WS","SG"},
    {"WI","ID"},{"RJ","JP"},{"RK","KR"},{"RC","TW"},{"RP","PH"},{"VV","VN"},
    {"VH","HK"},
    {"HE","EG"},{"GM","MA"},{"DT","TN"},{"FA","ZA"},{"HK","KE"},{"DN","NG"},
    {"NZ","NZ"},
};

static bool icao_prefix_country(const char *code, char *country, size_t country_size)
{
    if (!code || !code[0] || !country || country_size < 3) {
        return false;
    }
    size_t length = strlen(code);
    if (length >= 8) {
        return false;
    }
    char upper[8] = {0};
    for (size_t i = 0; i < length; ++i) {
        upper[i] = (char)toupper((unsigned char)code[i]);
    }
    if (length == 3) {
        for (size_t i = 0; i < sizeof(IATA_COUNTRY_MAP) / sizeof(IATA_COUNTRY_MAP[0]); ++i) {
            if (strcmp(upper, IATA_COUNTRY_MAP[i].code) == 0) {
                strlcpy(country, IATA_COUNTRY_MAP[i].country, country_size);
                return true;
            }
        }
    } else if (length == 4) {
        char prefix[3] = {upper[0], upper[1], '\0'};
        for (size_t i = 0; i < sizeof(ICAO_PREFIX_COUNTRY_MAP) / sizeof(ICAO_PREFIX_COUNTRY_MAP[0]); ++i) {
            if (strcmp(prefix, ICAO_PREFIX_COUNTRY_MAP[i].code) == 0) {
                strlcpy(country, ICAO_PREFIX_COUNTRY_MAP[i].country, country_size);
                return true;
            }
        }
    }
    return false;
}

static bool airport_country_for_code(const char *code, char *country, size_t country_size)
{
    if (!code || !code[0] || !country || country_size < 3) {
        return false;
    }
    char *text = sd_cache_read_file(SD_AIRPORTS_PATH);
    if (!text) {
        return false;
    }
    bool found = false;
    cJSON *root = cJSON_Parse(text);
    cJSON *airports = root ? cJSON_GetObjectItemCaseSensitive(root, "airports") : NULL;
    if (cJSON_IsArray(airports)) {
        cJSON *airport = NULL;
        cJSON_ArrayForEach(airport, airports) {
            const char *catalog_code = json_string(airport, "code");
            const char *ident = json_string(airport, "ident");
            const char *iata = json_string(airport, "iata");
            if ((catalog_code && strcmp(catalog_code, code) == 0) ||
                (ident && strcmp(ident, code) == 0) ||
                (iata && strcmp(iata, code) == 0)) {
                const char *catalog_country = json_string(airport, "country");
                if (catalog_country && strlen(catalog_country) == 2) {
                    strlcpy(country, catalog_country, country_size);
                    found = true;
                }
                break;
            }
        }
    }
    cJSON_Delete(root);
    free(text);
    return found;
}

static void update_detail_route_flags(const flight_route_info_t *route)
{
    const char *codes[2] = {
        route ? route->departure_code : NULL,
        route ? route->arrival_code : NULL,
    };
    for (int i = 0; i < 2; ++i) {
        if (!s_detail_route_flag_frame[i] || !s_detail_route_flag_label[i]) {
            continue;
        }
        lv_obj_add_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_HIDDEN);
        if (!s_sd_available || !codes[i] || !codes[i][0] || strcmp(codes[i], "---") == 0) {
            continue;
        }
        char country[4] = {0};
        if (!airport_country_for_code(codes[i], country, sizeof(country)) &&
            !icao_prefix_country(codes[i], country, sizeof(country))) {
            continue;
        }
        lv_label_set_text(s_detail_route_flag_label[i], country);
        uint32_t accent = i == 0 ? UI_COLOR_CYAN : UI_COLOR_PURPLE;
        lv_obj_set_style_border_color(s_detail_route_flag_frame[i], lv_color_hex(accent), 0);
        lv_obj_set_style_text_color(s_detail_route_flag_label[i], lv_color_hex(UI_COLOR_TEXT), 0);
        if (s_detail_route_flag_img[i]) {
            char country_lower[4];
            strlcpy(country_lower, country, sizeof(country_lower));
            for (char *p = country_lower; *p; ++p) {
                *p = (char)tolower((unsigned char)*p);
            }
            char sd_path[96];
            snprintf(sd_path, sizeof(sd_path), SD_UI_FLAG_DIR "/%s.png", country_lower);
            if (sd_png_exists(sd_path)) {
                snprintf(s_detail_flag_src[i], sizeof(s_detail_flag_src[i]),
                         LVGL_SD_PREFIX "/radar/catalog/flags/ui/%s.png", country_lower);
                lv_img_set_src(s_detail_route_flag_img[i], s_detail_flag_src[i]);
                apply_image_fit(s_detail_route_flag_img[i], 28, 20);
                lv_obj_clear_flag(s_detail_route_flag_img[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_add_flag(s_detail_route_flag_label[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(s_detail_route_flag_img[i], LV_OBJ_FLAG_HIDDEN);
                lv_obj_clear_flag(s_detail_route_flag_label[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        lv_obj_clear_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void apply_detail_theme(const airline_theme_t *theme)
{
    uint32_t background = theme ? theme->background : UI_COLOR_PANEL_ALT;
    uint32_t primary = theme ? theme->primary : UI_COLOR_CYAN;
    uint32_t secondary = theme ? theme->secondary : UI_COLOR_AMBER;
    uint32_t text = theme ? theme->text : UI_COLOR_TEXT;

    style_glass_panel(s_detail_panel, background, primary, 14);
    lv_obj_set_style_shadow_color(s_detail_panel, lv_color_hex(primary), 0);
    lv_obj_set_style_shadow_opa(s_detail_panel, theme ? LV_OPA_30 : LV_OPA_20, 0);
    lv_obj_set_style_text_color(s_detail_title, lv_color_hex(text), 0);
    lv_obj_set_style_text_color(s_detail_subtitle, lv_color_hex(secondary), 0);
    lv_obj_set_style_text_color(s_detail_route_label, lv_color_hex(secondary), 0);
    for (int i = 0; i < 3; ++i) {
        lv_obj_set_style_text_color(
            s_detail_field_labels[i],
            lv_color_hex(i == 1 ? secondary : primary), 0);
        lv_obj_set_style_text_color(s_detail_field_values[i], lv_color_hex(text), 0);
    }
    for (int i = 0; i < 2; ++i) {
        lv_obj_set_style_text_color(s_detail_route_kind[i], lv_color_hex(primary), 0);
        lv_obj_set_style_text_color(s_detail_route_code[i], lv_color_hex(secondary), 0);
        lv_obj_set_style_text_color(s_detail_route_name[i], lv_color_hex(text), 0);
    }
}

static void style_glass_panel(lv_obj_t *object, uint32_t background, uint32_t border,
                              int radius)
{
    lv_obj_set_style_bg_color(object, lv_color_hex(background), 0);
    lv_obj_set_style_bg_opa(object, LV_OPA_90, 0);
    lv_obj_set_style_border_color(object, lv_color_hex(border), 0);
    lv_obj_set_style_border_width(object, 1, 0);
    lv_obj_set_style_radius(object, radius, 0);
    lv_obj_set_style_shadow_color(object, lv_color_hex(UI_COLOR_CYAN), 0);
    lv_obj_set_style_shadow_opa(object, LV_OPA_10, 0);
    lv_obj_set_style_shadow_width(object, 8, 0);
    lv_obj_set_style_pad_all(object, 0, 0);
    lv_obj_clear_flag(object, LV_OBJ_FLAG_SCROLLABLE);
}

static lv_obj_t *create_label(lv_obj_t *parent, const char *text, int x, int y,
                              int width, const lv_font_t *font, uint32_t color)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_pos(label, x, y);
    if (width > 0) {
        lv_obj_set_width(label, width);
    }
    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    return label;
}

static void style_nav_button(lv_obj_t *button, bool active)
{
    lv_obj_set_style_bg_color(
        button, lv_color_hex(active ? 0x0B4652 : UI_COLOR_PANEL_ALT), 0);
    lv_obj_set_style_bg_opa(button, active ? LV_OPA_COVER : LV_OPA_90, 0);
    lv_obj_set_style_border_color(
        button, lv_color_hex(active ? UI_COLOR_CYAN : UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_width(button, 1, 0);
    lv_obj_set_style_radius(button, 10, 0);
    lv_obj_set_style_shadow_color(button, lv_color_hex(UI_COLOR_CYAN), 0);
    lv_obj_set_style_shadow_opa(button, active ? LV_OPA_30 : LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_width(button, active ? 12 : 0, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x10333C), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(button, lv_color_hex(UI_COLOR_CYAN), LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_t *label = lv_obj_get_child(button, 0);
    if (label) {
        lv_obj_set_style_text_color(
            label, lv_color_hex(active ? UI_COLOR_CYAN : UI_COLOR_TEXT_SECONDARY), 0);
    }
}

static lv_obj_t *create_nav_button(lv_obj_t *parent, int x, const char *text,
                                   view_mode_t mode)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, x, UI_BOTTOM_NAV_Y);
    lv_obj_set_size(button, 382, 50);
    style_nav_button(button, false);
    lv_obj_add_event_cb(button, view_button_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)mode);
    lv_obj_t *label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(UI_COLOR_TEXT_SECONDARY), 0);
    lv_obj_center(label);
    return button;
}

static lv_obj_t *create_floating_button(lv_obj_t *parent, int y, const char *text,
                                        intptr_t action)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, 746, y);
    lv_obj_set_size(button, 44, 42);
    style_glass_panel(button, UI_COLOR_PANEL_ALT, UI_COLOR_CYAN_DIM, 9);
    lv_obj_set_style_shadow_opa(button, LV_OPA_20, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x0D4A56), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(button, lv_color_hex(UI_COLOR_CYAN), LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_add_event_cb(button, control_button_cb, LV_EVENT_CLICKED,
                        (void *)action);
    lv_obj_t *label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_center(label);
    return button;
}

static lv_obj_t *create_tracking_button(lv_obj_t *parent, int x, const char *text,
                                        intptr_t action, uint32_t accent)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, x, 338);
    lv_obj_set_size(button, 86, 44);
    style_glass_panel(button, UI_COLOR_PANEL_ALT, accent, 10);
    lv_obj_set_style_shadow_color(button, lv_color_hex(accent), 0);
    lv_obj_set_style_shadow_opa(button, LV_OPA_10, 0);
    lv_obj_set_style_shadow_width(button, 10, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x0D3038), LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_add_event_cb(button, control_button_cb, LV_EVENT_CLICKED,
                        (void *)action);
    lv_obj_t *label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(accent), 0);
    lv_obj_center(label);
    return button;
}

static void style_starlink_toggle(void)
{
    if (!s_starlink_button || !s_starlink_button_label) {
        return;
    }
    bool active = s_starlink_visible;
    bool available = s_starlink_count > 0;
    uint32_t accent = active ? UI_COLOR_CYAN : (available ? UI_COLOR_BORDER : 0x52616A);
    lv_obj_set_style_bg_color(
        s_starlink_button,
        lv_color_hex(active ? 0x083441 : (available ? UI_COLOR_PANEL_ALT : 0x151D24)), 0);
    lv_obj_set_style_border_color(s_starlink_button, lv_color_hex(accent), 0);
    lv_obj_set_style_shadow_color(s_starlink_button, lv_color_hex(UI_COLOR_CYAN), 0);
    lv_obj_set_style_shadow_opa(s_starlink_button, active ? LV_OPA_20 : LV_OPA_TRANSP, 0);
    char text[48];
    if (available) {
        snprintf(text, sizeof(text), "STARLINK  %s", active ? "ON" : "OFF");
    } else {
        snprintf(text, sizeof(text), "STARLINK  SD WAIT");
    }
    lv_label_set_text(s_starlink_button_label, text);
    lv_obj_set_style_text_color(
        s_starlink_button_label,
        lv_color_hex(active ? UI_COLOR_CYAN : (available ? UI_COLOR_TEXT_SECONDARY : 0x6D7A83)), 0);
}

static lv_obj_t *create_starlink_toggle_button(lv_obj_t *parent)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, 26, 304);
    lv_obj_set_size(button, 278, 28);
    style_glass_panel(button, UI_COLOR_PANEL_ALT, UI_COLOR_BORDER, 8);
    lv_obj_set_style_shadow_width(button, 8, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x0D3038), LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_add_event_cb(button, control_button_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)CONTROL_STARLINK);
    s_starlink_button_label = lv_label_create(button);
    lv_obj_set_style_text_font(s_starlink_button_label, &lv_font_montserrat_14, 0);
    lv_obj_center(s_starlink_button_label);
    s_starlink_button = button;
    style_starlink_toggle();
    return button;
}

static void style_trails_toggle(void)
{
    if (!s_trails_button || !s_trails_button_label) {
        return;
    }
    bool active = s_aircraft_trails_visible;
    uint32_t accent = active ? UI_COLOR_GREEN : UI_COLOR_BORDER;
    lv_obj_set_style_bg_color(
        s_trails_button,
        lv_color_hex(active ? 0x123829 : UI_COLOR_PANEL_ALT), 0);
    lv_obj_set_style_border_color(s_trails_button, lv_color_hex(accent), 0);
    lv_obj_set_style_shadow_color(s_trails_button, lv_color_hex(UI_COLOR_GREEN), 0);
    lv_obj_set_style_shadow_opa(s_trails_button, active ? LV_OPA_20 : LV_OPA_TRANSP, 0);
    lv_label_set_text(s_trails_button_label, active ? "TRAILS  ON" : "TRAILS  OFF");
    lv_obj_set_style_text_color(
        s_trails_button_label,
        lv_color_hex(active ? UI_COLOR_GREEN : UI_COLOR_TEXT_SECONDARY), 0);
}

static lv_obj_t *create_trails_toggle_button(lv_obj_t *parent)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, 26, 304);
    lv_obj_set_size(button, 278, 28);
    style_glass_panel(button, UI_COLOR_PANEL_ALT, UI_COLOR_BORDER, 8);
    lv_obj_set_style_shadow_width(button, 8, 0);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x0D3038), LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_add_event_cb(button, control_button_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)CONTROL_TRAILS);
    s_trails_button_label = lv_label_create(button);
    lv_obj_set_style_text_font(s_trails_button_label, &lv_font_montserrat_14, 0);
    lv_obj_center(s_trails_button_label);
    s_trails_button = button;
    style_trails_toggle();
    return button;
}

static lv_obj_t *create_settings_action_button(lv_obj_t *parent, int x, int y,
                                               int width, const char *text,
                                               uint32_t accent)
{
    lv_obj_t *button = lv_btn_create(parent);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_size(button, width, 40);
    style_glass_panel(button, UI_COLOR_PANEL_ALT, accent, 8);
    lv_obj_set_style_bg_color(button, lv_color_hex(0x0D3038), LV_STATE_PRESSED);
    lv_obj_set_style_border_color(button, lv_color_hex(UI_COLOR_CYAN),
                                  LV_STATE_PRESSED);
    lv_obj_set_style_transform_width(button, -2, LV_STATE_PRESSED);
    lv_obj_set_style_transform_height(button, -2, LV_STATE_PRESSED);
    lv_obj_t *label = lv_label_create(button);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(label, lv_color_hex(accent), 0);
    lv_obj_center(label);
    return button;
}

static void wifi_restart_task(void *argument)
{
    (void)argument;
    vTaskDelay(pdMS_TO_TICKS(700));
    esp_restart();
}

static void start_wifi_scan(void)
{
    if (s_wifi_scan_running) {
        return;
    }
    s_wifi_scan_running = true;
    lv_label_set_text(s_wifi_scan_status, "SCANNING FOR LOCAL NETWORKS...");
    if (s_wifi_scan_count == 0) {
        lv_dropdown_set_options(s_wifi_network_dropdown, "Scanning...");
    }
    lv_obj_add_state(s_wifi_network_dropdown, LV_STATE_DISABLED);
    lv_obj_add_state(s_wifi_save_button, LV_STATE_DISABLED);
    lv_obj_add_state(s_wifi_scan_button, LV_STATE_DISABLED);
    lv_label_set_text(lv_obj_get_child(s_wifi_scan_button, 0), "SCANNING");
    if (xTaskCreatePinnedToCore(
            wifi_scan_task, "ui_wifi_scan", 4096, NULL, 3, NULL, 0) != pdPASS) {
        s_wifi_scan_running = false;
        lv_label_set_text(s_wifi_scan_status, "COULD NOT START NETWORK SCAN");
        lv_obj_clear_state(s_wifi_scan_button, LV_STATE_DISABLED);
        lv_label_set_text(lv_obj_get_child(s_wifi_scan_button, 0), "RESCAN");
    }
}

static void show_wifi_settings(void)
{
    lv_textarea_set_text(s_wifi_password_textarea, s_config.password);
    lv_textarea_set_text(s_wifi_postcode_textarea, s_config.postcode);
    dismiss_wifi_keyboard();
    lv_obj_clear_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_wifi_settings_overlay);
    start_wifi_scan();
}

static void wifi_settings_button_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_CLICKED) {
        show_wifi_settings();
    }
}

static void wifi_settings_close_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_CLICKED ||
        lv_event_get_code(event) == LV_EVENT_CANCEL) {
        dismiss_wifi_keyboard();
        lv_obj_add_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_HIDDEN);
    }
}

static void wifi_network_changed_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED) {
        return;
    }
    uint16_t selected = lv_dropdown_get_selected(s_wifi_network_dropdown);
    if (selected >= s_wifi_scan_count) {
        return;
    }
    if (strcmp(s_wifi_scan_ssids[selected], s_config.ssid) == 0) {
        lv_textarea_set_text(s_wifi_password_textarea, s_config.password);
    } else {
        lv_textarea_set_text(s_wifi_password_textarea, "");
    }
}

static void dismiss_wifi_keyboard(void)
{
    if (s_wifi_keyboard && lv_obj_is_valid(s_wifi_keyboard)) {
        lv_obj_del_async(s_wifi_keyboard);
    }
    if (s_wifi_keyboard_input_panel && lv_obj_is_valid(s_wifi_keyboard_input_panel)) {
        lv_obj_del_async(s_wifi_keyboard_input_panel);
    }
    s_wifi_keyboard = NULL;
    s_wifi_keyboard_target = NULL;
    s_wifi_keyboard_input_panel = NULL;
    s_wifi_keyboard_input_label = NULL;
    s_wifi_keyboard_value_label = NULL;
}

static const char *s_keyboard_lower_map[] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "\n",
    "q", "w", "e", "r", "t", "y", "u", "i", "o", "p", "\n",
    "a", "s", "d", "f", "g", "h", "j", "k", "l", "\n",
    "ABC", "z", "x", "c", "v", "b", "n", "m", LV_SYMBOL_BACKSPACE, "\n",
    "1#", "SPACE", LV_SYMBOL_CLOSE, LV_SYMBOL_OK, ""
};

static const char *s_keyboard_upper_map[] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "\n",
    "Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P", "\n",
    "A", "S", "D", "F", "G", "H", "J", "K", "L", "\n",
    "abc", "Z", "X", "C", "V", "B", "N", "M", LV_SYMBOL_BACKSPACE, "\n",
    "1#", "SPACE", LV_SYMBOL_CLOSE, LV_SYMBOL_OK, ""
};

static const char *s_keyboard_special_map[] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "\n",
    "@", "#", "$", "%", "&", "*", "-", "_", "+", "=", "\n",
    ".", ",", "!", "?", "/", "\\", ":", ";", "'", "\"", "\n",
    "abc", "SPACE", LV_SYMBOL_BACKSPACE, LV_SYMBOL_CLOSE, LV_SYMBOL_OK, ""
};

static void show_wifi_keyboard(lv_obj_t *textarea, bool uppercase)
{
    dismiss_wifi_keyboard();
    s_wifi_keyboard_target = textarea;
    s_wifi_keyboard_input_panel = lv_obj_create(s_wifi_settings_overlay);
    lv_obj_set_pos(s_wifi_keyboard_input_panel, 32, 172);
    lv_obj_set_size(s_wifi_keyboard_input_panel, 736, 58);
    style_glass_panel(s_wifi_keyboard_input_panel, 0x071821, UI_COLOR_CYAN, 10);
    lv_obj_set_style_bg_opa(s_wifi_keyboard_input_panel, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(s_wifi_keyboard_input_panel, 0, 0);
    lv_obj_set_style_shadow_opa(s_wifi_keyboard_input_panel, LV_OPA_TRANSP, 0);
    s_wifi_keyboard_input_label = create_label(
        s_wifi_keyboard_input_panel,
        textarea == s_wifi_postcode_textarea ? "HOME POSTCODE" : "WI-FI PASSWORD",
        16, 0, 190, &lv_font_montserrat_14, UI_COLOR_CYAN);
    lv_obj_align(s_wifi_keyboard_input_label, LV_ALIGN_LEFT_MID, 16, 0);
    s_wifi_keyboard_value_label = create_label(
        s_wifi_keyboard_input_panel, "",
        0, 0, 490, &lv_font_montserrat_20, UI_COLOR_TEXT);
    lv_obj_set_style_text_align(s_wifi_keyboard_value_label,
                                LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_align(s_wifi_keyboard_value_label, LV_ALIGN_RIGHT_MID, -16, 0);
    update_wifi_keyboard_preview();

    s_wifi_keyboard = lv_btnmatrix_create(s_wifi_settings_overlay);
    lv_obj_set_pos(s_wifi_keyboard, 32, 238);
    lv_obj_set_size(s_wifi_keyboard, 736, 226);
    lv_btnmatrix_set_map(
        s_wifi_keyboard, uppercase ? s_keyboard_upper_map : s_keyboard_lower_map);
    lv_obj_set_style_bg_color(s_wifi_keyboard, lv_color_hex(0x071821), 0);
    lv_obj_set_style_bg_opa(s_wifi_keyboard, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_wifi_keyboard, lv_color_hex(UI_COLOR_CYAN), 0);
    lv_obj_set_style_border_width(s_wifi_keyboard, 2, 0);
    lv_obj_set_style_radius(s_wifi_keyboard, 12, 0);
    lv_obj_set_style_shadow_opa(s_wifi_keyboard, LV_OPA_TRANSP, 0);
    lv_obj_set_style_shadow_width(s_wifi_keyboard, 0, 0);
    lv_obj_set_style_anim_time(s_wifi_keyboard, 0, LV_PART_ITEMS);
    lv_obj_set_style_bg_color(s_wifi_keyboard, lv_color_hex(0x0B2630),
                              LV_PART_ITEMS);
    lv_obj_set_style_bg_color(s_wifi_keyboard, lv_color_hex(0x14515E),
                              LV_PART_ITEMS | LV_STATE_PRESSED);
    lv_obj_set_style_text_color(s_wifi_keyboard, lv_color_hex(UI_COLOR_TEXT),
                                LV_PART_ITEMS);
    lv_obj_add_event_cb(s_wifi_keyboard, wifi_keyboard_cb,
                        LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(s_wifi_keyboard, wifi_keyboard_draw_cb,
                        LV_EVENT_DRAW_PART_BEGIN, NULL);
    lv_obj_move_foreground(s_wifi_keyboard_input_panel);
    lv_obj_move_foreground(s_wifi_keyboard);
    lv_obj_invalidate(s_wifi_settings_overlay);
}

static void update_wifi_keyboard_preview(void)
{
    if (!s_wifi_keyboard_target || !s_wifi_keyboard_value_label) {
        return;
    }
    const char *text = lv_textarea_get_text(s_wifi_keyboard_target);
    if (s_wifi_keyboard_target == s_wifi_password_textarea) {
        char masked[65] = {0};
        size_t length = strlen(text);
        if (length >= sizeof(masked)) {
            length = sizeof(masked) - 1;
        }
        memset(masked, '*', length);
        lv_label_set_text(s_wifi_keyboard_value_label,
                          length ? masked : "OPEN NETWORK");
    } else {
        lv_label_set_text(s_wifi_keyboard_value_label,
                          text[0] ? text : "ENTER POSTCODE");
    }
}

static void wifi_password_textarea_cb(lv_event_t *event)
{
    lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_CLICKED && code != LV_EVENT_FOCUSED) {
        return;
    }
    show_wifi_keyboard(s_wifi_password_textarea, false);
    lv_obj_set_style_border_color(s_wifi_postcode_textarea,
                                  lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_color(s_wifi_password_textarea,
                                  lv_color_hex(UI_COLOR_CYAN), 0);
    lv_label_set_text(s_wifi_scan_status, "ENTER PASSWORD, THEN TAP THE TICK");
}

static void wifi_postcode_textarea_cb(lv_event_t *event)
{
    lv_event_code_t code = lv_event_get_code(event);
    if (code != LV_EVENT_CLICKED && code != LV_EVENT_FOCUSED) {
        return;
    }
    show_wifi_keyboard(s_wifi_postcode_textarea, true);
    lv_obj_set_style_border_color(s_wifi_password_textarea,
                                  lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_color(s_wifi_postcode_textarea,
                                  lv_color_hex(UI_COLOR_CYAN), 0);
    lv_label_set_text(s_wifi_scan_status, "ENTER UK POSTCODE, THEN TAP THE TICK");
}

static void wifi_settings_save_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_CLICKED &&
        lv_event_get_code(event) != LV_EVENT_READY) {
        return;
    }
    uint16_t selected = lv_dropdown_get_selected(s_wifi_network_dropdown);
    if (selected >= s_wifi_scan_count || !s_wifi_scan_ssids[selected][0]) {
        lv_label_set_text(s_wifi_scan_status, "SELECT A NETWORK BEFORE SAVING");
        return;
    }
    char postcode[sizeof(s_config.postcode)] = {0};
    strlcpy(postcode, lv_textarea_get_text(s_wifi_postcode_textarea),
            sizeof(postcode));
    if (!normalize_postcode(postcode) || !postcode[0]) {
        lv_label_set_text(s_wifi_scan_status, "ENTER A VALID UK POSTCODE");
        show_wifi_keyboard(s_wifi_postcode_textarea, true);
        return;
    }
    bool postcode_changed = strcmp(postcode, s_config.postcode) != 0;
    strlcpy(s_config.ssid, s_wifi_scan_ssids[selected], sizeof(s_config.ssid));
    strlcpy(s_config.password, lv_textarea_get_text(s_wifi_password_textarea),
            sizeof(s_config.password));
    strlcpy(s_config.postcode, postcode, sizeof(s_config.postcode));
    if (postcode_changed) {
        s_config.location_valid = false;
        s_config.latitude_e6 = 0;
        s_config.longitude_e6 = 0;
    }
    save_config();
    lv_label_set_text(s_wifi_scan_status, "NETWORK SAVED - RESTARTING...");
    lv_obj_add_state(s_wifi_save_button, LV_STATE_DISABLED);
    xTaskCreatePinnedToCore(
        wifi_restart_task, "wifi_restart", 2048, NULL, 3, NULL, 0);
}

static void wifi_keyboard_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) != LV_EVENT_VALUE_CHANGED ||
        !s_wifi_keyboard_target) {
        return;
    }
    uint16_t button = lv_btnmatrix_get_selected_btn(s_wifi_keyboard);
    if (button == LV_BTNMATRIX_BTN_NONE) {
        return;
    }
    const char *text = lv_btnmatrix_get_btn_text(s_wifi_keyboard, button);
    if (!text) {
        return;
    }
    if (strcmp(text, "ABC") == 0) {
        lv_btnmatrix_set_map(s_wifi_keyboard, s_keyboard_upper_map);
    } else if (strcmp(text, "abc") == 0) {
        lv_btnmatrix_set_map(s_wifi_keyboard, s_keyboard_lower_map);
    } else if (strcmp(text, "1#") == 0) {
        lv_btnmatrix_set_map(s_wifi_keyboard, s_keyboard_special_map);
    } else if (strcmp(text, "SPACE") == 0) {
        lv_textarea_add_char(s_wifi_keyboard_target, ' ');
        update_wifi_keyboard_preview();
    } else if (strcmp(text, LV_SYMBOL_BACKSPACE) == 0) {
        lv_textarea_del_char(s_wifi_keyboard_target);
        update_wifi_keyboard_preview();
    } else if (strcmp(text, LV_SYMBOL_OK) == 0) {
        if (s_wifi_keyboard_target == s_wifi_postcode_textarea) {
            char postcode[sizeof(s_config.postcode)] = {0};
            strlcpy(postcode, lv_textarea_get_text(s_wifi_postcode_textarea),
                    sizeof(postcode));
            if (normalize_postcode(postcode) && postcode[0]) {
                lv_textarea_set_text(s_wifi_postcode_textarea, postcode);
                lv_label_set_text(s_wifi_scan_status,
                                  "POSTCODE READY - TAP UPDATE & CONNECT");
            } else {
                lv_label_set_text(s_wifi_scan_status, "CHECK THE UK POSTCODE");
            }
        } else {
            lv_label_set_text(s_wifi_scan_status,
                              "PASSWORD READY - TAP UPDATE & CONNECT");
        }
        dismiss_wifi_keyboard();
        lv_obj_set_style_border_color(s_wifi_password_textarea,
                                      lv_color_hex(UI_COLOR_BORDER), 0);
        lv_obj_set_style_border_color(s_wifi_postcode_textarea,
                                      lv_color_hex(UI_COLOR_BORDER), 0);
    } else if (strcmp(text, LV_SYMBOL_CLOSE) == 0) {
        dismiss_wifi_keyboard();
        lv_obj_set_style_border_color(s_wifi_password_textarea,
                                      lv_color_hex(UI_COLOR_BORDER), 0);
        lv_obj_set_style_border_color(s_wifi_postcode_textarea,
                                      lv_color_hex(UI_COLOR_BORDER), 0);
    } else {
        lv_textarea_add_text(s_wifi_keyboard_target, text);
        update_wifi_keyboard_preview();
    }
}

static void wifi_keyboard_draw_cb(lv_event_t *event)
{
    lv_obj_draw_part_dsc_t *draw = lv_event_get_draw_part_dsc(event);
    if (!draw || draw->class_p != &lv_btnmatrix_class ||
        draw->type != LV_BTNMATRIX_DRAW_PART_BTN ||
        !draw->rect_dsc || !draw->label_dsc) {
        return;
    }
    const char *text = lv_btnmatrix_get_btn_text(
        lv_event_get_target(event), (uint16_t)draw->id);
    if (!text) {
        return;
    }
    bool pressed = lv_btnmatrix_get_selected_btn(lv_event_get_target(event)) ==
                   draw->id;
    if (strcmp(text, LV_SYMBOL_CLOSE) == 0) {
        draw->rect_dsc->bg_color = lv_color_hex(pressed ? 0xA00000 : 0xE00000);
        draw->rect_dsc->border_color = lv_color_hex(0xFF3B30);
        draw->rect_dsc->border_width = 1;
        draw->label_dsc->color = lv_color_hex(0xFFFFFF);
    } else if (strcmp(text, LV_SYMBOL_OK) == 0) {
        draw->rect_dsc->bg_color = lv_color_hex(pressed ? 0x008C28 : 0x00C83C);
        draw->rect_dsc->border_color = lv_color_hex(0x39FF70);
        draw->rect_dsc->border_width = 1;
        draw->label_dsc->color = lv_color_hex(0xFFFFFF);
    }
}

static void wifi_scan_button_cb(lv_event_t *event)
{
    if (lv_event_get_code(event) == LV_EVENT_CLICKED) {
        start_wifi_scan();
    }
}

static void wifi_scan_task(void *argument)
{
    (void)argument;
    wifi_ap_record_t *access_points = calloc(
        WIFI_SCAN_MAX_APS, sizeof(*access_points));
    char *options = calloc(1, WIFI_SCAN_OPTIONS_SIZE);
    if (!access_points || !options) {
        free(access_points);
        free(options);
        lvgl_port_lock(0);
        s_wifi_scan_count = 0;
        s_wifi_scan_running = false;
        lv_dropdown_set_options(s_wifi_network_dropdown, "Scan unavailable");
        lv_label_set_text(s_wifi_scan_status, "NOT ENOUGH MEMORY TO SCAN");
        lv_obj_add_state(s_wifi_network_dropdown, LV_STATE_DISABLED);
        lv_obj_add_state(s_wifi_save_button, LV_STATE_DISABLED);
        lv_obj_clear_state(s_wifi_scan_button, LV_STATE_DISABLED);
        lv_label_set_text(lv_obj_get_child(s_wifi_scan_button, 0), "RESCAN");
        lvgl_port_unlock();
        vTaskDelete(NULL);
        return;
    }

    uint16_t result_count = WIFI_SCAN_MAX_APS;
    wifi_scan_config_t scan_config = {
        .show_hidden = false,
    };
    esp_err_t err = esp_wifi_scan_start(&scan_config, true);
    if (err == ESP_OK) {
        err = esp_wifi_scan_get_ap_records(&result_count, access_points);
    }

    uint8_t unique_count = 0;
    uint8_t selected_index = 0;
    bool saved_network_found = false;
    if (err == ESP_OK) {
        for (uint16_t i = 0; i < result_count && unique_count < WIFI_SCAN_MAX_APS; ++i) {
            const char *ssid = (const char *)access_points[i].ssid;
            if (!ssid[0]) {
                continue;
            }
            bool duplicate = false;
            for (uint8_t j = 0; j < unique_count; ++j) {
                if (strcmp(s_wifi_scan_ssids[j], ssid) == 0) {
                    duplicate = true;
                    break;
                }
            }
            if (duplicate) {
                continue;
            }
            strlcpy(s_wifi_scan_ssids[unique_count], ssid,
                    sizeof(s_wifi_scan_ssids[unique_count]));
            if (unique_count > 0) {
                strlcat(options, "\n", WIFI_SCAN_OPTIONS_SIZE);
            }
            strlcat(options, ssid, WIFI_SCAN_OPTIONS_SIZE);
            if (strcmp(ssid, s_config.ssid) == 0) {
                selected_index = unique_count;
                saved_network_found = true;
            }
            unique_count++;
        }
    }

    lvgl_port_lock(0);
    s_wifi_scan_count = unique_count;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "On-screen Wi-Fi scan failed: %s", esp_err_to_name(err));
        lv_dropdown_set_options(s_wifi_network_dropdown, "Scan failed");
        lv_label_set_text(s_wifi_scan_status, "SCAN FAILED - TAP RESCAN TO TRY AGAIN");
        lv_obj_add_state(s_wifi_network_dropdown, LV_STATE_DISABLED);
        lv_obj_add_state(s_wifi_save_button, LV_STATE_DISABLED);
    } else if (unique_count == 0) {
        lv_dropdown_set_options(s_wifi_network_dropdown, "No networks found");
        lv_label_set_text(s_wifi_scan_status, "NO LOCAL NETWORKS FOUND");
        lv_obj_add_state(s_wifi_network_dropdown, LV_STATE_DISABLED);
        lv_obj_add_state(s_wifi_save_button, LV_STATE_DISABLED);
    } else {
        lv_dropdown_set_options(s_wifi_network_dropdown, options);
        lv_dropdown_set_selected(s_wifi_network_dropdown, selected_index);
        lv_obj_clear_state(s_wifi_network_dropdown, LV_STATE_DISABLED);
        lv_obj_clear_state(s_wifi_save_button, LV_STATE_DISABLED);
        lv_label_set_text_fmt(s_wifi_scan_status, "%u NETWORK%s FOUND",
                              unique_count, unique_count == 1 ? "" : "S");
        if (!saved_network_found) {
            lv_textarea_set_text(s_wifi_password_textarea, "");
        }
    }
    s_wifi_scan_running = false;
    lv_obj_clear_state(s_wifi_scan_button, LV_STATE_DISABLED);
    lv_label_set_text(lv_obj_get_child(s_wifi_scan_button, 0), "RESCAN");
    lvgl_port_unlock();
    free(options);
    free(access_points);
    vTaskDelete(NULL);
}

static void create_wifi_settings_ui(lv_obj_t *screen)
{
    s_wifi_settings_overlay = lv_obj_create(screen);
    lv_obj_set_pos(s_wifi_settings_overlay, 0, 0);
    lv_obj_set_size(s_wifi_settings_overlay, LCD_H_RES, LCD_V_RES);
    lv_obj_set_style_bg_color(s_wifi_settings_overlay, lv_color_hex(0x000407), 0);
    lv_obj_set_style_bg_opa(s_wifi_settings_overlay, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_wifi_settings_overlay, 0, 0);
    lv_obj_set_style_pad_all(s_wifi_settings_overlay, 0, 0);
    lv_obj_clear_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_HIDDEN);

    lv_obj_t *panel = lv_obj_create(s_wifi_settings_overlay);
    lv_obj_set_pos(panel, 65, 24);
    lv_obj_set_size(panel, 670, 432);
    style_glass_panel(panel, UI_COLOR_PANEL, UI_COLOR_CYAN_DIM, 14);
    lv_obj_set_style_bg_opa(panel, LV_OPA_COVER, 0);
    lv_obj_set_style_shadow_width(panel, 0, 0);
    lv_obj_set_style_shadow_opa(panel, LV_OPA_TRANSP, 0);

    create_label(panel, "SETTINGS", 24, 16, 400,
                 &lv_font_montserrat_20, UI_COLOR_TEXT);
    create_label(panel, "SELECT A LOCAL WI-FI NETWORK - 2.4 GHZ ONLY", 24, 45, 470,
                 &lv_font_montserrat_14, UI_COLOR_CYAN);

    s_wifi_scan_button = create_settings_action_button(
        panel, 514, 58, 130, "RESCAN", UI_COLOR_CYAN);
    lv_obj_set_height(s_wifi_scan_button, 34);
    lv_obj_add_event_cb(s_wifi_scan_button, wifi_scan_button_cb,
                        LV_EVENT_CLICKED, NULL);

    create_label(panel, "NETWORK", 24, 76, 180,
                 &lv_font_montserrat_14, UI_COLOR_TEXT_SECONDARY);
    s_wifi_network_dropdown = lv_dropdown_create(panel);
    lv_obj_set_pos(s_wifi_network_dropdown, 24, 96);
    lv_obj_set_size(s_wifi_network_dropdown, 620, 42);
    lv_dropdown_set_options(s_wifi_network_dropdown, "Open settings to scan");
    lv_obj_set_style_bg_color(s_wifi_network_dropdown,
                              lv_color_hex(UI_COLOR_PANEL_ALT), 0);
    lv_obj_set_style_bg_opa(s_wifi_network_dropdown, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_wifi_network_dropdown,
                                  lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_width(s_wifi_network_dropdown, 1, 0);
    lv_obj_set_style_radius(s_wifi_network_dropdown, 8, 0);
    lv_obj_set_style_text_color(s_wifi_network_dropdown,
                                lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_wifi_network_dropdown, &lv_font_montserrat_14, 0);
    lv_obj_set_style_pad_left(s_wifi_network_dropdown, 14, 0);
    lv_obj_add_event_cb(s_wifi_network_dropdown, wifi_network_changed_cb,
                        LV_EVENT_VALUE_CHANGED, NULL);

    create_label(panel, "PASSWORD - MASKED ON SCREEN", 24, 146, 300,
                 &lv_font_montserrat_14, UI_COLOR_TEXT_SECONDARY);
    s_wifi_password_textarea = lv_textarea_create(panel);
    lv_obj_set_pos(s_wifi_password_textarea, 24, 166);
    lv_obj_set_size(s_wifi_password_textarea, 620, 42);
    lv_textarea_set_one_line(s_wifi_password_textarea, true);
    lv_textarea_set_password_mode(s_wifi_password_textarea, true);
    lv_textarea_set_max_length(s_wifi_password_textarea, 64);
    lv_textarea_set_placeholder_text(s_wifi_password_textarea,
                                     "Leave blank for an open network");
    lv_obj_set_style_bg_color(s_wifi_password_textarea,
                              lv_color_hex(UI_COLOR_PANEL_ALT), 0);
    lv_obj_set_style_bg_opa(s_wifi_password_textarea, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_wifi_password_textarea,
                                  lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_width(s_wifi_password_textarea, 1, 0);
    lv_obj_set_style_radius(s_wifi_password_textarea, 8, 0);
    lv_obj_set_style_text_color(s_wifi_password_textarea,
                                lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_wifi_password_textarea,
                               &lv_font_montserrat_14, 0);
    lv_obj_set_style_pad_left(s_wifi_password_textarea, 14, 0);
    lv_obj_add_event_cb(s_wifi_password_textarea, wifi_password_textarea_cb,
                        LV_EVENT_ALL, NULL);

    create_label(panel, "HOME POSTCODE", 24, 216, 180,
                 &lv_font_montserrat_14, UI_COLOR_TEXT_SECONDARY);
    s_wifi_postcode_textarea = lv_textarea_create(panel);
    lv_obj_set_pos(s_wifi_postcode_textarea, 24, 236);
    lv_obj_set_size(s_wifi_postcode_textarea, 620, 42);
    lv_textarea_set_one_line(s_wifi_postcode_textarea, true);
    lv_textarea_set_max_length(s_wifi_postcode_textarea, 8);
    lv_textarea_set_accepted_chars(
        s_wifi_postcode_textarea,
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789 ");
    lv_textarea_set_placeholder_text(s_wifi_postcode_textarea, "Example: S81 7NH");
    lv_obj_set_style_bg_color(s_wifi_postcode_textarea,
                              lv_color_hex(UI_COLOR_PANEL_ALT), 0);
    lv_obj_set_style_bg_opa(s_wifi_postcode_textarea, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(s_wifi_postcode_textarea,
                                  lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_width(s_wifi_postcode_textarea, 1, 0);
    lv_obj_set_style_radius(s_wifi_postcode_textarea, 8, 0);
    lv_obj_set_style_text_color(s_wifi_postcode_textarea,
                                lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_wifi_postcode_textarea,
                               &lv_font_montserrat_14, 0);
    lv_obj_set_style_pad_left(s_wifi_postcode_textarea, 14, 0);
    lv_obj_add_event_cb(s_wifi_postcode_textarea, wifi_postcode_textarea_cb,
                        LV_EVENT_ALL, NULL);

    s_wifi_scan_status = create_label(
        panel, "OPEN SETTINGS TO SCAN", 24, 304, 330,
        &lv_font_montserrat_14, UI_COLOR_TEXT_MUTED);
    lv_obj_set_style_text_align(s_wifi_scan_status, LV_TEXT_ALIGN_LEFT, 0);

    lv_obj_t *cancel_button = create_settings_action_button(
        panel, 150, 344, 150, "CANCEL", UI_COLOR_TEXT_SECONDARY);
    lv_obj_add_event_cb(cancel_button, wifi_settings_close_cb, LV_EVENT_CLICKED, NULL);
    s_wifi_save_button = create_settings_action_button(
        panel, 320, 344, 200, "UPDATE & CONNECT", UI_COLOR_GREEN);
    lv_obj_add_event_cb(s_wifi_save_button, wifi_settings_save_cb,
                        LV_EVENT_CLICKED, NULL);
}

static void live_glow_pulse_cb(void *object, int32_t opacity)
{
    lv_obj_set_style_bg_opa((lv_obj_t *)object, opacity, 0);
}

static void update_iss_pass_countdown(void)
{
    if (!s_iss_pass_label || !s_satellite_mutex ||
        xSemaphoreTake(s_satellite_mutex, 0) != pdTRUE) {
        return;
    }
    int64_t epoch_utc = s_n2yo_epoch_utc;
    int64_t epoch_us = s_n2yo_epoch_us;
    int64_t pass_start = s_iss_pass_start_utc;
    int64_t pass_end = s_iss_pass_end_utc;
    int max_elevation = (int)lroundf(s_iss_pass_max_elevation);
    bool pass_checked = s_iss_pass_checked;
    xSemaphoreGive(s_satellite_mutex);

    if (epoch_utc <= 0) {
        lv_label_set_text(s_iss_pass_label, "NEXT ISS PASS  AWAITING DATA");
        return;
    }
    if (pass_start <= 0) {
        lv_label_set_text(
            s_iss_pass_label,
            pass_checked ? "NO VISIBLE ISS PASS\nIN NEXT 10 DAYS"
                         : "NEXT ISS PASS  AWAITING DATA");
        return;
    }

    int64_t now_utc = epoch_utc +
        (esp_timer_get_time() - epoch_us) / 1000000;
    char text[64];
    if (now_utc >= pass_start && now_utc < pass_end) {
        int64_t remaining = pass_end - now_utc;
        snprintf(text, sizeof(text),
                 "ISS VISIBLE NOW  %02" PRId64 "M %02" PRId64 "S\n"
                 "MAX ELEVATION  %d DEG",
                 remaining / 60, remaining % 60, max_elevation);
    } else if (now_utc < pass_start) {
        int64_t remaining = pass_start - now_utc;
        if (remaining >= 86400) {
            snprintf(text, sizeof(text),
                     "NEXT ISS PASS  %" PRId64 "D %02" PRId64 "H %02" PRId64 "M\n"
                     "MAX ELEVATION  %d DEG",
                     remaining / 86400, (remaining / 3600) % 24,
                     (remaining / 60) % 60, max_elevation);
        } else {
            snprintf(text, sizeof(text),
                     "NEXT ISS PASS  %02" PRId64 "H %02" PRId64 "M %02" PRId64 "S\n"
                     "MAX ELEVATION  %d DEG",
                     remaining / 3600, (remaining / 60) % 60, remaining % 60,
                     max_elevation);
        }
    } else {
        strlcpy(text, "NEXT ISS PASS  REFRESHING", sizeof(text));
    }
    lv_label_set_text(s_iss_pass_label, text);
}

static void status_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (s_wifi_settings_overlay &&
        !lv_obj_has_flag(s_wifi_settings_overlay, LV_OBJ_FLAG_HIDDEN)) {
        return;
    }
    if (!s_status_label || !s_object_count_label || !s_update_label) {
        return;
    }
    int signal_percent = 0;
    int rssi = -100;
    int active_bars = 0;
    wifi_ap_record_t access_point = {0};
    if (s_sta_connected && esp_wifi_sta_get_ap_info(&access_point) == ESP_OK) {
        rssi = access_point.rssi;
        signal_percent = (rssi + 100) * 2;
        if (signal_percent < 0) signal_percent = 0;
        if (signal_percent > 100) signal_percent = 100;
        active_bars = signal_percent >= 80 ? 4 :
                      signal_percent >= 60 ? 3 :
                      signal_percent >= 35 ? 2 : 1;
    }
    for (int i = 0; i < 4; ++i) {
        lv_obj_set_style_bg_color(
            s_wifi_bars[i],
            lv_color_hex(i < active_bars ? UI_COLOR_CYAN : UI_COLOR_TEXT_MUTED), 0);
        lv_obj_set_style_bg_opa(s_wifi_bars[i], i < active_bars ? LV_OPA_COVER : LV_OPA_30, 0);
    }
    uint8_t object_count = 0;
    int64_t updated_us = 0;
    if (s_view_mode == VIEW_GLOBE) {
        if (s_satellite_mutex && xSemaphoreTake(s_satellite_mutex, 0) == pdTRUE) {
            object_count = s_satellite_track_count;
            updated_us = s_satellite_updated_us;
            xSemaphoreGive(s_satellite_mutex);
        }
        lv_label_set_text_fmt(s_object_count_label, "%u SATELLITES", object_count);
    } else {
        if (s_aircraft_mutex && xSemaphoreTake(s_aircraft_mutex, 0) == pdTRUE) {
            object_count = s_aircraft.count;
            updated_us = s_aircraft_updated_us;
            xSemaphoreGive(s_aircraft_mutex);
        }
        lv_label_set_text_fmt(s_object_count_label, "%u AIRCRAFT", object_count);
    }

    if (updated_us > 0) {
        int age = (int)((esp_timer_get_time() - updated_us) / 1000000);
        if (age < 60) {
            lv_label_set_text_fmt(s_update_label, "UPDATED %ds", age);
        } else {
            lv_label_set_text_fmt(s_update_label, "UPDATED %dm", age / 60);
        }
    } else {
        lv_label_set_text(s_update_label, "AWAITING DATA");
    }
    int64_t freshness_limit_us = s_view_mode == VIEW_GLOBE
        ? (int64_t)(SATELLITE_REFRESH_MS + 120000) * 1000
        : (int64_t)(AIRCRAFT_REFRESH_MS * 3) * 1000;
    bool data_live = s_sta_connected && updated_us > 0 &&
        esp_timer_get_time() - updated_us <= freshness_limit_us;
    lv_color_t live_color =
        lv_color_hex(data_live ? UI_COLOR_GREEN : 0xFF4058);
    lv_obj_set_style_bg_color(s_live_dot, live_color, 0);
    lv_obj_set_style_bg_color(s_live_dot_glow, live_color, 0);
    update_iss_pass_countdown();
}

static void create_globe_ui(void)
{
    lv_obj_t *screen = lv_scr_act();
    lv_obj_set_style_bg_color(screen, lv_color_hex(UI_COLOR_BACKGROUND), 0);
    lv_obj_clear_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    size_t canvas_size = GLOBE_SIZE * GLOBE_SIZE * sizeof(lv_color_t);
    s_globe_buffer = heap_caps_calloc(
        1, canvas_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_globe_base_buffer = heap_caps_calloc(
        1, canvas_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_radar_buffer = heap_caps_calloc(
        1, canvas_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_globe_buffer || !s_globe_base_buffer || !s_radar_buffer) {
        ESP_LOGE(TAG, "Could not allocate globe and radar canvases");
        return;
    }

    s_globe = lv_canvas_create(screen);
    lv_obj_set_pos(s_globe, UI_CANVAS_X, UI_CANVAS_Y);
    lv_obj_set_size(s_globe, GLOBE_SIZE, GLOBE_SIZE);
    lv_canvas_set_buffer(s_globe, s_globe_buffer, GLOBE_SIZE, GLOBE_SIZE,
                         LV_IMG_CF_TRUE_COLOR);
    lv_obj_clear_flag(s_globe, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_globe, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_globe, globe_touch_cb, LV_EVENT_ALL, NULL);

    s_radar = lv_canvas_create(screen);
    lv_obj_set_pos(s_radar, UI_CANVAS_X, UI_CANVAS_Y);
    lv_obj_set_size(s_radar, GLOBE_SIZE, GLOBE_SIZE);
    lv_canvas_set_buffer(s_radar, s_radar_buffer, GLOBE_SIZE, GLOBE_SIZE,
                         LV_IMG_CF_TRUE_COLOR);
    lv_obj_clear_flag(s_radar, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_radar, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_radar, radar_touch_cb, LV_EVENT_ALL, NULL);

    lv_obj_t *information_panel = lv_obj_create(screen);
    lv_obj_set_pos(information_panel, 12, 66);
    lv_obj_set_size(information_panel, 306, 336);
    style_glass_panel(information_panel, UI_COLOR_PANEL, UI_COLOR_BORDER, 13);

    lv_obj_t *top_bar = lv_obj_create(screen);
    lv_obj_set_pos(top_bar, 8, 6);
    lv_obj_set_size(top_bar, 784, UI_TOP_BAR_HEIGHT);
    style_glass_panel(top_bar, 0x041018, UI_COLOR_BORDER, 10);

    s_mode_label = create_label(top_bar, "ORBITAL VIEW / LIVE", 14, 13, 190,
                                &lv_font_montserrat_14, UI_COLOR_CYAN);
    s_live_dot_glow = lv_obj_create(top_bar);
    lv_obj_set_pos(s_live_dot_glow, 193, 14);
    lv_obj_set_size(s_live_dot_glow, 14, 14);
    lv_obj_set_style_radius(s_live_dot_glow, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_live_dot_glow, lv_color_hex(0xFF4058), 0);
    lv_obj_set_style_bg_opa(s_live_dot_glow, LV_OPA_30, 0);
    lv_obj_set_style_border_width(s_live_dot_glow, 0, 0);
    lv_obj_set_style_pad_all(s_live_dot_glow, 0, 0);
    lv_obj_clear_flag(s_live_dot_glow, LV_OBJ_FLAG_SCROLLABLE);
    lv_anim_t live_animation;
    lv_anim_init(&live_animation);
    lv_anim_set_var(&live_animation, s_live_dot_glow);
    lv_anim_set_exec_cb(&live_animation, live_glow_pulse_cb);
    lv_anim_set_values(&live_animation, LV_OPA_10, LV_OPA_50);
    lv_anim_set_time(&live_animation, 900);
    lv_anim_set_playback_time(&live_animation, 900);
    lv_anim_set_repeat_count(&live_animation, LV_ANIM_REPEAT_INFINITE);
    lv_anim_start(&live_animation);

    s_live_dot = lv_obj_create(top_bar);
    lv_obj_set_pos(s_live_dot, 196, 17);
    lv_obj_set_size(s_live_dot, 8, 8);
    lv_obj_set_style_radius(s_live_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_live_dot, lv_color_hex(0xFF4058), 0);
    lv_obj_set_style_bg_opa(s_live_dot, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(s_live_dot, 0, 0);
    lv_obj_set_style_pad_all(s_live_dot, 0, 0);
    lv_obj_clear_flag(s_live_dot, LV_OBJ_FLAG_SCROLLABLE);

    const int separator_x[] = {214, 306, 674};
    for (int i = 0; i < 3; ++i) {
        lv_obj_t *separator = lv_obj_create(top_bar);
        lv_obj_set_pos(separator, separator_x[i], 9);
        lv_obj_set_size(separator, 1, 24);
        lv_obj_set_style_bg_color(separator, lv_color_hex(UI_COLOR_BORDER), 0);
        lv_obj_set_style_bg_opa(separator, LV_OPA_70, 0);
        lv_obj_set_style_border_width(separator, 0, 0);
        lv_obj_set_style_pad_all(separator, 0, 0);
    }

    for (int i = 0; i < 4; ++i) {
        s_wifi_bars[i] = lv_obj_create(top_bar);
        lv_obj_set_pos(s_wifi_bars[i], 690 + i * 7, 27 - i * 4);
        lv_obj_set_size(s_wifi_bars[i], 4, 6 + i * 4);
        lv_obj_set_style_border_width(s_wifi_bars[i], 0, 0);
        lv_obj_set_style_radius(s_wifi_bars[i], 1, 0);
        lv_obj_set_style_bg_color(s_wifi_bars[i], lv_color_hex(UI_COLOR_TEXT_MUTED), 0);
        lv_obj_set_style_pad_all(s_wifi_bars[i], 0, 0);
    }
    lv_obj_t *settings_button = lv_btn_create(top_bar);
    lv_obj_set_pos(settings_button, 736, 5);
    lv_obj_set_size(settings_button, 38, 32);
    lv_obj_set_style_bg_opa(settings_button, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(settings_button, 0, 0);
    lv_obj_set_style_outline_width(settings_button, 0, 0);
    lv_obj_set_style_shadow_width(settings_button, 0, 0);
    lv_obj_set_style_pad_all(settings_button, 0, 0);
    lv_obj_set_style_bg_opa(settings_button, LV_OPA_20, LV_STATE_PRESSED);
    lv_obj_add_event_cb(settings_button, wifi_settings_button_cb,
                        LV_EVENT_CLICKED, NULL);
    lv_obj_t *settings_icon = lv_label_create(settings_button);
    lv_label_set_text(settings_icon, LV_SYMBOL_SETTINGS);
    lv_obj_set_style_text_font(settings_icon, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(settings_icon, lv_color_hex(UI_COLOR_CYAN), 0);
    lv_obj_center(settings_icon);

    s_status_label = create_label(top_bar, "", 0, 0, 1,
                                  &lv_font_montserrat_14, UI_COLOR_TEXT_SECONDARY);
    lv_obj_add_flag(s_status_label, LV_OBJ_FLAG_HIDDEN);
    s_wifi_label = s_status_label;
    s_object_count_label = create_label(top_bar, "0 SATELLITES", 326, 13, 196,
                                        &lv_font_montserrat_14, UI_COLOR_CYAN);
    lv_obj_set_style_text_align(s_object_count_label, LV_TEXT_ALIGN_CENTER, 0);
    s_update_label = create_label(top_bar, "AWAITING DATA", 526, 13, 136,
                                  &lv_font_montserrat_14, UI_COLOR_TEXT_MUTED);
    lv_obj_set_style_text_align(s_update_label, LV_TEXT_ALIGN_RIGHT, 0);

    s_radar_north_label = lv_label_create(screen);
    lv_label_set_text(s_radar_north_label, "N");
    lv_obj_set_pos(s_radar_north_label, 562, 68);
    lv_obj_set_style_text_color(s_radar_north_label,
                                lv_color_hex(UI_COLOR_AMBER), 0);
    lv_obj_set_style_text_font(s_radar_north_label, &lv_font_montserrat_16, 0);
    lv_obj_add_flag(s_radar_north_label, LV_OBJ_FLAG_HIDDEN);

    s_radar_east_label = create_label(screen, "E", 716, 224, 20,
                                      &lv_font_montserrat_16, UI_COLOR_AMBER);
    s_radar_south_label = create_label(screen, "S", 562, 376, 20,
                                       &lv_font_montserrat_16, UI_COLOR_AMBER);
    s_radar_west_label = create_label(screen, "W", 408, 224, 20,
                                      &lv_font_montserrat_16, UI_COLOR_AMBER);
    lv_obj_add_flag(s_radar_east_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_radar_south_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_flag(s_radar_west_label, LV_OBJ_FLAG_HIDDEN);

    s_home_label = lv_label_create(screen);
    lv_label_set_text(s_home_label, "HOME");
    lv_obj_set_style_text_color(s_home_label, lv_color_hex(UI_COLOR_AMBER), 0);
    lv_obj_set_style_text_font(s_home_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(s_home_label, lv_color_hex(0x160B03), 0);
    lv_obj_set_style_bg_opa(s_home_label, LV_OPA_80, 0);
    lv_obj_set_style_border_color(s_home_label, lv_color_hex(0x8A480E), 0);
    lv_obj_set_style_border_width(s_home_label, 1, 0);
    lv_obj_set_style_radius(s_home_label, 6, 0);
    lv_obj_set_style_pad_left(s_home_label, 5, 0);
    lv_obj_set_style_pad_right(s_home_label, 5, 0);
    lv_obj_set_style_pad_top(s_home_label, 2, 0);
    lv_obj_set_style_pad_bottom(s_home_label, 2, 0);
    lv_obj_set_style_shadow_color(s_home_label, lv_color_hex(UI_COLOR_AMBER), 0);
    lv_obj_set_style_shadow_opa(s_home_label, LV_OPA_30, 0);
    lv_obj_set_style_shadow_width(s_home_label, 8, 0);
    lv_obj_add_flag(s_home_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(s_home_label);

    s_iss_label = lv_label_create(screen);
    lv_label_set_text(s_iss_label, "ISS");
    lv_obj_set_style_text_color(s_iss_label, lv_color_hex(UI_COLOR_AMBER), 0);
    lv_obj_set_style_text_font(s_iss_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(s_iss_label, lv_color_hex(0x160B03), 0);
    lv_obj_set_style_bg_opa(s_iss_label, LV_OPA_70, 0);
    lv_obj_set_style_radius(s_iss_label, 5, 0);
    lv_obj_set_style_pad_left(s_iss_label, 4, 0);
    lv_obj_set_style_pad_right(s_iss_label, 4, 0);
    lv_obj_set_style_pad_top(s_iss_label, 1, 0);
    lv_obj_set_style_pad_bottom(s_iss_label, 1, 0);
    lv_obj_add_flag(s_iss_label, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_iss_label, satellite_label_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)ISS_NORAD_ID);
    lv_obj_move_foreground(s_iss_label);

    s_tiangong_label = lv_label_create(screen);
    lv_label_set_text(s_tiangong_label, "TIANGONG");
    lv_obj_set_style_text_color(s_tiangong_label, lv_color_hex(UI_COLOR_PURPLE), 0);
    lv_obj_set_style_text_font(s_tiangong_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_bg_color(s_tiangong_label, lv_color_hex(0x100719), 0);
    lv_obj_set_style_bg_opa(s_tiangong_label, LV_OPA_70, 0);
    lv_obj_set_style_radius(s_tiangong_label, 5, 0);
    lv_obj_set_style_pad_left(s_tiangong_label, 4, 0);
    lv_obj_set_style_pad_right(s_tiangong_label, 4, 0);
    lv_obj_set_style_pad_top(s_tiangong_label, 1, 0);
    lv_obj_set_style_pad_bottom(s_tiangong_label, 1, 0);
    lv_obj_add_flag(s_tiangong_label, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_tiangong_label, satellite_label_cb, LV_EVENT_CLICKED,
                        (void *)(intptr_t)TIANGONG_NORAD_ID);
    lv_obj_move_foreground(s_tiangong_label);

    s_title_label = lv_label_create(screen);
    lv_label_set_text(s_title_label, "SATELLITES");
    lv_obj_set_pos(s_title_label, 28, 82);
    lv_obj_set_width(s_title_label, 260);
    lv_obj_set_style_text_align(s_title_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_title_label, lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_title_label, &lv_font_montserrat_28, 0);

    s_hint_label = lv_label_create(screen);
    lv_label_set_text(s_hint_label, "DRAG TO ROTATE\nPINCH OR +/- TO ZOOM");
    lv_obj_set_pos(s_hint_label, 28, 126);
    lv_obj_set_width(s_hint_label, 260);
    lv_obj_set_style_text_align(s_hint_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_hint_label, lv_color_hex(UI_COLOR_TEXT_SECONDARY), 0);
    lv_obj_set_style_text_font(s_hint_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_line_space(s_hint_label, 3, 0);

    lv_obj_t *summary_card = lv_obj_create(screen);
    lv_obj_set_pos(summary_card, 26, 174);
    lv_obj_set_size(summary_card, 278, 122);
    style_glass_panel(summary_card, UI_COLOR_PANEL_ALT, UI_COLOR_BORDER, 12);
    s_summary_header_label = create_label(
        summary_card, "LIVE SATELLITE TRACKING", 14, 11, 248,
        &lv_font_montserrat_14, UI_COLOR_PURPLE);
    lv_obj_set_style_text_align(s_summary_header_label, LV_TEXT_ALIGN_CENTER, 0);

    s_satellite_label = lv_label_create(summary_card);
    lv_label_set_text(s_satellite_label, "SATELLITES\nN2YO KEY REQUIRED");
    lv_obj_set_pos(s_satellite_label, 14, 35);
    lv_obj_set_width(s_satellite_label, 248);
    lv_obj_set_style_text_color(s_satellite_label, lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_satellite_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_line_space(s_satellite_label, 3, 0);
    lv_obj_set_style_text_align(s_satellite_label, LV_TEXT_ALIGN_CENTER, 0);

    s_iss_pass_label = create_label(
        summary_card, "NEXT ISS PASS  AWAITING DATA", 14, 83, 248,
        &lv_font_montserrat_14, UI_COLOR_AMBER);
    lv_obj_set_style_text_line_space(s_iss_pass_label, 1, 0);
    lv_obj_set_style_text_align(s_iss_pass_label, LV_TEXT_ALIGN_CENTER, 0);

    s_aircraft_label = lv_label_create(summary_card);
    lv_label_set_text(s_aircraft_label, "AIRCRAFT\nWAITING FOR LOCATION");
    lv_obj_set_pos(s_aircraft_label, 14, 35);
    lv_obj_set_width(s_aircraft_label, 248);
    lv_obj_set_style_text_color(s_aircraft_label, lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_aircraft_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_line_space(s_aircraft_label, 2, 0);
    lv_obj_set_style_text_align(s_aircraft_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_recolor(s_aircraft_label, true);
    lv_obj_add_flag(s_aircraft_label, LV_OBJ_FLAG_HIDDEN);

    create_starlink_toggle_button(screen);
    create_trails_toggle_button(screen);
    s_home_button = create_tracking_button(
        screen, 26, "HOME", CONTROL_HOME, UI_COLOR_AMBER);
    s_iss_button = create_tracking_button(
        screen, 122, "ISS", CONTROL_ISS, UI_COLOR_CYAN);
    s_tiangong_button = create_tracking_button(
        screen, 218, "TIANGONG", CONTROL_TIANGONG, UI_COLOR_PURPLE);
    s_plus_button = create_floating_button(screen, 128, "+", CONTROL_ZOOM_IN);
    s_minus_button = create_floating_button(screen, 176, "-", CONTROL_ZOOM_OUT);

    lv_obj_t *navigation_dock = lv_obj_create(screen);
    lv_obj_set_pos(navigation_dock, 8, 414);
    lv_obj_set_size(navigation_dock, 784, 62);
    style_glass_panel(navigation_dock, 0x030D14, UI_COLOR_BORDER, 12);
    lv_obj_set_style_shadow_opa(navigation_dock, LV_OPA_20, 0);

    s_globe_tab = create_nav_button(screen, 12, "SATELLITE", VIEW_GLOBE);
    s_radar_tab = create_nav_button(screen, 406, "RADAR", VIEW_RADAR);
    style_nav_button(s_globe_tab, true);

    s_detail_panel = lv_obj_create(screen);
    lv_obj_set_pos(s_detail_panel, 140, 126);
    lv_obj_set_size(s_detail_panel, 520, 202);
    style_glass_panel(s_detail_panel, UI_COLOR_PANEL_ALT, UI_COLOR_CYAN, 14);
    lv_obj_set_style_shadow_opa(s_detail_panel, LV_OPA_30, 0);
    lv_obj_set_style_shadow_width(s_detail_panel, 18, 0);
    lv_obj_add_flag(s_detail_panel, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_HIDDEN);
    lv_obj_add_event_cb(s_detail_panel, detail_panel_cb, LV_EVENT_CLICKED, NULL);

    s_detail_title = create_label(s_detail_panel, "", 20, 16, 480,
                                  &lv_font_montserrat_20, UI_COLOR_TEXT);
    lv_obj_set_style_text_align(s_detail_title, LV_TEXT_ALIGN_CENTER, 0);
    s_detail_subtitle = create_label(s_detail_panel, "", 20, 44, 480,
                                     &lv_font_montserrat_14, UI_COLOR_AMBER);
    lv_obj_set_style_text_align(s_detail_subtitle, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_t *detail_rule = lv_obj_create(s_detail_panel);
    lv_obj_set_pos(detail_rule, 36, 70);
    lv_obj_set_size(detail_rule, 448, 1);
    lv_obj_set_style_bg_color(detail_rule, lv_color_hex(UI_COLOR_BORDER), 0);
    lv_obj_set_style_border_width(detail_rule, 0, 0);
    for (int i = 0; i < 3; ++i) {
        int x = 18 + i * 166;
        s_detail_field_labels[i] = create_label(
            s_detail_panel, "", x, 84, 152, &lv_font_montserrat_14,
            i == 0 ? UI_COLOR_CYAN : i == 1 ? UI_COLOR_GREEN : UI_COLOR_PURPLE);
        lv_obj_set_style_text_align(s_detail_field_labels[i], LV_TEXT_ALIGN_CENTER, 0);
        s_detail_field_values[i] = create_label(
            s_detail_panel, "", x, 108, 152, &lv_font_montserrat_16, UI_COLOR_TEXT);
        lv_obj_set_style_text_align(s_detail_field_values[i], LV_TEXT_ALIGN_CENTER, 0);
    }
    s_detail_route_label = create_label(
        s_detail_panel, "FLIGHT ROUTE", 20, 136, 480,
        &lv_font_montserrat_14, UI_COLOR_AMBER);
    lv_obj_set_style_text_align(s_detail_route_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_add_flag(s_detail_route_label, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < 2; ++i) {
        int y = 158 + i * 27;
        s_detail_route_kind[i] = create_label(
            s_detail_panel, i == 0 ? "DEPARTURE" : "ARRIVAL",
            22, y, 104, &lv_font_montserrat_14,
            i == 0 ? UI_COLOR_CYAN : UI_COLOR_PURPLE);
        lv_obj_set_style_text_align(s_detail_route_kind[i], LV_TEXT_ALIGN_RIGHT, 0);
        s_detail_route_code[i] = create_label(
            s_detail_panel, "---", 136, y, 48,
            &lv_font_montserrat_14, UI_COLOR_AMBER);
        lv_obj_set_style_text_align(s_detail_route_code[i], LV_TEXT_ALIGN_CENTER, 0);
        s_detail_route_name[i] = create_label(
            s_detail_panel, "", 224, y, 274,
            &lv_font_montserrat_14, UI_COLOR_TEXT);
        lv_obj_set_style_text_align(s_detail_route_name[i], LV_TEXT_ALIGN_LEFT, 0);
        s_detail_route_flag_frame[i] = lv_obj_create(s_detail_panel);
        lv_obj_set_pos(s_detail_route_flag_frame[i], 188, y - 2);
        lv_obj_set_size(s_detail_route_flag_frame[i], 28, 20);
        style_glass_panel(s_detail_route_flag_frame[i], 0x0A1219,
                          i == 0 ? UI_COLOR_CYAN : UI_COLOR_PURPLE, 5);
        lv_obj_set_style_pad_all(s_detail_route_flag_frame[i], 0, 0);
        lv_obj_clear_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(s_detail_route_flag_frame[i], LV_OBJ_FLAG_HIDDEN);
        s_detail_route_flag_img[i] = lv_img_create(s_detail_route_flag_frame[i]);
        lv_obj_center(s_detail_route_flag_img[i]);
        lv_obj_add_flag(s_detail_route_flag_img[i], LV_OBJ_FLAG_HIDDEN);
        s_detail_route_flag_label[i] = lv_label_create(s_detail_route_flag_frame[i]);
        lv_label_set_text(s_detail_route_flag_label[i], "--");
        lv_obj_set_style_text_font(s_detail_route_flag_label[i], &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(s_detail_route_flag_label[i], lv_color_hex(UI_COLOR_TEXT), 0);
        lv_obj_center(s_detail_route_flag_label[i]);
        lv_obj_add_flag(s_detail_route_kind[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_detail_route_code[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_detail_route_name[i], LV_OBJ_FLAG_HIDDEN);
    }
    s_detail_logo_frame = lv_obj_create(s_detail_panel);
    lv_obj_set_pos(s_detail_logo_frame, 30, 18);
    lv_obj_set_size(s_detail_logo_frame, 72, 34);
    style_glass_panel(s_detail_logo_frame, 0x0E1822, UI_COLOR_CYAN, 7);
    lv_obj_set_style_pad_all(s_detail_logo_frame, 0, 0);
    lv_obj_set_style_shadow_width(s_detail_logo_frame, 8, 0);
    lv_obj_set_style_shadow_opa(s_detail_logo_frame, LV_OPA_20, 0);
    lv_obj_clear_flag(s_detail_logo_frame, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(s_detail_logo_frame, LV_OBJ_FLAG_HIDDEN);
    s_detail_logo_img = lv_img_create(s_detail_logo_frame);
    lv_obj_center(s_detail_logo_img);
    lv_obj_add_flag(s_detail_logo_img, LV_OBJ_FLAG_HIDDEN);
    s_detail_logo_label = lv_label_create(s_detail_logo_frame);
    lv_label_set_text(s_detail_logo_label, "---");
    lv_obj_set_style_text_font(s_detail_logo_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_detail_logo_label, lv_color_hex(UI_COLOR_TEXT), 0);
    lv_obj_center(s_detail_logo_label);
    s_detail_footer = create_label(s_detail_panel, "TAP ANYWHERE TO CLOSE", 20, 166, 480,
                                   &lv_font_montserrat_14, UI_COLOR_TEXT_MUTED);
    lv_obj_set_style_text_align(s_detail_footer, LV_TEXT_ALIGN_CENTER, 0);
    s_detail_hide_timer =
        lv_timer_create(detail_hide_timer_cb, DETAIL_AUTO_HIDE_MS, NULL);
    lv_timer_pause(s_detail_hide_timer);

    for (int i = 0; i < 6; ++i) {
        s_aircraft_plot_labels[i] = create_label(
            screen, "", 0, 0, 110, &lv_font_montserrat_14, UI_COLOR_TEXT_SECONDARY);
        s_aircraft_plot_indices[i] = UINT8_MAX;
        lv_obj_add_flag(s_aircraft_plot_labels[i], LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_pad_all(s_aircraft_plot_labels[i], 5, 0);
        lv_obj_add_event_cb(s_aircraft_plot_labels[i], aircraft_label_touch_cb,
                            LV_EVENT_CLICKED, (void *)(intptr_t)i);
        lv_obj_add_flag(s_aircraft_plot_labels[i], LV_OBJ_FLAG_HIDDEN);
    }
    lv_obj_move_foreground(s_home_button);
    lv_obj_move_foreground(s_iss_button);
    lv_obj_move_foreground(s_tiangong_button);
    lv_obj_move_foreground(s_plus_button);
    lv_obj_move_foreground(s_minus_button);
    lv_obj_move_foreground(s_globe_tab);
    lv_obj_move_foreground(s_radar_tab);
    lv_obj_move_foreground(s_detail_panel);
    create_wifi_settings_ui(screen);

    render_radar();
    set_view_mode(VIEW_GLOBE);
    lv_timer_create(globe_timer_cb, 33, NULL);
    lv_timer_create(status_timer_cb, 2000, NULL);
}

static esp_err_t lvgl_init(void)
{
    const lvgl_port_cfg_t port_cfg = {
        .task_priority = 4,
        .task_stack = 8192,
        .task_affinity = 1,
        .task_max_sleep_ms = 10,
        .timer_period_ms = 5,
    };
    ESP_RETURN_ON_ERROR(lvgl_port_init(&port_cfg), TAG, "LVGL port failed");
    lv_extra_init();

    const lvgl_port_display_cfg_t display_cfg = {
        .panel_handle = s_lcd_panel,
        .buffer_size = LCD_H_RES * LCD_DRAW_BUFFER_LINES,
        .double_buffer = true,
        .hres = LCD_H_RES,
        .vres = LCD_V_RES,
        .monochrome = false,
        .rotation = {
            .swap_xy = false,
            .mirror_x = false,
            .mirror_y = false,
        },
        .flags = {
            .buff_dma = true,
            .buff_spiram = true,
            .direct_mode = false,
        },
    };
    const lvgl_port_display_rgb_cfg_t rgb_cfg = {
        .flags = {
            .bb_mode = true,
            .avoid_tearing = false,
        },
    };
    s_display = lvgl_port_add_disp_rgb(&display_cfg, &rgb_cfg);
    ESP_RETURN_ON_FALSE(s_display, ESP_FAIL, TAG, "LVGL display add failed");

    lvgl_port_lock(0);
    lv_indev_drv_init(&s_touch_driver);
    s_touch_driver.type = LV_INDEV_TYPE_POINTER;
    s_touch_driver.disp = s_display;
    s_touch_driver.read_cb = touchpad_read;
    ESP_RETURN_ON_FALSE(lv_indev_drv_register(&s_touch_driver), ESP_FAIL, TAG,
                        "LVGL touch add failed");
    create_globe_ui();
    lv_refr_now(s_display);
    lvgl_port_unlock();
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(LCD_GPIO_BACKLIGHT, 1);
    return ESP_OK;
}

static void nvs_get_string(nvs_handle_t nvs, const char *key, char *out, size_t size)
{
    size_t required = size;
    if (nvs_get_str(nvs, key, out, &required) != ESP_OK) {
        out[0] = '\0';
    }
}

static void load_config(void)
{
    memset(&s_config, 0, sizeof(s_config));
    nvs_handle_t nvs;
    if (nvs_open("wifi", NVS_READONLY, &nvs) == ESP_OK) {
        nvs_get_string(nvs, "ssid", s_config.ssid, sizeof(s_config.ssid));
        nvs_get_string(nvs, "pass", s_config.password, sizeof(s_config.password));
        nvs_get_string(nvs, "postcode", s_config.postcode, sizeof(s_config.postcode));
        nvs_get_string(nvs, "n2yo_key", s_config.n2yo_key, sizeof(s_config.n2yo_key));
        nvs_get_string(nvs, "avstack_key", s_config.aviationstack_key,
                       sizeof(s_config.aviationstack_key));
        if (nvs_get_i32(nvs, "latitude", &s_config.latitude_e6) == ESP_OK &&
            nvs_get_i32(nvs, "longitude", &s_config.longitude_e6) == ESP_OK) {
            s_config.location_valid = true;
        }
        nvs_close(nvs);
    }
}

static void save_config(void)
{
    nvs_handle_t nvs;
    ESP_ERROR_CHECK(nvs_open("wifi", NVS_READWRITE, &nvs));
    ESP_ERROR_CHECK(nvs_set_str(nvs, "ssid", s_config.ssid));
    ESP_ERROR_CHECK(nvs_set_str(nvs, "pass", s_config.password));
    ESP_ERROR_CHECK(nvs_set_str(nvs, "postcode", s_config.postcode));
    ESP_ERROR_CHECK(nvs_set_str(nvs, "n2yo_key", s_config.n2yo_key));
    ESP_ERROR_CHECK(nvs_set_str(nvs, "avstack_key", s_config.aviationstack_key));
    if (s_config.location_valid) {
        ESP_ERROR_CHECK(nvs_set_i32(nvs, "latitude", s_config.latitude_e6));
        ESP_ERROR_CHECK(nvs_set_i32(nvs, "longitude", s_config.longitude_e6));
    } else {
        nvs_erase_key(nvs, "latitude");
        nvs_erase_key(nvs, "longitude");
    }
    ESP_ERROR_CHECK(nvs_commit(nvs));
    nvs_close(nvs);
}

typedef struct {
    char *data;
    size_t length;
    size_t capacity;
} http_response_t;

static esp_err_t postcode_http_event(esp_http_client_event_t *event)
{
    if (event->event_id != HTTP_EVENT_ON_DATA || !event->user_data) {
        return ESP_OK;
    }
    http_response_t *response = event->user_data;
    size_t available = response->capacity - response->length - 1;
    size_t copy_length = event->data_len < available ? event->data_len : available;
    memcpy(response->data + response->length, event->data, copy_length);
    response->length += copy_length;
    response->data[response->length] = '\0';
    return ESP_OK;
}

static bool geocode_postcode(void)
{
    if (!s_config.postcode[0]) {
        return false;
    }
    char compact[8] = {0};
    size_t position = 0;
    for (const char *p = s_config.postcode; *p && position < sizeof(compact) - 1; ++p) {
        if (!isspace((unsigned char)*p)) {
            compact[position++] = *p;
        }
    }
    char url[128];
    snprintf(url, sizeof(url), "https://api.postcodes.io/postcodes/%s", compact);
    char *body = calloc(1, POSTCODE_RESPONSE_SIZE);
    if (!body) {
        return false;
    }
    http_response_t response = {
        .data = body,
        .capacity = POSTCODE_RESPONSE_SIZE,
    };
    esp_http_client_config_t config = {
        .url = url,
        .event_handler = postcode_http_event,
        .user_data = &response,
        .cert_pem = POSTCODES_IO_CA,
        .timeout_ms = 10000,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    esp_err_t err = client ? esp_http_client_perform(client) : ESP_ERR_NO_MEM;
    int status = client ? esp_http_client_get_status_code(client) : 0;
    if (client) {
        esp_http_client_cleanup(client);
    }
    if (err != ESP_OK || status != 200) {
        ESP_LOGE(TAG, "Postcode lookup failed: %s, HTTP %d", esp_err_to_name(err), status);
        free(body);
        return false;
    }

    cJSON *root = cJSON_Parse(body);
    cJSON *result = root ? cJSON_GetObjectItemCaseSensitive(root, "result") : NULL;
    cJSON *latitude = result ? cJSON_GetObjectItemCaseSensitive(result, "latitude") : NULL;
    cJSON *longitude = result ? cJSON_GetObjectItemCaseSensitive(result, "longitude") : NULL;
    bool valid = cJSON_IsNumber(latitude) && cJSON_IsNumber(longitude);
    if (valid) {
        s_config.latitude_e6 = (int32_t)lround(latitude->valuedouble * 1000000.0);
        s_config.longitude_e6 = (int32_t)lround(longitude->valuedouble * 1000000.0);
        s_config.location_valid = true;
        save_config();
        ESP_LOGI(TAG, "Postcode %s resolved to %.6f, %.6f", s_config.postcode,
                 latitude->valuedouble, longitude->valuedouble);
    } else {
        ESP_LOGE(TAG, "Postcode response did not contain coordinates");
    }
    cJSON_Delete(root);
    free(body);
    return valid;
}

#define HTTP_GET_MAX_ATTEMPTS 3

/* TLS handshakes against these hosts fail intermittently -- not tied to a
 * specific host's certificate chain (confirmed by logging: the same host
 * succeeds most of the time and different hosts fail at different moments),
 * consistent with a transient resource hiccup rather than a real trust
 * problem. Retrying a couple of times resolves it in practice, so we retry
 * connection/handshake failures here rather than at every call site. A real
 * 404 (resource genuinely doesn't exist) is not retried. */
static bool http_get_response(const char *url, size_t capacity, const char *certificate,
                              http_response_t *response, int *out_status)
{
    for (int attempt = 1; attempt <= HTTP_GET_MAX_ATTEMPTS; ++attempt) {
        if (attempt > 1) {
            vTaskDelay(pdMS_TO_TICKS(600));
        }
        if (!s_http_mutex ||
            xSemaphoreTake(s_http_mutex, pdMS_TO_TICKS(30000)) != pdTRUE) {
            ESP_LOGE(TAG, "HTTP request timed out waiting for TLS access");
            return false;
        }
        char *body = heap_caps_calloc(1, capacity, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!body) {
            xSemaphoreGive(s_http_mutex);
            return false;
        }
        response->data = body;
        response->length = 0;
        response->capacity = capacity;
        esp_http_client_config_t config = {
            .url = url,
            .event_handler = postcode_http_event,
            .user_data = response,
            .cert_pem = certificate,
            .crt_bundle_attach = certificate ? NULL : esp_crt_bundle_attach,
            .timeout_ms = 15000,
            .buffer_size = 2048,
        };
        esp_http_client_handle_t client = esp_http_client_init(&config);
        esp_err_t err = client ? esp_http_client_perform(client) : ESP_ERR_NO_MEM;
        int status = client ? esp_http_client_get_status_code(client) : 0;
        if (client) {
            esp_http_client_cleanup(client);
        }
        if (out_status) {
            *out_status = status;
        }
        if (err == ESP_OK && status == 200) {
            xSemaphoreGive(s_http_mutex);
            return true;
        }
        free(body);
        response->data = NULL;
        xSemaphoreGive(s_http_mutex);
        if (err == ESP_OK && (status == 404 || status == 403)) {
            ESP_LOGW(TAG, "HTTP request not retried: HTTP %d (%s)", status, url);
            return false;
        }
        ESP_LOGE(TAG, "HTTP request failed (attempt %d/%d): %s, HTTP %d (%s)",
                 attempt, HTTP_GET_MAX_ATTEMPTS, esp_err_to_name(err), status, url);
    }
    return false;
}

static char *http_get_body(const char *url, size_t capacity, const char *certificate)
{
    http_response_t response = {0};
    if (!http_get_response(url, capacity, certificate, &response, NULL)) {
        return NULL;
    }
    return response.data;
}

static char *http_get_body_with_status(const char *url, size_t capacity,
                                       const char *certificate, int *out_status)
{
    http_response_t response = {0};
    if (!http_get_response(url, capacity, certificate, &response, out_status)) {
        return NULL;
    }
    return response.data;
}

static char *http_get_binary(const char *url, size_t capacity, const char *certificate,
                             size_t *out_length)
{
    http_response_t response = {0};
    if (!http_get_response(url, capacity, certificate, &response, NULL)) {
        return NULL;
    }
    if (out_length) {
        *out_length = response.length;
    }
    return response.data;
}

static const char *json_string(cJSON *object, const char *name)
{
    cJSON *item = object ? cJSON_GetObjectItemCaseSensitive(object, name) : NULL;
    return cJSON_IsString(item) && item->valuestring && item->valuestring[0]
        ? item->valuestring : NULL;
}

static char latin_codepoint_to_ascii(uint32_t codepoint)
{
    switch (codepoint) {
        case 0x00C0: case 0x00C1: case 0x00C2: case 0x00C3:
        case 0x00C4: case 0x00C5: case 0x0100: case 0x0102:
        case 0x0104: return 'A';
        case 0x00E0: case 0x00E1: case 0x00E2: case 0x00E3:
        case 0x00E4: case 0x00E5: case 0x0101: case 0x0103:
        case 0x0105: return 'a';
        case 0x00C7: case 0x0106: case 0x0108: case 0x010A:
        case 0x010C: return 'C';
        case 0x00E7: case 0x0107: case 0x0109: case 0x010B:
        case 0x010D: return 'c';
        case 0x010E: case 0x0110: return 'D';
        case 0x010F: case 0x0111: return 'd';
        case 0x00C8: case 0x00C9: case 0x00CA: case 0x00CB:
        case 0x0112: case 0x0114: case 0x0116: case 0x0118:
        case 0x011A: return 'E';
        case 0x00E8: case 0x00E9: case 0x00EA: case 0x00EB:
        case 0x0113: case 0x0115: case 0x0117: case 0x0119:
        case 0x011B: return 'e';
        case 0x011C: case 0x011E: case 0x0120: case 0x0122: return 'G';
        case 0x011D: case 0x011F: case 0x0121: case 0x0123: return 'g';
        case 0x0124: case 0x0126: return 'H';
        case 0x0125: case 0x0127: return 'h';
        case 0x00CC: case 0x00CD: case 0x00CE: case 0x00CF:
        case 0x0128: case 0x012A: case 0x012C: case 0x012E:
        case 0x0130: return 'I';
        case 0x00EC: case 0x00ED: case 0x00EE: case 0x00EF:
        case 0x0129: case 0x012B: case 0x012D: case 0x012F:
        case 0x0131: return 'i';
        case 0x0134: return 'J';
        case 0x0135: return 'j';
        case 0x0136: return 'K';
        case 0x0137: return 'k';
        case 0x0139: case 0x013B: case 0x013D: case 0x013F:
        case 0x0141: return 'L';
        case 0x013A: case 0x013C: case 0x013E: case 0x0140:
        case 0x0142: return 'l';
        case 0x00D1: case 0x0143: case 0x0145: case 0x0147: return 'N';
        case 0x00F1: case 0x0144: case 0x0146: case 0x0148: return 'n';
        case 0x00D2: case 0x00D3: case 0x00D4: case 0x00D5:
        case 0x00D6: case 0x00D8: case 0x014C: case 0x014E:
        case 0x0150: return 'O';
        case 0x00F2: case 0x00F3: case 0x00F4: case 0x00F5:
        case 0x00F6: case 0x00F8: case 0x014D: case 0x014F:
        case 0x0151: return 'o';
        case 0x0154: case 0x0156: case 0x0158: return 'R';
        case 0x0155: case 0x0157: case 0x0159: return 'r';
        case 0x015A: case 0x015C: case 0x015E: case 0x0160:
        case 0x0218: return 'S';
        case 0x015B: case 0x015D: case 0x015F: case 0x0161:
        case 0x0219: return 's';
        case 0x0162: case 0x0164: case 0x0166: case 0x021A: return 'T';
        case 0x0163: case 0x0165: case 0x0167: case 0x021B: return 't';
        case 0x00D9: case 0x00DA: case 0x00DB: case 0x00DC:
        case 0x0168: case 0x016A: case 0x016C: case 0x016E:
        case 0x0170: case 0x0172: return 'U';
        case 0x00F9: case 0x00FA: case 0x00FB: case 0x00FC:
        case 0x0169: case 0x016B: case 0x016D: case 0x016F:
        case 0x0171: case 0x0173: return 'u';
        case 0x0174: return 'W';
        case 0x0175: return 'w';
        case 0x00DD: case 0x0176: case 0x0178: return 'Y';
        case 0x00FD: case 0x00FF: case 0x0177: return 'y';
        case 0x0179: case 0x017B: case 0x017D: return 'Z';
        case 0x017A: case 0x017C: case 0x017E: return 'z';
        case 0x2018: case 0x2019: return '\'';
        case 0x2013: case 0x2014: return '-';
        default: return '?';
    }
}

static void utf8_to_display_ascii(const char *source, char *output,
                                  size_t output_size)
{
    size_t out = 0;
    const unsigned char *p = (const unsigned char *)source;
    while (p && *p && out + 1 < output_size) {
        uint32_t codepoint;
        if (*p < 0x80) {
            codepoint = *p++;
        } else if ((*p & 0xE0) == 0xC0 && p[1]) {
            codepoint = ((uint32_t)(p[0] & 0x1F) << 6) | (p[1] & 0x3F);
            p += 2;
        } else if ((*p & 0xF0) == 0xE0 && p[1] && p[2]) {
            codepoint = ((uint32_t)(p[0] & 0x0F) << 12) |
                        ((uint32_t)(p[1] & 0x3F) << 6) | (p[2] & 0x3F);
            p += 3;
        } else {
            output[out++] = '?';
            ++p;
            continue;
        }
        output[out++] =
            codepoint < 0x80 ? (char)codepoint
                             : latin_codepoint_to_ascii(codepoint);
    }
    output[out] = '\0';
}

static void short_flight_time(const char *source, char *output, size_t output_size)
{
    strlcpy(output, "--:--", output_size);
    if (!source) {
        return;
    }
    const char *separator = strchr(source, 'T');
    if (!separator) {
        separator = strrchr(source, ' ');
    }
    const char *time =
        separator && strlen(separator + 1) >= 5 ? separator + 1 : source;
    if (strlen(time) >= 5) {
        snprintf(output, output_size, "%.5s", time);
    }
}

static bool fetch_aviationstack_flight(const char *callsign,
                                       flight_route_info_t *route, char *times,
                                       size_t times_size)
{
    if (!s_config.aviationstack_key[0]) {
        return false;
    }
    char url[360];
    snprintf(url, sizeof(url),
             "https://api.aviationstack.com/v1/flights"
             "?access_key=%s&flight_icao=%s&limit=1",
             s_config.aviationstack_key, callsign);
    char *body = http_get_body(url, FLIGHT_INFO_RESPONSE_SIZE, NULL);
    if (!body) {
        return false;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *data = root ? cJSON_GetObjectItemCaseSensitive(root, "data") : NULL;
    cJSON *flight = cJSON_IsArray(data) ? cJSON_GetArrayItem(data, 0) : NULL;
    cJSON *departure_data =
        flight ? cJSON_GetObjectItemCaseSensitive(flight, "departure") : NULL;
    cJSON *arrival_data =
        flight ? cJSON_GetObjectItemCaseSensitive(flight, "arrival") : NULL;
    const char *departure = json_string(departure_data, "iata");
    if (!departure) departure = json_string(departure_data, "icao");
    const char *arrival = json_string(arrival_data, "iata");
    if (!arrival) arrival = json_string(arrival_data, "icao");
    const char *departure_name = json_string(departure_data, "airport");
    const char *arrival_name = json_string(arrival_data, "airport");
    const char *departure_time = json_string(departure_data, "estimated");
    if (!departure_time) departure_time = json_string(departure_data, "scheduled");
    const char *arrival_time = json_string(arrival_data, "estimated");
    if (!arrival_time) arrival_time = json_string(arrival_data, "scheduled");
    bool valid = departure && arrival;
    if (valid) {
        char dep[8];
        char arr[8];
        strlcpy(route->departure_code, departure,
                sizeof(route->departure_code));
        strlcpy(route->arrival_code, arrival, sizeof(route->arrival_code));
        utf8_to_display_ascii(departure_name ? departure_name : "Airport",
                              route->departure_name,
                              sizeof(route->departure_name));
        utf8_to_display_ascii(arrival_name ? arrival_name : "Airport",
                              route->arrival_name,
                              sizeof(route->arrival_name));
        short_flight_time(departure_time, dep, sizeof(dep));
        short_flight_time(arrival_time, arr, sizeof(arr));
        snprintf(times, times_size, "DEPARTURE %s  |  ARRIVAL %s  LOCAL",
                 dep, arr);
    }
    cJSON_Delete(root);
    free(body);
    return valid;
}

static bool fetch_adsbdb_route(const char *callsign, flight_route_info_t *route)
{
    char url[160];
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/callsign/%s", callsign);
    char *body = http_get_body(url, FLIGHT_INFO_RESPONSE_SIZE, NULL);
    if (!body) {
        return false;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *response = root ? cJSON_GetObjectItemCaseSensitive(root, "response") : NULL;
    cJSON *flight_route =
        response ? cJSON_GetObjectItemCaseSensitive(response, "flightroute") : NULL;
    cJSON *origin =
        flight_route ? cJSON_GetObjectItemCaseSensitive(flight_route, "origin") : NULL;
    cJSON *destination =
        flight_route ? cJSON_GetObjectItemCaseSensitive(flight_route, "destination") : NULL;
    const char *departure = json_string(origin, "iata_code");
    if (!departure) departure = json_string(origin, "icao_code");
    const char *arrival = json_string(destination, "iata_code");
    if (!arrival) arrival = json_string(destination, "icao_code");
    const char *departure_name = json_string(origin, "name");
    const char *arrival_name = json_string(destination, "name");
    bool valid = departure && arrival;
    if (valid) {
        strlcpy(route->departure_code, departure,
                sizeof(route->departure_code));
        strlcpy(route->arrival_code, arrival, sizeof(route->arrival_code));
        utf8_to_display_ascii(departure_name ? departure_name : "Airport",
                              route->departure_name,
                              sizeof(route->departure_name));
        utf8_to_display_ascii(arrival_name ? arrival_name : "Airport",
                              route->arrival_name,
                              sizeof(route->arrival_name));
    }
    cJSON_Delete(root);
    free(body);
    return valid;
}

static void update_aircraft_detail(const char *callsign,
                                   const flight_route_info_t *route,
                                   const char *footer)
{
    lvgl_port_lock(0);
    if (strcmp(callsign, s_detail_aircraft_callsign) == 0 &&
        s_detail_panel &&
        !lv_obj_has_flag(s_detail_panel, LV_OBJ_FLAG_HIDDEN)) {
        lv_label_set_text(s_detail_route_code[0],
                          route ? route->departure_code : "---");
        lv_label_set_text(s_detail_route_name[0],
                          route ? route->departure_name : "Route unavailable");
        lv_label_set_text(s_detail_route_code[1],
                          route ? route->arrival_code : "---");
        lv_label_set_text(s_detail_route_name[1],
                          route ? route->arrival_name : "Route unavailable");
        update_detail_route_flags(route);
        lv_label_set_text(s_detail_footer, footer);
    }
    lvgl_port_unlock();
}

static bool sd_cache_take(TickType_t ticks_to_wait)
{
    return s_sd_available && s_sd_mutex &&
           xSemaphoreTake(s_sd_mutex, ticks_to_wait) == pdTRUE;
}

static void sd_cache_ensure_dir(void)
{
    mkdir(SD_CACHE_DIR, 0775);
    mkdir(SD_CACHE_DIR "/history", 0775);
    mkdir(SD_TRACK_DIR, 0775);
    mkdir(SD_CATALOG_DIR, 0775);
    mkdir(SD_CATALOG_DIR "/logos", 0775);
    mkdir(SD_LOGO_DIR, 0775);
    mkdir(SD_CATALOG_DIR "/logos/ui", 0775);
    mkdir(SD_UI_LOGO_DIR, 0775);
    mkdir(SD_FLAG_DIR, 0775);
    mkdir(SD_UI_FLAG_DIR, 0775);
}

static bool sd_cache_write_json(const char *path, cJSON *root)
{
    if (!root || !sd_cache_take(pdMS_TO_TICKS(1000))) {
        return false;
    }
    sd_cache_ensure_dir();
    char *text = cJSON_PrintUnformatted(root);
    if (!text) {
        xSemaphoreGive(s_sd_mutex);
        return false;
    }
    FILE *file = fopen(path, "w");
    bool ok = false;
    if (file) {
        ok = fputs(text, file) >= 0;
        fclose(file);
    }
    free(text);
    xSemaphoreGive(s_sd_mutex);
    if (!ok) {
        ESP_LOGW(TAG, "SD cache write failed: %s", path);
    }
    return ok;
}

static bool sd_cache_write_binary(const char *path, const char *data, size_t length)
{
    if (!data || length == 0 || !sd_cache_take(pdMS_TO_TICKS(2000))) {
        return false;
    }
    sd_cache_ensure_dir();
    FILE *file = fopen(path, "wb");
    bool ok = false;
    if (file) {
        ok = fwrite(data, 1, length, file) == length;
        fclose(file);
    }
    xSemaphoreGive(s_sd_mutex);
    if (!ok) {
        ESP_LOGW(TAG, "SD cache binary write failed: %s", path);
    }
    return ok;
}

static void aircraft_tracks_save_if_due(bool force)
{
    if (!s_sd_available) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    if (!force && now_us - s_aircraft_tracks_saved_us < AIRCRAFT_TRACK_SAVE_INTERVAL_US) {
        return;
    }

    bool has_dirty = false;
    for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
        if (s_aircraft_tracks[i].valid && s_aircraft_tracks[i].dirty) {
            has_dirty = true;
            break;
        }
    }
    if (!force && !has_dirty) {
        return;
    }

    cJSON *root = cJSON_CreateObject();
    cJSON *tracks = root ? cJSON_AddArrayToObject(root, "tracks") : NULL;
    if (!root || !tracks) {
        cJSON_Delete(root);
        return;
    }
    cJSON_AddNumberToObject(root, "updated_us", (double)now_us);
    for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
        aircraft_track_t *track = &s_aircraft_tracks[i];
        if (!track->valid || track->count == 0) {
            continue;
        }
        cJSON *item = cJSON_CreateObject();
        cJSON *points = item ? cJSON_AddArrayToObject(item, "points") : NULL;
        if (!item || !points) {
            cJSON_Delete(item);
            continue;
        }
        cJSON_AddStringToObject(item, "callsign", track->callsign);
        cJSON_AddStringToObject(item, "registration", track->registration);
        cJSON_AddStringToObject(item, "type", track->type_code);
        cJSON_AddNumberToObject(item, "class", track->aircraft_class);
        uint8_t saved_points = 0;
        for (uint8_t step = 0; step < track->count; ++step) {
            uint8_t point_index = track->count == AIRCRAFT_TRACK_POINTS
                ? (uint8_t)((track->next + step) % AIRCRAFT_TRACK_POINTS)
                : step;
            aircraft_track_point_t *point = &track->points[point_index];
            if (now_us - point->timestamp_us > AIRCRAFT_TRACK_MAX_AGE_US) {
                continue;
            }
            cJSON *sample = cJSON_CreateObject();
            if (!sample) {
                continue;
            }
            cJSON_AddNumberToObject(sample, "age_s",
                                    (double)((now_us - point->timestamp_us) / 1000000LL));
            cJSON_AddNumberToObject(sample, "lat", point->latitude);
            cJSON_AddNumberToObject(sample, "lon", point->longitude);
            cJSON_AddNumberToObject(sample, "alt_m", point->altitude_m);
            cJSON_AddNumberToObject(sample, "speed_ms", point->velocity_ms);
            cJSON_AddNumberToObject(sample, "heading", point->heading_deg);
            cJSON_AddItemToArray(points, sample);
            saved_points++;
        }
        if (saved_points == 0) {
            cJSON_Delete(item);
            continue;
        }
        cJSON_AddItemToArray(tracks, item);
    }
    if (sd_cache_write_json(SD_AIRCRAFT_TRACKS_PATH, root)) {
        s_aircraft_tracks_saved_us = now_us;
        for (size_t i = 0; i < AIRCRAFT_TRACK_MAX; ++i) {
            s_aircraft_tracks[i].dirty = false;
        }
        ESP_LOGI(TAG, "SD aircraft tracks saved");
    }
    cJSON_Delete(root);
}

static char *sd_cache_read_file(const char *path)
{
    if (!sd_cache_take(pdMS_TO_TICKS(1000))) {
        return NULL;
    }
    FILE *file = fopen(path, "r");
    if (!file) {
        xSemaphoreGive(s_sd_mutex);
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return NULL;
    }
    long length = ftell(file);
    if (length <= 0 || fseek(file, 0, SEEK_SET) != 0) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return NULL;
    }
    char *text = malloc((size_t)length + 1);
    if (!text) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return NULL;
    }
    size_t read = fread(text, 1, (size_t)length, file);
    text[read] = '\0';
    fclose(file);
    xSemaphoreGive(s_sd_mutex);
    return text;
}

static void route_cache_save_to_sd(void)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *routes = root ? cJSON_AddArrayToObject(root, "routes") : NULL;
    if (!root || !routes) {
        cJSON_Delete(root);
        return;
    }
    for (size_t i = 0; i < sizeof(s_route_cache) / sizeof(s_route_cache[0]); ++i) {
        flight_route_cache_t *entry = &s_route_cache[i];
        if (!entry->valid) {
            continue;
        }
        cJSON *item = cJSON_CreateObject();
        if (!item) {
            continue;
        }
        cJSON_AddStringToObject(item, "callsign", entry->callsign);
        cJSON_AddStringToObject(item, "departure_code", entry->route.departure_code);
        cJSON_AddStringToObject(item, "departure_name", entry->route.departure_name);
        cJSON_AddStringToObject(item, "arrival_code", entry->route.arrival_code);
        cJSON_AddStringToObject(item, "arrival_name", entry->route.arrival_name);
        cJSON_AddStringToObject(item, "footer", entry->footer);
        cJSON_AddItemToArray(routes, item);
    }
    if (sd_cache_write_json(SD_ROUTE_CACHE_PATH, root)) {
        ESP_LOGI(TAG, "SD route cache saved");
    }
    cJSON_Delete(root);
}

static void route_cache_load_from_sd(void)
{
    char *text = sd_cache_read_file(SD_ROUTE_CACHE_PATH);
    if (!text) {
        return;
    }
    cJSON *root = cJSON_Parse(text);
    free(text);
    cJSON *routes = root ? cJSON_GetObjectItemCaseSensitive(root, "routes") : NULL;
    if (!cJSON_IsArray(routes)) {
        cJSON_Delete(root);
        return;
    }
    memset(s_route_cache, 0, sizeof(s_route_cache));
    size_t index = 0;
    cJSON *item = NULL;
    cJSON_ArrayForEach(item, routes) {
        if (index >= sizeof(s_route_cache) / sizeof(s_route_cache[0])) {
            break;
        }
        cJSON *callsign = cJSON_GetObjectItemCaseSensitive(item, "callsign");
        if (!cJSON_IsString(callsign) || !callsign->valuestring[0]) {
            continue;
        }
        flight_route_cache_t *entry = &s_route_cache[index++];
        entry->valid = true;
        strlcpy(entry->callsign, callsign->valuestring, sizeof(entry->callsign));
        cJSON *value = cJSON_GetObjectItemCaseSensitive(item, "departure_code");
        strlcpy(entry->route.departure_code,
                cJSON_IsString(value) ? value->valuestring : "---",
                sizeof(entry->route.departure_code));
        value = cJSON_GetObjectItemCaseSensitive(item, "departure_name");
        strlcpy(entry->route.departure_name,
                cJSON_IsString(value) ? value->valuestring : "Route unavailable",
                sizeof(entry->route.departure_name));
        value = cJSON_GetObjectItemCaseSensitive(item, "arrival_code");
        strlcpy(entry->route.arrival_code,
                cJSON_IsString(value) ? value->valuestring : "---",
                sizeof(entry->route.arrival_code));
        value = cJSON_GetObjectItemCaseSensitive(item, "arrival_name");
        strlcpy(entry->route.arrival_name,
                cJSON_IsString(value) ? value->valuestring : "Route unavailable",
                sizeof(entry->route.arrival_name));
        value = cJSON_GetObjectItemCaseSensitive(item, "footer");
        strlcpy(entry->footer,
                cJSON_IsString(value) ? value->valuestring : "ROUTE LOADED FROM SD",
                sizeof(entry->footer));
    }
    cJSON_Delete(root);
    ESP_LOGI(TAG, "SD route cache loaded: %u entries", (unsigned)index);
}

static int sd_catalog_count_array(const char *path, const char *array_name)
{
    char *text = sd_cache_read_file(path);
    if (!text) {
        return -1;
    }
    cJSON *root = cJSON_Parse(text);
    free(text);
    cJSON *array = root ? cJSON_GetObjectItemCaseSensitive(root, array_name) : NULL;
    int count = cJSON_IsArray(array) ? cJSON_GetArraySize(array) : -1;
    cJSON_Delete(root);
    return count;
}

static int sd_catalog_count_files(const char *path)
{
    if (!sd_cache_take(pdMS_TO_TICKS(1000))) {
        return -1;
    }
    DIR *dir = opendir(path);
    if (!dir) {
        xSemaphoreGive(s_sd_mutex);
        return -1;
    }
    int count = 0;
    struct dirent *entry = NULL;
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_name[0] != '.') {
            count++;
        }
    }
    closedir(dir);
    xSemaphoreGive(s_sd_mutex);
    return count;
}

static double json_number_value(const char *line)
{
    const char *colon = strchr(line, ':');
    return colon ? strtod(colon + 1, NULL) : 0.0;
}

static void json_string_value(const char *line, char *out, size_t out_size)
{
    if (!out || out_size == 0) {
        return;
    }
    out[0] = '\0';
    const char *colon = strchr(line, ':');
    const char *start = colon ? strchr(colon, '"') : NULL;
    if (!start) {
        return;
    }
    start++;
    const char *end = strchr(start, '"');
    if (!end) {
        return;
    }
    size_t len = (size_t)(end - start);
    if (len >= out_size) {
        len = out_size - 1;
    }
    memcpy(out, start, len);
    out[len] = '\0';
}

/* Extracts the fixed-width [start, start+len) column from a TLE line into a
 * float, returning 0 if the line is too short. TLE columns are 1-indexed in
 * the NORAD spec; callers pass the 0-indexed equivalent. */
static float tle_column_float(const char *line, size_t line_len, size_t start, size_t len)
{
    if (line_len < start + len) {
        return 0.0f;
    }
    char buf[16];
    if (len >= sizeof(buf)) {
        len = sizeof(buf) - 1;
    }
    memcpy(buf, line + start, len);
    buf[len] = '\0';
    return strtof(buf, NULL);
}

/* Parses a Celestrak "FORMAT=tle" catalog (three lines per satellite: name,
 * then the two numbered TLE lines) directly into s_starlinks, downsampling
 * the same way the JSON loader below does. Mutates buf in place (splits it
 * into lines) since every caller already owns a private copy of it, which
 * avoids a second copy of a multi-megabyte buffer. Returns the number of
 * satellites found in the full catalog (not just the rendered subset), or
 * -1 if the starlink mutex couldn't be taken. */
static int parse_starlink_tle_buffer(char *buf, size_t length)
{
    if (!s_starlink_mutex || xSemaphoreTake(s_starlink_mutex, portMAX_DELAY) != pdTRUE) {
        return -1;
    }
    memset(s_starlinks, 0, sizeof(s_starlinks));
    uint16_t loaded = 0;
    int catalog_count = 0;
    const int sample_stride = 40;
    char name[24] = {0};
    bool have_name = false;
    bool have_epoch = false;
    int64_t pending_epoch_unix = 0;

    size_t line_start = 0;
    for (size_t i = 0; i <= length; ++i) {
        if (i != length && buf[i] != '\n') {
            continue;
        }
        size_t line_len = i - line_start;
        if (line_len > 0 && buf[line_start + line_len - 1] == '\r') {
            line_len--;
        }
        char *line = buf + line_start;
        line[line_len] = '\0';

        if (line_len >= 2 && line[0] == '1' && line[1] == ' ') {
            if (line_len >= 32) {
                float year_f = tle_column_float(line, line_len, 18, 2);
                float day_f = tle_column_float(line, line_len, 20, 12);
                pending_epoch_unix = tle_epoch_to_unix((int)year_f, (double)day_f);
                have_epoch = pending_epoch_unix > 0;
            } else {
                have_epoch = false;
            }
        } else if (line_len >= 2 && line[0] == '2' && line[1] == ' ') {
            if (have_name && have_epoch && line_len >= 63) {
                starlink_sample_t current = {0};
                strlcpy(current.name, name, sizeof(current.name));
                current.norad_id = (int32_t)tle_column_float(line, line_len, 2, 5);
                current.inclination_deg = tle_column_float(line, line_len, 8, 8);
                current.raan_deg = tle_column_float(line, line_len, 17, 8);
                current.arg_perigee_deg = tle_column_float(line, line_len, 34, 8);
                current.mean_anomaly_deg = tle_column_float(line, line_len, 43, 8);
                current.mean_motion_rev_day = tle_column_float(line, line_len, 52, 11);
                current.epoch_unix = pending_epoch_unix;
                if (current.norad_id > 0 && current.mean_motion_rev_day > 0.0f) {
                    current.valid = true;
                    if ((catalog_count % sample_stride) == 0 && loaded < STARLINK_MAX_RENDERED) {
                        s_starlinks[loaded++] = current;
                    }
                    catalog_count++;
                }
            }
            have_name = false;
            have_epoch = false;
        } else if (line_len > 0) {
            strlcpy(name, line, sizeof(name));
            size_t name_len = strlen(name);
            while (name_len > 0 && name[name_len - 1] == ' ') {
                name[--name_len] = '\0';
            }
            have_name = true;
        }
        line_start = i + 1;
    }

    s_starlink_count = loaded;
    s_starlink_catalog_count = catalog_count;
    xSemaphoreGive(s_starlink_mutex);
    return catalog_count;
}

static bool load_starlink_tle_from_sd(void)
{
    if (!sd_cache_take(pdMS_TO_TICKS(1000))) {
        return false;
    }
    FILE *file = fopen(SD_STARLINK_TLE_PATH, "rb");
    if (!file) {
        xSemaphoreGive(s_sd_mutex);
        return false;
    }
    fseek(file, 0, SEEK_END);
    long size = ftell(file);
    fseek(file, 0, SEEK_SET);
    if (size <= 0) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return false;
    }
    char *buf = heap_caps_malloc((size_t)size + 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return false;
    }
    size_t read_len = fread(buf, 1, (size_t)size, file);
    fclose(file);
    xSemaphoreGive(s_sd_mutex);
    buf[read_len] = '\0';

    int catalog_count = parse_starlink_tle_buffer(buf, read_len);
    free(buf);
    if (catalog_count <= 0) {
        ESP_LOGW(TAG, "Starlink TLE on SD did not parse to any satellites");
        return false;
    }
    ESP_LOGI(TAG, "Starlink TLE catalog loaded from SD: %d total, %u rendered",
             catalog_count, s_starlink_count);
    return true;
}

static void load_starlink_json_from_sd(void)
{
    if (!sd_cache_take(pdMS_TO_TICKS(1000))) {
        return;
    }
    FILE *file = fopen(SD_STARLINK_PATH, "r");
    if (!file) {
        xSemaphoreGive(s_sd_mutex);
        ESP_LOGW(TAG, "Starlink catalog not found on SD");
        return;
    }

    if (!s_starlink_mutex || xSemaphoreTake(s_starlink_mutex, portMAX_DELAY) != pdTRUE) {
        fclose(file);
        xSemaphoreGive(s_sd_mutex);
        return;
    }
    memset(s_starlinks, 0, sizeof(s_starlinks));
    starlink_sample_t current = {0};
    bool in_object = false;
    bool has_norad = false;
    bool has_motion = false;
    int catalog_count = 0;
    uint16_t loaded = 0;
    const int sample_stride = 40;
    char line[192];

    while (fgets(line, sizeof(line), file)) {
        if (strchr(line, '{')) {
            memset(&current, 0, sizeof(current));
            in_object = true;
            has_norad = false;
            has_motion = false;
            continue;
        }
        if (!in_object) {
            continue;
        }
        if (strstr(line, "\"name\"")) {
            json_string_value(line, current.name, sizeof(current.name));
        } else if (strstr(line, "\"norad_id\"")) {
            current.norad_id = (int32_t)lround(json_number_value(line));
            has_norad = current.norad_id > 0;
        } else if (strstr(line, "\"epoch\"")) {
            char epoch_str[32];
            json_string_value(line, epoch_str, sizeof(epoch_str));
            current.epoch_unix = iso_epoch_to_unix(epoch_str);
        } else if (strstr(line, "\"inclination\"")) {
            current.inclination_deg = (float)json_number_value(line);
        } else if (strstr(line, "\"ra_of_asc_node\"")) {
            current.raan_deg = (float)json_number_value(line);
        } else if (strstr(line, "\"arg_of_pericenter\"")) {
            current.arg_perigee_deg = (float)json_number_value(line);
        } else if (strstr(line, "\"mean_anomaly\"")) {
            current.mean_anomaly_deg = (float)json_number_value(line);
        } else if (strstr(line, "\"mean_motion\"")) {
            current.mean_motion_rev_day = (float)json_number_value(line);
            has_motion = current.mean_motion_rev_day > 0.0f;
        } else if (strchr(line, '}')) {
            if (has_norad && has_motion && current.epoch_unix > 0) {
                current.valid = true;
                if ((catalog_count % sample_stride) == 0 && loaded < STARLINK_MAX_RENDERED) {
                    s_starlinks[loaded++] = current;
                }
                catalog_count++;
            }
            in_object = false;
        }
    }

    fclose(file);
    xSemaphoreGive(s_sd_mutex);
    s_starlink_count = loaded;
    s_starlink_catalog_count = catalog_count;
    xSemaphoreGive(s_starlink_mutex);
    ESP_LOGI(TAG, "Starlink catalog loaded: %d total, %u rendered",
             s_starlink_catalog_count, s_starlink_count);
}

/* Prefers tle_starlink.txt (kept fresh by the on-device Celestrak refresh
 * task) over the legacy starlink.json seeded by tools/build_sd_catalog.py,
 * so a device that has been running standalone for a while automatically
 * uses its own newer data instead of whatever was last written from a PC. */
static void load_starlink_catalog_from_sd(void)
{
    if (load_starlink_tle_from_sd()) {
        return;
    }
    load_starlink_json_from_sd();
}

/* Celestrak throttles each (group, IP) pair to one real update per 2 hours;
 * outside that window it returns HTTP 403 with a plain-text "not updated"
 * message rather than data. That is expected steady-state behavior, not a
 * failure, so it is treated as "nothing to do" rather than logged as an
 * error or retried. */
static bool fetch_starlink_tle(void)
{
    int status = 0;
    char *body = http_get_body_with_status(
        "https://celestrak.org/NORAD/elements/gp.php?GROUP=starlink&FORMAT=tle",
        STARLINK_TLE_RESPONSE_SIZE, SECTIGO_SPA_ROOT_R46_CA, &status);
    if (!body) {
        if (status == 403) {
            ESP_LOGI(TAG, "Starlink TLE unchanged (Celestrak 2h cache window)");
        } else {
            ESP_LOGW(TAG, "Starlink TLE refresh failed (HTTP %d)", status);
        }
        return false;
    }

    size_t length = strlen(body);
    bool looks_valid = length > 4096 && strstr(body, "\n1 ") && strstr(body, "\n2 ");
    if (!looks_valid) {
        ESP_LOGW(TAG, "Starlink TLE response failed sanity check (%u bytes)",
                 (unsigned)length);
        free(body);
        return false;
    }

    int catalog_count = parse_starlink_tle_buffer(body, length);
    if (catalog_count <= 0) {
        ESP_LOGW(TAG, "Starlink TLE response parsed to zero satellites");
        free(body);
        return false;
    }

    if (sd_cache_take(pdMS_TO_TICKS(2000))) {
        char tmp_path[80];
        snprintf(tmp_path, sizeof(tmp_path), "%s.tmp", SD_STARLINK_TLE_PATH);
        FILE *file = fopen(tmp_path, "wb");
        if (file) {
            fwrite(body, 1, length, file);
            fclose(file);
            remove(SD_STARLINK_TLE_PATH);
            rename(tmp_path, SD_STARLINK_TLE_PATH);
        } else {
            ESP_LOGW(TAG, "Could not write Starlink TLE cache to SD");
        }
        xSemaphoreGive(s_sd_mutex);
    }
    free(body);

    ESP_LOGI(TAG, "Starlink refreshed from Celestrak: %d total, %u rendered",
             catalog_count, s_starlink_count);
    lvgl_port_lock(0);
    style_starlink_toggle();
    lvgl_port_unlock();
    return true;
}

static void starlink_refresh_task(void *argument)
{
    (void)argument;
    vTaskDelay(pdMS_TO_TICKS(STARLINK_REFRESH_INITIAL_DELAY_MS));
    while (true) {
        if (s_sta_connected) {
            fetch_starlink_tle();
        }
        vTaskDelay(pdMS_TO_TICKS(STARLINK_REFRESH_INTERVAL_MS));
    }
}

static void sd_catalog_scan(void)
{
    if (!s_sd_available) {
        return;
    }
    int aircraft_count = sd_catalog_count_array(SD_AIRCRAFT_WEEK_PATH, "aircraft");
    int operator_count = sd_catalog_count_array(SD_OPERATORS_PATH, "operators");
    int starlink_count = s_starlink_catalog_count;
    int logo_manifest_count = sd_catalog_count_array(SD_LOGO_MANIFEST_PATH, "logos");
    int logo_file_count = sd_catalog_count_files(SD_LOGO_DIR);
    struct stat tle_stat = {0};
    bool has_tle = stat(SD_STARLINK_TLE_PATH, &tle_stat) == 0 && tle_stat.st_size > 0;
    ESP_LOGI(TAG,
             "SD catalog: aircraft_week=%d operators=%d starlink=%d tle=%s logos=%d files=%d",
             aircraft_count, operator_count, starlink_count, has_tle ? "present" : "missing",
             logo_manifest_count, logo_file_count);
}

static bool route_cache_get(const char *callsign, flight_route_info_t *route,
                            char *footer, size_t footer_size)
{
    for (size_t i = 0; i < sizeof(s_route_cache) / sizeof(s_route_cache[0]); ++i) {
        flight_route_cache_t *entry = &s_route_cache[i];
        if (entry->valid && strcmp(entry->callsign, callsign) == 0) {
            if (route) {
                *route = entry->route;
            }
            if (footer && footer_size > 0) {
                strlcpy(footer, entry->footer, footer_size);
            }
            return true;
        }
    }
    return false;
}

static bool route_negative_cache_get(const char *callsign)
{
    int64_t now_us = esp_timer_get_time();
    for (size_t i = 0; i < ROUTE_NEGATIVE_CACHE_MAX; ++i) {
        flight_route_negative_cache_t *entry = &s_route_negative_cache[i];
        if (!entry->valid) {
            continue;
        }
        if (entry->expires_us <= now_us) {
            entry->valid = false;
            continue;
        }
        if (strcmp(entry->callsign, callsign) == 0) {
            return true;
        }
    }
    return false;
}

static void route_negative_cache_put(const char *callsign)
{
    flight_route_negative_cache_t *target = NULL;
    int64_t oldest = INT64_MAX;
    for (size_t i = 0; i < ROUTE_NEGATIVE_CACHE_MAX; ++i) {
        flight_route_negative_cache_t *entry = &s_route_negative_cache[i];
        if (entry->valid && strcmp(entry->callsign, callsign) == 0) {
            target = entry;
            break;
        }
        if (!entry->valid) {
            target = entry;
            break;
        }
        if (entry->expires_us < oldest) {
            oldest = entry->expires_us;
            target = entry;
        }
    }
    if (!target) {
        return;
    }
    memset(target, 0, sizeof(*target));
    target->valid = true;
    strlcpy(target->callsign, callsign, sizeof(target->callsign));
    target->expires_us = esp_timer_get_time() + ROUTE_NEGATIVE_CACHE_TTL_US;
    ESP_LOGI(TAG, "Route lookup suppressed for %s after unavailable result", callsign);
}

static void queue_flight_info_request(const char *callsign, bool priority)
{
    if (!s_flight_info_queue || !callsign || !callsign[0]) {
        return;
    }
    flight_route_info_t cached_route = {0};
    char cached_footer[112] = {0};
    if (route_cache_get(callsign, &cached_route, cached_footer, sizeof(cached_footer))) {
        if (priority) {
            update_aircraft_detail(callsign, &cached_route, cached_footer);
        }
        return;
    }
    if (route_negative_cache_get(callsign)) {
        if (priority) {
            update_aircraft_detail(
                callsign, NULL,
                "ROUTE UNAVAILABLE  |  BACKGROUND RETRY LATER");
        }
        return;
    }

    flight_info_request_t request = {0};
    request.priority = priority;
    strlcpy(request.callsign, callsign, sizeof(request.callsign));
    BaseType_t queued = priority
        ? xQueueSendToFront(s_flight_info_queue, &request, 0)
        : xQueueSendToBack(s_flight_info_queue, &request, 0);
    if (queued != pdPASS && priority) {
        xQueueReset(s_flight_info_queue);
        xQueueSendToFront(s_flight_info_queue, &request, 0);
    }
}

static void route_cache_put(const char *callsign, const flight_route_info_t *route,
                            const char *footer)
{
    flight_route_cache_t *target = NULL;
    for (size_t i = 0; i < sizeof(s_route_cache) / sizeof(s_route_cache[0]); ++i) {
        if (s_route_cache[i].valid && strcmp(s_route_cache[i].callsign, callsign) == 0) {
            target = &s_route_cache[i];
            break;
        }
        if (!s_route_cache[i].valid && !target) {
            target = &s_route_cache[i];
        }
    }
    if (!target) {
        target = &s_route_cache[0];
        memmove(&s_route_cache[0], &s_route_cache[1],
                sizeof(s_route_cache) - sizeof(s_route_cache[0]));
        target = &s_route_cache[(sizeof(s_route_cache) / sizeof(s_route_cache[0])) - 1];
    }
    memset(target, 0, sizeof(*target));
    target->valid = true;
    strlcpy(target->callsign, callsign, sizeof(target->callsign));
    if (route) {
        target->route = *route;
    }
    strlcpy(target->footer, footer ? footer : "ROUTE CACHED", sizeof(target->footer));
    route_cache_save_to_sd();
}

#define IMAGE_FETCH_RESPONSE_SIZE (24 * 1024)

/* Self-healing SD asset cache: called only from background tasks (never the
 * UI thread) so the network round trip can block freely. Once a flag/logo is
 * written here, update_detail_route_flags()/update_detail_logo() will find it
 * on SD immediately next time, with no PC or card swap required. */
static bool fetch_and_cache_flag(const char *country_lower)
{
    if (!s_sd_available || !country_lower || !country_lower[0]) {
        return false;
    }
    char sd_path[96];
    snprintf(sd_path, sizeof(sd_path), SD_UI_FLAG_DIR "/%s.png", country_lower);
    if (sd_png_exists(sd_path)) {
        return true;
    }
    char url[96];
    snprintf(url, sizeof(url), "https://flagcdn.com/w80/%s.png", country_lower);
    size_t length = 0;
    char *data = http_get_binary(url, IMAGE_FETCH_RESPONSE_SIZE, GTS_ROOT_R4_CA, &length);
    if (!data) {
        return false;
    }
    bool ok = length > 0 && sd_cache_write_binary(sd_path, data, length);
    free(data);
    if (ok) {
        ESP_LOGI(TAG, "SD flag cached: %s", sd_path);
    }
    return ok;
}

static bool fetch_and_cache_logo(const char *code)
{
    if (!s_sd_available || !code || !code[0]) {
        return false;
    }
    char sd_path[96];
    snprintf(sd_path, sizeof(sd_path), SD_UI_LOGO_DIR "/%s.png", code);
    if (sd_png_exists(sd_path)) {
        return true;
    }
    char url[160];
    snprintf(url, sizeof(url),
             "https://raw.githubusercontent.com/sexym0nk3y/airline-logos/main/logos/%s.png",
             code);
    size_t length = 0;
    char *data = http_get_binary(url, IMAGE_FETCH_RESPONSE_SIZE, NULL, &length);
    if (!data) {
        return false;
    }
    bool ok = length > 0 && sd_cache_write_binary(sd_path, data, length);
    free(data);
    if (ok) {
        ESP_LOGI(TAG, "SD logo cached: %s", sd_path);
    }
    return ok;
}

static void ensure_route_flags_cached(const flight_route_info_t *route)
{
    if (!route || !s_sd_available) {
        return;
    }
    const char *codes[2] = {route->departure_code, route->arrival_code};
    for (int i = 0; i < 2; ++i) {
        if (!codes[i][0] || strcmp(codes[i], "---") == 0) {
            continue;
        }
        char country[4] = {0};
        if (!airport_country_for_code(codes[i], country, sizeof(country)) &&
            !icao_prefix_country(codes[i], country, sizeof(country))) {
            continue;
        }
        char country_lower[4];
        strlcpy(country_lower, country, sizeof(country_lower));
        for (char *p = country_lower; *p; ++p) {
            *p = (char)tolower((unsigned char)*p);
        }
        fetch_and_cache_flag(country_lower);
    }
}

static void ensure_logo_cached(const char *callsign)
{
    if (!s_sd_available) {
        return;
    }
    char prefix[4];
    if (!callsign_prefix(callsign, prefix, sizeof(prefix))) {
        return;
    }
    fetch_and_cache_logo(logo_alias_for_prefix(prefix));
}

static void flight_info_task(void *argument)
{
    (void)argument;
    flight_info_request_t request;
    while (true) {
        if (xQueueReceive(s_flight_info_queue, &request, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        flight_route_info_t cached_route = {0};
        char cached_footer[112] = {0};
        if (route_cache_get(request.callsign, &cached_route,
                            cached_footer, sizeof(cached_footer))) {
            if (request.priority) {
                update_aircraft_detail(request.callsign, &cached_route, cached_footer);
            }
            continue;
        }
        if (route_negative_cache_get(request.callsign)) {
            if (request.priority) {
                update_aircraft_detail(
                    request.callsign, NULL,
                    "ROUTE UNAVAILABLE  |  BACKGROUND RETRY LATER");
            }
            continue;
        }
        flight_route_info_t route = {0};
        char times[64] = "DEPARTURE --:--  |  ARRIVAL --:--";
        bool has_route = fetch_adsbdb_route(request.callsign, &route);
        if (request.priority) {
            update_aircraft_detail(
                request.callsign,
                has_route ? &route : NULL,
                "SCHEDULE TIMES LOADING  |  AUTO CLOSE 15 SEC");
        }

        flight_route_info_t schedule_route = {0};
        bool has_times = fetch_aviationstack_flight(
            request.callsign, &schedule_route, times, sizeof(times));
        const flight_route_info_t *final_route = NULL;
        if (has_times) {
            char footer[112];
            snprintf(footer, sizeof(footer), "%s  |  AUTO CLOSE 15 SEC", times);
            final_route = schedule_route.departure_code[0] ? &schedule_route
                                                            : has_route ? &route : NULL;
            if (request.priority) {
                update_aircraft_detail(
                    request.callsign,
                    final_route,
                    footer);
            }
            if (final_route) {
                route_cache_put(request.callsign, final_route, footer);
            }
        } else {
            const char *footer = "SCHEDULE TIMES UNAVAILABLE  |  AUTO CLOSE 15 SEC";
            final_route = has_route ? &route : NULL;
            if (request.priority) {
                update_aircraft_detail(
                    request.callsign,
                    final_route,
                    footer);
            }
            if (has_route) {
                route_cache_put(request.callsign, &route, footer);
            } else {
                route_negative_cache_put(request.callsign);
            }
        }

        /* Cosmetic SD asset caching runs last, off the back of a request
         * that's already been answered, so it can never delay the route
         * info the user is actually waiting on. */
        ensure_logo_cached(request.callsign);
        if (final_route) {
            ensure_route_flags_cached(final_route);
        }
    }
}

static bool fetch_satellite_positions(int32_t norad_id, const char *fallback_name,
                                      int64_t *current_utc,
                                      satellite_track_t *track)
{
    char url[256];
    snprintf(url, sizeof(url),
             "https://api.n2yo.com/rest/v1/satellite/positions/%" PRId32
             "/%.6f/%.6f/0/%d/&apiKey=%s",
             norad_id, s_config.latitude_e6 / 1000000.0,
             s_config.longitude_e6 / 1000000.0,
             SATELLITE_POSITION_SECONDS, s_config.n2yo_key);
    char *body = http_get_body(url, SATELLITE_RESPONSE_SIZE, NULL);
    if (!body) {
        return false;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *info = root ? cJSON_GetObjectItemCaseSensitive(root, "info") : NULL;
    cJSON *name = info ? cJSON_GetObjectItemCaseSensitive(info, "satname") : NULL;
    cJSON *positions = root ? cJSON_GetObjectItemCaseSensitive(root, "positions") : NULL;
    if (!cJSON_IsArray(positions)) {
        ESP_LOGE(TAG, "No positions returned for satellite %" PRId32, norad_id);
        cJSON_Delete(root);
        free(body);
        return false;
    }

    memset(track, 0, sizeof(*track));
    track->norad_id = norad_id;
    track->is_iss = norad_id == ISS_NORAD_ID;
    track->is_tiangong = norad_id == TIANGONG_NORAD_ID;
    strlcpy(track->name, cJSON_IsString(name) ? name->valuestring : fallback_name,
            sizeof(track->name));
    int position_count = cJSON_GetArraySize(positions);
    for (int source = 0;
         source < position_count && track->point_count < SATELLITE_TRAIL_POINTS;
         source += SATELLITE_SAMPLE_SECONDS) {
        cJSON *position = cJSON_GetArrayItem(positions, source);
        cJSON *latitude = cJSON_GetObjectItemCaseSensitive(position, "satlatitude");
        cJSON *longitude = cJSON_GetObjectItemCaseSensitive(position, "satlongitude");
        cJSON *altitude = cJSON_GetObjectItemCaseSensitive(position, "sataltitude");
        cJSON *timestamp = cJSON_GetObjectItemCaseSensitive(position, "timestamp");
        if (!cJSON_IsNumber(latitude) || !cJSON_IsNumber(longitude)) {
            continue;
        }
        if (current_utc && *current_utc == 0 && cJSON_IsNumber(timestamp)) {
            *current_utc = (int64_t)timestamp->valuedouble;
        }
        geo_sample_t *sample = &track->points[track->point_count++];
        sample->latitude_e6 = (int32_t)lround(latitude->valuedouble * 1000000.0);
        sample->longitude_e6 = (int32_t)lround(longitude->valuedouble * 1000000.0);
        sample->altitude_m = cJSON_IsNumber(altitude)
            ? (int32_t)lround(altitude->valuedouble * 1000.0) : 0;
    }
    cJSON_Delete(root);
    free(body);
    return track->point_count > 0;
}

static void sd_save_satellite_snapshot(const satellite_track_t *tracks, uint8_t count,
                                       int64_t source_utc)
{
    cJSON *root = cJSON_CreateObject();
    cJSON *items = root ? cJSON_AddArrayToObject(root, "satellites") : NULL;
    if (!root || !items) {
        cJSON_Delete(root);
        return;
    }
    cJSON_AddNumberToObject(root, "source_utc", (double)source_utc);
    cJSON_AddNumberToObject(root, "home_latitude", s_config.latitude_e6 / 1000000.0);
    cJSON_AddNumberToObject(root, "home_longitude", s_config.longitude_e6 / 1000000.0);
    for (uint8_t i = 0; i < count; ++i) {
        const satellite_track_t *track = &tracks[i];
        cJSON *item = cJSON_CreateObject();
        cJSON *points = item ? cJSON_AddArrayToObject(item, "points") : NULL;
        if (!item || !points) {
            cJSON_Delete(item);
            continue;
        }
        cJSON_AddNumberToObject(item, "norad_id", track->norad_id);
        cJSON_AddStringToObject(item, "name", track->name);
        cJSON_AddBoolToObject(item, "is_iss", track->is_iss);
        cJSON_AddBoolToObject(item, "is_tiangong", track->is_tiangong);
        for (uint8_t point_index = 0; point_index < track->point_count; ++point_index) {
            const geo_sample_t *sample = &track->points[point_index];
            cJSON *point = cJSON_CreateObject();
            if (!point) {
                continue;
            }
            cJSON_AddNumberToObject(point, "latitude", sample->latitude_e6 / 1000000.0);
            cJSON_AddNumberToObject(point, "longitude", sample->longitude_e6 / 1000000.0);
            cJSON_AddNumberToObject(point, "altitude_m", sample->altitude_m);
            cJSON_AddItemToArray(points, point);
        }
        cJSON_AddItemToArray(items, item);
    }
    if (sd_cache_write_json(SD_SATELLITE_SNAPSHOT_PATH, root)) {
        ESP_LOGI(TAG, "SD satellite snapshot saved: %u tracks", count);
    }
    cJSON_Delete(root);
}

static int fetch_iss_visual_pass(int64_t current_utc, int64_t *pass_start,
                                 int64_t *pass_end, float *max_elevation)
{
    char url[256];
    snprintf(url, sizeof(url),
             "https://api.n2yo.com/rest/v1/satellite/visualpasses/%d/"
             "%.6f/%.6f/0/10/1/&apiKey=%s",
             ISS_NORAD_ID, s_config.latitude_e6 / 1000000.0,
             s_config.longitude_e6 / 1000000.0, s_config.n2yo_key);
    char *body = http_get_body(url, SATELLITE_RESPONSE_SIZE, NULL);
    if (!body) {
        return -1;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *passes = root ? cJSON_GetObjectItemCaseSensitive(root, "passes") : NULL;
    bool found = false;
    if (cJSON_IsArray(passes)) {
        cJSON *pass = NULL;
        cJSON_ArrayForEach(pass, passes) {
            cJSON *start = cJSON_GetObjectItemCaseSensitive(pass, "startUTC");
            cJSON *end = cJSON_GetObjectItemCaseSensitive(pass, "endUTC");
            cJSON *maximum = cJSON_GetObjectItemCaseSensitive(pass, "maxEl");
            if (!cJSON_IsNumber(start) || !cJSON_IsNumber(end) ||
                (int64_t)end->valuedouble <= current_utc) {
                continue;
            }
            *pass_start = (int64_t)start->valuedouble;
            *pass_end = (int64_t)end->valuedouble;
            *max_elevation = cJSON_IsNumber(maximum)
                ? (float)maximum->valuedouble : 0.0f;
            found = true;
            break;
        }
    }
    cJSON_Delete(root);
    free(body);
    return found ? 1 : 0;
}

static uint8_t fetch_satellites_above(int32_t *ids, char names[][24], uint8_t maximum)
{
    char url[256];
    snprintf(url, sizeof(url),
             "https://api.n2yo.com/rest/v1/satellite/above/%.6f/%.6f/0/90/1/"
             "&apiKey=%s",
             s_config.latitude_e6 / 1000000.0,
             s_config.longitude_e6 / 1000000.0, s_config.n2yo_key);
    char *body = http_get_body(url, SATELLITE_RESPONSE_SIZE, NULL);
    if (!body) {
        return 0;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *above = root ? cJSON_GetObjectItemCaseSensitive(root, "above") : NULL;
    uint8_t count = 0;
    if (cJSON_IsArray(above)) {
        cJSON *item = NULL;
        cJSON_ArrayForEach(item, above) {
            cJSON *id = cJSON_GetObjectItemCaseSensitive(item, "satid");
            cJSON *name = cJSON_GetObjectItemCaseSensitive(item, "satname");
            if (!cJSON_IsNumber(id) || id->valueint == ISS_NORAD_ID ||
                id->valueint == TIANGONG_NORAD_ID) {
                continue;
            }
            ids[count] = id->valueint;
            strlcpy(names[count], cJSON_IsString(name) ? name->valuestring : "SATELLITE",
                    sizeof(names[count]));
            if (++count >= maximum) {
                break;
            }
        }
    }
    cJSON_Delete(root);
    free(body);
    return count;
}

static void update_satellite_status(const char *text)
{
    if (!s_satellite_label) {
        return;
    }
    lvgl_port_lock(0);
    lv_label_set_text(s_satellite_label, text);
    lvgl_port_unlock();
}

static void satellite_task(void *argument)
{
    (void)argument;
    ESP_LOGI(TAG, "Satellite task started: location=%s, N2YO key=%s",
             s_config.location_valid ? "ready" : "missing",
             s_config.n2yo_key[0] ? "present" : "missing");
    while (true) {
        if (!s_sta_connected || !s_config.location_valid || !s_config.n2yo_key[0]) {
            ESP_LOGW(TAG, "Satellite update waiting: wifi=%d, location=%d, key=%d",
                     s_sta_connected, s_config.location_valid, s_config.n2yo_key[0] != '\0');
            update_satellite_status(
                s_config.n2yo_key[0] ? "SATELLITES\nWAITING FOR LOCATION"
                                     : "SATELLITES\nADD N2YO KEY IN SETUP");
            vTaskDelay(pdMS_TO_TICKS(10000));
            continue;
        }

        update_satellite_status("SATELLITES\nUPDATING LIVE TRACKS");
        ESP_LOGI(TAG, "N2YO update starting");
        satellite_track_t pending[SATELLITE_MAX_TRACKS] = {0};
        uint8_t pending_count = 0;
        uint8_t station_count = 0;
        int64_t current_utc = 0;
        int64_t current_epoch_us = 0;
        int64_t pass_start = 0;
        int64_t pass_end = 0;
        float pass_max_elevation = 0.0f;
        int pass_result = -1;
        if (fetch_satellite_positions(ISS_NORAD_ID, "ISS", &current_utc,
                                      &pending[pending_count])) {
            pending_count++;
            station_count++;
            current_epoch_us = esp_timer_get_time();
            ESP_LOGI(TAG, "N2YO ISS track received");
        }
        if (fetch_satellite_positions(TIANGONG_NORAD_ID, "TIANGONG", NULL,
                                      &pending[pending_count])) {
            pending_count++;
            station_count++;
            ESP_LOGI(TAG, "N2YO Tiangong track received");
        }
        if (current_utc > 0) {
            pass_result = fetch_iss_visual_pass(
                current_utc, &pass_start, &pass_end, &pass_max_elevation);
            ESP_LOGI(TAG, "N2YO ISS visible pass: %s",
                     pass_result > 0 ? "received"
                                     : pass_result == 0 ? "none found" : "request failed");
        }

        int32_t ids[SATELLITE_MAX_TRACKS - 2] = {0};
        char names[SATELLITE_MAX_TRACKS - 2][24] = {0};
        uint8_t above_count = fetch_satellites_above(
            ids, names, SATELLITE_MAX_TRACKS - 2);
        ESP_LOGI(TAG, "N2YO satellites above home: %u", above_count);
        for (uint8_t i = 0; i < above_count && pending_count < SATELLITE_MAX_TRACKS; ++i) {
            if (fetch_satellite_positions(ids[i], names[i], NULL,
                                          &pending[pending_count])) {
                pending_count++;
            }
        }

        if (pending_count > 0 && xSemaphoreTake(s_satellite_mutex, portMAX_DELAY) == pdTRUE) {
            memcpy(s_satellite_tracks, pending, sizeof(pending));
            s_satellite_track_count = pending_count;
            s_satellite_updated_us = esp_timer_get_time();
            if (current_utc > 0) {
                s_n2yo_epoch_utc = current_utc;
                s_n2yo_epoch_us = current_epoch_us;
            }
            if (pass_result >= 0) {
                s_iss_pass_checked = true;
                s_iss_pass_start_utc = pass_result > 0 ? pass_start : 0;
                s_iss_pass_end_utc = pass_result > 0 ? pass_end : 0;
                s_iss_pass_max_elevation =
                    pass_result > 0 ? pass_max_elevation : 0.0f;
            }
            xSemaphoreGive(s_satellite_mutex);
            char status[96];
            snprintf(status, sizeof(status),
                     "SATELLITES  %u LIVE\nISS + TIANGONG + %u ABOVE",
                     pending_count, pending_count - station_count);
            update_satellite_status(status);
            ESP_LOGI(TAG, "Satellite tracks updated: %u", pending_count);
            sd_save_satellite_snapshot(pending, pending_count, current_utc);
        } else {
            update_satellite_status("SATELLITES\nN2YO UPDATE FAILED");
            ESP_LOGE(TAG, "Satellite update produced no tracks");
        }
        vTaskDelay(pdMS_TO_TICKS(SATELLITE_REFRESH_MS));
    }
}

static void clean_identifier(char *destination, size_t size, const char *source)
{
    size_t position = 0;
    if (source) {
        while (*source && position + 1 < size) {
            if (!isspace((unsigned char)*source) && *source != '"') {
                destination[position++] = (char)toupper((unsigned char)*source);
            }
            ++source;
        }
    }
    destination[position] = '\0';
    if (!position) {
        strlcpy(destination, "NOID", size);
    }
}

static bool identifier_starts_with(const char *identifier, const char *prefix)
{
    return strncmp(identifier, prefix, strlen(prefix)) == 0;
}

static bool identifier_is_police(const char *identifier)
{
    return strcmp(identifier, "GPOLA") == 0 ||
           identifier_starts_with(identifier, "GPOL") ||
           identifier_starts_with(identifier, "NPAS") ||
           identifier_starts_with(identifier, "POL") ||
           identifier_starts_with(identifier, "UKP");
}

static bool identifier_is_air_ambulance(const char *identifier)
{
    return strcmp(identifier, "GWASS") == 0 ||
           strcmp(identifier, "GHEMC") == 0 ||
           identifier_starts_with(identifier, "HELIMED") ||
           identifier_starts_with(identifier, "HLE") ||
           strstr(identifier, "AMB") != NULL;
}

static bool looks_like_airline_callsign(const char *callsign)
{
    int letters = 0;
    int digits = 0;
    for (const char *p = callsign; *p; ++p) {
        if (isalpha((unsigned char)*p)) {
            letters++;
        } else if (isdigit((unsigned char)*p)) {
            digits++;
        } else if (*p == '-') {
            return false;
        }
    }
    return letters >= 2 && letters <= 4 && digits >= 1;
}

static bool type_is_airliner(const char *type_code, const char *description)
{
    static const char *prefixes[] = {
        "A3", "A2", "A1", "A4", "A5", "B7", "B6", "B3", "B4", "B5",
        "E17", "E19", "E29", "CRJ", "DH8", "AT7", "AT4", "SF3", "SB2",
    };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); ++i) {
        if (identifier_starts_with(type_code, prefixes[i])) {
            return true;
        }
    }
    return strstr(description, "AIRBUS") ||
           strstr(description, "BOEING") ||
           strstr(description, "EMBRAER") ||
           strstr(description, "CANADAIR REGIONAL") ||
           strstr(description, "DE HAVILLAND CANADA DHC-8") ||
           strstr(description, "ATR ");
}

static bool category_is_rotorcraft(cJSON *source)
{
    cJSON *category = cJSON_GetObjectItemCaseSensitive(source, "category");
    return cJSON_IsString(category) && strcmp(category->valuestring, "A7") == 0;
}

static bool type_is_helicopter(const char *type_code)
{
    static const char *prefixes[] = {
        "EC", "AS3", "AS5", "AS6", "AS9",
        "A109", "A119", "A129", "A139", "A149", "A169", "A189",
        "B06", "B47", "B407", "B412", "B429", "B505",
        "H125", "H130", "H135", "H145", "H155", "H160", "H175", "H215", "H225",
        "R22", "R44", "R66",
        "S76", "S92", "S61", "S70",
        "UH1", "UH60", "AH64", "AH1", "CH47",
        "MD5", "MD6", "MD9", "SW4", "EN28", "G2CA",
    };
    for (size_t i = 0; i < sizeof(prefixes) / sizeof(prefixes[0]); ++i) {
        if (identifier_starts_with(type_code, prefixes[i])) {
            return true;
        }
    }
    return false;
}

static void classify_aircraft(cJSON *source, aircraft_t *aircraft)
{
    if (identifier_is_police(aircraft->callsign) ||
        identifier_is_police(aircraft->registration)) {
        aircraft->aircraft_class = AIRCRAFT_POLICE;
        return;
    }
    if (identifier_is_air_ambulance(aircraft->callsign) ||
        identifier_is_air_ambulance(aircraft->registration)) {
        aircraft->aircraft_class = AIRCRAFT_AIR_AMBULANCE;
        return;
    }
    cJSON *flags = cJSON_GetObjectItemCaseSensitive(source, "dbFlags");
    if (cJSON_IsNumber(flags) && (((int)flags->valuedouble) & 1)) {
        aircraft->aircraft_class = AIRCRAFT_MILITARY;
        return;
    }
    if (category_is_rotorcraft(source) || type_is_helicopter(aircraft->type_code)) {
        aircraft->aircraft_class = AIRCRAFT_HELICOPTER;
        return;
    }
    char description[64] = {0};
    cJSON *description_item = cJSON_GetObjectItemCaseSensitive(source, "desc");
    clean_identifier(description, sizeof(description),
                     cJSON_IsString(description_item) ? description_item->valuestring : "");
    aircraft->aircraft_class =
        looks_like_airline_callsign(aircraft->callsign) ||
        type_is_airliner(aircraft->type_code, description)
            ? AIRCRAFT_COMMERCIAL : AIRCRAFT_PRIVATE;
}

static void populate_aircraft_geo(aircraft_t *aircraft)
{
    double home_latitude = s_config.latitude_e6 / 1000000.0;
    double home_longitude = s_config.longitude_e6 / 1000000.0;
    double latitude_1 = home_latitude * M_PI / 180.0;
    double latitude_2 = aircraft->latitude * M_PI / 180.0;
    double delta_latitude = (aircraft->latitude - home_latitude) * M_PI / 180.0;
    double delta_longitude = (aircraft->longitude - home_longitude) * M_PI / 180.0;
    double haversine =
        sin(delta_latitude / 2.0) * sin(delta_latitude / 2.0) +
        cos(latitude_1) * cos(latitude_2) *
        sin(delta_longitude / 2.0) * sin(delta_longitude / 2.0);
    aircraft->distance_km =
        6371.0 * 2.0 * atan2(sqrt(haversine), sqrt(1.0 - haversine));
    double y = sin(delta_longitude) * cos(latitude_2);
    double x = cos(latitude_1) * sin(latitude_2) -
               sin(latitude_1) * cos(latitude_2) * cos(delta_longitude);
    aircraft->bearing_deg = atan2(y, x) * 180.0 / M_PI;
    if (aircraft->bearing_deg < 0.0) {
        aircraft->bearing_deg += 360.0;
    }
}

static bool parse_aircraft_item(cJSON *source, aircraft_t *aircraft)
{
    cJSON *latitude = cJSON_GetObjectItemCaseSensitive(source, "lat");
    cJSON *longitude = cJSON_GetObjectItemCaseSensitive(source, "lon");
    if (!cJSON_IsNumber(latitude) || !cJSON_IsNumber(longitude)) {
        return false;
    }
    memset(aircraft, 0, sizeof(*aircraft));
    aircraft->latitude = latitude->valuedouble;
    aircraft->longitude = longitude->valuedouble;

    cJSON *flight = cJSON_GetObjectItemCaseSensitive(source, "flight");
    cJSON *registration = cJSON_GetObjectItemCaseSensitive(source, "r");
    cJSON *hex = cJSON_GetObjectItemCaseSensitive(source, "hex");
    const char *identifier = cJSON_IsString(flight) ? flight->valuestring :
                             cJSON_IsString(registration) ? registration->valuestring :
                             cJSON_IsString(hex) ? hex->valuestring : "";
    clean_identifier(aircraft->callsign, sizeof(aircraft->callsign), identifier);
    clean_identifier(aircraft->registration, sizeof(aircraft->registration),
                     cJSON_IsString(registration) ? registration->valuestring : "");

    cJSON *type = cJSON_GetObjectItemCaseSensitive(source, "t");
    clean_identifier(aircraft->type_code, sizeof(aircraft->type_code),
                     cJSON_IsString(type) ? type->valuestring : "");

    cJSON *altitude = cJSON_GetObjectItemCaseSensitive(source, "alt_baro");
    if (!cJSON_IsNumber(altitude)) {
        altitude = cJSON_GetObjectItemCaseSensitive(source, "alt_geom");
    }
    aircraft->altitude_m = cJSON_IsNumber(altitude)
        ? altitude->valuedouble * 0.3048 : -1.0;

    cJSON *speed = cJSON_GetObjectItemCaseSensitive(source, "gs");
    aircraft->velocity_ms = cJSON_IsNumber(speed)
        ? speed->valuedouble / 1.94384 : -1.0;
    cJSON *heading = cJSON_GetObjectItemCaseSensitive(source, "track");
    if (!cJSON_IsNumber(heading)) {
        heading = cJSON_GetObjectItemCaseSensitive(source, "true_heading");
    }
    if (!cJSON_IsNumber(heading)) {
        heading = cJSON_GetObjectItemCaseSensitive(source, "mag_heading");
    }
    aircraft->heading_deg = cJSON_IsNumber(heading) ? heading->valuedouble : -1.0;
    classify_aircraft(source, aircraft);
    populate_aircraft_geo(aircraft);
    return true;
}

static bool fetch_aircraft(aircraft_list_t *list)
{
    double radius_nm = s_radar_range_miles * 0.868976;
    char url[256];
    snprintf(url, sizeof(url),
             "https://api.adsb.lol/v2/point/%.6f/%.6f/%.1f",
             s_config.latitude_e6 / 1000000.0,
             s_config.longitude_e6 / 1000000.0, radius_nm);
    char *body = http_get_body(url, AIRCRAFT_RESPONSE_SIZE, NULL);
    if (!body) {
        return false;
    }
    cJSON *root = cJSON_Parse(body);
    cJSON *array = root ? cJSON_GetObjectItemCaseSensitive(root, "ac") : NULL;
    if (!cJSON_IsArray(array) && root) {
        array = cJSON_GetObjectItemCaseSensitive(root, "aircraft");
    }
    memset(list, 0, sizeof(*list));
    if (cJSON_IsArray(array)) {
        cJSON *item = NULL;
        cJSON_ArrayForEach(item, array) {
            aircraft_t aircraft;
            if (parse_aircraft_item(item, &aircraft) &&
                aircraft.distance_km <= s_radar_range_miles * 1.609344 &&
                list->count < AIRCRAFT_MAX) {
                list->items[list->count++] = aircraft;
            }
        }
        list->valid = true;
    }
    cJSON_Delete(root);
    free(body);
    ESP_LOGI(TAG, "adsb.lol aircraft parsed: %u", list->count);
    return list->valid;
}

static void queue_aircraft_route_prefetch(const aircraft_list_t *list)
{
    if (!list || !list->valid || !s_flight_info_queue) {
        return;
    }
    uint8_t queued = 0;
    for (uint8_t i = 0; i < list->count && queued < 2; ++i) {
        const aircraft_t *aircraft = &list->items[i];
        if (aircraft->aircraft_class != AIRCRAFT_COMMERCIAL ||
            !looks_like_airline_callsign(aircraft->callsign)) {
            continue;
        }
        queue_flight_info_request(aircraft->callsign, false);
        queued++;
    }
}

static void sd_save_aircraft_snapshot(const aircraft_list_t *list)
{
    if (!list || !list->valid) {
        return;
    }
    cJSON *root = cJSON_CreateObject();
    cJSON *items = root ? cJSON_AddArrayToObject(root, "aircraft") : NULL;
    if (!root || !items) {
        cJSON_Delete(root);
        return;
    }
    cJSON_AddNumberToObject(root, "home_latitude", s_config.latitude_e6 / 1000000.0);
    cJSON_AddNumberToObject(root, "home_longitude", s_config.longitude_e6 / 1000000.0);
    cJSON_AddNumberToObject(root, "range_miles", s_radar_range_miles);
    cJSON_AddNumberToObject(root, "count", list->count);
    for (uint8_t i = 0; i < list->count; ++i) {
        const aircraft_t *aircraft = &list->items[i];
        cJSON *item = cJSON_CreateObject();
        if (!item) {
            continue;
        }
        cJSON_AddStringToObject(item, "callsign", aircraft->callsign);
        cJSON_AddStringToObject(item, "registration", aircraft->registration);
        cJSON_AddStringToObject(item, "type", aircraft->type_code);
        cJSON_AddNumberToObject(item, "class", aircraft->aircraft_class);
        cJSON_AddNumberToObject(item, "latitude", aircraft->latitude);
        cJSON_AddNumberToObject(item, "longitude", aircraft->longitude);
        cJSON_AddNumberToObject(item, "altitude_m", aircraft->altitude_m);
        cJSON_AddNumberToObject(item, "speed_ms", aircraft->velocity_ms);
        cJSON_AddNumberToObject(item, "heading_deg", aircraft->heading_deg);
        cJSON_AddNumberToObject(item, "distance_km", aircraft->distance_km);
        cJSON_AddNumberToObject(item, "bearing_deg", aircraft->bearing_deg);
        cJSON_AddItemToArray(items, item);
    }
    if (sd_cache_write_json(SD_AIRCRAFT_SNAPSHOT_PATH, root)) {
        ESP_LOGI(TAG, "SD aircraft snapshot saved: %u aircraft", list->count);
    }
    cJSON_Delete(root);
}

static void update_aircraft_status(const char *text)
{
    if (!s_aircraft_label) {
        return;
    }
    lvgl_port_lock(0);
    lv_label_set_text(s_aircraft_label, text);
    lvgl_port_unlock();
}

static void aircraft_task(void *argument)
{
    (void)argument;
    while (true) {
        if (!s_sta_connected || !s_config.location_valid) {
            update_aircraft_status("AIRCRAFT\nWAITING FOR LOCATION");
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        aircraft_list_t pending = {0};
        update_aircraft_status("AIRCRAFT\nUPDATING LIVE RADAR");
        bool valid = fetch_aircraft(&pending);
        if (valid && xSemaphoreTake(s_aircraft_mutex, portMAX_DELAY) == pdTRUE) {
            int64_t now_us = esp_timer_get_time();
            s_aircraft = pending;
            s_aircraft_updated_us = now_us;
            aircraft_tracks_update(&pending, now_us);
            xSemaphoreGive(s_aircraft_mutex);
            char status[128];
            snprintf(status, sizeof(status),
                     "AIRCRAFT  %u LIVE\nRANGE  %.0f MI\n"
                     "#42E66C LOCAL TRAFFIC ACTIVE#",
                     pending.count, s_radar_range_miles);
            update_aircraft_status(status);
            sd_save_aircraft_snapshot(&pending);
            aircraft_tracks_save_if_due(false);
            queue_aircraft_route_prefetch(&pending);
        } else {
            update_aircraft_status("AIRCRAFT\nLIVE UPDATE FAILED");
        }
        vTaskDelay(pdMS_TO_TICKS(AIRCRAFT_REFRESH_MS));
    }
}

static BaseType_t create_app_task(TaskFunction_t task_function, const char *name,
                                  uint32_t stack_size, UBaseType_t priority)
{
    BaseType_t created = xTaskCreatePinnedToCoreWithCaps(
        task_function, name, stack_size, NULL, priority, NULL, 0,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (created == pdPASS) {
        ESP_LOGI(TAG, "Task %s started with PSRAM stack (%" PRIu32 " bytes)",
                 name, stack_size);
        return created;
    }
    ESP_LOGW(TAG, "Task %s PSRAM stack failed, trying internal stack", name);
    created = xTaskCreatePinnedToCore(
        task_function, name, stack_size, NULL, priority, NULL, 0);
    if (created != pdPASS) {
        ESP_LOGE(TAG, "Task %s could not start", name);
    }
    return created;
}

static void url_decode(char *text)
{
    char *out = text;
    for (char *p = text; *p; ++p) {
        if (*p == '+') {
            *out++ = ' ';
        } else if (*p == '%' && isxdigit((unsigned char)p[1]) &&
                   isxdigit((unsigned char)p[2])) {
            char hex[] = {p[1], p[2], '\0'};
            *out++ = (char)strtol(hex, NULL, 16);
            p += 2;
        } else {
            *out++ = *p;
        }
    }
    *out = '\0';
}

static void form_value(const char *body, const char *key, char *out, size_t size)
{
    out[0] = '\0';
    char pattern[24];
    snprintf(pattern, sizeof(pattern), "%s=", key);
    const char *start = strstr(body, pattern);
    if (!start) {
        return;
    }
    start += strlen(pattern);
    const char *end = strchr(start, '&');
    size_t len = end ? (size_t)(end - start) : strlen(start);
    len = len < size - 1 ? len : size - 1;
    memcpy(out, start, len);
    out[len] = '\0';
    url_decode(out);
}

static bool normalize_postcode(char *postcode)
{
    char compact[8] = {0};
    size_t length = 0;
    for (const char *p = postcode; *p; ++p) {
        if (isspace((unsigned char)*p)) {
            continue;
        }
        if (!isalnum((unsigned char)*p) || length >= sizeof(compact) - 1) {
            return false;
        }
        compact[length++] = (char)toupper((unsigned char)*p);
    }
    if (length == 0) {
        postcode[0] = '\0';
        return true;
    }
    if (length < 5 || length > 7) {
        return false;
    }
    size_t outward_length = length - 3;
    memcpy(postcode, compact, outward_length);
    postcode[outward_length] = ' ';
    memcpy(postcode + outward_length + 1, compact + outward_length, 3);
    postcode[length + 1] = '\0';
    return true;
}

static bool valid_api_key(const char *key, size_t max_length)
{
    for (const char *p = key; *p; ++p) {
        if (!isalnum((unsigned char)*p) && *p != '-' && *p != '_') {
            return false;
        }
    }
    return strlen(key) < max_length;
}

static void html_escape(const char *in, char *out, size_t size)
{
    size_t pos = 0;
    for (; *in && pos + 6 < size; ++in) {
        const char *replacement = NULL;
        if (*in == '&') replacement = "&amp;";
        else if (*in == '<') replacement = "&lt;";
        else if (*in == '>') replacement = "&gt;";
        else if (*in == '"') replacement = "&quot;";
        if (replacement) {
            size_t len = strlen(replacement);
            memcpy(out + pos, replacement, len);
            pos += len;
        } else {
            out[pos++] = *in;
        }
    }
    out[pos] = '\0';
}

static const char *auth_name(wifi_auth_mode_t auth)
{
    switch (auth) {
        case WIFI_AUTH_OPEN: return "open";
        case WIFI_AUTH_WPA_PSK: return "WPA";
        case WIFI_AUTH_WPA2_PSK: return "WPA2";
        case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2";
        case WIFI_AUTH_WPA3_PSK: return "WPA3";
        case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3";
        default: return "secured";
    }
}

static void append_text(char *out, size_t size, size_t *pos, const char *text)
{
    if (*pos >= size - 1) {
        return;
    }
    int written = snprintf(out + *pos, size - *pos, "%s", text);
    if (written > 0) {
        *pos += written;
        if (*pos >= size) {
            *pos = size - 1;
        }
    }
}

static void build_scan_options(char *out, size_t size)
{
    size_t pos = 0;
    append_text(out, size, &pos, "<option value=''>Select a network...</option>");
    wifi_scan_config_t scan_cfg = {.show_hidden = false};
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi scan failed: %s", esp_err_to_name(err));
        append_text(out, size, &pos, "<option value=''>Scan failed</option>");
        return;
    }
    uint16_t count = 0;
    ESP_ERROR_CHECK_WITHOUT_ABORT(esp_wifi_scan_get_ap_num(&count));
    if (count > WIFI_SCAN_MAX_APS) count = WIFI_SCAN_MAX_APS;
    wifi_ap_record_t aps[WIFI_SCAN_MAX_APS] = {0};
    err = esp_wifi_scan_get_ap_records(&count, aps);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Reading Wi-Fi scan results failed: %s", esp_err_to_name(err));
        append_text(out, size, &pos, "<option value=''>Could not read scan results</option>");
        return;
    }
    for (int i = 0; i < count; ++i) {
        if (!aps[i].ssid[0]) continue;
        char ssid[96];
        char option[256];
        html_escape((char *)aps[i].ssid, ssid, sizeof(ssid));
        snprintf(option, sizeof(option),
                 "<option value=\"%s\">%s (%d dBm, ch %d, %s)</option>",
                 ssid, ssid, aps[i].rssi, aps[i].primary, auth_name(aps[i].authmode));
        append_text(out, size, &pos, option);
    }
}

static esp_err_t index_handler(httpd_req_t *request)
{
    char *options = calloc(1, WIFI_SCAN_OPTIONS_SIZE);
    char *page = calloc(1, WEB_PAGE_SIZE);
    if (!options || !page) {
        free(options);
        free(page);
        return httpd_resp_send_err(request, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    build_scan_options(options, WIFI_SCAN_OPTIONS_SIZE);
    char saved_ssid[96];
    char saved_postcode[24];
    html_escape(s_config.ssid, saved_ssid, sizeof(saved_ssid));
    html_escape(s_config.postcode, saved_postcode, sizeof(saved_postcode));
    snprintf(page, WEB_PAGE_SIZE,
             "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
             "<title>Radar Globe Wi-Fi</title><style>"
             "body{font-family:system-ui;margin:0;background:#071018;color:#eaf8ff}"
             "main{max-width:540px;margin:auto;padding:24px}label{display:block;margin:16px 0 6px}"
             "input,select{box-sizing:border-box;width:100%%;padding:13px;border:1px solid #2b5264;"
             "border-radius:7px;background:#0d1d28;color:white}button{margin-top:20px;padding:13px 18px;"
             "border:0;border-radius:7px;background:#18d5d1;font-weight:700}.muted{color:#9bb3c0}"
             "</style><script>function pick(v){if(v)document.querySelector('[name=ssid]').value=v}</script>"
             "</head><body><main><h1>Radar + Globe Setup</h1>"
             "<p class='muted'>CrowPanel hardware validation firmware</p>"
             "<form method='post' action='/save'><label>Available networks</label>"
             "<select name='scan' onchange='pick(this.value)'>%s</select>"
             "<label>Wi-Fi SSID</label><input name='ssid' maxlength='32' value='%s'>"
             "<label>Wi-Fi password</label><input name='pass' type='password' maxlength='64' "
             "placeholder='saved password length: %u'>"
             "<label>Home postcode</label><input name='postcode' maxlength='8' "
             "autocomplete='postal-code' placeholder='e.g. SW1A 1AA' value='%s'>"
             "<p class='muted'>Used as the shared centre point for satellite and aircraft radar.</p>"
             "<label>N2YO API key</label><input name='n2yo' type='password' maxlength='47' "
             "autocomplete='off' placeholder='%s'>"
             "<p class='muted'>Used for live satellite tracking. Leave blank to keep the saved key.</p>"
             "<label>Aviationstack API key</label><input name='avstack' type='password' maxlength='47' "
             "autocomplete='off' placeholder='%s'>"
             "<p class='muted'>Used for aircraft departure/arrival times. Leave blank to keep the saved key.</p>"
             "<button>Save and reboot</button></form></main></body></html>",
             options, saved_ssid, (unsigned)strlen(s_config.password), saved_postcode,
             s_config.n2yo_key[0] ? "saved key present" : "paste N2YO API key",
             s_config.aviationstack_key[0] ? "saved key present" : "paste Aviationstack API key");
    httpd_resp_set_type(request, "text/html");
    esp_err_t err = httpd_resp_send(request, page, HTTPD_RESP_USE_STRLEN);
    free(options);
    free(page);
    return err;
}

static esp_err_t save_handler(httpd_req_t *request)
{
    if (request->content_len <= 0 || request->content_len > MAX_POST_BODY_SIZE) {
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST, "Invalid form");
    }
    char *body = calloc(1, request->content_len + 1);
    if (!body) return ESP_ERR_NO_MEM;
    int received = httpd_req_recv(request, body, request->content_len);
    if (received <= 0) {
        free(body);
        return ESP_FAIL;
    }
    char selected[33];
    char manual[33];
    char password[65];
    char postcode[9];
    char n2yo_key[48];
    char aviationstack_key[48];
    form_value(body, "scan", selected, sizeof(selected));
    form_value(body, "ssid", manual, sizeof(manual));
    form_value(body, "pass", password, sizeof(password));
    form_value(body, "postcode", postcode, sizeof(postcode));
    form_value(body, "n2yo", n2yo_key, sizeof(n2yo_key));
    form_value(body, "avstack", aviationstack_key, sizeof(aviationstack_key));
    if (!normalize_postcode(postcode)) {
        free(body);
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Enter a valid UK postcode");
    }
    if (!valid_api_key(n2yo_key, sizeof(s_config.n2yo_key))) {
        free(body);
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Invalid N2YO API key");
    }
    if (!valid_api_key(aviationstack_key, sizeof(s_config.aviationstack_key))) {
        free(body);
        return httpd_resp_send_err(request, HTTPD_400_BAD_REQUEST,
                                   "Invalid Aviationstack API key");
    }
    strlcpy(s_config.ssid, selected[0] ? selected : manual, sizeof(s_config.ssid));
    if (password[0]) {
        strlcpy(s_config.password, password, sizeof(s_config.password));
    }
    if (strcmp(s_config.postcode, postcode) != 0) {
        s_config.location_valid = false;
        s_config.latitude_e6 = 0;
        s_config.longitude_e6 = 0;
    }
    strlcpy(s_config.postcode, postcode, sizeof(s_config.postcode));
    if (n2yo_key[0]) {
        strlcpy(s_config.n2yo_key, n2yo_key, sizeof(s_config.n2yo_key));
    }
    if (aviationstack_key[0]) {
        strlcpy(s_config.aviationstack_key, aviationstack_key,
                sizeof(s_config.aviationstack_key));
    }
    save_config();
    free(body);
    httpd_resp_set_type(request, "text/html");
    httpd_resp_sendstr(request, "<html><body><h1>Saved</h1><p>Rebooting...</p></body></html>");
    vTaskDelay(pdMS_TO_TICKS(1200));
    esp_restart();
    return ESP_OK;
}

static void start_web_server(void)
{
    if (s_httpd) return;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(httpd_start(&s_httpd, &config));
    httpd_uri_t index = {.uri = "/", .method = HTTP_GET, .handler = index_handler};
    httpd_uri_t save = {.uri = "/save", .method = HTTP_POST, .handler = save_handler};
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_httpd, &index));
    ESP_ERROR_CHECK(httpd_register_uri_handler(s_httpd, &save));
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START && s_sta_join_enabled) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        s_sta_connected = false;
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        if (s_sta_join_enabled && s_wifi_retry++ < WIFI_MAX_RETRIES) {
            esp_wifi_connect();
        } else if (s_sta_join_enabled) {
            s_sta_join_enabled = false;
            xEventGroupSetBits(s_wifi_events, WIFI_FAIL_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = data;
        snprintf(s_ip_addr, sizeof(s_ip_addr), IPSTR, IP2STR(&event->ip_info.ip));
        s_sta_connected = true;
        s_wifi_retry = 0;
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init(void)
{
    s_wifi_events = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));
}

/* Without this, the device's clock stays at its power-on default and TLS
 * certificate date validation against real-world certs (issued 2023+) fails
 * intermittently depending on which cert happens to be checked -- surfacing
 * as sporadic "no matching trusted root certificate" errors on otherwise
 * valid HTTPS requests. Non-blocking: sync happens in the background once
 * Wi-Fi is up, and re-syncs whenever a new IP is obtained. */
static void start_sntp_sync(void)
{
    esp_sntp_config_t config = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    config.start = true;
    config.wait_for_sync = false;
    config.renew_servers_after_new_IP = true;
    config.ip_event_to_renew = IP_EVENT_STA_GOT_IP;
    esp_netif_sntp_init(&config);
}

static bool connect_saved_wifi(void)
{
    if (!s_config.ssid[0]) return false;
    wifi_config_t config = {0};
    strlcpy((char *)config.sta.ssid, s_config.ssid, sizeof(config.sta.ssid));
    strlcpy((char *)config.sta.password, s_config.password, sizeof(config.sta.password));
    config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    config.sta.threshold.authmode = s_config.password[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    s_sta_join_enabled = true;
    s_wifi_retry = 0;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
    ui_set_wifi("CONNECTING", s_config.ssid);
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_events, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT, pdFALSE, pdFALSE,
        pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS));
    return (bits & WIFI_CONNECTED_BIT) != 0;
}

static void start_station_for_onscreen_setup(void)
{
    s_sta_join_enabled = false;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_start());
}

static esp_err_t sd_card_try_mount(gpio_num_t cs_gpio, const char *cs_label)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = false,
        .max_files = 6,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SD_SPI_HOST;

    spi_bus_config_t bus_config = {
        .mosi_io_num = SD_GPIO_MOSI,
        .miso_io_num = SD_GPIO_MISO,
        .sclk_io_num = SD_GPIO_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096,
    };

    esp_err_t err = spi_bus_initialize(host.slot, &bus_config, SDSPI_DEFAULT_DMA);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD SPI bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    sdspi_device_config_t slot_config = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot_config.gpio_cs = cs_gpio;
    slot_config.host_id = host.slot;

    sdmmc_card_t *card = NULL;
    ESP_LOGI(TAG, "SD mount attempt using CS=%s", cs_label);
    err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_config, &mount_config, &card);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed with CS=%s: %s", cs_label, esp_err_to_name(err));
        spi_bus_free(host.slot);
        return err;
    }

    uint64_t card_bytes = (uint64_t)card->csd.capacity * card->csd.sector_size;
    ESP_LOGI(TAG, "SD mounted with CS=%s: name=%s size=%" PRIu64 " MB sector=%zu",
             cs_label, card->cid.name, card_bytes / (1024ULL * 1024ULL), card->csd.sector_size);

    FILE *check_file = fopen(SD_MOUNT_POINT "/radar_sd_check.txt", "w");
    if (check_file) {
        fprintf(check_file, "Radar SD check OK\nSize MB: %" PRIu64 "\n", card_bytes / (1024ULL * 1024ULL));
        fclose(check_file);
        ESP_LOGI(TAG, "SD write check OK: %s", SD_MOUNT_POINT "/radar_sd_check.txt");
    } else {
        ESP_LOGW(TAG, "SD write check failed");
    }

    s_sd_card = card;
    s_sd_available = true;
    sd_cache_ensure_dir();
    ESP_LOGI(TAG, "SD card mounted for runtime cache at %s", SD_MOUNT_POINT);
    return ESP_OK;
}

static void sd_card_probe_once(void)
{
    ESP_LOGI(TAG, "SD probe starting on SPI pins MOSI=%d MISO=%d SCLK=%d CS=%d",
             SD_GPIO_MOSI, SD_GPIO_MISO, SD_GPIO_SCLK, SD_GPIO_CS);

    gpio_set_pull_mode(SD_GPIO_MOSI, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SD_GPIO_MISO, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(SD_GPIO_CS, GPIO_PULLUP_ONLY);

    if (sd_card_try_mount(SD_GPIO_CS, "GPIO10") == ESP_OK) {
        return;
    }

    ESP_LOGW(TAG, "SD probe failed. Check the card is seated and formatted FAT32.");
}

void app_main(void)
{
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);

    ESP_LOGI(TAG, "CrowPanel DIS08070H V3.0 validation starting");
    s_satellite_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_satellite_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    s_starlink_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_starlink_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    s_http_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_http_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    s_aircraft_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_aircraft_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    s_sd_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_sd_mutex ? ESP_OK : ESP_ERR_NO_MEM);
    s_flight_info_queue = xQueueCreate(8, sizeof(flight_info_request_t));
    ESP_ERROR_CHECK(s_flight_info_queue ? ESP_OK : ESP_ERR_NO_MEM);
    load_config();
    ESP_ERROR_CHECK(display_init());
    ESP_ERROR_CHECK(touch_init());
    ESP_ERROR_CHECK(lvgl_init());
    sd_card_probe_once();
    route_cache_load_from_sd();
    load_starlink_catalog_from_sd();
    sd_catalog_scan();
    lvgl_port_lock(0);
    style_starlink_toggle();
    lvgl_port_unlock();

    wifi_init();
    start_sntp_sync();
    bool had_saved_network = s_config.ssid[0] != '\0';
    if (connect_saved_wifi()) {
        if (!s_config.location_valid && s_config.postcode[0]) {
            geocode_postcode();
        }
        lvgl_port_lock(0);
        render_globe();
        lvgl_port_unlock();
        char detail[128];
        snprintf(detail, sizeof(detail), "%s\n%s\nhttp://%s", s_config.ssid,
                 s_config.postcode[0] ? s_config.postcode : "Postcode not set", s_ip_addr);
        ui_set_wifi("WI-FI CONNECTED", detail);
        start_web_server();
    } else {
        if (!had_saved_network) {
            start_station_for_onscreen_setup();
        }
        lvgl_port_lock(0);
        show_wifi_settings();
        lvgl_port_unlock();
    }

    create_app_task(satellite_task, "satellite_api", SATELLITE_TASK_STACK, 3);
    create_app_task(aircraft_task, "aircraft_api", AIRCRAFT_TASK_STACK, 3);
    create_app_task(flight_info_task, "flight_info", FLIGHT_INFO_TASK_STACK, 2);
    create_app_task(starlink_refresh_task, "starlink_refresh",
                    STARLINK_REFRESH_TASK_STACK, 2);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
