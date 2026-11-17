/*
 * Copy to wifi_secrets.h IN THIS FOLDER, fill in, rebuild (sh tools/build.sh clean).
 * wifi_secrets.h is in .gitignore: never commit it. Without it the firmware builds
 * with telemetry compiled out.
 * The Pico W only joins 2.4 GHz WPA2-Personal networks (not SIT-WIFI, which is
 * WPA2-Enterprise): use a phone hotspot. MQTT_BROKER_IP = the laptop running the
 * broker, on that hotspot (iPhone hotspots give 172.20.10.x).
 */
#define WIFI_SSID       "your-network"
#define WIFI_PASSWORD   "your-password"
#define MQTT_BROKER_IP  "192.168.1.10"   /* PC/Pi running Mosquitto */
#define MQTT_PORT       1883
/* #define MQTT_USER     "user"   */
/* #define MQTT_PASSWORD "secret" */
