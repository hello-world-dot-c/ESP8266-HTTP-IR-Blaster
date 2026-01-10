# Memory Optimization Guide

This guide outlines features that can be disabled to free up memory on the ESP8266.

## Quick Wins (Already Configurable)

These features can be disabled by changing boolean flags in the code:

### 1. External IP Fetching (~2-3KB)
**Location:** Line 22
```cpp
const bool getExternalIP = true;  // Change to false
```
**Memory saved:** ~2-3KB (HTTP client, response buffer)
**Impact:** External IP won't be displayed on the web interface

### 2. Time/NTP (~3-4KB)
**Location:** Line 24
```cpp
const bool getTime = true;  // Change to false
```
**Memory saved:** ~3-4KB (UDP client, NTP code, time calculations)
**Impact:** Time-based sequence triggers won't work, no time display

### 3. State Monitoring (~1KB)
**Location:** Line 32
```cpp
const bool monitorState = true;  // Change to false
```
**Memory saved:** ~1KB (state tracking, pin monitoring)
**Impact:** USB power state monitoring disabled

### 4. mDNS Services (~2-3KB)
**Location:** Line 20
```cpp
const bool enableMDNSServices = true;  // Change to false
```
**Memory saved:** ~2-3KB (mDNS responder, OTA code)
**Impact:** Device won't be discoverable via .local hostname, OTA updates disabled

## Major Memory Savings

### 5. WiFiManager (~15-20KB) ⭐ RECOMMENDED
**Location:** `setupWifi()` function (lines 820-960)

WiFiManager is a large library that provides a web-based WiFi configuration portal. You can replace it with simple WiFi.begin() and read credentials from a config file.

**Memory saved:** ~15-20KB (largest single savings!)

**Replacement approach:**
1. Store WiFi SSID/password in `/wifi.json` file
2. Use simple `WiFi.begin(ssid, password)` 
3. If connection fails, create a simple AP mode with basic web server for initial config
4. Remove WiFiManager library from `platformio.ini`

**Example minimal WiFi setup:**
```cpp
bool setupWifiSimple() {
  // Read WiFi credentials from file
  if (LittleFS.begin() && LittleFS.exists("/wifi.json")) {
    File f = LittleFS.open("/wifi.json", "r");
    if (f) {
      DynamicJsonDocument wifiConfig(256);
      deserializeJson(wifiConfig, f);
      f.close();
      
      String ssid = wifiConfig["ssid"] | "";
      String password = wifiConfig["password"] | "";
      
      if (ssid.length() > 0) {
        WiFi.begin(ssid.c_str(), password.c_str());
        int attempts = 0;
        while (WiFi.status() != WL_CONNECTED && attempts < 20) {
          delay(500);
          yield();
          attempts++;
        }
        if (WiFi.status() == WL_CONNECTED) {
          return true;
        }
      }
    }
  }
  
  // Fallback: Create AP for initial configuration
  WiFi.mode(WIFI_AP);
  WiFi.softAP("IRController-Setup", "");
  // Simple web server for WiFi config (much smaller than WiFiManager)
  return false;
}
```

### 6. MQTT Support (~8-12KB when disabled)
**Location:** Already conditionally compiled
**How to disable:** Use build environment without `-D enabledMQTT=1`
**Memory saved:** ~8-12KB (PubSubClient library, MQTT code)
**Impact:** MQTT functionality completely removed

## Estimated Total Memory Savings

| Feature | Memory Saved | Difficulty |
|---------|-------------|------------|
| WiFiManager → Simple WiFi | 15-20KB | Medium |
| External IP | 2-3KB | Easy |
| Time/NTP | 3-4KB | Easy |
| mDNS/OTA | 2-3KB | Easy |
| State Monitoring | 1KB | Easy |
| MQTT (if not needed) | 8-12KB | Easy |
| **Total Potential** | **31-43KB** | |

## Implementation Priority

1. **Disable WiFiManager** (highest impact, ~15-20KB)
2. **Disable External IP** (easy, ~2-3KB)
3. **Disable Time/NTP** (easy, ~3-4KB) - unless you need time-based triggers
4. **Disable mDNS** (easy, ~2-3KB) - unless you need .local hostname
5. **Disable State Monitoring** (easy, ~1KB)

## Notes

- The ESP8266 has ~80KB total RAM
- Current usage is likely 50-60KB with all features enabled
- Freeing 20-30KB would significantly help with JSON operations
- WiFiManager is the single largest memory consumer that can be removed

## Testing Memory Usage

Add this to your code to monitor memory:
```cpp
Serial.print("Free heap: ");
Serial.println(ESP.getFreeHeap());
Serial.print("Largest free block: ");
Serial.println(ESP.getMaxFreeBlockSize());
```
