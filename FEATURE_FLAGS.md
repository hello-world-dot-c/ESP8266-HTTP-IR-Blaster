# Feature Flags Guide

This document explains how to disable features to save memory on the ESP8266.

## Feature Flags

All feature flags are defined at the top of `IRController.ino` (around line 25-49). You can also override them via build flags in `platformio.ini`.

### Available Flags

1. **`useWiFiManager`** (default: 0 = disabled)
   - **Memory saved:** ~15-20KB
   - **When disabled:** Uses serial prompt for WiFi credentials
   - **How it works:** On boot, waits 1 second for keypress. If pressed, prompts for SSID/password/hostname/timezone/ping interval. If Enter pressed or timeout, uses existing credentials from `/wifi.json` and `/config.json`

2. **`getExternalIP`** (default: 0 = disabled)
   - **Memory saved:** ~2-3KB
   - **When disabled:** External IP not fetched or displayed

3. **`getTime`** (default: 1 = enabled)
   - **Memory saved:** ~3-4KB
   - **When disabled:** Time/NTP disabled, time-based sequence triggers won't work

4. **`enableMDNSServices`** (default: 1 = enabled)
   - **Memory saved:** ~2-3KB
   - **When disabled:** mDNS and OTA updates disabled, `.local` hostname won't work

5. **`monitorState`** (default: 1 = enabled)
   - **Memory saved:** ~1KB
   - **When disabled:** USB power state monitoring disabled, "Device Power State" sequence trigger won't work

## How to Configure

### Method 1: Edit IRController.ino

Change the `#define` values at the top of the file:

```cpp
#define useWiFiManager 0        // 0 = disabled, 1 = enabled
#define getExternalIP 0         // 0 = disabled, 1 = enabled
#define getTime 1               // 0 = disabled, 1 = enabled
#define enableMDNSServices 1    // 0 = disabled, 1 = enabled
#define monitorState 1          // 0 = disabled, 1 = enabled
```

### Method 2: Use Build Flags in platformio.ini

Add to your environment's `build_flags`:

```ini
[env:esp12f]
build_flags = 
  -D enabledMQTT=0
  -D useWiFiManager=0
  -D getExternalIP=0
  -D getTime=1
  -D enableMDNSServices=1
  -D monitorState=1
```

## WiFiManager Replacement

When `useWiFiManager = 0`, the device uses a serial-based WiFi setup:

1. **On first boot:** No `/wifi.json` file exists, so it will prompt for credentials
2. **On subsequent boots:** 
   - Waits 1 second for any keypress
   - If key pressed: Prompts for new SSID, password, hostname, timezone, and ping interval
   - If Enter pressed or timeout: Uses existing credentials from `/wifi.json` and `/config.json`

### Serial Prompt Format

```
=== WiFi Setup ===
Press any key within 1 second to configure WiFi (or wait to use existing)... 
Enter WiFi SSID (current: MyNetwork): 
Enter WiFi Password (current: ****): 
Hostname (current: irblastbath) [Enter to skip]: 
Timezone offset (current: 1) [Enter to skip]: 
Ping interval (seconds) (current: 30) [Enter to skip]: 
```

### Configuration Storage

WiFi credentials are stored in `/wifi.json`:
```json
{
  "ssid": "YourNetworkName",
  "password": "YourPassword"
}
```

Additional configuration is stored in `/config.json`:
```json
{
  "hostname": "irblastbath",
  "timezone": 1,
  "ping_interval": 30,
  "passcode": "...",
  "mqtt_host": "...",
  ...
}
```

### Configuration Options

- **Hostname**: Device hostname (max 20 characters). Used for mDNS if `enableMDNSServices = 1`
- **Timezone**: UTC offset in hours (range: -12 to 14). Used for local time display and time-based sequence triggers
- **Ping Interval**: Interval in seconds for device online/offline checks (range: 5-300, default: 30). Used by "Device Online (Ping)" and "Device Offline (Ping)" sequence triggers

## Sequence Triggers

The following sequence triggers are available:

1. **Startup (Powerup)**: Triggers when device boots
2. **Receive IR Command**: Triggers when a specific IR command is received
3. **Transmit IR Command**: Triggers when a specific IR command is transmitted
4. **Time of Day**: Triggers at a specific time (24-hour format, requires `getTime = 1`)
5. **Periodical**: Triggers at regular intervals
6. **Device Online (Ping)**: Triggers when a network device comes online (requires ping interval configuration)
7. **Device Offline (Ping)**: Triggers when a network device goes offline (requires ping interval configuration)
8. **Device Power State**: Triggers when power state changes to "on" or "off" (requires `monitorState = 1`)

## Web Interface

When features are disabled, they are automatically hidden from the web interface:
- External IP badge/links hidden if `getExternalIP = 0`
- `.local` hostname replaced with IP address if `enableMDNSServices = 0`
- Power State badge hidden if `monitorState = 0`
- Time-based triggers hidden if `getTime = 0`
- Device Power State trigger hidden if `monitorState = 0`

## PlatformIO Configuration

**Important:** If you disable WiFiManager (`useWiFiManager = 0`), you can optionally remove it from `platformio.ini` to save compile-time dependencies:

```ini
lib_deps =
  IRremoteESP8266@^2.7
  ; tzapu/WiFiManager@0.16.0  ; Commented out when useWiFiManager=0
  ArduinoJson@^6.17
  Time@^1.6
  https://github.com/jjssoftware/Cryptosuite.git
  PubSubClient@^2.8
  https://github.com/dancol90/ESP8266Ping.git  ; Required for device online/offline triggers
```

However, the code will still compile with WiFiManager in `lib_deps` - it just won't be used if `useWiFiManager = 0`.

## Memory Savings Summary

| Feature | Memory Saved | Default |
|---------|-------------|---------|
| WiFiManager | 15-20KB | Disabled (0) |
| External IP | 2-3KB | Disabled (0) |
| Time/NTP | 3-4KB | Enabled (1) |
| mDNS/OTA | 2-3KB | Enabled (1) |
| State Monitoring | 1KB | Enabled (1) |
| **Total Potential** | **23-31KB** | |

## Recommended Settings for Maximum Memory

For maximum memory savings while keeping core functionality:

```cpp
#define useWiFiManager 0        // Use serial WiFi (saves 15-20KB)
#define getExternalIP 0         // Disable external IP (saves 2-3KB)
#define getTime 1               // Keep time for sequence triggers
#define enableMDNSServices 0    // Disable mDNS/OTA (saves 2-3KB)
#define monitorState 0          // Disable state monitoring (saves 1KB)
```

This saves approximately **20-27KB** while keeping time-based sequence triggers working.

## Recommended Settings for Full Features

For full feature set with all triggers available:

```cpp
#define useWiFiManager 0        // Use serial WiFi (saves 15-20KB)
#define getExternalIP 0         // Disable external IP (saves 2-3KB)
#define getTime 1               // Enable time for time-based triggers
#define enableMDNSServices 1    // Enable mDNS/OTA for .local hostname
#define monitorState 1          // Enable state monitoring for power state triggers
```

This provides all sequence triggers while still saving **17-25KB** by using serial WiFi configuration instead of WiFiManager.
