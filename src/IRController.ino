#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <IRrecv.h>
#include <IRutils.h>
#include <ESP8266WiFi.h>
#include <WiFiManager.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WebServer.h>
#include <ArduinoJson.h>
#include <Ticker.h>
#include <TimeLib.h>
#include <LittleFS.h>
#include <vector>
#include <algorithm>

// User settings are below here
//+=============================================================================
// #define enabledMQTT 0                                       // Enable MQTT; this disables lots of other code as the MQTT client is very memory intensive

const bool enableMDNSServices = true;                          // Use mDNS services, must be enabled for ArduinoOTA
const bool bypassLocalAuth = true;                             // Allow local traffic to bypass HMAC check
const bool getExternalIP = true;                               // Set to false to disable querying external IP

const bool getTime = true;                                     // Set to false to disable querying for the time
const int timeZone = -5;                                       // Timezone (-5 is EST)

const bool toggleRC = true;                                    // Toggle RC signals every other transmission

const uint16 packetSize = 2048;                                // Size of the JSON array to decode incoming commands
const unsigned int captureBufSize = 1024;                      // Size of the IR capture buffer.

const bool monitorState = true;                                // Monitor device state using external USB power detection
const char* stateKey = "state";                                // Key to use for state power reporting

const bool mqtt_publish = true;                               // Publish MQTT device state

#if defined(ARDUINO_ESP8266_WEMOS_D1R1) || defined(ARDUINO_ESP8266_WEMOS_D1MINI) || defined(ARDUINO_ESP8266_WEMOS_D1MINIPRO) || defined(ARDUINO_ESP8266_WEMOS_D1MINILITE)
const uint16_t  pinr1 = D5;                                    // Receiving pin (GPIO14)
const uint16_t  pins1 = D6;                                    // Transmitting preset 1 (GPIO12)
const uint16_t  configpin = D2;                                // Reset Pin (GPIO4)
const uint16_t  pins2 = 5;                                     // Transmitting preset 2
const uint16_t  pins3 = 12;                                    // Transmitting preset 3
const uint16_t  pinp1 = 13;                                    // Transmitting preset 4
#else
const uint16_t  pinr1 = 14;                                    // Receiving pin
const uint16_t  pins1 = 4;                                     // Transmitting preset 1
const uint16_t  configpin = 10;                                // Reset Pin
const uint16_t  pins2 = 5;                                     // Transmitting preset 2
const uint16_t  pins3 = 12;                                    // Transmitting preset 3
const uint16_t  pinp1 = 13;                                    // Transmitting preset 4
#endif
//+=============================================================================
// User settings are above here

#if enabledMQTT == 1
#include <PubSubClient.h>

// Declare secure client; whether it's used depends on `disableTLS` and runtime port selection
WiFiClientSecure secureClient;
extern WiFiClient client; // defined later
PubSubClient *mqtt_client = NULL; // allocated in setup based on port (TLS vs plain)
#endif

// Include SHA256/OTA/MDNS/NTP when either MQTT is disabled or TLS is disabled
#if !(defined(enabledMQTT) && enabledMQTT == 1 && defined(disableTLS) && disableTLS == 0)
#include <ArduinoOTA.h>
#include <ESP8266mDNS.h>
#include "sha256.h"
static const char ntpServerName[] = "fritz.box"; //"time.google.com";
unsigned int localPort = 8888;                                 // Local port to listen for UDP packets
WiFiUDP ntpUDP;
#endif

const int ledpin = LED_BUILTIN;                                // Built in LED defined for WEMOS people
const char *wifi_config_name = "IR Controller Configuration";
const char serverName[] = "checkip.dyndns.org";

int lastState = LOW;
int port = 80;
int mqtt_port = 8883;
char passcode[20] = "";
char host_name[20] = "";
char port_str[6] = "80";
char user_id[60] = "";

// MQTT settings
char mqtt_host[100] = "";
char mqtt_port_str[6] = "1883";
char mqtt_user[20] = "";
char mqtt_pass[20] = "";
// MQTT topic prefixes (command subscribe / telemetry publish)
const char mqttSub[] = "cmnd";
const char mqttPub[] = "tele";

// Static IP settings
char static_ip[16] = "";
char static_gw[16] = "";
char static_sn[16] = "";
char static_dns[16] = "";

Ticker ticker;
HTTPClient http;
WiFiClient client;
ESP8266WebServer *server = NULL;

DynamicJsonDocument deviceState(128);

long mqtt_lastReconnectAttempt = 0;

bool shouldSaveConfig = false;                                 // Flag for saving data
bool holdReceive = false;                                      // Flag to prevent IR receiving while transmitting

IRrecv irrecv(pinr1, captureBufSize, 35);
IRsend irsend1(pins1);
IRsend irsend2(pins2);
IRsend irsend3(pins3);

const unsigned long resetfrequency = 259200000;                // 72 hours in milliseconds for external IP reset

bool _rc5toggle = false;
bool _rc6toggle = false;

char _ip[16] = "";

unsigned long lastupdate = 0;

bool authError = false;
time_t timeAuthError = 0;
bool externalIPError = false;
bool userIDError = false;

// Shared JSON document for lightweight sequence trigger checks to avoid
// repeated heap allocations and large stack usage in checkSequenceTriggers.
static StaticJsonDocument<1024> sequenceTriggerDocs;

class Code {
  public:
    char encoding[14] = "";
    char address[20] = "";
    char command[40] = "";
    char data[40] = "";
    String raw = "";
    int bits = 0;
    time_t timestamp = 0;
    bool valid = false;
};

// Sequence state management
struct SequenceState {
  int sequenceIndex = -1;           // Index in sequences.json array
  int currentElement = 0;          // Current element being executed
  String state = "waiting";        // waiting, running, stopped
  unsigned long waitEndTime = 0;   // For 'wait' elements
  unsigned long lastPeriodicTrigger = 0; // For 'periodical' triggers
  unsigned long lastReceiveCheck = 0;    // For 'wait_for_receive' elements
  uint64_t waitForReceiveCode = 0;      // Code to wait for
  decode_type_t waitForReceiveType = UNKNOWN; // Type of code to wait for
  bool startupTriggered = false;   // Track if startup trigger already fired
};

std::vector<SequenceState> sequenceStates;

// Declare prototypes
void sendCodePage(Code selCode);
void sendCodePage(Code selCode, int httpcode);
void cvrtCode(Code& codeData, decode_results *results);
void copyCode (Code& c1, Code& c2); 
void sendSequenceForm(int editId);
void processSequences();
void startSequence(int sequenceIndex);
void startSequence(int sequenceIndex, String sequenceName);
void stopSequence(int sequenceIndex);
void checkSequenceTriggers(String triggerType, int cmdIndex = -1);

Code last_recv;
Code last_recv_2;
Code last_send;
Code last_send_2;
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
Code last_recv_3;
Code last_recv_4;
Code last_recv_5;
Code last_send_3;
Code last_send_4;
Code last_send_5;
#endif


//+=============================================================================
// Callback notifying us of the need to save config
//
void saveConfigCallback () {
  Serial.println("Should save config");
  shouldSaveConfig = true;
}


//+=============================================================================
// Reenable IR receiving
//
void resetReceive() {
  if (holdReceive) {
    Serial.println("Reenabling receiving");
    irrecv.resume();
    holdReceive = false;
  }
}


//+=============================================================================
// Sequence editor form
// editId == 0 -> new sequence, >0 -> edit existing (1-based index)
//+=============================================================================
void sendSequenceForm(int editId) {
  sendHeader(200);
  server->sendContent_P("<div class='row'><div class='col-md-12'><h2>");
  if (editId > 0) server->sendContent_P("Edit Sequence");
  else server->sendContent_P("Add New Sequence");
  server->sendContent_P("</h2></div></div>");

  // Load commands for dropdown - extract names into String array to save memory
  // This avoids keeping the full JSON document in memory
  std::vector<String> cmdNames;
  if (LittleFS.begin() && LittleFS.exists("/commands.json")) {
    File f = LittleFS.open("/commands.json","r");
    if (f) {
      size_t fileSize = f.size();
      // Calculate capacity: file size + 20% overhead, cap at 16KB to be safe
      size_t calculatedCapacity = (size_t)(fileSize * 1.2);
      size_t docCapacity = (calculatedCapacity < 16384) ? calculatedCapacity : 16384;
      if (docCapacity < 1024) docCapacity = 1024;
      
      DynamicJsonDocument cmdDocs(docCapacity);
      DeserializationError err = deserializeJson(cmdDocs, f);
      f.close();
      if (err) {
        Serial.print("sendSequenceForm: commands.json deserialize error: ");
        Serial.print(err.c_str());
        Serial.print(" (fileSize=");
        Serial.print(fileSize);
        Serial.print(", capacity=");
        Serial.print(docCapacity);
        Serial.println(")");
      } else if (!cmdDocs.is<JsonArray>()) {
        Serial.println("sendSequenceForm: commands.json is not a JsonArray");
      } else {
        JsonArray arr = cmdDocs.as<JsonArray>();
        // Extract just the names into a String vector
        for (size_t i = 0; i < arr.size(); i++) {
          JsonObject cmd = arr[i];
          String name = cmd["name"] | "";
          cmdNames.push_back(name);
        }
        Serial.print("sendSequenceForm: extracted ");
        Serial.print(cmdNames.size());
        Serial.println(" command names");
        // cmdDocs goes out of scope here, freeing memory
      }
    }
  }

  // Load existing sequence if editing
  // Use a modest JSON document size; sequences.json is typically small
  DynamicJsonDocument seqDocs(2048);
  JsonObject seqObj;
  if (editId > 0 && LittleFS.begin() && LittleFS.exists("/sequences.json")) {
    File f = LittleFS.open("/sequences.json","r");
    if (f) {
      DeserializationError err = deserializeJson(seqDocs, f);
      f.close();
      if (!err && seqDocs.is<JsonArray>()) {
        JsonArray arr = seqDocs.as<JsonArray>();
        int idx = editId - 1;
        if (idx >= 0 && idx < static_cast<int>(arr.size())) {
          seqObj = arr[idx];
        }
      } else if (err) {
        Serial.print("sendSequenceForm: sequences.json deserialize error: ");
        Serial.println(err.c_str());
      } else {
        Serial.println("sendSequenceForm: sequences.json is not a JsonArray");
      }
    }
  }

  String name = seqObj["name"] | "";
  String trigger = seqObj["trigger"] | "startup";
  String triggerParam = "";
  if (seqObj.containsKey("trigger_cmd_index")) {
    triggerParam = String(seqObj["trigger_cmd_index"] | -1);
  } else if (seqObj.containsKey("trigger_time")) {
    triggerParam = String(seqObj["trigger_time"] | "");
  } else if (seqObj.containsKey("trigger_period")) {
    triggerParam = String(seqObj["trigger_period"] | 0);
  }

  server->sendContent_P("<form method='POST' action='/savesequence'>");
  if (editId > 0) {
    server->sendContent((String("<input type='hidden' name='original_id' value='") + String(editId) + "'>").c_str());
  }
  server->sendContent_P("<div class='form-group'><label>Sequence Name:</label>");
  server->sendContent((String("<input type='text' class='form-control' name='name' value='") + name + "' required></div>").c_str());

  // Trigger type
  server->sendContent_P("<div class='form-group'><label>Trigger Type:</label>");
  server->sendContent_P("<select class='form-control' name='trigger' id='triggerSelect' onchange='updateTriggerParams()'>");
  server->sendContent_P("<option value='startup'");
  if (trigger == "startup") server->sendContent_P(" selected");
  server->sendContent_P(">Startup (Powerup)</option>");
  server->sendContent_P("<option value='on_receive'");
  if (trigger == "on_receive") server->sendContent_P(" selected");
  server->sendContent_P(">Receive IR Command</option>");
  server->sendContent_P("<option value='on_transmit'");
  if (trigger == "on_transmit") server->sendContent_P(" selected");
  server->sendContent_P(">Transmit IR Command</option>");
  server->sendContent_P("<option value='time_of_day'");
  if (trigger == "time_of_day") server->sendContent_P(" selected");
  server->sendContent_P(">Time of Day</option>");
  server->sendContent_P("<option value='periodical'");
  if (trigger == "periodical") server->sendContent_P(" selected");
  server->sendContent_P(">Periodical</option>");
  server->sendContent_P("</select></div>");

  // Trigger parameter area
  server->sendContent_P("<div class='form-group' id='triggerParamGroup' style='display:none;'>");
  server->sendContent_P("<label id='triggerParamLabel'>Trigger Parameter:</label>");
  // Command dropdown for on_receive/on_transmit
  server->sendContent_P("<select class='form-control' name='trigger_cmd_index' id='triggerCmdSelect' style='display:none;'>");
  server->sendContent_P("<option value='-1'>Select Command</option>");
  for (size_t i = 0; i < cmdNames.size(); i++) {
    String cmdName = cmdNames[i];
    server->sendContent((String("<option value='") + String(i) + "'").c_str());
    if (triggerParam == String(i)) server->sendContent_P(" selected");
    server->sendContent((String(">") + cmdName + "</option>").c_str());
  }
  server->sendContent_P("</select>");
  // Time input for time_of_day
  server->sendContent_P("<input type='time' class='form-control' name='trigger_time' id='triggerTimeInput' style='display:none;'");
  if (trigger == "time_of_day" && triggerParam.length() > 0) {
    server->sendContent((String(" value='") + triggerParam + "'").c_str());
  }
  server->sendContent_P(">");
  // Period input for periodical
  server->sendContent_P("<input type='number' class='form-control' name='trigger_period' id='triggerPeriodInput' style='display:none;' min='1' placeholder='Seconds'");
  if (trigger == "periodical" && triggerParam.length() > 0) {
    server->sendContent((String(" value='") + triggerParam + "'").c_str());
  }
  server->sendContent_P(">");
  server->sendContent_P("</div>");

  // Elements
  server->sendContent_P("<div class='form-group'><label>Sequence Elements:</label>");
  server->sendContent_P("<div id='elementsContainer'>");

  bool hasElements = seqObj.containsKey("elements") && seqObj["elements"].is<JsonArray>() &&
                     seqObj["elements"].as<JsonArray>().size() > 0;

  if (hasElements) {
    JsonArray elements = seqObj["elements"].as<JsonArray>();
    for (size_t i = 0; i < elements.size(); i++) {
      JsonObject el = elements[i];
      String action = el["action"] | "transmit";
      int value = el["value"] | 1;
      int cmdIdx = el["cmd_index"] | -1;
      int seqIdx = el["sequence_index"] | -1;

      server->sendContent_P("<div class='element-row' style='margin-bottom:10px; padding:10px; border:1px solid #ddd;'>");
      server->sendContent_P("<select class='form-control' name='element_action[]' style='display:inline-block; width:200px;' onchange='updateElement(this)'>");
      server->sendContent_P("<option value='wait'");
      if (action == "wait") server->sendContent_P(" selected");
      server->sendContent_P(">Wait (seconds)</option>");
      server->sendContent_P("<option value='transmit'");
      if (action == "transmit") server->sendContent_P(" selected");
      server->sendContent_P(">Transmit Command</option>");
      server->sendContent_P("<option value='wait_for_receive'");
      if (action == "wait_for_receive") server->sendContent_P(" selected");
      server->sendContent_P(">Wait for Receive</option>");
      server->sendContent_P("<option value='stop'");
      if (action == "stop") server->sendContent_P(" selected");
      server->sendContent_P(">Stop</option>");
      server->sendContent_P("<option value='run_sequence'");
      if (action == "run_sequence") server->sendContent_P(" selected");
      server->sendContent_P(">Run Sequence</option>");
      server->sendContent_P("</select>");

      // Number input - show only for "wait" action
      server->sendContent_P("<input type='number' class='form-control' name='element_value[]' min='1' placeholder='Seconds'");
      if (action == "wait") {
        server->sendContent_P(" style='display:inline-block; width:150px; margin-left:10px;'");
        server->sendContent((String(" value='") + String(value) + "'").c_str());
      } else {
        server->sendContent_P(" style='display:none;'");
      }
      server->sendContent_P(">");

      // Command select - show only for "transmit" or "wait_for_receive" actions
      server->sendContent_P("<select class='form-control' name='element_cmd_index[]'");
      if (action == "transmit" || action == "wait_for_receive") {
        server->sendContent_P(" style='display:inline-block; width:200px; margin-left:10px;'");
      } else {
        server->sendContent_P(" style='display:none;'");
      }
      server->sendContent_P(">");
      server->sendContent_P("<option value='-1'>Select Command</option>");
      for (size_t j = 0; j < cmdNames.size(); j++) {
        String cmdName = cmdNames[j];
        server->sendContent((String("<option value='") + String(j) + "'").c_str());
        if (cmdIdx == static_cast<int>(j)) server->sendContent_P(" selected");
        server->sendContent((String(">") + cmdName + "</option>").c_str());
      }
      server->sendContent_P("</select>");

      // Sequence select - show only for "run_sequence" action
      server->sendContent_P("<select class='form-control' name='element_sequence_index[]'");
      if (action == "run_sequence") {
        server->sendContent_P(" style='display:inline-block; width:200px; margin-left:10px;'");
      } else {
        server->sendContent_P(" style='display:none;'");
      }
      server->sendContent_P(">");
      server->sendContent_P("<option value='-1'>Select Sequence</option>");
      // Build a simple list of sequences by name from sequences.json (if available)
      // For memory safety, we won't reload here; instead, we assume indices correspond
      // to positions in /sequences.json as shown on the list page.
      // Use the same seqDocs/arr already loaded when editing.
      if (seqObj && seqDocs.is<JsonArray>()) {
        JsonArray sarr = seqDocs.as<JsonArray>();
        for (size_t sj = 0; sj < sarr.size(); sj++) {
          JsonObject sobj = sarr[sj];
          String sname = sobj["name"] | "";
          server->sendContent((String("<option value='") + String(sj) + "'").c_str());
          if (seqIdx == static_cast<int>(sj)) server->sendContent_P(" selected");
          server->sendContent((String(">") + sname + "</option>").c_str());
        }
      }
      server->sendContent_P("</select>");

      server->sendContent_P("<button type='button' class='btn btn-danger btn-sm' onclick='this.parentElement.remove()' style='margin-left:10px;'>Remove</button>");
      server->sendContent_P("</div>");
    }
  } else {
    // Render a single default element row
    server->sendContent_P("<div class='element-row' style='margin-bottom:10px; padding:10px; border:1px solid #ddd;'>");
    server->sendContent_P("<select class='form-control' name='element_action[]' style='display:inline-block; width:200px;' onchange='updateElement(this)'>");
    server->sendContent_P("<option value='wait'");
    server->sendContent_P(">Wait (seconds)</option>");
    server->sendContent_P("<option value='transmit' selected>Transmit Command</option>");
    server->sendContent_P("<option value='wait_for_receive'>Wait for Receive</option>");
    server->sendContent_P("<option value='stop'>Stop</option>");
    server->sendContent_P("<option value='run_sequence'>Run Sequence</option>");
    server->sendContent_P("</select>");

    // Number input - hidden by default since action is "transmit"
    server->sendContent_P("<input type='number' class='form-control' name='element_value[]' style='display:none;' min='1' placeholder='Seconds'>");

    // Command select - shown by default since action is "transmit"
    server->sendContent_P("<select class='form-control' name='element_cmd_index[]' style='display:inline-block; width:200px; margin-left:10px;'>");
    server->sendContent_P("<option value='-1'>Select Command</option>");
    for (size_t j = 0; j < cmdNames.size(); j++) {
      String cmdName = cmdNames[j];
      server->sendContent((String("<option value='") + String(j) + "'").c_str());
      server->sendContent((String(">") + cmdName + "</option>").c_str());
    }
    server->sendContent_P("</select>");

    // Sequence select - hidden by default
    server->sendContent_P("<select class='form-control' name='element_sequence_index[]' style='display:none; width:200px; margin-left:10px;'>");
    server->sendContent_P("<option value='-1'>Select Sequence</option>");
    if (seqDocs.is<JsonArray>()) {
      JsonArray sarr = seqDocs.as<JsonArray>();
      for (size_t sj = 0; sj < sarr.size(); sj++) {
        JsonObject sobj = sarr[sj];
        String sname = sobj["name"] | "";
        server->sendContent((String("<option value='") + String(sj) + "'>" + sname + "</option>").c_str());
      }
    }
    server->sendContent_P("</select>");

    server->sendContent_P("<button type='button' class='btn btn-danger btn-sm' onclick='this.parentElement.remove()' style='margin-left:10px;'>Remove</button>");
    server->sendContent_P("</div>");
  }

  server->sendContent_P("</div>");
  server->sendContent_P("<button type='button' class='btn btn-default' onclick='addElement()'>Add Element</button>");
  server->sendContent_P("</div>");

  server->sendContent_P("<button type='submit' class='btn btn-primary'>Save Sequence</button> ");
  server->sendContent_P("<a href='/sequences' class='btn btn-default'>Cancel</a>");
  server->sendContent_P("</form>");

  // JavaScript
  server->sendContent_P("<script>");
  server->sendContent_P("function updateTriggerParams(){var t=document.getElementById('triggerSelect').value;");
  server->sendContent_P("var g=document.getElementById('triggerParamGroup');");
  server->sendContent_P("var cs=document.getElementById('triggerCmdSelect');");
  server->sendContent_P("var ti=document.getElementById('triggerTimeInput');");
  server->sendContent_P("var pi=document.getElementById('triggerPeriodInput');");
  server->sendContent_P("var l=document.getElementById('triggerParamLabel');");
  server->sendContent_P("cs.style.display='none';ti.style.display='none';pi.style.display='none';");
  server->sendContent_P("if(t=='on_receive'||t=='on_transmit'){g.style.display='block';l.innerHTML='Command:';cs.style.display='block';}");
  server->sendContent_P("else if(t=='time_of_day'){g.style.display='block';l.innerHTML='Time:';ti.style.display='block';}");
  server->sendContent_P("else if(t=='periodical'){g.style.display='block';l.innerHTML='Every (seconds):';pi.style.display='block';}");
  server->sendContent_P("else{g.style.display='none';}}");
  server->sendContent_P("function addElement(){");
  server->sendContent_P("  var c=document.getElementById('elementsContainer');");
  server->sendContent_P("  var tpl=c.querySelector('.element-row');");
  server->sendContent_P("  var d;");
  server->sendContent_P("  if(tpl){d=tpl.cloneNode(true);}else{d=document.createElement('div');d.className='element-row';}");
  server->sendContent_P("  var sel=d.querySelector('select[name=\"element_action[]\"]');");
  server->sendContent_P("  var val=d.querySelector('input[name=\"element_value[]\"]');");
  server->sendContent_P("  var cmd=d.querySelector('select[name=\"element_cmd_index[]\"]');");
  server->sendContent_P("  var seq=d.querySelector('select[name=\"element_sequence_index[]\"]');");
  server->sendContent_P("  if(sel){sel.value='transmit';}");
  server->sendContent_P("  if(val){val.value='1';val.style.display='none';}");
  server->sendContent_P("  if(cmd){cmd.value='-1';cmd.style.cssText='display:inline-block; width:200px; margin-left:10px;';}");
  server->sendContent_P("  if(seq){seq.value='-1';seq.style.display='none';}");
  server->sendContent_P("  c.appendChild(d);}");
  server->sendContent_P("function updateElement(s){");
  server->sendContent_P("  var r=s.parentElement;");
  server->sendContent_P("  var v=r.querySelector('input[type=\"number\"]');");
  server->sendContent_P("  var c=r.querySelector('select[name=\"element_cmd_index[]\"]');");
  server->sendContent_P("  var q=r.querySelector('select[name=\"element_sequence_index[]\"]');");
  server->sendContent_P("  if(s.value=='wait'){");
  server->sendContent_P("    if(v){v.style.cssText='display:inline-block; width:150px; margin-left:10px;';}");
  server->sendContent_P("    if(c){c.style.display='none';}");
  server->sendContent_P("    if(q){q.style.display='none';}");
  server->sendContent_P("  }else if(s.value=='transmit'||s.value=='wait_for_receive'){");
  server->sendContent_P("    if(v){v.style.display='none';}");
  server->sendContent_P("    if(c){c.style.cssText='display:inline-block; width:200px; margin-left:10px;';}");
  server->sendContent_P("    if(q){q.style.display='none';}");
  server->sendContent_P("  }else if(s.value=='run_sequence'){");
  server->sendContent_P("    if(v){v.style.display='none';}");
  server->sendContent_P("    if(c){c.style.display='none';}");
  server->sendContent_P("    if(q){q.style.cssText='display:inline-block; width:200px; margin-left:10px;';}");
  server->sendContent_P("  }else{");
  server->sendContent_P("    if(v){v.style.display='none';}");
  server->sendContent_P("    if(c){c.style.display='none';}");
  server->sendContent_P("    if(q){q.style.display='none';}");
  server->sendContent_P("  }}");
  server->sendContent_P("updateTriggerParams();");
  server->sendContent_P("</script>");

  sendFooter();
}

//+=============================================================================
// Valid user_id formatting
//
bool validUID(char* user_id) {
  if (!String(user_id).startsWith("amzn1.account.")) {
      Serial.println("Warning, user_id appears to be in the wrong format, security check will most likely fail. Should start with amzn1.account.***");
      return false;
    }
    return true;
}


//+=============================================================================
// Valid EPOCH time retrieval
//
bool validEPOCH(time_t timenow, const char* source = nullptr) {
  // Threshold roughly corresponds to year ~1999 (safe lower bound)
  if (timenow < 922838400) {
    String server = (source != nullptr) ? String(source) : String("(unknown)");
    Serial.println("Epoch time from time server appears invalid or unexpectedly old. Possible NTP failure.");
    Serial.println("  Server contacted: " + server);
    Serial.print("  Raw epoch returned: ");
    Serial.println(timenow);

    time_t assumedNow = now() - (timeZone * SECS_PER_HOUR);
    Serial.print("  Assumed local epoch now: ");
    Serial.println(assumedNow);
    Serial.print("  Assumed local time (HH:MM:SS): ");
    Serial.println(epochToString(assumedNow));

    Serial.println("  If this persists, check network connectivity and that the NTP server is reachable.");
    return false;
  }
  return true;
}


//+=============================================================================
// EPOCH time to String
//
String epochToString(time_t timenow) {
  unsigned long hours = (timenow % 86400L) / 3600;
  String hourStr = hours < 10 ? "0" + String(hours) : String(hours);

  unsigned long minutes = (timenow % 3600) / 60;
  String minuteStr = minutes < 10 ? "0" + String(minutes) : String(minutes);

  unsigned long seconds = (timenow % 60);
  String secondStr = seconds < 10 ? "0" + String(seconds) : String(seconds);
  return hourStr + ":" + minuteStr + ":" + secondStr;
}


//+=============================================================================
// Format epoch to ISO datetime string YYYY-MM-DD HH:MM:SS (local)
//
String formatEpochISO(time_t timenow) {
  char buf[32];
  int Y = year(timenow);
  int M = month(timenow);
  int D = day(timenow);
  int h = hour(timenow);
  int m = minute(timenow);
  int s = second(timenow);
  snprintf(buf, sizeof(buf), "%04d-%02d-%02d %02d:%02d:%02d", Y, M, D, h, m, s);
  return String(buf);
}

//+=============================================================================
// Valid command request using HMAC
//
bool validateHMAC(String epid, String mid, String timestamp, String signature, IPAddress clientIP) {
    userIDError = false;
    authError = false;
    timeAuthError = 0;

    if (allowLocalBypass(clientIP)) {
      Serial.println("Bypassing HMAC security as this is a local network request");
      return true;
    }

#if enabledMQTT == 1
    return false;
#else
    userIDError = !(validUID(user_id));

    time_t timethen = timestamp.toInt();
    time_t timenow = now() - (timeZone * SECS_PER_HOUR);
    time_t timediff = abs(timethen - timenow);
    if (timediff > 30) {
      Serial.println("Failed security check, signature is too old");
      Serial.print("Server: ");
      Serial.println(timethen);
      Serial.print("Local: ");
      Serial.println(timenow);
      Serial.print("MID: ");
      Serial.println(mid);
      timeAuthError = timediff;
      validEPOCH(timenow, ntpServerName);
      return false;
    }

    uint8_t *hash;
    String key = String(user_id);
    Sha256.initHmac((uint8_t*)key.c_str(), key.length()); // key, and length of key in bytes
    Sha256.print(epid);
    Sha256.print(mid);
    Sha256.print(timestamp);
    hash = Sha256.resultHmac();
    String computedSignature = bin2hex(hash, HASH_LENGTH);

    if (computedSignature != signature) {
      Serial.println("Failed security check, signatures do not match");
      Serial.print("1: ");
      Serial.println(signature);
      Serial.print("2: ");
      Serial.println(computedSignature);
      Serial.print("MID: ");
      Serial.println(mid);
      authError = true;
      return false;
    }

    Serial.println("Passed security check");
    Serial.print("MID: ");
    Serial.println(mid);
    return true;
#endif
}

//+=============================================================================
// Check if client request is coming from a local IP address
//
bool isInSubnet(IPAddress address) {
    Serial.print("Client IP: ");
    Serial.println(address.toString());

    uint32_t mask = uint32_t(WiFi.subnetMask());

    /*
    uint32_t net_lower = (uint32_t(WiFi.localIP()) & mask);
    uint32_t net_upper = (net_lower | (~mask));
    Serial.println(IPAddress(net_lower).toString());
    Serial.println(IPAddress(net_upper).toString());
    */

    return ((uint32_t(address) & mask) == (uint32_t(WiFi.localIP()) & mask));
}

//+=============================================================================
// Allow local traffic to bypass security
//
bool allowLocalBypass(IPAddress clientIP) {
  return (bypassLocalAuth && isInSubnet(clientIP));
}

//+=============================================================================
// Passcode valid check
//
bool isPasscodeValid(String pass) {
  return ((strlen(passcode) == 0) || (pass == passcode));
}


//+=============================================================================
// Toggle state
//
void tick()
{
  int state = digitalRead(ledpin);  // get the current state of GPIO1 pin
  digitalWrite(ledpin, !state);     // set pin to the opposite state
}


//+=============================================================================
// Get External IP Address
//
String externalIP()
{
  if (!getExternalIP) {
    return "0.0.0.0"; // User doesn't want the external IP
  }

  if (strlen(_ip) > 0) {
    unsigned long delta = millis() - lastupdate;
    if (delta > resetfrequency || lastupdate == 0) {
      Serial.println("Reseting cached external IP address");
      strncpy(_ip, "", 16); // Reset the cached external IP every 72 hours
    } else {
      return String(_ip); // Return the cached external IP
    }
  }

  externalIPError = false;
  unsigned long start = millis();
  http.setTimeout(5000);
  http.begin(client, serverName, 8245);
  int httpCode = http.GET();

  if (httpCode > 0 && httpCode == HTTP_CODE_OK) {
    String payload = http.getString();
    int pos_start = payload.indexOf("IP Address") + 12; // add 10 for "IP Address" and 2 for ":" + "space"
    int pos_end = payload.indexOf("</body>", pos_start); // add nothing
    strncpy(_ip, payload.substring(pos_start, pos_end).c_str(), 16);
    Serial.print(F("External IP: "));
    Serial.println(_ip);
    lastupdate = millis();
  } else {
    Serial.println("Error retrieving external IP");
    Serial.print("HTTP Code: ");
    Serial.println(httpCode);
    Serial.println(http.errorToString(httpCode));
    externalIPError = true;
  }

  http.end();
  Serial.print("External IP address request took ");
  Serial.print(millis() - start);
  Serial.println(" ms");

  return _ip;
}


//+=============================================================================
// Turn off the Led after timeout
//
void disableLed()
{
  digitalWrite(ledpin, HIGH);                           // Shut down the LED
  ticker.detach();                                      // Stopping the ticker
}


//+=============================================================================
// Gets called when WiFiManager enters configuration mode
//
void configModeCallback (WiFiManager *myWiFiManager) {
  Serial.println("Entered config mode");
  Serial.println(WiFi.softAPIP());
  //if you used auto generated SSID, print it
  Serial.println(myWiFiManager->getConfigPortalSSID());
  //entered config mode, make led toggle faster
  ticker.attach(0.2, tick);
}


//+=============================================================================
// Gets called when device loses connection to the accesspoint
//
void lostWifiCallback (const WiFiEventStationModeDisconnected& evt) {
  Serial.println("Lost Wifi");
  // reset and try again, or maybe put it to deep sleep
  ESP.reset();
  delay(1000);
}


//+=============================================================================
// First setup of the Wifi.
// If return true, the Wifi is well connected.
// Should not return false if Wifi cannot be connected, it will loop
//
bool setupWifi(bool resetConf) {
  // start ticker with 0.5 because we start in AP mode and try to connect
  ticker.attach(0.5, tick);
  
  WiFi.mode(WIFI_STA); // To make sure STA mode is preserved by WiFiManager and resets it after config is done.
  
  // WiFiManager
  // Local intialization. Once its business is done, there is no need to keep it around
  WiFiManager wifiManager;

  // set callback that gets called when connecting to previous WiFi fails, and enters Access Point mode
  wifiManager.setAPCallback(configModeCallback);
  // set config save notify callback
  wifiManager.setSaveConfigCallback(saveConfigCallback);

  // Reset device if on config portal for greater than 3 minutes
  wifiManager.setConfigPortalTimeout(180);

  if (LittleFS.begin()) {
    Serial.println("Mounted file system");
    if (LittleFS.exists("/config.json")) {
      //file exists, reading and loading
      Serial.println("Reading config file");
      File configFile = LittleFS.open("/config.json", "r");
      if (configFile) {
        Serial.println("Opened config file");
        size_t size = configFile.size();
        // Allocate a buffer to store contents of the file.
        std::unique_ptr<char[]> buf(new char[size]);

        configFile.readBytes(buf.get(), size);
        DynamicJsonDocument json(512);
        DeserializationError error = deserializeJson(json, buf.get());
        serializeJson(json, Serial);
        if (!error) {
          Serial.println("\nparsed json");

          if (json.containsKey("hostname")) strncpy(host_name, json["hostname"], 20);
          if (json.containsKey("passcode")) strncpy(passcode, json["passcode"], 20);
          if (json.containsKey("mqtt_host")) strncpy(mqtt_host, json["mqtt_host"], 100);
          if (json.containsKey("mqtt_port_str")) {
            strncpy(mqtt_port_str, json["mqtt_port_str"], 6);
            mqtt_port = atoi(json["mqtt_port_str"]);
          }
          if (json.containsKey("mqtt_user")) strncpy(mqtt_user, json["mqtt_user"], 20);
          if (json.containsKey("mqtt_pass")) strncpy(mqtt_pass, json["mqtt_pass"], 20);
          if (json.containsKey("user_id")) strncpy(user_id, json["user_id"], 60);
          if (json.containsKey("port_str")) {
            strncpy(port_str, json["port_str"], 6);
            port = atoi(json["port_str"]);
          }
          if (json.containsKey("ip")) strncpy(static_ip, json["ip"], 16);
          if (json.containsKey("gw")) strncpy(static_gw, json["gw"], 16);
          if (json.containsKey("sn")) strncpy(static_sn, json["sn"], 16);
          if (json.containsKey("dns")) strncpy(static_dns, json["dns"], 16);
        } else {
          Serial.println("Failed to load json config");
        }
        json.clear();
      }
    }
  } else {
    Serial.println("Failed to mount FS");
  }

  WiFiManagerParameter custom_hostname("hostname", "Device name", host_name, 20);
  wifiManager.addParameter(&custom_hostname);
  WiFiManagerParameter custom_passcode("passcode", "Passcode", passcode, 20);
  wifiManager.addParameter(&custom_passcode);
  WiFiManagerParameter custom_mqtt_host("mqtt_host", "MQTT server", mqtt_host, 100);
  wifiManager.addParameter(&custom_mqtt_host);
  WiFiManagerParameter custom_mqtt_port("mqtt_port_str", "MQTT server port", mqtt_port_str, 6);
  wifiManager.addParameter(&custom_mqtt_port);
  WiFiManagerParameter custom_mqtt_user("mqtt_user", "MQTT username", mqtt_user, 20);
  wifiManager.addParameter(&custom_mqtt_user);
  WiFiManagerParameter custom_mqtt_pass("mqtt_pass", "MQTT password", mqtt_pass, 20);
  wifiManager.addParameter(&custom_mqtt_pass);
  WiFiManagerParameter custom_userid("user_id", "Amazon user_id", user_id, 60);
  wifiManager.addParameter(&custom_userid);
  WiFiManagerParameter custom_port("port_str", "Webserver port", port_str, 6);
  wifiManager.addParameter(&custom_port);

  if (resetConf) {
    eraseDeviceStates();
    Serial.println("Reset triggered, launching in AP mode");
    wifiManager.startConfigPortal(wifi_config_name);
  } else {
    IPAddress sip, sgw, ssn, dns;
    sip.fromString(static_ip);
    sgw.fromString(static_gw);
    ssn.fromString(static_sn);
    dns.fromString(static_dns);
    Serial.println("Setting static WiFi data from config");
    // WiFiManager 0.16.0 only supports 3-arg static IP config (no DNS)
    wifiManager.setSTAStaticIPConfig(sip, sgw, ssn);
  }

  // fetches ssid and pass and tries to connect
  // if it does not connect it starts an access point with the specified name
  // and goes into a blocking loop awaiting configuration
  if (!wifiManager.autoConnect(wifi_config_name)) {
    Serial.println("Failed to connect and hit timeout");
    // reset and try again, or maybe put it to deep sleep
    ESP.reset();
    delay(1000);
  }

  // if you get here you have connected to the WiFi
  strncpy(host_name, custom_hostname.getValue(), 20);
  strncpy(passcode, custom_passcode.getValue(), 20);
  strncpy(mqtt_host, custom_mqtt_host.getValue(), 100);
  strncpy(mqtt_port_str, custom_mqtt_port.getValue(), 6);
  strncpy(mqtt_user, custom_mqtt_user.getValue(), 20);
  strncpy(mqtt_pass, custom_mqtt_pass.getValue(), 20);
  strncpy(user_id, custom_userid.getValue(), 60);
  strncpy(port_str, custom_port.getValue(), 6);
  port = atoi(port_str);
  mqtt_port = atoi(mqtt_port_str);

  // Reset device if lost wifi Connection
  WiFi.onStationModeDisconnected(&lostWifiCallback);

  Serial.println("WiFi connected! User chose hostname '" + String(host_name) + String("' passcode '") + String(passcode) + "' and port '" + String(port_str) + "'");

  // Save the custom parameters to FS
  if (shouldSaveConfig) {
    Serial.println(" config...");
    DynamicJsonDocument json(512);
    json["hostname"] = host_name;
    json["passcode"] = passcode;
    json["mqtt_host"] = mqtt_host;
    json["mqtt_port_str"] = mqtt_port_str;
    json["mqtt_user"] = mqtt_user;
    json["mqtt_pass"] = mqtt_pass;
    json["user_id"] = user_id;
    json["port_str"] = port_str;
    json["ip"] = WiFi.localIP().toString();
    json["gw"] = WiFi.gatewayIP().toString();
    json["sn"] = WiFi.subnetMask().toString();
    json["dns"] = WiFi.dnsIP().toString();

    File configFile = LittleFS.open("/config.json", "w");
    if (!configFile) {
      Serial.println("failed to open config file for writing");
    }

    serializeJson(json, Serial);
    Serial.println("");
    Serial.println("Writing config file");
    serializeJson(json, configFile);
    configFile.close();
    json.clear();
    Serial.println("Config written successfully");
  }
  ticker.detach();

  // keep LED on
  digitalWrite(ledpin, LOW);
  return true;
}

//+=============================================================================
// Sequence processing functions
//+=============================================================================

// Check and trigger sequences based on trigger type
void checkSequenceTriggers(String triggerType, int cmdIndex) {
  // Guard against duplicate calls within 100ms (debounce)
  static unsigned long lastTriggerTime = 0;
  static String lastTriggerType = "";
  static int lastCmdIndex = -1;
  unsigned long now = millis();
  
  if (triggerType == lastTriggerType && cmdIndex == lastCmdIndex && (now - lastTriggerTime) < 100) {
    Serial.println(String("checkSequenceTriggers: duplicate call ignored (debounce)"));
    return;
  }
  
  lastTriggerTime = now;
  lastTriggerType = triggerType;
  lastCmdIndex = cmdIndex;
  
  Serial.println(String("checkSequenceTriggers: triggerType=") + triggerType + ", cmdIndex=" + String(cmdIndex));
  if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
    Serial.println("checkSequenceTriggers: sequences.json not found");
    return;
  }
  
  File f = LittleFS.open("/sequences.json", "r");
  if (!f) {
    Serial.println("checkSequenceTriggers: failed to open sequences.json");
    return;
  }
  
  // Use a shared static JSON document to avoid heap fragmentation and keep
  // stack usage low when checking triggers frequently.
  sequenceTriggerDocs.clear();
  DeserializationError err = deserializeJson(sequenceTriggerDocs, f);
  f.close();
  if (err) {
    Serial.print("checkSequenceTriggers: deserializeJson error: ");
    Serial.println(err.c_str());
    return;
  }
  if (!sequenceTriggerDocs.is<JsonArray>()) {
    Serial.println("checkSequenceTriggers: sequences.json is not an array");
    return;
  }
  
  JsonArray arr = sequenceTriggerDocs.as<JsonArray>();
  Serial.println(String("checkSequenceTriggers: found ") + String(arr.size()) + " sequences");
  for (size_t i = 0; i < arr.size(); i++) {
    JsonObject seq = arr[i];
    String seqTrigger = seq["trigger"] | "";
    String seqName = seq["name"] | "";
    Serial.println(String("checkSequenceTriggers: checking sequence ") + String(i) + " '" + seqName + "', trigger=" + seqTrigger);
    if (seqTrigger != triggerType) {
      Serial.println(String("checkSequenceTriggers: trigger mismatch (") + seqTrigger + " != " + triggerType + ")");
      continue;
    }
    
    // Check trigger-specific conditions
    if (triggerType == "on_receive" || triggerType == "on_transmit") {
      // Read trigger_cmd_index - handle both int and string types
      int triggerCmdIdx = -1;
      if (seq.containsKey("trigger_cmd_index")) {
        if (seq["trigger_cmd_index"].is<int>()) {
          triggerCmdIdx = seq["trigger_cmd_index"].as<int>();
        } else if (seq["trigger_cmd_index"].is<const char*>()) {
          triggerCmdIdx = atoi(seq["trigger_cmd_index"].as<const char*>());
        } else {
          triggerCmdIdx = seq["trigger_cmd_index"] | -1;
        }
      }
      Serial.println(String("checkSequenceTriggers: sequence trigger_cmd_index=") + String(triggerCmdIdx) + ", cmdIndex=" + String(cmdIndex));
      if (triggerCmdIdx != cmdIndex) {
        Serial.println(String("checkSequenceTriggers: command index mismatch (") + String(triggerCmdIdx) + " != " + String(cmdIndex) + "), skipping");
        continue;
      }
      Serial.println("checkSequenceTriggers: command index matches!");
    }
    
    // Start the sequence (pass name to avoid reloading file)
    Serial.println(String("checkSequenceTriggers: starting sequence ") + String(i) + " '" + seqName + "'");
    startSequence(i, seqName);
  }
}

// Start a sequence execution (overload that accepts sequence name to avoid reloading file)
void startSequence(int sequenceIndex, String sequenceName) {
  Serial.println(String("startSequence: called with index ") + String(sequenceIndex) + ", name='" + sequenceName + "'");
  
  // Check if sequence is already running
  for (size_t i = 0; i < sequenceStates.size(); i++) {
    if (sequenceStates[i].sequenceIndex == sequenceIndex && 
        sequenceStates[i].state == "running") {
      Serial.println(String("Sequence '") + sequenceName + "' is already running");
      return;
    }
  }
  
  // Create new sequence state
  SequenceState state;
  state.sequenceIndex = sequenceIndex;
  state.currentElement = 0;
  state.state = "running";
  state.waitEndTime = 0;
  state.lastPeriodicTrigger = 0;
  state.lastReceiveCheck = 0;
  state.waitForReceiveCode = 0;
  state.waitForReceiveType = UNKNOWN;
  
  sequenceStates.push_back(state);
  Serial.println(String("Started sequence '") + sequenceName + "' (index " + String(sequenceIndex) + ")");
}

// Start a sequence execution (legacy version that loads file - use only when name not available)
void startSequence(int sequenceIndex) {
  Serial.println(String("startSequence: called with index ") + String(sequenceIndex) + " (loading file)");
  if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
    Serial.println("startSequence: sequences.json not found");
    return;
  }
  
  DynamicJsonDocument docs(8192);
  File f = LittleFS.open("/sequences.json", "r");
  if (!f) {
    Serial.println("startSequence: failed to open sequences.json");
    return;
  }
  DeserializationError err = deserializeJson(docs, f);
  f.close();
  if (err) {
    Serial.print("startSequence: deserializeJson error: ");
    Serial.println(err.c_str());
    return;
  }
  if (!docs.is<JsonArray>()) {
    Serial.println("startSequence: sequences.json is not an array");
    return;
  }
  
  JsonArray arr = docs.as<JsonArray>();
  Serial.println(String("startSequence: array size=") + String(arr.size()));
  if (sequenceIndex < 0 || sequenceIndex >= static_cast<int>(arr.size())) {
    Serial.println(String("startSequence: index out of range (") + String(sequenceIndex) + " >= " + String(arr.size()) + ")");
    return;
  }
  
  JsonObject seq = arr[sequenceIndex];
  String sname = seq["name"] | "";
  
  // Call the overloaded version
  startSequence(sequenceIndex, sname);
}

// Stop a sequence execution
void stopSequence(int sequenceIndex) {
  for (size_t i = 0; i < sequenceStates.size(); i++) {
    if (sequenceStates[i].sequenceIndex == sequenceIndex) {
      sequenceStates[i].state = "stopped";
      Serial.println(String("Stopped sequence index ") + String(sequenceIndex));
      return;
    }
  }
}

// Process all running sequences (non-blocking)
void processSequences() {
  if (sequenceStates.size() == 0) return;

  if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) return;
  
  File f = LittleFS.open("/sequences.json", "r");
  if (!f) return;

  // Calculate document size dynamically to avoid NoMemory errors
  size_t fileSize = f.size();
  size_t calculatedCapacity = (size_t)(fileSize * 1.2); // Add 20% overhead
  size_t docCapacity = (calculatedCapacity < 8192) ? calculatedCapacity : 8192; // Cap at 8KB
  if (docCapacity < 1024) docCapacity = 1024; // Minimum 1KB

  DynamicJsonDocument seqDocs(docCapacity);
  DeserializationError err = deserializeJson(seqDocs, f);
  f.close();
  if (err || !seqDocs.is<JsonArray>()) return;
  
  JsonArray seqArray = seqDocs.as<JsonArray>();
  
  // Also load commands for transmit actions
  DynamicJsonDocument cmdDocs(4096);
  JsonArray cmdArray;
  bool commandsLoaded = false;
  if (LittleFS.exists("/commands.json")) {
    File cf = LittleFS.open("/commands.json", "r");
    if (cf) {
      DeserializationError cerr = deserializeJson(cmdDocs, cf);
      cf.close();
      if (!cerr && cmdDocs.is<JsonArray>()) {
        cmdArray = cmdDocs.as<JsonArray>();
        commandsLoaded = true;
      }
    }
  }
  
  unsigned long currentMillis = millis();
  
  // Process each running sequence
  for (size_t i = 0; i < sequenceStates.size(); i++) {
    SequenceState& state = sequenceStates[i];
    
    if (state.state != "running") continue;
    if (state.sequenceIndex < 0 || state.sequenceIndex >= static_cast<int>(seqArray.size())) {
      state.state = "stopped";
      continue;
    }
    
    JsonObject seq = seqArray[state.sequenceIndex];
    if (!seq.containsKey("elements") || !seq["elements"].is<JsonArray>()) {
      state.state = "stopped";
      continue;
    }
    
    JsonArray elements = seq["elements"].as<JsonArray>();
    if (state.currentElement >= static_cast<int>(elements.size())) {
      // Sequence completed
      state.state = "stopped";
      String sname = seq["name"] | "";
      Serial.println(String("Sequence '") + sname + "' completed");
      continue;
    }
    
    JsonObject element = elements[state.currentElement];
    String action = element["action"] | "";
    
    // Handle wait element
    if (action == "wait") {
      if (state.waitEndTime == 0) {
        int waitSeconds = element["value"] | 1;
        state.waitEndTime = currentMillis + (waitSeconds * 1000);
        Serial.println(String("Sequence waiting ") + String(waitSeconds) + " seconds");
      } else if (currentMillis >= state.waitEndTime) {
        // Wait completed, move to next element
        state.currentElement++;
        state.waitEndTime = 0;
      }
      continue;
    }
    
    // Handle wait_for_receive element
    if (action == "wait_for_receive") {
      if (state.waitForReceiveCode == 0) {
        // Initialize wait condition
        int cmdIdx = element["cmd_index"] | -1;
        if (cmdIdx >= 0 && cmdIdx < static_cast<int>(cmdArray.size()) && commandsLoaded) {
          JsonObject cmd = cmdArray[cmdIdx];
          String data = cmd["data"] | "";
          String encoding = cmd["encoding"] | "";
          state.waitForReceiveCode = strtoull(("0x" + data).c_str(), 0, 0);
          state.waitForReceiveType = strToDecodeType(encoding.c_str());
          state.lastReceiveCheck = (unsigned long)last_recv.timestamp; // Store timestamp when we start waiting
          Serial.println(String("Sequence waiting for receive: ") + encoding + " " + data);
        } else {
          // Invalid command, skip this element
          Serial.println("Sequence: invalid command index for wait_for_receive, skipping");
          state.currentElement++;
        }
      } else {
        // Check if we received the expected code
        if (last_recv.valid && last_recv.timestamp > 0) {
          // Check if this is a new receive (timestamp is newer than when we started waiting)
          time_t waitStartTime = (time_t)state.lastReceiveCheck;
          if (last_recv.timestamp > waitStartTime) {
            // Check if received code matches
            uint64_t receivedCode = strtoull(("0x" + String(last_recv.data)).c_str(), 0, 0);
            decode_type_t receivedType = strToDecodeType(last_recv.encoding);
            
            if (receivedCode == state.waitForReceiveCode && 
                receivedType == state.waitForReceiveType) {
              // Match found, move to next element
              Serial.println("Sequence: received expected code, continuing");
              state.currentElement++;
              state.waitForReceiveCode = 0;
              state.waitForReceiveType = UNKNOWN;
              state.lastReceiveCheck = 0;
            }
            // Update last check time to avoid re-checking the same code
            state.lastReceiveCheck = (unsigned long)last_recv.timestamp;
          }
        }
      }
      continue;
    }
    
    // Handle stop element
    if (action == "stop") {
      state.state = "stopped";
      Serial.println("Sequence stopped by stop element");
      continue;
    }
    
    // Handle transmit element
    if (action == "transmit") {
      int cmdIdx = element["cmd_index"] | -1;
      if (cmdIdx >= 0 && cmdIdx < static_cast<int>(cmdArray.size()) && commandsLoaded) {
        JsonObject cmd = cmdArray[cmdIdx];
        String cname = cmd["name"] | "";
        String data = cmd["data"] | "";
        String encoding = cmd["encoding"] | "";
        int length = cmd["length"] | 0;
        String address = cmd["address"] | "0x0";
        long addr = strtoul(address.c_str(), 0, 0);
        
        Serial.println(String("Sequence transmitting: ") + cname);
        irblast(encoding, data, length, 1000, 1, 100, 1, addr, pickIRsend(1));
        
        // Move to next element after transmit
        state.currentElement++;
      } else {
        // Invalid command, skip this element
        Serial.println("Sequence: invalid command index, skipping");
        state.currentElement++;
      }
      continue;
    }

    // Handle run_sequence element
    if (action == "run_sequence") {
      int targetIdx = element["sequence_index"] | -1;
      if (targetIdx >= 0) {
        // Look up target sequence name from the same seqArray
        if (targetIdx < static_cast<int>(seqArray.size())) {
          JsonObject targetSeq = seqArray[targetIdx];
          String targetName = targetSeq["name"] | "";
          Serial.println(String("Sequence action: run_sequence -> '") + targetName + "' (index " + String(targetIdx) + ")");

          // Stop any existing instance of the target sequence, then start fresh.
          // This matches the behavior of pressing the Run button on the target.
          stopSequence(targetIdx);
          startSequence(targetIdx, targetName);

          // If we just requested to run ourselves, mark this instance as stopped so
          // it will be cleaned up, avoiding any stale states.
          if (targetIdx == state.sequenceIndex) {
            state.state = "stopped";
          }
        } else {
          Serial.println("Sequence: run_sequence target index out of range, skipping");
        }
      } else {
        Serial.println("Sequence: invalid run_sequence index, skipping");
      }

      // Move to next element (or let cleanup handle stopped state)
      state.currentElement++;
      continue;
    }
    
    // Unknown action, skip
    state.currentElement++;
  }
  
  // Clean up stopped sequences
  sequenceStates.erase(
    std::remove_if(sequenceStates.begin(), sequenceStates.end(),
      [](const SequenceState& s) { return s.state == "stopped"; }),
    sequenceStates.end()
  );
}

//+=============================================================================
// Setup ESP8266WebServer/MQTT and IR receiver/blaster
//
void setup() {
  // Initialize serial
  Serial.begin(115200);

  // set led pin as output
  pinMode(ledpin, OUTPUT);

  // set state monitoring pin as input
  pinMode(pinp1, INPUT_PULLUP);

  Serial.println("");
  Serial.println("ESP8266 IR Controller");
  pinMode(configpin, INPUT_PULLUP);
  Serial.print("Config pin GPIO");
  Serial.print(configpin);
  Serial.print(" set to: ");
  Serial.println(digitalRead(configpin));
  if (!setupWifi(digitalRead(configpin) == LOW))
    return;

  Serial.println("WiFi configuration complete");

  // If static network settings (including DNS) are configured, apply them now so
  // WiFi.dnsIP() and hostname lookups (NTP, external IP) work correctly.
  if (strlen(static_ip) > 0 && strlen(static_gw) > 0 && strlen(static_sn) > 0 && strlen(static_dns) > 0) {
    IPAddress sip, sgw, ssn, dns;
    sip.fromString(static_ip);
    sgw.fromString(static_gw);
    ssn.fromString(static_sn);
    dns.fromString(static_dns);
    if (dns != (uint32_t)0) {
      WiFi.config(sip, sgw, ssn, dns);
    }
  }

  if (strlen(host_name) > 0) {
    WiFi.hostname(host_name);
  } else {
    WiFi.hostname().toCharArray(host_name, 20);
  }

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  wifi_set_sleep_type(LIGHT_SLEEP_T);
  digitalWrite(ledpin, LOW);
  // Turn off the led in 2s
  ticker.attach(2, disableLed);

  // Compile-time diagnostic: indicate whether NTP/OTA/MDNS block was compiled in
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  Serial.println("BUILD: NTP/OTA/MDNS compiled in (runtime will start UDP/NTP)");
#else
  Serial.println("BUILD: NTP/OTA/MDNS NOT compiled in (no UDP/NTP will run)");
#endif

  Serial.print("Local IP: ");
  Serial.println(WiFi.localIP().toString());
  Serial.print("DNS IP: ");
  Serial.println(WiFi.dnsIP().toString());

  if (server != NULL) {
    delete server;
  }
  server = new ESP8266WebServer(port);

#if enabledMQTT == 1
  // MQTT
  const char fingerprint[] = "4F 75 27 A0 9B E2 23 85 5E B0 63 DA 40 73 51 D8 0E 7B 70 2E";

  // If no Amazon user_id provided, fall back to hostname so MQTT topics still work.
  if (String(user_id).length() == 0) {
    Serial.println("No Amazon user_id configured; falling back to hostname for MQTT topics.");
    Serial.println("Using hostname as user_id: " + String(host_name));
    strncpy(user_id, host_name, 60);
  } else {
    Serial.println("Amazon user_id configured: " + String(user_id));
  }

  if (mqtt_enabled()) {
    // Allocate PubSubClient using secure or plain transport depending on port
    if (mqtt_client == NULL) {
      if (mqtt_port == 8883 && disableTLS == 0) {
        mqtt_client = new PubSubClient(secureClient);
        secureClient.setFingerprint(fingerprint);
      } else {
        mqtt_client = new PubSubClient(client);
      }
    }
    mqtt_client->setBufferSize(packetSize);
    IPAddress mqtt_ip;
    if (mqtt_ip.fromString(mqtt_host)) {
      Serial.println("MQTT IP: " + String(mqtt_host));
      mqtt_client->setServer(mqtt_ip, mqtt_port);
    } else {
      Serial.println("MQTT host: " + String(mqtt_host));
      mqtt_client->setServer(mqtt_host, mqtt_port);
    }
    mqtt_client->setCallback(mqtt_callback);
  } else {
    Serial.println("MQTT not functional: please set 'MQTT server' and 'Device name' in the configuration. Current mqtt_host='" + String(mqtt_host) + "' hostname='" + String(host_name) + "'");
  }
#endif

#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  if (enableMDNSServices) {
    // Configure OTA Update
    ArduinoOTA.setPort(8266);
    ArduinoOTA.setHostname(host_name);
    ArduinoOTA.onStart([]() {
      Serial.println("Start");
    });
    ArduinoOTA.onEnd([]() {
      Serial.println("\nEnd");
    });
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
      Serial.printf("Progress: %u%%\r", (progress / (total / 100)));
    });
    ArduinoOTA.onError([](ota_error_t error) {
      Serial.printf("Error[%u]: ", error);
      if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
      else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
      else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
      else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
      else if (error == OTA_END_ERROR) Serial.println("End Failed");
    });
    ArduinoOTA.begin();
    Serial.println("ArduinoOTA started");

    // Configure mDNS
    MDNS.addService("http", "tcp", port); // Announce the ESP as an HTTP service
    Serial.println("MDNS http service added. Hostname is set to " + String(host_name) + ".local:" + String(port));
  }

  // loadDeviceStates(deviceState);

  Serial.println("Starting UDP");
  ntpUDP.begin(localPort);
  Serial.print("Local port: ");
  Serial.println(ntpUDP.localPort());
  Serial.println("Waiting for sync");
  setSyncProvider(getNtpTime);
  setSyncInterval(300);

  // Configure the server
  server->on("/json", []() { // JSON handler for more complicated IR blaster routines
    Serial.println("Connection received endpoint '/json'");
    if (securityCheck(server, user_id)) {
      DynamicJsonDocument root(packetSize);
      DeserializationError error = deserializeJson(root, server->arg("plain"));
      int simple = (server->hasArg("simple")) ? server->arg("simple").toInt() : 0;
      int out = (server->hasArg("out")) ? server->arg("out").toInt() : 1;
      if (error) {
        Serial.println("JSON parsing failed");
        Serial.println(error.c_str());
        if (simple) {
          sendCorsHeaders();
          server->send(400, "text/plain", "JSON parsing failed, " + String(error.c_str()));
        } else {
          sendHomePage("JSON parsing failed", "Error", 3, 400); // 400
        }
        root.clear();
      } else {
        digitalWrite(ledpin, LOW);
        ticker.attach(0.5, disableLed);

        // Handle device state limitations for the global JSON command request
        if (server->hasArg("device")) {
          String device = server->arg("device");
          Serial.println("Device name detected " + device);
          String state = server->arg("state");
          if (deviceState.containsKey(device)) {
            Serial.println("Contains the key!");
            Serial.println(state);
            readState();
            String currentState = deviceState[device];
            Serial.println(currentState);
            if (state.equalsIgnoreCase(currentState)) {
              if (simple) {
                sendCorsHeaders();
                server->send(200, "text/plain", "Not sending command to " + device + ", already in state " + state);
              } else {
                sendHomePage("Not sending command to " + device + ", already in state " + state, "Warning", 2); // 200
              }
              Serial.println("Not sending command to " + device + ", already in state " + state);
              return;
            } else {
              Serial.println("Setting existing device " + device + " to state " + state);
              deviceState[device] = state;
            }
          } else {
            Serial.println("Setting device " + device + " to state " + state);
            deviceState[device] = state;
            // saveDeviceStates(deviceState);
          }
        }

        if (simple) {
          sendCorsHeaders();
          server->send(200, "text/plain", "Success, code sent");
        }

        String message = processJson(root, out);

        if (!simple) {
          Serial.println("Sending home page");
          sendHomePage(message, "Success", 1); // 200
        }

        root.clear();
      }
    }
  });

  // Setup simple msg server to mirror version 1.0 functionality
  server->on("/msg", []() {
    Serial.println("Connection received endpoint '/msg'");
    if (securityCheck(server, user_id)) {
      digitalWrite(ledpin, LOW);
      ticker.attach(0.5, disableLed);
      int simple = (server->hasArg("simple")) ? server->arg("simple").toInt() : 0;
      String type = server->arg("type");
      String data = server->arg("data");
      String ip = server->arg("ip");

      // Handle device state limitations
      if (server->hasArg("device")) {
        String device = server->arg("device");
        Serial.println("Device name detected " + device);
        String state = server->arg("state");
        if (deviceState.containsKey(device)) {
          Serial.println("Contains the key!");
          Serial.println(state);
          readState();
          String currentState = deviceState[device];
          Serial.println(currentState);
          if (state.equalsIgnoreCase(currentState)) {
            if (simple) {
              sendCorsHeaders();
              server->send(200, "text/plain", "Not sending command to " + device + ", already in state " + state);
            } else {
              sendHomePage("Not sending command to " + device + ", already in state " + state, "Warning", 2); // 200
            }
            Serial.println("Not sending command to " + device + ", already in state " + state);
            return;
          } else {
            Serial.println("Setting existing device " + device + " to state " + state);
            deviceState[device] = state;
          }
        } else {
          Serial.println("Setting device " + device + " to state " + state);
          deviceState[device] = state;
          // saveDeviceStates(deviceState);
        }
      }

      int len = server->arg("length").toInt();
      long address = 0;
      if (server->hasArg("address")) {
        String addressString = server->arg("address");
        address = strtoul(addressString.c_str(), 0, 0);
      }

      int rdelay = (server->hasArg("rdelay")) ? server->arg("rdelay").toInt() : 1000;
      int pulse = (server->hasArg("pulse")) ? server->arg("pulse").toInt() : 1;
      int pdelay = (server->hasArg("pdelay")) ? server->arg("pdelay").toInt() : 100;
      int repeat = (server->hasArg("repeat")) ? server->arg("repeat").toInt() : 1;
      int out = (server->hasArg("out")) ? server->arg("out").toInt() : 1;
      if (server->hasArg("code")) {
        String code = server->arg("code");
        char separator = ':';
        data = getValue(code, separator, 0);
        type = getValue(code, separator, 1);
        len = getValue(code, separator, 2).toInt();
      }

      if (simple) {
        sendCorsHeaders();
        server->send(200, "text/plain", "Success, code sent");
      }

      if (type == "roku") {
        rokuCommand(ip, data, repeat, rdelay);
      } else {
        irblast(type, data, len, rdelay, pulse, pdelay, repeat, address, pickIRsend(out));
      }

      if (!simple) {
        sendHomePage("Code Sent", "Success", 1); // 200
      }
    }
  });
#endif

  server->on("/received", []() {
    Serial.println("Connection received endpoint '/received'");
    if (securityCheck(server, user_id)) {
      int id = server->arg("id").toInt();
      String output;
      if (id == 1 && last_recv.valid) {
        sendCodePage(last_recv);
      } else if (id == 2 && last_recv_2.valid) {
        sendCodePage(last_recv_2);
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
      } else if (id == 3 && last_recv_3.valid) {
        sendCodePage(last_recv_3);
      } else if (id == 4 && last_recv_4.valid) {
        sendCodePage(last_recv_4);
      } else if (id == 5 && last_recv_5.valid) {
        sendCodePage(last_recv_5);
#endif
      } else {
        sendHomePage("Code does not exist", "Alert", 2, 404); // 404
      }
    }
  });

  // ----- Saved Commands endpoints -----
  server->on("/commands", []() {
    Serial.println("Connection received endpoint '/commands'");
    if (!securityCheck(server, user_id)) return;
    DynamicJsonDocument docs(4096);
    server->sendHeader("Content-Type", "text/html");
    sendHeader(200);
  server->sendContent_P("<div class='row'><div class='col-md-12'><h2>Saved Commands</h2>");

  // Optional status alert (for redirects back to this page)
  if (server->hasArg("status")) {
    String status = server->arg("status");
    String kind = server->hasArg("kind") ? server->arg("kind") : "info";
    const char* alertClass = "alert-info";
    if (kind == "success") alertClass = "alert-success";
    else if (kind == "error" || kind == "alert") alertClass = "alert-danger";
    server->sendContent((String("<div class='alert ") + alertClass + "' role='alert'>" + status + "</div>").c_str());
  }

    if (LittleFS.begin() && LittleFS.exists("/commands.json")) {
      File f = LittleFS.open("/commands.json","r");
      if (f) {
        size_t size = f.size();
        std::unique_ptr<char[]> buf(new char[size]);
        f.readBytes(buf.get(), size);
        DeserializationError err = deserializeJson(docs, buf.get());
        f.close();
        if (!err && docs.is<JsonArray>()) {
          server->sendContent_P("<table class='table table-striped'><thead><tr><th>#</th><th>Name</th><th>Encoding</th><th>Actions</th></tr></thead><tbody>");
          JsonArray arr = docs.as<JsonArray>();
          int i=0;
          for (JsonVariant v : arr) {
            String name = v["name"] | "";
            String enc = v["encoding"] | "";
            server->sendContent((String("<tr><td>") + String(i+1) + "</td><td>" + name + "</td><td>" + enc + "</td><td>" +
                                String("<a class='btn btn-success' href='/sendcommand?id=") + String(i+1) + "&from=commands'>Send</a> " +
                                String("<a class='btn btn-primary' href='/editcommand?id=") + String(i+1) + "'>Edit</a> " +
                                String("<a class='btn btn-danger' href='/deletecommand?id=") + String(i+1) + "' onclick='return confirm(" + String("\"Delete this command?\"") + ")'>Delete</a>" +
                                String("</td></tr>" ) ).c_str());
            i++;
          }
          server->sendContent_P("</tbody></table>");
        }
      }
    }
    sendFooter();
  });

  // Helper endpoints for debugging/maintenance of commands.json
  server->on("/clearcommands", []() {
    Serial.println("Connection received endpoint '/clearcommands'");
    if (!securityCheck(server, user_id)) return;
    if (!LittleFS.begin()) {
      server->send(500, "text/plain", "LittleFS.begin() failed");
      return;
    }
    if (LittleFS.exists("/commands.json")) {
      LittleFS.remove("/commands.json");
      server->send(200, "text/plain", "commands.json deleted");
    } else {
      server->send(200, "text/plain", "commands.json did not exist");
    }
  });

  server->on("/dumpcommands", []() {
    Serial.println("Connection received endpoint '/dumpcommands'");
    if (!securityCheck(server, user_id)) return;
    if (!LittleFS.begin()) {
      server->send(500, "text/plain", "LittleFS.begin() failed");
      return;
    }
    if (!LittleFS.exists("/commands.json")) {
      server->send(200, "text/plain", "commands.json does not exist");
      return;
    }
    File f = LittleFS.open("/commands.json","r");
    if (!f) {
      server->send(500, "text/plain", "Failed to open commands.json");
      return;
    }
    String content = f.readString();
    f.close();
    server->send(200, "application/json", content);
  });

  server->on("/savecommand", []() {
    Serial.println("Connection received endpoint '/savecommand'");
    if (!securityCheck(server, user_id)) return;
    String name = server->arg("name");
    String data = server->arg("data");
    String encoding = server->arg("encoding");
    int length = server->hasArg("length") ? server->arg("length").toInt() : 0;
    String address = server->arg("address");
    String raw = server->arg("raw");

    // Use a simple, flat top-level array for commands
    DynamicJsonDocument docs(4096);
    JsonArray arr = docs.to<JsonArray>();  // default to empty array

    // Load existing commands if file exists
    if (LittleFS.begin() && LittleFS.exists("/commands.json")) {
      File f = LittleFS.open("/commands.json","r");
      if (f) {
        DeserializationError err = deserializeJson(docs, f);
        f.close();
        if (!err && docs.is<JsonArray>()) {
          arr = docs.as<JsonArray>();
        } else {
          docs.clear();
          arr = docs.to<JsonArray>();
        }
      }
    }

    JsonObject obj = arr.createNestedObject();
    obj["name"] = name;
    obj["data"] = data;
    obj["encoding"] = encoding;
    obj["length"] = length;
    obj["address"] = address;
    obj["raw"] = raw;
    obj["timestamp"] = (unsigned long)now();

    if (LittleFS.begin()) {
      File wf = LittleFS.open("/commands.json","w");
      if (wf) { serializeJson(docs,wf); wf.close(); }
    }
    server->sendHeader("Location","/commands"); server->send(303,"text/plain","");
  });

  server->on("/editcommand", []() {
    Serial.println("Connection received endpoint '/editcommand'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) { sendHomePage("Invalid id","Error",3); return; }
    DynamicJsonDocument docs(4096);
    if (LittleFS.begin() && LittleFS.exists("/commands.json")) {
      File f = LittleFS.open("/commands.json","r");
      if (f) {
        size_t size = f.size();
        std::unique_ptr<char[]> buf(new char[size]);
        f.readBytes(buf.get(), size);
        DeserializationError err = deserializeJson(docs, buf.get());
        f.close();
        if (!err && docs.is<JsonArray>()) {
          JsonArray arr = docs.as<JsonArray>();
          int idx = id - 1;
          if (idx >=0 && idx < static_cast<int>(arr.size())) {
            JsonObject cmd = arr[idx];
            String name = cmd["name"] | "";
            String data = cmd["data"] | "";
            String encoding = cmd["encoding"] | "";
            int length = cmd["length"] | 0;
            sendHeader(200);
            server->sendContent((String("<form method='POST' action='/updatecommand'><input type='hidden' name='id' value='") + String(id) + "'/>").c_str());
            server->sendContent((String("<div class='form-group'><label>Name</label><input class='form-control' name='name' value='") + name + "'/></div>").c_str());
            server->sendContent((String("<div class='form-group'><label>Data</label><textarea class='form-control' name='data'>") + data + "</textarea></div>").c_str());
            server->sendContent((String("<div class='form-group'><label>Encoding</label><input class='form-control' name='encoding' value='") + encoding + "'/></div>").c_str());
            server->sendContent((String("<div class='form-group'><label>Length</label><input class='form-control' name='length' value='") + String(length) + "'/></div>").c_str());
            server->sendContent_P("<button class='btn btn-primary' type='submit'>Update</button> <a class='btn btn-default' href='/commands'>Cancel</a></form>");
            sendFooter();
            return;
          }
        }
      }
    }
    sendHomePage("Command not found","Alert",2);
  });

  server->on("/updatecommand", []() {
    Serial.println("Connection received endpoint '/updatecommand'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    String name = server->arg("name");
    if (id <= 0) { sendHomePage("Invalid id","Error",3); return; }
    DynamicJsonDocument docs(4096);
    if (LittleFS.begin() && LittleFS.exists("/commands.json")) {
      File f = LittleFS.open("/commands.json","r");
      if (f) {
        size_t size = f.size();
        std::unique_ptr<char[]> buf(new char[size]);
        f.readBytes(buf.get(), size);
        DeserializationError err = deserializeJson(docs, buf.get());
        f.close();
        if (!err && docs.is<JsonArray>()) {
          JsonArray arr = docs.as<JsonArray>();
          int idx = id - 1;
          if (idx >=0 && idx < static_cast<int>(arr.size())) {
            JsonObject cmd = arr[idx];
            if (name.length() > 0) cmd["name"] = name;
            cmd["data"] = server->arg("data");
            cmd["encoding"] = server->arg("encoding");
            cmd["length"] = server->hasArg("length") ? server->arg("length").toInt() : 0;
            if (LittleFS.begin()) {
              File wf = LittleFS.open("/commands.json","w");
              if (wf) { serializeJson(docs,wf); wf.close(); }
            }
            // After updating, go back to the commands list with a success message
            server->sendHeader("Location", "/commands?status=Command%20updated&kind=success");
            server->send(303, "text/plain", "");
            return;
          }
        }
      }
    }
    // On failure, return to commands list with an error message
    server->sendHeader("Location", "/commands?status=Failed%20to%20update%20command&kind=error");
    server->send(303, "text/plain", "");
  });

  server->on("/deletecommand", []() {
    Serial.println("Connection received endpoint '/deletecommand'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) {
      server->sendHeader("Location", "/commands?status=Invalid%20command%20id&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    if (!LittleFS.begin() || !LittleFS.exists("/commands.json")) {
      server->sendHeader("Location", "/commands?status=Commands%20file%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    // Open once to determine file size for JSON capacity
    File f = LittleFS.open("/commands.json","r");
    if (!f) {
      server->sendHeader("Location", "/commands?status=Failed%20to%20open%20commands%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    size_t size = f.size();
    size_t calculatedCapacity = (size_t)(size * 1.2); // 20% overhead
    size_t docCapacity = (calculatedCapacity < 4096) ? calculatedCapacity : 4096; // cap at 4KB
    if (docCapacity < 1024) docCapacity = 1024; // minimum 1KB

    DynamicJsonDocument docs(docCapacity);
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    if (err || !docs.is<JsonArray>()) {
      server->sendHeader("Location", "/commands?status=Invalid%20commands%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    JsonArray arr = docs.as<JsonArray>();
    int idx = id - 1;
    bool changed = false;
    if (idx >= 0 && idx < static_cast<int>(arr.size())) {
      arr.remove(idx);
      changed = true;
    }

    if (changed && LittleFS.begin()) {
      JsonArray narr = docs.as<JsonArray>();
      if (narr.size() == 0) {
        if (LittleFS.exists("/commands.json")) LittleFS.remove("/commands.json");
      } else {
        File wf = LittleFS.open("/commands.json","w");
        if (wf) { serializeJson(docs,wf); wf.close(); }
      }
    }

    if (changed) {
      server->sendHeader("Location", "/commands?status=Command%20deleted&kind=success");
      server->send(303, "text/plain", "");
    } else {
      server->sendHeader("Location", "/commands?status=Command%20not%20found&kind=error");
      server->send(303, "text/plain", "");
    }
  });

  server->on("/sendcommand", []() {
    Serial.println("Connection received endpoint '/sendcommand'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) { 
      sendHomePage("Invalid id", "Error", 3); 
      return; 
    }
    
    // Optional parameters
    int rdelay = server->hasArg("rdelay") ? server->arg("rdelay").toInt() : 1000;
    int pulse = server->hasArg("pulse") ? server->arg("pulse").toInt() : 1;
    int pdelay = server->hasArg("pdelay") ? server->arg("pdelay").toInt() : 100;
    int repeat = server->hasArg("repeat") ? server->arg("repeat").toInt() : 1;
    int out = server->hasArg("out") ? server->arg("out").toInt() : 1;
    bool simple = server->hasArg("simple");
    
    DynamicJsonDocument docs(4096);
    if (!LittleFS.begin() || !LittleFS.exists("/commands.json")) {
      sendHomePage("Commands file not found", "Error", 3);
      return;
    }
    
    File f = LittleFS.open("/commands.json", "r");
    if (!f) {
      sendHomePage("Failed to open commands file", "Error", 3);
      return;
    }
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    if (err || !docs.is<JsonArray>()) {
      sendHomePage("Failed to parse commands file", "Error", 3);
      return;
    }
    
    JsonArray arr = docs.as<JsonArray>();
    int idx = id - 1;
    if (idx < 0 || idx >= static_cast<int>(arr.size())) {
      sendHomePage("Command not found", "Error", 3);
      return;
    }
    
    JsonObject cmd = arr[idx];
    String cname = cmd["name"] | "";
    String data = cmd["data"] | "";
    String encoding = cmd["encoding"] | "";
    int length = cmd["length"] | 0;
    String address = cmd["address"] | "0x0";
    long addr = strtoul(address.c_str(), 0, 0);
    
    Serial.println(String("Sending saved command '") + cname + "' (index " + String(id) + ")");
    
    // Send the command
    // Note: irblast() will automatically check for on_transmit triggers, so we don't need to call checkSequenceTriggers here
    irblast(encoding, data, length, rdelay, pulse, pdelay, repeat, addr, pickIRsend(out));

    // If called from the commands list, redirect back there with a status instead of showing the home page
    if (!simple && server->hasArg("from") && server->arg("from") == "commands") {
      server->sendHeader("Location", "/commands?status=Command%20sent&kind=success");
      server->send(303, "text/plain", "");
      return;
    }

    if (simple) {
      sendCorsHeaders();
      server->send(200, "text/plain", "Success, code sent");
    } else {
      sendHomePage(String("Command '") + cname + "' sent", "Success", 1);
    }
  });

  // ----- Sequences endpoints -----
  server->on("/sequences", []() {
    Serial.println("Connection received endpoint '/sequences'");
    if (!securityCheck(server, user_id)) return;
    // If adding or editing, show the sequence form
    if (server->hasArg("add") || server->hasArg("edit")) {
      int editId = server->hasArg("edit") ? server->arg("edit").toInt() : 0;
      sendSequenceForm(editId);
      return;
    }

    sendHeader(200);
    server->sendContent_P("<div class='row'><div class='col-md-12'><h2>Sequences</h2>");

    // Optional status alert (similar to /commands)
    if (server->hasArg("status")) {
      String status = server->arg("status");
      String kind = server->hasArg("kind") ? server->arg("kind") : "info";
      const char* alertClass = "alert-info";
      if (kind == "success") alertClass = "alert-success";
      else if (kind == "error" || kind == "alert") alertClass = "alert-danger";
      server->sendContent((String("<div class='alert ") + alertClass + "' role='alert'>" + status + "</div>").c_str());
    }

    server->sendContent_P("<a class='btn btn-primary' href='/sequences?add=1'>Add New Sequence</a><br/><br/>");
    if (LittleFS.begin() && LittleFS.exists("/sequences.json")) {
      File f = LittleFS.open("/sequences.json","r");
      if (f) {
        size_t size = f.size();
        // Calculate JSON document capacity dynamically based on file size
        size_t calculatedCapacity = (size_t)(size * 1.2); // 20% overhead
        size_t docCapacity = (calculatedCapacity < 4096) ? calculatedCapacity : 4096; // Cap at 4KB
        if (docCapacity < 1024) docCapacity = 1024; // Minimum 1KB

        DynamicJsonDocument docs(docCapacity);
        DeserializationError err = deserializeJson(docs, f);
        f.close();
        if (!err && docs.is<JsonArray>()) {
          JsonArray arr = docs.as<JsonArray>();
          server->sendContent_P("<table class='table table-striped'><thead><tr><th>#</th><th>Name</th><th>Trigger</th><th>State</th><th>Actions</th></tr></thead><tbody>");
          for (int i=0;i< (int)arr.size(); i++) {
            JsonObject s = arr[i];
            String name = s["name"] | "";
            String trig = s["trigger"] | "";
            
            // Find sequence state (prioritize running over waiting)
            String stateStr = "waiting";
            bool isRunning = false;
            bool hasRunning = false;
            for (size_t j = 0; j < sequenceStates.size(); j++) {
              if (sequenceStates[j].sequenceIndex == i) {
                if (sequenceStates[j].state == "running") {
                  stateStr = "running";
                  isRunning = true;
                  hasRunning = true;
                  break; // Prefer running state
                } else if (sequenceStates[j].state == "stopped") {
                  stateStr = "stopped";
                } else if (!hasRunning && sequenceStates[j].state == "waiting") {
                  stateStr = "waiting";
                }
              }
            }
            
            String stateBadge = "<span class='badge'>" + stateStr + "</span>";
            String actionButtons = String("<a class='btn btn-default' href='/runsequence?id=") + String(i+1) + "'>Run</a> ";
            if (isRunning) {
              actionButtons += String("<a class='btn btn-warning' href='/stopsequence?id=") + String(i+1) + "'>Stop</a> ";
            } else {
              actionButtons += String("<a class='btn btn-success' href='/startsequence?id=") + String(i+1) + "'>Start</a> ";
            }
            actionButtons += String("<a class='btn btn-primary' href='/sequences?edit=") + String(i+1) + "'>Edit</a> ";
            actionButtons += String("<a class='btn btn-info' href='/clonesequence?id=") + String(i+1) + "'>Clone</a> ";
            actionButtons += String("<a class='btn btn-danger' href='/deletesequence?id=") + String(i+1) + "' onclick='return confirm(" + String("\"Delete this sequence?\"") + ")'>Delete</a>";
            
            server->sendContent((String("<tr><td>") + String(i+1) + "</td><td>" + name + "</td><td>" + trig + "</td><td>" + stateBadge + "</td><td>" + actionButtons + "</td></tr>").c_str());
          }
          server->sendContent_P("</tbody></table>");
        }
      }
    }
    sendFooter();
  });

  server->on("/savesequence", []() {
    Serial.println("Connection received endpoint '/savesequence'");
    if (!securityCheck(server, user_id)) return;
    String name = server->arg("name");
    String trigger = server->arg("trigger");
    int original_id = server->hasArg("original_id") ? server->arg("original_id").toInt() : 0;

    // Load existing sequences with dynamic JSON capacity based on file size
    DynamicJsonDocument docs(2048); // default small doc; may be resized below
    JsonArray arr = docs.to<JsonArray>();  // default to empty array
    if (LittleFS.begin() && LittleFS.exists("/sequences.json")) {
      File f = LittleFS.open("/sequences.json","r");
      if (f) {
        size_t size = f.size();
        size_t calculatedCapacity = (size_t)(size * 1.2); // 20% overhead
        size_t docCapacity = (calculatedCapacity < 4096) ? calculatedCapacity : 4096; // cap at 4KB
        if (docCapacity < 1024) docCapacity = 1024; // minimum 1KB

        DynamicJsonDocument tmp(docCapacity);
        DeserializationError err = deserializeJson(tmp, f);
        f.close();
        if (!err && tmp.is<JsonArray>()) {
          // Move parsed array into docs to keep a single owning document
          docs.clear();
          docs.set(tmp);
          arr = docs.as<JsonArray>();
        } else {
          // If file is corrupt, start fresh with an empty array instead of writing garbage
          docs.clear();
          arr = docs.to<JsonArray>();
          Serial.print("savesequence: sequences.json parse error, resetting: ");
          if (err) Serial.println(err.c_str());
          else Serial.println("not an array");
        }
      }
    }

    if (name.length() == 0) {
      name = String("seq_") + String(arr.size() + 1);
    }

    // Find existing by index or name
    int foundIdx = -1;
    if (original_id > 0) {
      int idx = original_id - 1;
      if (idx >= 0 && idx < static_cast<int>(arr.size())) {
        foundIdx = idx;
      }
    } else {
      for (int i = 0; i < (int)arr.size(); i++) {
        String existingName = arr[i]["name"] | "";
        if (existingName == name) { foundIdx = i; break; }
      }
    }

    JsonObject seq;
    if (foundIdx >= 0) {
      seq = arr[foundIdx];
      seq.clear();
    } else {
      seq = arr.createNestedObject();
    }

    seq["name"] = name;
    seq["trigger"] = trigger;

    // Trigger parameters
    seq.remove("trigger_cmd_index");
    seq.remove("trigger_time");
    seq.remove("trigger_period");

    if (trigger == "on_receive" || trigger == "on_transmit") {
      int trigger_cmd_index = server->hasArg("trigger_cmd_index") ? server->arg("trigger_cmd_index").toInt() : -1;
      seq["trigger_cmd_index"] = trigger_cmd_index;
    } else if (trigger == "time_of_day") {
      String trigger_time = server->arg("trigger_time");
      seq["trigger_time"] = trigger_time;
    } else if (trigger == "periodical") {
      int trigger_period = server->hasArg("trigger_period") ? server->arg("trigger_period").toInt() : 0;
      seq["trigger_period"] = trigger_period;
    }

    // Elements: collect arrays in order
    String actions[10];
    String values[10];
    String cmdIndices[10];
    String seqIndices[10];
    int actionCount = 0, valueCount = 0, cmdIndexCount = 0, seqIndexCount = 0;
    int argCount = server->args();
    for (int i = 0; i < argCount; i++) {
      String argName = server->argName(i);
      if (argName == "element_action[]" && actionCount < 10) {
        actions[actionCount++] = server->arg(i);
      } else if (argName == "element_value[]" && valueCount < 10) {
        values[valueCount++] = server->arg(i);
      } else if (argName == "element_cmd_index[]" && cmdIndexCount < 10) {
        cmdIndices[cmdIndexCount++] = server->arg(i);
      } else if (argName == "element_sequence_index[]" && seqIndexCount < 10) {
        seqIndices[seqIndexCount++] = server->arg(i);
      }
    }

    seq.remove("elements");
    JsonArray elems = seq.createNestedArray("elements");
    for (int i = 0; i < actionCount; i++) {
      JsonObject el = elems.createNestedObject();
      String action = actions[i];
      el["action"] = action;
      if (action == "wait") {
        int v = (i < valueCount && values[i].length() > 0) ? values[i].toInt() : 1;
        el["value"] = v;
      } else if (action == "transmit" || action == "wait_for_receive") {
        int ci = (i < cmdIndexCount && cmdIndices[i].length() > 0) ? cmdIndices[i].toInt() : -1;
        el["cmd_index"] = ci;
      } else if (action == "run_sequence") {
        int si = (i < seqIndexCount && seqIndices[i].length() > 0) ? seqIndices[i].toInt() : -1;
        el["sequence_index"] = si;
      }
    }

    if (LittleFS.begin()) {
      File wf = LittleFS.open("/sequences.json","w");
      if (wf) {
        serializeJson(docs,wf);
        wf.close();
      }
    }
    // Redirect back to sequences list with a status banner
    server->sendHeader("Location","/sequences?status=Sequence%20saved&kind=success");
    server->send(303,"text/plain","");
  });

  server->on("/deletesequence", []() {
    Serial.println("Connection received endpoint '/deletesequence'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) {
      server->sendHeader("Location", "/sequences?status=Invalid%20sequence%20id&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
      server->sendHeader("Location", "/sequences?status=Sequences%20file%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    File f = LittleFS.open("/sequences.json", "r");
    if (!f) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20open%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    size_t size = f.size();
    size_t calculatedCapacity = (size_t)(size * 1.2);
    size_t docCapacity = (calculatedCapacity < 4096) ? calculatedCapacity : 4096;
    if (docCapacity < 1024) docCapacity = 1024;
    
    DynamicJsonDocument docs(docCapacity);
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    
    if (err || !docs.is<JsonArray>()) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20parse%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    JsonArray arr = docs.as<JsonArray>();
    int idx = id - 1;
    if (idx < 0 || idx >= static_cast<int>(arr.size())) {
      server->sendHeader("Location", "/sequences?status=Sequence%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    // Also stop the sequence if it's running
    stopSequence(idx);
    
    arr.remove(idx);
    
    if (arr.size() == 0) {
      if (LittleFS.exists("/sequences.json")) {
        LittleFS.remove("/sequences.json");
      }
    } else {
      File wf = LittleFS.open("/sequences.json", "w");
      if (wf) {
        serializeJson(docs, wf);
        wf.close();
      } else {
        server->sendHeader("Location", "/sequences?status=Failed%20to%20save%20sequences%20file&kind=error");
        server->send(303, "text/plain", "");
        return;
      }
    }
    
    server->sendHeader("Location", "/sequences?status=Sequence%20deleted&kind=success");
    server->send(303, "text/plain", "");
  });

  // Optional: dump sequences.json for debugging
  server->on("/dumpsequences", []() {
    Serial.println("Connection received endpoint '/dumpsequences'");
    if (!securityCheck(server, user_id)) return;
    if (!LittleFS.begin()) {
      server->send(500, "text/plain", "LittleFS.begin() failed");
      return;
    }
    if (!LittleFS.exists("/sequences.json")) {
      server->send(200, "text/plain", "sequences.json does not exist");
      return;
    }
    File f = LittleFS.open("/sequences.json","r");
    if (!f) {
      server->send(500, "text/plain", "Failed to open sequences.json");
      return;
    }
    String content = f.readString();
    f.close();
    server->send(200, "application/json", content);
  });

  server->on("/runsequence", []() {
    Serial.println("Connection received endpoint '/runsequence'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) {
      server->sendHeader("Location", "/sequences?status=Invalid%20sequence%20id&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    int sequenceIndex = id - 1; // Convert 1-based to 0-based index
    // Check if sequence exists
    if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
      server->sendHeader("Location", "/sequences?status=Sequences%20file%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    DynamicJsonDocument docs(2048);
    File f = LittleFS.open("/sequences.json", "r");
    if (!f) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20open%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    if (err || !docs.is<JsonArray>()) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20parse%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    JsonArray arr = docs.as<JsonArray>();
    if (sequenceIndex < 0 || sequenceIndex >= static_cast<int>(arr.size())) {
      server->sendHeader("Location", "/sequences?status=Sequence%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    // Get sequence name for logging / non-JSON start
    JsonObject seq = arr[sequenceIndex];
    String seqName = seq["name"] | "";
    
    // "Run" forces a new execution - stop any existing instance first, then start fresh
    stopSequence(sequenceIndex);
    startSequence(sequenceIndex, seqName);
    server->sendHeader("Location", "/sequences?status=Sequence%20run%20(restarted)&kind=success");
    server->send(303, "text/plain", "");
  });

  server->on("/startsequence", []() {
    Serial.println("Connection received endpoint '/startsequence'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) {
      server->sendHeader("Location", "/sequences?status=Invalid%20sequence%20id&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    int sequenceIndex = id - 1;
    // Check if sequence exists and get its name
    if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
      server->sendHeader("Location", "/sequences?status=Sequences%20file%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    DynamicJsonDocument docs(2048);
    File f = LittleFS.open("/sequences.json", "r");
    if (!f) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20open%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    if (err || !docs.is<JsonArray>()) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20parse%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    JsonArray arr = docs.as<JsonArray>();
    if (sequenceIndex < 0 || sequenceIndex >= static_cast<int>(arr.size())) {
      server->sendHeader("Location", "/sequences?status=Sequence%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    // Check if already running
    bool alreadyRunning = false;
    for (size_t i = 0; i < sequenceStates.size(); i++) {
      if (sequenceStates[i].sequenceIndex == sequenceIndex && 
          sequenceStates[i].state == "running") {
        alreadyRunning = true;
        break;
      }
    }
    
    if (alreadyRunning) {
      server->sendHeader("Location", "/sequences?status=Sequence%20already%20running&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    // "Start" only starts if not already running (startSequence checks this)
    JsonObject seq = arr[sequenceIndex];
    String seqName = seq["name"] | "";
    startSequence(sequenceIndex, seqName);
    server->sendHeader("Location", "/sequences?status=Sequence%20started&kind=success");
    server->send(303, "text/plain", "");
  });

  server->on("/stopsequence", []() {
    Serial.println("Connection received endpoint '/stopsequence'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) {
      server->sendHeader("Location", "/sequences?status=Invalid%20sequence%20id&kind=error");
      server->send(303, "text/plain", "");
      return;
    }

    int sequenceIndex = id - 1;
    bool wasRunning = false;
    for (size_t i = 0; i < sequenceStates.size(); i++) {
      if (sequenceStates[i].sequenceIndex == sequenceIndex && 
          sequenceStates[i].state == "running") {
        wasRunning = true;
        break;
      }
    }
    
    stopSequence(sequenceIndex);
    
    if (wasRunning) {
      server->sendHeader("Location", "/sequences?status=Sequence%20stopped&kind=success");
    } else {
      server->sendHeader("Location", "/sequences?status=Sequence%20was%20not%20running&kind=error");
    }
    server->send(303, "text/plain", "");
  });

  server->on("/clonesequence", []() {
    Serial.println("Connection received endpoint '/clonesequence'");
    if (!securityCheck(server, user_id)) return;
    int id = server->arg("id").toInt();
    if (id <= 0) { sendHomePage("Invalid id", "Error", 3); return; }

    if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
      server->sendHeader("Location", "/sequences?status=Sequences%20file%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    File f = LittleFS.open("/sequences.json", "r");
    if (!f) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20open%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    size_t size = f.size();
    size_t calculatedCapacity = (size_t)(size * 1.2);
    size_t docCapacity = (calculatedCapacity < 4096) ? calculatedCapacity : 4096;
    if (docCapacity < 1024) docCapacity = 1024;
    
    DynamicJsonDocument docs(docCapacity);
    DeserializationError err = deserializeJson(docs, f);
    f.close();
    if (err || !docs.is<JsonArray>()) {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20parse%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    JsonArray arr = docs.as<JsonArray>();
    int idx = id - 1;
    if (idx < 0 || idx >= static_cast<int>(arr.size())) {
      server->sendHeader("Location", "/sequences?status=Sequence%20not%20found&kind=error");
      server->send(303, "text/plain", "");
      return;
    }
    
    // Clone the sequence
    JsonObject original = arr[idx];
    JsonObject clone = arr.createNestedObject();
    
    // Copy all fields
    if (original.containsKey("name")) {
      String origName = original["name"] | "";
      clone["name"] = origName + " (copy)";
    }
    if (original.containsKey("trigger")) clone["trigger"] = original["trigger"];
    if (original.containsKey("trigger_cmd_index")) clone["trigger_cmd_index"] = original["trigger_cmd_index"];
    if (original.containsKey("trigger_time")) clone["trigger_time"] = original["trigger_time"];
    if (original.containsKey("trigger_period")) clone["trigger_period"] = original["trigger_period"];
    
    // Copy elements
    if (original.containsKey("elements") && original["elements"].is<JsonArray>()) {
      JsonArray origElems = original["elements"].as<JsonArray>();
      JsonArray cloneElems = clone.createNestedArray("elements");
      for (size_t i = 0; i < origElems.size(); i++) {
        JsonObject origEl = origElems[i];
        JsonObject cloneEl = cloneElems.createNestedObject();
        if (origEl.containsKey("action")) cloneEl["action"] = origEl["action"];
        if (origEl.containsKey("value")) cloneEl["value"] = origEl["value"];
        if (origEl.containsKey("cmd_index")) cloneEl["cmd_index"] = origEl["cmd_index"];
      }
    }
    
    // Save
    File wf = LittleFS.open("/sequences.json", "w");
    if (wf) {
      serializeJson(docs, wf);
      wf.close();
      server->sendHeader("Location", "/sequences?status=Sequence%20cloned&kind=success");
      server->send(303, "text/plain", "");
    } else {
      server->sendHeader("Location", "/sequences?status=Failed%20to%20save%20sequences%20file&kind=error");
      server->send(303, "text/plain", "");
    }
  });

  server->on("/state", []() {
    Serial.println("Connection received endpoint '/state'");

    if (securityCheck(server, user_id)) {
      String type = server->arg("type");
      String data = server->arg("data");
      String ip = server->arg("ip");

      readState();

      if (server->hasArg("device")) {
        String device = server->arg("device");

        if (deviceState.containsKey(device)) {
          String currentState = deviceState[device];
          Serial.println("Current state for " + device + ": " + currentState);
          sendCorsHeaders();
          server->send(200, "application/json", "{\"status\":\"OK\",\"state\":" + currentState + "}");
        } else {
          Serial.println("Device " + device + " not found");
          sendCorsHeaders();
          server->send(200, "application/json", "{\"status\":\"Not Found\",\"msg\":\"Device '" + device + "' state was not found. Returned default state off\",\"state\":\"off\"}");
        }
      } else {
        String allstates;
        serializeJson(deviceState, allstates);
        Serial.println("Device states:");
        serializeJson(deviceState, Serial);
        server->send(200, "application/json", "{\"status\":\"OK\",\"states\":" + allstates + "}");
      }
    }
  });

  server->on("/erasestates", []() {
    if (securityCheck(server, user_id)) {
      eraseDeviceStates();
      sendCorsHeaders();
      server->send(200, "text/plain", "States reset");
    }
  });

  server->on("/", []() {
    Serial.println("Connection received endpoint '/'");
    if (securityCheck(server, user_id)) {
      sendHomePage(); // 200
    }
  });

  server->begin();
  Serial.println("HTTP Server started on port " + String(port));

  externalIP();

  if (strlen(user_id) > 0) {
    userIDError = !validUID(user_id);
    if (!userIDError) {
      Serial.println("No errors detected with security configuration");
    }

#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
    // Validation check time
    // Try to get NTP time immediately; caller will log failure if zero
    time_t ntpSync = getNtpTime();
    time_t timenow = (ntpSync > 0) ? ntpSync : now() - (timeZone * SECS_PER_HOUR);
    bool validEpoch = validEPOCH(timenow, ntpServerName);
    if (validEpoch) {
      Serial.print("EPOCH time obtained for security checks: ");
      Serial.print(formatEpochISO(timenow));
      Serial.print(" (epoch: ");
      Serial.print(timenow);
      Serial.println(")");
    }
    if (validEpoch) {
      Serial.println("EPOCH time obtained for security checks");
    } else {
      Serial.println("Invalid EPOCH time, security checks may fail if unable to sync with NTP server");
    }
#endif
  }

  irsend1.begin();
  irsend2.begin();
  irsend3.begin();
  irrecv.enableIRIn();
  Serial.println("IRRemoteESP8266 ready");
  
  // Trigger startup sequences after a short delay to ensure everything is initialized
  delay(1000);
  checkSequenceTriggers("startup");
}

String processJson(DynamicJsonDocument& root, int out) {
  String message = "Code sent";
  for (size_t x = 0; x < root.size(); x++) {
    String type = root[x]["type"];
    String ip = root[x]["ip"];
    int rdelay = root[x]["rdelay"];
    int pulse = root[x]["pulse"];
    int pdelay = root[x]["pdelay"];
    int repeat = root[x]["repeat"];
    int xout = root[x]["out"];
    if (xout == 0) {
      xout = out;
    }
    int duty = root[x]["duty"];

    if (pulse <= 0) pulse = 1; // Make sure pulse isn't 0
    if (repeat <= 0) repeat = 1; // Make sure repeat isn't 0
    if (rdelay <= 0) rdelay = 1000; // Default rdelay
    if (pdelay <= 0) pdelay = 100; // Default pdelay (delay between pulses)
    if (duty <= 0) duty = 50; // Default duty

    // Handle device state limitations on a per JSON object basis
    String device = root[x]["device"];
    if (device != "null") {
      String state = root[x]["state"];
      if (deviceState.containsKey(device)) {
        // readState();
        String currentState = deviceState[device];
        if (state.equalsIgnoreCase(currentState)) {
          Serial.println("Not sending command to " + device + ", already in state " + state);
          message = "Code sent. Some components of the code were held because device was already in appropriate state";
          continue;
        } else {
          Serial.println("Setting existing device " + device + " to state " + state);
          deviceState[device] = state;
        }
      } else {
        Serial.println("Setting device " + device + " to state " + state);
        deviceState[device] = state;
        // saveDeviceStates(deviceState);
      }
    }

    if (type == "delay") {
      delay(rdelay);
    } else if (type == "raw") {
      JsonArray raw = root[x]["data"]; // Array of unsigned int values for the raw signal
      int khz = root[x]["khz"];
      if (khz <= 0) khz = 38; // Default to 38khz if not set
      rawblast(raw, khz, rdelay, pulse, pdelay, repeat, pickIRsend(xout),duty);
    } else if (type == "pronto") {
      JsonArray pdata = root[x]["data"]; // Array of values for pronto
      pronto(pdata, rdelay, pulse, pdelay, repeat, pickIRsend(xout));
    } else if (type == "roku") {
      String data = root[x]["data"];
      rokuCommand(ip, data, repeat, rdelay);
    } else {
      String data = root[x]["data"];
      String addressString = root[x]["address"];
      long address = strtoul(addressString.c_str(), 0, 0);
      int len = root[x]["length"];
      irblast(type, data, len, rdelay, pulse, pdelay, repeat, address, pickIRsend(xout));
    }
  }
  return message;
}


//+=============================================================================
// Read device state
//
void readState() {
  if (monitorState) {
    String readState;
    if (digitalRead(pinp1) == 1) { readState = "off"; } else { readState = "on"; }
    deviceState[stateKey] = readState;
  }
}


#if enabledMQTT == 1
//+=============================================================================
// Publish state
//
void publishState() {
  if (mqtt_enabled() && mqtt_client && mqtt_client->connected() && mqtt_publish) {
    String pub = String(mqttPub) + "/" + String(host_name) + "/state";
    String state;
    serializeJson(deviceState, state);
    bool result = mqtt_client->publish(pub.c_str(), state.c_str());
    Serial.println("MQTT Publish returned " + result);
  }
}
#endif


//+=============================================================================
// Reset Device States in LittleFS
//
void eraseDeviceStates() {
  if (LittleFS.exists("/states.json")) LittleFS.remove("/states.json");
  deviceState.clear();
  Serial.println("States erased successfully");
}


//+=============================================================================
// Save Device States to LittleFS
//
void saveDeviceStates(DynamicJsonDocument& deviceState) {
  if (LittleFS.begin()) {
    File statesFile = LittleFS.open("/states.json", "w");
    if (!statesFile) {
      Serial.println("Failed to open states file for writing");
    }
    serializeJson(deviceState, Serial);
    Serial.println("");
    Serial.println("Writing states file");
    serializeJson(deviceState, statesFile);
    statesFile.close();
    Serial.println("States written successfully");
  } else {
    Serial.println("Failed to mount FS");
  }
}


//+=============================================================================
// Load Device States from LittleFS
//
void loadDeviceStates(DynamicJsonDocument& deviceState) {
  if (LittleFS.begin()) {
    Serial.println("Mounted file system");
    if (LittleFS.exists("/states.json")) {
      //file exists, reading and loading
      Serial.println("Reading states file");
      File statesFile = LittleFS.open("/states.json", "r");
      if (statesFile) {
        Serial.println("Opened states file");
        size_t size = statesFile.size();
        // Allocate a buffer to store contents of the file.
        std::unique_ptr<char[]> buf(new char[size]);
        statesFile.readBytes(buf.get(), size);
        DeserializationError error = deserializeJson(deviceState, buf.get());
        serializeJson(deviceState, Serial);
        if (!error) {
          Serial.println("\nParsed states json");
        } else {
          Serial.println("Failed to load json config");
        }
        statesFile.close();
      }
    } else {
      deserializeJson(deviceState, "{}");
      saveDeviceStates(deviceState);
    }
  } else {
    Serial.println("Failed to mount FS");
  }
}


//+=============================================================================
// Security Check
//
boolean securityCheck(ESP8266WebServer *server, char* user_id) {
    if (!allowLocalBypass(server->client().remoteIP()) && !isPasscodeValid(server->arg("pass"))) {
      Serial.println("Unauthorized access");
      sendCorsHeaders();
      server->send(401, "application/json", "{\"error\":\"Unauthorized, invalid passcode\"}");
      return false;
    } else if (strlen(user_id) != 0 && !validateHMAC(server->arg("epid"), server->arg("mid"), server->arg("time"), server->arg("auth"), server->client().remoteIP())) {
      Serial.println("Unauthorized access");
      sendCorsHeaders();
      server->send(401, "application/json", "{\"error\":\"Unauthorized, HMAC security authentication\"}");
      return false;
    }
    return true;
}

#if enabledMQTT == 1
//+=============================================================================
// MQTT Enabled
//
boolean mqtt_enabled() {
  // MQTT is considered enabled when a server and hostname are configured.
  // `user_id` is optional; if it's empty we will fall back to using the hostname.
  return (String(mqtt_host).length() > 0) && (String(host_name).length() > 0);
}


//+=============================================================================
// MQTT Connect
//
boolean mqtt_connect() {
  // Create a random client ID
  String clientId = String(host_name);
  clientId += "_" + String(random(0xffff), HEX);

  Serial.print("Attempting MQTT connection... ");
  // Attempt to connect
  if (mqtt_client) {
    if ((String(mqtt_user).length() == 0 && mqtt_client->connect(clientId.c_str())) || mqtt_client->connect(clientId.c_str(), mqtt_user, mqtt_pass)) {
      String sub = String(mqttSub) + "/" + String(host_name) + "/sendir";
      mqtt_client->subscribe(sub.c_str());
      Serial.println("MQTT connected");
      Serial.print("Subscribed to ");
      Serial.println(sub);
      publishState();
    } else {
      Serial.print("Failed, rc=");
      Serial.println(mqtt_client->state());
    }
    return mqtt_client->connected();
  }
  return false;
}


//+=============================================================================
// MQTT Callback
//
void mqtt_callback(char* topic, byte * payload, unsigned int length) {
  Serial.println("MQTT message received");
  DynamicJsonDocument root(packetSize);
  DeserializationError error = deserializeJson(root, payload);
  if (error) {
    Serial.println("JSON parsing failed");
    Serial.println(error.c_str());
  } else {
    // serializeJson(root, Serial);
    readState();
    processJson(root, 1);
    digitalWrite(ledpin, LOW);
    ticker.attach(0.5, disableLed);
    publishState();
  }
  root.clear();
}
#endif


// When MQTT is disabled, or when MQTT is enabled but TLS is disabled at build-time,
// include NTP/OTA/MDNS functionality. This allows time synchronization to run even
// when `enabledMQTT==1` as long as `disableTLS==1`.
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)

//+=============================================================================
// NTP Code
//
const int NTP_PACKET_SIZE = 48; // NTP time is in the first 48 bytes of message
byte packetBuffer[NTP_PACKET_SIZE]; //buffer to hold incoming & outgoing packets

time_t getNtpTime()
{
  IPAddress ntpServerIP; // NTP server's ip address

  while (ntpUDP.parsePacket() > 0) ; // discard any previously received packets
  Serial.println("Transmit NTP Request");
  // get a random server from the pool
  WiFi.hostByName(ntpServerName, ntpServerIP);
  Serial.print(ntpServerName);
  Serial.print(": ");
  Serial.println(ntpServerIP);
  sendNTPpacket(ntpServerIP);
  uint32_t beginWait = millis();
  while (millis() - beginWait < 1500) {
    int size = ntpUDP.parsePacket();
    if (size >= NTP_PACKET_SIZE) {
      Serial.println("Receive NTP Response");
      ntpUDP.read(packetBuffer, NTP_PACKET_SIZE);  // read packet into the buffer
      unsigned long secsSince1900 = 0UL;
      // convert four bytes starting at location 40 to a long integer (big-endian)
      secsSince1900  = ((unsigned long)packetBuffer[40] << 24);
      secsSince1900 |= ((unsigned long)packetBuffer[41] << 16);
      secsSince1900 |= ((unsigned long)packetBuffer[42] << 8);
      secsSince1900 |= ((unsigned long)packetBuffer[43]);

      // Basic validation: secsSince1900 should be >= NTP epoch offset
      if (secsSince1900 < 2208988800UL) {
        Serial.println("  Warning: NTP seconds field is unexpectedly small — possible non-NTP response or truncated packet.");
        return 0; // indicate failure to caller
      }

      return secsSince1900 - 2208988800UL + timeZone * SECS_PER_HOUR;
    }
  }
  Serial.println("No NTP Response :-(");
  return 0; // return 0 if unable to get the time
}


//+=============================================================================
// Send an NTP request to the time server at the given address
//
void sendNTPpacket(IPAddress &address)
{
  // set all bytes in the buffer to 0
  memset(packetBuffer, 0, NTP_PACKET_SIZE);
  // Initialize values needed to form NTP request
  // (see URL above for details on the packets)
  packetBuffer[0] = 0b11100011;   // LI, Version, Mode
  packetBuffer[1] = 0;     // Stratum, or type of clock
  packetBuffer[2] = 6;     // Polling Interval
  packetBuffer[3] = 0xEC;  // Peer Clock Precision
  // 8 bytes of zero for Root Delay & Root Dispersion
  packetBuffer[12] = 49;
  packetBuffer[13] = 0x4E;
  packetBuffer[14] = 49;
  packetBuffer[15] = 52;
  // all NTP fields have been given values, now
  // you can send a packet requesting a timestamp:
  ntpUDP.beginPacket(address, 123); //NTP requests are to port 123
  ntpUDP.write(packetBuffer, NTP_PACKET_SIZE);
  ntpUDP.endPacket();
}
#endif


//+=============================================================================
// Send CORS HTTP headers
//
void sendCorsHeaders() {
  server->sendHeader("Access-Control-Allow-Origin", "*");
  server->sendHeader("Access-Control-Allow-Methods", "GET, POST");
}


//+=============================================================================
// Send header HTML
//
void sendHeader() {
  sendHeader(200);
}

void sendHeader(int httpcode) {
  readState();
  server->setContentLength(CONTENT_LENGTH_UNKNOWN);
  server->send(httpcode, "text/html; charset=utf-8", "");
  server->sendContent_P("<!DOCTYPE html PUBLIC '-//W3C//DTD XHTML 1.0 Strict//EN' 'http://www.w3.org/TR/xhtml1/DTD/xhtml1-strict.dtd'>\n");
  server->sendContent_P("<html xmlns='http://www.w3.org/1999/xhtml' xml:lang='en'>\n");
  server->sendContent_P("  <head>\n");
  server->sendContent_P("    <meta name='viewport' content='width=device-width, initial-scale=.75' />\n");
  server->sendContent_P("    <link rel='stylesheet' href='https://stackpath.bootstrapcdn.com/bootstrap/3.4.1/css/bootstrap.min.css' />\n");
  server->sendContent_P("    <style>@media (max-width: 991px) {.nav-pills>li {float: none; margin-left: 0; margin-top: 5px; text-align: center;}}</style>\n");
  server->sendContent_P(("    <title>ESP8266 IR Controller (" + String(host_name) + ")</title>\n").c_str());
  server->sendContent_P("  </head>\n");
  server->sendContent_P("  <body>\n");
  server->sendContent_P("    <div class='container'>\n");
  server->sendContent_P("      <h1><a href='https://github.com/mdhiggins/ESP8266-HTTP-IR-Blaster'>ESP8266 IR Controller</a></h1>\n");
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <ul class='nav nav-pills'>\n");
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a href='http://" + String(host_name) + ".local" + ":" + String(port) + "'>Hostname <span class='badge'>" + String(host_name) + ".local" + ":" + String(port) + "</span></a></li>\n").c_str());
#else
  if (mqtt_client && mqtt_client->connected()) {
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a href='#' title='" + String(mqtt_host) + ":" + String(mqtt_port_str) + "'>MQTT <span class='badge'>Connected</span></a></li>\n").c_str());
  } else {
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P("              <a href='#'>MQTT <span class='badge'>Not Connected</span></a></li>\n");
  }
#endif
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a href='http://" + WiFi.localIP().toString() + ":" + String(port) + "'>Local <span class='badge'>" + WiFi.localIP().toString() + ":" + String(port) + "</span></a></li>\n").c_str());
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a href='http://" + WiFi.dnsIP().toString() + "'>DNS <span class='badge'>" + WiFi.dnsIP().toString() + "</span></a></li>\n").c_str());
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a href='http://" + externalIP() + ":" + String(port) + "'>External <span class='badge'>" + externalIP() + ":" + String(port) + "</span></a></li>\n").c_str());
  server->sendContent_P("            <li class='active'>\n");
  server->sendContent_P(("              <a>MAC <span class='badge'>" + String(WiFi.macAddress()) + "</span></a></li>\n").c_str());
  if (deviceState.containsKey(stateKey)) {
    server->sendContent_P("            <li class='active'>\n");
    String currentState = deviceState[stateKey];
    server->sendContent_P(("              <a>Power State <span class='badge'>" + currentState + "</span></a></li>\n").c_str());
  }
  server->sendContent_P("          </ul>\n");
      server->sendContent_P("        </div>\n");
      server->sendContent_P("      </div>\n");
      // Navigation buttons
      server->sendContent_P("      <div class='row'>\n");
      server->sendContent_P("        <div class='col-md-12'>\n");
      server->sendContent_P("          <a class='btn btn-default' href='/'>Home</a> ");
      server->sendContent_P("          <a class='btn btn-default' href='/commands'>Commands</a> ");
      server->sendContent_P("          <a class='btn btn-default' href='/sequences'>Sequences</a>\n");
      server->sendContent_P("        </div>\n");
      server->sendContent_P("      </div><hr />\n");
}


//+=============================================================================
// Send footer HTML
//
void sendFooter() {
#if enabledMQTT == 1
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><em>" + String(millis()) + "ms uptime</em></div></div>\n").c_str());
  // Dynamically display TLS vs plain MQTT status and show which user_id is used
  String tlsMsg = (mqtt_port == 8883) ? "TLS based MQTT (SSL) enabled" : "MQTT using plain (non-TLS) connection";
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><em>Device in MQTT mode, HTTP commands and SHA256 HTTP authentication disabled to save memory, " + tlsMsg + "</em></div></div>").c_str());
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><em>MQTT topics: commands subscribe to '" + String(mqttSub) + "/" + String(host_name) + "/sendir' and device state will be published to '" + String(mqttPub) + "/" + String(host_name) + "/state'.</em></div></div>").c_str());
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Device in MQTT mode, mDNS services, NTP, and ArduinoOTA disabled, not compatible with MQTT due to memory limiations</em></div></div>");
#else
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><em>" + String(millis()) + "ms uptime; EPOCH " + String(now() - (timeZone * SECS_PER_HOUR)) + "</em> / <em id='jepoch'></em> ( <em id='jdiff'></em> )</div></div>\n").c_str());
  server->sendContent_P("      <script>document.getElementById('jepoch').innerHTML = Math.round((new Date()).getTime() / 1000)</script>");
  server->sendContent_P(("      <script>document.getElementById('jdiff').innerHTML = Math.abs(Math.round((new Date()).getTime() / 1000) - " + String(now() - (timeZone * SECS_PER_HOUR)) + ")</script>").c_str());
  if (strlen(user_id) != 0)
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Device secured with SHA256 authentication. Only commands sent and verified with Amazon Alexa and the IR Controller Skill will be processed</em></div></div>");
  if (authError)
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Error - last authentication failed because HMAC signatures did not match, see serial output for debugging details</em></div></div>");
  if (timeAuthError > 0)
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><em>Error - last authentication failed because your timestamps are out of sync, see serial output for debugging details. Timediff: " + String(timeAuthError) + "</em></div></div>").c_str());
  if (externalIPError)
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Error - unable to retrieve external IP address, this may be due to bad network settings.</em></div></div>");
  time_t timenow = now() - (timeZone * SECS_PER_HOUR);
  if (!validEPOCH(timenow))
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Error - EPOCH time is inappropriately low, likely connection to external time server has failed, check your network settings</em></div></div>");
  if (userIDError)
  server->sendContent_P("      <div class='row'><div class='col-md-12'><em>Error - your userID is in the wrong format and authentication will not work</em></div></div>");
#endif
  server->sendContent_P("    </div>\n");
  server->sendContent_P("  </body>\n");
  server->sendContent_P("</html>\n");
  server->client().stop();
}


//+=============================================================================
// Stream home page HTML
//
void sendHomePage() {
  sendHomePage("", "");
}

void sendHomePage(String message, String header) {
  sendHomePage(message, header, 0);
}

void sendHomePage(String message, String header, int type) {
  sendHomePage(message, header, type, 200);
}

void sendHomePage(String message, String header, int type, int httpcode) {
  sendHeader(httpcode);
  if (type == 1)
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><div class='alert alert-success'><strong>" + header + "!</strong> " + message + "</div></div></div>\n").c_str());
  if (type == 2)
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><div class='alert alert-warning'><strong>" + header + "!</strong> " + message + "</div></div></div>\n").c_str());
  if (type == 3)
  server->sendContent_P(("      <div class='row'><div class='col-md-12'><div class='alert alert-danger'><strong>" + header + "!</strong> " + message + "</div></div></div>\n").c_str());
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <h3>Codes Transmitted</h3>\n");
  server->sendContent_P("          <table class='table table-striped' style='table-layout: fixed;'>\n");
  server->sendContent_P("            <thead><tr><th>Sent</th><th>Command</th><th>Type</th><th>Length</th><th>Address</th></tr></thead>\n"); //Title
  server->sendContent_P("            <tbody>\n");
  if (last_send.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td>" + epochToString(last_send.timestamp) + "</td><td><code>" + String(last_send.data) + "</code></td><td><code>" + String(last_send.encoding) + "</code></td><td><code>" + String(last_send.bits) + "</code></td><td><code>" + String(last_send.address) + "</code></td></tr>\n").c_str());
  if (last_send_2.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td>" + epochToString(last_send_2.timestamp) + "</td><td><code>" + String(last_send_2.data) + "</code></td><td><code>" + String(last_send_2.encoding) + "</code></td><td><code>" + String(last_send_2.bits) + "</code></td><td><code>" + String(last_send_2.address) + "</code></td></tr>\n").c_str());
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  if (last_send_3.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td>" + epochToString(last_send_3.timestamp) + "</td><td><code>" + String(last_send_3.data) + "</code></td><td><code>" + String(last_send_3.encoding) + "</code></td><td><code>" + String(last_send_3.bits) + "</code></td><td><code>" + String(last_send_3.address) + "</code></td></tr>\n").c_str());
  if (last_send_4.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td>" + epochToString(last_send_4.timestamp) + "</td><td><code>" + String(last_send_4.data) + "</code></td><td><code>" + String(last_send_4.encoding) + "</code></td><td><code>" + String(last_send_4.bits) + "</code></td><td><code>" + String(last_send_4.address) + "</code></td></tr>\n").c_str());
  if (last_send_5.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td>" + epochToString(last_send_5.timestamp) + "</td><td><code>" + String(last_send_5.data) + "</code></td><td><code>" + String(last_send_5.encoding) + "</code></td><td><code>" + String(last_send_5.bits) + "</code></td><td><code>" + String(last_send_5.address) + "</code></td></tr>\n").c_str());
  if (!last_send.valid && !last_send_2.valid && !last_send_3.valid && !last_send_4.valid && !last_send_5.valid)
#else
  if (!last_send.valid && !last_send_2.valid)
#endif
  server->sendContent_P("              <tr><td colspan='5' class='text-center'><em>No codes sent</em></td></tr>");
  server->sendContent_P("            </tbody></table>\n");
  server->sendContent_P("          </div></div>\n");
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <h3>Codes Received</h3>\n");
  server->sendContent_P("          <table class='table table-striped' style='table-layout: fixed;'>\n");
  server->sendContent_P("            <thead><tr><th>Received</th><th>Command</th><th>Type</th><th>Length</th><th>Address</th></tr></thead>\n"); //Title
  server->sendContent_P("            <tbody>\n");
  if (last_recv.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td><a href='/received?id=1'>" + epochToString(last_recv.timestamp) + "</a></td><td><code>" + String(last_recv.data) + "</code></td><td><code>" + String(last_recv.encoding) + "</code></td><td><code>" + String(last_recv.bits) + "</code></td><td><code>" + String(last_recv.address) + "</code></td></tr>\n").c_str());
  if (last_recv_2.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td><a href='/received?id=2'>" + epochToString(last_recv_2.timestamp) + "</a></td><td><code>" + String(last_recv_2.data) + "</code></td><td><code>" + String(last_recv_2.encoding) + "</code></td><td><code>" + String(last_recv_2.bits) + "</code></td><td><code>" + String(last_recv_2.address) + "</code></td></tr>\n").c_str());
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  if (last_recv_3.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td><a href='/received?id=3'>" + epochToString(last_recv_3.timestamp) + "</a></td><td><code>" + String(last_recv_3.data) + "</code></td><td><code>" + String(last_recv_3.encoding) + "</code></td><td><code>" + String(last_recv_3.bits) + "</code></td><td><code>" + String(last_recv_3.address) + "</code></td></tr>\n").c_str());
  if (last_recv_4.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td><a href='/received?id=4'>" + epochToString(last_recv_4.timestamp) + "</a></td><td><code>" + String(last_recv_4.data) + "</code></td><td><code>" + String(last_recv_4.encoding) + "</code></td><td><code>" + String(last_recv_4.bits) + "</code></td><td><code>" + String(last_recv_4.address) + "</code></td></tr>\n").c_str());
  if (last_recv_5.valid)
  server->sendContent_P(("              <tr class='text-uppercase'><td><a href='/received?id=5'>" + epochToString(last_recv_5.timestamp) + "</a></td><td><code>" + String(last_recv_5.data) + "</code></td><td><code>" + String(last_recv_5.encoding) + "</code></td><td><code>" + String(last_recv_5.bits) + "</code></td><td><code>" + String(last_recv_5.address) + "</code></td></tr>\n").c_str());
  if (!last_recv.valid && !last_recv_2.valid && !last_recv_3.valid && !last_recv_4.valid && !last_recv_5.valid)
#else
  if (!last_recv.valid && !last_recv_2.valid)
#endif
  server->sendContent_P("              <tr><td colspan='5' class='text-center'><em>No codes received</em></td></tr>");
  server->sendContent_P("            </tbody></table>\n");
  server->sendContent_P("          </div></div>\n");
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P(("            <li><span class='badge'>GPIO " + String(pinr1) + "</span> Receiving </li>\n").c_str());
  server->sendContent_P(("            <li><span class='badge'>GPIO " + String(pins1) + "</span> Transmitter 1 </li>\n").c_str());
  server->sendContent_P(("            <li><span class='badge'>GPIO " + String(pins2) + "</span> Transmitter 2 </li>\n").c_str());
  server->sendContent_P(("            <li><span class='badge'>GPIO " + String(pins3) + "</span> Transmitter 3 </li>\n").c_str());
  server->sendContent_P(("            <li><span class='badge'>GPIO " + String(pinp1) + "</span> State </li></ul>\n").c_str());
  server->sendContent_P("        </div>\n");
  server->sendContent_P("      </div>\n");
  sendFooter();
}

//+=============================================================================
// Stream code page HTML
//
void sendCodePage(Code selCode) {
  sendCodePage(selCode, 200);
}

void sendCodePage(Code selCode, int httpcode){
  sendHeader(httpcode);
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P(("          <h2><span class='label label-success'>" + String(selCode.data) + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "</span></h2><br/>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Data</dt>\n");
  server->sendContent_P(("            <dd><code>" + String(selCode.data)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Type</dt>\n");
  server->sendContent_P(("            <dd><code>" + String(selCode.encoding)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Length</dt>\n");
  server->sendContent_P(("            <dd><code>" + String(selCode.bits)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Address</dt>\n");
  server->sendContent_P(("            <dd><code>" + String(selCode.address)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Raw</dt>\n");
  server->sendContent_P(("            <dd><code>" + String(selCode.raw)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("          <dl class='dl-horizontal'>\n");
  server->sendContent_P("            <dt>Timestamp</dt>\n");
  server->sendContent_P(("            <dd><code>" + epochToString(selCode.timestamp)  + "</code></dd></dl>\n").c_str());
  server->sendContent_P("        </div></div>\n");

  // Save Command form
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <h3>Save this command</h3>\n");
  server->sendContent_P("          <form method='POST' action='/savecommand'>\n");
  server->sendContent_P("            <div class='form-group'>\n");
  server->sendContent_P("              <label for='name'>Command Name:</label>\n");
  server->sendContent_P("              <input type='text' class='form-control' id='name' name='name' placeholder='Enter command name' required>\n");
  server->sendContent_P("            </div>\n");
  server->sendContent_P(("            <input type='hidden' name='data' value='" + String(selCode.data) + "'>\n").c_str());
  server->sendContent_P(("            <input type='hidden' name='encoding' value='" + String(selCode.encoding) + "'>\n").c_str());
  server->sendContent_P(("            <input type='hidden' name='length' value='" + String(selCode.bits) + "'>\n").c_str());
  server->sendContent_P(("            <input type='hidden' name='address' value='" + String(selCode.address) + "'>\n").c_str());
  server->sendContent_P(("            <input type='hidden' name='raw' value='" + String(selCode.raw) + "'>\n").c_str());
  server->sendContent_P("            <button type='submit' class='btn btn-primary'>Save Command</button>\n");
  server->sendContent_P("            <a href='/commands' class='btn btn-default'>Back to Commands</a>\n");
  server->sendContent_P("          </form>\n");
  server->sendContent_P("        </div></div>\n");
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <div class='alert alert-warning'>Don't forget to add your passcode to the URLs below if you set one</div>\n");
  server->sendContent_P("      </div></div>\n");
  if (String(selCode.encoding) == "UNKNOWN") {
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P("            <li>Hostname <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + String(host_name) + ".local:" + String(port) + "/json?plain=[{data:[" + String(selCode.raw) + "],type:'raw',khz:38}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>Local IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + WiFi.localIP().toString() + ":" + String(port) + "/json?plain=[{data:[" + String(selCode.raw) + "],type:'raw',khz:38}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>External IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + externalIP() + ":" + String(port) + "/json?plain=[{data:[" + String(selCode.raw) + "],type:'raw',khz:38}]</pre></li></ul>\n").c_str());
  } else if (String(selCode.encoding) == "PANASONIC" || String(selCode.encoding) == "NEC") {
  //} else if (strtoul(selCode.address, 0, 0) > 0) {
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P("            <li>Hostname <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + String(host_name) + ".local:" + String(port) + "/msg?code=" + String(selCode.data) + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "&address=" + String(selCode.address) + "</pre></li>\n").c_str());
  server->sendContent_P("            <li>Local IP <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + WiFi.localIP().toString() + ":" + String(port) + "/msg?code=" + String(selCode.data) + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "&address=" + String(selCode.address) + "</pre></li>\n").c_str());
  server->sendContent_P("            <li>External IP <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + externalIP() + ":" + String(port) + "/msg?code=" + selCode.data + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "&address=" + String(selCode.address) + "</pre></li></ul>\n").c_str());
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P("            <li>Hostname <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + String(host_name) + ".local:" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + ",address:'" + String(selCode.address) + "'}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>Local IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + WiFi.localIP().toString() + ":" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + ",address:'" + String(selCode.address) + "'}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>External IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + externalIP() + ":" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + ",address:'" + String(selCode.address) + "'}]</pre></li></ul>\n").c_str());
  } else {
  server->sendContent_P("      <div class='row'>\n");
  server->sendContent_P("        <div class='col-md-12'>\n");
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P("            <li>Hostname <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + String(host_name) + ".local:" + String(port) + "/msg?code=" + String(selCode.data) + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "</pre></li>\n").c_str());
  server->sendContent_P("            <li>Local IP <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + WiFi.localIP().toString() + ":" + String(port) + "/msg?code=" + String(selCode.data) + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "</pre></li>\n").c_str());
  server->sendContent_P("            <li>External IP <span class='label label-default'>MSG</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + externalIP() + ":" + String(port) + "/msg?code=" + selCode.data + ":" + String(selCode.encoding) + ":" + String(selCode.bits) + "</pre></li></ul>\n").c_str());
  server->sendContent_P("          <ul class='list-unstyled'>\n");
  server->sendContent_P("            <li>Hostname <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + String(host_name) + ".local:" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + "}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>Local IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + WiFi.localIP().toString() + ":" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + "}]</pre></li>\n").c_str());
  server->sendContent_P("            <li>External IP <span class='label label-default'>JSON</span></li>\n");
  server->sendContent_P(("            <li><pre>http://" + externalIP() + ":" + String(port) + "/json?plain=[{data:'" + String(selCode.data) + "',type:'" + String(selCode.encoding) + "',length:" + String(selCode.bits) + "}]</pre></li></ul>\n").c_str());
  }
  server->sendContent_P("        </div>\n");
  server->sendContent_P("     </div>\n");
  sendFooter();
}


//+=============================================================================
// Send command to local roku
//
int rokuCommand(String ip, String data, int repeat, int rdelay) {
  String url = "http://" + ip + ":8060/" + data;

  int output = 0;
  bool retry = true;

  for (int r = 0; r < repeat; r++) {
    http.begin(client, url);
    Serial.println(url);
    Serial.println("Sending roku command");
  
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
    copyCode(last_send_4, last_send_5);
    copyCode(last_send_3, last_send_4);
    copyCode(last_send_2, last_send_3);
#endif
    copyCode(last_send, last_send_2);
  
    strncpy(last_send.data, data.c_str(), 40);
    last_send.bits = 1;
    strncpy(last_send.encoding, "roku", 14);
    strncpy(last_send.address, ip.c_str(), 20);
    last_send.timestamp = now();
    last_send.valid = true;
  
    output = http.POST("");
    if (output < 0 && retry) {
      r--;
      retry = false;
    } else {
      retry = true;
    }
    Serial.println(output);
    http.end();
    delay(100);

    if (r + 1 < repeat) delay(rdelay);
  }
  return output;
}

//+=============================================================================
// Split string by character
//
String getValue(String data, char separator, int index) {
  int found = 0;
  int strIndex[] = {0, -1};
  int maxIndex = data.length() - 1;

  for (int i = 0; i <= maxIndex && found <= index; i++) {
    if (data.charAt(i) == separator || i == maxIndex) {
      found++;
      strIndex[0] = strIndex[1] + 1;
      strIndex[1] = (i == maxIndex) ? i + 1 : i;
    }
  }

  return found > index ? data.substring(strIndex[0], strIndex[1]) : "";
}


//+=============================================================================
// Return which IRsend object to act on
//
IRsend pickIRsend (int out) {
  switch (out) {
    case 1: return irsend1;
    case 2: return irsend2;
    case 3: return irsend3;
    default: return irsend1;
  }
}


//+=============================================================================
// Display encoding type
//
String encoding(decode_results *results) {
  return typeToString(results->decode_type);
}

//+=============================================================================
// Code to string
//
void fullCode (decode_results *results)
{
  Serial.print("One line: ");
  serialPrintUint64(results->value, 16);
  Serial.print(":");
  Serial.print(encoding(results));
  Serial.print(":");
  Serial.print(results->bits, DEC);
  if (results->repeat) Serial.print(" (Repeat)");
  Serial.println("");
  if (results->overflow)
    Serial.println("WARNING: IR code too long. "
                   "Edit IRController.ino and increase captureBufSize");
}

//+=============================================================================
// Code to JsonObject
//
void cvrtCode(Code& codeData, decode_results *results) {
  strncpy(codeData.data, uint64ToString(results->value, 16).c_str(), 40);
  strncpy(codeData.encoding, encoding(results).c_str(), 14);
  codeData.bits = results->bits;
  String r = "";
      for (uint16_t i = 1; i < results->rawlen; i++) {
      r += results->rawbuf[i] * kRawTick;
      if (i < results->rawlen - 1)
        r += ",";                           // ',' not needed on last one
      //if (!(i & 1)) r += " ";
    }
  codeData.raw = r;
  if (results->decode_type != UNKNOWN) {
    strncpy(codeData.address, ("0x" + String(results->address, HEX)).c_str(), 20);
    strncpy(codeData.command, ("0x" + String(results->command, HEX)).c_str(), 40);
  } else {
    strncpy(codeData.address, "0x0", 20);
    strncpy(codeData.command, "0x0", 40);
  }
}

//+=============================================================================
// Dump out the decode_results structure.
//
void dumpInfo(decode_results *results) {
  if (results->overflow)
    Serial.println("WARNING: IR code too long. "
                   "Edit IRrecv.h and increase RAWBUF");

  // Show Encoding standard
  Serial.print("Encoding  : ");
  Serial.print(encoding(results));
  Serial.println("");

  // Show Code & length
  Serial.print("Code      : ");
  serialPrintUint64(results->value, 16);
  Serial.print(" (");
  Serial.print(results->bits, DEC);
  Serial.println(" bits)");
}


//+=============================================================================
// Dump out the decode_results structure.
//
void dumpRaw(decode_results *results) {
  // Print Raw data
  Serial.print("Timing[");
  Serial.print(results->rawlen - 1, DEC);
  Serial.println("]: ");

  for (uint16_t i = 1;  i < results->rawlen;  i++) {
    if (i % 100 == 0)
      yield();  // Preemptive yield every 100th entry to feed the WDT.
    uint32_t x = results->rawbuf[i] * kRawTick;
    if (!(i & 1)) {  // even
      Serial.print("-");
      if (x < 1000) Serial.print(" ");
      if (x < 100) Serial.print(" ");
      Serial.print(x, DEC);
    } else {  // odd
      Serial.print("     ");
      Serial.print("+");
      if (x < 1000) Serial.print(" ");
      if (x < 100) Serial.print(" ");
      Serial.print(x, DEC);
      if (i < results->rawlen - 1)
        Serial.print(", ");  // ',' not needed for last one
    }
    if (!(i % 8)) Serial.println("");
  }
  Serial.println("");  // Newline
}


//+=============================================================================
// Dump out the decode_results structure.
//
void dumpCode(decode_results *results) {
  // Start declaration
  Serial.print("uint16_t  ");              // variable type
  Serial.print("rawData[");                // array name
  Serial.print(results->rawlen - 1, DEC);  // array size
  Serial.print("] = {");                   // Start declaration

  // Dump data
  for (uint16_t i = 1; i < results->rawlen; i++) {
    Serial.print(results->rawbuf[i] * kRawTick, DEC);
    if (i < results->rawlen - 1)
      Serial.print(",");  // ',' not needed on last one
    if (!(i & 1)) Serial.print(" ");
  }

  // End declaration
  Serial.print("};");  //

  // Comment
  Serial.print("  // ");
  Serial.print(encoding(results));
  Serial.print(" ");
  serialPrintUint64(results->value, 16);

  // Newline
  Serial.println("");

  // Now dump "known" codes
  if (results->decode_type != UNKNOWN) {
    // Some protocols have an address &/or command.
    // NOTE: It will ignore the atypical case when a message has been decoded
    // but the address & the command are both 0.
    if (results->address > 0 || results->command > 0) {
      Serial.print("uint32_t  address = 0x");
      Serial.print(results->address, HEX);
      Serial.println(";");
      Serial.print("uint32_t  command = 0x");
      Serial.print(results->command, HEX);
      Serial.println(";");
    }

    // All protocols have data
    Serial.print("uint64_t  data = 0x");
    serialPrintUint64(results->value, 16);
    Serial.println(";");
  }
}


//+=============================================================================
// Binary value to hex
//
String bin2hex(const uint8_t* bin, const int length) {
  String hex = "";

  for (int i = 0; i < length; i++) {
    if (bin[i] < 16) {
      hex += "0";
    }
    hex += String(bin[i], HEX);
  }

  return hex;
}


//+=============================================================================
// Send IR codes to variety of sources
//
void irblast(String type, String dataStr, unsigned int len, int rdelay, int pulse, int pdelay, int repeat, long address, IRsend irsend) {
  Serial.println("Blasting off");
  type.toLowerCase();
  decode_type_t type_t = strToDecodeType(type.c_str());
  uint64_t data = strtoull(("0x" + dataStr).c_str(), 0, 0);
  holdReceive = true;
  Serial.println("Blocking incoming IR signals");
  // Repeat Loop
  for (int r = 0; r < repeat; r++) {
    serialPrintUint64(data, HEX);
    Serial.print(":");
    Serial.print(type);
    Serial.print(":");
    Serial.println(len);

    switch (type_t)
    {
    case RC5:
    case RC5X:
      irsend.sendRC5(_rc5toggle ? data: irsend.toggleRC5(data), len, pulse);
      break;
    case RC6:
      irsend.sendRC6(_rc6toggle ? data: irsend.toggleRC6(data, len), len, pulse);
      break;
    case UNKNOWN:
      if (type == "roomba") {
        roomba_send(atoi(dataStr.c_str()), pulse, pdelay, irsend);
      }
      break;
    default:
      irsend.send(type_t, data, len, pulse);
      break;
    }
    if (r + 1 < repeat) delay(rdelay);

    if (toggleRC) {
      if (type == "rc5") { _rc5toggle = !_rc5toggle; }
      if (type == "rc6") { _rc6toggle = !_rc6toggle; }
    }
  }

  Serial.println("Transmission complete");

#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  copyCode(last_send_4, last_send_5);
  copyCode(last_send_3, last_send_4);
  copyCode(last_send_2, last_send_3);
#endif
  copyCode(last_send, last_send_2);

  strncpy(last_send.data, dataStr.c_str(), 40);
  last_send.bits = len;
  strncpy(last_send.encoding, type.c_str(), 14);
  strncpy(last_send.address, ("0x" + String(address, HEX)).c_str(), 20);
  last_send.timestamp = now();
  last_send.valid = true;

  // Check for on_transmit triggers - match using normalized string format (data:encoding:bits)
  // This is more reliable than converting to uint64_t and avoids case/format issues
  String transmittedData = dataStr;
  String transmittedEncoding = type;
  transmittedData.toUpperCase();
  transmittedEncoding.toUpperCase();
  String transmittedNormalized = transmittedData + ":" + transmittedEncoding + ":" + String(len);
  
  DynamicJsonDocument cmdDocs(4096);
  if (LittleFS.exists("/commands.json")) {
    File cf = LittleFS.open("/commands.json", "r");
    if (cf) {
      DeserializationError cerr = deserializeJson(cmdDocs, cf);
      cf.close();
      if (!cerr && cmdDocs.is<JsonArray>()) {
        JsonArray carr = cmdDocs.as<JsonArray>();
        for (size_t k = 0; k < carr.size(); k++) {
          JsonObject cmd = carr[k];
          String cmdData = cmd["data"] | "";
          String cmdEncoding = cmd["encoding"] | "";
          int cmdLength = cmd["length"] | 0;
          
          // Create normalized string for comparison (uppercase for case-insensitive comparison)
          String cmdDataUpper = cmdData;
          String cmdEncodingUpper = cmdEncoding;
          cmdDataUpper.toUpperCase();
          cmdEncodingUpper.toUpperCase();
          String cmdNormalized = cmdDataUpper + ":" + cmdEncodingUpper + ":" + String(cmdLength);
          
          // Match using normalized string format (case-insensitive)
          if (transmittedNormalized == cmdNormalized) {
            Serial.println(String("on_transmit trigger: matched command index ") + String(k) + " (" + cmdNormalized + ")");
            checkSequenceTriggers("on_transmit", k);
            break;
          }
        }
      }
    }
  }

  resetReceive();
}

void pronto(JsonArray &pronto, int rdelay, int pulse, int pdelay, int repeat, IRsend irsend) {
  Serial.println("Pronto transmit");
  holdReceive = true;
  Serial.println("Blocking incoming IR signals");
  int psize = pronto.size();
  // Repeat Loop
  for (int r = 0; r < repeat; r++) {
    // Pulse Loop - repeat the signal pulse times
    for (int p = 0; p < pulse; p++) {
      Serial.println("Sending pronto code");
      uint16_t output[psize];
      for (int d = 0; d < psize; d++) {
        String phexp = pronto[d];
        output[d] = strtoul(phexp.c_str(), 0, 0);
      }
      irsend.sendPronto(output, psize, 1); // Use 1 for library pulse parameter, we handle repetition ourselves
      if (p + 1 < pulse) delay(pdelay); // Delay between pulses
    }
    if (r + 1 < repeat) delay(rdelay);
  }
  Serial.println("Transmission complete");

#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  copyCode(last_send_4, last_send_5);
  copyCode(last_send_3, last_send_4);
  copyCode(last_send_2, last_send_3);
#endif
  copyCode(last_send, last_send_2);

  strncpy(last_send.data, "", 40);
  last_send.bits = psize;
  strncpy(last_send.encoding, "PRONTO", 14);
  strncpy(last_send.address, "0x0", 20);
  last_send.timestamp = now();
  last_send.valid = true;

  resetReceive();
}

void rawblast(JsonArray &raw, int khz, int rdelay, int pulse, int pdelay, int repeat, IRsend irsend,int duty) {
  Serial.println("Raw transmit");
  holdReceive = true;
  Serial.println("Blocking incoming IR signals");
  // Repeat Loop
  for (int r = 0; r < repeat; r++) {
    // Pulse Loop - repeat the signal pulse times
    for (int p = 0; p < pulse; p++) {
      Serial.println("Sending code");
      irsend.enableIROut(khz,duty);
      for (unsigned int i = 0; i < raw.size(); i++) {
        int val = raw[i];
        if (i & 1) irsend.space(std::max(0, val));
        else       irsend.mark(val);
      }
      irsend.space(0);
      if (p + 1 < pulse) delay(pdelay); // Delay between pulses
    }
    if (r + 1 < repeat) delay(rdelay);
  }

  Serial.println("Transmission complete");

#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)
  copyCode(last_send_4, last_send_5);
  copyCode(last_send_3, last_send_4);
  copyCode(last_send_2, last_send_3);
#endif
  copyCode(last_send, last_send_2);

  strncpy(last_send.data, "", 40);
  last_send.bits = raw.size();
  strncpy(last_send.encoding, "RAW", 14);
  strncpy(last_send.address, "0x0", 20);
  last_send.timestamp = now();
  last_send.valid = true;

  resetReceive();
}


void roomba_send(int code, int pulse, int pdelay, IRsend irsend)
{
  Serial.print("Sending Roomba code ");
  Serial.println(code);
  holdReceive = true;
  Serial.println("Blocking incoming IR signals");

  int length = 8;
  uint16_t raw[length * 2];
  unsigned int one_pulse = 3000;
  unsigned int one_break = 1000;
  unsigned int zero_pulse = one_break;
  unsigned int zero_break = one_pulse;
  uint16_t len = 15;
  uint16_t hz = 38;

  int arrayposition = 0;
  for (int counter = length - 1; counter >= 0; --counter) {
    if (code & (1 << counter)) {
      raw[arrayposition] = one_pulse;
      raw[arrayposition + 1] = one_break;
    }
    else {
      raw[arrayposition] = zero_pulse;
      raw[arrayposition + 1] = zero_break;
    }
    arrayposition = arrayposition + 2;
  }

  // Pulse Loop - repeat the command pulse times
  for (int p = 0; p < pulse; p++) {
    irsend.sendRaw(raw, len, hz);
    if (p + 1 < pulse) delay(pdelay); // Delay between pulses
  }
  resetReceive();
}

void copyCode (Code& c1, Code& c2) {
  strncpy(c2.data, c1.data, 40);
  strncpy(c2.encoding, c1.encoding, 14);
  //strncpy(c2.timestamp, c1.timestamp, 40);
  strncpy(c2.address, c1.address, 20);
  strncpy(c2.command, c1.command, 40);
  c2.bits = c1.bits;
  c2.raw = c1.raw;
  c2.timestamp = c1.timestamp;
  c2.valid = c1.valid;
}

void loop() {
  // Serial.println(ESP.getFreeHeap());
#if enabledMQTT == 1
  if (mqtt_enabled()) {
    if (!mqtt_client || !mqtt_client->connected()) {
      long now = millis();
      if (now - mqtt_lastReconnectAttempt > 5000) {
        mqtt_lastReconnectAttempt = now;
        // Attempt to reconnect
        if (mqtt_connect()) {
          mqtt_lastReconnectAttempt = 0;
        }
      }
    } else {
      // Client connected
      mqtt_client->loop();
      if (digitalRead(pinp1) != lastState) {
        Serial.println("State updated");
        readState();
        lastState = digitalRead(pinp1);
        publishState();
      }
    }
  }
#else
  ArduinoOTA.handle();
#endif
  server->handleClient();
  
  // Process running sequences (non-blocking)
  processSequences();
  
  // Check time-based triggers (time_of_day and periodical)
  static unsigned long lastTriggerCheck = 0;
  unsigned long currentMillis = millis();
  if (currentMillis - lastTriggerCheck > 1000) { // Check every second
    lastTriggerCheck = currentMillis;
    
    if (!LittleFS.begin() || !LittleFS.exists("/sequences.json")) {
      // Skip trigger check if file system not available
    } else {
      DynamicJsonDocument docs(8192);
      File f = LittleFS.open("/sequences.json", "r");
      if (f) {
        DeserializationError err = deserializeJson(docs, f);
        f.close();
        if (!err && docs.is<JsonArray>()) {
          JsonArray arr = docs.as<JsonArray>();
          for (size_t i = 0; i < arr.size(); i++) {
            JsonObject seq = arr[i];
            String trigger = seq["trigger"] | "";
            
            // Check periodical triggers
            if (trigger == "periodical") {
              int period = seq["trigger_period"] | 0;
              if (period > 0) {
                // Find or create sequence state for tracking periodic triggers
                bool found = false;
                SequenceState* trackingState = nullptr;
                for (size_t j = 0; j < sequenceStates.size(); j++) {
                  if (sequenceStates[j].sequenceIndex == static_cast<int>(i) && 
                      sequenceStates[j].state == "waiting") {
                    // Found waiting state used for tracking
                    trackingState = &sequenceStates[j];
                    found = true;
                    break;
                  }
                }
                if (!found) {
                  // First time, create waiting state for tracking
                  SequenceState state;
                  state.sequenceIndex = i;
                  state.lastPeriodicTrigger = currentMillis;
                  state.state = "waiting";
                  sequenceStates.push_back(state);
                  trackingState = &sequenceStates[sequenceStates.size() - 1];
                }
                
                // Check if it's time to trigger
                if (trackingState && currentMillis - trackingState->lastPeriodicTrigger >= (unsigned long)(period * 1000)) {
                  trackingState->lastPeriodicTrigger = currentMillis;
                  startSequence(i); // This will create a separate running state
                }
              }
            }
            
            // Check time_of_day triggers
            if (trigger == "time_of_day" && getTime) {
              String triggerTime = seq["trigger_time"] | "";
              if (triggerTime.length() >= 5) { // Format: "HH:MM"
                int triggerHour = triggerTime.substring(0, 2).toInt();
                int triggerMinute = triggerTime.substring(3, 5).toInt();
                time_t currentTime = ::now(); // Use :: to explicitly call TimeLib function
                if (currentTime > 0) { // Only if time is valid
                  int currentHour = ::hour(currentTime); // Use :: to explicitly call TimeLib function
                  int currentMinute = ::minute(currentTime); // Use :: to explicitly call TimeLib function
                  
                  // Check if it's the right time (within 1 minute window)
                  if (currentHour == triggerHour && currentMinute == triggerMinute) {
                    // Check if we already triggered in this minute
                    bool alreadyTriggered = false;
                    for (size_t j = 0; j < sequenceStates.size(); j++) {
                      if (sequenceStates[j].sequenceIndex == static_cast<int>(i) &&
                          sequenceStates[j].startupTriggered) {
                        // Check if last trigger was in the same minute
                        time_t lastTriggerTime = (time_t)(sequenceStates[j].lastPeriodicTrigger);
                        if (lastTriggerTime > 0 && 
                            ::hour(lastTriggerTime) == currentHour &&
                            ::minute(lastTriggerTime) == currentMinute &&
                            ::day(currentTime) == ::day(lastTriggerTime) &&
                            ::month(currentTime) == ::month(lastTriggerTime) &&
                            ::year(currentTime) == ::year(lastTriggerTime)) {
                          alreadyTriggered = true;
                        } else {
                          sequenceStates[j].startupTriggered = false;
                        }
                        break;
                      }
                    }
                    if (!alreadyTriggered) {
                      startSequence(i);
                      // Mark as triggered
                      bool found = false;
                      for (size_t j = 0; j < sequenceStates.size(); j++) {
                        if (sequenceStates[j].sequenceIndex == static_cast<int>(i)) {
                          sequenceStates[j].startupTriggered = true;
                          sequenceStates[j].lastPeriodicTrigger = (unsigned long)currentTime;
                          found = true;
                          break;
                        }
                      }
                      if (!found) {
                        // Create waiting state for tracking
                        SequenceState state;
                        state.sequenceIndex = i;
                        state.startupTriggered = true;
                        state.lastPeriodicTrigger = (unsigned long)currentTime;
                        state.state = "waiting";
                        sequenceStates.push_back(state);
                      }
                    }
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  
  decode_results  results;                                        // Somewhere to store the results

  if (irrecv.decode(&results) && !holdReceive) {                  // Grab an IR code
    Serial.println("Signal received:");
    fullCode(&results);                                           // Print the singleline value
    dumpCode(&results);                                           // Output the results as source code
#if enabledMQTT == 0 || (enabledMQTT == 1 && disableTLS == 1)                                              // Save memory by only caching the last 2 commands in MQTT mode
    copyCode(last_recv_4, last_recv_5);                           // Pass
    copyCode(last_recv_3, last_recv_4);                           // Pass
    copyCode(last_recv_2, last_recv_3);                           // Pass
#endif
    copyCode(last_recv, last_recv_2);                             // Pass
    cvrtCode(last_recv, &results);                                // Store the results
    last_recv.timestamp = ::now();                                  // Set the new update time (use :: to call TimeLib function)
    last_recv.valid = true;
    
    // Check for on_receive triggers - match using normalized string format (data:encoding:bits)
    // This is more reliable than converting to uint64_t and avoids case/format issues
    // Create normalized string for received code (uppercase for case-insensitive comparison)
    String receivedData = String(last_recv.data);
    String receivedEncoding = String(last_recv.encoding);
    receivedData.toUpperCase();
    receivedEncoding.toUpperCase();
    String receivedNormalized = receivedData + ":" + receivedEncoding + ":" + String(last_recv.bits);
    
    DynamicJsonDocument cmdDocs(4096);
    if (LittleFS.exists("/commands.json")) {
      File cf = LittleFS.open("/commands.json", "r");
      if (cf) {
        DeserializationError cerr = deserializeJson(cmdDocs, cf);
        cf.close();
        if (!cerr && cmdDocs.is<JsonArray>()) {
          JsonArray carr = cmdDocs.as<JsonArray>();
          for (size_t k = 0; k < carr.size(); k++) {
            JsonObject cmd = carr[k];
            String cmdData = cmd["data"] | "";
            String cmdEncoding = cmd["encoding"] | "";
            int cmdLength = cmd["length"] | 0;
            
            // Create normalized string for comparison (uppercase for case-insensitive comparison)
            String cmdDataUpper = cmdData;
            String cmdEncodingUpper = cmdEncoding;
            cmdDataUpper.toUpperCase();
            cmdEncodingUpper.toUpperCase();
            String cmdNormalized = cmdDataUpper + ":" + cmdEncodingUpper + ":" + String(cmdLength);
            
            // Match using normalized string format (case-insensitive)
            if (receivedNormalized == cmdNormalized) {
              Serial.println(String("on_receive trigger: matched command index ") + String(k) + " (" + cmdNormalized + ")");
              checkSequenceTriggers("on_receive", k);
              break;
            }
          }
        }
      }
    }
    
    Serial.println("");                                           // Blank line between entries
    irrecv.resume();                                              // Prepare for the next value
    digitalWrite(ledpin, LOW);                                    // Turn on the LED for 0.5 seconds
    ticker.attach(0.5, disableLed);
  }

  delay(200);
}
