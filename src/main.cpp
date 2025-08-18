#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEClient.h>
#include <BLEScan.h>
#include <TFT_eSPI.h>  // Include TFT library
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "FS.h"
#include "SD.h"
#include "SPI.h"

// Create TFT instance
TFT_eSPI tft = TFT_eSPI();

// Web server instance
AsyncWebServer server(80);

// WiFi credentials - modify these for your network
const char* ssid = "Your_WiFi_Name";
const char* password = "Your_WiFi_Password";

// SD card CS pin (adjust based on your wiring)
#define SD_CS_PIN 5

// Define colors
#define TFT_BACKGROUND TFT_BLACK
#define TFT_TEXT       TFT_WHITE
#define TFT_VALUE      TFT_CYAN
#define TFT_RPM        TFT_GREEN
#define TFT_SPEED      TFT_YELLOW
#define TFT_MAF        TFT_MAGENTA
#define TFT_MPG        TFT_ORANGE

// Conversion macro for KPH to MPH
#define KPH_TO_MPH(x) ((float)(x) * 0.621371f)

// Forward declarations of functions to fix compile errors
void updateSimulatedValues();
void displayFormattedData();
void displayTFTData();
void displayFullModeData(float lastRpm, float lastSpeed, float lastMaf, float lastMpg, float lastBatteryVoltage, int lastGear);
void displayMpgModeData(float lastMpg, float lastSpeed);
void displaySpeedModeData(float lastSpeed, float lastRpm);
void runSimulationPattern();
void updateSimulatedValuesBasedOnPhase();
float calculateMPG(float mafGramsPerSecond, float speedKmh);
int estimateGear(float rpm, float speedKmh);
void requestBatteryVoltage();
void initializeSDCard();
void logDataToSD();
void setupWebServer();
void initializeWiFi();
void updateGearEfficiency();
void initializeEfficiencyData();
void saveEfficiencyToSD();
void loadEfficiencyFromSD();
float getBestMPGForGear(int gear);
int getBestSpeedForGear(int gear);

// Display initialization flag
static bool firstDisplay = true;   // Flag to indicate first display refresh

// Simulation mode settings
static bool simulationMode = false;   // Toggle simulation mode on/off
static bool speedSimulated = false;   // If true, speed will be simulated
static bool mafSimulated = false;     // If true, MAF will be simulated
static bool rpmSimulated = false;     // If true, RPM will be simulated
static float simSpeed = 0;            // Simulated speed value
static float simMAF = 0;              // Simulated MAF value
static float simRPM = 0;              // Simulated RPM value
static unsigned long lastSimUpdate = 0;
static int simScenario = 1;           // 1: City, 2: Highway, 3: Aggressive, 4: Mountain, 5: Custom

// Custom scenario variables
static float customAccelRate = 0.5;   // Acceleration rate for custom scenario (0.1 to 2.0)
static int customMaxSpeed = 80;       // Maximum speed for custom scenario (km/h)
static float customEfficiency = 1.0;  // Efficiency factor for custom scenario (affects MPG calculation)

// Simulation pattern variables
static int simPhase = 0;              // Current phase in the simulation pattern
static unsigned long phaseStartTime = 0;  // When the current phase started
static int phaseDuration = 0;         // Duration of current phase in ms

// Replace with your ELM327’s advertised name or known MAC
static const char* TARGET_NAME = "VEEPEAK";

// Update to match the discovered service UUID
static BLEUUID serviceUUID("0000fff0-0000-1000-8000-00805f9b34fb");  
static BLEUUID txCharUUID ("0000fff2-0000-1000-8000-00805f9b34fb");  // Typical write characteristic
static BLEUUID rxCharUUID ("0000fff1-0000-1000-8000-00805f9b34fb");  // Typical notify characteristic

static bool doConnect  = false;
static bool connected  = false;
static BLEAddress serverAddress("");
static BLERemoteCharacteristic* pTxChar = nullptr;
static BLERemoteCharacteristic* pRxChar = nullptr;
static bool protocolFound = false;
static bool pidsRequested = false;
static unsigned long supportedPIDs = 0; // Bitmap of supported PIDs 01-20

static float currentMAF = 0;    // Mass Air Flow in g/s
static float currentSpeed = 0;  // Vehicle Speed in km/h
static float currentRPM = 0;    // Engine RPM
static float currentBatteryVoltage = 0; // Battery voltage in volts
static int currentGear = 0;     // Estimated gear (0 = neutral/unknown, 1-5 = gears)
static unsigned long lastMPGCalc = 0;
static float currentMPG = 0;    // Miles Per Gallon

// Data logging variables
static bool sdCardReady = false;
static unsigned long lastDataLog = 0;
static int tripId = 0;

// Gear efficiency tracking
struct GearEfficiencyData {
    float totalMPG;
    int sampleCount;
    float bestMPG;
    float worstMPG;
    int bestSpeed;    // Speed at which best MPG was achieved
    int worstSpeed;   // Speed at which worst MPG was achieved
};

// Track efficiency for each gear (0=neutral, 1-5=gears) and speed ranges (10mph increments)
static GearEfficiencyData gearEfficiency[6][10]; // 6 gears x 10 speed ranges (0-100mph in 10mph increments)
static unsigned long lastEfficiencyUpdate = 0;

static bool DEBUG = true;  // Set to false to reduce debug output
static int consecutiveStoppedResponses = 0;
static unsigned long lastSuccessfulResponse = 0;

static bool waitingForResponse = false;
static unsigned long lastCommandSent = 0;
static int currentPidIndex = 0;
static const uint8_t PID_LIST[] = {0x0C, 0x0D, 0x10}; // RPM, Speed, MAF
static const int PID_COUNT = 3;

// Add GPIO pin definition for a button to toggle simulation mode
#define SIMULATION_BUTTON_PIN 0    // GPIO0 is typically the BOOT button on most ESP32 boards

// Define potentiometer-related constants
#define POT_PIN 34  // Analog pin for the potentiometer (adjust as needed)
#define NUM_DISPLAY_MODES 3  // Number of display modes

// Display mode constants
#define MODE_FULL 0     // Show all data 
#define MODE_MPG 1      // Show MPG as main focus
#define MODE_SPEED 2    // Show Speed as main focus

// Current display mode
static int displayMode = MODE_FULL;

// For debouncing pot changes
static int lastPotReading = 0;
static unsigned long lastPotChange = 0;

class MyAdvertisedDeviceCallbacks: public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice advertisedDevice) override {
    if (advertisedDevice.haveName() && advertisedDevice.getName() == TARGET_NAME) {
      serverAddress = advertisedDevice.getAddress();
      doConnect     = true;
      BLEDevice::getScan()->stop();
      Serial.printf("Found %s @ %s\n", TARGET_NAME, serverAddress.toString().c_str());
    }
  }
};

// Forward declare decodeOBDResponse
void decodeOBDResponse(const String& response);

static void notifyCallback(
  BLERemoteCharacteristic* chr,
  uint8_t* data,
  size_t length,
  bool isNotify
) {
    static String rxBuffer = "";  // Buffer to collect fragmented responses
    String fragment;
    for (size_t i = 0; i < length; ++i) fragment += char(data[i]);
    Serial.print("ELM327 → ");
    Serial.println(fragment);
    
    // Add fragment to buffer
    rxBuffer += fragment;
    
    // Check if response is complete (ends with prompt '>')
    if (fragment.indexOf('>') >= 0) {
        // Process the complete response
        String completeResp = rxBuffer;
        
        // Check for successful protocol response
        if (!protocolFound && 
            (completeResp.indexOf("41 00") >= 0 ||  // Standard format response
            completeResp.indexOf("4100") >= 0 ||   // No spaces format
            (completeResp.indexOf("41") >= 0 && 
             completeResp.indexOf("00") >= 0 &&
             completeResp.indexOf("486B") >= 0))) { // ISO 9141-2 format with headers
            protocolFound = true;
            Serial.println("Protocol successfully identified!");
        }
        
        // Parse supported PIDs response (Mode 01 PID 00)
        // Only parse if this is an explicit response to a 0100 request
        if (!pidsRequested && (completeResp.indexOf("4100") >= 0 || 
            (completeResp.indexOf("41") >= 0 && completeResp.indexOf("00") >= 0))) {
            // Find data bytes after the mode and PID
            int modePos = completeResp.indexOf("41");
            if (modePos >= 0 && modePos + 8 <= completeResp.length()) {
                // Extract the 4 data bytes (32-bit value)
                String hexA, hexB, hexC, hexD;
                
                // Find position after "4100"
                int dataPos = modePos + 4;
                
                // Extract supported PIDs bytes (may need to skip headers)
                if (dataPos + 8 <= completeResp.length()) {
                    hexA = completeResp.substring(dataPos, dataPos+2);
                    hexB = completeResp.substring(dataPos+2, dataPos+4);
                    hexC = completeResp.substring(dataPos+4, dataPos+6);
                    hexD = completeResp.substring(dataPos+6, dataPos+8);
                    
                    // Convert hex strings to unsigned long
                    unsigned long a = strtoul(hexA.c_str(), NULL, 16);
                    unsigned long b = strtoul(hexB.c_str(), NULL, 16);
                    unsigned long c = strtoul(hexC.c_str(), NULL, 16);
                    unsigned long d = strtoul(hexD.c_str(), NULL, 16);
                    
                    supportedPIDs = (a << 24) | (b << 16) | (c << 8) | d;
                    
                    Serial.println("Supported PIDs detected:");
                    for (int i = 1; i <= 0x20; i++) {
                        if (supportedPIDs & (1UL << (32 - i))) {
                            Serial.printf("PID %02X is supported\n", i);
                        }
                    }
                    
                    pidsRequested = true;
                }
            }
        }
        
        // Check for battery voltage response (ATRV command)
        if (completeResp.indexOf("V") >= 0 && completeResp.indexOf(".") >= 0) {
            // Look for voltage pattern like "12.4V"
            int vPos = completeResp.indexOf("V");
            if (vPos > 2) {
                // Extract voltage value before the "V"
                String voltageStr = "";
                for (int i = vPos - 1; i >= 0; i--) {
                    char c = completeResp.charAt(i);
                    if (c == ' ' || c == '\r' || c == '\n') break;
                    voltageStr = c + voltageStr;
                }
                
                float voltage = voltageStr.toFloat();
                if (voltage > 8.0 && voltage < 18.0) { // Reasonable voltage range
                    currentBatteryVoltage = voltage;
                    if (DEBUG) {
                        Serial.print("Battery Voltage: ");
                        Serial.print(voltage, 1);
                        Serial.println("V");
                    }
                }
            }
        }
        
        // Check for initialization success
        if (completeResp.indexOf("BUS INIT: OK") >= 0) {
            Serial.println("Bus initialization successful");
        }
        
        // Check for errors
        if (completeResp.indexOf("ERROR") >= 0 || 
            completeResp.indexOf("UNABLE TO CONNECT") >= 0 ||
            completeResp.indexOf("BUS INIT: ...ERROR") >= 0) {
            protocolFound = false;
        }
        
        // Decode OBD responses if connected and protocol found
        if (connected && protocolFound) {
            decodeOBDResponse(completeResp);
        }
        
        // Reset buffer for next complete response
        rxBuffer = "";
        
        // Mark that we've received a complete response
        waitingForResponse = false;
    }
}

bool connectToServer() {
  Serial.println("Connecting to ELM327 …");
  BLEClient* client = BLEDevice::createClient();
  if (!client->connect(serverAddress)) {
    Serial.println("Connect failed");
    return false;
  }
  Serial.println("Connected");

  auto* service = client->getService(serviceUUID);
  if (!service) {
    Serial.println("No UART service");
    return false;
  }

  Serial.println("Found service, discovering characteristics...");
  
  std::map<std::string, BLERemoteCharacteristic*>* characteristics = service->getCharacteristics();
  if(characteristics != nullptr) {
    Serial.println("Available characteristics:");
    for(const auto& pair : *characteristics) {
      Serial.print("Characteristic UUID: ");
      Serial.println(pair.second->getUUID().toString().c_str());
    }
  }

  pTxChar = service->getCharacteristic(txCharUUID);
  pRxChar = service->getCharacteristic(rxCharUUID);
  
  if (!pTxChar || !pRxChar) {
    Serial.println("Missing TX/RX chars");
    if (!pTxChar) Serial.println("TX char not found");
    if (!pRxChar) Serial.println("RX char not found");
    return false;
  }

  if (pRxChar->canNotify()) {
    pRxChar->registerForNotify(notifyCallback);
  }

  connected = true;
  return true;
}

void sendCommand(const char* cmd, int delayMs = 250) {
    if (!connected || !pTxChar) return;
    Serial.print("Sending: ");
    Serial.println(cmd);
    pTxChar->writeValue(cmd);
    delay(delayMs);  // Give device time to respond
}

void initializeOBD() {
    protocolFound = false;
    
    // Reset and configure ELM327
    sendCommand("ATZ\r", 2000);      // Reset with longer delay
    sendCommand("ATI\r", 1000);      // Get device info
    sendCommand("ATE0\r");           // Echo off
    sendCommand("ATL0\r");           // Line feeds off
    sendCommand("ATS0\r");           // Spaces off
    sendCommand("ATH1\r");           // Headers ON
    sendCommand("ATST96\r");         // Set timeout to 6 seconds
    
    // Try ISO 9141-2 (Protocol 3) first - known to work with 1998 Tacoma
    Serial.println("Trying ISO 9141-2...");
    sendCommand("ATSP3\r", 1000);    // Set Protocol to ISO 9141-2
    sendCommand("ATAT1\r");          // Enable adaptive timing
    sendCommand("ATIB10\r");         // Set ISO Baud rate to 10400
    
    // Display current protocol
    sendCommand("ATDP\r", 1000);     // Display Protocol
    sendCommand("ATDPN\r", 1000);    // Display Protocol Number
    
    // Initialize communication
    Serial.println("Initializing ISO 9141-2 communication...");
    sendCommand("0100\r", 6000);     // Request supported PIDs with longer timeout
    
    // Wait for the response and check protocolFound flag
    delay(1000);  // Give time for response processing
    
    if (protocolFound) {
        Serial.println("ISO 9141-2 Protocol established!");
        // Configure final settings
        sendCommand("ATAT1\r");      // Keep adaptive timing
        sendCommand("ATRV\r", 1000); // Read voltage
        return;
    }
    
    Serial.println("Unable to establish communication. Please check:");
    Serial.println("1. Vehicle ignition is ON");
    Serial.println("2. OBD-II connector is firmly seated");
    Serial.println("3. Vehicle battery voltage is good");
}

void decodeOBDResponse(const String& response) {
    // Reset consecutive STOPPED counter if this isn't a STOPPED response
    if (response.indexOf("STOPPED") < 0) {
        consecutiveStoppedResponses = 0;
        lastSuccessfulResponse = millis();
    } else {
        consecutiveStoppedResponses++;
        if (DEBUG) {
            Serial.print("Consecutive STOPPED responses: ");
            Serial.println(consecutiveStoppedResponses);
        }
        // Skip further processing for STOPPED responses
        return;
    }
    
    // Skip if error or no response
    if (response.indexOf("ERROR") >= 0 || response.indexOf("NO DATA") >= 0 || response.length() < 6) return;
    
    // For ISO 9141-2 format with headers, we need to parse carefully
    if (DEBUG) {
        Serial.print("Processing response: ");
        Serial.println(response);
    }
    
    String data = "";
    if (response.indexOf("486B") >= 0 && response.indexOf("41") >= 0) {
        // Find the mode 41 response position
        int modePos = response.indexOf("41");
        if (modePos >= 0 && modePos + 2 < response.length()) {
            // Extract the PID (next 2 chars after 41)
            String pid = "";
            if (modePos + 4 <= response.length()) {
                pid = response.substring(modePos + 2, modePos + 4);
            }
            
            // Extract data bytes based on PID
            if (pid == "04") { // Engine Load
                if (modePos + 6 <= response.length()) {
                    String hex = response.substring(modePos + 4, modePos + 6);
                    int value = strtol(hex.c_str(), NULL, 16);
                    float load = (value * 100.0) / 255.0;
                    Serial.print("Engine Load: ");
                    Serial.print(load, 1);
                    Serial.println("%");
                }
            }
            else if (pid == "05") { // Coolant Temperature
                if (modePos + 6 <= response.length()) {
                    String hex = response.substring(modePos + 4, modePos + 6);
                    int value = strtol(hex.c_str(), NULL, 16);
                    int temp = value - 40;
                    Serial.print("Coolant Temp: ");
                    Serial.print(temp);
                    Serial.println("°C");
                }
            }
            else if (pid == "0C") { // Engine RPM
                if (modePos + 8 <= response.length()) {
                    String hexA = response.substring(modePos + 4, modePos + 6);
                    String hexB = response.substring(modePos + 6, modePos + 8);
                    int valueA = strtol(hexA.c_str(), NULL, 16);
                    int valueB = strtol(hexB.c_str(), NULL, 16);
                    float rpm = ((valueA * 256.0) + valueB) / 4.0;
                    Serial.print("Engine RPM: ");
                    Serial.print(rpm, 1);
                    Serial.println(" RPM");
                    currentRPM = rpm;  // Update global variable
                }
            }
            else if (pid == "0D") { // Vehicle Speed
                if (modePos + 6 <= response.length()) {
                    String hex = response.substring(modePos + 4, modePos + 6);
                    int value = strtol(hex.c_str(), NULL, 16);
                    float speedMph = KPH_TO_MPH(value);
                    Serial.print("Speed: ");
                    Serial.print(speedMph, 1);
                    Serial.println(" mph");
                    currentSpeed = value;  // Keep speed in km/h for internal calculations
                }
            }
            else if (pid == "0B") { // Intake Manifold Pressure
                if (modePos + 6 <= response.length()) {
                    String hex = response.substring(modePos + 4, modePos + 6);
                    int value = strtol(hex.c_str(), NULL, 16);
                    Serial.print("Intake Pressure: ");
                    Serial.print(value);
                    Serial.println(" kPa");
                }
            }
            else if (pid == "10") { // Mass Air Flow (MAF)
                if (modePos + 8 <= response.length()) {
                    String hexA = response.substring(modePos + 4, modePos + 6);
                    String hexB = response.substring(modePos + 6, modePos + 8);
                    int valueA = strtol(hexA.c_str(), NULL, 16);
                    int valueB = strtol(hexB.c_str(), NULL, 16);
                    float maf = ((valueA * 256.0) + valueB) / 100.0;
                    Serial.print("MAF: ");
                    Serial.print(maf, 2);
                    Serial.println(" g/s");
                    currentMAF = maf;  // Update global variable
                }
            }
        }
    }
}

float calculateMPG(float mafGramsPerSecond, float speedKmh) {
    // Skip calculation if we don't have valid data
    if (mafGramsPerSecond <= 0 || speedKmh <= 0) {
        return 0;
    }
    
    // Convert speed from km/h to miles/h
    float speedMph = KPH_TO_MPH(speedKmh);
    
    // Formula: MPG = (Speed in MPH * 7.718) / (MAF in g/s)
    // 7.718 is a constant derived from air-fuel ratio, fuel density, etc.
    float mpg = (speedMph * 7.718) / mafGramsPerSecond;
    
    // Apply some reasonable limits to filter out bad readings
    if (mpg < 0 || mpg > 100) {
        return 0; // Unreasonable value, return 0
    }
    
    return mpg;
}

// Estimate gear based on RPM and speed for manual transmission
// These ratios are approximate for a typical manual transmission
int estimateGear(float rpm, float speedKmh) {
    // Skip calculation if we don't have valid data
    if (rpm <= 500 || speedKmh < 1) {
        return 0; // Neutral or stopped
    }
    
    // Convert speed to mph for calculations
    float speedMph = KPH_TO_MPH(speedKmh);
    
    // Calculate RPM per MPH ratio
    float rpmPerMph = rpm / speedMph;
    
    // Typical gear ratios for manual transmission (RPM per MPH)
    // These values may need adjustment based on your specific vehicle
    // 1998 Toyota Tacoma 5-speed manual approximate ratios:
    if (rpmPerMph > 180) return 1;      // 1st gear: ~200+ RPM/MPH
    else if (rpmPerMph > 120) return 2; // 2nd gear: ~140 RPM/MPH  
    else if (rpmPerMph > 85) return 3;  // 3rd gear: ~100 RPM/MPH
    else if (rpmPerMph > 65) return 4;  // 4th gear: ~75 RPM/MPH
    else if (rpmPerMph > 45) return 5;  // 5th gear: ~55 RPM/MPH
    else return 0; // Probably coasting or error
}

// Request battery voltage from ELM327
void requestBatteryVoltage() {
    if (!connected || !pTxChar) return;
    
    // ATRV command gets the battery voltage
    sendCommand("ATRV\r", 500);
}

// Initialize SD card for data logging
void initializeSDCard() {
    Serial.println("Initializing SD card...");
    
    if (!SD.begin(SD_CS_PIN)) {
        Serial.println("SD card initialization failed!");
        sdCardReady = false;
        return;
    }
    
    Serial.println("SD card initialized successfully");
    sdCardReady = true;
    
    // Create data directory if it doesn't exist
    if (!SD.exists("/data")) {
        SD.mkdir("/data");
    }
    
    // Create or read trip ID
    File tripFile = SD.open("/data/tripid.txt");
    if (tripFile) {
        tripId = tripFile.parseInt();
        tripFile.close();
    } else {
        tripId = 1;
    }
    
    // Increment trip ID for this session
    tripId++;
    tripFile = SD.open("/data/tripid.txt", FILE_WRITE);
    if (tripFile) {
        tripFile.println(tripId);
        tripFile.close();
    }
    
    Serial.printf("Trip ID: %d\n", tripId);
}

// Log data to SD card
void logDataToSD() {
    if (!sdCardReady || millis() - lastDataLog < 1000) return; // Log every second
    
    char filename[50];
    sprintf(filename, "/data/trip_%d.csv", tripId);
    
    // Check if file exists to determine if we need a header
    bool fileExists = SD.exists(filename);
    
    File dataFile = SD.open(filename, FILE_APPEND);
    if (dataFile) {
        // Add header if this is a new file
        if (!fileExists) {
            dataFile.println("timestamp,speed_mph,rpm,maf_gs,mpg,battery_v,gear,temp_c");
        }
        
        // Log current data
        unsigned long timestamp = millis() / 1000; // Convert to seconds
        dataFile.printf("%lu,%.1f,%d,%.2f,%.1f,%.1f,%d,0\n",
            timestamp,
            KPH_TO_MPH(currentSpeed),
            (int)currentRPM,
            currentMAF,
            currentMPG,
            currentBatteryVoltage,
            currentGear
        );
        
        dataFile.close();
        lastDataLog = millis();
        
        if (DEBUG) {
            Serial.printf("Data logged to %s\n", filename);
        }
    } else {
        Serial.println("Error opening data file for writing");
    }
}

// Initialize WiFi connection
void initializeWiFi() {
    Serial.println("Connecting to WiFi...");
    WiFi.begin(ssid, password);
    
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        Serial.print(".");
        attempts++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("");
        Serial.println("WiFi connected!");
        Serial.print("IP address: ");
        Serial.println(WiFi.localIP());
        
        // Display IP on TFT briefly
        tft.fillScreen(TFT_BACKGROUND);
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(10, 10);
        tft.println("WiFi Connected!");
        tft.setCursor(10, 30);
        tft.print("IP: ");
        tft.println(WiFi.localIP());
        tft.setCursor(10, 50);
        tft.println("Dashboard: http://");
        tft.setCursor(10, 70);
        tft.print(WiFi.localIP());
        delay(3000);
        
        // Reset display flag to refresh main screen
        firstDisplay = true;
    } else {
        Serial.println("WiFi connection failed");
    }
}

// Setup web server endpoints
void setupWebServer() {
    // Serve main dashboard page
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
        String html = "<!DOCTYPE html><html><head><title>Tyler's Tacoma Dashboard</title>"
                     "<style>body{font-family:Arial;margin:0;padding:20px;background:#1a1a1a;color:#fff;}"
                     ".container{max-width:1200px;margin:0 auto;}.header{text-align:center;margin-bottom:30px;}"
                     ".stats-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:20px;}"
                     ".stat-card{background:#2a2a2a;padding:20px;border-radius:10px;text-align:center;}"
                     ".stat-value{font-size:2em;font-weight:bold;margin-bottom:5px;}.stat-label{font-size:0.9em;opacity:0.8;}"
                     ".speed{color:#FFD700;}.rpm{color:#00FF00;}.mpg{color:#FF8C00;}.maf{color:#FF00FF;}"
                     ".battery{color:#00FFFF;}.gear{color:#FFFF00;}"
                     ".refresh-btn{background:#007acc;color:white;border:none;padding:10px 20px;border-radius:5px;cursor:pointer;}"
                     "</style></head><body><div class='container'><div class='header'>"
                     "<h1>Tyler's Tacoma Dashboard</h1>"
                     "<div class='nav'><a href='/efficiency' style='color:#007acc;text-decoration:none;margin:0 15px;padding:8px 16px;border:1px solid #007acc;border-radius:5px;'>📊 Gear Efficiency</a></div>"
                     "<button class='refresh-btn' onclick='updateData()'>Refresh</button></div>"
                     "<div class='stats-grid'>"
                     "<div class='stat-card'><div class='stat-value speed' id='speed'>--</div><div class='stat-label'>Speed (mph)</div></div>"
                     "<div class='stat-card'><div class='stat-value rpm' id='rpm'>--</div><div class='stat-label'>RPM</div></div>"
                     "<div class='stat-card'><div class='stat-value mpg' id='mpg'>--</div><div class='stat-label'>MPG</div></div>"
                     "<div class='stat-card'><div class='stat-value maf' id='maf'>--</div><div class='stat-label'>MAF (g/s)</div></div>"
                     "<div class='stat-card'><div class='stat-value battery' id='battery'>--</div><div class='stat-label'>Battery (V)</div></div>"
                     "<div class='stat-card'><div class='stat-value gear' id='gear'>--</div><div class='stat-label'>Gear</div></div>"
                     "</div><div style='text-align:center;margin-top:20px;'><p>Last updated: <span id='lastUpdate'>--</span></p></div></div>"
                     "<script>function updateData(){fetch('/api/data').then(r=>r.json()).then(d=>{"
                     "document.getElementById('speed').textContent=d.speed.toFixed(1);"
                     "document.getElementById('rpm').textContent=Math.round(d.rpm);"
                     "document.getElementById('mpg').textContent=d.mpg.toFixed(1);"
                     "document.getElementById('maf').textContent=d.maf.toFixed(2);"
                     "document.getElementById('battery').textContent=d.battery.toFixed(1);"
                     "document.getElementById('gear').textContent=d.gear==0?'N/A':d.gear;"
                     "document.getElementById('lastUpdate').textContent=new Date().toLocaleTimeString();})}"
                     "setInterval(updateData,2000);updateData();</script></body></html>";
        request->send(200, "text/html", html);
    });
    
    // API endpoint for current data
    server.on("/api/data", HTTP_GET, [](AsyncWebServerRequest *request){
        JsonDocument doc;
        doc["speed"] = KPH_TO_MPH(currentSpeed);
        doc["rpm"] = currentRPM;
        doc["mpg"] = currentMPG;
        doc["maf"] = currentMAF;
        doc["battery"] = currentBatteryVoltage;
        doc["gear"] = currentGear;
        doc["timestamp"] = millis();
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });
    
    // API endpoint for gear efficiency data
    server.on("/api/efficiency", HTTP_GET, [](AsyncWebServerRequest *request){
        JsonDocument doc;
        JsonArray gears = doc["gears"].to<JsonArray>();
        
        for (int gear = 1; gear <= 5; gear++) {
            JsonObject gearObj = gears.add<JsonObject>();
            gearObj["gear"] = gear;
            gearObj["bestMPG"] = getBestMPGForGear(gear);
            gearObj["bestSpeed"] = getBestSpeedForGear(gear);
            
            JsonArray speedRanges = gearObj["speedRanges"].to<JsonArray>();
            for (int speedRange = 0; speedRange < 10; speedRange++) {
                GearEfficiencyData* data = &gearEfficiency[gear][speedRange];
                if (data->sampleCount > 0) {
                    JsonObject rangeObj = speedRanges.add<JsonObject>();
                    rangeObj["speedStart"] = speedRange * 10;
                    rangeObj["speedEnd"] = (speedRange + 1) * 10 - 1;
                    rangeObj["avgMPG"] = data->totalMPG / data->sampleCount;
                    rangeObj["bestMPG"] = data->bestMPG;
                    rangeObj["worstMPG"] = data->worstMPG;
                    rangeObj["bestSpeed"] = data->bestSpeed;
                    rangeObj["samples"] = data->sampleCount;
                }
            }
        }
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
    });
    
    // Gear efficiency analysis page
    server.on("/efficiency", HTTP_GET, [](AsyncWebServerRequest *request){
        String html = "<!DOCTYPE html><html><head><title>Gear Efficiency Analysis - Tyler's Tacoma</title>"
                     "<meta name='viewport' content='width=device-width, initial-scale=1'>"
                     "<style>body{font-family:Arial;margin:0;padding:20px;background:#1a1a1a;color:#fff;}"
                     ".container{max-width:1400px;margin:0 auto;}.header{text-align:center;margin-bottom:30px;}"
                     ".nav{text-align:center;margin-bottom:20px;}"
                     ".nav a{color:#007acc;text-decoration:none;margin:0 15px;padding:8px 16px;border:1px solid #007acc;border-radius:5px;}"
                     ".nav a:hover{background:#007acc;color:white;}"
                     ".gear-section{background:#2a2a2a;margin:20px 0;padding:20px;border-radius:10px;}"
                     ".gear-title{font-size:1.5em;color:#FFD700;margin-bottom:15px;text-align:center;}"
                     ".gear-summary{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:15px;margin-bottom:20px;}"
                     ".summary-card{background:#3a3a3a;padding:15px;border-radius:8px;text-align:center;}"
                     ".summary-value{font-size:1.3em;font-weight:bold;color:#00FF00;}"
                     ".summary-label{font-size:0.9em;opacity:0.8;}"
                     ".speed-table{width:100%;border-collapse:collapse;margin-top:10px;}"
                     ".speed-table th,.speed-table td{padding:8px;text-align:center;border:1px solid #555;}"
                     ".speed-table th{background:#555;color:#fff;}"
                     ".speed-table tr:nth-child(even){background:#333;}"
                     ".best-mpg{color:#00FF00;font-weight:bold;}"
                     ".worst-mpg{color:#FF6B6B;}"
                     ".no-data{color:#888;font-style:italic;}"
                     ".refresh-btn{background:#007acc;color:white;border:none;padding:10px 20px;border-radius:5px;cursor:pointer;margin:10px;}"
                     "</style></head><body><div class='container'><div class='header'>"
                     "<h1>⚙️ Gear Efficiency Analysis</h1>"
                     "<div class='nav'><a href='/'>← Dashboard</a><button class='refresh-btn' onclick='loadEfficiencyData()'>🔄 Refresh</button></div></div>"
                     "<div id='efficiencyData'>Loading efficiency data...</div></div>"
                     "<script>"
                     "function loadEfficiencyData(){"
                     "fetch('/api/efficiency').then(r=>r.json()).then(data=>{"
                     "let html='';"
                     "if(data.gears.length===0){html='<p class=\"no-data\">No efficiency data collected yet. Drive your Tacoma to start building the database!</p>';}"
                     "else{"
                     "data.gears.forEach(gear=>{"
                     "html+='<div class=\"gear-section\"><div class=\"gear-title\">Gear '+gear.gear+'</div>';"
                     "html+='<div class=\"gear-summary\">';"
                     "html+='<div class=\"summary-card\"><div class=\"summary-value\">'+(gear.bestMPG>0?gear.bestMPG.toFixed(1):'N/A')+'</div><div class=\"summary-label\">Best MPG</div></div>';"
                     "html+='<div class=\"summary-card\"><div class=\"summary-value\">'+(gear.bestSpeed>0?gear.bestSpeed+' mph':'N/A')+'</div><div class=\"summary-label\">Best Speed</div></div>';"
                     "html+='<div class=\"summary-card\"><div class=\"summary-value\">'+gear.speedRanges.length+'</div><div class=\"summary-label\">Speed Ranges</div></div>';"
                     "html+='</div>';"
                     "if(gear.speedRanges.length>0){"
                     "html+='<table class=\"speed-table\"><tr><th>Speed Range</th><th>Avg MPG</th><th>Best MPG</th><th>Worst MPG</th><th>Best Speed</th><th>Samples</th></tr>';"
                     "gear.speedRanges.forEach(range=>{"
                     "let bestClass=range.avgMPG===gear.bestMPG?' best-mpg':'';"
                     "html+='<tr><td>'+range.speedStart+'-'+range.speedEnd+' mph</td>';"
                     "html+='<td class=\"'+bestClass+'\">'+range.avgMPG.toFixed(1)+'</td>';"
                     "html+='<td class=\"best-mpg\">'+range.bestMPG.toFixed(1)+'</td>';"
                     "html+='<td class=\"worst-mpg\">'+range.worstMPG.toFixed(1)+'</td>';"
                     "html+='<td>'+range.bestSpeed+' mph</td>';"
                     "html+='<td>'+range.samples+'</td></tr>';"
                     "});"
                     "html+='</table>';"
                     "}else{html+='<p class=\"no-data\">No data for this gear yet.</p>';}"
                     "html+='</div>';"
                     "});"
                     "}"
                     "document.getElementById('efficiencyData').innerHTML=html;"
                     "}).catch(e=>{document.getElementById('efficiencyData').innerHTML='<p class=\"no-data\">Error loading efficiency data: '+e.message+'</p>';});}"
                     "loadEfficiencyData();setInterval(loadEfficiencyData,10000);"
                     "</script></body></html>";
        request->send(200, "text/html", html);
    });
    
    // Start server
    server.begin();
    Serial.println("Web server started");
}

// Initialize gear efficiency data structures
void initializeEfficiencyData() {
    for (int gear = 0; gear < 6; gear++) {
        for (int speedRange = 0; speedRange < 10; speedRange++) {
            gearEfficiency[gear][speedRange].totalMPG = 0;
            gearEfficiency[gear][speedRange].sampleCount = 0;
            gearEfficiency[gear][speedRange].bestMPG = 0;
            gearEfficiency[gear][speedRange].worstMPG = 999;
            gearEfficiency[gear][speedRange].bestSpeed = 0;
            gearEfficiency[gear][speedRange].worstSpeed = 0;
        }
    }
    Serial.println("Gear efficiency data initialized");
}

// Update gear efficiency tracking
void updateGearEfficiency() {
    // Only update if we have valid data and it's been at least 2 seconds
    if (millis() - lastEfficiencyUpdate < 2000 || currentMPG <= 0 || currentGear == 0 || currentSpeed < 5) {
        return;
    }
    
    float speedMph = KPH_TO_MPH(currentSpeed);
    int speedRange = (int)(speedMph / 10); // 0-9 mph = 0, 10-19 mph = 1, etc.
    
    // Clamp speed range to valid indices
    if (speedRange >= 10) speedRange = 9;
    if (speedRange < 0) speedRange = 0;
    
    // Clamp gear to valid range
    int gear = currentGear;
    if (gear > 5) gear = 5;
    if (gear < 1) return; // Skip neutral/unknown
    
    GearEfficiencyData* data = &gearEfficiency[gear][speedRange];
    
    // Update running average
    data->totalMPG += currentMPG;
    data->sampleCount++;
    
    // Update best/worst records
    if (currentMPG > data->bestMPG) {
        data->bestMPG = currentMPG;
        data->bestSpeed = (int)speedMph;
    }
    
    if (currentMPG < data->worstMPG) {
        data->worstMPG = currentMPG;
        data->worstSpeed = (int)speedMph;
    }
    
    lastEfficiencyUpdate = millis();
    
    // Debug output occasionally
    static unsigned long lastDebugOutput = 0;
    if (millis() - lastDebugOutput > 10000) { // Every 10 seconds
        float avgMPG = data->totalMPG / data->sampleCount;
        Serial.printf("Gear %d @ %d-%dmph: Avg=%.1f MPG, Best=%.1f MPG @ %dmph, Samples=%d\n",
                     gear, speedRange*10, (speedRange+1)*10-1, avgMPG, data->bestMPG, data->bestSpeed, data->sampleCount);
        lastDebugOutput = millis();
    }
}

// Get best MPG achieved for a specific gear across all speeds
float getBestMPGForGear(int gear) {
    if (gear < 1 || gear > 5) return 0;
    
    float bestMPG = 0;
    for (int speedRange = 0; speedRange < 10; speedRange++) {
        if (gearEfficiency[gear][speedRange].bestMPG > bestMPG) {
            bestMPG = gearEfficiency[gear][speedRange].bestMPG;
        }
    }
    return bestMPG;
}

// Get best speed for a specific gear (speed at which best MPG was achieved)
int getBestSpeedForGear(int gear) {
    if (gear < 1 || gear > 5) return 0;
    
    float bestMPG = 0;
    int bestSpeed = 0;
    for (int speedRange = 0; speedRange < 10; speedRange++) {
        if (gearEfficiency[gear][speedRange].bestMPG > bestMPG) {
            bestMPG = gearEfficiency[gear][speedRange].bestMPG;
            bestSpeed = gearEfficiency[gear][speedRange].bestSpeed;
        }
    }
    return bestSpeed;
}

// Save efficiency data to SD card
void saveEfficiencyToSD() {
    if (!sdCardReady) return;
    
    File efficiencyFile = SD.open("/data/efficiency.csv", FILE_WRITE);
    if (efficiencyFile) {
        // Write header if file is new
        if (efficiencyFile.size() == 0) {
            efficiencyFile.println("gear,speed_range_start,speed_range_end,avg_mpg,best_mpg,worst_mpg,best_speed,worst_speed,sample_count");
        }
        
        // For ESP32 SD, we need to close and reopen to truncate
        efficiencyFile.close();
        SD.remove("/data/efficiency.csv");
        efficiencyFile = SD.open("/data/efficiency.csv", FILE_WRITE);
        efficiencyFile.println("gear,speed_range_start,speed_range_end,avg_mpg,best_mpg,worst_mpg,best_speed,worst_speed,sample_count");
        
        for (int gear = 1; gear <= 5; gear++) {
            for (int speedRange = 0; speedRange < 10; speedRange++) {
                GearEfficiencyData* data = &gearEfficiency[gear][speedRange];
                if (data->sampleCount > 0) {
                    float avgMPG = data->totalMPG / data->sampleCount;
                    efficiencyFile.printf("%d,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d\n",
                                        gear, speedRange*10, (speedRange+1)*10-1,
                                        avgMPG, data->bestMPG, data->worstMPG,
                                        data->bestSpeed, data->worstSpeed, data->sampleCount);
                }
            }
        }
        
        efficiencyFile.close();
        Serial.println("Efficiency data saved to SD card");
    } else {
        Serial.println("Error saving efficiency data to SD card");
    }
}

// Load efficiency data from SD card
void loadEfficiencyFromSD() {
    if (!sdCardReady) return;
    
    File efficiencyFile = SD.open("/data/efficiency.csv");
    if (efficiencyFile) {
        Serial.println("Loading efficiency data from SD card...");
        
        // Skip header line
        efficiencyFile.readStringUntil('\n');
        
        while (efficiencyFile.available()) {
            String line = efficiencyFile.readStringUntil('\n');
            if (line.length() > 0) {
                // Parse CSV line: gear,speed_range_start,speed_range_end,avg_mpg,best_mpg,worst_mpg,best_speed,worst_speed,sample_count
                int gear, speedRangeStart, speedRangeEnd, bestSpeed, worstSpeed, sampleCount;
                float avgMPG, bestMPG, worstMPG;
                
                if (sscanf(line.c_str(), "%d,%d,%d,%f,%f,%f,%d,%d,%d",
                          &gear, &speedRangeStart, &speedRangeEnd, &avgMPG, &bestMPG, &worstMPG,
                          &bestSpeed, &worstSpeed, &sampleCount) == 9) {
                    
                    int speedRange = speedRangeStart / 10;
                    if (gear >= 1 && gear <= 5 && speedRange >= 0 && speedRange < 10) {
                        GearEfficiencyData* data = &gearEfficiency[gear][speedRange];
                        data->totalMPG = avgMPG * sampleCount; // Reconstruct total
                        data->sampleCount = sampleCount;
                        data->bestMPG = bestMPG;
                        data->worstMPG = worstMPG;
                        data->bestSpeed = bestSpeed;
                        data->worstSpeed = worstSpeed;
                    }
                }
            }
        }
        
        efficiencyFile.close();
        Serial.println("Efficiency data loaded from SD card");
    } else {
        Serial.println("No existing efficiency data found, starting fresh");
    }
}

// Add this new function to display formatted data
void displayFormattedData() {
    static unsigned long lastDisplay = 0;
    
    // Only update display every 500ms to avoid flooding the serial console
    if (millis() - lastDisplay < 500) {
        return;
    }
    
    // Clear previous output and display the data in the requested format
    Serial.println("\n================");
    Serial.print("Speed: ");
    Serial.print(KPH_TO_MPH(currentSpeed), 1);
    Serial.println(" mph");
    
    Serial.print("RPM: ");
    Serial.print(currentRPM, 0);
    Serial.println(" RPM");
    
    Serial.print("MAF: ");
    Serial.print(currentMAF, 2);
    Serial.println(" g/s");
    
    Serial.print("MPG: ");
    Serial.println(currentMPG, 1);
    Serial.println("================\n");
    
    lastDisplay = millis();
}

// Add this new function to display data on the TFT screen
void displayTFTData() {
    static unsigned long lastTftUpdate = 0;
    static float lastRpm = -1;
    static float lastSpeed = -1;
    static float lastMaf = -1;
    static float lastMpg = -1;
    static float lastBatteryVoltage = -1;
    static int lastGear = -1;
    static bool lastSimMode = false;
    static int lastDisplayMode = -1;
    
    // Update TFT every 300ms to avoid flicker
    if (millis() - lastTftUpdate < 300) {
        return;
    }
    
    // Fixed condition: Clear screen when firstDisplay is true OR display mode changes
    // Removed dependency on protocolFound to allow display updates in simulation mode
    if (firstDisplay || lastDisplayMode != displayMode) {
        Serial.println("Refreshing display - mode change detected");
        tft.fillScreen(TFT_BACKGROUND);
        tft.setTextSize(2);
        tft.setCursor(40, 10);
        tft.setTextColor(TFT_TEXT);
        tft.println("Tyler's Tacoma");
        tft.drawLine(10, 30, 230, 30, TFT_TEXT);
        firstDisplay = false;
        lastDisplayMode = displayMode;
        
        // Force update of all values when changing modes
        lastRpm = -1;
        lastSpeed = -1;
        lastMaf = -1;
        lastMpg = -1;
        lastBatteryVoltage = -1;
        lastGear = -1;
        
        // If in simulation mode, add simulation indicator
        if (simulationMode) {
            tft.setTextColor(TFT_RED);
            tft.setTextSize(1);
            tft.setCursor(10, 32);
            tft.print("SIM MODE: ");
            if (simScenario == 1) tft.print("CITY");
            else if (simScenario == 2) tft.print("HIGHWAY");
            else if (simScenario == 3) tft.print("AGGRESSIVE");
            else if (simScenario == 4) tft.print("MOUNTAIN");
            else tft.print("CUSTOM");
            tft.setCursor(140, 32);
            tft.print("(HOLD=CHANGE)");
        }
    }
    
    // Only update simulation indicator if simulation mode has changed
    if (lastSimMode != simulationMode && !firstDisplay) {
        tft.fillRect(10, 30, 220, 16, TFT_BACKGROUND);
        if (simulationMode) {
            tft.setTextColor(TFT_RED);
            tft.setTextSize(1);
            tft.setCursor(10, 32);
            tft.print("SIM MODE: ");
            
            // Show scenario type
            if (simScenario == 1) tft.print("CITY");
            else if (simScenario == 2) tft.print("HIGHWAY");
            else if (simScenario == 3) tft.print("AGGRESSIVE");
            else if (simScenario == 4) tft.print("MOUNTAIN");
            else tft.print("CUSTOM");
            
            // Show button hint for changing scenario
            tft.setCursor(140, 32);
            tft.print("(HOLD=CHANGE)");
        }
        lastSimMode = simulationMode;
    }
    
    // Display data based on current display mode
    switch (displayMode) {
        case MODE_FULL: // Show all data
            displayFullModeData(lastRpm, lastSpeed, lastMaf, lastMpg, lastBatteryVoltage, lastGear);
            break;
            
        case MODE_MPG: // MPG focus mode
            displayMpgModeData(lastMpg, lastSpeed);
            break;
            
        case MODE_SPEED: // Speed focus mode
            displaySpeedModeData(lastSpeed, lastRpm);
            break;
    }
    
    // Save last values to avoid unnecessary updates
    lastRpm = currentRPM;
    lastSpeed = currentSpeed;
    lastMaf = currentMAF;
    lastMpg = currentMPG;
    lastBatteryVoltage = currentBatteryVoltage;
    lastGear = currentGear;
    
    lastTftUpdate = millis();
}

// Full data display mode
void displayFullModeData(float lastRpm, float lastSpeed, float lastMaf, float lastMpg, float lastBatteryVoltage, int lastGear) {
    // Only update if data has changed
    if (lastRpm != currentRPM || lastSpeed != currentSpeed || lastMaf != currentMAF || 
        lastMpg != currentMPG || lastBatteryVoltage != currentBatteryVoltage || lastGear != currentGear) {
        // Update RPM display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 50);
        tft.print("Engine RPM:");
        
        // Clear previous value area
        tft.fillRect(20, 65, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_RPM);
        tft.setTextSize(2);
        tft.setCursor(20, 65);
        tft.print(currentRPM, 0);
        tft.print(" RPM");
        
        // Update Speed display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 100);
        tft.print("Vehicle Speed:");
        
        // Clear previous value area
        tft.fillRect(20, 115, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_SPEED);
        tft.setTextSize(2);
        tft.setCursor(20, 115);
        tft.print(KPH_TO_MPH(currentSpeed), 1);
        tft.print(" mph");
        
        // Update MAF display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 150);
        tft.print("Mass Air Flow:");
        
        // Clear previous value area
        tft.fillRect(20, 165, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_MAF);
        tft.setTextSize(2);
        tft.setCursor(20, 165);
        tft.print(currentMAF, 1);
        tft.print(" g/s");
        
        // Update MPG display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 170);
        tft.print("Fuel Economy:");
        
        // Clear previous value area
        tft.fillRect(20, 185, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_MPG);
        tft.setTextSize(2);
        tft.setCursor(20, 185);
        tft.print(currentMPG, 1);
        tft.print(" MPG");
        
        // Update Battery Voltage display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 215);
        tft.print("Battery:");
        
        // Clear previous value area
        tft.fillRect(20, 230, 100, 20, TFT_BACKGROUND);
        
        // Display new value with color coding
        if (currentBatteryVoltage > 12.6) {
            tft.setTextColor(TFT_GREEN); // Good voltage
        } else if (currentBatteryVoltage > 12.0) {
            tft.setTextColor(TFT_YELLOW); // Warning voltage
        } else {
            tft.setTextColor(TFT_RED); // Low voltage
        }
        tft.setTextSize(1);
        tft.setCursor(20, 230);
        tft.print(currentBatteryVoltage, 1);
        tft.print("V");
        
        // Update Gear display
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(130, 215);
        tft.print("Gear:");
        
        // Clear previous value area
        tft.fillRect(130, 230, 80, 20, TFT_BACKGROUND);
        
        // Display gear with color coding
        tft.setTextColor(TFT_CYAN);
        tft.setTextSize(1);
        tft.setCursor(130, 230);
        if (currentGear == 0) {
            tft.print("N/A");
        } else {
            tft.print(currentGear);
            tft.print("th");
        }
    }
}

// MPG focus mode
void displayMpgModeData(float lastMpg, float lastSpeed) {
    // Only update if data has changed
    if (lastMpg != currentMPG || lastSpeed != currentSpeed) {
        // Show indication of current mode
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 50);
        tft.print("MPG Focus Mode");
        
        // Display large MPG
        tft.fillRect(0, 70, 240, 100, TFT_BACKGROUND);
        tft.setTextColor(TFT_MPG);
        tft.setTextSize(5);
        
        // Center the value
        char mpgText[10];
        sprintf(mpgText, "%.1f", currentMPG);
        int16_t x1, y1;
        uint16_t w, h;
        int textWidth = strlen(mpgText) * 6 * 5; // 6 is the default character width, 5 is the text size
        tft.setCursor((240 - textWidth) / 2, 90);
        tft.print(currentMPG, 1);
        
        // Add MPG label
        tft.setTextSize(2);
        tft.setCursor(90, 140);
        tft.print("MPG");
        
        // Show current speed as secondary data
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 180);
        tft.print("Current Speed:");
        
        // Clear previous value area
        tft.fillRect(20, 195, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_SPEED);
        tft.setTextSize(2);
        tft.setCursor(20, 195);
        tft.print(KPH_TO_MPH(currentSpeed), 1);
        tft.print(" mph");
        
        // Add fuel efficiency visual indicator
        int barWidth = map(min(int(currentMPG * 2), 100), 0, 100, 0, 220);
        tft.drawRect(10, 230, 220, 20, TFT_TEXT);
        tft.fillRect(10, 230, barWidth, 20, TFT_MPG);
    }
}

// Speed focus mode
void displaySpeedModeData(float lastSpeed, float lastRpm) {
    // Only update if data has changed
    if (lastSpeed != currentSpeed || lastRpm != currentRPM) {
        // Show indication of current mode
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 50);
        tft.print("Speed Focus Mode");
        
        // Display large Speed
        tft.fillRect(0, 70, 240, 100, TFT_BACKGROUND);
        tft.setTextColor(TFT_SPEED);
        tft.setTextSize(5);
        
        // Center the value
        char speedText[10];
        sprintf(speedText, "%d", int(KPH_TO_MPH(currentSpeed)));
        int16_t x1, y1;
        uint16_t w, h;
        int textWidth = strlen(speedText) * 6 * 5; // 6 is the default character width, 5 is the text size
        tft.setCursor((240 - textWidth) / 2, 90);
        tft.print(int(KPH_TO_MPH(currentSpeed)));
        
        // Add mph label
        tft.setTextSize(2);
        tft.setCursor(80, 140);
        tft.print("mph");
        
        // Show current RPM as secondary data
        tft.setTextColor(TFT_TEXT);
        tft.setTextSize(1);
        tft.setCursor(20, 180);
        tft.print("Engine RPM:");
        
        // Clear previous value area
        tft.fillRect(20, 195, 200, 25, TFT_BACKGROUND);
        
        // Display new value
        tft.setTextColor(TFT_RPM);
        tft.setTextSize(2);
        tft.setCursor(20, 195);
        tft.print(currentRPM, 0);
        tft.print(" RPM");
        
        // Add speedometer visual indicator
        int barWidth = map(min(int(currentSpeed * 2), 180), 0, 180, 0, 220);
        tft.drawRect(10, 230, 220, 20, TFT_TEXT);
        tft.fillRect(10, 230, barWidth, 20, TFT_SPEED);
    }
}

// Add this function to update simulated values
void updateSimulatedValues() {
    static int simDirection = 1;  // 1 = accelerating, -1 = decelerating
    static unsigned long lastSimChange = 0;
    
    if (millis() - lastSimUpdate < 1000) {
        return;  // Only update once per second
    }
    
    // Update simulated speed based on scenario
    switch (simScenario) {
        case 1:  // City driving
            if (simDirection > 0) {
                simSpeed += random(2, 5);  // Accelerating by 2-5 km/h
                if (simSpeed > 60) {  // Max city speed
                    simDirection = -1;
                }
            } else {
                simSpeed -= random(3, 8);  // Braking by 3-8 km/h
                if (simSpeed <= 0) {
                    simSpeed = 0;
                    // Simulate stop for a few seconds at traffic lights
                    if (random(100) < 30 && millis() - lastSimChange > 5000) {
                        simDirection = 1;
                        lastSimChange = millis();
                    }
                }
            }
            
            // Occasionally change direction to simulate stop-and-go traffic
            if (random(100) < 5 && millis() - lastSimChange > 3000) {
                simDirection *= -1;
                lastSimChange = millis();
            }
            
            // Calculate appropriate MAF value for city driving (higher at lower speeds)
            simMAF = 4.0 + (simSpeed / 10.0) + random(0, 100) / 100.0;
            break;
            
        case 2:  // Highway driving
            if (simSpeed < 80) {
                simSpeed += random(2, 6);  // Accelerate to highway speed
            } else if (random(100) < 5) {
                // Occasionally change speed slightly
                simSpeed += random(-5, 5);
            }
            
            // Keep speed between 75-100 km/h
            simSpeed = constrain(simSpeed, 75, 100);
            
            // Calculate appropriate MAF value for highway driving
            simMAF = 7.0 + (simSpeed / 20.0) + random(0, 100) / 100.0;
            break;
            
        case 3:  // Aggressive driving
            if (random(100) < 20) {
                // Sudden acceleration or braking
                simSpeed += random(-15, 20);
                simSpeed = constrain(simSpeed, 0, 120);
            } else {
                // Normal driving with more variation
                simSpeed += random(-5, 8);
                simSpeed = constrain(simSpeed, 0, 120);
            }
            
            // Calculate appropriate MAF value for aggressive driving (higher overall)
            simMAF = 6.0 + (simSpeed / 8.0) + random(0, 200) / 100.0;
            break;
            
        case 4:  // Mountain driving
            if (simDirection > 0) {
                simSpeed += random(1, 4);  // Accelerating by 1-4 km/h
                if (simSpeed > 50) {  // Max mountain speed
                    simDirection = -1;
                }
            } else {
                simSpeed -= random(2, 6);  // Braking by 2-6 km/h
                if (simSpeed <= 0) {
                    simSpeed = 0;
                    // Simulate stop for a few seconds at steep inclines
                    if (random(100) < 20 && millis() - lastSimChange > 7000) {
                        simDirection = 1;
                        lastSimChange = millis();
                    }
                }
            }
            
            // Occasionally change direction to simulate winding roads
            if (random(100) < 10 && millis() - lastSimChange > 4000) {
                simDirection *= -1;
                lastSimChange = millis();
            }
            
            // Calculate appropriate MAF value for mountain driving (higher at lower speeds)
            simMAF = 5.0 + (simSpeed / 12.0) + random(0, 150) / 100.0;
            break;
            
        case 5:  // Custom driving
            if (simDirection > 0) {
                simSpeed += customAccelRate;  // Accelerating by custom rate
                if (simSpeed > customMaxSpeed) {  // Max custom speed
                    simDirection = -1;
                }
            } else {
                simSpeed -= customAccelRate * 1.5;  // Braking by custom rate * 1.5
                if (simSpeed <= 0) {
                    simSpeed = 0;
                    // Simulate stop for a few seconds
                    if (random(100) < 20 && millis() - lastSimChange > 5000) {
                        simDirection = 1;
                        lastSimChange = millis();
                    }
                }
            }
            
            // Occasionally change direction to simulate varied driving
            if (random(100) < 10 && millis() - lastSimChange > 3000) {
                simDirection *= -1;
                lastSimChange = millis();
            }
            
            // Calculate appropriate MAF value for custom driving
            simMAF = 4.0 + (simSpeed / 15.0) + random(0, 100) / 100.0;
            break;
    }
    
    // Ensure speed doesn't go negative
    if (simSpeed < 0) simSpeed = 0;
    
    // Update the real variables with simulated values if simulation is enabled
    if (speedSimulated) {
        currentSpeed = simSpeed;
    }
    
    if (mafSimulated) {
        currentMAF = simMAF;
    }
    
    lastSimUpdate = millis();
}

// Enhanced simulation pattern generator
void runSimulationPattern() {
    // If we're at the start or need to initialize the pattern
    if (phaseStartTime == 0) {
        simPhase = 0;
        phaseStartTime = millis();
        
        // Set initial phase duration based on scenario
        switch (simScenario) {
            case 1: // City
                phaseDuration = random(8000, 15000); // Time at traffic lights
                break;
            case 2: // Highway
                phaseDuration = random(20000, 40000); // Steady highway travel
                break;
            case 3: // Aggressive
                phaseDuration = random(3000, 7000); // Quick bursts of acceleration
                break;
            case 4: // Mountain
                phaseDuration = random(10000, 20000); // Climbing/descending phases
                break;
            case 5: // Custom
                phaseDuration = random(5000, 15000) * customAccelRate; // Adjustable phases
                break;
        }
    }
    
    // Check if we need to switch to the next phase
    if (millis() - phaseStartTime > phaseDuration) {
        simPhase++;
        phaseStartTime = millis();
        
        // Determine next phase duration and characteristics
        switch (simScenario) {
            case 1: // City - cycles between idle, acceleration, cruise, deceleration
                if (simPhase % 4 == 0) { // Idle at traffic light/stop sign
                    phaseDuration = random(5000, 12000);
                    simSpeed = 0;
                } else if (simPhase % 4 == 1) { // Acceleration
                    phaseDuration = random(4000, 8000);
                } else if (simPhase % 4 == 2) { // Cruise
                    phaseDuration = random(10000, 20000);
                } else { // Deceleration to stop
                    phaseDuration = random(3000, 6000);
                }
                break;
                
            case 2: // Highway - mostly cruising with occasional speed changes
                if (simPhase % 5 == 0) { // Highway entrance ramp
                    phaseDuration = random(8000, 12000);
                    simSpeed = 40; // Starting from lower speed
                } else if (simPhase % 5 == 4) { // Highway exit ramp
                    phaseDuration = random(8000, 12000);
                } else { // Highway cruising with minor adjustments
                    phaseDuration = random(15000, 40000);
                }
                break;
                
            case 3: // Aggressive - rapid acceleration and braking
                if (simPhase % 3 == 0) { // Hard acceleration
                    phaseDuration = random(3000, 6000);
                } else if (simPhase % 3 == 1) { // Brief cruising
                    phaseDuration = random(2000, 5000);
                } else { // Hard braking
                    phaseDuration = random(2000, 4000);
                }
                break;
                
            case 4: // Mountain - uphill, downhill, curves
                if (simPhase % 3 == 0) { // Uphill climb
                    phaseDuration = random(8000, 15000);
                } else if (simPhase % 3 == 1) { // Peak/plateau
                    phaseDuration = random(3000, 8000);
                } else { // Downhill descent
                    phaseDuration = random(10000, 18000);
                }
                break;
                
            case 5: // Custom - user configurable
                phaseDuration = random(5000, 15000) * customAccelRate;
                break;
        }
        
        // Prevent overflow by resetting phase cycle occasionally
        if (simPhase > 100) simPhase = 0;
    }
    
    // Within each phase, update the simulated values
    updateSimulatedValuesBasedOnPhase();
}

// Update simulated values based on current phase and elapsed time within the phase
void updateSimulatedValuesBasedOnPhase() {
    float phaseProgress = (float)(millis() - phaseStartTime) / phaseDuration;
    float acceleration = 0;
    float maxPhaseSpeed = 0;
    float minPhaseSpeed = 0;
    float targetRPM = 0;
    
    // Calculate parameters based on scenario and phase
    switch (simScenario) {
        case 1: // City
            if (simPhase % 4 == 0) { // Idle
                maxPhaseSpeed = 0;
                targetRPM = 700 + random(0, 100);
                simMAF = 1.5 + random(0, 50) / 100.0;
            } else if (simPhase % 4 == 1) { // Acceleration
                maxPhaseSpeed = 50 + random(0, 20);
                acceleration = maxPhaseSpeed / (phaseDuration / 1000.0);
                simSpeed = phaseProgress * maxPhaseSpeed;
                targetRPM = 1000 + (phaseProgress * 2000);
                simMAF = 2.0 + (simSpeed / 10.0) + (phaseProgress * 3.0);
            } else if (simPhase % 4 == 2) { // Cruise
                minPhaseSpeed = 40 + random(0, 15);
                maxPhaseSpeed = minPhaseSpeed + random(0, 10);
                simSpeed = minPhaseSpeed + sin(phaseProgress * PI * 2) * ((maxPhaseSpeed - minPhaseSpeed) / 2.0);
                targetRPM = 1500 + (simSpeed * 25);
                simMAF = 3.0 + (simSpeed / 8.0) + sin(phaseProgress * PI * 4) * 0.5;
            } else { // Deceleration
                maxPhaseSpeed = simSpeed; // Start from current speed
                simSpeed = maxPhaseSpeed * (1.0 - phaseProgress);
                targetRPM = 1500 + (simSpeed * 20);
                simMAF = 1.5 + (simSpeed / 15.0);
            }
            break;
            
        case 2: // Highway
            if (simPhase % 5 == 0) { // Highway entrance
                minPhaseSpeed = 40;
                maxPhaseSpeed = 90 + random(0, 30);
                simSpeed = minPhaseSpeed + (phaseProgress * (maxPhaseSpeed - minPhaseSpeed));
                targetRPM = 1500 + (simSpeed * 22);
                simMAF = 5.0 + (simSpeed / 10.0) + (phaseProgress * 4.0);
            } else if (simPhase % 5 == 4) { // Highway exit
                maxPhaseSpeed = simSpeed; // Start from current speed
                minPhaseSpeed = 30 + random(0, 20);
                simSpeed = maxPhaseSpeed - (phaseProgress * (maxPhaseSpeed - minPhaseSpeed));
                targetRPM = 1500 + (simSpeed * 20);
                simMAF = 4.0 + (simSpeed / 12.0);
            } else { // Highway cruising
                minPhaseSpeed = 80 + random(0, 15);
                maxPhaseSpeed = minPhaseSpeed + random(0, 15);
                simSpeed = minPhaseSpeed + sin(phaseProgress * PI * 2) * ((maxPhaseSpeed - minPhaseSpeed) / 2.0);
                targetRPM = 1600 + (simSpeed * 18) + sin(phaseProgress * PI * 4) * 100;
                simMAF = 6.0 + (simSpeed / 10.0) + sin(phaseProgress * PI * 3) * 0.8;
            }
            break;
            
        case 3: // Aggressive
            if (simPhase % 3 == 0) { // Hard acceleration
                minPhaseSpeed = simSpeed; // Start from current speed
                maxPhaseSpeed = min(minPhaseSpeed + 40, 120.0f);
                simSpeed = minPhaseSpeed + (phaseProgress * (maxPhaseSpeed - minPhaseSpeed));
                targetRPM = 2000 + (phaseProgress * 3500);
                simMAF = 8.0 + (simSpeed / 6.0) + (phaseProgress * 8.0);
            } else if (simPhase % 3 == 1) { // Brief cruising
                minPhaseSpeed = simSpeed - 5;
                maxPhaseSpeed = simSpeed + 5;
                simSpeed = minPhaseSpeed + sin(phaseProgress * PI * 3) * ((maxPhaseSpeed - minPhaseSpeed) / 2.0);
                targetRPM = 2500 + (simSpeed * 25) + sin(phaseProgress * PI * 6) * 200;
                simMAF = 7.0 + (simSpeed / 8.0);
            } else { // Hard braking
                maxPhaseSpeed = simSpeed; // Start from current speed
                minPhaseSpeed = max(maxPhaseSpeed - 60, 0.0f);
                simSpeed = maxPhaseSpeed - (phaseProgress * (maxPhaseSpeed - minPhaseSpeed));
                targetRPM = 2000 + (simSpeed * 20);
                simMAF = 3.0 + (simSpeed / 10.0);
            }
            break;
            
        case 4: // Mountain
            if (simPhase % 3 == 0) { // Uphill climb
                minPhaseSpeed = max(simSpeed - 20, 20.0f);
                maxPhaseSpeed = simSpeed + random(0, 10);
                simSpeed = minPhaseSpeed + (phaseProgress * (maxPhaseSpeed - minPhaseSpeed));
                targetRPM = 2200 + (simSpeed * 30) + sin(phaseProgress * PI * 2) * 300;
                simMAF = 7.0 + (simSpeed / 7.0) + sin(phaseProgress * PI * 3) * 1.0;
            } else if (simPhase % 3 == 1) { // Peak/plateau
                minPhaseSpeed = simSpeed - 5;
                maxPhaseSpeed = simSpeed + 5;
                simSpeed = minPhaseSpeed + sin(phaseProgress * PI * 2) * ((maxPhaseSpeed - minPhaseSpeed) / 2.0);
                targetRPM = 1800 + (simSpeed * 25);
                simMAF = 5.0 + (simSpeed / 10.0);
            } else { // Downhill descent
                minPhaseSpeed = simSpeed;
                maxPhaseSpeed = min(simSpeed + 20, 90.0f);
                float brakePattern = sin(phaseProgress * PI * 4) * 0.5 + 0.5;
                simSpeed = minPhaseSpeed + brakePattern * (maxPhaseSpeed - minPhaseSpeed);
                targetRPM = 1400 + (simSpeed * 15) + sin(phaseProgress * PI * 3) * 200;
                simMAF = 2.0 + (simSpeed / 20.0) + brakePattern * 2.0;
            }
            break;
            
        case 5: // Custom
            minPhaseSpeed = max(simSpeed - 10 * customAccelRate, 0.0f);
            maxPhaseSpeed = min(simSpeed + 20 * customAccelRate, (float)customMaxSpeed);
            simSpeed = minPhaseSpeed + (sin(phaseProgress * PI * 2) * 0.5 + 0.5) * (maxPhaseSpeed - minPhaseSpeed);
            targetRPM = 1000 + (simSpeed * 25 * customEfficiency);
            simMAF = 3.0 + (simSpeed / 10.0 / customEfficiency);
            break;
    }
    
    // Update RPM with smooth transitions
    float rpmChange = (targetRPM - simRPM) * 0.2;  // 20% transition for smoothing
    simRPM += rpmChange;
    
    // Enforce limits
    simSpeed = constrain(simSpeed, 0, 160);
    simRPM = constrain(simRPM, 700, 6000);
    simMAF = constrain(simMAF, 1.0, 25.0);
    
    // Update the real variables with simulated values
    if (speedSimulated) currentSpeed = simSpeed;
    if (mafSimulated) currentMAF = simMAF;
    if (rpmSimulated) currentRPM = simRPM;
    
    // Debug simulation output occasionally
    static unsigned long lastSimDebug = 0;
    if (millis() - lastSimDebug > 5000) {
        Serial.printf("SIM [%s] Phase: %d, Progress: %.2f, Speed: %.1f mph, RPM: %.0f, MAF: %.1f g/s\n",
            simScenario == 1 ? "CITY" : 
            simScenario == 2 ? "HIGHWAY" : 
            simScenario == 3 ? "AGGRESSIVE" : 
            simScenario == 4 ? "MOUNTAIN" : "CUSTOM",
            simPhase, phaseProgress, KPH_TO_MPH(simSpeed), simRPM, simMAF);
        lastSimDebug = millis();
    }
}

// Function to read potentiometer and determine display mode
void readPotentiometer() {
    // Debug: indicate function invocation
    Serial.println("readPotentiometer called");
    
    // Read the analog value from the potentiometer (averaged)
    int potSum = 0;
    const int numReadings = 5;
    for (int i = 0; i < numReadings; i++) {
        potSum += analogRead(POT_PIN);
        delay(1);
    }
    int potValue = potSum / numReadings;

    // Map to mode using the new thresholds
    const int THRESHOLD_INFO = 2700;  // Full info mode below this
    const int THRESHOLD_SPEED = 3500; // Speed mode above this
    const int THRESHOLD_MPG = 3900;   // MPG mode above this

    // Determine mode based on new thresholds
    int newMode;
    if (potValue >= THRESHOLD_MPG) {
        newMode = MODE_MPG;
    } else if (potValue >= THRESHOLD_SPEED) {
        newMode = MODE_SPEED;
    } else if (potValue >= THRESHOLD_INFO) {
        newMode = MODE_FULL;
    } else {
        newMode = MODE_FULL; // Default to full info mode for values below all thresholds
    }

    // Debug: log every loop with new threshold information
    Serial.printf("PotDebug: val=%d thresholds[INFO=%d,SPEED=%d,MPG=%d] -> newMode=%d currentMode=%d\n", 
                 potValue, THRESHOLD_INFO, THRESHOLD_SPEED, THRESHOLD_MPG, newMode, displayMode);

    // Debounce & update
    if (newMode != displayMode && millis() - lastPotChange > 250) {
        displayMode = newMode;
        Serial.print("Display mode changed to: ");
        switch (displayMode) {
            case MODE_FULL:  Serial.println("Full Data Display"); break;
            case MODE_MPG:   Serial.println("MPG Focus Mode");   break;
            case MODE_SPEED: Serial.println("Speed Focus Mode"); break;
        }
        firstDisplay = true;
        lastPotChange = millis();
    }
}

void setup() {
  Serial.begin(115200);
  Serial.println("ESP32 BLE Client Starting...");
  
  // Initialize TFT display
  tft.init();
  tft.setRotation(2); // Portrait flipped 180°
  tft.fillScreen(TFT_BACKGROUND);
  tft.setTextColor(TFT_TEXT, TFT_BACKGROUND);
  tft.setTextSize(1);
  
  // Display startup message
  tft.setTextSize(2);
  tft.setCursor(30, 40);
  tft.println("OBD-II Reader");
  tft.setCursor(20, 70);
  tft.println("Connecting...");
  tft.setTextSize(1);
  tft.setCursor(10, 100);
  tft.println("Scanning for ELM327 device");
  
  // Set global flag to force display update when data is available
  firstDisplay = true;
  
  // Initialize BLE
  BLEDevice::init("");
  auto* scanner = BLEDevice::getScan();
  Serial.println("Starting BLE scan...");
  
  scanner->setAdvertisedDeviceCallbacks(new MyAdvertisedDeviceCallbacks());
  scanner->setActiveScan(true);
  scanner->start(10, false);

  // Initialize button pin
  pinMode(SIMULATION_BUTTON_PIN, INPUT_PULLUP);

  // Initialize potentiometer pin
  pinMode(POT_PIN, INPUT);
  // Configure ADC attenuation and resolution for ESP32
  adcAttachPin(POT_PIN);
  analogSetPinAttenuation(POT_PIN, ADC_11db);  // Full 0–3.3V range
  analogSetWidth(12);                         // 12-bit resolution (0–4095)
  
  // Read initial potentiometer value to set correct display mode from start
  lastPotReading = analogRead(POT_PIN);
  displayMode = map(lastPotReading, 0, 4095, 0, NUM_DISPLAY_MODES);
  
  // Initialize SD card for data logging
  initializeSDCard();
  
  // Initialize efficiency tracking
  initializeEfficiencyData();
  loadEfficiencyFromSD();
  
  // Initialize WiFi and web server (modify credentials above)
  if (strlen(ssid) > 5) { // Only if WiFi credentials are set
    initializeWiFi();
    if (WiFi.status() == WL_CONNECTED) {
      setupWebServer();
    }
  }
}

void loop() {
    // Check simulation button first
    static bool buttonPressed = false;
    static unsigned long buttonPressStartTime = 0;

    // Check for button press and handle long press/short press
    if (digitalRead(SIMULATION_BUTTON_PIN) == LOW) {
        if (!buttonPressed) {
            // Button just pressed
            buttonPressed = true;
            buttonPressStartTime = millis();
        } else if (buttonPressed && (millis() - buttonPressStartTime > 2000)) {
            // Long press (>2 seconds) - change simulation scenario
            if (simulationMode) {
                simScenario = (simScenario % 5) + 1;  // Cycle between 1, 2, 3, 4, 5
                // Reset simulation pattern variables to start fresh with new scenario
                phaseStartTime = 0;
                simPhase = 0;
                
                // Update screen with new scenario
                tft.fillRect(10, 30, 220, 16, TFT_BACKGROUND);
                tft.setTextColor(TFT_RED);
                tft.setTextSize(1);
                tft.setCursor(10, 32);
                tft.print("SIM MODE: ");
                if (simScenario == 1) tft.print("CITY");
                else if (simScenario == 2) tft.print("HIGHWAY");
                else if (simScenario == 3) tft.print("AGGRESSIVE");
                else if (simScenario == 4) tft.print("MOUNTAIN");
                else tft.print("CUSTOM");
                tft.setCursor(140, 32);
                tft.print("(HOLD=CHANGE)");
                
                Serial.print("Simulation scenario changed to: ");
                if (simScenario == 1) Serial.println("CITY");
                else if (simScenario == 2) Serial.println("HIGHWAY");
                else if (simScenario == 3) Serial.println("AGGRESSIVE");
                else if (simScenario == 4) Serial.println("MOUNTAIN");
                else Serial.println("CUSTOM");
                
                // Reset button timing to avoid multiple scenario changes
                buttonPressStartTime = millis();
                
                // Wait for button release to avoid issues
                while (digitalRead(SIMULATION_BUTTON_PIN) == LOW) {
                    delay(10);
                }
                buttonPressed = false;
            }
        }
    } else {
        // Button released
        if (buttonPressed) {
            // If it was a short press, toggle simulation mode
            if (millis() - buttonPressStartTime <= 2000) {
                simulationMode = !simulationMode;
                speedSimulated = simulationMode;
                mafSimulated = simulationMode;
                rpmSimulated = simulationMode;
                
                // Reset simulation variables when turning on simulation
                if (simulationMode) {
                    phaseStartTime = 0; // This will initialize the simulation pattern
                    simPhase = 0;
                    
                    // Force a complete screen refresh when entering simulation mode
                    firstDisplay = true;
                    
                    // Clear the current screen content
                    tft.fillScreen(TFT_BACKGROUND);
                    tft.setTextSize(2);
                    tft.setCursor(40, 10);
                    tft.setTextColor(TFT_TEXT);
                    tft.println("Tyler's Tacoma");
                    tft.drawLine(10, 30, 230, 30, TFT_TEXT);
                    
                    // Add simulation indicator
                    tft.setTextColor(TFT_RED);
                    tft.setTextSize(1);
                    tft.setCursor(10, 32);
                    tft.print("SIM MODE: ");
                    if (simScenario == 1) tft.print("CITY");
                    else if (simScenario == 2) tft.print("HIGHWAY");
                    else if (simScenario == 3) tft.print("AGGRESSIVE");
                    else if (simScenario == 4) tft.print("MOUNTAIN");
                    else tft.print("CUSTOM");
                    tft.setCursor(140, 32);
                    tft.print("(HOLD=CHANGE)");
                } else {
                    // When exiting simulation mode, show connecting screen if not connected
                    if (!connected) {
                        tft.fillScreen(TFT_BACKGROUND);
                        tft.setTextSize(2);
                        tft.setCursor(30, 40);
                        tft.setTextColor(TFT_TEXT);
                        tft.println("OBD-II Reader");
                        tft.setCursor(20, 70);
                        tft.println("Connecting...");
                        tft.setTextSize(1);
                        tft.setCursor(10, 100);
                        tft.println("Scanning for ELM327 device");
                    }
                }
                
                Serial.print("Simulation mode: ");
                Serial.println(simulationMode ? "ON" : "OFF");
            }
            buttonPressed = false;
        }
    }

    // Read potentiometer input and switch display modes
    readPotentiometer();

    // Update simulated values if simulation mode is enabled
    if (simulationMode) {
        // Use the enhanced pattern-based simulation instead of the simple one
        runSimulationPattern();
        
        // In simulation mode, update the display regardless of connection status
        static unsigned long lastSimDisplayUpdate = 0;
        if (millis() - lastSimDisplayUpdate >= 500) {
            // Calculate MPG and estimate gear
            currentMPG = calculateMPG(currentMAF, currentSpeed);
            currentGear = estimateGear(currentRPM, currentSpeed);
            
            // Simulate battery voltage (in simulation mode)
            if (currentBatteryVoltage == 0) {
                currentBatteryVoltage = 12.4 + (random(-5, 5) / 10.0); // Simulate 11.9V to 12.9V
            }
            
            displayFormattedData();  // Update serial output
            displayTFTData();        // Update TFT display
            logDataToSD();           // Log data to SD card
            updateGearEfficiency();  // Update efficiency tracking
            lastSimDisplayUpdate = millis();
        }
    }

    // Connect to the OBD-II adapter if found in scan and not in simulation mode
    if (doConnect && !connected && !simulationMode) {
        if (connectToServer()) {
            delay(1000);  // Give device time to stabilize
            initializeOBD();
        }
        doConnect = false;
    }

    // Only process real OBD commands when connected and not in simulation mode
    if (connected && protocolFound && !simulationMode) {
        static unsigned long lastDisplayUpdate = millis();

        // First check if we've requested PIDs
        if (!pidsRequested) {
            if (!waitingForResponse) {
                sendCommand("0100\r", 1000);
                waitingForResponse = true;
                lastCommandSent = millis();
            } else if (millis() - lastCommandSent > 5000) {
                // If we've waited too long for a response, try again
                waitingForResponse = false;
            }
            return;
        }

        // Handle command sequencing with proper timing
        if (!waitingForResponse) {
            // If not waiting for a response, send the next command
            uint8_t pid = PID_LIST[currentPidIndex];
            if (supportedPIDs & (1UL << (32 - pid))) {
                char cmd[10];
                sprintf(cmd, "01%02X\r", pid);
                sendCommand(cmd, 250);
                waitingForResponse = true;
                lastCommandSent = millis();
            }
            
            // Move to next PID for next time
            currentPidIndex = (currentPidIndex + 1) % PID_COUNT;
        } else {
            // Check if we've been waiting too long for a response
            if (millis() - lastCommandSent > 3000) {
                // Timeout waiting for response, reset and try again
                waitingForResponse = false;
                Serial.println("Response timeout, retrying...");
            }
        }
        
        // Request battery voltage periodically
        static unsigned long lastBatteryRequest = 0;
        if (millis() - lastBatteryRequest > 5000) { // Every 5 seconds
            requestBatteryVoltage();
            lastBatteryRequest = millis();
        }
        
        // Update display with real OBD data
        if (millis() - lastDisplayUpdate >= 500) {
            // Calculate MPG and estimate gear
            currentMPG = calculateMPG(currentMAF, currentSpeed);
            currentGear = estimateGear(currentRPM, currentSpeed);
            
            displayFormattedData();  // Update serial output
            displayTFTData();        // Update TFT display
            logDataToSD();           // Log data to SD card
            updateGearEfficiency();  // Update efficiency tracking
            
            // Save efficiency data to SD card every 5 minutes
            static unsigned long lastEfficiencySave = 0;
            if (millis() - lastEfficiencySave > 300000) { // 5 minutes
                saveEfficiencyToSD();
                lastEfficiencySave = millis();
            }
            
            lastDisplayUpdate = millis();
        }
    }
}
