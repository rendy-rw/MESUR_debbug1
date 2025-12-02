/*
 * SEISMIC NODE - EXPERIMENT EDITION (v6.1)
 * Fitur: Self-Reporting RSSI (Downlink Quality)
 * Menambahkan info "&rssi=-xx" pada setiap pesan status.
 */

#include <SPI.h>
#include <LoRa.h>
#include <Adafruit_ADS1X15.h>

// --- CONFIG ---
ADC_MODE(ADC_VCC); 
#define SS_PIN    15
#define RST_PIN   2
#define DIO0_PIN  3
#define BUZZER_PIN 0

#define LORA_FREQ 433E6  
#define LORA_SF   7      
#define LORA_BW   125E3  
#define LORA_SYNC 0x34   

const uint8_t MY_NODE_ID = 1; 

#define SLEEP_SEC 600     
#define COMMAND_WAIT 15000 
#define QUEUE_WAIT 90000   

#define BUFFER_SIZE 2000 
int16_t seismicBuffer[BUFFER_SIZE];
int sampleCount = 0;

unsigned long epochTime = 0;
unsigned long millisAtSync = 0;
bool isTimeSynced = false;
unsigned long recordingStartTime = 0;
bool ads_connected = false;
int lastRssi = 0; // Variabel untuk menyimpan RSSI terakhir

Adafruit_ADS1115 adc;

// --- PROTOTYPE ---
void beep(int qty, int ms, int freq = 3500);
void setup_pins();
void go_to_sleep();
void execute_acquisition_cycle();
void do_send_data();
void send_protocol_message(String msg);

// ==========================================
//               SETUP UTAMA
// ==========================================
void setup() {
  Serial.begin(115200, SERIAL_8N1, SERIAL_TX_ONLY);
  Serial.print("\n\n--- NODE "); Serial.print(MY_NODE_ID); Serial.println(" BOOT: EXPERIMENT ---");
  
  setup_pins();
  beep(1, 150, 3500); 

  // 1. INIT LORA
  digitalWrite(RST_PIN, LOW); delay(10); digitalWrite(RST_PIN, HIGH); delay(10);
  LoRa.setPins(SS_PIN, RST_PIN, DIO0_PIN);
  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("ERR: LoRa Failed!");
    beep(3, 100, 1000); go_to_sleep();
  }
  
  LoRa.setSpreadingFactor(LORA_SF);
  LoRa.setSignalBandwidth(LORA_BW);
  LoRa.setSyncWord(LORA_SYNC);
  LoRa.enableCrc();

  // 2. INIT ADS
  if(!adc.begin()) {
    Serial.println("ERR: ADS1115 Missing!");
    ads_connected = false;
    beep(5, 50, 1000);
  } else {
    ads_connected = true;
    adc.setGain(GAIN_SIXTEEN);
    adc.setDataRate(RATE_ADS1115_860SPS);
  }

  // 3. FASE 1: REQUEST WAKTU
  // (RSSI belum ada karena belum terima paket, kirim 0)
  int sysV = ESP.getVcc(); 
  String msg = "<" + String(MY_NODE_ID) + ">stat=TIME_REQ"; 
  send_protocol_message(msg);
  Serial.println("Sent TIME_REQ...");

  unsigned long start = millis();
  while(millis() - start < COMMAND_WAIT) {
    yield(); 
    int pSize = LoRa.parsePacket();
    if (pSize) {
      // [BARU] Tangkap RSSI Downlink
      lastRssi = LoRa.packetRssi();
      
      String cmd = "";
      while(LoRa.available()) cmd += (char)LoRa.read();
      
      int idx = cmd.indexOf("TIME:");
      if (idx >= 0) {
        String tStr = cmd.substring(idx + 5);
        epochTime = strtoul(tStr.c_str(), NULL, 10);
        millisAtSync = millis(); 
        isTimeSynced = true;
        beep(2, 50, 4500); 
        Serial.print("Synced! RSSI: "); Serial.println(lastRssi);
        break;
      }
    }
  }

  if(isTimeSynced) delay(3000);

  // 4. FASE 2: POLLING
  // Kirim POLL beserta RSSI terakhir yang didapat dari TIME_REQ
  String msgPoll = "<" + String(MY_NODE_ID) + ">sys=" + String(sysV) + "&stat=POLL";
  send_protocol_message(msgPoll);
  Serial.println("Sent POLL...");

  start = millis();
  while(millis() - start < COMMAND_WAIT) {
    yield();
    int pSize = LoRa.parsePacket();
    if (pSize) {
      lastRssi = LoRa.packetRssi(); // Update RSSI jika ada perintah baru
      
      String cmd = "";
      while(LoRa.available()) cmd += (char)LoRa.read();
      
      String myTag = "<" + String(MY_NODE_ID) + ">";
      if (cmd.indexOf(myTag) >= 0 || cmd.indexOf("<BROADCAST>") >= 0) {
          
          if (cmd.indexOf("ACQ_AT:") >= 0) {
              // Parse ACQ_AT logic (simplified for brevity)
              int idxAt = cmd.indexOf("ACQ_AT:");
              String tStr = cmd.substring(idxAt + 7);
              unsigned long targetEpoch = strtoul(tStr.c_str(), NULL, 10);
              unsigned long current = isTimeSynced ? (epochTime + ((millis()-millisAtSync)/1000)) : 0;
              long wait = targetEpoch - current;
              
              if (wait > 0 && wait < 120) {
                  Serial.print("Scheduled in: "); Serial.print(wait); Serial.println("s");
                  beep(2, 100, 4500);
                  delay(wait * 1000);
                  execute_acquisition_cycle();
                  break;
              }
          }
          else if(cmd.indexOf("ACQ_START") >= 0) {
            beep(2, 80, 4500); 
            execute_acquisition_cycle(); 
            break; 
          }
      }
    }
  }

  go_to_sleep();
}

void loop() {} 

// ==========================================
//      LOGIKA AKUISISI
// ==========================================

void execute_acquisition_cycle() {
  // A. SAFETY CHECK: Jika sensor mati, jangan rekam
  if (!ads_connected) {
      Serial.println("ABORT: Sensor not connected!");
      return; 
  }

  // 1. Hitung Waktu Mulai (T0)
  unsigned long t0_now = isTimeSynced ? 
      (epochTime + ((millis() - millisAtSync)/1000)) : 0;
  recordingStartTime = t0_now;

  // 2. REKAM DATA (Simultaneous Acquisition)
  Serial.println("1. Recording...");
  unsigned long end = millis() + 5000;
  sampleCount = 0;

  // Loop Perekaman
  while(millis() < end) {
    yield(); // WDT Fix
    if (sampleCount < BUFFER_SIZE) {
        seismicBuffer[sampleCount] = adc.readADC_Differential_0_1();
        sampleCount++;
    } else { 
        break; 
    }
  }
  Serial.print("2. Done. Samples: "); Serial.println(sampleCount);

  // 3. LAPOR KESIAPAN (READY)
  delay(1000); // Stabilisasi
  String readyMsg = "<" + String(MY_NODE_ID) + ">stat=READY&len=" + String(sampleCount);
  send_protocol_message(readyMsg);
  
  Serial.println("3. Sent READY. Waiting for FETCH command...");
  
// --- PERSIAPAN FILTER IDENTITAS ---
  // Kita format MY_NODE_ID (int) menjadi String "001", "002", dst.
  char idStr[4];
  sprintf(idStr, "%03d", MY_NODE_ID); // 1 -> "001"
  
  // Susun Tag Lengkap: <SEISMIC_NODE_001>
  String myTargetTag = "<SEISMIC_NODE_" + String(idStr) + ">";
  
  Serial.print("Listening for: "); Serial.println(myTargetTag);

  // C. LOOP MENUNGGU GILIRAN (QUEUE WAIT)
  unsigned long waitStart = millis();
  bool dataSent = false;

  while(millis() - waitStart < QUEUE_WAIT) {
     yield();
     int pSize = LoRa.parsePacket();
     if (pSize) {
         String cmd = "";
         while(LoRa.available()) cmd += (char)LoRa.read();
         
         // --- LOGIKA FILTER BARU ---
         // 1. Cek apakah pesan mengandung ID Panjang saya? (<SEISMIC_NODE_001>)
         // 2. Cek apakah perintahnya FETCH?
         if (cmd.indexOf(myTargetTag) >= 0 && cmd.indexOf("FETCH") >= 0) {
             
             Serial.println("4. FETCH Received for ME! Sending...");
             beep(3, 50, 4500); 
             do_send_data(); 
             dataSent = true;
             break; 
         } else if (cmd.indexOf("FETCH") >= 0) {
             // Debugging: Ada FETCH tapi bukan buat saya
             Serial.println("Ignored FETCH (Not my ID)");
         }
     }
  }

  if (!dataSent) Serial.println("Timeout waiting for FETCH.");
}

// ==========================================
//      PENGIRIMAN
// ==========================================

void do_send_data() {
  // Kirim T0 + RSSI
  String metaMsg = "<" + String(MY_NODE_ID) + ">stat=SESSION&t0=" + String(recordingStartTime);
  send_protocol_message(metaMsg);
  delay(1500);

  // Kirim Stream (Hex)
  // Catatan: Stream Hex TIDAK menyertakan RSSI di dalamnya agar efisien
  // Kita gunakan RSSI dari pesan stat=READY sebagai referensi sesi ini.
  String nodeHeader = "<" + String(MY_NODE_ID) + ">"; 
  uint8_t packetSequence = 0; 
  const int SAMPLES_PER_CHUNK = 50; 
  int currentIndex = 0;
  
  while (currentIndex < sampleCount) {
    LoRa.beginPacket();
    LoRa.print(nodeHeader); 
    if (packetSequence < 0x10) LoRa.print("0"); LoRa.print(packetSequence, HEX);
    
    for (int i = 0; i < SAMPLES_PER_CHUNK; i++) {
        if (currentIndex < sampleCount) {
            int16_t val = seismicBuffer[currentIndex];
            uint8_t b1 = val & 0xFF;
            uint8_t b2 = (val >> 8) & 0xFF;
            if (b1 < 0x10) LoRa.print("0"); LoRa.print(b1, HEX);
            if (b2 < 0x10) LoRa.print("0"); LoRa.print(b2, HEX);
            currentIndex++;
        } else { break; }
    }
    LoRa.endPacket();
    packetSequence++;
    delay(1500); 
    yield();
  }
  
  beep(1, 800, 3500); 
}

// --- UTILS (MODIFIED FOR RSSI) ---
void send_protocol_message(String msg) {
    // SISIPKAN RSSI TERAKHIR KE PESAN
    String msgWithRssi = msg + "&rssi=" + String(lastRssi);
    
    char buf[100]; 
    msgWithRssi.toCharArray(buf, 100);
    
    LoRa.beginPacket(); 
    LoRa.write((uint8_t*)buf, strlen(buf)); 
    LoRa.endPacket();
    
    Serial.print("Sent: "); Serial.println(msgWithRssi);
}

void beep(int qty, int ms, int freq) {
  for(int i=0; i<qty; i++) {
    tone(BUZZER_PIN, freq); delay(ms);
    noTone(BUZZER_PIN); digitalWrite(BUZZER_PIN, HIGH); 
    if(qty > 1) delay(100);
  }
}

void setup_pins() {
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, HIGH);
  pinMode(RST_PIN, OUTPUT); digitalWrite(RST_PIN, HIGH); delay(10);
}

void go_to_sleep() {
  Serial.println("Sleep.");
  tone(BUZZER_PIN, 4500); delay(100); noTone(BUZZER_PIN); digitalWrite(BUZZER_PIN, HIGH);
  LoRa.sleep();
  ESP.deepSleep(SLEEP_SEC * 1000000ULL, WAKE_RF_DISABLED); 
}