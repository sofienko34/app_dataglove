#include <EEPROM.h>

#define NUM_SENSORS 5
#define SAMPLES 10
#define BAUD_RATE 9600
#define TX_DELAY 20          // Задержка между отправками (мс)
#define EEPROM_MAGIC 0x5A    // Флаг валидности калибровки
#define EEPROM_ADDR_MAGIC 0
#define EEPROM_ADDR_DATA 1

const int SENSOR_PINS[NUM_SENSORS] = {A0, A1, A2, A3, A4};

float calMinRaw[NUM_SENSORS] = {0, 0, 0, 0, 0};
float calMaxRaw[NUM_SENSORS] = {1023, 1023, 1023, 1023, 1023};
float calMinOut = 0.0;
float calMaxOut = 100.0;
bool calibrationValid = false;
bool rawMode = false;       
String inputBuffer = "";

void loadCalibrationFromEEPROM();
void saveCalibrationToEEPROM();
float readAverageSensor(int pin);
float calibrateValue(float rawVal, float minRaw, float maxRaw);
void sendData();
void sendRawData();
void processCommand(String cmd);
void transmitByte(char data);
void transmitString(String str);

void setup() {
  Serial.begin(BAUD_RATE);
  loadCalibrationFromEEPROM();
  
  Serial.print("STATUS: ");
  if (calibrationValid) {
    Serial.println("CALIBRATED");
    for (int i = 0; i < NUM_SENSORS; i++) {
      Serial.print("S");
      Serial.print(i);
      Serial.print(": min=");
      Serial.print(calMinRaw[i]);
      Serial.print(" max=");
      Serial.println(calMaxRaw[i]);
    }
  } else {
    Serial.println("UNCALIBRATED");
  }
  Serial.println("READY");
}

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      processCommand(inputBuffer);
      inputBuffer = "";
    } else if (c != '\r') {
      inputBuffer += c;
    }
  }
  
  if (rawMode) {
    sendRawData();
  } else {
    sendData();
  }
  
  delay(TX_DELAY);
}

float readAverageSensor(int pin) {
  long sum = 0;
  for (int i = 0; i < SAMPLES; i++) {
    sum += analogRead(pin);
    delay(1);
  }
  return (float)sum / SAMPLES;
}

float calibrateValue(float rawVal, float minRaw, float maxRaw) {
  if (rawVal < minRaw) rawVal = minRaw;
  if (rawVal > maxRaw) rawVal = maxRaw;
  return calMinOut + (rawVal - minRaw) * (calMaxOut - calMinOut) / (maxRaw - minRaw);
}

void sendData() {
  String data = "";
  for (int i = 0; i < NUM_SENSORS; i++) {
    float raw = readAverageSensor(SENSOR_PINS[i]);
    float cal = calibrateValue(raw, calMinRaw[i], calMaxRaw[i]);
    if (i > 0) data += " ";
    data += "S";
    data += String(i + 1);
    data += ":";
    data += String(cal, 1);
  }
  data += "\n";
  transmitString(data);
}

void sendRawData() {
  String data = "";
  for (int i = 0; i < NUM_SENSORS; i++) {
    float raw = readAverageSensor(SENSOR_PINS[i]);
    if (i > 0) data += " ";
    data += "R";
    data += String(i + 1);
    data += ":";
    data += String((int)raw);
  }
  data += "\n";
  transmitString(data);
}

void processCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  
  Serial.print("CMD: ");
  Serial.println(cmd);
  
  if (cmd == "RAW") {
    rawMode = true;
    Serial.println("OK: RAW_MODE");
    return;
  }
  
  if (cmd == "CAL?") {
    // Запрос текущих коэффициентов
    String resp = "CAL:";
    for (int i = 0; i < NUM_SENSORS; i++) {
      if (i > 0) resp += ",";
      resp += String(calMinRaw[i], 0);
      resp += ",";
      resp += String(calMaxRaw[i], 0);
    }
    Serial.println(resp);
    return;
  }
  
  if (cmd.startsWith("CAL:")) {
    // Парсинг: "CAL:min1,max1,min2,max2,min3,max3,min4,max4,min5,max5"
    String payload = cmd.substring(4);
    int values[10];
    int count = 0;
    int idx = 0;
    while (idx < payload.length() && count < 10) {
      int comma = payload.indexOf(',', idx);
      String token;
      if (comma == -1) {
        token = payload.substring(idx);
        idx = payload.length();
      } else {
        token = payload.substring(idx, comma);
        idx = comma + 1;
      }
      values[count] = token.toInt();
      count++;
    }
    
    if (count == 10) {
      for (int i = 0; i < NUM_SENSORS; i++) {
        calMinRaw[i] = values[i * 2];
        calMaxRaw[i] = values[i * 2 + 1];
        if (calMinRaw[i] >= calMaxRaw[i]) {
          Serial.println("ERROR: INVALID_CALIBRATION");
          return;
        }
      }
      rawMode = false;
      calibrationValid = true;
      saveCalibrationToEEPROM();
      Serial.println("OK: CALIBRATION_SAVED");
    } else {
      Serial.println("ERROR: INVALID_FORMAT");
    }
    return;
  }
  
  if (cmd == "RESET") {
    for (int i = 0; i < NUM_SENSORS; i++) {
      calMinRaw[i] = 0;
      calMaxRaw[i] = 1023;
    }
    calibrationValid = false;
    rawMode = false;
    EEPROM.write(EEPROM_ADDR_MAGIC, 0);
    Serial.println("OK: RESET");
    return;
  }
  
  Serial.println("ERROR: UNKNOWN_COMMAND");
}

void loadCalibrationFromEEPROM() {
  byte magic = EEPROM.read(EEPROM_ADDR_MAGIC);
  if (magic != EEPROM_MAGIC) {
    calibrationValid = false;
    return;
  }
  
  int addr = EEPROM_ADDR_DATA;
  for (int i = 0; i < NUM_SENSORS; i++) {
    // Чтение float (4 байта) из EEPROM
    byte* pMin = (byte*)&calMinRaw[i];
    byte* pMax = (byte*)&calMaxRaw[i];
    for (int j = 0; j < 4; j++) {
      pMin[j] = EEPROM.read(addr++);
    }
    for (int j = 0; j < 4; j++) {
      pMax[j] = EEPROM.read(addr++);
    }
  }
  calibrationValid = true;
}

void saveCalibrationToEEPROM() {
  EEPROM.write(EEPROM_ADDR_MAGIC, EEPROM_MAGIC);
  int addr = EEPROM_ADDR_DATA;
  for (int i = 0; i < NUM_SENSORS; i++) {
    byte* pMin = (byte*)&calMinRaw[i];
    byte* pMax = (byte*)&calMaxRaw[i];
    for (int j = 0; j < 4; j++) {
      EEPROM.write(addr++, pMin[j]);
    }
    for (int j = 0; j < 4; j++) {
      EEPROM.write(addr++, pMax[j]);
    }
  }
}

void transmitByte(char data) {
  
  // Для FS1000A через digitalWrite:
  /*
  digitalWrite(TX_PIN, LOW);  // Start bit
  delayMicroseconds(200);
  for (int bit = 0; bit < 8; bit++) {
    if (data & (1 << bit)) {
      digitalWrite(TX_PIN, HIGH);
    } else {
      digitalWrite(TX_PIN, LOW);
    }
    delayMicroseconds(200);
  }
  digitalWrite(TX_PIN, HIGH);  // Stop bit
  delayMicroseconds(200);
  */
  
  // Для отладки через Serial (ПК) используем стандартную отправку
  Serial.print(data);
}

void transmitString(String str) {
  for (int i = 0; i < str.length(); i++) {
    transmitByte(str[i]);
  }
}