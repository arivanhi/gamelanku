#include <Dynamixel2Arduino.h>

#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int DXL_DIR_PIN = -1; // OpenRB-150 tidak butuh DIR pin

// Semua baudrate aman untuk OpenRB-150 (maksimal 1 Mbps), urut dari yang paling umum
const uint32_t BAUD_LIST[] = {1000000, 57600, 115200, 500000, 250000, 9600};
const uint8_t BAUD_COUNT = sizeof(BAUD_LIST) / sizeof(BAUD_LIST[0]);

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

int scanRange(uint8_t idStart, uint8_t idEnd, uint8_t maxBaudIndex) {
  int found = 0;

  for (uint8_t proto = 1; proto <= 2; proto++) {
    dxl.setPortProtocolVersion((float)proto);

    for (uint8_t b = 0; b < maxBaudIndex; b++) {
      uint32_t baud = BAUD_LIST[b];
      dxl.begin(baud);
      delay(20);

      DEBUG_SERIAL.print("[Scan] Protocol ");
      DEBUG_SERIAL.print(proto);
      DEBUG_SERIAL.print(".0 | Baud ");
      DEBUG_SERIAL.print(baud);
      DEBUG_SERIAL.print(" | ID ");
      DEBUG_SERIAL.print(idStart);
      DEBUG_SERIAL.print("-");
      DEBUG_SERIAL.println(idEnd);

      for (uint16_t id = idStart; id <= idEnd; id++) {
        if (dxl.ping((uint8_t)id)) {
          found++;
          uint16_t model = dxl.getModelNumber((uint8_t)id);

          int32_t voltRaw = (proto == 1)
            ? dxl.readControlTableItem(PRESENT_VOLTAGE, (uint8_t)id)
            : dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, (uint8_t)id);
          int32_t temp = dxl.readControlTableItem(PRESENT_TEMPERATURE, (uint8_t)id);
          int32_t srl  = dxl.readControlTableItem(STATUS_RETURN_LEVEL, (uint8_t)id);
          int32_t rdt  = dxl.readControlTableItem(RETURN_DELAY_TIME, (uint8_t)id);
          int32_t pos  = dxl.getPresentPosition((uint8_t)id);

          DEBUG_SERIAL.println("  >>> SERVO DITEMUKAN! <<<");
          DEBUG_SERIAL.print("  Protocol            : "); DEBUG_SERIAL.print(proto); DEBUG_SERIAL.println(".0");
          DEBUG_SERIAL.print("  Baudrate            : "); DEBUG_SERIAL.print(baud); DEBUG_SERIAL.println(" bps");
          DEBUG_SERIAL.print("  ID                  : "); DEBUG_SERIAL.println(id);
          DEBUG_SERIAL.print("  Model Number        : "); DEBUG_SERIAL.print(model);
          if (model == 320)      DEBUG_SERIAL.println(" (MX-106 Protocol 1.0)");
          else if (model == 321) DEBUG_SERIAL.println(" (MX-106 Protocol 2.0)");
          else                   DEBUG_SERIAL.println();
          DEBUG_SERIAL.print("  Tegangan            : "); DEBUG_SERIAL.print(voltRaw / 10.0, 1); DEBUG_SERIAL.println(" V");
          DEBUG_SERIAL.print("  Suhu                : "); DEBUG_SERIAL.print(temp); DEBUG_SERIAL.println(" C");
          DEBUG_SERIAL.print("  Posisi (raw)        : "); DEBUG_SERIAL.println(pos);
          DEBUG_SERIAL.print("  Status Return Level : "); DEBUG_SERIAL.println(srl);
          DEBUG_SERIAL.print("  Return Delay Time   : "); DEBUG_SERIAL.println(rdt);

          // Kedipkan LED di bodi servo 3x sebagai konfirmasi fisik
          for (int k = 0; k < 3; k++) {
            dxl.ledOn((uint8_t)id);  delay(150);
            dxl.ledOff((uint8_t)id); delay(150);
          }
        }
      }
    }
  }
  return found;
}

void runFullScan() {
  DEBUG_SERIAL.println("\n==========================================");
  DEBUG_SERIAL.println("   OPENRB-150 DYNAMIXEL SCANNER MULAI");
  DEBUG_SERIAL.println("==========================================");

  // Pastikan FET daya 12V ke port DYNAMIXEL aktif (LED merah DXL menyala)
  pinMode(BDPIN_DXL_PWR_EN, OUTPUT);
  digitalWrite(BDPIN_DXL_PWR_EN, HIGH);
  delay(500); // Tunggu servo selesai boot

  // Tahap 1: Scan cepat ID 0-20 di semua baudrate (<= 1 Mbps)
  int total = scanRange(0, 20, BAUD_COUNT);

  // Tahap 2: Jika belum ketemu, lanjut scan penuh ID 21-252 di baudrate utama
  if (total == 0) {
    DEBUG_SERIAL.println("\nBelum ketemu di ID 0-20. Lanjut scan penuh ID 21-252 (tunggu ~20 detik)...");
    total += scanRange(21, 252, 3); // 1000000, 57600, 115200
  }

  DEBUG_SERIAL.println("------------------------------------------");
  DEBUG_SERIAL.print("SELESAI. Total DYNAMIXEL ditemukan: ");
  DEBUG_SERIAL.println(total);
  DEBUG_SERIAL.println("Ketik huruf apa saja lalu tekan Enter untuk SCAN ULANG.");
  DEBUG_SERIAL.println("==========================================\n");
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL); // Tunggu Serial Monitor dibuka
  runFullScan();
}

void loop() {
  if (DEBUG_SERIAL.available()) {
    while (DEBUG_SERIAL.available()) DEBUG_SERIAL.read();
    runFullScan();
  }
}