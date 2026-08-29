#include <SPI.h>
#include <mcp_can.h>
#include "EasyNextionLibrary.h"

// Nextion Ekran Sınıfı (Serial Pinleri TX/RX)
EasyNex myNex(Serial);

// CAN Bus Pin Yapılandırması (MCP2515 CS Pini D10)
const int SPI_CS_PIN = 10;
MCP_CAN CAN(SPI_CS_PIN);

// STM32'den Alınan Telemetri Değişkenleri
uint32_t zaman_ms = 0;
uint16_t hiz = 0;
uint8_t  soc = 0;
uint16_t max_temp = 0;

uint16_t pack_voltage = 0;
uint16_t max_cell_v = 0;
uint16_t min_cell_v = 0;
uint16_t kalan_enerji_Wh = 0;

// Yeni Eklenen Akım ve Şarj Durum Değişkenleri (0x102)
int32_t bms_akim_mA = 0;
uint8_t sarj_durum_bayti = 0; // 0: Boşta, 1: Şarj (+), 2: Deşarj (-)

// --- GİRİŞ PİNLERİ (Harici Pull-Down Dirençli Anahtarlar) ---
const int PIN_SW_FAR        = 3;  // D3 -> Far
const int PIN_SW_KORNA      = 4;  // D4 -> Korna
const int PIN_SW_SAG_SINYAL = 5;  // D5 -> Sağ Sinyal
const int PIN_SW_SOL_SINYAL = 6;  // D6 -> Sol Sinyal
const int PIN_SW_SILECEK    = 7;  // D7 -> Silecek
const int PIN_SW_DORTLU     = 9;  // D9 -> Dörtlü Flaşör

// --- ÇIKIŞ PİNLERİ (Röleler) ---
const int PIN_ROLE_SILECEK    = A1; // A1 -> Silecek Rölesi
const int PIN_ROLE_SOL_SINYAL = A2; // A2 -> Sol Sinyal Rölesi
const int PIN_ROLE_SAG_SINYAL = A3; // A3 -> Sağ Sinyal Rölesi
const int PIN_ROLE_KORNA      = A4; // A4 -> Korna Rölesi
const int PIN_ROLE_FAR        = A5; // A5 -> Far Rölesi

unsigned long oncekiZaman = 0;
const long sinyalAraligi = 500;  // Yanıp sönme hızı (ms)
bool sinyalAktif = false;

void setup() {
  // Röle Çıkışları
  pinMode(PIN_ROLE_FAR, OUTPUT);
  pinMode(PIN_ROLE_KORNA, OUTPUT);
  pinMode(PIN_ROLE_SILECEK, OUTPUT);
  pinMode(PIN_ROLE_SOL_SINYAL, OUTPUT);
  pinMode(PIN_ROLE_SAG_SINYAL, OUTPUT);

  // Anahtar Girişleri (Harici pull-down)
  pinMode(PIN_SW_FAR, INPUT);
  pinMode(PIN_SW_KORNA, INPUT);
  pinMode(PIN_SW_SAG_SINYAL, INPUT);
  pinMode(PIN_SW_SOL_SINYAL, INPUT);
  pinMode(PIN_SW_SILECEK, INPUT);
  pinMode(PIN_SW_DORTLU, INPUT);

  // Başlangıçta tüm röleler KAPALI
  digitalWrite(PIN_ROLE_FAR, LOW);
  digitalWrite(PIN_ROLE_KORNA, LOW);
  digitalWrite(PIN_ROLE_SILECEK, LOW);
  digitalWrite(PIN_ROLE_SOL_SINYAL, LOW);
  digitalWrite(PIN_ROLE_SAG_SINYAL, LOW);

  // Nextion Ekranı BAŞLAT
  myNex.begin(9600);

  // CAN BAŞLATICISI
  while (CAN.begin(MCP_ANY, CAN_500KBPS, MCP_8MHZ) != CAN_OK) {
    delay(100);
  }
  CAN.setMode(MCP_NORMAL);
  delay(200);
}

void loop() {
  // ==========================================
  // CAN BUS VERİ ALMA VE İŞLEME
  // ==========================================
  unsigned long rxId;
  unsigned char len = 0;
  unsigned char rxBuf[8];

  if (CAN_MSGAVAIL == CAN.checkReceive()) {
    CAN.readMsgBuf(&rxId, &len, rxBuf);

    // Telemetri Paketi
    if (rxId == 0x100) {
      zaman_ms = (uint32_t)rxBuf[0] | ((uint32_t)rxBuf[1] << 8) | ((uint32_t)rxBuf[2] << 16) | ((uint32_t)rxBuf[3] << 24);
      hiz      = (uint16_t)rxBuf[4] | ((uint16_t)rxBuf[5] << 8);
      soc      = rxBuf[6];
      max_temp = rxBuf[7];

      int sinirlandirilmisHiz = constrain(hiz, 0, 100);
      int gaugeAcisi = map(sinirlandirilmisHiz, 0, 100, 0, 180);

      myNex.writeNum("n0.val", hiz);
      myNex.writeNum("z0.val", gaugeAcisi);
      myNex.writeNum("n1.val", soc);
      myNex.writeNum("n2.val", zaman_ms);
      myNex.writeNum("n4.val", max_temp);

      if (max_temp >= 50) {
        myNex.writeStr("vis p0,1");
      } else {
        myNex.writeStr("vis p0,0");
      }
    }
    // Batarya Paketi
    else if (rxId == 0x101) {
      pack_voltage     = (uint16_t)rxBuf[0] | ((uint16_t)rxBuf[1] << 8);
      max_cell_v       = (uint16_t)rxBuf[2] | ((uint16_t)rxBuf[3] << 8);
      min_cell_v       = (uint16_t)rxBuf[4] | ((uint16_t)rxBuf[5] << 8);
      kalan_enerji_Wh  = (uint16_t)rxBuf[6] | ((uint16_t)rxBuf[7] << 8);

      myNex.writeNum("n3.val", pack_voltage);
      myNex.writeNum("n5.val", min_cell_v);
      myNex.writeNum("n6.val", max_cell_v);
      myNex.writeNum("n7.val", kalan_enerji_Wh);
    }
    // Akım ve Şarj Durum Paketi
    else if (rxId == 0x102) {
      uint32_t raw_akim = (uint32_t)rxBuf[0] | ((uint32_t)rxBuf[1] << 8) | ((uint32_t)rxBuf[2] << 16) | ((uint32_t)rxBuf[3] << 24);
      bms_akim_mA = (int32_t)raw_akim;
      sarj_durum_bayti = rxBuf[4];

      // Akım bilgisi ekrana yazdırma
      char akimStr[16];
      if (sarj_durum_bayti == 1) {
        snprintf(akimStr, sizeof(akimStr), "+%ld", (long)bms_akim_mA);
      } else if (sarj_durum_bayti == 2) {
        snprintf(akimStr, sizeof(akimStr), "-%ld", (long)bms_akim_mA);
      } else {
        snprintf(akimStr, sizeof(akimStr), "0");
      }

      myNex.writeStr("t1.txt", akimStr);
    }
  }

  // ==========================================
  // RÖLELER
  // ==========================================

  // Far
  if (digitalRead(PIN_SW_FAR) == HIGH) {
    digitalWrite(PIN_ROLE_FAR, HIGH);
  } else {
    digitalWrite(PIN_ROLE_FAR, LOW);
  }

  // Korna Kontrolü (D4 -> A4)
  if (digitalRead(PIN_SW_KORNA) == HIGH) {
    digitalWrite(PIN_ROLE_KORNA, HIGH);
  } else {
    digitalWrite(PIN_ROLE_KORNA, LOW);
  }

  // Silecek
  if (digitalRead(PIN_SW_SILECEK) == HIGH) {
    digitalWrite(PIN_ROLE_SILECEK, HIGH);
  } else {
    digitalWrite(PIN_ROLE_SILECEK, LOW);
  }

  // ==========================================
  // SİNYAL VE DÖRTLÜ
  // ==========================================
  unsigned long simdikiZaman = millis();
  if (simdikiZaman - oncekiZaman >= sinyalAraligi) {
    oncekiZaman = simdikiZaman;
    sinyalAktif = !sinyalAktif;
  }

  bool sagSinyalAcik = (digitalRead(PIN_SW_SAG_SINYAL) == HIGH);
  bool solSinyalAcik = (digitalRead(PIN_SW_SOL_SINYAL) == HIGH);
  bool dortluAcik    = (digitalRead(PIN_SW_DORTLU) == HIGH);

  int sinyalRoleDurumu = sinyalAktif ? HIGH : LOW;

  if (dortluAcik) {
    digitalWrite(PIN_ROLE_SOL_SINYAL, sinyalRoleDurumu);
    digitalWrite(PIN_ROLE_SAG_SINYAL, sinyalRoleDurumu);
  }
  else if (sagSinyalAcik && !solSinyalAcik) {
    digitalWrite(PIN_ROLE_SAG_SINYAL, sinyalRoleDurumu);
    digitalWrite(PIN_ROLE_SOL_SINYAL, LOW);
  }
  else if (solSinyalAcik && !sagSinyalAcik) {
    digitalWrite(PIN_ROLE_SOL_SINYAL, sinyalRoleDurumu);
    digitalWrite(PIN_ROLE_SAG_SINYAL, LOW);
  }
  else {
    digitalWrite(PIN_ROLE_SOL_SINYAL, LOW);
    digitalWrite(PIN_ROLE_SAG_SINYAL, LOW);
  }
}
