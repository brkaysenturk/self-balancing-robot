// ================================================================
//  ROBOT ELDIVENI - VERICI (ESP32 DevKit + MPU6050 + ESP-NOW)
//
//  Hareket -> Komut
//    El duz             -> DUR
//    El asagi (bilek)   -> ILERI
//    El yukari (bilek)  -> GERI
//    Bilek saga cevir   -> SAG
//    Bilek sola cevir   -> SOL
//
//  MPU eldivenin ustune HANGI YONDE takilirsa takilsin calisir:
//  ilk acilista "ogretme kalibrasyonu" yapilir ve hafizaya kaydedilir.
//
//  Serial Monitor: 115200 baud
//    s + Enter  -> sifirlama (eli duz tut)
//    k + Enter  -> ogretme kalibrasyonunu bastan yap
//  Buton (GPIO25-GND): kisa bas = sifirlama, 2 sn bas = ogretme kalibrasyonu
//
//  Kart: ESP32 Dev Module, "esp32 by Espressif" 3.x / 4.x
// ================================================================
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <Preferences.h>

// ---------------- PINLER ----------------
#define SDA_PIN 32
#define SCL_PIN 33
#define BTN_PIN 25

// ---------------- AYARLAR ----------------
// Sartname: final testten sonra esik/algoritma DEGISTIRILEMEZ.
// Denemelerde ayarla, sonra sabitle.
const float ESIK_ILERI = 30.0;   // derece: el bu kadar asagi inince ILERI
const float ESIK_GERI  = 25.0;   // derece: el bu kadar yukari kalkinca GERI
const float ESIK_SAG   = 30.0;   // derece: bilek bu kadar saga donunce SAG
const float ESIK_SOL   = 30.0;   // derece: bilek bu kadar sola donunce SOL
const float HISTEREZIS = 8.0;    // komuttan cikmak icin esik - bu kadar (titremeyi onler)
const uint32_t ONAY_MS = 250;    // hareket bu kadar surerse komut kabul edilir
const uint32_t GONDER_MS = 50;   // 20 Hz gonderim
const uint32_t EKRAN_MS  = 250;  // Serial Monitor'e 4 Hz durum yazisi
const uint8_t  WIFI_KANAL = 1;   // robot ESP ile AYNI olmali

// Broadcast (robot Kanal 1'de 8-bayt + XOR checksum dogrulamali alir)
uint8_t robotMac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// ---------------- KOMUT / PAKET ----------------
enum Komut : uint8_t { DUR = 0, ILERI = 1, GERI = 2, SOL = 3, SAG = 4 };
const char* KOMUT_AD[] = {"DUR", "ILERI", "GERI", "SOL", "SAG"};
const char* ROBOT_YAZI[] = {
  "DURUYOR (dengede bekliyor)",
  "ILERI gidiyor (~0,5 m)",
  "GERI gidiyor (~0,5 m)",
  "SOLA donuyor (~90 derece)",
  "SAGA donuyor (~90 derece)"
};

// Robot tarafindaki GlovePacket_t ile AYNI 8-byte struct
typedef struct __attribute__((packed)) {
  uint8_t  command_id;      // 0=DUR 1=ILERI 2=GERI 3=SOL 4=SAG
  int8_t   hand_pitch_deg;  // + asagi / - yukari (-90..+90 derece)
  int8_t   hand_roll_deg;   // + sag / - sol (-90..+90 derece)
  uint8_t  checksum;        // XOR dogrulama bayti
  uint32_t sequence_num;    // paket sayaci
} Paket;

// ---------------- 3B VEKTOR YARDIMCILARI ----------------
struct V3 { float x, y, z; };
V3 topla(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 cikar(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 carp(V3 a, float k) { return {a.x * k, a.y * k, a.z * k}; }
float nokta(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V3 capraz(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
float boy(V3 a) { return sqrtf(nokta(a, a)); }
V3 birim(V3 a) { float n = boy(a); return n > 1e-6f ? carp(a, 1.0f / n) : V3{0, 0, 1}; }

// ---------------- DURUM ----------------
const uint8_t MPU = 0x68;
Preferences hafiza;

V3 g = {0, 0, 1};        // filtrelenmis "yukari" yonu (sensor ekseninde)
V3 gyroOfset = {0, 0, 0};
V3 g0 = {0, 0, 1};       // el DUZ iken yukari yonu
V3 dAsagi, dSag;         // ogretme kalibrasyonunda kaydedilen pozlar
V3 e1, e2;               // ileri/geri ve sag/sol eksenleri
bool kalibreVar = false;

float pitch = 0, roll = 0;
Komut aktif = DUR, aday = DUR;
uint32_t adayZaman = 0, sonGonder = 0, sonEkran = 0, sayac = 0, sonOkuma = 0;
uint8_t adimNo = 0;
bool mpuHata = false;
esp_err_t sonGonderErr = ESP_OK;

// ================================================================
//  MPU6050
// ================================================================
void mpuYaz(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU); Wire.write(reg); Wire.write(val); Wire.endTransmission();
}

bool mpuBaslat() {
  Wire.beginTransmission(MPU);
  if (Wire.endTransmission() != 0) return false;
  mpuYaz(0x6B, 0x01);  // uyandir, gyro saatini kullan
  mpuYaz(0x1A, 0x03);  // dijital filtre ~44 Hz
  mpuYaz(0x1B, 0x00);  // gyro +-250 derece/sn
  mpuYaz(0x1C, 0x00);  // ivme +-2g
  return true;
}

bool mpuOku(V3 &a, V3 &w) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU, (uint8_t)14) != 14) return false;
  int16_t r[7];
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    r[i] = (int16_t)((hi << 8) | lo);
  }
  a = {r[0] / 16384.0f, r[1] / 16384.0f, r[2] / 16384.0f};          // g
  const float k = (PI / 180.0f) / 131.0f;                            // rad/sn
  w = {r[4] * k, r[5] * k, r[6] * k};
  return true;
}

// Tamamlayici filtre: gyro (hizli, kayar) + ivme (yavas, kaymaz)
void filtre(V3 a, V3 wHam, float dt) {
  V3 w = cikar(wHam, gyroOfset);
  V3 tahmin = cikar(g, carp(capraz(w, g), dt));   // dg/dt = -w x g
  float an = boy(a);
  V3 aB = an > 0.1f ? carp(a, 1.0f / an) : g;
  float alfa = (fabsf(an - 1.0f) < 0.15f) ? 0.98f : 0.995f;  // sarsintida ivmeye az guven
  g = birim(topla(carp(tahmin, alfa), carp(aB, 1.0f - alfa)));
}

// Okuma + filtre, ~200 Hz
bool sensorGuncelle(V3 *wCikis = nullptr) {
  V3 a, w;
  if (!mpuOku(a, w)) { mpuHata = true; return false; }
  mpuHata = false;
  uint32_t simdi = micros();
  float dt = (simdi - sonOkuma) * 1e-6f;
  sonOkuma = simdi;
  if (dt <= 0 || dt > 0.1f) dt = 0.005f;
  filtre(a, w, dt);
  if (wCikis) *wCikis = cikar(w, gyroOfset);
  return true;
}

// ================================================================
//  ESP-NOW
// ================================================================
void paketGonder(Komut k) {
  Paket p;
  p.command_id     = (uint8_t)k;
  p.hand_pitch_deg = (int8_t)lroundf(constrain(pitch, -90.0f, 90.0f));
  p.hand_roll_deg  = (int8_t)lroundf(constrain(roll,  -90.0f, 90.0f));
  p.sequence_num   = ++sayac;
  p.checksum       = (uint8_t)(p.command_id ^
                               (uint8_t)p.hand_pitch_deg ^
                               (uint8_t)p.hand_roll_deg ^
                               (uint8_t)(p.sequence_num & 0xFFU));
  sonGonderErr = esp_now_send(robotMac, (uint8_t*)&p, sizeof(p));
}

// Kalibrasyon sirasinda robot hep DUR alsin
void durGonderGerekirse() {
  if (millis() - sonGonder >= GONDER_MS) { sonGonder = millis(); paketGonder(DUR); }
}

void espNowBaslat() {
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.STA.begin();
  WiFi.setSleep(false);
  WiFi.disconnect(false, true);
  delay(100);
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_KANAL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  uint8_t ch = 0;
  wifi_second_chan_t ch2 = WIFI_SECOND_CHAN_NONE;
  esp_wifi_get_channel(&ch, &ch2);
  Serial.printf("Eldiven MAC: %s | Kanal: %u\n", WiFi.macAddress().c_str(), (unsigned)ch);

  if (esp_now_init() != ESP_OK) { Serial.println("HATA: ESP-NOW baslamadi"); while (1) delay(1000); }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, robotMac, 6);
  peer.channel = WIFI_KANAL;
  peer.ifidx = WIFI_IF_STA;
  peer.encrypt = false;
  if (esp_now_add_peer(&peer) != ESP_OK) Serial.println("HATA: robot eklenemedi");
}

// ================================================================
//  KALIBRASYON
// ================================================================
void eksenleriKur() {
  // e1: el asagi inince "yukari" vektorunun kaydigi yon (g0'a dik)
  e1 = birim(cikar(dAsagi, carp(g0, nokta(dAsagi, g0))));
  // e2: bilek saga donunce kaydigi yon (g0'a ve e1'e dik)
  V3 t = cikar(dSag, carp(g0, nokta(dSag, g0)));
  t = cikar(t, carp(e1, nokta(t, e1)));
  e2 = birim(t);
}

// Eli duz tut: sifir noktasi + gyro ofseti
void sifirla() {
  Serial.println();
  Serial.println(">> SIFIRLAMA: elini DUZ ve SABIT tut (2 sn)...");
  V3 aTop = {0, 0, 0}, wTop = {0, 0, 0};
  int n = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 2000) {
    V3 a, w;
    if (mpuOku(a, w)) { aTop = topla(aTop, a); wTop = topla(wTop, w); n++; }
    durGonderGerekirse();
    delay(5);
  }
  if (n == 0) { Serial.println("HATA: MPU6050 okunamiyor!"); return; }
  g0 = birim(carp(aTop, 1.0f / n));
  gyroOfset = carp(wTop, 1.0f / n);
  g = g0;
  sonOkuma = micros();
  if (kalibreVar) eksenleriKur();
  aktif = DUR; aday = DUR;
  Serial.println(">> Sifirlama tamam.");
}

// Kullanici bir poza gecip tutana kadar bekler, o pozun yonunu dondurur
bool pozOgren(const char* mesaj, V3 &sonuc) {
  Serial.println(mesaj);
  uint32_t t0 = millis(), sabitBaslangic = 0;
  while (millis() - t0 < 15000) {
    V3 w = {0, 0, 0};
    durGonderGerekirse();
    if (!sensorGuncelle(&w)) { delay(5); continue; }
    float aci = acosf(constrain(nokta(g, g0), -1.0f, 1.0f)) * 180.0f / PI;
    bool sabit = boy(w) < 0.35f;   // el neredeyse durmus
    if (aci > 25.0f && sabit) {
      if (sabitBaslangic == 0) sabitBaslangic = millis();
      if (millis() - sabitBaslangic > 600) {
        // 0,5 sn ortalama al
        V3 top = {0, 0, 0}; int n = 0;
        uint32_t t1 = millis();
        while (millis() - t1 < 500) { sensorGuncelle(); top = topla(top, g); n++; durGonderGerekirse(); delay(5); }
        sonuc = birim(carp(top, 1.0f / n));
        Serial.printf("   Kaydedildi (%.0f derece).\n", aci);
        return true;
      }
    } else {
      sabitBaslangic = 0;
    }
    delay(5);
  }
  Serial.println("   Zaman asimi! Hareketi daha belirgin yap.");
  return false;
}

// El duz -> el asagi -> bilek saga. Bir kez yapilir, hafizaya kaydedilir.
void ogretmeKalibrasyonu() {
  Serial.println();
  Serial.println("=========== OGRETME KALIBRASYONU ===========");
  kalibreVar = false;
  while (true) {
    sifirla();
    V3 a, s;
    if (!pozOgren(">> 1/2: Elini ASAGI indir (ILERI hareketi) ve TUT...", a)) continue;
    Serial.println("   Elini tekrar DUZ getir.");
    delay(1500);
    if (!pozOgren(">> 2/2: Bilegini SAGA cevir (SAG hareketi) ve TUT...", s)) continue;

    // Iki hareket birbirine cok benziyorsa tekrar
    V3 pa = birim(cikar(a, carp(g0, nokta(a, g0))));
    V3 ps = birim(cikar(s, carp(g0, nokta(s, g0))));
    if (fabsf(nokta(pa, ps)) > 0.7f) {
      Serial.println("   HATA: ILERI ve SAG hareketi cok benziyor. Tekrar deniyoruz.");
      continue;
    }
    dAsagi = a; dSag = s;
    hafiza.putBytes("asagi", &dAsagi, sizeof(V3));
    hafiza.putBytes("sag", &dSag, sizeof(V3));
    hafiza.putBool("var", true);
    kalibreVar = true;
    Serial.println("   Elini DUZ getir.");
    delay(1500);
    sifirla();
    Serial.println("=========== KALIBRASYON KAYDEDILDI ===========");
    return;
  }
}

// ================================================================
//  KOMUT KARARI
// ================================================================
Komut komutBul(float p, float r) {
  float eI = ESIK_ILERI, eG = ESIK_GERI, eS = ESIK_SAG, eL = ESIK_SOL;
  if (aktif == ILERI) eI -= HISTEREZIS;
  if (aktif == GERI)  eG -= HISTEREZIS;
  if (aktif == SAG)   eS -= HISTEREZIS;
  if (aktif == SOL)   eL -= HISTEREZIS;

  // Her hareketin esige orani; >= 1 ise esik asildi. En baskin olan kazanir.
  float oran[5] = {0, p / eI, -p / eG, -r / eL, r / eS};
  Komut en = DUR; float enBuyuk = 1.0f;
  for (int i = 1; i < 5; i++) if (oran[i] >= enBuyuk) { enBuyuk = oran[i]; en = (Komut)i; }
  return en;
}

// ================================================================
//  BUTON + SERIAL KOMUTLARI
// ================================================================
void girisKontrol() {
  static uint32_t basmaZamani = 0;
  static bool basili = false;
  bool simdi = digitalRead(BTN_PIN) == LOW;
  if (simdi && !basili) { basili = true; basmaZamani = millis(); }
  if (!simdi && basili) {
    basili = false;
    uint32_t sure = millis() - basmaZamani;
    if (sure > 2000) ogretmeKalibrasyonu();
    else if (sure > 50) sifirla();
  }
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's' || c == 'S') sifirla();
    if (c == 'k' || c == 'K') ogretmeKalibrasyonu();
  }
}

// ================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n===== ROBOT ELDIVENI =====");
  pinMode(BTN_PIN, INPUT_PULLUP);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  while (!mpuBaslat()) {
    Serial.println("HATA: MPU6050 bulunamadi! VCC-3V3, GND, SDA-32, SCL-33 kontrol et.");
    delay(2000);
  }
  Serial.println("MPU6050 bulundu.");

  espNowBaslat();

  hafiza.begin("eldiven", false);
  if (hafiza.getBool("var", false)) {
    hafiza.getBytes("asagi", &dAsagi, sizeof(V3));
    hafiza.getBytes("sag", &dSag, sizeof(V3));
    kalibreVar = true;
    Serial.println("Kayitli kalibrasyon bulundu.");
    sifirla();
  } else {
    Serial.println("Kayitli kalibrasyon yok, ogretme kalibrasyonu basliyor.");
    ogretmeKalibrasyonu();
  }
  Serial.println("\nHAZIR. Komutlar: s = sifirla, k = kalibrasyonu yeniden yap\n");
}

void loop() {
  girisKontrol();

  if (sensorGuncelle()) {
    float c = nokta(g, g0);
    pitch = atan2f(nokta(g, e1), c) * 180.0f / PI;   // + asagi, - yukari
    roll  = atan2f(nokta(g, e2), c) * 180.0f / PI;   // + sag,   - sol
  }

  // Sensor koptuysa guvenlik icin DUR
  Komut yeni = mpuHata ? DUR : komutBul(pitch, roll);
  if (yeni != aday) { aday = yeni; adayZaman = millis(); }
  if (aday != aktif && (millis() - adayZaman >= ONAY_MS || aday == DUR)) {
    aktif = aday;
    if (aktif != DUR) adimNo++;
    Serial.printf(">>> KOMUT: %-5s  ->  ROBOT: %s\n", KOMUT_AD[aktif], ROBOT_YAZI[aktif]);
  }

  if (millis() - sonGonder >= GONDER_MS) { sonGonder = millis(); paketGonder(aktif); }

  if (millis() - sonEkran >= EKRAN_MS) {
    sonEkran = millis();
    if (mpuHata) Serial.println("!!! MPU6050 OKUNAMIYOR - robota DUR gonderiliyor");
    else if (sonGonderErr == ESP_OK) Serial.printf("ileri/geri: %+6.1f   sag/sol: %+6.1f   |  %s | TX:OK\n", pitch, roll, KOMUT_AD[aktif]);
    else Serial.printf("ileri/geri: %+6.1f   sag/sol: %+6.1f   |  %s | TX:ERR(%d)\n", pitch, roll, KOMUT_AD[aktif], (int)sonGonderErr);
  }

  delay(5);
}
