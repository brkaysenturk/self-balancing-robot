// ================================================================
//  ROBOT ALICI TEST - Robottaki ESP32'ye yukle
//  Eldivenden gelen komutlari Serial Monitor'e yazar (115200 baud).
//  Calistigini gorunce TODO kismina kendi motor/denge kodunu bagla.
// ================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

const uint8_t WIFI_KANAL = 1;          // eldivenle AYNI
const uint32_t ZAMAN_ASIMI_MS = 300;   // bu kadar paket gelmezse DUR

// Robot tarafindaki GlovePacket_t ile AYNI 8-byte struct
typedef struct __attribute__((packed)) {
  uint8_t  command_id;      // 0=DUR 1=ILERI 2=GERI 3=SOL 4=SAG
  int8_t   hand_pitch_deg;  // + asagi / - yukari (-90..+90 derece)
  int8_t   hand_roll_deg;   // + sag / - sol (-90..+90 derece)
  uint8_t  checksum;        // XOR dogrulama bayti
  uint32_t sequence_num;    // paket sayaci
} Paket;

const char* KOMUT_AD[] = {"DUR", "ILERI", "GERI", "SOL", "SAG"};
volatile uint8_t  gelenKomut = 0;
volatile int8_t   gelenPitch = 0, gelenRoll = 0;
volatile uint32_t gelenSira = 0, sonPaket = 0;

bool checksumDogrula(const Paket &p) {
  uint8_t beklenen = (uint8_t)(p.command_id ^
                               (uint8_t)p.hand_pitch_deg ^
                               (uint8_t)p.hand_roll_deg ^
                               (uint8_t)(p.sequence_num & 0xFFU));
  return p.checksum == beklenen;
}

void alindi(const esp_now_recv_info_t *info, const uint8_t *veri, int len) {
  if (len != sizeof(Paket)) return;
  Paket p; memcpy(&p, veri, sizeof(p));
  if (p.command_id > 4) return;
  if (!checksumDogrula(p)) return;
  gelenKomut = p.command_id;
  gelenPitch = p.hand_pitch_deg;
  gelenRoll  = p.hand_roll_deg;
  gelenSira  = p.sequence_num;
  sonPaket   = millis();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(WIFI_KANAL, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  Serial.print("Robot MAC: "); Serial.println(WiFi.macAddress());
  if (esp_now_init() != ESP_OK) { Serial.println("HATA: ESP-NOW baslamadi"); while (1) delay(1000); }
  esp_now_register_recv_cb(alindi);
}

void loop() {
  bool bagli = millis() - sonPaket < ZAMAN_ASIMI_MS;
  uint8_t k = bagli ? gelenKomut : 0;      // baglanti koptu -> DUR

  static uint8_t oncekiK = 255;
  if (k != oncekiK) {
    Serial.printf("%s komut: %-5s (pitch=%+d roll=%+d sira=%lu)\n",
                  bagli ? "[BAGLI]" : "[KOPTU]", KOMUT_AD[k],
                  (int)gelenPitch, (int)gelenRoll, (unsigned long)gelenSira);
    oncekiK = k;
  }

  // TODO (robot kodu):
  //  - Yeni adim numarasi gelince enkoderleri sifirla.
  //  - ILERI/GERI: ~0,5 m gidince kendiliginden dur (komut hala gelse bile).
  //  - SOL/SAG:    ~90 derece donunce kendiliginden dur.
  //  - DUR gelirse ya da baglanti koparsa hemen dur, dengede bekle.
  delay(5);
}
