// Akar Siaga v4 - ESP32 DevKit V1 (tanpa Bluetooth)
// Jaringan: AP  = alat membuat WiFi "AkarSiaga-XXXX" (default, sandi akarsiaga123)
//           STA = masuk WiFi router; bila server diisi, data disinkronkan ke server (Cloud)
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiUdp.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <DHT.h>
#include <Preferences.h>
#include <sys/time.h>

// ---------- PIN DEFINITION ----------
#define PIN_SOIL   34
#define PIN_RELAY  22   // Relay di GPIO 22 (Aman, Low Trigger)
#define PIN_FLOAT  27   // Float switch ke GND
#define PIN_DHT    4
#define PIN_BUZZER 21   // Buzzer di GPIO 21 (Aman, Low Trigger)
#define PIN_LED_M  32   // LED Merah di GPIO 32 (dengan resistor 220 Ohm)
#define PIN_LED_B  33   // LED Biru di GPIO 33 (dengan resistor 220 Ohm)
#define PIN_BTN    13   // Push button ke GND
#define PIN_LED_BASAH  25  // LED Hijau: tanah basah (resistor 220 Ohm)
#define PIN_LED_KERING 26  // LED Kuning: tanah tidak basah (resistor 220 Ohm)
#define MAX_PUMP_MS 60000UL
#define FW_VER "5.2"

enum { NET_AP = 1, NET_STA = 2 };
struct Sched { uint8_t en, h, m, dur, days; };

DHT *dht;
Preferences prefs;
WebServer server(80);
WiFiUDP udp;

int netMode = NET_AP, activeNet = NET_AP;
String staSsid, staPass, apSsid, apPass = "akarsiaga123", devName = "Akar Siaga", cloudUrl, cloudKey;
long tzOff = 25200;
Sched sch[4];
long lastSchedKey = -1;
unsigned long restartAt = 0;

bool autoMode = true, pumpOn = false, sensorOk = true, hasRun = false;
int minSoil = 55, runSec = 5, waitSec = 60, rawDry = 3000, rawWet = 1300;
int manRun = 30, maxDay = 0, skipAbove = 85, flowMl = 30, buzzOn = 1, qs = 22, qe = 6;
int fpol = 0, hT = 0, hB = 10, dhtType = 11, cloudOn = 0;

unsigned long totSec = 0;
int nw1 = 0, nw2 = 0, tankCap = 0;               
unsigned long tankBase = 0, pauseUntil = 0;      
int dhtFail = 0;                                 
unsigned long lastWifiTry = 0;
int dayCount = 0; long dayKey = -1;
volatile int cloudState = 0;                      

int soilPct = 0, rawSoil = 0, hum = 0;
float temp = -99;
unsigned long pumpStart = 0, pumpLimit = 0, lastRun = 0, lastSense = 0, lastBeep = 0;

void handleCmd(String s);
void readSensors();

unsigned long calUntil = 0;   // mode kalibrasi aktif sampai waktu ini
bool calActive() { return calUntil != 0 && (long)(calUntil - millis()) > 0; }

// ---------- Data Pengujian (8 titik uji + 3 percobaan penyiraman = 32 isian) ----------
enum { UJ_NONE = 0, UJ_AKT, UJ_SIS, UJ_SIRAM };
#define UJ_PUMP_MS   5000UL    // lama pompa pada uji aktuator (klik 7)
#define UJ_SIS_MS    3000UL    // lama pompa pada uji sistem (klik 8)
#define UJ_SETTLE_MS 20000UL   // jeda sebelum kondisi akhir tanah dibaca (klik 9)
struct UjiTrial { int8_t kAwal, kAkhir, pctAwal, pctAkhir; int16_t rawAwal, rawAkhir; uint16_t durMs, ml; };
struct Uji {
  int8_t st[8];                // status titik 1-8: -1 belum diuji, 0 GAGAL, 1 OK
  int16_t soilAdc, rh;
  float suhu, volt;
  int8_t floatAda;             // 1 air ada, 0 air habis, -1 belum
  uint8_t relayBits, sisBits, nextTrial;
  uint16_t pumpMs, pumpMl, sisMs;
  UjiTrial t[3];
};
Uji uji;
int ujMode = UJ_NONE, ujStep = 0;
unsigned long ujT = 0;

bool timeOk() { return time(nullptr) > 1700000000; }
bool waterOk() { return digitalRead(PIN_FLOAT) == (fpol ? HIGH : LOW); }

bool quiet() {
  if (qs == qe || !timeOk()) return false;
  time_t t = time(nullptr) + tzOff; struct tm tm; gmtime_r(&t, &tm);
  int h = tm.tm_hour;
  return qs < qe ? (h >= qs && h < qe) : (h >= qs || h < qe);
}

// Buzzer Low Trigger: HIGH = Mati, LOW = Nyala/Bunyi
void beepRaw(int n, int ms) {
  if (!buzzOn) return;
  for (int i = 0; i < n; i++) { 
    digitalWrite(PIN_BUZZER, LOW);   // Bunyi
    delay(ms); 
    digitalWrite(PIN_BUZZER, HIGH);  // Mati
    delay(ms); 
  }
  digitalWrite(PIN_BUZZER, HIGH);
}
void alarmBeep(int n, int ms) { if (!quiet()) beepRaw(n, ms); }

// ---------- Fitur Tambahan ----------
bool inNoWater() {                              
  if (nw1 == nw2 || !timeOk()) return false;
  time_t t = time(nullptr) + tzOff; struct tm tm; gmtime_r(&t, &tm);
  int h = tm.tm_hour;
  return nw1 < nw2 ? (h >= nw1 && h < nw2) : (h >= nw1 || h < nw2);
}
bool paused() { return pauseUntil != 0 && (long)(pauseUntil - millis()) > 0; }   
bool autoAllowed() { return !paused() && !inNoWater() && !calActive() && ujMode == UJ_NONE; }
long tankMl() {                                  
  if (tankCap <= 0) return -1;
  long used = (long)(totSec - tankBase) * flowMl;
  return max(0L, (long)tankCap - used);
}
int errFlags() {                                 
  int f = 0;
  if (!sensorOk) f |= 1;
  if (dhtFail >= 5) f |= 2;
  if (!waterOk()) f |= 4;
  if (cloudOn && cloudState == 2) f |= 8;
  if (paused()) f |= 16;
  return f;
}
int rssiNow() { return (activeNet == NET_STA && WiFi.status() == WL_CONNECTED) ? WiFi.RSSI() : 0; }

int effMin() {                                     
  int m = minSoil;
  if (hT > 0 && temp > -50 && temp >= hT) m += hB;
  return constrain(m, 5, 98);
}

void saveCfg() {
  prefs.putInt("min", minSoil); prefs.putInt("run", runSec); prefs.putInt("wait", waitSec);
  prefs.putInt("dry", rawDry); prefs.putInt("wet", rawWet); prefs.putBool("auto", autoMode);
  prefs.putInt("manrun", manRun); prefs.putInt("maxday", maxDay); prefs.putInt("skip", skipAbove);
  prefs.putInt("flow", flowMl); prefs.putInt("buzz", buzzOn); prefs.putInt("qs", qs); prefs.putInt("qe", qe);
  prefs.putInt("fpol", fpol); prefs.putInt("hT", hT); prefs.putInt("hB", hB); prefs.putInt("dht", dhtType);
  prefs.putInt("cloud", cloudOn);
  prefs.putInt("nw1", nw1); prefs.putInt("nw2", nw2); prefs.putInt("tankcap", tankCap);
}

void loadCfg() {
  prefs.begin("akarsiaga", false);
  minSoil = prefs.getInt("min", 55); runSec = prefs.getInt("run", 5); waitSec = prefs.getInt("wait", 60);
  rawDry = prefs.getInt("dry", 3000); rawWet = prefs.getInt("wet", 1300); autoMode = prefs.getBool("auto", true);
  manRun = prefs.getInt("manrun", 30); maxDay = prefs.getInt("maxday", 0); skipAbove = prefs.getInt("skip", 85);
  flowMl = prefs.getInt("flow", 30); buzzOn = prefs.getInt("buzz", 1); qs = prefs.getInt("qs", 22); qe = prefs.getInt("qe", 6);
  fpol = prefs.getInt("fpol", 0); hT = prefs.getInt("hT", 0); hB = prefs.getInt("hB", 10);
  dhtType = prefs.getInt("dht", 11); cloudOn = prefs.getInt("cloud", 0); totSec = prefs.getULong("tot", 0);
  nw1 = prefs.getInt("nw1", 0); nw2 = prefs.getInt("nw2", 0); tankCap = prefs.getInt("tankcap", 0); tankBase = prefs.getULong("tbase", 0);
  netMode = prefs.getInt("net", NET_AP); if (netMode != NET_STA) netMode = NET_AP;
  staSsid = prefs.getString("ssid", ""); staPass = prefs.getString("pass", "");
  devName = prefs.getString("name", "Akar Siaga"); apPass = prefs.getString("apw", "akarsiaga123");
  cloudUrl = prefs.getString("curl", ""); cloudKey = prefs.getString("ckey", "");
  if (prefs.getBytesLength("sch") == sizeof(sch)) prefs.getBytes("sch", sch, sizeof(sch));
  else for (int i = 0; i < 4; i++) sch[i] = Sched{0, (uint8_t)(6 + i * 4), 0, 5, 127};
}

// ---------- Kontrol Relay & Pompa ----------
void setPump(bool on, unsigned long limitMs) {
  if (on && !waterOk()) return; 
  if (on && !pumpOn) { pumpStart = millis(); pumpLimit = limitMs; }
  if (!on && pumpOn) {
    lastRun = millis(); hasRun = true;
    totSec += (millis() - pumpStart) / 1000; prefs.putULong("tot", totSec);
  }
  pumpOn = on;
  
  // Logika Low Trigger: ON = LOW (Relay Hidup), OFF = HIGH (Relay Mati)
  digitalWrite(PIN_RELAY, on ? LOW : HIGH);
  digitalWrite(PIN_LED_M, on ? HIGH : LOW); // LED Merah menyala saat pompa aktif
}

void autoStart(unsigned long ms) {                 
  if (maxDay > 0 && dayCount >= maxDay) return;
  setPump(true, ms);
  if (pumpOn) dayCount++;
}

// ---------- Format data ----------
String schedLine(int i) {
  char b[32];
  snprintf(b, sizeof(b), "S:%d,%d,%d,%d,%d,%d", i, sch[i].en, sch[i].h, sch[i].m, sch[i].dur, sch[i].days);
  return String(b);
}
String statusLine() {
  char b[144];
  unsigned long el = millis() - pumpStart;
  unsigned long rem = (pumpOn && pumpLimit > el) ? (pumpLimit - el) / 1000 : 0;
  int pz = paused() ? (int)((pauseUntil - millis() + 59999UL) / 60000UL) : 0;
  long tm = tankMl();
  int tp = (tankCap > 0 && tm >= 0) ? (int)(tm * 100 / tankCap) : -1;
  snprintf(b, sizeof(b), "%d,%d,%.1f,%d,%d,%d,%c,%d,%d,%d,%c,%d,%lu,%d,%d,%d,%d,%d,%d",
           soilPct, rawSoil, temp, hum, waterOk() ? 1 : 0, pumpOn ? 1 : 0, autoMode ? 'A' : 'M',
           minSoil, runSec, waitSec, "?AS"[activeNet], timeOk() ? 1 : 0, rem, effMin(), (int)cloudState,
           errFlags(), rssiNow(), pz, tp);
  return String(b);
}
String cfgLine() {
  char b[420];
  snprintf(b, sizeof(b),
           "C:id=%s;name=%s;ver=%s;up=%lu;manrun=%d;maxday=%d;skip=%d;flow=%d;buzz=%d;qs=%d;qe=%d;fpol=%d;hT=%d;hB=%d;dht=%d;cloud=%d;tot=%lu;dc=%d;tankcap=%d;tankml=%ld;nw1=%d;nw2=%d",
           apSsid.c_str(), devName.c_str(), FW_VER, millis() / 60000UL, manRun, maxDay, skipAbove, flowMl, buzzOn, qs, qe, fpol, hT, hB,
           dhtType, cloudOn, totSec, dayCount, tankCap, tankMl(), nw1, nw2);
  return String(b);
}
// ---------- Data Pengujian: simpan, format, perintah ----------
void ujiSave() { prefs.putBytes("uji", &uji, sizeof(uji)); }
void ujiReset() {
  memset(&uji, 0xFF, sizeof(uji));       // semua isian = "belum diuji"
  uji.relayBits = 0; uji.sisBits = 0; uji.nextTrial = 0;
}
void ujiLoad() {
  if (prefs.getBytesLength("uji") == sizeof(uji)) prefs.getBytes("uji", &uji, sizeof(uji));
  else ujiReset();
  if (uji.nextTrial > 2) uji.nextTrial = 0;
}
const char* stTxt(int8_t v) { return v < 0 ? "belum diuji" : (v ? "OK" : "GAGAL"); }
const char* kondTxt(int8_t k) { return k < 0 ? "belum diuji" : (k ? "lembap" : "kering"); }
String fnum(double v, int d) { char b[24]; snprintf(b, sizeof(b), "%.*f", d, v); return String(b); }
String pick(bool ok, const String &v) { return ok ? v : String("belum diuji"); }
String jp(const char *k, const String &v, bool last = false) {
  String x = v; x.replace("\"", "'");
  String r = "\""; r += k; r += "\":\""; r += x; r += "\""; if (!last) r += ",";
  return r;
}

// Satu baris ringkas untuk sinkron ke server: U:key=value;...   ("-" = belum diuji)
String ujiLine() {
  String s = "U:";
  auto kv = [&](const String &k, const String &v) { s += k; s += '='; s += v; s += ';'; };
  for (int i = 0; i < 8; i++) kv(String("st") + (i + 1), uji.st[i] < 0 ? String("-") : String((int)uji.st[i]));
  kv("adc", uji.st[0] < 0 ? String("-") : String(uji.soilAdc));
  kv("suhu", (uji.st[1] < 0 || isnan(uji.suhu)) ? String("-") : fnum(uji.suhu, 1));
  kv("rh", (uji.st[1] < 0 || uji.rh < 0) ? String("-") : String(uji.rh));
  kv("air", uji.floatAda < 0 ? String("-") : String((int)uji.floatAda));
  kv("relay", uji.st[3] < 0 ? String("-") : String((int)uji.relayBits));
  kv("pompa_ms", uji.st[4] < 0 ? String("-") : String(uji.pumpMs));
  kv("pompa_ml", uji.st[4] < 0 ? String("-") : String(uji.pumpMl));
  kv("sis_langkah", uji.st[6] < 0 ? String("-") : String((int)__builtin_popcount(uji.sisBits)));
  kv("sis_ms", uji.st[6] < 0 ? String("-") : String(uji.sisMs));
  kv("volt", isnan(uji.volt) ? String("-") : fnum(uji.volt, 2));
  for (int i = 0; i < 3; i++) {
    const UjiTrial &t = uji.t[i];
    String n = String("p") + (i + 1) + "_";
    kv(n + "kond", kondTxt(t.kAwal));
    kv(n + "adc", t.kAwal < 0 ? String("-") : String(t.rawAwal));
    kv(n + "ms", t.durMs == 0xFFFF ? String("-") : String(t.durMs));
    kv(n + "ml", t.durMs == 0xFFFF ? String("-") : String(t.ml));
    kv(n + "akhir", kondTxt(t.kAkhir));
    kv(n + "akhir_adc", t.kAkhir < 0 ? String("-") : String(t.rawAkhir));
  }
  return s;
}

// JSON berlabel: mudah dibaca AI/chat. Nilai yang belum diuji tertulis "belum diuji".
String ujiJson() {
  String j = "{\"pengujian\":{";
  j += "\"1_sensor_kelembapan_tanah\":{";
  j += jp("nilai_adc", pick(uji.st[0] >= 0, String(uji.soilAdc)));
  j += jp("status", stTxt(uji.st[0]), true); j += "},";

  bool d = uji.st[1] >= 0;
  j += "\"2_dht22\":{";
  j += jp("suhu_C", pick(d, isnan(uji.suhu) ? String("tidak terbaca") : fnum(uji.suhu, 1)));
  j += jp("rh_persen", pick(d, uji.rh < 0 ? String("tidak terbaca") : String(uji.rh)));
  j += jp("status", stTxt(uji.st[1]), true); j += "},";

  j += "\"3_float_switch\":{";
  j += jp("deteksi", pick(uji.floatAda >= 0, String(uji.floatAda ? "air ada (tangki terisi)" : "air habis (tangki kosong)")));
  j += jp("status", stTxt(uji.st[2]), true); j += "},";

  j += "\"4_relay\":{";
  j += jp("respons", pick(uji.st[3] >= 0, String("ON=LOW ") + ((uji.relayBits & 1) ? "sesuai" : "tidak sesuai") +
                                           ", OFF=HIGH " + ((uji.relayBits & 2) ? "sesuai" : "tidak sesuai")));
  j += jp("status", stTxt(uji.st[3]), true); j += "},";

  j += "\"5_pompa_dan_selang\":{";
  j += jp("debit_waktu", pick(uji.st[4] >= 0, fnum(uji.pumpMs / 1000.0, 1) + " detik / ~" + String(uji.pumpMl) + " mL (estimasi)"));
  j += jp("status", stTxt(uji.st[4]), true); j += "},";

  j += "\"6_led_dan_buzzer\":{";
  j += jp("respons", pick(uji.st[5] >= 0, String("LED merah, biru, hijau, kuning menyala berurutan; buzzer bunyi 2x")));
  j += jp("status", stTxt(uji.st[5]), true); j += "},";

  j += "\"7_sistem_keseluruhan\":{";
  j += jp("urutan_kerja", pick(uji.st[6] >= 0, String((int)__builtin_popcount(uji.sisBits)) +
        "/5 langkah OK dalam " + fnum(uji.sisMs / 1000.0, 1) + " detik (sensor tanah, float, relay ON, relay OFF, baca ulang sensor)"));
  j += jp("status", stTxt(uji.st[6]), true); j += "},";

  j += "\"8_sumber_daya\":{";
  j += jp("tegangan_terukur", pick(!isnan(uji.volt), fnum(uji.volt, 2) + " V (input manual dari multimeter)"));
  j += jp("status", stTxt(uji.st[7]), true); j += "}},";

  j += "\"percobaan_penyiraman\":[";
  for (int i = 0; i < 3; i++) {
    const UjiTrial &t = uji.t[i];
    bool ran = t.durMs != 0xFFFF;
    j += "{"; j += jp("percobaan", String(i + 1));
    j += jp("kondisi_awal_tanah", kondTxt(t.kAwal));
    j += jp("nilai_sensor_awal", pick(t.kAwal >= 0, String("ADC ") + String(t.rawAwal) + " (" + String((int)t.pctAwal) + "%)"));
    j += jp("durasi_pompa_detik", pick(ran, fnum(t.durMs / 1000.0, 1)));
    j += jp("volume_air_mL", pick(ran, String(t.ml)));
    j += jp("kondisi_akhir", t.kAkhir >= 0
        ? String(kondTxt(t.kAkhir)) + " (ADC " + String(t.rawAkhir) + ", " + String((int)t.pctAkhir) + "%)"
        : String(t.kAwal >= 0 ? "belum selesai" : "belum diuji"), true);
    j += (i < 2) ? "}," : "}";
  }
  j += "],";

  j += "\"pembacaan_langsung\":{";
  j += jp("adc_tanah", String(rawSoil));
  j += jp("kelembapan_tanah_persen", String(soilPct));
  j += jp("suhu_C", temp > -50 ? fnum(temp, 1) : String("tidak terbaca"));
  j += jp("rh_persen", String(hum));
  j += jp("air_tangki", waterOk() ? "ada" : "habis");
  j += jp("pompa", pumpOn ? "ON" : "OFF", true); j += "},";

  j += jp("catatan", String("Volume air = durasi pompa x flow ") + String(flowMl) + " mL/detik (estimasi; bisa diganti nilai ukur lewat perintah U:ml1=..). "
                     "Status relay/pompa/sistem dinilai otomatis oleh alat; LED/buzzer dinilai OK bila perintah dijalankan, ubah manual lewat U:st6=0 bila tidak terlihat/terdengar. "
                     "Tegangan sumber daya diisi manual (U:volt=..).", true);
  j += "}";
  return j;
}

// Perintah dari server/web:  U:clr | U:volt=4.98 | U:ml1=150 | U:st6=0
void ujiSet(String c) {
  c.trim();
  if (c == "clr") { ujiReset(); ujiSave(); return; }
  int i = c.indexOf('=');
  if (i < 1) return;
  String k = c.substring(0, i), v = c.substring(i + 1);
  if (k == "volt") {
    uji.volt = (float)atof(v.c_str());
    uji.st[7] = (uji.volt >= 4.5f && uji.volt <= 5.5f) ? 1 : 0;
  } else if (k.length() == 3 && k.startsWith("ml") && k.charAt(2) >= '1' && k.charAt(2) <= '3') {
    uji.t[k.charAt(2) - '1'].ml = constrain(v.toInt(), 0, 60000);
  } else if (k.length() == 3 && k.startsWith("st") && k.charAt(2) >= '1' && k.charAt(2) <= '8') {
    uji.st[k.charAt(2) - '1'] = (v == "1" || v == "ok" || v == "OK") ? 1 : 0;
  } else return;
  ujiSave();
}

String allLines() {
  String s = statusLine(); s += '\n';
  for (int i = 0; i < 4; i++) { s += schedLine(i); s += '\n'; }
  s += cfgLine(); s += '\n'; s += ujiLine();
  return s;
}

// ---------- Perintah ----------
void setCfg(String k, String v) {
  int n = v.toInt();
  if (k == "name") {
    v.replace(";", ""); v.replace("=", ""); v.replace(",", ""); v.trim();
    if (v.length() == 0) return;
    devName = v.substring(0, 20); prefs.putString("name", devName); return;
  }
  if (k == "apw") { if (v.length() >= 8 && v.length() <= 32) { apPass = v; prefs.putString("apw", v); } return; }
  if (k == "manrun") manRun = constrain(n, 5, 60);
  else if (k == "maxday") maxDay = constrain(n, 0, 50);
  else if (k == "skip") skipAbove = constrain(n, 40, 100);
  else if (k == "flow") flowMl = constrain(n, 1, 500);
  else if (k == "buzz") buzzOn = n ? 1 : 0;
  else if (k == "qs") qs = constrain(n, 0, 23);
  else if (k == "qe") qe = constrain(n, 0, 23);
  else if (k == "fpol") fpol = n ? 1 : 0;
  else if (k == "hT") hT = constrain(n, 0, 60);
  else if (k == "hB") hB = constrain(n, 0, 40);
  else if (k == "dht") dhtType = (n == 22) ? 22 : 11;
  else if (k == "cloud") cloudOn = n ? 1 : 0;
  else if (k == "tankcap") tankCap = constrain(n, 0, 50000);
  else if (k == "nw1") nw1 = constrain(n, 0, 23);
  else if (k == "nw2") nw2 = constrain(n, 0, 23);
  else return;
  saveCfg();
}

void handleCmd(String s) {
  s.trim();
  if (s == "M:A") autoMode = true;
  else if (s == "M:M") { autoMode = false; setPump(false, 0); }
  else if (s == "P:1") setPump(true, (unsigned long)manRun * 1000UL);
  else if (s == "P:0") setPump(false, 0);
  else if (s == "K:D") rawDry = rawSoil;
  else if (s == "K:W") rawWet = rawSoil;
  else if (s == "K:R") { tankBase = totSec; prefs.putULong("tbase", tankBase); return; }
  else if (s.startsWith("U:")) { ujiSet(s.substring(2)); return; }
  else if (s.startsWith("PZ:")) {
    long m = s.substring(3).toInt();
    if (m <= 0) pauseUntil = 0;
    else { pauseUntil = millis() + (unsigned long)constrain(m, 1, 10080) * 60000UL; setPump(false, 0); }
    return;
  } else if (s.startsWith("D:")) {
    long ml = s.substring(2).toInt();
    if (ml > 0) {
      unsigned long ms = (unsigned long)ml * 1000UL / (unsigned long)(flowMl > 0 ? flowMl : 1);
      if (ms > (unsigned long)manRun * 1000UL) ms = (unsigned long)manRun * 1000UL;
      setPump(true, ms);
    }
    return;
  }
  else if (s.startsWith("T:")) {
    int a, b, c;
    if (sscanf(s.c_str() + 2, "%d,%d,%d", &a, &b, &c) == 3) {
      minSoil = constrain(a, 5, 95); runSec = constrain(b, 1, 30); waitSec = constrain(c, 10, 600);
    }
  } else if (s.startsWith("C:")) {
    int i = s.indexOf('=');
    if (i > 2) setCfg(s.substring(2, i), s.substring(i + 1));
    return;
  } else if (s.startsWith("S:")) {
    int i, e, h, m, d, k;
    if (sscanf(s.c_str() + 2, "%d,%d,%d,%d,%d,%d", &i, &e, &h, &m, &d, &k) == 6 && i >= 0 && i < 4) {
      sch[i] = Sched{(uint8_t)(e ? 1 : 0), (uint8_t)constrain(h, 0, 23), (uint8_t)constrain(m, 0, 59),
                     (uint8_t)constrain(d, 1, 60), (uint8_t)(k & 127)};
      prefs.putBytes("sch", sch, sizeof(sch));
    }
    return;
  } else if (s.startsWith("Z:")) {
    long long e; long o;
    if (sscanf(s.c_str() + 2, "%lld,%ld", &e, &o) == 2) {
      struct timeval tv; tv.tv_sec = (time_t)e; tv.tv_usec = 0;
      settimeofday(&tv, NULL); tzOff = o;
    }
    return;
  } else if (s.startsWith("W:")) {
    String b = s.substring(2); int i = b.indexOf('\t');
    staSsid = (i < 0) ? b : b.substring(0, i);
    staPass = (i < 0) ? "" : b.substring(i + 1);
    prefs.putString("ssid", staSsid); prefs.putString("pass", staPass);
    return;
  } else if (s.startsWith("V:")) {
    String b = s.substring(2); int i = b.indexOf('\t');
    cloudUrl = (i < 0) ? b : b.substring(0, i);
    cloudKey = (i < 0) ? "" : b.substring(i + 1);
    while (cloudUrl.endsWith("/")) cloudUrl.remove(cloudUrl.length() - 1);
    prefs.putString("curl", cloudUrl); prefs.putString("ckey", cloudKey);
    return;
  } else if (s.startsWith("N:")) {
    char m = s.charAt(2);
    if (m == 'A' || m == 'S') { prefs.putInt("net", m == 'A' ? NET_AP : NET_STA); restartAt = millis() + 800; }
    return;
  } else if (s == "R:1") { restartAt = millis() + 500; return; }
  else if (s == "R:F") { prefs.clear(); restartAt = millis() + 500; return; }
  else return;
  saveCfg();
}

// ---------- Jaringan ----------
void startWeb() {
  server.on("/api/all", []() { server.send(200, "text/plain", allLines()); });
  server.on("/api/uji", []() { server.send(200, "application/json", ujiJson()); });
  server.on("/api/status", []() { server.send(200, "text/plain", statusLine()); });
  server.on("/api/cmd", []() { handleCmd(server.arg("c")); server.send(200, "text/plain", "OK"); });
  server.begin();
  udp.begin(4210);
}

void startAp() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(apSsid.c_str(), apPass.c_str());
  activeNet = NET_AP;
  startWeb();
}

void startSta() {
  if (staSsid.length() == 0) { beepRaw(3, 100); startAp(); return; }
  WiFi.mode(WIFI_STA);
  WiFi.begin(staSsid.c_str(), staPass.c_str());
  unsigned long t = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) { delay(250); digitalWrite(PIN_LED_B, !digitalRead(PIN_LED_B)); }
  if (WiFi.status() == WL_CONNECTED) {
    activeNet = NET_STA;
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    startWeb();
  } else {
    beepRaw(3, 100);
    WiFi.disconnect(true);
    startAp();
  }
}

void udpLoop() {
  int n = udp.parsePacket();
  if (n <= 0) return;
  char b[16] = {0};
  udp.read(b, n < 15 ? n : 15);
  if (strncmp(b, "AKARSIAGA?", 10) != 0) return;
  IPAddress ip = (activeNet == NET_AP) ? WiFi.softAPIP() : WiFi.localIP();
  udp.beginPacket(udp.remoteIP(), udp.remotePort());
  udp.print("AKARSIAGA," + ip.toString());
  udp.endPacket();
}

// ---------- Cloud ----------
bool cloudSync() {
  String url = cloudUrl + "/api/device/sync";
  HTTPClient http;
  WiFiClientSecure sc;
  WiFiClient pc;
  if (url.startsWith("https")) { sc.setInsecure(); http.begin(sc, url); }
  else http.begin(pc, url);
  http.setTimeout(4000);
  http.addHeader("x-api-key", cloudKey);
  http.addHeader("x-device-id", apSsid);
  http.addHeader("Content-Type", "text/plain");
  int code = http.POST(allLines());
  if (code == 200) {
    String resp = http.getString();
    int st = 0;
    while (st < (int)resp.length()) {
      int e = resp.indexOf('\n', st);
      if (e < 0) e = resp.length();
      String l = resp.substring(st, e); l.trim();
      if (l.length()) handleCmd(l);
      st = e + 1;
    }
  }
  http.end();
  return code == 200;
}

void cloudTask(void *) {
  for (;;) {
    if (cloudOn && activeNet == NET_STA && cloudUrl.length() > 8 && WiFi.status() == WL_CONNECTED) {
      bool ok = cloudSync();
      cloudState = ok ? 1 : 2;
      vTaskDelay((ok ? 2000 : 8000) / portTICK_PERIOD_MS);
    } else {
      cloudState = 0;
      vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
  }
}

// ---------- Sensor & Kontrol ----------
void readSensors() {
  long sum = 0;
  for (int i = 0; i < 16; i++) { sum += analogRead(PIN_SOIL); delay(2); }
  rawSoil = sum / 16;
  sensorOk = rawSoil > 200 && rawSoil < 4000;
  soilPct = (rawDry == rawWet) ? 0 : constrain(map(rawSoil, rawDry, rawWet, 0, 100), 0, 100);
  float t = dht->readTemperature(), h = dht->readHumidity();
  if (isnan(t) || isnan(h)) { if (dhtFail < 100) dhtFail++; } else dhtFail = 0;
  if (!isnan(t)) temp = t;
  if (!isnan(h)) hum = (int)h;
}

void control() {
  unsigned long now = millis();
  long dk = timeOk() ? (time(nullptr) + tzOff) / 86400 : (long)(now / 86400000UL);
  if (dk != dayKey) { dayKey = dk; dayCount = 0; }
  if (pumpOn) {
    if (!waterOk() || now - pumpStart >= pumpLimit || now - pumpStart >= MAX_PUMP_MS) setPump(false, 0);
  } else if (autoMode && autoAllowed() && sensorOk && waterOk() && soilPct < effMin() &&
             (!hasRun || now - lastRun >= (unsigned long)waitSec * 1000UL)) {
    autoStart((unsigned long)runSec * 1000UL);
  }
}

void checkSched() {
  if (!timeOk()) return;
  time_t t = time(nullptr) + tzOff;
  struct tm tm; gmtime_r(&t, &tm);
  long key = (long)tm.tm_yday * 1440 + tm.tm_hour * 60 + tm.tm_min;
  if (key == lastSchedKey) return;
  lastSchedKey = key;
  if (!autoMode || !autoAllowed() || !sensorOk || soilPct >= skipAbove) return;
  for (int i = 0; i < 4; i++) {
    if (sch[i].en && sch[i].h == tm.tm_hour && sch[i].m == tm.tm_min && ((sch[i].days >> tm.tm_wday) & 1)) {
      autoStart((unsigned long)sch[i].dur * 1000UL);
      break;
    }
  }
}

// ---------- Alarm Buzzer & Indikator LED (Merah & Biru) ----------
void alarms() {
  // Indikator LED Biru (GPIO 33): Menyala stabil jika Wi-Fi/AP aktif, berkedip jika belum terhubung
  if (activeNet == NET_STA && WiFi.status() == WL_CONNECTED) {
    digitalWrite(PIN_LED_B, HIGH);
  } else {
    digitalWrite(PIN_LED_B, (millis() / 1000) % 2); 
  }

  // Jika tangki air kosong (Float Switch aktif) atau Sensor Error
  if (!waterOk()) {
    if (!pumpOn) digitalWrite(PIN_LED_M, (millis() / 300) % 2); // LED Merah (GPIO 32) kedip cepat tanda darurat air
    if (millis() - lastBeep > 8000) { 
      lastBeep = millis(); 
      alarmBeep(3, 100); // Buzzer bunyi 3 kali tanda tangki kosong / air habis
    }
  } else if (!sensorOk) {
    if (millis() - lastBeep > 12000) {
      lastBeep = millis();
      alarmBeep(1, 500); // Buzzer bunyi panjang 1 kali tanda sensor error
    }
  } else if (!pumpOn) {
    digitalWrite(PIN_LED_M, LOW); // LED Merah mati saat normal & pompa mati
  }
}

// ---------- Indikator Tanah Basah / Tidak ----------
void soilLeds() {
  static bool basah = false;
  if (calActive()) {                     // mode kalibrasi: kedua LED kedip
    bool k = (millis() / 250) % 2;
    digitalWrite(PIN_LED_BASAH, k);
    digitalWrite(PIN_LED_KERING, k);
    return;
  }
  if (!sensorOk) {                       // sensor error: kedua LED mati
    digitalWrite(PIN_LED_BASAH, LOW);
    digitalWrite(PIN_LED_KERING, LOW);
    return;
  }
  // Batas sama dengan batas siram otomatis; selisih 2% agar LED tidak kedip di perbatasan
  basah = soilPct >= effMin() + (basah ? 0 : 2);
  digitalWrite(PIN_LED_BASAH, basah ? HIGH : LOW);
  digitalWrite(PIN_LED_KERING, basah ? LOW : HIGH);
}

// ---------- Pengujian otomatis (dipicu tombol 6-10 klik) ----------
void ujiAkhiri(bool ok) {
  ujMode = UJ_NONE; ujiSave();
  if (ok) beepRaw(2, 80); else beepRaw(1, 700);
}

// Klik 6: uji sensor tanah, DHT22, float switch (titik 1-3)
void ujiSensor() {
  readSensors();
  uji.soilAdc = rawSoil; uji.st[0] = sensorOk ? 1 : 0;
  bool d = (dhtFail == 0 && temp > -50);
  uji.suhu = d ? temp : NAN; uji.rh = d ? hum : -1; uji.st[1] = d ? 1 : 0;
  uji.floatAda = waterOk() ? 1 : 0; uji.st[2] = 1;      // pembacaan float valid (ada/habis keduanya sah)
  ujiSave();
  if (uji.st[0] && uji.st[1]) beepRaw(2, 80); else beepRaw(1, 700);
}

// Klik 7: uji aktuator (relay, pompa+selang, LED, buzzer) | klik 8: uji sistem | klik 9: percobaan siram
void ujiMulai(int mode) {
  readSensors();
  if (!waterOk() || (mode != UJ_AKT && !sensorOk)) {    // pompa tidak boleh jalan tanpa air
    if (mode == UJ_AKT) { uji.st[4] = 0; uji.pumpMs = 0; uji.pumpMl = 0; }
    if (mode == UJ_SIS) { uji.st[6] = 0; uji.sisBits = sensorOk ? 1 : 0; uji.sisMs = 0; }
    ujiSave(); beepRaw(1, 700); return;
  }
  ujT = millis(); ujStep = 0;
  if (mode == UJ_AKT) {
    int pins[4] = {PIN_LED_M, PIN_LED_B, PIN_LED_BASAH, PIN_LED_KERING};
    for (int i = 0; i < 4; i++) { digitalWrite(pins[i], HIGH); delay(150); digitalWrite(pins[i], LOW); }
    int old = buzzOn; buzzOn = 1; beepRaw(2, 100); buzzOn = old;
    uji.st[5] = 1;
    setPump(true, UJ_PUMP_MS);
    uji.relayBits = (pumpOn && digitalRead(PIN_RELAY) == LOW) ? 1 : 0;
  } else if (mode == UJ_SIS) {
    uji.sisBits = 3;                                     // bit0 sensor tanah OK, bit1 air terdeteksi
    setPump(true, UJ_SIS_MS);
    if (pumpOn && digitalRead(PIN_RELAY) == LOW) uji.sisBits |= 4;
  } else {
    int n = uji.nextTrial % 3;
    beepRaw(n + 1, 120);                                 // bunyi = nomor percobaan
    memset(&uji.t[n], 0xFF, sizeof(UjiTrial));
    uji.t[n].rawAwal = rawSoil; uji.t[n].pctAwal = soilPct;
    uji.t[n].kAwal = soilPct < effMin() ? 0 : 1;
    setPump(true, (unsigned long)runSec * 1000UL);
  }
  ujMode = mode;
}

void ujiLoop() {
  if (ujMode == UJ_NONE) return;
  if (ujMode == UJ_AKT) {
    if (pumpOn) return;
    unsigned long dur = lastRun - pumpStart;
    if (digitalRead(PIN_RELAY) == HIGH) uji.relayBits |= 2;
    uji.pumpMs = dur; uji.pumpMl = dur * (unsigned long)flowMl / 1000UL;
    uji.st[3] = (uji.relayBits == 3) ? 1 : 0;
    uji.st[4] = (dur + 300 >= UJ_PUMP_MS && waterOk()) ? 1 : 0;
    ujiAkhiri(uji.st[3] && uji.st[4]);
  } else if (ujMode == UJ_SIS) {
    if (pumpOn) return;
    if (digitalRead(PIN_RELAY) == HIGH) uji.sisBits |= 8;
    readSensors();
    if (sensorOk) uji.sisBits |= 16;
    uji.sisMs = millis() - ujT;
    uji.st[6] = (uji.sisBits == 31) ? 1 : 0;
    ujiAkhiri(uji.st[6]);
  } else {
    int n = uji.nextTrial % 3;
    UjiTrial &t = uji.t[n];
    if (ujStep == 0) {
      if (pumpOn) return;
      unsigned long dur = lastRun - pumpStart;
      t.durMs = dur; t.ml = dur * (unsigned long)flowMl / 1000UL;
      ujT = millis(); ujStep = 1; return;
    }
    if (millis() - ujT < UJ_SETTLE_MS) return;
    readSensors();
    t.rawAkhir = rawSoil; t.pctAkhir = soilPct; t.kAkhir = soilPct < effMin() ? 0 : 1;
    uji.nextTrial = (n + 1) % 3;
    ujiAkhiri(true);
  }
}

// ---------- Tombol (GPIO 13) ----------
void klik(int n) {
  if (n == 1) {                                   // mode Auto/Manual
    handleCmd(autoMode ? "M:M" : "M:A"); saveCfg(); beepRaw(1, 60);
  } else if (n == 2) {                            // jeda siram 60 menit / lanjut
    bool jeda = !paused();
    handleCmd(jeda ? "PZ:60" : "PZ:0"); beepRaw(jeda ? 2 : 1, 150);
  } else if (n == 3) {                            // buzzer nyala/mati
    if (buzzOn) { beepRaw(2, 60); handleCmd("C:buzz=0"); }
    else { handleCmd("C:buzz=1"); beepRaw(1, 300); }
  } else if (n == 4) {                            // reset volume tangki (isi penuh)
    handleCmd("K:R"); beepRaw(4, 60);
  } else if (n == 5) {                            // masuk mode kalibrasi
    setPump(false, 0); calUntil = millis() + 60000UL; beepRaw(5, 60);
  } else if (n == 10) {                           // hapus semua data uji
    ujMode = UJ_NONE; ujiReset(); ujiSave(); beepRaw(3, 200);
  } else if (n >= 6 && n <= 9) {
    if (ujMode != UJ_NONE || calActive()) { beepRaw(1, 700); return; }   // masih ada proses lain
    if (n == 6) ujiSensor();                                             // titik uji 1-3
    else ujiMulai(n == 7 ? UJ_AKT : (n == 8 ? UJ_SIS : UJ_SIRAM));       // 7: titik 4-6, 8: titik 7, 9: percobaan siram
  }
}

void kalibrasi(bool basah) {
  readSensors();
  if (!sensorOk) { beepRaw(1, 800); return; }     // gagal: nilai sensor tidak wajar
  handleCmd(basah ? "K:W" : "K:D");
  calUntil = millis() + 60000UL;
  beepRaw(basah ? 2 : 1, 250);
}

void button() {
  static bool raw = HIGH, state = HIGH;
  static unsigned long tRaw = 0, t0 = 0, tUp = 0;
  static int clicks = 0;
  bool r = digitalRead(PIN_BTN);
  if (r != raw) { raw = r; tRaw = millis(); }
  if (raw != state && millis() - tRaw >= 30) {    // debounce
    state = raw;
    if (state == LOW) t0 = millis();
    else {
      unsigned long d = millis() - t0;
      if (calActive()) {                          // singkat = kering, tahan = basah
        if (d >= 3000) { calUntil = 0; beepRaw(3, 200); }   // tahan lama = keluar
        else kalibrasi(d >= 800);
      }
      else if (d < 800) { clicks++; tUp = millis(); }
      else {
        clicks = 0;
        if (d < 3000) { setPump(!pumpOn, (unsigned long)manRun * 1000UL); beepRaw(1, 200); }
        else { prefs.putInt("net", netMode == NET_AP ? NET_STA : NET_AP); beepRaw(3, 80); restartAt = millis() + 300; }
      }
    }
  }
  if (clicks > 0 && state == HIGH && raw == HIGH && millis() - tUp > 500) { klik(clicks); clicks = 0; }
}

void setup() {
  // Set HIGH terlebih dahulu SEBELUM pinMode untuk mencegah relay/buzzer menyala saat ESP32 booting
  digitalWrite(PIN_RELAY, HIGH);
  digitalWrite(PIN_BUZZER, HIGH);
  digitalWrite(PIN_LED_M, LOW);
  digitalWrite(PIN_LED_B, LOW);

  pinMode(PIN_RELAY, OUTPUT); 
  pinMode(PIN_BUZZER, OUTPUT); 
  pinMode(PIN_LED_M, OUTPUT);
  pinMode(PIN_LED_B, OUTPUT);
  pinMode(PIN_LED_BASAH, OUTPUT);
  pinMode(PIN_LED_KERING, OUTPUT);
  
  pinMode(PIN_FLOAT, INPUT_PULLUP); 
  pinMode(PIN_BTN, INPUT_PULLUP);
  
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_SOIL, ADC_11db);
  loadCfg();
  ujiLoad();

  // Pemulihan: tombol ditahan 2 detik saat alat dinyalakan -> paksa mode AP + sandi bawaan
  delay(100);
  if (digitalRead(PIN_BTN) == LOW) {
    unsigned long t = millis();
    while (digitalRead(PIN_BTN) == LOW && millis() - t < 2000) delay(10);
    if (millis() - t >= 2000) {
      netMode = NET_AP; apPass = "akarsiaga123";
      prefs.putInt("net", NET_AP); prefs.putString("apw", apPass);
      beepRaw(4, 150);                    // 4 bunyi = pemulihan berhasil
    }
    while (digitalRead(PIN_BTN) == LOW) delay(10);   // tunggu tombol dilepas agar tidak terhitung klik
  }
  
  dht = new DHT(PIN_DHT, dhtType);
  dht->begin();
  
  char nm[24];
  snprintf(nm, sizeof(nm), "AkarSiaga-%04X", (uint16_t)(ESP.getEfuseMac() >> 32));
  apSsid = String(nm);

  if (netMode == NET_STA) startSta(); else startAp();
  xTaskCreatePinnedToCore(cloudTask, "cloud", 12288, NULL, 1, NULL, 0);

  readSensors();
  beepRaw(activeNet, 80);
}

void loop() {
  button(); control(); ujiLoop(); alarms(); soilLeds(); checkSched();
  if (millis() - lastSense >= 2000) { lastSense = millis(); readSensors(); }
  if (activeNet == NET_STA && WiFi.status() != WL_CONNECTED && millis() - lastWifiTry > 30000) { lastWifiTry = millis(); WiFi.reconnect(); }
  server.handleClient();
  udpLoop();
  if (restartAt && millis() > restartAt) ESP.restart();
  delay(20);
}
