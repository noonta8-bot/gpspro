// ทดสอบตรรกะ GPS ของเกจ (src/gps.cpp) กับโมดูลจำลองแบบ ATGM336H : สแกน baud, ตั้งค่า 10 Hz/115200, ไม่เขียนซ้ำเมื่อโมดูลตั้งไว้แล้ว, ถอยกลับเมื่อโมดูลไม่ตอบ
// build: g++ -std=gnu++17 -I. -I../../include -I../../src gps_test.cpp -o gps_test && ./gps_test   (เพิ่ม -DPIN_GPS_TX=17 สำหรับกรณีต่อขา TX)
#include "Arduino.h"
#include <string>
uint32_t g_ms = 0; TaskFunction_t g_taskFn = nullptr; HardwareSerial Serial1;
struct Mod {                                                  // โมดูลจำลอง
  uint32_t baud = 9600, period = 1000; bool saved = false, deaf_to_baud = false, fixA = true; int cmds = 0, pcas = 0; std::string line; std::vector<std::string> log; int cnt = 0, tick = 0;
  static uint8_t cs(const std::string& b) { uint8_t c = 0; for (char ch : b) c ^= (uint8_t)ch; return c; }
  void emit(const std::string& body) { char b[160]; int n = snprintf(b, sizeof b, "$%s*%02X\r\n", body.c_str(), cs(body)); push((const uint8_t*)b, n); }
  void push(const uint8_t* p, int n);
  void rx(uint8_t c) {
    if (c == '$') line.clear(); line += (char)c;
    if (c == '\n') {
      size_t st = line.find('*'); if (line[0] == '$' && st != std::string::npos) {
        std::string body = line.substr(1, st - 1); if (cs(body) == (uint8_t)strtoul(line.c_str() + st + 1, nullptr, 16)) {
          cmds++; log.push_back(body);
          if (body.rfind("PCAS01,", 0) == 0 && !deaf_to_baud) { static const uint32_t B[] = {4800, 9600, 19200, 38400, 57600, 115200}; int i = atoi(body.c_str() + 7); if (i >= 0 && i < 6) baud = B[i]; }
          if (body.rfind("PCAS02,", 0) == 0) period = atoi(body.c_str() + 7);
          if (body == "PCAS00") saved = true;
        }
      }
      line.clear();
    }
  }
  void step() {                                                // 1 ms
    if (++tick % period) return; cnt++;
    emit(std::string("GNRMC,123519.00,") + (fixA ? "A" : "V") + ",1345.0000,N,10030.0000,E,10.0,84.4,230394,,,A");
    if (cnt % 5 == 0) { emit("GNGGA,123519.00,1345.0000,N,10030.0000,E,1,12,0.9,10.0,M,0.0,M,,"); emit("GPGSV,1,1,04,01,40,083,41,02,17,308,43,03,07,344,36,04,22,190,40"); }
  }
} mod;
void Mod::push(const uint8_t* p, int n) { if (!Serial1.open) return; for (int i = 0; i < n; i++) Serial1.rx.push_back(Serial1.baud == baud ? p[i] : (uint8_t)(p[i] ^ 0xA5 ^ (i * 37))); }   // baud ไม่ตรง = ขยะ
void HardwareSerial::begin(uint32_t b, int, int, int) { baud = b; open = true; rx.clear(); }
size_t HardwareSerial::write(const uint8_t* p, size_t n) { if (!open) return 0; if (baud == mod.baud) for (size_t i = 0; i < n; i++) mod.rx(p[i]); return n; }
struct Done {}; uint32_t g_limit = 0;
uint32_t millis() { return g_ms; }
void delay(uint32_t ms) { while (ms--) { g_ms++; mod.step(); } }
void vTaskDelay(uint32_t ms) { delay(ms); if (g_ms > g_limit) throw Done(); }
bool mobileClients_ = false; int mobileClients() { return 0; } bool mobileSpeed(float&) { return false; } bool mobileSat(struct MobSat&) { return false; } bool mobileFix(float&, uint32_t&, uint32_t&) { return false; }
#include "../../src/gps.cpp"
static int fails = 0; static void ok(bool c, const char* m) { printf("%s %s\n", c ? "ok  " : "FAIL", m); if (!c) fails++; }
static void run(uint32_t sec) { g_limit = g_ms + sec * 1000; try { if (g_taskFn) g_taskFn(nullptr); } catch (Done&) {} }
static void fresh(uint32_t baud, uint32_t period, bool saved = false) { g_ms = 100000; mod = Mod(); mod.baud = baud; mod.period = period; mod.saved = saved; Serial1 = HardwareSerial(); g_rmcN = 0; g_nmeaT = 0; g_kmhT = 0; g_hz = 0; g_baud = 0; }
int main() {
  const bool TX = PIN_GPS_TX >= 0; printf("PIN_GPS_TX=%d GPS_HZ=%d\n", (int)PIN_GPS_TX, (int)GPS_HZ);
  // 1) โมดูลค่าโรงงาน 9600 / 1 Hz
  fresh(9600, 1000); gpsBegin(); run(40);
  if (!TX) { ok(g_baud == 9600 && g_hz > 0.8f && g_hz < 1.2f && mod.cmds == 0, "ไม่มีขา TX : หา baud 9600 เจอ วัด ~1 Hz ไม่ส่งคำสั่งใดๆ"); }
  else {
    printf("   baud=%u hz=%.1f cmds=%d saved=%d period=%u\n", g_baud, g_hz, mod.cmds, mod.saved, mod.period);
    ok(g_baud == GPS_BAUD_FAST && mod.baud == GPS_BAUD_FAST && mod.period == 100 && mod.saved, "มีขา TX : ตั้ง 115200 + 10 Hz + บันทึกลงโมดูล");
    ok(g_hz > 9.0f && g_hz < 11.0f, "วัดความถี่จริงได้ ~10 Hz");
    bool a = false, b = false, c = false, d = false; for (auto& l : mod.log) { a |= l.rfind("PCAS03,", 0) == 0; b |= l == "PCAS11,3"; c |= l == "PCAS04,3"; d |= l == "PCAS10,0" || l.rfind("PCAS10", 0) == 0; }
    ok(a && b && c && !d, "ส่ง PCAS03/11/04 ครบ และไม่ส่งคำสั่งรีเซ็ต (PCAS10) เพื่อไม่ทิ้งข้อมูลดาวเทียม");
    float k; ok(gpsModuleSpeed(k) && fabsf(k - 18.52f) < .1f, "อ่านความเร็วจาก RMC ได้ 10 kn = 18.52 km/h");
    // 3) เปิดเครื่องรอบสอง : โมดูลตั้งไว้แล้ว -> ไม่ส่งคำสั่งซ้ำ (ไม่เขียนแฟลชโมดูลซ้ำ)
    uint32_t b0 = mod.baud, p0 = mod.period; fresh(b0, p0, true); gpsBegin(); run(30);
    ok(mod.cmds == 0 && g_baud == 115200 && g_hz > 9.0f, "เปิดเครื่องรอบสอง: เจอที่ 115200 ทันที ไม่ส่งคำสั่งซ้ำ");
    // 4) โมดูลไม่ยอมเปลี่ยน baud : ต้องกลับมาใช้ 9600 ได้ ไม่ค้าง
    fresh(9600, 1000); mod.deaf_to_baud = true; gpsBegin(); run(60);
    ok(g_baud == 9600 && gpsModuleAlive() && g_hz > .8f, "โมดูลไม่ตอบคำสั่งเปลี่ยน baud : ถอยกลับใช้ 9600 ต่อได้");
    // 5) baud แปลก (38400)
    fresh(38400, 1000); gpsBegin(); run(60); ok(gpsModuleAlive() && mod.baud == 115200, "โมดูลตั้งไว้ 38400 : สแกนเจอแล้วตั้งเป็น 115200");
  }
  // 6) สถานะ V ไม่ล้างความเร็วทันที (กันวูบ) และหมดอายุใน 3 วินาที
  fresh(115200, 100, true); gpsBegin(); g_limit = g_ms + 5000; try { g_taskFn(nullptr); } catch (Done&) {}
  float k = 0; ok(gpsModuleSpeed(k), "ล็อกอยู่ : มีความเร็ว");
  mod.fixA = false; g_limit = g_ms + 1000; try { g_taskFn(nullptr); } catch (Done&) {}
  ok(gpsModuleSpeed(k), "ประโยค V 1 วินาที : ความเร็วยังไม่หายวูบ");
  g_limit = g_ms + 3000; try { g_taskFn(nullptr); } catch (Done&) {}
  ok(!gpsModuleSpeed(k), "เสียล็อกนานเกิน 3 วินาที : ไม่ส่งค่าเก่า");
  printf("%s\n", fails ? "FAILED" : "ALL PASSED"); return fails ? 1 : 0;
}
