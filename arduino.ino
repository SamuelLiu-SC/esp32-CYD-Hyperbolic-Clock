#include <WiFi.h>
#include <time.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <vector>
#include <queue>
#include <cmath>
#include <sys/time.h>

// --- Wi-Fi & Internet Time Configuration ---
const char* WIFI_SSID = "xxxx";
const char* WIFI_PASS = "xxxx";

// NTP time servers
const char* NTP_SERVER1 = "uk.pool.ntp.org";
const char* NTP_SERVER2 = "pool.ntp.org";
const char* NTP_SERVER3 = "https://google.com";

// UK timezone: GMT/BST automatic switching
const char* TZ_INFO = "GMT0BST,M3.5.0/1,M10.5.0";

// NTP synchronization status
bool ntpSynced = false;
unsigned long lastWiFiAttempt = 0;

// --- CYD Touchscreen & Backlight Pins ---
#define TFT_BL_PIN   21
#define XPT2046_IRQ  36
#define XPT2046_MOSI 32
#define XPT2046_MISO 39
#define XPT2046_CLK  25
#define XPT2046_CS   33

SPIClass touchSPI = SPIClass(VSPI);
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite spr = TFT_eSprite(&tft);

// --- Backlight Brightness Presets ---
const uint8_t BRIGHTNESS_LEVELS[] = { 20, 90, 255 }; // Night, Medium, High
const char*   BRIGHTNESS_LABELS[] = { "NIGHT", "MED", "HIGH" };
int brightnessIdx = 0; // Default to NIGHT mode on boot

// --- Display Geometry (Landscape 320x240) ---
const int SCREEN_W = 320;
const int SCREEN_H = 240;
const int CX = 195;       // Disk centre X (leaves left side for digital HUD)
const int CY = 120;       // Disk centre Y
const float RADIUS = 114.0f;

// --- Colours (RGB565) - True Dark Mode ---
#define C_BG      0x0000 // Pure pitch black background
#define C_DISK    0x0000 // Pure black disk interior
#define C_TILE_A  0x1082 // Very dark charcoal heptagon A
#define C_TILE_B  0x0841 // Near-black slate heptagon B
#define C_EDGE    0x2124 // Subtle dark grey geodesic grid lines
#define C_BORDER  0x39E7 // Muted slate-grey outer boundary
#define C_HOUR    0xE986 // Warm crimson/amber hour hand
#define C_MIN     0x268B // Muted emerald minute hand
#define C_SEC     0x34DF // Soft steel-blue second hand
#define C_TEXT    0xBDF7 // Soft silver-grey text (reduces night glare)

// --- Complex Math Struct ---
struct Cpx {
  float r, i;
  Cpx(float _r = 0, float _i = 0) : r(_r), i(_i) {}
  Cpx operator+(const Cpx& o) const { return Cpx(r + o.r, i + o.i); }
  Cpx operator-(const Cpx& o) const { return Cpx(r - o.r, i - o.i); }
  Cpx operator*(float s) const { return Cpx(r * s, i * s); }
  Cpx operator*(const Cpx& o) const { return Cpx(r * o.r - i * o.i, r * o.i + i * o.r); }
  Cpx conj() const { return Cpx(r, -i); }
  float abs2() const { return r * r + i * i; }
  float abs() const { return sqrtf(abs2()); }
  Cpx operator/(const Cpx& o) const {
    float d = o.abs2();
    return Cpx((r * o.r + i * o.i) / d, (i * o.r - r * o.i) / d);
  }
};

// Möbius transformations on the Poincaré disk
inline Cpx mobius(Cpx z, Cpx a) {
  return (z - a) / (Cpx(1.0f, 0.0f) - a.conj() * z);
}

inline Cpx invMobius(Cpx w, Cpx a) {
  return (w + a) / (Cpx(1.0f, 0.0f) + a.conj() * w);
}

Cpx reflectGeodesic(Cpx z, Cpx p1, Cpx p2) {
  Cpx w = mobius(z, p1);
  Cpx p2w = mobius(p2, p1);
  float len = p2w.abs();
  Cpx u(p2w.r / len, p2w.i / len);
  Cpx w_ref = w.conj() * (u * u);
  return invMobius(w_ref, p1);
}

// --- {7,3} Tiling Storage ---
const int PTS_PER_TILE = 21;
struct Tile {
  Cpx pts[PTS_PER_TILE];
  uint8_t parity;
};
std::vector<Tile> tiles;

void generate73Tiling(int maxTiles = 110) {
  const int p = 7, q = 3;
  float cosh_d = (1.0f / tanf(PI / p)) * (1.0f / tanf(PI / q));
  float r0 = sqrtf((cosh_d - 1.0f) / (cosh_d + 1.0f));

  struct Node {
    Cpx v[7];
    uint8_t parity;
  };

  Node root;
  root.parity = 0;
  for (int i = 0; i < p; i++) {
    float ang = (2.0f * PI * i) / p;
    root.v[i] = Cpx(r0 * cosf(ang), r0 * sinf(ang));
  }

  std::vector<uint32_t> visited;
  auto makeKey = [](const Cpx v[7]) -> uint32_t {
    float sr = 0, si = 0;
    for (int i = 0; i < 7; i++) {
      sr += v[i].r;
      si += v[i].i;
    }
    int16_t kr = (int16_t)roundf((sr / 7.0f) * 500.0f);
    int16_t ki = (int16_t)roundf((si / 7.0f) * 500.0f);
    return ((uint32_t)(uint16_t)kr << 16) | (uint16_t)ki;
  };

  std::queue<Node> q_bfs;
  q_bfs.push(root);
  visited.push_back(makeKey(root.v));

  while (!q_bfs.empty() && (int)tiles.size() < maxTiles) {
    Node cur = q_bfs.front();
    q_bfs.pop();

    Tile t;
    t.parity = cur.parity;
    int idx = 0;
    for (int i = 0; i < p; i++) {
      Cpx v1 = cur.v[i];
      Cpx v2 = cur.v[(i + 1) % p];
      Cpx v2_loc = mobius(v2, v1);
      for (int s = 0; s < 3; s++) {
        float frac = (float)s / 3.0f;
        t.pts[idx++] = invMobius(v2_loc * frac, v1);
      }
    }
    tiles.push_back(t);

    for (int i = 0; i < p; i++) {
      Cpx v1 = cur.v[i];
      Cpx v2 = cur.v[(i + 1) % p];
      Node nxt;
      nxt.parity = 1 - cur.parity;
      float meanR = 0;
      for (int j = 0; j < p; j++) {
        Cpx rv = reflectGeodesic(cur.v[j], v1, v2);
        nxt.v[p - 1 - j] = rv;
        meanR += rv.abs();
      }
      if ((meanR / p) < 0.94f) {
        uint32_t k = makeKey(nxt.v);
        bool seen = false;
        for (uint32_t vk : visited) {
          if (vk == k) {
            seen = true;
            break;
          }
        }
        if (!seen) {
          visited.push_back(k);
          q_bfs.push(nxt);
        }
      }
    }
  }
}

void drawThickGeodesic(Cpx z1, Cpx z2, Cpx a, uint16_t color, int thickness) {
  const int segs = 32;
  int prevX = 0;
  int prevY = 0;

  for (int i = 0; i <= segs; i++) {
    float t = (float)i / segs;
    Cpx zi = z1 * (1.0f - t) + z2 * t;
    Cpx zw = invMobius(zi, a);
    int x = (int)(CX + zw.r * RADIUS);
    int y = (int)(CY + zw.i * RADIUS);

    if (i > 0) {
      for (int j = 0; j <= 8; j++) {
        float f = j / 8.0f;
        int px = prevX + (int)((x - prevX) * f);
        int py = prevY + (int)((y - prevY) * f);
        spr.fillCircle(px, py, thickness / 2, color);
      }
    }
    prevX = x;
    prevY = y;
  }
}

// State variables
bool autoOrbit = true;
Cpx manualShift(0, 0);
unsigned long lastTouchTime = 0;

void connectWiFiAndSyncTime() {
  Serial.println();
  Serial.println("Connecting to WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long startTime = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startTime < 15000) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println();
    Serial.println("WiFi connected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());

    configTzTime(TZ_INFO, NTP_SERVER1, NTP_SERVER2, NTP_SERVER3);
    Serial.println("Waiting for NTP time...");
    struct tm timeinfo;
    if (getLocalTime(&timeinfo, 10000)) {
      ntpSynced = true;
      Serial.println("NTP synchronization successful!");
      Serial.print("Current UK time: ");
      Serial.println(&timeinfo, "%A, %d %B %Y %H:%M:%S");
    } else {
      Serial.println("NTP synchronization failed.");
    }
  } else {
    Serial.println();
    Serial.println("WiFi connection failed.");
    Serial.println("Clock will temporarily use uptime.");
  }
}

void setup() {
  Serial.begin(115200);

  // Configure PWM Backlight (ESP32 Arduino Core 3.x API)
  // Note: If using ESP32 Core 2.x, replace these 2 lines with:
  // ledcSetup(0, 5000, 8); ledcAttachPin(TFT_BL_PIN, 0); ledcWrite(0, BRIGHTNESS_LEVELS[brightnessIdx]);
  ledcAttach(TFT_BL_PIN, 5000, 8);
  ledcWrite(TFT_BL_PIN, BRIGHTNESS_LEVELS[brightnessIdx]);

  tft.init();
  tft.invertDisplay(true); // Fixes 0x0000 black rendering as white on CYD panels
  tft.setRotation(1); // Landscape (320x240)


  tft.fillScreen(C_BG);

  
// Attach PWM AFTER tft.init() so TFT_eSPI doesn't override Pin 21
ledcAttach(TFT_BL_PIN, 5000, 8);
ledcWrite(TFT_BL_PIN, BRIGHTNESS_LEVELS[brightnessIdx]);

  // 8-bit colour sprite (320 * 240 * 1 byte = 76.8 KB RAM)
  spr.setColorDepth(8);
  spr.createSprite(SCREEN_W, SCREEN_H);

  // Initialize Touch on separate SPI bus
  touchSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, XPT2046_CS);
  ts.begin(touchSPI);
  ts.setRotation(1);

  spr.fillSprite(C_BG);
  spr.setTextColor(C_TEXT);
  spr.drawString("Building {7,3} Tiling...", 20, 100, 2);
  spr.pushSprite(0, 0);

  generate73Tiling(110);
  connectWiFiAndSyncTime();
}

void loop() {
  static unsigned long lastFrame = 0;
  if (millis() - lastFrame < 33) {
    return;
  }
  lastFrame = millis();

  // --- Maintain Wi-Fi and NTP synchronization ---
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWiFiAttempt > 30000) {
      lastWiFiAttempt = millis();
      Serial.println("WiFi disconnected. Reconnecting...");
      WiFi.reconnect();
    }
  } else {
    if (!ntpSynced) {
      struct tm timeinfo;
      if (getLocalTime(&timeinfo, 10)) {
        ntpSynced = true;
        Serial.println("Internet time synchronized!");
        Serial.println(&timeinfo, "%Y-%m-%d %H:%M:%S");
      }
    }
  }

  // 1. Handle Touchscreen Input
  if (ts.touched()) {
    TS_Point p = ts.getPoint();
    int tx = map(p.x, 200, 3800, 0, SCREEN_W);
    int ty = map(p.y, 240, 3800, 0, SCREEN_H);

    if (tx < 75 && (millis() - lastTouchTime > 350)) {
      if (ty < 120) {
        // Top-left HUD: Toggle Auto-Orbit
        autoOrbit = !autoOrbit;
      } else {
        // Bottom-left HUD: Cycle Backlight Brightness
        brightnessIdx = (brightnessIdx + 1) % 3;
        ledcWrite(TFT_BL_PIN, BRIGHTNESS_LEVELS[brightnessIdx]);
      }
    } else if (tx >= 75) {
      // Drag inside the Poincaré disk to warp focal point
      autoOrbit = false;
      float nx = (tx - CX) / RADIUS;
      float ny = (ty - CY) / RADIUS;
      Cpx z(nx, ny);
      if (z.abs() > 0.90f) {
        float scale = 0.90f / z.abs();
        z = z * scale;
      }
      manualShift = z;
    }
    lastTouchTime = millis();
  }

  // 2. Get Time
  struct tm timeinfo;
  float sec, minute, hour;
  char timeBuf[16];

  struct timeval tv;
  gettimeofday(&tv, nullptr);

  if (localtime_r(&tv.tv_sec, &timeinfo) != nullptr && tv.tv_sec > 1700000000) {
    float subSec = tv.tv_usec / 1000000.0f;
    sec = timeinfo.tm_sec + subSec;
minute = timeinfo.tm_min + sec / 60.0f;
hour = (timeinfo.tm_hour % 12) + minute / 60.0f;
snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
} else {
float totalSec = millis() / 1000.0f;
sec = fmodf(totalSec, 60.0f);
minute = fmodf(totalSec / 60.0f, 60.0f);
hour = fmodf(totalSec / 3600.0f, 12.0f);
snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d:%02d", (int)hour, (int)minute, (int)sec);
}
// 3. Compute Hyperbolic Shift Parameter 'a'
Cpx a;
if (autoOrbit) {
float animTime = millis() * 0.001f;
float phase = fmodf(animTime, 60.0f) / 60.0f;
float orbAng = phase * 2.0f * PI - PI / 2.0f;
float s = sinf(phase * PI);
float orbRad = 0.50f * s * s + 0.12f;
a = Cpx(orbRad * cosf(orbAng), orbRad * sinf(orbAng));
} else {
a = manualShift;
}
// 4. Render Frame to Sprite
spr.fillSprite(C_BG);
spr.fillCircle(CX, CY, (int)RADIUS, C_DISK);
// Draw warped {7,3} hyperbolic tessellation
int sx[PTS_PER_TILE], sy[PTS_PER_TILE];
for (size_t t = 0; t < tiles.size(); t++) {
for (int i = 0; i < PTS_PER_TILE; i++) {
Cpx zw = invMobius(tiles[t].pts[i], a);
sx[i] = (int)(CX + zw.r * RADIUS);
sy[i] = (int)(CY + zw.i * RADIUS);
}
uint16_t fill = (tiles[t].parity == 0) ? C_TILE_A : C_TILE_B;
for (int i = 1; i < PTS_PER_TILE - 1; i++) {
spr.fillTriangle(sx[0], sy[0], sx[i], sy[i], sx[i + 1], sy[i + 1], fill);
}
for (int i = 0; i < PTS_PER_TILE; i++) {
int nxt = (i + 1) % PTS_PER_TILE;
spr.drawLine(sx[i], sy[i], sx[nxt], sy[nxt], C_EDGE);
}
}
// Clean outer circular mask & border
spr.drawCircle(CX, CY, (int)RADIUS, C_BORDER);
spr.drawCircle(CX, CY, (int)RADIUS + 1, C_BORDER);
// Draw 12 Hour Numerals
spr.setTextDatum(MC_DATUM);
spr.setTextColor(C_TEXT);
for (int h = 1; h <= 12; h++) {
float ang = (h / 12.0f) * 2.0f * PI - PI / 2.0f;
Cpx zNum(0.70f * cosf(ang), 0.70f * sinf(ang));
Cpx zw = invMobius(zNum, a);
float scale = 1.0f - zw.abs2();
int fontNum = (scale > 0.65f) ? 4 : 2;
spr.drawNumber(h, (int)(CX + zw.r * RADIUS), (int)(CY + zw.i * RADIUS), fontNum);
}
// Draw Geodesic Clock Hands
float hAng = (hour / 12.0f) * 2.0f * PI - PI / 2.0f;
float mAng = (minute / 60.0f) * 2.0f * PI - PI / 2.0f;
float sAng = (sec / 60.0f) * 2.0f * PI - PI / 2.0f;
Cpx origin(0, 0);
drawThickGeodesic(origin, Cpx(0.50f * cosf(hAng), 0.50f * sinf(hAng)), a, C_HOUR, 9);
drawThickGeodesic(origin, Cpx(0.75f * cosf(mAng), 0.75f * sinf(mAng)), a, C_MIN, 6);
drawThickGeodesic(origin, Cpx(0.88f * cosf(sAng), 0.88f * sinf(sAng)), a, C_SEC, 3);
// Pivot dot
Cpx piv = invMobius(origin, a);
spr.fillCircle((int)(CX + piv.r * RADIUS), (int)(CY + piv.i * RADIUS), 6, C_TEXT);
// Left-side Digital HUD
spr.setTextDatum(TL_DATUM);
spr.setTextColor(C_TEXT);
spr.drawString(timeBuf, 6, 12, 4);
// Top-left Orbit Control Label
spr.setTextColor(C_BORDER);
spr.drawString(autoOrbit ? "AUTO" : "DRAG", 6, 52, 2);
spr.drawString("Tap: orbit", 6, 72, 1);
// Subtle HUD divider
spr.drawFastHLine(6, 118, 64, C_EDGE);
// Bottom-left Brightness Control Label
spr.setTextColor(C_BORDER);
spr.drawString(BRIGHTNESS_LABELS[brightnessIdx], 6, 132, 2);
spr.drawString("Tap: dim", 6, 152, 1);
// Push complete frame to display
spr.pushSprite(0, 0);
}