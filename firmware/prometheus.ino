/*
  Arduino Mega 2560 Rev3 + SparkFun USB-C Host Shield + Ethernet Shield W5100
  3× STEP/DIR hardware toggle (OCxA)

  Both shields use pin 10 as chip select (CS) by default. The Ethernet shield
  is stacked directly above the Arduino and therefore uses that pin. For the
  USB host shield, pin 10 must be cut and the CS line rerouted to an unused
  pin (here, pin 44). This change must be made in the library source, not in
  this sketch:

  File: ...\libraries\USB_Host_Shield_Library_2.0\UsbCore.h

  In line 64, change:
    typedef MAX3421e<P10, P9> MAX3421E;
  to:
    typedef MAX3421e<P44, P9> MAX3421E;

*/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <math.h>
#include <stdint.h>

#include <usbhub.h>
#include <hiduniversal.h>

#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <avr/wdt.h>  // watchdog
#include <stdlib.h>

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };
IPAddress ip(192, 168, 0, 177);
IPAddress remote(192, 168, 0, 101);
const unsigned int localPort = 5005;
const unsigned int remotePort = 5005;
EthernetUDP udp;

// CONFIG
#define STEP_A 5
#define DIR_A 22
#define STEP_B 6
#define DIR_B 23
#define STEP_C 46
#define DIR_C 24

#define PIN_MMB 30
#define PIN_LMB 31
#define PIN_RMB 32
#define PIN_WHL_A 33
#define PIN_WHL_B 34
#define PIN_X1 35
#define PIN_X2 36

// Smooth with 100 microsteps / 20k pulses/rev + input mouse at 1600DPI
static const float FREQ_MAX_HZ = 500000.f;
static const float FREQ_MIN_HZ = 1.f;
static const float FREQ_BASE_HZ = 500000.f;

static volatile float scale_xy_total = 1.f;
static volatile float scale_xy_mouse = 1.f;
static volatile float scale_y_mouse = 1.f;

static volatile bool direct_passthrough = true;

#define FIXED_UPDATE_MS 10
#define BRAKE_TIMEOUT_US 5000UL

#define UPDATE_INTERVAL 10000UL
volatile uint32_t last_update_us = 0;

static volatile int mouse_boost_max = 1000;
static volatile float mouse_boost_factor = 1.f;

static const float geomcnst_k = 0.8660254f,
                   geomcnst_c = 0.5f;

static volatile float brake_x = 1.f;
static volatile float brake_y = 1.f;
static volatile int16_t brake_min_mouse = 50;
static volatile uint32_t last_brake_us = 0;

volatile float mouse_slope_rel_up = 0.1f;
volatile float mouse_slope_rel_down = 0.1f;
volatile float mouse_slope_abs_up = 20.f;
volatile float mouse_slope_abs_down = 20.f;
static float g_prev_dx = 0.f, g_prev_dy = 0.f;
static uint32_t g_last_apply_us = 0;

#define ORTHOGONAL_SHIFT false


USB usb;
HIDUniversal hid(&usb);

#define MOVE_Q_CAP 32
struct MoveItem {
  int16_t dx, dy;
};
volatile uint8_t move_q_head = 0, move_q_tail = 0;
volatile MoveItem move_q[MOVE_Q_CAP];

static inline uint8_t MoveQNext(uint8_t x) {
  return (uint8_t)((x + 1) & (MOVE_Q_CAP - 1));
}

static inline void MoveQPushIsr(int16_t dx, int16_t dy) {
  if (dx == 0 && dy == 0) return;
  uint8_t h = move_q_head;
  uint8_t n = MoveQNext(h);
  if (n == move_q_tail) {
    return;
  }
  move_q[h].dx = dx;
  move_q[h].dy = dy;
  move_q_head = n;
}

static inline bool MoveQPop(MoveItem& out) {
  uint8_t t = move_q_tail;
  uint8_t h = move_q_head;
  if (t == h) return false;

  uint8_t s = SREG;
  cli();
  out.dx = move_q[t].dx;
  out.dy = move_q[t].dy;
  SREG = s;

  move_q_tail = MoveQNext(t);
  return true;
}

volatile int32_t dx_mouse = 0, dy_mouse = 0;
volatile uint32_t n_mouse = 0;
volatile int32_t dx_udp = 0, dy_udp = 0;
volatile uint32_t n_udp = 0;

inline void AccumulateMouse(int32_t dx, int32_t dy) {
  dx_mouse += dx;
  dy_mouse += dy;
  n_mouse++;
}

inline void AccumulateUdp(int32_t dx, int32_t dy) {
  dx_udp += dx;
  dy_udp += dy;
  n_udp++;
}

void HarvestAccumulator(float* x, float* y) {
  uint32_t nm, nu;
  int32_t mx, my, ux, uy;
  uint8_t s = SREG;
  cli();
  nm = n_mouse;
  nu = n_udp;
  mx = dx_mouse;
  my = dy_mouse;
  ux = dx_udp;
  uy = dy_udp;
  n_mouse = n_udp = 0;
  dx_mouse = dy_mouse = dx_udp = dy_udp = 0;
  SREG = s;

  float xm = nm ? (float)mx / (float)nm : 0.f;
  float ym = nm ? (float)my / (float)nm : 0.f;
  float xu = nu ? (float)ux / (float)nu : 0.f;
  float yu = nu ? (float)uy / (float)nu : 0.f;

  /*
  Disabled, not used.
  if (xm != 0.f || ym != 0.f) {
    int16_t sx = (int16_t)xm;
    int16_t sy = (int16_t)ym;
    MoveQPushIsr(sx, sy);
  }
  */

  *x = xm + xu;
  *y = ym + yu;
}

static inline void WriteLe16Udp(int16_t v) {
  uint8_t b[2] = { (uint8_t)(v & 0xFF), (uint8_t)((v >> 8) & 0xFF) };
  udp.write(b, 2);
}

static inline void SendMovePacketUdp(int16_t dx, int16_t dy) {
  udp.beginPacket(remote, remotePort);
  udp.write((uint8_t)0);
  WriteLe16Udp(dx);
  WriteLe16Udp(dy);
  udp.endPacket();
}

enum { LMB = 0,
       RMB,
       MMB,
       X1,
       X2 };

#define EVT_BTN_DOWN(btn) (uint8_t)((((btn)&0x7) << 4) | 0x08)
#define EVT_BTN_UP(btn) (uint8_t)((((btn)&0x7) << 4) | 0x00)
#define EVT_WHEEL_UP (uint8_t)(0x80 | 0x08)
#define EVT_WHEEL_DOWN (uint8_t)(0x80 | 0x00)

static const uint8_t PIN_BY_BTN[] = { PIN_LMB, PIN_RMB, PIN_MMB, PIN_X1, PIN_X2 };

static inline void RunMouseCommand(uint8_t e, bool recv) {
  bool is_wheel = (e & 0x80) != 0;
  uint8_t id = (e >> 4) & 0x07;
  bool val = (e & 0x08) != 0;

  if (direct_passthrough || recv) {
    if (!is_wheel) {
      digitalWrite(PIN_BY_BTN[id], val ? HIGH : LOW);
    } else {
      WheelEnqueue(val);
    }
  } else {
    udp.beginPacket(remote, remotePort);
    udp.write((uint8_t)1);
    udp.write(e);
    udp.endPacket();
  }
}

static inline float Clamp(float x) {
  if (x > 1.f) return 1.f;
  if (x < -1.f) return -1.f;
  return x;
}

static inline uint16_t OcrFor(float f) {
  if (f < FREQ_MIN_HZ) return 0;
  if (f > FREQ_MAX_HZ) f = FREQ_MAX_HZ;
  float o = (16000000.f / (2.f * f)) - 1.f;
  if (o < 15.f) o = 15.f;
  if (o > 65535.f) return 0;
  return (uint16_t)(o + 0.5f);
}

static inline void SetFreq_OC3A(uint16_t o) {
  if (o) {
    TCCR3A |= _BV(COM3A0);
    OCR3A = o;
  } else {
    TCCR3A &= ~_BV(COM3A0);
    digitalWrite(STEP_C, LOW);
  }
}

static inline void SetFreq_OC4A(uint16_t o) {
  if (o) {
    TCCR4A |= _BV(COM4A0);
    OCR4A = o;
  } else {
    TCCR4A &= ~_BV(COM4A0);
    digitalWrite(STEP_B, LOW);
  }
}

static inline void SetFreq_OC5A(uint16_t o) {
  if (o) {
    TCCR5A |= _BV(COM5A0);
    OCR5A = o;
  } else {
    TCCR5A &= ~_BV(COM5A0);
    digitalWrite(STEP_A, LOW);
  }
}

#define CAL_MAX 720
#define CAL_A_SCALE 1000U
#define CAL_R_SCALE 1000
#define CAL_S_SCALE 1000
static uint32_t CAL_AQ[CAL_MAX];
static int16_t CAL_RQ[CAL_MAX];
static int16_t CAL_SQ[CAL_MAX];
static uint16_t CAL_N = 0;
static bool CAL_OK = false;

static void SortCalibration() {
  if (CAL_N < 2) return;
  for (uint16_t i = 1; i < CAL_N; ++i) {
    uint32_t a = CAL_AQ[i];
    int16_t r = CAL_RQ[i], s = CAL_SQ[i];
    int j = i - 1;
    while (j >= 0 && CAL_AQ[j] > a) {
      CAL_AQ[j + 1] = CAL_AQ[j];
      CAL_RQ[j + 1] = CAL_RQ[j];
      CAL_SQ[j + 1] = CAL_SQ[j];
      --j;
    }
    CAL_AQ[j + 1] = a;
    CAL_RQ[j + 1] = r;
    CAL_SQ[j + 1] = s;
  }
}

static inline float Lerp(float a, float b, float t) {
  return a + (b - a) * t;
}

static void ApplyCalibration(float* x, float* y) {
  if (!CAL_OK) return;
  float xx = *x, yy = *y;
  if (xx == 0.f && yy == 0.f) return;

  float th_ccw = atan2f(yy, xx) * (180.f / (float)M_PI);
  if (th_ccw < 0.f) th_ccw += 360.f;

  float th_cw = 360.f - th_ccw;
  if (th_cw >= 360.f) th_cw -= 360.f;
  uint32_t thq = (uint32_t)lroundf(th_cw * (float)CAL_A_SCALE);

  float m = hypotf(xx, yy);

  float f, sh;
  if (CAL_N == 1) {
    f = (float)CAL_RQ[0] / (float)CAL_R_SCALE;
    sh = (float)CAL_SQ[0] / (float)CAL_S_SCALE;
  } else {
    uint16_t i = 0;
    while (i + 1 < CAL_N && !(CAL_AQ[i] <= thq && thq < CAL_AQ[i + 1])) ++i;
    auto lerp = [](float a, float b, float t) {
      return a + (b - a) * t;
    };

    if (thq < CAL_AQ[0]) {
      uint32_t a0 = CAL_AQ[CAL_N - 1], a1 = CAL_AQ[0] + 360U * CAL_A_SCALE;
      float t = (float)(thq + 360U * CAL_A_SCALE - a0) / (float)(a1 - a0);
      float r0 = (float)CAL_RQ[CAL_N - 1] / (float)CAL_R_SCALE;
      float r1 = (float)CAL_RQ[0] / (float)CAL_R_SCALE;
      float s0 = (float)CAL_SQ[CAL_N - 1] / (float)CAL_S_SCALE;
      float s1 = (float)CAL_SQ[0] / (float)CAL_S_SCALE;
      f = lerp(r0, r1, t);
      sh = lerp(s0, s1, t);
    } else if (i + 1 < CAL_N) {
      uint32_t a0 = CAL_AQ[i], a1 = CAL_AQ[i + 1];
      float t = (a1 > a0) ? ((float)(thq - a0) / (float)(a1 - a0)) : 0.f;
      float r0 = (float)CAL_RQ[i] / (float)CAL_R_SCALE;
      float r1 = (float)CAL_RQ[i + 1] / (float)CAL_R_SCALE;
      float s0 = (float)CAL_SQ[i] / (float)CAL_S_SCALE;
      float s1 = (float)CAL_SQ[i + 1] / (float)CAL_S_SCALE;
      f = lerp(r0, r1, t);
      sh = lerp(s0, s1, t);
    } else {
      uint32_t a0 = CAL_AQ[CAL_N - 1], a1 = CAL_AQ[0] + 360U * CAL_A_SCALE;
      float t = (float)(thq - a0) / (float)(a1 - a0);
      float r0 = (float)CAL_RQ[CAL_N - 1] / (float)CAL_R_SCALE;
      float r1 = (float)CAL_RQ[0] / (float)CAL_R_SCALE;
      float s0 = (float)CAL_SQ[CAL_N - 1] / (float)CAL_S_SCALE;
      float s1 = (float)CAL_SQ[0] / (float)CAL_S_SCALE;
      f = lerp(r0, r1, t);
      sh = lerp(s0, s1, t);
    }
  }

  float ang_rad = (th_ccw - sh) * ((float)M_PI / 180.f);
  float r2 = m * f;

  *x = r2 * cosf(ang_rad);
  *y = r2 * sinf(ang_rad);
}


ISR(TIMER2_COMPA_vect) {
  uint32_t now = micros();

  if ((now - last_update_us) < UPDATE_INTERVAL) return;
  last_update_us = now;

  float vx_harv = 0.f, vy_harv = 0.f;

  HarvestAccumulator(&vx_harv, &vy_harv);

  vy_harv = -vy_harv;

  if (ORTHOGONAL_SHIFT) {
    float tmp_x = vx_harv;
    vx_harv = vy_harv;
    vy_harv = -tmp_x;
  }

  if (vx_harv != 0.f || vy_harv != 0.f) ApplyCalibration(&vx_harv, &vy_harv);

  float vy = vx_harv * scale_xy_total / 5000.f;
  float vx = vy_harv * scale_xy_total / 5000.f;

  //Serial.print(vx); Serial.print(", "); Serial.println(vy);

  float mxy = fmaxf(fabsf(vx), fabsf(vy));
  if (mxy > 1.f) {
    vx /= mxy;
    vy /= mxy;
  }

  float w_A = geomcnst_c * vx - geomcnst_k * vy;
  float w_B = geomcnst_c * vx + geomcnst_k * vy;
  float w_C = -vx;
  float m = fmaxf(fmaxf(fabsf(w_A), fabsf(w_B)), fmaxf(fabsf(w_C), 1.f));
  w_A = w_A / m;
  w_B = w_B / m;
  w_C = w_C / m;

  float freq_A = FREQ_BASE_HZ * fabsf(w_A);
  float freq_B = FREQ_BASE_HZ * fabsf(w_B);
  float freq_C = FREQ_BASE_HZ * fabsf(w_C);

  digitalWrite(DIR_A, (w_A < 0) ? HIGH : LOW);
  digitalWrite(DIR_B, (w_B < 0) ? HIGH : LOW);
  digitalWrite(DIR_C, (w_C < 0) ? HIGH : LOW);

  SetFreq_OC3A(OcrFor(freq_A));
  SetFreq_OC4A(OcrFor(freq_B));
  SetFreq_OC5A(OcrFor(freq_C));
}

inline float apply_brake(float d, float brake_min, float factor) {
  float s = (d >= 0.f) ? 1.f : -1.f;
  float a = fabsf(d);
  float out_abs = (a > brake_min) ? (brake_min + (a - brake_min) * factor) : a;
  return s * out_abs;
}

/*
Logitech Superlight Pro:

Example movement packets:
00 00 D3 00 13 00 00 00 01 93 40 00 00
00 00 08 01 E2 FF 00 00 01 93 40 00 00
00 00 50 00 EE FF 00 00 01 93 40 00 00

Button and wheel events:
01 00 00 00 00 00 00 00 01 93 40 00 00  (LMB down)
00 00 00 00 00 00 00 00 01 93 40 00 00  (LMB up)
02 00 00 00 00 00 00 00 01 93 40 00 00  (RMB down)
00 00 00 00 00 00 00 00 01 93 40 00 00  (RMB up)
04 00 00 00 00 00 00 00 01 93 40 00 00  (MMB down)
00 00 00 00 00 00 00 00 01 93 40 00 00  (MMB up)
00 00 00 00 00 00 01 00 01 93 40 00 00  (scroll up)
00 00 00 00 00 00 FF 00 01 93 40 00 00  (scroll down)
08 00 00 00 00 00 00 00 01 93 40 00 00  (X1 down)
00 00 00 00 00 00 00 00 01 93 40 00 00  (X1 up)
10 00 00 00 00 00 00 00 01 93 40 00 00  (X2 down)
00 00 00 00 00 00 00 00 01 93 40 00 00  (X2 up)

Logitech G203:

Example movement packets:
00 00 FD FF FE FF 00 00
00 00 F5 FF F9 FF 00 00
00 00 FB FF FB FF 00 00

Button and wheel events:
01 00 00 00 00 00 00 00  (LMB down)
00 00 00 00 00 00 00 00  (LMB up)
02 00 00 00 00 00 00 00  (RMB down)
00 00 00 00 00 00 00 00  (RMB up)
00 00 00 00 00 00 01 00  (scroll up)
00 00 00 00 00 00 FF 00  (scroll down)
10 00 00 00 00 00 00 00  (X1 down)
00 00 00 00 00 00 00 00  (X1 up)
08 00 00 00 00 00 00 00  (X2 down)
00 00 00 00 00 00 00 00  (X2 up)

*/

static inline int16_t rd16le(const uint8_t* p) {
  return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void dumpBuf(uint8_t len, const uint8_t* buf) {
  for (uint8_t i = 0; i < len; ++i) {
    Serial.print(' ');
    if (buf[i] < 16) Serial.print('0');
    Serial.print(buf[i], HEX);
  }
  Serial.println();
}

static inline void mouse_slope_maybe_reset(uint32_t now_us) {
  if (g_last_apply_us == 0 || (uint32_t)(now_us - g_last_apply_us) > 10000UL) {
    g_prev_dx = 0.f;
    g_prev_dy = 0.f;
  }
}

static inline float mouse_slope_limit2(float prev, float v,
                                       float rel_up, float abs_up,
                                       float rel_dn, float abs_dn) {
  const float diff = v - prev;
  const bool up = (diff >= 0.f);
  const float lim = up
                      ? fmaxf(abs_up, fabsf(prev) * rel_up)
                      : fmaxf(abs_dn, fabsf(prev) * rel_dn);
  const float lo = prev - lim, hi = prev + lim;
  return (v < lo) ? lo : (v > hi) ? hi
                                  : v;
}

#define IDLE_ALERT_MS 1200UL
static volatile uint32_t g_last_mouse_ms = 0;
static volatile bool g_idle_sent = false;

static inline void SendInfoPacket(uint8_t code) {
  udp.beginPacket(remote, remotePort);
  udp.write((uint8_t)0xF0);
  udp.write(code);
  udp.endPacket();
}

class RawMouseParser : public HIDReportParser {
public:
  void Parse(USBHID*, bool, uint8_t len, uint8_t* buf) override {
    //dumpBuf(len, buf);

    if (len != 13) return;

    if (g_idle_sent) {
      SendInfoPacket(0x02);
      g_idle_sent = false;
    }
    g_last_mouse_ms = millis();

    const uint8_t btn_bits = (uint8_t)(buf[0] & 0x1F);
    const int16_t dx = rd16le(&buf[2]);
    const int16_t dy = rd16le(&buf[4]);
    const int8_t wheel = (int8_t)buf[6];

    const float v_abs = hypotf((float)dx, (float)dy);
    const float boost = (v_abs > (float)mouse_boost_max)
                          ? 1.f
                          : (mouse_boost_factor - (mouse_boost_factor - 1.f) * (v_abs / (float)mouse_boost_max));

    const float dx_b = apply_brake((float)dx * boost * brake_x, brake_min_mouse, brake_x);
    const float dy_b = apply_brake((float)dy * boost * brake_y, brake_min_mouse, brake_y);

    {
      uint32_t now = micros();
      mouse_slope_maybe_reset(now);

      const float dx_lim = mouse_slope_limit2(g_prev_dx, dx_b,
                                              mouse_slope_rel_up, mouse_slope_abs_up,
                                              mouse_slope_rel_down, mouse_slope_abs_down);
      const float dy_lim = mouse_slope_limit2(g_prev_dy, dy_b,
                                              mouse_slope_rel_up, mouse_slope_abs_up,
                                              mouse_slope_rel_down, mouse_slope_abs_down);

      g_prev_dx = dx_lim;
      g_prev_dy = dy_lim;
      g_last_apply_us = now;

      //Serial.println(dx_lim);

      uint8_t s = SREG;
      cli();
      AccumulateMouse((int32_t)lroundf(dx_lim * scale_xy_mouse),
                      (int32_t)lroundf(dy_lim * scale_xy_mouse * scale_y_mouse));
      SREG = s;
    }

    static uint8_t prev_btn = 0;
    uint8_t changed = (uint8_t)(btn_bits ^ prev_btn);
    if (changed) {
      for (uint8_t i = 0; i < 5; ++i) {
        uint8_t mask = (uint8_t)(1u << i);
        if (changed & mask) {
          RunMouseCommand((btn_bits & mask) ? EVT_BTN_DOWN(i) : EVT_BTN_UP(i), false);
        }
      }
      prev_btn = btn_bits;
    }

    static uint8_t combo = 0;
    static uint32_t t0 = 0;
    bool all3 = (btn_bits & ((1 << X1) | (1 << X2) | (1 << MMB)))
                == ((1 << X1) | (1 << X2) | (1 << MMB));

    if (combo == 0 && all3) {
      combo = 1;
      t0 = millis();
    } else if (combo == 1) {
      if (!all3) combo = 0;
      else if (millis() - t0 >= 300) {
        direct_passthrough = !direct_passthrough;
        scale_y_mouse = 1.f;
        combo = 2;
      }
    } else if (combo == 2 && !all3) {
      combo = 0;
    }

    if (wheel) {
      uint8_t evt = (wheel > 0) ? EVT_WHEEL_UP : EVT_WHEEL_DOWN;
      uint8_t n = (uint8_t)((wheel > 0) ? wheel : -wheel);
      if (n > 8) n = 8;
      while (n--) RunMouseCommand(evt, false);
    }
  }
} parser;

static void StartTimer2_1kHz() {
  TCCR2A = _BV(WGM21);
  TCCR2B = _BV(CS22);
  OCR2A = 249;
  TIMSK2 = _BV(OCIE2A);
}

static void StartTimer3_OC3A() {
  pinMode(STEP_C, OUTPUT);
  TCCR3A = _BV(COM3A0);
  TCCR3B = _BV(WGM32) | _BV(CS30);
  OCR3A = 159;
}

static void StartTimer4_OC4A() {
  pinMode(STEP_B, OUTPUT);
  TCCR4A = _BV(COM4A0);
  TCCR4B = _BV(WGM42) | _BV(CS40);
  OCR4A = 159;
}

static void StartTimer5_OC5A() {
  pinMode(STEP_A, OUTPUT);
  TCCR5A = _BV(COM5A0);
  TCCR5B = _BV(WGM52) | _BV(CS50);
  OCR5A = 159;
}

static inline void WheelInit() {
  pinMode(PIN_WHL_A, OUTPUT);
  pinMode(PIN_WHL_B, OUTPUT);
  digitalWrite(PIN_WHL_A, HIGH);
  digitalWrite(PIN_WHL_B, HIGH);
}

struct WheelSM {
  uint16_t pending;
  int8_t dir;
  uint8_t phase;
  uint32_t t_next;
};
static WheelSM g_wheel = { 0, 0, 0, 0 };

static const uint32_t WHEEL_US = 4000UL;

static inline void WheelEnqueue(bool up) {
  if (g_wheel.pending < 1000) g_wheel.pending++;
  g_wheel.dir = up ? +1 : -1;
  if (!g_wheel.phase) {
    g_wheel.phase = 1;
    g_wheel.t_next = micros();
  }
}

static inline void WheelSet(int ah, int bh) {
  digitalWrite(PIN_WHL_A, ah ? HIGH : LOW);
  digitalWrite(PIN_WHL_B, bh ? HIGH : LOW);
}

static inline void WheelUpdate() {
  while (g_wheel.phase) {
    if ((int32_t)(micros() - g_wheel.t_next) < 0) break;

    switch (g_wheel.phase) {
      case 1:
        WheelSet(1, 1);
        g_wheel.phase = 2;
        break;

      case 2:
        if (g_wheel.dir > 0) WheelSet(1, 0);
        else WheelSet(0, 1);
        g_wheel.phase = 3;
        break;

      case 3:
        if (g_wheel.dir > 0) WheelSet(0, 0), WheelSet(0, 1);
        else WheelSet(1, 0);
        g_wheel.phase = 4;
        break;

      case 4:
        WheelSet(1, 1);
        if (g_wheel.pending) g_wheel.pending--;
        g_wheel.phase = g_wheel.pending ? 1 : 0;
        break;
    }
    g_wheel.t_next += WHEEL_US;
  }
}

static inline void HandleCalibrationPacket(uint16_t len) {
  if (len < 1) return;
  uint8_t sub;
  udp.read(&sub, 1);
  len -= 1;

  if (sub == 0) {
    uint8_t s = SREG;
    cli();
    CAL_OK = false;
    CAL_N = 0;
    SREG = s;
    Serial.println(F("Calibration reset."));
  } else if (sub == 1) {
    uint8_t b[12];
    while (len >= 12 && CAL_N < CAL_MAX) {
      int r = udp.read(b, 12);
      if (r != 12) break;
      len -= 12;

      union {
        uint32_t u;
        float f;
      } a, fr, sa;
      a.u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
      fr.u = (uint32_t)b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
      sa.u = (uint32_t)b[8] | ((uint32_t)b[9] << 8) | ((uint32_t)b[10] << 16) | ((uint32_t)b[11] << 24);

      float angf = fmodf(a.f, 360.f);
      if (angf < 0) angf += 360.f;
      uint32_t aq = (uint32_t)lroundf(angf * (float)CAL_A_SCALE);
      int16_t rq = (int16_t)lroundf(fr.f * (float)CAL_R_SCALE);
      int16_t sq = (int16_t)lroundf(sa.f * (float)CAL_S_SCALE);

      CAL_AQ[CAL_N] = aq;
      CAL_RQ[CAL_N] = rq;
      CAL_SQ[CAL_N] = sq;

      Serial.print(angf, 3);
      Serial.print(", ");
      Serial.print(fr.f, 6);
      Serial.print(", ");
      Serial.println(sa.f, 6);

      ++CAL_N;
    }
    while (len > 0) {
      uint8_t dump[32];
      int r = udp.read(dump, len > sizeof(dump) ? sizeof(dump) : len);
      if (r <= 0) break;
      len -= (uint16_t)r;
    }
  } else if (sub == 2) {
    if (CAL_N > 0) {
      SortCalibration();
      uint8_t s = SREG;
      cli();
      CAL_OK = true;
      SREG = s;
      Serial.print(F("Calibration: rows = "));
      Serial.println(CAL_N);
    } else {
      Serial.println(F("Calibration: no rows."));
    }
  } else {
    while (len > 0) {
      uint8_t dump[32];
      int r = udp.read(dump, len > sizeof(dump) ? sizeof(dump) : len);
      if (r <= 0) break;
      len -= (uint16_t)r;
    }
  }
}

#define SET_ATOMIC(VAR, VAL) \
  do { \
    uint8_t s = SREG; \
    cli(); \
    (VAR) = (VAL); \
    SREG = s; \
  } while (0)

static inline bool readN(uint8_t* dst, size_t n) {
  int r = udp.read(dst, n);
  return r == (int)n;
}
static inline bool parse_u16_le(uint16_t& out) {
  uint8_t b[2];
  if (!readN(b, 2)) return false;
  out = (uint16_t)b[0] | ((uint16_t)b[1] << 8);
  return true;
}
static inline bool parse_u32_le(uint32_t& out) {
  uint8_t b[4];
  if (!readN(b, 4)) return false;
  out = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
  return true;
}
static inline bool parse_float_le(float& out) {
  uint32_t u;
  if (!parse_u32_le(u)) return false;
  memcpy(&out, &u, sizeof(out));
  return true;
}

static inline void drain(uint16_t& len) {
  uint8_t dump[32];
  while (len) {
    int r = udp.read(dump, len > sizeof(dump) ? sizeof(dump) : len);
    if (r <= 0) break;
    len -= (uint16_t)r;
  }
}

static inline void HandleConfigPacket(uint8_t id, uint16_t len, IPAddress rip, uint16_t rport) {
  (void)rip;
  (void)rport;
  bool ok = false;

  auto apply_float = [&](volatile float& var) -> bool {
    if (len < 4) return false;
    float v;
    if (!parse_float_le(v)) return false;
    SET_ATOMIC(var, v);
    len -= 4;
    return true;
  };
  auto apply_bool = [&](volatile bool& var) -> bool {
    if (len < 1) return false;
    uint8_t b;
    if (!readN(&b, 1)) return false;
    SET_ATOMIC(var, b != 0);
    len -= 1;
    return true;
  };
  auto apply_u16_to_i16 = [&](volatile int16_t& var) -> bool {
    if (len < 2) return false;
    uint16_t v;
    if (!parse_u16_le(v)) return false;
    SET_ATOMIC(var, (int16_t)v);
    len -= 2;
    return true;
  };
  auto apply_u16_to_int = [&](volatile int& var) -> bool {
    if (len < 2) return false;
    uint16_t v;
    if (!parse_u16_le(v)) return false;
    SET_ATOMIC(var, (int)v);
    len -= 2;
    return true;
  };

  switch (id) {
    case 1: ok = apply_float(scale_xy_total); break;
    case 2: ok = apply_float(scale_xy_mouse); break;
    case 3: ok = apply_float(scale_y_mouse); break;
    case 4: ok = apply_bool(direct_passthrough); break;
    case 5:
      ok = apply_u16_to_i16(brake_min_mouse);
      if (ok) {
        Serial.print(F("brake_min_mouse set to "));
        Serial.println(brake_min_mouse);
      }
      break;
    case 6:
      ok = apply_u16_to_int(mouse_boost_max);
      if (ok) {
        Serial.print(F("mouse_boost_max set to "));
        Serial.println(mouse_boost_max);
      }
      break;
    case 7:
      ok = apply_float(mouse_boost_factor);
      if (ok) {
        Serial.print(F("mouse_boost_factor set to "));
        Serial.println(mouse_boost_factor);
      }
      break;
    default: break;
  }

  if (len) drain(len);
}


void setup() {
  Serial.begin(115200);

  pinMode(10, OUTPUT);
  digitalWrite(10, HIGH);
  pinMode(44, OUTPUT);
  digitalWrite(44, HIGH);
  pinMode(53, OUTPUT);
  digitalWrite(53, HIGH);
  pinMode(DIR_A, OUTPUT);
  pinMode(DIR_B, OUTPUT);
  pinMode(DIR_C, OUTPUT);
  digitalWrite(DIR_A, LOW);
  digitalWrite(DIR_B, LOW);
  digitalWrite(DIR_C, LOW);

  pinMode(PIN_MMB, OUTPUT);
  pinMode(PIN_LMB, OUTPUT);
  pinMode(PIN_RMB, OUTPUT);
  pinMode(PIN_X1, OUTPUT);
  pinMode(PIN_X2, OUTPUT);
  digitalWrite(PIN_MMB, LOW);
  digitalWrite(PIN_LMB, LOW);
  digitalWrite(PIN_RMB, LOW);
  digitalWrite(PIN_X1, LOW);
  digitalWrite(PIN_X2, LOW);

  WheelInit();

  SPI.begin();
  SPI.setClockDivider(SPI_CLOCK_DIV4);

  Ethernet.begin(mac, ip);
  udp.begin(localPort);

  if (usb.Init() != 0) Serial.println(F("USB init failed!"));
  hid.SetReportParser(0, &parser);

  StartTimer5_OC5A();
  StartTimer4_OC4A();
  StartTimer3_OC3A();
  StartTimer2_1kHz();
  sei();
  last_brake_us = micros();
  last_update_us = micros();

  wdt_enable(WDTO_1S);  // watchdog on

  Serial.println(F("Ready."));
}

void loop() {
  usb.Task();

  {
    int ps;
    while ((ps = udp.parsePacket()) >= 1) {
      uint8_t typ;
      udp.read(&typ, 1);
      if (typ == 0 && ps >= 5) {
        uint8_t b[4];
        udp.read(b, 4);
        int16_t dx = (int16_t)(b[0] | (b[1] << 8));
        int16_t dy = (int16_t)(b[2] | (b[3] << 8));
        uint8_t s = SREG;
        cli();
        AccumulateUdp((int32_t)lroundf((float)dx), (int32_t)lroundf((float)dy));
        SREG = s;
        while (udp.available()) (void)udp.read();
      } else if (typ == 1 && ps >= 2) {
        uint8_t e;
        udp.read(&e, 1);
        RunMouseCommand(e, true);
        while (udp.available()) (void)udp.read();
      } else if (typ == 2 && ps >= 2) {
        uint8_t id;
        udp.read(&id, 1);
        IPAddress rip = udp.remoteIP();
        uint16_t rport = udp.remotePort();
        HandleConfigPacket(id, (uint16_t)(ps - 2), rip, rport);
      } else if (typ == 3 && ps >= 9) {
        uint8_t b[8];
        udp.read(b, 8);
        union {
          uint32_t u;
          float f;
        } vx, vy;
        vx.u = (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
        vy.u = (uint32_t)b[4] | ((uint32_t)b[5] << 8) | ((uint32_t)b[6] << 16) | ((uint32_t)b[7] << 24);
        uint8_t s = SREG;
        cli();
        brake_x = vx.f;
        brake_y = vy.f;
        SREG = s;
        last_brake_us = micros();
        while (udp.available()) (void)udp.read();
      } else if (typ == 4 && ps >= 2) {
        HandleCalibrationPacket((uint16_t)(ps - 1));
      } else if (typ == 5 && ps >= 2) {
        uint8_t id;
        udp.read(&id, 1);
        IPAddress rip = udp.remoteIP();
        uint16_t rport = udp.remotePort();

        Serial.println(F("Ping received!"));

        if (id == 0) {
          static const char msg[] = "Hello from Arduino!";
          udp.beginPacket(rip, rport);
          udp.write((uint8_t)5);
          udp.write((uint8_t)0);
          udp.write((const uint8_t*)msg, sizeof(msg) - 1);
          udp.endPacket();
        }

        while (udp.available()) (void)udp.read();
      } else {
        while (udp.available()) (void)udp.read();
      }
    }
  }

  /*
  Disabled, unhandled bug in the receiver.
  {
    MoveItem it;
    while (MoveQPop(it)) {
      SendMovePacketUdp(it.dx, it.dy);
    }
  }
  */
  WheelUpdate();

  if (BRAKE_TIMEOUT_US) {
    uint32_t now = micros();
    if ((uint32_t)(now - last_brake_us) > BRAKE_TIMEOUT_US) {
      if (brake_x != 1.f || brake_y != 1.f) {
        uint8_t s = SREG;
        cli();
        brake_x = 1.f;
        brake_y = 1.f;
        SREG = s;
      }
    }
  }

  if (!g_idle_sent && g_last_mouse_ms != 0) {
    uint32_t now_ms = millis();
    if ((uint32_t)(now_ms - g_last_mouse_ms) >= IDLE_ALERT_MS) {
      SendInfoPacket(0x01);
      g_idle_sent = true;
    }
  }

  wdt_reset();
}
