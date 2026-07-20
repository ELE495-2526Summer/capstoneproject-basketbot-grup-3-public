#pragma once

// ============================================================
//  config.h — BasketBot Pin Haritası
//  Motor sürücü: L298N (tek kart, 4 motor paralel)
//  Sol ön + sol arka → Motor A
//  Sağ ön + sağ arka → Motor B
// ============================================================

// ── L298N #1 — Hareket motorları ────────────────────────────
#define LEFT_ENA   4     // PWM sol
#define LEFT_IN1   5     // Sol yön 1
#define LEFT_IN2   6     // Sol yön 2

#define RIGHT_ENB  16    // PWM sağ
#define RIGHT_IN3  18    // Sağ yön 1
#define RIGHT_IN4  17    // Sağ yön 2

// ── L298N #2 — Mancınık motoru ───────────────────────────────
#define CAT_EN     7     // PWM mancınık
#define CAT_IN1    15    // Mancınık yön 1
#define CAT_IN2    2     // Mancınık yön 2

// ── HC-SR04 — 3 ultrasonik sensör ───────────────────────────
#define US_BACK_TRIG   36
#define US_BACK_ECHO   35
#define US_LEFT_TRIG   37
#define US_LEFT_ECHO   38
#define US_RIGHT_TRIG  39
#define US_RIGHT_ECHO  40

// ── TCS3200 — renk sensörü ───────────────────────────────────
#define TCS_S0   41
#define TCS_S1   42
#define TCS_S2   1
#define TCS_S3   3
#define TCS_OUT  47

// ── TCRT5000 — 5 kanallı kenar sensörü ──────────────────────
#define TCRT_1   48
#define TCRT_2   45
#define TCRT_3   0
#define TCRT_4   33
#define TCRT_5   34

// ── Motor hız sabitleri ──────────────────────────────────────
#define MOTOR_SPEED_NORMAL  160
#define MOTOR_SPEED_TURN    130
#define MOTOR_SPEED_SLOW    123

// ── Mancınık sabitleri ───────────────────────────────────────
#define CAT_SPEED       200
#define CAT_FIRE_MS    1200
#define CAT_RELOAD_MS   800

// ── Dönüş süresi (ms) — fiziksel test ile ayarla ───────────
#define TURN_90_MS  2000   // 90° dönüş için gereken süre

// ── Mesafe sabitleri ─────────────────────────────────────────
#define STOP_DISTANCE_CM    30
#define ALIGN_TOLERANCE_CM   5

// ── TCS3200 #2 — ön renk sensörü ────────────────────────────
#define TCS2_S0   9
#define TCS2_S1   10
#define TCS2_S2   13
#define TCS2_S3   14
#define TCS2_OUT  21

// ── WiFi ─────────────────────────────────────────────────────
#define WIFI_SSID      "BasketBot"
#define WIFI_PASSWORD  "12345678"

// ── LEDC PWM kanalları ───────────────────────────────────────
#define PWM_FREQ        1000
#define PWM_RESOLUTION     8

#define CH_LEFT   0
#define CH_RIGHT  1
#define CH_CAT    2