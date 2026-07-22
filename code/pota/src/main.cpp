// ============================================================
//  main.cpp — BasketBot POTA (Hoop) ESP32
//  ELE 495 — Otonom Basketbol Robotu
//
//  5 cift lazer verici/alici pota agzina yerlestirilmis durumda.
//  Vericiler dogrudan VCC/GND ile surekli acik (GPIO gerekmiyor).
//  Aliciler dijital cikis veriyor ve INPUT_PULLUP ile okunuyor:
//      pin == LOW  (0) -> lazer alici tarafinda goruluyor  (bos, kesilmemis)
//      pin == HIGH (1) -> lazer kesilmis (top / engel var)
//
//  ONEMLI: Lazerlerin puanla dogrudan bir ilgisi YOK. Lazerler sadece
//  "top potadan gecti" tetikleyicisidir. Kac puan eklenecegi robotun
//  KENDI renk sensorunden (aracin atis yaptigi bolge - yesil/mavi/kirmizi)
//  belirlenir. Bu yuzden pota ESP'si sadece robota "BASKET OLDU" diye
//  haber verir (http://192.168.4.1/basket), puan hesabini robot yapar
//  ve sonucu (bolge adi, eklenen puan, toplam skor) cevap olarak geri
//  doner; biz de bunu Serial Monitor'de gosteririz.
//
//  ── YANLIS ALGILAMA / ARIZA KORUMASI ──────────────────────────
//  Lazer/alici modulleri hassas oldugu icin bazen gercek bir top
//  gecisi olmadan lazer aninda kopabiliyor (titresim, hizalama
//  kaymasi, elektriksel gurultu, onune bir sey takilmasi vb).
//  Gercek bir top gecisinde lazer sadece KISA bir sure (birkac -
//  birkac onlarca ms) kesik kalir, sonra hemen normale doner.
//  Eger bir lazer MAX_BALL_BREAK_MS suresinden UZUN kesik kalirsa,
//  bu bir top gecisi degil, ARIZA/HIZALAMA SORUNU olarak kabul
//  edilir: skor GONDERILMEZ, Serial Monitor'e periyodik uyari
//  yazilir ve lazer tekrar normale (LOW) donene kadar sistem o
//  olay icin kilitli kalir - yani lazer surekli kesikken sonsuz
//  skor yazma ONLENMIS olur.
//
//  Tek bir lazerden gecmek basket saymak icin yeterlidir; birden
//  fazla lazer neredeyse ayni anda kesilse bile TEK basket bildirimi
//  gonderilir (bkz. COLLECT_WINDOW_MS / COOLDOWN_MS).
//
//  BOARD: Duz ESP32 30 pin (DOIT ESP32 DEVKIT V1) kullaniliyor.
//  Bu kartlarin uzerinde pinlerin yaninda "D.." seklinde silkscreen
//  yazar (ornegin "D4", "D5", "D18", "D19", "D21"); bu D-numaralari
//  koddaki GPIO numaralariyla BIREBIR AYNIDIR (D4 = GPIO4 gibi).
// ============================================================

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>

// ── Robot ESP'sinin AP bilgileri ────────────────────────────────
const char*    ROBOT_SSID     = "BasketBot";
const char*    ROBOT_PASSWORD = "12345678";
const char*    ROBOT_HOST     = "192.168.4.1";   // ESP32 AP varsayilan IP'si
const uint16_t ROBOT_PORT     = 80;

// ── Lazer pinleri ─────────────────────────────────────────────────
// Karttaki "D.." yazan pinlerin GPIO karsiliklari (30 pin DOIT ESP32 DEVKIT V1):
//   D4 -> 4   D5 -> 5   D18 -> 18   D19 -> 19   D21 -> 21
const uint8_t  LASER_COUNT             = 5;
const uint8_t  LASER_PINS[LASER_COUNT] = {4, 5, 18, 19, 21};

// ── Zamanlama ayarlari ────────────────────────────────────────────
const unsigned long POLL_INTERVAL_MS   = 2;    // pinleri okuma araligi
const unsigned long COLLECT_WINDOW_MS  = 40;   // ilk lazer kesildikten sonra digerlerini "birlikte" saymak icin bekleme suresi
const unsigned long COOLDOWN_MS        = 600;  // basarili bir basketten sonra yeni algilamayi kilitleme suresi (cift sayimi engeller)
const unsigned long MIN_BALL_BREAK_MS  = 8;    // top gecisinde lazerin en az bu kadar kesik kalmasi beklenir - altinda GURULTU/TITRESIM sayilir, skor gonderilmez
const unsigned long MAX_BALL_BREAK_MS  = 150;  // top gecisinde lazerin en fazla bu kadar kesik kalmasi beklenir - uzerinde ARIZA sayilir
const unsigned long FAULT_WARN_MS      = 3000; // ariza durumunda kac ms'de bir tekrar uyari basilsin

// ── Algilama durum makinesi ────────────────────────────────────────
// NOT: Ariza kilidi PIN BAZINDA tutulur - bir lazer arizali sayilsa bile
// digerleri normal calismaya devam eder, sistem toptan kilitlenmez.
enum DetState { DET_IDLE, DET_COLLECTING };
DetState      detState                       = DET_IDLE;
unsigned long eventStart                     = 0;
int8_t        primaryLaser                   = -1;
bool          triggeredInWindow[LASER_COUNT] = {false, false, false, false, false};
bool          primaryCleared                 = false;  // primary lazer LOW'a dondu mu
unsigned long primaryBreakDuration           = 0;       // primary lazerin kesintisiz ne kadar kesik kaldigi

// Her lazer icin ayri ayri: ne zamandir kesintisiz kesik oldugu, arizali sayilip
// sayilmadigi ve en son ne zaman uyari basildigi
unsigned long brokenSince[LASER_COUNT]   = {0, 0, 0, 0, 0};
bool          faulted[LASER_COUNT]       = {false, false, false, false, false};
unsigned long lastFaultWarn[LASER_COUNT] = {0, 0, 0, 0, 0};

unsigned long lastPoll      = 0;
unsigned long cooldownUntil = 0;

// ── Robota hangi lazerin arizali/normal oldugunu bildir (UI'da gorunmesi icin) ──
void notifyRobotFault(uint8_t pin, bool isStart) {
    if (WiFi.status() != WL_CONNECTED) return;
    HTTPClient http;
    String url = "http://" + String(ROBOT_HOST) + ":" + String(ROBOT_PORT)
               + "/laserfault?gpio=GPIO" + String(pin)
               + "&state=" + (isStart ? "start" : "clear");
    http.begin(url);
    http.GET();
    http.end();
}

// ── Her lazeri bagimsiz olarak izle: uzun sure kesik kalirsa ARIZALI isaretle ──
// Bu fonksiyon diger lazerlerden BAGIMSIZ calisir; bir lazer arizali olsa bile
// digerlerinin algilamasini ETKILEMEZ.
void updateFaultTracking() {
    unsigned long now = millis();
    for (uint8_t i = 0; i < LASER_COUNT; i++) {
        bool broken = (digitalRead(LASER_PINS[i]) == HIGH);
        if (broken) {
            if (brokenSince[i] == 0) brokenSince[i] = now;
            unsigned long dur = now - brokenSince[i];

            if (!faulted[i] && dur >= MAX_BALL_BREAK_MS) {
                faulted[i] = true;
                lastFaultWarn[i] = now;
                Serial.println("──────────────────────────────");
                Serial.printf("UYARI: GPIO%d lazeri %lums'dir kesik durumda!\n", LASER_PINS[i], dur);
                Serial.println("Bu bir top gecisi degil gibi gorunuyor (ariza/hizalama kaymasi olabilir).");
                Serial.printf("GPIO%d skor icin devre disi birakildi, diger lazerler normal calismaya devam ediyor.\n", LASER_PINS[i]);
                Serial.println("──────────────────────────────");
                notifyRobotFault(LASER_PINS[i], true);  // robota da bildir -> UI'da gorunsun
            }
            else if (faulted[i] && now - lastFaultWarn[i] >= FAULT_WARN_MS) {
                lastFaultWarn[i] = now;
                Serial.printf("Hala kesik: GPIO%d (%lu sn) - kontrol edilmesi gerekebilir.\n",
                              LASER_PINS[i], dur / 1000);
            }
        } else {
            if (faulted[i]) {
                Serial.printf("GPIO%d lazeri tekrar normale döndü, skor icin tekrar aktif.\n", LASER_PINS[i]);
                notifyRobotFault(LASER_PINS[i], false);  // robota da bildir -> UI'da gorunsun
            }
            brokenSince[i] = 0;
            faulted[i]     = false;
        }
    }
}

// ── Robot ESP'sine WiFi istasyon (STA) olarak baglan ────────────────
void connectToRobot() {
    Serial.printf("Robot AP'sine baglaniliyor: %s ...\n", ROBOT_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.begin(ROBOT_SSID, ROBOT_PASSWORD);

    unsigned long start = millis();
    while (WiFi.status() != WL_CONNECTED) {
        delay(300);
        Serial.print(".");
        if (millis() - start > 15000) {
            Serial.println("\nBaglanti kurulamadi, tekrar denenecek...");
            start = millis();
        }
    }
    Serial.println("\nRobota baglandi! IP: " + WiFi.localIP().toString());
}

// Pencerede tetiklenen lazerlerin "GPIO5,GPIO6" seklindeki listesini olustur
String buildGpioTag() {
    String tag = "";
    for (uint8_t i = 0; i < LASER_COUNT; i++) {
        if (triggeredInWindow[i]) {
            if (tag.length()) tag += ",GPIO" + String(LASER_PINS[i]);
            else              tag  = "GPIO" + String(LASER_PINS[i]);
        }
    }
    return tag;
}

// ── Robota "top gecti" diye haber ver, sonucu (bolge/puan/skor) geri al ──
// Robot /basket cevabinda su formati doner: "BASKET_OK;zone=..;points=N;total=N"
void notifyRobotAndPrintResult(const String& gpioTag) {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("HATA: WiFi bagli degil, robota haber verilemedi!");
        return;
    }
    HTTPClient http;
    String url = "http://" + String(ROBOT_HOST) + ":" + String(ROBOT_PORT)
               + "/basket?gpio=" + gpioTag;
    http.begin(url);
    int httpCode = http.GET();

    if (httpCode <= 0) {
        Serial.printf("-> HATA: Robota ulasilamadi (%s)\n", http.errorToString(httpCode).c_str());
        http.end();
        return;
    }

    String resp = http.getString();
    http.end();

    // "BASKET_OK;zone=Yesil-5puan;points=3;total=12" seklindeki cevabi ayikla
    String zone = "?";
    String points = "?";
    String total = "?";
    int zi = resp.indexOf("zone=");
    int pi = resp.indexOf("points=");
    int ti = resp.indexOf("total=");
    if (zi >= 0) zone   = resp.substring(zi + 5, resp.indexOf(';', zi));
    if (pi >= 0) points = resp.substring(pi + 7, resp.indexOf(';', pi));
    if (ti >= 0) total  = resp.substring(ti + 6);

    Serial.printf("-> Robot cevap verdi: Bulunan bolge: %s, Eklenen puan: %s, Toplam skor: %s\n",
                  zone.c_str(), points.c_str(), total.c_str());
}

// ── Gecerli bir top gecisi olarak onaylandiginda cagrilir ──────────
void reportBasket() {
    String gpioTag = buildGpioTag();
    int triggeredCount = 0;
    for (uint8_t i = 0; i < LASER_COUNT; i++) if (triggeredInWindow[i]) triggeredCount++;

    Serial.println("──────────────────────────────");
    if (triggeredCount > 1) {
        Serial.println(gpioTag + " birlikte algiladi!");
    } else {
        Serial.println(gpioTag + "'deki lazer topu algiladi!");
    }
    Serial.println("Top basket oldu! Robota bildiriliyor...");

    notifyRobotAndPrintResult(gpioTag);
    Serial.println("──────────────────────────────");
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== BasketBot POTA - Lazer Basket Algilama ===");

    for (uint8_t i = 0; i < LASER_COUNT; i++) {
        pinMode(LASER_PINS[i], INPUT_PULLUP);
        Serial.printf("Lazer %d -> GPIO%d (kart uzerinde \"D%d\" yazan pin)\n",
                      i + 1, LASER_PINS[i], LASER_PINS[i]);
    }

    connectToRobot();
    Serial.println("Sistem hazir, lazerler izleniyor...\n");
}

void loop() {
    // WiFi baglantisi koparsa yeniden dene
    if (WiFi.status() != WL_CONNECTED) {
        connectToRobot();
    }

    unsigned long now = millis();
    if (now - lastPoll < POLL_INTERVAL_MS) return;
    lastPoll = now;

    // Her lazeri BAGIMSIZ olarak ariza acisindan izle (skor mantigindan ayri).
    // Bir lazer arizali sayilsa bile bu, sadece kendi triggerini iptal eder;
    // digerlerinin asagidaki tespit dongusune katilmasini ENGELLEMEZ.
    updateFaultTracking();

    switch (detState) {

        case DET_IDLE: {
            if (now < cooldownUntil) return;   // onceki basketten sonra kisa bir kilitleme suresi

            for (uint8_t i = 0; i < LASER_COUNT; i++) {
                if (faulted[i]) continue;  // arizali/surekli kesik lazeri yeni tetikleme icin ATLA
                if (digitalRead(LASER_PINS[i]) == HIGH) {  // HIGH = lazer kesildi
                    detState             = DET_COLLECTING;
                    eventStart           = now;
                    primaryLaser         = (int8_t)i;
                    primaryCleared       = false;
                    primaryBreakDuration = 0;
                    for (uint8_t k = 0; k < LASER_COUNT; k++) triggeredInWindow[k] = false;
                    triggeredInWindow[i] = true;
                    break;
                }
            }
            break;
        }

        case DET_COLLECTING: {
            // Pencere suresince kesilen (ve arizali OLMAYAN) tum lazerleri isaretle
            for (uint8_t i = 0; i < LASER_COUNT; i++) {
                if (!faulted[i] && digitalRead(LASER_PINS[i]) == HIGH) triggeredInWindow[i] = true;
            }

            unsigned long elapsed          = now - eventStart;
            bool          primaryStillHigh = (digitalRead(LASER_PINS[primaryLaser]) == HIGH);

            // Primary lazer ilk kez LOW'a donduyse, ne kadar sure kesintisiz kesik
            // kaldigini kaydet - bu, gercek top gecisi ile kisa gurultu/titresimi
            // ayirt etmek icin kullanilacak.
            if (!primaryCleared && !primaryStillHigh) {
                primaryCleared       = true;
                primaryBreakDuration = elapsed;
            }

            if (primaryCleared && primaryBreakDuration < MIN_BALL_BREAK_MS) {
                // Lazer COK KISA sure kesik kaldi (orn. pota titremesi/elektriksel
                // gurultu) - bu bir top gecisi degil. Skor GONDERILMEZ, olay iptal.
                Serial.printf("Gurultu/titresim algilandi: GPIO%d sadece %lums kesik kaldi (min %lums gerekli) - skor sayilmadi.\n",
                              LASER_PINS[primaryLaser], primaryBreakDuration, MIN_BALL_BREAK_MS);
                detState = DET_IDLE;
            }
            else if (primaryCleared && elapsed >= COLLECT_WINDOW_MS) {
                // Lazer normale donmus (yeterince uzun kesik kalarak), toplama
                // penceresi de doldu -> gercek bir top gecisi
                reportBasket();
                cooldownUntil = now + COOLDOWN_MS;
                detState      = DET_IDLE;
            }
            else if (!primaryCleared && elapsed >= MAX_BALL_BREAK_MS) {
                // Lazer hala kesik ve makul top-gecis suresini asti. Bu durum zaten
                // updateFaultTracking() tarafindan GPIO bazinda "arizali" isaretlenmis
                // olacak (ayni MAX_BALL_BREAK_MS esigi). Biz sadece bu tespit denemesini
                // iptal edip IDLE'a donuyoruz - boylece diger (arizali olmayan) lazerler
                // hemen bir sonraki taramada normal sekilde devreye girebilir.
                detState = DET_IDLE;
            }
            // else: primary hala gecerli aralikta (MIN ile MAX arasinda / henuz penceresi
            // dolmadi) - beklemeye devam
            break;
        }
    }
}
