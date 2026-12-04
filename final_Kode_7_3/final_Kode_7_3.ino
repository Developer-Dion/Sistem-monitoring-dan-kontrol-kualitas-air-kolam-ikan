/**
 * @file 2.0_Sidang_2.ino
 * @author Dion Faizal Saputra
 * @brief Sistem Monitoring dan Kendali Kualitas Air Tambak Berbasis IoT
 * @version 3.0
 * @date 2026-07-30
 * 
 * @details Program ini mengimplementasikan sistem kendali hibrida (Fuzzy-Threshold)
 * untuk menjaga kualitas air (pH, Suhu, Kekeruhan, Level Air). Arsitektur perangkat lunak 
 * dibangun menggunakan sistem non-blocking (berbasis millis) dan FreeRTOS untuk multithreading,
 * memisahkan tugas kontrol perangkat keras (Core 1) dan komunikasi jaringan Telegram (Core 0).
 */

// =====================================================
// LIBRARY, ENUM, & FUNCTION PROTOTYPES
// =====================================================

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <time.h>

/**
 * @brief Mode operasional budidaya yang menentukan parameter ambang batas sensor.
 */
enum FishMode { MODE_NILA, MODE_BELUT, MODE_MUJAIR };

// --- Utilitas, Keanggotaan Fuzzy, & Manajemen Mode/Hari ---
void sendTelegram(const char* pesan);
float getBahuKiri(float x, float a, float b);
float getSegitiga(float x, float a, float b, float c);
float getTrapesium(float x, float a, float b, float c, float d);
float getBahuKanan(float x, float a, float b);
void setFishMode(FishMode mode);
void cekPergantianHari();
void urutkanInt(int arr[], int n);

// --- Subsistem pH ---
unsigned long hitungSisaKuotaDetik(unsigned long batasMs, unsigned long terpakaiMs);
bool kuotaHabis(unsigned long terpakaiMs, unsigned long batasMs);
float batasiDurasiKuota(float durasi, unsigned long terpakaiMs, unsigned long batasMs, bool &lockdown);
void simpanMasaTenang(unsigned long jedaMs);
void pulihkanMasaTenang();
void sinkronkanMasaTenang();
void hitungParameterPompa(float x, float &S, int &pwm, unsigned long &jedaMs, unsigned long &batasMs);
void kalkulasiParameterDinamis();
void handleSensorPH();
void prosesFuzzyPH(float ph);
void matikanSemuaPompa();
void aktifkanPompa(int pinPwm, float durasiDetik);
void matikanPompaSelesai(bool &aktif, int pinPwm, unsigned long jedaMs, const char* nama, unsigned long sekarang);
void eksekusiPompa();

// --- Subsistem Turbidity ---
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max);
float voltageToNTU(float v);
float convertToNTU(int adc);
int medianInt(int arr[], int n);
void handleSensorTurbidity();
void hitungMiuTurbidity(float ntu, float &jernih, float &sedikitKeruh, float &keruh, float &sangatKeruh);
void hitungLabelFuzzyTurbidity(float ntu);
float prosesFuzzyTurbidity(float ntu);
void nyalakanPompaFiltrasi(unsigned long durasi);
void matikanPompaFiltrasi();

// --- Subsistem Suhu Air ---
void handleSensorSuhu();
const char* getIndikatorSuhu();
const char* getSaranSuhu();

// --- Subsistem Level Air ---
void handleSensorWater();
void solenoidON();
void solenoidOFF();

// --- Telegram, Jaringan Core 0, & Diagnostik ---
void handleTelegramBot();
void handleWiFi();
void JaringanLoop(void * parameter);
void cetakDiagnostikKelistrikan();

// =====================================================
// KONFIGURASI JARINGAN, TELEGRAM, & FREERTOS
// =====================================================

const char* ssid     = "Pinjam dulu seratus";
const char* password = "modaldikit";

#define BOT_TOKEN "8430903019:AAHEgPm-0zlI02Bxwu5UIcRqCMSeHC2OaIo"
#define CHAT_ID "1596316793"

WiFiClientSecure secured_client;
UniversalTelegramBot bot(BOT_TOKEN, secured_client);

QueueHandle_t antreanTelegram = NULL; // Buffer untuk mencegah bentrokan akses jaringan antar Core

// =====================================================
// PEMETAAN PIN PERANGKAT KERAS & KONSTANTA ADC
// =====================================================

#define SUHU_PIN      4

#define PH_PIN        6
#define PWM_PH_UP     8   
#define PWM_PH_DOWN   7   

#define WATER_SENSOR  9
#define RELAY_WATER   10

#define TURBIDITY_SENSOR 5
#define RELAY_FILTRASI   2


#define ADC_VREF        3.3     // Tegangan referensi internal ESP32
#define ADC_RESOLUTION  4095.0  // Resolusi ADC 12-bit

// =====================================================
// VARIABEL GLOBAL SISTEM & MODE OPERASIONAL
// =====================================================

FishMode currentMode = MODE_NILA;
const char* currentModeName = "Nila (Bioflok)";

// Titik referensi Fuzzy untuk pH (Berubah tergantung FishMode)
float pH_Ideal_A = 6.5, pH_Ideal_B = 7.0, pH_Ideal_C = 8.0, pH_Ideal_D = 8.5;

bool autoMode = true;

Preferences preferences; // Objek NVS untuk menyimpan data secara permanen

// Variabel Timer Polling
unsigned long lastWiFiCheck = 0;
unsigned long lastTelegramCheck = 0;
unsigned long lastDiagTime = 0;

unsigned long sensorGraceStart = 0;
const unsigned long SENSOR_GRACE_MS = 60000;
bool inSensorGrace = true;
unsigned long bootTime = 0;
const unsigned long BOOT_DELAY_MS = 300000; // Pemanasan sirkuit analog 5 Menit

int tanggalTerakhir = 0;

// =====================================================
// VARIABEL SUBSISTEM PH (KALIBRASI, L298N, FILTER, & SAFE-MODE)
// =====================================================

// Variabel Failsafe & Kalibrasi pH
float VOLT_PH4  = 2.655;
float VOLT_PH7  = 2.338;
float VOLT_PH9  = 2.130;
float offset_pH = 0.0;
float phValue   = 7.0;

float phSebelumAnomali = 7.0;   // pH valid terakhir sebelum safe mode (acuan pemulihan)
float lastPhValue = 7.0;
int phFailCount = 0;
bool isPhInitialized = false;

// Parameter pompa L298N (PWM) hasil kalibrasi titrasi buffer
float bufferUpML   = 5.0;                  // Disimpan di NVS: "buf_up"
float bufferDownML = 5.0;                  // Disimpan di NVS: "buf_down"
float kecepatanUpPct   = 50.0;             // Kecepatan pompa UP (%)
float kecepatanDownPct = 50.0;             // Kecepatan pompa DOWN (%)
int pwmUp   = 128;                         // Nilai PWM 8-bit (0 - 255)
int pwmDown = 128;
unsigned long jedaStabilisasi = 3600000;   // ms, satu masa tenang bersama untuk pH UP & DOWN
bool jedaManualOverride = false;           // true = /set_jeda menimpa hasil kalkulasi otomatis

float volumeKolam = 1.5;
float debitPompa = 100.0;
bool ENABLE_DAILY_DOSING_LIMIT = true;

// Kuota harian & status kunci DISATUKAN untuk pH UP + DOWN agar total cairan buffer tidak berlebih (satuan ms)
unsigned long batasDosisHarian  = 600000;  // Default 10 menit, akan dihitung ulang
unsigned long durasiDosisHariIni = 0;      // Total pemakaian pompa UP + DOWN hari ini
bool isLockdown = false;

// Buffer Median-Mean Filter pH
int phSamples[40];
int sampleIndex = 0;
unsigned long lastSampleTime = 0;
bool isPhDataReady = false;
int lastRawADC_pH = 0;

// Safe-Mode untuk perlindungan dari lonjakan data (anomali)
bool safeModeActive = false;
unsigned long safeModeStartTime = 0;
const unsigned long SAFE_MODE_COOLDOWN_MS = 5UL * 60UL * 1000UL; // Cooldown 5 menit
int recoverySuccessCount = 0;

// State Machine Pompa pH
bool pumpUpActive = false;
bool pumpDownActive = false;
unsigned long pumpStartTime = 0;
unsigned long pumpDuration = 0;
const unsigned long MANUAL_FAILSAFE_MS = 30000;

bool waitingStabilization = false;
const int PH_CONFIRM_SAMPLES = 5;           // Jumlah hasil pembacaan pH berturut-turut sebelum pompa pH boleh menyala (~2 detik per hasil)
float phKonfirmasi[PH_CONFIRM_SAMPLES];
int phKonfirmasiCount = 0;
unsigned long jedaStabilisasiAktif = 3600000; // Jeda yang dipakai fase stabilisasi saat ini
unsigned long stabilizationStart = 0;
bool masaTenangPerluSinkron = false;       // true = sisa masa tenang setelah restart menunggu jam NTP
unsigned long masaTenangBerakhirEpoch = 0;  // waktu berakhir (epoch) dari NVS
unsigned long lastFuzzyEvalTime = 0;

// =====================================================
// VARIABEL SUBSISTEM TURBIDITY (KALIBRASI, FILTER, & FILTRASI)
// =====================================================

// Ambang batas kekeruhan air
float NTU_BATAS1 = 25.0;
float NTU_BATAS2 = 100.0;
float NTU_BATAS3 = 300.0;

// Buffer Turbidity
int turbSamples[30];
int turbSampleIndex = 0;
unsigned long lastTurbSampleTime = 0;
bool isTurbDataReady = false;
float lastNTU = 0.0;
char kondisiTurbiditas[20] = "Jernih";
int lastRawADC_Turb = 0;
float lastRawNTU = 0.0; 

float turbOffset = 0.0;                // Offset koreksi ADC (disimpan di NVS)
float lastValidNTU = 0.0;              // NTU terakhir yang dianggap valid (nilai terhaluskan, sudah dibatasi 50 NTU/siklus)
bool turbDataValid = true;             // Apakah data saat ini bisa dipakai?
unsigned long turbJedaStart = 0;       // Waktu mulai jeda 1 menit
const unsigned long JEDA_TURB_MS = 60000; // Lama jeda data diabaikan: 1 menit

bool turbRecoveryNotified = false;

int turbConfirmCount = 0;              // Penghitung siklus berturut-turut dengan durasi > 0
const int TURB_CONFIRM_THRESHOLD = 20; // Butuh 20 siklus (±30 detik) sebelum menyalakan pompa

// Untuk membatasi notifikasi lonjakan (1 pesan per 5 menit)
unsigned long lastSpikeNotif = 0;
const unsigned long SPIKE_COOLDOWN_MS = 300000; // 5 menit

// State Machine Pompa Filtrasi
bool pompaFiltON = false;
unsigned long pompaFiltStart = 0;
unsigned long pompaFiltDurasi = 0;
unsigned long lastPompaFiltOff = 0;
const unsigned long MASA_TENANG = (2UL * 60UL + 30UL) * 1000UL; // Jeda antar siklus filtrasi

// =====================================================
// VARIABEL SUBSISTEM SUHU AIR
// =====================================================

OneWire oneWire(SUHU_PIN);
DallasTemperature sensorSuhu(&oneWire);

// Variabel Failsafe Suhu
float suhuAir = 0.0;
char lastKondisiSuhu[50] = "";
unsigned long lastSuhuReqTime = 0;
bool tempSensorAlertSent = false;
int tempFailCount = 0;

// =====================================================
// VARIABEL SUBSISTEM LEVEL AIR
// =====================================================

// Debounce & State Machine Ketinggian Air
bool lastRawFloatState = HIGH;
bool lastFloatState = HIGH;
unsigned long lastWaterDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY = 5000; // Mencegah aktuasi berulang akibat riak air
char waterStatus[20] = "AIR PENUH";
bool solenoidState = false;

// =====================================================
// UTILITAS SISTEM, KEANGGOTAAN FUZZY, & MANAJEMEN MODE/HARI
// =====================================================

/**
 * @brief Mengirim pesan ke Telegram melalui antrean (Queue) FreeRTOS.
 * 
 * Menggunakan queue untuk mendelegasikan pengiriman pesan ke Core 0.
 * Ini memastikan Core 1 tidak terblokir oleh proses HTTP request yang lambat.
 * 
 * @param pesan Teks yang akan dikirim ke bot Telegram.
 */
void sendTelegram(const char* pesan) {
    if (antreanTelegram == NULL) return; 

    char bufferPesan[1280];
    strncpy(bufferPesan, pesan, sizeof(bufferPesan) - 1);
    bufferPesan[sizeof(bufferPesan) - 1] = '\0'; 
    
    // Blokir maksimal 10ms jika antrean penuh untuk mencegah Core 1 freeze.
    if (xQueueSend(antreanTelegram, &bufferPesan, 10 / portTICK_PERIOD_MS) != pdPASS) {
        Serial.println("[ERROR] Antrean Telegram Penuh! Pesan didrop.");
    }
}

/**
 * @brief Menghitung derajat keanggotaan kurva fungsi bahu kiri (Left Shoulder).
 * @param x Nilai input (crisp input).
 * @param a Titik batas bawah (µ = 1.0).
 * @param b Titik batas atas turun (µ = 0.0).
 * @return float Derajat keanggotaan (µ) rentang 0.0 - 1.0.
 */
float getBahuKiri(float x, float a, float b) {
    if (x <= a) return 1.0;
    if (x >= b) return 0.0; 
    return (b - x) / (b - a);
}

/**
 * @brief Menghitung derajat keanggotaan kurva fungsi segitiga (Triangle).
 * @param x Nilai input (crisp input).
 * @param a Titik batas bawah naik (µ = 0.0).
 * @param b Titik puncak (µ = 1.0).
 * @param c Titik batas atas turun (µ = 0.0).
 * @return float Derajat keanggotaan (µ) rentang 0.0 - 1.0.
 */
float getSegitiga(float x, float a, float b, float c) {
    if (x <= a || x >= c) return 0.0;
    if (x == b) return 1.0;
    if (x < b) return (x - a) / (b - a);
    return (c - x) / (c - b);
}

/**
 * @brief Menghitung derajat keanggotaan kurva fungsi trapesium (Trapezoid).
 */
float getTrapesium(float x, float a, float b, float c, float d) {
    if (x <= a || x >= d) return 0.0;
    if (x >= b && x <= c) return 1.0;
    if (x < b) return (x - a) / (b - a); 
    return (d - x) / (d - c);
}

/**
 * @brief Menghitung derajat keanggotaan kurva fungsi bahu kanan (Right Shoulder).
 */
float getBahuKanan(float x, float a, float b) {
    if (x <= a) return 0.0;
    if (x >= b) return 1.0; 
    return (x - a) / (b - a);
}

/**
 * @brief Mengubah parameter referensi lingkungan berdasarkan spesies ikan.
 * 
 * @param mode Spesies ikan (MODE_NILA, MODE_BELUT, MODE_MUJAIR).
 */
void setFishMode(FishMode mode) {
    if (currentMode != mode || !preferences.isKey("mode_ikan")) {
        preferences.putInt("mode_ikan", (int)mode);
    }
    currentMode = mode;

    matikanSemuaPompa();
    matikanPompaFiltrasi();
    solenoidOFF();

    lastPompaFiltOff = 0;
    turbRecoveryNotified = false;
    turbConfirmCount = 0; 

    switch(mode) {
        case MODE_NILA:
            currentModeName = "Nila (Bioflok)";
            pH_Ideal_A = 6.5; pH_Ideal_B = 7.0; pH_Ideal_C = 8.0; pH_Ideal_D = 8.5;
            NTU_BATAS1 = 25.0; NTU_BATAS2 = 100.0; NTU_BATAS3 = 300.0;
            break;
        case MODE_BELUT:
            currentModeName = "Belut";
            pH_Ideal_A = 6.5; pH_Ideal_B = 7.2; pH_Ideal_C = 7.3; pH_Ideal_D = 7.5;
            NTU_BATAS1 = 25.0; NTU_BATAS2 = 100.0; NTU_BATAS3 = 300.0;
            break;
        case MODE_MUJAIR:
            currentModeName = "Mujair";
            pH_Ideal_A = 6.5; pH_Ideal_B = 7.0; pH_Ideal_C = 8.5; pH_Ideal_D = 8.5;
            NTU_BATAS1 = 50.0; NTU_BATAS2 = 200.0; NTU_BATAS3 = 600.0;
            lastValidNTU = 0.0;
            lastNTU = 0.0;
            isTurbDataReady = false;
            turbDataValid = true;
            break;
    }

    // Mulai masa grace 1 menit setelah ganti mode
    sensorGraceStart = millis();
    inSensorGrace = true;
    kalkulasiParameterDinamis();

    char msg[100];
    snprintf(msg, sizeof(msg), "🐟 MODE BERUBAH\nSistem kini dioptimalkan untuk: %s\nSemua aktuator di-reset ke status OFF.", currentModeName);
    sendTelegram(msg);
}

/**
 * @brief Mengurutkan array int dari terkecil ke terbesar (bubble sort, cukup untuk n kecil).
 * Dipakai oleh filter pH (handleSensorPH) dan median turbidity (medianInt).
 */
void urutkanInt(int arr[], int n) {
    for (int i = 0; i < n - 1; i++) {
        for (int j = i + 1; j < n; j++) {
            if (arr[i] > arr[j]) {
                int t = arr[i]; arr[i] = arr[j]; arr[j] = t;
            }
        }
    }
}

/**
 * @brief Mereset kuota limit pompa harian otomatis berdasarkan waktu server NTP.
 */
void cekPergantianHari() {
    // [FIX #2] getLocalTime() memblokir hingga 5 detik jika jam belum sinkron.
    // Diganti pengecekan non-blocking agar loop() Core 1 tidak tertahan.
    time_t now = time(nullptr);
    if (now < 1700000000) return;  
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);

    // Penanda hari unik: tahun*1000 + hari ke-n dalam tahun (sebelumnya hanya tanggal 1-31,
    // sehingga alat yang mati sebulan lalu menyala di tanggal sama tidak ter-reset)
    int hariIni = timeinfo.tm_year * 1000 + timeinfo.tm_yday;
    if (tanggalTerakhir > 0 && tanggalTerakhir < 1000) {   
        if (tanggalTerakhir == timeinfo.tm_mday) {
            tanggalTerakhir = hariIni;                     
            preferences.putInt("tgl_akhir", tanggalTerakhir);
        }
    }
    if (hariIni != tanggalTerakhir && tanggalTerakhir != 0) {
        tanggalTerakhir = hariIni;
        durasiDosisHariIni = 0;
        isLockdown = false;
        
        preferences.putInt("tgl_akhir", tanggalTerakhir);
        preferences.putUInt("dosis_total", durasiDosisHariIni);
        
        sendTelegram("📅 HARI BERGANTI\n✅ Kuota dosing pH UP & DOWN telah di-reset.");
    } else if (tanggalTerakhir == 0) {
        tanggalTerakhir = hariIni;
        preferences.putInt("tgl_akhir", tanggalTerakhir);
    }
}

// =====================================================
// FUNGSI SUBSISTEM PH (KALIBRASI L298N, AKUISISI, FUZZY, & POMPA)
// =====================================================

/**
 * @brief Menghitung sisa kuota harian (detik) dari batas dan pemakaian (ms).
 */
unsigned long hitungSisaKuotaDetik(unsigned long batasMs, unsigned long terpakaiMs) {
    if (terpakaiMs >= batasMs) return 0;
    return (batasMs - terpakaiMs) / 1000;
}

/**
 * @brief Kuota dianggap habis bila sisanya < 5 detik (durasi minimum pompa menyala, lihat prosesFuzzyPH).
 * Perbandingan "terpakai >= batas" saja tidak pernah benar saat batas bukan kelipatan pas durasi dosis,
 * sehingga kunci harian dan notifikasinya tidak pernah aktif.
 */
bool kuotaHabis(unsigned long terpakaiMs, unsigned long batasMs) {
    return terpakaiMs + 5000UL > batasMs;
}

/**
 * @brief Membatasi durasi dosis sesuai sisa kuota harian bersama (pH UP + DOWN).
 * Bila kuota habis: durasi jadi 0 dan, sekali saja, kirim notifikasi lalu kunci kedua pompa hingga besok.
 */
float batasiDurasiKuota(float durasi, unsigned long terpakaiMs, unsigned long batasMs, bool &lockdown) {
    if (kuotaHabis(terpakaiMs, batasMs)) {
        if (!lockdown && durasi > 0.0) {
            char msg[180];
            snprintf(msg, sizeof(msg), "🚨 BATAS DOSIS pH HARI INI TERCAPAI\nLimit: %lu detik (UP + DOWN).\nPompa pH UP & DOWN dikunci hingga besok untuk mencegah ikan stress.", (batasMs / 1000));
            sendTelegram(msg);
            lockdown = true;
        }
        return 0.0;
    }
    float sisa = (batasMs - terpakaiMs) / 1000.0;
    return (durasi > sisa) ? floorf(sisa) : durasi;
}

/**
 * @brief Menghitung parameter satu pompa (UP atau DOWN) dari hasil titrasi buffer.
 * 
 * @param x        Volume buffer hasil titrasi (mL).
 * @param S        [out] Kecepatan pompa (%).
 * @param pwm      [out] Nilai PWM 8-bit (0 - 255).
 * @param jedaMs   [out] Masa tenang / jeda stabilisasi (ms).
 * @param batasMs  [out] Kuota durasi dosis harian (ms).
 */
void hitungParameterPompa(float x, float &S, int &pwm, unsigned long &jedaMs, unsigned long &batasMs) {
    // 1. Kecepatan pompa & PWM
    S = (x / 10.0) * 100.0;
    if (S < 30.0)  S = 30.0;    
    if (S > 100.0) S = 100.0;
    pwm = (int)((S / 100.0) * 255.0);

    // 2. Masa tenang otomatis
    float jedaMenit = 60.0 * (S / 100.0);
    if (jedaMenit < 15.0) jedaMenit = 15.0;
    jedaMs = (unsigned long)(jedaMenit * 60000.0);

    // 3. Kuota harian
    float qNyata = (debitPompa / 60.0) * (S / 100.0);     // mL/detik
    if (qNyata < 0.001) qNyata = 0.001;                   // Proteksi pembagian dengan nol
    const float FAKTOR_AMAN_HARIAN = 0.05;                // Batas maksimal 5% dari rasio titrasi penuh per hari
    float vAman = x * (volumeKolam / 1.5) * FAKTOR_AMAN_HARIAN; // mL
    float batasDetik = vAman / qNyata;
    if (batasDetik > 1800.0) batasDetik = 1800.0;         // Batas atas absolut: maksimal 30 menit (1800 detik) per hari
    batasMs = (unsigned long)(batasDetik * 1000.0);
}

/**
 * @brief Menghitung batasan harian, PWM, dan masa tenang untuk pompa pH UP & DOWN.
 * Dipanggil saat boot dan saat ada perubahan parameter via Telegram.
 */
void kalkulasiParameterDinamis() {
    unsigned long jedaUp, jedaDown, batasUp, batasDown;

    hitungParameterPompa(bufferUpML, kecepatanUpPct, pwmUp, jedaUp, batasUp);
    hitungParameterPompa(bufferDownML, kecepatanDownPct, pwmDown, jedaDown, batasDown);

    // Masa tenang & kuota harian disatukan: ambil yang paling aman (masa tenang terlama, kuota terkecil)
    batasDosisHarian = (batasUp < batasDown) ? batasUp : batasDown;

    // Override manual (/set_jeda) dipertahankan sampai /set_buffer atau /set_pompa dipanggil
    if (!jedaManualOverride) {
        jedaStabilisasi = (jedaUp > jedaDown) ? jedaUp : jedaDown;
    }

    if (!ENABLE_DAILY_DOSING_LIMIT) {
        isLockdown = false;
    } else if (!kuotaHabis(durasiDosisHariIni, batasDosisHarian)) {
        isLockdown = false;
    }
}

/**
 * @brief Mengakuisisi dan memproses data analog sensor pH dengan filter dan kompensasi termal.
 * 
 * Menerapkan Median-Mean Filter dengan mengambil 40 sampel lalu membuang nilai ekstrem.
 * Selanjutnya, voltase ADC dikonversi menjadi pH menggunakan Persamaan Nernst
 * yang diikat dengan pembacaan suhu aktual dari sensor DS18B20.
 */
void handleSensorPH() {
    if (millis() - lastSampleTime >= 50) {
        phSamples[sampleIndex] = analogRead(PH_PIN);
        sampleIndex++;
        lastSampleTime = millis();

        if (sampleIndex >= 40) {
            // Urutkan sampel dari terendah ke tertinggi
            urutkanInt(phSamples, 40);

            // Membuang 4 nilai terendah dan 4 nilai tertinggi (Median-Mean Filter)
            long avgValue = 0;
            for (int i = 4; i < 36; i++) avgValue += phSamples[i];
            
            float adc = (float)avgValue / 32;
            lastRawADC_pH = (int)adc; 
            
            // Validasi tegangan masuk
            if (adc < 100 || adc > 4000) {
                isPhDataReady = false;
            } else {
                float volt = (adc * ADC_VREF) / ADC_RESOLUTION;
                
                // Kompensasi Suhu Dinamis Nernst
                float suhuKalibrasi = 25.0;
                float suhuAktual = (suhuAir > 0.0) ? suhuAir : suhuKalibrasi;
                float faktorNernst = (suhuAktual + 273.15) / (suhuKalibrasi + 273.15); // Konversi ke Kelvin
                
                // Kalkulasi regresi linier berdasarkan kalibrasi 3 titik
                float phHitung;
                if (volt > VOLT_PH7) {
                    float slopeAsam = (4.01 - 6.86) / (VOLT_PH4 - VOLT_PH7);
                    phHitung = 6.86 + ((slopeAsam / faktorNernst) * (volt - VOLT_PH7));
                } else {
                    float slopeBasa = (9.18 - 6.86) / (VOLT_PH9 - VOLT_PH7);
                    phHitung = 6.86 + ((slopeBasa / faktorNernst) * (volt - VOLT_PH7));
                }

                phHitung += offset_pH;

                // pH di batas fisik (<=0 atau >=14) berarti sensor/rangkaian bermasalah: buang data,
                // jangan dipakai untuk dosis dan jangan menimpa nilai pH terakhir yang valid
                if (phHitung <= 0.0 || phHitung >= 14.0) {
                    isPhDataReady = false;
                    sampleIndex = 0;
                    return;
                }
                phValue = phHitung;
                
                // Deteksi anomali data (Safe-Mode)
                if (isPhInitialized) {
                    if (inSensorGrace) {
                        phFailCount = 0;
                        lastPhValue = phValue;
                        isPhDataReady = true;
                        sampleIndex = 0;
                        return;
                    }

                    if (fabs(phValue - lastPhValue) > 1.5) {
                        phFailCount++;
                        phKonfirmasiCount = 0;   // lonjakan membatalkan konfirmasi
                        if (phFailCount >= 5) { // 5 kali lonjakan berturut-turut
                            if (!safeModeActive) {
                                safeModeActive = true;
                                autoMode = false;
                                safeModeStartTime = millis();
                                recoverySuccessCount = 0;
                                phSebelumAnomali = lastPhValue;   // nilai valid terakhir sebelum lonjakan
                                matikanSemuaPompa(); // Force shutdown hardware
                                sendTelegram("🚨 KRITIS: LONJAKAN pH TERDETEKSI!\nSemua pompa dimatikan otomatis demi keamanan.\n"
                                "⏳ Menunggu 5 menit untuk memastikan ini bukan error sensor.\n"
                                "Jika pH memang berubah sungguhan, periksa dulu lalu kirim /auto_on.");
                            }
                        } else {
                            isPhDataReady = false;
                            sampleIndex = 0;
                            return; 
                        }
                    } else {
                        phFailCount = 0;
                        if (safeModeActive) {
                            // Pulih otomatis hanya bila pH kembali dekat nilai sebelum lonjakan,
                            // bukan sekadar stabil di nilai anomali (sensor rusak permanen)
                            bool kembaliNormal = fabs(phValue - phSebelumAnomali) <= 1.5;
                            if (millis() - safeModeStartTime >= SAFE_MODE_COOLDOWN_MS && kembaliNormal) {
                                recoverySuccessCount++;
                                if (recoverySuccessCount >= 3) { // Syarat pemulihan stabilitas
                                    safeModeActive = false;
                                    autoMode = true;
                                    sendTelegram("✅ PEMBACAAN pH KEMBALI NORMAL\nSistem Kendali Otomatis (AUTO) kembali berjalan.");
                                    recoverySuccessCount = 0;
                                }
                            } else {
                                recoverySuccessCount = 0;
                            }
                        }
                    }
                }
                lastPhValue = phValue;
                isPhInitialized = true;
                isPhDataReady = true;
            }
            sampleIndex = 0;
        }
    }
}

/**
 * @brief Menjalankan komputasi Fuzzy Sugeno untuk menentukan durasi aktuasi pompa pH.
 * 
 * Melakukan proses fuzzifikasi nilai pH ke dalam 7 himpunan linguistik, 
 * mengevaluasi rule base, lalu melakukan defuzzifikasi (Weighted Average)
 * untuk mendapatkan durasi pompa dalam satuan detik.
 * 
 * @param ph Nilai pH aktual setelah kompensasi suhu.
 */
void prosesFuzzyPH(float ph) {
  float miuSangatAsam = getBahuKiri(ph, pH_Ideal_A - 1.5, pH_Ideal_A - 1.0);
  float miuAsam = getSegitiga(ph, pH_Ideal_A - 1.5, pH_Ideal_A - 1.0, pH_Ideal_A - 0.5);
  float miuSedikitAsam = getSegitiga(ph, pH_Ideal_A - 1.0, pH_Ideal_A - 0.5, pH_Ideal_A);

  float miuIdeal = getTrapesium(ph, pH_Ideal_A - 0.5, pH_Ideal_B, pH_Ideal_C, pH_Ideal_D + 0.5);

  float miuSedikitBasa = getSegitiga(ph, pH_Ideal_D, pH_Ideal_D + 0.5, pH_Ideal_D + 1.0);
  float miuBasa = getSegitiga(ph, pH_Ideal_D + 0.5, pH_Ideal_D + 1.0, pH_Ideal_D + 1.5);
  float miuSangatBasa = getBahuKanan(ph, pH_Ideal_D + 1.0, pH_Ideal_D + 1.5);

  // Nilai puncak singleton Sugeno (tetap, satuan detik)
  const float zSangatAsam  = 120.0;
  const float zAsam        = 60.0;
  const float zSedikitAsam = 30.0;
  const float zIdeal       = 0.0;
  const float zSedikitBasa = 30.0;
  const float zBasa        = 60.0;
  const float zSangatBasa  = 120.0;

  float durasiUP = 0, durasiDOWN = 0;

  // Defuzzifikasi Weighted Average (tanpa skala volume kolam)
  float penyebutUP = miuSangatAsam + miuAsam + miuSedikitAsam + miuIdeal;
  if (penyebutUP > 0) durasiUP = ((miuSangatAsam * zSangatAsam) + (miuAsam * zAsam) + 
  (miuSedikitAsam * zSedikitAsam) + (miuIdeal * zIdeal)) / penyebutUP;

  float penyebutDOWN = miuSangatBasa + miuBasa + miuSedikitBasa + miuIdeal;
  if (penyebutDOWN > 0) durasiDOWN = ((miuSangatBasa * zSangatBasa) + (miuBasa * zBasa) + 
  (miuSedikitBasa * zSedikitBasa) + (miuIdeal * zIdeal)) / penyebutDOWN;

  // Potong durasi (floor) jika melebihi sisa kuota harian bersama (UP + DOWN)
  if (ENABLE_DAILY_DOSING_LIMIT) {
    durasiUP   = batasiDurasiKuota(durasiUP,   durasiDosisHariIni, batasDosisHarian, isLockdown);
    durasiDOWN = batasiDurasiKuota(durasiDOWN, durasiDosisHariIni, batasDosisHarian, isLockdown);
  }

  // Eksekusi hardware
  if (miuIdeal == 1.0 || (durasiUP < 5.0 && durasiDOWN < 5.0)) {
    matikanSemuaPompa();
  } else if (durasiUP >= 5.0) {
    aktifkanPompa(PWM_PH_UP, durasiUP);
    char msg[140];
    snprintf(msg, sizeof(msg), "⚠️ pH Asam: %.2f\n🟢 Pompa pH UP ON %.1fs\n(Kecepatan %.0f%%)", ph, durasiUP, kecepatanUpPct);
    sendTelegram(msg);
  } else if (durasiDOWN >= 5.0) {
    aktifkanPompa(PWM_PH_DOWN, durasiDOWN);
    char msg[140];
    snprintf(msg, sizeof(msg), "⚠️ pH Basa: %.2f\n🟢 Pompa pH DOWN ON %.1fs\n(Kecepatan %.0f%%)", ph, durasiDOWN, kecepatanDownPct);
    sendTelegram(msg);
  }
}

void matikanSemuaPompa() {
    analogWrite(PWM_PH_UP, 0);
    analogWrite(PWM_PH_DOWN, 0);
    pumpUpActive = false;
    pumpDownActive = false;
}

/**
 * @brief Mengaktifkan pompa pH (driver L298N, PWM) dan mengakumulasikan durasi penggunaan harian.
 * 
 * @param pinPwm Pin PWM aktuator yang akan dihidupkan (PWM_PH_UP / PWM_PH_DOWN).
 * @param durasiDetik Waktu aktif pompa hasil komputasi Fuzzy.
 */
void aktifkanPompa(int pinPwm, float durasiDetik) {
    matikanSemuaPompa(); // Pastikan tidak ada pompa yang berlawanan menyala bersamaan
    pumpDuration = durasiDetik * 1000;
    pumpStartTime = millis();

    // Catat pemakaian dosis harian (UP + DOWN digabung, termasuk dosis manual) ke NVS untuk keamanan biologi
    durasiDosisHariIni += pumpDuration;
    preferences.putUInt("dosis_total", durasiDosisHariIni);

    if (pinPwm == PWM_PH_UP) {
        analogWrite(PWM_PH_UP, pwmUp);
        pumpUpActive = true;
    } else {
        analogWrite(PWM_PH_DOWN, pwmDown);
        pumpDownActive = true;
    }
}

/**
 * @brief Menyimpan masa tenang yang sedang berjalan ke NVS agar tidak hilang saat alat restart / upload ulang.
 * Disimpan sebagai waktu berakhir (epoch NTP). Bila jam belum tersinkron disimpan penanda 1 (waktu berakhir tidak diketahui).
 */
void simpanMasaTenang(unsigned long jedaMs) {
    time_t now = time(nullptr);
    preferences.putUInt("tenang_total", (unsigned int)jedaMs);
    preferences.putUInt("tenang_akhir", (now >= 1700000000) ? (unsigned int)now + (unsigned int)(jedaMs / 1000) : 1);
}

/**
 * @brief Memulihkan masa tenang yang masih berjalan saat alat mati (dipanggil sekali di setup).
 * Sementara jam NTP belum tersedia, masa tenang dihitung penuh dari boot (lebih aman, tidak pernah lebih pendek).
 */
void pulihkanMasaTenang() {
    unsigned int akhir = preferences.getUInt("tenang_akhir", 0);
    if (akhir == 0) return;   // tidak ada masa tenang yang berjalan saat alat mati
    waitingStabilization = true;
    jedaStabilisasiAktif = preferences.getUInt("tenang_total", (unsigned int)jedaStabilisasi);
    stabilizationStart = millis();
    masaTenangBerakhirEpoch = akhir;
    masaTenangPerluSinkron = (akhir >= 1700000000);
}

/**
 * @brief Setelah jam NTP tersedia, koreksi sisa masa tenang hasil pemulihan sesuai waktu berakhir yang tersimpan.
 */
void sinkronkanMasaTenang() {
    if (!masaTenangPerluSinkron) return;
    time_t now = time(nullptr);
    if (now < 1700000000) return;   
    masaTenangPerluSinkron = false;
    long sisaDetik = (long)masaTenangBerakhirEpoch - (long)now;
    if (sisaDetik <= 0) {
        waitingStabilization = false;                
        preferences.putUInt("tenang_akhir", 0);
    } else {
        unsigned long sisaMs = (unsigned long)sisaDetik * 1000UL;
        if (sisaMs > jedaStabilisasiAktif) sisaMs = jedaStabilisasiAktif;
        stabilizationStart = millis() - (jedaStabilisasiAktif - sisaMs);
    }
}

/**
 * @brief Mematikan satu pompa pH (UP atau DOWN) jika durasinya sudah tercapai.
 * Pada mode AUTO, langsung memulai masa stabilisasi bersama (UP & DOWN).
 */
void matikanPompaSelesai(bool &aktif, int pinPwm, unsigned long jedaMs, const char* nama, unsigned long sekarang) {
    if (!aktif || sekarang - pumpStartTime < pumpDuration) return;
    analogWrite(pinPwm, 0);
    aktif = false;
    if (autoMode) {
        waitingStabilization = true;
        stabilizationStart = sekarang;
        jedaStabilisasiAktif = jedaMs;
        simpanMasaTenang(jedaMs);
        char msg[100];
        snprintf(msg, sizeof(msg), "✅ Pompa pH %s OFF\n⏳ Stabilisasi %lu Menit berjalan.", nama, (jedaMs / 60000));
        sendTelegram(msg);
    } else {
        // Mode manual: tidak ada stabilisasi, cukup beri tahu bahwa pompa sudah selesai
        char msg[60];
        snprintf(msg, sizeof(msg), "✅ Pompa pH %s selesai (Manual)", nama);
        sendTelegram(msg);
    }
}

/**
 * @brief Memeriksa waktu berjalannya pompa dan mematikannya jika durasi tercapai.
 * Dieksekusi secara non-blocking di dalam loop utama.
 */
void eksekusiPompa() {
    unsigned long sekarang = millis();
    matikanPompaSelesai(pumpUpActive,   PWM_PH_UP,   jedaStabilisasi, "UP",   sekarang);
    matikanPompaSelesai(pumpDownActive, PWM_PH_DOWN, jedaStabilisasi, "DOWN", sekarang);
}

// =====================================================
// FUNGSI SUBSISTEM TURBIDITY (KONVERSI NTU, AKUISISI, FUZZY, & FILTRASI)
// =====================================================

/**
 * @brief Fungsi pemetaan linear untuk float (mirip map() Arduino).
 */
float mapFloat(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

/**
 * @brief Konversi tegangan (volt) ke NTU menggunakan mapping piecewise linear.
 */
float voltageToNTU(float v) {
  float ntu;
  // Mapping voltage ke NTU (0-1000 NTU range)
  if (v <= 0.8) {
    ntu = mapFloat(v, 0.0, 0.8, 1000.0, 500.0);
  }
  else if (v > 0.8 && v <= 1.2) {
    ntu = mapFloat(v, 0.8, 1.2, 500.0, 100.0);
  }
  else if (v > 1.2 && v <= 1.5) {
    ntu = mapFloat(v, 1.2, 1.5, 100.0, 50.0);
  }
  else if (v > 1.5 && v <= 1.8) {
    ntu = mapFloat(v, 1.5, 1.8, 50.0, 10.0);
  }
  else if (v > 1.8 && v <= 2.0) {
    ntu = mapFloat(v, 1.8, 2.0, 10.0, 1.0);
  }
  else if (v > 2.0 && v <= 3.3) {
    ntu = mapFloat(v, 2.0, 3.3, 1.0, 0.0);
  }   
  else {
    ntu = 0.0;
  }

  
  if (ntu > 1000.0) ntu = 1000.0;
  if (ntu < 0.0) ntu = 0.0;
  
  return ntu;
}

float convertToNTU(int adc) {
    float adcKoreksi = adc + turbOffset; // offset tetap digunakan
    if (adcKoreksi < 0) adcKoreksi = 0;
    if (adcKoreksi > 4095) adcKoreksi = 4095;
    float voltage = (adcKoreksi * ADC_VREF) / ADC_RESOLUTION;
    return voltageToNTU(voltage);
}

/**
 * @brief Menghitung median dari array integer (untuk filtering outlier).
 * @param arr  Array nilai integer (ADC).
 * @param n    Jumlah elemen array.
 * @return Nilai median.
 */
int medianInt(int arr[], int n) {
    int temp[n];
    memcpy(temp, arr, n * sizeof(int));
    urutkanInt(temp, n);
    return temp[n / 2];
}

/**
 * @brief Melakukan akuisisi 30 sampel analog untuk sensor kekeruhan.
 */
void handleSensorTurbidity() {
    if (millis() - lastTurbSampleTime >= 50) {
        turbSamples[turbSampleIndex] = analogRead(TURBIDITY_SENSOR);
        turbSampleIndex++;
        lastTurbSampleTime = millis();

        if (turbSampleIndex >= 30) {  
            // Gunakan median untuk menekan outlier
            int medianADC = medianInt(turbSamples, 30);
            lastRawADC_Turb = medianADC;
            int avgADC = medianADC;   // nilai yang dipakai untuk konversi

            // Sensor tidak terbaca (kabel lepas/korslet): buang data & batalkan konfirmasi pompa
            if (medianADC < 100) {
                turbConfirmCount = 0;
                isTurbDataReady = false;
                turbSampleIndex = 0;
                return;
            }

            // --- Hitung NTU dengan offset ---
            float ntuBaru = convertToNTU(avgADC);
            static float lastNtuMentah = 0.0;
            float ntuMentah = ntuBaru;
            float deltaMentah = fabs(ntuMentah - lastNtuMentah);
            lastNtuMentah = ntuMentah;

            // Jika ini adalah data pertama, langsung pakai nilai mentah.
            static float lastNtuRaw = 0.0;
            const float MAX_CHANGE = 50.0;   // maksimum perubahan 50 NTU per siklus (sesuaikan jika perlu)

            if (lastNtuRaw > 0.1 && fabs(ntuBaru - lastNtuRaw) > MAX_CHANGE) {
                // Jika lonjakan melewati batas, klip ke nilai maksimum yang diizinkan
                ntuBaru = lastNtuRaw + (MAX_CHANGE * (ntuBaru > lastNtuRaw ? 1 : -1));
            }
            lastNtuRaw = ntuBaru;   // simpan nilai terakhir untuk rate limiter

            lastRawNTU = ntuMentah;             
            hitungLabelFuzzyTurbidity(lastRawNTU); 

            // --- Deteksi lonjakan (outlier) ---
            bool isSpike = false;
            // Hanya aktif di mode Mujair
            if (currentMode == MODE_MUJAIR && turbDataValid && lastValidNTU > 0.1) {
                float selisih = fabs(ntuMentah - lastValidNTU);
                float persen = (selisih / lastValidNTU) * 100.0;
                // Spike jika selisih > 100 NTU, ATAU persentase > 60% yang disertai selisih absolut > 25 NTU
                // (di area jernih selisih kecil terlihat besar dalam persen, jadi tidak boleh dianggap lonjakan)
                if (selisih > 100.0 || (selisih > 25.0 && persen > 60.0)) {
                    isSpike = true;
                }
            }

            if (isSpike) {
                // Tandai data tidak valid dan mulai jeda 1 menit
                turbDataValid = false;
                turbConfirmCount = 0;           // lonjakan membatalkan hitungan konfirmasi pompa
                turbJedaStart = millis();
                turbRecoveryNotified = false;   // reset agar notif recovery bisa muncul nanti
                // Kirim notifikasi (dengan cooldown 5 menit) – hanya jika mode Mujair
                if (currentMode == MODE_MUJAIR && millis() - lastSpikeNotif > SPIKE_COOLDOWN_MS && !inSensorGrace) {
                    char msg[120];
                    snprintf(msg, sizeof(msg),
                            "⚠️ LONJAKAN NTU TERDETEKSI!\n"
                            "NTU sebelumnya : %.1f\n"
                            "NTU sekarang  : %.1f\n"
                            "Data diabaikan selama 1 menit.",
                            lastValidNTU, ntuMentah);
                    sendTelegram(msg);
                    lastSpikeNotif = millis();
                }
                turbSampleIndex = 0;
                return;
            }

            // --- Jika data valid, perbarui ---
            if (turbDataValid) {
                lastNTU = ntuBaru;          // Nilai yang sudah dihaluskan (dipakai untuk keputusan)
                lastValidNTU = ntuBaru;     // Pembanding deteksi lonjakan berikutnya (juga nilai terhaluskan)
                isTurbDataReady = true;
            } else {
                // Sedang dalam masa jeda – periksa apakah jeda sudah lewat
                if (millis() - turbJedaStart >= JEDA_TURB_MS) {
                if (deltaMentah < 50.0) {
                    turbDataValid = true;
                    lastNTU = ntuBaru;
                    lastValidNTU = ntuBaru;
                    isTurbDataReady = true;
                    // Kirim notifikasi hanya sekali
                    if (!turbRecoveryNotified && !inSensorGrace) {
                        sendTelegram("✅ Sensor turbidity kembali normal, data digunakan.");
                        turbRecoveryNotified = true;
                    }
                } else {
                    turbJedaStart = millis(); // perpanjang jeda
                }
            } else {
                    // Data diabaikan
                    isTurbDataReady = false;
                }
            }

            turbSampleIndex = 0;
        }
    }
}

/**
 * @brief Menghitung derajat keanggotaan empat himpunan kekeruhan dari nilai NTU.
 * Satu-satunya tempat definisi himpunan, dipakai oleh label teks dan perhitungan durasi filtrasi
 * agar keduanya selalu konsisten.
 */
void hitungMiuTurbidity(float ntu, float &jernih, float &sedikitKeruh, float &keruh, float &sangatKeruh) {
    jernih       = getBahuKiri(ntu, NTU_BATAS1, NTU_BATAS2);
    sedikitKeruh = getSegitiga(ntu, NTU_BATAS1, NTU_BATAS2, NTU_BATAS3);
    keruh        = getSegitiga(ntu, NTU_BATAS2, NTU_BATAS3, NTU_BATAS3 + (NTU_BATAS3 - NTU_BATAS2));
    sangatKeruh  = getBahuKanan(ntu, NTU_BATAS3, NTU_BATAS3 + (NTU_BATAS3 - NTU_BATAS2));
}

/**
 * @brief Memetakan nilai Turbidity ke himpunan linguistik.
 */
void hitungLabelFuzzyTurbidity(float ntu) {
    float miuJernih, miuSedikitKeruh, miuKeruh, miuSangatKeruh;
    hitungMiuTurbidity(ntu, miuJernih, miuSedikitKeruh, miuKeruh, miuSangatKeruh);

    float maxMiu = miuJernih;
    strncpy(kondisiTurbiditas, "Jernih", sizeof(kondisiTurbiditas));
    if (miuSedikitKeruh > maxMiu) { maxMiu = miuSedikitKeruh; strncpy(kondisiTurbiditas, "Sedikit Keruh", sizeof(kondisiTurbiditas)); }
    if (miuKeruh > maxMiu)        { maxMiu = miuKeruh;        strncpy(kondisiTurbiditas, "Keruh", sizeof(kondisiTurbiditas)); }
    if (miuSangatKeruh > maxMiu)  { maxMiu = miuSangatKeruh;  strncpy(kondisiTurbiditas, "Sangat Keruh", sizeof(kondisiTurbiditas)); }
}

/**
 * @brief Menghitung durasi aktif pompa filtrasi berdasarkan kekeruhan.
 */
float prosesFuzzyTurbidity(float ntu) {
    float miuJernih, miuSedikitKeruh, miuKeruh, miuSangatKeruh;
    hitungMiuTurbidity(ntu, miuJernih, miuSedikitKeruh, miuKeruh, miuSangatKeruh);

    float totalMiu = miuJernih + miuSedikitKeruh + miuKeruh + miuSangatKeruh;
    if (totalMiu <= 0.0) return 0.0;

    const float DURASI_JERNIH         = 0.0;
    const float DURASI_SEDIKIT_KERUH  = 32.0;
    const float DURASI_KERUH          = 40.0;
    const float DURASI_SANGAT_KERUH   = 45.0;

    float durasiPompa = (miuJernih * DURASI_JERNIH +
                         miuSedikitKeruh * DURASI_SEDIKIT_KERUH +
                         miuKeruh * DURASI_KERUH +
                         miuSangatKeruh * DURASI_SANGAT_KERUH) / totalMiu;

    if (durasiPompa < 10.0) return 0.0;

    Serial.print("Durasi Sugeno : ");
    Serial.println(durasiPompa);
    return durasiPompa;
}

void nyalakanPompaFiltrasi(unsigned long durasi) {
    if (pompaFiltON) matikanPompaFiltrasi();
    pompaFiltON = true;
    pompaFiltStart = millis();
    pompaFiltDurasi = durasi;
    digitalWrite(RELAY_FILTRASI, HIGH);
}

void matikanPompaFiltrasi() {
    if (!pompaFiltON) return;
    pompaFiltON = false;
    lastPompaFiltOff = millis();
    digitalWrite(RELAY_FILTRASI, LOW);
}

// =====================================================
// FUNGSI SUBSISTEM SUHU AIR
// =====================================================

/**
 * @brief Mengakuisisi data temperatur via protokol 1-Wire.
 * Termasuk penanganan putusnya koneksi perangkat keras fisik.
 */
void handleSensorSuhu() {
    if (currentMode == MODE_MUJAIR) {
        suhuAir = 25.0;
        return;
    }
    
    if (millis() - lastSuhuReqTime > 2000) {
        float tempRead = sensorSuhu.getTempCByIndex(0);

        if (tempRead == DEVICE_DISCONNECTED_C) {
            tempFailCount++;
            if (tempFailCount >= 3) { 
                suhuAir = 0.0; // 0.0 = sensor putus; kompensasi pH memakai 25°C pada kondisi ini (lihat handleSensorPH)
                if (!tempSensorAlertSent && !inSensorGrace) {
                    sendTelegram("⚠️ PERINGATAN: Kabel Sensor Suhu Terputus/Rusak!\n"
                    "Segera periksa kabel. Sistem mengasumsikan suhu air 25°C sementara waktu.");
                    tempSensorAlertSent = true;
                }
            }
        } else {
            tempFailCount = 0;
            suhuAir = tempRead; 
            
            if (tempSensorAlertSent && !inSensorGrace) {
                sendTelegram("✅ Sensor suhu terhubung kembali.");
                tempSensorAlertSent = false;
            }
        }
        sensorSuhu.requestTemperatures();
        lastSuhuReqTime = millis();
    }
}

const char* getIndikatorSuhu() {
    if (suhuAir == 0.0) return "Sensor Terputus ❌";
    if (suhuAir < 25.0) return "Terlalu Dingin ❄️";
    if (suhuAir > 30.0) return "Terlalu Panas 🔥";
    return "Optimal ✅";
}

const char* getSaranSuhu() {
    if (suhuAir == 0.0) return "Periksa sensor suhu!";
    if (suhuAir < 25.0) return "Kurangi pakan.";
    if (suhuAir > 30.0) return "KRITIS! Tunda pakan, maksimalkan aerator.";
    return "Lanjutkan pakan normal.";
}

// =====================================================
// FUNGSI SUBSISTEM LEVEL AIR
// =====================================================

/**
 * @brief Membaca sensor mekanik pelampung dengan mekanisme debounce.
 */
void handleSensorWater() {
    bool reading = digitalRead(WATER_SENSOR);
    unsigned long currentMillis = millis();

    if (reading != lastRawFloatState) {
        lastWaterDebounceTime = currentMillis;
        lastRawFloatState = reading;
    }

    if ((currentMillis - lastWaterDebounceTime) > DEBOUNCE_DELAY) {
        if (reading != lastFloatState) {
            if (inSensorGrace) {
                if (reading == HIGH) strncpy(waterStatus, "AIR PENUH", sizeof(waterStatus));
                else                 strncpy(waterStatus, "BELUM PENUH", sizeof(waterStatus));
            } else {
                lastFloatState = reading;
                if (lastFloatState == HIGH) {
                    strncpy(waterStatus, "AIR PENUH", sizeof(waterStatus));
                    if (solenoidState) {
                        solenoidOFF();
                        sendTelegram("✅ AIR PENUH\n🛑 Keran Air otomatis dimatikan.");
                    }
                } else {
                    strncpy(waterStatus, "BELUM PENUH", sizeof(waterStatus));
                    if (!solenoidState && autoMode && !safeModeActive && currentMode == MODE_BELUT) {
                        solenoidON();
                        sendTelegram("🚨 KRITIS (MODE BELUT): LEVEL AIR RENDAH!\n🚰 Keran Air otomatis dihidupkan.");
                    }
                }
            } 
        }
    }
}

void solenoidON()  { digitalWrite(RELAY_WATER, HIGH); solenoidState = true; }
void solenoidOFF() { digitalWrite(RELAY_WATER, LOW);  solenoidState = false; }

// =====================================================
// ROUTING BOT TELEGRAM, JARINGAN CORE 0, & DIAGNOSTIK SERIAL
// =====================================================

/**
 * @brief Polling update dari server Telegram dan mengeksekusi kendali pengguna.
 * 
 * Fungsi ini memparsing String payload dari Bot Telegram. Mengeksekusi 
 * pergantian mode otomatis/manual, atau menimpa operasi logika fuzzy 
 * dengan perintah paksa langsung ke pin GPIO.
 */
void handleTelegramBot() {
    if (millis() - lastTelegramCheck > 3000) {
        if (WiFi.status() == WL_CONNECTED) {
            int numNewMessages = bot.getUpdates(bot.last_message_received + 1);
            static int32_t lastProcessedUpdateId = 0; // Filter pengaman ID pesan

            if (numNewMessages > 0) {
                for (int i = 0; i < numNewMessages; i++) {
                    int32_t currentUpdateId = bot.messages[i].update_id;

                    // Abaikan pesan jika ID pesan ini sudah pernah diproses
                    if (currentUpdateId <= lastProcessedUpdateId) {
                        continue;
                    }
                    lastProcessedUpdateId = currentUpdateId;
                    bot.last_message_received = currentUpdateId; // Perbarui offset seketika

                    String text = bot.messages[i].text;
                    String chat_id = bot.messages[i].chat_id;

                    // Otorisasi keamanan via Chat ID yang terdaftar
                    if (chat_id != String(CHAT_ID)) continue;

                    if (text.startsWith("/start")) {
                        char menu[1250]; // perbesar ukuran agar string tidak terpotong
                        snprintf(menu, sizeof(menu),
                            "🤖 SISTEM AKTIF\n"
                            "📋 COMMAND UTAMA:\n"
                            "/status - Cek Dashboard Sistem\n"
                            "/auto_on - Aktifkan Mode Otomatis\n"
                            "/auto_off - Matikan Mode Otomatis\n\n"

                            "🐟 MODE IKAN:\n"
                            "/mode_nila | /mode_belut | /mode_mujair\n\n"

                            "🧪 KALIBRASI TITRASI BUFFER:\n"
                            "Resep Larutan Baku: 250 mL bubuk pH buffer dilarutkan ke dalam 1,5 Liter air bersih.\n"
                            "/set_buffer [up_mL] [down_mL]\n"
                            "(cth: /set_buffer 5 5)\n\n"
                            
                            "📐 PARAMETER KALIBRASI pH:\n"
                            "/set_dimensi [dia(m)] [t(m)]\n"
                            "/set_pompa [debit mL/menit]\n"
                            "/set_jeda [menit] (override manual sementara)\n\n"

                            "🔧 KALIBRASI pH:\n"
                            "/kalibrasi [nilai] (cth: /kalibrasi 0.15)\n\n"
                                        
                            "⚙️ MANUAL KONTROL AKTUATOR:\n"
                            "🧪 pH AIR:\n"
                            "/phup_on  -> Nyalakan penaik pH\n"
                            "/phup_off -> Matikan penaik pH\n"
                            "/phdown_on  -> Nyalakan penurun pH\n"
                            "/phdown_off -> Matikan penurun pH\n\n"

                            "💧 KETINGGIAN AIR:\n"
                            "/water_on  -> Buka Keran Air\n"
                            "/water_off -> Tutup Keran Air\n\n"

                            "🌊 KEKERUHAN AIR:\n"
                            "/pompaON    -> Nyalakan Filter (10 Detik)\n"
                            "/pompaON(X) -> Nyalakan Filter (X Detik)\n"
                            "/pompaOFF   -> Matikan Filter\n\n"

                            "🔧 OFFSET TURBIDITY:\n"
                            "/set_turb_offset [nilai] (cth: /set_turb_offset 50)\n"
                        );
                        sendTelegram(menu);

                    } else if (text.startsWith("/set_buffer")) {
                        float upMl = 0.0, downMl = 0.0;
                        if (sscanf(text.c_str(), "/set_buffer %f %f", &upMl, &downMl) == 2 && upMl > 0.0 && downMl > 0.0) {
                            bufferUpML = upMl;
                            bufferDownML = downMl;
                            preferences.putFloat("buf_up", bufferUpML);
                            preferences.putFloat("buf_down", bufferDownML);
                            jedaManualOverride = false; // Kembali ke masa tenang otomatis
                            kalkulasiParameterDinamis();
                            char msg[220];
                            snprintf(msg, sizeof(msg),
                                "✅ Kalibrasi Buffer Disimpan\n\n"
                                "🔼 pH UP: %.1f mL\n"
                                "🔽 pH DOWN: %.1f mL\n"
                                "⚡ Kecepatan UP: %.0f%%\n"
                                "⚡ Kecepatan DOWN: %.0f%%\n"
                                "⏳ Masa tenang: %lu menit\n"
                                "⏱️ Kuota harian: %lu detik",
                                bufferUpML, bufferDownML, kecepatanUpPct, kecepatanDownPct,
                                (jedaStabilisasi / 60000), (batasDosisHarian / 1000));
                            sendTelegram(msg);
                        } else {
                            sendTelegram("❌ Format: /set_buffer [up_mL] [down_mL]\nKeduanya harus angka > 0. Contoh: /set_buffer 5 5");
                        }
                    } else if (text.startsWith("/set_dimensi ")) {
                        int space1 = text.indexOf(' ', 0);
                        int space2 = text.indexOf(' ', space1 + 1);
                        if (space1 != -1 && space2 != -1) {
                            String dStr = text.substring(space1 + 1, space2);
                            String hStr = text.substring(space2 + 1);
                            float d = dStr.toFloat();
                            float h = hStr.toFloat();
                            if (d > 0 && h > 0) {
                                volumeKolam = 3.14159 * (d / 2.0) * (d / 2.0) * h * 1000.0;
                                preferences.putFloat("volume", volumeKolam);
                                kalkulasiParameterDinamis(); 
                                char msg[150];
                                snprintf(msg, sizeof(msg), "✅ Dimensi Kolam Berhasil Diubah\nVolume: %.1f Liter\nLimit harian diperbaharui.", volumeKolam);
                                sendTelegram(msg);
                            } else {
                                sendTelegram("❌ ERROR: Format angka salah.");
                            }
                        } else {
                            sendTelegram("❌ Format: /set_dimensi [diameter] [tinggi]");
                        }
                    } else if (text.startsWith("/set_pompa ")) {
                        String pStr = text.substring(11);
                        float p = pStr.toFloat();
                        if (p > 0) {
                            debitPompa = p;
                            jedaManualOverride = false; // Kembali ke masa tenang otomatis
                            preferences.putFloat("pompa_debit", debitPompa);
                            kalkulasiParameterDinamis(); 
                            char msg[100];
                            snprintf(msg, sizeof(msg), "✅ Debit Pompa diatur ke: %.1f mL/m.", debitPompa);
                            sendTelegram(msg);
                        } else {
                            sendTelegram("❌ ERROR: Debit harus > 0");
                        }
                    } else if (text.startsWith("/set_jeda ")) {
                        String jStr = text.substring(10);
                        int j = jStr.toInt();
                        if (j > 0) {
                            // Override manual sementara (tidak disimpan ke NVS)
                            jedaStabilisasi = (unsigned long)j * 60000;
                            jedaManualOverride = true;
                            char msg[160];
                            snprintf(msg, sizeof(msg), "✅ Waktu stabilisasi (UP & DOWN) diatur manual ke: %d Menit.\nBerlaku sampai /set_buffer atau /set_pompa dipanggil.", j);
                            sendTelegram(msg);
                        } else {
                            sendTelegram("❌ ERROR: Waktu jeda harus > 0");
                    }

                    } else if (text.startsWith("/set_turb_offset ")) {
                        String valStr = text.substring(17); // panjang "/set_turb_offset "
                        float newOffset = valStr.toFloat();
                        if (newOffset < -500 || newOffset > 500) {
                            sendTelegram("❌ ERROR: Offset harus antara -500 dan +500.");
                        } else {
                            turbOffset = newOffset;
                            preferences.putFloat("turb_offset", turbOffset);
                            char msg[100];
                            snprintf(msg, sizeof(msg), "✅ Offset turbidity diatur ke: %.1f", turbOffset);
                            sendTelegram(msg);
                        }
                    }

                    else if (text.startsWith("/status")) {
                        String statusMsg = "📊 DASHBOARD SISTEM\n";
                        statusMsg += "🐟 Mode: " + String(currentModeName) + "\n";
                        statusMsg += "📦 Volume Kolam: " + String(volumeKolam, 1) + " Liter\n\n";
                        statusMsg += "🧪 pH: " + String(phValue, 2) + (safeModeActive ? " ⚠" : "") + "\n";
                        if (currentMode == MODE_NILA) {
                            statusMsg += "🌡️ Suhu: " + String(suhuAir, 2) + " °C (" + getIndikatorSuhu() + ")\n";
                            statusMsg += "Tindakan: " + String(getSaranSuhu()) + "\n\n";
                        } 
                        else if (currentMode == MODE_BELUT) {
                            statusMsg += "💧 Air: " + String(waterStatus) + " | Solenoid: " + 
                            String(solenoidState ? "ON 🚰" : "OFF 🛑") + "\n\n";
                        } 
                        else if (currentMode == MODE_MUJAIR) {
                            statusMsg += "🌊 NTU: " + String(lastRawNTU, 1) + " (" + kondisiTurbiditas + ")" + (turbDataValid ? "" : " ⚠") + "\n";
                            statusMsg += "🌀 Filter: " + String(pompaFiltON ? "ON 🌀" : "OFF 🛑") + "\n\n";
                        }
                        statusMsg += "⚙️ Sistem: " + String(safeModeActive ? "TERKUNCI SEMENTARA 🚨" : (autoMode ? "OTOMATIS ✅" : "MANUAL ⚙️")) + "\n";
                        statusMsg += "🧪 Buffer UP: " + String(bufferUpML, 1) + " mL | DOWN: " + String(bufferDownML, 1) + " mL\n";
                        statusMsg += "⚡ Kecepatan PWM: UP " + String(kecepatanUpPct, 0) + "% | DOWN " + String(kecepatanDownPct, 0) + "%\n";
                        // Masa tenang: sisa / total (menit). Sisa 0 berarti tidak sedang menunggu
                        unsigned long totalTenangMnt = (waitingStabilization ? jedaStabilisasiAktif : jedaStabilisasi) / 60000;
                        unsigned long sisaTenangMnt = 0;
                        if (waitingStabilization && millis() - stabilizationStart < jedaStabilisasiAktif) {
                            sisaTenangMnt = (jedaStabilisasiAktif - (millis() - stabilizationStart) + 59999UL) / 60000UL;
                        }
                        statusMsg += "⏳ Masa Tenang: " + String(sisaTenangMnt) + " / " + String(totalTenangMnt) + " menit" + String(jedaManualOverride ? " (manual)" : "") + "\n";
                        statusMsg += "⏱️ Sisa Kuota Harian: " + String(hitungSisaKuotaDetik(batasDosisHarian, durasiDosisHariIni)) + " / " + String(batasDosisHarian / 1000) + " detik\n";
                        statusMsg += "🔒 Batas Aman Ikan: " + String(isLockdown ? "HABIS (DIKUNCI) 🛑" : "AMAN ✅") + "\n";
                        statusMsg += "🔧 Offset pH: " + String(offset_pH, 2);
                        sendTelegram(statusMsg.c_str());
                    }
                    else if (text.startsWith("/mode_nila"))   { setFishMode(MODE_NILA); }
                    else if (text.startsWith("/mode_belut"))  { setFishMode(MODE_BELUT); }
                    else if (text.startsWith("/mode_mujair")) { setFishMode(MODE_MUJAIR); }
                    else if (text.startsWith("/kalibrasi ")) {
                        String valStr = text.substring(11);
                        float newOffset = valStr.toFloat();
                        if (newOffset < -10.0 || newOffset > 10.0) {
                            sendTelegram("❌ ERROR: nilai kalibrasi ditolak.\nBatas maksimum adalah ±2.0.");
                        } else {
                            offset_pH = newOffset;
                            preferences.putFloat("offset", offset_pH);
                            char msg[100];
                            snprintf(msg, sizeof(msg), "✅ Kalibrasi Berhasil.\nOffset pH: %.2f", offset_pH);
                            sendTelegram(msg);
                        }
                    }
                    else if (text.startsWith("/auto_on")) {
                        autoMode = true;
                        safeModeActive = false; recoverySuccessCount = 0;
                        matikanSemuaPompa(); matikanPompaFiltrasi();
                        sendTelegram("🤖 AUTO ON. Kendali otomatis aktif.");
                    }
                    else if (text.startsWith("/auto_off")) {
                        autoMode = false;
                        matikanSemuaPompa(); matikanPompaFiltrasi(); solenoidOFF();
                        sendTelegram("🔧 MANUAL ON. Kendali otomatis mati.");
                    }
                    else if (text.startsWith("/phup_on") || text.startsWith("/phdown_on")) {
                        bool isUp = text.startsWith("/phup_on");
                        if (autoMode) {
                            sendTelegram("⚠️ Matikan AUTO mode dulu!");
                        } else {
                            int detik = 30; // Durasi default 30 detik jika tanpa kurung
                            int startIdx = text.indexOf('(');
                            int endIdx = text.indexOf(')');
                            if (startIdx != -1 && endIdx != -1 && endIdx > startIdx) {
                                detik = text.substring(startIdx + 1, endIdx).toInt();
                            }
                            if (detik > 0 && detik <= (int)(MANUAL_FAILSAFE_MS / 1000)) {
                                aktifkanPompa(isUp ? PWM_PH_UP : PWM_PH_DOWN, detik);
                                char msg[100];
                                snprintf(msg, sizeof(msg), "🟢 POMPA pH %s ON (Manual %d Detik)", isUp ? "UP" : "DOWN", detik);
                                sendTelegram(msg);
                            } else {
                                char msg[60];
                                snprintf(msg, sizeof(msg), "❌ Durasi manual harus 1-%lu detik.", MANUAL_FAILSAFE_MS / 1000);
                                sendTelegram(msg);
                            }
                        }
                    }
                    else if (text.startsWith("/phup_off")) {
                        if (!autoMode) { matikanSemuaPompa(); sendTelegram("🔴 POMPA pH UP OFF"); }
                    }
                    else if (text.startsWith("/phdown_off")) {
                        if (!autoMode) { matikanSemuaPompa(); sendTelegram("🔴 POMPA pH DOWN OFF"); }
                    }
                    else if (text.startsWith("/water_on")) {
                        if (autoMode) sendTelegram("⚠️ Matikan AUTO mode dulu!");
                        else { solenoidON(); sendTelegram("🚰 PENAMBAHAN AIR DIHIDUPKAN"); }
                    }
                    else if (text.startsWith("/water_off")) {
                        if (!autoMode) { solenoidOFF(); sendTelegram("🛑 PENAMBAHAN AIR DIMATIKAN"); }
                    }
                    else if (text.startsWith("/pompaON(")) {
                        int startIdx = text.indexOf('(');
                        int endIdx = text.indexOf(')');
                        if (startIdx != -1 && endIdx != -1 && endIdx > startIdx) {
                            String durStr = text.substring(startIdx + 1, endIdx);
                            int detik = durStr.toInt();
                            if (detik > 0 && detik <= (int)(MANUAL_FAILSAFE_MS / 1000)) {
                                if (autoMode) sendTelegram("⚠️ Matikan AUTO mode dulu!");
                                else {
                                    nyalakanPompaFiltrasi(detik * 1000UL);
                                    char msg[100];
                                    snprintf(msg, sizeof(msg), "🌀 POMPA FILTRASI ON (Manual %d Detik)", detik);
                                    sendTelegram(msg);
                                }
                            } else {
                                char msg[60];
                                snprintf(msg, sizeof(msg), "❌ Durasi manual harus 1-%lu detik.", MANUAL_FAILSAFE_MS / 1000);
                                sendTelegram(msg);
                            }
                        }
                    }
                    else if (text == "/pompaON") {
                        if (autoMode) sendTelegram("⚠️ Matikan AUTO mode dulu!");
                        else { nyalakanPompaFiltrasi(10000); sendTelegram("🌀 POMPA FILTRASI ON (Manual 10 Detik)"); }
                    }
                    else if (text.startsWith("/pompaOFF")) {
                        if (!autoMode) { matikanPompaFiltrasi(); sendTelegram("🛑 POMPA FILTRASI OFF (Manual)"); }
                    }
                }
            }
        }
        lastTelegramCheck = millis();
    }
}

/**
 * @brief Memantau dan melakukan auto-reconnect WiFi.
 * Mengeksekusi fungsi timeout tanpa menghentikan thread dengan fungsi delay().
 */
void handleWiFi() {
    if (WiFi.status() != WL_CONNECTED) {
        if (millis() - lastWiFiCheck > 15000) {
            WiFi.disconnect();
            WiFi.begin(ssid, password);
            lastWiFiCheck = millis();
        }
    } else {
        lastWiFiCheck = millis();
    }
}

/**
 * @brief Thread eksekusi khusus untuk jaringan (Dialokasikan ke Core 0 ESP32).
 * 
 * Melakukan polling pengiriman pesan dari Queue. Tujuannya memisahkan komputasi 
 * WiFi dan SSL yang memakan waktu panjang dari Core 1 yang memproses aktuasi mekanis.
 */
void JaringanLoop(void * parameter) {
    char pesanKeluar[1280];
    
    for(;;) {
        handleWiFi();
        
        // 1. Prioritaskan mengirim pesan dari Queue, tetapi hanya saat WiFi tersambung.
        //    Bila WiFi putus, pesan tetap di antrean (maks 15) dan terkirim setelah tersambung lagi,
        //    bukan dibuang seperti sebelumnya.
        if (WiFi.status() == WL_CONNECTED && xQueueReceive(antreanTelegram, &pesanKeluar, 0) == pdPASS) {
            bot.sendMessage(CHAT_ID, String(pesanKeluar), "");
        }
        else {
            handleTelegramBot();
        }
        
        // Pencegahan trigger Watchdog Timer (WDT)
        vTaskDelay(10 / portTICK_PERIOD_MS); 
    }
}

void cetakDiagnostikKelistrikan() {
    if (millis() - lastDiagTime >= 1000) {
        
        float volt_pH = (lastRawADC_pH * ADC_VREF) / ADC_RESOLUTION;
        float volt_Turb = (lastRawADC_Turb * ADC_VREF) / ADC_RESOLUTION;

        Serial.println("--------------------------------------------------");
        Serial.print("[ADC] pH        | Raw: "); Serial.print(lastRawADC_pH); 
        Serial.print(" \t| Voltase: "); Serial.print(volt_pH, 3); 
        Serial.print(" V \t| Hasil Kalkulasi pH: "); Serial.println(phValue, 2);

        Serial.print("[ADC] Turbidity | Raw: "); Serial.print(lastRawADC_Turb); 
        Serial.print(" \t| Voltase: "); Serial.print(volt_Turb, 3); 
        Serial.print(" V \t| Hasil NTU: "); Serial.println(lastRawNTU, 1);

        Serial.print("[DIG] Suhu      | Temp: "); Serial.print(suhuAir); Serial.println(" °C");
        Serial.print("[DIG] Water     | State: "); Serial.print(lastFloatState == HIGH ? "1 (HIGH)" : "0 (LOW)"); 
        Serial.print(" - "); Serial.println(waterStatus);

        Serial.print("[ACTUATOR STATE]| Pompa UP: "); Serial.print(pumpUpActive ? "ON" : "OFF");
        Serial.print(" | Pompa DOWN: "); Serial.print(pumpDownActive ? "ON" : "OFF");
        Serial.print(" | Solenoid: "); Serial.print(solenoidState ? "ON" : "OFF");
        Serial.print(" | Filtrasi: "); Serial.println(pompaFiltON ? "ON" : "OFF");
        
        lastDiagTime = millis();
    }
}

// =====================================================
// EKSEKUSI UTAMA (SETUP & LOOP)
// =====================================================

void setup() {
    Serial.begin(115200);

    // Pastikan driver L298N (PWM) mati sejak awal booting
    pinMode(PWM_PH_UP, OUTPUT);
    pinMode(PWM_PH_DOWN, OUTPUT);
    analogWriteResolution(PWM_PH_UP, 8);
    analogWriteResolution(PWM_PH_DOWN, 8);
    analogWriteFrequency(PWM_PH_UP, 1000);
    analogWriteFrequency(PWM_PH_DOWN, 1000);
    analogWrite(PWM_PH_UP, 0);
    analogWrite(PWM_PH_DOWN, 0);
    
    // Inisialisasi arsitektur komunikasi lintas Thread
    antreanTelegram = xQueueCreate(15, sizeof(char[1280]));
    if (antreanTelegram == NULL) {
        Serial.println("FATAL: Gagal membuat Queue Telegram!");
    }

    Serial.println("Sistem Kontrol & Monitoring Kualitas Air - memulai...");

    // Mengamankan pemulihan konfigurasi dari NVS pasca reset tegangan
    preferences.begin("bioflok", false);
    offset_pH = preferences.getFloat("offset", 0.0);
    turbOffset = preferences.getFloat("turb_offset", 0.0);

    // --- Baca parameter dinamis untuk pH terlebih dahulu ---
    volumeKolam = preferences.getFloat("volume", 1.5);        
    debitPompa = preferences.getFloat("pompa_debit", 100.0);  
    bufferUpML = preferences.getFloat("buf_up", 5.0);
    bufferDownML = preferences.getFloat("buf_down", 5.0);

    int savedMode = preferences.getInt("mode_ikan", 0); 
    setFishMode((FishMode)savedMode);

    // Pulihkan riwayat dosis hari ini (UP + DOWN). Bila dosis_total belum ada (kode versi lama),
    // pakai jumlah dosis_up + dosis_down lama. Ganti mode TIDAK mereset kuota harian.
    tanggalTerakhir = preferences.getInt("tgl_akhir", 0);
    durasiDosisHariIni = preferences.getUInt("dosis_total", preferences.getUInt("dosis_up", 0) + preferences.getUInt("dosis_down", 0));
    preferences.putUInt("dosis_total", durasiDosisHariIni);

    // Hitung ulang semua batasan, PWM, dan masa tenang
    kalkulasiParameterDinamis();

    // Lanjutkan masa tenang yang masih berjalan saat alat mati/di-upload ulang
    pulihkanMasaTenang();

    // Mencegah relay menyala liar saat booting dengan default LOW
    digitalWrite(RELAY_WATER, LOW);    pinMode(RELAY_WATER, OUTPUT);
    digitalWrite(RELAY_FILTRASI, LOW); pinMode(RELAY_FILTRASI, OUTPUT);

    pinMode(WATER_SENSOR, INPUT_PULLUP);
    pinMode(TURBIDITY_SENSOR, INPUT);
    lastRawFloatState = digitalRead(WATER_SENSOR);
    lastFloatState = lastRawFloatState;
    if (lastFloatState == HIGH) strncpy(waterStatus, "AIR PENUH", sizeof(waterStatus));
    else strncpy(waterStatus, "BELUM PENUH", sizeof(waterStatus));

    // Persiapan jalur digital sensor termal
    sensorSuhu.begin();
    sensorSuhu.setWaitForConversion(false);
    sensorSuhu.requestTemperatures();
    delay(750);

    suhuAir = sensorSuhu.getTempCByIndex(0);
    if (suhuAir == DEVICE_DISCONNECTED_C) suhuAir = 0.0;

    strncpy(lastKondisiSuhu, getIndikatorSuhu(), sizeof(lastKondisiSuhu) - 1);
    lastKondisiSuhu[sizeof(lastKondisiSuhu) - 1] = '\0';

    // Konfigurasi pin ADC ESP32 dengan Redaman 11dB (jangkauan voltase hingga 3.3V)
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);

    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);
    Serial.print("Connecting WiFi");
    unsigned long wifiStart = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 20000) {
        delay(500);
        Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi Connected! IP: " + WiFi.localIP().toString());
    } else {
        Serial.println("\nWiFi Timeout! Retrying in background...");
    }

    // Mengabaikan pengecekan sertifikat TLS/SSL Telegram untuk meminimalisasi beban RAM
    secured_client.setInsecure();
    secured_client.setTimeout(10000);

    // Sinkronisasi Network Time Protocol untuk reset limitasi dosis biologi harian
    // [FIX #2] Dipanggil tanpa syarat WiFi: SNTP otomatis sinkron begitu WiFi tersambung
    // (sebelumnya NTP tidak pernah aktif jika WiFi timeout saat boot).
    configTime(7 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    bootTime = millis();
    sensorGraceStart = millis();
    inSensorGrace = true;
    
    // Alokasi memori independen untuk loop jaringan di Core 0
    xTaskCreatePinnedToCore(
        JaringanLoop,     
        "TaskJaringan",   
        12288,            
        NULL,             
        1,                
        NULL,             
        0                 
    );
    
    sendTelegram("🤖 SISTEM AKTIF\n✅ WiFi & Sensor Online.\nKetik /start untuk menu.");
}

void loop() {
    cekPergantianHari();
    sinkronkanMasaTenang();

    // Cek apakah masa grace 1 menit sudah selesai
    if (inSensorGrace && (millis() - sensorGraceStart >= SENSOR_GRACE_MS)) {
        inSensorGrace = false;
        sendTelegram("✅ Masa stabilisasi sensor (1 menit) selesai. Pengolahan data & notifikasi aktif.");
    }
    
    handleSensorSuhu();
    handleSensorPH();
    handleSensorWater();
    handleSensorTurbidity();
    
    cetakDiagnostikKelistrikan();

    // Monitor aktuator secara pasif di latar belakang
    eksekusiPompa();
    if (pompaFiltON && (millis() - pompaFiltStart >= pompaFiltDurasi)) {
        matikanPompaFiltrasi();
        sendTelegram("✅ Siklus Filtrasi Selesai (Pompa OFF)");
    }

    if (autoMode && !safeModeActive && !inSensorGrace && currentMode == MODE_NILA) {
        const char* kondisiSuhuSekarang = getIndikatorSuhu();
        if (strcmp(lastKondisiSuhu, kondisiSuhuSekarang) != 0) {
            strncpy(lastKondisiSuhu, kondisiSuhuSekarang, sizeof(lastKondisiSuhu) - 1);
            lastKondisiSuhu[sizeof(lastKondisiSuhu) - 1] = '\0';
            char msg[150];
            snprintf(msg, sizeof(msg), "INFO SUHU: %s\nSuhu saat ini: %.2f °C\nSaran: %s",
                     kondisiSuhuSekarang, suhuAir, getSaranSuhu());
            sendTelegram(msg);
        }
    }

   if (!(autoMode && !safeModeActive && !inSensorGrace)) phKonfirmasiCount = 0;
   if (autoMode && !safeModeActive && !inSensorGrace) {
        if (isTurbDataReady) {
            isTurbDataReady = false;

            // ===== BAGIAN TURBIDITY DENGAN KONFIRMASI =====
            if (currentMode == MODE_MUJAIR) {
                // Hitung durasi fuzzy setiap kali data siap
                float durasiPompa = prosesFuzzyTurbidity(lastNTU);

                // Jika pompa mati dan masa tenang terpenuhi
                if (!pompaFiltON &&
                    ((lastPompaFiltOff == 0 && millis() > 5000) || (millis() - lastPompaFiltOff > MASA_TENANG))) {

                    if (durasiPompa > 0.0) {
                        // Increment counter jika kondisi layak nyala
                        turbConfirmCount++;
                        // Jika sudah mencapai threshold, nyalakan pompa
                        if (turbConfirmCount >= TURB_CONFIRM_THRESHOLD) {
                            nyalakanPompaFiltrasi((unsigned long)(durasiPompa * 1000));
                            turbConfirmCount = 0; // Reset setelah menyalakan
                            char msg[140];
                            snprintf(msg, sizeof(msg),
                                    "🌊 Fuzzy Sugeno Turbidity (Confirmed)\n"
                                    "NTU : %.1f\n"
                                    "Status : %s\n"
                                    "Durasi Aktif Pompa : %.1f Detik",
                                    lastNTU,
                                    kondisiTurbiditas,
                                    durasiPompa);
                            sendTelegram(msg);
                        }
                    } else {
                        // Jika durasi 0, reset counter (kondisi tidak terpenuhi)
                        turbConfirmCount = 0;
                    }
                } else {
                    // Jika pompa sedang menyala, reset counter agar tidak langsung nyala lagi setelah mati
                    turbConfirmCount = 0;
                }
            }
        }

        if (isPhDataReady) {
            isPhDataReady = false;
            // Evaluasi pH hanya setelah pemanasan boot selesai dan saat tidak ada pompa pH yang menyala
            bool bootSelesai = (millis() - bootTime >= BOOT_DELAY_MS);
            bool pompaMenyala = (pumpUpActive || pumpDownActive);
            if (bootSelesai && !pompaMenyala) {
                if (waitingStabilization) {
                    phKonfirmasiCount = 0;
                    if (millis() - stabilizationStart >= jedaStabilisasiAktif) {
                        waitingStabilization = false;
                        preferences.putUInt("tenang_akhir", 0);   // masa tenang selesai, hapus dari NVS
                        sendTelegram("✅ Stabilisasi pH selesai.");
                    }
                }
                else if (phValue >= pH_Ideal_B && phValue <= pH_Ideal_C) {
                    phKonfirmasiCount = 0;   // pH ideal, tidak perlu dosis
                }
                else {
                    // Pompa pH baru boleh menyala setelah PH_CONFIRM_SAMPLES hasil pembacaan berturut-turut di luar rentang ideal
                    phKonfirmasi[phKonfirmasiCount++] = phValue;
                    if (phKonfirmasiCount >= PH_CONFIRM_SAMPLES) {
                        phKonfirmasiCount = 0;
                        float total = 0;
                        for (int i = 0; i < PH_CONFIRM_SAMPLES; i++) total += phKonfirmasi[i];
                        prosesFuzzyPH(total / PH_CONFIRM_SAMPLES);
                    }
                }
            } else {
                phKonfirmasiCount = 0;
            }
        }
    }
}