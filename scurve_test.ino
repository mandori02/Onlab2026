#include <Arduino.h>
const bool SOROS_BEMENET = true;

struct Mozgas { int16_t rev; uint16_t rpm, acc; uint32_t jerk; };   // ford, rpm, rpm/s, rpm/s^2
const Mozgas BEEPITETT = {4, 1000, 100, 1000};                      // 5 s, mind a 7 fazis

const uint16_t NMU     = 200 * 8;        // mikrolepes / fordulat (DIP: 8 mikrolepes)
const uint16_t TICK_HZ = 1000;           // 1 tick = 1 ms
#define SLOTS 100                        // slot / tick -> 1 slot = 10 us
const uint8_t  BLOCK_BYTES = (SLOTS + 7) / 8;
const uint8_t  DIR_PIN = 8, EN_PIN = 7;  // STEP: D9 = OC1A (a Timer1 kimenete)

// Minden mennyiseg S = 2^F-szeres. A v, a, J ertekek "SLOTS-os szamrendszerben":
// v = SLOTS*v_slot + v_slot_mar (0 <= v_slot_mar < SLOTS) -> minden muvelet 32 bites.

class SCurve {
public:
    uint16_t n1, n2;  uint32_t n4;              // fazishosszak [tick]: n1 n2 n1 n4 n1 n2 n1
    uint32_t J;                                 // jerk [ustep/tick^3 * S]
    uint32_t j_slot;  uint8_t j_slot_mar;       // J = SLOTS*j_slot + j_slot_mar
    uint32_t S, D;                              // skala 2^F, elmozdulas [mikrolepes]
    int8_t   dir;                               // irany: +1 / -1
    int32_t  v_slot;  uint8_t v_slot_mar;       // sebesseg: v = SLOTS*v_slot + v_slot_mar (v >= 0)
    int32_t  a_slot;  uint8_t a_slot_mar;       // gyorsulas: a = SLOTS*a_slot + a_slot_mar (elojeles)
    int8_t   jerk_elojel;                       // j = jerk_elojel * J  (+1, 0, -1)
    uint32_t cnt;                               // hatralevo tickek az aktualis fazisban
    uint32_t dds_akk; uint8_t dds_akk_mar;      // DDS akkumulator = SLOTS*dds_akk + dds_akk_mar
    uint32_t kiadott;                           // kiadott lepesek

    const __FlashStringHelper* plan(int32_t steps, uint16_t rpm, uint16_t acc, uint32_t jerk);
    uint8_t tick(uint8_t* out);                 // egy tick: step vector + fazisok

private:
    uint8_t  classify() const;
    uint8_t  dds(uint8_t* out);
    uint32_t hossz(uint8_t fazis) const { return (fazis & 1) ? n1 : (fazis == 4 ? n4 : n2); }
};
SCurve scurve;


//   Tervezes. Hiba eseten a hiba szovege, kulonben nullptr.
//   v = rpm*NMU/(60*TICK_HZ) [ustep/tick], A = acc*NMU/(60*TICK_HZ^2),
//   J = jerk*NMU/(60*TICK_HZ^3) - lefele kerekitesek

static uint32_t isqrt(uint32_t x)                     // egesz negyzetgyok, lefele kerekitve
{
    uint32_t gyok = 0, proba = 1UL << 30;
    while (proba > x) proba >>= 2;
    while (proba) {
        if (x >= gyok + proba) { x -= gyok + proba;  gyok = (gyok >> 1) + proba; } else gyok >>= 1;
        proba >>= 2;
    }
    return gyok;
}

const __FlashStringHelper* SCurve::plan(int32_t steps, uint16_t rpm, uint16_t acc, uint32_t jerk)
{
    if (!rpm || !acc || !jerk || !steps) return F("hibas bemenet");
    if (2UL * rpm * NMU >= 60UL * TICK_HZ * SLOTS) return F("tul gyors (max. 0.5 lepes / slot)");
    dir = steps < 0 ? -1 : 1;
    D   = steps < 0 ? -steps : steps;

    // n1: jerk-szakasz = min(A/J, gyok(v/J)), n2: allando gyorsulas = v/(J*n1) - n1  [tick]
    const uint32_t v_per_jerk = (uint32_t)rpm * TICK_HZ * TICK_HZ / jerk;        // v/J [tick^2]
    int32_t t_jerk = min((uint32_t)acc * TICK_HZ / jerk, isqrt(v_per_jerk));    // A/J [tick]
    if (t_jerk < 1) t_jerk = 1;
    int32_t t_gyorsit = (int32_t)((uint64_t)rpm * TICK_HZ * TICK_HZ / ((uint64_t)jerk * t_jerk)) - t_jerk;
    if (t_gyorsit < 0) t_gyorsit = 0;

    // skala: a legkisebb F, amire J*2^F >= 2(D+1) -> pontos vegpont
    //   J*2^F = jerk*NMU*2^F / (60*TICK_HZ^3), ezt hasonlitjuk 2(D+1)-hez egeszkent
    const uint64_t nevezo = 60ULL * TICK_HZ * TICK_HZ * TICK_HZ;
    uint64_t jerk_szor_skala = (uint64_t)jerk * NMU;                          // jerk*NMU*2^F
    uint8_t skala_kitevo = 0;                                                 // F
    while (jerk_szor_skala < 2 * (uint64_t)(D + 1) * nevezo) {
        jerk_szor_skala <<= 1;
        if (++skala_kitevo > 30) return F("tul hosszu mozgas ehhez a jerkhez");
    }
    S = (uint32_t)1 << skala_kitevo;
    const int64_t ut_skalazott = (int64_t)D * S;                              // D * S
    const int64_t jerk_max     = jerk_szor_skala / nevezo;                    // jerk korlat * S

    // rovid mozgas: a gyorsitas + lassitas utja (jerk_max*n1*(n1+n2)*(2n1+n2)) ne legyen tobb D-nel
    const uint64_t rampa_max = ut_skalazott / jerk_max;
    while (t_jerk >= 1 && (uint64_t)t_jerk * (t_jerk + t_gyorsit) * (2 * t_jerk + t_gyorsit) > rampa_max) {
        if (t_gyorsit) --t_gyorsit; else --t_jerk;
    }
    if (t_jerk < 1) return F("tul rovid mozgas");

    // cruise hossza es a J finomhangolasa: ut = J*vc_per_jerk*n_rampa_cruise a [D, D+1) mikrolepesben
    const int64_t vc_per_jerk = (int64_t)t_jerk * (t_jerk + t_gyorsit);      // vc = J * vc_per_jerk
    const int64_t n_rampa     = 2 * t_jerk + t_gyorsit;                      // gyorsitas [tick]
    int64_t n_rampa_cruise = (ut_skalazott + jerk_max * vc_per_jerk - 1) / (jerk_max * vc_per_jerk);
    if (n_rampa_cruise < n_rampa) n_rampa_cruise = n_rampa;                  // gyorsitas + cruise [tick]
    J  = (ut_skalazott + vc_per_jerk * n_rampa_cruise - 1) / (vc_per_jerk * n_rampa_cruise);
    n1 = t_jerk;  n2 = t_gyorsit;  n4 = n_rampa_cruise - n_rampa;
    j_slot = J / SLOTS;  j_slot_mar = J % SLOTS;

    // kezdoallapot: nyugalom, 1. fazis kovetkezik (j = +J, n1 tick)
    v_slot = a_slot = 0;  v_slot_mar = a_slot_mar = 0;
    jerk_elojel = 1;  cnt = n1;  dds_akk = 0;  dds_akk_mar = 0;  kiadott = 0;
    return nullptr;
}


// Step vector: egy tick = SLOTS bit a jelenlegi v-bol.
// Slotonkent akk += v; ha akk >= SLOTS*S: lepes (1-es bit), akk -= SLOTS*S.

uint8_t SCurve::dds(uint8_t* out)
{
    uint32_t akk = dds_akk;  uint8_t akk_mar = dds_akk_mar, lepesek = 0, bitmaszk = 1;
    for (uint8_t k = 0; k < BLOCK_BYTES; ++k) out[k] = 0;
    for (uint8_t slot = 0; slot < SLOTS; ++slot) {
        akk_mar += v_slot_mar;  akk += v_slot;
        if (akk_mar >= SLOTS) { akk_mar -= SLOTS; ++akk; }
        if (akk >= S) { akk -= S;  *out |= bitmaszk;  ++lepesek; }   // 1-es bit: lepes
        if (!(bitmaszk <<= 1)) { bitmaszk = 1;  ++out; }             // kovetkezo bajt
    }
    dds_akk = akk;  dds_akk_mar = akk_mar;
    return lepesek;
}

// Fazisok: melyik fazisban vagyunk (V, A, J), egy tick, atmenet a kovetkezo fazisba

//  fazis:  1    2    3    4    5    6    7    0
//  j:     +J    0   -J    0   -J    0   +J    0
//  a:     >=0  >0   >0    0   <=0  <0   <0    0

uint8_t SCurve::classify() const
{
    const bool aPos = a_slot > 0 || (a_slot == 0 && a_slot_mar > 0), aNeg = a_slot < 0;
    if (jerk_elojel > 0) return aNeg ? 7 : 1;
    if (jerk_elojel < 0) return aPos ? 3 : 5;
    if (aPos)            return 2;
    if (aNeg)            return 6;
    return (v_slot || v_slot_mar) ? 4 : 0;
}

uint8_t SCurve::tick(uint8_t* out)
{
    static const int8_t FAZIS_JERK[8] = { 0, +1, 0, -1, 0, -1, 0, +1 };   // a fazisok jerkje
    const uint8_t fazis = classify();
    if (fazis == 0) return 0;                                        // vege

    kiadott += dds(out);                                             // step vector
    v_slot += a_slot;  v_slot_mar += a_slot_mar;                     // v += a
    if (v_slot_mar >= SLOTS) { v_slot_mar -= SLOTS; ++v_slot; }
    if (jerk_elojel > 0) {                                           // a += J
        a_slot += j_slot;  a_slot_mar += j_slot_mar;
        if (a_slot_mar >= SLOTS) { a_slot_mar -= SLOTS; ++a_slot; }
    }
    if (jerk_elojel < 0) {                                           // a -= J
        a_slot -= j_slot;
        if (a_slot_mar >= j_slot_mar) a_slot_mar -= j_slot_mar;
        else { a_slot_mar += SLOTS - j_slot_mar; --a_slot; }
    }

    if (--cnt == 0) {                                        // fazis vege:
        uint8_t kov_fazis = fazis + 1;
        while (kov_fazis < 8 && hossz(kov_fazis) == 0) ++kov_fazis;  // ures 2./4./6. atugrasa
        jerk_elojel = (kov_fazis < 8) ? FAZIS_JERK[kov_fazis] : 0;
        cnt = (kov_fazis < 8) ? hossz(kov_fazis) : 0;
    }
    return fazis;
}

// Kimenet: ket puffer; a Timer1 megszakitas slotonkent kiad egy bitet a D9-en (OC1A),
// a loop kozben tolti a masik puffert.
#define OC_PULSE (_BV(COM1A1) | _BV(COM1A0))   // kovetkezo slothataron: STEP HIGH
#define OC_IDLE  (_BV(COM1A1))                 // kovetkezo slothataron: STEP LOW

volatile uint8_t sv_buf[2][BLOCK_BYTES];
const uint8_t sv_zero[BLOCK_BYTES] = {0};
volatile uint8_t sv_play, sv_ready, sv_need, sv_last, sv_running;
const volatile uint8_t* isr_blokk;             // a jatszott blokk
uint8_t isr_slot, isr_bajtindex, isr_bitmaszk, isr_aktbajt;

ISR(TIMER1_COMPA_vect)
{
    TCCR1A = (isr_aktbajt & isr_bitmaszk) ? OC_PULSE : OC_IDLE;
    isr_bitmaszk <<= 1;
    if (!isr_bitmaszk) { isr_bitmaszk = 1;  isr_aktbajt = isr_blokk[++isr_bajtindex]; }
    if (++isr_slot == SLOTS) {                                   // tick vege
        isr_slot = 0;  isr_bajtindex = 0;  isr_bitmaszk = 1;
        if (sv_ready)     { sv_play ^= 1;  sv_ready = 0;  sv_need = 1;  isr_blokk = sv_buf[sv_play]; }
        else if (sv_last) { TIMSK1 = 0;  sv_running = 0; }       // vege
        else                isr_blokk = sv_zero;                 // nincs kesz blokk: ures
        isr_aktbajt = isr_blokk[0];
    }
}

void tolt(uint8_t puffer)                // a kovetkezo tick blokkja a puffer-edik pufferbe
{
    uint8_t blokk[BLOCK_BYTES];
    if (scurve.tick(blokk) == 0) { sv_last = 1;  return; }
    for (uint8_t k = 0; k < BLOCK_BYTES; ++k) sv_buf[puffer][k] = blokk[k];
    sv_ready = 1;
}


void mozgas(int16_t rev, uint16_t rpm, uint16_t acc, uint32_t jerk)
{
    const __FlashStringHelper* hiba = scurve.plan((int32_t)rev * NMU, rpm, acc, jerk);
    if (hiba) { Serial.print(F("HIBA: "));  Serial.println(hiba);  return; }
    Serial.print(F("n = "));
    Serial.print(scurve.n1); Serial.print(' '); Serial.print(scurve.n2); Serial.print(' ');
    Serial.print(scurve.n1); Serial.print(' '); Serial.print(scurve.n4); Serial.print(' ');
    Serial.print(scurve.n1); Serial.print(' '); Serial.print(scurve.n2); Serial.print(' ');
    Serial.print(scurve.n1); Serial.println(F(" ms"));

    digitalWrite(DIR_PIN, scurve.dir > 0 ? LOW : HIGH);
    delayMicroseconds(50);
    sv_play = 0;  sv_last = 0;  sv_need = 0;
    tolt(0);  sv_ready = 0;  tolt(1);                            // ket blokk elore
    isr_blokk = sv_buf[0];  isr_aktbajt = isr_blokk[0];
    isr_slot = 0;  isr_bajtindex = 0;  isr_bitmaszk = 1;
    const uint32_t start_ms = millis();
    sv_running = 1;
    TCNT1 = 0;  TCCR1A = OC_IDLE;  TIFR1 = _BV(OCF1A);  TIMSK1 = _BV(OCIE1A);   // indul

    while (sv_running)
        if (sv_need) { sv_need = 0;  tolt(sv_play ^ 1); }        // tickenkent egyszer

    delayMicroseconds(15);  TCCR1A = OC_IDLE;  delayMicroseconds(15);  TCCR1A = 0;   // utolso impulzus
    Serial.print(F("Kesz: "));  Serial.print(scurve.kiadott);  Serial.print('/');
    Serial.print(scurve.D);  Serial.print(F(" lepes, "));
    Serial.print(millis() - start_ms);  Serial.println(F(" ms"));
}

void setup()
{
    pinMode(9, OUTPUT);  digitalWrite(9, LOW);
    pinMode(DIR_PIN, OUTPUT);
    pinMode(EN_PIN, OUTPUT);  digitalWrite(EN_PIN, LOW);         // LOW = engedelyezve
    Serial.begin(115200);
    TCCR1A = 0;  TCCR1B = _BV(WGM12) | _BV(CS10);                // Timer1: CTC, 16 MHz
    OCR1A = F_CPU / ((uint32_t)TICK_HZ * SLOTS) - 1;             // 10 us
    if (!SOROS_BEMENET) {
    //delay(2000);
    mozgas(BEEPITETT.rev, BEEPITETT.rpm, BEEPITETT.acc, BEEPITETT.jerk); }
}

void loop()
{
    if (SOROS_BEMENET && Serial.available()) {
        const int16_t  rev = Serial.parseInt();
        const uint16_t rpm = Serial.parseInt(), acc = Serial.parseInt();
        const uint32_t jerk = Serial.parseInt();
        while (Serial.available()) Serial.read();
        mozgas(rev, rpm, acc, jerk);
    }
}