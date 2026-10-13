/*
  AmbientDrone_Lush.ino
  Arduino Nano - ambient / lush drones
  - 8 potes A0..A7
  - PWM out D3 (Timer2 / OCR2B)
  - No bitcrush. Grain envelopes with Attack+Decay.
  - Pitch glide / crossfade between notes.
  - Simple slow sequencer with selectable scales.

 Controls (pot mapping suggestion):
 A0 - Pitch base (coarse)  (base freq)
 A1 - Scale / Mode selector (0..3 -> scale list)
 A2 - Texture (noise mix)
 A3 - Grain decay / release (long -> pad)
 A4 - Grain density (rate)
 A5 - Filter amount (one-pole alpha)
 A6 - Attack (ms)
 A7 - Glide speed / randomness (higher = slower glide + more jitter)
*/

#include <avr/io.h>
#include <avr/interrupt.h>
#include <math.h>

// AUDIO constants
const float SAMPLE_RATE = 31250.0f; // Timer2 overflow rate approx
#define PWM_PIN 3
#define PWM_VALUE OCR2B

// Pot pins
const uint8_t POT_PINS[8] = {A0,A1,A2,A3,A4,A5,A6,A7};

// Grain voices count
#define VOICES 3

// Grain state (shared with ISR)
volatile uint16_t phaseAcc[VOICES];
volatile uint16_t phaseInc[VOICES];
volatile uint32_t amp[VOICES];        // Q16 scaled amplitude (0..0x7fff<<16)
volatile uint32_t ampInc[VOICES];     // per-sample attack increment (Q16)
volatile uint16_t decayPerSample[VOICES]; // decay factor per-sample (0..255 small)
volatile uint8_t envState[VOICES];    // 0 idle, 1 attack, 2 sustain/decay

// Sequencer / pitch glide (shared)
volatile uint16_t targetInc[VOICES];
volatile uint16_t currentInc[VOICES];
volatile uint8_t voicesActive = VOICES;

// Filter (one pole, Q15)
volatile int32_t lp_state = 0;
volatile uint16_t filterAlpha_q15 = 6554; // ~0.2*32767

// Noise/texture
volatile uint8_t textureMix = 80; // 0..255

// Random generator state (ISR-safe LCG)
volatile uint32_t rnd = 5381;

// Sequencer state (control loop)
#define SEQ_LEN 6
uint16_t seqNotes[SEQ_LEN]; // store target frequencies (Hz * 100 for precision)
uint8_t seqIndex = 0;
unsigned long lastSeqChange = 0;
unsigned long seqIntervalMs = 5000; // default 5s per step (long sequences)

// Scales (ratios approximated in cents mapping or semitone offsets)
const int8_t SCALES[][12] = {
  // Chromatic (0..11)
  {0,1,2,3,4,5,6,7,8,9,10,11},
  // Pentatonic (C-based offsets)
  {0,2,4,7,9,12,14,16,19,21,24,26},
  // Overtone-ish (multiples approximated)
  {0,3,7,10,14,17,21,24,28,31,35,38},
  // Minor arpeggio-ish
  {0,3,7,12,15,19,24,27,31,36,39,43}
};
const uint8_t NUM_SCALES = 4;

// Helper: frequency -> phase increment 16-bit
static inline uint16_t freqToInc(float freq) {
  if (freq < 1.0f) freq = 1.0f;
  float inc = freq * (65536.0f / SAMPLE_RATE);
  if (inc < 1.0f) inc = 1.0f;
  if (inc > 65535.0f) inc = 65535.0f;
  return (uint16_t)inc;
}

// Set up Timer2 for PWM + overflow interrupt
void audioOn() {
  TCCR2A = _BV(COM2B1) | _BV(WGM20);
  TCCR2B = _BV(CS20);
  TIMSK2 = _BV(TOIE2);
}

// atomic update helper
void atomic_set_u16(volatile uint16_t *addr, uint16_t v) {
  cli();
  *addr = v;
  sei();
}

// Read and smooth pots (simple 4-sample average)
uint16_t readPotSmooth(uint8_t pin) {
  uint32_t s=0;
  for (int i=0;i<4;i++) s += analogRead(pin);
  return s/4;
}

// Map utilities
float potToFreq(float baseHz, uint16_t potValue) {
  float norm = (float)potValue / 1023.0f;
  float factor = powf(2.0f, (norm - 0.5f) * 1.5f);
  return baseHz * factor;
}

// ISR: audio engine
ISR(TIMER2_OVF_vect) {
  rnd = rnd * 1664525u + 1013904223u;
  uint8_t noise = (uint8_t)(rnd >> 24);

  uint32_t mix = 0;
  for (uint8_t v=0; v<voicesActive; v++) {
    phaseAcc[v] += currentInc[v];

    uint8_t t = (phaseAcc[v] >> 8) & 0xFF;
    if (phaseAcc[v] & 0x8000) t = 255 - t;

    if (envState[v] == 1) {
      amp[v] += ampInc[v];
      if (amp[v] >= (0x7fffUL << 16)) {
        amp[v] = (0x7fffUL << 16);
        envState[v] = 2;
      }
    } else if (envState[v] == 2) {
      amp[v] -= (amp[v] >> 8) * (uint32_t)decayPerSample[v];
    }

    if ((amp[v] >> 16) == 0) {
      amp[v] = 0;
      envState[v] = 0;
    }

    uint32_t s = (uint32_t)t * (amp[v] >> 8);
    mix += s;
  }

  uint32_t noisePart = ((uint32_t)noise * (uint32_t)textureMix) << 8;
  mix = (mix >> 8) + (noisePart >> 8);

  int32_t x = (int32_t)(mix >> 8);
  x = (x - 128) << 7;
  int32_t y = lp_state + (((int32_t)filterAlpha_q15 * (x - lp_state)) >> 15);
  lp_state = y;
  uint8_t out = (uint8_t)(((y >> 7) + 128) & 0xFF);

  PWM_VALUE = out;
}

// Control: trigger a voice with attack/decay settings
void triggerVoice(uint8_t v, uint16_t inc, uint16_t attackSamples, uint8_t decayFactorQ8) {
  cli();
  targetInc[v] = inc;
  phaseAcc[v] = 0;
  if (attackSamples < 1) attackSamples = 1;
  amp[v] = 0;
  ampInc[v] = ((0x7fffUL << 16) / (uint32_t)attackSamples);
  decayPerSample[v] = decayFactorQ8;
  envState[v] = 1;
  sei();
}

// Smooth glide from currentInc -> targetInc (integer smoothing)
void glideUpdate(uint8_t v, uint16_t glideFactor) {
  int32_t cur = (int32_t)currentInc[v];
  int32_t tgt = (int32_t)targetInc[v];
  int32_t diff = tgt - cur;
  cur += diff / (int32_t)glideFactor;
  cli();
  currentInc[v] = (uint16_t)cur;
  sei();
}

// Setup
void setup() {
  pinMode(PWM_PIN, OUTPUT);
  audioOn();

  for (uint8_t v=0; v<voicesActive; v++) {
    phaseAcc[v] = 0;
    phaseInc[v] = 0;
    currentInc[v] = freqToInc(110.0f + v * 10.0f);
    targetInc[v] = currentInc[v];
    amp[v] = 0;
    ampInc[v] = 0;
    decayPerSample[v] = 2;
    envState[v] = 0;
  }
  filterAlpha_q15 = (uint16_t)(0.2f * 32767.0f);
  textureMix = 80;

  for (int i=0;i<SEQ_LEN;i++) {
    seqNotes[i] = (uint16_t)((60.0f + i*8.0f) * 100.0f);
  }
  seqIntervalMs = 7000;
  lastSeqChange = millis();
}

// Small helper to set target frequency (Hz) for all voices (chord-ish with small offsets)
void setTargetFreqAll(float freqHz, float detuneCents) {
  uint16_t inc0 = freqToInc(freqHz);
  atomic_set_u16(&targetInc[0], inc0);
  atomic_set_u16(&targetInc[1], freqToInc(freqHz * (1.0f + 0.002f * detuneCents)));
  atomic_set_u16(&targetInc[2], freqToInc(freqHz * (1.0f - 0.002f * detuneCents)));
}

// control loop
void loop() {
  static unsigned long lastControl = 0;
  unsigned long now = millis();
  if (now - lastControl < 50) return;
  lastControl = now;

  uint16_t pvals[8];
  for (int i=0;i<8;i++) pvals[i] = readPotSmooth(POT_PINS[i]);

  float norm = (float)pvals[0] / 1023.0f;
  float baseFreq = 30.0f * powf(2.0f, norm * 4.0f);

  uint8_t scaleSel = (pvals[1] * NUM_SCALES) / 1024;
  if (scaleSel >= NUM_SCALES) scaleSel = NUM_SCALES - 1;

  textureMix = (uint8_t)((float)pvals[2] / 1023.0f * 200.0f);

  uint8_t decayFactor = (uint8_t) map(pvals[3], 0, 1023, 1, 6);

  uint16_t densityPot = pvals[4];
  seqIntervalMs = map(densityPot, 0, 1023, 3000, 20000);

  float alpha = 0.01f + ((float)pvals[5]/1023.0f) * 0.49f;
  cli(); filterAlpha_q15 = (uint16_t)(alpha * 32767.0f); sei();

  uint16_t attackMs = map(pvals[6], 0, 1023, 5, 1000);

  uint8_t glidePot = pvals[7] >> 2;
  uint16_t glideFactor = map(glidePot, 0, 255, 8, 200);

  if (now - lastSeqChange > seqIntervalMs) {
    lastSeqChange = now;
    seqIndex = (seqIndex + 1) % SEQ_LEN;

    uint8_t degree = (uint8_t)((rnd >> 8) % 12);
    int8_t offset = SCALES[scaleSel][degree % 12];
    float targetHz = baseFreq * powf(2.0f, (float)offset / 12.0f);

    setTargetFreqAll(targetHz, 6.0f);

    uint32_t attackSamples = (uint32_t)((float)attackMs * (SAMPLE_RATE/1000.0f));
    if (attackSamples < 1) attackSamples = 1;
    for (uint8_t v=0; v<voicesActive; v++) {
      triggerVoice(v, targetInc[v], (uint16_t)attackSamples, decayFactor);
    }
  }

  for (uint8_t v=0; v<voicesActive; v++) glideUpdate(v, glideFactor);
}
