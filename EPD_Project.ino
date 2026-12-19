#include <WS2812Serial.h>
#include <Arduino.h>
#include "DSP_Lib.h"
#include <EEPROM.h>
#include <Encoder.h>

// INITIALIZE VISUALIZER
const int bandSize = 3;          // Number of neopixels per band
const int n_Bands = 8;           // Number of bands
int sensitivity = 150;           // Sensitivity / responsiveness of FFT
const int bands[9] = { 0, 3, 8, 14, 24, 48, 96, 192, 384 }; /*
Band 1: bins(1, 3) 43hz - 129hz
Band 2: bins(4, 8) 129hz - 344hz
Band 3: bins(9, 14) 344hz - 602hz
Band 4: bins(15, 24) 602hz - 1032hz
Band 5: bins(25, 48) 1032hz - 2064hz
Band 6: bins(49, 96) 2064hz - 4128hz
Band 7: bins(97, 192) 4128hz - 8256hz
Band 8: bins(193, 384) 8256hz - 16512hz */
float bandAmplitude[8] = { 0 };    // Initialize bands to 0 amplitude
const float noiseFactor[8] = { 1.34, 1.05, 1, 1, 1, 0.9, 0.9, 0.8 };  // Band sensitivity to noise adjustment (different frequincies have different noise floors)
float brightness_L = 0;            // Brightness of each left channel band
float brightness_R = 0;            // Brightness of each right channel band
int colors[3][9] = {
  {115,0, 0, 0, 0, 255, 255, 255,},
  {0,55, 217, 255, 255, 255, 98, 0,},
  {255,255, 255, 0, 0, 0, 0, 0,}
}; //Map of band colors
int blend[3] = { 115, 0, 255 };  // Blend of colors[] array, initialized to color of first band, dynamically changes later
bool f_band = false;  // FFT | DBFS switch

// INITIALIZE FILTER COMPONENTS
Filter_Preset Presets[6];  // 6 profiles, 24 Gain and Q profiles each
int curr_Preset = 1;
float gain_compensation = 0.0; // I don't use this yet ;P
// Serial Preset Input Perameters
short serial_preset = 0;
short serial_band = 0;
float serial_gain = 0.0;
float serial_Q = 0.0;
int bands_processed = 0;

// PCB COMPONENTS

// Neopixel L
const int numleds = 24;  // Number of neopixel LEDs
const int pin_L = 24;      // TX INPUT PIN
byte drawingMemory_L[numleds * 3]; // Standard Neo Pixel Protocol
DMAMEM byte displayMemory_L[numleds * 12]; // Direct memory buffer to prevent inturrupts
WS2812Serial neopixel_L(numleds, displayMemory_L, drawingMemory_L, pin_L, WS2812_GRB);  // Connects to pin 24 with a 470 ohm resister
// Neopixel R
const int pin_R = 35;       // TX INPUT PIN
byte drawingMemory_R[numleds * 3]; // Standard Neo Pixel Protocol
DMAMEM byte displayMemory_R[numleds * 12]; // Direct memory buffer to prevent inturrupts
WS2812Serial neopixel_R(numleds, displayMemory_R, drawingMemory_R, pin_R, WS2812_GRB);  // Connects to pin 35 with a 470 ohm resister

// Buttons and Switches
const int FFT_pin = 38;
bool fftButtonState = LOW;
bool lastfftButtonState = LOW;
const int Edit_pin = 37;
const int Write_pin = 36;

// Rotary Preset
const int Rotary_Power_Pin = 27;
const int Rotary_Preset_Pin_1 = 26;
const int Rotary_Preset_Pin_2 = 32;
const int Rotary_Preset_Pin_3 = 31;
const int Rotary_Preset_Pin_4 = 30;
const int Rotary_Preset_Pin_5 = 29;
const int Rotary_Preset_Pin_6 = 28;

// Rotary Encoder
const int Encoder_Pos_Pin = 40;
const int Encoder_Neg_Pin = 39;
const int Encoder_Button_Pin = 41;
Encoder volumeEncoder(Encoder_Pos_Pin, Encoder_Neg_Pin);
float curr_Gain = 0.1;
const float gain_Step = 0.05; // Controls amount of gain per step
long prev_Encoder_Pos = 0;

void setup() {
  // Initialize DSP components
  Serial.begin(9600);
  AudioMemory(80);
  sgtl5000_1.enable();
  sgtl5000_1.volume(0.1);
  amp1.gain(0.0625);
  amp2.gain(0.0625);
  ampL.gain(0.1);
  ampR.gain(0.1);
  // Initialize parametric EQ to flat
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 4; j++) {
      short band = (i * 4) + j;
      setPeakingEQ(*FilterBanks_L[i], j, filter_bands[band], 0.0, 2.8);
      setPeakingEQ(*FilterBanks_R[i], j, filter_bands[band], 0.0, 2.8);
    }
  }
  // Initialize Neo Pixels
  neopixel_R.begin();
  neopixel_L.begin();
  neopixel_R.clear();
  neopixel_L.clear();
  neopixel_R.setBrightness(100);
  neopixel_L.setBrightness(100);
  
  // Initialize PCB components
  // Buttons
  pinMode(FFT_pin, INPUT_PULLUP);
  pinMode(Edit_pin, INPUT_PULLUP);
  pinMode(Write_pin, INPUT_PULLUP);
  pinMode(Rotary_Power_Pin, OUTPUT);
  // Rotary Switch
  digitalWrite(Rotary_Power_Pin, HIGH);
  pinMode(Rotary_Preset_Pin_1, INPUT_PULLDOWN);
  pinMode(Rotary_Preset_Pin_2, INPUT_PULLDOWN);
  pinMode(Rotary_Preset_Pin_3, INPUT_PULLDOWN);
  pinMode(Rotary_Preset_Pin_4, INPUT_PULLDOWN);
  pinMode(Rotary_Preset_Pin_5, INPUT_PULLDOWN);
  pinMode(Rotary_Preset_Pin_6, INPUT_PULLDOWN);
  // Encoder
  pinMode(Encoder_Button_Pin, INPUT_PULLUP);
  volumeEncoder.write(0);
  ampL.gain(curr_Gain);
  ampR.gain(curr_Gain);
  // READ PRESETS FROM MEMORY
  // One Preset is 96 Bytes (24 gains, 24 Qs, 4 bytes each)
  for (int i = 0; i < 6; i ++) {
    loadPreset(i, Presets[i]);
  }
}

void loop() {
  // Assign correct neopixel display mode
  if (f_band) { 
    assignBands();  // FFT Meter
  } else {
    assignMeter();  // Create DBFS Meter
  }

  // Reading Presets from TXT file sent over serial
  bool processed = false; // Reset serial proccesing check 
  if (Serial.available() > 0) { // Check if data is available to read from Processing
    char incomingChar = Serial.read(); // Read incoming byte as a character
    float val = Serial.parseFloat();  // Parse out the number with respect to the character
    switch (incomingChar) { // Assign values to global serial reading variables
      case 'P':
        serial_preset = (int)val;
        break;
      case 'B':
        serial_band = (int)val;
        break;
      case 'G':
        serial_gain = val;
        break;
      case 'Q':
        serial_Q = val; // Once Q is assigned, we have a full band profile, set proccessed to true
        processed = true;
        break;
      default: // Error tracking for corrupted bytes
        Serial.print("Unexpected Character: ");
        Serial.println(incomingChar);
        break;
    }
    if (processed) {  // Once full band profile is recieved, apply the profile to the current preset
      Serial.printf("Preset: ");
      Serial.println(serial_preset); // Ignore this part
      Serial.printf("Band: ");
      Serial.println(serial_band);
      Serial.printf("Gain: ");
      Serial.println(serial_gain);
      Serial.printf("Q ");
      Serial.println(serial_Q);
      Presets[curr_Preset-1].update(serial_band - 1, serial_gain, serial_Q);  // Write to new preset (will change to buffer later)
      bands_processed++;
      Serial.printf("BAND INCREMENTED:");
      Serial.println(bands_processed);
    }
  }
  // Once preset Is defined, apply filters
  if (bands_processed == 24) {
    Serial.println("|||COMMENCING FILTER APPLICATION|||");
    // Apply new preset to filters once preset is updated
    update_Filter();
    Serial.println("||BANDS RESET||");
    bands_processed = 0;
  }

  // Button state and processing checkers
  checkFFTButton();
  checkPreset();
  checkWriteButton(Presets[curr_Preset-1]);
  checkPresetChange(Presets[curr_Preset-1]);
  updateVolume();
}

// FREQUENCY BASED AUDIO VISUALIZER
void assignBands() {
  // Check on fft interval
  if (fft.available()) {
    // Iterate through bands
    for (int i = 0; i < n_Bands; i++) {
      // Assign band amplitude while rounding out noise as well as roughly scaling to full scale (1.00)
      bandAmplitude[i] = 1.1 * 8 * (floor(noiseFactor[i] * (fft.read(bands[i] + 1, bands[i + 1]) * sensitivity)) / sensitivity);
    }
    // Delay code prevents clocking overload
    // For sake of clock cycle, only update neopixels once new information is available
    delay(50);
    updatePixelsFFT();
    neopixel_L.show();
    neopixel_R.show();
  }

}

void updatePixelsFFT() {
  // Update all band values to overload if any band value is above 0DBFS (approx)
  for (int x = 0; x < n_Bands - 1; x++) {
    if (bandAmplitude[x] >= 1) {
      bandAmplitude[x + 1] = 2;  //overloaded number
    }
  }
  // Iterate through bands
  for (int i = 0; i < n_Bands; i++) {
    // Assign brightness value
    brightness_L = fmin(1.0, fmax(0.0, 1 + log10(bandAmplitude[i] * 13)));  //Log makes it look nice!
    // Assign previous color band to blend
    if (i > 0) {
      blend[0] = colors[0][i - 1];
      blend[1] = colors[1][i - 1];
      blend[2] = colors[2][i - 1];
    }
    // Iterate through the 15 pixels representing each band
    for (int j = 0; j < bandSize; j++) {
      // Peaking check, lights up whole meter red
      if (bandAmplitude[i] >= 1) {
        for (int a = 0; a < n_Bands; a++) {
          neopixel_L.setPixelColor((bandSize * a) + j, 255, 0, 0);
          neopixel_R.setPixelColor((bandSize * a) + j, 255, 0, 0);
        }
      } else {
        // Color the band, if brightness = 0, the band is off.
        // Blend in a 3:1 ratio, the new color should be achieved by roughly the 3rd / 4th pixel
        blend[0] = (colors[0][i] + 3 * blend[0]) / 4;
        blend[1] = (colors[1][i] + 3 * blend[1]) / 4;
        blend[2] = (colors[2][i] + 3 * blend[2]) / 4;
        neopixel_L.setPixelColor((bandSize * i) + j, (int)(brightness_L * blend[0]), (int)(brightness_L * blend[1]), (int)(brightness_L * blend[2]));
        neopixel_R.setPixelColor((bandSize * i) + j, (int)(brightness_L * blend[0]), (int)(brightness_L * blend[1]), (int)(brightness_L * blend[2]));
      }
    }
  }
}

//DBFS BASED VISUALIZER

/* 
Each band has a DBFS span
As we have 8 bands, a span of 6db makes logical sense (-48dbfs floor)
Hence each pixel represents 6 / bandSize db
*/

void assignMeter() {
  // Check on peak interval for both channels
  if (peak_L.available() && peak_R.available()) {
    float rawVal_L = peak_L.read();
    float rawVal_R = peak_R.read();
    float dbfs_L;
    float dbfs_R;
    // Assign values and define a floor value for absolute silence
    dbfs_L = (rawVal_L > 0.0) ? (20.0 * log10(rawVal_L)) : -48.0;
    dbfs_R = (rawVal_R > 0.0) ? (20.0 * log10(rawVal_R)) : -48.0;
    // Delay code prevents clocking overload
    delay(25);
    updatePixelsDBFS(dbfs_L, dbfs_R);
    neopixel_L.show();
    neopixel_R.show();
  }
}

void updatePixelsDBFS(float dbfs_L, float dbfs_R) {
  // Represents distance from floor for DBFS reading 
  float span_L = dbfs_L + 48.0; 
  float span_R = dbfs_R + 48.0; 
   // Represents db span of each band (Every 2 DBFS above -48 lights up an LED) 
  float bandBrightness_L = 0.0; 
  float bandBrightness_R = 0.0;  
  for (int i = 0; i < n_Bands; i++) {
    // Here we get band brightness levels which vary from 0 - 6db
    bandBrightness_L = fmax(0.0, (span_L) - (i * 6)); 
    bandBrightness_R = fmax(0.0, (span_R) - (i * 6));
    if (i > 0) {  // Assign previous color band to blend
      blend[0] = colors[0][i - 1];
      blend[1] = colors[1][i - 1];
      blend[2] = colors[2][i - 1];
    }
    for (int j = 0; j < bandSize; j++) {
      // If bandBrightness is < 6db, these variables will converge to 0 for later pixels in a given band, AKA pixels will be slowly dimmed / shut off
      brightness_L = fmin(1.0, fmax(0.0, bandBrightness_L - (float)(6 * j) / bandSize));  
      brightness_R = fmin(1.0, fmax(0.0, bandBrightness_R - (float)(6 * (2-j)) / bandSize));  
      // Peaking check, lights up whole meter red
      if (dbfs_L >= 0 || dbfs_R >= 0) {
        for (int a = 0; a < n_Bands; a++) {
          neopixel_L.setPixelColor((bandSize * a) + j, 255, 0, 0);
          neopixel_R.setPixelColor(21 - (bandSize * a) + j, 255, 0, 0);
        }
      }
      // Assign Colors if not peaking
      else {
        blend[0] = (colors[0][i] + 3 * blend[0]) / 4;
        blend[1] = (colors[1][i] + 3 * blend[1]) / 4;
        blend[2] = (colors[2][i] + 3 * blend[2]) / 4;
        neopixel_L.setPixelColor((bandSize * i) + j, (int)(brightness_L * blend[0]), (int)(brightness_L * blend[1]), (int)(brightness_L * blend[2]));
        neopixel_R.setPixelColor(21 - (bandSize * i) + j, (int)(brightness_R * blend[0]), (int)(brightness_R * blend[1]), (int)(brightness_R * blend[2]));
      }
    }
  }
}

// APPLY FILTER PRESET
void update_Filter() {
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 4; j++) {
      short band = (i * 4) + j;
      Serial.printf("Band: ");
      Serial.println(band + 1);
      Serial.printf("Freq: ");
      Serial.println(filter_bands[band]);
      Serial.printf("Gain: ");
      Serial.println(Presets[curr_Preset].G(band));
      Serial.printf("Q ");
      Serial.println(Presets[curr_Preset].Q(band));
      setPeakingEQ(*FilterBanks_L[i], j, filter_bands[band], Presets[curr_Preset-1].G(band), Presets[curr_Preset-1].Q(band));
      setPeakingEQ(*FilterBanks_R[i], j, filter_bands[band], Presets[curr_Preset-1].G(band), Presets[curr_Preset-1].Q(band));
    }
  }
}

// Standard push button for display mode
void checkFFTButton() {
  lastfftButtonState = fftButtonState;
  fftButtonState = digitalRead(FFT_pin);
  if (lastfftButtonState == LOW && fftButtonState == HIGH) {
    f_band = !f_band;
    DisplayModeSwitch();
  }
}

// Standard rotary switch checker
void checkPreset() {
  if (digitalRead(Rotary_Preset_Pin_1) == HIGH) {
    curr_Preset = 1;
  }
  else if (digitalRead(Rotary_Preset_Pin_2) == HIGH) {
    curr_Preset = 2;
  }
  else if (digitalRead(Rotary_Preset_Pin_3) == HIGH) {
    curr_Preset = 3;
  }
  else if (digitalRead(Rotary_Preset_Pin_4) == HIGH) {
    curr_Preset = 4;
  }
  else if (digitalRead(Rotary_Preset_Pin_5) == HIGH) {
    curr_Preset = 5;
  }
  else if (digitalRead(Rotary_Preset_Pin_6) == HIGH) {
    curr_Preset = 6;
  }
}

// If a preset changes, load from memory if possible and send a signal to update display
void checkPresetChange(Filter_Preset& preset) {
  //Serial.println(curr_Preset);
  static int prev_Preset = -1; // Initial value, this code is skipped once prev_Preset gets updated though
  // Check for preset change
  if (curr_Preset != prev_Preset) {
    int slot = curr_Preset - 1;
    // Check if EEPROM has a saved preset here
    if (slot >= 0 && slot < 6) {
      // If yes, apply filter
      if (EEPROM.read(6 * sizeof(Filter_Preset) + slot) == 0xA5) {
        update_Filter();
      }
      else {
        // If no, apply standard flat filter
        for (int i = 0; i < 6; i++) {
          for (int j = 0; j < 4; j++) {
            short band = (i * 4) + j;
            setPeakingEQ(*FilterBanks_L[i], j, filter_bands[band], 0.0, 2.8);
            setPeakingEQ(*FilterBanks_R[i], j, filter_bands[band], 0.0, 2.8);
          }
        }
      }
    }
    prev_Preset = curr_Preset;
    // Send display update
    DisplayPresetChange();
  }
}

// Check if write button is held and subsequently save a preset
void checkWriteButton(const Filter_Preset& preset) {

  // Initialize checking variables
  static unsigned long pressStart = 0;
  static bool buttonHeld = false;
  static bool presetSaved = false;

  if (digitalRead(Write_pin) == LOW) {
    // Detect initial button press
    if (!buttonHeld) {
      pressStart = millis();
      buttonHeld = true;
    }
    // Save preset after 3 seconds
    if (!presetSaved && millis() - pressStart >= 3000) {
      savePreset(curr_Preset - 1, preset);
      presetSaved = true;
      DisplayModeSwitch();
    }
  } else {
    // Reset when button is released
    buttonHeld = false;
    presetSaved = false;
  }
}

// VISUAL FUNCTIONS

// Show change in display mode, make all pixels white and funny
void DisplayModeSwitch() {
    for (int i = 0; i < n_Bands; i++) {
      for (int j = 0; j < bandSize; j++) {
        neopixel_L.setPixelColor((bandSize * i) + j, 255, 255, 255);
        neopixel_R.setPixelColor((bandSize * i) + j, 255, 255, 255);
        delay(25);
        neopixel_L.show();
        neopixel_R.show();
      }
    }
}

// Show change in preset, make all pixels purple and happy
void DisplayPresetChange() {
  int no_lit_bands = curr_Preset;
    for (int i = 0; i < 8; i++) {
      for (int j = 0; j < 3; j++) {
        neopixel_L.setPixelColor((3 * i) + j, 0, 0, 0);
        neopixel_R.setPixelColor(21 - (3 * i) + j, 0, 0, 0);
      }
    }
    for (int i = 0; i < no_lit_bands; i++) {
      for (int j = 0; j < 4; j++) {
        neopixel_L.setPixelColor((4 * i) + j, 255, 0, 255);
        neopixel_R.setPixelColor(20 - (4 * i) + j, 255, 0, 255);
      }
    }
    neopixel_L.show();
    neopixel_R.show();
    delay(300);
}

// Update PCM5102 volume based on encoder
void updateVolume() {
  long encoder_Pos = volumeEncoder.read() / 4;

  if (encoder_Pos != prev_Encoder_Pos) {
    long difference = encoder_Pos - prev_Encoder_Pos;

    curr_Gain += difference * gain_Step;
    curr_Gain = constrain(curr_Gain, 0.0f, 1.0f);

    ampL.gain(curr_Gain);
    ampR.gain(curr_Gain);
    updatePixelsGain(curr_Gain);
    neopixel_L.show();
    neopixel_R.show();
    delay(50);
    prev_Encoder_Pos = encoder_Pos;
  }
}

// Represent change in encoder volume on the display by a incrementing white bar
void updatePixelsGain(float gain) {
  float span = constrain(gain, 0.0f, 1.0f) * 24.0f;
  for (int i = 0; i < 8; i++) {
      for (int j = 0; j < 3; j++) {
        neopixel_L.setPixelColor((3 * i) + j, 0, 0, 0);
        neopixel_R.setPixelColor(21 - (3 * i) + j, 0, 0, 0);
      }
  }
  for (int i = 0; i < 24; i++) {
    float brightness = fmin(1.0f, fmax(0.0f, span - i));
    neopixel_L.setPixelColor(i,
                           (int)(brightness * 255),
                           (int)(brightness * 255),
                           (int)(brightness * 255));

    neopixel_R.setPixelColor(23 - i,
                           (int)(brightness * 255),
                           (int)(brightness * 255),
                           (int)(brightness * 255));
  }
}

// SAVE PRESET 
void savePreset(int slot, const Filter_Preset& preset) {
  if (slot < 0 || slot >= 6) return; 
  int address = slot * sizeof(Filter_Preset); 
  EEPROM.put(address, preset); 
  // Mark preset as saved
  EEPROM.update(6 * sizeof(Filter_Preset) + slot, 0xA5);
}

// LOAD PRESET
void loadPreset(int slot, Filter_Preset& preset) {
  if (slot < 0 || slot >= 6) return;
  int address = slot * sizeof(Filter_Preset);
  EEPROM.get(address, preset); 
}

