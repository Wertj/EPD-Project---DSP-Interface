#include "DSP_Lib.h"
#include <Adafruit_NeoPixel.h>
#include <EEPROM.h>

// INITIALIZE VISUAL COMPONENTS
// FFT
bool f_band = false;             // FFT/DBFS switch
float bandAmplitude[8] = { 0 };  // Assign a floor to each band
int bandSize = 15;               // Size of band
int n_Bands = 8;                 // Number of bands
int sensitivity = 150;           // Sensitivity of FFT
/*
Band 1: bins(1, 3) 43hz - 129hz
Band 2: bins(4, 8) 129hz - 344hz
Band 3: bins(9, 14) 344hz - 602hz
Band 4: bins(15, 24) 602hz - 1032hz
Band 5: bins(25, 48) 1032hz - 2064hz
Band 6: bins(49, 96) 2064hz - 4128hz
Band 7: bins(97, 192) 4128hz - 8256hz
Band 8: bins(193, 384) 8256hz - 16512hz
*/
int bands[9] = { 0, 3, 8, 14, 24, 48, 96, 192, 384 };
float distortionFactor[8] = { 1.34, 1.05, 1, 1, 1, 0.9, 0.9, 0.8 };  // Sensitivity to noise adjustment
// Color Adjustment
float brightness = 0;            // Brightness of each band
int blend[3] = { 115, 0, 255 };  // Initialized to color of first band, dynamically changes later
int colors[3][9] = {
  {115,0, 0, 0, 0, 255, 255, 255,},
  {0,55, 217, 255, 255, 255, 98, 0,},
  {255,255, 255, 0, 0, 0, 0, 0,}
}; //Map of colors

// INITIALIZE FILTER COMPONENTS
Filter_Preset Presets[6] = new Filter_Preset();  // 6 profiles, 24 Gain and Q profiles each
int curr_Preset = 0;
float gain_compensation = 0.0;
//S erial Perameters
short serial_preset = 0;
short serial_band = 0;
float serial_gain = 0.0;
float serial_Q = 0.0;
int bands_processed = 0;

// PCB COMPONENTS
Adafruit_NeoPixel neopixel = Adafruit_NeoPixel(120, 32, NEO_GRB);  // Connects to pin 32 with a 470 ohm resister

void setup() {
  Serial.begin(9600);
  // Setup code
  AudioMemory(80);
  sgtl5000_1.enable();
  sgtl5000_1.volume(0.5);
  // Gain staging for reliable input once summed in mixer
  amp1.gain(0.0625);
  amp2.gain(0.0625);
  neopixel.begin();
  neopixel.clear();
  neopixel.setBrightness(100);
  neopixel.show();
  // Initialize parametric EQ
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 4; j++) {
      setPeakingEQ(*FilterBanks_L[i], j, filter_bands[j * i], 0.0, 2.8);
      setPeakingEQ(*FilterBanks_R[i], j, filter_bands[j * i], 0.0, 2.8);
    }
  }
  /*
  // READ PRESETS FROM MEMORY
  // One Preset is 96 Bytes (24 gains, 24 Qs, 2 bytes each)
  int value;
  for (int p = 0; p < 6; p++) {
    for (int b = 0; b < 24; b++) {
      for (int g = 0; g < 2; g++) {
        serial_gain = EEPROM.read(p*p*g)/100;
        for (int q = 0; q < 2; q++) {
          serial_Q = EEPROM.read(p*p*g)/100;
        }
      }
    }
    Presets[p].update(b, g, q);
  }
  */
}

void loop() {
  if (f_band) {
    assignBands(); //CREATE FFT METER
  } else {
    assignMeter(); //CREATE DBFS METER
  }
  bool processed = false;
  // Check if data is available to read from Processing
  if (Serial.available() > 0) {
    // Read incoming byte as a character
    char incomingChar = Serial.read();
    // Parse out the number with respect to the character
    float val = Serial.parseFloat();
    // Assign values to global serial reading variables
    switch (incomingChar) {
      case 'P':
        serial_preset = (int)val;
        break;
      case 'B':
        serial_band = (int)val;
        break;
      case 'G':
        serial_gain = val % 10;
        break;
      case 'Q':
        serial_Q = val;
        // Once Q is assigned, we have a full band profile
        processed = true;
        break;
      default:
        // Error tracking for corrupted bytes
        Serial.print("Unexpected Character: ");
        Serial.println(incomingChar);
        break;
    }
    if (processed) {
      // Once full band profile is recieved, assign it to the correct preset
      Serial.printf("Preset: ");
      Serial.println(serial_preset);
      Serial.printf("Band: ");
      Serial.println(serial_band);
      Serial.printf("Gain: ");
      Serial.println(serial_gain);
      Serial.printf("Q ");
      Serial.println(serial_Q);
      Presets[serial_preset].update(serial_band-1, serial_gain, serial_Q);
      bands_processed++;
    }
  }
  if (bands_processed == 24) {
    //Apply new preset to filters once preset is updated.
    update_Filter();
    bands_processed = 0;
  }

}

//FREQUENCY BASED AUDIO VISUALIZER
void assignBands() {
  // Check on fft interval
  if (fft.available()) {
    // Iterate through bands
    for (int i = 0; i < n_Bands; i++) {
      // Assign band amplitude while rounding out noise as well as roughly scaling to full scale (1.00)
      bandAmplitude[i] = 1.1 * 8 * (floor(distortionFactor[i] * (fft.read(bands[i] + 1, bands[i + 1]) * sensitivity)) / sensitivity);
    }
    // Delay code prevents clocking overload
    delay(50);
    // For sake of clock cycle, only update neopixels once new information is available
    updatePixelsFFT();
    neopixel.show();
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
    brightness = fmin(1.0, fmax(0.0, 1 + log10(bandAmplitude[i] * 13)));  //Log makes it look nice!
    // Assign previous color band to blend
    if (i > 0) {
      blend[0] = colors[0][i - 1];
      blend[1] = colors[1][i - 1];
      blend[2] = colors[2][i - 1];
    }
    //Serial.println(brightness_tuned);
    // Iterate through the 15 pixels representing each band
    for (int j = 0; j < bandSize; j++) {
      // Peaking check, lights up whole meter red
      if (bandAmplitude[i] >= 1) {
        for (int a = 0; a < 8; a++) {
          neopixel.setPixelColor((bandSize * a) + j, 255, 0, 0);
        }
      } else {
        // Color the band, if brightness = 0, the band is off.
        // Blend in a 3:1 ratio, the new color should be achieved by roughly the 3rd / 4th pixel
        blend[0] = (colors[0][i] + 3 * blend[0]) / 4;
        blend[1] = (colors[1][i] + 3 * blend[1]) / 4;
        blend[2] = (colors[2][i] + 3 * blend[2]) / 4;
        neopixel.setPixelColor((bandSize * i) + j, (int)(brightness * blend[0]), (int)(brightness * blend[1]), (int)(brightness * blend[2]));
      }
    }
  }
}

//DBFS BASED VISUALIZER

/* 
Each band has a DBFS span
As we have 8 bands, a span of 6db makes logical sense (-48dbfs floor)
Hence each pixel represents 6/bandSize dbfs
*/

void assignMeter() {
  if (peak_L.available() && peak_R.available()) {
    float rawVal_L = peak_L.read();
    float rawVal_R = peak_R.read();
    float dbfs;
    if (rawVal_L > 0.0 || rawVal_R > 0.0) {
      // Pick to strongest peak
      dbfs = 20.0 * log10(max(rawVal_L, rawVal_R));
    } else {
      // Define a floor value for absolute silence
      dbfs = -48.0;
    }
    //Serial.print(" | Peak (dBFS): ");
    //Serial.println(dbfs);
    //Delay code prevents clocking overload
    delay(25);
    updatePixelsDBFS(dbfs);
    neopixel.show();
  }
}

void updatePixelsDBFS(float dbfs) {
  float span = dbfs + 48.0;
  ;                            // Represents distance from floor for DBFS reading
  float bandBrightness = 0.0;  // Represents db span of each band (0-6db)
  for (int i = 0; i < n_Bands; i++) {
    bandBrightness = fmax(0.0, (span) - (i * 6));
    if (i > 0) {  // Assign previous color band to blend
      blend[0] = colors[0][i - 1];
      blend[1] = colors[1][i - 1];
      blend[2] = colors[2][i - 1];
    }
    for (int j = 0; j < bandSize; j++) {
      brightness = fmin(1.0, fmax(0.0, bandBrightness - (float)(6 * j) / bandSize));  // If bandBrightness is < 6db, a pixel will be dimmed
      // Peaking check, lights up whole meter red
      if (dbfs >= 0) {
        for (int a = 0; a < 8; a++) {
          neopixel.setPixelColor((bandSize * a) + j, 255, 0, 0);
        }
      }
      // Assign Colors if not peaking
      else {
        blend[0] = (colors[0][i] + 3 * blend[0]) / 4;
        blend[1] = (colors[1][i] + 3 * blend[1]) / 4;
        blend[2] = (colors[2][i] + 3 * blend[2]) / 4;
        neopixel.setPixelColor((bandSize * i) + j, (int)(brightness * blend[0]), (int)(brightness * blend[1]), (int)(brightness * blend[2]));
      }
    }
  }
}

//APPLY FILTER PRESET
void update_Filter() {
  for (int i = 0; i < 6; i++) {
    for (int j = 0; j < 4; j++) {
      short band = j * i;
      setPeakingEQ(*FilterBanks_L[i], j, filter_bands[band], Presets[curr_Preset].G(band), Presets[i].Q(band));
      setPeakingEQ(*FilterBanks_R[i], j, filter_bands[band], Presets[curr_Preset].G(band), Presets[i].Q(band));
    }
  }
}

// Packs the float into a 16-bit integer (2 bytes)
uint16_t floatTo2Bytes(float val) {
    if (val < -10.0f) val = -10.0f;
    if (val > 10.0f) val = 10.0f;
    return (uint16_t)roundf((val * 100.0f) + 1000.0f);
}

// Unpacks the 16-bit integer back to a float
float bytesToFloat(uint16_t packed_val) {
    return ((float)packed_val - 1000.0f) / 100.0f;
}
