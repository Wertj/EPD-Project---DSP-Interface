#include <Audio.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <SerialFlash.h>

// GUItool: begin automatically generated code 
AudioInputUSB            usb1;           //xy=249,582
AudioFilterBiquad        eq_R2;          //xy=528,766
AudioFilterBiquad        eq_L1;          //xy=531,437
AudioAnalyzePeak         peak_L;         //xy=532,254
AudioAmplifier           amp2;           //xy=532,346
AudioAnalyzePeak         peak_R;         //xy=532,388
AudioFilterBiquad        eq_R1;          //xy=531,727
AudioAmplifier           amp1;           //xy=533,297
AudioFilterBiquad        eq_L2;          //xy=533,478
AudioFilterBiquad        eq_R3;          //xy=532,801
AudioFilterBiquad        eq_L6;          //xy=534,643
AudioFilterBiquad        eq_R6;          //xy=533,918
AudioFilterBiquad        eq_L4;          //xy=535,562
AudioFilterBiquad        eq_R4;          //xy=535,838
AudioFilterBiquad        eq_L5;          //xy=536,603
AudioFilterBiquad        eq_L3;          //xy=537,520
AudioFilterBiquad        eq_R5;          //xy=536,875
AudioMixer4              mixer1;         //xy=681,322
AudioOutputUSB           usb2;           //xy=752,799
AudioAnalyzeFFT1024      fft;            //xy=876,323
AudioAmplifier           ampL;
AudioAmplifier           ampR;
AudioOutputI2S2          pcm5102;
AudioConnection          patchCord1(usb1, 0, amp1, 0);
AudioConnection          patchCord2(usb1, 0, peak_L, 0);
AudioConnection          patchCord3(usb1, 0, eq_L1, 0);
AudioConnection          patchCord4(usb1, 1, amp2, 0);
AudioConnection          patchCord5(usb1, 1, peak_R, 0);
AudioConnection          patchCord6(usb1, 1, eq_R1, 0);
AudioConnection          patchCord7(eq_R2, eq_R3);
AudioConnection          patchCord8(eq_L1, eq_L2);
AudioConnection          patchCord9(amp2, 0, mixer1, 3);
AudioConnection          patchCord10(eq_R1, eq_R2);
AudioConnection          patchCord11(amp1, 0, mixer1, 0);
AudioConnection          patchCord12(eq_L2, eq_L3);
AudioConnection          patchCord13(eq_R3, eq_R4);
AudioConnection          patchCord14(eq_L6, 0, usb2, 0);
AudioConnection          patchCord15(eq_R6, 0, usb2, 1);
AudioConnection          patchCord16(eq_L4, eq_L5);
AudioConnection          patchCord17(eq_R4, eq_R5);
AudioConnection          patchCord18(eq_L5, eq_L6);
AudioConnection          patchCord19(eq_L3, eq_L4);
AudioConnection          patchCord20(eq_R5, eq_R6);
AudioConnection          patchCord21(mixer1, fft);
AudioConnection          patchCord22(eq_L6, 0, ampL, 0);
AudioConnection          patchCord23(eq_R6, 1, ampR, 0);
AudioConnection          patchCord24(ampL, 0, pcm5102, 0);
AudioConnection          patchCord25(ampR, 1, pcm5102, 1);

AudioControlSGTL5000     sgtl5000_1;     //xy=626,183
// GUItool: end automatically generated code

//Audio Filter Pointers!
AudioFilterBiquad *FilterBanks_L[6] = {&eq_L1, &eq_L2, &eq_L3, &eq_L4, &eq_L5, &eq_L6};
AudioFilterBiquad *FilterBanks_R[6] = {&eq_R1, &eq_R2, &eq_R3, &eq_R4, &eq_R5, &eq_R6};

//Fixed Frequency Bands (I could change this but I don't wanna...
float filter_bands[] = 
{25.0, 40.0, 50.0, 68.0, 90.0, 128.0, 160.0, 200.0, 
260.0, 350.0, 450.0, 600.0, 780.0, 1000.0, 1300.0, 1750.0, 
2300.0, 3000.0, 4000.0, 5200.0, 6800.0, 9000.0, 13000.0, 17000.0};

//From Robert Bristow-Johnson (RBJ) Audio EQ Cookbook, This just adds a bell curve profile to the biquad filters
void setPeakingEQ(AudioFilterBiquad& filter, uint32_t stage, float frequency, float dBgain, float Q) {
  double coeff[5];

  double w0 = frequency * (2.0 * 3.14159265358979323846 / AUDIO_SAMPLE_RATE_EXACT);
  double sinW0 = sin(w0);
  double cosW0 = cos(w0);
  
  double A = pow(10.0, dBgain / 40.0);
  double alpha = sinW0 / (2.0 * Q);
  
  // RBJ Peaking EQ Formulas
  double b0 = 1.0 + alpha * A;
  double b1 = -2.0 * cosW0;
  double b2 = 1.0 - alpha * A;
  double a0 = 1.0 + alpha / A;
  double a1 = -2.0 * cosW0;
  double a2 = 1.0 - alpha / A;
  
  // Normalize by dividing by a0 and scale to Teensy's architecture
  coeff[0] = b0 / a0;
  coeff[1] = b1 / a0;
  coeff[2] = b2 / a0;
  coeff[3] = a1 / a0;
  coeff[4] = a2 / a0;
  
  // Pass coefficients directly to the designated stage (0 to 3) of the filter object
  filter.setCoefficients(stage, coeff);
}

// Filter Preset Object
class Filter_Preset 
{
  private : // 24 Bands of Q and Gain
    float gain[24] = {0.0};
    float q[24] = {0.0};
  public :
    //Constructor is useless because the values are already normaled. 
    Filter_Preset() {
    }
    void update (short band, float gain, float q) {
      this->gain[band] = gain;
      this->q[band] = q;
    }
    float G(short band) {
      return gain[band];
    }
    float Q(short band) {
      return q[band];
    }
};
