// Copyright (c) 2026 Andrew Groot
//
// Adapted from https://github.com/oamodular/uncertainty/blob/main/software/stable/uncertainty/uncertainty.ino
// Original license: https://github.com/oamodular/uncertainty/blob/main/LICENSE.md
// License for this code: https://creativecommons.org/licenses/by-sa/4.0/

#include <Arduino.h>
#include <vector>
#include <math.h>
#include "hardware/gpio.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/adc.h"

using namespace std;

// number of output gates
#define NUM_GATES 8
#define MICROSECONDS_IN_SECOND 1000000.0
#define TARGET_SAMPLE_RATE 40000
#define TIMER_INTERVAL ((int)(MICROSECONDS_IN_SECOND/TARGET_SAMPLE_RATE))
#define SAMPLE_RATE (MICROSECONDS_IN_SECOND/TIMER_INTERVAL)

// ADC input pin
int inputPin = 26;
// hold pins for gates
int gatePins[] = {27,28,29,0,3,4,2,1};

double debugVal = -50;

template <size_t SIZE>
class RingBuffer {
private:
  double _data[SIZE];
  size_t _start = 0;
  size_t _size = 0;

public:
  RingBuffer() {}

  double operator[](int index) const {
    return _data[(_start + index) % SIZE];
  }

  void put(const double& value) {
    if (_size < SIZE) {
      _data[(_start + _size) % SIZE] = value;
      _size += 1;
    }
    else {
      _data[_start] = value;
      _start = (_start + 1) % SIZE;
    }
  }

  double last() const {
    return this->operator[](_size - 1);
  }

  double last(const int i) const {
    return this->operator[](_size - i - 1);
  }

  double average() const {
    double sum = 0.0;
    for (int i=0; i<_size; i++) {
      sum += this->operator[](i);
    }
    return sum / _size;
  }

  int pos_count(const double epsilon, const int sampleCount) const {
    int count = 0;
    for (int i=max(0, _size - sampleCount); i<_size; i++) {
      if (this->operator[](i) > epsilon) {
        count++;
      }
    }
    return count;
  }

  int neg_count(double epsilon, const int sampleCount) const {
    int count = 0;
    for (int i=max(0, _size - sampleCount); i<_size; i++) {
      if (this->operator[](i) < -epsilon) {
        count++;
      }
    }
    return count;
  }

  size_t size() const {
    return _size;
  }

  bool is_full() const {
    return _size == SIZE;
  }

  void clear() {
    _size = 0;
  }
};

// Using FIR filters for both smoothing and derivative calculations
// See filter_design.m for more details
template<size_t SIZE>
class FIRFilter {
private:
  double* _coefficients;

public:
  FIRFilter(const double coef[SIZE]) {
    _coefficients = new double[SIZE];
    for (int i=0; i<SIZE; i++) {
      _coefficients[i] = coef[i];
    }
  }

  template <size_t S>
  double process(const RingBuffer<S>& signal) {
    static_assert(S >= SIZE, "Invalid buffer size.");
    double value = 0.0;
    for (int i=0; i<SIZE; i++) {
      value += _coefficients[i] * signal.last(i);
    }
    return value;
  }
};

#define FILTER_SIZE_LOW 41

FIRFilter<FILTER_SIZE_LOW> f0_low((double[FILTER_SIZE_LOW]) {
  0.00011268644, 0.00024582235, 0.0005152278, 0.0010375414, 0.0020074271, 0.0037316625, 0.0066648927, 0.011437002, 0.018856428, 0.029869977, 0.045460956, 0.066476856, 0.093396498, 0.12607209, 0.16350668, 0.20374187, 0.24392331, 0.28057859, 0.31008729, 0.32926202, 0.33591356, 0.32926202, 0.31008729, 0.28057859, 0.24392331, 0.20374187, 0.16350668, 0.12607209, 0.093396498, 0.066476856, 0.045460956,0.029869977, 0.018856428, 0.011437002, 0.0066648927, 0.0037316625, 0.0020074271, 0.0010375414, 0.0005152278, 0.00024582235, 0.00011268644
});
FIRFilter<FILTER_SIZE_LOW> f1_low((double[FILTER_SIZE_LOW]) {
  0.00063745086, 0.0013210523, 0.002623112, 0.0049888378, 0.009084579, 0.015832105, 0.026391631, 0.042053348, 0.064000845, 0.092933567, 0.12858302, 0.16922247, 0.21133217, 0.24961002, 0.27748007, 0.28813455, 0.27596775, 0.23807885, 0.17541188, 0.093129373, -0, -0.093129373, -0.17541188, -0.23807885, -0.27596775, -0.28813455, -0.27748007, -0.24961002, -0.21133217, -0.16922247, -0.12858302, -0.092933567, -0.064000845, -0.042053348, -0.026391631, -0.015832105, -0.009084579, -0.0049888378, -0.002623112, -0.0013210523, -0.00063745086
});
FIRFilter<FILTER_SIZE_LOW> f2_low((double[FILTER_SIZE_LOW]) {
  0.0019517887, 0.0038149646, 0.0071154167, 0.012651418, 0.021418134, 0.034471662, 0.052640394,0.076068444, 0.10364211, 0.13244513, 0.15748155, 0.17194453, 0.16823837, 0.13975265, 0.083072647, 0,-0.10139713, -0.20735016, -0.30076904, -0.36499149, -0.38788001, -0.36499149, -0.30076904, -0.20735016, -0.10139713, 0, 0.083072647, 0.13975265, 0.16823837, 0.17194453, 0.15748155, 0.13244513, 0.10364211, 0.076068444, 0.052640394, 0.034471662, 0.021418134, 0.012651418, 0.0071154167, 0.0038149646, 0.0019517887
});

#define FILTER_SIZE_HIGH 11

FIRFilter<FILTER_SIZE_HIGH> f0_high((double[FILTER_SIZE_HIGH]) {
  0.00022537284, 0.0040148534, 0.037712848, 0.18679296, 0.48784651, 0.67182698, 0.48784651, 0.18679296, 0.037712848, 0.0040148534, 0.00022537284
});
FIRFilter<FILTER_SIZE_HIGH> f1_high((double[FILTER_SIZE_HIGH]) {
  0.0012749092, 0.018169265, 0.12800244, 0.42266683, 0.55193874, -0, -0.55193874, -0.42266683, -0.12800244, -0.018169265, -0.0012749092
});
FIRFilter<FILTER_SIZE_HIGH> f2_high((double[FILTER_SIZE_HIGH]) {
  0.0039348766, 0.042865198, 0.20730314, 0.33648781, -0.20275039, -0.77568129, -0.20275039, 0.33648781, 0.20730314, 0.042865198,0.0039348766
});

// samples of raw input
RingBuffer<FILTER_SIZE_LOW> filterSamples;

// used to determine when a cycle has completed
bool hasBeenNegative = false;
uint32_t lastTimeDiff = 0;
uint32_t lastNegToPosZeroCrossing = 0;

// min/max number of samples to use for stability calculations
#define STABILITY_MIN 1
#define STABILITY_MAX 150
#define STABILITY_FREQUENCY_LOW 0.01
#define STABILITY_FREQUENCY_HIGH 200.0
// for filter transitions (frequency to switch for low to high or high to low)
// by transitioning up and down at different frequencies we prevent instability at the transition point
// there is a noticeable click however, especially when transistioning down, but other methods didn't fare any better and had other downsides
// these frequencies were chosen under the assumption that the module is generally being used at audio ratio or sub-audio rate, but not both
// so the click might happen when changing "modes" but then not again for that use
#define FILTER_TRANSITION_UP 400.0
#define FILTER_TRANSITION_DOWN 10.0
// slope cutoff for frequency cycle detection
#define FREQUENCY_EPSILON 0.1
// cutoff magnitude for positive or negative
#define COMPARISON_EPSILON 0.01

RingBuffer<STABILITY_MAX> d0;
RingBuffer<STABILITY_MAX> d1;
RingBuffer<STABILITY_MAX> d2;
int d0_state = 0;
int d1_state = 0;
int d2_state = 0;

int stabilityThreshold = STABILITY_MIN;
double estimatedFrequency = STABILITY_FREQUENCY_HIGH;
bool useHighFilter = false;

static double to_double(uint32_t value) {
  double center = 1 << 11;
  return (value - center) / center;
}

// only detect pos/neg when all samples agree (fully stable)
// only switch it off once none of the samples match the current state
static int update_state(const RingBuffer<STABILITY_MAX>& buffer, const int state, const double epsilon, const int stabilityCount) {
  // get the positive/negative counts of the last `stabilityCount` samples
  int posCount = buffer.pos_count(epsilon, stabilityCount);
  int negCount = buffer.neg_count(epsilon, stabilityCount);

  double downPercentage = 0.25;
  double upPercentage = 1.0 - downPercentage;
  int stabilityDown = stabilityCount * downPercentage;
  int stabilityUp = max(1, stabilityCount * upPercentage);

  if (posCount >= stabilityUp) {
    return 1;
  }
  if (negCount >= stabilityUp) {
    return -1;
  }
  if (state == 1 && posCount <= stabilityDown) {
    return 0;
  }
  if (state == -1 && negCount <= stabilityDown) {
    return 0;
  }

  // have a mix of states, keep it as it is
  return state;
}

inline double inverse_lerp(double a, double b, double value) {
  return min(1.0, max(0.0, (value - a) / (b - a) ) );
}

void core1_entry() {
  if (useHighFilter) {
    d2.put(f2_high.process(filterSamples));
  }
  else {
    d2.put(f2_low.process(filterSamples));
  }

  d2_state = update_state(d2, d2_state, COMPARISON_EPSILON/100.0, stabilityThreshold);

  bool equal = (d1_state != 0 && d2_state == d1_state);
  bool notEqual = (d1_state != 0 && d2_state != 0 && d2_state != d1_state);

  gpio_put(gatePins[4], d2_state == 1);
  gpio_put(gatePins[5], d2_state == -1);
  // In initial versions, the final two outputs corresponded to the third derivative of the signal,
  // but the filter for this was particularly inaccurate, often just tracking the
  // first derivative signal.
  //
  // Using comparisons of the first and second derivatives instead often yields much more
  // interesting outputs, both at slow rates (e.g. for rhythms) and at audio-rate.
  gpio_put(gatePins[6], equal);
  gpio_put(gatePins[7], notEqual);
}

static bool audioHandler(struct repeating_timer *t) {
  uint32_t time = micros();
  double sample = to_double(adc_read());

  filterSamples.put(sample);

  // run half of the filters on the other core
  multicore_reset_core1();
  multicore_launch_core1(core1_entry);

  if (useHighFilter) {
    d0.put(f0_high.process(filterSamples));
    d1.put(f1_high.process(filterSamples));
  }
  else {
    d0.put(f0_low.process(filterSamples));
    d1.put(f1_low.process(filterSamples));
  }

  debugVal = d1.last();

  // perform comparisons
  d0_state = update_state(d0, d0_state, COMPARISON_EPSILON, stabilityThreshold);
  d1_state = update_state(d1, d1_state, COMPARISON_EPSILON/20.0, stabilityThreshold);

  // output
  gpio_put(gatePins[0], d0_state == 1);
  gpio_put(gatePins[1], d0_state == -1);
  gpio_put(gatePins[2], d1_state == 1);
  gpio_put(gatePins[3], d1_state == -1);

  // update frequency estimate
  //
  // using 1st derivative going from negative to positive as a sign that a cycle of some sort has completed
  // using derivative ensures that we're not susceptible to any DC offset
  // this should give a decent estimate of the highest frequency component that is large enough to not be smoothed out
  double lastSlope = d1.last();
  if (lastSlope > FREQUENCY_EPSILON && hasBeenNegative) {
    // assume time elapsed is one full period of the highest frequency component
    lastTimeDiff = time - lastNegToPosZeroCrossing;
    lastNegToPosZeroCrossing = time;
    estimatedFrequency = MICROSECONDS_IN_SECOND / lastTimeDiff;
    hasBeenNegative = false;
  }
  else {
    if (lastSlope < -FREQUENCY_EPSILON) {
      hasBeenNegative = true;
    }
    uint32_t timeDiff = time - lastNegToPosZeroCrossing;
    if (timeDiff > lastTimeDiff) {
      // it's been too long, update estimated frequency anyway
      estimatedFrequency = MICROSECONDS_IN_SECOND / timeDiff;
    }
  }

  // schmitt trigger of sorts to transistion between filters
  useHighFilter = useHighFilter ? (estimatedFrequency > FILTER_TRANSITION_DOWN) : (estimatedFrequency > FILTER_TRANSITION_UP);

  double frequencyFactor = 1.0 - inverse_lerp(STABILITY_FREQUENCY_LOW, STABILITY_FREQUENCY_HIGH, estimatedFrequency);
  double lerpFactor = frequencyFactor * frequencyFactor; // quadra
  lerpFactor *= lerpFactor; // quartic curve
  stabilityThreshold = lerp(STABILITY_MIN, STABILITY_MAX, lerpFactor);

  return true;
}

struct repeating_timer _timer_;

void setup() {
  // 2x overclock for MAX POWER
  set_sys_clock_khz(250000, true);

  // initialize ADC
  adc_init();
  adc_gpio_init(inputPin);
  adc_select_input(0);
  gpio_set_pulls(inputPin, false, false);

  // initialize gate out pins
  for (int i=0; i<NUM_GATES; i++) {
    int pin = gatePins[i];
    gpio_init(pin);
    gpio_set_dir(pin, GPIO_OUT);
  }

  // audio callback
  add_repeating_timer_us(-TIMER_INTERVAL, audioHandler, NULL, &_timer_);

  // init serial debugging
  Serial.begin(9600);
}

void loop() {
  Serial.println(debugVal, 6);
  delay(1);
}
