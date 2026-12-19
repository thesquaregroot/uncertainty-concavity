# uncertainty-concavity

A signal derivative comparator for the Eurorack module
[Uncertainty](https://oamodular.org/products/uncertainty) by
[Olivia Artz Modular](https://github.com/oamodular).

An audio demo showing some of the rhythms/sounds produced by this firmware can
be found
[here](https://soundcloud.com/thesquaregroot/concavity-firmware-sound-demo).

## About this firmware

This firmware calculates (approximations of) the following from the input
signal:

* Value (the signal itself, or "0th" derivative)
* Slope (rate of change, or first derivative)
* Concavity (rate of slope change, or second derivative)

The outputs correspond to:

1. Positive value
2. Negative value
3. Positive slope, increasing value
4. Negative slope, decreasing value
5. Positive concavity (convex), increasing slope
6. Negative concavity (concave), decreasing slope
7. Slope and concavity have same sign (not 0)
8. Slope and concavity have opposite sign (neither 0)

Whenever these conditions are met, the corresponding output will go high.  When
the condition is no longer met, the output will go low.  A value that is either
zero or indeterminate is ignored.  For example, an input signal that is a
constant 0V, or extremely noisy/high-frequency, may result in most or all of
the outputs staying low.

The pairs of outputs corresponding to the same comparison signal (1/2, 3/4,
5/6, and 7/8) will never be "on" at the same time, and will often appear as
logical negations of one another.  As a result, each of these pairs will
generally sound similar, and could be good candidates to use as a
pseudo-stereo pair.  With simple signals (e.g. sine or triangle waves),
outputs 1-6 will generally appear similar and have the same frequency has the
input.  Outputs 7-8, however, will generally present with a frequency
multiplication or ring modulation effect, and may be more harmonically rich.
This makes sense as the equal/not-equal operations are logically equivalent to
XNOR and XOR.  For pure sine inputs, this should theoretically be an exact
doubling, due to the derivatives alternating between sine and cosine and the
double-angle formula from trigonometry (given that the XOR acts as a
multiplication).

## Expected Range of Operation

Because derivative calculations inherently amplify noise, this firmware uses
digital filters to smooth the data and perform the derivative calculations.
This inherently produces phase shift and input lag, which is most noticeable on
audio-rate signals.  As a result, the description above is mostly applicable for
LFO-rate signals.  However, ignoring phase-shift/lag, my testing suggests a
fairly stable output is generally possible up to about 1.5 kHz, after which the
results become increasingly wave-shape-dependent, though often up to about 3 kHz
is okay.

I also did my best to ensure that slower LFOs also produce stable output, but
there may be a point, below around 0.1 Hz, or 10 seconds per cycle, where the
derivative values become too small, and the bottom six outputs will either
stop responding to the signal, or produce unexpected results.

On the flip side, the concavity/second-derivative outputs generally seem to
track whether the signal is positive or negative for lower frequencies.  For
sine inputs centered around 0V, this actually works nicely, but for more complex
signals, they actually get more accurate at low-to-mid audio rates.

It is additionally worth noting that Uncertainty's input only responds to signal
values from -5V to +5V.  Whenever the input signal goes below -5V or above +5V,
the signal will clip internally, generally resulting in altered gate length at
the derivative outputs.  Depending on the input signal's frequency, this can be
used for to achieve a pulse-width modulation effect, but otherwise may not be
desired.  In that case, be prepared to offset and/or attenuate your input signal
to put it within the -5V to +5V range.

## Use Cases

### Joystick Movement Gates

The first derivative outputs are especially useful with a joystick.  For
example, patch the Y output of the joystick into the input of Uncertainty. When
you move the joystick up, the output 3 will go high since the signal is
increasing.  Stop moving and output 3 will go low.  Start moving it downward and
output 4 will go high as the signal is decreasing.  These outputs can be used in
addition to the first two outputs which will go high when output is positive or
negative.

At typical joystick movement rates, outputs 5 and 6 will simply be the reverse
of outputs 1 and 2, rather than truly tracking the second derivative.  But this
provides a simplified interpretation of outputs 7 and 8.  When the input is
positive, the outputs 3 and 8 will generally be in sync; the same with 4 and 7.
When the input is negative, this changes to outputs 3 and 7 being synced along with 4
and 8.  Depending on how intentionally or unintentionally this is employed, this
could be used for unexpected changes in rhythm, or as a controlled transition
mechanism.

### Comparator With Extras

Since the top two outputs are essentially just comparing the input signal
against 0V, an external offset can be used to move the signal up or down,
adjusting the effective comparator threshold.  The first output will act like a
standard comparator, going high when the value is above the threshold.  The
second output will go high when the value is below the threshold.  Just keep in
mind that a positive signal offset would be like having a negative threshold
value, and vice versa.

The derivative outputs shouldn't (but may) be affected by the offset (especially
if it's changing), but you will continue to get these outputs even
for an offset signal, as long as it remains in the -5V to +5V range.  In this
way, an audio-rate signal mixed with a changing offset (i.e. an LFO) can be used
to achieve a pulse-width modulation (PWM) effect, in at least the first two
outputs.

### Sine to Quadrature Square Waves

With a pure sine wave input, the first four outputs will generate square waves
at the input signal's frequency, each 90 degrees out of phase from two others.
This is because the successive derivatives of sine are: cosine, negative sine,
and negative cosine.

At LFO rates, these could be used to generate rhythms (especially in conjunction
with the faster bottom two outputs), while at audio rates they could be used as
the start of a mono-to-stereo, or even mono-to-quadraphonic, effect.

### Crunchy Distortion / Aliasing Noise Effect

As previously mentioned, audio-rate inputs will increasingly result in phase
shifted and delayed outputs, all pulse-like representations of some aspect of
the signal.  The fact that uncertainty only outputs pulse wave, along with the various
sources of noise and aliasing inherent in the module/firmware design, means that
as the prominent frequencies of the input signal increase, additional inharmonic
frequencies will be introduced and amplified.  This resulting in everything from
subtle metallic qualities to radio-transmission effects to crunchy distortion.

## Installing

If you want to install this firmware as-is, you can download the .uf2 file (see
"Releases") and follow the instructions
[here](https://github.com/oamodular/uncertainty?tab=readme-ov-file#how-to-reinstall-the-default-firmware).

If you would like to modify the code and run it, you can do so using the Arduino
IDE, following the instructions
[here](https://wiki.seeedstudio.com/XIAO-RP2040-with-Arduino/).

