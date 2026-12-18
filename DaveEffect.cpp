#include <algorithm>
#include <stdio.h>
#include <string.h>
#include "daisy_seed.h"
#include "daisysp.h"
#include "dev/oled_ssd130x.h"
#include "encoder.h"
#include "max7219.h"
// #include "granular.h"


using namespace daisy;
using namespace daisysp;
using MyOledDisplay = OledDisplay<SSD130xI2c128x64Driver>;

using Shape = decltype(Oscillator::WAVE_LAST);

// For cycling the waveform we need to increment the enum
// non-member addition operator
constexpr Shape operator+(const Shape& s, int i)
{
    int ss = static_cast<int>(s);
    ss = (ss + i) % 5; // only SIN, TRI, SAW, RAMP, SQUARE
    return static_cast<Shape>(ss);
}

// non-member combined addition operator
constexpr Shape operator+=(Shape& s, int i)
{
    s = s + i;
    return s;
}

// non-member postincrement operator
constexpr Shape operator++(Shape& s, int)
{
    Shape t = s;
    s += 1;
    return t;
}

// non-member preincrement operator
constexpr Shape operator++(Shape& s)
{
    s += 1;
    return s;
}

const char* WvName(Shape waveform)
{
    switch (waveform)
    {
        case Oscillator::WAVE_SIN: return "SIN"; break;
        case Oscillator::WAVE_TRI: return "TRI"; break;
        case Oscillator::WAVE_SAW: return "SAW"; break;
        case Oscillator::WAVE_RAMP: return "UP"; break;
        case Oscillator::WAVE_SQUARE: return "SQ"; break;
        default: return "???";
    }
}

static_assert(Oscillator::WAVE_SIN + 1 == Oscillator::WAVE_TRI);
static_assert(Oscillator::WAVE_TRI + 1 == Oscillator::WAVE_SAW);
static_assert(Oscillator::WAVE_SAW + 1 == Oscillator::WAVE_RAMP);
static_assert(Oscillator::WAVE_RAMP + 1 == Oscillator::WAVE_SQUARE);
static_assert(Oscillator::WAVE_SQUARE + 1 == Oscillator::WAVE_SIN);

DaisySeed     hw;
CpuLoadMeter  cpulm;
MyOledDisplay display;
Max7219       led_display;
Encoder       enc1, enc2, enc3, enc4;
Switch        buttons[7];
size_t        audioBlockSize  = 4;

// button and encoder pins (daisy pin numbers)
const int8_t BUTTONPINS[7] = {21, 20, 19, 18, 17, 16, 15};
const int8_t ENCODER1_SW   = 4;
const int8_t ENCODER1_A    = 5;
const int8_t ENCODER1_B    = 6;
const int8_t ENCODER2_SW   = 7;
const int8_t ENCODER2_A    = 8;
const int8_t ENCODER2_B    = 9;
const int8_t ENCODER3_SW   = 10;
const int8_t ENCODER3_A    = 11;
const int8_t ENCODER3_B    = 12;
const int8_t ENCODER4_SW   = 26;
const int8_t ENCODER4_A    = 25;
const int8_t ENCODER4_B    = 24;
const int8_t OLED_SCL      = 13;
const int8_t OLED_SDA      = 14;

const float  NEAR_ZERO                 = 1.0e-6;
// const float  NEAR_ONE                  = 1.0f - NEAR_ZERO;
const float  NEAR_ONE                  = 1.0f;
const size_t DELAY_MAX                 = 24000;  // 1000 ms
const int    MAX_GRAINS                = 8;
const int    GRAIN_SIZE_MAX            = 12000;  // 250  ms
const int    GRAIN_SIZE_MIN            = 240;    // 5    ms
const size_t GLITCH_BUFFER_MAX         = 4800;   // 100  ms
const int    GRAIN_BUFFER_SIZE         = 48000;  // 1000 ms
const float  GRAIN_REVERSE_PROBABILITY = 0.2f;   // 20% play backward

OnePole                             lpfilter;
Oscillator                          lfo;
DelayLine<float, GLITCH_BUFFER_MAX> glitchBuffer; // 100ms max buffer at 48kHz
DelayLine<float, DELAY_MAX>         delay;        // 500ms max delay  at 48kHz

struct Grain
{
    int startPos;
    int playPos;
    int size;
    float playPos_frac; // fractional part, for rate interpolation
    float rate;
    bool active;
};

using Envelope = float (*)(const Grain&);

Grain  grains[MAX_GRAINS];
float  recordBuffer[GRAIN_BUFFER_SIZE] = {0.0f};
size_t recordHead                      = 0;
int8_t advancedGrains                  = 0;

uint32_t state = rand();
uint32_t xorshift32(uint32_t &state)
{
    // state ^= state << 13;
    // state ^= state >> 17;
    // state ^= state << 5;
    state = rand();
    return state;
}

float HannEnvelope(const Grain &g)
{
    float pos;
    if (g.rate >= 0)
        pos = static_cast<float>(g.playPos - g.startPos) / g.size;
    else
        pos = static_cast<float>(g.startPos + g.size - g.playPos) / g.size;
    pos = fclamp(pos, 0.0f, 1.0f);
    return 0.5f * (1.0f - cosf(2.0f * M_PI * pos));
}

float TriEnvelope(const Grain &g)
{
    float pos;
    if (g.rate >= 0)
        pos = static_cast<float>(g.playPos - g.startPos) / g.size;
    else
        pos = static_cast<float>(g.startPos + g.size - g.playPos) / g.size;
    pos = fclamp(pos, 0.0f, 1.0f);
    return 1.0f - fabsf(2.0f * pos - 1.0f);
}

float SmoothEnvelope(const Grain &g)
{
    float pos;
    if (g.rate >= 0)
        pos = static_cast<float>(g.playPos - g.startPos) / g.size;
    else
        pos = static_cast<float>(g.startPos + g.size - g.playPos) / g.size;
    pos = fclamp(pos, 0.0f, 1.0f);
    return pos * pos * (3.0f - 2.0f * pos); // smoothstep
}

float PseudoHann(const Grain &g)
{
    float pos;
    if (g.rate >= 0)
        pos = static_cast<float>(g.playPos - g.startPos) / g.size;
    else
        pos = static_cast<float>(g.startPos + g.size - g.playPos) / g.size;
    pos = fclamp(pos, 0.0f, 1.0f);
    if (pos < 0.5f)
        return 2.0f * pos;
    else
        return 2.0f * (1.0f - pos);
}

Envelope env = TriEnvelope;

// float dryWet          = 1.0f;    // 75% wet
float dryWet          = 0.75f;    // 75% wet
float chainMix        = 0.5f;
float grainPosScatter    = 0.5f;     // 50% 
float grainRateScatter   = 0.5f;
// float grainPosScatterInc = 0.01f;    // 1%
float grainSize       = (GRAIN_SIZE_MAX - GRAIN_SIZE_MIN) / 2.0f; // midpoint
float grainSizeInc    = (GRAIN_SIZE_MAX - GRAIN_SIZE_MIN) / 100.0f; // 1%
float feedback        = 0.6f;     // 60% feedback
// float filterCutoff    = 2000.0f / hw.AudioSampleRate();
float filterCutoff    = 0.250f;   // [0, 0.497]
float delayTime       = 0.1f;     // 100ms default
float bufferSize      = 0.005f;   // in seconds
float wowFlutterDepth = 0.5f;     // 50% depth
float currentLfo      = 0.0f;     // [-1, 1]
float lfoFreq         = 0.5f;     // 0.5 Hz for wow and flutter
float waveformFloat   = 1.0f;     // SIN, TRI, SAW, UP, SQR
Shape currentWaveform = Oscillator::WAVE_TRI;
char  status[20];

// Button states
bool bypass = false;
bool wowFlutterOn = false;

Grain spawnGrain()
{
    Grain g;
    float r = static_cast<float>(xorshift32(state)) / UINT32_MAX;
    g.size = static_cast<int>(grainSize * (0.8f + r * 0.4f));
    g.size = fclamp(g.size, GRAIN_SIZE_MIN, GRAIN_SIZE_MAX);
    int scatterRange = static_cast<int>(grainPosScatter * GRAIN_BUFFER_SIZE);
    r = static_cast<float>(xorshift32(state)) / UINT32_MAX;
    g.startPos = (recordHead - scatterRange / 2 + static_cast<int>(r * scatterRange)
                 + GRAIN_BUFFER_SIZE) % GRAIN_BUFFER_SIZE;
    g.startPos = fclamp(g.startPos, 0.0f, GRAIN_BUFFER_SIZE - g.size);
    // g.startPos = 500;                
    g.playPos = g.startPos;
    g.playPos_frac = 0.0f;
    r = static_cast<float>(xorshift32(state)) / UINT32_MAX;
    g.rate = 0.75f + r * 0.5f; // rate in [0.75, 1.25]
    r = static_cast<float>(xorshift32(state)) / UINT32_MAX;
    g.rate *= (r < GRAIN_REVERSE_PROBABILITY) ? -1.0f : 1.0f;
    if (g.rate < 0)
    {
        g.playPos += g.size;
    }
    g.active = true;
    return g;
}

void advanceGrain(Grain &g)
{
    float ppf = g.playPos_frac;
    ppf += g.rate;
    if (ppf > NEAR_ONE)
    {
        g.playPos_frac = ppf - 1;
        g.playPos += 1;
    }
    else if (ppf < -1.0f * NEAR_ONE)
    {
        g.playPos_frac = ppf + 1;
        g.playPos -= 1;
    }
    else
    {
        g.playPos_frac = ppf;
    }
    if (g.playPos < g.startPos || g.playPos > g.startPos + g.size)
    {
        g = spawnGrain();
    }
}

float expressGrain(Grain &g)
{
    if (!g.active)
    {
        return 0;
    }
    else
    {
        int pp = g.playPos;
        float ppf = g.playPos_frac;
        int dir;
        if (fabsf(ppf) < NEAR_ZERO)
        {
            dir = 0;
        }
        else
        {    
            dir = (ppf < 0) ? -1 : 1;
        }
        float t = dir * ppf;
        float dry = (1.0f - t) * recordBuffer[pp] 
                    + t * recordBuffer[(pp + dir) % GRAIN_BUFFER_SIZE];
        // expressCount += 1;
        // if (expressCount > 9999) { expressCount = 0; }
        return dry * env(g);
    }
}

float ProcessGrains(Grain g[]) // The granulizer version
{
    float output = 0.0f;
    for (int i = 0; i < MAX_GRAINS; i++)
    {
        // output += 0.125f * expressGrain(g[i]);
        output += expressGrain(g[i]);
        advanceGrain(g[i]);
    }
    // sprintf(status, "%d", counter);
    return output;
}

float ProcessBuffer(float input);
float ProcessFilter(float input);
float ProcessDelay(float input);

// Encoder states: if button 6 held, second mode enabled
// Encoder 1: global d/w (feedback w/ button 6)
// Encoder 1 toggle: filter cutoff (delay time w/ button 6)
// Encoder 2: Grain scatter 
// Encoder 3: Grain size
// Encoder 4: LFO depth (encoder switch cycles LFO waveform)
// Encoder 4 w/ button 6: LFO rate

// bool enc1Mode = true; // true = dryWet/feedback, false = cutoff/delay

struct EncoderParam
{
    const char *label;
    float *value;
    int scale;
    float min;
    float max;
    float increment;
    void (*onChange)(float);
};

struct Page
{
    const char *name;
    EncoderParam params[4];
};

void lfoFreqCallback(float newFreq)
{
    lfo.SetFreq(newFreq);
}

void filterCutoffCallback(float newCutoff)
{
    lpfilter.SetFrequency(newCutoff / hw.AudioSampleRate());
}

void bufferSizeCallback(float newBufferSize)
{
    glitchBuffer.SetDelay(newBufferSize);
}

void delayTimeCallback(float newDelayTime)
{
    delay.SetDelay(newDelayTime);
}

void waveformCallback(float newWaveform)
{
    Shape newWave = static_cast<Shape>(newWaveform);
    lfo.SetWaveform(newWave);
}

Page pages[] = {
    { "D/W", {
        { "GLOB", &dryWet, 100, 0.0f, 1.0f, 0.01f, nullptr},
        { "CHMX", &chainMix, 100, 0.0f, 1.0f, 0.01f, nullptr},
        { "CUT" , &filterCutoff, 1, 100.0f, 18000.0f, 50.0f, filterCutoffCallback },
        { "FBK" , &feedback, 100, 0.0f, 1.5f, 0.01f, nullptr },
    }},
    { "LFO", {
        { "RATE", &lfoFreq, 1, 0.1f, 10.0f, 0.1f, lfoFreqCallback },
        { "DPTH", &wowFlutterDepth, 100, 0.0f, 1.0f, 0.01f, nullptr },
        { "WAVE", &waveformFloat, 1, 0.0f, 4.0f, 1.0f, waveformCallback },
        { "", nullptr, 0, 0.0f, 0.0f, 0.0f, nullptr },
    }},
    { "TIME", {
        { "BUF", &bufferSize, 1000, 0.001f, 0.025f, 0.001f, bufferSizeCallback },
        { "DLY", &delayTime, 1000, 0.01f, 0.5f, 0.025f, delayTimeCallback },
        // { "CHN", &currentWaveform, Oscillator::WAVE_SIN, 
            // Oscillator::WAVE_SQUARE, 1, currentWaveformCallback },
        { "", nullptr, 0, 0.0f, 0.0f, 0.0f, nullptr },
        { "", nullptr, 0, 0.0f, 0.0f, 0.0f, nullptr },
    }},
    { "GRAIN", {
        { "SIZE", &grainSize, 1, static_cast<float>(GRAIN_SIZE_MIN), 
            static_cast<float>(GRAIN_SIZE_MAX), 240.0f, nullptr },
        { "PSCT", &grainPosScatter, 100, 0.0f, 1.0f, 0.05f, nullptr },
        { "RSCT", &grainRateScatter, 100, 0.0f, 1.0f, 0.05f, nullptr },
        { "", nullptr, 0, 0.0f, 0.0f, 0.0f, nullptr },
    }}
};

int currentPage = 0;

using ProcessFn = float (*)(float);
ProcessFn chain[3] = {ProcessBuffer, ProcessFilter, ProcessDelay};

float ProcessBuffer(float input)
{
    static float modSize_max = GLITCH_BUFFER_MAX / hw.AudioSampleRate();
    static float readPos_max = GLITCH_BUFFER_MAX / hw.AudioSampleRate();
    float lfoVal = currentLfo;
    float mod = wowFlutterOn ? lfoVal * wowFlutterDepth : 0.0f;
    float modSize = bufferSize * (1.0f + mod);
    modSize = fclamp(modSize, 0.001f, modSize_max);
    
    float readPos = modSize + (mod * 0.5f * modSize);
    readPos = fclamp(readPos, 0.001f, readPos_max);

    float wet = glitchBuffer.Read(readPos * hw.AudioSampleRate());
    float fb = wet * feedback; // no clamp, let it run hot
    glitchBuffer.Write(input + fb);

    return wet;
}

float ProcessFilter(float input)
{
    return lpfilter.Process(input);
}

float ProcessDelay(float input)
{
    float lfoVal = currentLfo;
    float mod = wowFlutterOn ? lfoVal * wowFlutterDepth : 0.0f;
    float modTime = delayTime * (1.0f + mod);
    modTime = fclamp(modTime, 0.01f, 0.5f);

    float wet = delay.Read(modTime * hw.AudioSampleRate());
    float fb = wet * feedback;
    delay.Write(input + fb);

    return wet;
}

float ProcessAudio(float input)
{
    float sig = input;
    for (int i = 0; i < 3; i++)
    {
        sig = chain[i](sig);
    }
    sig = 0.5f * sig + 0.5f * ProcessGrains(grains);
    // sig = 1.0f * ProcessGrains(grains);
    return input * (1.0f - dryWet) + sig * dryWet;
    // return 0.5f;
}

const char* FnName(ProcessFn fn)
{
    if (fn == ProcessBuffer)
        return "BUF";
    if (fn == ProcessFilter)
        return "FLT";
    if (fn == ProcessDelay)
        return "DLY";
    return "???";
}

void DisplayWrite(int xpos, int8_t line, const char str[], FontDef font, bool dispTF)
{
    static int8_t lines[] = {0, 16, 26, 36, 46, 56};
    display.SetCursor(xpos, lines[line]);
    display.WriteString(str, font, dispTF);
}

void UpdateDisplay()
{
    
    display.Fill(false);
    
    char chainStr[20];
    char displayLine[5][20];
    if (!bypass)
    {
        sprintf(chainStr,        
            "%s>%s>%s", FnName(chain[0]), FnName(chain[1]), FnName(chain[2]));
    }
    else
    {
        sprintf(chainStr, "*** BYPASS ***"); 
    }

    DisplayWrite(32, 0, chainStr, Font_6x8, true);

    sprintf(displayLine[0], pages[currentPage].name);
    for (int i = 1; i < 5; i++)
    {
        sprintf(displayLine[i], "%5s: %.2f",
            pages[currentPage].params[i-1].label,
            pages[currentPage].params[i-1].scale 
                * (*pages[currentPage].params[i-1].value));
    }
    for (int i = 0; i < 5; i++)
    {
        DisplayWrite(0, i, displayLine[i], Font_6x8, true);
    }
    // char cutoffStr[8];
    // char dryWetStr[8];
    // char feedbackStr[8];
    // char bufferTimeStr[8];
    // char delayTimeStr[8];
    // char grainStr[20];
    // char wowFlutterStr[20]; // dd Hz@ddd% SAW/SQR/   
    // char cpuStr[20];
    
    // int8_t lfoFreqInt = static_cast<int>(lfoFreq);
    // int8_t lfoFreqTenths = static_cast<int>(10 * (lfoFreq - lfoFreqInt));

    // int8_t wowFlutterDepthInt = static_cast<int>(wowFlutterDepth);
    // int8_t wowFlutterDepthTenths = static_cast<int>(10 * (wowFlutterDepth - wowFlutterDepthInt));

    // sprintf(cutoffStr,       "%3d"     , static_cast<int>(1000.0f *filterCutoff));
    // sprintf(dryWetStr,       "%d"      , static_cast<int>(100.0f * dryWet));
    // sprintf(feedbackStr,     "%d"      , static_cast<int>(100.0f * feedback));
    // sprintf(bufferTimeStr,   "%d ms"   , static_cast<int>(1000 * bufferSize));
    // sprintf(delayTimeStr,    "%d ms"   , static_cast<int>(1000 * delayTime));
    // if (wowFlutterOn) 
    // {
    //     sprintf(wowFlutterStr, "%3d.%d%% %s %2d.%d Hz", wowFlutterDepthInt, 
    //         wowFlutterDepthTenths, WvName(currentWaveform),
    //         lfoFreqInt, lfoFreqTenths);
    // }
    // else
    // {
    //     sprintf(wowFlutterStr, "  0.0%% %s", WvName(currentWaveform));
    // }
    // sprintf(cpuStr, "CPU load: %d", static_cast<int>(100 * cpulm.GetAvgCpuLoad()));
    // sprintf(cpuStr, status);
    // int8_t activeGrains = 0;
    // for (int i = 0; i < MAX_GRAINS; i++)
    // {
    //     if (grains[i].active)
    //     {
    //         activeGrains++;
    //     }
    // }
    // if (!buttons[5].Pressed())
    // {
    //     sprintf(grainStr, "SZ %d SCT %d x %d", 
    //             static_cast<int>(grainSize), 
    //             static_cast<int>(grainPosScatter), 
    //             activeGrains);
    //     DisplayWrite(24, 0, chainStr,    Font_7x10, true);
    //     DisplayWrite(0,  1, "DW",        Font_6x8,  true);
    //     DisplayWrite(24, 1, "FB",        Font_6x8,  true);
    //     DisplayWrite(48, 1, "CUT",       Font_6x8,  true);
    //     DisplayWrite(96, 1, "TIME",      Font_6x8,  true);
    //     DisplayWrite(0,  2, dryWetStr,   Font_6x8,  true);
    //     DisplayWrite(24, 2, feedbackStr, Font_6x8,  true);
    //     DisplayWrite(48, 2, cutoffStr,   Font_6x8,  true);
    //     if (chain[2] == ProcessBuffer)
    //     {
    //         DisplayWrite(96, 2, bufferTimeStr, Font_6x8, true);
    //     } 
    //     else if (chain[2] == ProcessDelay)
    //     {
    //         DisplayWrite(96, 2, delayTimeStr, Font_6x8, true);
    //     }        
    //     if (!bypass) 
    //     {
    //         DisplayWrite(0, 3, wowFlutterStr, Font_6x8, true);
    //     }
    //     else
    //     {
    //         DisplayWrite(15, 3, "*** BYPASS ***", Font_6x8, false);
    //     }
    //     DisplayWrite(0, 4, grainStr, Font_6x8, true);
    //     DisplayWrite(0, 5, cpuStr, Font_6x8, true);
    // }
    // else
    // {
    //     if (buttons[4].Pressed())
    //     {
    //         // pass
    //     }
    //     int startps[8];
    //     int sizes[8];
    //     float rates[8];
    //     int ratesInt[8];
    //     int ratesHundredths[8];
    //     int pps[8];

    //     for (int i = 0; i < MAX_GRAINS; i++)
    //     {
    //         startps[i]  = grains[i].startPos;
    //         sizes[i]    = grains[i].size;
    //         pps[i]      = grains[i].playPos;
    //         rates[i]    = 100 * grains[i].rate;
    //         ratesInt[i] = static_cast<int>(rates[i]);
    //         ratesHundredths[i] = static_cast<int>(100 * fabsf(rates[i] - ratesInt[i]));
    //     }
        
    //     char grainsLine0[20];
    //     char grainsLine1[20];
    //     char grainsLine2[20];
    //     char grainsLine3[20];
    //     char grainsLine4[20];
    //     char grainsLine5[20];
    //     sprintf(grainsLine0, "%d.%02d %d.%02d", ratesInt[0], ratesHundredths[0], ratesInt[1], ratesHundredths[1]);
    //     sprintf(grainsLine1, "%d.%02d %d.%02d", ratesInt[2], ratesHundredths[2], ratesInt[3], ratesHundredths[3]);
    //     sprintf(grainsLine2, "%d.%02d %d.%02d", ratesInt[4], ratesHundredths[4], ratesInt[5], ratesHundredths[5]);
    //     sprintf(grainsLine3, "%d.%02d %d.%02d", ratesInt[6], ratesHundredths[6], ratesInt[7], ratesHundredths[7]);
    //     sprintf(grainsLine4, "%d %d %d %d", pps[0], pps[1], pps[2], pps[3]);
    //     sprintf(grainsLine5, "%d %d %d %d", pps[4], pps[5], pps[6], pps[7]);
    //     DisplayWrite(0, 0, grainsLine0, Font_6x8, false);
    //     DisplayWrite(0, 1, grainsLine1, Font_6x8, false);
    //     DisplayWrite(0, 2, grainsLine2, Font_6x8, false);
    //     DisplayWrite(0, 3, grainsLine3, Font_6x8, false);
    //     DisplayWrite(0, 4, grainsLine4, Font_6x8, false);
    //     DisplayWrite(0, 5, grainsLine5, Font_6x8, false);
    // }
    display.Update();
}

void UpdateControls()
{
    enc1.Debounce();
    enc2.Debounce();
    enc3.Debounce();
    enc4.Debounce();
    for (size_t i = 0; i < 7; i++)
    {
        buttons[i].Debounce();
    }

    if (buttons[0].RisingEdge())
    {
        bypass = !bypass;
    }
    if (buttons[1].RisingEdge())
    {
        std::swap(chain[0], chain[1]);
        std::swap(chain[1], chain[2]);
    }
    if (buttons[2].RisingEdge())
    {
        currentWaveform++;
        lfo.SetWaveform(currentWaveform);
    }
    for (size_t i = 0; i < 4; i++)
    {
        if (buttons[i + 3].RisingEdge()) { currentPage = i; }
    }
    float enc1Val = enc1.Increment();
    float enc2Val = enc2.Increment();
    float enc3Val = enc3.Increment();
    float enc4Val = enc4.Increment();
    float encVal[4];
    encVal[0] = enc1Val;
    encVal[1] = enc2Val;
    encVal[2] = enc3Val;
    encVal[3] = enc4Val;
    // for (size_t i = 0; i < 4; i++)
    // {
    //     encVal[i] = enc[i].Increment(); 
    // }
    for (size_t i = 0; i < 4; i++)
    {
        EncoderParam &p = pages[currentPage].params[i];
        if (p.value != nullptr)
        {
            *p.value += encVal[i] * p.increment;
            *p.value = fclamp(*p.value, p.min, p.max);
        }
        if (p.onChange != nullptr)
        {
            p.onChange(*p.value);
        }
    }

    // Read encoders

    // Encoder 1: Dry/Wet or Feedback
//     if (enc1Mode) 
//     {
//         if (!buttons[6].Pressed())
//         {
//             dryWet += enc1Val * 0.05f;
//             dryWet = fclamp(dryWet, 0.0f, 1.0f);
//         }
//         else
//         {
//             feedback += enc1Val * 0.01f;
//             feedback = fclamp(feedback, 0.0f, 1.5f); // could go higher to 2.0f
//         }
//     }
//     else
//     {
//         if (!buttons[6].Pressed())
//         {
//             // filterCutoff += enc1Val * (filterCutoff >= 1000 ? 200.0f : 50.0f);
//             filterCutoff += enc1Val * 0.01f;
//             // filterCutoff = fclamp(filterCutoff, 100.0f, 18000.0f);
//             filterCutoff = fclamp(filterCutoff, 0.0f, 0.497f);
//             lpfilter.SetFrequency(filterCutoff);
//         }
//         else
//         {
//             if (chain[2] == ProcessBuffer)
//             {
//                 bufferSize += enc2Val * 0.001f;
//                 bufferSize = fclamp(bufferSize, 0.001f, 0.025f);
//                 glitchBuffer.SetDelay(bufferSize);
//             }
//             else if (chain[2] == ProcessDelay)
//             {
//                 delayTime += enc2Val * 0.01f;
//                 delayTime = fclamp(delayTime, 0.01f, 0.5f);
//                 delay.SetDelay(delayTime);
//             }
//         }
//     }

//     grainPosScatter += 0.01f * enc2Val;
//     grainSize += grainSizeInc * enc3Val;

//     if (!buttons[6].Pressed())
//     {
//         wowFlutterDepth += 0.5f * enc4Val;
//     }
//     else
//     {
//         lfoFreq += enc4Val * 0.1f;
//         lfoFreq = fclamp(lfoFreq, 0.1f, 20.0f);
//         lfo.SetFreq(lfoFreq);
//     }

//     // Encoder switches
//     if (enc1.RisingEdge())
//     {
//         enc1Mode = !enc1Mode;
//     }
}

void AudioCallback(AudioHandle::InputBuffer in, AudioHandle::OutputBuffer out, size_t size)
{
    cpulm.OnBlockStart();
    UpdateControls();
    for (size_t i = 0; i < size; i++)
    {
        currentLfo = lfo.Process();
        float input = in[0][i];

        float output = bypass ? input : ProcessAudio(input);
        output = fclamp(output, -1.0f, 1.0f);
        if (recordHead < GRAIN_BUFFER_SIZE)
        {
            recordBuffer[recordHead] = input;
            recordHead++;
        }
        else
        {
            recordHead = 0;
        }
        out[0][i] = output;
    }
    cpulm.OnBlockEnd();
}

int main(void)
{
    hw.Configure();
    hw.Init();
    srand(System::GetNow());
    Max7219::Config max_cfg;
    max_cfg.periph = SpiHandle::Config::Peripheral::SPI_1;
    MyOledDisplay::Config disp_cfg;
    disp_cfg.driver_config.transport_config.i2c_address = 0x3C;
    disp_cfg.driver_config.transport_config.i2c_config.periph = I2CHandle::Config::Peripheral::I2C_4;
    disp_cfg.driver_config.transport_config.i2c_config.pin_config.scl = hw.GetPin(OLED_SCL);
    disp_cfg.driver_config.transport_config.i2c_config.pin_config.sda = hw.GetPin(OLED_SDA);
    display.Init(disp_cfg);

    hw.SetAudioBlockSize(audioBlockSize);
    hw.SetAudioSampleRate(SaiHandle::Config::SampleRate::SAI_48KHZ);
    
    cpulm.Init(hw.AudioSampleRate(), audioBlockSize);

    delay.Init();
    glitchBuffer.Init();

    enc1.Init(hw.GetPin(ENCODER1_A), hw.GetPin(ENCODER1_B), hw.GetPin(ENCODER1_SW));
    enc2.Init(hw.GetPin(ENCODER2_A), hw.GetPin(ENCODER2_B), hw.GetPin(ENCODER2_SW));
    enc3.Init(hw.GetPin(ENCODER3_A), hw.GetPin(ENCODER3_B), hw.GetPin(ENCODER3_SW));
    enc4.Init(hw.GetPin(ENCODER4_A), hw.GetPin(ENCODER4_B), hw.GetPin(ENCODER4_SW));

    for (int i = 0; i < MAX_GRAINS; i++)
    {
        grains[i] = spawnGrain();
    }

    for (int i = 0; i < 7; i++)
    {
        buttons[i].Init(hw.GetPin(BUTTONPINS[i]));
    }

    lfo.Init(hw.AudioSampleRate());
    lfo.SetWaveform(currentWaveform);
    // lfo.SetAmp(1.0f);
    lfo.SetFreq(lfoFreq);

    lpfilter.Init();
    lpfilter.SetFrequency(filterCutoff);

    hw.StartAudio(AudioCallback);

    while (1)
    {
        UpdateDisplay();
        System::Delay(100); // ~20fps
    }
}