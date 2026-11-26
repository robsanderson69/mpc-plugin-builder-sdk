// Acid 303 Lite - a circuit-modelled TB-303 bass synth for the MPC, by RS.
//
// Voice: the TB-303 machine from Lemus (AGPL-3.0, src/voice.cpp, oversampler.cpp), solved as circuits
// (oscillator and square shaper, ladder filter with its resonance loop, envelopes, accent, slide, VCA).
// This file is the plugin wrapper: parameters, MIDI, and block rendering.
//
// Signal flow: MIDI -> CPU lines (note, gate, accent, slide) -> tb303::Voice -> mono -> both outputs.
//
// MIDI follows the TB-303's own software and the TD-3: velocity 100 or more is an accent; a note that starts
// while another is held slides to it without a new gate; releasing the newest of several held notes slides
// back to the one before. CC65 (portamento) also makes a note that starts while the gate is up slide.
//
// Parameters keep the hardware's units (knobs 0-10, Tune in cents). Parameter 0 is Volume, which is harmless
// when the host nudges it on load.
//
// Quality: HQ runs the filter/VCA at 4x the host rate, ECO at 2x (with a pre-warped ladder). AUTO picks HQ on
// the 64-bit (Gen2) build and ECO on the 32-bit (Gen1) build. Both voices are prepared once; Quality only
// picks which one renders.
//
// The voice sleeps (renders zeros) once its gate has been off and it has been silent for half a second:
// it is a full circuit simulation even when idle. A note or any control change wakes it.

#include "mpc_plugin.h"
#include "voice.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace {

// Parameter indices. Order here == order of addParam() in the constructor (and permanent: see AGENTS.md).
enum ParamIndex
{
    kVolume = 0,   // 0-10: VOLUME pot (parameter 0: harmless when nudged)
    kCutoff,       // 0-10: CUT OFF pot
    kResonance,    // 0-10: RESONANCE pot
    kEnvMod,       // 0-10: ENV MOD pot
    kDecay,        // 0-10: DECAY pot
    kAccent,       // 0-10: ACCENT pot
    kTune,         // +/-700 cents: TUNE pot (the knob spans +/-700 cents)
    kWaveform,     // Saw / Square
    kAccentHold,   // forces the accent line on for every note
    kQuality,      // HQ / Auto / ECO
    kNumParams
};

constexpr int kMaxHeld = 16;

class Acid303Lite : public mpc::Plugin
{
public:
    Acid303Lite() : mpc::Plugin(makeInfo())
    {
        addParam(mpc::floatParam ("volume",      "Volume",    0.0f, 10.0f, 7.0f, "", 1));
        addParam(mpc::floatParam ("cutoff",      "Cut Off",   0.0f, 10.0f, 5.0f, "", 1));
        addParam(mpc::floatParam ("resonance",   "Resonance", 0.0f, 10.0f, 5.0f, "", 1));
        addParam(mpc::floatParam ("env_mod",     "Env Mod",   0.0f, 10.0f, 5.0f, "", 1));
        addParam(mpc::floatParam ("decay",       "Decay",     0.0f, 10.0f, 5.0f, "", 1));
        addParam(mpc::floatParam ("accent",      "Accent",    0.0f, 10.0f, 5.0f, "", 1));
        addParam(mpc::floatParam ("tune",        "Tune",      -700.0f, 700.0f, 0.0f, "ct", 0));
        addParam(mpc::choiceParam("waveform",    "Waveform",  {"Saw", "Square"}, 0));
        addParam(mpc::boolParam  ("accent_hold", "Accent Hold", false));
        addParam(mpc::choiceParam("quality",     "Quality",   {"HQ", "Auto", "ECO"}, 1));

        // Starting points (knob positions), in parameter order:
        //                 Vol  Cut  Res  Env  Dec  Acc  Tune Wave Hold Qual
        addProgram("Init 303",    {7,   5,   5,   5,   5,   5,   0,   0,   0,   1});
        addProgram("Squelch",     {7,   3,   8.5f, 8,  3,   10,  0,   0,   0,   1});
        addProgram("Square Bass", {7,   4,   3,   4,   5,   5,   0,   1,   0,   1});
        addProgram("Open Sweep",  {7,   7,   6,   6,   7,   6,   0,   0,   0,   1});

        voices_[0].setMinInternalRate(176000);   // HQ
        voices_[1].setMinInternalRate(88000);    // ECO
        mono_.assign(kMinBuffer, 0.0f);
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        sampleRate_ = sampleRate;
        // Both voices are prepared here (allocation and a short warm-up render happen now, never in process()).
        for (auto& v : voices_) v.prepare(sampleRate);
        mono_.assign((size_t)std::max(maxBlockSize, kMinBuffer), 0.0f);
        sleepSamples_ = (int)(0.5 * sampleRate);
        prepared_ = true;
        resetNotes();
        lastValid_ = false;
        applyParams();
    }

    void reset() override
    {
        resetNotes();
        sendLines();
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int numFrames = ctx.numFrames;
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        if (!prepared_)
        {
            for (int i = 0; i < numFrames; ++i) { outL[i] = 0.0f; if (outR) outR[i] = 0.0f; }
            return;
        }
        [[maybe_unused]] FlushDenormals ftz;   // aarch64 only: NEON on armv7 already flushes
        applyParams();

        int pos = 0, mi = 0;
        bool dirty = false;
        while (pos < numFrames)
        {
            while (mi < ctx.numMidiEvents && ctx.midi[mi].sampleOffset <= pos)
            {
                dirty |= handleMidi(ctx.midi[mi]);
                ++mi;
            }
            if (dirty) { sendLines(); dirty = false; }
            int end = numFrames;
            if (mi < ctx.numMidiEvents)
                end = std::min(end, std::max(ctx.midi[mi].sampleOffset, pos + 1));
            end = std::min(end, pos + (int)mono_.size());
            renderSegment(outL + pos, outR ? outR + pos : nullptr, end - pos);
            pos = end;
        }
        while (mi < ctx.numMidiEvents)   // events at or past the end of the block: apply for the next one
            dirty |= handleMidi(ctx.midi[mi++]);
        if (dirty) sendLines();
    }

private:
    static constexpr int kMinBuffer = 4096;

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Acid 303 Lite";
        info.vendor       = "RS";   // must match plugin.json "manufacturer"
        info.uniqueId     = MPC_FOURCC(kUid[0], kUid[1], kUid[2], kUid[3]);   // must match plugin.json "uid"
        info.version      = 1000;
        info.isInstrument = true;
        info.numInputs    = 0;
        info.numOutputs   = 2;
        info.tailSamples  = 0;
        return info;
    }
    static constexpr char kUid[5] = "RdEE";

    // aarch64: flush denormals to zero for this block (FPCR.FZ), restoring the host's setting afterwards.
    struct FlushDenormals
    {
#if defined(__aarch64__)
        uint64_t saved;
        FlushDenormals() { asm volatile("mrs %0, fpcr" : "=r"(saved)); asm volatile("msr fpcr, %0" : : "r"(saved | (1ull << 24))); }
        ~FlushDenormals() { asm volatile("msr fpcr, %0" : : "r"(saved)); }
#endif
    };

    // ---- parameters ------------------------------------------------------------------------------
    void applyParams()
    {
        float now[kNumParams];
        for (int i = 0; i < kNumParams; ++i) now[i] = get(i);
        if (lastValid_ && std::memcmp(now, last_, sizeof now) == 0)
            return;
        std::memcpy(last_, now, sizeof now);
        lastValid_ = true;

        const int q = getInt(kQuality);   // HQ, Auto, ECO
#if defined(__aarch64__)
        const bool hq = q != 2;           // Auto: the 4x on the faster Gen2 devices
#else
        const bool hq = q == 0;           // Auto: the 2x on Gen1
#endif
        voice_ = &voices_[hq ? 0 : 1];

        tb303::Controls c;
        c.tuning    = 0.5 + now[kTune] / 1400.0;
        c.cutoff    = now[kCutoff] / 10;
        c.resonance = now[kResonance] / 10;
        c.envMod    = now[kEnvMod] / 10;
        c.decay     = now[kDecay] / 10;
        c.accent    = now[kAccent] / 10;
        c.volume    = now[kVolume] / 10;
        c.square    = getInt(kWaveform) == 1;
        for (auto& v : voices_) v.setControls(c);
        accentHold_ = getBool(kAccentHold);
        sendLines();
    }

    void sendLines()
    {
        tb303::CpuLines l = lines_;
        l.accent = l.accent || accentHold_;
        for (auto& v : voices_) v.setLines(l, triggers_);
        asleep_ = false;
        quietSamples_ = 0;
    }

    // ---- rendering -------------------------------------------------------------------------------
    void renderSegment(float* l, float* r, int n)
    {
        if (n <= 0) return;
        if (asleep_)
        {
            for (int i = 0; i < n; ++i) { l[i] = 0.0f; if (r) r[i] = 0.0f; }
            return;
        }
        voice_->render(mono_.data(), n);
        float peak = 0.0f;
        for (int i = 0; i < n; ++i)
        {
            const float s = std::clamp(mono_[(size_t)i], -1.0f, 1.0f);
            peak = std::max(peak, std::fabs(s));
            l[i] = s;
            if (r) r[i] = s;
        }
        quietSamples_ = (peak < 1e-6f && !lines_.gate) ? quietSamples_ + n : 0;   // -120 dB
        asleep_ = quietSamples_ >= sleepSamples_;
    }

    // ---- MIDI ------------------------------------------------------------------------------------
    // Returns true when the CPU lines changed.
    bool handleMidi(const mpc::MidiEvent& e)
    {
        if (e.isNoteOn())  { noteOn(e.note(), e.velocity()); return true; }
        if (e.isNoteOff()) { noteOff(e.note()); return true; }
        if (e.isController())
        {
            if (e.controller() == 65) { portamento_ = e.controllerValue() >= 64; return false; }
            if (e.isAllNotesOff()) { numHeld_ = 0; lines_.gate = false; return true; }
        }
        return false;
    }

    void noteOn(int note, int vel)
    {
        const bool legato = numHeld_ > 0 || (portamento_ && lines_.gate);
        removeNote(note);
        if (numHeld_ == kMaxHeld)
        {
            for (int i = 1; i < kMaxHeld; ++i) held_[i - 1] = held_[i];
            --numHeld_;
        }
        held_[numHeld_++] = note;
        lines_.note   = note;
        lines_.accent = vel >= 100;
        lines_.slide  = legato;
        lines_.gate   = true;
        if (!legato) ++triggers_;
    }

    void noteOff(int note)
    {
        const bool wasCurrent = numHeld_ > 0 && held_[numHeld_ - 1] == note;
        removeNote(note);
        if (numHeld_ == 0)
            lines_.gate = false;
        else if (wasCurrent)
        {
            lines_.note  = held_[numHeld_ - 1];
            lines_.slide = true;
        }
    }

    void removeNote(int note)
    {
        int w = 0;
        for (int i = 0; i < numHeld_; ++i)
            if (held_[i] != note) held_[w++] = held_[i];
        numHeld_ = w;
    }

    void resetNotes()
    {
        numHeld_ = 0;
        lines_ = tb303::CpuLines();
        portamento_ = false;
    }

    // ---- state -----------------------------------------------------------------------------------
    tb303::Voice voices_[2];            // [0] HQ, [1] ECO
    tb303::Voice* voice_ = &voices_[1];
    std::vector<float> mono_;
    double sampleRate_ = 44100.0;
    bool prepared_ = false;

    float last_[kNumParams] = {};
    bool lastValid_ = false;
    bool accentHold_ = false;

    tb303::CpuLines lines_;
    int held_[kMaxHeld] = {};
    int numHeld_ = 0;
    unsigned triggers_ = 0;
    bool portamento_ = false;

    bool asleep_ = false;
    int quietSamples_ = 0;
    int sleepSamples_ = 22050;
};

} // namespace

MPC_PLUGIN_ENTRY(Acid303Lite)
