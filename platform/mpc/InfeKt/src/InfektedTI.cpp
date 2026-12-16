// SPDX-License-Identifier: GPL-3.0-only
//
// Infekted TI for MPC: the InfeKt-FM1 engine (engine/, GPL-3.0-only, by J0KERPACK) as an MPC
// standalone instrument plugin, built on the MPC Plugin SDK framework (MIT, inMusic), with its own
// panel (Plugin Skins/, drawn by platform/mpc/art) and a .syx patch browser.
//
// Model
//   * The sound is one 256-byte patch plus the shimmer extension (8 values, 12 routes, W GLIDE).
//   * Every patch byte the FM-1 panel edits is an MPC parameter (raw byte value, see
//     infekt_tables.h). Bytes no panel edits (the name, reserved bytes) live in base_.
//   * The 256 factory patches (banks A and B) are the plugin's programs.
//   * The project state saves every parameter (framework) plus the whole patch and the
//     shimmer extension (saveExtraState), so nothing outside the parameters is lost.
//
// Threads (docs/host-contract.md): parameters and state arrive on the UI thread, possibly while
// process() runs. Everything that touches the engine happens in process(); the other threads only
// set atomics or fill a hand-over buffer.
//
// Patch browser: a worker thread (never the audio thread) finds the drives, lists the .syx files on
// one drive and reads the patches of a file (syx_browser.h). Its parameters (SYX Drive / File /
// Patch) show those names through formatValue(). Turning SYX Patch on the screen loads the patch:
// the worker sets every patch parameter (and tells the host), and hands the whole patch to the audio
// thread like a state load. Changes that arrive on other threads (a project or program load) never
// load a file.
//
// Blocks: the engine renders 128 frames at a time (SY_BLOCK), the MPC's default block. Other host
// block sizes (32..512) go through a small output FIFO; at 128 nothing is buffered.

#include "mpc_plugin.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "synth.h"   // (extern "C" inside)

#include "infekt_tables.h"
#include "syx_browser.h"

#include <pthread.h>

namespace {

using namespace infekt_tables;

constexpr int kExtBytes = 21;
constexpr int kMaxVoicesCap = SY_MAX_VOICES;
constexpr int kDefaultVoices = 16;   // 32-bit MPCs: leave CPU for the rest of the project
constexpr int kCarryCap = 128;

uint8_t clampByte(int v) { return (uint8_t)(v < 0 ? 0 : (v > 127 ? 127 : v)); }

} // namespace

class InfektedTI : public mpc::Plugin
{
public:
    InfektedTI() : mpc::Plugin(makeInfo())
    {
        // ---- the patch parameters (generated table; ids are the patch byte numbers) ----------
        for (int i = 0; i < kNumParams; ++i)
        {
            const ParamDef& d = kParams[i];
            const int raw = rawFromFactory(d, 0);
            if (d.kind == kChoice)
            {
                std::vector<std::string> names;
                for (int c = 0; c < d.numChoices; ++c) names.push_back(d.choices[c]);
                addParam(mpc::choiceParam(d.id, d.name, names, raw));
            }
            else
            {
                addParam(mpc::intParam(d.id, d.name, d.lo, d.hi, raw - d.offset));
            }
        }
        // ---- the patch name: its value names the sound (a program number, or 256+ for a .syx load) so
        //      the LCD label changes whenever the sound does; programs set it (it is in their values) --
        nameParam_ = addParam(hidden(mpc::intParam("patchName", "Patch", 0, kNameRange - 1, 0)));
        // ---- plugin settings (after the patch parameters: programs leave them alone) ----------
        maxVoicesParam_ = addParam(mpc::intParam("maxVoices", "Max Voices", 1, kMaxVoicesCap, kDefaultVoices));
        // ---- the .syx browser -----------------------------------------------------------------------
        driveParam_  = addParam(hidden(mpc::intParam("syxDrive", "SYX Drive", 0, kMaxDrives - 1, 0)));
        fileParam_   = addParam(hidden(mpc::intParam("syxFile", "SYX File", 0, syx::kMaxFiles - 1, 0)));
        slotParam_   = addParam(hidden(mpc::intParam("syxPatch", "SYX Patch", 0, syx::kMaxSlots - 1, 0)));
        loadParam_   = addParam(hidden(mpc::boolParam("syxLoad", "SYX Load", false)));
        rescanParam_ = addParam(hidden(mpc::boolParam("syxRescan", "SYX Rescan", false)));

        // ---- the factory banks as programs ------------------------------------------------------
        for (int p = 0; p < kNumFactory; ++p)
        {
            std::vector<float> values((size_t)kNumParams + 1);
            for (int i = 0; i < kNumParams; ++i)
                values[(size_t)i] = (float)(rawFromFactory(kParams[i], p) - kParams[i].offset);
            values[(size_t)kNumParams] = (float)p;   // the patch name
            addProgram(kFactory[p].name, std::move(values));
        }

        synth_.reset(new sy_synth());   // large (voices, delay lines, reverb ring): heap, once
        std::memcpy(base_, kFactory[0].patch, 256);
        std::memcpy(baseExt_, kFactory[0].ext, kExtBytes);
        initEngine();

        worker_ = std::thread([this] { workerLoop(); });
    }

    ~InfektedTI() override
    {
        quit_.store(true, std::memory_order_release);
        if (worker_.joinable()) worker_.join();
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        (void)maxBlockSize;
        // The MPC runs at 44.1 kHz, the rate the engine's reverb and shimmer are designed for.
        // Elsewhere (a desktop host at another rate) the engine follows the host rate.
        rate_.store((float)sampleRate, std::memory_order_relaxed);
        reinitPending_.store(true, std::memory_order_release);
    }

    void reset() override { resetPending_.store(true, std::memory_order_release); }

    void process(mpc::ProcessContext& ctx) override
    {
        sy_synth* s = synth_.get();
        audioThread_.store((unsigned long)pthread_self(), std::memory_order_relaxed);

        if (reinitPending_.exchange(false, std::memory_order_acq_rel))
        {
            initEngine();
            resetPending_.store(false, std::memory_order_relaxed);
        }
        if (resetPending_.exchange(false, std::memory_order_acq_rel))
        {
            sy_all_off(s);
            hyb_rv_reset(s);
            fifoCount_ = 0;
            numCarry_ = 0;
            fullLoad_ = true;
        }

        applyProgramAndState();
        applyParams();
        applyTempo(ctx.transport);

        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : nullptr;
        const int n = ctx.numFrames;

        int ev = 0;
        int pos = 0;
        while (pos < n)
        {
            if (fifoCount_ == 0)
            {
                // events left over from the last call (their offsets were before this call)
                for (int c = 0; c < numCarry_; ++c) sendMidi(carry_[c]);
                numCarry_ = 0;
                // this call's events that fall inside the block about to be rendered
                while (ev < ctx.numMidiEvents && ctx.midi[ev].sampleOffset < pos + SY_BLOCK)
                    sendMidi(ctx.midi[ev++]);
                sy_render(s, fifoL_, fifoR_, nullptr, nullptr);
                fifoRead_ = 0;
                fifoCount_ = SY_BLOCK;
            }
            const int k = fifoCount_ < n - pos ? fifoCount_ : n - pos;
            std::memcpy(outL + pos, fifoL_ + fifoRead_, sizeof(float) * (size_t)k);
            if (outR) std::memcpy(outR + pos, fifoR_ + fifoRead_, sizeof(float) * (size_t)k);
            fifoRead_ += k;
            fifoCount_ -= k;
            pos += k;
        }
        // events after the last rendered block's start: the next block plays them
        while (ev < ctx.numMidiEvents && numCarry_ < kCarryCap)
            carry_[numCarry_++] = ctx.midi[ev++];
    }

    // The whole patch and the shimmer extension, beside the parameters the framework saves.
    // "IFKT" | u8 version | 256 patch bytes | 21 extension bytes
    void saveExtraState(std::vector<uint8_t>& out) override
    {
        uint8_t patch[256], ext[kExtBytes];
        composeFromParams(patch, ext);
        out.insert(out.end(), {'I', 'F', 'K', 'T', 1});
        out.insert(out.end(), patch, patch + 256);
        out.insert(out.end(), ext, ext + kExtBytes);
    }

    void loadExtraState(const uint8_t* data, size_t size) override
    {
        if (size < 5 + 256 + kExtBytes || std::memcmp(data, "IFKT", 4) != 0) return;
        std::memcpy(pendingBase_, data + 5, 256);
        std::memcpy(pendingExt_, data + 5 + 256, kExtBytes);
        {
            std::lock_guard<std::mutex> g(nameMutex_);
            loadedName_ = syx::patchName(pendingBase_);
        }
        statePending_.store(true, std::memory_order_release);
    }

    // Browser requests. Only changes made on the screen or with the Q-Links (delivered on the audio
    // thread) browse; a project or program load (UI thread) and the worker's own updates do not.
    void parameterChanged(int index, float plainValue) override
    {
        if (index < kNumParams || index == maxVoicesParam_) return;
        const bool fromUser = audioThread_.load(std::memory_order_relaxed) == (unsigned long)pthread_self();
        if (!fromUser) return;
        if (index == driveParam_) req_.fetch_or(kReqDrive, std::memory_order_acq_rel);
        else if (index == fileParam_) req_.fetch_or(kReqFile, std::memory_order_acq_rel);
        else if (index == slotParam_) req_.fetch_or(kReqLoad, std::memory_order_acq_rel);
        else if (index == loadParam_ && plainValue >= 0.5f) req_.fetch_or(kReqLoad | kReqResetLoad, std::memory_order_acq_rel);
        else if (index == rescanParam_ && plainValue >= 0.5f) req_.fetch_or(kReqRescan | kReqResetRescan, std::memory_order_acq_rel);
    }

    bool formatValue(int index, float plainValue, std::string& out) override
    {
        const int v = (int)std::lround(plainValue);
        if (index == nameParam_)
        {
            if (v >= 0 && v < kNumFactory) { out = kFactory[v].name; return true; }
            std::lock_guard<std::mutex> g(nameMutex_);
            out = loadedName_.empty() ? std::string("INIT") : loadedName_;
            return true;
        }
        if (index == driveParam_ || index == fileParam_ || index == slotParam_)
        {
            std::lock_guard<std::mutex> g(listMutex_);
            if (!scanned_) { out = index == driveParam_ ? "SCANNING..." : "--"; return true; }
            const std::vector<std::string>& list = index == driveParam_ ? driveNames_ : index == fileParam_ ? fileNames_ : slotNames_;
            if (list.empty()) { out = index == fileParam_ ? "NO .SYX FILES" : "--"; return true; }
            out = list[(size_t)std::min(std::max(v, 0), (int)list.size() - 1)];
            return true;
        }
        if (index < 0 || index >= kNumParams) return false;
        const ParamDef& d = kParams[index];
        if (d.kind != kInt || d.offset == 0) return false;
        char buf[16];
        std::snprintf(buf, sizeof buf, v > 0 ? "+%d" : "%d", v);
        out = buf;
        return true;
    }

private:
    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo info;
        info.name         = "Infekted TI";        // must match plugin.json "name"
        info.vendor       = "InfeKt";             // must match plugin.json "manufacturer"
        info.uniqueId     = MPC_FOURCC('I', 'f', 'T', 'I');   // must match plugin.json "uid"
        info.version      = 1000;
        info.isInstrument = true;
        info.numInputs    = 0;
        info.numOutputs   = 2;
        info.tailSamples  = 0;
        return info;
    }

    static mpc::Param hidden(mpc::Param p) { p.automatable = false; return p; }

    static int rawFromFactory(const ParamDef& d, int program)
    {
        const FactoryPatch& f = kFactory[program];
        if (d.src == kPatch) return f.patch[d.index];
        return d.index == 8 ? f.ext[20] : f.ext[d.index];
    }

    int rawFromParam(int i) const
    {
        const ParamDef& d = kParams[i];
        return clampByte(getInt(i) + d.offset);
    }

    // the patch and the extension as the parameters say, over base_ (read by any thread)
    void composeFromParams(uint8_t* patch, uint8_t* ext) const
    {
        std::memcpy(patch, base_, 256);
        std::memcpy(ext, baseExt_, kExtBytes);
        for (int i = 0; i < kNumParams; ++i)
        {
            const ParamDef& d = kParams[i];
            const uint8_t v = (uint8_t)rawFromParam(i);
            if (d.src == kPatch) patch[d.index] = v;
            else ext[d.index == 8 ? 20 : d.index] = v;
        }
    }

    void initEngine()
    {
        sy_synth* s = synth_.get();
        sy_init(s, rate_.load(std::memory_order_relaxed));
        s->opt = 0;                 // no reference two-block note latency
        s->channel = -1;            // omni: the MPC track decides what reaches the plugin
        s->uni_max = 12;
        s->uni_mono = 12;
        s->uni_auto = 0;
        s->uni_steal = 1;
        s->flt_sm = 0;
        s->xclk_ul = 1;             // the arpeggiator follows the host tempo, not MIDI clock ticks
        hyb_rv_set_full(s, 0);
        appliedVoices_ = -1;
        lastProgram_ = -1;
        fifoCount_ = 0;
        numCarry_ = 0;
        fullLoad_ = true;
    }

    void applyProgramAndState()
    {
        const int prog = currentProgram();
        if (prog != lastProgram_ && prog >= 0 && prog < kNumFactory)
        {
            std::memcpy(base_, kFactory[prog].patch, 256);
            std::memcpy(baseExt_, kFactory[prog].ext, kExtBytes);
            lastProgram_ = prog;
            fullLoad_ = true;
        }
        if (statePending_.exchange(false, std::memory_order_acq_rel))
        {
            std::memcpy(base_, pendingBase_, 256);
            std::memcpy(baseExt_, pendingExt_, kExtBytes);
            fullLoad_ = true;
        }
        if (browserPending_.load(std::memory_order_acquire))
        {
            std::memcpy(base_, browserBase_, 256);
            std::memcpy(baseExt_, browserExt_, kExtBytes);
            browserPending_.store(false, std::memory_order_release);
            fullLoad_ = true;
        }
    }

    void applyParams()
    {
        sy_synth* s = synth_.get();
        uint8_t patch[256], ext[kExtBytes];
        composeFromParams(patch, ext);

        if (fullLoad_)
        {
            sy_all_off(s);
            sy_load_patch(s, patch);
            std::memcpy(applied_, patch, 256);
            fullLoad_ = false;
        }
        else
        {
            for (int i = 0; i < kNumParams; ++i)
            {
                const ParamDef& d = kParams[i];
                if (d.src != kPatch) continue;
                if (patch[d.index] != applied_[d.index])
                {
                    sy_set_param(s, d.index, patch[d.index]);
                    applied_[d.index] = patch[d.index];
                }
            }
        }

        if (std::memcmp(ext, appliedExt_, kExtBytes) != 0 || !extApplied_)
        {
            uint8_t shim[8];
            std::memcpy(shim, ext, 8);
            shim[6] = (uint8_t)((shim[6] & 1) | (((ext[20] ^ 5) & 0x0F) << 1));
            hyb_rv_shim(s, shim);
            for (int i = 0; i < 12; ++i) s->shx_rt[i] = ext[8 + i] <= 2 ? ext[8 + i] : 0;
            std::memcpy(appliedExt_, ext, kExtBytes);
            extApplied_ = true;
        }

        const int voices = getInt(maxVoicesParam_);
        if (voices != appliedVoices_)
        {
            sy_set_max_voices(s, voices);
            appliedVoices_ = voices;
        }
    }

    void applyTempo(const mpc::Transport& t)
    {
        sy_synth* s = synth_.get();
        if (!t.tempoValid || !(t.bpm >= 20.0 && t.bpm <= 400.0))
        {
            if (tempoActive_) { s->xclk_on = 0; s->xclk_pw = 0.f; tempoActive_ = false; }
            return;
        }
        const float tick = (float)(rate_.load(std::memory_order_relaxed) * 60.0 / (24.0 * t.bpm));
        s->xclk_on = 1;
        s->xclk_per = tick;
        s->xclk_arp = tick;
        s->xclk_pw = tick;
        s->xclk_ul = 1;
        tempoActive_ = true;
    }

    // ---- the .syx browser's worker -------------------------------------------------------------------
    void workerLoop()
    {
        // list the drives once the plugin has settled (a project load sets the browser parameters first)
        for (int i = 0; i < 25 && !quit_.load(std::memory_order_acquire); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!quit_.load(std::memory_order_acquire)) scanDrives();
        while (!quit_.load(std::memory_order_acquire))
        {
            const unsigned r = req_.exchange(0, std::memory_order_acq_rel);
            if (r)
            {
                if (r & kReqResetLoad) setAndNotify(loadParam_, 0.0f);
                if (r & kReqResetRescan) setAndNotify(rescanParam_, 0.0f);
                if (!scanned_ || (r & kReqRescan)) scanDrives();
                if (r & (kReqDrive | kReqRescan)) openDrive();
                if (r & (kReqDrive | kReqFile | kReqRescan)) openFile();
                if (r & kReqLoad) loadSlot();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
    }

    void setAndNotify(int i, float plain)
    {
        set(i, plain);
        notifyHostParameterChanged(i);
    }

    void scanDrives()
    {
        std::vector<syx::Drive> d = syx::findDrives(mpc::contentPath("Syx"));
        std::vector<std::string> names;
        for (const syx::Drive& x : d) names.push_back(x.label);
        {
            std::lock_guard<std::mutex> g(listMutex_);
            drives_ = std::move(d);
            driveNames_ = std::move(names);
            scanned_ = true;
        }
        curDrive_ = -1;
        openDrive();
        openFile();
        setAndNotify(driveParam_, (float)getInt(driveParam_));
    }

    void openDrive()
    {
        std::vector<std::string> files;
        int di;
        std::string root;
        {
            std::lock_guard<std::mutex> g(listMutex_);
            if (drives_.empty()) { fileNames_.clear(); files_.clear(); slotNames_.clear(); slots_.clear(); return; }
            di = std::min(getInt(driveParam_), (int)drives_.size() - 1);
            root = drives_[(size_t)di].path;
        }
        syx::findSyx(root, "", 0, files);
        std::lock_guard<std::mutex> g(listMutex_);
        driveRoot_ = root;
        fileNames_ = files;
        files_ = std::move(files);
        curDrive_ = di;
        curFile_ = -1;
    }

    void openFile()
    {
        std::string path;
        int fi;
        {
            std::lock_guard<std::mutex> g(listMutex_);
            if (files_.empty()) { slotNames_.clear(); slots_.clear(); curFile_ = -1; return; }
            fi = std::min(getInt(fileParam_), (int)files_.size() - 1);
            if (fi == curFile_) return;
            path = driveRoot_ + "/" + files_[(size_t)fi];
        }
        std::vector<uint8_t> bytes;
        std::vector<syx::Slot> slots;
        if (syx::readAll(path, bytes)) slots = syx::parse(bytes);
        std::vector<std::string> names;
        for (const syx::Slot& sl : slots) names.push_back(sl.name);
        if (names.empty()) names.push_back("NO PATCHES");
        {
            std::lock_guard<std::mutex> g(listMutex_);
            slots_ = std::move(slots);
            slotNames_ = std::move(names);
            curFile_ = fi;
        }
        notifyHostParameterChanged(fileParam_);
        notifyHostParameterChanged(slotParam_);
    }

    void loadSlot()
    {
        syx::Slot sl;
        {
            std::lock_guard<std::mutex> g(listMutex_);
            if (slots_.empty()) return;
            sl = slots_[(size_t)std::min(getInt(slotParam_), (int)slots_.size() - 1)];
        }
        // wait (briefly) until the audio thread has taken the previous load
        for (int i = 0; i < 50 && browserPending_.load(std::memory_order_acquire); ++i)
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        std::memcpy(browserBase_, sl.patch, 256);
        std::memcpy(browserExt_, sl.ext, kExtBytes);
        browserPending_.store(true, std::memory_order_release);

        for (int i = 0; i < kNumParams; ++i)
        {
            const ParamDef& d = kParams[i];
            const int raw = d.src == kPatch ? sl.patch[d.index] : (d.index == 8 ? sl.ext[20] : sl.ext[d.index]);
            set(i, (float)(raw - d.offset));
        }
        {
            std::lock_guard<std::mutex> g(nameMutex_);
            loadedName_ = syx::patchName(sl.patch);
        }
        loadCount_ = (loadCount_ + 1) % (kNameRange - kNumFactory);
        set(nameParam_, (float)(kNumFactory + loadCount_));
        for (int i = 0; i <= kNumParams; ++i) notifyHostParameterChanged(i);
        requestDisplayUpdate();
    }

    void sendMidi(const mpc::MidiEvent& e)
    {
        const uint8_t st = e.data[0];
        if (st < 0x80 || st >= 0xF0) return;   // channel messages only (no sysex, no realtime)
        if ((st & 0xF0) == 0xC0) return;       // program change: chosen in the MPC's program list
        sy_midi(synth_.get(), st, e.data[1], e.data[2]);
    }

    std::unique_ptr<sy_synth> synth_;
    std::atomic<float> rate_{44100.0f};
    std::atomic<bool> reinitPending_{false};
    std::atomic<bool> resetPending_{false};
    std::atomic<bool> statePending_{false};

    static constexpr int kNameRange = 512;
    static constexpr int kMaxDrives = 16;
    enum : unsigned { kReqDrive = 1, kReqFile = 2, kReqLoad = 4, kReqRescan = 8, kReqResetLoad = 16, kReqResetRescan = 32 };

    int nameParam_ = 0, maxVoicesParam_ = 0;
    int driveParam_ = 0, fileParam_ = 0, slotParam_ = 0, loadParam_ = 0, rescanParam_ = 0;

    // browser (worker thread; the lists are also read by formatValue on the UI thread)
    std::thread worker_;
    std::atomic<bool> quit_{false};
    std::atomic<unsigned> req_{0};
    std::atomic<unsigned long> audioThread_{0};
    std::mutex listMutex_, nameMutex_;
    std::vector<syx::Drive> drives_;
    std::vector<std::string> driveNames_, files_, fileNames_, slotNames_;
    std::vector<syx::Slot> slots_;
    std::string driveRoot_, loadedName_;
    bool scanned_ = false;
    int curDrive_ = -1, curFile_ = -1, loadCount_ = 0;
    std::atomic<bool> browserPending_{false};
    uint8_t browserBase_[256] = {};
    uint8_t browserExt_[kExtBytes] = {};

    int appliedVoices_ = -1;
    int lastProgram_ = -1;
    bool fullLoad_ = true;
    bool extApplied_ = false;
    bool tempoActive_ = false;

    uint8_t base_[256] = {};
    uint8_t baseExt_[kExtBytes] = {};
    uint8_t pendingBase_[256] = {};
    uint8_t pendingExt_[kExtBytes] = {};
    uint8_t applied_[256] = {};
    uint8_t appliedExt_[kExtBytes] = {};

    float fifoL_[SY_BLOCK] = {};
    float fifoR_[SY_BLOCK] = {};
    int fifoRead_ = 0;
    int fifoCount_ = 0;

    mpc::MidiEvent carry_[kCarryCap];
    int numCarry_ = 0;
};

MPC_PLUGIN_ENTRY(InfektedTI)
