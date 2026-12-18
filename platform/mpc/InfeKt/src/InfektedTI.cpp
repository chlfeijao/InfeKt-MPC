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
// Patch browser (file_browser.h): a file manager driven by the data wheel. The cursor parameter steps
// one item at a time; the push of the wheel (or OPEN) toggles the Enter parameter, and any change of
// it opens the item under the cursor or loads the patch. A worker thread (never the audio thread)
// reads the drives and files and publishes the 8 visible rows as parameters whose value text is the
// row's text (a row's value changes whenever its text does, so the MPC redraws it). Loading a patch
// sets every patch parameter (telling the host) and hands the whole patch to the audio thread like a
// state load. Only changes made on the screen or the Q-Links (delivered on the audio thread) browse;
// a project or program load never opens a file. IMPORT copies the open bank (or the .syx file under
// the cursor) into the user banks on the SSD (user_banks.h); they show up as the USER BANKS drive.
// The FAV key (every page) stores the sound with its edits in one of 128 favorite positions. The
// LIBRARIAN page (librarian.h) builds banks: a SOURCE list, a TARGET list and COPY / MOVE / SWAP /
// DELETE / RENAME / NEW BANK / UNDO, each written to the disk at once.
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
#include "file_browser.h"
#include "librarian.h"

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
        // ---- the patch browser (never part of a program). The controls the user moves (cursor, page, A-Z,
        //      drive, open, back, rescan) are ordinary automatable parameters: the MPC's Q-Links and data
        //      wheel are only known to drive those. What the browser shows (rows, icons, path) is hidden. ---
        curParam_    = addParam(mpc::intParam("brCursor", "Browse", 0, syx::kMaxCursor - 1, 0));
        pageParam_   = addParam(mpc::intParam("brPage", "Page", 0, syx::kMaxCursor / syx::kRows - 1, 0));
        letterParam_ = addParam(mpc::intParam("brLetter", "A-Z", 0, 26, 0));
        driveParam_  = addParam(mpc::intParam("brDrive", "Drive", 0, kMaxDrives - 1, 0));
        enterParam_  = addParam(mpc::boolParam("brEnter", "Open", false));
        backParam_   = addParam(mpc::boolParam("brBack", "Back", false));
        rescanParam_ = addParam(mpc::boolParam("brRescan", "Rescan", false));
        hiParam_     = addParam(hidden(mpc::intParam("brHighlight", "Row Sel", 0, syx::kRows, syx::kRows)));
        for (int r = 0; r < syx::kRows; ++r)
            rowParam_[r] = addParam(hidden(mpc::intParam(("brRow" + std::to_string(r + 1)).c_str(),
                                                         ("Row " + std::to_string(r + 1)).c_str(), 0, kGenRange - 1, 0)));
        for (int r = 0; r < syx::kRows; ++r)
            iconParam_[r] = addParam(hidden(mpc::intParam(("brIcon" + std::to_string(r + 1)).c_str(),
                                                          ("Icon " + std::to_string(r + 1)).c_str(), 0, 5, 0)));
        pathParam_   = addParam(hidden(mpc::intParam("brPath", "Path", 0, kGenRange - 1, 0)));
        statusParam_ = addParam(hidden(mpc::intParam("brStatus", "Status", 0, kGenRange - 1, 0)));
        // 0.4.0: added last, so the indices of 0.3.x projects stay where they were
        importParam_ = addParam(mpc::boolParam("brImport", "Import", false));
        // 0.5.0: the ♥ key (on every page) and its message on the header
        favParam_    = addParam(mpc::boolParam("favStore", "Favorite", false));
        favTextParam_ = addParam(hidden(mpc::intParam("favText", "Fav Status", 0, kGenRange - 1, 0)));
        // 0.6.0: the librarian (two lists: SOURCE on the left, TARGET on the right)
        lCurParam_  = addParam(mpc::intParam("libLCursor", "Src Browse", 0, syx::kMaxCursor - 1, 0));
        lPageParam_ = addParam(mpc::intParam("libLPage", "Src Page", 0, syx::kMaxCursor / syx::kRows - 1, 0));
        rCurParam_  = addParam(mpc::intParam("libRCursor", "Tgt Browse", 0, syx::kMaxCursor - 1, 0));
        rPageParam_ = addParam(mpc::intParam("libRPage", "Tgt Page", 0, syx::kMaxCursor / syx::kRows - 1, 0));
        {
            static const char* const ids[kLibBtnCount] = {"libLOpen", "libROpen", "libCopy", "libMove", "libSwap",
                                                          "libDelete", "libRename", "libUndo", "libNew"};
            static const char* const names[kLibBtnCount] = {"Src Open", "Tgt Open", "Copy", "Move", "Swap",
                                                            "Delete", "Rename", "Undo", "New Bank"};
            for (int k = 0; k < kLibBtnCount; ++k) libBtnParam_[k] = addParam(mpc::boolParam(ids[k], names[k], false));
        }
        addPaneParams(lPane_, "libL", "Src");
        addPaneParams(rPane_, "libR", "Tgt");
        libStatusParam_ = addParam(hidden(mpc::intParam("libStatus", "Lib Status", 0, kGenRange - 1, 0)));
        // 1.0.0: the header's BANK and PATCH keys (every page): step through the saved banks
        for (int k = 0; k < kQuickCount; ++k)
        {
            static const char* const ids[kQuickCount] = {"qBankDown", "qBankUp", "qPatchDown", "qPatchUp"};
            static const char* const names[kQuickCount] = {"Bank -", "Bank +", "Patch -", "Patch +"};
            quickParam_[k] = addParam(mpc::boolParam(ids[k], names[k], false));
        }
        quickTextParam_ = addParam(hidden(mpc::intParam("qText", "Bank Pos", 0, kGenRange - 1, 0)));

        // ---- the factory banks as programs ------------------------------------------------------
        for (int p = 0; p < kNumFactory; ++p)
        {
            std::vector<float> values((size_t)kNumParams + 1);
            for (int i = 0; i < kNumParams; ++i)
                values[(size_t)i] = (float)(rawFromFactory(kParams[i], p) - kParams[i].offset);
            values[(size_t)kNumParams] = (float)p;   // the patch name
            addProgram(kFactory[p].name, std::move(values));
        }

        // ---- the saved banks (FAVORITES, then the user banks) as more programs, after the factory ones.
        //      The MPC reads the program list once, when it loads the plugin: banks made later show up the
        //      next time the plugin is loaded (and right away through BANK / PATCH and the BROWSER). ----
        {
            const std::string folder = mpc::detail::computePluginFolder();
            const std::string contentSyx = (folder.empty() ? std::string("Content") : folder + "/Content") + "/Syx";
            for (const syx::SavedBank& b : syx::listSavedBanks(syx::findDrives(contentSyx), contentSyx))
            {
                if (!b.positional) continue;               // the factory banks are programs already
                std::string tag = b.label == syx::kFavoritesLabel ? std::string("FAV") : b.label.substr(0, 9);
                for (const syx::Slot& sl : syx::loadSavedBank(b))
                {
                    if ((int)userProgs_.size() >= kMaxUserPrograms) break;
                    char name[64];
                    std::snprintf(name, sizeof name, "%s %03d %s", tag.c_str(), sl.prog + 1, sl.name.c_str());
                    UserProgram up;
                    std::memcpy(up.patch, sl.patch, 256);
                    std::memcpy(up.ext, sl.ext, kExtBytes);
                    up.name = name;
                    if (up.name.size() > 24) up.name.resize(24);
                    std::vector<float> values((size_t)kNumParams + 1);
                    for (int i = 0; i < kNumParams; ++i)
                    {
                        const ParamDef& d = kParams[i];
                        const int raw = d.src == kPatch ? sl.patch[d.index] : (d.index == 8 ? sl.ext[20] : sl.ext[d.index]);
                        values[(size_t)i] = (float)(raw - d.offset);
                    }
                    values[(size_t)kNumParams] = (float)(kNumFactory + (int)userProgs_.size());
                    addProgram(up.name.c_str(), std::move(values));
                    userProgs_.push_back(up);
                }
            }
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
        resync_.store(true, std::memory_order_release);   // the browser values just restored are not presses
    }

    // Browser input. The MPC delivers screen, data-wheel and Q-Link changes on whichever thread it likes
    // (0.3.0 only listened on the thread that last called process(), and the hardware never matched it),
    // so every thread is heard except the browser's own worker. The latest value of each navigation control
    // and a count of OPEN / BACK / RESCAN presses are kept in atomics (any number of writers, no lock);
    // the worker applies them. A project load sets these parameters too: loadExtraState() tells the
    // worker to take what is there as already done.
    void parameterChanged(int index, float plainValue) override
    {
        if (index < kNumParams || index == maxVoicesParam_ || index == nameParam_) return;
        if (workerRunning_.load(std::memory_order_acquire) && pthread_equal(pthread_self(), workerTid_)) return;
        const int v = (int)std::lround(plainValue);
        int nav = -1;
        if (index == curParam_) nav = kNavCursor;
        else if (index == pageParam_) nav = kNavPage;
        else if (index == letterParam_) nav = kNavLetter;
        else if (index == driveParam_) nav = kNavDrive;
        else if (index == lCurParam_) nav = kNavLCur;
        else if (index == lPageParam_) nav = kNavLPage;
        else if (index == rCurParam_) nav = kNavRCur;
        else if (index == rPageParam_) nav = kNavRPage;
        if (nav < 0)
            for (int k = 0; k < kQuickCount; ++k)
                if (index == quickParam_[k])
                {
                    quickCount_[k].fetch_add(1, std::memory_order_release);
                    received_.fetch_add(1, std::memory_order_relaxed);
                    return;
                }
        if (nav < 0)
            for (int k = 0; k < kLibBtnCount; ++k)
                if (index == libBtnParam_[k])
                {
                    libBtnCount_[k].fetch_add(1, std::memory_order_release);
                    received_.fetch_add(1, std::memory_order_relaxed);
                    return;
                }
        if (nav >= 0)
        {
            navVal_[nav].store(v, std::memory_order_relaxed);
            navSeq_[nav].fetch_add(1, std::memory_order_release);
        }
        else if (index == enterParam_) enterCount_.fetch_add(1, std::memory_order_release);
        else if (index == backParam_) backCount_.fetch_add(1, std::memory_order_release);
        else if (index == rescanParam_) rescanCount_.fetch_add(1, std::memory_order_release);
        else if (index == importParam_) importCount_.fetch_add(1, std::memory_order_release);
        else if (index == favParam_) favCount_.fetch_add(1, std::memory_order_release);
        else return;
        received_.fetch_add(1, std::memory_order_relaxed);
    }

    bool formatValue(int index, float plainValue, std::string& out) override
    {
        const int v = (int)std::lround(plainValue);
        if (index == nameParam_)
        {
            if (v >= 0 && v < kNumFactory) { out = kFactory[v].name; return true; }
            if (v >= kNumFactory && v < kNumFactory + (int)userProgs_.size()) { out = userProgs_[(size_t)(v - kNumFactory)].name; return true; }
            std::lock_guard<std::mutex> g(nameMutex_);
            out = loadedName_.empty() ? std::string("INIT") : loadedName_;
            return true;
        }
        if (index == favTextParam_)
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            out = favText_;
            return true;
        }
        if (index == quickTextParam_)
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            out = quickText_;
            return true;
        }
        if (index == libStatusParam_)
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            out = libStatus_;
            return true;
        }
        for (Pane* pn : {&lPane_, &rPane_})
        {
            if (index == pn->path || (index >= pn->rows[0] && index <= pn->rows[syx::kRows - 1]))
            {
                std::lock_guard<std::mutex> g(viewMutex_);
                out = index == pn->path ? pn->shown.path : pn->shown.rows[index - pn->rows[0]];
                return true;
            }
        }
        if (index == pathParam_ || index == statusParam_ || (index >= rowParam_[0] && index <= rowParam_[syx::kRows - 1]))
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            if (index == pathParam_) out = shown_.path;
            else if (index == statusParam_) out = shown_.status;
            else out = shown_.rows[index - rowParam_[0]];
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
        else if (prog != lastProgram_ && prog >= kNumFactory && prog < kNumFactory + (int)userProgs_.size())
        {
            const UserProgram& up = userProgs_[(size_t)(prog - kNumFactory)];
            std::memcpy(base_, up.patch, 256);
            std::memcpy(baseExt_, up.ext, kExtBytes);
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

    // ---- the patch browser's worker ------------------------------------------------------------------
    void workerLoop()
    {
        // (not mpc::contentPath(): its function-local static would register an exit-time destructor from
        // this thread, which outlives the library once the host unloads it)
        const std::string folder = mpc::detail::computePluginFolder();
        syx::FileBrowser fb((folder.empty() ? std::string("Content") : folder + "/Content") + "/Syx");
        workerTid_ = pthread_self();
        workerRunning_.store(true, std::memory_order_release);
        fb.rescan();
        syx::FileBrowser lb((folder.empty() ? std::string("Content") : folder + "/Content") + "/Syx");
        lb.rescan();
        syx::Library lib;
        lib.refresh(lb);
        unsigned seen[kNavCount], enters = 0, backs = 0, rescans = 0, imports = 0, favs = 0;
        unsigned libSeen[kLibBtnCount] = {};
        unsigned quickSeen[kQuickCount] = {};
        QuickNav qn(folder.empty() ? std::string("Content/Syx") : folder + "/Content/Syx");
        auto favShownAt = std::chrono::steady_clock::now();
        bool favShown = false;
        auto sync = [&] {
            for (int k = 0; k < kNavCount; ++k) seen[k] = navSeq_[k].load(std::memory_order_acquire);
            enters = enterCount_.load(std::memory_order_acquire);
            backs = backCount_.load(std::memory_order_acquire);
            rescans = rescanCount_.load(std::memory_order_acquire);
            imports = importCount_.load(std::memory_order_acquire);
            favs = favCount_.load(std::memory_order_acquire);
            for (int k = 0; k < kLibBtnCount; ++k) libSeen[k] = libBtnCount_[k].load(std::memory_order_acquire);
            for (int k = 0; k < kQuickCount; ++k) quickSeen[k] = quickCount_[k].load(std::memory_order_acquire);
        };
        sync();
        publish(fb, true);
        publishLibrary(lb, lib, true);
        while (!quit_.load(std::memory_order_acquire))
        {
            if (resync_.exchange(false, std::memory_order_acq_rel)) sync();
            bool changed = false, libChanged = false, filesChanged = false;
            const unsigned rs = rescanCount_.load(std::memory_order_acquire);
            if (rs != rescans) { rescans = rs; fb.clearNote(); fb.rescan(); changed = filesChanged = true; }
            // navigation first (drive, letter, page, cursor), then BACK, then OPEN: "turn, then push"
            static const int order[kNavCount] = {kNavDrive, kNavLetter, kNavPage, kNavCursor,
                                                 kNavLPage, kNavLCur, kNavRPage, kNavRCur};
            for (int k : order)
            {
                const unsigned q = navSeq_[k].load(std::memory_order_acquire);
                if (q == seen[k]) continue;
                seen[k] = q;
                const int v = navVal_[k].load(std::memory_order_relaxed);
                if (v == lastPub_[k]) continue;          // the host echoing what the browser showed
                if (k >= kNavLCur)
                {
                    lb.clearNote();
                    if (!lib.renaming()) lib.clearNote();
                    switch (k)
                    {
                        case kNavLCur:  lb.setCursor(v); break;
                        case kNavLPage: lb.page(v); break;
                        case kNavRCur:  lib.setCursor(v); break;
                        case kNavRPage: lib.page(v); break;
                    }
                    libChanged = true;
                    continue;
                }
                fb.clearNote();
                switch (k)
                {
                    case kNavCursor: fb.setCursor(v); break;
                    case kNavPage:   fb.page(v); break;
                    case kNavLetter: fb.letter(v); break;
                    case kNavDrive:  fb.jumpToDrive(v); break;
                }
                changed = true;
            }
            const unsigned bk = backCount_.load(std::memory_order_acquire);
            for (; backs != bk; ++backs) { fb.clearNote(); fb.back(); changed = true; }
            const unsigned en = enterCount_.load(std::memory_order_acquire);
            for (; enters != en; ++enters)
            {
                fb.clearNote();
                if (const syx::Slot* sl = fb.enter()) loadSlot(*sl);
                changed = true;
            }
            // IMPORT last: it acts on where the turns and pushes above left the cursor
            const unsigned im = importCount_.load(std::memory_order_acquire);
            if (im != imports)
            {
                imports = im;                       // one import for a burst of presses
                publishNote(fb, "Importing...");
                fb.importBank();
                changed = filesChanged = true;
            }
            // the ♥ key: store the sound as it sounds now (the parameters over the loaded patch)
            const unsigned fv = favCount_.load(std::memory_order_acquire);
            if (fv != favs)
            {
                favs = fv;                          // one store for a burst of presses
                setFavText("SAVING...");
                // a patch just loaded reaches base_ on the audio thread's next block
                for (int i = 0; i < 50 && browserPending_.load(std::memory_order_acquire); ++i)
                    std::this_thread::sleep_for(std::chrono::milliseconds(2));
                uint8_t patch[256], ext[kExtBytes];
                composeFromParams(patch, ext);
                setFavText(fb.storeFavorite(patch, ext));
                favShown = true;
                favShownAt = std::chrono::steady_clock::now();
                changed = filesChanged = true;      // the FAVORITES list may have changed
            }
            // the librarian's pushes and keys, in the order of the list (opening first)
            for (int k = 0; k < kLibBtnCount; ++k)
            {
                const unsigned c = libBtnCount_[k].load(std::memory_order_acquire);
                const bool pushKey = k == kLibLOpen || k == kLibROpen || k == kLibRename || k == kLibDelete;
                // pushes and the rename keys count every press; the others act once per burst
                for (; libSeen[k] != c; ++libSeen[k])
                {
                    if (!pushKey) libSeen[k] = c - 1;
                    if (k != kLibROpen || !lib.renaming()) lib.clearNote();
                    lb.clearNote();
                    const syx::Slot* sl = nullptr;
                    switch (k)
                    {
                        case kLibLOpen:  sl = lb.enter(); break;
                        case kLibROpen:  sl = lib.enter(lb); break;
                        case kLibCopy:   lib.copy(lb, false); break;
                        case kLibMove:   lib.copy(lb, true); break;
                        case kLibSwap:   lib.swap(lb); break;
                        case kLibDelete: lib.remove(lb); break;
                        case kLibRename: lib.rename(lb); break;
                        case kLibUndo:   lib.undo(lb); break;
                        case kLibNew:    lib.newBank(lb); break;
                    }
                    if (sl) loadSlot(*sl);
                    if (k >= kLibCopy) { fb.rescan(); fb.reloadOpen(); changed = true; }
                    libChanged = true;
                }
            }
            // the header's BANK - / + and PATCH - / + keys: every press counts
            for (int k = 0; k < kQuickCount; ++k)
            {
                const unsigned c = quickCount_[k].load(std::memory_order_acquire);
                for (; quickSeen[k] != c; ++quickSeen[k])
                {
                    const syx::Slot* sl = nullptr;
                    switch (k)
                    {
                        case kQBankDown:  sl = qn.bank(-1); break;
                        case kQBankUp:    sl = qn.bank(+1); break;
                        case kQPatchDown: sl = qn.patch(-1); break;
                        case kQPatchUp:   sl = qn.patch(+1); break;
                    }
                    if (sl) loadSlot(*sl);
                    setQuickText(qn.text());
                }
            }
            if (filesChanged)   // IMPORT and FAV write files the librarian shows
            {
                lb.rescan();
                lb.reloadOpen();
                lib.refresh(lb);
                libChanged = true;
            }
            if (favShown && std::chrono::steady_clock::now() - favShownAt > std::chrono::seconds(4))
            {
                setFavText("");
                favShown = false;
            }
            if (libChanged) publishLibrary(lb, lib, false);
            if (changed || received_.load(std::memory_order_relaxed) != shownReceived_) publish(fb, false);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    // put a parameter to `plain` and tell the host, if it is not there already
    void put(int i, float plain)
    {
        if (getInt(i) == (int)plain) return;
        set(i, plain);
        notifyHostParameterChanged(i);
    }

    // ---- the librarian's two lists ---------------------------------------------------------------------
    struct Pane
    {
        int hi = 0, path = 0;
        int rows[syx::kRows] = {}, icons[syx::kRows] = {};
        syx::View shown;
    };

    void addPaneParams(Pane& pn, const std::string& id, const std::string& name)
    {
        pn.hi = addParam(hidden(mpc::intParam((id + "Highlight").c_str(), (name + " Sel").c_str(), 0, syx::kRows, syx::kRows)));
        for (int r = 0; r < syx::kRows; ++r)
            pn.rows[r] = addParam(hidden(mpc::intParam((id + "Row" + std::to_string(r + 1)).c_str(),
                                                       (name + " Row " + std::to_string(r + 1)).c_str(), 0, kGenRange - 1, 0)));
        for (int r = 0; r < syx::kRows; ++r)
            pn.icons[r] = addParam(hidden(mpc::intParam((id + "Icon" + std::to_string(r + 1)).c_str(),
                                                        (name + " Icon " + std::to_string(r + 1)).c_str(), 0, 5, 0)));
        pn.path = addParam(hidden(mpc::intParam((id + "Path").c_str(), (name + " Path").c_str(), 0, kGenRange - 1, 0)));
    }

    void bumpGen(int i)
    {
        gen_ = (gen_ + 1) % kGenRange;
        set(i, (float)gen_);
        notifyHostParameterChanged(i);
    }

    void publishPane(Pane& pn, const syx::View& v, bool all)
    {
        syx::View old;
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            old = pn.shown;
            pn.shown = v;
        }
        for (int r = 0; r < syx::kRows; ++r)
        {
            if (all || v.rows[r] != old.rows[r]) bumpGen(pn.rows[r]);
            put(pn.icons[r], (float)(int)v.icons[r]);
        }
        if (all || v.path != old.path) bumpGen(pn.path);
        put(pn.hi, (float)v.highlight);
    }

    void publishLibrary(const syx::FileBrowser& lb, const syx::Library& lib, bool all)
    {
        const syx::View lv = lb.view(), rv = lib.view();
        publishPane(lPane_, lv, all);
        publishPane(rPane_, rv, all);
        // one status line: the right list's (it carries the operations' messages), or the left's note
        std::string st = rv.status;
        if (lv.status.compare(0, 6, "WRITE ") == 0) st = lv.status;
        bool bump = all;
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            if (libStatus_ != st) { libStatus_ = st; bump = true; }
        }
        if (bump) bumpGen(libStatusParam_);
        lastPub_[kNavLCur] = lv.cursor;
        lastPub_[kNavLPage] = lb.pageOf();
        lastPub_[kNavRCur] = lib.cursor();
        lastPub_[kNavRPage] = lib.pageOf();
        put(lCurParam_, (float)lastPub_[kNavLCur]);
        put(lPageParam_, (float)lastPub_[kNavLPage]);
        put(rCurParam_, (float)lastPub_[kNavRCur]);
        put(rPageParam_, (float)lastPub_[kNavRPage]);
    }

    // The header's bank stepper: FAVORITES, the user banks and the factory banks, one after the other.
    // The list is read again on every BANK press (banks made or imported since then are in it).
    class QuickNav
    {
    public:
        explicit QuickNav(std::string contentSyx) : contentSyx_(std::move(contentSyx)) {}

        const syx::Slot* bank(int d)
        {
            const std::string was = idx_ >= 0 && idx_ < (int)banks_.size() ? banks_[(size_t)idx_].path : std::string();
            banks_ = syx::listSavedBanks(syx::findDrives(contentSyx_), contentSyx_);
            if (banks_.empty()) { idx_ = -1; slots_.clear(); return nullptr; }
            int at = -1;
            for (int i = 0; i < (int)banks_.size(); ++i) if (banks_[(size_t)i].path == was) at = i;
            const int n = (int)banks_.size();
            // from nothing, BANK + goes to the first bank and BANK - to the last
            for (int tries = 0; tries < n; ++tries)
            {
                at = at < 0 ? (d > 0 ? 0 : n - 1) : ((at + d) % n + n) % n;
                slots_ = syx::loadSavedBank(banks_[(size_t)at]);
                if (!slots_.empty()) break;              // skip an empty bank
            }
            idx_ = at;
            cur_ = 0;
            return slots_.empty() ? nullptr : &slots_[0];
        }

        const syx::Slot* patch(int d)
        {
            if (idx_ < 0)
            {
                const syx::Slot* s = bank(+1);
                if (!s || d > 0) return s;
            }
            else slots_ = syx::loadSavedBank(banks_[(size_t)idx_]);   // it may have changed (librarian)
            if (slots_.empty()) return nullptr;
            const int n = (int)slots_.size();
            cur_ = ((cur_ + d) % n + n) % n;
            return &slots_[(size_t)cur_];
        }

        std::string text() const
        {
            if (idx_ < 0 || slots_.empty()) return "No saved banks";
            char buf[64];
            std::snprintf(buf, sizeof buf, "%s  %03d", banks_[(size_t)idx_].label.c_str(), slots_[(size_t)cur_].prog + 1);
            return syx::fitMiddle(buf);
        }

    private:
        std::string contentSyx_;
        std::vector<syx::SavedBank> banks_;
        std::vector<syx::Slot> slots_;
        int idx_ = -1, cur_ = 0;
    };

    void setQuickText(const std::string& t)
    {
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            if (quickText_ == t) return;
            quickText_ = t;
        }
        bumpGen(quickTextParam_);
    }

    // The message beside the ♥ key on the header.
    void setFavText(const std::string& t)
    {
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            if (favText_ == t) return;
            favText_ = t;
        }
        gen_ = (gen_ + 1) % kGenRange;
        set(favTextParam_, (float)gen_);
        notifyHostParameterChanged(favTextParam_);
    }

    // Show a message on the status line at once (before a slow step such as writing a bank).
    void publishNote(const syx::FileBrowser& fb, const char* text)
    {
        syx::View v = fb.view();
        v.status = text;
        syx::View old;
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            old = shown_;
            shown_.status = v.status;
        }
        if (old.status != v.status)
        {
            gen_ = (gen_ + 1) % kGenRange;
            set(statusParam_, (float)gen_);
            notifyHostParameterChanged(statusParam_);
        }
    }

    // Show the browser's state: only what changed is sent to the host.
    void publish(const syx::FileBrowser& fb, bool all)
    {
        syx::View v = fb.view();
        // test builds: how many browser commands reached the plugin (tells a dead input from a dead display)
        shownReceived_ = received_.load(std::memory_order_relaxed);
        v.status += "  #" + std::to_string(shownReceived_ % 1000);
        syx::View old;
        {
            std::lock_guard<std::mutex> g(viewMutex_);
            old = shown_;
            shown_ = v;
        }
        auto bump = [this](int i) {
            gen_ = (gen_ + 1) % kGenRange;
            set(i, (float)gen_);
            notifyHostParameterChanged(i);
        };
        for (int r = 0; r < syx::kRows; ++r)
        {
            if (all || v.rows[r] != old.rows[r]) bump(rowParam_[r]);
            put(iconParam_[r], (float)(int)v.icons[r]);
        }
        if (all || v.path != old.path) bump(pathParam_);
        if (all || v.status != old.status) bump(statusParam_);
        put(hiParam_, (float)v.highlight);
        // keep the navigation controls in step with the cursor (no jump when one of them is turned next)
        lastPub_[kNavCursor] = v.cursor;
        lastPub_[kNavPage] = fb.pageOf();
        lastPub_[kNavLetter] = fb.letterAtCursor();
        lastPub_[kNavDrive] = std::min(fb.driveIndex(), kMaxDrives - 1);
        put(curParam_, (float)lastPub_[kNavCursor]);
        put(pageParam_, (float)lastPub_[kNavPage]);
        put(letterParam_, (float)lastPub_[kNavLetter]);
        put(driveParam_, (float)lastPub_[kNavDrive]);
    }

    void loadSlot(const syx::Slot& sl)
    {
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
        const int firstLoad = kNumFactory + (int)userProgs_.size();
        loadCount_ = (loadCount_ + 1) % (kNameRange - firstLoad);
        set(nameParam_, (float)(firstLoad + loadCount_));
        for (int i = 0; i <= kNumParams; ++i) notifyHostParameterChanged(i);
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

    static constexpr int kNameRange = 4096;
    static constexpr int kMaxUserPrograms = 1536;
    struct UserProgram { uint8_t patch[256]; uint8_t ext[kExtBytes]; std::string name; };
    std::vector<UserProgram> userProgs_;   // set in the constructor, read only afterwards
    enum { kQBankDown, kQBankUp, kQPatchDown, kQPatchUp, kQuickCount };
    int quickParam_[kQuickCount] = {}, quickTextParam_ = 0;
    std::atomic<unsigned> quickCount_[kQuickCount] = {};
    std::string quickText_;
    static constexpr int kMaxDrives = 16;
    static constexpr int kGenRange = 1024;
    enum { kNavCursor, kNavPage, kNavLetter, kNavDrive, kNavLCur, kNavLPage, kNavRCur, kNavRPage, kNavCount };
    enum { kLibLOpen, kLibROpen, kLibCopy, kLibMove, kLibSwap, kLibDelete, kLibRename, kLibUndo, kLibNew, kLibBtnCount };

    int nameParam_ = 0, maxVoicesParam_ = 0;
    int curParam_ = 0, pageParam_ = 0, letterParam_ = 0, driveParam_ = 0, enterParam_ = 0, backParam_ = 0,
        rescanParam_ = 0, hiParam_ = 0, pathParam_ = 0, statusParam_ = 0, importParam_ = 0, favParam_ = 0, favTextParam_ = 0;
    int rowParam_[syx::kRows] = {}, iconParam_[syx::kRows] = {};

    // browser (worker thread; the shown view is also read by formatValue on the UI thread)
    std::thread worker_;
    std::atomic<bool> quit_{false};
    std::atomic<int> navVal_[kNavCount] = {};
    std::atomic<unsigned> navSeq_[kNavCount] = {};
    std::atomic<unsigned> enterCount_{0}, backCount_{0}, rescanCount_{0}, importCount_{0}, favCount_{0}, received_{0};
    std::atomic<bool> resync_{false}, workerRunning_{false};
    pthread_t workerTid_{};
    int lastPub_[kNavCount] = {-1, -1, -1, -1, -1, -1, -1, -1};
    int lCurParam_ = 0, lPageParam_ = 0, rCurParam_ = 0, rPageParam_ = 0, libStatusParam_ = 0;
    int libBtnParam_[kLibBtnCount] = {};
    std::atomic<unsigned> libBtnCount_[kLibBtnCount] = {};
    Pane lPane_, rPane_;
    std::string libStatus_;
    unsigned shownReceived_ = 0;
    std::mutex viewMutex_, nameMutex_;
    syx::View shown_;
    std::string favText_;
    std::string loadedName_;
    int gen_ = 0, loadCount_ = 0;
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
