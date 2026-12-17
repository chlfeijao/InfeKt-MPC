// SPDX-License-Identifier: GPL-3.0-only
//
// Infekted TI: the .syx patch browser (file side). Finds the MPC's drives, lists the .syx files on
// one drive, and reads the Virus single patches in a file.
//
// File format (the same files InfeKt-FM1 reads and writes):
//   * a Virus single dump: F0 00 20 33 01 dd 10 bank prog <256 data bytes> checksum F7 (267 bytes);
//     the checksum is the low 7 bits of the sum of bytes 5..264 (some editors add 0x54: also taken);
//   * optionally followed by InfeKt's shimmer extension for the same bank/program:
//     F0 7D 49 58 ver bank prog n <n bytes: 8 values, 12 routes, W GLIDE> checksum F7;
//   * a Virus TI / TI2 / Snow single: F0 00 20 33 01 dd 10 bank prog <256 bytes, pages A+B> cs1
//     <256 bytes, pages C+D> cs2 F7 (524 bytes). Pages A+B use the A/B/C layout, so they are what the
//     engine plays; pages C+D (TI-only: wavetable / hypersaw / grain oscillator models, TI effects,
//     extra matrix destinations) have no equivalent and are dropped. TI patches from OS "D2" on keep
//     the arpeggiator mode in page B 15 instead of B 1: it is moved back. The version byte becomes
//     C's (7), so the engine reads the patch with the classic rules. Real TI banks also hold singles of
//     other lengths (518..536 bytes seen in a Virus Control bank); like the TI itself, the first 256
//     data bytes are taken from any single dump at least 267 bytes long.
//   * the same frames inside a Standard MIDI File (.mid, as Virus Control saves banks): a sysex event
//     there is F0 <length as a variable-length number> <data ... F7>; the length is skipped.
//   * or a raw file of 256-byte patches (no F0), up to 128 of them.
//   Multi dumps and other frames are skipped. A file holds at most 128 singles here.
//
// Everything here allocates and reads files: call it only from the browser's worker thread.

#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>

namespace syx {

constexpr int kPatchBytes = 256;
constexpr int kExtBytes = 21;          // 8 shimmer values, 12 routes, W GLIDE
constexpr int kMaxSlots = 128;
constexpr int kMaxFiles = 1024;

// The extension's values when a patch has none (the FM-1's defaults: no route, W GLIDE 5).
constexpr uint8_t kExtDefaults[kExtBytes] = {0, 0, 100, 64, 0, 0, 0, 57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 5};
// The patch bytes that can carry a shimmer destination, and the panel's "shimmer target" values.
constexpr uint8_t kRouteBytes[12] = {193, 196, 198, 201, 203, 205, 232, 235, 238, 207, 209, 139};
constexpr uint8_t kPanelBase = 200;
constexpr uint8_t kLfo3Off = 3;

struct Slot
{
    std::string name;             // "001 Name"
    uint8_t patch[kPatchBytes];
    uint8_t ext[kExtBytes];
    int prog = -1;                // the program number in the dump (-1: a raw file)
};

struct Drive
{
    std::string label;            // shown on the screen
    std::string path;             // folder searched (recursively)
};

inline std::string patchName(const uint8_t* patch)
{
    std::string s;
    for (int i = 240; i < 250; ++i)
    {
        const int c = patch[i] & 0x7F;
        s.push_back(c >= 32 && c < 127 ? (char)c : ' ');
    }
    while (!s.empty() && s.back() == ' ') s.pop_back();
    while (!s.empty() && s.front() == ' ') s.erase(s.begin());
    return s.empty() ? std::string("(no name)") : s;
}

inline bool endsWithSyx(const std::string& n)
{
    if (n.size() < 5) return false;
    std::string e = n.substr(n.size() - 4);
    for (char& c : e) c = (char)((c >= 'A' && c <= 'Z') ? c + 32 : c);
    return e == ".syx" || e == ".mid";
}

constexpr uint8_t kVersionC = 7;
constexpr uint8_t kVersionD2 = 0x0C;

// A single's 256 bytes as the engine plays them, from a classic (267-byte) or TI (524-byte) frame.
inline void singleFromFrame(const std::vector<uint8_t>& f, uint8_t* patch)
{
    std::memcpy(patch, &f[9], kPatchBytes);
    if (f.size() != 267)   // a TI-family single (524 bytes; files from Virus Control also hold 518..536)
    {
        if (patch[0] >= kVersionD2) patch[128 + 1] = patch[128 + 15];   // arp mode: TI page B 15 -> B 1
        // filter 1 mode: the TI's analog modes are 1, 2, 3 and 4 poles (4..7); the engine has 2 and 4 poles
        // (5, 7) and reads 4 as mute and 6 as bypass, so 1 pole -> 2 poles and 3 poles -> 4 poles
        if (patch[51] == 4) patch[51] = 5;
        else if (patch[51] == 6) patch[51] = 7;
        patch[0] = kVersionC;
    }
}

inline bool isDir(const std::string& p)
{
    struct stat st;
    return ::stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

inline std::vector<std::string> listDir(const std::string& path)
{
    std::vector<std::string> out;
    if (DIR* d = ::opendir(path.c_str()))
    {
        while (dirent* e = ::readdir(d))
        {
            const std::string n = e->d_name;
            if (n.empty() || n[0] == '.') continue;   // ".", "..", hidden files and macOS "._" files
            out.push_back(n);
        }
        ::closedir(d);
    }
    std::sort(out.begin(), out.end(), [](const std::string& a, const std::string& b) {
        const size_t n = std::min(a.size(), b.size());
        for (size_t i = 0; i < n; ++i)
        {
            char x = a[i], y = b[i];
            if (x >= 'A' && x <= 'Z') x = (char)(x + 32);
            if (y >= 'A' && y <= 'Z') y = (char)(y + 32);
            if (x != y) return x < y;
        }
        return a.size() < b.size();
    });
    return out;
}

// The drives: the plugin's own Content/Syx folder first (the factory banks), then every volume
// the MPC has mounted under /media (internal storage, SD card, USB sticks, the extra SSD).
inline std::vector<Drive> findDrives(const std::string& contentSyx)
{
    std::vector<Drive> d;
    if (isDir(contentSyx)) d.push_back({"INFEKTED", contentSyx});
    for (const char* root : {"/media", "/mnt", "/run/media"})
    {
        for (const std::string& n : listDir(root))
        {
            const std::string p = std::string(root) + "/" + n;
            if (!isDir(p)) continue;
            if (std::string(root) == "/run/media")   // /run/media/<user>/<volume>
            {
                for (const std::string& v : listDir(p))
                    if (isDir(p + "/" + v)) d.push_back({v, p + "/" + v});
                continue;
            }
            d.push_back({n, p});
        }
    }
    return d;
}

// One folder's sub-folders and .syx files (each sorted by name), as a file manager lists them.
inline void listFolder(const std::string& dir, std::vector<std::string>& dirs, std::vector<std::string>& files)
{
    dirs.clear();
    files.clear();
    for (const std::string& n : listDir(dir))
    {
        if ((int)(dirs.size() + files.size()) >= kMaxFiles) break;
        const std::string full = dir + "/" + n;
        if (endsWithSyx(n)) files.push_back(n);
        else if (isDir(full)) dirs.push_back(n);
    }
}

inline bool readAll(const std::string& path, std::vector<uint8_t>& out)
{
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    out.clear();
    uint8_t buf[16384];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0)
    {
        out.insert(out.end(), buf, buf + n);
        if (out.size() > (8u << 20)) break;    // no .syx bank is this big
    }
    std::fclose(f);
    return true;
}

// The singles in a .syx file (or a raw patch file), with their shimmer extensions applied.
inline std::vector<Slot> parse(const std::vector<uint8_t>& data)
{
    std::vector<Slot> slots;
    if (data.empty()) return slots;

    const bool raw = data[0] != 0xF0 && data.size() % kPatchBytes == 0 &&
                     std::all_of(data.begin(), data.end(), [](uint8_t c) { return c < 0x80; });
    if (raw)
    {
        for (size_t off = 0; off < data.size() && (int)slots.size() < kMaxSlots; off += kPatchBytes)
        {
            Slot s;
            std::memcpy(s.patch, &data[off], kPatchBytes);
            std::memcpy(s.ext, kExtDefaults, kExtBytes);
            slots.push_back(s);
        }
    }
    else
    {
        struct Ext { uint8_t bank, prog; uint8_t v[kExtBytes]; };
        std::vector<Ext> exts;
        std::vector<std::pair<uint16_t, size_t>> singles;   // (bank << 8 | prog, offset of the data)
        std::vector<uint8_t> f;
        bool active = false;
        auto frameDone = [&](size_t endOffset) {
            (void)endOffset;
            if (f.size() >= 267 && f.size() <= 1024 && f[1] == 0x00 && f[2] == 0x20 && f[3] == 0x33 && f[4] == 0x01 &&
                f[6] == 0x10)
            {
                Slot s;
                singleFromFrame(f, s.patch);
                std::memcpy(s.ext, kExtDefaults, kExtBytes);
                s.name = std::to_string(((unsigned)f[7] << 8) | f[8]);   // key, replaced below
                s.prog = f[8];
                slots.push_back(s);
            }
            else if (f.size() >= 10 && f[1] == 0x7D && f[2] == 0x49 && f[3] == 0x58 && f[4] >= 1)
            {
                const int n = f[7];
                if (n <= kExtBytes && f.size() == (size_t)(10 + n))
                {
                    unsigned sum = 0;
                    for (int i = 4; i < 8 + n; ++i) sum += f[(size_t)i];
                    if ((sum & 0x7F) == f[(size_t)(8 + n)])
                    {
                        Ext e;
                        e.bank = f[5];
                        e.prog = f[6];
                        std::memcpy(e.v, kExtDefaults, kExtBytes);
                        for (int i = 0; i < n; ++i) e.v[i] = f[(size_t)(8 + i)] & 0x7F;
                        exts.push_back(e);
                    }
                }
            }
        };
        for (size_t i = 0; i < data.size() && (int)slots.size() < kMaxSlots; ++i)
        {
            const uint8_t c = data[i];
            if (c == 0xF0)
            {
                f.clear();
                f.push_back(c);
                active = true;
                // inside a .mid file: F0 is followed by the event length (variable-length: bytes with the top
                // bit set, then one without). A plain dump goes on with a manufacturer id (< 0x80).
                if (i + 1 < data.size() && (data[i + 1] & 0x80))
                {
                    size_t j = i + 1;
                    while (j < data.size() && (data[j] & 0x80) && j - i < 5) ++j;
                    i = j;   // the last length byte (top bit clear) is skipped by the loop's ++i
                }
            }
            else if (active && c == 0xF7) { f.push_back(c); frameDone(i); active = false; }
            else if (active && c >= 0xF8) continue;            // realtime bytes inside a dump
            else if (active && (c & 0x80)) active = false;     // a status byte ends a broken frame
            else if (active) f.push_back(c);
        }
        for (Slot& s : slots)
        {
            const unsigned key = (unsigned)std::stoul(s.name);
            for (const Ext& e : exts)
                if (((unsigned)e.bank << 8 | e.prog) == key)
                {
                    std::memcpy(s.ext, e.v, kExtBytes);
                    for (int r = 0; r < 12; ++r) if (s.ext[8 + r] > 2) s.ext[8 + r] = 0;
                    s.ext[20] &= 0x0F;
                    break;
                }
            // a panel shimmer destination is stored as "off" plus the route in the extension
            for (int r = 0; r < 12; ++r)
            {
                const uint8_t b = kRouteBytes[r];
                const uint8_t v = s.patch[b];
                if (v < kPanelBase || v > kPanelBase + 1) continue;
                if (s.ext[8 + r] == 0) s.ext[8 + r] = (uint8_t)(v - kPanelBase + 1);
                s.patch[b] = r == 11 ? kLfo3Off : 0;
            }
        }
    }
    for (size_t i = 0; i < slots.size(); ++i)
    {
        char num[16];
        std::snprintf(num, sizeof num, "%03d ", (int)i + 1);
        slots[i].name = std::string(num) + patchName(slots[i].patch);
    }
    return slots;
}

} // namespace syx
