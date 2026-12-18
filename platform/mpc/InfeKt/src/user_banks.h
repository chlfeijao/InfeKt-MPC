// SPDX-License-Identifier: GPL-3.0-only
//
// Infekt-TI: the user's own data (user banks now, favorites next), kept on a drive the MPC mounts.
//
//   <drive>/INFEKT-TI FAV/            the data folder (the name Carlos chose), at the root of a drive
//   <drive>/INFEKT-TI FAV/USER BANKS/ one .syx file per imported bank
//   <drive>/INFEKT-TI FAV/FAVORITES.syx  128 favorite positions (program number = position - 1;
//                                       an empty position has no single in the file)
//
// Where: the first drive that already has the data folder; otherwise it is created on the drive the
// imported file came from, or (for the plugin's own factory banks) on the first drive whose name has
// "SSD" in it, then the first mounted drive. Creating the folder by hand on a drive picks that drive.
//
// File format: standard Virus C single dumps (F0 00 20 33 01 10 10 01 prog <256 bytes> cs F7, bank A,
// programs 0..127), each followed by InfeKt's shimmer extension frame when the patch has one
// (F0 7D 49 58 01 01 prog n <n bytes> cs F7). Other editors and a real Virus read the singles and skip
// the extension. Virus TI patches are stored as the engine plays them (pages A/B, see syx_browser.h):
// the original file is never changed.
//
// Writes are atomic: the bank goes to a hidden temporary file in the same folder, is flushed to the
// disk, read back and checked, and only then renamed over its final name. A power cut or a full drive
// leaves either the old file or nothing, never half a bank.
//
// Everything here touches files: call it only from the browser's worker thread.

#pragma once

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "syx_browser.h"

namespace syx {

constexpr const char* kDataFolder = "INFEKT-TI FAV";
constexpr const char* kLegacyDataFolder = "INFECTED TI FAV";   // the name used before 1.0.0 (still read)
constexpr const char* kUserBanksFolder = "USER BANKS";
constexpr const char* kUserBanksLabel = "USER BANKS";
constexpr const char* kFavoritesFile = "FAVORITES.syx";
constexpr const char* kFavoritesLabel = "FAVORITES";
constexpr int kFavSlots = 128;

inline bool sameNoCase(const std::string& a, const std::string& b)
{
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
    {
        char x = a[i], y = b[i];
        if (x >= 'a' && x <= 'z') x = (char)(x - 32);
        if (y >= 'a' && y <= 'z') y = (char)(y - 32);
        if (x != y) return false;
    }
    return true;
}

// The data folder's name as it is on `drivePath` (any letter case), or "" if the drive has none.
inline std::string dataFolderOn(const std::string& drivePath)
{
    for (const std::string& n : listDir(drivePath))
        if ((sameNoCase(n, kDataFolder) || sameNoCase(n, kLegacyDataFolder)) && isDir(drivePath + "/" + n))
            return drivePath + "/" + n;
    return std::string();
}

// The existing data folder on any mounted drive (not the plugin's own folder), or "".
inline std::string findDataRoot(const std::vector<Drive>& drives, const std::string& contentSyx)
{
    for (const Drive& d : drives)
    {
        if (d.path == contentSyx) continue;
        const std::string p = dataFolderOn(d.path);
        if (!p.empty()) return p;
    }
    return std::string();
}

inline std::string userBanksIn(const std::string& dataRoot)
{
    if (dataRoot.empty()) return std::string();
    for (const std::string& n : listDir(dataRoot))
        if (sameNoCase(n, kUserBanksFolder) && isDir(dataRoot + "/" + n)) return dataRoot + "/" + n;
    return std::string();
}

// The drive to create the data folder on, when no drive has it yet.
inline std::string chooseDataDrive(const std::vector<Drive>& drives, const std::string& contentSyx,
                                   const std::string& sourceDrive)
{
    if (!sourceDrive.empty() && sourceDrive != contentSyx) return sourceDrive;
    for (const Drive& d : drives)
    {
        if (d.path == contentSyx) continue;
        std::string up = d.label;
        for (char& c : up) if (c >= 'a' && c <= 'z') c = (char)(c - 32);
        if (up.find("SSD") != std::string::npos) return d.path;
    }
    for (const Drive& d : drives)
        if (d.path != contentSyx && d.label != kUserBanksLabel) return d.path;
    return std::string();
}

inline bool makeDir(const std::string& p, std::string& err)
{
    if (isDir(p)) return true;
    if (::mkdir(p.c_str(), 0775) == 0 || errno == EEXIST) return true;
    err = std::strerror(errno);
    return false;
}

// One Virus C single dump (267 bytes) for bank A, program `prog`.
inline void appendSingle(std::vector<uint8_t>& out, int prog, const uint8_t* patch)
{
    const size_t start = out.size();
    out.insert(out.end(), {0xF0, 0x00, 0x20, 0x33, 0x01, 0x10, 0x10, 0x01, (uint8_t)(prog & 0x7F)});
    for (int i = 0; i < kPatchBytes; ++i) out.push_back(patch[i] & 0x7F);
    unsigned sum = 0;
    for (size_t i = start + 5; i < out.size(); ++i) sum += out[i];
    out.push_back((uint8_t)(sum & 0x7F));
    out.push_back(0xF7);
}

// InfeKt's shimmer extension for bank A, program `prog` (only when it is not the defaults).
inline void appendExt(std::vector<uint8_t>& out, int prog, const uint8_t* ext)
{
    if (std::memcmp(ext, kExtDefaults, kExtBytes) == 0) return;
    const size_t start = out.size();
    out.insert(out.end(), {0xF0, 0x7D, 0x49, 0x58, 0x01, 0x01, (uint8_t)(prog & 0x7F), (uint8_t)kExtBytes});
    for (int i = 0; i < kExtBytes; ++i) out.push_back(ext[i] & 0x7F);
    unsigned sum = 0;
    for (size_t i = start + 4; i < out.size(); ++i) sum += out[i];
    out.push_back((uint8_t)(sum & 0x7F));
    out.push_back(0xF7);
}

inline std::vector<uint8_t> encodeBank(const std::vector<Slot>& slots)
{
    std::vector<uint8_t> out;
    out.reserve(slots.size() * 300);
    for (size_t i = 0; i < slots.size() && (int)i < kMaxSlots; ++i)
    {
        appendSingle(out, (int)i, slots[i].patch);
        appendExt(out, (int)i, slots[i].ext);
    }
    return out;
}

// A file name the FAT/exFAT drives of the MPC accept, from a bank's name.
inline std::string cleanFileName(std::string n)
{
    std::string out;
    for (char c : n)
    {
        if ((unsigned char)c < 32 || std::strchr("\\/:*?\"<>|", c)) c = '_';
        out.push_back(c);
    }
    while (!out.empty() && (out.back() == ' ' || out.back() == '.')) out.pop_back();
    while (!out.empty() && out.front() == ' ') out.erase(out.begin());
    if (out.size() > 60) out.resize(60);
    return out.empty() ? std::string("Bank") : out;
}

// "<dir>/<base>.syx", or "<dir>/<base> (2).syx" and so on if that name is taken.
inline std::string freeName(const std::string& dir, const std::string& base)
{
    const std::vector<std::string> names = listDir(dir);
    auto taken = [&](const std::string& n) {
        for (const std::string& x : names) if (sameNoCase(x, n)) return true;
        return false;
    };
    std::string n = base + ".syx";
    for (int k = 2; taken(n) && k < 1000; ++k) n = base + " (" + std::to_string(k) + ").syx";
    return n;
}

// Write `bytes` to `dir/name` atomically and check it by reading it back. "" on success, else the reason.
inline std::string writeFileAtomic(const std::string& dir, const std::string& name, const std::vector<uint8_t>& bytes)
{
    const std::string tmp = dir + "/._infekt_tmp_" + std::to_string((long)::getpid()) + ".syx";
    const std::string fin = dir + "/" + name;
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0664);
    if (fd < 0) return std::strerror(errno);
    size_t done = 0;
    while (done < bytes.size())
    {
        const ssize_t w = ::write(fd, bytes.data() + done, bytes.size() - done);
        if (w < 0 && errno == EINTR) continue;
        if (w <= 0)
        {
            const std::string e = w < 0 ? std::strerror(errno) : std::string("disk full");
            ::close(fd);
            ::unlink(tmp.c_str());
            return e;
        }
        done += (size_t)w;
    }
    if (::fsync(fd) != 0 || ::close(fd) != 0)
    {
        const std::string e = std::strerror(errno);
        ::unlink(tmp.c_str());
        return e;
    }
    std::vector<uint8_t> back;
    if (!readAll(tmp, back) || back != bytes)
    {
        ::unlink(tmp.c_str());
        return "read-back mismatch";
    }
    if (::rename(tmp.c_str(), fin.c_str()) != 0)
    {
        const std::string e = std::strerror(errno);
        ::unlink(tmp.c_str());
        return e;
    }
    return std::string();
}

// ---- favorites: 128 positions, each a copy of a sound (with its edits) --------------------------------
struct Favorites
{
    Slot slot[kFavSlots];
    bool used[kFavSlots] = {};

    int count() const { int n = 0; for (bool u : used) n += u ? 1 : 0; return n; }
    int firstFree() const { for (int i = 0; i < kFavSlots; ++i) if (!used[i]) return i; return -1; }
    int find(const uint8_t* patch, const uint8_t* ext) const
    {
        for (int i = 0; i < kFavSlots; ++i)
            if (used[i] && std::memcmp(slot[i].patch, patch, kPatchBytes) == 0 &&
                std::memcmp(slot[i].ext, ext, kExtBytes) == 0) return i;
        return -1;
    }
};

inline std::string favoritesPath(const std::string& dataRoot)
{
    if (dataRoot.empty()) return std::string();
    for (const std::string& n : listDir(dataRoot))
        if (sameNoCase(n, kFavoritesFile)) return dataRoot + "/" + n;
    return dataRoot + "/" + kFavoritesFile;
}

// Reads the favorites (a missing file is 128 empty positions). Singles are placed by program number;
// a file from elsewhere with no usable numbers fills the positions in order.
inline void loadFavorites(const std::string& path, Favorites& fav)
{
    fav = Favorites();
    std::vector<uint8_t> bytes;
    if (path.empty() || !readAll(path, bytes)) return;
    const std::vector<Slot> slots = parse(bytes);
    for (const Slot& s : slots)
    {
        int at = s.prog >= 0 && s.prog < kFavSlots && !fav.used[s.prog] ? s.prog : fav.firstFree();
        if (at < 0) break;
        fav.slot[at] = s;
        fav.used[at] = true;
    }
}

inline std::vector<uint8_t> encodeFavorites(const Favorites& fav)
{
    std::vector<uint8_t> out;
    for (int i = 0; i < kFavSlots; ++i)
    {
        if (!fav.used[i]) continue;
        appendSingle(out, i, fav.slot[i].patch);
        appendExt(out, i, fav.slot[i].ext);
    }
    return out;
}

// The favorites as list rows: "012 Name" or "012 ---" for an empty position.
inline std::vector<Slot> favoriteRows(const Favorites& fav)
{
    std::vector<Slot> rows((size_t)kFavSlots);
    for (int i = 0; i < kFavSlots; ++i)
    {
        Slot& r = rows[(size_t)i];
        char num[16];
        std::snprintf(num, sizeof num, "%03d ", i + 1);
        if (fav.used[i]) { r = fav.slot[i]; r.name = std::string(num) + patchName(r.patch); r.prog = i; }
        else { std::memset(r.patch, 0, kPatchBytes); std::memcpy(r.ext, kExtDefaults, kExtBytes); r.name = std::string(num) + "---"; r.prog = -1; }
    }
    return rows;
}

// ---- the saved banks, as the header's BANK / PATCH keys and the MPC's program list see them -------------
// FAVORITES first, then every user bank, then the plugin's factory banks. Each bank's patches are the
// used positions only, with Slot::prog = the position (0..127).
struct SavedBank
{
    std::string label, path;
    bool positional = false;    // FAVORITES and the user banks (128 positions, holes allowed)
};

inline std::vector<SavedBank> listSavedBanks(const std::vector<Drive>& drives, const std::string& contentSyx)
{
    std::vector<SavedBank> out;
    const std::string root = findDataRoot(drives, contentSyx);
    if (!root.empty())
    {
        const std::string fav = favoritesPath(root);
        struct stat st;
        if (::stat(fav.c_str(), &st) == 0 && S_ISREG(st.st_mode)) out.push_back({kFavoritesLabel, fav, true});
        const std::string ub = userBanksIn(root);
        if (!ub.empty())
        {
            std::vector<std::string> dirs, files;
            listFolder(ub, dirs, files);
            for (const std::string& n : files)
            {
                const size_t dot = n.rfind('.');
                out.push_back({dot != std::string::npos ? n.substr(0, dot) : n, ub + "/" + n, true});
            }
        }
    }
    if (isDir(contentSyx))
    {
        std::vector<std::string> dirs, files;
        listFolder(contentSyx, dirs, files);
        for (const std::string& n : files)
        {
            const size_t dot = n.rfind('.');
            out.push_back({dot != std::string::npos ? n.substr(0, dot) : n, contentSyx + "/" + n, false});
        }
    }
    return out;
}

inline std::vector<Slot> loadSavedBank(const SavedBank& b)
{
    std::vector<Slot> out;
    if (b.positional)
    {
        Favorites f;
        loadFavorites(b.path, f);
        for (int i = 0; i < kFavSlots; ++i)
            if (f.used[i]) { out.push_back(f.slot[i]); out.back().prog = i; out.back().name = patchName(f.slot[i].patch); }
        return out;
    }
    std::vector<uint8_t> bytes;
    if (readAll(b.path, bytes)) out = parse(bytes);
    for (size_t i = 0; i < out.size(); ++i) { out[i].prog = (int)i; out[i].name = patchName(out[i].patch); }
    return out;
}

} // namespace syx
