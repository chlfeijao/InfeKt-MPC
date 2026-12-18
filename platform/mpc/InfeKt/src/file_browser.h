// SPDX-License-Identifier: GPL-3.0-only
//
// Infekted TI: the patch browser's model, a small file manager in the style of Windows Explorer.
//
//   DRIVES                      FAVORITES (128 positions, once the data folder exists), USER BANKS
//                               (once a bank was imported), the plugin's own banks
//                               (INFEKTED) and every volume the MPC mounted
//     <drive>/<folders...>      ".." first, then the sub-folders, then the .syx files
//       <file>.syx              ".." first, then the file's patches ("001 Name")
//
// One cursor moves through the list one item at a time (the data wheel, or the SCROLL Q-Link);
// ENTER opens the item under the cursor (a drive, a folder, a file) or loads it (a patch); ".." and
// BACK go up one level and put the cursor back on the item you came from. PAGE jumps 8 items,
// A-Z jumps to the first item starting with a letter, DRIVE jumps to a drive's top folder.
//
// The list is shown 8 rows at a time (a window that follows the cursor). Everything here runs on the
// browser's worker thread; view() is copied out under the owner's lock for the UI thread.

#pragma once

#include <string>
#include <vector>

#include "syx_browser.h"
#include "user_banks.h"

namespace syx {

constexpr int kRows = 8;
constexpr int kMaxCursor = 512;   // steps of the cursor parameter (the longest list shown)

enum class Icon : int { None = 0, Up = 1, Drive = 2, Folder = 3, File = 4, Patch = 5 };

constexpr size_t kTextMax = 31;   // the longest value text the framework hands the MPC

// Shorten a name to kTextMax characters, keeping its end (".syx", a patch number) readable.
inline std::string fitMiddle(const std::string& s)
{
    if (s.size() <= kTextMax) return s;
    const size_t tail = 9;
    return s.substr(0, kTextMax - tail - 2) + ".." + s.substr(s.size() - tail);
}

// Shorten a path, keeping its end (where you are).
inline std::string fitEnd(const std::string& s)
{
    if (s.size() <= kTextMax) return s;
    return ".." + s.substr(s.size() - (kTextMax - 2));
}

struct View
{
    std::string rows[kRows];
    Icon icons[kRows] = {};
    int highlight = kRows;         // the cursor's row in the window, kRows: none
    std::string path, status;
    int cursor = 0, count = 0;
};

class FileBrowser
{
public:
    explicit FileBrowser(std::string contentSyx) : contentSyx_(std::move(contentSyx)) {}

    void rescan()
    {
        const std::string here = drivePath();
        drives_ = findDrives(contentSyx_);
        dataRoot_ = findDataRoot(drives_, contentSyx_);
        userBanks_ = userBanksIn(dataRoot_);
        favPath_ = favoritesPath(dataRoot_);
        if (favMode_) filePath_ = favPath_;
        if (posMode_ && level_ == Level::File) loadPosRows();
        if (!userBanks_.empty()) drives_.insert(drives_.begin(), Drive{kUserBanksLabel, userBanks_});
        int found = -1;
        for (int d = 0; d < (int)drives_.size(); ++d)
            if (drives_[(size_t)d].path == here) { found = d; break; }
        if (favMode_ && dataRoot_.empty()) { favMode_ = false; level_ = Level::Root; }
        else if (level_ != Level::Root && !favMode_)
        {
            if (found < 0) level_ = Level::Root;
            else driveIdx_ = found;
        }
        reopen(currentName());
    }

    // IMPORT: copy the whole bank (the open file, or the file under the cursor) into USER BANKS.
    // Returns what happened, for the status line.
    std::string importBank()
    {
        std::string file;
        std::vector<Slot> slots;
        if (level_ == Level::File) { file = file_; slots = slots_; }
        else if (level_ == Level::Folder && !items_.empty() && items_[(size_t)cursor_].icon == Icon::File)
        {
            file = items_[(size_t)cursor_].name;
            std::vector<uint8_t> bytes;
            if (readAll(drivePath() + "/" + join(dir_, file), bytes)) slots = parse(bytes);
        }
        else return note_ = "Select a .syx file to import";
        if (favMode_) return note_ = "Favorites are saved already";
        if (drives_[(size_t)driveIdx_].label == kUserBanksLabel) return note_ = "Already a user bank";
        if (slots.empty()) return note_ = "No patches in this file";

        std::string err;
        const std::string banks = ensureUserBanks(drivePath(), err);
        if (banks.empty()) return note_ = fitMiddle("WRITE FAILED: " + err);

        std::string base = file;
        const size_t dot = base.rfind('.');
        if (dot != std::string::npos && dot > 0) base = base.substr(0, dot);
        base = cleanFileName(base);
        const std::vector<uint8_t> bytes = encodeBank(slots);
        std::vector<uint8_t> existing;
        if (readAll(banks + "/" + base + ".syx", existing) && existing == bytes)
            return note_ = fitMiddle("Already imported: " + base);
        const std::string name = freeName(banks, base);
        err = writeFileAtomic(banks, name, bytes);
        if (!err.empty()) return note_ = fitMiddle("WRITE FAILED: " + err);

        rescan();
        char buf[64];
        std::snprintf(buf, sizeof buf, "IMPORTED %d > USER BANKS", (int)slots.size());
        lastImported_ = banks + "/" + name;
        return note_ = buf;
    }

    // the ♥ key: store the sound (with its edits) in the first free favorite position
    std::string storeFavorite(const uint8_t* patch, const uint8_t* ext)
    {
        std::string err;
        if (dataRoot_.empty())
        {
            const std::string drive = chooseDataDrive(drives_, contentSyx_, std::string());
            if (drive.empty()) return "FAV: no drive to write to";
            const std::string root = drive + "/" + kDataFolder;
            if (!makeDir(root, err)) return fitMiddle("FAV FAILED: " + err);
            rescan();
            if (dataRoot_.empty()) return "FAV: data folder not found";
        }
        Favorites fav;
        loadFavorites(favPath_, fav);
        char buf[64];
        const int had = fav.find(patch, ext);
        if (had >= 0)
        {
            std::snprintf(buf, sizeof buf, "ALREADY IN FAV %03d", had + 1);
            return buf;
        }
        const int at = fav.firstFree();
        if (at < 0) return "FAVORITES FULL (128)";
        std::memcpy(fav.slot[at].patch, patch, kPatchBytes);
        std::memcpy(fav.slot[at].ext, ext, kExtBytes);
        fav.used[at] = true;
        const size_t k = favPath_.rfind('/');
        err = writeFileAtomic(favPath_.substr(0, k), favPath_.substr(k + 1), encodeFavorites(fav));
        if (!err.empty()) return fitMiddle("FAV FAILED: " + err);
        if (level_ == Level::Root) reopen(currentName());   // FAVORITES appears in the list
        if (favMode_) reloadOpen();
        std::snprintf(buf, sizeof buf, "STORED IN FAV %03d", at + 1);
        return buf;
    }

    const std::string& lastImported() const { return lastImported_; }

    // ---- for the librarian ------------------------------------------------------------------------
    // The data folder and its USER BANKS folder, created when missing (on `preferDrive`, see
    // chooseDataDrive). Returns the USER BANKS path, or "" and the reason in `err`.
    std::string ensureUserBanks(const std::string& preferDrive, std::string& err)
    {
        std::string root = dataRoot_;
        if (root.empty())
        {
            const std::string drive = chooseDataDrive(drives_, contentSyx_, preferDrive);
            if (drive.empty()) { err = "no drive to write to"; return std::string(); }
            root = drive + "/" + kDataFolder;
            if (!makeDir(root, err)) return std::string();
        }
        std::string banks = userBanksIn(root);
        if (banks.empty())
        {
            banks = root + "/" + kUserBanksFolder;
            if (!makeDir(banks, err)) return std::string();
        }
        if (banks != userBanks_ || root != dataRoot_) rescan();
        return banks;
    }
    const std::string& dataRoot() const { return dataRoot_; }
    const std::string& userBanks() const { return userBanks_; }
    const std::string& favPath() const { return favPath_; }
    // the open file's patch under the cursor (nullptr on "..", an empty position or outside a file)
    const Slot* slotAtCursor() const
    {
        if (level_ != Level::File || items_.empty() || items_[(size_t)cursor_].icon != Icon::Patch) return nullptr;
        return &slots_[(size_t)items_[(size_t)cursor_].index];
    }
    int positionAtCursor() const   // 0..127 in a user bank or the favorites, else -1
    {
        if (!posMode_ || level_ != Level::File || items_.empty() || items_[(size_t)cursor_].icon == Icon::Up) return -1;
        return items_[(size_t)cursor_].index;
    }
    bool editableOpen() const { return level_ == Level::File && posMode_; }
    const std::string& openPath() const { return filePath_; }
    // read the open file again (another view changed it); the cursor stays
    void reloadOpen()
    {
        if (level_ != Level::File) return;
        const int c = cursor_, t = top_;
        if (posMode_) loadPosRows();
        else
        {
            std::vector<uint8_t> bytes;
            slots_.clear();
            if (readAll(filePath_, bytes)) slots_ = parse(bytes);
        }
        reopen("");
        cursor_ = clampCursor(c);
        top_ = t;
        follow();
    }
    void step(int d) { setCursor(cursor_ + d); }
    void clearNote() { note_.clear(); }

    // ENTER on the item under the cursor. Returns the patch to load, or nullptr.
    const Slot* enter()
    {
        if (items_.empty()) return nullptr;
        const Item it = items_[(size_t)cursor_];
        switch (it.icon)
        {
            case Icon::Up: back(); return nullptr;
            case Icon::Drive: driveIdx_ = it.index; dir_.clear(); level_ = Level::Folder; reopen(""); return nullptr;
            case Icon::Folder: dir_ = join(dir_, it.name); reopen(""); return nullptr;
            case Icon::File:
            {
                if (level_ == Level::Root) { openFavorites(); return nullptr; }
                file_ = it.name;
                filePath_ = drivePath() + "/" + join(dir_, file_);
                // a file in the data folder (a user bank) is shown by position, holes included
                posMode_ = !dataRoot_.empty() && filePath_.compare(0, dataRoot_.size() + 1, dataRoot_ + "/") == 0;
                slots_.clear();
                if (posMode_) loadPosRows();
                else
                {
                    std::vector<uint8_t> bytes;
                    if (readAll(filePath_, bytes)) slots_ = parse(bytes);
                }
                level_ = Level::File;
                reopen("");
                return nullptr;
            }
            case Icon::Patch: return &slots_[(size_t)it.index];
            default: return nullptr;
        }
    }

    void back()
    {
        std::string from;
        if (level_ == Level::File && favMode_) { from = kFavoritesLabel; level_ = Level::Root; favMode_ = posMode_ = false; slots_.clear(); }
        else if (level_ == Level::File) { from = file_; level_ = Level::Folder; posMode_ = false; slots_.clear(); }
        else if (level_ == Level::Folder && !dir_.empty())
        {
            const size_t k = dir_.rfind('/');
            from = k == std::string::npos ? dir_ : dir_.substr(k + 1);
            dir_ = k == std::string::npos ? std::string() : dir_.substr(0, k);
        }
        else if (level_ == Level::Folder)
        {
            from = drives_.empty() ? std::string() : drives_[(size_t)driveIdx_].label;
            level_ = Level::Root;
        }
        else return;
        reopen(from);
    }

    void setCursor(int c) { cursor_ = clampCursor(c); follow(); }
    void page(int p) { setCursor(p * kRows); }
    void letter(int l)   // 0 '#', 1..26 'A'..'Z'
    {
        int best = -1;
        for (int i = 0; i < (int)items_.size(); ++i)
        {
            if (items_[(size_t)i].icon == Icon::Up) continue;
            const int k = letterOf(items_[(size_t)i]);
            if (k == l) { best = i; break; }
            if (k > l && best < 0) best = i;
        }
        if (best >= 0) setCursor(best);
    }
    void jumpToDrive(int d)
    {
        if (drives_.empty()) return;
        driveIdx_ = d < (int)drives_.size() ? d : (int)drives_.size() - 1;
        dir_.clear();
        level_ = Level::Folder;
        reopen("");
    }

    int cursor() const { return cursor_; }
    int pageOf() const { return cursor_ / kRows; }
    int letterAtCursor() const { return items_.empty() ? 0 : letterOf(items_[(size_t)cursor_]); }
    int driveIndex() const { return level_ == Level::Root ? 0 : driveIdx_; }

    View view() const
    {
        View v;
        v.cursor = cursor_;
        v.count = (int)items_.size();
        for (int r = 0; r < kRows; ++r)
        {
            const int i = top_ + r;
            if (i >= (int)items_.size()) continue;
            v.rows[r] = fitMiddle(items_[(size_t)i].label);
            v.icons[r] = items_[(size_t)i].icon;
            if (i == cursor_) v.highlight = r;
        }
        if (level_ == Level::Root) v.path = "DRIVES";
        else if (favMode_) v.path = kFavoritesLabel;
        else
        {
            v.path = drives_.empty() ? std::string("?") : drives_[(size_t)driveIdx_].label;
            if (!dir_.empty()) v.path += "/" + dir_;
            if (level_ == Level::File) v.path += "/" + file_;
        }
        v.path = fitEnd(v.path);
        char buf[64];
        int shown = (int)items_.size() - (hasUp() ? 1 : 0);
        if (posMode_ && level_ == Level::File) { shown = 0; for (const Slot& r : slots_) shown += r.prog >= 0 ? 1 : 0; }
        if (level_ == Level::Root) shown = (int)drives_.size();
        const char* what = level_ == Level::Root ? "drives" : favMode_ ? "favorites" : level_ == Level::File ? "patches" : "items";
        if (items_.empty()) std::snprintf(buf, sizeof buf, "No drives: press RESCAN");
        else if (shown == 0 && !posMode_) std::snprintf(buf, sizeof buf, "Empty folder");
        else std::snprintf(buf, sizeof buf, "%d/%d  %d %s", cursor_ + 1, (int)items_.size(), shown, what);
        v.status = note_.empty() ? std::string(buf) : note_;
        return v;
    }

private:
    enum class Level { Root, Folder, File };
    struct Item { Icon icon; std::string name, label; int index; };

    static std::string join(const std::string& a, const std::string& b) { return a.empty() ? b : a + "/" + b; }
    bool hasUp() const { return !items_.empty() && items_[0].icon == Icon::Up; }
    std::string drivePath() const { return drives_.empty() ? std::string() : drives_[(size_t)driveIdx_].path; }
    std::string currentName() const
    {
        if (items_.empty()) return std::string();
        return items_[(size_t)cursor_].name;
    }

    static int letterOf(const Item& it)
    {
        std::string n = it.name;
        if (it.icon == Icon::Patch && n.size() > 4) n = n.substr(4);   // "001 Name"
        for (char c : n)
        {
            if (c == ' ') continue;
            if (c >= 'a' && c <= 'z') return c - 'a' + 1;
            if (c >= 'A' && c <= 'Z') return c - 'A' + 1;
            return 0;
        }
        return 0;
    }

    int clampCursor(int c) const
    {
        if (items_.empty()) return 0;
        return c < 0 ? 0 : (c >= (int)items_.size() ? (int)items_.size() - 1 : c);
    }

    void follow()
    {
        if (cursor_ < top_) top_ = cursor_;
        if (cursor_ >= top_ + kRows) top_ = cursor_ - kRows + 1;
        if (top_ < 0) top_ = 0;
    }

    // Rebuild the list for the current place; put the cursor on `select` if it is there.
    void reopen(const std::string& select)
    {
        items_.clear();
        if (level_ == Level::Root)
        {
            if (!dataRoot_.empty()) items_.push_back({Icon::File, kFavoritesLabel, kFavoritesLabel, -1});
            for (int d = 0; d < (int)drives_.size() && d < kMaxCursor; ++d)
                items_.push_back({Icon::Drive, drives_[(size_t)d].label, drives_[(size_t)d].label, d});
        }
        else if (level_ == Level::Folder)
        {
            items_.push_back({Icon::Up, "..", "..", 0});
            std::vector<std::string> dirs, files;
            listFolder(dir_.empty() ? drivePath() : drivePath() + "/" + dir_, dirs, files);
            for (const std::string& n : dirs)
                if ((int)items_.size() < kMaxCursor) items_.push_back({Icon::Folder, n, n, 0});
            for (const std::string& n : files)
                if ((int)items_.size() < kMaxCursor) items_.push_back({Icon::File, n, n, 0});
        }
        else
        {
            items_.push_back({Icon::Up, "..", "..", 0});
            for (int i = 0; i < (int)slots_.size() && (int)items_.size() < kMaxCursor; ++i)
                items_.push_back({posMode_ && slots_[(size_t)i].prog < 0 ? Icon::None : Icon::Patch,
                                  slots_[(size_t)i].name, slots_[(size_t)i].name, i});
        }
        cursor_ = hasUp() && items_.size() > 1 ? 1 : 0;   // the first real item, as Explorer does
        if (!select.empty())
            for (int i = 0; i < (int)items_.size(); ++i)
                if (items_[(size_t)i].name == select && items_[(size_t)i].icon != Icon::Up) { cursor_ = i; break; }
        top_ = 0;
        follow();
    }

    std::string contentSyx_;
    std::string dataRoot_, userBanks_, favPath_, note_, lastImported_;
    std::string filePath_;
    bool favMode_ = false, posMode_ = false;

    void loadPosRows()
    {
        Favorites fav;
        loadFavorites(filePath_, fav);
        slots_ = favoriteRows(fav);
    }
    void openFavorites()
    {
        filePath_ = favPath_;
        loadPosRows();
        file_ = kFavoritesLabel;
        favMode_ = posMode_ = true;
        level_ = Level::File;
        reopen("");
    }
    std::vector<Drive> drives_;
    Level level_ = Level::Root;
    int driveIdx_ = 0;
    std::string dir_, file_;
    std::vector<Slot> slots_;
    std::vector<Item> items_;
    int cursor_ = 0, top_ = 0;
};

} // namespace syx
