// SPDX-License-Identifier: GPL-3.0-only
//
// Infekted TI: the librarian. Two lists side by side:
//
//   SOURCE (left)  a file browser like the BROWSER page: any drive, folder, bank (read only), plus the
//                  user banks and the favorites (editable)
//   TARGET (right) LIBRARY: FAVORITES and every user bank; open one to see its 128 positions
//
// Operations, on the patch under the left cursor and the position under the right cursor:
//   COPY    the source patch into the target position (overwrites; the target cursor moves on by one)
//   MOVE    the same, then the source position is emptied (only when the source is a user bank or the
//           favorites; a bank on a drive is never changed)
//   SWAP    first press marks the target position, the second swaps it with the one under the cursor
//   DELETE  empties the target position; on a bank in the LIBRARY list, moves the bank file to
//           INFECTED TI FAV/TRASH (never erased)
//   RENAME  the patch under the target cursor (10 letters) or, on ".." or in the list, the bank file.
//           The wheel picks the letter, PUSH goes to the next one, DELETE to the previous one,
//           RENAME (or PUSH after the last letter) saves, UNDO cancels.
//   NEW     a new empty bank in USER BANKS, opened as the target
//   UNDO    takes back the last change (up to 32), whatever the files it touched
//
// Every change is written to the disk at once (atomic, see user_banks.h): there is no SAVE to forget,
// and a power cut never loses more than the change being written. UNDO is the safety net instead.
//
// Everything here runs on the browser's worker thread.

#pragma once

#include <cstdio>
#include <deque>
#include <string>
#include <vector>

#include <sys/stat.h>

#include "file_browser.h"

namespace syx {

class Library
{
public:
    // ---- what the right list shows -----------------------------------------------------------------
    void refresh(const FileBrowser& fb)
    {
        dataRoot_ = fb.dataRoot();
        userBanks_ = fb.userBanks();
        favPath_ = fb.favPath();
        if (level_ == Level::Bank)
        {
            struct stat st;
            if (!isFav_ && ::stat(bankPath_.c_str(), &st) != 0) { level_ = Level::List; grab_ = -1; }
            else { loadFavorites(bankPath_, bank_); }
        }
        if (level_ == Level::List) buildList(currentListName());
    }

    View view() const
    {
        View v;
        if (renaming_)
        {
            v.path = renameBank_ ? "RENAME BANK" : "RENAME PATCH";
            std::string shown;
            for (size_t i = 0; i < buf_.size(); ++i)
            {
                const char c = buf_[i] == ' ' ? '_' : buf_[i];
                if ((int)i == pos_) { shown += '['; shown += c; shown += ']'; }
                else shown += c;
            }
            const char* lines[kRows] = {"", "", "", "WHEEL   letter", "PUSH    next letter", "DELETE  back",
                                        "RENAME  save", "UNDO    cancel"};
            v.rows[1] = fitMiddle(shown);
            for (int r = 3; r < kRows; ++r) v.rows[r] = lines[r];
            v.highlight = 1;
            v.cursor = kRenameRest;
            v.status = note_;
            return v;
        }
        const int n = count();
        v.cursor = cursor_;
        v.count = n;
        for (int r = 0; r < kRows; ++r)
        {
            const int i = top_ + r;
            if (i >= n) continue;
            v.rows[r] = fitMiddle(label(i));
            v.icons[r] = icon(i);
            if (i == cursor_) v.highlight = r;
        }
        v.path = level_ == Level::List ? std::string("LIBRARY") : fitEnd("TARGET " + bankLabel_);
        char buf[64];
        if (level_ == Level::List)
            std::snprintf(buf, sizeof buf, items_.empty() ? "No banks: IMPORT or NEW" : "%d banks", (int)items_.size());
        else
            std::snprintf(buf, sizeof buf, "%d/128 used%s", bank_.count(), grab_ >= 0 ? "  SWAP..." : "");
        v.status = note_.empty() ? std::string(buf) : note_;
        return v;
    }

    int cursor() const { return renaming_ ? kRenameRest : cursor_; }
    int pageOf() const { return renaming_ ? 0 : cursor_ / kRows; }
    bool renaming() const { return renaming_; }
    void clearNote() { note_.clear(); }

    // ---- navigation --------------------------------------------------------------------------------
    void setCursor(int c)
    {
        if (renaming_)
        {
            const int d = c - kRenameRest;
            if (d == 0) return;
            const int n = (int)sizeof(kChars) - 1;
            int k = 0;
            for (int i = 0; i < n; ++i) if (kChars[i] == buf_[(size_t)pos_]) { k = i; break; }
            k = ((k + d) % n + n) % n;
            buf_[(size_t)pos_] = kChars[k];
            return;
        }
        const int n = count();
        cursor_ = n == 0 ? 0 : (c < 0 ? 0 : (c >= n ? n - 1 : c));
        follow();
    }
    void page(int p) { if (!renaming_) setCursor(p * kRows); }

    // PUSH on the right list. Returns the patch to listen to, or nullptr.
    const Slot* enter(FileBrowser& fb)
    {
        if (renaming_)
        {
            if (++pos_ >= (int)buf_.size()) finishRename(fb);
            return nullptr;
        }
        if (level_ == Level::List)
        {
            if (items_.empty()) return nullptr;
            openBank(items_[(size_t)cursor_]);
            return nullptr;
        }
        if (cursor_ == 0) { back(); return nullptr; }
        const int p = cursor_ - 1;
        if (!bank_.used[p]) return nullptr;
        listen_ = bank_.slot[p];
        return &listen_;
    }

    void back()
    {
        if (level_ != Level::Bank) return;
        const std::string from = bankLabel_;
        level_ = Level::List;
        grab_ = -1;
        buildList(from);
    }

    // ---- the operations ----------------------------------------------------------------------------
    void copy(FileBrowser& fb, bool move)
    {
        if (renaming_) return;
        const Slot* src = fb.slotAtCursor();
        if (!src) { note_ = "Pick a patch on the left"; return; }
        if (level_ != Level::Bank) { note_ = "Open a target bank on the right"; return; }
        if (cursor_ == 0) { note_ = "Pick a position on the right"; return; }
        const int to = cursor_ - 1;
        const std::string srcPath = fb.openPath();
        const int from = fb.positionAtCursor();
        if (move && (!fb.editableOpen() || from < 0)) { note_ = "Source is read-only: use COPY"; return; }
        const bool same = move && srcPath == bankPath_;
        if (same && from == to) { note_ = "Same position"; return; }

        Undo u;
        u.save(bankPath_);
        if (move && !same) u.save(srcPath);
        const Slot moved = *src;

        std::memcpy(bank_.slot[to].patch, moved.patch, kPatchBytes);
        std::memcpy(bank_.slot[to].ext, moved.ext, kExtBytes);
        bank_.used[to] = true;
        if (same) bank_.used[from] = false;
        std::string err = writeBank(bankPath_, bank_);
        if (err.empty() && move && !same)
        {
            Favorites srcBank;
            loadFavorites(srcPath, srcBank);
            srcBank.used[from] = false;
            err = writeBank(srcPath, srcBank);
        }
        if (!err.empty()) { u.apply(); refreshAfter(fb); note_ = fitMiddle("WRITE FAILED: " + err); return; }
        pushUndo(u);
        char buf[64];
        std::snprintf(buf, sizeof buf, "%s > %03d %s", move ? "MOVED" : "COPIED", to + 1, patchName(moved.patch).c_str());
        note_ = fitMiddle(buf);
        refreshAfter(fb);
        setCursor(cursor_ + 1);
    }

    void swap(FileBrowser& fb)
    {
        if (renaming_) return;
        if (level_ != Level::Bank || cursor_ == 0) { note_ = "Pick a position on the right"; return; }
        const int p = cursor_ - 1;
        if (grab_ < 0) { grab_ = p; note_ = ""; return; }
        if (grab_ == p) { grab_ = -1; return; }
        Undo u;
        u.save(bankPath_);
        std::swap(bank_.slot[grab_], bank_.slot[p]);
        std::swap(bank_.used[grab_], bank_.used[p]);
        const std::string err = writeBank(bankPath_, bank_);
        if (!err.empty()) { u.apply(); refreshAfter(fb); note_ = fitMiddle("WRITE FAILED: " + err); grab_ = -1; return; }
        pushUndo(u);
        char buf[64];
        std::snprintf(buf, sizeof buf, "SWAPPED %03d <> %03d", grab_ + 1, p + 1);
        note_ = buf;
        grab_ = -1;
        refreshAfter(fb);
    }

    void remove(FileBrowser& fb)
    {
        if (renaming_) { if (pos_ > 0) --pos_; return; }
        if (level_ == Level::List)
        {
            if (items_.empty()) return;
            const ListItem it = items_[(size_t)cursor_];
            if (it.fav) { note_ = "Favorites can't be trashed"; return; }
            const std::string trash = dataRoot_ + "/TRASH";
            std::string err;
            if (!makeDir(trash, err)) { note_ = fitMiddle("WRITE FAILED: " + err); return; }
            const std::string name = freeName(trash, baseName(it.path));
            const std::string to = trash + "/" + name;
            if (::rename(it.path.c_str(), to.c_str()) != 0) { note_ = fitMiddle(std::string("FAILED: ") + std::strerror(errno)); return; }
            Undo u;
            u.movedFrom = it.path;
            u.movedTo = to;
            pushUndo(u);
            note_ = fitMiddle("TRASHED " + it.label);
            refreshAfter(fb);
            return;
        }
        if (cursor_ == 0) { note_ = "Pick a position on the right"; return; }
        const int p = cursor_ - 1;
        if (!bank_.used[p]) return;
        Undo u;
        u.save(bankPath_);
        bank_.used[p] = false;
        const std::string err = writeBank(bankPath_, bank_);
        if (!err.empty()) { u.apply(); refreshAfter(fb); note_ = fitMiddle("WRITE FAILED: " + err); return; }
        pushUndo(u);
        char buf[32];
        std::snprintf(buf, sizeof buf, "EMPTIED %03d", p + 1);
        note_ = buf;
        refreshAfter(fb);
    }

    void newBank(FileBrowser& fb)
    {
        if (renaming_) return;
        std::string err;
        const std::string banks = fb.ensureUserBanks(std::string(), err);
        if (banks.empty()) { note_ = fitMiddle("WRITE FAILED: " + err); return; }
        refresh(fb);
        const std::string name = freeName(banks, "NEW BANK");
        err = writeFileAtomic(banks, name, std::vector<uint8_t>());
        if (!err.empty()) { note_ = fitMiddle("WRITE FAILED: " + err); return; }
        Undo u;
        u.created = banks + "/" + name;
        pushUndo(u);
        refreshAfter(fb);
        openBank(ListItem{baseName(name), banks + "/" + name, false});
        cursor_ = 1;
        note_ = fitMiddle("NEW " + bankLabel_ + ": RENAME it");
    }

    void rename(FileBrowser& fb)
    {
        if (renaming_) { finishRename(fb); return; }
        if (level_ == Level::List)
        {
            if (items_.empty()) return;
            const ListItem it = items_[(size_t)cursor_];
            if (it.fav) { note_ = "FAVORITES keeps its name"; return; }
            startRename(true, it.label, kBankNameMax);
            renamePath_ = it.path;
            return;
        }
        if (cursor_ == 0)
        {
            if (isFav_) { note_ = "FAVORITES keeps its name"; return; }
            startRename(true, bankLabel_, kBankNameMax);
            renamePath_ = bankPath_;
            return;
        }
        const int p = cursor_ - 1;
        if (!bank_.used[p]) { note_ = "Empty position"; return; }
        startRename(false, patchName(bank_.slot[p].patch), 10);
        renamePos_ = p;
    }

    void undo(FileBrowser& fb)
    {
        if (renaming_) { renaming_ = false; note_ = "Rename cancelled"; return; }
        if (undo_.empty()) { note_ = "Nothing to undo"; return; }
        Undo u = undo_.back();
        undo_.pop_back();
        const std::string err = u.apply();
        if (!u.movedTo.empty() && level_ == Level::Bank && bankPath_ == u.movedTo)
        {
            bankPath_ = u.movedFrom;
            bankLabel_ = baseName(u.movedFrom);
        }
        if (!u.created.empty() && level_ == Level::Bank && bankPath_ == u.created) level_ = Level::List;
        note_ = err.empty() ? std::string("UNDONE") : fitMiddle("UNDO FAILED: " + err);
        refreshAfter(fb);
    }

private:
    enum class Level { List, Bank };
    struct ListItem { std::string label, path; bool fav; };
    static constexpr int kRenameRest = 256;     // the right cursor's resting value while renaming
    static constexpr int kBankNameMax = 24;
    static constexpr char kChars[] = " ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_.+#&!()/*";

    // One step back: the files as they were (bytes, or absent), or a bank file that was moved/created.
    struct Undo
    {
        std::vector<std::pair<std::string, std::vector<uint8_t>>> files;
        std::vector<bool> existed;
        std::string movedFrom, movedTo, created;
        void save(const std::string& path)
        {
            std::vector<uint8_t> b;
            const bool ok = readAll(path, b);
            files.push_back({path, b});
            existed.push_back(ok);
        }
        std::string apply() const
        {
            std::string err;
            for (size_t i = 0; i < files.size(); ++i)
            {
                const std::string& p = files[i].first;
                const size_t k = p.rfind('/');
                if (!existed[i]) { ::unlink(p.c_str()); continue; }
                const std::string e = writeFileAtomic(p.substr(0, k), p.substr(k + 1), files[i].second);
                if (!e.empty()) err = e;
            }
            if (!movedFrom.empty() && ::rename(movedTo.c_str(), movedFrom.c_str()) != 0) err = std::strerror(errno);
            if (!created.empty()) ::unlink(created.c_str());
            return err;
        }
    };

    static std::string baseName(const std::string& path)
    {
        std::string n = path.substr(path.rfind('/') + 1);
        const size_t dot = n.rfind('.');
        return dot != std::string::npos && dot > 0 ? n.substr(0, dot) : n;
    }

    static std::string writeBank(const std::string& path, const Favorites& b)
    {
        const size_t k = path.rfind('/');
        return writeFileAtomic(path.substr(0, k), path.substr(k + 1), encodeFavorites(b));
    }

    void pushUndo(const Undo& u)
    {
        undo_.push_back(u);
        while (undo_.size() > 32) undo_.pop_front();
    }

    // after a change: both lists read the files again
    void refreshAfter(FileBrowser& fb)
    {
        fb.rescan();
        fb.reloadOpen();
        refresh(fb);
    }

    int count() const { return level_ == Level::List ? (int)items_.size() : 1 + kFavSlots; }

    std::string label(int i) const
    {
        if (level_ == Level::List) return items_[(size_t)i].label;
        if (i == 0) return "..";
        char num[16];
        std::snprintf(num, sizeof num, "%s%03d ", grab_ == i - 1 ? "*" : "", i);
        return std::string(num) + (bank_.used[i - 1] ? patchName(bank_.slot[i - 1].patch) : std::string("---"));
    }

    Icon icon(int i) const
    {
        if (level_ == Level::List) return Icon::File;
        if (i == 0) return Icon::Up;
        return bank_.used[i - 1] ? Icon::Patch : Icon::None;
    }

    std::string currentListName() const
    {
        if (items_.empty() || cursor_ >= (int)items_.size()) return std::string();
        return items_[(size_t)cursor_].label;
    }

    void buildList(const std::string& select)
    {
        items_.clear();
        if (!dataRoot_.empty()) items_.push_back({kFavoritesLabel, favPath_, true});
        if (!userBanks_.empty())
        {
            std::vector<std::string> dirs, files;
            listFolder(userBanks_, dirs, files);
            for (const std::string& f : files) items_.push_back({baseName(f), userBanks_ + "/" + f, false});
        }
        cursor_ = 0;
        for (int i = 0; i < (int)items_.size(); ++i)
            if (items_[(size_t)i].label == select) { cursor_ = i; break; }
        top_ = 0;
        follow();
    }

    void openBank(const ListItem& it)
    {
        bankPath_ = it.path;
        bankLabel_ = it.label;
        isFav_ = it.fav;
        loadFavorites(bankPath_, bank_);
        level_ = Level::Bank;
        grab_ = -1;
        cursor_ = 1;
        top_ = 0;
        follow();
    }

    void startRename(bool bank, const std::string& name, int len)
    {
        renaming_ = true;
        renameBank_ = bank;
        buf_ = name.substr(0, (size_t)len);
        if (!bank) buf_.resize((size_t)len, ' ');
        else if ((int)buf_.size() < len) buf_.resize((size_t)len, ' ');
        pos_ = 0;
        note_.clear();
    }

    void finishRename(FileBrowser& fb)
    {
        renaming_ = false;
        std::string name = buf_;
        while (!name.empty() && name.back() == ' ') name.pop_back();
        if (renameBank_)
        {
            const std::string clean = cleanFileName(name);
            const std::string dir = renamePath_.substr(0, renamePath_.rfind('/'));
            const std::string to = dir + "/" + clean + ".syx";
            if (to == renamePath_) return;
            for (const std::string& n : listDir(dir))
                if (sameNoCase(n, clean + ".syx")) { note_ = "Name taken"; return; }
            if (::rename(renamePath_.c_str(), to.c_str()) != 0) { note_ = fitMiddle(std::string("FAILED: ") + std::strerror(errno)); return; }
            Undo u;
            u.movedFrom = renamePath_;
            u.movedTo = to;
            pushUndo(u);
            if (level_ == Level::Bank && bankPath_ == renamePath_) { bankPath_ = to; bankLabel_ = clean; }
            note_ = fitMiddle("RENAMED " + clean);
            refreshAfter(fb);
            if (level_ == Level::List) buildList(clean);
            return;
        }
        Undo u;
        u.save(bankPath_);
        uint8_t* patch = bank_.slot[renamePos_].patch;
        for (int i = 0; i < 10; ++i) patch[240 + i] = (uint8_t)(i < (int)buf_.size() ? buf_[(size_t)i] : ' ');
        const std::string err = writeBank(bankPath_, bank_);
        if (!err.empty()) { u.apply(); refreshAfter(fb); note_ = fitMiddle("WRITE FAILED: " + err); return; }
        pushUndo(u);
        note_ = fitMiddle("RENAMED " + patchName(patch));
        refreshAfter(fb);
    }

    void follow()
    {
        if (cursor_ < top_) top_ = cursor_;
        if (cursor_ >= top_ + kRows) top_ = cursor_ - kRows + 1;
        if (top_ < 0) top_ = 0;
    }

    std::string dataRoot_, userBanks_, favPath_;
    Level level_ = Level::List;
    std::vector<ListItem> items_;
    std::string bankPath_, bankLabel_;
    bool isFav_ = false;
    Favorites bank_;
    Slot listen_;
    int cursor_ = 0, top_ = 0, grab_ = -1;
    std::string note_;
    std::deque<Undo> undo_;
    // rename
    bool renaming_ = false, renameBank_ = false;
    std::string buf_, renamePath_;
    int pos_ = 0, renamePos_ = 0;
};

} // namespace syx
