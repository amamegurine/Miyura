// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "text/names.h"

#include "text/utf8.h"

namespace miyura_rig {

namespace {

bool is_sep(uint32_t c) { return c == ' ' || c == '_' || c == '.' || c == '-'; }
bool is_digit(uint32_t c) { return c >= '0' && c <= '9'; }

std::string to_utf8(const std::vector<uint32_t>& cps) {
    std::string s;
    for (uint32_t c : cps) utf8_append(s, c);
    return s;
}

bool eq(const std::vector<uint32_t>& t, const char* ascii) {
    size_t i = 0;
    for (; ascii[i]; ++i)
        if (i >= t.size() || t[i] != static_cast<uint32_t>(static_cast<unsigned char>(ascii[i]))) return false;
    return i == t.size();
}

const uint32_t kLeftKanji = 0x5DE6;   // 左
const uint32_t kRightKanji = 0x53F3;  // 右

}  // namespace

std::vector<uint32_t> fold_text(std::string_view utf8, bool* had_invalid) {
    std::vector<uint32_t> out;
    const unsigned char* p = reinterpret_cast<const unsigned char*>(utf8.data());
    size_t n = utf8.size();
    size_t i = 0;
    bool pending_sep = false;
    bool bad = false;
    while (i < n) {
        uint32_t cp;
        size_t len = utf8_decode(p + i, n - i, cp);
        if (len == 0) { cp = 0xFFFD; len = 1; bad = true; }
        i += len;
        if (cp >= 0xFF01 && cp <= 0xFF5E) cp -= 0xFEE0;
        else if (cp == 0x3000) cp = ' ';
        if (cp >= 'A' && cp <= 'Z') cp += 'a' - 'A';
        if (is_sep(cp)) { pending_sep = true; continue; }
        if (pending_sep && !out.empty()) out.push_back(' ');
        pending_sep = false;
        out.push_back(cp);
    }
    if (had_invalid) *had_invalid = bad;
    return out;
}

// What Unreal's two FBX importers do to a bone name, taken together:
//   - a "namespace:" prefix is dropped;
//   - one importer trims blanks at both ends, the other turns each of them into '-';
//   - blanks become '-', and punctuation that may not appear in an engine object name (one importer: a few characters,
//     the other: many more, '+' among them) becomes '_'.
// So the key drops the namespace, strips blanks and '-' at the ends, and writes every character either importer may
// rewrite, or produce, as '_'. Runs are not collapsed (neither importer does). All of these are ASCII, so bytes of
// other characters pass through; only the ideographic space is also stripped at the ends, being a blank to a trim.
std::string canonical_bone_key(std::string_view utf8) {
    constexpr std::string_view kEnds = " \t\r\n\v\f-";
    constexpr std::string_view kWideSpace = "\xE3\x80\x80";
    constexpr std::string_view kRewritten = " \t\r\n\v\f-+\"',/.:|&!~@#(){}[]=;^%$`";
    const size_t colon = utf8.rfind(':');
    if (colon != std::string_view::npos) utf8.remove_prefix(colon + 1u);
    for (;;) {
        if (!utf8.empty() && kEnds.find(utf8.front()) != std::string_view::npos) utf8.remove_prefix(1u);
        else if (utf8.substr(0, 3) == kWideSpace) utf8.remove_prefix(3u);
        else if (!utf8.empty() && kEnds.find(utf8.back()) != std::string_view::npos) utf8.remove_suffix(1u);
        else if (utf8.size() >= 3u && utf8.substr(utf8.size() - 3u) == kWideSpace) utf8.remove_suffix(3u);
        else break;
    }
    std::string key(utf8);
    for (char& c : key)
        if (kRewritten.find(c) != std::string_view::npos) c = '_';
    return key;
}

NormalizedName normalize_name(std::string_view utf8) {
    NormalizedName r;
    r.full_cps = fold_text(utf8, &r.had_invalid_utf8);
    r.full = to_utf8(r.full_cps);

    bool saw_l = false, saw_r = false;
    // 先按空格切，再按字符类别边界切：ASCII 数字 / 其他 ASCII / 非 ASCII（假名、汉字等）。
    // 后一条让 腕IK、髪L、前髪R1 这类 CJK 与拉丁字母直连的骨名也能切出 ik、l、r 词元。
    auto char_class = [](uint32_t c) { return is_digit(c) ? 0 : (c < 0x80 ? 1 : 2); };
    std::vector<std::vector<uint32_t>> pieces;
    {
        std::vector<uint32_t> cur;
        auto flush = [&]() { if (!cur.empty()) { pieces.push_back(cur); cur.clear(); } };
        for (size_t i = 0; i < r.full_cps.size(); ++i) {
            uint32_t c = r.full_cps[i];
            if (c == ' ') { flush(); continue; }
            if (!cur.empty() && char_class(cur.back()) != char_class(c)) flush();
            cur.push_back(c);
        }
        flush();
    }
    for (auto& t : pieces) {
        bool numeric = is_digit(t[0]);
        if (!numeric) {
            if (eq(t, "l") || eq(t, "left") || (t.size() == 1 && t[0] == kLeftKanji)) { saw_l = true; continue; }
            if (eq(t, "r") || eq(t, "right") || (t.size() == 1 && t[0] == kRightKanji)) { saw_r = true; continue; }
            if (t.size() > 1) {
                if (t.front() == kLeftKanji) { saw_l = true; t.erase(t.begin()); }
                else if (t.front() == kRightKanji) { saw_r = true; t.erase(t.begin()); }
                if (t.size() > 1) {
                    if (t.back() == kLeftKanji) { saw_l = true; t.pop_back(); }
                    else if (t.back() == kRightKanji) { saw_r = true; t.pop_back(); }
                }
            }
        }
        Token tok;
        tok.text = to_utf8(t);
        if (numeric) {
            tok.is_number = true;
            uint64_t v = 0;
            const uint64_t cap = 1000000000000000000ull;
            for (uint32_t c : t) {
                v = v * 10 + (c - '0');
                if (v > cap) { v = cap; break; }
            }
            tok.number = v;
        }
        r.tokens.push_back(std::move(tok));
    }
    if (saw_l && saw_r) { r.side = Side::None; r.side_conflict = true; }
    else if (saw_l) r.side = Side::Left;
    else if (saw_r) r.side = Side::Right;
    return r;
}

}  // namespace miyura_rig
