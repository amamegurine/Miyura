// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.1 名字归一化：全角、大小写、分隔符、词元化、数字词元、左右侧、日文原样保留。
#include <string>
#include <vector>

#include "names.h"
#include "tfw.h"

using namespace miyura_rig;

static std::vector<std::string> toks(const NormalizedName& n) {
    std::vector<std::string> v;
    for (const Token& t : n.tokens) v.push_back(t.text);
    return v;
}
static bool same(const std::vector<std::string>& a, const std::vector<std::string>& b) { return a == b; }

TEST(ascii_lowercase_and_separators) {
    NormalizedName n = normalize_name("J_Sec-Skirt.Front 01");
    CHECK(n.full == "j sec skirt front 01");
    CHECK(same(toks(n), {"j", "sec", "skirt", "front", "01"}));
    CHECK(n.tokens[4].is_number && n.tokens[4].number == 1);
    CHECK(!n.tokens[1].is_number);
    n = normalize_name("__a__--b..  c__");
    CHECK(n.full == "a b c");
    CHECK(normalize_name("").tokens.empty());
    CHECK(normalize_name("___").full.empty());
}

TEST(fullwidth_folding) {
    // 全角 ＳＫＩＲＴ＿Ｌ０１ 与全角空格
    NormalizedName n = normalize_name("\xEF\xBC\xB3\xEF\xBC\xAB\xEF\xBC\xA9\xEF\xBC\xB2\xEF\xBC\xB4\xEF\xBC\xBF\xEF\xBC\xAC\xEF\xBC\x90\xEF\xBC\x91");
    CHECK(n.full == "skirt l01");  // L 与数字之间没有分隔符
    CHECK(n.side == Side::Left);
    CHECK(same(toks(n), {"skirt", "01"}));
    n = normalize_name("A\xE3\x80\x80" "B");  // U+3000
    CHECK(n.full == "a b");
    n = normalize_name("\xEF\xBC\x8E" "x\xEF\xBC\x8D" "y");  // ．x－y
    CHECK(n.full == "x y");
}

TEST(side_detection) {
    CHECK(normalize_name("Skirt.L").side == Side::Left);
    CHECK(normalize_name("skirt_R_01").side == Side::Right);
    CHECK(normalize_name("Left_Ear").side == Side::Left);
    CHECK(normalize_name("ear right").side == Side::Right);
    CHECK(normalize_name("skirt").side == Side::None);
    NormalizedName n = normalize_name("b skirt l 01");
    CHECK(n.side == Side::Left);
    CHECK(same(toks(n), {"b", "skirt", "01"}));
    CHECK(n.full == "b skirt l 01");  // full 保留侧标记
    // 只作为词元整体时才算侧：leftover、larm 不是
    n = normalize_name("leftover larm");
    CHECK(n.side == Side::None);
    CHECK(same(toks(n), {"leftover", "larm"}));
    // 字母数字边界：L01 -> l, 01
    n = normalize_name("skirtL01");
    CHECK(n.side == Side::None);  // skirtL01 -> skirtl / 01，不是独立 l
    n = normalize_name("skirt_L01");
    CHECK(n.side == Side::Left && same(toks(n), {"skirt", "01"}));
    // 冲突
    n = normalize_name("l_skirt_r");
    CHECK(n.side == Side::None && n.side_conflict);
    CHECK(same(toks(n), {"skirt"}));
}

TEST(japanese_side_and_text_kept) {
    // 左袖、袖左、右 髪
    NormalizedName n = normalize_name("\xE5\xB7\xA6\xE8\xA2\x96");
    CHECK(n.side == Side::Left && same(toks(n), {"\xE8\xA2\x96"}));
    n = normalize_name("\xE8\xA2\x96\xE5\xB7\xA6");
    CHECK(n.side == Side::Left && same(toks(n), {"\xE8\xA2\x96"}));
    n = normalize_name("\xE5\x8F\xB3 \xE9\xAB\xAA");
    CHECK(n.side == Side::Right && same(toks(n), {"\xE9\xAB\xAA"}));
    // 单独的 左 整体成侧标记
    n = normalize_name("\xE5\xB7\xA6");
    CHECK(n.side == Side::Left && n.tokens.empty());
    // 假名、汉字原样保留；片假名スカート
    n = normalize_name("\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88_1");
    CHECK(n.full == "\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88 1");
    CHECK(n.tokens.size() == 2 && n.tokens[1].is_number);
    // 后髪2：汉字与数字交界处切开
    n = normalize_name("\xE5\xBE\x8C\xE9\xAB\xAA" "2");
    CHECK(same(toks(n), {"\xE5\xBE\x8C\xE9\xAB\xAA", "2"}));
    // 日文中间的 左 不动（只在词元首尾剥）
    n = normalize_name("\xE3\x81\x82\xE5\xB7\xA6\xE3\x81\x82");
    CHECK(n.side == Side::None && n.tokens.size() == 1);
}

TEST(number_tokens) {
    NormalizedName n = normalize_name("tail1 tail02 x007");
    CHECK(same(toks(n), {"tail", "1", "tail", "02", "x", "007"}));
    CHECK(n.tokens[1].is_number && n.tokens[1].number == 1);
    CHECK(n.tokens[3].is_number && n.tokens[3].number == 2);
    CHECK(n.tokens[5].number == 7);
    n = normalize_name("a 99999999999999999999999");
    CHECK(n.tokens[1].is_number && n.tokens[1].number == 1000000000000000000ull);  // 饱和
    n = normalize_name("a1b2");
    CHECK(same(toks(n), {"a", "1", "b", "2"}));
}

TEST(cjk_latin_boundary) {
    // 腕IK → 腕 / ik
    NormalizedName n = normalize_name("\xE8\x85\x95IK");
    CHECK(same(toks(n), {"\xE8\x85\x95", "ik"}));
    // 右目ＩＫ（全角）→ 目 / ik，右 记为侧
    n = normalize_name("\xE5\x8F\xB3\xE7\x9B\xAE\xEF\xBC\xA9\xEF\xBC\xAB");
    CHECK(same(toks(n), {"\xE7\x9B\xAE", "ik"}));
    CHECK(n.side == Side::Right);
    // 前髪R1 → 前髪 / 1，R 记为侧
    n = normalize_name("\xE5\x89\x8D\xE9\xAB\xAAR1");
    CHECK(same(toks(n), {"\xE5\x89\x8D\xE9\xAB\xAA", "1"}));
    CHECK(n.side == Side::Right);
    // 纯 ASCII 与纯日文不受影响
    n = normalize_name("HairFront");
    CHECK(same(toks(n), {"hairfront"}));
    n = normalize_name("\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88");  // スカート
    CHECK(same(toks(n), {"\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88"}));
}

TEST(invalid_utf8_is_replaced_not_fatal) {
    NormalizedName n = normalize_name("ab\xFF" "cd");
    CHECK(n.had_invalid_utf8);
    CHECK(n.full == "ab\xEF\xBF\xBD" "cd");
    CHECK(!normalize_name("abc").had_invalid_utf8);
}

TEST(idempotent_on_full) {
    const char* names[] = {"J_Sec_Hair1_L", "n tail l a x", "Bip001 L Thigh", "\xE5\xB7\xA6\xE8\xA2\x96"};
    for (const char* s : names) {
        NormalizedName a = normalize_name(s);
        NormalizedName b = normalize_name(a.full);
        CHECK(a.full == b.full);
        CHECK(a.side == b.side);
    }
}

TFW_MAIN()
