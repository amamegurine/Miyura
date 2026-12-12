// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 严格 JSON 解析器：合法文档、全部报错路径（错误码、偏移、行列、JSON 指针）、深度上限、数字。
#include <cmath>
#include <string>

#include "json.h"
#include "tfw.h"

using namespace miyura_rig;
using json::Type;
using json::Value;

static bool ok(const std::string& s, Value& v) {
    Error e;
    return json::parse(s.data(), s.size(), v, e);
}
static Error err_of(const std::string& s) {
    Value v;
    Error e;
    bool r = json::parse(s.data(), s.size(), v, e);
    CHECK(!r);
    return e;
}

TEST(valid_scalars_and_structure) {
    Value v;
    CHECK(ok(" {\"a\": [1, 2.5, -0, true, false, null, \"x\"], \"b\": {}} ", v));
    CHECK(v.type == Type::Object);
    CHECK(v.keys.size() == 2 && v.keys[0] == "a" && v.keys[1] == "b");
    const Value* a = v.find("a");
    CHECK(a && a->type == Type::Array && a->arr.size() == 7);
    CHECK(a->arr[0].integral && a->arr[0].f == 1.0f);
    CHECK(!a->arr[1].integral && a->arr[1].f == 2.5f);
    CHECK(a->arr[2].integral && a->arr[2].negative && tfw::fbits(a->arr[2].f) == 0x80000000u);
    CHECK(a->arr[3].type == Type::Bool && a->arr[3].b);
    CHECK(a->arr[4].type == Type::Bool && !a->arr[4].b);
    CHECK(a->arr[5].type == Type::Null);
    CHECK(a->arr[6].s == "x");
    CHECK(v.find("zzz") == nullptr);
}

TEST(strings_escapes_and_utf8) {
    Value v;
    CHECK(ok("\"a\\n\\t\\\"\\\\\\/\\u0041\\u00e9\\u3042\\ud83d\\ude00\"", v));
    CHECK(v.s == std::string("a\n\t\"\\/A") + "\xC3\xA9" + "\xE3\x81\x82" + "\xF0\x9F\x98\x80");
    CHECK(ok("\"\xE3\x82\xB9\xE3\x82\xAB\"", v));
    CHECK(v.s == "\xE3\x82\xB9\xE3\x82\xAB");
    CHECK(ok("\xEF\xBB\xBF[]", v));  // 开头的 BOM 被忽略
}

TEST(number_parsing_direct_to_float) {
    Value v;
    CHECK(ok("0.1", v));
    CHECK(tfw::fbits(v.f) == 0x3dcccccdu);  // 直接舍入到 float
    CHECK(ok("16777217", v));               // 2^24+1：float 就近取偶为 2^24
    CHECK(tfw::fbits(v.f) == tfw::fbits(16777216.0f));
    CHECK(v.integral && v.mag_fits && v.mag == 16777217u);
    CHECK(ok("1e-45", v));                  // 最小次正规数
    CHECK(tfw::fbits(v.f) == 1u);
    CHECK(ok("3.4028235e38", v));
    CHECK(tfw::fbits(v.f) == 0x7f7fffffu);
    CHECK(ok("1E+2", v));
    CHECK(v.f == 100.0f && !v.integral);
    CHECK(ok("18446744073709551615", v));
    uint64_t u;
    CHECK(v.as_uint64(u) && u == UINT64_MAX);
    CHECK(ok("18446744073709551616", v));   // 放不进 uint64，但 float 仍有限
    CHECK(!v.mag_fits && !v.as_uint64(u));
    CHECK(ok("-9223372036854775808", v));
    int64_t i;
    CHECK(v.as_int64(i) && i == INT64_MIN);
    CHECK(ok("-5", v));
    CHECK(!v.as_uint64(u));
    CHECK(v.as_int64(i) && i == -5);
    CHECK(ok("2.0", v));
    CHECK(!v.as_uint64(u));
}

TEST(number_errors) {
    CHECK(err_of("[01]").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of("1.").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of(".5").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("+1").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("-").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of("1e").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of("1e+").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of("-x").code == CODE_JSON_BAD_NUMBER);
    CHECK(err_of("1e39").code == CODE_JSON_NUMBER_OUT_OF_RANGE);
    CHECK(err_of("-1e400").code == CODE_JSON_NUMBER_OUT_OF_RANGE);
    CHECK(err_of("1e-60").code == CODE_JSON_NUMBER_OUT_OF_RANGE);   // 下溢也拒绝
    CHECK(err_of("NaN").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("Infinity").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("-Infinity").code == CODE_JSON_BAD_NUMBER);
    Error e = err_of("{\"a\": [1, 2, 1e99]}");
    CHECK(e.code == CODE_JSON_NUMBER_OUT_OF_RANGE);
    CHECK(e.path == "/a/2");
}

TEST(structure_errors) {
    CHECK(err_of("").code == CODE_JSON_EMPTY_DOCUMENT);
    CHECK(err_of("  \n ").code == CODE_JSON_EMPTY_DOCUMENT);
    CHECK(err_of("[1,]").code == CODE_JSON_TRAILING_COMMA);
    CHECK(err_of("{\"a\":1,}").code == CODE_JSON_TRAILING_COMMA);
    CHECK(err_of("[,1]").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("[1 2]").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("{\"a\" 1}").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("{a:1}").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("{\'a\':1}").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("[1").code == CODE_JSON_UNEXPECTED_END);
    CHECK(err_of("{\"a\":").code == CODE_JSON_UNEXPECTED_END);
    CHECK(err_of("\"abc").code == CODE_JSON_UNEXPECTED_END);
    CHECK(err_of("tru").code == CODE_JSON_UNEXPECTED_END);
    CHECK(err_of("trux").code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(err_of("[] []").code == CODE_JSON_TRAILING_GARBAGE);
    CHECK(err_of("1 x").code == CODE_JSON_TRAILING_GARBAGE);
}

TEST(comments_rejected) {
    CHECK(err_of("// hi\n[]").code == CODE_JSON_COMMENT);
    CHECK(err_of("/* x */ []").code == CODE_JSON_COMMENT);
    CHECK(err_of("[1, // x\n 2]").code == CODE_JSON_COMMENT);
    CHECK(err_of("{\"a\":1 /* x */}").code == CODE_JSON_COMMENT);
    CHECK(err_of("[1] // tail").code == CODE_JSON_COMMENT);
    CHECK(err_of("[/]").code == CODE_JSON_UNEXPECTED_CHARACTER);
}

TEST(duplicate_keys) {
    Error e = err_of("{\"a\":1,\"b\":{\"x\":1,\"y\":2,\"x\":3}}");
    CHECK(e.code == CODE_JSON_DUPLICATE_KEY);
    CHECK(e.path == "/b/x");
    CHECK(err_of("{\"a\":1,\"\\u0061\":2}").code == CODE_JSON_DUPLICATE_KEY);  // 转义后相同也算重复
    Value v;
    CHECK(ok("{\"a\":{\"x\":1},\"b\":{\"x\":2}}", v));  // 不同对象里同名键合法
}

TEST(string_errors) {
    CHECK(err_of(std::string("\"a\x01") + "b\"").code == CODE_JSON_CONTROL_CHARACTER);
    CHECK(err_of("\"a\nb\"").code == CODE_JSON_CONTROL_CHARACTER);
    CHECK(err_of("\"\\x\"").code == CODE_JSON_BAD_ESCAPE);
    CHECK(err_of("\"\\u12g4\"").code == CODE_JSON_BAD_ESCAPE);
    CHECK(err_of("\"\\u12\"").code == CODE_JSON_UNEXPECTED_END);
    CHECK(err_of("\"\\ud800\"").code == CODE_JSON_BAD_SURROGATE);
    CHECK(err_of("\"\\ud800x\"").code == CODE_JSON_BAD_SURROGATE);
    CHECK(err_of("\"\\udc00\"").code == CODE_JSON_BAD_SURROGATE);
    CHECK(err_of("\"\\ud800\\u0041\"").code == CODE_JSON_BAD_SURROGATE);
}

TEST(invalid_utf8) {
    CHECK(err_of("\"\xFF\"").code == CODE_JSON_INVALID_UTF8);
    CHECK(err_of("\"\xC0\x80\"").code == CODE_JSON_INVALID_UTF8);        // 过长编码
    CHECK(err_of("\"\xC1\xBF\"").code == CODE_JSON_INVALID_UTF8);
    CHECK(err_of("\"\xE0\x80\x80\"").code == CODE_JSON_INVALID_UTF8);
    CHECK(err_of("\"\xED\xA0\x80\"").code == CODE_JSON_INVALID_UTF8);    // 代理区
    CHECK(err_of("\"\xF4\x90\x80\x80\"").code == CODE_JSON_INVALID_UTF8);  // > U+10FFFF
    CHECK(err_of("\"\xE3\x81\"").code == CODE_JSON_INVALID_UTF8);        // 截断
    CHECK(err_of("\"\x80\"").code == CODE_JSON_INVALID_UTF8);            // 孤立续字节
    CHECK(err_of("{\"k\xFF\":1}").code == CODE_JSON_INVALID_UTF8);
    Value v;
    CHECK(ok("\"\xF4\x8F\xBF\xBF\"", v));  // U+10FFFF 合法
}

TEST(depth_limit) {
    auto nest = [](size_t n) { return std::string(n, '[') + std::string(n, ']'); };
    Value v;
    CHECK(ok(nest(json::kMaxDepth), v));
    Error e = err_of(nest(json::kMaxDepth + 1));
    CHECK(e.code == CODE_JSON_TOO_DEEP);
    CHECK(err_of(std::string(100000, '[')).code == CODE_JSON_TOO_DEEP);  // 不会栈溢出
    std::string o;
    for (size_t i = 0; i < json::kMaxDepth + 1; ++i) o += "{\"k\":";
    o += "1";
    for (size_t i = 0; i < json::kMaxDepth + 1; ++i) o += "}";
    CHECK(err_of(o).code == CODE_JSON_TOO_DEEP);
    json::Options opt;
    opt.max_depth = 2;
    Error er;
    std::string s = "[[[1]]]";
    CHECK(!json::parse(s.data(), s.size(), v, er, opt) && er.code == CODE_JSON_TOO_DEEP);
    s = "[[1]]";
    CHECK(json::parse(s.data(), s.size(), v, er, opt));
}

TEST(size_limit) {
    json::Options opt;
    opt.max_bytes = 4;
    Value v;
    Error e;
    std::string s = "[1,2,3]";
    CHECK(!json::parse(s.data(), s.size(), v, e, opt) && e.code == CODE_JSON_DOCUMENT_TOO_LARGE);
}

TEST(error_location_and_pointer) {
    Error e = err_of("{\n  \"a\": [\n    1,\n    @\n  ]\n}");
    CHECK(e.code == CODE_JSON_UNEXPECTED_CHARACTER);
    CHECK(e.line == 4 && e.column == 5);
    CHECK(e.path == "/a/1");
    CHECK(e.offset == 22);
    // 键里的 ~ 与 / 按 RFC 6901 转义
    e = err_of("{\"a/b~c\": [x]}");
    CHECK(e.path == "/a~1b~0c/0");
    e = err_of("[\r\n1,\r\n?]");
    CHECK(e.line == 3 && e.column == 1);
    uint32_t l, c;
    json::line_column("ab\ncd", 5, 4, l, c);
    CHECK(l == 2 && c == 1 + 1);
}

TEST(no_state_between_parses) {
    Value v;
    CHECK(!ok("[1,]", v));
    CHECK(ok("[1]", v));
    CHECK(v.arr.size() == 1);
}

TFW_MAIN()
