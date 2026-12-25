// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "text/json.h"
#include "common/myr_sha256.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <set>
#include <system_error>

#include "text/utf8.h"

namespace miyura_rig {
namespace json {

const Value* Value::find(std::string_view key) const {
    if (type != Type::Object) return nullptr;
    for (size_t i = 0; i < keys.size(); ++i)
        if (keys[i] == key) return &vals[i];
    return nullptr;
}

bool Value::as_uint64(uint64_t& out) const {
    if (type != Type::Number || !integral || !mag_fits) return false;
    if (negative && mag != 0) return false;
    out = mag;
    return true;
}

bool Value::as_int64(int64_t& out) const {
    if (type != Type::Number || !integral || !mag_fits) return false;
    if (!negative) {
        if (mag > static_cast<uint64_t>(INT64_MAX)) return false;
        out = static_cast<int64_t>(mag);
    } else {
        if (mag > static_cast<uint64_t>(INT64_MAX) + 1u) return false;
        out = static_cast<int64_t>(0 - mag);
    }
    return true;
}

void line_column(const char* data, size_t len, size_t offset, uint32_t& line, uint32_t& column) {
    uint32_t l = 1, c = 1;
    if (offset > len) offset = len;
    for (size_t i = 0; i < offset; ++i) {
        char ch = data[i];
        if (ch == '\n') {
            ++l; c = 1;
        } else if (ch == '\r') {
            if (i + 1 < offset && data[i + 1] == '\n') ++i;
            ++l; c = 1;
        } else {
            ++c;
        }
    }
    line = l;
    column = c;
}

namespace {

class Parser {
public:
    Parser(const char* d, size_t n, const Options& o, Error& e)
        : p_(reinterpret_cast<const unsigned char*>(d)), n_(n), opt_(o), err_(e) {}

    bool run(Value& out) {
        if (n_ > opt_.max_bytes) return fail(CODE_JSON_DOCUMENT_TOO_LARGE, 0);
        if (n_ >= 3 && p_[0] == 0xEF && p_[1] == 0xBB && p_[2] == 0xBF) pos_ = 3;
        skip_ws();
        if (!ws_ok_) return false;
        if (pos_ >= n_) return fail(CODE_JSON_EMPTY_DOCUMENT, pos_);
        if (!value(out, 0)) return false;
        skip_ws();
        if (!ws_ok_) return false;
        if (pos_ < n_) return fail(CODE_JSON_TRAILING_GARBAGE, pos_);
        return true;
    }

private:
    const unsigned char* p_;
    size_t n_;
    size_t pos_ = 0;
    Options opt_;
    Error& err_;
    std::vector<std::string> path_;
    bool ws_ok_ = true;  // skip_ws 遇到注释时置 false 并已写好错误

    bool fail(uint32_t code, size_t at) {
        err_.code = code;
        err_.offset = at;
        err_.object_kind = 1;
        std::string ptr;
        for (const auto& t : path_) pointer_append(ptr, t);
        err_.path = ptr;
        return false;
    }

    void skip_ws() {
        while (pos_ < n_) {
            unsigned char c = p_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') { ++pos_; continue; }
            if (c == '/' && pos_ + 1 < n_ && (p_[pos_ + 1] == '/' || p_[pos_ + 1] == '*')) {
                ws_ok_ = false;
                fail(CODE_JSON_COMMENT, pos_);
                return;
            }
            break;
        }
    }

    bool value(Value& v, size_t depth) {
        v.offset = pos_;
        if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, pos_);
        unsigned char c = p_[pos_];
        switch (c) {
            case '{': return object(v, depth + 1);
            case '[': return array(v, depth + 1);
            case '"': v.type = Type::String; return string(v.s);
            case 't': return literal("true", v, Type::Bool, true);
            case 'f': return literal("false", v, Type::Bool, false);
            case 'n': return literal("null", v, Type::Null, false);
            default:
                if (c == '-' || (c >= '0' && c <= '9')) return number(v);
                return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_);
        }
    }

    bool literal(const char* word, Value& v, Type t, bool bv) {
        size_t i = 0;
        for (; word[i]; ++i) {
            if (pos_ + i >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            if (p_[pos_ + i] != static_cast<unsigned char>(word[i]))
                return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_ + i);
        }
        pos_ += i;
        v.type = t;
        v.b = bv;
        return true;
    }

    bool number(Value& v) {
        size_t start = pos_;
        size_t i = pos_;
        bool neg = false;
        if (p_[i] == '-') { neg = true; ++i; }
        if (i >= n_) return fail(CODE_JSON_BAD_NUMBER, i);
        if (p_[i] == '0') {
            ++i;
            if (i < n_ && p_[i] >= '0' && p_[i] <= '9') return fail(CODE_JSON_BAD_NUMBER, i);
        } else if (p_[i] >= '1' && p_[i] <= '9') {
            while (i < n_ && p_[i] >= '0' && p_[i] <= '9') ++i;
        } else {
            return fail(CODE_JSON_BAD_NUMBER, i);
        }
        size_t int_end = i;
        bool integral = true;
        if (i < n_ && p_[i] == '.') {
            integral = false;
            ++i;
            if (i >= n_ || p_[i] < '0' || p_[i] > '9') return fail(CODE_JSON_BAD_NUMBER, i);
            while (i < n_ && p_[i] >= '0' && p_[i] <= '9') ++i;
        }
        if (i < n_ && (p_[i] == 'e' || p_[i] == 'E')) {
            integral = false;
            ++i;
            if (i < n_ && (p_[i] == '+' || p_[i] == '-')) ++i;
            if (i >= n_ || p_[i] < '0' || p_[i] > '9') return fail(CODE_JSON_BAD_NUMBER, i);
            while (i < n_ && p_[i] >= '0' && p_[i] <= '9') ++i;
        }
        const char* b = reinterpret_cast<const char*>(p_) + start;
        const char* e = reinterpret_cast<const char*>(p_) + i;
        float f = 0.0f;
        std::from_chars_result r = std::from_chars(b, e, f, std::chars_format::general);
        if (r.ec == std::errc::result_out_of_range) {
            // Below the binary32 range (a binary64 field such as a rest matrix element of 3.5e-46) rounds to the nearest binary32
            // like any other number; only a magnitude above the binary32 range is refused.
            double d = 0.0;
            const std::from_chars_result rd = std::from_chars(b, e, d, std::chars_format::general);
            const char* x = std::find_if(b, e, [](char c) { return c == 'e' || c == 'E'; });
            const bool neg_exp = x != e && x + 1 != e && x[1] == '-';
            const bool tiny = rd.ptr == e && ((rd.ec == std::errc() && std::fabs(d) < 1.0) ||
                                              (rd.ec == std::errc::result_out_of_range && neg_exp));
            if (!tiny) return fail(CODE_JSON_NUMBER_OUT_OF_RANGE, start);
            f = static_cast<float>(rd.ec == std::errc() ? d : 0.0);
            if (f == 0.0f && p_[start] == '-') f = -0.0f;
            r.ec = std::errc();
            r.ptr = e;
        }
        if (r.ec != std::errc() || r.ptr != e) return fail(CODE_JSON_BAD_NUMBER, start);
        v.type = Type::Number;
        v.f = f;
        v.integral = integral;
        v.negative = neg;
        v.mag_fits = false;
        v.mag = 0;
        if (integral) {
            uint64_t m = 0;
            bool ok = true;
            for (size_t k = neg ? start + 1 : start; k < int_end; ++k) {
                unsigned d = p_[k] - '0';
                if (m > (UINT64_MAX - d) / 10) { ok = false; break; }
                m = m * 10 + d;
            }
            v.mag_fits = ok;
            v.mag = ok ? m : 0;
        }
        pos_ = i;
        return true;
    }

    static int hexval(unsigned char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    bool hex4(size_t at, uint32_t& out) {
        if (at + 4 > n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
        uint32_t v = 0;
        for (size_t k = 0; k < 4; ++k) {
            int h = hexval(p_[at + k]);
            if (h < 0) return fail(CODE_JSON_BAD_ESCAPE, at + k);
            v = (v << 4) | static_cast<uint32_t>(h);
        }
        out = v;
        return true;
    }

    bool string(std::string& out) {
        out.clear();
        ++pos_;  // 开引号
        for (;;) {
            if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            unsigned char c = p_[pos_];
            if (c == '"') { ++pos_; return true; }
            if (c < 0x20) return fail(CODE_JSON_CONTROL_CHARACTER, pos_);
            if (c == '\\') {
                if (pos_ + 1 >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
                unsigned char e = p_[pos_ + 1];
                switch (e) {
                    case '"': out.push_back('"'); pos_ += 2; break;
                    case '\\': out.push_back('\\'); pos_ += 2; break;
                    case '/': out.push_back('/'); pos_ += 2; break;
                    case 'b': out.push_back('\b'); pos_ += 2; break;
                    case 'f': out.push_back('\f'); pos_ += 2; break;
                    case 'n': out.push_back('\n'); pos_ += 2; break;
                    case 'r': out.push_back('\r'); pos_ += 2; break;
                    case 't': out.push_back('\t'); pos_ += 2; break;
                    case 'u': {
                        uint32_t u;
                        if (!hex4(pos_ + 2, u)) return false;
                        size_t used = 6;
                        if (u >= 0xD800 && u <= 0xDBFF) {
                            if (pos_ + 8 <= n_ && p_[pos_ + 6] == '\\' && p_[pos_ + 7] == 'u') {
                                uint32_t lo;
                                if (!hex4(pos_ + 8, lo)) return false;
                                if (lo < 0xDC00 || lo > 0xDFFF) return fail(CODE_JSON_BAD_SURROGATE, pos_);
                                u = 0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00);
                                used = 12;
                            } else {
                                return fail(CODE_JSON_BAD_SURROGATE, pos_);
                            }
                        } else if (u >= 0xDC00 && u <= 0xDFFF) {
                            return fail(CODE_JSON_BAD_SURROGATE, pos_);
                        }
                        utf8_append(out, u);
                        pos_ += used;
                        break;
                    }
                    default: return fail(CODE_JSON_BAD_ESCAPE, pos_ + 1);
                }
                continue;
            }
            if (c < 0x80) { out.push_back(static_cast<char>(c)); ++pos_; continue; }
            uint32_t cp;
            size_t len = utf8_decode(p_ + pos_, n_ - pos_, cp);
            if (len == 0) return fail(CODE_JSON_INVALID_UTF8, pos_);
            out.append(reinterpret_cast<const char*>(p_) + pos_, len);
            pos_ += len;
        }
    }

    bool array(Value& v, size_t depth) {
        if (depth > opt_.max_depth) return fail(CODE_JSON_TOO_DEEP, pos_);
        v.type = Type::Array;
        ++pos_;
        skip_ws();
        if (!ws_ok_) return false;
        if (pos_ < n_ && p_[pos_] == ']') { ++pos_; return true; }
        for (size_t idx = 0;; ++idx) {
            v.arr.emplace_back();
            path_.push_back(std::to_string(idx));
            if (!value(v.arr.back(), depth)) return false;
            path_.pop_back();
            skip_ws();
            if (!ws_ok_) return false;
            if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            if (p_[pos_] == ',') {
                ++pos_;
                skip_ws();
                if (!ws_ok_) return false;
                if (pos_ < n_ && p_[pos_] == ']') return fail(CODE_JSON_TRAILING_COMMA, pos_);
                continue;
            }
            if (p_[pos_] == ']') { ++pos_; return true; }
            return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_);
        }
    }

    bool object(Value& v, size_t depth) {
        if (depth > opt_.max_depth) return fail(CODE_JSON_TOO_DEEP, pos_);
        v.type = Type::Object;
        ++pos_;
        skip_ws();
        if (!ws_ok_) return false;
        if (pos_ < n_ && p_[pos_] == '}') { ++pos_; return true; }
        std::set<std::string> seen;
        for (;;) {
            if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            if (p_[pos_] != '"') return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_);
            size_t key_at = pos_;
            std::string key;
            if (!string(key)) return false;
            path_.push_back(key);
            if (!seen.insert(key).second) return fail(CODE_JSON_DUPLICATE_KEY, key_at);
            skip_ws();
            if (!ws_ok_) return false;
            if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            if (p_[pos_] != ':') return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_);
            ++pos_;
            skip_ws();
            if (!ws_ok_) return false;
            v.keys.push_back(std::move(key));
            v.vals.emplace_back();
            if (!value(v.vals.back(), depth)) return false;
            path_.pop_back();
            skip_ws();
            if (!ws_ok_) return false;
            if (pos_ >= n_) return fail(CODE_JSON_UNEXPECTED_END, n_);
            if (p_[pos_] == ',') {
                ++pos_;
                skip_ws();
                if (!ws_ok_) return false;
                if (pos_ < n_ && p_[pos_] == '}') return fail(CODE_JSON_TRAILING_COMMA, pos_);
                continue;
            }
            if (p_[pos_] == '}') { ++pos_; return true; }
            return fail(CODE_JSON_UNEXPECTED_CHARACTER, pos_);
        }
    }
};

}  // namespace

bool parse(const char* data, size_t len, Value& out, Error& err, const Options& opt) {
    err = Error();
    Parser p(data, len, opt, err);
    out = Value();
    if (!p.run(out)) {
        line_column(data, len, static_cast<size_t>(err.offset), err.line, err.column);
        return false;
    }
    return true;
}

void canonical(const Value& v, std::string& o) {
    switch (v.type) {
        case Type::Null: o += "null"; return;
        case Type::Bool: o += v.b ? "true" : "false"; return;
        case Type::Number: {
            if (v.integral && v.mag_fits) {
                if (v.negative && v.mag != 0u) o += '-';
                o += std::to_string(v.mag);
                return;
            }
            char b[48];
            const std::to_chars_result r = std::to_chars(b, b + sizeof b, v.f);
            o.append(b, r.ptr);
            return;
        }
        case Type::String: {
            o += '"';
            for (unsigned char ch : v.s) {
                if (ch == '"' || ch == '\\') {
                    o += '\\';
                    o += static_cast<char>(ch);
                } else if (ch < 0x20) {
                    static const char* hx = "0123456789abcdef";
                    o += "\\u00";
                    o += hx[ch >> 4];
                    o += hx[ch & 15u];
                } else {
                    o += static_cast<char>(ch);
                }
            }
            o += '"';
            return;
        }
        case Type::Array:
            o += '[';
            for (size_t i = 0; i < v.arr.size(); ++i) {
                if (i) o += ',';
                canonical(v.arr[i], o);
            }
            o += ']';
            return;
        case Type::Object:
            o += '{';
            for (size_t i = 0; i < v.keys.size(); ++i) {
                if (i) o += ',';
                Value k;
                k.type = Type::String;
                k.s = v.keys[i];
                canonical(k, o);
                o += ':';
                canonical(v.vals[i], o);
            }
            o += '}';
            return;
    }
}

std::string sha256_hex(const std::string& s) {
    uint8_t d[32];
    miyura::sha256(s.data(), s.size(), d);
    static const char* hx = "0123456789abcdef";
    std::string r;
    for (uint8_t x : d) {
        r += hx[x >> 4];
        r += hx[x & 15u];
    }
    return r;
}

}  // namespace json
}  // namespace miyura_rig
