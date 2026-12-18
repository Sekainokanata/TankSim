#include "tanksnd/json.hpp"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace tanksnd {

class JsonParser {
public:
    explicit JsonParser(const std::string& s) : s_(s) {}
    Json parseValue() {
        ws();
        if (p_ >= s_.size()) fail("unexpected end");
        char c = s_[p_];
        if (c == '{') return obj();
        if (c == '[') return arr();
        if (c == '"') { Json j; j.t_ = Json::Type::String; j.s_ = string(); return j; }
        if (s_.compare(p_, 4, "true") == 0) { p_ += 4; Json j; j.t_ = Json::Type::Bool; j.b_ = true; return j; }
        if (s_.compare(p_, 5, "false") == 0) { p_ += 5; Json j; j.t_ = Json::Type::Bool; return j; }
        if (s_.compare(p_, 4, "null") == 0) { p_ += 4; return Json(); }
        if (s_.compare(p_, 3, "NaN") == 0) { p_ += 3; Json j; j.t_ = Json::Type::Number; j.n_ = std::nan(""); return j; }
        if (s_.compare(p_, 8, "Infinity") == 0) { p_ += 8; Json j; j.t_ = Json::Type::Number; j.n_ = 1e308 * 10; return j; }
        if (s_.compare(p_, 9, "-Infinity") == 0) { p_ += 9; Json j; j.t_ = Json::Type::Number; j.n_ = -1e308 * 10; return j; }
        return number();
    }
    void end() { ws(); if (p_ != s_.size()) fail("trailing characters"); }

private:
    const std::string& s_;
    size_t p_ = 0;
    [[noreturn]] void fail(const char* m) {
        throw std::runtime_error(std::string("json: ") + m + " at " + std::to_string(p_));
    }
    void ws() { while (p_ < s_.size() && (s_[p_] == ' ' || s_[p_] == '\n' || s_[p_] == '\r' || s_[p_] == '\t')) ++p_; }
    void expect(char c) { ws(); if (p_ >= s_.size() || s_[p_] != c) fail("unexpected character"); ++p_; }
    Json number() {
        const char* b = s_.c_str() + p_;
        char* e = nullptr;
        double v = std::strtod(b, &e);
        if (e == b) fail("bad number");
        p_ += size_t(e - b);
        Json j; j.t_ = Json::Type::Number; j.n_ = v; return j;
    }
    static void utf8(std::string& o, unsigned cp) {
        if (cp < 0x80) o += char(cp);
        else if (cp < 0x800) { o += char(0xC0 | (cp >> 6)); o += char(0x80 | (cp & 0x3F)); }
        else if (cp < 0x10000) { o += char(0xE0 | (cp >> 12)); o += char(0x80 | ((cp >> 6) & 0x3F)); o += char(0x80 | (cp & 0x3F)); }
        else { o += char(0xF0 | (cp >> 18)); o += char(0x80 | ((cp >> 12) & 0x3F)); o += char(0x80 | ((cp >> 6) & 0x3F)); o += char(0x80 | (cp & 0x3F)); }
    }
    std::string string() {
        expect('"');
        std::string o;
        while (p_ < s_.size() && s_[p_] != '"') {
            char c = s_[p_++];
            if (c != '\\') { o += c; continue; }
            if (p_ >= s_.size()) fail("bad escape");
            char e = s_[p_++];
            switch (e) {
                case 'n': o += '\n'; break; case 't': o += '\t'; break; case 'r': o += '\r'; break;
                case 'b': o += '\b'; break; case 'f': o += '\f'; break;
                case 'u': {
                    unsigned cp = unsigned(std::stoul(s_.substr(p_, 4), nullptr, 16)); p_ += 4;
                    if (cp >= 0xD800 && cp < 0xDC00 && s_.compare(p_, 2, "\\u") == 0) {
                        unsigned lo = unsigned(std::stoul(s_.substr(p_ + 2, 4), nullptr, 16)); p_ += 6;
                        cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                    }
                    utf8(o, cp); break;
                }
                default: o += e;
            }
        }
        if (p_ >= s_.size()) fail("unterminated string");
        ++p_;
        return o;
    }
    Json arr() {
        expect('[');
        Json j; j.t_ = Json::Type::Array;
        ws();
        if (p_ < s_.size() && s_[p_] == ']') { ++p_; return j; }
        for (;;) {
            j.a_.push_back(parseValue());
            ws();
            if (p_ < s_.size() && s_[p_] == ',') { ++p_; continue; }
            expect(']'); return j;
        }
    }
    Json obj() {
        expect('{');
        Json j; j.t_ = Json::Type::Object;
        ws();
        if (p_ < s_.size() && s_[p_] == '}') { ++p_; return j; }
        for (;;) {
            ws();
            std::string k = string();
            expect(':');
            j.o_[k] = parseValue();
            ws();
            if (p_ < s_.size() && s_[p_] == ',') { ++p_; continue; }
            expect('}'); return j;
        }
    }
};

Json Json::parse(const std::string& text) {
    JsonParser p(text);
    Json j = p.parseValue();
    p.end();
    return j;
}

Json Json::load(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("json: cannot open " + path);
    std::stringstream ss; ss << f.rdbuf();
    return parse(ss.str());
}

static const Json kNull;

double Json::num() const {
    if (t_ == Type::Number) return n_;
    if (t_ == Type::Bool) return b_ ? 1.0 : 0.0;
    if (t_ == Type::String) return std::strtod(s_.c_str(), nullptr);
    if (t_ == Type::Object && o_.count("value")) return o_.at("value").num();
    throw std::runtime_error("json: not a number");
}
const std::string& Json::str() const {
    if (t_ == Type::Object && o_.count("value")) return o_.at("value").str();
    if (t_ != Type::String) throw std::runtime_error("json: not a string");
    return s_;
}
bool Json::boolean() const { return t_ == Type::Bool ? b_ : num() != 0.0; }
size_t Json::size() const { return t_ == Type::Array ? a_.size() : t_ == Type::Object ? o_.size() : 0; }
const Json& Json::operator[](size_t i) const {
    if (t_ != Type::Array || i >= a_.size()) throw std::runtime_error("json: index out of range");
    return a_[i];
}
const Json& Json::operator[](const std::string& k) const {
    if (t_ != Type::Object) throw std::runtime_error("json: not an object (key " + k + ")");
    auto it = o_.find(k);
    if (it == o_.end()) throw std::runtime_error("json: missing key " + k);
    return it->second;
}
bool Json::has(const std::string& k) const { return t_ == Type::Object && o_.count(k) != 0; }
const std::map<std::string, Json>& Json::items() const { return o_; }
std::vector<double> Json::numArray() const {
    const Json& n = (t_ == Type::Object && o_.count("value")) ? o_.at("value") : *this;
    std::vector<double> v;
    if (n.t_ == Type::Array) for (auto& x : n.a_) v.push_back(x.num());
    else v.push_back(n.num());
    return v;
}
const Json& Json::at(const std::string& dotted) const {
    const Json* n = this;
    size_t b = 0;
    while (b <= dotted.size()) {
        size_t e = dotted.find('.', b);
        if (e == std::string::npos) e = dotted.size();
        n = &(*n)[dotted.substr(b, e - b)];
        b = e + 1;
    }
    if (n->t_ == Type::Object && n->o_.count("value")) return n->o_.at("value");
    return *n;
}
double Json::get(const std::string& dotted, double dflt) const {
    try { return at(dotted).num(); } catch (...) { return dflt; }
}

}  // namespace tanksnd
