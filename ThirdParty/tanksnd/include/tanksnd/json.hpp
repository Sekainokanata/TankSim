// Minimal JSON reader (no dependencies). Used only at initialisation,
// never in the audio callback. Supports objects, arrays, numbers, strings,
// true/false/null. Numbers are kept as double.
#pragma once
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace tanksnd {

class Json {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };
    Json() = default;
    static Json parse(const std::string& text);
    static Json load(const std::string& path);

    Type type() const { return t_; }
    bool isNull() const { return t_ == Type::Null; }
    bool isNumber() const { return t_ == Type::Number; }
    bool isString() const { return t_ == Type::String; }
    bool isArray() const { return t_ == Type::Array; }
    bool isObject() const { return t_ == Type::Object; }

    double num() const;
    const std::string& str() const;
    bool boolean() const;
    size_t size() const;
    const Json& operator[](size_t i) const;
    const Json& operator[](const std::string& k) const;
    bool has(const std::string& k) const;
    const std::map<std::string, Json>& items() const;
    std::vector<double> numArray() const;   // array of numbers (or a single number)
    // value at a dotted path: "contact.sprocket_eff_mass" ; if the node is an
    // object with key "value", that is returned (params yaml convention).
    const Json& at(const std::string& dotted) const;
    double get(const std::string& dotted) const { return at(dotted).num(); }
    double get(const std::string& dotted, double dflt) const;

private:
    Type t_ = Type::Null;
    double n_ = 0;
    bool b_ = false;
    std::string s_;
    std::vector<Json> a_;
    std::map<std::string, Json> o_;
    friend class JsonParser;
};

}  // namespace tanksnd
