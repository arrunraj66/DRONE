// Cfg: reads a flat text file of "key = value" lines. Used for the vehicle file (input)
// and derived.cfg (output of quad_sizing). Lines starting with # are comments.
#pragma once
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

class Cfg {
public:
    explicit Cfg(const std::string& path) {
        std::ifstream f(path);
        if (!f) throw std::runtime_error("cannot open " + path);
        std::string line;
        while (std::getline(f, line)) {
            auto hash = line.find('#');
            if (hash != std::string::npos) line.erase(hash);       // drop comments
            auto eq = line.find('=');
            if (eq == std::string::npos) continue;
            const std::string key = trim(line.substr(0, eq));
            if (kv_.count(key)) dup_.push_back(key);                  // the same key twice: the last one wins, but the file is probably wrong
            kv_[key] = trim(line.substr(eq + 1));
        }
    }
    bool has(const std::string& key) const { return kv_.count(key) > 0; }

    double num(const std::string& key) const {           // missing key = loud error, never a silent default
        return std::stod(raw(key));
    }
    std::string str(const std::string& key) const { return raw(key); }
    const std::vector<std::string>& duplicates() const { return dup_; }   // keys that appeared more than once in the file
    const std::map<std::string, std::string>& entries() const { return kv_; }   // every key and its text, sorted by key

private:
    const std::string& raw(const std::string& key) const {
        auto it = kv_.find(key);
        if (it == kv_.end()) throw std::runtime_error("missing key: " + key);
        return it->second;
    }
    static std::string trim(const std::string& s) {
        auto a = s.find_first_not_of(" \t\r"), b = s.find_last_not_of(" \t\r");
        return a == std::string::npos ? "" : s.substr(a, b - a + 1);
    }
    std::map<std::string, std::string> kv_;
    std::vector<std::string> dup_;
};
