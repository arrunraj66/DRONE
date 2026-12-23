// plugin.h: compile a C++ file you typed and load it into the running program (piece 64a).
// PC side only: the board never uses this (it has no compiler and no dlopen). Needs g++ on the PC.
#pragma once
#include <dlfcn.h>
#include <sys/wait.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <vector>

namespace plug {

struct Diag { int line = 0, col = 0;  bool error = true;  std::string text; };   // one message from the compiler

struct BuildResult {
    bool ok = false;                 // true = it compiled (warnings are allowed)
    std::string so_path, log;        // the finished library, and everything the compiler said
    std::vector<Diag> diags;         // the messages that have a line number, in order
    double seconds = 0;
};

inline std::string shell_quote(const std::string& s) {               // 'text', with any ' inside written as '\''
    std::string r = "'";
    for (char c : s) { if (c == '\'') r += "'\\''"; else r += c; }
    return r + "'";
}

// The compiler writes lines like  path/file.cpp:12:5: error: text . Lines that look different stay in the log only.
inline std::vector<Diag> parse_diags(const std::string& log) {
    std::vector<Diag> out;
    size_t pos = 0;
    while (pos < log.size()) {
        size_t nl = log.find('\n', pos);
        if (nl == std::string::npos) nl = log.size();
        const std::string line = log.substr(pos, nl - pos);
        pos = nl + 1;
        size_t k = std::string::npos, skip = 0;  bool err = true;
        if ((k = line.find(": error: ")) != std::string::npos) skip = 9;
        else if ((k = line.find(": fatal error: ")) != std::string::npos) skip = 15;
        else if ((k = line.find(": warning: ")) != std::string::npos) { skip = 11;  err = false; }
        else continue;
        const std::string before = line.substr(0, k);                // path:12:5
        const size_t c2 = before.rfind(':');
        if (c2 == std::string::npos || c2 == 0) continue;
        const size_t c1 = before.rfind(':', c2 - 1);
        if (c1 == std::string::npos) continue;
        Diag d;  d.error = err;  d.line = std::atoi(before.substr(c1 + 1, c2 - c1 - 1).c_str());  d.col = std::atoi(before.substr(c2 + 1).c_str());
        d.text = line.substr(k + skip);
        out.push_back(d);
    }
    return out;
}

// Compile src_path into out_dir/<name>_<serial>.so . A new serial each time, because the system keeps a library
// that was loaded under one name and would hand back the OLD code. include_dir is the folder holding user_api.h.
inline BuildResult build(const std::string& src_path, const std::string& out_dir, const std::string& include_dir, int serial) {
    BuildResult r;
    std::error_code ec;  std::filesystem::create_directories(out_dir, ec);
    r.so_path = out_dir + "/" + std::filesystem::path(src_path).stem().string() + "_" + std::to_string(serial) + ".so";
    // Same rule as the board code: no exceptions, no run-time type information.
    const std::string cmd = "g++ -std=c++17 -O2 -shared -fPIC -fno-exceptions -fno-rtti -Wall -Wextra -I" + shell_quote(include_dir)
                          + " -o " + shell_quote(r.so_path) + " " + shell_quote(src_path) + " 2>&1";
    const auto t0 = std::chrono::steady_clock::now();
    FILE* p = popen(cmd.c_str(), "r");
    if (!p) { r.log = "could not start g++ (is it installed?)";  return r; }
    char buf[512];
    while (std::fgets(buf, sizeof buf, p)) r.log += buf;
    const int rc = pclose(p);
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    r.diags = parse_diags(r.log);
    r.ok = rc != -1 && WIFEXITED(rc) && WEXITSTATUS(rc) == 0;
    if (!r.ok && r.log.empty()) r.log = "g++ failed without a message";
    return r;
}

class Lib {                                       // one loaded library; closed when this goes away
public:
    Lib() = default;
    Lib(const Lib&) = delete;
    Lib& operator=(const Lib&) = delete;
    ~Lib() { close(); }
    bool open(const std::string& path, std::string* err = nullptr) {
        close();
        h_ = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (!h_) { const char* e = dlerror();  if (err) *err = e ? e : "dlopen failed";  return false; }
        return true;
    }
    void close() { if (h_) { dlclose(h_);  h_ = nullptr; } }
    bool is_open() const { return h_ != nullptr; }
    template <class F> F sym(const char* name) const { return h_ ? reinterpret_cast<F>(dlsym(h_, name)) : nullptr; }   // nullptr = not exported
private:
    void* h_ = nullptr;
};

}  // namespace plug
