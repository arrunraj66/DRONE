// user_code.h: the manager behind the code editor page (piece 64d). PC side only.
// It keeps your typed files in the folder user/, builds one when you ask, and hands the result to the guard (guard.h).
// A build that fails changes nothing: the last good build keeps flying and the compiler's messages are kept to show.
#pragma once
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>
#include "guard.h"
#include "plugin.h"

namespace usercode {

struct Block {
    std::string name, file, update_fn;          // "Rate loop", "rate_loop.cpp", "rate_update"
    std::string text;                           // what is in the editor box right now
    std::string built_text;                     // the text of the last good build
    bool on = true;                             // false = fly the built-in loop even if a build exists
    bool last_ok = true;                        // did the last BUILD work?
    std::string status = "not built yet", log;
    std::vector<plug::Diag> diags;              // messages with a line number, from the last BUILD
    std::unique_ptr<plug::Lib> lib;             // the good build, if there is one
};

class Editor {
public:
    Editor(std::string repo_dir, std::string user_dir) : repo_(std::move(repo_dir)), dir_(std::move(user_dir)) {
        blocks.resize(3);
        blocks[0].name = "Rate loop";   blocks[0].file = "rate_loop.cpp";   blocks[0].update_fn = "rate_update";
        blocks[1].name = "Angle loop";  blocks[1].file = "angle_loop.cpp";  blocks[1].update_fn = "angle_update";
        blocks[2].name = "Attitude filter";  blocks[2].file = "attitude_filter.cpp";  blocks[2].update_fn = "att_update";
    }
    std::vector<Block> blocks;                  // 0 = rate loop, 1 = angle loop, 2 = attitude filter (Kalman)

    // Reads user/<file>; a file that is not there yet is started from the template in config/templates/.
    void load_all() {
        std::error_code ec;  std::filesystem::create_directories(dir_, ec);
        for (size_t i = 0; i < blocks.size(); ++i) {
            if (!std::filesystem::exists(path(i))) write(path(i), read(template_path(i)));
            blocks[i].text = read(path(i));
        }
    }
    bool save(size_t i) { return write(path(i), blocks[i].text); }
    void reset_to_template(size_t i) { blocks[i].text = read(template_path(i)); }      // only the box: press BUILD to use it
    bool edited_since_build(size_t i) const { return blocks[i].text != blocks[i].built_text; }

    // Saves the box, compiles it, and if that worked loads it in place of the old build. Returns true on success.
    bool build(size_t i) {
        Block& b = blocks[i];
        save(i);
        const plug::BuildResult r = plug::build(path(i), dir_ + "/.build", repo_ + "/libs", ++serial_);
        b.log = r.log;  b.diags = r.diags;
        int errs = 0, warns = 0, first = 0;
        for (const plug::Diag& d : r.diags) { if (d.error) { if (!errs) first = d.line;  ++errs; } else ++warns; }
        std::unique_ptr<plug::Lib> nl(new plug::Lib);
        std::string why;
        b.last_ok = r.ok && nl->open(r.so_path, &why);
        if (!b.last_ok) {
            b.status = r.ok ? "NOT loaded: " + why : "NOT built: " + std::to_string(errs ? errs : 1) + " error(s)" + (first ? ", first on line " + std::to_string(first) : "")
                                                   + (b.lib ? ". The last good build is still flying." : ".");
            return false;
        }
        b.built_text = b.text;
        std::unique_ptr<plug::Lib> old = std::move(b.lib);
        b.lib = std::move(nl);
        apply();                                // the old library is closed only after the guard knows the new one
        old.reset();
        char s[160];  std::snprintf(s, sizeof s, "built in %.2f s, %d warning(s)", r.seconds, warns);
        b.status = s;
        if (!b.lib->sym<void*>(b.update_fn.c_str())) b.status += ". It has no " + b.update_fn + ", so the built-in loop stays in use.";
        return true;
    }
    void set_on(size_t i, bool on) { blocks[i].on = on;  apply(); }

    // Gives the guard the functions of every block that is on and built. Call set_user_hooks on the flight after this.
    void apply() {
        plug::Sandbox::Fns f;
        const Block& r = blocks[0];  const Block& a = blocks[1];  const Block& k = blocks[2];
        if (r.on && r.lib) { f.rate_update = r.lib->sym<UserRateUpdateFn>("rate_update");  f.rate_reset = r.lib->sym<UserResetFn>("rate_reset"); }
        if (a.on && a.lib) { f.angle_update = a.lib->sym<UserAngleUpdateFn>("angle_update");  f.angle_reset = a.lib->sym<UserResetFn>("angle_reset"); }
        if (k.on && k.lib) { f.att_update = k.lib->sym<UserAttUpdateFn>("att_update");  f.att_reset = k.lib->sym<UserResetFn>("att_reset");  f.att_debug = k.lib->sym<UserDebugFn>("att_debug"); }
        plug::Sandbox::instance().set(f);
    }
    // Fills any struct that has the four hook members (Flight::UserHooks) with the guarded stand-ins.
    template <class H> H hooks() const {
        const plug::Sandbox& s = plug::Sandbox::instance();
        H h;  h.rate_reset = s.rate_reset();  h.rate_update = s.rate_update();  h.angle_reset = s.angle_reset();  h.angle_update = s.angle_update();
        h.att_reset = s.att_reset();  h.att_update = s.att_update();
        return h;
    }
    const std::string& dir() const { return dir_; }

private:
    std::string repo_, dir_;  int serial_ = 0;
    std::string path(size_t i) const { return dir_ + "/" + blocks[i].file; }
    std::string template_path(size_t i) const { return repo_ + "/config/templates/" + blocks[i].file; }
    static std::string read(const std::string& p) { std::ifstream f(p);  return std::string(std::istreambuf_iterator<char>(f), {}); }
    static bool write(const std::string& p, const std::string& t) { std::ofstream f(p, std::ios::binary);  f << t;  return (bool)f; }
};

}  // namespace usercode
