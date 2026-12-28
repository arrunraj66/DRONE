// voice.h: speak the call-outs. It runs the computer's own speech program (spd-say or espeak-ng) with the words as one
// argument. No shell is involved, so words that came from the drone can never be run as a command.
#pragma once
#include <signal.h>
#include <spawn.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdlib>
#include <deque>
#include <string>
#include <vector>
#include "callouts.h"

extern char** environ;

namespace voice {

inline std::string find_program(const char* name) {
    const char* path = std::getenv("PATH");  std::string all = path ? path : "/usr/bin:/bin";
    for (size_t at = 0; at <= all.size();) {
        size_t e = all.find(':', at);  if (e == std::string::npos) e = all.size();
        const std::string full = all.substr(at, e - at) + "/" + name;
        if (e > at && ::access(full.c_str(), X_OK) == 0) return full;
        at = e + 1;
    }
    return "";
}

struct Speaker {
    bool on = false;                                   // off until ticked on the SETUP page
    callouts::Options opt;
    callouts::Caller caller;
    std::string program;  bool wait_flag = false;
    std::deque<std::string> queue, history;            // history: newest last, shown on the page even with no voice
    pid_t child = -1;

    Speaker() {
        program = find_program("spd-say");  wait_flag = !program.empty();
        if (program.empty()) program = find_program("espeak-ng");
        if (program.empty()) program = find_program("espeak");
    }
    void add(const callouts::Phrase& p) {
        history.push_back(p.text);  while (history.size() > 12) history.pop_front();
        if (!on || program.empty()) return;
        if (p.urgent) queue.push_front(p.text);  else queue.push_back(p.text);
        while (queue.size() > 5) queue.pop_back();     // old chatter is worth less than being on time
    }
    void pump() {                                      // call every frame: one sentence at a time
        if (child > 0) { int st;  if (::waitpid(child, &st, WNOHANG) == 0) return;  child = -1; }
        if (queue.empty() || program.empty()) return;
        const std::string words = queue.front();  queue.pop_front();
        std::vector<std::string> a = {program};
        if (wait_flag) a.push_back("--wait");          // so the program lasts as long as the sentence
        a.push_back("--");  a.push_back(words);
        std::vector<char*> argv;  for (std::string& s : a) argv.push_back(&s[0]);
        argv.push_back(nullptr);
        if (posix_spawn(&child, program.c_str(), nullptr, nullptr, argv.data(), environ) != 0) child = -1;
    }
    ~Speaker() { if (child > 0) { int st;  ::kill(child, SIGTERM);  ::waitpid(child, &st, 0); } }
};

}  // namespace voice
