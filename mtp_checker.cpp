// ============================================================
//  mtp_checker.cpp
//  MTP (Memory Test Program) AC Timing Checker for HBM4
//
//  Build:   make  (or g++ -std=c++17 -O2 -o mtp_checker mtp_checker.cpp)
//
//  Usage:
//    ./mtp_checker <file.apg> [options]
//    ./mtp_checker --list-spec [spec.txt]
//
//  Options:
//    --spec    <file>   AC timing spec   (default: hbm4_ac_spec.txt)
//    --default <file>   default values   (default: hbm4_ac_default.txt)
//    --verbose          show all rows including PASS / DEFAULT
//    --list-spec        dump loaded spec and exit
//
//  APG file conventions
//  ─────────────────────
//  Parameter definition (all three formats accepted):
//    {tRRDL100  25}          ← preferred block format
//    #define tRRDL100  25
//    tRRDL100 = 25;
//
//  Speed-grade suffix → Gbps mapping (default = 10.0 Gbps):
//    100 → 10.0    92 → 9.2    96 → 9.6
//    112 → 11.2   120 → 12.0   10 → 10.0 (legacy 2-digit)
//
//  Commands (each line = 1 clock cycle):
//    dACT[_XX](...)        Activate  (any suffix: _RF, _WR, …)
//    dWR[A][_XX](...)      Write / Write+AutoPre
//    dRD[A][_XX](...)      Read  / Read+AutoPre
//    dPRE[A][_XX](...)     Precharge / All-bank Precharge
//    dREF[pb|ab][_XX](...) Refresh per-bank / all-bank
//    dMRS[_XX](...)        Mode Register Set
//    dNOP()                1-cycle NOP
//    dNOPi_cnt(N|param)    N-cycle NOP  (N = literal or param name)
//    dNOi_cnt (N|param)    same
//
//  Sub-function with nested for loops:
//    for (y=yStart; y<=yStop; y+=1)
//    for (x=xStart; x<=xStop; x+=1) {
//        dACT_RF(sid, bk0, x+0);
//        dNOPi_cnt(tRCDR100);
//        dRDA(sid, bk0, x+0, qb);
//        dNOP();
//        dNOPi_cnt(tRTP100);
//        dPRE(sid, bk0);
//    }
// ============================================================

#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <map>
#include <vector>
#include <regex>
#include <algorithm>
#include <iomanip>
#include <set>
#include <climits>

// ============================================================
//  Data types
// ============================================================

// One specification entry — all values in nCK (clock cycles)
struct ACSpec {
    int         nck_min = INT_MIN;  // INT_MIN = no minimum constraint
    int         nck_max = INT_MAX;  // INT_MAX = no maximum constraint
    std::string comment;
};

// speed-grade string → { PARAM_NAME(uppercase) → ACSpec }
using SpeedSpec = std::map<std::string, ACSpec>;
using AllSpecs  = std::map<std::string, SpeedSpec>;

// speed-grade string → { PARAM_NAME(uppercase) → default_value_nCK }
using AllDefaults = std::map<std::string, std::map<std::string, int>>;

// A timing parameter found in (or defaulted for) the APG file
enum class ParamSrc { APG, DEFAULT, MISSING };

struct APGParam {
    std::string full_name;      // "tRRDL100"
    std::string base;           // "TRRRL"  (uppercase)
    std::string speed;          // "10.0"
    int         value  = 0;
    int         lineno = 0;     // 0 = from default file
    ParamSrc    src    = ParamSrc::APG;
};

// A command event for sequence analysis
struct CmdEvent {
    enum Kind { ACT, WR, RD, PRE, REF, MRS, NOP, OTHER } kind = OTHER;
    int         nop_cycles = 0;    // NOP: cycle count (-1 = unresolved)
    int         lineno     = 0;
    std::string raw;
};

// Result of a single parameter check
struct ParamResult {
    APGParam    param;
    bool        spec_found = false;
    ACSpec      spec;
    bool        pass       = true;
    std::string reason;
};

// Result of a sequence constraint check
struct SeqResult {
    bool        pass = true;
    std::string detail;
};

// ============================================================
//  Utility
// ============================================================

static std::string trim(const std::string& s) {
    const char* ws = " \t\r\n";
    size_t l = s.find_first_not_of(ws);
    if (l == std::string::npos) return "";
    size_t r = s.find_last_not_of(ws);
    return s.substr(l, r - l + 1);
}

static std::string toUpper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c){ return (char)::toupper(c); });
    return s;
}

static bool isAllDigits(const std::string& s) {
    return !s.empty() &&
           s.find_first_not_of("0123456789") == std::string::npos;
}

// Convert numeric suffix string → speed grade string.
//   "100" → "10.0"  "92" → "9.2"  "96" → "9.6"
//   "112" → "11.2"  "120" → "12.0"  "10" → "10.0"
static std::string suffixToSpeed(const std::string& suf) {
    if (suf.empty() || !isAllDigits(suf)) return "";
    if (suf.size() == 3)
        return suf.substr(0, 2) + "." + suf.substr(2);   // "100"→"10.0"
    if (suf.size() == 2) {
        if (suf == "10") return "10.0";                   // legacy 2-digit
        return suf.substr(0, 1) + "." + suf.substr(1);   // "92"→"9.2"
    }
    if (suf.size() == 1)
        return suf + ".0";
    return "";
}

// Strip // and # comments from a line
static std::string stripComment(const std::string& s) {
    auto p = s.find("//");
    std::string t = (p != std::string::npos) ? s.substr(0, p) : s;
    p = t.find('#');
    if (p != std::string::npos) t = t.substr(0, p);
    return trim(t);
}

// Try to split a token into (base, speed) using the set of known speeds.
// Strategy: find the trailing digit run, then try longest suffix first.
// Returns {"",""}  if not a recognised timing-param token.
static std::pair<std::string, std::string>
splitParamToken(const std::string& name,
                const std::set<std::string>& valid_speeds)
{
    if (name.empty()) return {"", ""};

    // Find start of trailing digit sequence
    size_t i = name.size();
    while (i > 0 && isdigit((unsigned char)name[i - 1])) --i;

    if (i == name.size() || i == 0) return {"", ""};  // no digits / all digits

    std::string base_str  = name.substr(0, i);
    std::string digit_str = name.substr(i);

    // Try 3-digit suffix first, then 2-digit
    for (int len : {3, 2}) {
        if ((int)digit_str.size() < len) continue;
        std::string suf   = digit_str.substr(digit_str.size() - len);
        std::string extra = digit_str.substr(0, digit_str.size() - len);
        std::string speed = suffixToSpeed(suf);
        if (!speed.empty() && valid_speeds.count(speed)) {
            // base absorbs any digit chars that weren't the suffix
            return {toUpper(base_str + extra), speed};
        }
    }
    return {"", ""};
}

// ============================================================
//  SpecLoader  ─  hbm4_ac_spec.txt
// ============================================================

class SpecLoader {
public:
    AllSpecs              data;
    std::set<std::string> valid_speeds;   // e.g. {"9.2","10.0",...}

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f) {
            std::cerr << "[ERROR] Cannot open spec file: " << path << "\n";
            return false;
        }

        std::string cur_speed;
        std::string raw;
        int ln = 0;

        while (std::getline(f, raw)) {
            ++ln;
            std::string line = trim(raw);
            if (line.empty() || line.front() == '#') continue;

            // Section header  [speed:10.0]
            if (line.front() == '[') {
                size_t end = line.find(']');
                if (end == std::string::npos) continue;
                std::string tag = trim(line.substr(1, end - 1));
                const std::string pfx = "speed:";
                if (tag.size() > pfx.size() && tag.substr(0, pfx.size()) == pfx) {
                    cur_speed = trim(tag.substr(pfx.size()));
                    valid_speeds.insert(cur_speed);
                }
                continue;
            }
            if (cur_speed.empty()) continue;

            // Entry:  PARAM  MIN  MAX  [# comment]
            std::string body = stripComment(raw);
            if (body.empty()) continue;

            std::istringstream iss(body);
            std::string nm, mn, mx;
            iss >> nm >> mn >> mx;
            if (nm.empty() || mn.empty() || mx.empty()) continue;

            std::string comment;
            std::getline(iss, comment);
            comment = trim(comment);

            ACSpec sp;
            sp.comment = comment;
            try {
                sp.nck_min = (mn == "-") ? INT_MIN : std::stoi(mn);
                sp.nck_max = (mx == "-") ? INT_MAX : std::stoi(mx);
            } catch (...) {
                std::cerr << "[WARN] Bad value at spec line " << ln
                          << ": " << body << "\n";
                continue;
            }
            data[cur_speed][toUpper(nm)] = sp;
        }
        return !data.empty();
    }

    const ACSpec* get(const std::string& speed,
                      const std::string& param) const {
        auto it = data.find(speed);
        if (it == data.end()) return nullptr;
        auto pit = it->second.find(toUpper(param));
        if (pit == it->second.end()) return nullptr;
        return &pit->second;
    }

    // Print all loaded spec entries
    void printAll() const {
        for (auto& [speed, params] : data) {
            std::cout << "\n[speed:" << speed << "]\n";
            std::cout << std::left
                      << std::setw(16) << "PARAMETER"
                      << std::setw(10) << "MIN(nCK)"
                      << std::setw(10) << "MAX(nCK)"
                      << "DESCRIPTION\n"
                      << std::string(60, '-') << "\n";
            for (auto& [nm, sp] : params) {
                auto fmt = [](int v) -> std::string {
                    return (v == INT_MIN || v == INT_MAX) ? "-"
                                                          : std::to_string(v);
                };
                std::cout << std::left
                          << std::setw(16) << nm
                          << std::setw(10) << fmt(sp.nck_min)
                          << std::setw(10) << fmt(sp.nck_max)
                          << sp.comment << "\n";
            }
        }
    }
};

// ============================================================
//  DefaultLoader  ─  hbm4_ac_default.txt
// ============================================================

class DefaultLoader {
public:
    AllDefaults data;   // speed → { PARAM(upper) → value_nCK }

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f) {
            // Not fatal; default file is optional
            std::cerr << "[WARN] Default file not found: " << path
                      << "  (defaults will not be applied)\n";
            return false;
        }

        std::string cur_speed;
        std::string raw;
        int ln = 0;

        while (std::getline(f, raw)) {
            ++ln;
            std::string line = trim(raw);
            if (line.empty() || line.front() == '#') continue;

            if (line.front() == '[') {
                size_t end = line.find(']');
                if (end == std::string::npos) continue;
                std::string tag = trim(line.substr(1, end - 1));
                const std::string pfx = "speed:";
                if (tag.size() > pfx.size() && tag.substr(0, pfx.size()) == pfx)
                    cur_speed = trim(tag.substr(pfx.size()));
                continue;
            }
            if (cur_speed.empty()) continue;

            std::string body = stripComment(raw);
            if (body.empty()) continue;

            std::istringstream iss(body);
            std::string nm, val_s;
            iss >> nm >> val_s;
            if (nm.empty() || val_s.empty() || !isAllDigits(val_s)) continue;

            data[cur_speed][toUpper(nm)] = std::stoi(val_s);
        }
        return true;
    }

    // Return default value; -1 if not found
    int get(const std::string& speed, const std::string& param) const {
        auto it = data.find(speed);
        if (it == data.end()) return -1;
        auto pit = it->second.find(toUpper(param));
        if (pit == it->second.end()) return -1;
        return pit->second;
    }
};

// ============================================================
//  APGParser  ─  parses *.apg
// ============================================================

class APGParser {
public:
    std::string                 apg_path;
    std::vector<APGParam>       timing_params;   // params found in APG
    std::vector<CmdEvent>       events;          // command stream
    std::map<std::string, int>  defines;         // all name→value bindings

    bool load(const std::string& path,
              const std::set<std::string>& valid_speeds) {
        apg_path    = path;
        valid_spd_  = valid_speeds;

        std::ifstream f(path);
        if (!f) {
            std::cerr << "[ERROR] Cannot open APG file: " << path << "\n";
            return false;
        }

        std::string raw;
        int ln = 0;
        while (std::getline(f, raw)) {
            ++ln;
            parseLine(raw, ln);
        }
        return true;
    }

    // Resolve a token to integer: literal number → value, else look in defines
    int resolve(const std::string& tok) const {
        if (isAllDigits(tok)) return std::stoi(tok);
        auto it = defines.find(tok);
        if (it != defines.end()) return it->second;
        return -1;   // unresolved
    }

private:
    std::set<std::string> valid_spd_;

    void parseLine(const std::string& raw, int ln) {
        std::string line = stripComment(raw);
        if (line.empty()) return;

        // ── block format  {PARAM VALUE} ──────────────────
        if (line.front() == '{') {
            size_t close = line.find('}');
            if (close != std::string::npos) {
                std::istringstream iss(trim(line.substr(1, close - 1)));
                std::string nm, vs;
                iss >> nm >> vs;
                if (!nm.empty() && isAllDigits(vs)) {
                    int val = std::stoi(vs);
                    defines[nm] = val;
                    tryAddParam(nm, val, ln);
                }
            }
            // still fall through to command parsing (line may have both)
        }

        // ── #define PARAM VALUE ───────────────────────────
        {
            static const std::regex re(
                R"(#\s*define\s+([A-Za-z_]\w*)\s+([0-9]+))",
                std::regex::optimize);
            std::smatch m;
            if (std::regex_search(line, m, re)) {
                std::string nm = m[1]; int val = std::stoi(m[2]);
                defines[nm] = val;
                tryAddParam(nm, val, ln);
                return;
            }
        }

        // ── assignment  NAME = VALUE; ────────────────────
        {
            static const std::regex re(
                R"(\b([A-Za-z_]\w*)\s*=\s*([0-9]+)\s*;?)",
                std::regex::optimize);
            auto beg = std::sregex_iterator(line.begin(), line.end(), re);
            for (auto it = beg; it != std::sregex_iterator(); ++it) {
                std::string nm = (*it)[1]; int val = std::stoi((*it)[2]);
                // skip common loop/data variables
                static const std::set<std::string> skip_names =
                    {"x","y","sid","q","qb","bk0","bk1"};
                if (skip_names.count(nm)) continue;
                defines[nm] = val;
                tryAddParam(nm, val, ln);
            }
        }

        // ── command events ────────────────────────────────
        parseCmd(line, ln);
    }

    // Try to recognise NAME as a timing parameter and record it.
    void tryAddParam(const std::string& name, int val, int ln) {
        auto [base, speed] = splitParamToken(name, valid_spd_);
        if (base.empty()) return;

        // Avoid duplicates (keep first definition)
        for (auto& p : timing_params)
            if (p.base == base && p.speed == speed) return;

        APGParam p;
        p.full_name = name;
        p.base      = base;
        p.speed     = speed;
        p.value     = val;
        p.lineno    = ln;
        p.src       = ParamSrc::APG;
        timing_params.push_back(p);
    }

    // ── Command event recognition ─────────────────────────
    // All HBM4 test commands begin with "d".
    // Variants (suffixes like _RF, _WR, _PB, _AB, etc.) are ignored
    // for timing classification — only the base command type matters.
    void parseCmd(const std::string& line, int ln) {

        // dNOP()  — exactly 1 cycle
        {
            static const std::regex re(R"(\bdNOP\s*\(\s*\))",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addNop(1, ln, line);
                return;
            }
        }

        // dNOPi_cnt(N|param)  or  dNOi_cnt(N|param)
        {
            static const std::regex re(
                R"(\bd(?:NOPi_cnt|NOi_cnt)\s*\(\s*([A-Za-z0-9_]+)\s*\))",
                std::regex::optimize);
            std::smatch m;
            if (std::regex_search(line, m, re)) {
                addNop(resolve(m[1].str()), ln, line);
                return;
            }
        }

        // dACT[_XX](...)  — Activate
        {
            static const std::regex re(R"(\bdACT\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::ACT, ln, line);
                return;
            }
        }

        // dWRA / dWR[_XX](...)  — Write (with or without AutoPre)
        {
            static const std::regex re(R"(\bdWR\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::WR, ln, line);
                return;
            }
        }

        // dRDA / dRD[_XX](...)  — Read (with or without AutoPre)
        {
            static const std::regex re(R"(\bdRD\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::RD, ln, line);
                return;
            }
        }

        // dPREA / dPRE[_XX](...)  — Precharge
        {
            static const std::regex re(R"(\bdPRE\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::PRE, ln, line);
                return;
            }
        }

        // dREFpb / dREFab / dREF[_XX](...)  — Refresh
        {
            static const std::regex re(R"(\bdREF\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::REF, ln, line);
                return;
            }
        }

        // dMRS[_XX](...)  — Mode Register Set
        {
            static const std::regex re(R"(\bdMRS\w*\s*\()",
                                       std::regex::optimize);
            if (std::regex_search(line, re)) {
                addCmd(CmdEvent::MRS, ln, line);
                return;
            }
        }

        // Top-level sub-function calls (WRIT_sid / READ_sid)
        {
            static const std::regex wr_re(R"(\bWRIT_sid\s*\()",
                                          std::regex::optimize);
            static const std::regex rd_re(R"(\bREAD_sid\s*\()",
                                          std::regex::optimize);
            if (std::regex_search(line, wr_re)) {
                addCmd(CmdEvent::WR, ln, line); return;
            }
            if (std::regex_search(line, rd_re)) {
                addCmd(CmdEvent::RD, ln, line); return;
            }
        }
    }

    void addNop(int cycles, int ln, const std::string& raw) {
        CmdEvent ev;
        ev.kind       = CmdEvent::NOP;
        ev.nop_cycles = cycles;
        ev.lineno     = ln;
        ev.raw        = trim(raw);
        events.push_back(ev);
    }

    void addCmd(CmdEvent::Kind k, int ln, const std::string& raw) {
        CmdEvent ev;
        ev.kind   = k;
        ev.lineno = ln;
        ev.raw    = trim(raw);
        events.push_back(ev);
    }
};

// ============================================================
//  ParamChecker  ─  value vs. spec
// ============================================================

class ParamChecker {
public:
    std::vector<ParamResult> results;

    // merged_params = APG-defined params + DEFAULT-filled gaps
    void run(const std::vector<APGParam>& merged,
             const SpecLoader& spec) {
        results.clear();
        for (auto& p : merged) {
            ParamResult r;
            r.param = p;
            const ACSpec* sp = spec.get(p.speed, p.base);

            if (!sp) {
                r.spec_found = false;
                r.pass       = true;
                r.reason     = "(not in spec — skipped)";
            } else {
                r.spec_found = true;
                r.spec       = *sp;
                bool ok_min  = (sp->nck_min == INT_MIN) || (p.value >= sp->nck_min);
                bool ok_max  = (sp->nck_max == INT_MAX) || (p.value <= sp->nck_max);
                r.pass       = ok_min && ok_max;

                if (!ok_min)
                    r.reason = "value=" + std::to_string(p.value)
                             + " < min=" + std::to_string(sp->nck_min);
                else if (!ok_max)
                    r.reason = "value=" + std::to_string(p.value)
                             + " > max=" + std::to_string(sp->nck_max);
            }
            results.push_back(r);
        }
    }

    int failCount() const {
        int n = 0;
        for (auto& r : results)
            if (!r.pass && r.spec_found) ++n;
        return n;
    }
};

// ============================================================
//  SequenceChecker  ─  command-stream timing analysis
//
//  Timing rules (each program line = 1 nCK, NOPs add extra nCK):
//    ACT  → WR    : gap >= tRCDW
//    ACT  → RD    : gap >= tRCDR
//    ACT  → ACT   : gap >= tRRDL  AND  tRRDS
//    WR   → PRE   : gap >= tWR
//    WR   → RD    : gap >= tWTRL  (fallback: tWTR)
//    WR   → WR    : gap >= tCCDS
//    RD   → PRE   : gap >= tRTP
//    RD   → RD    : gap >= tCCDL, tCCDS
//    PRE  → ACT   : gap >= tRP
//    REF  → ACT   : gap >= tRFCpb (per-bank) or tRFCab (all-bank)
// ============================================================

class SequenceChecker {
public:
    std::vector<SeqResult> results;

    void run(const std::vector<CmdEvent>& events,
             const SpecLoader& spec,
             const std::string& speed) {
        results.clear();

        // Build absolute-cycle timeline: only non-NOP commands get entries
        struct Entry { const CmdEvent* ev; int cycle; };
        std::vector<Entry> tl;
        int cur = 0;

        for (auto& ev : events) {
            if (ev.kind == CmdEvent::NOP) {
                if (ev.nop_cycles > 0) cur += ev.nop_cycles;
                // nop_cycles == -1 → unresolved ref; skip cycle accounting
            } else {
                tl.push_back({&ev, cur});
                cur += 1;   // each command occupies 1 cycle
            }
        }

        // Spec min helper
        auto specMin = [&](const std::string& param) -> int {
            const ACSpec* sp = spec.get(speed, param);
            if (!sp || sp->nck_min == INT_MIN) return -1;
            return sp->nck_min;
        };

        // Record a violation if gap < required
        auto chk = [&](const Entry& A, const Entry& B,
                        const std::string& param, int required) {
            int gap = B.cycle - A.cycle;
            if (required < 0 || gap >= required) return;
            SeqResult r;
            r.pass   = false;
            r.detail = param + " violation: "
                     + "line " + std::to_string(A.ev->lineno)
                     + " → " + std::to_string(B.ev->lineno)
                     + "  gap=" + std::to_string(gap)
                     + " < min=" + std::to_string(required)
                     + "  [" + A.ev->raw.substr(0,40) + "]"
                     + " → [" + B.ev->raw.substr(0,40) + "]";
            results.push_back(r);
        };

        using K = CmdEvent::Kind;

        for (size_t i = 0; i + 1 < tl.size(); ++i) {
            auto& A = tl[i];
            auto& B = tl[i + 1];

            if (A.ev->kind == K::ACT  && B.ev->kind == K::WR)
                chk(A, B, "TRCDW",  specMin("TRCDW"));

            if (A.ev->kind == K::ACT  && B.ev->kind == K::RD)
                chk(A, B, "TRCDR",  specMin("TRCDR"));

            if (A.ev->kind == K::ACT  && B.ev->kind == K::ACT) {
                chk(A, B, "TRRDL",  specMin("TRRDL"));
                chk(A, B, "TRRDS",  specMin("TRRDS"));
            }

            if (A.ev->kind == K::WR   && B.ev->kind == K::PRE)
                chk(A, B, "TWR",    specMin("TWR"));

            if (A.ev->kind == K::WR   && B.ev->kind == K::RD) {
                int mn = specMin("TWTRL");
                if (mn < 0) mn = specMin("TWTR");
                chk(A, B, "TWTRL",  mn);
            }

            if (A.ev->kind == K::WR   && B.ev->kind == K::WR)
                chk(A, B, "TCCDS",  specMin("TCCDS"));

            if (A.ev->kind == K::RD   && B.ev->kind == K::PRE)
                chk(A, B, "TRTP",   specMin("TRTP"));

            if (A.ev->kind == K::RD   && B.ev->kind == K::RD) {
                chk(A, B, "TCCDL",  specMin("TCCDL"));
                chk(A, B, "TCCDS",  specMin("TCCDS"));
            }

            if (A.ev->kind == K::PRE  && B.ev->kind == K::ACT)
                chk(A, B, "TRP",    specMin("TRP"));

            if (A.ev->kind == K::REF  && B.ev->kind == K::ACT) {
                int mn = specMin("TRFCPB");
                if (mn < 0) mn = specMin("TRFCAB");
                chk(A, B, "TRFCPB/TRFCAB", mn);
            }
        }
    }

    bool allPass() const {
        for (auto& r : results) if (!r.pass) return false;
        return true;
    }
};

// ============================================================
//  Merge: APG params + defaults for missing spec params
// ============================================================

static std::vector<APGParam>
buildMergedParams(const APGParser&     parser,
                  const DefaultLoader& deflt,
                  const SpecLoader&    spec,
                  bool                 apply_defaults)
{
    // Start with all APG-defined params
    std::vector<APGParam> merged = parser.timing_params;

    if (!apply_defaults) return merged;

    // For every (speed, param) pair in spec, fill missing entries from defaults
    for (auto& [speed, params] : spec.data) {
        for (auto& [param_upper, sp_entry] : params) {
            // Skip if already defined in APG
            bool found = false;
            for (auto& p : merged)
                if (p.speed == speed && p.base == param_upper)
                    { found = true; break; }
            if (found) continue;

            int dval = deflt.get(speed, param_upper);
            if (dval < 0) continue;   // no default available

            APGParam p;
            p.full_name = param_upper + "(default)";
            p.base      = param_upper;
            p.speed     = speed;
            p.value     = dval;
            p.lineno    = 0;
            p.src       = ParamSrc::DEFAULT;
            merged.push_back(p);
        }
    }
    return merged;
}

// ============================================================
//  Reporting
// ============================================================

static std::string fmtBound(int v) {
    return (v == INT_MIN || v == INT_MAX) ? "-" : std::to_string(v);
}

static void printParamTable(const std::vector<ParamResult>& results,
                             bool verbose) {
    // Group by speed grade
    std::map<std::string, std::vector<const ParamResult*>> bySpeed;
    for (auto& r : results)
        bySpeed[r.param.speed].push_back(&r);

    for (auto& [speed, rs] : bySpeed) {
        std::cout << "\n  Speed Grade " << speed << " Gbps\n";
        std::cout << "  " << std::string(74, '-') << "\n";
        std::cout << "  " << std::left
                  << std::setw(16) << "Parameter"
                  << std::setw(8)  << "Source"
                  << std::setw(10) << "Value(nCK)"
                  << std::setw(10) << "Spec Min"
                  << std::setw(10) << "Spec Max"
                  << std::setw(8)  << "Result"
                  << "Detail\n";
        std::cout << "  " << std::string(74, '-') << "\n";

        for (auto* r : rs) {
            if (!r->spec_found) continue;  // never show SKIP rows
            bool is_default = (r->param.src == ParamSrc::DEFAULT);
            if (!verbose && r->pass && is_default) continue;  // hide clean defaults

            std::string res = r->pass ? (is_default ? "INFO" : "PASS") : "FAIL";
            std::string src = (r->param.src == ParamSrc::APG)     ? "APG" :
                              (r->param.src == ParamSrc::DEFAULT)  ? "DFLT" : "N/A";

            std::cout << "  " << std::left
                      << std::setw(16) << r->param.base
                      << std::setw(8)  << src
                      << std::setw(10) << r->param.value
                      << std::setw(10) << fmtBound(r->spec.nck_min)
                      << std::setw(10) << fmtBound(r->spec.nck_max)
                      << std::setw(8)  << res
                      << r->reason << "\n";
        }
        std::cout << "\n";
    }
}

static void printSeqSection(const SequenceChecker& sc,
                             const std::string& speed) {
    std::cout << "\n  Speed Grade " << speed << " Gbps\n";
    bool any = false;
    for (auto& r : sc.results) {
        if (!r.pass) { std::cout << "  [FAIL] " << r.detail << "\n"; any = true; }
    }
    if (!any) std::cout << "  All sequence constraints : PASS\n";
}

// ============================================================
//  main()
// ============================================================

int main(int argc, char* argv[]) {
    std::cout <<
        "╔═══════════════════════════════════════════════════════╗\n"
        "║   MTP AC Timing Checker  ─  HBM4                     ║\n"
        "╚═══════════════════════════════════════════════════════╝\n\n";

    if (argc < 2) {
        std::cerr
            << "Usage:\n"
            << "  " << argv[0]
            << " <file.apg> [--spec <file>] [--default <file>]"
               " [--verbose] [--no-default]\n"
            << "  " << argv[0] << " --list-spec [--spec <file>]\n\n"
            << "  --spec       AC timing spec file  (default: hbm4_ac_spec.txt)\n"
            << "  --default    default values file  (default: hbm4_ac_default.txt)\n"
            << "  --verbose    show PASS / INFO rows too\n"
            << "  --no-default do not fill missing params from default file\n"
            << "  --list-spec  dump spec contents and exit\n";
        return 1;
    }

    bool        list_spec       = false;
    bool        verbose         = false;
    bool        apply_defaults  = true;
    std::string apg_path;
    std::string spec_path       = "hbm4_ac_spec.txt";
    std::string default_path    = "hbm4_ac_default.txt";

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if      (a == "--list-spec")   list_spec      = true;
        else if (a == "--verbose")     verbose        = true;
        else if (a == "--no-default")  apply_defaults = false;
        else if (a == "--spec"   && i + 1 < argc) spec_path    = argv[++i];
        else if (a == "--default"&& i + 1 < argc) default_path = argv[++i];
        else if (a.front() != '-')     apg_path       = a;
    }

    // ── Load spec ──────────────────────────────────────────
    std::cout << "Spec file    : " << spec_path << "\n";
    SpecLoader spec;
    if (!spec.load(spec_path)) return 1;

    if (list_spec) { spec.printAll(); return 0; }

    {
        std::cout << "Speed grades : ";
        for (auto& g : spec.valid_speeds) std::cout << g << "  ";
        std::cout << "\n";
    }

    // ── Load defaults ─────────────────────────────────────
    DefaultLoader deflt;
    if (apply_defaults) {
        std::cout << "Default file : " << default_path << "\n";
        deflt.load(default_path);
    }

    if (apg_path.empty()) {
        std::cerr << "[ERROR] No APG file specified.\n";
        return 1;
    }

    // ── Parse APG ─────────────────────────────────────────
    std::cout << "\nAPG file     : " << apg_path << "\n";
    APGParser parser;
    if (!parser.load(apg_path, spec.valid_speeds)) return 1;

    std::cout << "Timing params found : " << parser.timing_params.size() << "\n";
    std::cout << "Command events found: " << parser.events.size() << "\n";

    // Collect speed grades seen in APG
    std::set<std::string> apg_speeds;
    for (auto& p : parser.timing_params) apg_speeds.insert(p.speed);

    if (apg_speeds.empty()) {
        std::cerr << "\n[WARN] No timing parameters detected in APG.\n"
                  << "       Expected e.g.  {tRCDR100 29}  "
                     "#define tWR100 65  tRP100=29;\n";
    }

    // ── Build merged param list ────────────────────────────
    std::vector<APGParam> merged =
        buildMergedParams(parser, deflt, spec, apply_defaults);

    // ── Parameter Check ────────────────────────────────────
    std::cout << "\n"
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n"
        "  1. AC Parameter Value Check\n"
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n";

    ParamChecker pc;
    pc.run(merged, spec);
    printParamTable(pc.results, verbose);
    int param_fails = pc.failCount();

    // ── Sequence Check ─────────────────────────────────────
    std::cout <<
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n"
        "  2. Command Sequence Timing Check\n"
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n";

    // Use APG-detected speeds; fall back to all spec speeds
    std::set<std::string> check_speeds =
        apg_speeds.empty() ? spec.valid_speeds : apg_speeds;

    int seq_fails = 0;
    if (!parser.events.empty()) {
        for (auto& sg : check_speeds) {
            SequenceChecker sc;
            sc.run(parser.events, spec, sg);
            printSeqSection(sc, sg);
            if (!sc.allPass()) ++seq_fails;
        }
    } else {
        std::cout << "\n  (no command events detected)\n";
    }

    // ── Summary ────────────────────────────────────────────
    int total = param_fails + seq_fails;
    std::cout << "\n"
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n"
        "  Summary\n"
        "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n";
    std::cout << "  Parameter check failures : " << param_fails << "\n"
              << "  Sequence check failures  : " << seq_fails   << "\n"
              << "  ──────────────────────────────────────────────\n"
              << "  Overall result           : "
              << (total == 0 ? "PASS" : "FAIL") << "\n"
              << "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n";

    return (total > 0) ? 1 : 0;
}
