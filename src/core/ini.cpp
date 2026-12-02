#include "ini.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <windows.h>

static std::string Trim(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    return a == std::string::npos ? "" : s.substr(a, b - a + 1);
}

bool Ini::Load(const std::string& path) {
    FILE* f = fopen(path.c_str(), "rb");
    if (!f) return false;
    char line[1024]; std::string sec;
    while (fgets(line, sizeof line, f)) {
        std::string l = Trim(line);
        if (l.empty() || l[0] == ';' || l[0] == '#') continue;
        if (l[0] == '[') { size_t e = l.find(']'); sec = Trim(l.substr(1, e - 1)); continue; }
        size_t eq = l.find('=');
        if (eq == std::string::npos) continue;
        std::string v = Trim(l.substr(eq + 1));
        size_t c = v.find(" ;"); if (c != std::string::npos) v = Trim(v.substr(0, c));
        d_[sec][Trim(l.substr(0, eq))] = v;
    }
    fclose(f);
    return true;
}

void Ini::Parse(const std::string& text) {
    std::string sec;
    size_t pos = 0;
    while (pos < text.size()) {
        size_t e = text.find('\n', pos); if (e == std::string::npos) e = text.size();
        std::string l = Trim(text.substr(pos, e - pos)); pos = e + 1;
        if (l.empty() || l[0] == ';' || l[0] == '#') continue;
        if (l[0] == '[') { size_t b = l.find(']'); sec = Trim(l.substr(1, b == std::string::npos ? std::string::npos : b - 1)); continue; }
        size_t eq = l.find('=');
        if (eq == std::string::npos) continue;
        std::string v = Trim(l.substr(eq + 1));
        size_t c = v.find(" ;"); if (c != std::string::npos) v = Trim(v.substr(0, c));
        d_[sec][Trim(l.substr(0, eq))] = v;
    }
}

std::string Ini::ToString() const {
    std::string o;
    for (auto& [sec, kv] : d_) {
        o += "[" + sec + "]\r\n";
        for (auto& [k, v] : kv) o += k + "=" + v + "\r\n";
        o += "\r\n";
    }
    return o;
}

bool Ini::Save(const std::string& path) const {
    FILE* f = fopen(path.c_str(), "wb");
    if (!f) return false;
    for (auto& [sec, kv] : d_) {
        fprintf(f, "[%s]\r\n", sec.c_str());
        for (auto& [k, v] : kv) fprintf(f, "%s=%s\r\n", k.c_str(), v.c_str());
        fprintf(f, "\r\n");
    }
    fclose(f);
    return true;
}

bool Ini::Has(const std::string& sec, const std::string& key) const {
    auto s = d_.find(sec); return s != d_.end() && s->second.count(key);
}
double Ini::Get(const std::string& sec, const std::string& key, double def) const {
    auto s = d_.find(sec); if (s == d_.end()) return def;
    auto k = s->second.find(key); if (k == s->second.end()) return def;
    return atof(k->second.c_str());
}
std::string Ini::GetS(const std::string& sec, const std::string& key, const std::string& def) const {
    auto s = d_.find(sec); if (s == d_.end()) return def;
    auto k = s->second.find(key); return k == s->second.end() ? def : k->second;
}
void Ini::Set(const std::string& sec, const std::string& key, double v) {
    char b[64]; snprintf(b, sizeof b, "%.6g", v); d_[sec][key] = b;
}
void Ini::SetS(const std::string& sec, const std::string& key, const std::string& v) { d_[sec][key] = v; }

static std::string ExeDir() {
    char p[MAX_PATH]; GetModuleFileNameA(nullptr, p, MAX_PATH);
    std::string s = p; size_t k = s.find_last_of("\\/"); return s.substr(0, k + 1);
}
std::string UserDir() { return ExeDir(); }
std::string DataDir() {
    std::string d = ExeDir();
    for (int i = 0; i < 4; i++) {
        DWORD a = GetFileAttributesA((d + "data").c_str());
        if (a != INVALID_FILE_ATTRIBUTES && (a & FILE_ATTRIBUTE_DIRECTORY)) return d + "data\\";
        d += "..\\";
    }
    return ExeDir() + "data\\";
}
