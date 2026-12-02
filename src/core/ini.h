#pragma once
// Minimal ini file: [section] key=value. Values are kept as strings; helpers convert.
#include <map>
#include <string>

class Ini {
public:
    bool Load(const std::string& path);
    bool Save(const std::string& path) const;
    // Same format as Load / Save, from / to text in memory (profiles: wide-char paths, size limits, headers).
    void Parse(const std::string& text);
    std::string ToString() const;
    void EraseSection(const std::string& sec) { d_.erase(sec); }
    void EraseKey(const std::string& sec, const std::string& key) { auto s = d_.find(sec); if (s != d_.end()) s->second.erase(key); }
    const std::map<std::string, std::map<std::string, std::string>>& Data() const { return d_; }
    double Get(const std::string& sec, const std::string& key, double def) const;
    std::string GetS(const std::string& sec, const std::string& key, const std::string& def) const;
    void Set(const std::string& sec, const std::string& key, double v);
    void SetS(const std::string& sec, const std::string& key, const std::string& v);
    bool Has(const std::string& sec, const std::string& key) const;
    // Read-or-default and remember the value, so Save() writes a complete file.
    template <class T> void Bind(const std::string& sec, const std::string& key, T& v, bool load) {
        if (load) v = (T)Get(sec, key, (double)v); else Set(sec, key, (double)v);
    }
private:
    std::map<std::string, std::map<std::string, std::string>> d_;
};

// Directory that holds data/ (walks up from the exe folder). Ends with a slash.
std::string DataDir();
// Folder for user-writable settings (next to the exe). Ends with a slash.
std::string UserDir();
