#ifndef __COMMON_CSV_H__
#define __COMMON_CSV_H__

#include <vector>
#include <string>
#include <unordered_map>
#include <sstream>
#include <iostream>

class CSV {
public:
    CSV() = default;
    explicit CSV(const std::string& str);

    std::string ToStr() const;

    bool Load(const std::string& str);

    std::string GetValue(const std::string& col_name, int row) const;

    void AddRow(const std::unordered_map<std::string, std::string>& row);

    const std::vector<std::string>& GetHeaders() const;

    const std::vector<std::unordered_map<std::string, std::string>>& GetRows() const;

    size_t Size() const;
    
    bool Empty() const;
private:
    static std::string Escape(const std::string& s) {
        if (s.find_first_of(",\"\n\r") == std::string::npos) return s;
        std::string r = "\"";
        for (char c : s) {
            if (c == '"') r += "\"\"";
            else r += c;
        }
        r += '"';
        return r;
    }
private:
    std::vector<std::string> headers_;
    std::vector<std::unordered_map<std::string, std::string>> data_;
};

#endif // __COMMON_CSV_H__