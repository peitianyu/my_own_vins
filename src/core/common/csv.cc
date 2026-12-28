#include "csv.h"

    CSV::CSV(const std::string& str) { Load(str); }

    std::string CSV::ToStr() const {
        if (headers_.empty()) return {};
        std::ostringstream oss;

        for (size_t i = 0; i < headers_.size(); ++i) {
            if (i) oss << ',';
            oss << Escape(headers_[i]);
        }
        oss << '\n';

        for(uint i = 0; i < data_.size(); ++i){
            for (size_t j = 0; j < headers_.size(); ++j) {
                if (j) oss << ',';
                auto it = data_[i].find(headers_[j]);
                oss << Escape(it == data_[i].end() ? "" : it->second);
            }
            if(i < data_.size() - 1) oss << '\n';
        }

        return oss.str();
    }

    bool CSV::Load(const std::string& str) {
        headers_.clear();
        data_.clear();
        std::vector<std::string> tokens;
        std::string cur;
        bool in_quote = false;

        auto commit = [&]() {
            if (headers_.empty()) {
                headers_ = tokens;
            } else {
                std::unordered_map<std::string, std::string> m;
                for (size_t i = 0; i < headers_.size() && i < tokens.size(); ++i)
                    m[headers_[i]] = tokens[i];
                data_.emplace_back(std::move(m));
            }
            tokens.clear();
        };

        for (size_t i = 0; i < str.size(); ++i) {
            char c = str[i];
            if (in_quote) {
                if (c == '"') {
                    if (i + 1 < str.size() && str[i + 1] == '"') {
                        cur += '"';
                        ++i;
                    } else {
                        in_quote = false;
                    }
                } else {
                    cur += c;
                }
            } else {
                if (c == '"') {
                    in_quote = true;
                } else if (c == ',') {
                    tokens.push_back(std::move(cur));
                    cur.clear();
                } else if (c == '\n' || c == '\r') {
                    if (!cur.empty() || !tokens.empty() || c == '\n') {
                        tokens.push_back(std::move(cur));
                        cur.clear();
                        commit();
                    }
                    if (c == '\r' && i + 1 < str.size() && str[i + 1] == '\n') ++i;
                } else {
                    cur += c;
                }
            }
        }
        if (!cur.empty() || !tokens.empty()) {
            tokens.push_back(std::move(cur));
            commit();
        }
        return true;
    }

    std::string CSV::GetValue(const std::string& col_name, int row) const {
        if (row < 0 || row >= static_cast<int>(data_.size())) return {};
        const auto& r = data_[row];
        auto it = r.find(col_name);
        return it == r.end() ? std::string() : it->second;
    }

    void CSV::AddRow(const std::unordered_map<std::string, std::string>& row) {
        if (headers_.empty()) 
            for (const auto& kv : row) headers_.push_back(kv.first);
        data_.push_back(row);
    }

    const std::vector<std::string>& CSV::GetHeaders() const { return headers_; }
    const std::vector<std::unordered_map<std::string, std::string>>& CSV::GetRows() const { return data_; }
    size_t CSV::Size() const { return data_.size(); }
    bool CSV::Empty() const { return data_.empty(); }

    
