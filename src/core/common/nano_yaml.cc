#include "nano_yaml.h"
#include <cctype>
#include <sstream>
#include <iostream>

namespace nano_yaml {

/* ==================== Node 实现 ==================== */
Node* Node::get(const std::string& k) {
    for (auto& [name, idx] : keys)
        if (name == k) return kids[idx].get();
    return nullptr;
}
const Node* Node::get(const std::string& k) const {
    for (auto& [name, idx] : keys)
        if (name == k) return kids[idx].get();
    return nullptr;
}
Node& Node::operator[](const std::string& k) {
    if (auto* p = get(k)) return *p;
    std::size_t idx = kids.size();
    keys.emplace_back(k, idx);
    kids.emplace_back(std::make_unique<Node>());
    return *kids.back();
}
const Node& Node::operator[](const std::string& k) const {
    if (auto* p = get(k)) return *p;
    static Node empty_node;  // 返回一个空节点
    return empty_node;
}
Node& Node::push_back() {
    keys.clear();
    kids.emplace_back(std::make_unique<Node>());
    return *kids.back();
}
Node& Node::operator[](std::size_t i) { return *kids.at(i); }
const Node& Node::operator[](std::size_t i) const { return *kids.at(i); }
std::size_t Node::size() const { return kids.size(); }
bool Node::is_array() const { return !kids.empty() && keys.empty(); }

/* ==================== 工具 ==================== */
static std::string trim(std::string s) {
    std::size_t b = 0, e = s.size();
    while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
    return s.substr(b, e - b);
}
static std::string ltrim(const std::string& s) {
    std::size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
    return s.substr(b);
}
static constexpr int IDENT_SIZE = 2;

/* ==================== 解析 ==================== */
Doc parse(const std::string& in) {
    std::istringstream fin(in);
    Doc root;
    std::vector<std::pair<int, Node*>> stack{{-1, nullptr}};
    std::string line;
    bool in_multiline = false;
    std::string multiline_indent;

    auto push_keyval = [&](int indent, Node* parent, const std::string& key, const std::string& val_raw) {
        Node* current = nullptr;
        if (parent) {
            current = &(*parent)[key];
        } else {
            if (!root[key]) root[key] = std::make_unique<Node>();
            current = root[key].get();
        }
        if (!val_raw.empty() && (val_raw[0] == '|' || val_raw[0] == '>')) {
            in_multiline = true;
            multiline_indent = std::string(indent + IDENT_SIZE, ' ');
            current->val = "";
        } else if (!val_raw.empty()) {
            current->val = val_raw;
        }
        stack.emplace_back(indent, current);
    };

    while (std::getline(fin, line)) {
        /* -------- 多行字面量 -------- */
        if (in_multiline) {
            if (trim(line).empty() ||
                line.compare(0, multiline_indent.size(), multiline_indent) != 0) {
                in_multiline = false;
            } else {
                stack.back().second->val +=
                    line.substr(multiline_indent.size()) + "\n";
                continue;
            }
        }

        std::string trimmed = trim(line);
        if (trimmed.empty() || trimmed.front() == '#') continue;

        int indent = 0;
        while (indent < (int)line.size() && line[indent] == ' ') ++indent;

        while (!stack.empty() && stack.back().first >= indent) stack.pop_back();
        Node* parent = stack.empty() ? nullptr : stack.back().second;

        /* -------- 数组元素 "-" -------- */
        if (line.size() > size_t(indent) && line[indent] == '-') {
            std::string after = trim(line.substr(indent + 1));
            if (!parent) continue;

            Node& arr_elem = parent->push_back();  // 数组新元素
            
            if (after.empty()) {                   // 纯空元素
                stack.emplace_back(indent, &arr_elem);
                continue;
            }
            
            if (after.find(':') != std::string::npos) { 
                // 后面直接跟 key:val，应该作为数组元素的子节点
                size_t colon = after.find(':');
                std::string key = trim(after.substr(0, colon));
                std::string val = ltrim(after.substr(colon + 1));
                
                // 将数组元素压入栈
                stack.emplace_back(indent, &arr_elem);
                // 添加key:val到数组元素
                push_keyval(indent + IDENT_SIZE, &arr_elem, key, val);
                continue;
            } else {                              // 纯标量
                arr_elem.val = after;
                stack.emplace_back(indent, &arr_elem);
                continue;
            }
        }

        /* -------- 普通 key: val -------- */
        size_t colon = line.find(':', indent);
        if (colon == std::string::npos) continue;

        std::string key = trim(line.substr(indent, colon - indent));
        std::string val = ltrim(line.substr(colon + 1));
        push_keyval(indent, parent, key, val);
    }
    return root;
}

/* ==================== 查询 ==================== */
const Node* find(const Doc& doc, const std::string& path) {
    size_t start = 0;
    size_t pos = path.find('.');
    std::string first = path.substr(0, pos);
    auto it = doc.find(first);
    if (it == doc.end()) return nullptr;
    const Node* node = it->second.get();
    if (pos == std::string::npos) return node;
    start = pos + 1;
    while (start < path.size()) {
        pos = path.find('.', start);
        std::string key = path.substr(
            start, pos == std::string::npos ? path.size() - start : pos - start);
        node = node->get(key);
        if (!node) return nullptr;
        if (pos == std::string::npos) break;
        start = pos + 1;
    }
    return node;
}

std::string get_str(const Doc& doc, const std::string& path, const std::string& def) {
    const Node* n = find(doc, path);
    return n ? n->val : def;
}
int get_int(const Doc& doc, const std::string& path, int def) {
    auto v = get_str(doc, path);
    return v.empty() ? def : std::stoi(v);
}
double get_dbl(const Doc& doc, const std::string& path, double def) {
    auto v = get_str(doc, path);
    return v.empty() ? def : std::stod(v);
}
bool get_bool(const Doc& doc, const std::string& path, bool def) {
    auto v = get_str(doc, path);
    return (v == "true" || v == "True" || v == "TRUE" || v == "1") ? true :
           (v == "false" || v == "False" || v == "FALSE" || v == "0") ? false : def;
}

/* ==================== 序列化 ==================== */
static void node_to_string(std::ostream& out, const Node& node, int indent) {
    std::string prefix(indent, ' ');
    if (node.is_array()) {
        for (std::size_t i = 0; i < node.kids.size(); ++i) {
            const Node& child = *node.kids[i];
            
            // 处理数组项
            out << prefix << "-";
            
            // 如果是纯标量
            if (!child.val.empty() && child.val.find('\n') == std::string::npos && child.keys.empty()) {
                out << " " << child.val << "\n";
            } 
            // 如果是映射（有keys）
            else if (!child.keys.empty()) {
                // 需要特殊处理第一对key-value
                auto& [first_key, first_idx] = child.keys[0];
                const Node& first_child = *child.kids[first_idx];
                
                // 第一对key-value与"-"同行
                out << " " << first_key << ":";
                if (!first_child.val.empty()) {
                    out << " " << first_child.val << "\n";
                } else {
                    out << "\n";
                }
                
                // 剩余keys正常缩进输出
                for (std::size_t j = 1; j < child.keys.size(); ++j) {
                    auto& [key, idx] = child.keys[j];
                    const Node& grandchild = *child.kids[idx];
                    out << prefix << "  " << key << ":";
                    if (!grandchild.val.empty()) {
                        out << " " << grandchild.val << "\n";
                    } else {
                        out << "\n";
                    }
                    // 递归处理嵌套结构
                    if (!grandchild.kids.empty()) {
                        node_to_string(out, grandchild, indent + IDENT_SIZE * 2);
                    }
                }
                
                // 递归处理第一个key的嵌套结构
                if (!first_child.kids.empty()) {
                    node_to_string(out, first_child, indent + IDENT_SIZE * 2);
                }
            }
            // 其他情况（多行文本或嵌套数组）
            else {
                out << "\n";
                if (!child.kids.empty() || !child.val.empty()) {
                    node_to_string(out, child, indent + IDENT_SIZE);
                }
            }
        }
    } else {
        // 映射的处理保持不变
        for (auto& [key, idx] : node.keys) {
            const Node& child = *node.kids[idx];
            out << prefix << key << ":";
            if (!child.val.empty()) {
                if (child.val.find('\n') != std::string::npos) {
                    out << " |\n";
                    std::istringstream iss(child.val);
                    std::string line;
                    while (std::getline(iss, line))
                        out << prefix << "  " << line << "\n";
                } else {
                    out << " " << child.val << "\n";
                }
            } else {
                out << "\n";
            }
            if (!child.kids.empty())
                node_to_string(out, child, indent + IDENT_SIZE);
        }
    }
}

std::string to_string(const Doc& doc) {
    std::ostringstream oss;
    for (auto& [key, node] : doc) {
        oss << key << ":";
        if (!node->val.empty()) {
            if (node->val.find('\n') != std::string::npos) {
                oss << " |\n";
                std::istringstream iss(node->val);
                std::string line;
                while (std::getline(iss, line))
                    oss << "  " << line << "\n";
            } else {
                oss << " " << node->val << "\n";
            }
        } else {
            oss << "\n";
        }
        if (!node->kids.empty())
            node_to_string(oss, *node, IDENT_SIZE);
    }
    return oss.str();
}

} // namespace nano_yaml