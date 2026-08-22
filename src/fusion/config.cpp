// Đọc cấu hình hiện trường (TOML rút gọn).
//
// Tệp này do người vận hành gõ tay bằng thước dây, nên bộ phân tích phải coi
// mọi thứ là khả nghi: không có ngoại lệ thoát ra ngoài, mọi lỗi đều kèm số
// dòng để sửa được ngay tại chỗ. Chỉ hỗ trợ đúng phần TOML mà cấu hình cần:
// [section], [[array-of-table]], số, chuỗi, bool, mảng và bảng nội tuyến.
//
// Cố tình KHÔNG dùng thư viện TOML ngoài: cả dự án chỉ phụ thuộc libc/libstdc++.

#include "fastc/fusion.h"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace fastc {
namespace {

// ---------------------------------------------------------------------------
// Mô hình giá trị
// ---------------------------------------------------------------------------

struct Value {
    enum class Kind { kNum, kStr, kBool, kArray, kTable };

    Kind kind = Kind::kNum;
    int line = 0;
    double num = 0.0;
    bool boolean = false;
    std::string str;
    std::vector<Value> arr;
    std::vector<std::pair<std::string, Value>> tbl;

    const Value* find(const std::string& k) const {
        for (const auto& kv : tbl) {
            if (kv.first == k) return &kv.second;
        }
        return nullptr;
    }
};

struct Section {
    std::string name;
    bool array_elem = false;
    int line = 0;
    Value table;
};

// ---------------------------------------------------------------------------
// Bộ phân tích
// ---------------------------------------------------------------------------

class TomlParser {
public:
    TomlParser(const std::string& text, const std::string& path)
        : s_(text), path_(path) {}

    bool parse(std::vector<Section>* out, std::string* err);

private:
    bool eof() const { return i_ >= s_.size(); }
    char peek() const { return eof() ? '\0' : s_[i_]; }
    char get() {
        const char c = s_[i_++];
        if (c == '\n') ++line_;
        return c;
    }

    // Bỏ khoảng trắng và chú thích. newlines=false dừng lại ở cuối dòng, nhờ
    // vậy mới phát hiện được "hai lệnh trên cùng một dòng".
    void skip_ws(bool newlines) {
        while (!eof()) {
            const char c = peek();
            if (c == ' ' || c == '\t' || c == '\r') {
                get();
            } else if (c == '\n') {
                if (!newlines) return;
                get();
            } else if (c == '#') {
                while (!eof() && peek() != '\n') get();
            } else {
                return;
            }
        }
    }

    bool fail(std::string* err, const std::string& msg) const {
        if (err) {
            std::ostringstream os;
            os << path_ << ": dòng " << line_ << ": " << msg;
            *err = os.str();
        }
        return false;
    }

    static bool is_bare_key_char(char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
               (c >= '0' && c <= '9') || c == '_' || c == '-';
    }

    bool parse_key(std::string* out, std::string* err);
    bool parse_string(Value* out, std::string* err);
    bool parse_value(Value* out, std::string* err);
    bool parse_header(std::vector<Section>* out, std::string* err);
    bool expect_eol(std::string* err);

    const std::string& s_;
    std::string path_;
    size_t i_ = 0;
    int line_ = 1;
};

bool TomlParser::parse_key(std::string* out, std::string* err) {
    if (peek() == '"' || peek() == '\'') {
        Value v;
        if (!parse_string(&v, err)) return false;
        if (v.str.empty()) return fail(err, "khoá rỗng");
        *out = v.str;
        return true;
    }
    const size_t start = i_;
    while (!eof() && is_bare_key_char(peek())) get();
    if (i_ == start) return fail(err, "chờ một khoá");
    *out = s_.substr(start, i_ - start);
    return true;
}

bool TomlParser::parse_string(Value* out, std::string* err) {
    const char quote = get();
    std::string acc;
    while (true) {
        if (eof()) return fail(err, "chuỗi không được đóng");
        const char c = get();
        if (c == '\n') return fail(err, "chuỗi không được đóng trước hết dòng");
        if (c == quote) break;
        // Chuỗi nháy đơn là chuỗi nguyên văn, không xử lý escape.
        if (c == '\\' && quote == '"') {
            if (eof()) return fail(err, "chuỗi kết thúc bằng '\\'");
            const char e = get();
            switch (e) {
                case 'n': acc.push_back('\n'); break;
                case 't': acc.push_back('\t'); break;
                case 'r': acc.push_back('\r'); break;
                case '"': acc.push_back('"'); break;
                case '\\': acc.push_back('\\'); break;
                default:
                    return fail(err, std::string("escape không hỗ trợ: \\") + e);
            }
        } else {
            acc.push_back(c);
        }
    }
    out->kind = Value::Kind::kStr;
    out->str = std::move(acc);
    return true;
}

bool TomlParser::parse_value(Value* out, std::string* err) {
    out->line = line_;
    const char c = peek();
    if (c == '\0') return fail(err, "thiếu giá trị");

    if (c == '"' || c == '\'') {
        const int ln = line_;
        if (!parse_string(out, err)) return false;
        out->line = ln;
        return true;
    }

    if (c == '[') {
        get();
        out->kind = Value::Kind::kArray;
        skip_ws(true);
        if (peek() == ']') { get(); return true; }
        while (true) {
            Value item;
            if (!parse_value(&item, err)) return false;
            out->arr.push_back(std::move(item));
            skip_ws(true);
            if (peek() == ',') {
                get();
                skip_ws(true);
                if (peek() == ']') { get(); return true; }  // dấu phẩy thừa cuối mảng
                continue;
            }
            if (peek() == ']') { get(); return true; }
            return fail(err, "chờ ',' hoặc ']' trong mảng");
        }
    }

    if (c == '{') {
        get();
        out->kind = Value::Kind::kTable;
        skip_ws(true);
        if (peek() == '}') { get(); return true; }
        while (true) {
            std::string key;
            if (!parse_key(&key, err)) return false;
            skip_ws(false);
            if (peek() != '=') return fail(err, "thiếu '=' sau khoá '" + key + "'");
            get();
            skip_ws(false);
            Value v;
            if (!parse_value(&v, err)) return false;
            if (out->find(key)) return fail(err, "khoá '" + key + "' bị lặp");
            out->tbl.emplace_back(key, std::move(v));
            skip_ws(true);
            if (peek() == ',') {
                get();
                skip_ws(true);
                continue;
            }
            if (peek() == '}') { get(); return true; }
            return fail(err, "chờ ',' hoặc '}' trong bảng nội tuyến");
        }
    }

    // Còn lại: bool hoặc số. Gom token rồi phân loại.
    const size_t start = i_;
    while (!eof()) {
        const char t = peek();
        if (t == ',' || t == ']' || t == '}' || t == '#' || t == '\n' ||
            t == '\r' || t == ' ' || t == '\t' || t == '=') {
            break;
        }
        get();
    }
    const std::string tok = s_.substr(start, i_ - start);
    if (tok.empty()) return fail(err, "thiếu giá trị");
    if (tok == "true" || tok == "false") {
        out->kind = Value::Kind::kBool;
        out->boolean = (tok == "true");
        return true;
    }

    errno = 0;
    char* endp = nullptr;
    const double d = std::strtod(tok.c_str(), &endp);
    if (endp != tok.c_str() + tok.size() || errno == ERANGE || !std::isfinite(d)) {
        return fail(err, "giá trị không hợp lệ: '" + tok + "'");
    }
    out->kind = Value::Kind::kNum;
    out->num = d;
    return true;
}

bool TomlParser::expect_eol(std::string* err) {
    skip_ws(false);
    if (eof()) return true;
    if (peek() == '\n') { get(); return true; }
    return fail(err, std::string("thừa ký tự '") + peek() + "' ở cuối dòng");
}

bool TomlParser::parse_header(std::vector<Section>* out, std::string* err) {
    const int header_line = line_;
    get();  // '['
    bool is_array = false;
    if (peek() == '[') { get(); is_array = true; }
    skip_ws(false);
    std::string name;
    if (!parse_key(&name, err)) return false;
    skip_ws(false);
    if (peek() != ']') return fail(err, "thiếu ']' sau tiêu đề '" + name + "'");
    get();
    if (is_array) {
        if (peek() != ']') return fail(err, "thiếu ']]' sau tiêu đề '" + name + "'");
        get();
    }
    if (!expect_eol(err)) return false;

    for (const auto& sec : *out) {
        if (sec.name != name) continue;
        if (!is_array || !sec.array_elem) {
            return fail(err, "section '" + name + "' khai báo lại (dòng " +
                                 std::to_string(sec.line) + ")");
        }
    }

    Section sec;
    sec.name = name;
    sec.array_elem = is_array;
    sec.line = header_line;
    sec.table.kind = Value::Kind::kTable;
    sec.table.line = header_line;
    out->push_back(std::move(sec));
    return true;
}

bool TomlParser::parse(std::vector<Section>* out, std::string* err) {
    while (true) {
        skip_ws(true);
        if (eof()) break;
        if (peek() == '[') {
            if (!parse_header(out, err)) return false;
            continue;
        }
        if (out->empty()) return fail(err, "khoá nằm ngoài mọi [section]");
        std::string key;
        if (!parse_key(&key, err)) return false;
        skip_ws(false);
        if (peek() != '=') return fail(err, "thiếu '=' sau khoá '" + key + "'");
        get();
        skip_ws(false);
        Value v;
        if (!parse_value(&v, err)) return false;
        Value& tbl = out->back().table;
        if (tbl.find(key)) {
            return fail(err, "khoá '" + key + "' bị lặp trong section '" +
                                 out->back().name + "'");
        }
        tbl.tbl.emplace_back(key, std::move(v));
        if (!expect_eol(err)) return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Trích xuất có kiểm tra kiểu
// ---------------------------------------------------------------------------

std::string at(const std::string& path, int line) {
    return path + ": dòng " + std::to_string(line) + ": ";
}

bool want_num(const Value& v, const std::string& what, const std::string& path,
              double* out, std::string* err) {
    if (v.kind != Value::Kind::kNum) {
        if (err) *err = at(path, v.line) + what + " phải là số";
        return false;
    }
    *out = v.num;
    return true;
}

bool want_str(const Value& v, const std::string& what, const std::string& path,
              std::string* out, std::string* err) {
    if (v.kind != Value::Kind::kStr) {
        if (err) *err = at(path, v.line) + what + " phải là chuỗi trong nháy kép";
        return false;
    }
    *out = v.str;
    return true;
}

bool want_bool(const Value& v, const std::string& what,
               const std::string& path, bool* out, std::string* err) {
    if (v.kind != Value::Kind::kBool) {
        if (err) *err = at(path, v.line) + what + " phải là true hoặc false";
        return false;
    }
    *out = v.boolean;
    return true;
}

// Mảng đúng n số.
bool want_nums(const Value& v, size_t n, const std::string& what,
               const std::string& path, std::vector<double>* out,
               std::string* err) {
    if (v.kind != Value::Kind::kArray || v.arr.size() != n) {
        if (err) {
            *err = at(path, v.line) + what + " phải là mảng " +
                   std::to_string(n) + " số";
        }
        return false;
    }
    out->clear();
    out->reserve(n);
    for (const Value& item : v.arr) {
        double d = 0.0;
        if (!want_num(item, what, path, &d, err)) return false;
        out->push_back(d);
    }
    return true;
}

bool want_strings(const Value& v, const std::string& what,
                  const std::string& path, std::vector<std::string>* out,
                  std::string* err) {
    if (v.kind != Value::Kind::kArray) {
        if (err) *err = at(path, v.line) + what + " phải là mảng chuỗi";
        return false;
    }
    out->clear();
    out->reserve(v.arr.size());
    for (const Value& item : v.arr) {
        std::string s;
        if (!want_str(item, what, path, &s, err)) return false;
        if (s.empty()) {
            if (err) *err = at(path, item.line) + what + " không được chứa chuỗi rỗng";
            return false;
        }
        out->push_back(std::move(s));
    }
    return true;
}

bool want_vec3(const Value& v, const std::string& what, const std::string& path,
               Vec3* out, std::string* err) {
    std::vector<double> a;
    if (!want_nums(v, 3, what, path, &a, err)) return false;
    *out = Vec3(a[0], a[1], a[2]);
    return true;
}

// Cặp [lo, hi] của một trục phòng.
bool want_axis(const Value& tbl, const char* axis, const std::string& path,
               double* lo, double* hi, std::string* err) {
    const Value* v = tbl.find(axis);
    if (!v) {
        if (err) {
            *err = at(path, tbl.line) + std::string("room.bounds thiếu trục '") +
                   axis + "'";
        }
        return false;
    }
    std::vector<double> a;
    const std::string what = std::string("room.bounds.") + axis;
    if (!want_nums(*v, 2, what, path, &a, err)) return false;
    if (!(a[1] > a[0])) {
        if (err) *err = at(path, v->line) + what + ": cận trên phải lớn hơn cận dưới";
        return false;
    }
    *lo = a[0];
    *hi = a[1];
    return true;
}

const Section* find_section(const std::vector<Section>& secs, const char* name) {
    for (const Section& s : secs) {
        if (s.name == name) return &s;
    }
    return nullptr;
}

}  // namespace

std::optional<SiteConfig> load_site_config(const std::string& path,
                                           std::string* err) {
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        if (err) *err = path + ": không mở được: " + std::strerror(errno);
        return std::nullopt;
    }
    std::ostringstream buf;
    buf << f.rdbuf();
    if (f.bad()) {
        if (err) *err = path + ": lỗi đọc tệp";
        return std::nullopt;
    }
    const std::string text = buf.str();

    std::vector<Section> secs;
    TomlParser parser(text, path);
    if (!parser.parse(&secs, err)) return std::nullopt;

    SiteConfig cfg;

    // --- [room] -------------------------------------------------------------
    if (const Section* room = find_section(secs, "room")) {
        if (const Value* b = room->table.find("bounds")) {
            if (b->kind != Value::Kind::kTable) {
                if (err) {
                    *err = at(path, b->line) +
                           "room.bounds phải là bảng nội tuyến { x = [...], ... }";
                }
                return std::nullopt;
            }
            if (!want_axis(*b, "x", path, &cfg.room.lo.x, &cfg.room.hi.x, err) ||
                !want_axis(*b, "y", path, &cfg.room.lo.y, &cfg.room.hi.y, err) ||
                !want_axis(*b, "z", path, &cfg.room.lo.z, &cfg.room.hi.z, err)) {
                return std::nullopt;
            }
        }
    }

    // --- [topology] ---------------------------------------------------------
    if (const Section* topo = find_section(secs, "topology")) {
        if (const Value* m = topo->table.find("mode")) {
            std::string mode;
            if (!want_str(*m, "topology.mode", path, &mode, err)) return std::nullopt;
            if (mode == "shared_ap") {
                cfg.topology = Topology::kSharedAp;
            } else if (mode == "colocated_tx") {
                cfg.topology = Topology::kColocatedTx;
            } else if (mode == "mesh") {
                cfg.topology = Topology::kMesh;
            } else {
                if (err) {
                    *err = at(path, m->line) + "topology.mode = '" + mode +
                           "' không hợp lệ (shared_ap | colocated_tx | mesh)";
                }
                return std::nullopt;
            }
        }
    }

    // --- [ap] ---------------------------------------------------------------
    if (const Section* ap = find_section(secs, "ap")) {
        if (const Value* p = ap->table.find("pos")) {
            if (!want_vec3(*p, "ap.pos", path, &cfg.ap_pos, err)) return std::nullopt;
            cfg.ap_known = true;
        }
        if (const Value* m = ap->table.find("mac")) {
            if (!want_str(*m, "ap.mac", path, &cfg.ap_mac, err)) return std::nullopt;
            MacAddress parsed{};
            if (!parse_mac(cfg.ap_mac, &parsed)) {
                if (err) *err = at(path, m->line) + "ap.mac phải có dạng aa:bb:cc:dd:ee:ff";
                return std::nullopt;
            }
        }
    }

    // --- [calibration] ------------------------------------------------------
    if (const Section* cal = find_section(secs, "calibration")) {
        if (const Value* enabled = cal->table.find("self_survey")) {
            if (!want_bool(*enabled, "calibration.self_survey", path,
                           &cfg.self_survey, err)) {
                return std::nullopt;
            }
        }
        if (const Value* threshold =
                cal->table.find("self_survey_threshold_m")) {
            if (!want_num(*threshold, "calibration.self_survey_threshold_m",
                          path, &cfg.self_survey_threshold_m, err)) {
                return std::nullopt;
            }
            if (!(cfg.self_survey_threshold_m >= 0.0)) {
                if (err) {
                    *err = at(path, threshold->line) +
                           "self_survey_threshold_m phải không âm";
                }
                return std::nullopt;
            }
        }
        if (const Value* node_los = cal->table.find("node_los_m")) {
            if (!want_nums(*node_los, 3, "calibration.node_los_m",
                           path, &cfg.startup_survey.node_los_m, err)) {
                return std::nullopt;
            }
        }
        if (const Value* ap_los = cal->table.find("ap_los_m")) {
            if (!want_nums(*ap_los, 3, "calibration.ap_los_m",
                           path, &cfg.startup_survey.ap_los_m, err)) {
                return std::nullopt;
            }
        }
        if (const Value* h = cal->table.find("default_chest_height")) {
            double v = 0.0;
            if (!want_num(*h, "calibration.default_chest_height", path, &v, err)) {
                return std::nullopt;
            }
            if (!(v > 0.0) || v >= cfg.room.hi.y) {
                if (err) {
                    *err = at(path, h->line) +
                           "default_chest_height phải nằm trong (0, trần)";
                }
                return std::nullopt;
            }
            cfg.default_chest_height = v;
        }
    }

    // --- [network] ----------------------------------------------------------
    if (const Section* net = find_section(secs, "network")) {
        if (const Value* v = net->table.find("udp_bind")) {
            if (!want_str(*v, "network.udp_bind", path,
                          &cfg.network.udp_bind, err)) return std::nullopt;
        }
        if (const Value* v = net->table.find("http_bind")) {
            if (!want_str(*v, "network.http_bind", path,
                          &cfg.network.http_bind, err)) return std::nullopt;
        }
        if (const Value* v = net->table.find("allowed_udp_sources")) {
            if (!want_strings(*v, "network.allowed_udp_sources", path,
                              &cfg.network.allowed_udp_sources, err)) {
                return std::nullopt;
            }
            if (cfg.network.allowed_udp_sources.empty()) {
                if (err) *err = at(path, v->line) +
                                "allowed_udp_sources không được rỗng";
                return std::nullopt;
            }
        }
        if (const Value* v = net->table.find("max_udp_datagrams_per_sec")) {
            if (!want_num(*v, "network.max_udp_datagrams_per_sec", path,
                          &cfg.network.max_udp_datagrams_per_sec, err)) {
                return std::nullopt;
            }
            if (!(cfg.network.max_udp_datagrams_per_sec >= 1.0 &&
                  cfg.network.max_udp_datagrams_per_sec <= 1000000.0)) {
                if (err) *err = at(path, v->line) +
                    "max_udp_datagrams_per_sec phải nằm trong 1..1000000";
                return std::nullopt;
            }
        }
        if (cfg.network.udp_bind.empty() || cfg.network.http_bind.empty()) {
            if (err) *err = at(path, net->line) + "địa chỉ bind không được rỗng";
            return std::nullopt;
        }
    }

    // --- [[nodes]] ----------------------------------------------------------
    for (const Section& sec : secs) {
        if (sec.name != "nodes") continue;
        if (!sec.array_elem) {
            if (err) {
                *err = at(path, sec.line) + "node phải khai báo bằng [[nodes]]";
            }
            return std::nullopt;
        }
        NodeSite ns;

        const Value* id = sec.table.find("id");
        if (!id) {
            if (err) *err = at(path, sec.line) + "[[nodes]] thiếu 'id'";
            return std::nullopt;
        }
        double idv = 0.0;
        if (!want_num(*id, "nodes.id", path, &idv, err)) return std::nullopt;
        if (idv < 1.0 || idv > 255.0 || idv != std::floor(idv)) {
            if (err) *err = at(path, id->line) + "nodes.id phải là số nguyên 1..255";
            return std::nullopt;
        }
        ns.id = static_cast<uint8_t>(idv);

        const Value* pos = sec.table.find("pos");
        if (!pos) {
            if (err) *err = at(path, sec.line) + "[[nodes]] thiếu 'pos'";
            return std::nullopt;
        }
        if (!want_vec3(*pos, "nodes.pos", path, &ns.pos, err)) return std::nullopt;

        if (const Value* mac = sec.table.find("mac")) {
            if (!want_str(*mac, "nodes.mac", path, &ns.mac, err)) return std::nullopt;
        }
        if (const Value* tx_mac = sec.table.find("tx_mac")) {
            if (!want_str(*tx_mac, "nodes.tx_mac", path, &ns.tx_mac, err))
                return std::nullopt;
        } else {
            ns.tx_mac = ns.mac;
        }

        MacAddress parsed{};
        if (!ns.mac.empty() && !parse_mac(ns.mac, &parsed)) {
            if (err) *err = at(path, sec.line) +
                            "nodes.mac phải có dạng aa:bb:cc:dd:ee:ff";
            return std::nullopt;
        }
        if (!ns.tx_mac.empty() && !parse_mac(ns.tx_mac, &parsed)) {
            if (err) *err = at(path, sec.line) +
                            "nodes.tx_mac phải có dạng aa:bb:cc:dd:ee:ff";
            return std::nullopt;
        }

        // TX riêng của node (chỉ có nghĩa ở kColocatedTx). Chấp nhận cả hai tên
        // khoá vì tệp này viết tay.
        const Value* tx = sec.table.find("tx_pos");
        if (!tx) tx = sec.table.find("tx");
        if (tx) {
            if (!want_vec3(*tx, "nodes.tx_pos", path, &ns.tx_pos, err)) {
                return std::nullopt;
            }
        } else if (cfg.topology == Topology::kColocatedTx) {
            // Anten phát nằm ngay cạnh anten thu; 20 cm là khoảng cách vật lý
            // điển hình trên cùng một bo mạch.
            ns.tx_pos = ns.pos + Vec3(0.2, 0.0, 0.0);
        } else {
            ns.tx_pos = ns.pos;
        }

        for (const NodeSite& other : cfg.nodes) {
            if (other.id == ns.id) {
                if (err) {
                    *err = at(path, sec.line) + "node id " +
                           std::to_string(static_cast<int>(ns.id)) + " bị trùng";
                }
                return std::nullopt;
            }
        }
        cfg.nodes.push_back(std::move(ns));
    }

    if (cfg.nodes.empty()) {
        if (err) *err = path + ": phải có ít nhất một [[nodes]]";
        return std::nullopt;
    }
    if (!(cfg.room.hi.x > cfg.room.lo.x) || !(cfg.room.hi.y > cfg.room.lo.y) ||
        !(cfg.room.hi.z > cfg.room.lo.z)) {
        if (err) *err = path + ": kích thước phòng không hợp lệ";
        return std::nullopt;
    }
    // Cố ý KHÔNG bắt lỗi 'shared_ap mà thiếu [ap]' ở đây: ap_known tồn tại
    // chính là để tầng fusion tự quyết (ví dụ vẫn chạy được chế độ chỉ ước
    // lượng vùng). Tệp cấu hình vẫn đọc được, chỉ là thiếu thông tin.

    if (!apply_self_survey(&cfg, cfg.startup_survey, err))
        return std::nullopt;
    return cfg;
}

}  // namespace fastc
