/**
 * @file board.cpp
 * @brief board.h 的实现：配置解析 + 板坐标计算
 */
#include "board.h"

#include <cstdio>
#include <fstream>
#include <map>
#include <string>

namespace ah {
namespace {

/** 去掉首尾空白 */
std::string trim(const std::string& s) {
    const char* ws = " \t\r\n";
    const size_t b = s.find_first_not_of(ws);
    if (b == std::string::npos) return std::string();
    const size_t e = s.find_last_not_of(ws);
    return s.substr(b, e - b + 1);
}

/**
 * 解析一行 "key = value # 注释"。
 * 行内 # 之后全部当注释丢掉，这样数值后面可以直接写说明。
 *
 * @return 是否是有效的键值行
 */
bool parseKeyValue(const std::string& line, std::string* key, std::string* value) {
    std::string l = line;
    const size_t hash = l.find('#');
    if (hash != std::string::npos) l = l.substr(0, hash);

    const size_t eq = l.find('=');
    if (eq == std::string::npos) return false;

    *key = trim(l.substr(0, eq));
    *value = trim(l.substr(eq + 1));
    return !key->empty() && !value->empty();
}

}  // namespace

// --------------------------------------------------------------------------
// CameraIntrinsics
// --------------------------------------------------------------------------

cv::Mat CameraIntrinsics::K() const {
    return (cv::Mat_<double>(3, 3) << fx, 0.0, cx,
                                      0.0, fy, cy,
                                      0.0, 0.0, 1.0);
}

cv::Mat CameraIntrinsics::D() const {
    // OpenCV 约定顺序：k1 k2 p1 p2 k3
    return (cv::Mat_<double>(1, 5) << k1, k2, p1, p2, k3);
}

// --------------------------------------------------------------------------
// BoardConfig
// --------------------------------------------------------------------------

std::array<cv::Point3d, 4> BoardConfig::corners(int id) const {
    std::array<cv::Point3d, 4> out;
    out.fill(cv::Point3d(0.0, 0.0, 0.0));
    if (!validId(id)) return out;

    const double x0 = (id % cols) * step();
    const double y0 = (id / cols) * step();
    const double s = tagSize;

    out[0] = cv::Point3d(x0,     y0,     0.0);  // 左上
    out[1] = cv::Point3d(x0 + s, y0,     0.0);  // 右上
    out[2] = cv::Point3d(x0 + s, y0 + s, 0.0);  // 右下
    out[3] = cv::Point3d(x0,     y0 + s, 0.0);  // 左下
    return out;
}

cv::Point3d BoardConfig::center(int id) const {
    if (!validId(id)) return cv::Point3d(0.0, 0.0, 0.0);
    const double half = tagSize * 0.5;
    return cv::Point3d((id % cols) * step() + half,
                       (id / cols) * step() + half,
                       0.0);
}

// --------------------------------------------------------------------------
// 配置读取
// --------------------------------------------------------------------------

Config loadConfig(const std::string& path, bool* ok) {
    Config cfg;
    if (ok) *ok = false;

    std::ifstream fin(path.c_str());
    if (!fin) return cfg;
    if (ok) *ok = true;

    std::map<std::string, double> kv;
    std::string line;
    while (std::getline(fin, line)) {
        std::string k, v;
        if (!parseKeyValue(line, &k, &v)) continue;
        try {
            kv[k] = std::stod(v);
        } catch (const std::exception&) {
            std::fprintf(stderr, "[配置] 忽略无法解析的行：%s\n", line.c_str());
        }
    }

    // 缺失的键保留默认值
    const auto get = [&kv](const char* name, double fallback) {
        const auto it = kv.find(name);
        return (it == kv.end()) ? fallback : it->second;
    };

    cfg.cam.fx     = get("fx", cfg.cam.fx);
    cfg.cam.fy     = get("fy", cfg.cam.fy);
    cfg.cam.cx     = get("cx", cfg.cam.cx);
    cfg.cam.cy     = get("cy", cfg.cam.cy);
    cfg.cam.k1     = get("k1", cfg.cam.k1);
    cfg.cam.k2     = get("k2", cfg.cam.k2);
    cfg.cam.p1     = get("p1", cfg.cam.p1);
    cfg.cam.p2     = get("p2", cfg.cam.p2);
    cfg.cam.k3     = get("k3", cfg.cam.k3);
    cfg.cam.width  = static_cast<int>(get("width", cfg.cam.width));
    cfg.cam.height = static_cast<int>(get("height", cfg.cam.height));

    cfg.board.cols        = static_cast<int>(get("cols", cfg.board.cols));
    cfg.board.rows        = static_cast<int>(get("rows", cfg.board.rows));
    cfg.board.blackBorder = static_cast<int>(get("black_border",
                                                 cfg.board.blackBorder));
    cfg.board.tagSize     = get("tag_size", cfg.board.tagSize);
    cfg.board.tagSpacing  = get("tag_spacing", cfg.board.tagSpacing);

    return cfg;
}

void printConfig(const Config& cfg) {
    std::printf("[内参] fx=%.4f fy=%.4f cx=%.4f cy=%.4f  %dx%d\n",
                cfg.cam.fx, cfg.cam.fy, cfg.cam.cx, cfg.cam.cy,
                cfg.cam.width, cfg.cam.height);
    std::printf("[畸变] k1=%.6f k2=%.6f p1=%.6f p2=%.6f k3=%.6f\n",
                cfg.cam.k1, cfg.cam.k2, cfg.cam.p1, cfg.cam.p2, cfg.cam.k3);
    std::printf("[标定板] %dx%d tag  tag_size=%.4f m  spacing=%.2f  "
                "外沿=%.1f mm  border=%d\n",
                cfg.board.cols, cfg.board.rows, cfg.board.tagSize,
                cfg.board.tagSpacing, cfg.board.outerSize() * 1000.0,
                cfg.board.blackBorder);
}

}  // namespace ah
