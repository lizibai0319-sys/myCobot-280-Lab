/**
 * @file solve.cpp
 * @brief 阶段 3/4：读 images/ + coords.json -> 求 T_ee_cam（eye-in-hand 手眼标定）
 *
 * 流程（与 kalibr 无关，但检测/位姿与 kalibr 同款）：
 *   1) images/ 下每张图用 ethz_apriltag2 检测 + PnP -> T_cam_board，带质检
 *      （tag 数、重投影 RMS、板到相机距离），不合格的样本直接剔除
 *   2) coords.json 里每张图对应一组 [x,y,z(mm), rx,ry,rz(deg)] -> T_base_ee
 *   3) cv::calibrateHandEye 跑 5 种算法 x 2 种 RPY 约定（ZYX / XYZ）
 *   4) 用「标定板在基座系下应当不动」这一物理约束给每个候选解打分：
 *        T_base_tag = T_base_ee @ T_ee_cam @ T_cam_board
 *      各样本 T_base_tag 平移的标准差范数越小越可信，取最小的那个
 *   5) 打印候选表，保存 handeye_result.json（字段与 Python 版 handeye_solve.py 兼容）
 *
 * 用法：
 *   solve [options]                 # 默认读 ./images 与 ./images/coords.json
 *   solve --images <目录> [选项]
 *
 * 选项：
 *   --images <目录>     图片目录，默认 images
 *   --coords <路径>     coords.json 路径，默认 <images>/coords.json
 *   --config <路径>     默认 <程序目录>/../config/camera_board.ini
 *   --out <路径>        结果 json，默认 <coords 所在目录>/../handeye_result.json
 *   --min-tags N        每张图最少 tag 数，默认 4
 *   --max-rms X         重投影 RMS 上限 [px]，默认 3.0
 *   --min-dist X        板到相机最小距离 [m]，默认 0.10
 *   --max-dist X        板到相机最大距离 [m]，默认 1.20
 *   --quiet             不打印每张图的明细
 *   -h / --help
 *
 * 退出码：0 成功；1 参数/数据错误；2 有效样本不足
 */
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>

#include <opencv2/opencv.hpp>

#include "apriltags/TagFamily.h"
#include "apriltags/Tag36h11.h"
#include "apriltags/TagDetector.h"

#include "board.h"
#include "pose.h"

namespace {

// --------------------------------------------------------------------------
// 小工具（目录/文件，与 detect/pose 同款）
// --------------------------------------------------------------------------
bool hasImageExt(const std::string& name) {
    static const char* kExt[] = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff"};
    const size_t dot = name.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string ext = name.substr(dot);
    for (char& c : ext) c = static_cast<char>(std::tolower(c));
    for (const char* e : kExt) {
        if (ext == e) return true;
    }
    return false;
}

bool fileExists(const std::string& path) {
    struct stat st;
    return ::stat(path.c_str(), &st) == 0;
}

bool isDirectory(const std::string& path) {
    struct stat st;
    if (::stat(path.c_str(), &st) != 0) return false;
    return S_ISDIR(st.st_mode);
}

std::string dirName(const std::string& path) {
    const size_t slash = path.find_last_of('/');
    if (slash == std::string::npos) return std::string(".");
    if (slash == 0) return std::string("/");
    return path.substr(0, slash);
}

std::vector<std::string> listImagesInDir(const std::string& dir) {
    std::vector<std::string> out;
    DIR* dp = ::opendir(dir.c_str());
    if (dp == nullptr) return out;
    struct dirent* ent = nullptr;
    while ((ent = ::readdir(dp)) != nullptr) {
        const std::string name(ent->d_name);
        if (name == "." || name == "..") continue;
        if (!hasImageExt(name)) continue;
        out.push_back(dir + "/" + name);
    }
    ::closedir(dp);
    std::sort(out.begin(), out.end());      // 与 Python sorted(glob("*.jpg")) 一致
    return out;
}

std::string resolveConfigPath(const std::string& given, const char* argv0) {
    if (!given.empty()) return given;
    const std::string exeDir = dirName(argv0);
    const std::string candidates[] = {
        exeDir + "/../config/camera_board.ini",
        exeDir + "/config/camera_board.ini",
        "config/camera_board.ini",
    };
    for (const std::string& c : candidates) {
        if (fileExists(c)) return c;
    }
    return std::string("config/camera_board.ini");
}

// --------------------------------------------------------------------------
// coords.json 解析
// --------------------------------------------------------------------------
using Coord = std::array<double, 6>;

/**
 * 读 coords.json：[[x,y,z,rx,ry,rz], ...]（可带换行/缩进）。
 *
 * 不引第三方 JSON 库，按「每个 [ ... ] 就是一组 6 个数」扫描；
 * coords.json 结构固定（采集脚本写出来的就是一层嵌套），够用且不会误解析。
 *
 * @return 是否成功；失败时 err 给出原因
 */
bool loadCoords(const std::string& path, std::vector<Coord>* out,
                std::string* err) {
    std::ifstream fin(path.c_str());
    if (!fin) {
        if (err) *err = "打不开 " + path;
        return false;
    }
    std::stringstream ss;
    ss << fin.rdbuf();
    const std::string s = ss.str();

    out->clear();
    size_t i = 0;
    while (i < s.size()) {
        if (s[i] != '[') {
            ++i;
            continue;
        }
        size_t j = i + 1;
        std::vector<double> vals;
        while (j < s.size() && s[j] != ']') {
            const char* start = s.c_str() + j;
            char* end = nullptr;
            const double v = std::strtod(start, &end);
            if (end == start) {          // 空白、逗号、换行
                ++j;
                continue;
            }
            vals.push_back(v);
            j = static_cast<size_t>(end - s.c_str());
        }
        if (j >= s.size()) break;
        if (vals.size() == 6) {
            Coord c;
            for (int k = 0; k < 6; ++k) c[k] = vals[k];
            out->push_back(c);
        }
        i = j + 1;
    }

    if (out->empty()) {
        if (err) *err = path + " 里没有解析到任何 6 元组 [x,y,z,rx,ry,rz]";
        return false;
    }
    return true;
}

// --------------------------------------------------------------------------
// 位姿转换与一致性评分
// --------------------------------------------------------------------------
enum class RpyOrder { ZYX, XYZ };

/**
 * 把 myCobot 的 [x,y,z(mm), rx,ry,rz(deg)] 转成 T_base_ee（平移转成米）。
 * 与 handeye_config.coords_to_matrix 的两种约定完全一致：
 *   ZYX: R = Rz * Ry * Rx   （pyMyCobot 固件最常见的 RPY 约定）
 *   XYZ: R = Rx * Ry * Rz
 */
cv::Matx44d coordsToMatrix(const Coord& c, RpyOrder order) {
    const double d2r = CV_PI / 180.0;
    const double rx = c[3] * d2r, ry = c[4] * d2r, rz = c[5] * d2r;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);

    const cv::Matx33d Rx(1, 0, 0,  0, cx, -sx,  0, sx, cx);
    const cv::Matx33d Ry(cy, 0, sy,  0, 1, 0,  -sy, 0, cy);
    const cv::Matx33d Rz(cz, -sz, 0,  sz, cz, 0,  0, 0, 1);

    const cv::Matx33d R = (order == RpyOrder::ZYX) ? (Rz * Ry * Rx)
                                                   : (Rx * Ry * Rz);

    cv::Matx44d T = cv::Matx44d::eye();
    for (int r = 0; r < 3; ++r) {
        for (int c2 = 0; c2 < 3; ++c2) T(r, c2) = R(r, c2);
    }
    T(0, 3) = c[0] / 1000.0;
    T(1, 3) = c[1] / 1000.0;
    T(2, 3) = c[2] / 1000.0;
    return T;
}

struct Spread {
    cv::Vec3d stdmm = cv::Vec3d(0, 0, 0);  // 各轴标准差 [mm]
    double score = 0.0;                    // 标准差范数 [mm]，越小越一致
};

/**
 * 一致性评分：标定板不动 → 各样本 T_base_ee @ T_ee_cam @ T_cam_board 应相同。
 * 返回平移各轴标准差（总体标准差，N 为除数，与 numpy std 默认一致）。
 */
Spread boardSpread(const cv::Matx44d& T_ee_cam,
                   const std::vector<cv::Matx44d>& base_ee,
                   const std::vector<cv::Matx44d>& cam_board) {
    Spread sp;
    const size_t n = base_ee.size();
    if (n == 0) return sp;

    std::vector<cv::Vec3d> p;
    p.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        const cv::Matx44d T = base_ee[i] * T_ee_cam * cam_board[i];
        p.push_back(cv::Vec3d(T(0, 3), T(1, 3), T(2, 3)) * 1000.0);
    }

    cv::Vec3d mean(0, 0, 0);
    for (const cv::Vec3d& q : p) mean += q;
    mean *= (1.0 / static_cast<double>(n));

    cv::Vec3d var(0, 0, 0);
    for (const cv::Vec3d& q : p) {
        const cv::Vec3d d = q - mean;
        var[0] += d[0] * d[0];
        var[1] += d[1] * d[1];
        var[2] += d[2] * d[2];
    }
    sp.stdmm = cv::Vec3d(std::sqrt(var[0] / n), std::sqrt(var[1] / n),
                         std::sqrt(var[2] / n));
    sp.score = std::sqrt(sp.stdmm[0] * sp.stdmm[0] +
                         sp.stdmm[1] * sp.stdmm[1] +
                         sp.stdmm[2] * sp.stdmm[2]);
    return sp;
}

struct Candidate {
    std::string method;
    std::string order;
    cv::Matx44d T_ee_cam = cv::Matx44d::eye();
    cv::Vec3d stdmm = cv::Vec3d(0, 0, 0);
    double score = 0.0;
};

/** 4x4 的旋转部分 -> 欧拉角（度，RQDecomp3x3 的返回值） */
cv::Vec3d eulerDeg(const cv::Matx44d& T) {
    cv::Mat R(3, 3, CV_64F), mtxR, mtxQ;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) R.at<double>(r, c) = T(r, c);
    }
    return cv::RQDecomp3x3(R, mtxR, mtxQ);
}

bool allFinite(const cv::Matx44d& T) {
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            if (!std::isfinite(T(r, c))) return false;
        }
    }
    return true;
}

/**
 * 对一种 RPY 约定跑 5 种手眼算法，把成功且数值正常的解追加到 out。
 *
 * 输入：
 *   coords    : 每条样本的机械臂坐标（与 cam_board 一一对应）
 *   cam_board : 每条样本的 T_cam_board（来自 PnP）
 * 输出：
 *   out 追加候选解（未排序）
 */
void solveForOrder(RpyOrder order, const std::string& orderName,
                   const std::vector<Coord>& coords,
                   const std::vector<cv::Matx44d>& cam_board,
                   std::vector<Candidate>* out) {
    std::vector<cv::Matx44d> base_ee;
    base_ee.reserve(coords.size());
    for (const Coord& c : coords) base_ee.push_back(coordsToMatrix(c, order));

    std::vector<cv::Mat> R_g2b, t_g2b, R_t2c, t_t2c;
    R_g2b.reserve(base_ee.size());
    t_g2b.reserve(base_ee.size());
    R_t2c.reserve(base_ee.size());
    t_t2c.reserve(base_ee.size());

    for (size_t i = 0; i < base_ee.size(); ++i) {
        cv::Mat Rg(3, 3, CV_64F), tg(3, 1, CV_64F);
        for (int r = 0; r < 3; ++r) {
            tg.at<double>(r, 0) = base_ee[i](r, 3);
            for (int c = 0; c < 3; ++c) Rg.at<double>(r, c) = base_ee[i](r, c);
        }
        R_g2b.push_back(Rg);
        t_g2b.push_back(tg);

        cv::Mat Rc(3, 3, CV_64F), tc(3, 1, CV_64F);
        for (int r = 0; r < 3; ++r) {
            tc.at<double>(r, 0) = cam_board[i](r, 3);
            for (int c = 0; c < 3; ++c) Rc.at<double>(r, c) = cam_board[i](r, c);
        }
        R_t2c.push_back(Rc);
        t_t2c.push_back(tc);
    }

    struct Method {
        const char* name;
        cv::HandEyeCalibrationMethod flag;
    };
    const Method methods[] = {
        {"TSAI", cv::CALIB_HAND_EYE_TSAI},
        {"PARK", cv::CALIB_HAND_EYE_PARK},
        {"HORAUD", cv::CALIB_HAND_EYE_HORAUD},
        {"ANDREFF", cv::CALIB_HAND_EYE_ANDREFF},
        {"DANIILIDIS", cv::CALIB_HAND_EYE_DANIILIDIS},
    };

    for (const Method& m : methods) {
        cv::Mat R_c2g, t_c2g;
        try {
            cv::calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c,
                                 R_c2g, t_c2g, m.flag);
        } catch (const cv::Exception&) {
            continue;               // 某些算法在样本数少时会抛异常，跳过
        }
        if (R_c2g.empty() || t_c2g.empty()) continue;
        if (R_c2g.rows != 3 || R_c2g.cols != 3 || t_c2g.total() != 3) continue;

        Candidate cand;
        cand.method = m.name;
        cand.order = orderName;
        for (int r = 0; r < 3; ++r) {
            cand.T_ee_cam(r, 3) = t_c2g.at<double>(r, 0);
            for (int c = 0; c < 3; ++c) {
                cand.T_ee_cam(r, c) = R_c2g.at<double>(r, c);
            }
        }
        if (!allFinite(cand.T_ee_cam)) continue;

        const Spread sp = boardSpread(cand.T_ee_cam, base_ee, cam_board);
        cand.stdmm = sp.stdmm;
        cand.score = sp.score;
        out->push_back(cand);
    }
}

// --------------------------------------------------------------------------
// 输出
// --------------------------------------------------------------------------
void usage() {
    std::printf(
        "用法: solve [选项]\n"
        "\n"
        "读 images/ 与 coords.json，解 eye-in-hand 手眼矩阵 T_ee_cam。\n"
        "\n"
        "选项:\n"
        "  --images <目录>   图片目录，默认 images\n"
        "  --coords <路径>   coords.json，默认 <images>/coords.json\n"
        "  --config <路径>   默认 <程序目录>/../config/camera_board.ini\n"
        "  --out <路径>      结果 json，默认 <coords 目录>/../handeye_result.json\n"
        "  --min-tags N      每张图最少 tag 数，默认 4\n"
        "  --max-rms X       重投影 RMS 上限 [px]，默认 3.0\n"
        "  --min-dist X      板到相机最小距离 [m]，默认 0.10\n"
        "  --max-dist X      板到相机最大距离 [m]，默认 1.20\n"
        "  --quiet           不打印每张图明细\n"
        "\n"
        "示例:\n"
        "  cd 07_手眼标定/capture_handeye\n"
        "  ../apriltag_handeye/build/solve --images images\n");
}

bool writeResultJson(const std::string& path, const Candidate& best,
                     const std::vector<Candidate>& all, size_t nSamples,
                     std::string* err) {
    std::ofstream f(path.c_str());
    if (!f) {
        if (err) *err = "写不了 " + path;
        return false;
    }

    const cv::Vec3d tmm =
        cv::Vec3d(best.T_ee_cam(0, 3), best.T_ee_cam(1, 3),
                  best.T_ee_cam(2, 3)) * 1000.0;
    const cv::Vec3d eul = eulerDeg(best.T_ee_cam);

    char buf[512];
    f << "{\n";
    f << "  \"method\": \"" << best.method << "\",\n";
    f << "  \"rpy_order\": \"" << best.order << "\",\n";
    f << "  \"solver\": \"cpp ethz_apriltag2 + cv::calibrateHandEye\",\n";
    f << "  \"T_ee_cam\": [\n";
    for (int r = 0; r < 4; ++r) {
        f << "    [";
        for (int c = 0; c < 4; ++c) {
            std::snprintf(buf, sizeof(buf), "%.12g", best.T_ee_cam(r, c));
            f << (c ? ", " : "") << buf;
        }
        f << "]" << (r < 3 ? "," : "") << "\n";
    }
    f << "  ],\n";
    std::snprintf(buf, sizeof(buf),
                  "  \"translation_mm\": [%.3f, %.3f, %.3f],\n",
                  tmm[0], tmm[1], tmm[2]);
    f << buf;
    std::snprintf(buf, sizeof(buf), "  \"euler_deg\": [%.3f, %.3f, %.3f],\n",
                  eul[0], eul[1], eul[2]);
    f << buf;
    std::snprintf(buf, sizeof(buf),
                  "  \"board_spread_mm\": [%.4f, %.4f, %.4f],\n",
                  best.stdmm[0], best.stdmm[1], best.stdmm[2]);
    f << buf;
    std::snprintf(buf, sizeof(buf), "  \"board_spread_norm_mm\": %.4f,\n",
                  best.score);
    f << buf;
    std::snprintf(buf, sizeof(buf), "  \"num_samples\": %zu,\n", nSamples);
    f << buf;
    f << "  \"all_candidates\": [\n";
    for (size_t i = 0; i < all.size(); ++i) {
        std::snprintf(buf, sizeof(buf),
                      "    {\"method\": \"%s\", \"rpy_order\": \"%s\", "
                      "\"score\": %.4f}%s\n",
                      all[i].method.c_str(), all[i].order.c_str(), all[i].score,
                      (i + 1 < all.size()) ? "," : "");
        f << buf;
    }
    f << "  ]\n";
    f << "}\n";
    return true;
}

// --------------------------------------------------------------------------
// 参数
// --------------------------------------------------------------------------
struct Options {
    std::string images = "images";
    std::string coords;
    std::string config;
    std::string out;
    int minTags = 4;
    double maxRms = 3.0;
    double minDist = 0.10;
    double maxDist = 1.20;
    bool quiet = false;
};

bool parseArgs(int argc, char** argv, Options* opt) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            usage();
            return false;
        } else if (a == "--quiet") {
            opt->quiet = true;
        } else if (a == "--images" && i + 1 < argc) {
            opt->images = argv[++i];
        } else if (a == "--coords" && i + 1 < argc) {
            opt->coords = argv[++i];
        } else if (a == "--config" && i + 1 < argc) {
            opt->config = argv[++i];
        } else if (a == "--out" && i + 1 < argc) {
            opt->out = argv[++i];
        } else if (a == "--min-tags" && i + 1 < argc) {
            opt->minTags = std::atoi(argv[++i]);
        } else if (a == "--max-rms" && i + 1 < argc) {
            opt->maxRms = std::atof(argv[++i]);
        } else if (a == "--min-dist" && i + 1 < argc) {
            opt->minDist = std::atof(argv[++i]);
        } else if (a == "--max-dist" && i + 1 < argc) {
            opt->maxDist = std::atof(argv[++i]);
        } else if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "未知选项: %s（-h 看用法）\n", a.c_str());
            return false;
        } else {
            opt->images = a;             // 允许直接跟一个目录
        }
    }
    return true;
}

}  // namespace

// --------------------------------------------------------------------------
int main(int argc, char** argv) {
    Options opt;
    if (!parseArgs(argc, argv, &opt)) return 1;

    if (opt.coords.empty()) opt.coords = opt.images + "/coords.json";
    if (opt.out.empty()) opt.out = dirName(opt.coords) + "/../handeye_result.json";

    // 1) 读配置
    const std::string cfgPath = resolveConfigPath(opt.config, argv[0]);
    bool cfgOk = false;
    const ah::Config cfg = ah::loadConfig(cfgPath, &cfgOk);
    if (!cfgOk) {
        std::fprintf(stderr, "[错误] 读不到配置 %s\n", cfgPath.c_str());
        return 1;
    }
    if (!cfg.cam.valid()) {
        std::fprintf(stderr, "[错误] 内参无效（fx=%.1f fy=%.1f），检查 %s\n",
                     cfg.cam.fx, cfg.cam.fy, cfgPath.c_str());
        return 1;
    }
    if (!opt.quiet) {
        std::printf("[配置] %s\n", cfgPath.c_str());
        ah::printConfig(cfg);
    }

    // 2) 读位姿与图片列表
    std::vector<Coord> coords;
    std::string err;
    if (!loadCoords(opt.coords, &coords, &err)) {
        std::fprintf(stderr, "[错误] 读 coords 失败：%s\n", err.c_str());
        return 1;
    }
    const std::vector<std::string> files = listImagesInDir(opt.images);
    if (files.empty()) {
        std::fprintf(stderr, "[错误] %s 里没有图片\n", opt.images.c_str());
        return 1;
    }
    if (files.size() != coords.size()) {
        std::fprintf(stderr,
                     "[错误] 图片数 %zu 与 coords.json 条数 %zu 不一致。\n"
                     "       两者必须一一对应（文件名顺序 = coords 顺序）。\n"
                     "       若中途删过图，请清空 images/ 后重新采集。\n",
                     files.size(), coords.size());
        return 1;
    }

    // 3) 逐张检测 + 位姿 + 质检
    AprilTags::TagDetector detector(AprilTags::tagCodes36h11,
                                    static_cast<size_t>(cfg.board.blackBorder));

    std::vector<Coord> usedCoords;
    std::vector<cv::Matx44d> camBoard;

    for (size_t i = 0; i < files.size(); ++i) {
        cv::Mat bgr = cv::imread(files[i], cv::IMREAD_COLOR);
        if (bgr.empty()) {
            if (!opt.quiet) std::printf("[%03zu] 读图失败，跳过\n", i);
            continue;
        }
        cv::Mat gray;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

        const std::vector<ah::TagObs> tags =
            ah::detectTags(detector, gray, 2);
        const ah::PoseResult pose =
            ah::solveBoardPose(tags, cfg, opt.minTags, opt.maxRms);

        bool ok = pose.ok;
        const char* why = "";
        if (!ok) {
            why = pose.note.empty() ? "质检不通过" : pose.note.c_str();
        } else if (pose.range < opt.minDist || pose.range > opt.maxDist) {
            ok = false;
            why = "距离不在范围内";
        }

        if (!opt.quiet) {
            if (ok) {
                std::printf("[%03zu] %s  tags %d/%d  rms %.2fpx  max %.2f  "
                            "dist %.3fm  tilt %.1f deg  OK\n",
                            i, files[i].c_str(), pose.tagCount,
                            cfg.board.tagCount(), pose.rms, pose.maxErr,
                            pose.range, pose.tiltDeg);
            } else {
                std::printf("[%03zu] %s  tags %d/%d  rms %.2fpx  FAIL  %s\n",
                            i, files[i].c_str(), pose.tagCount,
                            cfg.board.tagCount(), pose.rms, why);
            }
        }

        if (!ok) continue;
        usedCoords.push_back(coords[i]);
        camBoard.push_back(pose.T);
    }

    const size_t nValid = camBoard.size();
    if (!opt.quiet) {
        std::printf("\n有效样本 %zu / %zu\n", nValid, files.size());
    }
    if (nValid < 3) {
        std::fprintf(stderr,
                     "[错误] 有效样本只有 %zu 组，至少需要 3 组才能解手眼。\n",
                     nValid);
        return 2;
    }

    // 4) 5 算法 x 2 种 RPY 约定
    std::vector<Candidate> candidates;
    solveForOrder(RpyOrder::ZYX, "ZYX", usedCoords, camBoard, &candidates);
    solveForOrder(RpyOrder::XYZ, "XYZ", usedCoords, camBoard, &candidates);

    if (candidates.empty()) {
        std::fprintf(stderr,
                     "[错误] 所有算法都失败：样本姿态可能退化（几乎无旋转变化）\n");
        return 2;
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const Candidate& a, const Candidate& b) {
                  return a.score < b.score;
              });

    // 5) 输出
    std::printf("\n%-12s %-8s %s\n", "方法", "RPY约定", "离散度(mm)");
    std::printf("--------------------------------------------\n");
    for (size_t i = 0; i < candidates.size(); ++i) {
        const Candidate& c = candidates[i];
        std::printf("%-12s %-8s %.3f%s\n", c.method.c_str(), c.order.c_str(),
                    c.score, (i == 0 ? "  <- 最优" : ""));
    }

    const Candidate& best = candidates.front();
    const cv::Vec3d tmm =
        cv::Vec3d(best.T_ee_cam(0, 3), best.T_ee_cam(1, 3),
                  best.T_ee_cam(2, 3)) * 1000.0;
    const cv::Vec3d eul = eulerDeg(best.T_ee_cam);
    const double tnorm = std::sqrt(tmm[0] * tmm[0] + tmm[1] * tmm[1] +
                                   tmm[2] * tmm[2]);

    std::printf("\n最优解: %s / %s\n", best.method.c_str(), best.order.c_str());
    std::printf("T_ee_cam 平移 (mm): [%.2f, %.2f, %.2f]   |t| = %.1f mm\n",
                tmm[0], tmm[1], tmm[2], tnorm);
    std::printf("T_ee_cam 欧拉角 (度): [%.2f, %.2f, %.2f]\n",
                eul[0], eul[1], eul[2]);
    std::printf("标定板位置离散度 (mm): [%.3f, %.3f, %.3f]  范数 %.3f mm\n",
                best.stdmm[0], best.stdmm[1], best.stdmm[2], best.score);

    if (tnorm < 10.0) {
        std::printf("\n[警告] 平移只有 %.1f mm，相机不可能装在法兰中心，"
                    "大概率坐标系或数据有问题\n", tnorm);
    } else if (tnorm > 300.0) {
        std::printf("\n[警告] 平移达 %.1f mm，超出末端结构尺寸，"
                    "大概率是 RPY 约定或数据有问题\n", tnorm);
    } else {
        std::printf("\n[OK] 平移量 %.1f mm 在合理范围\n", tnorm);
    }
    if (best.score > 15.0) {
        std::printf("[警告] 板位置离散度 %.1f mm 偏大：姿态多样性不足或"
                    "采集数据有问题，结果不可信\n", best.score);
    }

    std::string werr;
    if (!writeResultJson(opt.out, best, candidates, nValid, &werr)) {
        std::fprintf(stderr, "[错误] %s\n", werr.c_str());
        return 1;
    }
    std::printf("\n结果已保存: %s\n", opt.out.c_str());
    return 0;
}
