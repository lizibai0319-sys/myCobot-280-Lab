/**
 * @file detect.cpp
 * @brief AprilGrid 检测工具（阶段 1）：图 -> tag 列表 -> JSON
 *
 * 作用：
 *   用 kalibr 同款的 ethz_apriltag2 检测器，对一张图或整个目录做 tag 检测，
 *   输出每个 tag 的 id、中心像素、四角像素、hamming 距离，
 *   人类可读摘要或单行 JSON 两种格式，供 Python 采集脚本直接调。
 *
 * 与 Python 版的关系：
 *   Python 那边（07_手眼标定/capture_handeye/handeye_capture.py）继续负责机械臂串口、
 *   键盘点动和预览窗口；它每拍一张就调一次本程序拿检测结果。
 *   检测算法因此与 kalibr 完全一致，且不依赖任何 pip 包。
 *
 * 用法：
 *   detect <图片或目录> [更多输入...] [选项]
 *
 * 选项：
 *   --json              每张图输出一行 JSON（给上层脚本解析）
 *   --annotate <路径>   把检测结果画到图上保存（单图时用；多图自动加序号）
 *   --max-hamming N     只保留 hamming 距离 <= N 的检测，默认 2
 *   --config <路径>     配置文件，默认 <程序目录>/../config/camera_board.ini
 *   --quiet             不打印人类可读摘要
 *
 * 退出码：
 *   0 全部成功；1 参数错误；2 有图片读不出来
 */
#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <dirent.h>
#include <sys/stat.h>

#include <opencv2/opencv.hpp>

#include "apriltags/TagFamily.h"
#include "apriltags/Tag36h11.h"
#include "apriltags/TagDetector.h"

#include "board.h"

namespace {

// --------------------------------------------------------------------------
// 数据结构
// --------------------------------------------------------------------------

/** 一个 tag 的观测结果（像素坐标） */
struct TagObs {
    int id = -1;
    int hamming = 0;
    cv::Point2f center;
    std::array<cv::Point2f, 4> corners;
    float perimeter = 0.0f;
    bool inBoard = false;   // id 是否落在 0..cols*rows-1
};

/** 一张图的检测结果 */
struct FrameResult {
    std::string file;
    int width = 0;
    int height = 0;
    std::vector<TagObs> tags;
    cv::Rect2f bbox;        // 所有 tag 角点的包围盒
    double ms = 0.0;        // 检测耗时
    int maxHamming = 0;
    int invalidCount = 0;
};

/** 命令行选项 */
struct Options {
    bool json = false;
    bool quiet = false;
    int maxHamming = 2;
    std::string annotate;
    std::string config;
};

// --------------------------------------------------------------------------
// 小工具
// --------------------------------------------------------------------------

void usage() {
    std::printf(
        "用法: detect <图片或目录> [更多输入...] [选项]\n"
        "\n"
        "选项:\n"
        "  --json              每张图输出一行 JSON\n"
        "  --annotate <路径>   保存标注图（多图时自动加序号）\n"
        "  --max-hamming N     只保留 hamming <= N 的检测，默认 2\n"
        "  --config <路径>     默认 <程序目录>/../config/camera_board.ini\n"
        "  --quiet             不打印摘要\n"
        "\n"
        "示例:\n"
        "  detect 000.jpg\n"
        "  detect --json 07_手眼标定/capture_handeye/images\n"
        "  detect --annotate out.png 000.jpg\n");
}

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

/** 列目录下所有图片，按文件名排序（保证 000 001 顺序稳定） */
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

    std::sort(out.begin(), out.end());
    return out;
}

// --------------------------------------------------------------------------
// 检测
// --------------------------------------------------------------------------

/**
 * 对一帧灰度图做 tag 检测。
 *
 * 输入:
 *   detector   : kalibr 同款检测器
 *   gray       : CV_8UC1 灰度图
 *   board      : 板参数，用于标记 id 是否越界
 *   maxHamming : hamming 距离上限，越大越容易误检
 * 输出:
 *   tag 列表（extractTags 已内部过滤掉解不出码的四边形）
 */
std::vector<TagObs> detectTags(AprilTags::TagDetector& detector,
                               const cv::Mat& gray,
                               const ah::BoardConfig& board,
                               int maxHamming) {
    const std::vector<AprilTags::TagDetection> raw = detector.extractTags(gray);

    std::vector<TagObs> out;
    out.reserve(raw.size());

    for (const AprilTags::TagDetection& d : raw) {
        if (!d.good) continue;
        if (d.hammingDistance > maxHamming) continue;

        TagObs o;
        o.id = d.id;
        o.hamming = d.hammingDistance;
        o.center = cv::Point2f(d.cxy.first, d.cxy.second);
        for (int i = 0; i < 4; ++i) {
            o.corners[i] = cv::Point2f(d.p[i].first, d.p[i].second);
        }
        o.perimeter = d.observedPerimeter;
        o.inBoard = board.validId(d.id);
        out.push_back(o);
    }

    // 按 id 排序，输出稳定，便于和 Python 侧对比
    std::sort(out.begin(), out.end(),
              [](const TagObs& a, const TagObs& b) { return a.id < b.id; });
    return out;
}

/** 由所有角点算包围盒（没检测到时返回空矩形） */
cv::Rect2f computeBBox(const std::vector<TagObs>& tags) {
    if (tags.empty()) return cv::Rect2f();

    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    for (const TagObs& t : tags) {
        for (const cv::Point2f& p : t.corners) {
            x0 = std::min(x0, p.x);
            y0 = std::min(y0, p.y);
            x1 = std::max(x1, p.x);
            y1 = std::max(y1, p.y);
        }
    }
    return cv::Rect2f(x0, y0, x1 - x0, y1 - y0);
}

// --------------------------------------------------------------------------
// 输出
// --------------------------------------------------------------------------

/** 单行 JSON，字段固定，方便 Python json.loads */
void printJson(const FrameResult& r) {
    std::printf("{\"file\":\"%s\",\"w\":%d,\"h\":%d,\"n\":%d,\"invalid\":%d,"
                "\"bbox\":[%.2f,%.2f,%.2f,%.2f],\"ms\":%.2f,\"tags\":[",
                r.file.c_str(), r.width, r.height,
                static_cast<int>(r.tags.size()), r.invalidCount,
                r.bbox.x, r.bbox.y, r.bbox.width, r.bbox.height, r.ms);

    for (size_t i = 0; i < r.tags.size(); ++i) {
        const TagObs& t = r.tags[i];
        std::printf("%s{\"id\":%d,\"cx\":%.2f,\"cy\":%.2f,\"h\":%d,"
                    "\"perim\":%.1f,\"inboard\":%s,\"p\":[",
                    (i == 0 ? "" : ","), t.id, t.center.x, t.center.y,
                    t.hamming, t.perimeter,
                    (t.inBoard ? "true" : "false"));
        for (int k = 0; k < 4; ++k) {
            std::printf("%s[%.2f,%.2f]", (k == 0 ? "" : ","),
                        t.corners[k].x, t.corners[k].y);
        }
        std::printf("]}");
    }
    std::printf("]}\n");
}

/** 人类可读摘要 */
void printHuman(const FrameResult& r, const ah::BoardConfig& board) {
    const int total = board.tagCount();
    std::printf("[%s] %dx%d  tags %d/%d  bbox %.0fx%.0f px  maxh %d",
                r.file.c_str(), r.width, r.height,
                static_cast<int>(r.tags.size()), total,
                r.bbox.width, r.bbox.height, r.maxHamming);

    if (r.invalidCount > 0) {
        std::printf("  越界 id %d 个（板只有 %d 个 tag，检查字典/编号）",
                    r.invalidCount, total);
    }
    std::printf("  %.1f ms\n", r.ms);
}

/** 在彩色图上画框、写 id、标中心 */
void drawAnnotated(cv::Mat& bgr, const FrameResult& r) {
    for (const TagObs& t : r.tags) {
        const cv::Scalar color = t.inBoard ? cv::Scalar(0, 255, 0)
                                           : cv::Scalar(0, 0, 255);
        for (int k = 0; k < 4; ++k) {
            cv::line(bgr, t.corners[k], t.corners[(k + 1) % 4], color, 2);
        }
        // 中心十字
        cv::line(bgr, cv::Point2f(t.center.x - 4, t.center.y),
                 cv::Point2f(t.center.x + 4, t.center.y), color, 1);
        cv::line(bgr, cv::Point2f(t.center.x, t.center.y - 4),
                 cv::Point2f(t.center.x, t.center.y + 4), color, 1);

        char label[16];
        std::snprintf(label, sizeof(label), "%d", t.id);
        cv::putText(bgr, label, cv::Point2f(t.center.x - 8, t.center.y - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, cv::Scalar(0, 0, 0), 3);
        cv::putText(bgr, label, cv::Point2f(t.center.x - 8, t.center.y - 10),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, color, 1);
    }
}

/** 多图时给标注路径加序号：out.png -> out_001.png */
std::string indexedPath(const std::string& path, size_t idx, size_t count) {
    if (count <= 1) return path;
    const size_t dot = path.find_last_of('.');
    const std::string stem = (dot == std::string::npos) ? path : path.substr(0, dot);
    const std::string ext = (dot == std::string::npos) ? "" : path.substr(dot);
    char buf[16];
    std::snprintf(buf, sizeof(buf), "_%03zu", idx);
    return stem + buf + ext;
}

// --------------------------------------------------------------------------
// 参数解析
// --------------------------------------------------------------------------

/**
 * 解析命令行。未知选项直接报错退出，避免拼错时静默忽略。
 *
 * @return 是否继续执行
 */
bool parseArgs(int argc, char** argv, Options* opt,
               std::vector<std::string>* inputs) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];

        if (a == "-h" || a == "--help") {
            usage();
            return false;
        } else if (a == "--json") {
            opt->json = true;
        } else if (a == "--quiet") {
            opt->quiet = true;
        } else if (a == "--max-hamming" && i + 1 < argc) {
            opt->maxHamming = std::atoi(argv[++i]);
        } else if (a == "--annotate" && i + 1 < argc) {
            opt->annotate = argv[++i];
        } else if (a == "--config" && i + 1 < argc) {
            opt->config = argv[++i];
        } else if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "未知选项: %s（-h 看用法）\n", a.c_str());
            return false;
        } else {
            inputs->push_back(a);
        }
    }
    return true;
}

/**
 * 找配置文件：优先命令行，其次 程序目录/../config，最后 当前目录/config。
 */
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

/**
 * 处理单张图：读图 -> 检测 -> 输出 / 标注。
 *
 * @return 检出的 tag 个数；失败返回 -1
 */
int processOne(const std::string& path, AprilTags::TagDetector& detector,
               const ah::Config& cfg, const Options& opt,
               cv::Mat* annotateOut) {
    cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
    if (bgr.empty()) {
        std::fprintf(stderr, "读图失败: %s\n", path.c_str());
        return -1;
    }

    cv::Mat gray;
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

    const int64_t t0 = cv::getTickCount();
    FrameResult r;
    r.file = path;
    r.width = bgr.cols;
    r.height = bgr.rows;
    r.tags = detectTags(detector, gray, cfg.board, opt.maxHamming);
    r.ms = (cv::getTickCount() - t0) * 1000.0 / cv::getTickFrequency();
    r.bbox = computeBBox(r.tags);

    for (const TagObs& t : r.tags) {
        r.maxHamming = std::max(r.maxHamming, t.hamming);
        if (!t.inBoard) ++r.invalidCount;
    }

    if (!opt.quiet) {
        if (opt.json) {
            printJson(r);
        } else {
            printHuman(r, cfg.board);
        }
    }

    if (annotateOut != nullptr) {
        cv::Mat canvas = bgr.clone();
        drawAnnotated(canvas, r);
        *annotateOut = canvas;
    }
    return static_cast<int>(r.tags.size());
}

}  // namespace

// --------------------------------------------------------------------------
// main
// --------------------------------------------------------------------------

int main(int argc, char** argv) {
    Options opt;
    std::vector<std::string> inputs;

    if (!parseArgs(argc, argv, &opt, &inputs)) return 1;
    if (inputs.empty()) {
        usage();
        return 1;
    }

    // 配置
    const std::string cfgPath = resolveConfigPath(opt.config, argv[0]);
    bool cfgOk = false;
    const ah::Config cfg = ah::loadConfig(cfgPath, &cfgOk);
    if (!cfgOk) {
        std::fprintf(stderr,
                     "[警告] 读不到配置 %s，用的是内置默认值，内参可能全 0\n",
                     cfgPath.c_str());
    } else if (!opt.quiet && !opt.json) {
        std::printf("[配置] %s\n", cfgPath.c_str());
        ah::printConfig(cfg);
    }
    if (!cfg.cam.valid() && !opt.quiet && !opt.json) {
        std::printf("[提示] 内参为 0：检测阶段不受影响，但后续位姿解算会失败\n");
    }

    // 检测器：编码族与黑边宽度都和 kalibr 一致
    AprilTags::TagDetector detector(AprilTags::tagCodes36h11,
                                    static_cast<size_t>(cfg.board.blackBorder));

    // 展开输入（目录 -> 图片列表）
    std::vector<std::string> files;
    for (const std::string& in : inputs) {
        if (isDirectory(in)) {
            const std::vector<std::string> got = listImagesInDir(in);
            if (got.empty()) {
                std::fprintf(stderr, "目录里没有图片: %s\n", in.c_str());
            }
            files.insert(files.end(), got.begin(), got.end());
        } else if (fileExists(in)) {
            files.push_back(in);
        } else {
            std::fprintf(stderr, "路径不存在: %s\n", in.c_str());
        }
    }
    if (files.empty()) {
        std::fprintf(stderr, "没有可处理的图片\n");
        return 1;
    }

    int badFiles = 0;
    int totalTags = 0;

    for (size_t i = 0; i < files.size(); ++i) {
        cv::Mat annotated;
        cv::Mat* out = opt.annotate.empty() ? nullptr : &annotated;

        const int nTag = processOne(files[i], detector, cfg, opt, out);
        if (nTag < 0) {
            ++badFiles;
            continue;
        }
        totalTags += nTag;
        if (out != nullptr && !annotated.empty()) {
            const std::string dst = indexedPath(opt.annotate, i, files.size());
            if (!cv::imwrite(dst, annotated)) {
                std::fprintf(stderr, "写标注图失败: %s\n", dst.c_str());
            } else if (!opt.quiet) {
                std::printf("        标注图 -> %s\n", dst.c_str());
            }
        }
    }

    if (!opt.quiet && !opt.json && files.size() > 1) {
        std::printf("---- 共 %zu 张，失败 %d 张，累计检出 %d 个 tag ----\n",
                    files.size(), badFiles, totalTags);
    }

    return badFiles == 0 ? 0 : 2;
}
