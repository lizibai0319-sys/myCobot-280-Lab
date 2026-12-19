/**
 * @file pose_tool.cpp
 * @brief 阶段 2 命令行工具：图 -> T_cam_board（含重投影质检）
 *
 * 用法：
 *   pose <图片或目录> [...] [选项]
 *
 * 选项：
 *   --json               每张图输出一行 JSON（给上游采集脚本解析）
 *   --annotate <路径>    保存标注图（画角点、id、坐标轴、RMS）
 *   --min-tags N         最少 tag 数，默认 3
 *   --max-rms X          重投影 RMS 上限 [px]，默认 2.0
 *   --max-hamming N      hamming 上限，默认 2
 *   --config <路径>      默认 <程序目录>/../config/camera_board.ini
 *   --quiet              不打印摘要
 *
 * 退出码：0 全部合格；1 参数错误；2 有图不合格
 *
 * JSON 单行格式（字段固定，便于 Python json.loads）：
 *   {"file":"...","ok":true,"n":36,"pts":144,"rms":0.42,"maxerr":1.02,
 *    "range":0.263,"tilt":12.3,"rvec":[..],"tvec":[..],
 *    "T":[16 个数，行主序],
 *    "tags":[{"id":0,"h":0,"cx":..,"cy":..,"p":[[x,y]x4]}, ...],
 *    "note":""}
 *
 *   - n 只统计属于这块板（id 在 0..cols*rows-1）的 tag；range<=0 表示位姿没解出来
 *   - tags 是原始检测列表（含越界 id，Python 端可用来做画幅边框检查）
 */
#include <algorithm>
#include <cctype>
#include <cmath>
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
#include "pose.h"

namespace {

// --------------------------------------------------------------------------
// 目录/文件工具（与 detect.cpp 相同。此处刻意复制一份，
// 避免为了复用去改动已经写好的 detect.cpp）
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
    std::sort(out.begin(), out.end());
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

std::string indexedPath(const std::string& path, size_t idx, size_t count) {
    if (count <= 1) return path;
    const size_t dot = path.find_last_of('.');
    const std::string stem = (dot == std::string::npos) ? path : path.substr(0, dot);
    const std::string ext = (dot == std::string::npos) ? "" : path.substr(dot);
    char buf[24];
    std::snprintf(buf, sizeof(buf), "_%03zu", idx);
    return stem + buf + ext;
}

// --------------------------------------------------------------------------
// 输出
// --------------------------------------------------------------------------
void printJson(const std::string& file, const ah::PoseResult& r,
               const std::vector<ah::TagObs>& tags) {
    std::printf("{\"file\":\"%s\",\"ok\":%s,\"n\":%d,\"pts\":%d,"
                "\"rms\":%.4f,\"maxerr\":%.4f,\"range\":%.4f,\"tilt\":%.2f,"
                "\"rvec\":[%.6f,%.6f,%.6f],\"tvec\":[%.6f,%.6f,%.6f],\"T\":[",
                file.c_str(), (r.ok ? "true" : "false"), r.tagCount, r.pointCount,
                r.rms, r.maxErr, r.range, r.tiltDeg,
                r.rvec[0], r.rvec[1], r.rvec[2],
                r.tvec[0], r.tvec[1], r.tvec[2]);

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            std::printf("%s%.9f", ((i == 0 && j == 0) ? "" : ","), r.T(i, j));
        }
    }
    std::printf("],\"tags\":[");
    for (size_t i = 0; i < tags.size(); ++i) {
        const ah::TagObs& t = tags[i];
        std::printf("%s{\"id\":%d,\"h\":%d,\"cx\":%.2f,\"cy\":%.2f,\"p\":[",
                    (i == 0 ? "" : ","), t.id, t.hamming,
                    t.center.x, t.center.y);
        for (int k = 0; k < 4; ++k) {
            std::printf("%s[%.2f,%.2f]", (k == 0 ? "" : ","),
                        t.p[k].x, t.p[k].y);
        }
        std::printf("]}");
    }
    std::printf("],\"note\":\"%s\"}\n", r.note.c_str());
}

void printHuman(const std::string& file, const ah::PoseResult& r, int totalTags) {
    if (r.ok) {
        std::printf("[%s] tags %d/%d  rms %.2f px  max %.2f  range %.3f m  "
                    "tilt %.1f deg  OK\n",
                    file.c_str(), r.tagCount, totalTags, r.rms, r.maxErr,
                    r.range, r.tiltDeg);
    } else {
        std::printf("[%s] tags %d/%d  rms %.2f px  FAIL  %s\n",
                    file.c_str(), r.tagCount, totalTags, r.rms, r.note.c_str());
    }
}

void drawAnnotated(cv::Mat& bgr, const ah::PoseResult& r,
                   const std::vector<ah::TagObs>& tags, const ah::Config& cfg) {
    for (const ah::TagObs& t : tags) {
        const bool inBoard = cfg.board.validId(t.id);
        const cv::Scalar color = inBoard ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255);
        for (int k = 0; k < 4; ++k) {
            cv::line(bgr, t.p[k], t.p[(k + 1) % 4], color, 1);
        }
        char label[16];
        std::snprintf(label, sizeof(label), "%d", t.id);
        cv::putText(bgr, label, cv::Point2f(t.center.x - 8, t.center.y - 8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 0, 0), 3);
        cv::putText(bgr, label, cv::Point2f(t.center.x - 8, t.center.y - 8),
                    cv::FONT_HERSHEY_SIMPLEX, 0.4, color, 1);
    }

    if (r.ok) {
        cv::Mat rvec(3, 1, CV_64F), tvec(3, 1, CV_64F);
        for (int i = 0; i < 3; ++i) {
            rvec.at<double>(i, 0) = r.rvec[i];
            tvec.at<double>(i, 0) = r.tvec[i];
        }
        // 50mm 的坐标轴，直观看出板朝向
        cv::drawFrameAxes(bgr, cfg.cam.K(), cfg.cam.D(), rvec, tvec, 0.05f, 2);
    }

    char text[160];
    std::snprintf(text, sizeof(text), "tags %d  rms %.2f px  range %.3f m%s%s",
                  r.tagCount, r.rms, r.range,
                  r.ok ? "" : "  FAIL: ", r.note.c_str());
    cv::putText(bgr, text, cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                cv::Scalar(0, 0, 0), 3);
    cv::putText(bgr, text, cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.55,
                r.ok ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 0, 255), 1);
}

// --------------------------------------------------------------------------
// 参数
// --------------------------------------------------------------------------
struct Options {
    bool json = false;
    bool quiet = false;
    int minTags = 3;
    int maxHamming = 2;
    double maxRms = 2.0;
    std::string config;
    std::string annotate;
};

void usage() {
    std::printf(
        "用法: pose <图片或目录> [更多输入...] [选项]\n"
        "\n"
        "输出 T_cam_board（板坐标系 -> 相机坐标系）+ 重投影质检。\n"
        "\n"
        "选项:\n"
        "  --json              每张图输出一行 JSON\n"
        "  --annotate <路径>   保存标注图（多图自动加序号）\n"
        "  --min-tags N        最少 tag 数，默认 3\n"
        "  --max-rms X         重投影 RMS 上限 [px]，默认 2.0\n"
        "  --max-hamming N     hamming 上限，默认 2\n"
        "  --config <路径>     默认 <程序目录>/../config/camera_board.ini\n"
        "  --quiet             不打印摘要\n"
        "\n"
        "示例:\n"
        "  pose 000.jpg\n"
        "  pose --json images/\n"
        "  pose --annotate out.png --min-tags 6 000.jpg\n");
}

bool parseArgs(int argc, char** argv, Options* opt, std::vector<std::string>* inputs) {
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            usage();
            return false;
        } else if (a == "--json") {
            opt->json = true;
        } else if (a == "--quiet") {
            opt->quiet = true;
        } else if (a == "--min-tags" && i + 1 < argc) {
            opt->minTags = std::atoi(argv[++i]);
        } else if (a == "--max-rms" && i + 1 < argc) {
            opt->maxRms = std::atof(argv[++i]);
        } else if (a == "--max-hamming" && i + 1 < argc) {
            opt->maxHamming = std::atoi(argv[++i]);
        } else if (a == "--config" && i + 1 < argc) {
            opt->config = argv[++i];
        } else if (a == "--annotate" && i + 1 < argc) {
            opt->annotate = argv[++i];
        } else if (!a.empty() && a[0] == '-') {
            std::fprintf(stderr, "未知选项: %s（-h 看用法）\n", a.c_str());
            return false;
        } else {
            inputs->push_back(a);
        }
    }
    return true;
}

}  // namespace

// --------------------------------------------------------------------------
int main(int argc, char** argv) {
    Options opt;
    std::vector<std::string> inputs;

    if (!parseArgs(argc, argv, &opt, &inputs)) return 1;
    if (inputs.empty()) {
        usage();
        return 1;
    }

    const std::string cfgPath = resolveConfigPath(opt.config, argv[0]);
    bool cfgOk = false;
    const ah::Config cfg = ah::loadConfig(cfgPath, &cfgOk);
    if (!cfgOk) {
        std::fprintf(stderr, "[警告] 读不到配置 %s，内参为 0 时无法解位姿\n", cfgPath.c_str());
    }
    if (!cfg.cam.valid()) {
        std::fprintf(stderr, "[错误] 内参无效（fx=%.1f fy=%.1f），先检查 %s\n",
                     cfg.cam.fx, cfg.cam.fy, cfgPath.c_str());
        return 1;
    }
    if (!opt.json && !opt.quiet) {
        std::printf("[配置] %s\n", cfgPath.c_str());
        ah::printConfig(cfg);
    }

    AprilTags::TagDetector detector(AprilTags::tagCodes36h11,
                                    static_cast<size_t>(cfg.board.blackBorder));

    // 展开输入
    std::vector<std::string> files;
    for (const std::string& in : inputs) {
        if (isDirectory(in)) {
            const std::vector<std::string> got = listImagesInDir(in);
            if (got.empty()) std::fprintf(stderr, "目录里没有图片: %s\n", in.c_str());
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

    int failed = 0;
    for (size_t i = 0; i < files.size(); ++i) {
        cv::Mat bgr = cv::imread(files[i], cv::IMREAD_COLOR);
        if (bgr.empty()) {
            std::fprintf(stderr, "读图失败: %s\n", files[i].c_str());
            ++failed;
            continue;
        }

        cv::Mat gray;
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);

        const std::vector<ah::TagObs> tags =
            ah::detectTags(detector, gray, opt.maxHamming);
        const ah::PoseResult res =
            ah::solveBoardPose(tags, cfg, opt.minTags, opt.maxRms);
        if (!res.ok) ++failed;

        if (opt.json) {
            printJson(files[i], res, tags);       // 机器读：--json 时始终输出
        } else if (!opt.quiet) {
            printHuman(files[i], res, cfg.board.tagCount());
        }

        if (!opt.annotate.empty()) {
            cv::Mat canvas = bgr.clone();
            drawAnnotated(canvas, res, tags, cfg);
            const std::string dst = indexedPath(opt.annotate, i, files.size());
            if (!cv::imwrite(dst, canvas)) {
                std::fprintf(stderr, "写标注图失败: %s\n", dst.c_str());
            } else if (!opt.quiet && !opt.json) {
                std::printf("        标注图 -> %s\n", dst.c_str());
            }
        }
    }

    if (!opt.quiet && !opt.json && files.size() > 1) {
        std::printf("---- 共 %zu 张，合格 %zu 张，不合格 %d 张 ----\n",
                    files.size(), files.size() - static_cast<size_t>(failed), failed);
    }
    return failed == 0 ? 0 : 2;
}
