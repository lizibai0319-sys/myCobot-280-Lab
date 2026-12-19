/**
 * @file pose.cpp
 * @brief pose.h 的实现：PnP 求板位姿 + 重投影质量评估
 */
#include "pose.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "apriltags/TagDetection.h"
#include "apriltags/TagDetector.h"

namespace ah {
namespace {
constexpr double kRad2Deg = 57.29577951308232;
}  // namespace

// --------------------------------------------------------------------------
// 检测（kalibr 同款检测器 + 亚像素细化）
// --------------------------------------------------------------------------

std::vector<TagObs> detectTags(AprilTags::TagDetector& detector,
                               const cv::Mat& gray, int maxHamming) {
    const std::vector<AprilTags::TagDetection> raw = detector.extractTags(gray);

    std::vector<TagObs> out;
    out.reserve(raw.size());

    for (const AprilTags::TagDetection& d : raw) {
        if (!d.good) continue;
        if (d.hammingDistance > maxHamming) continue;

        TagObs o;
        o.id = d.id;
        o.hamming = d.hammingDistance;
        for (int k = 0; k < 4; ++k) {
            o.p[k] = cv::Point2f(d.p[k].first, d.p[k].second);
        }
        o.center = cv::Point2f(d.cxy.first, d.cxy.second);
        out.push_back(o);
    }

    std::sort(out.begin(), out.end(),
              [](const TagObs& a, const TagObs& b) { return a.id < b.id; });

    // 亚像素细化：与 kalibr GridCalibrationTargetAprilgrid::computeObservation
    // 里的 cornerSubPix(Size(2,2), 30 次迭代, 0.1 px) 完全一致。
    // 不做这一步角点只有 ~0.5px 精度，PnP 的 RMS 会虚高、位姿有轻微抖动。
    // 只在角点确实落在画幅内时做（border 上的点 cornerSubPix 会失败/发散）。
    if (!out.empty() && !gray.empty()) {
        const int n = static_cast<int>(out.size()) * 4;
        cv::Mat pts(n, 1, CV_32FC2);
        bool allInside = true;
        for (size_t i = 0; i < out.size(); ++i) {
            for (int k = 0; k < 4; ++k) {
                const cv::Point2f& q = out[i].p[k];
                pts.at<cv::Point2f>(static_cast<int>(i) * 4 + k, 0) = q;
                if (q.x < 3.0f || q.y < 3.0f ||
                    q.x > static_cast<float>(gray.cols) - 4.0f ||
                    q.y > static_cast<float>(gray.rows) - 4.0f) {
                    allInside = false;
                }
            }
        }
        if (allInside) {
            cv::cornerSubPix(gray, pts, cv::Size(2, 2), cv::Size(-1, -1),
                             cv::TermCriteria(cv::TermCriteria::EPS +
                                              cv::TermCriteria::MAX_ITER,
                                              30, 0.1));
            for (size_t i = 0; i < out.size(); ++i) {
                for (int k = 0; k < 4; ++k) {
                    out[i].p[k] =
                        pts.at<cv::Point2f>(static_cast<int>(i) * 4 + k, 0);
                }
            }
        }
    }

    return out;
}

// --------------------------------------------------------------------------
// 矩阵小工具
// --------------------------------------------------------------------------

cv::Matx44d makeTransform(const cv::Vec3d& rvec, const cv::Vec3d& tvec) {
    // 注意：Rodrigues 的输出必须是真实的 cv::Mat。
    // 若写成 cv::Rodrigues(cv::Mat(rvec), cv::Mat(R))，第二个参数是临时对象，
    // 结果会写进临时 buffer，R 根本不会变（很隐蔽的坑）。
    cv::Mat Rm;
    cv::Rodrigues(cv::Mat(rvec), Rm);

    cv::Matx44d T = cv::Matx44d::eye();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) T(i, j) = Rm.at<double>(i, j);
        T(i, 3) = tvec[i];
    }
    return T;
}

void splitTransform(const cv::Matx44d& T, cv::Vec3d* rvec, cv::Vec3d* tvec) {
    const cv::Matx33d R = rotationOf(T);
    cv::Mat rv;
    cv::Rodrigues(cv::Mat(R), rv);   // 输入用临时 Mat 没问题（会被拷贝），输出必须落到 rv
    if (rvec != nullptr) {
        *rvec = cv::Vec3d(rv.at<double>(0, 0), rv.at<double>(1, 0), rv.at<double>(2, 0));
    }
    if (tvec != nullptr) {
        *tvec = cv::Vec3d(T(0, 3), T(1, 3), T(2, 3));
    }
}

cv::Matx33d rotationOf(const cv::Matx44d& T) {
    cv::Matx33d R;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) R(i, j) = T(i, j);
    }
    return R;
}

double rotationAngleDeg(const cv::Matx33d& R1, const cv::Matx33d& R2) {
    // trace(R1^T R2) = 1 + 2cos(theta)
    const cv::Matx33d D = R1.t() * R2;
    double c = (D(0, 0) + D(1, 1) + D(2, 2) - 1.0) * 0.5;
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return std::acos(c) * kRad2Deg;
}

// --------------------------------------------------------------------------
// 板位姿
// --------------------------------------------------------------------------

PoseResult solveBoardPose(const std::vector<TagObs>& tags, const Config& cfg,
                          int minTags, double maxRms) {
    PoseResult r;

    if (!cfg.cam.valid()) {
        r.note = "内参未配置（fx/fy 为 0）";
        return r;
    }

    // 1) 拼 3D-2D 对应点
    std::vector<cv::Point3f> objectPts;
    std::vector<cv::Point2f> imagePts;
    objectPts.reserve(tags.size() * 4);
    imagePts.reserve(tags.size() * 4);

    for (const TagObs& t : tags) {
        if (!cfg.board.validId(t.id)) continue;  // 越界 id 说明编号约定不对，丢掉
        const std::array<cv::Point3d, 4> c = cfg.board.corners(t.id);
        for (int k = 0; k < 4; ++k) {
            objectPts.push_back(cv::Point3f(static_cast<float>(c[k].x),
                                            static_cast<float>(c[k].y),
                                            static_cast<float>(c[k].z)));
            imagePts.push_back(t.p[k]);
        }
    }

    r.tagCount = static_cast<int>(objectPts.size() / 4);
    r.pointCount = static_cast<int>(objectPts.size());

    if (r.tagCount < minTags) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "有效 tag 只有 %d 个（要求 >= %d）",
                      r.tagCount, minTags);
        r.note = buf;
        return r;
    }

    // 2) 初解。平面板：ITERATIVE 内部会先用单应矩阵初始化，适合共面点
    const cv::Mat K = cfg.cam.K();
    const cv::Mat D = cfg.cam.D();

    cv::Mat rvec, tvec;
    const bool okPnp = cv::solvePnP(objectPts, imagePts, K, D, rvec, tvec,
                                    false, cv::SOLVEPNP_ITERATIVE);
    if (!okPnp) {
        r.note = "solvePnP 失败";
        return r;
    }

    // 3) LM 精化到亚像素。失败就退回初解，后面的 RMS 会把问题暴露出来
    try {
        cv::solvePnPRefineLM(objectPts, imagePts, K, D, rvec, tvec);
    } catch (const cv::Exception& e) {
        r.note = std::string("LM 精化失败，用初解: ") + e.what();
    }

    r.rvec = cv::Vec3d(rvec.at<double>(0, 0), rvec.at<double>(1, 0), rvec.at<double>(2, 0));
    r.tvec = cv::Vec3d(tvec.at<double>(0, 0), tvec.at<double>(1, 0), tvec.at<double>(2, 0));
    r.T = makeTransform(r.rvec, r.tvec);
    r.range = cv::norm(r.tvec);

    // 4) 重投影误差
    std::vector<cv::Point2f> proj;
    cv::projectPoints(objectPts, rvec, tvec, K, D, proj);

    double sum2 = 0.0, maxErr = 0.0;
    const size_t n = proj.size();
    for (size_t i = 0; i < n; ++i) {
        const double dx = static_cast<double>(proj[i].x) - imagePts[i].x;
        const double dy = static_cast<double>(proj[i].y) - imagePts[i].y;
        const double e2 = dx * dx + dy * dy;
        sum2 += e2;
        const double e = std::sqrt(e2);
        if (e > maxErr) maxErr = e;
    }
    r.rms = (n > 0) ? std::sqrt(sum2 / static_cast<double>(n)) : 0.0;
    r.maxErr = maxErr;

    // 5) 板法线与光轴夹角（板正面平行于像面时约 0°）
    const cv::Matx33d R = rotationOf(r.T);
    double nz = R(2, 2);
    if (nz < 0.0) nz = -nz;
    if (nz > 1.0) nz = 1.0;
    r.tiltDeg = std::acos(nz) * kRad2Deg;

    r.ok = (r.rms <= maxRms);
    if (!r.ok && r.note.empty()) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "重投影 RMS %.2f px 超过 %.2f px", r.rms, maxRms);
        r.note = buf;
    }
    return r;
}

}  // namespace ah
