/**
 * @file pose.h
 * @brief 阶段 2：由一帧里的所有 tag 角点解出板位姿 T_cam_board
 *
 * 与阶段 1（detect）的分工：
 *   detect  只回答"看到了哪些 tag、角点在哪"（像素级，不涉及内参）
 *   pose    把角点 + 板几何 + 内参一起丢进 solvePnP，得到板坐标系到相机坐标系的变换
 *
 * 输出约定（非常重要，阶段 4 直接用）：
 *   T_cam_board 把板坐标系下的点变到相机坐标系：
 *       P_cam = T_cam_board * P_board
 *   这正是 cv::calibrateHandEye 需要的 R_target2cam / t_target2cam。
 *
 * 板坐标系定义见 board.h：原点 = 0 号 tag 左上角，x 向右(列)，y 向下(行)，z 垂直板面向外。
 */
#ifndef AH_POSE_H
#define AH_POSE_H

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "board.h"

namespace AprilTags {
class TagDetector;   // 定义在 ethz_apriltag2（thirdparty/）
}

namespace ah {

/** 一个 tag 的 4 个角点观测（像素坐标，顺序与 BoardConfig::corners 一致） */
struct TagObs {
    int id = -1;
    int hamming = 0;
    std::array<cv::Point2f, 4> p;
    cv::Point2f center;
};

/**
 * 用 kalibr 同款的 ethz_apriltag2 检测一帧灰度图，并做与 kalibr 一致的亚像素细化。
 *
 * 处理流程 = kalibr GridCalibrationTargetAprilgrid::computeObservation 的前半段：
 *   1) detector.extractTags(gray)
 *   2) 丢掉 good==false / hamming > maxHamming 的检测
 *   3) cornerSubPix(窗口 2x2, 30 次迭代, 0.1 px) 把所有角点细化到亚像素
 *   4) 按 id 排序返回（顺序稳定，便于输出对比）
 *
 * @param detector   AprilTags::TagDetector（tagCodes36h11 + blackBorder）
 * @param gray       灰度图 CV_8UC1
 * @param maxHamming hamming 距离上限，默认 2
 * @return tag 列表；没检出时为空
 */
std::vector<TagObs> detectTags(AprilTags::TagDetector& detector,
                               const cv::Mat& gray,
                               int maxHamming = 2);

/** 板位姿解算结果：T_cam_board（板 -> 相机） */
struct PoseResult {
    bool ok = false;
    int tagCount = 0;      // 参与解算的 tag 数
    int pointCount = 0;    // 参与解算的角点数 = tagCount * 4
    double rms = 0.0;      // 重投影 RMS [px]
    double maxErr = 0.0;   // 最大单点重投影误差 [px]
    double range = 0.0;    // 板原点（0 号 tag 左上角）到相机距离 [m]
    double tiltDeg = 0.0;  // 板法线与相机光轴夹角 [deg]，0 = 正面平行
    cv::Vec3d rvec = cv::Vec3d(0, 0, 0);
    cv::Vec3d tvec = cv::Vec3d(0, 0, 0);
    cv::Matx44d T = cv::Matx44d::eye();
    std::string note;      // 失败原因 / 诊断信息
};

/**
 * 用一帧的所有 tag 角点解 T_cam_board。
 *
 * 实现：solvePnP(ITERATIVE，平面板用单应初始化) -> solvePnPRefineLM 精化
 *       -> 全点重投影算 RMS / 最大误差。
 *
 * @param tags     阶段 1 的检测结果（越界 id 会被自动忽略）
 * @param cfg      内参 + 板参数
 * @param minTags  最少 tag 数，低于此值判失败，默认 3（=12 个点）
 * @param maxRms   重投影 RMS 上限 [px]，超过则 ok=false，默认 2.0
 */
PoseResult solveBoardPose(const std::vector<TagObs>& tags,
                          const Config& cfg,
                          int minTags = 3,
                          double maxRms = 2.0);

/** 由 rvec/tvec 组装 4x4 齐次矩阵 */
cv::Matx44d makeTransform(const cv::Vec3d& rvec, const cv::Vec3d& tvec);

/** 4x4 拆成 rvec(旋转向量) / tvec */
void splitTransform(const cv::Matx44d& T, cv::Vec3d* rvec, cv::Vec3d* tvec);

/** 从 4x4 取 3x3 旋转部分 */
cv::Matx33d rotationOf(const cv::Matx44d& T);

/** 两个旋转之间的夹角 [deg]，用于比较姿态 */
double rotationAngleDeg(const cv::Matx33d& R1, const cv::Matx33d& R2);

}  // namespace ah

#endif  // AH_POSE_H
