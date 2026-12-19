/**
 * @file board.h
 * @brief 相机内参 + AprilGrid 板几何（板坐标系下的 3D 点）
 *
 * 板坐标系约定与 kalibr 的 GridCalibrationTargetAprilgrid 一致：
 *   原点 = 左上角第一个 tag 的左上角
 *   x 轴向右（沿列方向），y 轴向下（沿行方向），z 轴垂直板面向外
 *   tag 编号 id = row * cols + col（行优先）
 *
 * 单位全部是米。tag_size 填错 k 倍，解出的平移就整体错 k 倍。
 */
#ifndef AH_BOARD_H
#define AH_BOARD_H

#include <array>
#include <string>

#include <opencv2/core.hpp>

namespace ah {

/** 相机内参（pinhole + radtan 4 参数，与 kalibr 输出一致） */
struct CameraIntrinsics {
    double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
    double k1 = 0.0, k2 = 0.0, p1 = 0.0, p2 = 0.0, k3 = 0.0;
    int width = 0, height = 0;

    /** 3x3 内参矩阵 K（CV_64F） */
    cv::Mat K() const;
    /** 5x1 畸变向量 D（CV_64F），顺序 k1 k2 p1 p2 k3 */
    cv::Mat D() const;
    /** 是否已被正确填充（全 0 说明配置没读到） */
    bool valid() const { return fx > 0.0 && fy > 0.0; }
};

/** AprilGrid 标定板的几何参数 */
struct BoardConfig {
    int cols = 6;              // 每行 tag 个数
    int rows = 6;              // 每列 tag 个数
    double tagSize = 0.021;    // 单个 tag 黑框外沿边长 [m]
    double tagSpacing = 0.30;  // 空隙 / tagSize
    int blackBorder = 2;       // tag 黑边宽度（bit），kalibr 默认 2

    /** tag 总数，也是合法 id 的取值范围 [0, tagCount()) */
    int tagCount() const { return cols * rows; }

    /** 相邻 tag 起点的间距 [m]，= tagSize * (1 + tagSpacing) */
    double step() const { return tagSize * (1.0 + tagSpacing); }

    /** id 是否落在板范围内（超出说明字典/编号约定不对） */
    bool validId(int id) const { return id >= 0 && id < tagCount(); }

    /** 整块外沿边长 [m]，含外圈间隙里的黑方块，用于估算画面占比 */
    double outerSize() const {
        return tagSize * (cols + (cols + 1) * tagSpacing);
    }

    /**
     * tag id -> 板坐标系下 4 个角点，顺序 左上 右上 右下 左下。
     * 非法 id 返回全 0。
     */
    std::array<cv::Point3d, 4> corners(int id) const;

    /** tag id -> 板坐标系下的中心点 */
    cv::Point3d center(int id) const;
};

/** 一个完整配置 */
struct Config {
    CameraIntrinsics cam;
    BoardConfig board;
};

/**
 * 读 key = value 文本配置。
 * 文件不存在、或某个 key 缺失时保留结构体里的默认值，不抛异常，
 * 但会通过返回值告诉调用方是否真的读到了文件。
 *
 * @param path 配置文件路径
 * @param ok   输出，文件是否成功打开
 * @return 配置
 */
Config loadConfig(const std::string& path, bool* ok = nullptr);

/** 把配置打印到 stdout，用于确认读到的数值 */
void printConfig(const Config& cfg);

}  // namespace ah

#endif  // AH_BOARD_H
