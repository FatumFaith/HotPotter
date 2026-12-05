// 深度-彩色对齐测试（硬件 D2C / 软件 D2C）
//
// 关键工程细节（踩过坑）：
//   硬件 D2C 不能用 enableVideoStream(w, h, fps, fmt) 泛泛开流。
//   必须遍历 profile，找到「帧率相同、且 getD2CDepthProfileList 认可」的那一对，
//   再用 enableStream(profile) 精确开启；否则管线会启动成功但一帧都不输出。
//   调用方式对齐官方示例 examples/src/3.advanced.hw_d2c_align。
//
// 为什么分两遍：硬件对齐下管线输出的深度本身就是对齐后的，
// 同一次采集拿不到未对齐参照。所以先关对齐采裸深度，再开对齐采一遍，
// 两遍多帧平均后比较。要求场景静止。
//
// 用法：
//   ./align_test --probe                 # 只探测支持的 profile 与 D2C 能力
//   ./align_test                         # 软件 D2C
//   ./align_test --hw                    # 硬件 D2C
//   ./align_test --hw --frames 60 --out /tmp/align_hw.png

#include <libobsensor/ObSensor.hpp>
#include <libobsensor/hpp/Utils.hpp>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using ProfilePtr = std::shared_ptr<ob::StreamProfile>;

bool validDepth(uint16_t v) { return v != 0 && v != 0xFFFF; }

cv::Mat colorize(const cv::Mat &raw) {
    cv::Mat gray, colored;
    raw.convertTo(gray, CV_8U, -255.0 * 0.1 / 4800.0, 255.0 * 5000.0 / 4800.0);
    cv::applyColorMap(gray, colored, cv::COLORMAP_TURBO);
    cv::Mat invalid = (raw == 0) | (raw == 0xFFFF);
    colored.setTo(cv::Scalar(0, 0, 0), invalid);
    return colored;
}

// 在 profile 列表里挑指定分辨率/帧率的条目，优先指定格式
ProfilePtr pickProfile(std::shared_ptr<ob::StreamProfileList> list, uint32_t w, uint32_t h,
                       uint32_t fps, OBFormat preferred) {
    ProfilePtr fallback;
    for(uint32_t i = 0; i < list->getCount(); ++i) {
        auto video = list->getProfile(i)->as<ob::VideoStreamProfile>();
        if(!video) continue;
        if(video->getWidth() != w || video->getHeight() != h || video->getFps() != fps) continue;
        if(video->getFormat() == preferred) return list->getProfile(i);
        if(!fallback) fallback = list->getProfile(i);
    }
    return fallback;
}

// 官方示例的做法：确认这对 profile 被硬件 D2C 认可
bool supportsHardwareD2C(std::shared_ptr<ob::Pipeline> pipe, ProfilePtr color, ProfilePtr depth) {
    auto supported = pipe->getD2CDepthProfileList(color, ALIGN_D2C_HW_MODE);
    if(!supported || supported->getCount() == 0) return false;
    auto want = depth->as<ob::VideoStreamProfile>();
    for(uint32_t i = 0; i < supported->getCount(); ++i) {
        auto got = supported->getProfile(i)->as<ob::VideoStreamProfile>();
        if(!got || !want) continue;
        if(got->getWidth() == want->getWidth() && got->getHeight() == want->getHeight() &&
           got->getFps() == want->getFps() && got->getFormat() == want->getFormat()) {
            return true;
        }
    }
    return false;
}

struct Pass {
    cv::Mat meanMm;      // CV_32F，多帧平均深度(mm)，0 表示从未有效
    cv::Mat validCount;  // CV_32S
    int frames = 0;
    int framesets = 0;
    int missingColor = 0;
    int missingDepth = 0;
    bool ok = false;
    double scale = 0;      // 该遍实际生效的深度量化单位(mm/计数)
    uint16_t centerRaw = 0;
    std::string note;
};

Pass collectPass(std::shared_ptr<ob::Pipeline> pipe, std::shared_ptr<ob::Config> config,
                 bool hardware, int framesWanted, double &alignCostMs,
                 OBCameraParam &camParam, cv::Mat &colorOut) {
    Pass pass;
    try {
        pipe->start(config);
    } catch(const ob::Error &error) {
        pass.note = std::string("启动失败: ") + error.what();
        return pass;
    }
    camParam = pipe->getCameraParam();

    ob::Align alignFilter(OB_STREAM_COLOR);
    alignFilter.setMatchTargetResolution(true);

    int captured = 0;
    auto lastProgress = Clock::now();
    while(captured < framesWanted) {
        // 必须有超时兜底，否则不支持时会永久挂住
        if(std::chrono::duration<double>(Clock::now() - lastProgress).count() > 10.0) {
            pass.note = pass.framesets == 0
                ? "10 秒内没有收到任何 FrameSet"
                : "收到 FrameSet 但凑不齐深/彩两路";
            break;
        }
        auto raw = pipe->waitForFrameset(1000);
        if(!raw) continue;
        ++pass.framesets;

        auto depthFrame = raw->getDepthFrame();
        auto colorFrame = raw->getColorFrame();
        if(!colorFrame) { ++pass.missingColor; continue; }
        if(!depthFrame) { ++pass.missingDepth; continue; }

        std::shared_ptr<ob::DepthFrame> target = depthFrame;
        if(!hardware) {
            auto t0 = Clock::now();
            auto aligned = alignFilter.process(std::static_pointer_cast<ob::Frame>(raw));
            alignCostMs += std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            if(!aligned) continue;
            auto set = aligned->as<ob::FrameSet>();
            if(!set) continue;
            target = set->getDepthFrame();
            if(!target) continue;
        }

        const int w = static_cast<int>(target->getWidth());
        const int h = static_cast<int>(target->getHeight());
        if(pass.meanMm.empty()) {
            pass.meanMm = cv::Mat::zeros(h, w, CV_32F);
            pass.validCount = cv::Mat::zeros(h, w, CV_32S);
        } else if(pass.meanMm.cols != w || pass.meanMm.rows != h) {
            pass.note = "采集过程中对齐输出分辨率变化，已中止";
            break;
        }

        const double scale = target->getValueScale();
        pass.scale = scale;
        cv::Mat depth(h, w, CV_16UC1, target->getData());
        pass.centerRaw = depth.at<uint16_t>(h / 2, w / 2);
        for(int y = 0; y < h; ++y) {
            const uint16_t *row = depth.ptr<uint16_t>(y);
            float *mean = pass.meanMm.ptr<float>(y);
            int *count = pass.validCount.ptr<int>(y);
            for(int x = 0; x < w; ++x) {
                if(!validDepth(row[x])) continue;
                mean[x] += static_cast<float>(row[x] * scale);
                ++count[x];
            }
        }
        if(colorOut.empty()) {
            std::vector<uint8_t> bytes(colorFrame->getData(),
                                       colorFrame->getData() + colorFrame->getDataSize());
            colorOut = cv::imdecode(bytes, cv::IMREAD_COLOR);
        }
        ++captured;
        lastProgress = Clock::now();
    }
    pipe->stop();

    if(captured == 0) {
        if(pass.note.empty()) pass.note = "没有采到有效帧";
        return pass;
    }
    for(int y = 0; y < pass.meanMm.rows; ++y) {
        float *mean = pass.meanMm.ptr<float>(y);
        int *count = pass.validCount.ptr<int>(y);
        for(int x = 0; x < pass.meanMm.cols; ++x)
            mean[x] = count[x] ? mean[x] / count[x] : 0.0f;
    }
    pass.frames = captured;
    pass.ok = true;
    return pass;
}

struct Bucket {
    std::vector<double> deltas;
    size_t total = 0, missing = 0;
    double mean() const {
        if(deltas.empty()) return 0;
        double s = 0;
        for(double d : deltas) s += d;
        return s / deltas.size();
    }
    double percentile(double p) const {
        if(deltas.empty()) return 0;
        std::vector<double> c = deltas;
        size_t i = static_cast<size_t>(p * (c.size() - 1));
        std::nth_element(c.begin(), c.begin() + i, c.end());
        return c[i];
    }
    double over(double t) const {
        if(deltas.empty()) return 0;
        size_t n = 0;
        for(double d : deltas) if(d > t) ++n;
        return 100.0 * n / deltas.size();
    }
};

const char *kBucketNames[] = {"< 0.5 m", "0.5 ~ 1.5 m", "1.5 ~ 3 m", "> 3 m"};

int bucketOf(double meters) {
    if(meters < 0.5) return 0;
    if(meters < 1.5) return 1;
    if(meters < 3.0) return 2;
    return 3;
}

void describe(const char *title, const Bucket &b) {
    std::cout << "  " << title << "：";
    if(b.total == 0) { std::cout << "无样本\n"; return; }
    std::cout << "像素 " << b.total;
    if(b.missing)
        std::cout << "，按索引查不到裸深度 " << b.missing << " ("
                  << (100.0 * b.missing / b.total) << "%)";
    std::cout << "\n";
    if(b.deltas.empty()) { std::cout << "      (无可比较差值)\n"; return; }
    std::cout << "      误差 mm: 均值 " << static_cast<int>(b.mean())
              << "  中位 " << static_cast<int>(b.percentile(0.5))
              << "  p95 " << static_cast<int>(b.percentile(0.95)) << "\n";
    std::cout << "      >50mm " << b.over(50.0) << "%   >200mm " << b.over(200.0) << "%\n";
}

double validRatio(const Pass &p) {
    int valid = 0;
    for(int y = 0; y < p.meanMm.rows; ++y) {
        const float *m = p.meanMm.ptr<float>(y);
        for(int x = 0; x < p.meanMm.cols; ++x) if(m[x] > 0) ++valid;
    }
    return 100.0 * valid / (p.meanMm.rows * p.meanMm.cols);
}

int probeCapabilities(std::shared_ptr<ob::Pipeline> pipe) {
    auto depthList = pipe->getStreamProfileList(OB_SENSOR_DEPTH);
    auto colorList = pipe->getStreamProfileList(OB_SENSOR_COLOR);
    auto color = pickProfile(colorList, 640, 480, 30, OB_FORMAT_MJPG);
    auto depth = pickProfile(depthList, 640, 480, 30, OB_FORMAT_Y16);
    if(!color || !depth) { std::cout << "找不到 640x480@30 的彩色/深度 profile\n"; return 0; }
    std::cout << "  彩色 640x480@30 fmt=" << static_cast<int>(color->as<ob::VideoStreamProfile>()->getFormat())
              << "\n  深度 640x480@30 fmt=" << static_cast<int>(depth->as<ob::VideoStreamProfile>()->getFormat())
              << "\n";
    std::cout << "  硬件 D2C 是否认可这对 profile: "
              << (supportsHardwareD2C(pipe, color, depth) ? "是" : "否") << "\n";
    return 0;
}

}  // namespace

int main(int argc, char **argv) try {
    bool hardware = false, probeOnly = false;
    int framesWanted = 40;
    std::string outPath;
    for(int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if(arg == "--hw") hardware = true;
        else if(arg == "--probe") probeOnly = true;
        else if(arg == "--frames" && i + 1 < argc) framesWanted = std::atoi(argv[++i]);
        else if(arg == "--out" && i + 1 < argc) outPath = argv[++i];
    }
    if(outPath.empty()) outPath = hardware ? "align_hw.png" : "align_sw.png";

    ob::Context::setLoggerToConsole(OB_LOG_SEVERITY_NONE);
    ob::Context::setLoggerToFile(OB_LOG_SEVERITY_NONE, ".");
    ob::Context ctx;
    auto devices = ctx.queryDeviceList();
    if(!devices->getCount()) { std::cerr << "未发现相机\n"; return 2; }
    auto device = devices->getDevice(0);
    auto info = device->getDeviceInfo();

    auto pipe = std::make_shared<ob::Pipeline>(device);
    // 注意：官方示例在起流前调用了 enableFrameSync()，但在本机实测会导致
    // 一个 FrameSet 都不输出（帧同步在等两路时间戳配对）。这里不开同步，
    // 靠 FrameSet 聚合本身保证同一批帧，对齐效果不受影响。
    // pipe->enableFrameSync();

    std::cout << "=== 相机 ===\n  " << info->getName() << "  SN " << info->getSerialNumber()
              << "  固件 " << info->getFirmwareVersion() << "\n";

    auto colorList = pipe->getStreamProfileList(OB_SENSOR_COLOR);
    auto depthList = pipe->getStreamProfileList(OB_SENSOR_DEPTH);
    auto colorProfile = pickProfile(colorList, 640, 480, 30, OB_FORMAT_MJPG);
    auto depthProfile = pickProfile(depthList, 640, 480, 30, OB_FORMAT_Y16);
    if(!colorProfile || !depthProfile) {
        std::cerr << "找不到 640x480@30 的彩色/深度 profile\n";
        return 3;
    }
    bool hwSupported = supportsHardwareD2C(pipe, colorProfile, depthProfile);

    if(probeOnly) {
        std::cout << "=== 能力探测 ===\n";
        probeCapabilities(pipe);
        return 0;
    }

    std::cout << "=== 对齐方式 ===\n  "
              << (hardware ? "硬件 D2C (ALIGN_D2C_HW_MODE)" : "软件 D2C (ob::Align)") << "\n";
    if(hardware && !hwSupported) {
        std::cout << "  ⚠️ 该 profile 组合不被硬件 D2C 认可，仍尝试启动\n";
    }

    // 两遍用同一对 profile，只改对齐开关，保证可比
    auto naiveConfig = std::make_shared<ob::Config>();
    naiveConfig->enableStream(colorProfile);
    naiveConfig->enableStream(depthProfile);
    naiveConfig->setAlignMode(ALIGN_DISABLE);
    naiveConfig->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION);

    auto alignedConfig = std::make_shared<ob::Config>();
    alignedConfig->enableStream(colorProfile);
    alignedConfig->enableStream(depthProfile);
    alignedConfig->setAlignMode(hardware ? ALIGN_D2C_HW_MODE : ALIGN_DISABLE);
    alignedConfig->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION);

    OBCameraParam camParam{}, camParam2{};
    cv::Mat colorRef, colorAligned;
    double alignCostMs = 0;

    std::cout << "\n第一遍：关闭对齐，采集裸深度 " << framesWanted << " 帧 ...\n";
    Pass naive = collectPass(pipe, naiveConfig, false, framesWanted, alignCostMs, camParam, colorRef);
    std::cout << "  FrameSet " << naive.framesets << "，有效帧 " << naive.frames
              << "，缺彩 " << naive.missingColor << "，缺深 " << naive.missingDepth << "\n";
    if(!naive.ok) { std::cerr << "裸深度采集失败: " << naive.note << "\n"; return 4; }
    std::cout << "  分辨率 " << naive.meanMm.cols << "x" << naive.meanMm.rows
              << "，scale=" << naive.scale << " mm/计数，中心原始值 "
              << naive.centerRaw << " → " << (naive.centerRaw * naive.scale) << " mm\n";

    std::cout << "\n第二遍：开启" << (hardware ? "硬件" : "软件") << "对齐，采集 "
              << framesWanted << " 帧 ...\n";
    Pass aligned = collectPass(pipe, alignedConfig, hardware, framesWanted, alignCostMs,
                               camParam2, colorAligned);
    std::cout << "  FrameSet " << aligned.framesets << "，有效帧 " << aligned.frames
              << "，缺彩 " << aligned.missingColor << "，缺深 " << aligned.missingDepth << "\n";
    if(!aligned.ok) { std::cerr << "对齐深度采集失败: " << aligned.note << "\n"; return 5; }
    std::cout << "  分辨率 " << aligned.meanMm.cols << "x" << aligned.meanMm.rows
              << "，scale=" << aligned.scale << " mm/计数，中心原始值 "
              << aligned.centerRaw << " → " << (aligned.centerRaw * aligned.scale) << " mm\n";

    if(hardware) {
        std::cout << "  硬件对齐开销：管线内完成，无额外滤镜耗时\n";
        if(aligned.meanMm.cols != 640 || aligned.meanMm.rows != 480)
            std::cout << "  ⚠️ 输出分辨率不是 640x480\n";
        else
            std::cout << "  输出分辨率与彩色图一致 (640x480)\n";
    } else {
        std::cout << "  软件对齐开销：" << (alignCostMs / std::max(1, aligned.frames)) << " ms/帧\n";
    }

    // 规格书 4.9 节：深度原点与彩色原点同在左 RGB 光心，基线为 0。
    // 因此两图错位不来自视差，而来自**内参差异**（焦距/主点不同）：
    //   u_c - u_d = (fx_c - fx_d) * X/Z + (cx_c - cx_d)
    {
        const auto &t = camParam.transform.trans;
        const auto &d = camParam.depthIntrinsic;
        const auto &c = camParam.rgbIntrinsic;
        double baseline = std::sqrt(double(t[0]) * t[0] + double(t[1]) * t[1] + double(t[2]) * t[2]);
        std::cout << "\n=== 两相机基线（规格书 4.9：同在左 RGB 光心）===\n"
                  << "  深度→彩色平移 (" << t[0] << ", " << t[1] << ", " << t[2] << ") mm，基线 "
                  << baseline << " mm\n";
        std::cout << "  深度内参 fx=" << d.fx << " cx=" << d.cx << " cy=" << d.cy << "\n"
                  << "  彩色内参 fx=" << c.fx << " cx=" << c.cx << " cy=" << c.cy << "\n"
                  << "  焦距差 fx_c - fx_d = " << (c.fx - d.fx)
                  << "，主点差 cx_c - cx_d = " << (c.cx - d.cx) << "\n";
        std::cout << "  说明：基线为 0 时错位全部来自内参差异，随离轴距离增大而增大。\n";
        if(std::abs(d.fx) > 1e-6) {
            std::cout << "  理论错位：画面中心 " << std::abs(c.cx - d.cx)
                      << " px，边缘 (x=320 处) "
                      << std::abs((c.fx - d.fx) * 320.0 / d.fx + (c.cx - d.cx))
                      << " px\n";
        }
    }

    std::cout << "\n=== 有效深度像素占比 ===\n  裸深度 " << validRatio(naive)
              << "%\n  对齐深度 " << validRatio(aligned) << "%\n";

    Bucket buckets[4];
    const int w = aligned.meanMm.cols, h = aligned.meanMm.rows;
    for(int y = 0; y < h; ++y) {
        const float *a = aligned.meanMm.ptr<float>(y);
        const float *n = (y < naive.meanMm.rows) ? naive.meanMm.ptr<float>(y) : nullptr;
        for(int x = 0; x < w; ++x) {
            if(a[x] <= 0) continue;
            Bucket &b = buckets[bucketOf(a[x] / 1000.0)];
            ++b.total;
            float nv = (n && x < naive.meanMm.cols) ? n[x] : 0.0f;
            if(nv <= 0) { ++b.missing; continue; }
            b.deltas.push_back(std::abs(a[x] - nv));
        }
    }
    Bucket all;
    for(const Bucket &b : buckets) {
        all.total += b.total;
        all.missing += b.missing;
        all.deltas.insert(all.deltas.end(), b.deltas.begin(), b.deltas.end());
    }

    std::cout << "\n=== 「在彩色像素按同索引查裸深度」的误差（按距离分档）===\n";
    describe("全画面", all);
    for(int i = 0; i < 4; ++i) describe(kBucketNames[i], buckets[i]);

    // 视差：深度像素投影到彩色视角后的像素偏移
    std::vector<double> disparities;
    size_t checked = 0, matched = 0;
    for(int y = 0; y < h; y += 4) {
        const float *a = aligned.meanMm.ptr<float>(y);
        for(int x = 0; x < w; x += 4) {
            if(a[x] <= 0) continue;
            OBPoint2f src{static_cast<float>(x), static_cast<float>(y)}, dst{};
            if(!ob::CoordinateTransformHelper::transformation2dto2d(
                   src, a[x], camParam.depthIntrinsic, camParam.depthDistortion,
                   camParam.rgbIntrinsic, camParam.rgbDistortion, camParam.transform, &dst))
                continue;
            disparities.push_back(std::hypot(dst.x - x, dst.y - y));
            int ux = static_cast<int>(std::lround(dst.x)), uy = static_cast<int>(std::lround(dst.y));
            if(ux >= 0 && ux < w && uy >= 0 && uy < h) {
                float za = aligned.meanMm.at<float>(uy, ux);
                if(za > 0) {
                    ++checked;
                    if(std::abs(za - a[x]) <= std::max(60.0f, 0.08f * a[x])) ++matched;
                }
            }
        }
    }
    std::cout << "\n=== 视差（深度视角 → 彩色视角像素偏移）===\n";
    if(disparities.empty()) {
        std::cout << "  无样本\n";
    } else {
        Bucket d;
        d.deltas = disparities;
        std::cout << "  均值 " << d.mean() << " px  中位 " << d.percentile(0.5)
                  << " px  p95 " << d.percentile(0.95) << " px\n";
    }
    if(checked)
        std::cout << "  投影校验：投到彩色坐标后深度一致的占比 "
                  << (100.0 * matched / checked) << "% (" << matched << "/" << checked << ")\n";

    std::cout << "\n=== 判定 ===\n";
    double workError = buckets[1].mean();
    if(all.total == 0) {
        std::cout << "  没有可比较像素，检查相机是否被遮挡或场景过远。\n";
    } else if(all.missing > all.total * 0.5) {
        std::cout << "  超过一半像素按索引查不到裸深度 —— 两视角差异明显，\n"
                  << "  不做对齐直接查深度基本不可用。\n";
    }
    if(workError > 0) {
        std::cout << "  工作距离 0.5~1.5 m 平均误差 " << static_cast<int>(workError)
                  << " mm，>50mm 占 " << buckets[1].over(50.0) << "%\n";
        std::cout << (workError < 20
            ? "  → 该距离段误差可接受，但抓取仍建议用对齐深度。\n"
            : "  → 该距离段误差偏大，AprilTag 求三维坐标前必须用对齐深度。\n");
    }

    if(!colorRef.empty() && !naive.meanMm.empty()) {
        auto toRaw = [](const cv::Mat &meanMm) {
            cv::Mat raw(meanMm.rows, meanMm.cols, CV_16UC1);
            for(int y = 0; y < meanMm.rows; ++y) {
                const float *m = meanMm.ptr<float>(y);
                uint16_t *r = raw.ptr<uint16_t>(y);
                for(int x = 0; x < meanMm.cols; ++x)
                    r[x] = m[x] > 0 ? static_cast<uint16_t>(std::lround(m[x] / 0.1)) : 0;
            }
            return raw;
        };
        cv::Mat panelNaive = colorize(toRaw(naive.meanMm));
        cv::Mat panelAligned = colorize(toRaw(aligned.meanMm));
        cv::Mat diff = colorRef.clone();
        for(int y = 0; y < h; ++y) {
            const float *a = aligned.meanMm.ptr<float>(y);
            const float *n = (y < naive.meanMm.rows) ? naive.meanMm.ptr<float>(y) : nullptr;
            for(int x = 0; x < w; ++x) {
                if(a[x] <= 0) continue;
                float nv = (n && x < naive.meanMm.cols) ? n[x] : 0.0f;
                double d = nv <= 0 ? 1e6 : std::abs(a[x] - nv);
                if(d > 50.0 && y < diff.rows && x < diff.cols)
                    diff.at<cv::Vec3b>(y, x) = cv::Vec3b(0, 0, 255);
            }
        }
        cv::putText(panelNaive, "naive index lookup", {10, 28}, cv::FONT_HERSHEY_SIMPLEX,
                    0.7, cv::Scalar(255, 255, 255), 2);
        cv::putText(panelAligned, hardware ? "HW D2C aligned" : "SW D2C aligned",
                    {10, 28}, cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);
        cv::putText(diff, "error > 50mm (red)", {10, 28}, cv::FONT_HERSHEY_SIMPLEX,
                    0.7, cv::Scalar(0, 255, 0), 2);
        cv::Mat top, bottom, montage;
        cv::hconcat(colorRef, diff, top);
        cv::hconcat(panelNaive, panelAligned, bottom);
        cv::vconcat(top, bottom, montage);
        cv::imwrite(outPath, montage);
        std::cout << "\n对比图已保存: " << outPath << "\n";
    }
    return 0;
} catch(const ob::Error &error) {
    std::cerr << "SDK 错误: " << error.what() << "\n";
    return 1;
} catch(const std::exception &error) {
    std::cerr << "错误: " << error.what() << "\n";
    return 1;
}
