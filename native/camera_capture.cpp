#include <libobsensor/ObSensor.hpp>
#include <opencv2/opencv.hpp>
#include <nlohmann/json.hpp>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
using Clock = std::chrono::steady_clock;
using ProfilePtr = std::shared_ptr<ob::StreamProfile>;

bool validDepth(uint16_t v) { return v != 0 && v != 0xFFFF; }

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

// 硬件 D2C 只承认特定的「彩色+深度」profile 组合，必须逐项比对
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

// 彩色相机参数：由 server.py 通过 stdin 下发指令，采集端负责落到设备上
struct CameraState {
    std::mutex mtx;
    bool autoExposure = true;
    bool autoWhiteBalance = true;
    int32_t exposure = 0, gain = 0, whiteBalance = 0;
    OBIntPropertyRange exposureRange{}, gainRange{}, whiteBalanceRange{};
    bool hasAutoExposure = false, hasExposure = false, hasGain = false;
    bool hasAutoWhiteBalance = false, hasWhiteBalance = false;

    nlohmann::json toJson() {
        std::lock_guard<std::mutex> lock(mtx);
        auto range = [](const OBIntPropertyRange &r) {
            return nlohmann::json{{"min", r.min}, {"max", r.max}, {"step", r.step}, {"def", r.def}};
        };
        return nlohmann::json{
            {"supported", {{"auto_exposure", hasAutoExposure}, {"exposure", hasExposure},
                           {"gain", hasGain}, {"auto_wb", hasAutoWhiteBalance},
                           {"white_balance", hasWhiteBalance}}},
            {"auto_exposure", autoExposure}, {"exposure", exposure}, {"gain", gain},
            {"auto_wb", autoWhiteBalance}, {"white_balance", whiteBalance},
            {"ranges", {{"exposure", range(exposureRange)}, {"gain", range(gainRange)},
                        {"white_balance", range(whiteBalanceRange)}}}};
    }
};

}  // namespace

int main() try {
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    cv::setNumThreads(2);
    ob::Context::setLoggerToConsole(OB_LOG_SEVERITY_NONE);
    ob::Context::setLoggerToFile(OB_LOG_SEVERITY_NONE, ".");
    ob::Context context;
    auto devices = context.queryDeviceList();
    if(!devices->getCount()) { std::cerr << "No Orbbec camera connected\n"; return 2; }
    auto device = devices->getDevice(0);
    auto info = device->getDeviceInfo();

    auto pipe = std::make_shared<ob::Pipeline>(device);
    // 不要调用 enableFrameSync()：本机实测会导致一个 FrameSet 都不输出
    auto config = std::make_shared<ob::Config>();

    bool hardwareD2C = false;
    auto colorList = pipe->getStreamProfileList(OB_SENSOR_COLOR);
    auto depthList = pipe->getStreamProfileList(OB_SENSOR_DEPTH);
    auto colorProfile = pickProfile(colorList, 640, 480, 30, OB_FORMAT_MJPG);
    auto depthProfile = pickProfile(depthList, 640, 480, 30, OB_FORMAT_Y16);

    if(colorProfile && depthProfile && supportsHardwareD2C(pipe, colorProfile, depthProfile)) {
        // 硬件 D2C：由相机 ASIC 把深度重投影到彩色视角，主机零开销。
        // 输出深度与彩色图同视角同分辨率，前端按 (x,y) 直查才是对的。
        config->enableStream(colorProfile);
        config->enableStream(depthProfile);
        config->setAlignMode(ALIGN_D2C_HW_MODE);
        hardwareD2C = true;
    } else {
        // 回退：不做对齐，保证任何机型都能出图
        config->enableVideoStream(OB_STREAM_DEPTH, 640, 480, 30, OB_FORMAT_Y16);
        config->enableVideoStream(OB_STREAM_COLOR, 640, 480, 30, OB_FORMAT_MJPG);
        config->setAlignMode(ALIGN_DISABLE);
        std::cerr << "WARN: hardware D2C unavailable for this profile pair, falling back to unaligned depth\n";
    }
    config->setFrameAggregateOutputMode(OB_FRAME_AGGREGATE_OUTPUT_ANY_SITUATION);

    pipe->start(config);
    std::cerr << "Alignment mode: " << (hardwareD2C ? "HW_D2C" : "DISABLED") << "\n";

    // ---------- 彩色相机参数控制 ----------
    // 过曝的根因是自动曝光把画面拉满，这里允许上位机手动接管。
    CameraState cameraState;
    auto probe = [&](OBPropertyID id) {
        try { return device->isPropertySupported(id, OB_PERMISSION_ANY); } catch(...) { return false; }
    };
    cameraState.hasAutoExposure = probe(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL);
    cameraState.hasExposure = probe(OB_PROP_COLOR_EXPOSURE_INT);
    cameraState.hasGain = probe(OB_PROP_COLOR_GAIN_INT);
    cameraState.hasAutoWhiteBalance = probe(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL);
    cameraState.hasWhiteBalance = probe(OB_PROP_COLOR_WHITE_BALANCE_INT);

    auto refreshRanges = [&] {
        auto fill = [&](bool present, OBPropertyID id, OBIntPropertyRange &range) {
            if(!present) return;
            try { range = device->getIntPropertyRange(id); } catch(...) {}
        };
        fill(cameraState.hasExposure, OB_PROP_COLOR_EXPOSURE_INT, cameraState.exposureRange);
        fill(cameraState.hasGain, OB_PROP_COLOR_GAIN_INT, cameraState.gainRange);
        fill(cameraState.hasWhiteBalance, OB_PROP_COLOR_WHITE_BALANCE_INT, cameraState.whiteBalanceRange);
    };
    auto refreshValues = [&] {
        std::lock_guard<std::mutex> lock(cameraState.mtx);
        try { if(cameraState.hasAutoExposure) cameraState.autoExposure = device->getBoolProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL); } catch(...) {}
        try { if(cameraState.hasExposure) cameraState.exposure = device->getIntProperty(OB_PROP_COLOR_EXPOSURE_INT); } catch(...) {}
        try { if(cameraState.hasGain) cameraState.gain = device->getIntProperty(OB_PROP_COLOR_GAIN_INT); } catch(...) {}
        try { if(cameraState.hasAutoWhiteBalance) cameraState.autoWhiteBalance = device->getBoolProperty(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL); } catch(...) {}
        try { if(cameraState.hasWhiteBalance) cameraState.whiteBalance = device->getIntProperty(OB_PROP_COLOR_WHITE_BALANCE_INT); } catch(...) {}
    };
    refreshRanges();
    refreshValues();

    // 周期刷新真实值（自动曝光会自己改曝光值，缓存必须跟着走）
    std::thread refreshThread([&] {
        while(running) { refreshValues(); std::this_thread::sleep_for(std::chrono::milliseconds(500)); }
    });

    // 从 stdin 收指令：auto_exposure on|off / exposure N / gain N / auto_wb on|off / wb N
    std::thread commandThread([&] {
        std::string line;
        while(std::getline(std::cin, line)) {
            std::istringstream stream(line);
            std::string key;
            std::string value;
            if(!(stream >> key >> value)) continue;
            try {
                if(key == "auto_exposure") {
                    bool on = value == "on" || value == "1";
                    if(cameraState.hasAutoExposure) device->setBoolProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, on);
                } else if(key == "exposure") {
                    if(cameraState.hasExposure) device->setIntProperty(OB_PROP_COLOR_EXPOSURE_INT, std::stoi(value));
                } else if(key == "gain") {
                    if(cameraState.hasGain) device->setIntProperty(OB_PROP_COLOR_GAIN_INT, std::stoi(value));
                } else if(key == "auto_wb") {
                    bool on = value == "on" || value == "1";
                    if(cameraState.hasAutoWhiteBalance) device->setBoolProperty(OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL, on);
                } else if(key == "wb") {
                    if(cameraState.hasWhiteBalance) device->setIntProperty(OB_PROP_COLOR_WHITE_BALANCE_INT, std::stoi(value));
                } else {
                    continue;
                }
                std::cerr << "Camera param applied: " << key << "=" << value << "\n";
            } catch(const std::exception &error) {
                std::cerr << "Camera param failed: " << key << "=" << value << " (" << error.what() << ")\n";
            }
            refreshValues();
        }
    });
    commandThread.detach();

    const auto started = Clock::now();
    auto lastAny = started;   // 最近一次收到任何 FrameSet，用于判断链路活性
    auto lastEmit = started;
    auto lastDiag = started;
    uint64_t sequence = 0, framesets = 0, stalePackets = 0;
    // 深度伪彩图只用于人眼观察，AprilTag 用的是原始深度数组。
    // 把它按 30fps 全量重绘+JPEG 编码是纯浪费：实测 convertTo+applyColorMap+imencode
    // 合计约 14ms/帧，占整核近一半。降频编码可直接省下这部分。
    const int depthEncodeDiv = [] {
        const char *env = std::getenv("HOTPOT_DEPTH_JPEG_DIV");
        int value = env ? std::atoi(env) : 2;
        return value < 1 ? 1 : value;
    }();
    uint64_t depthFrameIndex = 0;
    double fps = 0;

    std::vector<uint8_t> colorBytes;   // 最近一帧彩色 MJPEG
    std::vector<uchar> depthJpeg;      // 最近一帧深度伪彩
    std::vector<uint16_t> depthRaw;    // 最近一帧深度原始值，供前端点查询
    uint32_t depthWidth = 0, depthHeight = 0;
    double depthScale = 0;

    while(running) {
        auto frames = pipe->waitForFrameset(500);
        auto now = Clock::now();
        bool haveColor = false, haveDepth = false;

        if(frames) {
            lastAny = now;
            ++framesets;
            auto color = frames->getColorFrame();
            auto depth = frames->getDepthFrame();
            if(color && color->getFormat() == OB_FORMAT_MJPG && color->getDataSize() > 0) {
                const auto *data = static_cast<const uint8_t *>(color->getData());
                colorBytes.assign(data, data + color->getDataSize());
                haveColor = true;
            }
            if(depth && depth->getDataSize() > 0) {
                depthWidth = depth->getWidth();
                depthHeight = depth->getHeight();
                depthScale = depth->getValueScale();
                const auto *data = static_cast<const uint8_t *>(depth->getData());
                depthRaw.resize(static_cast<size_t>(depthWidth) * depthHeight);
                std::memcpy(depthRaw.data(), data, depthRaw.size() * sizeof(uint16_t));
                // 原始深度每帧都更新（测距、AprilTag 依赖它），伪彩图按 1/N 频率重绘
                if(depthFrameIndex % depthEncodeDiv == 0) {
                    // 固定 0.2–5.0 m 色标；无效深度保持黑色
                    cv::Mat raw(depthHeight, depthWidth, CV_16UC1, depthRaw.data());
                    cv::Mat gray, colored;
                    raw.convertTo(gray, CV_8U, -255.0 * depthScale / 4800.0, 255.0 * 5000.0 / 4800.0);
                    cv::applyColorMap(gray, colored, cv::COLORMAP_TURBO);
                    cv::Mat invalid = (raw == 0) | (raw == 0xFFFF);
                    colored.setTo(cv::Scalar(0, 0, 0), invalid);
                    cv::imencode(".jpg", colored, depthJpeg, {cv::IMWRITE_JPEG_QUALITY, 80});
                }
                ++depthFrameIndex;
                haveDepth = true;
            }
            if((!haveColor || !haveDepth) &&
               std::chrono::duration<double>(now - lastDiag).count() > 2.0) {
                lastDiag = now;
                std::cerr << "Partial frameset: color=" << (haveColor ? 1 : 0)
                          << " depth=" << (haveDepth ? 1 : 0) << "\n";
            }
        } else if(std::chrono::duration<double>(Clock::now() - lastAny).count() > 10.0) {
            std::cerr << "Camera stopped delivering frames\n";
            return 3;
        }

        if(colorBytes.empty() || depthJpeg.empty() || depthRaw.empty()) continue;

        bool stale = !(haveColor && haveDepth);
        if(stale) ++stalePackets;

        double dt = std::chrono::duration<double>(now - lastEmit).count();
        if(sequence && dt > 0) fps = fps == 0 ? 1 / dt : 0.9 * fps + 0.1 / dt;
        lastEmit = now;

        nlohmann::json meta = {
            {"sequence", ++sequence}, {"width", depthWidth}, {"height", depthHeight},
            {"fps", fps}, {"name", info->getName()}, {"serial", info->getSerialNumber()},
            {"firmware", info->getFirmwareVersion()}, {"depth_scale_mm", depthScale},
            {"capture_time", std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()},
            {"uptime_s", std::chrono::duration<double>(now - started).count()},
            {"hw_d2c", hardwareD2C},
            {"camera", cameraState.toJson()},
            {"framesets", framesets}, {"stale", stale}, {"stale_total", stalePackets},
            {"depth_jpeg_div", depthEncodeDiv}
        };
        const std::string json = meta.dump();
        const uint32_t lengths[] = {static_cast<uint32_t>(json.size()),
            static_cast<uint32_t>(colorBytes.size()),
            static_cast<uint32_t>(depthJpeg.size()),
            static_cast<uint32_t>(depthRaw.size() * sizeof(uint16_t))};
        std::cout.write(reinterpret_cast<const char *>(lengths), sizeof(lengths));
        std::cout.write(json.data(), json.size());
        std::cout.write(reinterpret_cast<const char *>(colorBytes.data()), colorBytes.size());
        std::cout.write(reinterpret_cast<const char *>(depthJpeg.data()), depthJpeg.size());
        std::cout.write(reinterpret_cast<const char *>(depthRaw.data()), depthRaw.size() * sizeof(uint16_t));
        std::cout.flush();
        if(!std::cout) break;
    }
    running = 0;
    if(refreshThread.joinable()) refreshThread.join();
    pipe->stop();
    return 0;
} catch(const ob::Error &error) {
    std::cerr << error.what() << std::endl;
    return 1;
} catch(const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 1;
}
