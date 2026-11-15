// ============================================================
// point_simulator.cpp
// 机械臂点位仿真器 —— pickin / pickout 路径仿真
//
// 基于 teachmotion_R1000_general 的示教点位设计，
// 在 MuJoCo 中驱动 Fanuc M20iD/35 机械臂沿轨迹运动。
//
// 路径设计参考:
//   - pingdi_x_teach_motion (平地侧抓)
//   - pickin:  P11→P3→P4→P5→P2 → 预抓取 → 抓取
//   - pickout: 回退过渡 → P7→P10→P9→P15
//
// 按键操作:
//   1 = Pickin    2 = Pickout    3 = Gohome
//   0 = 停止      Backspace = 重置
//
// 构建: 由 CMakeLists.txt 自动编译
// ============================================================

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <iostream>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <array>
#include <chrono>
#include <thread>
#include <algorithm>
#include <map>

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

// ============================================================
// 基础类型
// ============================================================

using Vec6 = std::array<double, 6>;

static inline double deg2rad(double deg) { return deg * M_PI / 180.0; }
static inline double rad2deg(double rad) { return rad * 180.0 / M_PI; }

static Vec6 parseVec6(const std::string& s) {
    Vec6 v = {0,0,0,0,0,0};
    std::string str = s;
    if (!str.empty() && str[0] == '[') str = str.substr(1);
    if (!str.empty() && str.back() == ']') str.pop_back();
    if (!str.empty() && str[0] == '"') str = str.substr(1);
    if (!str.empty() && str.back() == '"') str.pop_back();
    std::stringstream ss(str);
    std::string item;
    int i = 0;
    while (std::getline(ss, item, ',') && i < 6) {
        v[i++] = std::stod(item);
    }
    return v;
}

static void printVec6(const char* label, const Vec6& v) {
    printf("  %s: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]\n",
           label, v[0], v[1], v[2], v[3], v[4], v[5]);
}

// ============================================================
// 简易 JSON 解析器 (针对示教点位格式)
// ============================================================

class SimpleJSON {
public:
    std::map<std::string, std::map<std::string, std::string>> data;

    bool load(const std::string& filepath) {
        std::ifstream file(filepath);
        if (!file.is_open()) {
            printf("无法打开: %s\n", filepath.c_str());
            return false;
        }
        std::string content((std::istreambuf_iterator<char>(file)),
                            std::istreambuf_iterator<char>());
        file.close();
        return parse(content);
    }

    bool parse(const std::string& content) {
        // 去除单行注释
        std::string clean;
        bool inString = false;
        for (size_t i = 0; i < content.size(); i++) {
            char c = content[i];
            if (c == '"') inString = !inString;
            if (c == '/' && i+1 < content.size() && content[i+1] == '/' && !inString) {
                while (i < content.size() && content[i] != '\n') i++;
                continue;
            }
            clean += c;
        }

        size_t pos = 0;
        while (pos < clean.size()) {
            pos = clean.find('"', pos);
            if (pos == std::string::npos) break;
            size_t keyStart = pos + 1;
            size_t keyEnd = clean.find('"', keyStart);
            if (keyEnd == std::string::npos) break;
            std::string key = clean.substr(keyStart, keyEnd - keyStart);
            pos = keyEnd + 1;

            pos = clean.find('{', pos);
            if (pos == std::string::npos) break;
            size_t objStart = pos + 1;
            int braceCount = 1;
            pos++;
            while (pos < clean.size() && braceCount > 0) {
                if (clean[pos] == '{') braceCount++;
                else if (clean[pos] == '}') braceCount--;
                pos++;
            }
            std::string objContent = clean.substr(objStart, pos - objStart - 1);
            parseObject(key, objContent);
        }
        return true;
    }

    void parseObject(const std::string& objName, const std::string& content) {
        std::map<std::string, std::string> obj;
        size_t pos = 0;
        while (pos < content.size()) {
            pos = content.find('"', pos);
            if (pos == std::string::npos) break;
            size_t keyStart = pos + 1;
            size_t keyEnd = content.find('"', keyStart);
            if (keyEnd == std::string::npos) break;
            std::string key = content.substr(keyStart, keyEnd - keyStart);
            pos = keyEnd + 1;

            pos = content.find(':', pos);
            if (pos == std::string::npos) break;
            pos++;
            while (pos < content.size() && isspace(content[pos])) pos++;
            if (pos >= content.size()) break;

            std::string value;
            if (content[pos] == '"') {
                size_t valStart = pos + 1;
                size_t valEnd = content.find('"', valStart);
                if (valEnd == std::string::npos) break;
                value = content.substr(valStart, valEnd - valStart);
                pos = valEnd + 1;
            } else if (content[pos] == '[') {
                size_t valStart = pos;
                size_t valEnd = content.find(']', valStart);
                if (valEnd == std::string::npos) break;
                value = content.substr(valStart, valEnd - valStart + 1);
                pos = valEnd + 1;
            } else {
                size_t valStart = pos;
                while (pos < content.size() && content[pos] != ',' && content[pos] != '}' && content[pos] != '\n' && content[pos] != '\r')
                    pos++;
                value = content.substr(valStart, pos - valStart);
                while (!value.empty() && (value.back() == ' ' || value.back() == '\t'))
                    value.pop_back();
            }
            obj[key] = value;
        }
        data[objName] = obj;
    }

    std::string get(const std::string& obj, const std::string& key, const std::string& def = "") const {
        auto it = data.find(obj);
        if (it == data.end()) return def;
        auto jt = it->second.find(key);
        if (jt == it->second.end()) return def;
        return jt->second;
    }

    Vec6 getPosition(const std::string& obj) const {
        std::string s = get(obj, "position", "0,0,0,0,0,0");
        if (!s.empty() && s[0] == '[') s = s.substr(1);
        if (!s.empty() && s.back() == ']') s.pop_back();
        return parseVec6(s);
    }

    Vec6 getOffset(const std::string& obj) const {
        std::string s = get(obj, "offset", "0,0,0,0,0,0");
        if (!s.empty() && s[0] == '[') s = s.substr(1);
        if (!s.empty() && s.back() == ']') s.pop_back();
        return parseVec6(s);
    }

    std::string getMoveType(const std::string& obj) const { return get(obj, "moveType", "J"); }
    std::string getPositionType(const std::string& obj) const { return get(obj, "positionType", "J"); }
    std::string getOffsetType(const std::string& obj) const { return get(obj, "offsetType", "tool"); }
};

// ============================================================
// 轨迹点定义
// ============================================================

struct TrackPoint {
    Vec6 position;              // 关节角 (rad)
    std::string moveType;       // "J" = 关节运动, "L" = 线性运动
    double speed;               // J: %(0-100), L: mm/s
    double acc;
    int cnt;                    // 平滑度 (0=精确, 100=最大平滑)
    bool hasOffset;
    Vec6 offset;                // 偏移 (mm/deg)
    std::string offsetType;     // "tool" / "world"
    std::string name;
};

// ============================================================
// 轨迹生成器
// ============================================================

class TrajectoryGenerator {
public:
    SimpleJSON tmx1, tmz1, gohome;

    static constexpr double jointLimits[6][2] = {
        {-2.88, 2.88}, {-1.74, 2.71}, {-1.5708, 3.8397},
        {-3.4007, 3.4007}, {-2.365, 2.36}, {-4.63, 4.63}
    };

    bool init(const std::string& dir) {
        if (!tmx1.load(dir + "/Rteach_motionx1.json")) return false;
        if (!tmz1.load(dir + "/Rteach_motionz1.json")) return false;
        if (!gohome.load(dir + "/Rgohome.json")) return false;

        printf("示教点位加载成功: 侧抓%zu点, 正抓%zu点, 回原点%zu点\n",
               tmx1.data.size(), tmz1.data.size(), gohome.data.size());
        return true;
    }

    // 从 JSON 构建固定关节点位 (角度转弧度)
    TrackPoint makePoint(const SimpleJSON& json, const std::string& name,
                         double spd = 100, int c = 100, double a = 100) {
        TrackPoint pt;
        Vec6 posDeg = json.getPosition(name);
        std::string posType = json.getPositionType(name);
        if (posType == "J") {
            for (int i = 0; i < 6; i++) pt.position[i] = deg2rad(posDeg[i]);
        } else {
            // L类型: 存笛卡尔位姿, 后续需要 FK/IK 转换
            // 暂时也存为弧度关节角 (占位, 实际需要IK)
            for (int i = 0; i < 6; i++) pt.position[i] = deg2rad(posDeg[i]);
        }
        pt.moveType = json.getMoveType(name);
        pt.speed = spd;
        pt.acc = a;
        pt.cnt = c;
        pt.hasOffset = false;
        pt.offset = {0,0,0,0,0,0};
        pt.name = name;
        return pt;
    }

    // 构建带 tool/world 偏移的轨迹点
    TrackPoint makeOffsetPoint(const Vec6& baseJoints, const Vec6& offset,
                               const std::string& offType,
                               const std::string& mvType = "L",
                               double spd = 1000, int c = 100, double a = 100,
                               const std::string& name = "offset_pt") {
        TrackPoint pt;
        pt.position = baseJoints;
        pt.offset = offset;
        pt.offsetType = offType;
        pt.hasOffset = true;
        pt.moveType = mvType;
        pt.speed = spd;
        pt.acc = a;
        pt.cnt = c;
        pt.name = name;
        return pt;
    }

    // ============================================================
    // Pickin 轨迹 (平地侧抓)
    // ============================================================
    std::vector<TrackPoint> buildPickin(const Vec6& placeSix) {
        std::vector<TrackPoint> tracks;

        // 1. 过渡点: P11 -> P3 -> P4 -> P5 -> P2
        const char* transitions[] = {"P11", "P3", "P4", "P5", "P2"};
        for (auto& name : transitions)
            tracks.push_back(makePoint(tmx1, name, 100, 100, 100));

        // 2. 预抓取点 (place_six + FrontBoxOffset)
        Vec6 PR44 = tmx1.getOffset("FrontBoxOffset");
        PR44[2] = -300; PR44[0] = -5;
        tracks.push_back(makeOffsetPoint(placeSix, PR44, "tool", "L", 1000, 100, 100, "pre_catch"));

        // 3. 抓取接近 (place_six + XcatchOffset)
        Vec6 PR45 = tmx1.getOffset("XcatchOffset");
        PR45[2] = -30; PR45[0] = 0;
        tracks.push_back(makeOffsetPoint(placeSix, PR45, "tool", "L", 500, 100, 100, "catch_approach"));

        // 4. 最终抓取
        PR45[2] = 40;
        tracks.push_back(makeOffsetPoint(placeSix, PR45, "tool", "L", 500, 0, 100, "catch_final"));

        return tracks;
    }

    // ============================================================
    // Pickout 轨迹 (退出)
    // ============================================================
    std::vector<TrackPoint> buildPickout(const Vec6& placeSix) {
        std::vector<TrackPoint> tracks;

        // 1. 回退第一段
        Vec6 PR46 = tmx1.getOffset("OutcatchOffset_middle1");
        PR46[0] = 40; PR46[2] = -40;
        tracks.push_back(makeOffsetPoint(placeSix, PR46, "tool", "L", 500, 0, 100, "retreat_1"));

        // 2. 回退第二段
        PR46[2] = -200;
        tracks.push_back(makeOffsetPoint(placeSix, PR46, "tool", "L", 700, 100, 100, "retreat_2"));

        // 3. 抬升回退
        PR46[0] = 200; PR46[2] = -300;
        tracks.push_back(makeOffsetPoint(placeSix, PR46, "tool", "L", 800, 100, 100, "retreat_lift"));

        // 4. 过渡点: P7 -> P10 -> P9 -> P15
        const char* exits[] = {"P7", "P10", "P9", "P15"};
        for (auto& name : exits)
            tracks.push_back(makePoint(tmx1, name, 40, 100, 60));

        return tracks;
    }

    // Gohome 轨迹
    std::vector<TrackPoint> buildGohome() {
        std::vector<TrackPoint> tracks;
        tracks.push_back(makePoint(gohome, "P5", 50, 100, 100));
        tracks.push_back(makePoint(gohome, "P3", 50, 100, 100));
        return tracks;
    }

    bool checkLimits(const Vec6& j) {
        for (int i = 0; i < 6; i++) {
            if (j[i] < jointLimits[i][0] || j[i] > jointLimits[i][1]) {
                printf("  [警告] J%d 超限: %.3f rad (%.1f deg), 限位[%.3f, %.3f]\n",
                       i+1, j[i], rad2deg(j[i]), jointLimits[i][0], jointLimits[i][1]);
                return false;
            }
        }
        return true;
    }
};

// ============================================================
// 轨迹插补器
// ============================================================

class Interpolator {
public:
    // 梯形速度插补 (关节空间)
    static std::vector<Vec6> interpJoint(const Vec6& start, const Vec6& target,
                                          double speedPct, double accPct, int cnt) {
        std::vector<Vec6> result;
        Vec6 delta;
        double maxDelta = 0;
        for (int i = 0; i < 6; i++) {
            delta[i] = target[i] - start[i];
            if (std::abs(delta[i]) > maxDelta) maxDelta = std::abs(delta[i]);
        }
        if (maxDelta < 1e-6) { result.push_back(start); return result; }

        // 速度: 100% -> 120 deg/s (Fanuc 典型值)
        double maxVel = deg2rad(120.0 * speedPct / 100.0);
        double maxAcc = deg2rad(300.0 * accPct / 100.0);

        double tAcc = maxVel / maxAcc;
        double dAcc = 0.5 * maxAcc * tAcc * tAcc;
        double totalDist = maxDelta;

        Vec6 ratio;
        for (int i = 0; i < 6; i++) ratio[i] = delta[i] / totalDist;

        double dCruise = totalDist - 2 * dAcc;
        double tCruise = 0;
        if (dCruise > 0) {
            tCruise = dCruise / maxVel;
        } else {
            tAcc = std::sqrt(totalDist / maxAcc);
            maxVel = maxAcc * tAcc;
            dCruise = 0;
            tCruise = 0;
        }

        double totalTime = 2 * tAcc + tCruise;
        double dt = 0.002;
        int numSteps = (int)(totalTime / dt) + 1;

        // cnt 平滑: cnt=0 精确停止, cnt>0 减速更缓
        double endFactor = cnt > 0 ? (1.0 - cnt / 200.0) : 1.0;

        for (int step = 0; step <= numSteps; step++) {
            double t = step * dt;
            if (t > totalTime) t = totalTime;

            double s;
            if (t < tAcc) {
                s = 0.5 * maxAcc * t * t / totalDist;
            } else if (t < tAcc + tCruise) {
                s = (dAcc + maxVel * (t - tAcc)) / totalDist;
            } else {
                double tDec = t - tAcc - tCruise;
                s = (dAcc + dCruise + maxVel * tDec - 0.5 * maxAcc * tDec * tDec) / totalDist;
            }

            // 末端平滑
            if (s > 0.8 && cnt > 0) {
                double remain = (1.0 - s) / 0.2;
                s = 1.0 - remain * remain * endFactor;
            }
            if (s > 1.0) s = 1.0;
            if (s < 0.0) s = 0.0;

            Vec6 interp;
            for (int i = 0; i < 6; i++)
                interp[i] = start[i] + ratio[i] * totalDist * s;
            result.push_back(interp);
        }
        return result;
    }

    // L 型运动: 简化为关节空间插补 (速度映射)
    static std::vector<Vec6> interpLinear(const Vec6& start, const Vec6& target,
                                           double speed, double acc, int cnt) {
        double spdPct = std::min(speed / 20.0, 100.0);
        double accPct = std::min(acc, 100.0);
        return interpJoint(start, target, spdPct, accPct, cnt);
    }

    static std::vector<Vec6> interpolate(const Vec6& current, const TrackPoint& target) {
        if (target.moveType == "J")
            return interpJoint(current, target.position, target.speed, target.acc, target.cnt);
        else
            return interpLinear(current, target.position, target.speed, target.acc, target.cnt);
    }

    // 将 tool/world offset 转换为关节角增量 (简化映射)
    static Vec6 applyOffset(const Vec6& joints, const Vec6& offset, const std::string& offsetType) {
        Vec6 result = joints;
        if (offsetType == "tool") {
            // 简化映射: 将笛卡尔偏移(mm/deg)近似映射到关节角增量(rad)
            // dx(前后) -> J3, dz(上下) -> J2, dy(左右) -> J1, dp(俯仰) -> J5
            result[0] += deg2rad(offset[1] * 0.04);  // dy -> J1
            result[1] += deg2rad(offset[2] * 0.015); // dz -> J2
            result[2] += deg2rad(offset[0] * 0.015); // dx -> J3
            result[4] += deg2rad(offset[4] * 0.3);   // dp -> J5
        } else {
            // world 偏移
            result[0] += deg2rad(offset[1] * 0.04);
            result[1] += deg2rad(offset[2] * 0.015);
            result[2] += deg2rad(offset[0] * 0.015);
        }
        return result;
    }
};

// ============================================================
// 仿真执行引擎
// ============================================================

class SimulationEngine {
public:
    TrajectoryGenerator trajGen;

    std::vector<TrackPoint> pickinTracks;
    std::vector<TrackPoint> pickoutTracks;
    std::vector<TrackPoint> gohomeTracks;

    // 当前执行状态
    enum class Phase { IDLE, PICKIN, PICKOUT, GOHOME };
    Phase phase;
    int segmentIdx;           // 当前段索引
    std::vector<Vec6> interpPath; // 当前段的插补路径
    int stepIdx;              // 当前插补步
    bool running;

    Vec6 currentJoints;       // 当前关节角 (rad)
    Vec6 placeSix;            // 目标抓取关节角 (rad)

    SimulationEngine() : phase(Phase::IDLE), segmentIdx(0), stepIdx(0), running(false) {
        // 目标抓取位置 (参考 P2 关节角)
        placeSix = {
            deg2rad(2.876), deg2rad(-45.971), deg2rad(-24.974),
            deg2rad(-0.434), deg2rad(68.330), deg2rad(3.489)
        };
        currentJoints = {0,0,0,0,0,0};
    }

    bool init(const std::string& teachDir) {
        if (!trajGen.init(teachDir)) return false;

        pickinTracks = trajGen.buildPickin(placeSix);
        pickoutTracks = trajGen.buildPickout(placeSix);
        gohomeTracks = trajGen.buildGohome();

        printf("\n轨迹生成完成:\n");
        printf("  Pickin:  %zu 段\n", pickinTracks.size());
        printf("  Pickout: %zu 段\n", pickoutTracks.size());
        printf("  Gohome:  %zu 段\n", gohomeTracks.size());

        printTracks("PICKIN", pickinTracks);
        printTracks("PICKOUT", pickoutTracks);
        return true;
    }

    void printTracks(const char* name, const std::vector<TrackPoint>& tracks) {
        printf("\n=== %s ===\n", name);
        for (size_t i = 0; i < tracks.size(); i++) {
            const auto& pt = tracks[i];
            printf("  [%zu] %-16s %s spd=%.0f cnt=%d", i, pt.name.c_str(),
                   pt.moveType.c_str(), pt.speed, pt.cnt);
            if (pt.hasOffset)
                printf(" off=[%.0f,%.0f,%.0f](%s)", pt.offset[0], pt.offset[1],
                       pt.offset[2], pt.offsetType.c_str());
            printf("\n");
        }
    }

    const std::vector<TrackPoint>* getTracks() const {
        switch (phase) {
            case Phase::PICKIN:  return &pickinTracks;
            case Phase::PICKOUT: return &pickoutTracks;
            case Phase::GOHOME:  return &gohomeTracks;
            default: return nullptr;
        }
    }

    const char* phaseName() const {
        switch (phase) {
            case Phase::PICKIN:  return "PICKIN";
            case Phase::PICKOUT: return "PICKOUT";
            case Phase::GOHOME:  return "GOHOME";
            default: return "IDLE";
        }
    }

    // 启动指定阶段
    void start(Phase p) {
        phase = p;
        segmentIdx = 0;
        stepIdx = 0;
        running = true;
        generateSegment();
    }

    void startPickin()  { printf("\n>>> 启动 Pickin <<<\n");  start(Phase::PICKIN); }
    void startPickout() { printf("\n>>> 启动 Pickout <<<\n"); start(Phase::PICKOUT); }
    void startGohome()  { printf("\n>>> 启动 Gohome <<<\n");  start(Phase::GOHOME); }

    void stop() {
        running = false;
        phase = Phase::IDLE;
        printf("仿真停止\n");
    }

    // 生成当前段的插补路径
    void generateSegment() {
        const auto* tracks = getTracks();
        if (!tracks || segmentIdx >= (int)tracks->size()) {
            printf("  >>> %s 轨迹全部完成! <<<\n", phaseName());
            running = false;
            phase = Phase::IDLE;
            return;
        }

        const TrackPoint& target = (*tracks)[segmentIdx];

        // 计算目标关节角
        Vec6 targetJoints;
        if (target.hasOffset) {
            targetJoints = Interpolator::applyOffset(target.position, target.offset, target.offsetType);
        } else {
            targetJoints = target.position;
        }

        trajGen.checkLimits(targetJoints);

        printf("  [%d/%zu] %-16s %s spd=%.0f cnt=%d -> 插补中...\n",
               segmentIdx + 1, tracks->size(), target.name.c_str(),
               target.moveType.c_str(), target.speed, target.cnt);

        interpPath = Interpolator::interpolate(currentJoints, target);
        stepIdx = 0;
        printf("    插补点数: %zu\n", interpPath.size());
    }

    // 每帧更新, 返回当前应写入的关节角
    Vec6 update() {
        if (!running || interpPath.empty()) return currentJoints;

        if (stepIdx < (int)interpPath.size()) {
            currentJoints = interpPath[stepIdx];
            stepIdx++;
        } else {
            // 当前段完成, 推进到下一段
            segmentIdx++;
            generateSegment();
            if (!running) return currentJoints;
            if (stepIdx < (int)interpPath.size()) {
                currentJoints = interpPath[stepIdx];
                stepIdx++;
            }
        }
        return currentJoints;
    }

    // 进度信息
    void getProgress(int& seg, int& totalSeg, int& step, int& totalStep) const {
        const auto* tracks = getTracks();
        totalSeg = tracks ? (int)tracks->size() : 0;
        seg = segmentIdx + 1;
        totalStep = (int)interpPath.size();
        step = stepIdx;
    }
};

// ============================================================
// MuJoCo 全局对象 + GLFW 回调
// ============================================================

mjModel* m = nullptr;
mjData* d = nullptr;
mjvCamera cam;
mjvOption opt;
mjvScene scn;
mjrContext con;

bool btn_left = false, btn_mid = false, btn_right = false;
double lastx = 0, lasty = 0;

void mouse_button(GLFWwindow* w, int button, int act, int mods) {
    btn_left = (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
    btn_mid = (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
    btn_right = (glfwGetMouseButton(w, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
    glfwGetCursorPos(w, &lastx, &lasty);
}

void mouse_move(GLFWwindow* w, double x, double y) {
    if (!btn_left && !btn_mid && !btn_right) return;
    double dx = x - lastx, dy = y - lasty;
    lastx = x; lasty = y;
    int width, height;
    glfwGetWindowSize(w, &width, &height);
    bool shift = (glfwGetKey(w, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                  glfwGetKey(w, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
    mjtMouse action;
    if (btn_right) action = shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
    else if (btn_left) action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
    else action = mjMOUSE_ZOOM;
    mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

void scroll(GLFWwindow* w, double xo, double yo) {
    mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yo, &cam);
}

// ============================================================
// 主函数
// ============================================================

int main(int argc, const char** argv) {
    printf("============================================\n");
    printf("  机械臂点位仿真器 - Pickin / Pickout\n");
    printf("  MuJoCo + Fanuc M20iD/35\n");
    printf("============================================\n\n");

    // 1. 初始化轨迹引擎
    SimulationEngine engine;
    std::string teachDir = std::string(MUJOCO_TEST_SOURCE_DIR) +
                           "/extend/motion_plan_robot/teachmotion_R1000_general";
    if (!engine.init(teachDir)) {
        printf("初始化失败!\n");
        return 1;
    }

    // 2. 加载 MuJoCo 模型
    char error[1000] = "Could not load binary model";
    std::string xmlPath = std::string(MUJOCO_TEST_SOURCE_DIR) + "/FanucwithBox.xml";
    m = mj_loadXML(xmlPath.c_str(), NULL, error, sizeof(error));
    if (!m) { printf("加载XML失败: %s\n", error); return 1; }
    d = mj_makeData(m);

    // 3. GLFW 初始化
    if (!glfwInit()) mju_error("GLFW init failed");
    GLFWwindow* window = glfwCreateWindow(1400, 900,
        "Pickin/Pickout Simulator - Fanuc M20iD/35", NULL, NULL);
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);
    glfwShowWindow(window);

    // 4. 可视化初始化
    mjv_defaultCamera(&cam);
    mjv_defaultOption(&opt);
    mjv_defaultScene(&scn);
    mjr_defaultContext(&con);
    mjv_makeScene(m, &scn, 10000);
    mjr_makeContext(m, &con, mjFONTSCALE_150);

    // 启用纹理渲染 (MuJoCo 4.0 默认开启阴影)
    opt.flags[mjVIS_TEXTURE] = 1;
    // 显示静态几何体 (地面/墙壁/箱子)
    opt.flags[mjVIS_STATIC] = 1;

    cam.lookat[0] = 0.5;
    cam.lookat[1] = 0;
    cam.lookat[2] = 1.0;
    cam.distance = 4.5;
    cam.azimuth = 135;
    cam.elevation = -25;

    glfwSetCursorPosCallback(window, mouse_move);
    glfwSetMouseButtonCallback(window, mouse_button);
    glfwSetScrollCallback(window, scroll);

    // 5. 初始化机械臂到 Home 位置
    Vec6 homeDeg = engine.trajGen.gohome.getPosition("P5");
    for (int i = 0; i < 6; i++) {
        d->qpos[i] = deg2rad(homeDeg[i]);
        d->ctrl[i] = deg2rad(homeDeg[i]);
        engine.currentJoints[i] = deg2rad(homeDeg[i]);
    }
    mj_forward(m, d);
    printf("\n机械臂已到 Home 位置\n");
    printVec6("Home关节角(deg)", homeDeg);

    printf("\n按键操作:\n");
    printf("  1 = Pickin   2 = Pickout   3 = Gohome\n");
    printf("  0 = 停止     Backspace = 重置\n\n");

    // 6. 按键状态 (防抖)
    bool key1Held = false, key2Held = false, key3Held = false, key0Held = false;
    bool backspaceHeld = false;

    // 7. 主循环
    while (!glfwWindowShouldClose(window)) {
        // ---- 键盘处理 (边沿触发) ----
        bool k1 = glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS;
        bool k2 = glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS;
        bool k3 = glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS;
        bool k0 = glfwGetKey(window, GLFW_KEY_0) == GLFW_PRESS;
        bool bs = glfwGetKey(window, GLFW_KEY_BACKSPACE) == GLFW_PRESS;

        if (k1 && !key1Held) { engine.startPickin(); }
        if (k2 && !key2Held) { engine.startPickout(); }
        if (k3 && !key3Held) { engine.startGohome(); }
        if (k0 && !key0Held) { engine.stop(); }
        if (bs && !backspaceHeld) {
            mj_resetData(m, d);
            // 恢复到 Home
            for (int i = 0; i < 6; i++) {
                d->qpos[i] = deg2rad(homeDeg[i]);
                d->ctrl[i] = deg2rad(homeDeg[i]);
                engine.currentJoints[i] = deg2rad(homeDeg[i]);
            }
            mj_forward(m, d);
            engine.stop();
            printf("仿真已重置到 Home\n");
        }

        key1Held = k1; key2Held = k2; key3Held = k3; key0Held = k0; backspaceHeld = bs;

        // ---- 轨迹执行 ----
        if (engine.running) {
            Vec6 target = engine.update();
            for (int i = 0; i < 6; i++)
                d->ctrl[i] = target[i];
        } else {
            // 保持当前位置
            for (int i = 0; i < 6; i++)
                d->ctrl[i] = engine.currentJoints[i];
        }

        // 物理步进
        mj_step(m, d);

        // ---- 渲染 ----
        mjrRect viewport = {0, 0, 0, 0};
        glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

        mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
        mjr_render(viewport, &scn, &con);

        // 叠加状态文字
        char text[256];
        if (engine.running) {
            int seg, totalSeg, step, totalStep;
            engine.getProgress(seg, totalSeg, step, totalStep);
            snprintf(text, sizeof(text),
                     "%s  Seg %d/%d  Step %d/%d",
                     engine.phaseName(), seg, totalSeg, step, totalStep);
        } else {
            snprintf(text, sizeof(text),
                     "IDLE - Press 1:Pickin 2:Pickout 3:Gohome 0:Stop");
        }
        mjr_overlay(mjFONTSCALE_150, mjGRID_TOPLEFT, viewport, text, NULL, &con);

        glfwSwapBuffers(window);
        glfwPollEvents();

        // 帧率控制
        double frameStart = std::chrono::duration<double>(
            std::chrono::high_resolution_clock::now().time_since_epoch()).count();
        static double lastFrameTime = frameStart;
        double frameDur = frameStart - lastFrameTime;
        lastFrameTime = frameStart;
        double targetDur = m->opt.timestep;
        if (frameDur < targetDur) {
            std::this_thread::sleep_for(
                std::chrono::duration<double>(targetDur - frameDur));
        }
    }

    // 清理
    mjv_freeScene(&scn);
    mjr_freeContext(&con);
    mj_deleteData(d);
    mj_deleteModel(m);
#if defined(__APPLE__) || defined(_WIN32)
    glfwTerminate();
#endif
    return 0;
}
