#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "navi_algorithm.h"

/*
 * 导航算法离线驱动器
 * ------------------
 *
 * 本文件不实现、修正或调参导航算法，只负责把 Python 生成的多路时间序列逐拍映射到
 * navi_algorithm.h 定义的公开接口，并把公开输出及少量内部只读诊断量写入 TSV。
 * 因而它同时承担两项职责：
 *
 * 1. 适配器：完成文件字段、单位、坐标系和算法结构体之间的明确映射；
 * 2. 证据记录器：保存每次 main_navigation 调用的真实输入、命令、响应和内部状态。
 *
 * 统一约定：
 * - 姿态为 [pitch, roll, yaw]，单位 rad，采用项目约定的 3-1-2 顺序；
 * - 速度为 ENU [east, north, up]，单位 m/s；
 * - 大地位置为 [latitude(rad), longitude(rad), altitude(m)]；
 * - input_imu.tsv 默认保存单拍角增量(rad)和速度增量(m/s)，而算法接口接收率；
 * - 四路输入共享同一条严格递增的全局时间轴，驱动器不插值、不回填真值。
 */
namespace {

using Values = std::unordered_map<std::string, std::string>;

// 删除配置键和值首尾的空白。配置格式刻意保持为简单的 key=value，便于证据审计。
std::string trim(std::string value) {
    const auto first = value.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

Values read_config(const std::string& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open driver config: " + path);
    Values values;
    for (std::string line; std::getline(input, line);) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        const auto split = line.find('=');
        if (split == std::string::npos) throw std::runtime_error("invalid config line: " + line);
        values[trim(line.substr(0, split))] = trim(line.substr(split + 1));
    }
    return values;
}

// 读取一个必填标量。缺失或无法解析均立即失败，避免使用隐式默认值掩盖配置错误。
template<typename T> T scalar(const Values& cfg, const std::string& key) {
    const auto found = cfg.find(key);
    if (found == cfg.end()) throw std::runtime_error("missing config key: " + key);
    std::istringstream parser(found->second);
    T value{};
    if (!(parser >> value)) throw std::runtime_error("invalid value for " + key);
    return value;
}

template<> std::string scalar<std::string>(const Values& cfg, const std::string& key) {
    const auto found = cfg.find(key);
    if (found == cfg.end()) throw std::runtime_error("missing config key: " + key);
    return found->second;
}

// 解析逗号分隔的三维量，例如杆臂、姿态、速度和位置。
std::array<double, 3> triple(const Values& cfg, const std::string& key) {
    std::string value = scalar<std::string>(cfg, key);
    std::replace(value.begin(), value.end(), ',', ' ');
    std::istringstream parser(value);
    std::array<double, 3> output{};
    if (!(parser >> output[0] >> output[1] >> output[2]))
        throw std::runtime_error("invalid triple for " + key);
    return output;
}

/*
 * 解析可选的阶段命令计划，文本格式为 "time:command,time:command"。
 * navigation-interface 验证通常使用 "none"，并依据算法返回的 ALIGNMENT_END 自动切换；
 * 该计划主要供其他试验在对准完成后按绝对时间发出后续命令。
 */
std::vector<std::pair<double, NAVI_PHASE_COMMAND>> phase_schedule(const std::string& text) {
    std::vector<std::pair<double, NAVI_PHASE_COMMAND>> schedule;
    if (text == "none") return schedule;
    std::istringstream entries(text);
    for (std::string entry; std::getline(entries, entry, ',');) {
        const auto split = entry.find(':');
        if (split == std::string::npos) throw std::runtime_error("invalid phase schedule: " + entry);
        schedule.emplace_back(std::stod(entry.substr(0, split)),
                              static_cast<NAVI_PHASE_COMMAND>(std::stoi(entry.substr(split + 1))));
    }
    return schedule;
}

/*
 * 读取一个纯数值 TSV 行。表头无法解析成 double，因此 row 为空并被跳过。
 * count 是当前数据契约要求的最少列数；允许尾部增加诊断或健康状态字段。
 */
bool read_row(std::ifstream& stream, std::vector<double>& row, std::size_t count) {
    row.clear();
    std::string line;
    while (std::getline(stream, line)) {
        if (line.empty()) continue;
        std::istringstream parser(line);
        double value;
        while (parser >> value) row.push_back(value);
        if (row.empty()) continue;  // header
        if (row.size() < count) throw std::runtime_error("input row has too few columns");
        return true;
    }
    return false;
}

// 使用与项目一致的 CGCS2000/WGS-84 级椭球常数，将 BLH 转为地心地固坐标。
void blh_to_ecef(double lat, double lon, double alt, double out[3]) {
    constexpr double re = 6378137.0;
    constexpr double f = 1.0 / 298.257222101;
    constexpr double e2 = 2.0 * f - f * f;
    const double n = re / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
    out[0] = (n + alt) * std::cos(lat) * std::cos(lon);
    out[1] = (n + alt) * std::cos(lat) * std::sin(lon);
    out[2] = (n * (1.0 - e2) + alt) * std::sin(lat);
}

// 把局部 ENU 速度旋转到 ECEF。纬度和经度均为弧度。
void enu_velocity_to_ecef(double lat, double lon, const double enu[3], double out[3]) {
    out[0] = -std::sin(lon) * enu[0] - std::sin(lat) * std::cos(lon) * enu[1]
             + std::cos(lat) * std::cos(lon) * enu[2];
    out[1] = std::cos(lon) * enu[0] - std::sin(lat) * std::sin(lon) * enu[1]
             + std::cos(lat) * std::sin(lon) * enu[2];
    out[2] = std::cos(lat) * enu[1] + std::sin(lat) * enu[2];
}

/*
 * 将统一真值文件中的 BLH+ENU 映射为算法所配置的 GNSS 输入格式。
 * 文件前七列固定为 lat, lon, alt, ve, vn, vu, time；这里只改变传给算法的表达形式，
 * 不改变物理量。健康字段从第八列开始，由调用方决定是否强制存在。
 */
void populate_gnss(GNSS_DATA& gnss, const std::vector<double>& row, int format) {
    const double enu[3] = {row[3], row[4], row[5]};
    if (format == ENU_ONE) {
        std::copy_n(row.data(), 3, gnss.Gps_Pos);
        std::copy_n(enu, 3, gnss.Gps_Vel);
    } else if (format == ECEF_TWO) {
        blh_to_ecef(row[0], row[1], row[2], gnss.Gps_Pos);
        enu_velocity_to_ecef(row[0], row[1], enu, gnss.Gps_Vel);
    } else if (format == BLH_VXYZ) {
        std::copy_n(row.data(), 3, gnss.Gps_Pos);
        enu_velocity_to_ecef(row[0], row[1], enu, gnss.Gps_Vel);
    } else { // PXYZ_VENU: generated runs use ECEF position with ENU velocity.
        blh_to_ecef(row[0], row[1], row[2], gnss.Gps_Pos);
        std::copy_n(enu, 3, gnss.Gps_Vel);
    }
    // Columns after time are explicit receiver-health inputs. Older seven-column
    // files retain the historical healthy defaults.
    gnss.H_dop = row.size() > 7 ? row[7] : 1.0;
    gnss.V_dop = row.size() > 8 ? row[8] : 1.0;
    gnss.P_dop = row.size() > 9 ? row[9] : 1.0;
    gnss.SatsNum = static_cast<unsigned char>(row.size() > 10 ? row[10] : 8);
    gnss.LCT_flg = static_cast<bool_t>(row.size() > 11 ? row[11] != 0.0 : true);
    gnss.Pulse_flg = static_cast<bool_t>(row.size() > 12 ? row[12] != 0.0 : true);
    gnss.Data_flg = static_cast<bool_t>(row.size() > 13 ? row[13] != 0.0 : true);
}

// 将枚举转换成稳定的文本标签，便于人读、绘图和回归测试，而非依赖枚举数值猜阶段。
const char* phase_name(NAVI_PHASE_RESPONSE phase) {
    switch (phase) {
        case ALIGNMENT_ING: return "alignment";
        case ALIGNMENT_END: return "alignment_end";
        case PRESINS_ING: return "pre_sins";
        case SINS_ING: return "sins";
        case INAV_ING: return "integrated";
        case WAITTING_MASTER: return "waiting_master";
        case PRECISION_KEEPING: return "precision_keeping";
        default: return "error";
    }
}

int run(const std::string& config_path) {
    // 一次运行只读取一份配置快照，并同时打开四路输入、主输出和可选调用轨迹。
    const Values cfg = read_config(config_path);
    std::ifstream imu(scalar<std::string>(cfg, "imu_path"));
    std::ifstream truth(scalar<std::string>(cfg, "truth_path"));
    std::ifstream gnss(scalar<std::string>(cfg, "gnss_path"));
    std::ifstream master(scalar<std::string>(cfg, "master_path"));
    std::ofstream output(scalar<std::string>(cfg, "output_path"));
    std::ofstream trace;
    if (cfg.count("call_trace_path")) trace.open(scalar<std::string>(cfg, "call_trace_path"));
    if (!imu || !truth || !gnss || !master || !output)
        throw std::runtime_error("failed to open one or more input/output files");

    /*
     * 组装算法初始化参数。值初始化保证未显式赋值的保留字段为零；频率、对准时长、
     * 坐标格式和杆臂全部来自配置，不在驱动器中偷偷采用试验专用值。
     */
    INITPARAMS params{};
    params.Freq_IMU = scalar<unsigned>(cfg, "imu_hz");
    params.Freq_timeupdate = scalar<unsigned>(cfg, "time_update_hz");
    params.Freq_meaupdate = scalar<unsigned>(cfg, "gnss_hz");
    params.Freq_master_update = scalar<unsigned>(cfg, "master_hz");
    params.Duration_CA = scalar<unsigned>(cfg, "coarse_duration_s");
    params.Duration_FA = scalar<unsigned>(cfg, "fine_duration_s");
    params.Duration_TA = scalar<unsigned>(cfg, "transfer_duration_s");
    params.AlignMode = static_cast<ALIGN_MODE>(scalar<int>(cfg, "alignment"));
    params.Imu_Data_Mode = static_cast<IMU_DATA_MODE>(scalar<int>(cfg, "imu_axes"));
    params.Fix_mode = static_cast<FIX_MODE>(scalar<int>(cfg, "fix_mode"));
    params.Gps_Data_Mode = static_cast<GPS_DATA_MODE>(scalar<int>(cfg, "gnss_format"));
    params.Pulse_Data_Trigger_Mode = static_cast<PULSE_DATA_TRIGGER_MODE>(scalar<int>(cfg, "trigger"));
    const auto receiver_arm = triple(cfg, "receiver_lever_arm_m");
    const auto master_arm = triple(cfg, "master_lever_arm_m");
    std::copy(receiver_arm.begin(), receiver_arm.end(), params.level_arm_reciver);
    std::copy(master_arm.begin(), master_arm.end(), params.level_arm_master);

    // 算法仅初始化一次。internal 在全部样本间连续保存，禁止逐段或逐阶段重置。
    INTERNAL internal{};
    NAVI_INPUT input{};
    NAVI_OUTPUT nav_output{};
    if (!initial_navigation(&params, &internal)) throw std::runtime_error("algorithm initialization failed");
    /*
     * Avp0 是对准接口使用的初值：[姿态3, ENU速度3, BLH位置3]。
     * Origin_Gsys_BLHA 是算法局部参考原点，第四项为原点方位角。
     */
    const auto avp0 = triple(cfg, "avp0_att_rad");
    const auto vel0 = triple(cfg, "avp0_velocity_mps");
    const auto pos0 = triple(cfg, "avp0_position");
    std::copy(avp0.begin(), avp0.end(), input.Avp0);
    std::copy(vel0.begin(), vel0.end(), input.Avp0 + 3);
    std::copy(pos0.begin(), pos0.end(), input.Avp0 + 6);
    const auto origin = triple(cfg, "origin_blh");
    std::copy(origin.begin(), origin.end(), input.Origin_Gsys_BLHA);
    input.Origin_Gsys_BLHA[3] = scalar<double>(cfg, "origin_azimuth_rad");
    input.phase_command = ALIGNMENT_ONE;

    /*
     * 验收开关只约束驱动行为，不修改算法：
     * - imu_is_increment 决定文件值是否需要乘采样频率转为接口所需的率；
     * - require_alignment_end 要求算法确实报告对准完成；
     * - require_post_response_next 要求下一拍进入指定导航阶段；
     * - require_health_columns 禁止旧式七列 GNSS 文件以默认健康值蒙混过关。
     */
    const bool imu_is_increment = scalar<int>(cfg, "imu_is_increment") != 0;
    const auto post_alignment = static_cast<NAVI_PHASE_COMMAND>(scalar<int>(cfg, "post_alignment_phase"));
    const bool require_alignment_end = cfg.count("require_alignment_end")
        && scalar<int>(cfg, "require_alignment_end") != 0;
    const bool require_health_columns = cfg.count("require_health_columns")
        && scalar<int>(cfg, "require_health_columns") != 0;
    const bool disable_gnss_after_alignment = cfg.count("disable_gnss_after_alignment")
        && scalar<int>(cfg, "disable_gnss_after_alignment") != 0;
    const bool require_post_response_next = !cfg.count("require_post_response_next")
        || scalar<int>(cfg, "require_post_response_next") != 0;
    if (require_alignment_end && post_alignment != INAV_FOU && post_alignment != SINS_THR)
        throw std::runtime_error("verification requires SINS or integrated navigation after alignment");
    const auto schedule = phase_schedule(scalar<std::string>(cfg, "phase_schedule"));
    const bool schedule_relative_to_alignment = cfg.count("phase_schedule_relative")
        && scalar<int>(cfg, "phase_schedule_relative") != 0;
    std::size_t schedule_index = 0;
    // GNSS 与主惯导文件按 IMU 频率逐行对齐保存，但仅在各自更新周期向算法置有效标志。
    const unsigned gnss_period = params.Freq_IMU / params.Freq_meaupdate;
    const unsigned master_period = params.Freq_IMU / params.Freq_master_update;
    const unsigned gnss_delay = scalar<unsigned>(cfg, "gnss_delay_samples");
    const unsigned master_delay = scalar<unsigned>(cfg, "master_delay_samples");
    /*
     * 延迟以“传感器更新次数”为队列深度实现。零延迟时，新样本入队后立即出队；延迟 N
     * 时，必须积累到 N+1 个更新才向算法交付最早一项。这里不复制首项填充延迟区间。
     */
    std::vector<std::vector<double>> gnss_queue, master_queue;
    std::vector<double> imu_row, truth_row, gnss_row, master_row;

    /*
     * navigation.tsv 是算法状态证据：AVP、阶段/错误码、计数器、内部补偿、滤波状态和
     * 对角协方差。Inseb/Insdb 仅从 internal 读取并输出，绝不由驱动器反馈或清零。
     */
    output << "time_s\tpitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m"
              "\tphase\tphase_code\terror_code\tcounter_sins\tcounter_kal\tcommand_code"
              "\tinseb_x\tinseb_y\tinseb_z\tinsdb_x\tinsdb_y\tinsdb_z";
    for (int index = 0; index < 15; ++index) output << "\tstate_" << index;
    for (int index = 0; index < 15; ++index) output << "\tcovariance_" << index;
    output << '\n';
    output << std::setprecision(15);
    /*
     * call_trace.tsv 记录 main_navigation 每次调用实际看到的输入。它和 navigation.tsv
     * 分开保存，使验证程序能够发现重复换算、错轴、更新标志错误或阶段命令提前切换。
     */
    if (trace) {
        trace << "sample\ttime_s\tcommand_code\timu_data_flag"
                 "\timu_omg_x\timu_omg_y\timu_omg_z\timu_acc_x\timu_acc_y\timu_acc_z"
                 "\tgnss_update_flag\tgnss_pos_x\tgnss_pos_y\tgnss_pos_z"
                 "\tgnss_vel_x\tgnss_vel_y\tgnss_vel_z\tmaster_update_flag"
                 "\tmaster_pitch\tmaster_roll\tmaster_yaw\tmaster_ve\tmaster_vn\tmaster_vu"
                 "\tmaster_lat\tmaster_lon\tmaster_alt"
                 "\tavp0_pitch\tavp0_roll\tavp0_yaw\tavp0_ve\tavp0_vn\tavp0_vu"
                 "\tavp0_lat\tavp0_lon\tavp0_alt\tphase_response\terror_code\n";
        trace << std::setprecision(15);
    }
    std::uint64_t sample = 0;
    std::uint64_t alignment_end_sample = 0;
    double alignment_end_time_s = 0.0;
    std::uint64_t navigation_sample = 0;
    double previous_time_s = -1.0;
    // 四路流锁步推进；循环体对应且仅对应一次 main_navigation 调用。
    while (read_row(imu, imu_row, 7) && read_row(truth, truth_row, 10)
           && read_row(gnss, gnss_row, require_health_columns ? 14 : 7)
           && read_row(master, master_row, 10)) {
        ++sample;
        /*
         * IMU 时间为本拍权威时间标签。其他三路必须在 1e-8 s 内相同，并且全局时间严格
         * 递增；驱动器拒绝静默截断、重排或用最近值代替错位样本。
         */
        const double time_s = imu_row[6];
        if (!std::isfinite(time_s) || !std::isfinite(truth_row[9])
            || !std::isfinite(gnss_row[6]) || !std::isfinite(master_row[9])
            || std::abs(time_s - truth_row[9]) > 1e-8
            || std::abs(time_s - gnss_row[6]) > 1e-8
            || std::abs(time_s - master_row[9]) > 1e-8)
            throw std::runtime_error("input streams have misaligned or invalid timestamps");
        if (sample > 1 && time_s <= previous_time_s)
            throw std::runtime_error("input timestamps must be strictly increasing");
        previous_time_s = time_s;
        for (const double value : imu_row) {
            if (!std::isfinite(value)) throw std::runtime_error("non-finite IMU input");
        }
        for (const double value : gnss_row) {
            if (!std::isfinite(value)) throw std::runtime_error("non-finite GNSS input");
        }
        for (const double value : master_row) {
            if (!std::isfinite(value)) throw std::runtime_error("non-finite master input");
        }
        // 显式计划不得绕过对准完成事件，否则会破坏阶段证据的因果关系。
        if (!schedule_relative_to_alignment && schedule_index < schedule.size()
            && time_s >= schedule[schedule_index].first && alignment_end_sample == 0)
            throw std::runtime_error("scheduled navigation switch precedes alignment completion");
        while (schedule_index < schedule.size() && alignment_end_sample != 0
               && time_s >= schedule[schedule_index].first
                   + (schedule_relative_to_alignment ? alignment_end_time_s : 0.0)) {
            input.phase_command = schedule[schedule_index].second;
            ++schedule_index;
        }
        /*
         * 轨迹文件保存单拍增量 Δθ、Δv；算法接口字段名虽为 OmgXYZ/AccXYZ，实际约定为
         * 角速度和比力，因此乘 Freq_IMU (=1/dt)。若配置声明文件已是率，则 scale=1。
         */
        const double scale = imu_is_increment ? params.Freq_IMU : 1.0;
        for (int axis = 0; axis < 3; ++axis) {
            input.Imu.OmgXYZ[axis] = imu_row[axis] * scale;
            input.Imu.AccXYZ[axis] = imu_row[axis + 3] * scale;
        }
        // 每拍开始先清除低频传感器有效标志，防止一个更新被算法重复消费多拍。
        input.Imu.Data_flg = 1;
        input.Gnss.Data_flg = input.Gnss.Pulse_flg = input.Gnss.LCT_flg = 0;
        input.master.data_update_flg = 0;
        // 到达 GNSS 更新拍后入队；只有真正出队时 populate_gnss 才会将 Data_flg 置位。
        if (sample % gnss_period == 0) gnss_queue.push_back(gnss_row);
        if (gnss_queue.size() > gnss_delay) {
            populate_gnss(input.Gnss, gnss_queue.front(), params.Gps_Data_Mode);
            gnss_queue.erase(gnss_queue.begin());
        }
        if (alignment_end_sample != 0
            && (disable_gnss_after_alignment || input.phase_command == SINS_THR))
            input.Gnss.Data_flg = input.Gnss.Pulse_flg = input.Gnss.LCT_flg = 0;
        // 主惯导同样按独立周期和独立延迟队列更新。
        if (sample % master_period == 0) master_queue.push_back(master_row);
        if (master_queue.size() > master_delay) {
            const auto row = master_queue.front();
            master_queue.erase(master_queue.begin());
            std::copy_n(row.data(), 3, input.master.att_enu2rfu_312);
            std::copy_n(row.data() + 3, 3, input.master.Venu);
            input.master.lat = row[6]; input.master.lon = row[7]; input.master.alt = row[8];
            input.master.data_update_flg = 1;
        }
        /*
         * 在调用前冻结命令和更新标志，用于记录“算法实际收到什么”。main_navigation
         * 可能修改输入结构中的标志，因此轨迹证据不能在调用后才读取这些值。
         */
        const auto command = input.phase_command;
        const auto gnss_update_flag = input.Gnss.Data_flg;
        const auto master_update_flag = input.master.data_update_flg;
        const NAVI_PHASE_RESPONSE phase = main_navigation(&input, &nav_output, &internal);
        // 先写实际调用轨迹，再处理响应触发的下一拍命令切换。
        if (trace) {
            trace << sample << '\t' << time_s << '\t' << static_cast<int>(command) << '\t'
                  << static_cast<int>(input.Imu.Data_flg);
            for (double value : input.Imu.OmgXYZ) trace << '\t' << value;
            for (double value : input.Imu.AccXYZ) trace << '\t' << value;
            trace << '\t' << static_cast<int>(gnss_update_flag);
            for (double value : input.Gnss.Gps_Pos) trace << '\t' << value;
            for (double value : input.Gnss.Gps_Vel) trace << '\t' << value;
            trace << '\t' << static_cast<int>(master_update_flag);
            for (double value : input.master.att_enu2rfu_312) trace << '\t' << value;
            for (double value : input.master.Venu) trace << '\t' << value;
            trace << '\t' << input.master.lat << '\t' << input.master.lon << '\t'
                  << input.master.alt;
            for (double value : input.Avp0) trace << '\t' << value;
            trace << '\t' << phase_name(phase) << '\t'
                  << static_cast<int>(nav_output.Error_Code) << '\n';
        }
        /*
         * ALIGNMENT_END 所在拍仍使用 ALIGNMENT_ONE；收到响应后只修改下一拍命令。
         * 这样可明确验证“对准结束后的下一拍进入纯惯导或组合导航”，没有同拍抢跑。
         */
        if (phase == ALIGNMENT_END && alignment_end_sample == 0) {
            alignment_end_sample = sample;
            alignment_end_time_s = time_s;
            input.phase_command = post_alignment;
        }
        // 只记录第一次出现的预期导航响应，用于末尾检查是否恰好紧随 ALIGNMENT_END。
        const bool expected_navigation =
            (post_alignment == INAV_FOU && phase == INAV_ING)
            || (post_alignment == SINS_THR && phase == SINS_ING);
        if (expected_navigation && navigation_sample == 0) navigation_sample = sample;
        // 输出算法本拍结束后的状态；真值不参与算法状态计算，只用于外部误差分析。
        output << time_s << '\t' << internal.SINSdata.Att[0] << '\t' << internal.SINSdata.Att[1]
               << '\t' << internal.SINSdata.Att[2] << '\t' << internal.SINSdata.Venu[0]
               << '\t' << internal.SINSdata.Venu[1] << '\t' << internal.SINSdata.Venu[2]
               << '\t' << internal.SINSdata.Lat << '\t' << internal.SINSdata.Lon
               << '\t' << internal.SINSdata.Alt << '\t' << phase_name(phase) << '\t'
               << static_cast<int>(phase) << '\t' << static_cast<int>(nav_output.Error_Code)
               << '\t' << nav_output.Counter_sins << '\t' << nav_output.Counter_kal
               << '\t' << static_cast<int>(command);
        for (double value : internal.SINSdata.Inseb) output << '\t' << value;
        for (double value : internal.SINSdata.Insdb) output << '\t' << value;
        /*
         * 对准阶段输出传递对准滤波器，导航阶段输出导航滤波器。两者均固定导出 15 个
         * 状态及 15 个对角协方差，便于用统一表结构画图；非对角项不在此证据表展开。
         */
        const bool transfer = phase == ALIGNMENT_ING || phase == ALIGNMENT_END;
        for (int index = 0; index < 15; ++index) {
            output << '\t' << (transfer ? internal.trans_align.Xk[index]
                                       : internal.NaviKfMat.Xk[index]);
        }
        for (int index = 0; index < 15; ++index) {
            output << '\t' << (transfer ? internal.trans_align.Pxx[index * 15 + index]
                                       : internal.NaviKfMat.Pxx[index * 15 + index]);
        }
        output << '\n';
    }
    /*
     * 末尾验收关注调用完整性和阶段契约，不在驱动器内判定导航精度。精度阈值属于上层
     * 分析，避免把“文件读完且接口正确”错误地等同为“工程指标合格”。
     */
    if (sample == 0) throw std::runtime_error("no input samples were processed");
    if (cfg.count("expected_samples") && sample != scalar<unsigned>(cfg, "expected_samples"))
        throw std::runtime_error("input ended before the expected sample count");
    if (require_alignment_end) {
        if (alignment_end_sample == 0) throw std::runtime_error("ALIGNMENT_END was not returned");
        if (require_post_response_next && navigation_sample != alignment_end_sample + 1)
            throw std::runtime_error("navigation did not begin on the next sample");
    }
    std::cerr << "processed " << sample << " samples\n";
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    try {
        // 保持单一、可复现入口：每次进程只执行一份 driver.conf。
        if (argc != 2) throw std::runtime_error("usage: sins_driver DRIVER_CONFIG");
        return run(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << "sins_driver: " << error.what() << '\n';
        return 2;
    }
}
