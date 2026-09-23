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

namespace {

using Values = std::unordered_map<std::string, std::string>;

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

std::array<double, 3> triple(const Values& cfg, const std::string& key) {
    std::string value = scalar<std::string>(cfg, key);
    std::replace(value.begin(), value.end(), ',', ' ');
    std::istringstream parser(value);
    std::array<double, 3> output{};
    if (!(parser >> output[0] >> output[1] >> output[2]))
        throw std::runtime_error("invalid triple for " + key);
    return output;
}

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

void blh_to_ecef(double lat, double lon, double alt, double out[3]) {
    constexpr double re = 6378137.0;
    constexpr double f = 1.0 / 298.257222101;
    constexpr double e2 = 2.0 * f - f * f;
    const double n = re / std::sqrt(1.0 - e2 * std::sin(lat) * std::sin(lat));
    out[0] = (n + alt) * std::cos(lat) * std::cos(lon);
    out[1] = (n + alt) * std::cos(lat) * std::sin(lon);
    out[2] = (n * (1.0 - e2) + alt) * std::sin(lat);
}

void enu_velocity_to_ecef(double lat, double lon, const double enu[3], double out[3]) {
    out[0] = -std::sin(lon) * enu[0] - std::sin(lat) * std::cos(lon) * enu[1]
             + std::cos(lat) * std::cos(lon) * enu[2];
    out[1] = std::cos(lon) * enu[0] - std::sin(lat) * std::sin(lon) * enu[1]
             + std::cos(lat) * std::sin(lon) * enu[2];
    out[2] = std::cos(lat) * enu[1] + std::sin(lat) * enu[2];
}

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

    INTERNAL internal{};
    NAVI_INPUT input{};
    NAVI_OUTPUT nav_output{};
    if (!initial_navigation(&params, &internal)) throw std::runtime_error("algorithm initialization failed");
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

    const bool imu_is_increment = scalar<int>(cfg, "imu_is_increment") != 0;
    const auto post_alignment = static_cast<NAVI_PHASE_COMMAND>(scalar<int>(cfg, "post_alignment_phase"));
    const bool require_alignment_end = cfg.count("require_alignment_end")
        && scalar<int>(cfg, "require_alignment_end") != 0;
    const bool require_health_columns = cfg.count("require_health_columns")
        && scalar<int>(cfg, "require_health_columns") != 0;
    const bool require_post_response_next = !cfg.count("require_post_response_next")
        || scalar<int>(cfg, "require_post_response_next") != 0;
    if (require_alignment_end && post_alignment != INAV_FOU && post_alignment != SINS_THR)
        throw std::runtime_error("verification requires SINS or integrated navigation after alignment");
    const auto schedule = phase_schedule(scalar<std::string>(cfg, "phase_schedule"));
    std::size_t schedule_index = 0;
    const unsigned gnss_period = params.Freq_IMU / params.Freq_meaupdate;
    const unsigned master_period = params.Freq_IMU / params.Freq_master_update;
    const unsigned gnss_delay = scalar<unsigned>(cfg, "gnss_delay_samples");
    const unsigned master_delay = scalar<unsigned>(cfg, "master_delay_samples");
    std::vector<std::vector<double>> gnss_queue, master_queue;
    std::vector<double> imu_row, truth_row, gnss_row, master_row;
    output << "time_s\tpitch_rad\troll_rad\tyaw_rad\tve\tvn\tvu\tlat_rad\tlon_rad\talt_m"
              "\tphase\tphase_code\terror_code\tcounter_sins\tcounter_kal\tcommand_code"
              "\tinseb_x\tinseb_y\tinseb_z\tinsdb_x\tinsdb_y\tinsdb_z";
    for (int index = 0; index < 15; ++index) output << "\tstate_" << index;
    for (int index = 0; index < 15; ++index) output << "\tcovariance_" << index;
    output << '\n';
    output << std::setprecision(15);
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
    std::uint64_t navigation_sample = 0;
    double previous_time_s = -1.0;
    while (read_row(imu, imu_row, 7) && read_row(truth, truth_row, 10)
           && read_row(gnss, gnss_row, require_health_columns ? 14 : 7)
           && read_row(master, master_row, 10)) {
        ++sample;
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
        if (schedule_index < schedule.size() && time_s >= schedule[schedule_index].first
            && alignment_end_sample == 0)
            throw std::runtime_error("scheduled navigation switch precedes alignment completion");
        while (schedule_index < schedule.size() && time_s >= schedule[schedule_index].first) {
            input.phase_command = schedule[schedule_index].second;
            ++schedule_index;
        }
        const double scale = imu_is_increment ? params.Freq_IMU : 1.0;
        for (int axis = 0; axis < 3; ++axis) {
            input.Imu.OmgXYZ[axis] = imu_row[axis] * scale;
            input.Imu.AccXYZ[axis] = imu_row[axis + 3] * scale;
        }
        input.Imu.Data_flg = 1;
        input.Gnss.Data_flg = input.Gnss.Pulse_flg = input.Gnss.LCT_flg = 0;
        input.master.data_update_flg = 0;
        if (sample % gnss_period == 0) gnss_queue.push_back(gnss_row);
        if (gnss_queue.size() > gnss_delay) {
            populate_gnss(input.Gnss, gnss_queue.front(), params.Gps_Data_Mode);
            gnss_queue.erase(gnss_queue.begin());
        }
        if (sample % master_period == 0) master_queue.push_back(master_row);
        if (master_queue.size() > master_delay) {
            const auto row = master_queue.front();
            master_queue.erase(master_queue.begin());
            std::copy_n(row.data(), 3, input.master.att_enu2rfu_312);
            std::copy_n(row.data() + 3, 3, input.master.Venu);
            input.master.lat = row[6]; input.master.lon = row[7]; input.master.alt = row[8];
            input.master.data_update_flg = 1;
        }
        const auto command = input.phase_command;
        const auto gnss_update_flag = input.Gnss.Data_flg;
        const auto master_update_flag = input.master.data_update_flg;
        const NAVI_PHASE_RESPONSE phase = main_navigation(&input, &nav_output, &internal);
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
        if (phase == ALIGNMENT_END && alignment_end_sample == 0) {
            alignment_end_sample = sample;
            input.phase_command = post_alignment;
        }
        const bool expected_navigation =
            (post_alignment == INAV_FOU && phase == INAV_ING)
            || (post_alignment == SINS_THR && phase == SINS_ING);
        if (expected_navigation && navigation_sample == 0) navigation_sample = sample;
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
        if (argc != 2) throw std::runtime_error("usage: sins_driver DRIVER_CONFIG");
        return run(argv[1]);
    } catch (const std::exception& error) {
        std::cerr << "sins_driver: " << error.what() << '\n';
        return 2;
    }
}
