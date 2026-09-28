#include "navigation_wrapper.h"
#include "navi_algorithm.h"
#include <algorithm>
#include <limits>

namespace {
void snapshot(const SINS_DATA& s, double* dest) {
    std::copy_n(s.Att, 3, dest);
    std::copy_n(s.Venu, 3, dest + 3);
    dest[6] = s.Lat;
    dest[7] = s.Lon;
    dest[8] = s.Alt;
}
}

int run_navigation_trial(
    const double* p, const double* avp, const double* origin,
    int after_alignment, std::int64_t m, const std::int64_t* switches,
    std::int64_t* results, std::int64_t n, const double* imu,
    const double* master, const double* gnss, const std::uint8_t* master_valid,
    const std::uint8_t* gnss_valid, double* values, std::int64_t* flags, double* event) {
    INITPARAMS init{};
    init.Freq_IMU = static_cast<unsigned int>(p[0]);
    init.Freq_timeupdate = static_cast<unsigned int>(p[1]);
    init.Freq_meaupdate = static_cast<unsigned int>(p[2]);
    init.Freq_master_update = static_cast<unsigned int>(p[3]);
    init.Duration_CA = static_cast<unsigned int>(p[4]);
    init.Duration_FA = static_cast<unsigned int>(p[5]);
    init.Duration_TA = static_cast<unsigned int>(p[6]);
    std::copy_n(p + 7, 3, init.level_arm_reciver);
    std::copy_n(p + 10, 3, init.level_arm_master);
    init.AlignMode = static_cast<ALIGN_MODE>(static_cast<int>(p[13]));
    init.Imu_Data_Mode = static_cast<IMU_DATA_MODE>(static_cast<int>(p[14]));
    init.Fix_mode = static_cast<FIX_MODE>(static_cast<int>(p[15]));
    init.Gps_Data_Mode = static_cast<GPS_DATA_MODE>(static_cast<int>(p[16]));
    init.Pulse_Data_Trigger_Mode = static_cast<PULSE_DATA_TRIGGER_MODE>(static_cast<int>(p[17]));
    INTERNAL state{};
    NAVI_INPUT input{};
    NAVI_OUTPUT output{};
    std::copy_n(avp, 9, input.Avp0);
    std::copy_n(origin, 4, input.Origin_Gsys_BLHA);
    input.phase_command = ALIGNMENT_ONE;
    input.Gnss.H_dop = input.Gnss.V_dop = input.Gnss.P_dop = 1.0;
    input.Gnss.SatsNum = 8;
    const int initialized = initial_navigation(&init, &state);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::fill_n(event, 14, nan);
    event[0] = -1;
    for (std::int64_t j = 0; j < m; ++j) {
        results[2*j] = switches[3*j] == 0 ? switches[3*j+1] : -1;
        results[2*j+1] = 0;
    }
    std::int64_t aligned = -1;
    for (std::int64_t k = 0; k < n; ++k) {
        const auto sample = k + 1;
        const bool after = aligned >= 1 && sample == aligned + 1;
        if (after) input.phase_command = static_cast<NAVI_PHASE_COMMAND>(after_alignment);
        int due = 0;
        for (std::int64_t j = 0; j < m; ++j) {
            if (switches[3*j] == 1 && aligned >= 1)
                results[2*j] = aligned + switches[3*j+1];
            if (results[2*j+1] == 0 && results[2*j] == sample) ++due;
        }
        for (std::int64_t j = 0; j < m; ++j) {
            if (results[2*j+1] != 0 || results[2*j] != sample) continue;
            if (aligned < 1) results[2*j+1] = 2;
            else if (after || due > 1) results[2*j+1] = 3;
            else {
                input.phase_command = static_cast<NAVI_PHASE_COMMAND>(switches[3*j+2]);
                results[2*j+1] = 1;
            }
        }
        input.Imu.Data_flg = 1;
        for (int axis = 0; axis < 3; ++axis) {
            input.Imu.OmgXYZ[axis] = imu[7*k+axis] * init.Freq_IMU;
            input.Imu.AccXYZ[axis] = imu[7*k+3+axis] * init.Freq_IMU;
        }
        input.master.data_update_flg = master_valid[k];
        if (master_valid[k]) {
            std::copy_n(master + 10*k, 3, input.master.att_enu2rfu_312);
            std::copy_n(master + 10*k+3, 3, input.master.Venu);
            input.master.lat = master[10*k+6];
            input.master.lon = master[10*k+7];
            input.master.alt = master[10*k+8];
        }
        input.Gnss.LCT_flg = gnss_valid[k];
        input.Gnss.Pulse_flg = input.Gnss.Data_flg =
            init.Pulse_Data_Trigger_Mode == EXTERNEL_ONE ? gnss_valid[k] : 0;
        if (gnss_valid[k]) {
            std::copy_n(gnss + 7*k, 3, input.Gnss.Gps_Vel);
            std::copy_n(gnss + 7*k+3, 3, input.Gnss.Gps_Pos);
        }
        auto* f = flags + 11*k;
        auto* v = values + 24*k;
        f[0] = input.phase_command;
        const auto response = main_navigation(&input, &output, &state);
        f[1] = response;
        f[2] = state.NaviKfMat.Error_Code;
        bool written = response == SINS_ING || response == INAV_ING;
#ifdef lat_is_available_in_alignment
        written = written || response == ALIGNMENT_END;
#endif
        f[3] = written;
        f[4] = 1;
        f[5] = master_valid[k];
        f[6] = gnss_valid[k];
        f[7] = state.SINSdata.Num_SINS;
        f[8] = state.NaviKfMat.Kalman_total_Cnt;
        f[9] = state.NaviKfMat.Pulse_Cnt;
        f[10] = state.NaviKfMat.Data_Cnt;
        snapshot(state.SINSdata, v);
        std::fill_n(v + 9, 9, nan);
        if (written) {
            std::copy_n(output.Att.ENUtoRFU_312, 3, v + 9);
            std::copy_n(output.Avp_n.Vel, 3, v + 12);
            std::copy_n(output.Avp_n.Pos, 3, v + 15);
        }
        std::copy_n(state.SINSdata.Inseb, 3, v + 18);
        std::copy_n(state.SINSdata.Insdb, 3, v + 21);
        if (response == ALIGNMENT_END && aligned < 1) {
            aligned = sample;
            event[0] = static_cast<double>(sample);
            event[1] = imu[7*k+6];
            std::copy_n(state.SINSdata.Att, 3, event + 2);
            snapshot(state.SINSdata, event + 5);
        }
    }
    for (std::int64_t j = 0; j < m; ++j) {
        if (switches[3*j] == 1 && aligned >= 1)
            results[2*j] = aligned + switches[3*j+1];
        if (results[2*j+1] != 0) continue;
        results[2*j+1] = results[2*j] < 0 ? 5 :
            (results[2*j] < 1 || results[2*j] > n ? 4 : 6);
    }
    return initialized;
}
