#ifndef SINS_NAVIGATION_WRAPPER_H
#define SINS_NAVIGATION_WRAPPER_H
#include <cstdint>
#ifdef _WIN32
#define SINS_EXPORT __declspec(dllexport)
#else
#define SINS_EXPORT __attribute__((visibility("default")))
#endif
// Flat C ABI v1. One call per process (native math uses global scratch buffers).
// params[18]: 7 unsigned settings, receiver[3], master[3], 5 enum values.
// switches[M,3]: basis (0 global/1 alignment end), sample offset, command.
// switch_results[M,2]: resolved 1-based sample (-1 unresolved), status:
// 1 executed, 2 before alignment, 3 conflict, 4 out of range, 5 no alignment,
// 6 already elapsed (alignment-relative zero offset).
// values[N,24]: state AVP, output AVP, gyro bias, accel bias.
// flags[N,11]: command, response, error, written, sent IMU/master/GNSS,
//              Num_SINS, Kalman_total_Cnt, Pulse_Cnt, Data_Cnt.
// event[14]: sample, time, attitude[3], state AVP[9]. Missing: -1/NaN.
extern "C" SINS_EXPORT int run_navigation_trial(
    const double* params, const double* avp, const double* origin,
    int after_alignment, std::int64_t switch_count, const std::int64_t* switches,
    std::int64_t* switch_results, std::int64_t count, const double* imu,
    const double* master, const double* gnss, const std::uint8_t* master_valid,
    const std::uint8_t* gnss_valid, double* values, std::int64_t* flags, double* event);
#endif
