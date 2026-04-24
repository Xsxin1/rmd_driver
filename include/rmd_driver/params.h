// 生成时间: 2026-04-08 12:48:44
// params.h
#ifndef PARAMS_H
#define PARAMS_H

#include <string>
#include <vector>
#include <map>
#include <any>

namespace Params {

template<typename T>
struct ParamInfo {
    std::string name;
    T& storage_ref;
    T default_value;
};

extern std::vector<ParamInfo<int>> int_params;
extern std::vector<ParamInfo<double>> double_params;
extern std::vector<ParamInfo<std::string>> string_params;
extern std::vector<ParamInfo<bool>> bool_params;
extern std::vector<ParamInfo<std::vector<int>>> int_vec_params;
extern std::vector<ParamInfo<std::vector<double>>> double_vec_params;
extern std::vector<ParamInfo<std::vector<std::string>>> string_vec_params;
extern std::vector<ParamInfo<std::vector<bool>>> bool_vec_params;

extern int max_speed;
extern double yaw_position_p;
extern double yaw_position_i;
extern double yaw_position_d;
extern double pitch_position_p;
extern double pitch_position_i;
extern double pitch_position_d;
extern double yaw_speed_p;
extern double yaw_speed_i;
extern double pitch_speed_p;
extern double pitch_speed_i;
extern double yaw_current_p;
extern double yaw_current_i;
extern double pitch_current_p;
extern double pitch_current_i;
extern int max_angle;
extern bool use_lidar;

                
} // namespace Params
#endif // PARAMS_H
