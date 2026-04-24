// 生成时间: 2026-04-08 12:48:44
// params.cpp
#include "rmd_driver/params.h"
namespace Params {
    std::vector<ParamInfo<int>> int_params = {
{ "controller.max_speed",  max_speed,5},
{ "controller.max_angle",  max_angle,30},
};

    std::vector<ParamInfo<double>> double_params = {
{ "controller.yaw_position_p",  yaw_position_p,0.1},
{ "controller.yaw_position_i",  yaw_position_i,0.0},
{ "controller.yaw_position_d",  yaw_position_d,0.001},
{ "controller.pitch_position_p",  pitch_position_p,0.1},
{ "controller.pitch_position_i",  pitch_position_i,0.0},
{ "controller.pitch_position_d",  pitch_position_d,0.001},
{ "controller.yaw_speed_p",  yaw_speed_p,0.01},
{ "controller.yaw_speed_i",  yaw_speed_i,0.0001},
{ "controller.pitch_speed_p",  pitch_speed_p,0.01},
{ "controller.pitch_speed_i",  pitch_speed_i,0.0001},
{ "controller.yaw_current_p",  yaw_current_p,0.8},
{ "controller.yaw_current_i",  yaw_current_i,0.05},
{ "controller.pitch_current_p",  pitch_current_p,0.8},
{ "controller.pitch_current_i",  pitch_current_i,0.05},
};

    std::vector<ParamInfo<std::string>> string_params = {
};

    std::vector<ParamInfo<bool>> bool_params = {
{ "conroller.use_lidar",  use_lidar,false},
};

    std::vector<ParamInfo<std::vector<int>>> int_vec_params = {
};

    std::vector<ParamInfo<std::vector<double>>> double_vec_params = {
};

    std::vector<ParamInfo<std::vector<std::string>>> string_vec_params = {
};

    std::vector<ParamInfo<std::vector<bool>>> bool_vec_params = {
};
int max_speed= 5;
double yaw_position_p= 0.1;
double yaw_position_i= 0.0;
double yaw_position_d= 0.001;
double pitch_position_p= 0.1;
double pitch_position_i= 0.0;
double pitch_position_d= 0.001;
double yaw_speed_p= 0.01;
double yaw_speed_i= 0.0001;
double pitch_speed_p= 0.01;
double pitch_speed_i= 0.0001;
double yaw_current_p= 0.8;
double yaw_current_i= 0.05;
double pitch_current_p= 0.8;
double pitch_current_i= 0.05;
int max_angle= 30;
bool use_lidar= false;

} // namespace Params
