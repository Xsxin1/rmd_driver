import csv
import os
from pathlib import Path
from datetime import datetime

"""
fomat of csv:
namespace,type,name,default_value
"""

namespace='Params'

params = []
types_pairs = {'int':'int','double':'double','std::string':'string','bool':'bool','std::vector<int>':'int_vec','std::vector<double>':'double_vec','std::vector<std::string>':'string_vec','std::vector<bool>':'bool_vec'}
def read_params(config_file):
    if not os.path.exists(config_file):
        print(f"配置文件不存在: {config_file}")
        return
        
    with open(config_file,'r') as f:
        reader = csv.DictReader(f,delimiter=',',quoting=csv.QUOTE_MINIMAL)
        for row in reader:
            if row['namespace'].startswith('#'):
                continue

            if row['type'] == 'std::string':
                if not row['default_value'].startswith('"'):
                    row['default_value'] = f'"{row["default_value"]}"'
            params.append(row)
    print(params)

def generate_header(output_dir):
    file=os.path.join(output_dir, 'params.h')
    with open(file, 'w') as f:
        f.write(f"""// 生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
// params.h
#ifndef PARAMS_H
#define PARAMS_H

#include <string>
#include <vector>
#include <map>
#include <any>

namespace {namespace} {{

template<typename T>
struct ParamInfo {{
    std::string name;
    T& storage_ref;
    T default_value;
}};\n""")

        f.write('\n')
        for t, name in types_pairs.items():
            f.write(f"extern std::vector<ParamInfo<{t}>> {name}_params;\n")

        f.write('\n')
        for param in params:
            f.write(f"extern {param['type']} {param['name']};\n")

        f.write(f"""
                
}} // namespace {namespace}
#endif // PARAMS_H
""")

        print(f"生成头文件: {os.path.join(output_dir, 'params.h')}")

def generate_source(output_dir,pkg_name):
    with open(os.path.join(output_dir, 'params.cpp'), 'w') as f:
        f.write(f"""// 生成时间: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}
// params.cpp
#include "{pkg_name}/params.h"
namespace Params {{""")
        
        for t, name in types_pairs.items():
            f.write(f"""
    std::vector<ParamInfo<{t}>> {name}_params = {{
""")
            for parm in params:
                if parm['type'] == t:
                    f.write(f"""{{ "{parm['namespace']}.{parm['name']}",  {parm['name']},{parm['default_value']}}},\n""")
            f.write(f"""}};\n""")   

        for param in params:
            f.write(f"{param['type']} {param['name']}= {param['default_value']};\n")

        f.write(f"""
}} // namespace Params
""")
        
        print(f"生成源文件: {os.path.join(output_dir, 'params.cpp')}")

if __name__ == '__main__':
    pkg_path=Path(__file__).parents[1]
    pkg_name = pkg_path.name
    ws_path=Path(__file__).parents[3]
    print(f"pkg_path: {pkg_path}"
          f"\nws_path: {ws_path}")
    read_params(f'{pkg_path}/config/params.csv')
    generate_header(f'{pkg_path}/include/{pkg_name}')
    generate_source(f'{pkg_path}/src',pkg_name)
                

                # 配套ROS2的参数声明和事件回调函数示例代码
'''
    void ::declareParams()
    {
        for (auto &param : Params::int_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref = this->get_parameter(param.name).get_value<int>();
            RCLCPP_INFO(this->get_logger(),
                        "Declared parameter %s with param value %d",
                        param.name.c_str(), param.storage_ref);
        }
        for (auto &param : Params::double_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref = this->get_parameter(param.name).get_value<double>();
            RCLCPP_INFO(this->get_logger(),
                        "Declared parameter %s with param value %f",
                        param.name.c_str(), param.storage_ref);
        }
        for (auto &param : Params::bool_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref = this->get_parameter(param.name).get_value<bool>();
            RCLCPP_INFO(this->get_logger(),
                        "Declared parameter %s with param value %s",
                        param.name.c_str(), param.storage_ref ? "true" : "false");
        }
        for (auto &param : Params::string_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref =
                this->get_parameter(param.name).get_value<std::string>();
            RCLCPP_INFO(this->get_logger(),
                        "Declared parameter %s with param value %s",
                        param.name.c_str(), param.storage_ref.c_str());
        }
        for (auto &param : Params::double_vec_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref =
                this->get_parameter(param.name).get_value<std::vector<double>>();
        }
        for (auto &param : Params::string_vec_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref = this->get_parameter(param.name)
                                    .get_value<std::vector<std::string>>();
        }
        for (auto &param : Params::bool_vec_params)
        {
            this->declare_parameter(param.name, param.default_value);
            param.storage_ref =
                this->get_parameter(param.name).get_value<std::vector<bool>>();
        }
    }

    void ::paramsEventCB(
        const rcl_interfaces::msg::ParameterEvent &event)
    {
        for (const auto &changed_param : event.changed_parameters)
        {
            auto int_it =
                std::find_if(Params::int_params.begin(), Params::int_params.end(),
                             [&changed_param](const auto &param)
                             {
                                 return param.name == changed_param.name;
                             });
            if (int_it != Params::int_params.end())
            {
                int_it->storage_ref = changed_param.value.integer_value;
            }
            auto double_it = std::find_if(
                Params::double_params.begin(), Params::double_params.end(),
                [&changed_param](const auto &param)
                {
                    return param.name == changed_param.name;
                });
            if (double_it != Params::double_params.end())
            {
                double_it->storage_ref = changed_param.value.double_value;
                RCLCPP_INFO(this->get_logger(), "Parameter %s changed to %f",
                            changed_param.name.c_str(),
                            changed_param.value.double_value);
            }
            auto bool_it =
                std::find_if(Params::bool_params.begin(), Params::bool_params.end(),
                             [&changed_param](const auto &param)
                             {
                                 return param.name == changed_param.name;
                             });
            if (bool_it != Params::bool_params.end())
            {
                bool_it->storage_ref = changed_param.value.bool_value;
            }
            auto string_it = std::find_if(
                Params::string_params.begin(), Params::string_params.end(),
                [&changed_param](const auto &param)
                {
                    return param.name == changed_param.name;
                });
            if (string_it != Params::string_params.end())
            {
                string_it->storage_ref = changed_param.value.string_value;
            }
            auto double_vec_it = std::find_if(
                Params::double_vec_params.begin(), Params::double_vec_params.end(),
                [&changed_param](const auto &param)
                {
                    return param.name == changed_param.name;
                });
            if (double_vec_it != Params::double_vec_params.end())
            {
                auto param = this->get_parameter(changed_param.name);
                double_vec_it->storage_ref = param.as_double_array();
            }
            auto string_vec_it = std::find_if(
                Params::string_vec_params.begin(), Params::string_vec_params.end(),
                [&changed_param](const auto &param)
                {
                    return param.name == changed_param.name;
                });
            if (string_vec_it != Params::string_vec_params.end())
            {
                auto param = this->get_parameter(changed_param.name);
                string_vec_it->storage_ref = param.as_string_array();
            }
            auto bool_vec_it = std::find_if(
                Params::bool_vec_params.begin(), Params::bool_vec_params.end(),
                [&changed_param](const auto &param)
                {
                    return param.name == changed_param.name;
                });
            if (bool_vec_it != Params::bool_vec_params.end())
            {
                auto param = this->get_parameter(changed_param.name);
                bool_vec_it->storage_ref = param.as_bool_array();
            }
        }
    }
'''