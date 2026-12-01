#include "plugins/generators/common/ros_model_interface.h"

#include <set>
#include <sstream>
#include <stdexcept>

namespace thunder_ns {

const std::map<std::string, std::string>& model_interface_files() {
    static const std::map<std::string, std::string> files = {
        {"msg/Float32Array.msg", "float32[] data\n"},
        {"srv/GetValue.srv", "float32[] input\n---\nfloat32[] value\n"},
        {"srv/SetValue.srv", "float32[] value\n---\nbool success\nstring message\n"},
    };
    return files;
}

namespace {

std::vector<std::string> selected_names(
    const YAML::Node& raw_selection,
    const std::map<std::string, Function>& functions,
    const std::map<std::string, Parameter>& parameters,
    const std::string& field,
    bool default_all) {
    std::vector<std::string> result;
    if (!raw_selection && default_all) {
        for (const auto& function : functions) result.push_back(function.first);
        for (const auto& parameter : parameters) {
            if (parameter.second.symb_size() != 0) result.push_back(parameter.first);
        }
        return result;
    }
    if (!raw_selection) return result;

    std::set<std::string> seen;
    for (const auto& name : raw_selection.as<std::vector<std::string>>()) {
        if (!functions.count(name) && !parameters.count(name)) {
            throw std::runtime_error(field + " contains unknown robot quantity '" + name + "'.");
        }
        if (parameters.count(name) && parameters.at(name).symb_size() == 0) {
            throw std::runtime_error("Parameter '" + name + "' has no runtime (symbolic) entries and cannot be exposed.");
        }
        if (!seen.insert(name).second) {
            throw std::runtime_error(field + " contains duplicate quantity '" + name + "'.");
        }
        result.push_back(name);
    }
    return result;
}

}  // namespace

ModelInterface parse_model_interface(const YAML::Node& config, const std::map<std::string, Function>& functions,
                                     const std::map<std::string, Parameter>& parameters, const std::string& generator,
                                     bool services_default_all) {
    ModelInterface result;
    result.services = selected_names(config["services"], functions, parameters, generator + ".services", services_default_all);
    result.topics = selected_names(config["topics"], functions, parameters, generator + ".topics", false);
    return result;
}

ModelInterfaceCode model_interface_code(const ModelInterface& interface, const ModelInterfaceTarget& target,
                                        const std::map<std::string, Function>& functions,
                                        const std::map<std::string, Parameter>& parameters) {
    ModelInterfaceCode code;
    if (interface.services.empty() && interface.topics.empty()) return code;
    const std::string& I = target.interfaces;
    const std::string get_type = I + "::srv::GetValue";
    const std::string set_type = I + "::srv::SetValue";
    const std::string array_type = I + "::msg::Float32Array";
    const std::string before_get = target.before_get.empty() ? "" : " " + target.before_get;

    code.includes = "#include <" + I + "/msg/float32_array.hpp>\n#include <" + I + "/srv/get_value.hpp>\n#include <" + I + "/srv/set_value.hpp>\n";
    code.helpers =
        "template<typename Matrix> std::vector<float> flatten_row_major(const Matrix& matrix) {\n"
        "  std::vector<float> values; values.reserve(matrix.rows() * matrix.cols());\n"
        "  for (Eigen::Index row = 0; row < matrix.rows(); ++row) for (Eigen::Index column = 0; column < matrix.cols(); ++column) values.push_back(static_cast<float>(matrix(row, column)));\n"
        "  return values;\n}\n";

    std::ostringstream create, members, publish;
    for (const auto& name : interface.services) {
        if (functions.count(name)) {
            const Function& function = functions.at(name);
            int input_size = 0;
            for (const auto& argument : function.explicit_args) input_size += argument.size();
            create << "    get_" << name << "_service_ = " << target.node << "create_service<" << get_type << ">(\"" << target.prefix << "get_" << name
                   << "\", [this](const std::shared_ptr<" << get_type << "::Request> request, std::shared_ptr<" << get_type << "::Response> response) {\n"
                   << "      if (request->input.size() != " << input_size << ") { RCLCPP_WARN(" << target.logger << ", \"get_" << name
                   << " expects " << input_size << " explicit input values\"); return; }\n";
            int offset = 0;
            for (const auto& argument : function.explicit_args) {
                create << "      Eigen::Matrix<double, " << argument.size() << ", 1> " << argument.name << ";\n"
                       << "      for (std::size_t index = 0; index < " << argument.size() << "; ++index) " << argument.name
                       << "(index) = request->input[" << offset << " + index];\n";
                offset += argument.size();
            }
            if (!target.before_get.empty()) create << "     " << before_get << "\n";
            create << "      const auto result = " << target.robot << ".get_" << name << "(";
            for (std::size_t index = 0; index < function.explicit_args.size(); ++index) {
                if (index) create << ", ";
                create << function.explicit_args[index].name;
            }
            create << "); response->value = flatten_row_major(result);\n    });\n";
            members << "  rclcpp::Service<" << get_type << ">::SharedPtr get_" << name << "_service_;\n";
        } else if (parameters.count(name)) {
            const int size = parameters.at(name).symb_size();
            create << "    get_" << name << "_service_ = " << target.node << "create_service<" << get_type << ">(\"" << target.prefix << "get_" << name
                   << "\", [this](const std::shared_ptr<" << get_type << "::Request>, std::shared_ptr<" << get_type << "::Response> response) {"
                   << before_get << " const auto value = " << target.robot << ".get_" << name
                   << "(); response->value.assign(value.data(), value.data() + " << size << "); });\n";
            members << "  rclcpp::Service<" << get_type << ">::SharedPtr get_" << name << "_service_;\n";
            if (target.read_only.count(name)) continue;
            const std::string set = target.set_parameter ? target.set_parameter(name, size)
                                                         : target.robot + ".set_" + name + "(value); response->success = true;";
            create << "    set_" << name << "_service_ = " << target.node << "create_service<" << set_type << ">(\"" << target.prefix << "set_" << name
                   << "\", [this](const std::shared_ptr<" << set_type << "::Request> request, std::shared_ptr<" << set_type << "::Response> response) {\n"
                   << "      if (request->value.size() != " << size << ") { response->success = false; response->message = \"Expected " << size << " values\"; return; }\n"
                   << "      Eigen::Matrix<double, " << size << ", 1> value; for (std::size_t index = 0; index < " << size << "; ++index) value(index) = request->value[index];\n"
                   << "      " << set << "\n    });\n";
            members << "  rclcpp::Service<" << set_type << ">::SharedPtr set_" << name << "_service_;\n";
        } else {
            throw std::runtime_error("Internal error: unknown quantity '" + name + "' in the model services.");
        }
    }

    for (const auto& name : interface.topics) {
        create << "    " << name << "_publisher_ = " << target.node << "create_publisher<" << array_type << ">(\"" << target.prefix << name << "\", rclcpp::QoS(1));\n";
        publish << "    { " << array_type << " message;";
        if (functions.count(name)) publish << " const auto value = " << target.robot << ".get_" << name << "(); message.data = flatten_row_major(value);";
        else publish << " const auto value = " << target.robot << ".get_" << name << "(); message.data.assign(value.data(), value.data() + " << parameters.at(name).symb_size() << ");";
        publish << " " << name << "_publisher_->publish(message); }\n";
        members << "  rclcpp::Publisher<" << array_type << ">::SharedPtr " << name << "_publisher_;\n";
    }
    code.create = create.str();
    code.members = members.str();
    code.publish = publish.str();
    return code;
}

}  // namespace thunder_ns
