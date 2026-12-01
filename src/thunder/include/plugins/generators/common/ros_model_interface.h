#ifndef ROS_MODEL_INTERFACE_H
#define ROS_MODEL_INTERFACE_H

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

#include "utils.h"

namespace thunder_ns {

	/**
	 * @brief Model topics and services of the ROS generators (ros_server_generator, ros_control_generator).
	 *
	 * The same configuration keys and the same generated code in both: services get_<function> (GetValue, the
	 * explicit inputs of the function in `input`), get_<parameter> and set_<parameter> (SetValue), topics
	 * <quantity> (Float32Array). The message types are in the package thunder_<robot>_interfaces
	 * (model_interface_files(), written by write_ros_library_package()).
	 */

	/// msg/srv files of the model interface: path in the package -> content.
	const std::map<std::string, std::string>& model_interface_files();

	/// Robot quantities to expose, from the generator configuration.
	struct ModelInterface {
		std::vector<std::string> services;	///< functions (get) and parameters (get, and set unless read-only)
		std::vector<std::string> topics;	///< published
	};

	/**
	 * @brief Read config["services"] and config["topics"], checked against the robot.
	 *
	 * @param services_default_all without `services`, expose every function and every parameter with symbolic
	 * entries (ros_server_generator); otherwise none
	 * @throws std::runtime_error on unknown or duplicate names, or a parameter without symbolic entries
	 */
	ModelInterface parse_model_interface(const YAML::Node& config, const std::map<std::string, Function>& functions,
	                                     const std::map<std::string, Parameter>& parameters, const std::string& generator,
	                                     bool services_default_all);

	/// Where the generated code goes and what it calls.
	struct ModelInterfaceTarget {
		std::string node;			///< prefix of create_service/create_publisher: "" in an rclcpp::Node, "node->" otherwise
		std::string logger;			///< expression giving the logger
		std::string robot;			///< robot object of the getters and setters
		std::string prefix;			///< prefix of the service and topic names: "<package>/", "~/"
		std::string interfaces;		///< package of the msg/srv types: thunder_<robot>_interfaces
		std::string before_get;		///< statement before every getter of a service (e.g. refresh the robot); may be empty
		std::set<std::string> read_only;	///< parameters with get_ only
		/// code of set_<name>, with `value` (Eigen vector of `size`) and `response` in scope. Empty: robot.set_<name>(value)
		std::function<std::string(const std::string& name, int size)> set_parameter;
	};

	/// Generated C++ snippets.
	struct ModelInterfaceCode {
		std::string includes;	///< #include of the msg/srv headers
		std::string helpers;	///< namespace-scope helpers (flatten_row_major)
		std::string create;		///< creates the services and the publishers (constructor, on_configure)
		std::string publish;	///< publishes every topic once
		std::string members;	///< service and publisher members
	};

	/// The code of `interface` for `target`. All snippets are empty when nothing is exposed.
	ModelInterfaceCode model_interface_code(const ModelInterface& interface, const ModelInterfaceTarget& target,
	                                        const std::map<std::string, Function>& functions,
	                                        const std::map<std::string, Parameter>& parameters);

} // namespace thunder_ns

#endif // ROS_MODEL_INTERFACE_H
