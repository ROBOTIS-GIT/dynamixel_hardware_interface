// Copyright 2026 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Woojin Wie

#ifndef DYNAMIXEL_HARDWARE_INTERFACE__INTERFACE_MAPPING_HPP_
#define DYNAMIXEL_HARDWARE_INTERFACE__INTERFACE_MAPPING_HPP_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace dynamixel_hardware_interface
{

typedef struct HandlerVarType_
{
  uint8_t id{};
  uint8_t comm_id{};  // Physical device ID on the bus.
  std::string name;
  std::vector<std::string> interface_name_vec;
  std::vector<std::shared_ptr<double>> value_ptr_vec;
} HandlerVarType;

namespace detail
{

// Recovery must preserve the handles bound to each matrix column.
class TransmissionMapping
{
public:
  void bind(
    const std::vector<HandlerVarType> & outputs,
    const std::vector<HandlerVarType> & inputs,
    const std::vector<std::vector<double>> & matrix,
    const std::unordered_map<std::string, std::vector<std::string>> & aliases,
    const std::string & conversion_name,
    const std::string & conversion_interface)
  {
    rows_.clear();
    terms_.clear();
    for (size_t i = 0; i < matrix.size(); ++i) {
      const auto & output = outputs.at(i);
      for (size_t k = 0; k < output.interface_name_vec.size(); ++k) {
        const auto & name = output.interface_name_vec[k];
        const auto match = aliases.find(name);
        if (match == aliases.end()) {continue;}
        for (size_t j = 0; j < matrix[i].size(); ++j) {
          const auto & input = inputs.at(j);
          const auto & names = input.interface_name_vec;
          for (const auto & alias : match->second) {
            const auto it = std::find(names.begin(), names.end(), alias);
            if (it == names.end()) {continue;}
            // Preserve column order and zero-weight terms, including NaN propagation.
            terms_.push_back({input.value_ptr_vec.at(it - names.begin()), matrix[i][j]});
            break;
          }
        }
        const bool convert = !conversion_name.empty() &&
          output.name == conversion_name && name == conversion_interface;
        rows_.push_back({output.value_ptr_vec.at(k), terms_.size(), convert});
      }
    }
  }

  template<typename Convert>
  void apply(Convert convert) const
  {
    size_t j = 0;
    for (const auto & row : rows_) {
      double value = 0.0;
      while (j < row.end) {
        const auto & term = terms_[j++];
        value += term.weight * *term.input;
      }
      *row.output = row.convert ? convert(value) : value;
    }
  }

private:
  struct Term
  {
    std::shared_ptr<const double> input;
    double weight;
  };
  struct Row
  {
    std::shared_ptr<double> output;
    size_t end;
    bool convert;
  };
  std::vector<Term> terms_;
  std::vector<Row> rows_;
};

struct SensorBinding
{
  std::shared_ptr<const double> input;
  std::shared_ptr<double> output;
};

inline std::vector<SensorBinding> bindSensors(
  const std::vector<HandlerVarType> & outputs,
  const std::vector<HandlerVarType> & inputs)
{
  if (inputs.empty() || outputs.empty()) {return {};}
  std::vector<SensorBinding> bindings;
  for (const auto & input : inputs) {
    for (const auto & output : outputs) {
      if (input.name != output.name) {continue;}
      const auto & names = input.interface_name_vec;
      for (size_t j = 0; j < output.interface_name_vec.size(); ++j) {
        const auto it = std::find(names.begin(), names.end(), output.interface_name_vec[j]);
        if (it != names.end()) {
          bindings.push_back(
            {input.value_ptr_vec.at(it - names.begin()), output.value_ptr_vec.at(j)});
        }
      }
    }
  }
  return bindings;
}

}  // namespace detail
}  // namespace dynamixel_hardware_interface

#endif  // DYNAMIXEL_HARDWARE_INTERFACE__INTERFACE_MAPPING_HPP_
