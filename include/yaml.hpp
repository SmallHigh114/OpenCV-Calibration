#ifndef TOOLS__YAML_HPP
#define TOOLS__YAML_HPP

#include <iostream>
#include <yaml-cpp/yaml.h>

namespace tools
{
inline YAML::Node load(const std::string & path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::BadFile & e) {
    std::cout << "[YAML] Failed to load file: " << e.what() << std::endl;
    exit(1);
  } catch (const YAML::ParserException & e) {
    std::cout << "[YAML] Parser error: " << e.what() << std::endl;
    exit(1);
  }
}

template <typename T>
inline T read(const YAML::Node & yaml, const std::string & key)
{
  if (yaml[key]) return yaml[key].as<T>();
  std::cout << "[YAML] " << key << " not found!" << std::endl;
  exit(1);
}

}  // namespace tools

#endif  // TOOLS__YAML_HPP