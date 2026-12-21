#pragma once
// Startup handshake only. No DDS publications, inference, or motor commands.
#include <rmw/types.h>
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include <unistd.h>

namespace agi_x2 {
inline void WriteWriterIdentity(const std::string& path, const std::string& nonce,
                                const std::string& node, const std::string& ns,
                                const std::map<std::string, rmw_gid_t>& publishers) {
  nlohmann::json gids = nlohmann::json::object();
  for (const auto& [topic, gid] : publishers) {
    std::vector<unsigned> bytes;
    for (auto value : gid.data) bytes.push_back(value);
    gids[topic] = bytes;
  }
  const std::string temporary = path + ".tmp";
  {
    std::ofstream output(temporary, std::ios::trunc);
    output << nlohmann::json{{"version", 1}, {"nonce", nonce}, {"pid", ::getpid()},
        {"node", node}, {"namespace", ns}, {"publishers", gids}}.dump() << '\n';
    output.flush();
    if (!output) throw std::runtime_error("Failed to write writer identity: " + temporary);
  }
  if (std::rename(temporary.c_str(), path.c_str()) != 0)
    throw std::runtime_error("Failed to commit writer identity: " + path);
}

inline bool AwaitWriterAuthorization(const std::string& path, const std::string& nonce,
                                      const std::function<bool()>& cancelled,
                                      double timeout_seconds = 15.) {
  const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(timeout_seconds);
  while (!cancelled()) {
    std::ifstream input(path);
    if (input) {
      nlohmann::json authorization;
      input >> authorization;
      if (!authorization.at("authorized").get<bool>() ||
          authorization.at("nonce").get<std::string>() != nonce ||
          authorization.at("pid").get<int>() != ::getpid())
        throw std::runtime_error("Invalid writer authorization: " + path);
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline)
      throw std::runtime_error("Writer GID authorization timed out; no commands published: " + path);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}
}  // namespace agi_x2
