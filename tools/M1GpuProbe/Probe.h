#pragma once
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

using Clock = std::chrono::steady_clock;
constexpr uint32_t modelValues = 262 + 4 * 256;
constexpr uint32_t maximumSamples = 262144;

inline double milliseconds(Clock::time_point start, Clock::time_point end = Clock::now())
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

struct Metrics
{
    double wall, submit, wait, upload, dispatch, readback;
};

struct Fixture
{
    uint32_t count;
    std::vector<double> input, expected;
};

inline Fixture loadFixture(const std::string& root, uint32_t size)
{
    std::ifstream file(root + "/input_" + std::to_string(size) + ".bin", std::ios::binary);
    Fixture f{size, std::vector<double>(modelValues + size), std::vector<double>(3 * size)};
    file.read(reinterpret_cast<char*>(f.input.data()), f.input.size() * sizeof(double));
    file.read(reinterpret_cast<char*>(f.expected.data()), f.expected.size() * sizeof(double));
    if (!file || file.peek() != EOF) { throw std::runtime_error("Invalid reference fixture"); }
    return f;
}

inline std::vector<uint32_t> loadShader(const std::string& path)
{
    std::ifstream file(path, std::ios::ate | std::ios::binary);
    if (!file) { throw std::runtime_error("Open failed for " + path); }
    std::streamoff bytes = file.tellg();
    if (bytes <= 0 || bytes % 4 != 0) { throw std::runtime_error("Invalid shader length"); }
    std::vector<uint32_t> code(static_cast<size_t>(bytes / 4));
    file.seekg(0);
    file.read(reinterpret_cast<char*>(code.data()), bytes);
    if (!file) { throw std::runtime_error("Failed to read shader " + path); }
    return code;
}
