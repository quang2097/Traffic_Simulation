#include "traffic/ConfigurationBundle.hpp"
#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <random>
#include <stdexcept>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace traffic
{
    namespace
    {
        namespace fs = std::filesystem;
        constexpr std::uint64_t maximumBytes = 1024ull * 1024 * 1024;
        const std::string magic = "TRAFFIC_SETUP\r\n";
        std::string suffix() { return std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "-" + std::to_string(std::random_device{}()); }
        void number(std::ostream &out, std::uint64_t value)
        {
            for (int i = 0; i < 8; ++i)
            {
                out.put(static_cast<char>(value & 255));
                value >>= 8;
            }
        }
        std::uint64_t number(std::istream &in)
        {
            std::uint64_t value = 0;
            for (int i = 0; i < 8; ++i)
            {
                int c = in.get();
                if (c == std::char_traits<char>::eof())
                    throw std::runtime_error("Incomplete configuration file");
                value |= std::uint64_t(static_cast<unsigned char>(c)) << (i * 8);
            }
            return value;
        }
        std::uint32_t checksum(const std::string &data)
        {
            static const auto table = []()
            {std::array<std::uint32_t,256> t{};for(unsigned i=0;i<256;++i){auto c=i;for(int b=0;b<8;++b)c=(c>>1)^((c&1)?0xedb88320u:0u);t[i]=c;}return t; }();
            std::uint32_t value = 0xffffffffu;
            for (unsigned char c : data)
                value = table[(value ^ c) & 255] ^ (value >> 8);
            return ~value;
        }
        void nameCheck(const std::string &name)
        {
            if (name.empty() || name.size() > 64 || name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-") != std::string::npos)
                throw std::runtime_error("Invalid configuration entry name");
        }
    }
    std::string readConfigurationAsset(const fs::path &path)
    {
        const auto size = fs::file_size(path);
        if (size > maximumBytes)
            throw std::runtime_error("Configuration asset exceeds 1 GiB");
        std::ifstream in(path, std::ios::binary);
        std::string bytes(static_cast<std::size_t>(size), '\0');
        if (!in || (size && !in.read(bytes.data(), static_cast<std::streamsize>(size))))
            throw std::runtime_error("Cannot read configuration asset");
        return bytes;
    }
    void saveConfigurationBundle(const std::string &name, const ConfigurationBundle &entries)
    {
        if (entries.empty() || entries.size() > 32)
            throw std::runtime_error("Invalid configuration entry count");
        std::uint64_t total = magic.size() + 16;
        for (const auto &[key, bytes] : entries)
        {
            nameCheck(key);
            total += 24 + key.size() + bytes.size();
            if (total > maximumBytes)
                throw std::runtime_error("Configuration exceeds 1 GiB");
        }
        auto target = fs::absolute(fs::u8path(name));
        if (!target.parent_path().empty())
            fs::create_directories(target.parent_path());
        auto temporary = target;
        temporary += fs::u8path(".tmp-" + suffix());
        try
        {
            std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
            out.exceptions(std::ios::badbit | std::ios::failbit);
            out.write(magic.data(), magic.size());
            number(out, 1);
            number(out, entries.size());
            for (const auto &[key, bytes] : entries)
            {
                number(out, key.size());
                number(out, bytes.size());
                number(out, checksum(bytes));
                out.write(key.data(), key.size());
                out.write(bytes.data(), bytes.size());
            }
            out.flush();
            out.close();
#ifdef _WIN32
            if (!MoveFileExW(temporary.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
                throw std::runtime_error("Cannot replace configuration file; check that it is writable");
#else
            fs::rename(temporary, target);
#endif
        }
        catch (...)
        {
            std::error_code error;
            fs::remove(temporary, error);
            throw;
        }
    }
    ConfigurationBundle loadConfigurationBundle(const std::string &name)
    {
        auto path = fs::u8path(name);
        const auto size = fs::file_size(path);
        if (size > maximumBytes)
            throw std::runtime_error("Configuration exceeds 1 GiB");
        std::ifstream in(path, std::ios::binary);
        std::string header(magic.size(), '\0');
        if (!in.read(header.data(), header.size()) || header != magic)
            throw std::runtime_error("Not a Traffic Lab configuration file");
        if (number(in) != 1)
            throw std::runtime_error("Unsupported Traffic Lab configuration version");
        const auto count = number(in);
        if (count < 1 || count > 32)
            throw std::runtime_error("Invalid configuration entry count");
        std::uint64_t consumed = magic.size() + 16;
        ConfigurationBundle result;
        for (std::uint64_t i = 0; i < count; ++i)
        {
            const auto keySize = number(in), length = number(in), hash = number(in);
            consumed += 24;
            if (keySize < 1 || keySize > 64 || consumed > size || keySize > size - consumed || length > size - consumed - keySize)
                throw std::runtime_error("Incomplete configuration entry");
            std::string key(static_cast<std::size_t>(keySize), '\0'), bytes(static_cast<std::size_t>(length), '\0');
            if (!in.read(key.data(), key.size()) || (length && !in.read(bytes.data(), bytes.size())))
                throw std::runtime_error("Incomplete configuration entry");
            nameCheck(key);
            if (checksum(bytes) != hash)
                throw std::runtime_error("Configuration checksum failed; the file is damaged");
            if (!result.emplace(key, std::move(bytes)).second)
                throw std::runtime_error("Duplicate configuration entry");
            consumed += keySize + length;
        }
        if (consumed != size)
            throw std::runtime_error("Unexpected data after configuration entries");
        return result;
    }
    ConfigurationAssets::ConfigurationAssets()
    {
        const auto parent = fs::absolute(fs::temp_directory_path());
        for (int attempt = 0; attempt < 10; ++attempt)
        {
            auto path = parent / fs::u8path("traffic-configuration-" + suffix());
            if (fs::create_directory(path))
            {
                root_ = std::move(path);
                return;
            }
        }
        throw std::runtime_error("Cannot create configuration asset folder");
    }
    ConfigurationAssets::~ConfigurationAssets()
    {
        if (!root_.empty())
        {
            std::error_code error;
            fs::remove_all(root_, error);
        }
    }
    fs::path ConfigurationAssets::write(const std::string &name, const std::string &bytes)
    {
        if (name.empty() || name.size() > 240 || name == "." || name == ".." || name.find_first_of("/\\:\r\n\0", 0, 6) != std::string::npos || fs::u8path(name).has_root_path())
            throw std::runtime_error("Invalid bundled model filename");
        auto path = root_ / fs::u8path(name);
        std::ofstream out(path, std::ios::binary);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out.write(bytes.data(), bytes.size());
        out.close();
        return path;
    }
}
