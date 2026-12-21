#include "depth_receiver.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "logger.hpp"

namespace
{
constexpr size_t kDepthHeaderSize = 24;
constexpr size_t kDepthMaxPacketSize = 65507;
}

int64_t DepthReceiver::NowNanoseconds()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

DepthReceiver::~DepthReceiver()
{
    this->Stop();
}

bool DepthReceiver::Start(int port_, bool print_stats_)
{
    this->Stop();
    this->port = port_;
    this->print_stats = print_stats_;
    this->socket_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (this->socket_fd < 0)
    {
        std::cout << LOGGER::WARNING << "Depth receiver disabled: could not create UDP socket: "
                  << std::strerror(errno) << std::endl;
        return false;
    }
    timeval timeout{};
    timeout.tv_sec = 0;
    timeout.tv_usec = 100000;
    setsockopt(this->socket_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
    const int receive_buffer = 1 << 20;
    setsockopt(this->socket_fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer, sizeof(receive_buffer));

    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(static_cast<uint16_t>(this->port));
    if (bind(this->socket_fd, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0)
    {
        std::cout << LOGGER::WARNING << "Depth receiver disabled: could not bind 127.0.0.1:"
                  << this->port << ": " << std::strerror(errno) << std::endl;
        close(this->socket_fd);
        this->socket_fd = -1;
        return false;
    }
    this->running.store(true);
    this->thread = std::thread(&DepthReceiver::Loop, this);
    std::cout << LOGGER::INFO << "Depth receiver listening on 127.0.0.1:" << this->port << std::endl;
    return true;
}

void DepthReceiver::Stop()
{
    this->running.store(false);
    if (this->thread.joinable())
    {
        this->thread.join();
    }
    if (this->socket_fd >= 0)
    {
        close(this->socket_fd);
        this->socket_fd = -1;
    }
}

bool DepthReceiver::Latest(std::vector<float>& frame, int& height, int& width, int64_t& capture_ns)
{
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->latest_capture_ns <= 0 || this->latest_frame.empty())
    {
        return false;
    }
    frame = this->latest_frame;
    height = this->latest_height;
    width = this->latest_width;
    capture_ns = this->latest_capture_ns;
    return true;
}

double DepthReceiver::AgeSeconds()
{
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->latest_capture_ns <= 0)
    {
        return std::numeric_limits<double>::infinity();
    }
    return static_cast<double>(NowNanoseconds() - this->latest_capture_ns) * 1e-9;
}

void DepthReceiver::Loop()
{
    std::vector<uint8_t> payload(kDepthMaxPacketSize);
    std::vector<float> frame;
    int64_t stats_start_ns = NowNanoseconds();
    int stats_frames = 0;
    double stats_age_sum = 0.0;
    double stats_age_max = 0.0;
    uint32_t stats_dropped = 0;
    bool have_sequence = false;
    uint32_t last_sequence = 0;

    while (this->running.load())
    {
        const ssize_t count = recv(this->socket_fd, payload.data(), payload.size(), 0);
        const int64_t now_ns = NowNanoseconds();
        if (count >= static_cast<ssize_t>(kDepthHeaderSize) &&
            std::memcmp(payload.data(), "QDEP", 4) == 0 && payload[4] == 1)
        {
            uint32_t sequence = 0;
            uint16_t height = 0;
            uint16_t width = 0;
            int64_t capture_ns = 0;
            std::memcpy(&sequence, payload.data() + 8, sizeof(sequence));
            std::memcpy(&height, payload.data() + 12, sizeof(height));
            std::memcpy(&width, payload.data() + 14, sizeof(width));
            std::memcpy(&capture_ns, payload.data() + 16, sizeof(capture_ns));
            const size_t values = static_cast<size_t>(height) * width;
            if (values > 0 && count == static_cast<ssize_t>(kDepthHeaderSize + values * sizeof(float)) &&
                capture_ns > 0 && capture_ns <= now_ns)
            {
                frame.resize(values);
                std::memcpy(frame.data(), payload.data() + kDepthHeaderSize, values * sizeof(float));
                if (std::all_of(frame.begin(), frame.end(), [](float v) { return std::isfinite(v); }))
                {
                    if (have_sequence && sequence - last_sequence > 1 && sequence - last_sequence < 0x80000000U)
                    {
                        stats_dropped += sequence - last_sequence - 1;
                    }
                    have_sequence = true;
                    last_sequence = sequence;
                    {
                        std::lock_guard<std::mutex> lock(this->mutex);
                        this->latest_frame.swap(frame);
                        this->latest_height = height;
                        this->latest_width = width;
                        this->latest_sequence = sequence;
                        this->latest_capture_ns = capture_ns;
                    }
                    const double age_s = static_cast<double>(now_ns - capture_ns) * 1e-9;
                    ++stats_frames;
                    stats_age_sum += age_s;
                    stats_age_max = std::max(stats_age_max, age_s);
                }
            }
        }

        const double stats_elapsed_s = static_cast<double>(now_ns - stats_start_ns) * 1e-9;
        if (stats_elapsed_s >= 10.0)
        {
            if (stats_frames > 0 && this->print_stats)
            {
                std::cout << std::endl << LOGGER::INFO << "[DEPTH] " << stats_frames / stats_elapsed_s
                          << " Hz, capture-to-receive latency mean " << 1e3 * stats_age_sum / stats_frames
                          << " ms, max " << 1e3 * stats_age_max << " ms, dropped " << stats_dropped << std::endl;
            }
            stats_start_ns = now_ns;
            stats_frames = 0;
            stats_age_sum = 0.0;
            stats_age_max = 0.0;
            stats_dropped = 0;
        }
    }
}
