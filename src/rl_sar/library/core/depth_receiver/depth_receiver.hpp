/*
 * Depth frames for obs_history_depth policies: a loopback UDP receiver for the
 * packets sent by scripts/depth_sender_d435i.py (real D435i or the Gazebo depth
 * camera). Used by rl_real_go2 and rl_sim through RL::StartDepthReceiver.
 *
 * Datagram, native (little-endian) byte order:
 *   0  char[4]  "QDEP"
 *   4  uint8    version = 1
 *   5  uint8[3] reserved
 *   8  uint32   sequence
 *   12 uint16   height
 *   14 uint16   width
 *   16 int64    capture time, CLOCK_MONOTONIC ns (same clock as std::chrono::steady_clock)
 *   24 float32  height x width normalized depth, row-major, row 0 = top of the image
 */
#ifndef DEPTH_RECEIVER_HPP
#define DEPTH_RECEIVER_HPP

#include <atomic>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

class DepthReceiver
{
public:
    ~DepthReceiver();
    // Binds 127.0.0.1:port and starts the receive thread; false (with a warning) if the port is unavailable.
    bool Start(int port, bool print_stats);
    void Stop();
    bool Running() const { return this->running.load(); }
    int Port() const { return this->port; }
    // Copies the newest frame; false if none has arrived yet.
    bool Latest(std::vector<float>& frame, int& height, int& width, int64_t& capture_ns);
    // Seconds since the newest frame's capture; infinity if none has arrived.
    double AgeSeconds();
    static int64_t NowNanoseconds();

private:
    void Loop();

    int socket_fd = -1;
    int port = 0;
    bool print_stats = true;
    std::thread thread;
    std::atomic<bool> running{false};
    std::mutex mutex;
    std::vector<float> latest_frame;
    int latest_height = 0;
    int latest_width = 0;
    uint32_t latest_sequence = 0;
    int64_t latest_capture_ns = 0;  // 0 = no frame yet
};

#endif  // DEPTH_RECEIVER_HPP
