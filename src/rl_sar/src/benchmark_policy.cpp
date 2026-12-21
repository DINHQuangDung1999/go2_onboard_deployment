// Policy timing benchmark: runs a policy's full step (observation terms, history,
// model inference) through this runtime, as rl_real_go2 does, without a robot
// connection or motor commands.
//
//   benchmark_policy <robot_name> <policy_name> [seconds=10] [rate_hz=50]
//
// 1. burst: 1000 steps back to back (pure compute cost per step)
// 2. real time: steps on a fixed-rate clock for <seconds>, like loop_rl; reports the
//    step time, the wake-up lateness and the steps that overran their period.
// Inputs are the default pose plus small random noise; for depth policies the
// constant "empty view" frame (inference cost does not depend on the values).

#include "rl_sdk.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <random>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

class BenchmarkRunner : public RL
{
public:
    std::vector<float> Forward() override { return {}; }
    void GetState(RobotState<float>* state) override { (void)state; }
    void SetCommand(const RobotCommand<float>* command) override { (void)command; }
};

namespace
{
using Clock = std::chrono::steady_clock;

double Ms(Clock::duration d)
{
    return std::chrono::duration<double, std::milli>(d).count();
}

void Report(const char* name, std::vector<double> v)
{
    if (v.empty())
    {
        return;
    }
    std::sort(v.begin(), v.end());
    double sum = 0.0;
    for (double x : v)
    {
        sum += x;
    }
    auto q = [&](double p) { return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))]; };
    std::printf("  %-22s mean %7.3f  p50 %7.3f  p99 %7.3f  max %7.3f ms  (n=%zu)\n",
                name, sum / v.size(), q(0.5), q(0.99), v.back(), v.size());
}
}  // namespace

int main(int argc, char** argv)
{
    if (argc < 3 || argc > 5)
    {
        std::cerr << "Usage: " << argv[0] << " <robot_name> <policy_name> [seconds=10] [rate_hz=50]" << std::endl;
        return 2;
    }
    try
    {
        const std::string robot_name = argv[1];
        const std::string policy_name = argv[2];
        const double seconds = argc >= 4 ? std::stod(argv[3]) : 10.0;
        const double rate_hz = argc >= 5 ? std::stod(argv[4]) : 50.0;

        BenchmarkRunner rl;
        rl.robot_name = robot_name;
        rl.ReadYaml(robot_name, "base.yaml");
        rl.InitRL(robot_name + "/" + policy_name);
        const int dofs = rl.params.Get<int>("num_of_dofs");
        const auto default_pos = rl.params.Get<std::vector<float>>("default_dof_pos");

        std::mt19937 rng(0);
        std::normal_distribution<float> noise(0.0f, 0.05f);
        std::vector<double> t_obs, t_model, t_step;

        auto step = [&](bool record) {
            for (int i = 0; i < dofs; ++i)
            {
                rl.obs.dof_pos[i] = default_pos[i] + noise(rng);
                rl.obs.dof_vel[i] = 10.0f * noise(rng);
            }
            rl.obs.ang_vel = {noise(rng), noise(rng), noise(rng)};
            rl.obs.base_quat = {1.0f, 0.0f, 0.0f, 0.0f};
            rl.obs.commands = {0.5f, 0.0f, 0.0f};
            const auto t0 = Clock::now();
            const auto observation = rl.ComputeObservation();
            const auto input = rl.BuildPolicyModelInput(observation);
            const auto t1 = Clock::now();
            rl.obs.actions = rl.model->forward_with_shapes(input.values, input.shapes);
            const auto t2 = Clock::now();
            if (record)
            {
                t_obs.push_back(Ms(t1 - t0));
                t_model.push_back(Ms(t2 - t1));
                t_step.push_back(Ms(t2 - t0));
            }
        };

        std::printf("%s/%s [%s, mode %s], %ld CPUs online, ONNX intra-op threads 1\n",
                    robot_name.c_str(), policy_name.c_str(), rl.model->get_model_type().c_str(),
                    rl.params.Get<std::string>("model_forward_mode", "single").c_str(),
                    sysconf(_SC_NPROCESSORS_ONLN));

        rl.ResetPolicyHistory();
        for (int i = 0; i < 50; ++i)
        {
            step(false);  // warm-up
        }

        for (int i = 0; i < 1000; ++i)
        {
            step(true);
        }
        std::printf("burst (1000 steps back to back):\n");
        Report("observation + history", t_obs);
        Report("model inference", t_model);
        Report("full step", t_step);

        t_obs.clear();
        t_model.clear();
        t_step.clear();
        const auto period = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1.0 / rate_hz));
        const double period_ms = Ms(period);
        const int n = static_cast<int>(seconds * rate_hz);
        std::vector<double> late;
        int overruns = 0;
        auto next = Clock::now() + period;
        for (int i = 0; i < n; ++i)
        {
            std::this_thread::sleep_until(next);
            const double lateness = Ms(Clock::now() - next);
            late.push_back(lateness);
            step(true);
            if (lateness + t_step.back() > period_ms)
            {
                ++overruns;
            }
            next += period;
        }
        std::printf("real time (%.0f Hz for %.1f s, period %.2f ms):\n", rate_hz, seconds, period_ms);
        Report("model inference", t_model);
        Report("full step", t_step);
        Report("wake-up lateness", late);
        std::printf("  steps over their period: %d of %d; budget used at p99: %.1f %%\n", overruns, n,
                    100.0 * [&] { auto v = t_step; std::sort(v.begin(), v.end()); return v[(v.size() - 1) * 99 / 100]; }()
                        / period_ms);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Benchmark failed: " << error.what() << std::endl;
        return 1;
    }
}
