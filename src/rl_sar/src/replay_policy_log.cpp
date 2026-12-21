// Offline parity check: replay raw robot signals recorded in Isaac (quadjump
// scripts/dagger/record_replay_log.py) through this runtime's observation, history,
// depth-history and inference code, and compare the actions with the ones the policy
// took in simulation. No robot connection, no motor commands.
//
//   replay_policy_log <robot_name> <policy_name> <log_dir> [tolerance]
//
// <log_dir>/steps.f32: T x 47 float32 rows (quat_wxyz 4 | gyro 3 | joint_pos 12 |
// joint_vel 12 | command 3 | action 12 | depth frame index 1), joints in policy order.
// <log_dir>/frames.f32: F x depth_height x depth_width float32 normalized depth.

#include "rl_sdk.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
std::vector<float> ReadFloats(const std::string& path)
{
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file)
    {
        throw std::runtime_error("Cannot open " + path);
    }
    const std::streamsize bytes = file.tellg();
    if (bytes % static_cast<std::streamsize>(sizeof(float)) != 0)
    {
        throw std::runtime_error(path + " is not a float32 array");
    }
    std::vector<float> values(static_cast<size_t>(bytes) / sizeof(float));
    file.seekg(0);
    file.read(reinterpret_cast<char*>(values.data()), bytes);
    return values;
}
}  // namespace

class ReplayRunner : public RL
{
public:
    std::vector<float> frames;
    size_t frame_size = 0;
    size_t current_frame = 0;

    std::vector<float> Forward() override { return {}; }
    void GetState(RobotState<float>* state) override { (void)state; }
    void SetCommand(const RobotCommand<float>* command) override { (void)command; }

    bool GetLatestDepthFrame(std::vector<float>& frame) override
    {
        if (frame_size == 0)
        {
            return RL::GetLatestDepthFrame(frame);
        }
        frame.assign(frames.begin() + current_frame * frame_size, frames.begin() + (current_frame + 1) * frame_size);
        return true;
    }
};

int main(int argc, char** argv)
{
    if (argc < 4 || argc > 5)
    {
        std::cerr << "Usage: " << argv[0] << " <robot_name> <policy_name> <log_dir> [tolerance=1e-3]" << std::endl;
        return 2;
    }
    try
    {
        const std::string robot_name = argv[1];
        const std::string policy_name = argv[2];
        const std::string log_dir = argv[3];
        const float tolerance = argc == 5 ? std::stof(argv[4]) : 1e-3f;
        constexpr size_t kRow = 47;

        ReplayRunner runner;
        runner.robot_name = robot_name;
        runner.ReadYaml(robot_name, "base.yaml");
        runner.InitRL(robot_name + "/" + policy_name);  // validates with the constant empty view

        const auto steps = ReadFloats(log_dir + "/steps.f32");
        if (steps.empty() || steps.size() % kRow != 0)
        {
            throw std::runtime_error("steps.f32 must hold T x 47 values");
        }
        const size_t num_steps = steps.size() / kRow;
        if (runner.UsesDepthInput())
        {
            runner.frames = ReadFloats(log_dir + "/frames.f32");
            runner.frame_size = static_cast<size_t>(runner.params.Get<int>("depth_height"))
                * runner.params.Get<int>("depth_width");
            if (runner.frames.empty() || runner.frames.size() % runner.frame_size != 0)
            {
                throw std::runtime_error("frames.f32 does not hold whole depth frames");
            }
        }
        const size_t num_frames = runner.frame_size ? runner.frames.size() / runner.frame_size : 0;

        runner.ResetPolicyHistory();
        runner.obs.actions.assign(12, 0.0f);
        const auto lower = runner.params.Get<std::vector<float>>("clip_actions_lower");
        const auto upper = runner.params.Get<std::vector<float>>("clip_actions_upper");

        float max_error = 0.0f;
        double sum_error = 0.0;
        size_t worst_step = 0;
        for (size_t t = 0; t < num_steps; ++t)
        {
            const float* row = steps.data() + t * kRow;
            runner.obs.base_quat.assign(row, row + 4);
            runner.obs.ang_vel.assign(row + 4, row + 7);
            runner.obs.dof_pos.assign(row + 7, row + 19);
            runner.obs.dof_vel.assign(row + 19, row + 31);
            runner.obs.commands.assign(row + 31, row + 34);
            const size_t frame_index = static_cast<size_t>(std::lround(row[46]));
            if (runner.frame_size && frame_index >= num_frames)
            {
                throw std::runtime_error("frame index out of range at step " + std::to_string(t));
            }
            runner.current_frame = frame_index;

            const auto observation = runner.ComputeObservation();
            const auto input = runner.BuildPolicyModelInput(observation);
            auto actions = runner.model->forward_with_shapes(input.values, input.shapes);
            if (!lower.empty() && !upper.empty())
            {
                actions = clamp(actions, lower, upper);
            }
            runner.obs.actions = actions;

            float step_error = 0.0f;
            for (size_t j = 0; j < 12; ++j)
            {
                step_error = std::max(step_error, std::abs(actions[j] - row[34 + j]));
            }
            sum_error += step_error;
            if (step_error > max_error)
            {
                max_error = step_error;
                worst_step = t;
            }
        }

        std::cout << "Replayed " << num_steps << " steps (" << num_frames << " depth frames) through "
                  << robot_name << "/" << policy_name << " [" << runner.model->get_model_type() << "]" << std::endl
                  << "max |action - recorded| " << max_error << " at step " << worst_step
                  << ", mean of per-step max " << sum_error / num_steps << std::endl;
        if (!(max_error <= tolerance))
        {
            std::cout << "REPLAY FAILED (tolerance " << tolerance << ")" << std::endl;
            return 1;
        }
        std::cout << "REPLAY PASSED (tolerance " << tolerance << ")" << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Replay failed: " << error.what() << std::endl;
        return 1;
    }
}
