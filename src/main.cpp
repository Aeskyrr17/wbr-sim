#include "simulation.h"

#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace
{
struct Options
{
    std::string robot = "assets/robot/v1/mjmodel.xml";
    std::string arena = "assets/arena/rmuc2027_battlefield_mjcf/model.xml";
    int steps = 10000;
    double velocity = 0, pitch = 0;
    std::optional<double> yaw, length;
    std::optional<std::array<double, 3>> spawn;
    bool require_balance = false, firmware_start = false, spin = false, model_info = false,
         show_help = false;
};

Options parse_args(int argc, char** argv)
{
    Options opts;
    auto next_str = [&](int& i) -> const char*
    {
        if (++i >= argc)
        {
            throw std::runtime_error("Missing argument value");
        }
        return argv[i];
    };
    auto next_num = [&](int& i)
    {
        const std::string text = next_str(i);
        size_t end = 0;
        const double n = std::stod(text, &end);
        if (end != text.size() || !std::isfinite(n))
        {
            throw std::runtime_error("Invalid number: " + text);
        }
        return n;
    };

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--flat")
        {
            opts.arena.clear();
        }
        else if (arg == "--arena")
        {
            opts.arena = next_str(i);
        }
        else if (arg == "--robot")
        {
            opts.robot = next_str(i);
        }
        else if (arg == "--steps")
        {
            const double n = next_num(i);
            if (n < 1 || n > 100000000 || std::floor(n) != n)
            {
                throw std::runtime_error("Invalid step count");
            }
            opts.steps = static_cast<int>(n);
        }
        else if (arg == "--velocity")
        {
            opts.velocity = next_num(i);
        }
        else if (arg == "--yaw")
        {
            opts.yaw = next_num(i);
        }
        else if (arg == "--leg-length")
        {
            opts.length = next_num(i);
        }
        else if (arg == "--pitch")
        {
            opts.pitch = next_num(i);
        }
        else if (arg == "--spawn")
        {
            opts.spawn = std::array<double, 3>{next_num(i), next_num(i), next_num(i)};
        }
        else if (arg == "--require-balance")
        {
            opts.require_balance = true;
        }
        else if (arg == "--firmware-start")
        {
            opts.firmware_start = true;
        }
        else if (arg == "--spin")
        {
            opts.spin = true;
        }
        else if (arg == "--model-info")
        {
            opts.model_info = true;
        }
        else if (arg == "--help")
        {
            opts.show_help = true;
            return opts;
        }
        else
        {
            throw std::runtime_error("Unknown argument: " + arg);
        }
    }
    return opts;
}

void print_array(const double* values, int count)
{
    std::cout << '[';
    for (int i = 0; i < count; ++i)
    {
        if (i)
        {
            std::cout << ',';
        }
        if (std::isfinite(values[i]))
        {
            std::cout << values[i];
        }
        else
        {
            std::cout << "null";
        }
    }
    std::cout << ']';
}

void print_model_info(const WbrModelInfo& info)
{
    const double leg_lengths[3] = {info.min_length, info.home_length, info.max_length};
    std::cout << "{\"timestep_s\":" << info.timestep << ",\"gravity_m_s2\":" << info.gravity
              << ",\"supported_mass_kg\":" << info.supported_mass << ",\"leg_length_m\":";
    print_array(leg_lengths, 3);
    std::cout << ",\"link1_m\":";
    print_array(info.link1, 2);
    std::cout << ",\"link2_m\":";
    print_array(info.link2, 2);
    std::cout << ",\"wheel_radius_m\":";
    print_array(info.wheel_radius, 2);
    std::cout << ",\"wheel_mass_kg\":";
    print_array(info.wheel_mass, 2);
    std::cout << ",\"motor_torque_lower_Nm\":";
    print_array(info.motor_lower, 6);
    std::cout << ",\"motor_torque_upper_Nm\":";
    print_array(info.motor_upper, 6);
    std::cout << ",\"integrator\":" << info.integrator << ",\"solver\":" << info.solver
              << ",\"iterations\":" << info.iterations
              << ",\"tolerance\":" << info.solver_tolerance
              << ",\"spin_rate_default_rad_s\":" << info.spin_rate_default
              << ",\"spin_rate_limit_rad_s\":" << info.spin_rate_limit << "}\n";
}
} // namespace

int main(int argc, char** argv)
{
    try
    {
        const Options opts = parse_args(argc, argv);
        if (opts.show_help)
        {
            std::cout
                << "wbr_headless [--flat | --arena XML] [--robot XML] [--spawn X Y Z] [--steps "
                   "N] [--velocity M/S] [--yaw RAD/S] [--leg-length M] [--pitch RAD] [--spin] "
                   "[--firmware-start] [--require-balance] [--model-info]\n";
            return 0;
        }

        char error[2048]{};
        std::unique_ptr<WbrSim, decltype(&wbr_destroy)> sim(
            wbr_create(opts.robot.c_str(), opts.arena.c_str(),
                opts.spawn ? opts.spawn->data() : nullptr, error, sizeof(error)),
            wbr_destroy);
        if (!sim || wbr_reset_mode(sim.get(), opts.pitch, !opts.firmware_start, error, sizeof(error)))
        {
            throw std::runtime_error(error);
        }

        WbrModelInfo info{};
        wbr_model_info(sim.get(), &info);
        if (opts.model_info)
        {
            print_model_info(info);
            return 0;
        }

        const double length = opts.length.value_or(info.home_length);
        const double yaw = opts.yaw.value_or(opts.spin ? info.spin_rate_default : 0.0);
        wbr_set_modes(sim.get(), opts.spin, 0, 0, 0);
        if (wbr_step(sim.get(), opts.steps, opts.velocity, yaw, length, 1, error, sizeof(error)))
        {
            throw std::runtime_error(error);
        }

        WbrTelemetry t{};
        wbr_telemetry(sim.get(), &t);
        std::cout << "{\"steps\":" << t.steps << ",\"sim_time_s\":" << t.time
                  << ",\"base_position_m\":[" << t.x << "," << t.y << "," << t.z << "]"
                  << ",\"roll_rad\":" << t.roll << ",\"pitch_rad\":" << t.pitch
                  << ",\"yaw_rad\":" << t.yaw << ",\"speed_m_s\":" << t.speed
                  << ",\"leg_length_m\":[" << t.left_length << "," << t.right_length
                  << "],\"leg_alpha_rad\":[" << t.left_alpha << "," << t.right_alpha << "]"
                  << ",\"max_tilt_rad\":" << t.max_tilt
                  << ",\"nonwheel_contact_steps\":" << t.nonwheel_contact_steps
                  << ",\"controller_state\":" << t.state << "}\n";
        return opts.require_balance && (t.max_tilt > 0.5 || t.nonwheel_contact_steps > 0) ? 2 : 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "wbr_headless: " << e.what() << "\n";
        return 1;
    }
}
