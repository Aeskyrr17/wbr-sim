#pragma once

#if defined(_WIN32) && defined(WBR_SIM_BUILD)
#define WBR_API __declspec(dllexport)
#elif defined(_WIN32)
#define WBR_API __declspec(dllimport)
#else
#define WBR_API
#endif

extern "C"
{
    // Calls for the same instance must be serialized by the caller.
    struct WbrSim;

    struct WbrTelemetry
    {
        double time, x, y, z, roll, pitch, yaw, speed;
        double left_length, right_length, left_alpha, right_alpha;
        double left_wheel_torque, right_wheel_torque, max_tilt;
        int steps, nonwheel_contact_steps, state;
    };

    struct WbrModelInfo
    {
        double timestep, gravity, supported_mass, min_length, home_length, max_length;
        double link1[2], link2[2], wheel_radius[2], wheel_mass[2];
        double motor_lower[6], motor_upper[6];
        double solver_tolerance;
        int integrator, solver, iterations;
        double spin_rate_default, spin_rate_limit;
    };

    WBR_API WbrSim* wbr_create(const char* robot, const char* arena, const double* spawn,
        char* error, int error_size);
    WBR_API void wbr_destroy(WbrSim* sim);
    WBR_API int wbr_reset(WbrSim* sim, double pitch, char* error, int error_size);
    WBR_API int wbr_reset_mode(WbrSim* sim, double pitch, int start_balanced, char* error,
        int error_size);
    WBR_API void wbr_set_modes(WbrSim* sim, int spin, int jump, int stair, int fly);
    // Cancel a jump that is still preparing; an airborne jump completes normally.
    WBR_API void wbr_cancel_jump(WbrSim* sim);
    WBR_API int wbr_jump_preparing(const WbrSim* sim);
    // Bit 0: left wheel touches the environment; bit 1: right wheel.
    WBR_API int wbr_wheel_contact_mask(const WbrSim* sim);
    WBR_API int wbr_step(WbrSim* sim, int steps, double velocity, double yaw_rate,
        double leg_length, int enabled, char* error, int error_size);
    WBR_API void wbr_telemetry(const WbrSim* sim, WbrTelemetry* output);
    WBR_API void wbr_model_info(const WbrSim* sim, WbrModelInfo* output);
    WBR_API int wbr_nq(const WbrSim* sim);
    WBR_API int wbr_nv(const WbrSim* sim);
    WBR_API void wbr_copy_state(const WbrSim* sim, double* qpos, double* qvel);
    WBR_API void wbr_copy_poses(const WbrSim* sim, double* qpos, double* qvel, double* xpos,
        double* xmat);
    WBR_API void wbr_save_model(const WbrSim* sim, const char* path);
}
