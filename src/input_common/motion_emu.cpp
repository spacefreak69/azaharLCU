// Copyright 2017-2026 Citra Emulator Project / Azahar Emulator Project
// Licensed under GPLv3 or any later version
// Refer to the LICENSE.txt file included.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <tuple>
#include "common/math_util.h"
#include "common/quaternion.h"
#include "common/thread.h"
#include "common/vector_math.h"
#include "input_common/motion_emu.h"

namespace InputCommon {

// Implementation class of the motion emulation device
class MotionEmuDevice {
public:
    MotionEmuDevice(int update_millisecond, float sensitivity, float tilt_clamp, MotionEmuMode mode,
                    float default_tilt, float tilt_max_angle, bool invert_pitch, bool invert_yaw,
                    bool clamp_pitch_180, bool auto_tilt_y, bool auto_tilt_y_invert,
                    int auto_tilt_y_max_angle, bool auto_tilt_y_prevent_flip)

        : update_millisecond(update_millisecond),
          update_duration(std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::milliseconds(update_millisecond))),
            sensitivity(sensitivity), tilt_clamp(tilt_clamp), mode(mode), default_tilt(default_tilt),
          tilt_max_angle(tilt_max_angle), invert_pitch(invert_pitch), invert_yaw(invert_yaw),
          clamp_pitch_180(clamp_pitch_180), auto_tilt_y(auto_tilt_y),
          auto_tilt_y_invert(auto_tilt_y_invert), auto_tilt_y_max_angle(auto_tilt_y_max_angle),
          auto_tilt_y_prevent_flip(auto_tilt_y_prevent_flip),
          last_rate_compute(std::chrono::steady_clock::now()),
          last_status_time(std::chrono::steady_clock::now()),

          motion_emu_thread(&MotionEmuDevice::MotionEmuThread, this) {}

    ~MotionEmuDevice() {
        if (motion_emu_thread.joinable()) {
            shutdown_event.Set();
            motion_emu_thread.join();
        }
    }

    void BeginTilt(int x, int y) {
        mouse_origin = Common::MakeVec(x, y);
        std::lock_guard guard{tilt_mutex};
        look_direction = Common::MakeVec(0.0f, 0.0f);
        look_mode = false;
        is_looking = false;
        is_tilting = true;
    }

    void BeginLook(int x, int y) {
        look_origin = Common::MakeVec(x, y);
        std::lock_guard guard{tilt_mutex};
        previous_look_direction = look_direction;
        look_mode = true;
        is_looking = true;
    }

    void Tilt(int x, int y) {
        auto mouse_move = Common::MakeVec(x, y) - mouse_origin;
        if (is_tilting) {
            std::lock_guard guard{tilt_mutex};
            if (mouse_move.x == 0 && mouse_move.y == 0) {
                tilt_angle = 0;
            } else {
                tilt_direction = mouse_move.Cast<float>();
                tilt_angle = std::clamp(tilt_direction.Normalize() * sensitivity, 0.0f,
                                        Common::PI * this->tilt_clamp / 180.0f);
            }
        }
    }

    void Look(int x, int y) {
        if (is_looking) {
            const auto mouse_move = (Common::MakeVec(x, y) - look_origin).Cast<float>();
            std::lock_guard guard{tilt_mutex};
            look_direction = previous_look_direction + mouse_move;
        }
    }

    void EndTilt() {
        std::lock_guard guard{tilt_mutex};
        tilt_angle = 0;
        is_tilting = false;
    }

    void EndLook() {
        std::lock_guard guard{tilt_mutex};
        is_looking = false;
    }

    void AddDelta(float dx, float dy) {
        std::lock_guard guard{tilt_mutex};
        rate_delta.x += dx;
        rate_delta.y += dy;
    }

    std::tuple<Common::Vec3<float>, Common::Vec3<float>> GetStatus() {
        if (mode == MotionEmuMode::RateContinuous) {
            return GetRateStatus();
        }

        std::lock_guard guard{status_mutex};
        return status;
    }

private:
    const int update_millisecond;
    const std::chrono::steady_clock::duration update_duration;
    const float sensitivity;
    const float tilt_clamp;
    const MotionEmuMode mode;
    const float default_tilt;
    const float tilt_max_angle;
    const bool invert_pitch;
    const bool invert_yaw;
    const bool clamp_pitch_180;
    const bool auto_tilt_y;
    const bool auto_tilt_y_invert;
    const int auto_tilt_y_max_angle;
    const bool auto_tilt_y_prevent_flip;


    Common::Vec2<int> mouse_origin;
    Common::Vec2<int> look_origin;

    std::mutex tilt_mutex;
    Common::Vec2<float> tilt_direction;
    Common::Vec2<float> look_direction = Common::MakeVec(0.0f, 0.0f);
    Common::Vec2<float> previous_look_direction = Common::MakeVec(0.0f, 0.0f);
    float tilt_angle = 0;

    bool is_tilting = false;
    bool is_looking = false;
    bool look_mode = false;

        // Rate-continuous state
    Common::Vec2<float> rate_delta{};
    Common::Vec2<float> last_rate_delta{};
    Common::Vec3<float> smoothed_rate{};
    float smoothed_dt_ms = 10.0f;
    float accumulated_pitch = 0.0f;      // track pitch rotation for the 180 degree clamp
    float accumulated_tilt_pitch = 0.0f; // auto Y-tilt: accumulated pitch angle (radians)

    std::chrono::steady_clock::time_point last_rate_compute;
    std::chrono::steady_clock::time_point last_status_time;

    Common::Event shutdown_event;

    std::tuple<Common::Vec3<float>, Common::Vec3<float>> status;
    std::mutex status_mutex;

    // Note: always keep the thread declaration at the end so that other objects are initialized
    // before this!
    std::thread motion_emu_thread;

    // Clamp accumulated_tilt_pitch to the configured limits. Works regardless of which
    // direction the accumulator corresponds to "up".
    float ClampAutoTiltPitch(float val) const {
        const float at_max = auto_tilt_y_max_angle * Common::PI / 180.0f;
        const float tm_max = tilt_max_angle * Common::PI / 180.0f;
        const float max_rad = std::min(at_max, tm_max);
        val = std::clamp(val, -max_rad, max_rad);
        if (auto_tilt_y_prevent_flip) {
            const float dt_rad = default_tilt * Common::PI / 180.0f;
            val = std::clamp(val, -dt_rad, Common::PI - dt_rad);
        }
        return val;
    }

    std::tuple<Common::Vec3<float>, Common::Vec3<float>> GetRateStatus() {
        const auto now = std::chrono::steady_clock::now();
        float dt_ms = std::chrono::duration<float, std::milli>(now - last_status_time).count();
        last_status_time = now;

        // Clamp the measured interval so the first call after boot (or a long stall)
        // does not corrupt the smoothed frame time. This also guarantees a valid
        // upright gravity sample even before any mouse movement arrives.
        dt_ms = std::clamp(dt_ms, 1.0f, 50.0f);

        std::lock_guard tilt_guard{tilt_mutex};
        smoothed_dt_ms = smoothed_dt_ms * 0.85f + dt_ms * 0.15f;

        const auto elapsed =
            std::chrono::duration<float, std::milli>(now - last_rate_compute).count();
        // Fixed 5 ms guard: prevents double-compute from accel+gyro callbacks that fire
        // back-to-back (~0.3 ms apart).
        if (elapsed >= 5.0f) {
            last_rate_compute = now;
            const auto diff = rate_delta - last_rate_delta;
            last_rate_delta = rate_delta;
            const float rate_scale = sensitivity * (1000.0f / smoothed_dt_ms);
            const float pitch_s = invert_pitch ? -1.0f : 1.0f;
            const float yaw_s = invert_yaw ? 1.0f : -1.0f;
            const Common::Vec3<float> instant_rate{
                pitch_s * diff.y * rate_scale,
                0.0f,
                yaw_s * diff.x * rate_scale,
            };
            // EMA-smooth the angular rate to eliminate integer-pixel stepping from the
            // mouse polling tick granularity.
            if (smoothed_rate.Length2() < 0.001f) {
                smoothed_rate = instant_rate;
            } else {
                smoothed_rate = smoothed_rate * 0.75f + instant_rate * 0.25f;
            }
        }

        auto angular_rate = smoothed_rate;
        const float raw_rate_x = angular_rate.x;

        // Clamp pitch rotation to +/-90 degrees to prevent the 3DS view flipping.
        if (clamp_pitch_180) {
            const float dt_sec = smoothed_dt_ms / 1000.0f;
            const float new_pitch = accumulated_pitch + angular_rate.x * dt_sec;
            if (new_pitch > 90.0f) {
                angular_rate.x = (90.0f - accumulated_pitch) / dt_sec;
                accumulated_pitch = 90.0f;
            } else if (new_pitch < -90.0f) {
                angular_rate.x = (-90.0f - accumulated_pitch) / dt_sec;
                accumulated_pitch = -90.0f;
            } else {
                accumulated_pitch = new_pitch;
            }
        }

        float effective_tilt_rad = default_tilt * Common::PI / 180.0f;
        // Auto Y-tilt: accumulate pitch from angular rate so the gravity vector tracks
        // vertical aiming instead of snapping back to flat.
        if (auto_tilt_y) {
            const float dt_sec = smoothed_dt_ms / 1000.0f;
            const float sign = auto_tilt_y_invert ? 1.0f : -1.0f;
            const float delta = sign * angular_rate.x * dt_sec * Common::PI / 180.0f;
            const float new_atp = ClampAutoTiltPitch(accumulated_tilt_pitch + delta);
            // If clamped, scale angular_rate.x to match the actual delta.
            if (std::abs(new_atp - accumulated_tilt_pitch - delta) > 0.00001f) {
                if (std::abs(delta) > 0.00001f) {
                    angular_rate.x *= (new_atp - accumulated_tilt_pitch) / delta;
                } else {
                    angular_rate.x = 0.0f;
                }
            }
            accumulated_tilt_pitch = new_atp;
            effective_tilt_rad += accumulated_tilt_pitch;
        }

        // Decay the pitch accumulator toward 0 when idle (prevents permanent lock).
        if (std::abs(raw_rate_x) < 0.5f) {
            const float dt_sec = smoothed_dt_ms / 1000.0f;
            const float decay = std::min(30.0f * dt_sec, 1.0f);
            accumulated_pitch *= (1.0f - decay);
            if (std::abs(accumulated_pitch) < 0.1f) {
                accumulated_pitch = 0.0f;
            }
        }

        const auto gravity =
            Common::MakeVec(0.0f, -std::cos(effective_tilt_rad), -std::sin(effective_tilt_rad));

        std::lock_guard status_guard{status_mutex};
        status = std::make_tuple(gravity, angular_rate);
        return status;
    }


    void MotionEmuThread() {
        auto update_time = std::chrono::steady_clock::now();
        Common::Quaternion<float> q = {{0.0f, 0.0f, 0.0f}, 1.0f};
        Common::Quaternion<float> old_q;

        while (!shutdown_event.WaitUntil(update_time)) {
            update_time += update_duration;
            // Rate-continuous is computed on demand in GetStatus(), based on the actual
            // inter-frame time. Nothing to do on the timer thread.
            if (mode == MotionEmuMode::RateContinuous) {
                continue;
            }

            old_q = q;

            {
                std::lock_guard guard{tilt_mutex};

                if (!look_mode) {
                    // Find the quaternion describing current 3DS tilting
                    q = Common::MakeQuaternion(
                        Common::MakeVec(-tilt_direction.y, 0.0f, tilt_direction.x), tilt_angle);
                } else {
                    // Find the quaternion describing current 3DS looking
                    float p =
                        -1.0f * ((Common::PI * 0.25f) +
                                 Common::PI * (-look_direction.y * sensitivity * 100.0f) / 360.0f);
                    float y = Common::PI * (-look_direction.x * sensitivity * 100.0f) / 360.0f;
                    float qw = std::cos(p) * std::cos(y);
                    float qx = std::sin(p) * std::cos(y);
                    float qy = std::cos(p) * std::sin(y);
                    float qz = -1.0f * std::sin(p) * std::sin(y);

                    q = {Common::MakeVec(qx, qy, qz), qw};
                }
            }

            auto inv_q = q.Inverse();

            // Set the gravity vector in world space
            auto gravity = Common::MakeVec(0.0f, -1.0f, 0.0f);

            // Find the angular rate vector in world space
            auto angular_rate = ((q - old_q) * inv_q).xyz * 2;
            angular_rate *= 1000 / update_millisecond / Common::PI * 180;

            // Transform the two vectors from world space to 3DS space
            gravity = QuaternionRotate(inv_q, gravity);
            angular_rate = QuaternionRotate(inv_q, angular_rate);

            // Update the sensor state
            {
                std::lock_guard guard{status_mutex};
                status = std::make_tuple(gravity, angular_rate);
            }
        }
    }
};

// Interface wrapper held by input receiver as a unique_ptr. It holds the implementation class as
// a shared_ptr, which is also observed by the factory class as a weak_ptr. In this way the factory
// can forward all the inputs to the implementation only when it is valid.
class MotionEmuDeviceWrapper : public Input::MotionDevice {
public:
    MotionEmuDeviceWrapper(int update_millisecond, float sensitivity, float tilt_clamp,
                           MotionEmuMode mode, float default_tilt, float tilt_max_angle,
                           bool invert_pitch, bool invert_yaw, bool clamp_pitch_180,
                           bool auto_tilt_y, bool auto_tilt_y_invert, int auto_tilt_y_max_angle,
                           bool auto_tilt_y_prevent_flip) {
        device = std::make_shared<MotionEmuDevice>(
            update_millisecond, sensitivity, tilt_clamp, mode, default_tilt, tilt_max_angle,
            invert_pitch, invert_yaw, clamp_pitch_180, auto_tilt_y, auto_tilt_y_invert,
            auto_tilt_y_max_angle, auto_tilt_y_prevent_flip);
    }


    std::tuple<Common::Vec3<float>, Common::Vec3<float>> GetStatus() const override {
        return device->GetStatus();
    }

    std::shared_ptr<MotionEmuDevice> device;
};

static MotionEmuMode ParseMotionMode(const std::string& mode_str) {
    if (mode_str == "rate_continuous") {
        return MotionEmuMode::RateContinuous;
    }
    return MotionEmuMode::Absolute;
}

static bool ParseBool(const Common::ParamPackage& params, const std::string& key,
                      bool default_value) {
    const std::string value = params.Get(key, default_value ? "1" : "0");
    return value == "1" || value == "true";
}


std::unique_ptr<Input::MotionDevice> MotionEmu::Create(const Common::ParamPackage& params) {
    const int update_period = params.Get("update_period", 20);
    const float sensitivity = params.Get("sensitivity", 0.05f);
    const float tilt_clamp = params.Get("tilt_clamp", 90.0f);
    const float default_tilt = params.Get("default_tilt", 90.0f);
    const float tilt_max_angle = params.Get("tilt_max_angle", 90.0f);
    const bool invert_pitch = ParseBool(params, "invert_pitch", true);
    const bool invert_yaw = ParseBool(params, "invert_yaw", false);
    const bool clamp_pitch_180 = ParseBool(params, "clamp_pitch_180", true);
    const bool auto_tilt_y = ParseBool(params, "auto_tilt_y", true);
    const bool auto_tilt_y_invert = ParseBool(params, "auto_tilt_y_invert", false);
    const int auto_tilt_y_max_angle = params.Get("auto_tilt_y_max_angle", 180);
    const bool auto_tilt_y_prevent_flip = ParseBool(params, "auto_tilt_y_prevent_flip", true);
    const MotionEmuMode mode = ParseMotionMode(params.Get("mode", "absolute"));

    current_mode = mode;

    auto device_wrapper = std::make_unique<MotionEmuDeviceWrapper>(
        update_period, sensitivity, tilt_clamp, mode, default_tilt, tilt_max_angle, invert_pitch,
        invert_yaw, clamp_pitch_180, auto_tilt_y, auto_tilt_y_invert, auto_tilt_y_max_angle,
        auto_tilt_y_prevent_flip);

    // Previously created device is disconnected here. Having two motion devices for 3DS is not
    // expected.
    current_device = device_wrapper->device;
    return std::move(device_wrapper);
}

MotionEmuMode MotionEmu::GetMode() const {
    return current_mode;
}

void MotionEmu::BeginTilt(int x, int y) {
    if (auto ptr = current_device.lock()) {
        ptr->BeginTilt(x, y);
    }
}

void MotionEmu::BeginLook(int x, int y) {
    if (auto ptr = current_device.lock()) {
        ptr->BeginLook(x, y);
    }
}

void MotionEmu::Tilt(int x, int y) {
    if (auto ptr = current_device.lock()) {
        ptr->Tilt(x, y);
    }
}

void MotionEmu::Look(int x, int y) {
    if (auto ptr = current_device.lock()) {
        ptr->Look(x, y);
    }
}

void MotionEmu::EndTilt() {
    if (auto ptr = current_device.lock()) {
        ptr->EndTilt();
    }
}

void MotionEmu::EndLook() {
    if (auto ptr = current_device.lock()) {
        ptr->EndLook();
    }
}

void MotionEmu::AddDelta(float dx, float dy) {
    if (auto ptr = current_device.lock()) {
        ptr->AddDelta(dx, dy);
    }
}

} // namespace InputCommon
