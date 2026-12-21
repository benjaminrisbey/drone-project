#include "fc/filter.hpp"

#include <cmath>
#include <numbers>

namespace fc {

Pt1Filter::Pt1Filter(float cutoff_hz, float dt) noexcept {
    configure(cutoff_hz, dt);
}

void Pt1Filter::configure(float cutoff_hz, float dt) noexcept {
    if (cutoff_hz <= 0.0F || dt <= 0.0F) {
        k_ = 1.0F;
        return;
    }
    const float rc = 1.0F / (2.0F * std::numbers::pi_v<float> * cutoff_hz);
    k_ = 1.0F - std::exp(-dt / rc);
}

float Pt1Filter::apply(float input) noexcept {
    out_ += k_ * (input - out_);
    return out_;
}

void Pt1Filter::reset(float value) noexcept {
    out_ = value;
}

float Pt1Filter::value() const noexcept {
    return out_;
}

float Pt1Filter::gain() const noexcept {
    return k_;
}

Pt1Filter3::Pt1Filter3(float cutoff_hz, float dt) noexcept {
    configure(cutoff_hz, dt);
}

void Pt1Filter3::configure(float cutoff_hz, float dt) noexcept {
    for (Pt1Filter& f : axes_) {
        f.configure(cutoff_hz, dt);
    }
}

Vec3 Pt1Filter3::apply(Vec3 input) noexcept {
    return {
        .x = axes_[0].apply(input.x), .y = axes_[1].apply(input.y), .z = axes_[2].apply(input.z)};
}

void Pt1Filter3::reset(Vec3 value) noexcept {
    axes_[0].reset(value.x);
    axes_[1].reset(value.y);
    axes_[2].reset(value.z);
}

Vec3 Pt1Filter3::value() const noexcept {
    return {.x = axes_[0].value(), .y = axes_[1].value(), .z = axes_[2].value()};
}

Pt2Filter3::Pt2Filter3(float cutoff_hz, float dt) noexcept {
    configure(cutoff_hz, dt);
}

void Pt2Filter3::configure(float cutoff_hz, float dt) noexcept {
    first_.configure(cutoff_hz * kPt2CutoffCorrection, dt);
    second_.configure(cutoff_hz * kPt2CutoffCorrection, dt);
}

Vec3 Pt2Filter3::apply(Vec3 input) noexcept {
    return second_.apply(first_.apply(input));
}

void Pt2Filter3::reset(Vec3 value) noexcept {
    first_.reset(value);
    second_.reset(value);
}

Vec3 Pt2Filter3::value() const noexcept {
    return second_.value();
}

Pt3Filter::Pt3Filter(float cutoff_hz, float dt) noexcept {
    configure(cutoff_hz, dt);
}

void Pt3Filter::configure(float cutoff_hz, float dt) noexcept {
    for (Pt1Filter& stage : stages_) {
        stage.configure(cutoff_hz * kPt3CutoffCorrection, dt);
    }
}

float Pt3Filter::apply(float input) noexcept {
    float value = input;
    for (Pt1Filter& stage : stages_) {
        value = stage.apply(value);
    }
    return value;
}

void Pt3Filter::reset(float value) noexcept {
    for (Pt1Filter& stage : stages_) {
        stage.reset(value);
    }
}

float Pt3Filter::value() const noexcept {
    return stages_[2].value();
}

} // namespace fc
