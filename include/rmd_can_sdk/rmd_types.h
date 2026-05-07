#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace RmdCanSdk {

constexpr float Pi = 3.14159265358979323846f;

struct MotorParameters {
    float polarity = 1.0f;
    float countBias = 0.0f;
    float encoderResolution = 1.0f;
    float gearRatioTor = 1.0f;
    float gearRatioPosVel = 1.0f;
    float ratedCurrent = 1.0f;
    float torqueConstant = 1.0f;
    float ratedTorque = 1.0f;
    float maximumTorque = 1.0f;
    float minimumPosition = -1.0f;
    float maximumPosition = 1.0f;
};

struct MotorTarget {
    float pos = 0.0f;
    float vel = 0.0f;
    float tor = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
    int enabled = 0;
};

struct MotorActual {
    float pos = 0.0f;
    float vel = 0.0f;
    float tor = 0.0f;
    short temp = 0;
    short driveTemp = 0;
    unsigned short voltage = 0;
    unsigned short statusWord = 65535;
    unsigned short errorCode = 0;
};

struct MotorConfig {
    int alias = 0;
    int master = 0;
    int motorId = 0;
    int slaveId = 0;
    std::string type;
    MotorParameters parameters;
};

struct MasterConfig {
    int order = 0;
    std::string device;
    int baudrate = 1000000;
    bool canfd = false;
    int dbaudrate = 5000000;
    int division = 1;
};

struct Config {
    long periodNs = 1000000L;
    int totalMotorCount = 0;
    std::vector<MasterConfig> masters;
    std::vector<MotorConfig> motors;
};

template <typename T>
class TripleBuffer {
public:
    explicit TripleBuffer(T initial = T{}) {
        buffers_[0] = initial;
        buffers_[1] = initial;
        buffers_[2] = initial;
    }

    void publish(T const& value) {
        buffers_[writing_] = value;
        writing_ = latest_.exchange(writing_, std::memory_order_acq_rel);
        dirty_.store(true, std::memory_order_release);
    }

    T read() const {
        T out;
        readInto(out);
        return out;
    }

    void readInto(T& out) const {
        if (dirty_.exchange(false, std::memory_order_acq_rel)) {
            reading_ = latest_.exchange(reading_, std::memory_order_acq_rel);
        }
        out = buffers_[reading_];
    }

private:
    // SPSC ownership model:
    // producer owns writing_, consumer owns reading_, latest_ is the complete
    // frame exchanged between them, and dirty_ prevents repeated reads from
    // rotating stale frames back into latest_. Do not share one instance across
    // multiple producers or multiple consumers.
    std::array<T, 3> buffers_{};
    mutable std::atomic<int> latest_{0};
    mutable std::atomic<bool> dirty_{false};
    int writing_ = 1;
    mutable int reading_ = 2;
};

class MaskTracker {
public:
    void setExpectedFromSlaveIds(std::vector<int> const& slaveIds);
    bool markReceived(int slaveId);
    bool expects(int slaveId) const;
    bool isReceived(int slaveId) const;
    void resetCurrent();
    std::uint64_t expectedMask() const { return expectedMask_; }
    std::uint64_t currentMask() const { return currentMask_; }

private:
    static std::uint64_t bitForSlaveId(int slaveId);

    std::uint64_t expectedMask_ = 0;
    std::uint64_t currentMask_ = 0;
};

class FeedbackFrameTracker {
public:
    using Clock = std::chrono::steady_clock;

    void setExpectedFromSlaveIds(std::vector<int> const& slaveIds);
    bool markReceived(int slaveId, Clock::time_point now);
    bool shouldPublishTimeout(Clock::time_point now, Clock::duration timeout) const;
    bool isReceived(int slaveId) const;
    void reset();
    std::uint64_t expectedMask() const { return mask_.expectedMask(); }
    std::uint64_t currentMask() const { return mask_.currentMask(); }

private:
    MaskTracker mask_;
    bool active_ = false;
    Clock::time_point started_{};
};

float clamp(float value, float min, float max);

} // namespace RmdCanSdk
