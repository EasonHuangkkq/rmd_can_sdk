#include "rmd_can_sdk/heima_driver_sdk.h"

#include "rmd_can_sdk/common.h"
#include "rmd_can_sdk/rmd_can_config.h"
#include "rmd_can_sdk/rmd_can_transport.h"
#include "rmd_can_sdk/rmd_protocol.h"
#include "rmd_can_sdk/rmd_types.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <thread>

namespace {

constexpr int Unsupported = std::numeric_limits<int>::max();

DriverSDK::motorActualStruct toPublicActual(RmdCanSdk::MotorActual const& actual,
                                            RmdCanSdk::MotorParameters const& params) {
    DriverSDK::motorActualStruct out;
    out.pos = params.polarity * (actual.pos - params.countBias);
    out.vel = params.polarity * actual.vel;
    out.tor = params.polarity * actual.tor;
    out.temp = actual.temp;
    out.driveTemp = actual.driveTemp;
    out.voltage = actual.voltage;
    out.statusWord = actual.statusWord;
    out.errorCode = actual.errorCode;
    return out;
}

RmdCanSdk::MotorTarget toInternalTarget(DriverSDK::motorTargetStruct const& target,
                                        RmdCanSdk::MotorParameters const& params) {
    RmdCanSdk::MotorTarget out;
    float pos = RmdCanSdk::clamp(target.pos, params.minimumPosition, params.maximumPosition);
    float tor = RmdCanSdk::clamp(target.tor, -params.maximumTorque, params.maximumTorque);
    out.pos = params.polarity * pos + params.countBias;
    out.vel = params.polarity * target.vel;
    out.tor = params.polarity * tor;
    out.kp = target.kp;
    out.kd = target.kd;
    out.enabled = target.enabled;
    return out;
}

} // namespace

namespace DriverSDK {

class DriverSDK::Impl {
public:
    struct MotorRuntimeState {
        RmdCanSdk::FeedbackFrameTracker::Clock::time_point lastMitReply{};
        RmdCanSdk::FeedbackFrameTracker::Clock::time_point lastStatus2Reply{};
        int txFailureCount = 0;
        int rxTimeoutCount = 0;
        bool stale = true;
    };

    struct MasterRuntime {
        RmdCanSdk::MasterConfig config;
        RmdCanSdk::SocketCanTransport transport;
        RmdCanSdk::FeedbackFrameTracker mitFrame;
        RmdCanSdk::FeedbackFrameTracker status2Frame;
        std::vector<int> motorIndexes;
        std::vector<RmdCanSdk::MotorActual> workingActuals;
        std::vector<MotorRuntimeState> motorStates;
        std::unique_ptr<RmdCanSdk::TripleBuffer<std::vector<RmdCanSdk::MotorTarget>>> targetBuffer;
        std::unique_ptr<RmdCanSdk::TripleBuffer<std::vector<RmdCanSdk::MotorActual>>> actualBuffer;
        std::thread txThread;
        std::thread rxThread;
        int receiveFailureCount = 0;
    };

    ~Impl() {
        stop();
    }

    void init(char const* xmlFile) {
        stop();
        config_ = RmdCanSdk::loadConfig(xmlFile);
        motors_ = config_.motors;
        start();
    }

    int totalMotorCount() const {
        return config_.totalMotorCount;
    }

    std::vector<int> activeMotors() const {
        std::vector<int> ret;
        for (auto const& motor : motors_) {
            ret.push_back(motor.alias - 1);
        }
        return ret;
    }

    int setTargets(std::vector<motorTargetStruct> const& data) {
        if (static_cast<int>(data.size()) != config_.totalMotorCount || masters_.empty()) {
            return std::numeric_limits<int>::min();
        }
        std::vector<RmdCanSdk::MotorTarget> targets(static_cast<std::size_t>(config_.totalMotorCount));
        for (auto const& motor : motors_) {
            std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
            targets[index] = toInternalTarget(data[index], motor.parameters);
        }
        for (auto& master : masters_) {
            if (master->targetBuffer != nullptr) {
                master->targetBuffer->publish(targets);
            }
        }
        return 0;
    }

    int getActuals(std::vector<motorActualStruct>& data) {
        if (static_cast<int>(data.size()) != config_.totalMotorCount || masters_.empty()) {
            return std::numeric_limits<int>::min();
        }
        for (auto& item : data) {
            item = motorActualStruct{};
        }
        std::vector<RmdCanSdk::MotorActual> actuals(static_cast<std::size_t>(config_.totalMotorCount));
        for (auto const& master : masters_) {
            if (master->actualBuffer == nullptr) {
                continue;
            }
            master->actualBuffer->readInto(actuals);
            for (int motorIndex : master->motorIndexes) {
                auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
                data[index] = toPublicActual(actuals[index], motor.parameters);
            }
        }
        return 0;
    }

    int setCountBias(std::vector<int> const& countBias) {
        if (static_cast<int>(countBias.size()) != config_.totalMotorCount) {
            return -1;
        }
        for (auto& motor : motors_) {
            motor.parameters.countBias = static_cast<float>(countBias[static_cast<std::size_t>(motor.alias - 1)]);
        }
        return 0;
    }

private:
    void start() {
        stop_.store(false);
        std::map<int, RmdCanSdk::MasterConfig> masterConfigs;
        for (auto const& master : config_.masters) {
            masterConfigs[master.order] = master;
        }

        std::map<int, MasterRuntime*> byOrder;
        for (auto const& motor : motors_) {
            auto masterConfig = masterConfigs.find(motor.master);
            if (masterConfig == masterConfigs.end()) {
                throw std::runtime_error("RMD CAN slave references missing CAN master");
            }
            MasterRuntime* runtime = nullptr;
            auto runtimeIt = byOrder.find(motor.master);
            if (runtimeIt == byOrder.end()) {
                auto created = std::make_unique<MasterRuntime>();
                created->config = masterConfig->second;
                runtime = created.get();
                byOrder[motor.master] = runtime;
                masters_.push_back(std::move(created));
            } else {
                runtime = runtimeIt->second;
            }
            runtime->motorIndexes.push_back(static_cast<int>(&motor - motors_.data()));
        }

        for (auto& master : masters_) {
            std::vector<int> slaveIds;
            for (int motorIndex : master->motorIndexes) {
                slaveIds.push_back(motors_[static_cast<std::size_t>(motorIndex)].slaveId);
            }
            std::vector<RmdCanSdk::MotorTarget> initialTargets(static_cast<std::size_t>(config_.totalMotorCount));
            std::vector<RmdCanSdk::MotorActual> initialActuals(static_cast<std::size_t>(config_.totalMotorCount));
            for (int motorIndex : master->motorIndexes) {
                auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                if (motor.alias > 0 && motor.alias <= static_cast<int>(initialActuals.size())) {
                    initialActuals[static_cast<std::size_t>(motor.alias - 1)].statusWord = 0x0000;
                }
            }
            master->workingActuals = initialActuals;
            master->motorStates.assign(static_cast<std::size_t>(config_.totalMotorCount), MotorRuntimeState{});
            master->targetBuffer = std::make_unique<RmdCanSdk::TripleBuffer<std::vector<RmdCanSdk::MotorTarget>>>(initialTargets);
            master->actualBuffer = std::make_unique<RmdCanSdk::TripleBuffer<std::vector<RmdCanSdk::MotorActual>>>(initialActuals);
            master->mitFrame.setExpectedFromSlaveIds(slaveIds);
            master->status2Frame.setExpectedFromSlaveIds(slaveIds);
            if (master->transport.open(master->config.device) != 0) {
                throw std::runtime_error("opening SocketCAN device failed: " + master->config.device);
            }
            master->txThread = std::thread(&Impl::txLoop, this, master.get());
            master->rxThread = std::thread(&Impl::rxLoop, this, master.get());
        }
    }

    void stop() {
        stop_.store(true);
        for (auto& master : masters_) {
            if (master->txThread.joinable()) {
                master->txThread.join();
            }
            if (master->rxThread.joinable()) {
                master->rxThread.join();
            }
            master->transport.close();
        }
        masters_.clear();
    }

    std::chrono::nanoseconds feedbackTimeout(MasterRuntime const* master) const {
        std::chrono::nanoseconds const period(config_.periodNs * std::max(1, master->config.division));
        std::chrono::nanoseconds const minTimeout =
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(20));
        std::chrono::nanoseconds const timeout = period * 5;
        return timeout < minTimeout ? minTimeout : timeout;
    }

    void publishActuals(MasterRuntime* master) {
        if (master->actualBuffer != nullptr) {
            master->actualBuffer->publish(master->workingActuals);
        }
    }

    void markMissingStale(MasterRuntime* master, RmdCanSdk::FeedbackFrameTracker const& tracker) {
        for (int motorIndex : master->motorIndexes) {
            auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
            if (tracker.isReceived(motor.slaveId)) {
                continue;
            }
            std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
            if (index < master->motorStates.size()) {
                master->motorStates[index].rxTimeoutCount++;
                master->motorStates[index].stale = true;
            }
            master->workingActuals[index].statusWord = 0xffff;
            master->workingActuals[index].errorCode = 1;
        }
    }

    void publishTimedOutFrames(MasterRuntime* master,
                               RmdCanSdk::FeedbackFrameTracker::Clock::time_point now) {
        auto const timeout = feedbackTimeout(master);
        if (master->mitFrame.shouldPublishTimeout(now, timeout)) {
            markMissingStale(master, master->mitFrame);
            publishActuals(master);
            master->mitFrame.reset();
        }
    }

    void recordSendFailure(MasterRuntime* master, int motorIndex) {
        auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
        std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
        if (index < master->motorStates.size()) {
            master->motorStates[index].txFailureCount++;
        }
    }

    void txLoop(MasterRuntime* master) {
        auto period = std::chrono::nanoseconds(config_.periodNs * std::max(1, master->config.division));
        std::vector<RmdCanSdk::MotorTarget> targets(static_cast<std::size_t>(config_.totalMotorCount));
        std::uint64_t tick = 0;
        while (!stop_.load()) {
            auto started = std::chrono::steady_clock::now();
            if (master->targetBuffer != nullptr) {
                master->targetBuffer->readInto(targets);
                for (int motorIndex : master->motorIndexes) {
                    auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                    auto const& target = targets[static_cast<std::size_t>(motor.alias - 1)];
                    auto data = target.enabled == 1
                        ? RmdCanSdk::packMit(target.pos, target.vel, target.kp, target.kd, target.tor,
                                             motor.parameters.maximumTorque)
                        : RmdCanSdk::packMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                                             motor.parameters.maximumTorque);
                    if (master->transport.send(RmdCanSdk::mitTxId(motor.motorId), data.data(),
                                               static_cast<int>(data.size())) < 0) {
                        recordSendFailure(master, motorIndex);
                    }
                }
                if (tick % 20 == 0) {
                    unsigned char status2[8] = {0x9C, 0, 0, 0, 0, 0, 0, 0};
                    for (int motorIndex : master->motorIndexes) {
                        auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                        if (master->transport.send(RmdCanSdk::standardTxId(motor.motorId), status2, 8) < 0) {
                            recordSendFailure(master, motorIndex);
                        }
                    }
                }
            }
            tick++;
            std::this_thread::sleep_until(started + period);
        }
    }

    void rxLoop(MasterRuntime* master) {
        while (!stop_.load()) {
            RmdCanSdk::CanFrame frame;
            int const received = master->transport.receive(frame, 50);
            if (received < 0) {
                master->receiveFailureCount++;
                publishTimedOutFrames(master, RmdCanSdk::FeedbackFrameTracker::Clock::now());
                continue;
            }
            if (received == 0) {
                publishTimedOutFrames(master, RmdCanSdk::FeedbackFrameTracker::Clock::now());
                continue;
            }
            for (int motorIndex : master->motorIndexes) {
                auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                if (frame.id != RmdCanSdk::mitRxId(motor.motorId)) {
                    continue;
                }
                std::vector<unsigned char> data(frame.data.begin(), frame.data.begin() + frame.length);
                auto feedback = RmdCanSdk::parseMitReply(data, motor.motorId, motor.parameters.maximumTorque);
                if (!feedback.valid) {
                    continue;
                }
                std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
                RmdCanSdk::applyMitFeedback(master->workingActuals[index], feedback);
                auto const now = RmdCanSdk::FeedbackFrameTracker::Clock::now();
                if (index < master->motorStates.size()) {
                    master->motorStates[index].lastMitReply = now;
                    master->motorStates[index].stale = false;
                }
                if (master->mitFrame.markReceived(motor.slaveId, now)) {
                    publishActuals(master);
                }
            }
            for (int motorIndex : master->motorIndexes) {
                auto const& motor = motors_[static_cast<std::size_t>(motorIndex)];
                if (frame.id != RmdCanSdk::standardRxId(motor.motorId)) {
                    continue;
                }
                std::vector<unsigned char> data(frame.data.begin(), frame.data.begin() + frame.length);
                auto feedback = RmdCanSdk::parseStatus2Reply(data, motor.parameters.torqueConstant);
                if (!feedback.valid) {
                    continue;
                }
                std::size_t const index = static_cast<std::size_t>(motor.alias - 1);
                RmdCanSdk::applyStatus2Feedback(master->workingActuals[index], feedback);
                auto const now = RmdCanSdk::FeedbackFrameTracker::Clock::now();
                if (index < master->motorStates.size()) {
                    master->motorStates[index].lastStatus2Reply = now;
                }
                master->status2Frame.markReceived(motor.slaveId, now);
            }
            publishTimedOutFrames(master, RmdCanSdk::FeedbackFrameTracker::Clock::now());
        }
    }

    RmdCanSdk::Config config_;
    std::vector<RmdCanSdk::MotorConfig> motors_;
    std::vector<std::unique_ptr<MasterRuntime>> masters_;
    std::atomic<bool> stop_{false};
};

motorSDOClass::motorSDOClass(int i) : i(i) {}

motorREGClass::motorREGClass(int i) : i(i) {}

DriverSDK& DriverSDK::instance() {
    static DriverSDK instance;
    return instance;
}

DriverSDK::DriverSDK() : impl_(new Impl()) {}

DriverSDK::~DriverSDK() {
    delete impl_;
}

void DriverSDK::setCPU(unsigned short) {}

int DriverSDK::setCPUs(std::vector<unsigned short> const& cpus, std::string const& bus) {
    return bus == "CAN" && cpus.size() == 3 ? 0 : -1;
}

void DriverSDK::setMaxCurr(std::vector<unsigned short> const&) {}

int DriverSDK::setMode(std::vector<char> const&) {
    return 0;
}

void DriverSDK::init(char const* xmlFile) {
    try {
        impl_->init(xmlFile);
    } catch (std::exception const& e) {
        std::cerr << "rmd_can_sdk init failed: " << e.what() << "\n";
        throw;
    }
}

int DriverSDK::getLeftDigitNr() {
    return 0;
}

int DriverSDK::getRightDigitNr() {
    return 0;
}

int DriverSDK::getTotalMotorNr() {
    return impl_->totalMotorCount();
}

std::vector<int> DriverSDK::getActiveMotors() {
    return impl_->activeMotors();
}

int DriverSDK::setCntBias(std::vector<int> const& cntBias) {
    return impl_->setCountBias(cntBias);
}

int DriverSDK::fillSDO(motorSDOClass& data, char const*) {
    data.state = -1;
    return Unsupported;
}

void DriverSDK::getIMU(imuStruct& data) {
    data = imuStruct{};
}

int DriverSDK::getSensor(std::vector<sensorStruct>& data) {
    for (auto& sensor : data) {
        sensor = sensorStruct{};
    }
    return Unsupported;
}

int DriverSDK::setDigitTarget(std::vector<digitTargetStruct> const&) {
    return Unsupported;
}

int DriverSDK::getDigitActual(std::vector<digitActualStruct>&) {
    return Unsupported;
}

int DriverSDK::setMotorTarget(std::vector<motorTargetStruct> const& data) {
    return impl_->setTargets(data);
}

int DriverSDK::getMotorActual(std::vector<motorActualStruct>& data) {
    return impl_->getActuals(data);
}

int DriverSDK::getEncoderCount(std::vector<int>& data) {
    if (static_cast<int>(data.size()) != getTotalMotorNr()) {
        return std::numeric_limits<int>::min();
    }
    std::fill(data.begin(), data.end(), 0);
    return 1;
}

int DriverSDK::sendMotorSDORequest(motorSDOClass const&) {
    return Unsupported;
}

int DriverSDK::recvMotorSDOResponse(motorSDOClass& data) {
    data.state = -1;
    return Unsupported;
}

int DriverSDK::sendMotorREGRequest(motorREGClass const&) {
    return Unsupported;
}

int DriverSDK::recvMotorREGResponse(motorREGClass&) {
    return Unsupported;
}

int DriverSDK::calibrate(int) {
    return Unsupported;
}

void DriverSDK::advance() {}

std::string DriverSDK::version() {
    return "0.1.0-rmd-can";
}

} // namespace DriverSDK
