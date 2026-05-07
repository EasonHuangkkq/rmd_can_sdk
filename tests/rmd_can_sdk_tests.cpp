#include "rmd_can_sdk/heima_driver_sdk.h"
#include "rmd_can_sdk/rmd_can_config.h"
#include "rmd_can_sdk/rmd_motion_plan.h"
#include "rmd_can_sdk/rmd_protocol.h"
#include "rmd_can_sdk/rmd_types.h"

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <thread>
#include <vector>

namespace {

void require(bool condition, std::string const& message) {
    if (!condition) {
        std::cerr << "FAIL: " << message << "\n";
        std::exit(1);
    }
}

std::string writeTempConfig() {
    std::string const path = "/tmp/rmd_can_sdk_test_config.xml";
    std::ofstream out(path);
    out << R"(<?xml version="1.0" encoding="UTF-8"?>
<Config>
  <CAN>
    <Devices>
      <Device type="RMD-X12-P20-320">
        <MinP>-12.5</MinP><MaxP>12.5</MaxP>
        <MinV>-45</MinV><MaxV>45</MaxV>
        <MinKp>0</MinKp><MaxKp>500</MaxKp>
        <MinKd>0</MinKd><MaxKd>5</MaxKd>
        <MinT>-24</MinT><MaxT>24</MaxT>
      </Device>
    </Devices>
    <Categories>
      <Category name="driver">
        <Type master_ids="14" masters="0">RMD-X12-P20-320</Type>
        <Type master_ids="15" masters="0">RMD-X12-P20-320</Type>
      </Category>
    </Categories>
    <Masters period="1000000">
      <Master order="0" device="can0" canhal="false" baudrate="1000000" canfd="false" dbaudrate="5000000" division="1"/>
    </Masters>
    <Slaves>
      <Slave master="0" master_ids="14" slave_id="14" alias="1" type="RMD-X12-P20-320">1</Slave>
      <Slave master="0" master_ids="15" slave_id="15" alias="2" type="RMD-X12-P20-320">1</Slave>
      <Slave master="0" master_ids="16" slave_id="16" alias="3" type="Damiao DM-J4310">1</Slave>
    </Slaves>
  </CAN>
  <Motors>
    <Motor limb="0" motor="0" alias="1">
      <Polarity>1</Polarity><CountBias>0</CountBias><EncoderResolution>131072</EncoderResolution>
      <GearRatioTor>20</GearRatioTor><GearRatioPosVel>20</GearRatioPosVel>
      <RatedCurrent>42.42</RatedCurrent><TorqueConstant>2.81</TorqueConstant>
      <RatedTorque>85</RatedTorque><MaximumTorque>320</MaximumTorque>
      <MinimumPosition>-1</MinimumPosition><MaximumPosition>1</MaximumPosition>
    </Motor>
    <Motor limb="0" motor="1" alias="2">
      <Polarity>-1</Polarity><CountBias>0.25</CountBias><EncoderResolution>131072</EncoderResolution>
      <GearRatioTor>20</GearRatioTor><GearRatioPosVel>20</GearRatioPosVel>
      <RatedCurrent>42.42</RatedCurrent><TorqueConstant>2.81</TorqueConstant>
      <RatedTorque>85</RatedTorque><MaximumTorque>320</MaximumTorque>
      <MinimumPosition>-2</MinimumPosition><MaximumPosition>2</MaximumPosition>
    </Motor>
  </Motors>
</Config>
)";
    return path;
}

void testMitCodec() {
    auto zero = RmdCanSdk::packMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    std::vector<unsigned char> expected{0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00};
    require(std::vector<unsigned char>(zero.begin(), zero.end()) == expected, "MIT zero command bytes must match Python codec");

    auto reply = RmdCanSdk::parseMitReply({14, 0x7f, 0xff, 0x7f, 0xf7, 0xff, 0x00, 0x00}, 14);
    require(reply.valid, "MIT reply with matching motor id is valid");
    require(reply.motorId == 14, "MIT reply motor id parsed");
    require(std::fabs(reply.positionRad) < 0.001f, "MIT reply position near zero");
}

void testMitV44ScalingUsesDynamicTorqueAndKd50() {
    require(std::fabs(RmdCanSdk::RmdPMin + 12.566f) < 0.0001f, "V4.4 MIT p_min is -12.566rad");
    require(std::fabs(RmdCanSdk::RmdPMax - 12.566f) < 0.0001f, "V4.4 MIT p_max is 12.566rad");
    require(std::fabs(RmdCanSdk::RmdKdMax - 50.0f) < 0.0001f, "V4.4 MIT kd max is 50");

    auto command = RmdCanSdk::packMit(0.0f, 0.0f, 0.0f, 10.0f, 41.68498f, 100.0f);
    std::vector<unsigned char> expected{0x80, 0x00, 0x80, 0x00, 0x00, 0x33, 0x3B, 0x55};
    require(std::vector<unsigned char>(command.begin(), command.end()) == expected,
            "V4.4 MIT command scales kd over 0..50 and t_ff over +/-motor maximum torque");

    auto feedback = RmdCanSdk::parseMitReply({14, 0x80, 0x00, 0x80, 0x0B, 0x55, 0x00, 0x00}, 14, 100.0f);
    require(feedback.valid, "V4.4 MIT feedback with dynamic torque range is valid");
    require(std::fabs(feedback.feedbackTorqueNm - 41.68498f) < 0.05f,
            "V4.4 MIT feedback torque decodes over +/-motor maximum torque");
}

void testStatus2TorqueEstimate() {
    auto feedback = RmdCanSdk::parseStatus2Reply({0x9C, 0x20, 0x64, 0x00, 0x0C, 0x00, 0x4E, 0x00}, 2.81f);
    require(feedback.valid, "0x9C status2 reply is valid");
    require(std::fabs(feedback.iqA - 1.0f) < 0.0001f, "0x9C iq decodes as 0.01A/LSB");
    require(std::fabs(feedback.estimatedTorqueNm - 2.81f) < 0.0001f, "actual torque estimate uses 0x9C iq * torque constant");
    require(feedback.speedDps == 12, "0x9C speed parses as dps");
    require(feedback.angleDeg == 78, "0x9C angle parses as output degrees");
}

void testMultiturnAngleParsesHundredthDegrees() {
    auto feedback = RmdCanSdk::parseMultiturnAngleReply({0x92, 0x00, 0x00, 0x00, 0x3C, 0xFF, 0xFF, 0xFF});
    require(feedback.valid, "0x92 multiturn angle reply is valid");
    require(feedback.rawAngleCentideg == -196, "0x92 multiturn angle parses signed little-endian centidegrees");
    require(std::fabs(feedback.angleDeg + 1.96f) < 0.0001f, "0x92 angle scales as 0.01deg/LSB");
    require(std::fabs(feedback.angleRad - (-1.96f * RmdCanSdk::Pi / 180.0f)) < 0.0001f,
            "0x92 angle also reports radians");
}

void testStatus1BrakeCommandAndErrorFlags() {
    auto feedback = RmdCanSdk::parseStatus1Reply({0x9A, 0x18, 0x21, 0x01, 0xB4, 0x02, 0x16, 0x00});
    require(feedback.valid, "0x9A status1 reply is valid");
    require(feedback.temperatureC == 24, "0x9A temperature parses as signed Celsius");
    require(feedback.mosTemperatureC == 33, "0x9A MOS temperature parses as signed Celsius");
    require(feedback.brakeReleaseCommandState == 1, "0x9A DATA[3] exposes RlyCtrlRslt command state");
    require(feedback.brakeReleaseCommandActive, "0x9A DATA[3] command state true means release command active");
    require(std::fabs(feedback.voltageV - 69.2f) < 0.0001f, "0x9A voltage parses as 0.1V/LSB");
    require(feedback.errorState == 0x0016, "0x9A error state parses little-endian");
    require((feedback.errorState & RmdCanSdk::Status1ErrorStall) != 0, "0x0002 means stall per PDF table");
    require((feedback.errorState & RmdCanSdk::Status1ErrorLowVoltage) != 0, "0x0004 means low voltage per PDF table");
    require((feedback.errorState & RmdCanSdk::Status1ErrorPhaseCurrentOverCurrent) != 0,
            "0x0010 means phase current over-current per PDF table");
}

void testObservationUsesMitPositionAndStatus2AuxiliaryData() {
    RmdCanSdk::MotorActual actual;
    RmdCanSdk::MitFeedback mit;
    mit.valid = true;
    mit.positionRad = 1.25f;
    mit.velocityRadS = -0.5f;
    mit.feedbackTorqueNm = 3.0f;

    RmdCanSdk::applyMitFeedback(actual, mit);
    require(std::fabs(actual.pos - 1.25f) < 0.0001f, "MIT feedback owns observation position");
    require(std::fabs(actual.vel + 0.5f) < 0.0001f, "MIT feedback owns observation velocity");
    require(actual.statusWord == 0x0237, "MIT feedback marks motor healthy");
    require(actual.errorCode == 0, "MIT feedback clears observation error");

    RmdCanSdk::Status2Feedback status2;
    status2.valid = true;
    status2.angleRad = -2.0f;
    status2.speedDps = 123;
    status2.estimatedTorqueNm = 4.5f;
    status2.temperatureC = 42;

    RmdCanSdk::applyStatus2Feedback(actual, status2);
    require(std::fabs(actual.pos - 1.25f) < 0.0001f, "0x9C must not overwrite MIT observation position");
    require(std::fabs(actual.vel + 0.5f) < 0.0001f, "0x9C must not overwrite MIT observation velocity");
    require(std::fabs(actual.tor - 4.5f) < 0.0001f, "0x9C updates auxiliary torque estimate");
    require(actual.temp == 42, "0x9C updates auxiliary temperature");
    require(actual.statusWord == 0x0237, "0x9C auxiliary data must not downgrade MIT health");
    require(actual.errorCode == 0, "0x9C auxiliary data must not set observation error");
}

void testConfigParser() {
    RmdCanSdk::Config config = RmdCanSdk::loadConfig(writeTempConfig());
    require(config.masters.size() == 1, "one CAN master parsed");
    require(config.masters[0].order == 0, "master order parsed");
    require(config.motors.size() == 2, "only RMD enabled slaves parsed");
    require(config.motors[0].alias == 1 && config.motors[0].motorId == 14, "first RMD alias/id parsed");
    require(config.motors[1].alias == 2 && config.motors[1].motorId == 15, "second RMD alias/id parsed");
    require(config.motors[1].parameters.polarity == -1.0f, "motor parameters parsed by alias");
}

void testMaskTracker() {
    RmdCanSdk::MaskTracker mask;
    mask.setExpectedFromSlaveIds({14, 15});
    require(!mask.markReceived(14), "first feedback must not advance complete mask");
    require(mask.markReceived(15), "second feedback completes mask");
    require(mask.currentMask() == 0, "mask resets after completion");
    require(!mask.markReceived(16), "unexpected slave id ignored");
}

void testFeedbackFrameTrackerTimeout() {
    using Tracker = RmdCanSdk::FeedbackFrameTracker;
    Tracker tracker;
    tracker.setExpectedFromSlaveIds({14, 15});
    auto const start = Tracker::Clock::time_point{};
    auto const timeout = std::chrono::milliseconds(20);

    require(!tracker.markReceived(14, start), "first feedback starts partial frame");
    require(tracker.isReceived(14), "received slave is tracked before publish");
    require(!tracker.isReceived(15), "missing slave remains unreceived");
    require(!tracker.shouldPublishTimeout(start + std::chrono::milliseconds(19), timeout),
            "partial frame does not publish before timeout");
    require(tracker.shouldPublishTimeout(start + timeout, timeout),
            "partial frame publishes when timeout expires");
    tracker.reset();
    require(!tracker.isReceived(14), "reset clears received mask after partial publish");
}

void testMitSineTargetsStayInsideConfiguredPositionLimits() {
    constexpr float DegToRad = RmdCanSdk::Pi / 180.0f;
    RmdCanSdk::MotorParameters motor3;
    motor3.minimumPosition = -0.7f;
    motor3.maximumPosition = 1.2f;
    RmdCanSdk::MotorParameters motor4;
    motor4.minimumPosition = -1.5f;
    motor4.maximumPosition = 0.05f;

    RmdCanSdk::SineTargetSpec motor3Spec;
    motor3Spec.centerRad = 0.0f;
    motor3Spec.amplitudeRad = 10.0f * DegToRad;
    auto motor3Check = RmdCanSdk::checkSineTargetWithinLimits(motor3Spec, motor3, 2.0f * DegToRad);
    require(motor3Check.valid, "motor 3 +/-10deg sine target fits inside configured limits with margin");

    RmdCanSdk::SineTargetSpec motor4Spec;
    motor4Spec.centerRad = -75.0f * DegToRad;
    motor4Spec.amplitudeRad = 8.0f * DegToRad;
    auto motor4Check = RmdCanSdk::checkSineTargetWithinLimits(motor4Spec, motor4, 2.0f * DegToRad);
    require(motor4Check.valid, "motor 4 -75deg center +/-8deg sine target keeps margin from lower limit");
    require(std::fabs(motor4Check.minTargetRad - (-83.0f * DegToRad)) < 0.0001f,
            "motor 4 sine minimum is reported");
    require(std::fabs(motor4Check.maxTargetRad - (-67.0f * DegToRad)) < 0.0001f,
            "motor 4 sine maximum is reported");

    RmdCanSdk::SineTargetSpec unsafeMotor4Spec;
    unsafeMotor4Spec.centerRad = -85.0f * DegToRad;
    unsafeMotor4Spec.amplitudeRad = 8.0f * DegToRad;
    auto unsafeCheck = RmdCanSdk::checkSineTargetWithinLimits(unsafeMotor4Spec, motor4, 2.0f * DegToRad);
    require(!unsafeCheck.valid, "unsafe motor 4 sine target below MinimumPosition is rejected");

    auto safeActual = RmdCanSdk::checkAngleWithinLimits(-75.0f * DegToRad, motor4, 2.0f * DegToRad);
    require(safeActual.valid, "standard 0x92 angle inside configured limits passes hard monitor");
    auto unsafeActual = RmdCanSdk::checkAngleWithinLimits(-84.5f * DegToRad, motor4, 2.0f * DegToRad);
    require(!unsafeActual.valid, "standard 0x92 angle too close to lower limit fails hard monitor");

    RmdCanSdk::SineTargetSpec startsAtUpperEnd;
    startsAtUpperEnd.centerRad = -25.0f * DegToRad;
    startsAtUpperEnd.amplitudeRad = 25.0f * DegToRad;
    startsAtUpperEnd.phaseRad = 90.0f * DegToRad;
    require(std::fabs(RmdCanSdk::sineTargetAt(startsAtUpperEnd, 0.0f, 0.2f) - 0.0f) < 0.0001f,
            "phase 90deg starts a sine target at center plus amplitude");
}

void testTripleBufferSnapshotsAreWholeFrames() {
    RmdCanSdk::TripleBuffer<std::vector<int>> buffer(std::vector<int>{0, 0, 0});
    std::atomic<bool> done{false};
    std::thread producer([&]() {
        for (int i = 1; i <= 20000; ++i) {
            buffer.publish(std::vector<int>{i, i, i});
        }
        done.store(true, std::memory_order_release);
    });

    std::vector<int> snapshot{0, 0, 0};
    while (!done.load(std::memory_order_acquire)) {
        buffer.readInto(snapshot);
        require(snapshot[0] == snapshot[1] && snapshot[1] == snapshot[2],
                "triple buffer consumer must observe a whole published frame");
    }
    producer.join();
}

void testPublicApiCompiles() {
    DriverSDK::motorTargetStruct target;
    target.pos = 0.1f;
    target.enabled = 1;
    DriverSDK::motorActualStruct actual;
    (void)actual;
    DriverSDK::DriverSDK& sdk = DriverSDK::DriverSDK::instance();
    require(!sdk.version().empty(), "public DriverSDK API is available");
}

void testUnsupportedCompatibilityApisReturnExplicitUnsupported() {
    DriverSDK::DriverSDK& sdk = DriverSDK::DriverSDK::instance();
    DriverSDK::motorSDOClass sdo(0);
    DriverSDK::motorREGClass reg(0);
    require(sdk.fillSDO(sdo, "TargetPosition") == std::numeric_limits<int>::max(), "fillSDO reports unsupported");
    require(sdo.state == -1, "unsupported SDO marks state as error");
    require(sdk.sendMotorSDORequest(sdo) == std::numeric_limits<int>::max(), "sendMotorSDORequest reports unsupported");
    require(sdk.recvMotorSDOResponse(sdo) == std::numeric_limits<int>::max(), "recvMotorSDOResponse reports unsupported");
    require(sdk.sendMotorREGRequest(reg) == std::numeric_limits<int>::max(), "sendMotorREGRequest reports unsupported");
    require(sdk.recvMotorREGResponse(reg) == std::numeric_limits<int>::max(), "recvMotorREGResponse reports unsupported");
    require(sdk.calibrate(0) == std::numeric_limits<int>::max(), "calibrate reports unsupported");
}

} // namespace

int main() {
    testMitCodec();
    testMitV44ScalingUsesDynamicTorqueAndKd50();
    testStatus2TorqueEstimate();
    testMultiturnAngleParsesHundredthDegrees();
    testStatus1BrakeCommandAndErrorFlags();
    testObservationUsesMitPositionAndStatus2AuxiliaryData();
    testConfigParser();
    testMaskTracker();
    testFeedbackFrameTrackerTimeout();
    testMitSineTargetsStayInsideConfiguredPositionLimits();
    testTripleBufferSnapshotsAreWholeFrames();
    testPublicApiCompiles();
    testUnsupportedCompatibilityApisReturnExplicitUnsupported();
    std::cout << "rmd_can_sdk_tests passed\n";
    return 0;
}
