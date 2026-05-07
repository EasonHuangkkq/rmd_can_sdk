#include "rmd_can_sdk/rmd_can_config.h"

#include "tinyxml2.h"

#include <map>
#include <stdexcept>

namespace RmdCanSdk {
namespace {

tinyxml2::XMLElement* requiredChild(tinyxml2::XMLElement* parent, char const* name) {
    if (parent == nullptr) {
        throw std::runtime_error(std::string("missing parent for ") + name);
    }
    tinyxml2::XMLElement* child = parent->FirstChildElement(name);
    if (child == nullptr) {
        throw std::runtime_error(std::string("missing XML element ") + name);
    }
    return child;
}

float requiredFloat(tinyxml2::XMLElement* parent, char const* name) {
    tinyxml2::XMLElement* child = requiredChild(parent, name);
    return child->FloatText();
}

bool startsWith(std::string const& value, char const* prefix) {
    std::string const p(prefix);
    return value.size() >= p.size() && value.compare(0, p.size(), p) == 0;
}

MotorParameters readMotorParameters(tinyxml2::XMLElement* motor) {
    MotorParameters parameters;
    parameters.polarity = requiredFloat(motor, "Polarity");
    parameters.countBias = requiredFloat(motor, "CountBias");
    parameters.encoderResolution = requiredFloat(motor, "EncoderResolution");
    parameters.gearRatioTor = requiredFloat(motor, "GearRatioTor");
    parameters.gearRatioPosVel = requiredFloat(motor, "GearRatioPosVel");
    parameters.ratedCurrent = requiredFloat(motor, "RatedCurrent");
    parameters.torqueConstant = requiredFloat(motor, "TorqueConstant");
    parameters.ratedTorque = requiredFloat(motor, "RatedTorque");
    parameters.maximumTorque = requiredFloat(motor, "MaximumTorque");
    parameters.minimumPosition = requiredFloat(motor, "MinimumPosition");
    parameters.maximumPosition = requiredFloat(motor, "MaximumPosition");
    return parameters;
}

std::map<int, MotorParameters> readMotorParameterMap(tinyxml2::XMLElement* root, int& totalMotorCount) {
    std::map<int, MotorParameters> ret;
    totalMotorCount = 0;
    tinyxml2::XMLElement* motors = requiredChild(root, "Motors");
    tinyxml2::XMLElement* motor = motors->FirstChildElement("Motor");
    while (motor != nullptr) {
        int const alias = motor->IntAttribute("alias", 0);
        if (alias > 0) {
            ret[alias] = readMotorParameters(motor);
            if (alias > totalMotorCount) {
                totalMotorCount = alias;
            }
        }
        motor = motor->NextSiblingElement("Motor");
    }
    return ret;
}

} // namespace

Config loadConfig(std::string const& path) {
    tinyxml2::XMLDocument doc;
    auto const rc = doc.LoadFile(path.c_str());
    if (rc != tinyxml2::XML_SUCCESS) {
        throw std::runtime_error("loading config XML failed: " + path + ": " + doc.ErrorStr());
    }
    tinyxml2::XMLElement* root = doc.FirstChildElement("Config");
    if (root == nullptr) {
        throw std::runtime_error("invalid config XML: missing <Config>");
    }

    Config config;
    auto motorParameters = readMotorParameterMap(root, config.totalMotorCount);

    tinyxml2::XMLElement* can = requiredChild(root, "CAN");
    tinyxml2::XMLElement* masters = can->FirstChildElement("Masters");
    if (masters != nullptr) {
        config.periodNs = masters->Int64Attribute("period", config.periodNs);
        tinyxml2::XMLElement* master = masters->FirstChildElement("Master");
        while (master != nullptr) {
            MasterConfig parsed;
            parsed.order = master->IntAttribute("order", 0);
            char const* device = master->Attribute("device");
            parsed.device = device == nullptr ? "" : device;
            parsed.baudrate = master->IntAttribute("baudrate", parsed.baudrate);
            parsed.canfd = master->BoolAttribute("canfd", parsed.canfd);
            parsed.dbaudrate = master->IntAttribute("dbaudrate", parsed.dbaudrate);
            parsed.division = master->IntAttribute("division", parsed.division);
            if (parsed.division <= 0) {
                parsed.division = 1;
            }
            config.masters.push_back(parsed);
            master = master->NextSiblingElement("Master");
        }
    }

    tinyxml2::XMLElement* slaves = can->FirstChildElement("Slaves");
    if (slaves == nullptr) {
        return config;
    }

    tinyxml2::XMLElement* slave = slaves->FirstChildElement("Slave");
    while (slave != nullptr) {
        if (slave->IntText(0) != 1) {
            slave = slave->NextSiblingElement("Slave");
            continue;
        }
        char const* typeAttr = slave->Attribute("type");
        std::string type = typeAttr == nullptr ? "" : typeAttr;
        if (!startsWith(type, "RMD")) {
            slave = slave->NextSiblingElement("Slave");
            continue;
        }
        MotorConfig motor;
        motor.alias = slave->IntAttribute("alias", 0);
        motor.master = slave->IntAttribute("master", 0);
        motor.slaveId = slave->IntAttribute("slave_id", 0);
        motor.motorId = motor.slaveId;
        motor.type = type;
        auto params = motorParameters.find(motor.alias);
        if (motor.alias <= 0 || motor.motorId <= 0 || params == motorParameters.end()) {
            throw std::runtime_error("invalid RMD CAN slave entry in config XML");
        }
        motor.parameters = params->second;
        config.motors.push_back(motor);
        slave = slave->NextSiblingElement("Slave");
    }

    return config;
}

} // namespace RmdCanSdk

