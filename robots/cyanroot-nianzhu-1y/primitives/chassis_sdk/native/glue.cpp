// Thin pybind11 binding over the Slamtec Slamware C++ SDK.
//
// Exposes only the calls slamware_sdk_chassis/sdk_backend.py needs, as plain
// Python values. No contract rule lives here: limits, arbitration, value
// conversions, and reply formats are in the Python contract layer. SDK
// exceptions surface in Python as RuntimeError. Built by scripts/build.sh
// against a vendor SDK the user downloads; the SDK is never vendored here.

#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <boost/optional.hpp>
#include <rpos/robot_platforms/slamware_core_platform.h>
#include <rpos/robot_platforms/objects/composite_map_reader.h>
#include <rpos/robot_platforms/objects/composite_map_writer.h>
#include <rpos/features/system_resource/system_parameters.h>

#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace py = pybind11;
namespace lp = rpos::features::location_provider;
namespace mp = rpos::features::motion_planner;
namespace objects = rpos::robot_platforms::objects;
using rpos::robot_platforms::SlamwareCorePlatform;

namespace {

const char* status_name(rpos::core::ActionStatus status) {
    switch (status) {
        case rpos::core::ActionStatusWaitingForStart:
        case rpos::core::ActionStatusRunning:
        case rpos::core::ActionStatusPaused:
            return "running";
        case rpos::core::ActionStatusFinished:
            return "success";
        default:
            return "failed";
    }
}

bool is_live(rpos::core::ActionStatus status) {
    return status == rpos::core::ActionStatusWaitingForStart ||
           status == rpos::core::ActionStatusRunning;
}

class Platform {
public:
    void connect(const std::string& host, int port, int timeout_ms) {
        platform_ = SlamwareCorePlatform::connect(host, port, timeout_ms);
        connected_ = true;
    }

    void disconnect() {
        if (!connected_) return;
        connected_ = false;
        velocity_.reset();
        nav_.reset();
        platform_.disconnect();
    }

    // -- motion ------------------------------------------------------------

    void set_velocity(float vx, float wz) {
        live();
        if (!velocity_ || !is_live(velocity_->getStatus())) {
            velocity_ = platform_.velocityControl();
        }
        velocity_->setVelocity(vx, 0.0f, wz);
    }

    // Zero velocity, then cancel whatever action the base runs.
    void stop() {
        live();
        if (velocity_) {
            velocity_->setVelocity(0.0f, 0.0f, 0.0f);
            velocity_->cancel();
            velocity_.reset();
        }
        rpos::actions::MoveAction current = platform_.getCurrentAction();
        if (current) current.cancel();
    }

    bool emergency_stop() {
        live();
        rpos::features::system_resource::BaseHealthInfo health = platform_.getRobotHealth();
        if (health.hasSystemEmergencyStop && *health.hasSystemEmergencyStop) return true;
        return platform_.getSystemParameter(SYSPARAM_EMERGENCY_STOP) == SYSVAL_EMERGENCY_STOP_ON;
    }

    // -- sensors -----------------------------------------------------------

    std::tuple<double, double, double, double, double, double> odometry() {
        live();
        rpos::core::Pose pose = platform_.getOdoPose();
        rpos::message::base::MotionRequest speed = platform_.getSpeed();
        return std::make_tuple(pose.x(), pose.y(), pose.yaw(), speed.linearSpeed.x(),
                               speed.linearSpeed.y(), speed.angularSpeed);
    }

    std::vector<std::tuple<float, float, bool>> laser_points() {
        live();
        std::vector<std::tuple<float, float, bool>> out;
        for (const auto& p : platform_.getLaserScan().getLaserPoints()) {
            out.emplace_back(p.angle(), p.distance(), p.valid());
        }
        return out;
    }

    // (gyro x, y, z, acc x, y, z), or None when the base reports no IMU.
    py::object imu() {
        live();
        rpos::core::Imu sample;
        if (!platform_.getImuInRobotCoordinate(sample)) return py::none();
        return py::make_tuple(sample.gyro().x(), sample.gyro().y(), sample.gyro().z(),
                              sample.acc().x(), sample.acc().y(), sample.acc().z());
    }

    py::dict health() {
        live();
        py::dict out;
        out["battery_percent"] = platform_.getBatteryPercentage();
        out["charging"] = platform_.getBatteryIsCharging();
        rpos::features::system_resource::BaseHealthInfo info = platform_.getRobotHealth();
        std::vector<std::uint32_t> codes;
        for (const auto& error : info.errors) codes.push_back(error.errorCode);
        out["error_codes"] = codes;
        out["estop"] = info.hasSystemEmergencyStop && *info.hasSystemEmergencyStop;
        return out;
    }

    std::string system_parameter(const std::string& name) {
        live();
        return platform_.getSystemParameter(name);
    }

    // -- navigation --------------------------------------------------------

    void nav_start(double x, double y, double yaw, double speed_ratio) {
        live();
        mp::MoveOptions options;
        options.addFlag(mp::MoveOptionFlagWithYaw);
        options.addFlag(mp::MoveOptionFlagPrecise);
        options.yaw = yaw;
        options.speed_ratio = speed_ratio;
        nav_ = platform_.moveTo(rpos::core::Location(x, y), options);
    }

    std::string nav_status() {
        live();
        if (!nav_) return "none";
        return status_name(nav_->getStatus());
    }

    void nav_cancel() {
        live();
        if (nav_) nav_->cancel();
        nav_.reset();
    }

    // -- map ---------------------------------------------------------------

    std::tuple<double, double, double> map_pose() {
        live();
        rpos::core::Pose pose = platform_.getPose();
        return std::make_tuple(pose.x(), pose.y(), pose.yaw());
    }

    // (resolution, width, height, origin x, origin y, raw cells as bytes)
    py::tuple grid() {
        live();
        rpos::core::RectangleF area = platform_.getKnownArea(lp::MapTypeBitmap8Bit, lp::EXPLORERMAP);
        lp::Map map = platform_.getMap(lp::MapTypeBitmap8Bit, area, lp::EXPLORERMAP);
        const auto& data = map.getMapData();
        py::bytes cells(reinterpret_cast<const char*>(data.data()), data.size());
        return py::make_tuple(map.getMapResolution().x(), map.getMapDimension().x(),
                              map.getMapDimension().y(), map.getMapPosition().x(),
                              map.getMapPosition().y(), cells);
    }

    void export_map(const std::string& path) {
        live();
        objects::CompositeMap map = platform_.getCompositeMap();
        objects::CompositeMapWriter writer;
        std::string error;
        if (!writer.saveFile(error, path, map)) throw std::runtime_error("map export failed: " + error);
    }

    void import_map(const std::string& path) {
        live();
        objects::CompositeMapReader reader;
        std::string error;
        boost::shared_ptr<objects::CompositeMap> map = reader.loadFile(error, path);
        if (!map) throw std::runtime_error("map import failed: " + error);
        if (!platform_.setCompositeMap(*map, platform_.getPose())) {
            throw std::runtime_error("the base refused the map");
        }
    }

    bool mapping() {
        live();
        return platform_.getMapUpdate();
    }

    void set_mapping(bool mapping) {
        live();
        if (!mapping) platform_.setMapLocalization(true);
        if (!platform_.setMapUpdate(mapping)) throw std::runtime_error("the base refused the mode");
    }

    void set_pose(double x, double y, double yaw) {
        live();
        rpos::core::Pose pose(rpos::core::Location(x, y), rpos::core::Rotation(yaw));
        if (!platform_.setPose(pose)) throw std::runtime_error("the base refused the pose");
    }

    void clear_map() {
        live();
        if (!platform_.clearMap()) throw std::runtime_error("the base refused to clear the map");
    }

private:
    void live() const {
        if (!connected_) throw std::runtime_error("not connected");
    }

    SlamwareCorePlatform platform_;
    bool connected_ = false;
    boost::optional<rpos::actions::VelocityControlMoveAction> velocity_;
    boost::optional<rpos::actions::MoveAction> nav_;
};

}  // namespace

PYBIND11_MODULE(_slamware_sdk, m) {
    m.doc() = "Thin binding over the Slamtec Slamware C++ SDK.";
    py::class_<Platform>(m, "Platform")
        .def(py::init<>())
        .def("connect", &Platform::connect)
        .def("disconnect", &Platform::disconnect)
        .def("set_velocity", &Platform::set_velocity)
        .def("stop", &Platform::stop)
        .def("emergency_stop", &Platform::emergency_stop)
        .def("odometry", &Platform::odometry)
        .def("laser_points", &Platform::laser_points)
        .def("imu", &Platform::imu)
        .def("health", &Platform::health)
        .def("system_parameter", &Platform::system_parameter)
        .def("nav_start", &Platform::nav_start)
        .def("nav_status", &Platform::nav_status)
        .def("nav_cancel", &Platform::nav_cancel)
        .def("map_pose", &Platform::map_pose)
        .def("grid", &Platform::grid)
        .def("export_map", &Platform::export_map)
        .def("import_map", &Platform::import_map)
        .def("mapping", &Platform::mapping)
        .def("set_mapping", &Platform::set_mapping)
        .def("set_pose", &Platform::set_pose)
        .def("clear_map", &Platform::clear_map);
}
