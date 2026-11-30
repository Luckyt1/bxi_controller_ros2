#include "bxi_depth_camera/manager.hpp"

#include <gtest/gtest.h>

#include <stdexcept>

namespace bxi_depth_camera
{
namespace
{

class ManagerConfig : public ::testing::Test {
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }
    rclcpp::NodeOptions options()
    {
        return rclcpp::NodeOptions()
            .start_parameter_services(false)
            .start_parameter_event_publisher(false)
            .enable_rosout(false);
    }
};

// No executor is spun: the discovery timer cannot run or open a device.
TEST_F(ManagerConfig, PreservesExistingDefaultAndAcceptsStartupOverride)
{
    EXPECT_FALSE(CameraConfig().realsense_preserve_device_settings);
    {
        CameraManager manager(options());
        EXPECT_FALSE(manager.get_parameter(
            "realsense.preserve_device_settings").as_bool());
    }
    {
        auto configured = options();
        configured.parameter_overrides({
            rclcpp::Parameter("realsense.preserve_device_settings", true) });
        CameraManager manager(configured);
        EXPECT_TRUE(manager.get_parameter(
            "realsense.preserve_device_settings").as_bool());
    }
}

TEST_F(ManagerConfig, ParsesPerCameraOverrideAndRejectsWrongType)
{
    CameraManager manager(options());
    const std::string name =
        "cameras.head_depth_camera.realsense.preserve_device_settings";
    auto result = manager.set_parameters_atomically({
        rclcpp::Parameter(name, true) });
    ASSERT_TRUE(result.successful) << result.reason;
    EXPECT_TRUE(manager.get_parameter(name).as_bool());
    EXPECT_FALSE(manager.get_parameter(
        "realsense.preserve_device_settings").as_bool());
    result = manager.set_parameters_atomically({
        rclcpp::Parameter(name, "true") });
    EXPECT_FALSE(result.successful);
    EXPECT_TRUE(manager.get_parameter(name).as_bool());
}

TEST_F(ManagerConfig, RejectsNonBooleanStartupOverride)
{
    auto configured = options();
    configured.parameter_overrides({
        rclcpp::Parameter("realsense.preserve_device_settings", "true") });
    EXPECT_THROW(CameraManager manager(configured), std::invalid_argument);
}

} // namespace
} // namespace bxi_depth_camera
