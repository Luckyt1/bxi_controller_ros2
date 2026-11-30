#include "bxi_depth_camera/camera_worker.hpp"

#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>

namespace bxi_depth_camera
{
namespace
{

TEST(DepthMillimetres, MillimetreScalePreservesPixelsAndPaddedStride)
{
    std::array<std::uint16_t, 8> pixels{ 0, 1, 65535, 54321,
                                          2, 24995, 1234, 54321 };
    const cv::Mat raw(2, 3, CV_16UC1, pixels.data(), 4 * sizeof(pixels[0]));
    for (const double scale : { 0.001, static_cast<double>(0.001F),
                                0.001 + 5e-10 }) {
        const auto output = depth_millimetres(raw, scale);
        EXPECT_EQ(output.data, raw.data);
        EXPECT_EQ(output.step, raw.step);
        EXPECT_EQ(cv::countNonZero(output != raw), 0);
        EXPECT_EQ(output.at<std::uint16_t>(1, 0), 2);
    }
}

TEST(DepthMillimetres, ConvertsPaddedRowsWithoutChangingSdkPixels)
{
    std::array<std::uint16_t, 8> pixels{ 0, 1, 32767, 54321,
                                          32768, 50000, 65535, 54321 };
    const auto original = pixels;
    const cv::Mat raw(2, 3, CV_16UC1, pixels.data(), 4 * sizeof(pixels[0]));
    const auto output = depth_millimetres(raw, 0.002);
    const cv::Mat expected = (cv::Mat_<std::uint16_t>(2, 3) <<
        0, 2, 65534, 65535, 65535, 65535);
    EXPECT_EQ(cv::countNonZero(output != expected), 0);
    EXPECT_NE(output.data, raw.data);
    EXPECT_TRUE(output.isContinuous());
    EXPECT_EQ(pixels, original);
}

TEST(DepthMillimetres, RoundsHalfValuesToEven)
{
    const cv::Mat raw = (cv::Mat_<std::uint16_t>(1, 8) <<
        0, 1, 3, 5, 7, 24985, 24995, 65535);
    const cv::Mat expected = (cv::Mat_<std::uint16_t>(1, 8) <<
        0, 0, 2, 2, 4, 12492, 12498, 32768);
    EXPECT_EQ(cv::countNonZero(depth_millimetres(raw, 0.0005) != expected), 0);
}

TEST(DepthMillimetres, MatchesNumpyFloat32AtRoundingBoundaries)
{
    const cv::Mat raw = (cv::Mat_<std::uint16_t>(1, 7) <<
        1, 5, 24985, 24995, 25005, 32765, 65535);
    // Golden result from np.clip(np.rint(raw.astype(np.float32) *
    // (scale * 1000.)), 0., 65535.).astype('<u2'). Double multiplication
    // would round raw=24995 to 7498 instead of 7499.
    const cv::Mat expected = (cv::Mat_<std::uint16_t>(1, 7) <<
        0, 2, 7496, 7499, 7502, 9830, 19660);
    for (const double scale : { 0.0003, static_cast<double>(0.0003F) }) {
        EXPECT_EQ(cv::countNonZero(depth_millimetres(raw, scale) != expected), 0);
    }
}

TEST(DepthMillimetres, RejectsInvalidScaleAndImage)
{
    const cv::Mat raw(1, 1, CV_16UC1, cv::Scalar(1));
    for (const double scale : { 0.0, -0.001,
            std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::quiet_NaN() }) {
        EXPECT_THROW(depth_millimetres(raw, scale), std::invalid_argument);
    }
    EXPECT_THROW(depth_millimetres(cv::Mat(), 0.001), std::invalid_argument);
    EXPECT_THROW(depth_millimetres(cv::Mat(1, 1, CV_32FC1), 0.001),
                 std::invalid_argument);
}

TEST(DepthMillimetres, KeepsInvalidZeroAndSaturatesLargeFiniteScale)
{
    const cv::Mat raw = (cv::Mat_<std::uint16_t>(1, 3) << 0, 1, 65535);
    const auto output = depth_millimetres(raw, std::numeric_limits<float>::max());
    EXPECT_EQ(output.at<std::uint16_t>(0, 0), 0);
    EXPECT_EQ(output.at<std::uint16_t>(0, 1), 65535);
    EXPECT_EQ(output.at<std::uint16_t>(0, 2), 65535);
}

} // namespace
} // namespace bxi_depth_camera
