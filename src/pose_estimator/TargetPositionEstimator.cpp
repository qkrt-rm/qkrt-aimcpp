#include <string>
#include <stdexcept>
#include <iostream>
#include <vector>
#include <array>

#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

#include "../util/Geometry.hpp"

struct PoseEstimate {
    bool success;
    cv::Vec3d rotation_vector;
    util::Point3D translation_vector;
};
class TargetPositionEstimator {
public:
    TargetPositionEstimator(const std::string& camera_calibration_file);
    PoseEstimate estimatePosition(std::array<cv::Point2f, 4>& corners);

private:
    cv::Mat camera_matrix;
    cv::Mat distortion_coefficients;

    // target dimensions
    const float PLATE_WIDTH_M = 0.135f;
    const float PLATE_HEIGHT_M = 0.055f;

    // initialize list 
    std::vector<cv::Point3f> object_points;

    // aspect ratio of the target
    const float aspect_ratio = PLATE_WIDTH_M / PLATE_HEIGHT_M;

    // Adjusts the corners to match the expected aspect ratio of the target.
    void fixAspectRatio(std::array<cv::Point2f, 4>& corners) {
        float target_height = corners[1].y - corners[0].y;
        float expected_width = target_height * aspect_ratio;
        corners[2].x = corners[1].x + expected_width;
        corners[3].x = corners[0].x + expected_width;
    };
};

TargetPositionEstimator::TargetPositionEstimator(
    const std::string& camera_calibration_file
) {
    cv::FileStorage calibration_file(camera_calibration_file, cv::FileStorage::READ);

    // Check if calibration file opened successfully.
    if (!calibration_file.isOpened()) {
        throw std::runtime_error("Could not open camera calibration file");
    }

    // Read camera calibration data
    calibration_file["camera_matrix"] >> camera_matrix;
    calibration_file["distortion_coefficients"] >> distortion_coefficients;

    // Print values read from calibration file
    std::cout << "Created TargetPositionEstimator with camera calibration:\n";
    std::cout << "Camera matrix: " << camera_matrix << "\n";
    std::cout << "Distortion coefficients: " << distortion_coefficients << "\n\n";

    // Initialize object points for targets corners
    object_points = {
        {0.0f, 0.0f, 0.0f},
        {0.0f, PLATE_HEIGHT_M, 0.0f},
        {PLATE_WIDTH_M, PLATE_HEIGHT_M, 0.0f},
        {PLATE_WIDTH_M, 0.0f, 0.0f}
    };
};

PoseEstimate TargetPositionEstimator::estimatePosition(
    std::array<cv::Point2f, 4>& corners
) {
    // Adjust corners to match expected aspect ratio of the target.
    fixAspectRatio(corners);

    // Convert the corners to a vector
    std::vector<cv::Point2f> image_points(corners.begin(), corners.end());

    // Estimate the rotation and translation 
    cv::Vec3d rotation_vector;
    cv::Vec3d translation_vector;

    // Estimate position of target relative to camera
    bool success = cv::solvePnP(
        object_points,
        image_points,
        camera_matrix,
        distortion_coefficients,
        rotation_vector,
        translation_vector
    );

    // Convert translation vector to a Point3D
    util::Point3D opencv_position(
        static_cast<float>(translation_vector[0]),
        static_cast<float>(translation_vector[1]),
        static_cast<float>(translation_vector[2])
    );

    // Convert the position to the projects axis system
    util::Point3D position = util::Point3D::convertFromOpenCVToNormalAxes(opencv_position);

    return {success, rotation_vector, position};
};