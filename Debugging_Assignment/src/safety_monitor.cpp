#include "safety_monitor.hpp"
#define _USE_MATH_DEFINES
#include <cmath>
using namespace std;
namespace arl {
namespace {

bool isFinite(const Detection& detection) {
    return isfinite(detection.forward)
        && isfinite(detection.left)
        && isfinite(detection.confidence);
}

}  // namespace

std::vector<Obstacle> processDetections(
    const std::vector<Detection>& detections,
    const RoverPose& pose,
    const SafetyConfig& config) {
    std::vector<Obstacle> obstacles;
    const double headingRadians = pose.headingDegrees * M_PI / 180.0;
    const double cosine = cos(headingRadians);
    const double sine = sin(headingRadians);

    for (std::size_t index = 0; index < detections.size();++index) {
        const auto& detection = detections[index];
        const double range = hypot(detection.forward, detection.left);
        const bool validConfidence = detection.confidence <= 1.0
            && detection.confidence >= config.minimumConfidence;
        const bool validRange = range > 0.0 && range <= config.maximumRangeMeters;

        if (!isFinite(detection) || !validConfidence || !validRange) {
            continue;
        }

        obstacles.push_back({
            detection.id,
            detection.forward,
            detection.left,
            pose.worldX + cosine * detection.forward - sine * detection.left,
            pose.worldY + sine * detection.forward + cosine * detection.left,
            range,
        });
    }

    return obstacles;
}

    optional<Obstacle> findNearestObstacle(const vector<Obstacle>& obstacles) {
    if (obstacles.empty()) {
        return std::nullopt;
    }

    const Obstacle* nearest = &obstacles.front();
    for (const auto& obstacle : obstacles) {
        if (obstacle.range < nearest->range) {
            nearest = &obstacle;
        }
    }

    return *nearest;
}

double calculateStoppingDistance(double speedKph, const SafetyConfig& config) {
    const double speedMps = speedKph/ 3.6;
    const double reactionDistance = speedMps * config.reactionTimeSeconds;
    const double brakingDistance = speedMps * speedMps
        / (2.0 * config.maximumDecelerationMps2);
    return reactionDistance + brakingDistance;
}
//Emergency braking must engage when at least one valid obstacle:

//- is in front of the rover, including exactly zero metres forward;
//- is inside the lane corridor, including its boundary; and
//- has a forward distance no greater than the stopping distance.

//The lane corridor is defined by `abs(left) <= lane_half_width`.

bool shouldEmergencyBrake(const vector<Obstacle>& obstacles, double speedKph, const SafetyConfig& config) {
    const double lane_half_width = config.laneHalfWidthMeters;
    const double stoppingDistance = calculateStoppingDistance(speedKph, config);
    
   for (const auto& obstacle : obstacles) {
        const bool lane_corridor = std::abs(obstacle.left) <= lane_half_width;
        const bool forward_distance =obstacle.forward <= stoppingDistance;
        const bool in_front=obstacle.forward==0.0 || obstacle.forward>0.0;
        if (lane_corridor && forward_distance && in_front) {
            return true;
        }
    }
    return false;
}

}  // namespace arl