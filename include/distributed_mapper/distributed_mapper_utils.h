#pragma once
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/inference/Symbol.h>
#include <boost/shared_ptr.hpp>
#include <map>
#include <vector>

typedef std::pair<boost::shared_ptr<gtsam::NonlinearFactorGraph>, boost::shared_ptr<gtsam::Values>> GraphAndValues;

namespace graph_utils {
    struct PoseWithCovariance {
        gtsam::Pose3 pose;
        gtsam::Matrix covariance_matrix = gtsam::Matrix::Zero(6,6);
    };

    struct TrajectoryPose {
        gtsam::Key id;
        PoseWithCovariance pose;
    };

    struct Trajectory {
        std::map<gtsam::Key, TrajectoryPose> trajectory_poses;
        gtsam::Key start_id = 0;
        gtsam::Key end_id = 0;
    };

    struct SingleTransform {
        gtsam::Key i, j;
        PoseWithCovariance pose;
    };
    struct Transforms {
        std::map<std::pair<gtsam::Key,gtsam::Key>, SingleTransform> transforms;
    };
} // namespace graph_utils

namespace robot_measurements {
    using LoopClosures = graph_utils::Transforms;

    class RobotLocalMap {
    public:
        RobotLocalMap() = default;
        RobotLocalMap(const graph_utils::Trajectory&, const graph_utils::Transforms&, const LoopClosures&) {}

        void addTransform(const gtsam::BetweenFactor<gtsam::Pose3>& factor, const gtsam::Matrix& cov) {
            graph_utils::SingleTransform t;
            t.i = factor.keys().at(0);
            t.j = factor.keys().at(1);
            t.pose.pose = factor.measured();
            t.pose.covariance_matrix = cov;
            transforms_.transforms[{t.i, t.j}] = t;
        }

        void removeTransform(const std::pair<gtsam::Key,gtsam::Key>& key) {
            transforms_.transforms.erase(key);
        }

        const graph_utils::Transforms& getTransforms() const { return transforms_; }
        const LoopClosures& getLoopClosures() const { return loop_closures_; }

    private:
        graph_utils::Transforms transforms_;
        LoopClosures loop_closures_;
    };

    class InterRobotMeasurements {
    public:
        InterRobotMeasurements(const graph_utils::Transforms&, char, char) {}
        const LoopClosures& getLoopClosures() const { return lc_; }
    private:
        LoopClosures lc_;
    };
} // namespace robot_measurements

namespace global_map {
    class GlobalMap {
    public:
        GlobalMap(const robot_measurements::RobotLocalMap&, const robot_measurements::RobotLocalMap&,
                  const robot_measurements::InterRobotMeasurements&, float, bool) {}
        std::pair<std::vector<int>,int> pairwiseConsistencyMaximization() { return {{},0}; }
    };
} // namespace global_map
