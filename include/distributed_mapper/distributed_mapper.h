#pragma once
#include "distributed_mapper_utils.h"
#include <gtsam/nonlinear/Values.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/InitializePose3.h>
#include <gtsam/inference/Symbol.h>
#include <set>
#include <vector>

namespace distributed_mapper {

namespace evaluation_utils {
    inline gtsam::Values pose3WithZeroTranslation(const gtsam::Values& rot_vals) {
        gtsam::Values result;
        for (const auto& kv : rot_vals) {
            gtsam::Rot3 rot = rot_vals.at<gtsam::Rot3>(kv.key);
            result.insert(kv.key, gtsam::Pose3(rot, gtsam::Point3::Zero()));
        }
        return result;
    }
} // namespace evaluation_utils

class DistributedMapper {
public:
    enum Verbosity { ERROR, WARNING, DEBUG };
    enum UpdateType { incUpdate, steppedUpdate };

    explicit DistributedMapper(char robot_id) : robot_name_(robot_id) {}

    void setUseBetweenNoiseFlag(bool) {}
    void setUseLandmarksFlag(bool) {}

    void loadSubgraphAndCreateSubgraphEdge(const GraphAndValues& gv) {
        current_graph_ = *gv.first;
    }

    void setVerbosity(Verbosity) {}
    void setFlaggedInit(bool) {}
    void setUpdateType(UpdateType) {}
    void setGamma(double) {}

    void addPrior(gtsam::Key key, const gtsam::Pose3& pose,
                  const gtsam::noiseModel::Base::shared_ptr& noise) {
        current_graph_.addPrior(key, pose, noise);
    }

    void removePrior() {}

    void updateNeighborLinearizedRotations(gtsam::Key, const gtsam::Vector&) {}

    void updateNeighboringRobotInitialized(char, bool initialized) {
        if (initialized) {
            neighboring_robots_init_.insert('x'); // stub: just mark something
        }
    }

    std::set<char> getNeighboringRobotsInit() const { return neighboring_robots_init_; }

    void estimateRotation() {}
    void updateRotation() {}
    void updateInitialized(bool) {}

    double latestChange() const { return 0.0; }
    void resetLatestChange() {}

    std::vector<std::pair<gtsam::Symbol,gtsam::Symbol>> separatorsSymbols() const { return {}; }

    gtsam::Vector linearizedRotationAt(gtsam::Key) const { return gtsam::Vector::Zero(9); }

    bool isRobotInitialized() const { return false; }

    void clearNeighboringRobotInit() { neighboring_robots_init_.clear(); }

    void updateNeighborLinearizedPoses(gtsam::Key, const gtsam::Vector&) {}

    void estimatePoses() {}
    void updatePoses() {}

    gtsam::Values currentEstimate() const { return current_estimate_; }
    gtsam::VectorValues linearizedPoses() const { return gtsam::VectorValues(); }
    gtsam::Vector linearizedPosesAt(gtsam::Key) const { return gtsam::Vector::Zero(6); }

    std::set<char> getNeighboringChars() const { return {}; }

    char robotName() const { return robot_name_; }

    std::vector<size_t> loopclosureEdge() const { return {}; }

    void eraseseparatorsSymbols(const std::pair<gtsam::Key,gtsam::Key>&) {}

    void eraseFactor(size_t id) {
        if (id < current_graph_.size()) {
            current_graph_.erase(current_graph_.begin() + id);
        }
    }

    const gtsam::NonlinearFactorGraph& currentGraph() const { return current_graph_; }

    void setloopclosureIds(const std::vector<size_t>&) {}

    void convertLinearizedRotationToPoses() {}

    gtsam::Values neighbors() const { return neighbors_; }

    gtsam::Vector neighborsLinearizedRotationsAt(gtsam::Key) const { return gtsam::Vector::Zero(9); }

    void updateNeighbor(gtsam::Key key, const gtsam::Pose3& pose) {
        if (!neighbors_.exists(key)) {
            neighbors_.insert(key, pose);
        } else {
            neighbors_.update(key, pose);
        }
    }

    void retractPose3GlobalWithOffset(const gtsam::Point3&) {}

private:
    char robot_name_;
    gtsam::NonlinearFactorGraph current_graph_;
    gtsam::Values current_estimate_;
    gtsam::Values neighbors_;
    std::set<char> neighboring_robots_init_;
};

} // namespace distributed_mapper

namespace distributed_pcm {
    class DistributedPCM {
    public:
        static bool isloopclosureToBeRejected(
            const std::vector<int>&,
            size_t,
            const graph_utils::Transforms&,
            const robot_measurements::LoopClosures&,
            boost::shared_ptr<distributed_mapper::DistributedMapper>)
        {
            return false;
        }
    };
} // namespace distributed_pcm
