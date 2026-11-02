#pragma once
#include "commons.h"
#include "loop_closure_policy.h"
#include "scan_context.h"
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

struct KeyPoseWithCloud
{
    M3D r_local;
    V3D t_local;
    M3D r_global;
    V3D t_global;
    double time;
    CloudType::Ptr body_cloud;
    std::string cloud_frame;
    ScanContext::Descriptor scan_context_descriptor;
};
struct LoopPair
{
    size_t source_id;
    size_t target_id;
    M3D r_offset;
    V3D t_offset;
    double score;
};

struct Config
{
    int loop_detection_mode = 1;
    double key_pose_delta_deg = 10;
    double key_pose_delta_trans = 1.0;
    double loop_search_radius = 1.0;
    double loop_time_tresh = 60.0;
    double loop_score_tresh = 0.15;
    int loop_submap_half_range = 5;
    double submap_resolution = 0.1;
    double min_loop_detect_duration = 10.0;
    double scan_context_max_radius = 40.0;
    double scan_context_distance_threshold = 0.15;
};

struct LoopDetectionReport
{
    bool searched = false;
    bool cooldown_skipped = false;
    double cooldown_elapsed = std::numeric_limits<double>::infinity();
    size_t current_id = 0;
    size_t position_candidates = 0;
    size_t scan_context_candidates = 0;
    size_t merged_candidates = 0;
    size_t icp_attempts = 0;
    size_t icp_alignments = 0;
    float best_scan_context_distance = std::numeric_limits<float>::infinity();
    size_t best_scan_context_id = 0;
    float best_scan_context_yaw_rad = 0.0F;
    bool has_best_scan_context_match = false;
    size_t scan_context_eligible_entries = 0;
    size_t scan_context_compared_entries = 0;
    size_t scan_context_threshold_matches = 0;
    size_t scan_context_clustered_matches = 0;
    bool scan_context_exhaustive = false;
    double best_icp_score = std::numeric_limits<double>::infinity();
    bool accepted = false;
    size_t target_id = 0;
    double score = std::numeric_limits<double>::infinity();
    bool accepted_from_position = false;
    bool accepted_from_scan_context = false;
    LoopDecision decision = LoopDecision::kNone;

    bool position_path_accepted = false;
    size_t position_target_id = 0;
    double position_icp_score = std::numeric_limits<double>::infinity();
    bool position_scan_compared = false;
    float position_target_scan_distance = std::numeric_limits<float>::infinity();
    float position_target_scan_yaw_rad = 0.0F;
    bool position_target_scan_supported = false;

    bool scan_context_path_accepted = false;
    size_t scan_context_target_id = 0;
    double scan_context_icp_score = std::numeric_limits<double>::infinity();
    float scan_context_target_distance = std::numeric_limits<float>::infinity();
    float scan_context_target_yaw_rad = 0.0F;
    double scan_target_position_distance = std::numeric_limits<double>::infinity();
    bool scan_target_position_supported = false;

    bool accepted_sources_compared = false;
    size_t accepted_target_id_gap = 0;
    double accepted_target_pose_distance = std::numeric_limits<double>::infinity();
    bool accepted_targets_near = false;

    struct IcpAttempt
    {
        LoopCandidateSource source = LoopCandidateSource::kPosition;
        size_t rank = 0;
        size_t target_id = 0;
        size_t id_gap = 0;
        double time_gap = 0.0;
        double pose_distance = std::numeric_limits<double>::infinity();
        float scan_context_distance = std::numeric_limits<float>::infinity();
        float yaw_hint_rad = 0.0F;
        bool converged = false;
        double icp_score = std::numeric_limits<double>::infinity();
        bool aggregate_retry = false;
        bool used_aggregate_source = false;
        bool single_converged = false;
        double single_icp_score = std::numeric_limits<double>::infinity();
        bool passed = false;
    };
    std::vector<IcpAttempt> attempts;
};

class SimplePGO
{
public:
    SimplePGO(const Config &config);

    bool isKeyPose(const PoseWithTime &pose);

    bool addKeyPose(const CloudWithPose &cloud_with_pose);

    bool hasLoop(){return m_cache_pairs.size() > 0;}

    LoopDetectionReport searchForLoopPairs();

    void smoothAndUpdate();

    CloudType::Ptr getSubMap(int idx, int half_range, double resolution);
    std::vector<std::pair<size_t, size_t>> &historyPairs() { return m_history_pairs; }
    std::vector<KeyPoseWithCloud> &keyPoses() { return m_key_poses; }

    M3D offsetR() { return m_r_offset; }
    V3D offsetT() { return m_t_offset; }

private:
    Config m_config;
    std::vector<KeyPoseWithCloud> m_key_poses;
    std::vector<std::pair<size_t, size_t>> m_history_pairs;
    std::vector<LoopPair> m_cache_pairs;
    M3D m_r_offset;
    V3D m_t_offset;
    std::shared_ptr<gtsam::ISAM2> m_isam2;
    gtsam::Values m_initial_values;
    gtsam::NonlinearFactorGraph m_graph;
    pcl::IterativeClosestPoint<PointType, PointType> m_icp;
    ScanContext m_scan_context;
};
