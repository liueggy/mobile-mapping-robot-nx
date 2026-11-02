#include "simple_pgo.h"

#include <algorithm>
#include <cmath>

SimplePGO::SimplePGO(const Config &config)
    : m_config(config),
      m_scan_context(static_cast<float>(config.scan_context_max_radius))
{
    gtsam::ISAM2Params isam2_params;
    isam2_params.relinearizeThreshold = 0.01;
    isam2_params.relinearizeSkip = 1;
    m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
    m_initial_values.clear();
    m_graph.resize(0);
    m_r_offset.setIdentity();
    m_t_offset.setZero();

    m_icp.setMaximumIterations(50);
    m_icp.setMaxCorrespondenceDistance(10);
    m_icp.setTransformationEpsilon(1e-6);
    m_icp.setEuclideanFitnessEpsilon(1e-6);
    m_icp.setRANSACIterations(0);
}

bool SimplePGO::isKeyPose(const PoseWithTime &pose)
{
    if (m_key_poses.size() == 0)
        return true;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    double delta_trans = (pose.t - last_item.t_local).norm();
    double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(Eigen::Quaterniond(last_item.r_local)) * 57.324;
    if (delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg)
        return true;
    return false;
}
bool SimplePGO::addKeyPose(const CloudWithPose &cloud_with_pose)
{
    bool is_key_pose = isKeyPose(cloud_with_pose.pose);
    if (!is_key_pose)
        return false;
    size_t idx = m_key_poses.size();
    M3D init_r = m_r_offset * cloud_with_pose.pose.r;
    V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
    // 添加初始值
    m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
    if (idx == 0)
    {
        // 添加先验约束
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * 1e-12);
        m_graph.add(gtsam::PriorFactor<gtsam::Pose3>(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
    }
    else
    {
        // 添加里程计约束
        const KeyPoseWithCloud &last_item = m_key_poses.back();
        M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
        V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-6).finished());
        m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(idx - 1, idx, gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)), noise));
    }
    KeyPoseWithCloud item;
    item.time = cloud_with_pose.pose.second;
    item.r_local = cloud_with_pose.pose.r;
    item.t_local = cloud_with_pose.pose.t;
    item.body_cloud = cloud_with_pose.cloud;
    item.cloud_frame = cloud_with_pose.cloud_frame;
    item.r_global = init_r;
    item.t_global = init_t;
    if (usesScanContextLoopCandidates(m_config.loop_detection_mode))
    {
        item.scan_context_descriptor = m_scan_context.makeDescriptor(item.body_cloud);
        m_scan_context.addDescriptor(idx, item.scan_context_descriptor);
    }
    m_key_poses.push_back(item);
    return true;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    int min_idx = std::max(0, idx - half_range);
    int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

    CloudType::Ptr ret(new CloudType);
    for (int i = min_idx; i <= max_idx; i++)
    {

        CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
        CloudType::Ptr global_cloud(new CloudType);
        pcl::transformPointCloud(*body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(m_key_poses[i].r_global));
        *ret += *global_cloud;
    }
    if (resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_grid;
        voxel_grid.setLeafSize(resolution, resolution, resolution);
        voxel_grid.setInputCloud(ret);
        voxel_grid.filter(*ret);
    }
    return ret;
}

LoopDetectionReport SimplePGO::searchForLoopPairs()
{
    LoopDetectionReport report;
    if (!shouldRunLoopDetection(m_config.loop_detection_mode, m_key_poses.size()))
        return report;
    const size_t cur_idx = m_key_poses.size() - 1;
    report.current_id = cur_idx;
    if (m_config.min_loop_detect_duration > 0.0)
    {
        if (m_history_pairs.size() > 0)
        {
            double current_time = m_key_poses.back().time;
            double last_time = m_key_poses[m_history_pairs.back().second].time;
            report.cooldown_elapsed = current_time - last_time;
            if (report.cooldown_elapsed < m_config.min_loop_detect_duration)
            {
                report.cooldown_skipped = true;
                return report;
            }
        }
    }

    const KeyPoseWithCloud &last_item = m_key_poses.back();
    const size_t minimum_id_gap = static_cast<size_t>(
        std::max(0, m_config.loop_submap_half_range));
    report.searched = true;

    std::vector<size_t> eligible_ids;
    eligible_ids.reserve(cur_idx);
    for (size_t i = 0; i < cur_idx; ++i)
    {
        if (isTemporallySeparated(last_item.time, m_key_poses[i].time,
                                  m_config.loop_time_tresh) &&
            isKeyframeSeparated(cur_idx, i, minimum_id_gap))
            eligible_ids.push_back(i);
    }

    std::vector<size_t> position_candidates;
    if (usesPositionLoopCandidates(m_config.loop_detection_mode))
    {
        pcl::PointXYZ last_pose_pt;
        last_pose_pt.x = last_item.t_global(0);
        last_pose_pt.y = last_item.t_global(1);
        last_pose_pt.z = last_item.t_global(2);

        pcl::PointCloud<pcl::PointXYZ>::Ptr key_poses_cloud(
            new pcl::PointCloud<pcl::PointXYZ>);
        key_poses_cloud->reserve(cur_idx);
        for (size_t i = 0; i < cur_idx; ++i)
        {
            pcl::PointXYZ point;
            point.x = m_key_poses[i].t_global(0);
            point.y = m_key_poses[i].t_global(1);
            point.z = m_key_poses[i].t_global(2);
            key_poses_cloud->push_back(point);
        }

        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        kdtree.setInputCloud(key_poses_cloud);
        std::vector<int> ids;
        std::vector<float> squared_distances;
        kdtree.radiusSearch(last_pose_pt, m_config.loop_search_radius,
                            ids, squared_distances);
        std::vector<std::pair<float, size_t>> sorted_position_candidates;
        sorted_position_candidates.reserve(ids.size());
        for (size_t candidate_index = 0; candidate_index < ids.size(); ++candidate_index)
        {
            const int id = ids[candidate_index];
            if (isTemporallySeparated(last_item.time, m_key_poses[id].time,
                                      m_config.loop_time_tresh) &&
                isKeyframeSeparated(cur_idx, static_cast<size_t>(id), minimum_id_gap))
            {
                sorted_position_candidates.emplace_back(
                    squared_distances[candidate_index], static_cast<size_t>(id));
            }
        }
        std::sort(sorted_position_candidates.begin(), sorted_position_candidates.end());
        position_candidates.reserve(sorted_position_candidates.size());
        for (const auto &candidate : sorted_position_candidates)
            position_candidates.push_back(candidate.second);
    }
    report.position_candidates = position_candidates.size();

    std::vector<ScanContextMatch> scan_context_candidates;
    if (usesScanContextLoopCandidates(m_config.loop_detection_mode))
    {
        constexpr size_t kMaxScanContextCandidates = 5;
        constexpr size_t kExhaustiveSearchInterval = 25;
        const bool exhaustive_search =
            cur_idx > 0 && cur_idx % kExhaustiveSearchInterval == 0;
        ScanContextMatch best_match;
        ScanContextSearchDiagnostics scan_diagnostics;
        scan_context_candidates = m_scan_context.detectCandidates(
            last_item.scan_context_descriptor,
            eligible_ids,
            static_cast<float>(m_config.scan_context_distance_threshold),
            kMaxScanContextCandidates,
            &report.best_scan_context_distance,
            &best_match,
            exhaustive_search,
            &scan_diagnostics);
        report.scan_context_eligible_entries = scan_diagnostics.eligible_entries;
        report.scan_context_compared_entries = scan_diagnostics.compared_entries;
        report.scan_context_threshold_matches = scan_diagnostics.threshold_matches;
        report.scan_context_clustered_matches = scan_diagnostics.clustered_matches;
        report.scan_context_exhaustive = scan_diagnostics.exhaustive;
        if (std::isfinite(best_match.distance))
        {
            report.has_best_scan_context_match = true;
            report.best_scan_context_id = best_match.id;
            report.best_scan_context_yaw_rad = best_match.yaw_hint_rad;
        }
    }
    report.scan_context_candidates = scan_context_candidates.size();

    const std::vector<LoopCandidate> candidates =
        mergeLoopCandidates(position_candidates, scan_context_candidates);
    report.merged_candidates = candidates.size();
    if (candidates.empty())
        return report;

    CloudType::Ptr source_cloud = getSubMap(
        static_cast<int>(cur_idx), 0, m_config.submap_resolution);
    constexpr int kSourceTrailingKeyframes = 4;
    CloudType::Ptr aggregate_source_cloud;
    struct AcceptedAttempt
    {
        LoopDetectionReport::IcpAttempt diagnostics;
        LoopPair pair;
        bool has_position_target_scan_match = false;
        ScanContextMatch position_target_scan_match;
    };

    std::vector<AcceptedAttempt> accepted_position_attempts;
    std::vector<AcceptedAttempt> accepted_scan_attempts;

    const auto attempt_candidate = [&](LoopCandidateSource source,
                                       size_t rank,
                                       size_t loop_idx,
                                       float scan_context_distance,
                                       float yaw_hint_rad) {
        LoopDetectionReport::IcpAttempt diagnostics;
        diagnostics.source = source;
        diagnostics.rank = rank;
        diagnostics.target_id = loop_idx;
        diagnostics.id_gap = cur_idx - loop_idx;
        diagnostics.time_gap = std::abs(last_item.time - m_key_poses[loop_idx].time);
        diagnostics.pose_distance =
            (last_item.t_global - m_key_poses[loop_idx].t_global).norm();
        diagnostics.scan_context_distance = scan_context_distance;
        diagnostics.yaw_hint_rad = yaw_hint_rad;

        CloudType::Ptr target_cloud = getSubMap(
            static_cast<int>(loop_idx),
            m_config.loop_submap_half_range,
            m_config.submap_resolution);
        CloudType::Ptr align_cloud(new CloudType);
        m_icp.setInputTarget(target_cloud);
        const auto align = [&](const CloudType::Ptr &candidate_source) {
            align_cloud->clear();
            m_icp.setInputSource(candidate_source);
            if (source == LoopCandidateSource::kScanContext)
            {
                const M4F initial_guess = makeScanContextInitialGuess(
                    m_key_poses[cur_idx].r_global,
                    m_key_poses[cur_idx].t_global,
                    m_key_poses[loop_idx].r_global,
                    m_key_poses[loop_idx].t_global,
                    yaw_hint_rad);
                m_icp.align(*align_cloud, initial_guess);
            }
            else
            {
                m_icp.align(*align_cloud);
            }
            ++report.icp_alignments;
        };

        align(source_cloud);
        diagnostics.single_icp_score = m_icp.getFitnessScore();
        diagnostics.single_converged = m_icp.hasConverged();
        diagnostics.icp_score = diagnostics.single_icp_score;
        diagnostics.converged = diagnostics.single_converged;
        diagnostics.passed = diagnostics.converged &&
                             std::isfinite(diagnostics.icp_score) &&
                             diagnostics.icp_score <= m_config.loop_score_tresh;
        M4F selected_transform = m_icp.getFinalTransformation();

        if (!diagnostics.passed)
        {
            if (!aggregate_source_cloud)
            {
                aggregate_source_cloud = getSubMap(
                    static_cast<int>(cur_idx),
                    kSourceTrailingKeyframes,
                    m_config.submap_resolution);
            }
            if (aggregate_source_cloud->size() > source_cloud->size())
            {
                diagnostics.aggregate_retry = true;
                align(aggregate_source_cloud);
                const double aggregate_score = m_icp.getFitnessScore();
                const bool aggregate_converged = m_icp.hasConverged();
                const bool aggregate_passed = aggregate_converged &&
                                              std::isfinite(aggregate_score) &&
                                              aggregate_score <= m_config.loop_score_tresh;
                const bool aggregate_is_better =
                    aggregate_passed ||
                    (aggregate_converged && std::isfinite(aggregate_score) &&
                     (!std::isfinite(diagnostics.icp_score) ||
                      aggregate_score < diagnostics.icp_score));
                if (aggregate_is_better)
                {
                    diagnostics.used_aggregate_source = true;
                    diagnostics.icp_score = aggregate_score;
                    diagnostics.converged = aggregate_converged;
                    diagnostics.passed = aggregate_passed;
                    selected_transform = m_icp.getFinalTransformation();
                }
            }
        }

        ++report.icp_attempts;
        if (diagnostics.converged && std::isfinite(diagnostics.icp_score))
        {
            report.best_icp_score =
                std::min(report.best_icp_score, diagnostics.icp_score);
        }
        report.attempts.push_back(diagnostics);
        if (!diagnostics.passed)
            return false;

        const M4F loop_transform = selected_transform;
        AcceptedAttempt accepted;
        accepted.diagnostics = diagnostics;
        accepted.pair.source_id = cur_idx;
        accepted.pair.target_id = loop_idx;
        accepted.pair.score = diagnostics.icp_score;
        const M3D r_refined =
            loop_transform.block<3, 3>(0, 0).cast<double>() *
            m_key_poses[cur_idx].r_global;
        const V3D t_refined =
            loop_transform.block<3, 3>(0, 0).cast<double>() *
                m_key_poses[cur_idx].t_global +
            loop_transform.block<3, 1>(0, 3).cast<double>();
        accepted.pair.r_offset =
            m_key_poses[loop_idx].r_global.transpose() * r_refined;
        accepted.pair.t_offset = m_key_poses[loop_idx].r_global.transpose() *
                                 (t_refined - m_key_poses[loop_idx].t_global);

        if (source == LoopCandidateSource::kPosition &&
            usesHybridLoopCandidates(m_config.loop_detection_mode))
        {
            ScanContextMatch cross_match;
            accepted.has_position_target_scan_match =
                m_scan_context.compareKeyframe(
                    loop_idx, last_item.scan_context_descriptor, &cross_match);
            if (accepted.has_position_target_scan_match)
                accepted.position_target_scan_match = cross_match;
        }

        if (source == LoopCandidateSource::kPosition)
            accepted_position_attempts.push_back(accepted);
        else
            accepted_scan_attempts.push_back(accepted);
        return true;
    };

    const auto targets_near = [&](const AcceptedAttempt &position_attempt,
                                  const AcceptedAttempt &scan_attempt,
                                  double *target_pose_distance) {
        const double pose_distance =
            (m_key_poses[position_attempt.pair.target_id].t_global -
             m_key_poses[scan_attempt.pair.target_id].t_global)
                .norm();
        if (target_pose_distance)
            *target_pose_distance = pose_distance;
        return areLoopTargetsNear(
            position_attempt.pair.target_id,
            scan_attempt.pair.target_id,
            minimum_id_gap,
            pose_distance,
            m_config.loop_search_radius);
    };

    size_t next_position_rank = 0;
    for (; next_position_rank < position_candidates.size(); ++next_position_rank)
    {
        if (attempt_candidate(LoopCandidateSource::kPosition,
                              next_position_rank,
                              position_candidates[next_position_rank],
                              std::numeric_limits<float>::infinity(),
                              0.0F))
        {
            ++next_position_rank;
            break;
        }
    }

    for (size_t rank = 0; rank < scan_context_candidates.size(); ++rank)
    {
        const ScanContextMatch &candidate = scan_context_candidates[rank];
        if (!attempt_candidate(LoopCandidateSource::kScanContext,
                               rank,
                               candidate.id,
                               candidate.distance,
                               candidate.yaw_hint_rad))
        {
            continue;
        }

        if (accepted_position_attempts.empty())
            break;

        bool found_agreement = false;
        for (const AcceptedAttempt &position_attempt : accepted_position_attempts)
        {
            if (targets_near(position_attempt, accepted_scan_attempts.back(), nullptr))
            {
                found_agreement = true;
                break;
            }
        }
        if (found_agreement)
            break;
    }

    bool has_agreement = false;
    size_t agreed_position_index = 0;
    size_t agreed_scan_index = 0;
    double agreed_target_pose_distance = std::numeric_limits<double>::infinity();
    const auto find_agreement = [&]() {
        for (size_t position_index = 0;
             position_index < accepted_position_attempts.size();
             ++position_index)
        {
            for (size_t scan_index = 0;
                 scan_index < accepted_scan_attempts.size();
                 ++scan_index)
            {
                double target_pose_distance = std::numeric_limits<double>::infinity();
                if (targets_near(accepted_position_attempts[position_index],
                                 accepted_scan_attempts[scan_index],
                                 &target_pose_distance))
                {
                    has_agreement = true;
                    agreed_position_index = position_index;
                    agreed_scan_index = scan_index;
                    agreed_target_pose_distance = target_pose_distance;
                    return;
                }
            }
        }
    };
    find_agreement();

    if (usesHybridLoopCandidates(m_config.loop_detection_mode) &&
        !accepted_position_attempts.empty() &&
        !accepted_scan_attempts.empty() &&
        !has_agreement)
    {
        for (; next_position_rank < position_candidates.size(); ++next_position_rank)
        {
            if (!attempt_candidate(LoopCandidateSource::kPosition,
                                   next_position_rank,
                                   position_candidates[next_position_rank],
                                   std::numeric_limits<float>::infinity(),
                                   0.0F))
            {
                continue;
            }
            find_agreement();
            if (has_agreement)
                break;
        }
    }

    const auto set_position_report = [&](const AcceptedAttempt &attempt) {
        report.position_path_accepted = true;
        report.position_target_id = attempt.pair.target_id;
        report.position_icp_score = attempt.pair.score;
        report.position_scan_compared = attempt.has_position_target_scan_match;
        if (attempt.has_position_target_scan_match)
        {
            report.position_target_scan_distance =
                attempt.position_target_scan_match.distance;
            report.position_target_scan_yaw_rad =
                attempt.position_target_scan_match.yaw_hint_rad;
            const float cross_threshold = std::min(
                1.0F,
                static_cast<float>(2.0 * m_config.scan_context_distance_threshold));
            report.position_target_scan_supported =
                attempt.position_target_scan_match.distance <= cross_threshold;
        }
    };

    const auto set_scan_report = [&](const AcceptedAttempt &attempt) {
        report.scan_context_path_accepted = true;
        report.scan_context_target_id = attempt.pair.target_id;
        report.scan_context_icp_score = attempt.pair.score;
        report.scan_context_target_distance =
            attempt.diagnostics.scan_context_distance;
        report.scan_context_target_yaw_rad = attempt.diagnostics.yaw_hint_rad;
        report.scan_target_position_distance = attempt.diagnostics.pose_distance;
        for (size_t position_target_id : position_candidates)
        {
            const double target_pose_distance =
                (m_key_poses[position_target_id].t_global -
                 m_key_poses[attempt.pair.target_id].t_global)
                    .norm();
            if (areLoopTargetsNear(position_target_id,
                                   attempt.pair.target_id,
                                   minimum_id_gap,
                                   target_pose_distance,
                                   m_config.loop_search_radius))
            {
                report.scan_target_position_supported = true;
                break;
            }
        }
    };

    AcceptedAttempt selected_attempt;
    bool has_selected_attempt = false;
    if (usesHybridLoopCandidates(m_config.loop_detection_mode) &&
        !accepted_position_attempts.empty() &&
        !accepted_scan_attempts.empty())
    {
        if (!has_agreement)
        {
            set_position_report(accepted_position_attempts.front());
            set_scan_report(accepted_scan_attempts.front());
            report.accepted_sources_compared = true;
            report.accepted_target_id_gap =
                report.position_target_id > report.scan_context_target_id
                    ? report.position_target_id - report.scan_context_target_id
                    : report.scan_context_target_id - report.position_target_id;
            report.accepted_target_pose_distance =
                (m_key_poses[report.position_target_id].t_global -
                 m_key_poses[report.scan_context_target_id].t_global)
                    .norm();
            report.decision = LoopDecision::kSourceDisagreement;
            return report;
        }

        const AcceptedAttempt &position_attempt =
            accepted_position_attempts[agreed_position_index];
        const AcceptedAttempt &scan_attempt = accepted_scan_attempts[agreed_scan_index];
        set_position_report(position_attempt);
        set_scan_report(scan_attempt);
        report.accepted_sources_compared = true;
        report.accepted_target_id_gap =
            position_attempt.pair.target_id > scan_attempt.pair.target_id
                ? position_attempt.pair.target_id - scan_attempt.pair.target_id
                : scan_attempt.pair.target_id - position_attempt.pair.target_id;
        report.accepted_target_pose_distance = agreed_target_pose_distance;
        report.accepted_targets_near = true;
        selected_attempt = position_attempt.pair.score <= scan_attempt.pair.score
                               ? position_attempt
                               : scan_attempt;
        has_selected_attempt = true;
        report.accepted_from_position = true;
        report.accepted_from_scan_context = true;
        report.decision = LoopDecision::kHybridAgree;
    }
    else if (!accepted_position_attempts.empty())
    {
        selected_attempt = accepted_position_attempts.front();
        has_selected_attempt = true;
        set_position_report(selected_attempt);
        report.accepted_from_position = true;
        report.decision = report.position_target_scan_supported
                              ? LoopDecision::kPositionCrossSupported
                              : LoopDecision::kPositionOnly;
    }
    else if (!accepted_scan_attempts.empty())
    {
        selected_attempt = accepted_scan_attempts.front();
        has_selected_attempt = true;
        set_scan_report(selected_attempt);
        report.accepted_from_scan_context = true;
        report.decision = LoopDecision::kScanContextOnly;
    }

    if (has_selected_attempt)
    {
        m_cache_pairs.push_back(selected_attempt.pair);
        m_history_pairs.emplace_back(selected_attempt.pair.target_id,
                                     selected_attempt.pair.source_id);
        report.accepted = true;
        report.target_id = selected_attempt.pair.target_id;
        report.score = selected_attempt.pair.score;
    }

    return report;
}

void SimplePGO::smoothAndUpdate()
{
    bool has_loop = !m_cache_pairs.empty();
    // 添加回环因子
    if (has_loop)
    {
        for (LoopPair &pair : m_cache_pairs)
        {
            m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(pair.target_id, pair.source_id,
                                                           gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                                                                        gtsam::Point3(pair.t_offset)),
                                                           gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * pair.score)));
        }
        std::vector<LoopPair>().swap(m_cache_pairs);
    }
    // smooth and mapping
    m_isam2->update(m_graph, m_initial_values);
    m_isam2->update();
    if (has_loop)
    {
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
    }
    m_graph.resize(0);
    m_initial_values.clear();

    // update key poses
    gtsam::Values estimate_values = m_isam2->calculateBestEstimate();
    for (size_t i = 0; i < m_key_poses.size(); i++)
    {
        gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
        m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
        m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
    }
    // update offset
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    m_r_offset = last_item.r_global * last_item.r_local.transpose();
    m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}
