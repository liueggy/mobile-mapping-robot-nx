#include <cmath>

#include <gtest/gtest.h>

#include "pgos/simple_pgo.h"

namespace
{
constexpr float kPi = 3.14159265358979323846F;

CloudType::Ptr makePlaceCloud(int sector_offset)
{
    CloudType::Ptr cloud(new CloudType);
    for (int ring = 2; ring <= 18; ++ring)
    {
        for (int base_sector : {1, 5, 13, 24, 38, 51})
        {
            const int sector = (base_sector + sector_offset) % 60;
            const float angle =
                2.0F * kPi * (static_cast<float>(sector) + 0.2F) / 60.0F;
            for (int sample = 0; sample < 3; ++sample)
            {
                const float radius = 1.8F * static_cast<float>(ring) +
                                     0.03F * static_cast<float>(sample);
                PointType point;
                point.x = radius * std::cos(angle);
                point.y = radius * std::sin(angle);
                point.z = -1.0F + 0.07F * static_cast<float>(ring) +
                          0.05F * static_cast<float>(base_sector % 5);
                cloud->push_back(point);
            }
        }
    }
    return cloud;
}

CloudType::Ptr makePartialPlaceCloud()
{
    const CloudType::Ptr full_cloud = makePlaceCloud(0);
    CloudType::Ptr partial_cloud(new CloudType);
    partial_cloud->reserve(full_cloud->size());
    for (const PointType &point : full_cloud->points)
    {
        if (point.y >= 0.0F)
            partial_cloud->push_back(point);
    }
    return partial_cloud;
}

CloudType::Ptr translateCloud(const CloudType::Ptr &cloud,
                              const Eigen::Vector3f &translation)
{
    CloudType::Ptr translated(new CloudType);
    translated->reserve(cloud->size());
    for (const PointType &point : cloud->points)
    {
        PointType shifted = point;
        shifted.x += translation.x();
        shifted.y += translation.y();
        shifted.z += translation.z();
        translated->push_back(shifted);
    }
    return translated;
}

CloudType::Ptr makeFarOutlierCloud()
{
    CloudType::Ptr cloud(new CloudType);
    for (int index = 0; index < 10; ++index)
    {
        PointType point;
        point.x = 100.0F + static_cast<float>(index);
        point.y = 100.0F - static_cast<float>(index);
        point.z = 20.0F;
        cloud->push_back(point);
    }
    return cloud;
}

CloudWithPose makeKeyframe(size_t index, const CloudType::Ptr &cloud)
{
    CloudWithPose keyframe;
    keyframe.cloud = cloud;
    keyframe.cloud_frame = "body";
    keyframe.pose.r = Eigen::Matrix3d::Identity();
    keyframe.pose.t = Eigen::Vector3d(2.5 * static_cast<double>(index), 0.0, 0.0);
    keyframe.pose.setTime(static_cast<int32_t>(index * 10), 0);
    return keyframe;
}

SimplePGO makePgo(int mode,
                  double loop_score_threshold = 0.05,
                  double min_loop_detect_duration = 10.0)
{
    Config config;
    config.loop_detection_mode = mode;
    config.key_pose_delta_trans = 0.5;
    config.loop_search_radius = 2.0;
    config.loop_time_tresh = 60.0;
    config.loop_score_tresh = loop_score_threshold;
    config.loop_submap_half_range = 0;
    config.submap_resolution = 0.0;
    config.scan_context_max_radius = 40.0;
    config.scan_context_distance_threshold = 0.05;
    config.min_loop_detect_duration = min_loop_detect_duration;
    return SimplePGO(config);
}

void addDriftedReturnTrajectory(SimplePGO &pgo)
{
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(9, makePlaceCloud(0))));
}
} // namespace

TEST(ScanContextLoopIntegration, ModeTwoFindsLoopOutsidePositionRadius)
{
    SimplePGO pgo = makePgo(2);
    addDriftedReturnTrajectory(pgo);

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_EQ(report.position_candidates, 0U);
    EXPECT_GT(report.scan_context_candidates, 0U);
    EXPECT_TRUE(report.accepted);
    EXPECT_TRUE(report.accepted_from_scan_context);
    EXPECT_FALSE(report.accepted_from_position);
    EXPECT_EQ(report.target_id, 0U);
    EXPECT_TRUE(pgo.hasLoop());
}

TEST(ScanContextLoopIntegration, ModeTwoDoesNotUsePositionCandidates)
{
    SimplePGO pgo = makePgo(2);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(17));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_EQ(report.position_candidates, 0U);
    EXPECT_FALSE(report.accepted_from_position);
}

TEST(ScanContextLoopIntegration, ModeThreeAgreesOnSameHistoricalTarget)
{
    SimplePGO pgo = makePgo(3);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePlaceCloud(static_cast<int>(index)))));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(0));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_GT(report.position_candidates, 0U);
    EXPECT_GT(report.scan_context_candidates, 0U);
    EXPECT_TRUE(report.accepted);
    EXPECT_EQ(report.decision, LoopDecision::kHybridAgree);
    EXPECT_TRUE(report.accepted_from_position);
    EXPECT_TRUE(report.accepted_from_scan_context);
    EXPECT_EQ(report.position_target_id, 0U);
    EXPECT_EQ(report.scan_context_target_id, 0U);
    EXPECT_TRUE(report.position_target_scan_supported);
    EXPECT_TRUE(report.scan_target_position_supported);
    EXPECT_TRUE(report.accepted_targets_near);
    ASSERT_EQ(pgo.historyPairs().size(), 1U);
    EXPECT_EQ(pgo.historyPairs().front().first, 0U);
}

TEST(ScanContextLoopIntegration, ModeThreeRejectsConflictingAcceptedTargets)
{
    SimplePGO pgo = makePgo(3, 1000.0);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, makePlaceCloud(0))));
    for (size_t index = 1; index < 9; ++index)
        ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(index, makePartialPlaceCloud())));

    CloudWithPose returned = makeKeyframe(9, makePlaceCloud(0));
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    pgo.keyPoses()[0].t_global = Eigen::Vector3d(10.0, 0.0, 0.0);
    pgo.keyPoses()[1].t_global = Eigen::Vector3d::Zero();

    const LoopDetectionReport first_report = pgo.searchForLoopPairs();

    ASSERT_TRUE(first_report.position_path_accepted);
    ASSERT_TRUE(first_report.scan_context_path_accepted);
    EXPECT_EQ(first_report.position_target_id, 1U);
    EXPECT_EQ(first_report.scan_context_target_id, 0U);
    EXPECT_FALSE(first_report.accepted_targets_near);
    EXPECT_EQ(first_report.decision, LoopDecision::kSourceDisagreement);
    EXPECT_FALSE(first_report.accepted);
    EXPECT_FALSE(pgo.hasLoop());
    EXPECT_TRUE(pgo.historyPairs().empty());

    const LoopDetectionReport second_report = pgo.searchForLoopPairs();
    EXPECT_TRUE(second_report.searched);
    EXPECT_EQ(second_report.decision, LoopDecision::kSourceDisagreement);
    EXPECT_FALSE(second_report.accepted);
    EXPECT_TRUE(pgo.historyPairs().empty());
}

TEST(ScanContextLoopIntegration, ModeOneCannotFindSameDriftedReturn)
{
    SimplePGO pgo = makePgo(1);
    addDriftedReturnTrajectory(pgo);

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_EQ(report.position_candidates, 0U);
    EXPECT_EQ(report.scan_context_candidates, 0U);
    EXPECT_FALSE(report.accepted);
    EXPECT_FALSE(pgo.hasLoop());
}

TEST(ScanContextLoopIntegration, RejectedLoopReportsBestConvergedIcpScore)
{
    SimplePGO pgo = makePgo(2, -1.0);
    addDriftedReturnTrajectory(pgo);

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    EXPECT_GT(report.scan_context_candidates, 0U);
    EXPECT_GT(report.icp_attempts, 0U);
    EXPECT_GT(report.icp_alignments, report.icp_attempts);
    ASSERT_FALSE(report.attempts.empty());
    EXPECT_TRUE(report.attempts.front().aggregate_retry);
    EXPECT_FALSE(report.accepted);
    EXPECT_TRUE(std::isfinite(report.best_icp_score));
    EXPECT_GE(report.best_icp_score, 0.0);
    EXPECT_FALSE(pgo.hasLoop());
}

TEST(ScanContextLoopIntegration, EveryTwentyFifthKeyframeUsesExhaustiveSearch)
{
    SimplePGO before_interval = makePgo(2);
    for (size_t index = 0; index < 25; ++index)
        ASSERT_TRUE(before_interval.addKeyPose(makeKeyframe(index, makePlaceCloud(17))));
    const LoopDetectionReport regular_report = before_interval.searchForLoopPairs();
    EXPECT_EQ(regular_report.current_id, 24U);
    EXPECT_FALSE(regular_report.scan_context_exhaustive);

    SimplePGO on_interval = makePgo(2);
    for (size_t index = 0; index < 26; ++index)
        ASSERT_TRUE(on_interval.addKeyPose(makeKeyframe(index, makePlaceCloud(17))));
    const LoopDetectionReport exhaustive_report = on_interval.searchForLoopPairs();
    EXPECT_EQ(exhaustive_report.current_id, 25U);
    EXPECT_TRUE(exhaustive_report.scan_context_exhaustive);
    EXPECT_GT(exhaustive_report.scan_context_eligible_entries, 0U);
    EXPECT_EQ(exhaustive_report.scan_context_compared_entries,
              exhaustive_report.scan_context_eligible_entries);
}

TEST(ScanContextLoopIntegration, CooldownSkipReportsCurrentFrameAndElapsedTime)
{
    SimplePGO pgo = makePgo(2, 0.05, 30.0);
    addDriftedReturnTrajectory(pgo);
    const LoopDetectionReport accepted_report = pgo.searchForLoopPairs();
    ASSERT_TRUE(accepted_report.accepted);

    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(10, makePlaceCloud(1))));
    const LoopDetectionReport cooldown_report = pgo.searchForLoopPairs();

    EXPECT_EQ(cooldown_report.current_id, 10U);
    EXPECT_TRUE(cooldown_report.cooldown_skipped);
    EXPECT_FALSE(cooldown_report.searched);
    EXPECT_DOUBLE_EQ(cooldown_report.cooldown_elapsed, 10.0);
    EXPECT_EQ(cooldown_report.icp_attempts, 0U);
    EXPECT_EQ(cooldown_report.icp_alignments, 0U);
}

TEST(ScanContextLoopIntegration, AggregateSourceRecoversRejectedSingleFrame)
{
    SimplePGO pgo = makePgo(1, 500.0);
    const CloudType::Ptr historical_cloud = makePlaceCloud(0);
    ASSERT_TRUE(pgo.addKeyPose(makeKeyframe(0, historical_cloud)));

    for (size_t index = 1; index < 9; ++index)
    {
        CloudWithPose keyframe = makeKeyframe(index, makePlaceCloud(static_cast<int>(index)));
        if (index >= 5)
        {
            keyframe.cloud = translateCloud(
                historical_cloud,
                -keyframe.pose.t.cast<float>());
        }
        ASSERT_TRUE(pgo.addKeyPose(keyframe));
    }

    CloudWithPose returned = makeKeyframe(9, makeFarOutlierCloud());
    returned.pose.t = Eigen::Vector3d::Zero();
    ASSERT_TRUE(pgo.addKeyPose(returned));

    const LoopDetectionReport report = pgo.searchForLoopPairs();

    ASSERT_TRUE(report.accepted);
    EXPECT_TRUE(report.accepted_from_position);
    EXPECT_EQ(report.target_id, 0U);
    EXPECT_EQ(report.icp_attempts, 1U);
    EXPECT_EQ(report.icp_alignments, 2U);
    ASSERT_EQ(report.attempts.size(), 1U);
    EXPECT_FALSE(report.attempts.front().single_converged);
    EXPECT_TRUE(report.attempts.front().aggregate_retry);
    EXPECT_TRUE(report.attempts.front().used_aggregate_source);
    EXPECT_TRUE(report.attempts.front().converged);
    EXPECT_TRUE(report.attempts.front().passed);
}
