/**
 * @file test_localization_health.cpp
 * @brief LocalizationHealth: levels, windows and hold
 */

#include <gtest/gtest.h>

#include <vineslam_core/algorithms/localization/localization_health.h>

using vineslam_core::HealthLevel;
using vineslam_core::LocalizationHealth;

namespace
{

// Registrations at 10 Hz from t0 to t1, each with its correction applied
void feed(LocalizationHealth& h, double t0, double t1, float residual, float overlap, HealthLevel* last = nullptr)
{
  for (double t = t0; t < t1; t += 0.1)
  {
    h.addRegistration(t, residual, overlap);
    const HealthLevel l = h.update(t, 0.0, 0.0);
    if (last)
    {
      *last = l;
    }
  }
}

}  // namespace

TEST(LocalizationHealth, WarnBeforeTheFirstScanAndRegistration)
{
  LocalizationHealth h;
  EXPECT_EQ(h.update(0.0, -1.0, -1.0), HealthLevel::WARN);
  EXPECT_NE(h.reason().find("no LiDAR"), std::string::npos);
  EXPECT_EQ(h.update(0.1, 0.0, -1.0), HealthLevel::WARN);
  EXPECT_NE(h.reason().find("not yet registered"), std::string::npos);
}

TEST(LocalizationHealth, GoodRegistrationsAreOk)
{
  LocalizationHealth h;
  HealthLevel l;
  feed(h, 0.0, 20.0, 0.06f, 0.6f, &l);
  EXPECT_EQ(l, HealthLevel::OK);
  EXPECT_TRUE(h.reason().empty());
  EXPECT_NEAR(h.residual(), 0.06f, 1e-6f);
  EXPECT_NEAR(h.overlap(), 0.6f, 1e-6f);
}

TEST(LocalizationHealth, ResidualLevelsAndHold)
{
  LocalizationHealth h;
  HealthLevel l;
  feed(h, 0.0, 10.0, 0.06f, 0.6f, &l);
  feed(h, 10.0, 15.0, 0.13f, 0.6f, &l);
  EXPECT_EQ(l, HealthLevel::WARN);
  feed(h, 15.0, 20.0, 0.2f, 0.6f, &l);
  EXPECT_EQ(l, HealthLevel::ERROR);
  EXPECT_NE(h.reason().find("residual"), std::string::npos);
  // Good again: ERROR held 5 s after the median (2 s window) drops, then OK
  feed(h, 20.0, 23.0, 0.06f, 0.6f, &l);
  EXPECT_EQ(l, HealthLevel::ERROR);
  EXPECT_NE(h.reason().find("recovering"), std::string::npos);
  feed(h, 23.0, 30.0, 0.06f, 0.6f, &l);
  EXPECT_EQ(l, HealthLevel::OK);
}

TEST(LocalizationHealth, OneBadScanIsFiltered)
{
  LocalizationHealth h;
  feed(h, 0.0, 10.0, 0.06f, 0.6f);
  h.addRegistration(10.0, 0.5f, 0.01f);
  EXPECT_EQ(h.update(10.0, 0.0, 0.0), HealthLevel::OK);
}

TEST(LocalizationHealth, LittleMapWarns)
{
  LocalizationHealth h;
  HealthLevel l;
  feed(h, 0.0, 10.0, 0.06f, 0.1f, &l);
  EXPECT_EQ(l, HealthLevel::WARN);
  EXPECT_NE(h.reason().find("overlap"), std::string::npos);
}

TEST(LocalizationHealth, NoCorrectionAndNoLidar)
{
  LocalizationHealth h;
  feed(h, 0.0, 10.0, 0.06f, 0.6f);
  EXPECT_EQ(h.update(10.0, 0.0, 3.0), HealthLevel::WARN);
  EXPECT_EQ(h.update(10.1, 0.0, 6.0), HealthLevel::ERROR);
  EXPECT_NE(h.reason().find("no map correction"), std::string::npos);

  LocalizationHealth g;
  feed(g, 0.0, 10.0, 0.06f, 0.6f);
  EXPECT_EQ(g.update(11.5, 1.5, 0.0), HealthLevel::ERROR);
  EXPECT_NE(g.reason().find("no LiDAR"), std::string::npos);
}
