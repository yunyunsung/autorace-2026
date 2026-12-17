#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "ar_mission_manager/mission_table.hpp"

using ar_mission_manager::ExitType;
using ar_mission_manager::load_mission_table;
using ar_mission_manager::parse_mission_table;

namespace
{
const char * kTwoMissions = R"(
missions:
  - {id: 5, name: bump, s_start: 1.0, entry_window: [0.3, 0.3], force_entry_after: 0.5,
     exit: distance, length: 1.0, max_duration: 0.0}
  - {id: 2, name: fork, s_start: 6.0, entry_window: [0.3, 0.3], force_entry_after: 0.5,
     exit: done, max_duration: 30.0, s_on_exit: 9.0}
)";

std::string what_of(const std::string & yaml)
{
  try {
    parse_mission_table(yaml);
  } catch (const std::runtime_error & e) {
    return e.what();
  }
  return "";
}
}  // namespace

TEST(MissionTable, ParsesAllFields)
{
  auto t = parse_mission_table(kTwoMissions);
  ASSERT_EQ(t.size(), 2u);
  EXPECT_EQ(t[0].id, 5);
  EXPECT_EQ(t[0].name, "bump");
  EXPECT_DOUBLE_EQ(t[0].s_start, 1.0);
  EXPECT_DOUBLE_EQ(t[0].window_before, 0.3);
  EXPECT_DOUBLE_EQ(t[0].window_after, 0.3);
  EXPECT_DOUBLE_EQ(t[0].force_entry_after, 0.5);
  EXPECT_EQ(t[0].exit, ExitType::kDistance);
  EXPECT_DOUBLE_EQ(t[0].length, 1.0);
  EXPECT_FALSE(t[0].s_on_exit.has_value());
  EXPECT_EQ(t[1].exit, ExitType::kDone);
  EXPECT_DOUBLE_EQ(t[1].max_duration, 30.0);
  EXPECT_DOUBLE_EQ(t[1].length, 0.0);
  ASSERT_TRUE(t[1].s_on_exit.has_value());
  EXPECT_DOUBLE_EQ(*t[1].s_on_exit, 9.0);
}

TEST(MissionTable, UnknownExitThrows)
{
  const std::string msg = what_of(R"(
missions:
  - {id: 5, name: bump, s_start: 1.0, entry_window: [0.3, 0.3], force_entry_after: 0.5, exit: banana}
)");
  EXPECT_NE(msg.find("exit"), std::string::npos) << msg;
}

TEST(MissionTable, MissingSStartThrows)
{
  const std::string msg = what_of(R"(
missions:
  - {id: 5, name: bump, entry_window: [0.3, 0.3], force_entry_after: 0.5, exit: done, max_duration: 5}
)");
  EXPECT_NE(msg.find("s_start"), std::string::npos) << msg;
}

TEST(MissionTable, EntryWindowNeedsTwoNumbers)
{
  EXPECT_THROW(parse_mission_table(R"(
missions:
  - {id: 5, name: bump, s_start: 1.0, entry_window: [0.3], force_entry_after: 0.5, exit: done, max_duration: 5}
)"), std::runtime_error);
}

TEST(MissionTable, MissingMissionsKeyThrows)
{
  EXPECT_THROW(parse_mission_table("foo: 1\n"), std::runtime_error);
}

TEST(MissionTable, LoadMissingFileThrows)
{
  EXPECT_THROW(load_mission_table("/nonexistent/missions.yaml"), std::runtime_error);
}
