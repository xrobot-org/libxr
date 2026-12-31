/**
 * @file main.cpp
 * @brief xr_test_core 测试入口 / Test runner for xr_test_core.
 */

#include "test_runner.hpp"

void test_assert();
void test_cb();
void test_color();
void test_crc();
void test_crc_first_call_race();
void test_cycle_value();
void test_def();
void test_double_buffer();
void test_ellipsoid_fit();
void test_float_encoder();
void test_inertia();
void test_kinematic();
void test_latest_snapshot();
void test_linux_stdio_print();
void test_lockfree_list();
void test_lockfree_list_contract();
void test_lpfilter();
void test_make_sync();
void test_memory();
void test_mutex();
void test_object_pool();
void test_pid();
void test_pipe();
void test_print();
void test_rbt();
void test_read_port();
void test_semaphore();
void test_serialized_service();
void test_slot_pool();
void test_slot_pool_contract();
void test_spsc_prefix();
void test_spsc_queue();
void test_spsc_queue_contract();
void test_string();
void test_thread();
void test_time();
void test_timer_scheduler();
void test_timer_semantics();
void test_transform();
void test_type();
void test_write_port();
void test_write_stream();

namespace
{
using LibXRTest::GroupedTestCase;
using LibXRTest::RunVoidEntry;

constexpr GroupedTestCase CORE_TEST_CASES[] = {
    {"core", {"assert", &RunVoidEntry<test_assert>, true, false}},
    {"core", {"def", &RunVoidEntry<test_def>, false}},
    {"core", {"callback", &RunVoidEntry<test_cb>, false}},
    {"core", {"make_sync", &RunVoidEntry<test_make_sync>, false}},
    {"core", {"pipe", &RunVoidEntry<test_pipe>, false}},
    {"core", {"read_port", &RunVoidEntry<test_read_port>, false}},
    {"core", {"write_port", &RunVoidEntry<test_write_port>, false}},
    {"core", {"write_stream", &RunVoidEntry<test_write_stream>, false}},
    {"core", {"memory", &RunVoidEntry<test_memory>, false}},
    {"core", {"color", &RunVoidEntry<test_color>, false}},
    {"core", {"time", &RunVoidEntry<test_time>, false}},
    {"core", {"type", &RunVoidEntry<test_type>, false}},
    {"core", {"string", &RunVoidEntry<test_string>, false}},
    {"core", {"print", &RunVoidEntry<test_print>, false}},
    {"core", {"linux_stdio_print", &RunVoidEntry<test_linux_stdio_print>, true, false}},

    {"structure", {"rbt", &RunVoidEntry<test_rbt>, false}},
    {"structure", {"spsc_queue", &RunVoidEntry<test_spsc_queue>, false}},
    {"structure",
     {"spsc_queue_contract", &RunVoidEntry<test_spsc_queue_contract>, true, false}},
    {"structure", {"spsc_prefix", &RunVoidEntry<test_spsc_prefix>, false}},
    {"structure", {"object_pool", &RunVoidEntry<test_object_pool>, false}},
    {"structure", {"lockfree_list", &RunVoidEntry<test_lockfree_list>, false}},
    {"structure",
     {"lockfree_list_contract", &RunVoidEntry<test_lockfree_list_contract>, true, false}},
    {"structure", {"double_buffer", &RunVoidEntry<test_double_buffer>, false}},
    {"structure", {"latest_snapshot", &RunVoidEntry<test_latest_snapshot>, false}},
    {"structure", {"slot_pool", &RunVoidEntry<test_slot_pool>, false}},
    {"structure",
     {"slot_pool_contract", &RunVoidEntry<test_slot_pool_contract>, true, false}},

    {"system", {"semaphore", &RunVoidEntry<test_semaphore>, false}},
    {"system", {"mutex", &RunVoidEntry<test_mutex>, false}},
    {"system", {"thread", &RunVoidEntry<test_thread>, false}},
    {"system", {"timer_semantics", &RunVoidEntry<test_timer_semantics>, true}},
    {"system", {"timer_scheduler", &RunVoidEntry<test_timer_scheduler>, true}},

    {"utils", {"serialized_service", &RunVoidEntry<test_serialized_service>, false}},
    {"utils", {"crc", &RunVoidEntry<test_crc>, false}},
    {"utils",
     {"crc_first_call_race", &RunVoidEntry<test_crc_first_call_race>, true, false}},
    {"utils", {"encoder", &RunVoidEntry<test_float_encoder>, false}},
    {"utils", {"cycle_value", &RunVoidEntry<test_cycle_value>, false}},
    {"utils", {"lpfilter", &RunVoidEntry<test_lpfilter>, false}},
    {"utils", {"ellipsoid_fit", &RunVoidEntry<test_ellipsoid_fit>, false}},
    {"utils", {"inertia", &RunVoidEntry<test_inertia>, false}},
    {"utils", {"kinematic", &RunVoidEntry<test_kinematic>, false}},
    {"utils", {"transform", &RunVoidEntry<test_transform>, false}},
    {"utils", {"pid", &RunVoidEntry<test_pid>, false}},
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, CORE_TEST_CASES, "LibXR Core Tests");
}
