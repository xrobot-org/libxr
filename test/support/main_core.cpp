/**
 * @file main_core.cpp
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
using LibXRTest::Case;
using LibXRTest::GroupedTestCase;

constexpr GroupedTestCase CORE_TEST_CASES[] = {
    Case<test_assert>("core", "assert", {.isolated = true}),
    Case<test_def>("core", "def"),
    Case<test_cb>("core", "callback"),
    Case<test_make_sync>("core", "make_sync"),
    Case<test_pipe>("core", "pipe"),
    Case<test_read_port>("core", "read_port"),
    Case<test_write_port>("core", "write_port"),
    Case<test_write_stream>("core", "write_stream"),
    Case<test_memory>("core", "memory"),
    Case<test_color>("core", "color"),
    Case<test_time>("core", "time"),
    Case<test_type>("core", "type"),
    Case<test_string>("core", "string"),
    Case<test_print>("core", "print"),
    Case<test_linux_stdio_print>("core", "linux_stdio_print", {.isolated = true}),

    Case<test_rbt>("structure", "rbt"),
    Case<test_spsc_queue>("structure", "spsc_queue"),
    Case<test_spsc_queue_contract>("structure", "spsc_queue_contract",
                                   {.isolated = true}),
    Case<test_spsc_prefix>("structure", "spsc_prefix"),
    Case<test_object_pool>("structure", "object_pool"),
    Case<test_lockfree_list>("structure", "lockfree_list"),
    Case<test_lockfree_list_contract>("structure", "lockfree_list_contract",
                                      {.isolated = true}),
    Case<test_double_buffer>("structure", "double_buffer"),
    Case<test_latest_snapshot>("structure", "latest_snapshot"),
    Case<test_slot_pool>("structure", "slot_pool"),
    Case<test_slot_pool_contract>("structure", "slot_pool_contract", {.isolated = true}),

    Case<test_semaphore>("system", "semaphore"),
    Case<test_mutex>("system", "mutex"),
    Case<test_thread>("system", "thread"),
    Case<test_timer_semantics>("system", "timer_semantics",
                               {.isolated = true, .in_default = false}),
    Case<test_timer_scheduler>("system", "timer_scheduler",
                               {.isolated = true, .in_default = false}),

    Case<test_serialized_service>("utils", "serialized_service"),
    Case<test_crc>("utils", "crc"),
    Case<test_crc_first_call_race>("utils", "crc_first_call_race", {.isolated = true}),
    Case<test_float_encoder>("utils", "encoder"),
    Case<test_cycle_value>("utils", "cycle_value"),
    Case<test_lpfilter>("utils", "lpfilter"),
    Case<test_ellipsoid_fit>("utils", "ellipsoid_fit"),
    Case<test_inertia>("utils", "inertia"),
    Case<test_kinematic>("utils", "kinematic"),
    Case<test_transform>("utils", "transform"),
    Case<test_pid>("utils", "pid"),
};
}  // namespace

int main(int argc, char** argv)
{
  return LibXRTest::RunTestMain(argc, argv, CORE_TEST_CASES, "LibXR Core Tests");
}
