#include "line_follower_fsm.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name)                                       \
    do {                                                 \
        tests_run++;                                     \
        printf("  %-50s", #name);                        \
    } while (0)

#define PASS()                                           \
    do {                                                 \
        tests_passed++;                                  \
        printf("PASS\n");                                \
    } while (0)

#define FAIL(msg)                                        \
    do {                                                 \
        tests_failed++;                                  \
        printf("FAIL  (%s)\n", msg);                     \
    } while (0)

static int last_left = 0;
static int last_right = 0;
static void mock_read(int sv[8]) { (void)sv; }
static void mock_left(int s) { last_left = s; }
static void mock_right(int s) { last_right = s; }

using TestFSM = FSM<8, 4>;

static TestFSM make_fsm() {
    return TestFSM(0.5f, 1.0f, 100.0f, mock_read, mock_left, mock_right);
}

static void set_sensors(TestFSM &f, const int vals[8]) {
    memcpy(f.sensor_values, vals, sizeof(int) * 8);
}

/* ========================================================================
 *  Constructor tests
 * ======================================================================== */

static void test_constructor_initial_state() {
    TestFSM f = make_fsm();
    TEST(constructor_initial_state);
    if (f.state == State::INIT) PASS(); else FAIL("state != INIT");
}

static void test_constructor_kp() {
    TestFSM f = make_fsm();
    TEST(constructor_kp);
    if (f.kp == 0.5f) PASS(); else FAIL("kp != 0.5");
}

static void test_constructor_kd() {
    TestFSM f = make_fsm();
    TEST(constructor_kd);
    if (f.kd == 1.0f) PASS(); else FAIL("kd != 1.0");
}

static void test_constructor_err_zero() {
    TestFSM f = make_fsm();
    TEST(constructor_err_zero);
    if (f.err == 0.0f) PASS(); else FAIL("err != 0.0");
}

static void test_constructor_center() {
    TestFSM f = make_fsm();
    TEST(constructor_center);
    if (f.center == 3500.0f) PASS(); else FAIL("center != 3500");
}

/* ========================================================================
 *  compute_error() tests
 * ======================================================================== */

static void test_error_centered_line() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 0, 1, 1, 1, 1, 0, 0};
    set_sensors(f, sensors);
    TEST(compute_error_centered_line);
    float e = f.compute_error();
    float expected = 0.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected 0");
}

static void test_error_shifted_left() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 1, 1, 0, 0, 0, 0, 0};
    set_sensors(f, sensors);
    TEST(compute_error_shifted_left);
    float e = f.compute_error();
    float expected = -2000.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected -2000");
}

static void test_error_shifted_right() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 0, 0, 0, 0, 1, 1, 0};
    set_sensors(f, sensors);
    TEST(compute_error_shifted_right);
    float e = f.compute_error();
    float expected = 2000.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected 2000");
}

static void test_error_single_sensor() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 0, 0, 1, 0, 0, 0, 0};
    set_sensors(f, sensors);
    TEST(compute_error_single_sensor);
    float e = f.compute_error();
    float expected = -500.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected -500");
}

static void test_error_all_zero_divbyzero() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 0, 0, 0, 0, 0, 0, 0};
    set_sensors(f, sensors);
    TEST(compute_error_all_zero_returns_nan_or_inf);
    float e = f.compute_error();
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e);
    if (std::isnan(e) || std::isinf(e)) PASS(); else FAIL("expected NaN/Inf from div-by-zero");
}

static void test_error_wide_left() {
    TestFSM f = make_fsm();
    int sensors[] = {1, 1, 1, 1, 1, 0, 0, 0};
    set_sensors(f, sensors);
    TEST(compute_error_wide_left);
    float e = f.compute_error();
    float expected = -1500.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected -1500");
}

static void test_error_wide_right() {
    TestFSM f = make_fsm();
    int sensors[] = {0, 0, 0, 1, 1, 1, 1, 1};
    set_sensors(f, sensors);
    TEST(compute_error_wide_right);
    float e = f.compute_error();
    float expected = 1500.0f;
    printf("  sensors={%d,%d,%d,%d,%d,%d,%d,%d} error=%.1f expected=%.1f",
           sensors[0], sensors[1], sensors[2], sensors[3],
           sensors[4], sensors[5], sensors[6], sensors[7], e, expected);
    if (fabsf(e - expected) < 1.0f) PASS(); else FAIL("expected 1500");
}

/* ========================================================================
 *  NO_LINE action tests
 * ======================================================================== */

static void test_no_line_default_pivot() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_default_pivot_right);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 100 && last_right == 50) PASS(); else FAIL("expected left=100, right=50");
}

static void test_no_line_after_shifted_left() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // First update: line on the left (records history)
    set_sensors(f, (int[]){0, 1, 1, 0, 0, 0, 0, 0});
    f.update();
    // Second update: line lost
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_after_shifted_left);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 20 && last_right == 100) PASS(); else FAIL("expected left=20, right=100");
}

static void test_no_line_after_shifted_right() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // First update: line on the right (records history)
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 1, 1, 0});
    f.update();
    // Second update: line lost
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_after_shifted_right);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 100 && last_right == 20) PASS(); else FAIL("expected left=100, right=20");
}

static void test_no_line_after_wide_l() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // First update: wide line on left (records history)
    set_sensors(f, (int[]){1, 1, 1, 1, 1, 0, 0, 0});
    f.update();
    // Second update: line lost
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_after_wide_l);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 20 && last_right == 100) PASS(); else FAIL("expected left=20, right=100");
}

static void test_no_line_after_wide_r() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // First update: wide line on right (records history)
    set_sensors(f, (int[]){0, 0, 0, 1, 1, 1, 1, 1});
    f.update();
    // Second update: line lost
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_after_wide_r);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 100 && last_right == 20) PASS(); else FAIL("expected left=100, right=20");
}

/* ========================================================================
 *  match_line() tests
 * ======================================================================== */

static void test_match_no_line() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(match_line_no_line);
    State s = f.match_line();
    if (s == State::NO_LINE) PASS(); else FAIL("expected NO_LINE");
}

static void test_match_all_line() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 1, 1, 1, 1, 1, 1});
    TEST(match_line_all_line);
    State s = f.match_line();
    if (s == State::ALL_LINE) PASS(); else FAIL("expected ALL_LINE");
}

static void test_match_normal_center() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    TEST(match_line_normal_center);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL");
}

static void test_match_normal_single() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 0, 1, 0, 0, 0, 0});
    TEST(match_line_normal_single);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL");
}

static void test_match_wide_left() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 1, 1, 1, 0, 0, 0});
    TEST(match_line_wide_left);
    State s = f.match_line();
    if (s == State::WIDE_L) PASS(); else FAIL("expected WIDE_L");
}

static void test_match_wide_right() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 0, 1, 1, 1, 1, 1});
    TEST(match_line_wide_right);
    State s = f.match_line();
    if (s == State::WIDE_R) PASS(); else FAIL("expected WIDE_R");
}

static void test_match_two_lines() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 0, 0, 0, 1, 1, 0});
    TEST(match_line_two_lines);
    State s = f.match_line();
    if (s == State::TWO_LINES) PASS(); else FAIL("expected TWO_LINES");
}

static void test_match_too_wide_middle() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 1, 1, 1, 1, 1, 0, 0});
    TEST(match_line_too_wide_middle);
    State s = f.match_line();
    if (s == State::TOO_WIDE) PASS(); else FAIL("expected TOO_WIDE");
}

static void test_match_normal_at_left_edge() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 0, 0, 0, 0, 0, 0});
    TEST(match_line_normal_at_left_edge);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL");
}

static void test_match_normal_at_right_edge() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 1, 1});
    TEST(match_line_normal_at_right_edge);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL");
}

static void test_match_wide_left_exact_boundary() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 1, 1, 1, 0, 0, 0});
    TEST(match_line_wide_left_exact_5_sensors);
    State s = f.match_line();
    if (s == State::WIDE_L) PASS(); else FAIL("expected WIDE_L (5 > 4)");
}

static void test_match_normal_max_width() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 1, 1, 1, 0, 0, 0, 0});
    TEST(match_line_normal_max_width_4);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL (4 == max)");
}

/* ========================================================================
 *  compute_pid() tests
 * ======================================================================== */

static void test_pid_zero_error() {
    TestFSM f = make_fsm();
    f.err = 0.0f;
    f.errors_size = 1;
    f.errors[0] = 0.0f;
    TEST(compute_pid_zero_error);
    float pid = f.compute_pid();
    printf("  pid=%.1f expected=0.0", pid);
    if (fabsf(pid) < 0.01f) PASS(); else FAIL("expected 0");
}

static void test_pid_positive_error() {
    TestFSM f = make_fsm();
    f.err = 1000.0f;
    f.errors_size = 1;
    f.errors[0] = 0.0f;
    TEST(compute_pid_positive_error);
    float pid = f.compute_pid();
    float expected = 0.5f * 1000.0f + 1.0f * 1000.0f; // kp*err + kd*derivative
    printf("  pid=%.1f expected=%.1f", pid, expected);
    if (fabsf(pid - expected) < 0.1f) PASS(); else FAIL("expected 1500");
}

static void test_pid_negative_error() {
    TestFSM f = make_fsm();
    f.err = -1000.0f;
    f.errors_size = 1;
    f.errors[0] = 0.0f;
    TEST(compute_pid_negative_error);
    float pid = f.compute_pid();
    float expected = 0.5f * (-1000.0f) + 1.0f * (-1000.0f);
    printf("  pid=%.1f expected=%.1f", pid, expected);
    if (fabsf(pid - expected) < 0.1f) PASS(); else FAIL("expected -1500");
}

static void test_pid_with_history() {
    TestFSM f = make_fsm();
    f.err = 500.0f;
    f.errors_size = 2;
    f.errors[0] = 0.0f;
    f.errors[1] = 300.0f;
    TEST(compute_pid_with_history);
    float pid = f.compute_pid();
    float derivative = 500.0f - 300.0f;
    float expected = 0.5f * 500.0f + 1.0f * derivative;
    printf("  pid=%.1f expected=%.1f", pid, expected);
    if (fabsf(pid - expected) < 0.1f) PASS(); else FAIL("expected 450");
}

/* ========================================================================
 *  update() integration tests
 * ======================================================================== */

static void test_update_normal_sets_motors() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    TEST(update_normal_sets_motors);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    // err=-1000, derivative=-1000-0=-1000, pid=0.5*(-1000)+1.0*(-1000)=-1500
    // left=100-(-1500)=1600, right=100+(-1500)=-1400
    if (last_left == 1600 && last_right == -1400) PASS(); else FAIL("expected left=1600, right=-1400");
}

static void test_update_all_line_holds_velocity() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // First update in NORMAL to set some velocity
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    f.update();
    // Now switch to ALL_LINE
    set_sensors(f, (int[]){1, 1, 1, 1, 1, 1, 1, 1});
    TEST(update_all_line_holds_velocity);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    // ALL_LINE should preserve the previous left/right_velocity values (1600, -1400)
    if (last_left == 1600 && last_right == -1400) PASS(); else FAIL("expected velocities held");
}

static void test_update_two_lines_holds_velocity() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // Set velocity via NORMAL
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    f.update();
    // Switch to TWO_LINES
    set_sensors(f, (int[]){1, 1, 0, 0, 0, 1, 1, 0});
    TEST(update_two_lines_holds_velocity);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 1600 && last_right == -1400) PASS(); else FAIL("expected velocities held");
}

static void test_update_too_wide_holds_velocity() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // Set velocity via NORMAL
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    f.update();
    // Switch to TOO_WIDE
    set_sensors(f, (int[]){0, 1, 1, 1, 1, 1, 0, 0});
    TEST(update_too_wide_holds_velocity);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    if (last_left == 1600 && last_right == -1400) PASS(); else FAIL("expected velocities held");
}

/* ========================================================================
 *  History tests
 * ======================================================================== */

static void test_history_records_states() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    TEST(history_records_states);
    f.update(); // pushes INIT, state becomes NORMAL
    f.update(); // pushes NORMAL, state stays NORMAL
    if (f.states_len == 2 && f.states[0] == State::INIT && f.states[1] == State::NORMAL) PASS();
    else FAIL("expected [INIT, NORMAL]");
}

static void test_history_records_errors() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    TEST(history_records_errors);
    f.update(); // computes and pushes -1000
    f.update(); // computes and pushes -1000 again
    if (f.errors_size == 2 && fabsf(f.errors[0] - (-1000.0f)) < 0.1f && fabsf(f.errors[1] - (-1000.0f)) < 0.1f) PASS();
    else FAIL("expected [-1000.0, -1000.0]");
}

static void test_history_skips_errors_for_no_line() {
    TestFSM f = make_fsm();
    TEST(history_skips_errors_for_no_line);
    set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
    f.update();
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    f.update();
    if (f.errors_size == 1 && fabsf(f.errors[0] - (-1000.0f)) < 0.1f) PASS();
    else FAIL("expected only the valid-state error");
}

static void test_history_rollover() {
    TestFSM f = make_fsm();
    TEST(history_rollover);
    for (int i = 0; i < HISTORY_LEN + 3; i++) {
        set_sensors(f, (int[]){0, 0, 1, 1, 0, 0, 0, 0});
        f.update();
    }
    if (f.states_len == HISTORY_LEN && f.errors_size == HISTORY_LEN) PASS();
    else FAIL("expected history capped at HISTORY_LEN");
}

/* ========================================================================
 *  NO_LINE edge-case tests
 * ======================================================================== */

static void test_no_line_with_error_history_only() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    // Seed a non-zero error directly (no valid state in history)
    f.errors_size = 1;
    f.errors[0] = -500.0f;
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_with_negative_error_history);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    // search_err=-500 < 0 => left=base, right=base*0.5
    if (last_left == 100 && last_right == 50) PASS(); else FAIL("expected left=100, right=50");
}

static void test_no_line_with_positive_error_history() {
    TestFSM f = make_fsm();
    last_left = 0;
    last_right = 0;
    f.errors_size = 1;
    f.errors[0] = 500.0f;
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 0, 0, 0});
    TEST(no_line_with_positive_error_history);
    f.update();
    printf("  left=%d right=%d", last_left, last_right);
    // search_err=500 > 0 => left=base*0.5, right=base
    if (last_left == 50 && last_right == 100) PASS(); else FAIL("expected left=50, right=100");
}

/* ========================================================================
 *  match_line() edge-case tests
 * ======================================================================== */

static void test_match_two_lines_trailing_segment() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){1, 0, 0, 0, 0, 0, 1, 1});
    TEST(match_line_two_lines_trailing_segment);
    State s = f.match_line();
    if (s == State::TWO_LINES) PASS(); else FAIL("expected TWO_LINES");
}

static void test_match_single_trailing_segment_is_normal() {
    TestFSM f = make_fsm();
    set_sensors(f, (int[]){0, 0, 0, 0, 0, 1, 1, 1});
    TEST(match_line_single_trailing_segment_normal);
    State s = f.match_line();
    if (s == State::NORMAL) PASS(); else FAIL("expected NORMAL");
}

/* ========================================================================
 *  Main
 * ======================================================================== */

int main() {
    printf("\n=== Constructor Tests ===\n");
    test_constructor_initial_state();
    test_constructor_kp();
    test_constructor_kd();
    test_constructor_err_zero();
    test_constructor_center();

    printf("\n=== compute_error() Tests ===\n");
    test_error_centered_line();
    test_error_shifted_left();
    test_error_shifted_right();
    test_error_single_sensor();
    test_error_all_zero_divbyzero();
    test_error_wide_left();
    test_error_wide_right();

    printf("\n=== NO_LINE action Tests ===\n");
    test_no_line_default_pivot();
    test_no_line_after_shifted_left();
    test_no_line_after_shifted_right();
    test_no_line_after_wide_l();
    test_no_line_after_wide_r();

    printf("\n=== compute_pid() Tests ===\n");
    test_pid_zero_error();
    test_pid_positive_error();
    test_pid_negative_error();
    test_pid_with_history();

    printf("\n=== update() Integration Tests ===\n");
    test_update_normal_sets_motors();
    test_update_all_line_holds_velocity();
    test_update_two_lines_holds_velocity();
    test_update_too_wide_holds_velocity();

    printf("\n=== History Tests ===\n");
    test_history_records_states();
    test_history_records_errors();
    test_history_skips_errors_for_no_line();
    test_history_rollover();

    printf("\n=== NO_LINE Edge-case Tests ===\n");
    test_no_line_with_error_history_only();
    test_no_line_with_positive_error_history();

    printf("\n=== match_line() Tests ===\n");
    test_match_no_line();
    test_match_all_line();
    test_match_normal_center();
    test_match_normal_single();
    test_match_wide_left();
    test_match_wide_right();
    test_match_two_lines();
    test_match_too_wide_middle();
    test_match_normal_at_left_edge();
    test_match_normal_at_right_edge();
    test_match_wide_left_exact_boundary();
    test_match_normal_max_width();
    test_match_two_lines_trailing_segment();
    test_match_single_trailing_segment_is_normal();

    printf("\n=== Results: %d/%d passed, %d failed ===\n\n",
           tests_passed, tests_run, tests_failed);
    return tests_failed > 0 ? 1 : 0;
}
