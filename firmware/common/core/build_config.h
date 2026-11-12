// Build switches shared by both nodes.

#ifndef BUILD_CONFIG_H
#define BUILD_CONFIG_H

// Set with -D by the build configuration, not here:
//   COMM_TEST  (TestComm):   each node runs operations_config_comm_test.c; flash both nodes with it
//   TIMER_TEST (TestTimers): each node runs operations_config_timer_test.c
#if defined(COMM_TEST) || defined(TIMER_TEST)
#define TEST_BUILD                          // a test replaces the real operations
#endif

#endif
