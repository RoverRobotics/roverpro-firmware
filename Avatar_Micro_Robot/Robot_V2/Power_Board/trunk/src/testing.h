void motor_stress_test(void);
void test_function(void) __attribute__((far));   // 20009: called with CALL (linked near the top, RCALL range; build.sh)
