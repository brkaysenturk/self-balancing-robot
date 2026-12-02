#ifndef BENCH_TESTS_H
#define BENCH_TESTS_H

void printPPRCalculator();
void runStaticIMUNoiseTest();
void runVibrationIMUNoiseTest();
void runDeadbandTest();
void runTwoPointSpeedKeTest();
void runBacklashTest(bool is_left);
void runStepResponseTest();
void printConsolidatedReport();

#endif // BENCH_TESTS_H
