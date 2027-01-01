#ifndef TESTS_HPP
#define TESTS_HPP

// Konsolentests fuer Model und Optimizer (Energien, Kandidaten, Integritaet, MBB-Balken)
void test_energies();
void test_candidates();
void test_integrity();
void test_mbb_optimization();

// Fuehrt alle Tests nacheinander aus
void run_all_tests();

#endif // TESTS_HPP
