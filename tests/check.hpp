#pragma once

#include <cmath>
#include <cstdlib>
#include <iostream>

#define CHECK(condition)                                                                  \
    do {                                                                                  \
        if (!(condition)) {                                                               \
            std::cerr << "CHECK failed at " << __FILE__ << ":" << __LINE__ << ": "        \
                      << #condition << "\n";                                              \
            std::exit(1);                                                                 \
        }                                                                                 \
    } while (false)

#define CHECK_NEAR(actual, expected, epsilon)                                             \
    do {                                                                                  \
        const double check_actual_ = static_cast<double>(actual);                         \
        const double check_expected_ = static_cast<double>(expected);                     \
        const double check_epsilon_ = static_cast<double>(epsilon);                       \
        if (!(std::fabs(check_actual_ - check_expected_) <= check_epsilon_)) {            \
            std::cerr << "CHECK_NEAR failed at " << __FILE__ << ":" << __LINE__           \
                      << ": " << #actual << " = " << check_actual_                         \
                      << ", expected " << check_expected_ << " +/- " << check_epsilon_     \
                      << "\n";                                                            \
            std::exit(1);                                                                 \
        }                                                                                 \
    } while (false)
