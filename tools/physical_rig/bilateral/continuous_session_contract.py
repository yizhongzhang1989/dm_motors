"""Finite five-minute negative loaded-dwell protocol. No hardware I/O.

This is a prospective protocol, not an admission or a duration override for
the existing 26-second runtime. The original source clock continues throughout
the added dwell; neither watchdogs nor leases may be renewed at phase edges.
"""
import math

VERSION = 'negative_loaded_dwell300_v1'
SOURCE_SECONDS = 300.
ADDED_HOLD_SECONDS = 274.
RATE_HZ = 500
KNOTS = 150001
GAIN_RELEASE_START = 289.
WITHDRAW_START = 289.5
FREE_WINDOW = (295., 299.5)
RELEASE_WINDOW = (299.55, 299.9)
INITIAL_HOLD_WINDOW = (12., 15.)
FINAL_HOLD_WINDOW = (286., 289.)
EXTENDED_HOLD_WINDOW = (12., 289.)


def canonical_index(index):
    """Integer waveform mapping; the actual protocol clock is never remapped."""
    if type(index) is not int or not 0 <= index < KNOTS:
        raise ValueError('Exact 500 Hz index in the finite 300-second plan required')
    if index < 7500:
        return index
    if index < 144500:
        return 7499
    return index - 137000


def runtime_durations():
    # Same preparation/tail margins as the qualified 26s protocol; only the
    # continuous active source interval grows. Each consumer needs exact pins.
    return dict(C_DURATION=300., ACTIVE=306., ACTIVE_MAX=306.,
                STOP_DEADLINE=309., TOTAL_MAX=314., PROCESS_MAX=320.,
                RECORDER_DURATION=334., RECORDER_FINISH_RESERVE=7.,
                WARMUP=6., PARENT_READY=8., POST_READY=3., ZERO_HOLD=.1,
                RELEASE=5., OFF_TAIL=2., NEUTRAL_FIRST_MAX=300.090,
                C_FD_MAX=300.190)


def validate_budget(*, broker, driver, observer):
    """Check actual selected budgets; this function never changes them."""
    if any(type(x) not in (int, float) or not math.isfinite(x)
           for x in (broker, driver, observer)):
        raise ValueError('Finite actual runtime budgets required')
    d=runtime_durations()
    if d['C_DURATION']+.190+d['RELEASE'] > d['ACTIVE_MAX']:
        raise ValueError('Complete release must fit active interval')
    if not d['ACTIVE_MAX'] <= d['STOP_DEADLINE'] or d['STOP_DEADLINE']+d['OFF_TAIL'] > d['TOTAL_MAX']:
        raise ValueError('STOP and full disabled tail must fit')
    if min(broker,driver) < d['TOTAL_MAX'] or observer < d['PROCESS_MAX']:
        raise ValueError('Actual broker/driver/observer budget is too short')
    if d['PROCESS_MAX']+d['RECORDER_FINISH_RESERVE'] > d['RECORDER_DURATION']:
        raise ValueError('Recorder must cover closure')
    return dict(passed=True, durations=d, broker=broker, driver=driver,
                observer=observer, hardware_admission=False)


def cpp_header():
    return '''#pragma once
#include <cstddef>
#include <cstdint>
namespace negative_session {
inline constexpr double duration=300.;
inline constexpr double gain_release=289.;
inline constexpr double withdrawal=289.5;
inline constexpr double release_begin=299.55;
inline constexpr double release_end=299.9;
inline constexpr std::size_t knots=150001;
inline constexpr std::size_t withdrawal_index=144750;
inline constexpr uint64_t duration_ns=300000000000ULL;
inline constexpr const char* protocol="negative_loaded_dwell300_v1";
}
'''
