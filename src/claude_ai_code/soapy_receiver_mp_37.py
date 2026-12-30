# SPDX-License-Identifier: GPL-3.0-or-later
#
# Copyright (C) 2026 <Your Name / QtTinySA project>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.
#
# This module was developed collaboratively with Claude, Anthropic's AI assistant
# (https://www.anthropic.com), as a coding aid during development.

"""
soapy_receiver_mp.py

Multiprocessing counterpart to soapy_receiver.py: runs the SoapySDR acquisition loop in a dedicated OS process
instead of a QThreadPool worker, and delivers spectra via a multiprocessing.Queue instead of a Qt signal. This
trades the threading version's shared-memory simplicity for full process isolation -- worthwhile if the FFT/
NumPy work in the acquisition loop is heavy enough to compete with QtTinySA's GUI thread for the GIL, or if you
want a SoapySDR/driver crash to be unable to take down the whole GUI process.

Architecture, and why it looks different from soapy_receiver.py:
    A SoapySDR.Device handle cannot cross a process boundary -- it wraps a live driver/hardware connection, not
    picklable data. So the device can only ever exist inside the child process; nothing in the parent process
    ever touches it directly. Consequently:
      - There is no Qt dependency here at all. SoapyReceiverProcess (the parent-side class you construct) is a
        plain Python object; it doesn't need to live on a particular thread or run inside a Qt event loop.
      - Every setting is either applied locally to SoapyReceiverProcess's own attributes (used the next time
        start() creates a fresh child process) or, if the receiver is already running, sent as a command into a
        multiprocessing.Queue for the worker to apply against its own local device handle -- mirroring exactly
        which settings soapy_receiver.py allows live vs. requires stop()/wait()/start() for, just via IPC
        instead of shared attributes.
      - Anything that needs the live device (TX antenna selection, the TSG) can no longer be reached into
        directly the way LimeLoopbackCalibrator does in the threading version -- see set_tx_antenna(),
        enable_tsg(), disable_tsg() below, and lime_loopback_mp.py.
      - Spectra go out on two separate queues, not one: data_queue for normal operation (the one QtTinySA's own
        dedicated draining thread should read), and calibration_queue, used only while a TSG tone is active.
        This is deliberate: if the loopback calibrator also had to read from data_queue, it would be racing
        QtTinySA's own consumer thread for the exact samples it needs, with no way to guarantee it wins. A
        separate channel avoids that.

What arrives on data_queue: one item per averaging window (set_average_window_ms(), default 50 ms),
(freqs, power, timestamp, port_in_use). freqs (int64, Hz) and power (float32, dB, 0 dB = a full-scale tone) are both
output_size = 1024 points long in every mode, so arrays sized once from output_size always fit. Captures are averaged
in linear power, counting only captures that really happened; a segment with none in a window leaves NaN there, which
np.fmax/np.fmin max/min hold and np.nanmean averages skip. Wide spectra are squeezed to 1024 points by peak detection,
so a narrow carrier keeps its true height and place. The 1024 points cover the span (or sweep range) asked for,
rounded up to a multiple of 1024 bins, not the whole sample-rate band. A narrow RBW needs a long window of data
(about 1.5/RBW seconds), so in single-capture mode successive spectra overlap (set_overlap()) and the display
still updates several times a second.

Requires:
    pip install numpy
    pip install pyfftw      (optional: about 4-5x faster than numpy's FFT here; numpy is used if it is absent)
    spectrum_helpers.py     (alongside this file: the FFT engine and the graph resampler, kept free of Qt)
    SoapySDR Python bindings (build/install from
    https://github.com/pothosware/SoapySDR/wiki/PythonSupport)

Portability note: multiprocessing's default start method matters here. Windows and macOS have always defaulted
to "spawn"; Linux defaulted to "fork" through Python 3.13, but as of Python 3.14 it defaults to "forkserver"
(see https://docs.python.org/3/library/multiprocessing.html#contexts-and-start-methods) -- a deliberate change
away from fork, since forking an already multi-threaded process (which a running Qt application with QThreadPool
workers typically is) is fragile. Both "spawn" and "forkserver" reconstruct the child process by re-importing
your top-level script rather than cloning memory, so the code that constructs a SoapyReceiverProcess and calls
start() must sit behind `if __name__ == "__main__":` in your top-level script -- otherwise that script's own
top-level code (e.g. launching the Qt application) runs again inside the child, which for a GUI app means a
second window opening. This is a standard multiprocessing constraint, not specific to this module, but it's easy
to miss if you developed against an older Python where Linux's default ("fork") didn't require it.

Release history
---------------
A "release" is each time a version of this code was handed over. They were not numbered at the time: the numbers
below were counted afterwards from the development transcript (23 handovers up to 2026-10-04, 10 more up to 33), so
treat them as a count, not a promise about size. The first 14 handovers were the threading variant
(soapy_receiver.py); this multiprocessing file began at release 15. __version__ is simply the latest number.

   1-14  Threading variant, 2026-09-18 .. 2026-09-24: receiver, TSG and loopback calibration, Kaiser-window and
         ENBW-aware FFT sizing, DC removal, IQ balance, LimeSDR GFIR/oversampling/calibration, live retuning,
         amplitude calibration.
  15-23  This multiprocessing file, 2026-09-24 .. 2026-10-04: device in a child process, live commands, shutdown(),
         set_dc_offset_removal(mode), set_rx_gain/set_tx_gain, TSG commands, multi-segment sweeps.
  24-33  2026-11-16 .. 2026-11-28:
     24  docstring audit.
     25  sweep segmentation compares the fewest-segments plan with one preset tier finer.
     26  set_auto_couple (span = RBW x ratio).
     27  generic presets, set_max_fft_size, 1,048,576 default cap, readback of the applied sample rate.
     28  DISABLE_GFIR_LPF used to switch the Lime GFIR off.
     29  LO retune retries for the LMS7002M "cannot deliver frequency" fault.
     30  is_running.
     31  per-stage gain (stage= on set_rx_gain/set_tx_gain, query_gain_stages()), GFIR/oversampling order and GFIR
         clamp, a crashed worker reported to the parent.
     32  set_rbw narrows the span or re-plans a sweep instead of failing; wait() no longer stalls for 5 s.
     33  set_auto_couple on/off with the new rule (ratio mode removed); single-segment composite length fixed.
  34     The span/RBW/FFT layout is one pure function of its inputs (plan_layout), so call order cannot matter and
         five order-dependent setters became one; the sample-rate readback is now a hard check instead of a silent
         adjustment; simpler LO retune (a dead frequency stays dead for the run); query_sample_rate_range removed;
         the ENBW constant is cached; version numbering added.
  35     2026-12-21. Faster, quieter spectra, built on the pyfftw / averaging / 1024-point ideas in the user's own
         edit of release 34. pyfftw FFT (numpy if absent) and the graph resampler live in a Qt-free
         spectrum_helpers.py. Captures are averaged in linear power over a window set by set_average_window_ms(),
         counting only captures that happened. Every spectrum sent is output_size = 1024 points in all modes
         (segments mode = the whole sweep, uncropped), squeezed by exact peak detection. MIN_FFT_SIZE is 1024 and
         sweeps are laid out on whole bins, so every length is a multiple of 1024: composites are tiled exactly and
         no interpolating resampler is needed. A segment with no capture leaves a gap (NaN) instead of dropping
         the sweep. The dB floor is now -300 dB.
  36     2026-12-21. The output covers the span asked for, not the whole sample-rate band: a single capture, or a sweep
         that fits in one segment, is cropped to the span (rounded up to a multiple of 1024 bins, centred) before it is
         squeezed to 1024 points. Release 35 squeezed the whole band: at 240 kSps a 58.4 kHz span got only 250 of the
         1024 points. New property output_frequency_range_hz. Release 35 was also stamped with the wrong date.
  37     2026-12-22. A faster "real-time" display at narrow RBW. FFT lengths come from a ladder of multiples of 1024
         that FFTW computes well (2, 3, 5 and 7 smooth), so a capture is never up to twice as long as the RBW needs:
         5 Hz at 240 kSps needs 73,728 points (307 ms) where 131,072 (546 ms) was used. Single-capture spectra now
         overlap (set_overlap(), automatic by default: a new spectrum about every 50 ms, at most 75% overlap), as in
         a real-time analyser. A sweep that fits one segment runs as a single capture instead of retuning the LO
         before every capture.
"""

RELEASE = 37
RELEASE_DATE = "2026-12-22"
__version__ = str(RELEASE)

import bisect
import functools
import logging
import math
import multiprocessing
import queue
import time
from dataclasses import dataclass, field, replace
from typing import Any

import numpy as np

try:  # normal case: this file sits in a package (QtTinySA's `modules`) next to spectrum_helpers.py
    from .spectrum_helpers import FFT_BACKEND, GRAPH_POINTS, FftEngine, resample_to_graph
except ImportError:  # run as a plain module, e.g. from a test directory
    from spectrum_helpers import FFT_BACKEND, GRAPH_POINTS, FftEngine, resample_to_graph

try:
    import SoapySDR
    from SoapySDR import SOAPY_SDR_RX, SOAPY_SDR_TX, SOAPY_SDR_CF32
except ImportError as exc:  # pragma: no cover
    raise ImportError(
        "SoapySDR Python bindings not found. Install SoapySDR with Python "
        "support: https://github.com/pothosware/SoapySDR/wiki/PythonSupport"
    ) from exc

logger = logging.getLogger(__name__)


# ----------------------------------------------------------------------------------------------------------------
# Preset sample rates, FFT/window sizing, and other constants.
# ----------------------------------------------------------------------------------------------------------------
# DEFAULT_PRESET_SAMPLE_RATES is a generic, device-agnostic STARTING POINT, used for every pre-start()
# computation (set_span/set_sweep/set_rbw, and therefore fft_size/composite_size/segment_span_hz) before any
# device has actually been opened. It is NOT guaranteed to match what any specific device can really do --
# earlier versions of this module derived it from a 30.72 MHz base clock tied to LimeSDR/LTE conventions, which
# RTL-SDR (max ~3.2 MSps, with an unstable gap below ~900 kSps) and HackRF (2-20 MSps spec'd range) mostly can't
# achieve at all. These values instead span a broad range that's at least plausible across common SoapySDR
# devices (not perfectly ideal for any one of them), deliberately overlapping HackRF's and RTL-SDR's practical
# ranges as well as sitting well within LimeSDR's.
#
# The presets are a promise about what your device can do, and keeping it is up to you: give the list for your
# hardware with set_preset_sample_rates(). The worker checks that the device really applied the rate it was asked for
# and stops with a clear error if not (see _ReceiverWorker._check_rate_applied()), rather than quietly streaming
# something other than what was planned.
DEFAULT_PRESET_SAMPLE_RATES: tuple[float, ...] = (
    20_000_000.0, 10_000_000.0, 5_000_000.0, 2_500_000.0, 2_048_000.0, 1_024_000.0, 500_000.0, 250_000.0,
)

# Ceiling on the FFT size calculate_fft_size() will compute. 65536 was measured at ~4 ms per FFT on an ordinary
# CPU -- needlessly conservative for "powerful hardware" means today, and it caps achievable RBW to a few
# hundred Hz even at LimeSDR's full 61.44 MSps rate. 1,048,576 (2^20) was measured at ~52 ms per FFT -- still a
# small fraction of a second, and this runs in its own OS process rather than competing with a GUI thread.
# Override via set_max_fft_size() if your hardware needs a tighter or looser budget.
MAX_FFT_SIZE = 1_048_576
# The smallest FFT used: the width of the graph (GRAPH_POINTS). A spectrum then never has to be stretched to fill the
# graph -- interpolating 512 points up to 1024 measured a tone 0.5 dB low and 747 Hz out. The price: when the span is
# under roughly 550-670 times the RBW (it depends on the Kaiser beta) the RBW shown is finer than the one asked for.
MIN_FFT_SIZE = GRAPH_POINTS

# How long the worker averages spectra before sending one, in milliseconds. 0 sends every capture. See
# SoapyReceiverProcess.set_average_window_ms().
DEFAULT_AVERAGE_WINDOW_MS = 50.0

DEFAULT_KAISER_BETA = 10.5

# Appended to the ValueError raised for an unachievable RBW while auto-couple is off.
_AUTO_COUPLE_HINT = "Enable set_auto_couple(True) to have the span reduced automatically instead."

LIME_VALID_OVERSAMPLING_RATIOS: tuple[int, ...] = (0, 1, 2, 4, 8, 16, 32)
LIME_CALIBRATE_BANDWIDTH_RANGE_HZ: tuple[float, float] = (2.5e6, 1.2e8)

# DC offset removal modes: "hardware" uses the device's own correction (where supported); "software" subtracts
# the measured mean IQ offset from every captured block; "both" does both (hardware handles gross/analog offset
# before the ADC, software mops up whatever residual or drift remains); "none" disables removal entirely.
DC_OFFSET_MODES: tuple[str, ...] = ("software", "hardware", "both", "none")

# How often (seconds) the worker checks command_queue and stop_event when there is otherwise no data to
# capture (e.g. waiting on a device that failed to open). While streaming, commands are checked once per
# acquisition block, which is typically much faster than this.
IDLE_POLL_INTERVAL_S = 0.05


@dataclass
class SoapyDeviceInfo:
    """Convenience wrapper around a SoapySDR enumeration result."""
    driver: str
    label: str
    args: dict[str, str] = field(default_factory=dict)


class ReceiverBusyError(RuntimeError):
    """Raised when a setting is changed, or start() is called, while the worker process is active."""


# ----------------------------------------------------------------------------------------------------------------
# Pure helper functions, usable from both the parent process (for up-front validation, e.g. set_rbw() raising
# before a child is ever spawned) and the worker process (for actually applying settings).
# ----------------------------------------------------------------------------------------------------------------
def is_lime_driver(driver: str | None) -> bool:
    """True for a LimeSDR variant (classic LimeSuite's 'lime' or LimeSuiteNG's 'limesuiteng')."""
    return bool(driver) and "lime" in driver.lower()


@functools.lru_cache(maxsize=64)
def kaiser_enbw_factor(beta: float, reference_size: int = 8192) -> float:
    """
    (Cached: it builds an 8192-point window, and planning asks for it once per preset on every change.)

    Equivalent noise bandwidth (ENBW), in bins, of a numpy Kaiser window with the given beta -- how much wider
    a window's main lobe is than an ideal rectangular one of the same length, as a multiplying factor. Used by
    calculate_fft_size() to compensate for that broadening, since the achievable RBW is wider than a raw
    sample_rate/fft_size bin spacing would suggest once a window is applied.
    """
    w = np.kaiser(reference_size, beta)
    return float(reference_size * np.sum(w ** 2) / (np.sum(w) ** 2))


def _seven_smooth(limit: int) -> list[int]:
    """The integers up to `limit` with no prime factor above 7: 1, 2, 3 ... 9, 10, 12, 14, 15, 16, 18 ..."""
    found = []
    for n in range(1, limit + 1):
        rest = n
        for prime in (2, 3, 5, 7):
            while rest % prime == 0:
                rest //= prime
        if rest == 1:
            found.append(n)
    return found


# The FFT sizes used, in units of GRAPH_POINTS. Powers of two alone are 2x apart, so an RBW just past one would need
# an FFT (and so a capture) up to twice as long as necessary; FFTW is just as quick on these 7-smooth lengths, and
# neighbours are never more than 14% apart above 16 x GRAPH_POINTS. Every size is still a multiple of GRAPH_POINTS.
_FFT_LADDER = _seven_smooth(16384)
RBW_TOLERANCE = 0.005  # an achieved RBW up to 0.5% coarser than asked is accepted


def needed_fft_size(
    rbw_hz: float, sample_rate: float, beta: float = DEFAULT_KAISER_BETA, min_fft_size: int = MIN_FFT_SIZE
) -> int:
    """
    The FFT length needed to achieve rbw_hz at sample_rate with a Kaiser window of this beta (see
    kaiser_enbw_factor()), with no upper limit applied: the smallest multiple of GRAPH_POINTS, from the ladder of
    lengths FFTW computes well (_FFT_LADDER), that is long enough -- to within RBW_TOLERANCE, because a RBW that is a
    fraction of a percent coarser than asked is worth less than a step up the ladder. This is the one place that
    relationship is written down; everything else -- the cap check, which presets are usable, the layout -- is
    derived from it.
    """
    ideal = (sample_rate / rbw_hz) * kaiser_enbw_factor(beta)
    wanted = max(min_fft_size, math.ceil(ideal * (1.0 - RBW_TOLERANCE)))
    units = bisect.bisect_left(_FFT_LADDER, -(-wanted // GRAPH_POINTS))
    return _FFT_LADDER[units] * GRAPH_POINTS if units < len(_FFT_LADDER) else 1 << (wanted - 1).bit_length()


def largest_fft_within(max_fft_size: int) -> int:
    """The longest FFT of the ladder not exceeding max_fft_size (the cap itself if even the shortest is too long)."""
    units = bisect.bisect_right(_FFT_LADDER, max_fft_size // GRAPH_POINTS) - 1
    return _FFT_LADDER[units] * GRAPH_POINTS if units >= 0 else max_fft_size


def calculate_fft_size(
    rbw_hz: float,
    sample_rate: float,
    beta: float = DEFAULT_KAISER_BETA,
    max_fft_size: int = MAX_FFT_SIZE,
    min_fft_size: int = MIN_FFT_SIZE,
) -> int:
    """
    needed_fft_size(), but raising ValueError -- naming the finest achievable RBW instead -- if the FFT needed
    would exceed max_fft_size.
    """
    if rbw_hz <= 0:
        raise ValueError("rbw_hz must be > 0")
    if sample_rate <= 0:
        raise ValueError("sample_rate must be > 0")

    fft_size = needed_fft_size(rbw_hz, sample_rate, beta, min_fft_size)
    if fft_size > max_fft_size:
        achievable_rbw = (sample_rate / largest_fft_within(max_fft_size)) * kaiser_enbw_factor(beta)
        raise ValueError(
            f"Requested RBW {rbw_hz:.1f} Hz is not achievable at a {sample_rate:.0f} Hz sample rate (span) "
            f"with Kaiser beta {beta:.2f} and a max FFT size of {max_fft_size}. The finest achievable RBW at "
            f"this span is approximately {achievable_rbw:.1f} Hz -- increase the RBW, reduce the span, or "
            f"lower the Kaiser beta."
        )
    return fft_size


def make_window(size: int, beta: float) -> np.ndarray:
    """
    Build a coherent-gain-normalized numpy Kaiser window: the raw window divided by its own mean, so a
    full-scale sinusoid reports the same peak power regardless of beta -- changing beta trades off main-lobe
    width against sidelobe suppression without shifting the reported signal level.
    """
    win = np.kaiser(size, beta)
    coherent_gain = win.mean()
    if coherent_gain <= 0:
        coherent_gain = 1.0
    return (win / coherent_gain).astype(np.float32)


def choose_sample_rate_for_span(span_hz: float, preset_sample_rates) -> float:
    """Smallest preset sample rate that is >= span_hz. Raises ValueError if span_hz exceeds every preset.
    Shared by set_span() (single-capture mode) and set_sweep() (per-segment width), so both pick rates the
    same way."""
    if span_hz <= 0:
        raise ValueError("span_hz must be > 0")
    presets = sorted(preset_sample_rates)
    chosen = next((rate for rate in presets if rate >= span_hz), None)
    if chosen is None:
        raise ValueError(
            f"Requested span {span_hz:.0f} Hz exceeds the largest available sample rate "
            f"({presets[-1]:.0f} Hz); this receiver cannot capture a wider span."
        )
    return chosen


def choose_sweep_segmentation(total_span_hz: float, preset_sample_rates) -> tuple[int, float, float]:
    """
    Pick the number of equal-width segments for total_span_hz, comparing exactly two candidates rather than
    searching the whole space: the baseline (fewest segments that fit, using the largest preset able to cover
    one segment) and one preset tier finer than whatever the baseline actually resolved to. Whichever leaves a
    smaller discrepancy between the requested span and the actual total captured (num_segments * sample_rate)
    is used.

    This intentionally does not search further than one tier down. An earlier version minimized captured
    bandwidth with no limit on segment count, which technically fits tighter but drives segment counts into the
    tens or hundreds for some spans (e.g. 73 segments for a 70 MHz span) purely by using ever-finer presets --
    ignoring that each extra segment costs a real retune-and-settle on actual hardware. Comparing only "the
    baseline" against "one step finer" bounds the segment-count increase to roughly 2x in the worst case, while
    still catching the common case where the baseline fits particularly poorly (e.g. 70 MHz: baseline is 3
    segments at 30.72 MHz each, 92.16 MHz captured, 32% overshoot; one step finer is 5 segments at 15.36 MHz
    each, 76.8 MHz captured, 10% overshoot -- clearly worth the two extra segments).

    Returns (num_segments, segment_span_nominal_hz, sample_rate_hz).
    """
    presets = sorted(preset_sample_rates)
    max_preset = presets[-1]

    baseline_n = max(1, math.ceil(total_span_hz / max_preset))
    baseline_nominal = total_span_hz / baseline_n
    baseline_actual = choose_sample_rate_for_span(baseline_nominal, presets)
    baseline_captured = baseline_n * baseline_actual
    baseline_discrepancy = baseline_captured - total_span_hz

    best = (baseline_n, baseline_nominal, baseline_actual, baseline_discrepancy)

    baseline_index = presets.index(baseline_actual)
    if baseline_index > 0:
        finer_preset = presets[baseline_index - 1]
        finer_n = max(1, math.ceil(total_span_hz / finer_preset))
        finer_nominal = total_span_hz / finer_n
        finer_actual = choose_sample_rate_for_span(finer_nominal, presets)
        finer_captured = finer_n * finer_actual
        finer_discrepancy = finer_captured - total_span_hz

        if finer_discrepancy < baseline_discrepancy - 1e-6:  # meaningfully better, not just float noise
            best = (finer_n, finer_nominal, finer_actual, finer_discrepancy)

    num_segments, segment_span_nominal, sample_rate, _ = best
    return num_segments, segment_span_nominal, sample_rate


@dataclass(frozen=True)
class PlanInputs:
    """Everything the span/RBW/FFT layout depends on. Frozen: a change is a new object, never an edit."""

    presets: tuple[float, ...]                   # usable sample rates, ascending
    rbw: float = 10_000.0
    beta: float = DEFAULT_KAISER_BETA
    max_fft_size: int = MAX_FFT_SIZE
    auto_couple: bool = True
    span: float | None = None                    # single capture: the span wanted (None = the widest preset)
    sweep: tuple[float, float] | None = None     # (start_hz, stop_hz); when set, a sweep replaces the single capture
    output_mode: str = "segments"


@dataclass(frozen=True)
class Layout:
    """What the plan comes to. `unconstrained` is what it would have been with no RBW limit, for reporting."""

    sample_rate: float
    fft_size: int
    num_segments: int
    coverage_bins: int                           # bins the whole sweep covers; always a multiple of GRAPH_POINTS
    unconstrained: tuple[int, float]             # (num_segments, sample_rate)


def plan_layout(i: PlanInputs) -> Layout:
    """
    The whole span/RBW/FFT policy, in one place. A pure function: the same inputs always give the same layout, so
    the order the settings were made in cannot matter.

    A sample rate is usable if the FFT needed for the RBW at that rate fits max_fft_size. With auto_couple on,
    only usable rates are considered, so an RBW the requested span can't have costs as little as possible, the way a
    real analyzer behaves:
      - single capture: the widest usable rate no wider than the span asked for (the span is reduced);
      - sweep: the span is kept, and choose_sweep_segmentation() is run over the usable rates only (narrower,
        more numerous segments -- a slower sweep, not a narrower one).
    With auto_couple off every rate is considered, so an RBW that can't be had raises ValueError instead. A span
    that was never asked for (a fresh receiver) is not a request: it simply becomes the widest rate that fits.
    ValueError also means that not even the smallest rate is fine enough (its message names the finest RBW there).

    The layout also fixes how many bins the output covers (coverage_bins): the span or sweep range asked for, rounded up
    to a multiple of GRAPH_POINTS and, for one segment, never more than its own band. With segments on whole-bin
    offsets (segment_offsets()), that makes a composite exactly tiled, and every length the receiver produces --
    FFT, composite, segments -- a multiple of GRAPH_POINTS, so resampling to the graph needs no interpolation.
    """
    fits = lambda rate: needed_fft_size(i.rbw, rate, i.beta) <= i.max_fft_size
    fitting = [r for r in i.presets if fits(r)]
    pool = fitting if i.auto_couple else list(i.presets)
    if i.sweep is not None:
        total = i.sweep[1] - i.sweep[0]
        wanted = choose_sweep_segmentation(total, i.presets)
        n, _, rate = choose_sweep_segmentation(total, pool) if pool else (1, 0.0, None)
        unconstrained = (wanted[0], wanted[2])
    elif i.span is None:  # no span asked for, so nothing to fall short of: the widest rate that fits, strict or not
        rate = max(fitting, default=None)
        n, unconstrained = 1, (1, rate)
    else:
        wanted_rate = choose_sample_rate_for_span(i.span, i.presets)
        rate = max((r for r in pool if r <= wanted_rate), default=None)
        n, unconstrained = 1, (1, wanted_rate)
    try:  # the single place a refusal is raised; with rate None nothing fits, and the smallest rate says why
        fft_size = calculate_fft_size(
            i.rbw, rate if rate is not None else min(i.presets), i.beta, max_fft_size=i.max_fft_size
        )
    except ValueError as exc:
        hint = "" if i.auto_couple or rate is None else f" {_AUTO_COUPLE_HINT}"  # only when auto-couple would help
        raise ValueError(f"{exc}{hint}") from exc
    return Layout(rate, fft_size, n, _coverage_bins(i, n, rate, fft_size), unconstrained)


def describe_layout(i: PlanInputs, layout: Layout) -> str | None:
    """A sentence on how the layout departs from what was asked for, or None when it is exactly what was asked."""
    if (layout.num_segments, layout.sample_rate) == layout.unconstrained:
        return None
    if i.sweep is None:
        return (
            f"Auto-couple: RBW {i.rbw:g} Hz is not achievable at the requested span "
            f"({layout.unconstrained[1]:.0f} Hz); span set to {layout.sample_rate:.0f} Hz, the widest at which it is"
        )
    return (
        f"Auto-couple: sweep re-planned for RBW {i.rbw:g} Hz: {layout.num_segments} segment(s) of "
        f"{layout.sample_rate:.0f} Hz (unconstrained plan: {layout.unconstrained[0]} of "
        f"{layout.unconstrained[1]:.0f} Hz)"
    )


def _coverage_bins(i: PlanInputs, num_segments: int, sample_rate: float, fft_size: int) -> int:
    """
    How many bins the output covers before it is squeezed to GRAPH_POINTS: the span (or sweep range) asked for, rounded
    UP to a multiple of GRAPH_POINTS, which is at most 1,023 bins of extra coverage in total (not per segment). One
    segment never covers more than its own fft_size, so a span narrower than the sample rate is cropped to it and the
    graph shows the span, not the whole sample-rate band; with no span asked for it is the whole band. Several segments
    cover the whole range, and at least one segment's worth. Being a multiple of GRAPH_POINTS keeps every length the
    receiver produces a multiple of it, so the graph resampling needs no interpolation anywhere.
    """
    if i.sweep is not None:
        wanted_hz = i.sweep[1] - i.sweep[0]
    elif i.span is not None:
        wanted_hz = i.span
    else:
        return fft_size  # no span asked for: the whole band
    needed = math.ceil(wanted_hz * fft_size / sample_rate - 1e-9)  # bins the span or range occupies
    covered = -(-needed // GRAPH_POINTS) * GRAPH_POINTS
    return min(fft_size, covered) if num_segments == 1 else max(fft_size, covered)


def segment_offsets(num_segments: int, fft_size: int, coverage_bins: int) -> list[int]:
    """
    Where each segment's first bin sits within the output window: evenly spread, on whole bins, the first at 0 and the
    last ending exactly at coverage_bins. Because every offset is a whole number of bins, neighbouring segments' bins
    line up exactly, and the stitched sweep has one uniform frequency axis. A lone segment sits centred in the window,
    so its offset is negative when the window is narrower than the segment (a span cropped from the band).
    """
    if num_segments == 1:
        return [(coverage_bins - fft_size) // 2]
    reach = coverage_bins - fft_size
    return [(k * reach + (num_segments - 1) // 2) // (num_segments - 1) for k in range(num_segments)]


def composite_slice(index: int, offsets: list[int], fft_size: int, coverage_bins: int) -> tuple[int, int]:
    """
    The (lo, hi) bins of segment `index` that the output keeps. Where two neighbours overlap, one keeps the first half
    of the overlap and the other the second, so every bin of the sweep is kept exactly once. Whatever falls outside the
    output window [0, coverage_bins) is dropped: that is how a lone segment is cropped to the span asked for.
    """
    lo, hi = 0, fft_size
    if index > 0:
        overlap = fft_size - (offsets[index] - offsets[index - 1])
        lo = overlap - overlap // 2
    if index < len(offsets) - 1:
        overlap = fft_size - (offsets[index + 1] - offsets[index])
        hi = fft_size - overlap // 2
    return max(lo, -offsets[index]), min(hi, coverage_bins - offsets[index])


def sweep_left_edge_hz(start_hz: float, stop_hz: float, layout: Layout) -> float:
    """Frequency of the first bin of the whole sweep: the extra coverage is split evenly either side of the range."""
    bin_hz = layout.sample_rate / layout.fft_size
    return start_hz - (layout.coverage_bins * bin_hz - (stop_hz - start_hz)) / 2


def sweep_segment_centers_hz(start_hz: float, stop_hz: float, layout: Layout) -> list[float]:
    """The centre frequency each segment is tuned to."""
    bin_hz = layout.sample_rate / layout.fft_size
    left = sweep_left_edge_hz(start_hz, stop_hz, layout)
    offsets = segment_offsets(layout.num_segments, layout.fft_size, layout.coverage_bins)
    return [left + (p + layout.fft_size / 2) * bin_hz for p in offsets]


class TraceAverager:
    """
    Sums the power spectra |X|^2 captured in an averaging window, one row per segment, and gives their mean. It counts
    only the captures that really happened, so a window with few captures is not biased low, and a segment with none has
    no mean at all (the caller turns that into a gap). Averaging in linear power is what gives the right noise level:
    the mean of dB values reads 2.5 dB too low on noise.
    """

    def __init__(self, num_segments: int, fft_size: int):
        self._sum = np.zeros((num_segments, fft_size), dtype=np.float32)
        self._count = np.zeros(num_segments, dtype=np.int64)

    @property
    def total(self) -> int:
        """Captures added since the last reset, over all segments."""
        return int(self._count.sum())

    def add(self, segment: int, power: np.ndarray) -> None:
        self._sum[segment] += power
        self._count[segment] += 1

    def mean(self, segment: int) -> np.ndarray | None:
        """The mean power of this segment's captures, or None if it had none."""
        count = self._count[segment]
        return self._sum[segment] / count if count else None

    def reset(self) -> None:
        self._sum.fill(0.0)
        self._count.fill(0)


def list_devices() -> list[SoapyDeviceInfo]:
    """Enumerate all SoapySDR devices currently visible on the system. Safe to call without a worker process."""
    results: list[SoapyDeviceInfo] = []
    try:
        for args in SoapySDR.Device.enumerate():
            d = dict(args)
            driver = d.get("driver", "unknown")
            label = d.get("label", driver)
            results.append(SoapyDeviceInfo(driver=driver, label=label, args=d))
    except Exception:
        logger.exception("SoapySDR device enumeration failed")
    return results


def query_gain_stages(
    driver: str, device_args: dict[str, str] | None = None, direction: int = SOAPY_SDR_RX, channel: int = 0
) -> dict[str, tuple[float, float, float]]:
    """
    Open a short-lived connection purely to ask a device which gain stages it has and each one's range, returning
    {stage_name: (minimum_db, maximum_db, step_db)} -- e.g. LimeSDR RX: LNA/TIA/PGA; HackRF RX: LNA (0-40 dB in 8 dB
    steps), AMP (0 or 14 dB), VGA (0-62 dB in 2 dB steps). A step of 0.0 means continuously variable.

    This opens its own short-lived connection to the device, so use it standalone (e.g. once at start-up, to
    populate a UI) and never while a SoapyReceiverProcess for the same device is open or about to open -- two
    connections to one device can contend for the same USB resource. Returns an empty dict if the query fails.
    """
    args = device_args or {"driver": driver}
    device = None
    try:
        device = SoapySDR.Device(args)
        stages: dict[str, tuple[float, float, float]] = {}
        for name in device.listGains(direction, channel):
            r = device.getGainRange(direction, channel, name)
            stages[name] = (r.minimum(), r.maximum(), r.step())
        return stages
    except Exception:
        logger.exception("Failed to query gain stages for driver=%s", driver)
        return {}
    finally:
        del device


def _import_tsg_class():
    """
    Import LimeTestSignalGenerator whether this module is used as part of a package (e.g. QtTinySA's modules/
    directory, imported as modules.soapy_receiver_mp) or as a top-level module. Done lazily, on first TSG use, so
    a worker that never uses the TSG doesn't need lime_tsg_mp importable at all.
    """
    try:
        from .lime_tsg_mp import LimeTestSignalGenerator
    except ImportError:
        from lime_tsg_mp import LimeTestSignalGenerator
    return LimeTestSignalGenerator


# ----------------------------------------------------------------------------------------------------------------
# Worker-side: everything below this point runs inside the child process only.
# ----------------------------------------------------------------------------------------------------------------
class _ReceiverWorker:
    """
    Owns the live SoapySDR device and runs the acquisition loop, entirely inside the child process. Constructed
    from a plain settings dict (see SoapyReceiverProcess._snapshot_settings()) rather than shared attributes,
    since nothing here can be reached from the parent process directly.
    """

    def __init__(
        self,
        settings: dict[str, Any],
        command_queue: multiprocessing.Queue,
        data_queue: multiprocessing.Queue,
        calibration_queue: multiprocessing.Queue,
        event_queue: multiprocessing.Queue,
        stop_event: Any,
        finished_event: Any,
    ):
        self._s = dict(settings)
        self._command_queue = command_queue
        self._data_queue = data_queue
        self._calibration_queue = calibration_queue
        self._event_queue = event_queue
        self._stop_event = stop_event
        self._finished_event = finished_event

        self._device: "SoapySDR.Device | None" = None
        self._rx_stream = None
        self._tsg_active = False  # while True, spectra go to calibration_queue instead of data_queue
        self._last_good_center: float | None = None  # last single-capture center that actually locked
        self._worked: dict[float, float] = {}  # requested center -> the nearby frequency that locked
        self._dead: set[float] = set()  # requested centers where nothing locked (see _apply_frequency())

    # -- device lifecycle -------------------------------------------------------------------------------------
    def _is_lime(self) -> bool:
        return is_lime_driver(self._s["driver"])

    @staticmethod
    def _describe_visible_devices() -> str:
        """What SoapySDR.Device.enumerate() can see from inside this worker process, for error messages. An empty
        result while the parent process can enumerate the device usually means something else is holding it open."""
        try:
            found = [dict(d) for d in SoapySDR.Device.enumerate()]
        except Exception as exc:
            return f"(enumerate() itself failed: {exc})"
        if not found:
            return "none"
        return "; ".join(
            f"driver={d.get('driver', '?')} serial={d.get('serial', '?')} label={d.get('label', '?')}"
            for d in found
        )

    def _open_device(self) -> None:
        try:
            self._device = SoapySDR.Device(self._s["device_args"])
        except Exception as exc:
            raise RuntimeError(
                f"Failed to open SoapySDR device with args {self._s['device_args']}: {exc}. "
                f"Devices visible to this worker process: {self._describe_visible_devices()}"
            ) from exc

        self._apply_antenna()
        self._apply_rate_and_freq()
        # Order matters on LimeSDR, and each of these can invalidate what came before it. OVERSAMPLING must follow
        # the sample rate (setting it makes the LMS7002M re-initialise its clocking), and GFIR must follow both:
        # LimeSuite documents ENABLE_GFIR_LPF as "must be set after sample rate", and classic LimeSuite reconfigures
        # GFIR itself whenever the rate changes -- so a GFIR set any earlier can't be relied on to survive.
        self._apply_oversampling()
        self._apply_gfir_lpf()
        self._apply_rx_gain()
        self._apply_bandwidth()

        if self._s["auto_calibrate"] and self._is_lime():
            self._calibrate()

        self._apply_dc_offset()
        self._apply_iq_balance()

        try:
            self._rx_stream = self._device.setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32)
            self._device.activateStream(self._rx_stream)
        except Exception as exc:
            raise RuntimeError(f"Failed to set up RX stream: {exc}") from exc

        self._event_queue.put((
            "status",
            f"Opened {self._s['driver']} device, streaming at {self._s['sample_rate']:.0f} Sps, "
            f"FFT size {self._s['fft_size']} ({FFT_BACKEND}), Kaiser beta {self._s['kaiser_beta']:.2f}, "
            f"averaging {self._s['average_window_ms']:g} ms (soapy_receiver_mp release {RELEASE})",
        ))

    def _close_device(self) -> None:
        try:
            if self._device is not None and self._rx_stream is not None:
                self._device.deactivateStream(self._rx_stream)
                self._device.closeStream(self._rx_stream)
        except Exception:
            logger.exception("Error closing SoapySDR stream")
        finally:
            self._rx_stream = None
            self._device = None

    def _apply_antenna(self) -> None:
        antenna = self._s.get("antenna")
        if not antenna or self._device is None:
            return
        try:
            available = self._device.listAntennas(SOAPY_SDR_RX, 0)
            if antenna in available:
                self._device.setAntenna(SOAPY_SDR_RX, 0, antenna)
            else:
                logger.warning("Antenna '%s' not available (options: %s)", antenna, available)
        except Exception:
            logger.exception("Failed to set antenna")

    def _apply_rate_and_freq(self) -> None:
        if self._device is None:
            return
        try:
            self._device.setSampleRate(SOAPY_SDR_RX, 0, self._s["sample_rate"])
        except Exception:
            logger.exception("Failed to set sample rate")
        self._check_rate_applied()
        if self._apply_frequency() is None and not self._s.get("sweep_active"):
            # No previously-locked frequency to fall back on, so streaming would produce data whose frequency is
            # unknown -- worse than no data. (Sweep mode retunes every segment itself, so this initial tune is
            # irrelevant there and a failure of it is deliberately not fatal.)
            raise RuntimeError(
                f"Device opened but could not be tuned to {self._s['center_freq']:.0f} Hz or anywhere nearby; "
                f"not starting the stream. Try a slightly different center frequency."
            )

    def _check_rate_applied(self) -> None:
        """
        Stop, with a clear error, if the device did not apply the sample rate it was asked for. Drivers often clamp or
        round silently, and the layout (FFT size, sweep segments, GFIR bandwidth) was planned for the requested rate,
        so carrying on at any other rate would give wrong frequency axes and RBWs. The remedy is in the caller's hands:
        list only rates the device can really do in set_preset_sample_rates(). 0.1% is allowed for ordinary rounding.
        """
        if self._device is None:
            return
        wanted = self._s["sample_rate"]
        try:
            applied = self._device.getSampleRate(SOAPY_SDR_RX, 0)
        except Exception:
            logger.exception("Could not read back the sample rate; assuming the requested value was applied")
            return
        if applied and abs(applied - wanted) > wanted * 1e-3:
            raise RuntimeError(
                f"The device applied a sample rate of {applied:.0f} Hz instead of the {wanted:.0f} Hz requested. "
                f"Use set_preset_sample_rates() to list only rates this device can do."
            )

    def _supports_offset_tuning_arg(self) -> bool:
        if self._device is None:
            return False
        try:
            return any(arg.key == "OFFSET" for arg in self._device.getFrequencyArgsInfo(SOAPY_SDR_RX, 0))
        except Exception:
            return False

    def _supports_offset_tuning_components(self) -> bool:
        if self._device is None:
            return False
        try:
            return "BB" in self._device.listFrequencies(SOAPY_SDR_RX, 0)
        except Exception:
            return False

    # Frequencies tried when the LO won't lock at the one asked for, nearest first -- see _apply_frequency().
    _RETUNE_OFFSETS_HZ: tuple[float, ...] = (0.0, 1e3, -1e3, 10e3, -10e3, 100e3, -100e3, 1e6, -1e6)

    def _try_set_frequency(self, freq: float, sweep: bool) -> bool:
        """Ask the device for freq (with RF/NCO offset tuning in single-capture mode, if any); True if it locked."""
        offset_hz = 0.0 if sweep else self._s["tuning_offset_hz"]
        try:
            if offset_hz and self._supports_offset_tuning_arg():
                self._device.setFrequency(SOAPY_SDR_RX, 0, freq, {"OFFSET": str(offset_hz)})
            elif offset_hz and self._supports_offset_tuning_components():
                self._device.setFrequency(SOAPY_SDR_RX, 0, "RF", freq + offset_hz)
                self._device.setFrequency(SOAPY_SDR_RX, 0, "BB", -offset_hz)
            else:
                if offset_hz:
                    logger.info("Offset tuning requested but unsupported by this device; ignoring")
                self._device.setFrequency(SOAPY_SDR_RX, 0, freq)
            return True
        except Exception:
            return False

    def _apply_frequency(self, center_freq: float | None = None) -> float | None:
        """
        Tune to center_freq (default: the single-capture center) and return the frequency actually tuned, which the
        caller MUST use for its frequency axis. If the LO won't lock at the exact value, nearby frequencies are tried
        (_RETUNE_OFFSETS_HZ): the LMS7002M's RX synthesizer intermittently fails to lock ("cannot deliver frequency")
        at specific frequencies -- a long-documented quirk (many MyriadRF forum threads; e.g. 100.1 MHz failing while
        100.0 and 100.2 MHz both lock) whose chip-level fixes SoapySDR doesn't expose.

        A frequency that needed an offset is remembered and gone to directly next time. One where nothing locked is
        remembered as dead for the rest of this run and not retried (each failed attempt costs a slow VCO
        calibration). Each outcome is reported once. Returns None if nothing locked. Single-capture mode also stores
        the result in self._s["center_freq"] so later reads see the truth; sweep mode leaves that alone (and skips
        RF/NCO offset tuning entirely).
        """
        if self._device is None:
            return None
        center_freq = self._s["center_freq"] if center_freq is None else center_freq
        sweep = bool(self._s.get("sweep_active"))
        if center_freq in self._dead:
            return self._tuning_failed(center_freq, sweep, report=False)
        first = [self._worked[center_freq]] if center_freq in self._worked else []
        for trial in first + [center_freq + offset for offset in self._RETUNE_OFFSETS_HZ]:
            if trial > 0 and self._try_set_frequency(trial, sweep):
                break
        else:
            self._dead.add(center_freq)
            return self._tuning_failed(center_freq, sweep, report=True)
        if trial != center_freq and self._worked.get(center_freq) != trial:
            self._worked[center_freq] = trial
            logger.warning("LO failed to lock at %.0f Hz (known LMS7002M quirk); using %.0f Hz", center_freq, trial)
            self._event_queue.put((
                "status",
                f"Could not tune to {center_freq:.0f} Hz (LO PLL lock failure); tuned to {trial:.0f} Hz instead",
            ))
        if not sweep:
            self._s["center_freq"] = self._last_good_center = trial
        return trial

    def _tuning_failed(self, center_freq: float, sweep: bool, report: bool) -> None:
        """Common exit when nothing locked: report (once) and, in single-capture mode, keep the axis truthful."""
        if report:
            logger.error("Failed to set frequency near %.0f Hz after retries", center_freq)
            self._event_queue.put(("error", f"Failed to tune to {center_freq:.0f} Hz (or any nearby frequency)"))
        if not sweep and self._last_good_center is not None:
            self._s["center_freq"] = self._last_good_center  # the hardware is presumably still where it last locked
        return None

    def _apply_rx_gain(self) -> None:
        if self._device is None:
            return
        stage_gains = dict(self._s.get("rx_stage_gains") or {})
        # Manually-set stage gains imply manual gain mode, so they win over a requested AGC.
        agc = bool(self._s["rx_agc"]) and not stage_gains
        if stage_gains and self._s["rx_agc"]:
            self._event_queue.put(("status", "RX gain stages were set manually; automatic gain control disabled"))
        try:
            if hasattr(self._device, "setGainMode"):
                self._device.setGainMode(SOAPY_SDR_RX, 0, agc)
            # Overall gain first, then the stage overrides: setting the overall gain makes the driver redistribute
            # it across its stages, which would clobber a stage that had been set earlier.
            if not agc and self._s["rx_gain"] is not None:
                self._device.setGain(SOAPY_SDR_RX, 0, self._s["rx_gain"])
        except Exception:
            logger.exception("Failed to set RX gain")
        for name, requested in stage_gains.items():
            self._set_gain_stage(SOAPY_SDR_RX, 0, name, requested)

    def _set_gain_stage(self, direction: int, channel: int, name: str, requested: float) -> None:
        """
        Set one named gain stage (LimeSDR: LNA/TIA/PGA RX, PAD/IAMP TX; HackRF: LNA/AMP/VGA RX, AMP/VGA TX),
        validating the name against what the driver itself reports and reading back what was actually applied.
        Stage names are driver-specific -- notably SoapyHackRF's is "LNA" for what gr-osmosdr calls its "IF" gain --
        so a wrong one is reported with the list of valid names rather than silently ignored. Stages are often
        quantized (HackRF's LNA moves in 8 dB steps, its VGA in 2 dB steps), so the applied value is read back and
        reported whenever it differs from the request.
        """
        if self._device is None:
            return
        label = "RX" if direction == SOAPY_SDR_RX else "TX"
        try:
            available = list(self._device.listGains(direction, channel))
        except Exception:
            available = None  # can't validate; let setGain() be the judge
        if available is not None and name not in available:
            self._event_queue.put((
                "error",
                f"{label} gain stage '{name}' is not available on this device (stages: {', '.join(available)})",
            ))
            return
        try:
            self._device.setGain(direction, channel, name, requested)
        except Exception:
            logger.exception("Failed to set %s gain stage %s", label, name)
            self._event_queue.put(("error", f"Failed to set {label} gain stage '{name}'"))
            return
        try:
            actual = self._device.getGain(direction, channel, name)
        except Exception:
            return
        if abs(actual - requested) > 0.01:
            self._event_queue.put((
                "status",
                f"{label} gain stage '{name}' is {actual:g} dB (requested {requested:g} dB; the stage is "
                f"quantized or range-limited)",
            ))

    def _set_tx_gain(self, gain_db: float, stage: str | None = None) -> None:
        if self._device is None:
            return
        channel = self._s.get("tx_channel", 0)
        if stage is not None:
            self._set_gain_stage(SOAPY_SDR_TX, channel, stage, gain_db)
            return
        try:
            self._device.setGain(SOAPY_SDR_TX, channel, gain_db)
        except Exception:
            logger.exception("Failed to set TX gain")

    def _apply_bandwidth(self) -> None:
        if self._device is None or self._s["bandwidth"] is None:
            return
        try:
            self._device.setBandwidth(SOAPY_SDR_RX, 0, self._s["bandwidth"])
        except Exception:
            logger.exception("Failed to set bandwidth")

    def _apply_dc_offset(self) -> None:
        if self._device is None:
            return
        mode = self._s["dc_offset_mode"]
        want_hardware = mode in ("hardware", "both")
        try:
            if self._device.hasDCOffsetMode(SOAPY_SDR_RX, 0):
                self._device.setDCOffsetMode(SOAPY_SDR_RX, 0, want_hardware)
            elif want_hardware:
                logger.info(
                    "No hardware DC offset correction on this device; mode '%s' still applies software "
                    "removal, but the hardware component of it is a no-op",
                    mode,
                )
        except Exception:
            logger.exception("Failed to set hardware DC offset mode")

    def _apply_iq_balance(self) -> None:
        if self._device is None:
            return
        try:
            if not hasattr(self._device, "hasIQBalanceMode") or not self._device.hasIQBalanceMode(
                SOAPY_SDR_RX, 0
            ):
                return
            self._device.setIQBalanceMode(SOAPY_SDR_RX, 0, bool(self._s["iq_balance_removal"]))
        except Exception:
            logger.exception("Failed to set IQ balance mode")

    def _apply_oversampling(self) -> None:
        ratio = self._s["oversampling"]
        if self._device is None or not self._is_lime() or not ratio:
            # 0 means "auto", which is already the device default -- writing it anyway would only force the
            # re-initialisation described below on every open for no benefit.
            return
        try:
            self._device.writeSetting("OVERSAMPLING", str(ratio))
        except Exception:
            logger.exception("Failed to set LimeSDR OVERSAMPLING")
            return
        # Setting oversampling re-initialises the sample-rate configuration, so confirm what rate we have now.
        self._check_rate_applied()

    def _apply_gfir_lpf(self) -> None:
        bw = self._s.get("gfir_lpf_bandwidth")
        if self._device is None or not self._is_lime() or bw is None:
            return
        try:
            if bw == 0:
                # Confirmed against real LimeSDR hardware: disabling requires the distinct DISABLE_GFIR_LPF
                # key, not ENABLE_GFIR_LPF with a zero bandwidth -- the latter does not actually disable it.
                self._device.writeSetting(SOAPY_SDR_RX, 0, "DISABLE_GFIR_LPF", str(bw))
                return
            sample_rate = self._s["sample_rate"]  # the rate in use, confirmed by _check_rate_applied()
            if bw > sample_rate:
                # LimeSuite documents the valid GFIR bandwidth as 0-100% of the sample rate. Exceeding it doesn't
                # fail cleanly -- it leaves the datapath returning all-zero samples (-400 dB spectra). The caller
                # often derives this bandwidth from segment_span_hz before the layout is final, so it is checked
                # here, against the rate actually in use, not when it was set.
                self._event_queue.put((
                    "status",
                    f"GFIR bandwidth {bw:.0f} Hz exceeds the sample rate ({sample_rate:.0f} Hz; valid range is "
                    f"0-100% of it); clamped to {sample_rate:.0f} Hz",
                ))
                bw = sample_rate
            self._device.writeSetting(SOAPY_SDR_RX, 0, "ENABLE_GFIR_LPF", str(bw))
        except Exception:
            logger.exception("Failed to set LimeSDR GFIR LPF bandwidth")

    def _calibrate(self) -> None:
        if self._device is None or not self._is_lime():
            return
        requested = self._s["bandwidth"] or self._s["sample_rate"]
        low, high = LIME_CALIBRATE_BANDWIDTH_RANGE_HZ
        bandwidth = max(low, min(high, requested))
        try:
            self._device.writeSetting(SOAPY_SDR_RX, 0, "CALIBRATE", str(bandwidth))
            self._event_queue.put(("status", f"LimeSDR RX calibration complete (bandwidth {bandwidth:.0f} Hz)"))
        except Exception:
            logger.exception("LimeSDR CALIBRATE failed")

    # -- TX-side helpers, used by TSG/loopback commands --------------------------------------------------------
    def _set_tx_antenna(self, name: str) -> None:
        if self._device is None:
            return
        try:
            self._device.setAntenna(SOAPY_SDR_TX, self._s.get("tx_channel", 0), name)
        except Exception:
            logger.exception("Failed to set TX antenna")

    def _enable_tsg(self, divisor: int, level_dbfs: float) -> None:
        if self._device is None:
            return
        try:
            LimeTestSignalGenerator = _import_tsg_class()
            tsg = LimeTestSignalGenerator(self._device, direction=SOAPY_SDR_TX, channel=self._s.get("tx_channel", 0))
            tsg.enable(divisor=divisor, level_dbfs=level_dbfs)
            self._tsg_active = True
        except Exception:
            logger.exception("Failed to enable TSG")

    def _disable_tsg(self) -> None:
        if self._device is None:
            return
        try:
            LimeTestSignalGenerator = _import_tsg_class()
            tsg = LimeTestSignalGenerator(self._device, direction=SOAPY_SDR_TX, channel=self._s.get("tx_channel", 0))
            tsg.disable()
        except Exception:
            logger.exception("Failed to disable TSG")
        finally:
            self._tsg_active = False

    # -- command processing -------------------------------------------------------------------------------------
    def _drain_commands(self) -> None:
        """Apply every pending command without blocking. Called once per acquisition block."""
        while True:
            try:
                cmd = self._command_queue.get_nowait()
            except queue.Empty:
                return
            self._apply_command(cmd)

    def _apply_command(self, cmd: tuple) -> None:
        name = cmd[0]
        try:
            if name == "set_center_frequency":
                self._s["center_freq"] = cmd[1]
                self._apply_frequency()
            elif name == "set_amplitude_calibration":
                self._s["cal_freqs_hz"] = cmd[1]
                self._s["cal_offsets_db"] = cmd[2]
            elif name == "clear_amplitude_calibration":
                self._s["cal_freqs_hz"] = None
                self._s["cal_offsets_db"] = None
            elif name == "set_tx_antenna":
                self._set_tx_antenna(cmd[1])
            elif name == "set_tx_gain":
                self._set_tx_gain(cmd[1], cmd[2] if len(cmd) > 2 else None)
            elif name == "enable_tsg":
                self._enable_tsg(cmd[1], cmd[2])
            elif name == "disable_tsg":
                self._disable_tsg()
            else:
                logger.warning("Unknown worker command: %r", cmd)
        except Exception:
            logger.exception("Failed to apply command %r", cmd)

    # -- main loop -----------------------------------------------------------------------------------------------
    def run(self) -> None:
        if not self._s["driver"]:
            self._event_queue.put(("error", "No SoapySDR device selected; call set_device() first."))
            self._finished_event.set()
            return

        try:
            self._open_device()
        except Exception as exc:
            self._event_queue.put(("error", str(exc)))
            self._finished_event.set()
            return

        try:
            fft_size = self._s["fft_size"]
            engine = FftEngine(fft_size, make_window(fft_size, self._s["kaiser_beta"]))
            read_buf = np.zeros(fft_size, dtype=np.complex64)

            if self._s.get("sweep_active"):
                self._run_sweep_loop(engine, read_buf)
            else:
                self._run_single_loop(engine, read_buf)
        except Exception as exc:
            # Without this the exception would escape run() and the parent would only ever learn that the worker
            # stopped -- the reason would go to the child's stderr, which an application typically never sees.
            logger.exception("Acquisition loop crashed")
            self._event_queue.put(("error", f"Acquisition loop crashed: {exc!r}"))
        finally:
            self._close_device()
            self._event_queue.put(("status", "SoapySDR receiver process stopped"))
            self._finished_event.set()

    def _read_samples(self, out: np.ndarray) -> int:
        """
        Fill `out` from the stream with readStream() and return how many samples it got: all of them, unless a
        timeout, an unrecoverable readStream error or a stop request cut it short.
        """
        want, got = len(out), 0
        while got < want:
            sr = self._device.readStream(self._rx_stream, [out[got:]], want - got, timeoutUs=200_000)
            if sr.ret > 0:
                got += sr.ret
            elif sr.ret == SoapySDR.SOAPY_SDR_TIMEOUT:
                break
            elif sr.ret == SoapySDR.SOAPY_SDR_OVERFLOW:
                logger.debug("SoapySDR overflow, continuing")
                continue
            else:
                self._event_queue.put(("error", f"SoapySDR readStream error: {sr.ret}"))
                break
            if self._stop_event.is_set():
                break
        return got

    def _capture_block(self, engine: FftEngine, read_buf: np.ndarray) -> np.ndarray | None:
        """
        Fill read_buf with engine.fft_size IQ samples, apply software DC removal if configured, and return the power
        spectrum |X|^2 (unshifted and unscaled -- see FftEngine.power(); the array is reused, so use it before the next
        capture). Returns None on timeout, an unrecoverable readStream error, or a stop request; callers treat None as
        "this capture is missing" and carry on. Used by the sweep loop, where every visit is a fresh capture.
        """
        if self._read_samples(read_buf) < engine.fft_size or self._stop_event.is_set():
            return None
        if self._s["dc_offset_mode"] in ("software", "both"):
            read_buf -= np.mean(read_buf)  # in place: the next capture rewrites read_buf in full
        return engine.power(read_buf)

    def _hop_samples(self, fft_size: int, sample_rate: float) -> int:
        """
        Samples between successive spectra in single-capture mode (see set_overlap()). Automatic: a new spectrum about
        every 50 ms, but never fewer than a quarter of a window of new samples, and never more than a whole window.
        """
        overlap = self._s.get("overlap")
        if overlap is None:
            window_s = fft_size / sample_rate
            return max(1, round(min(window_s, max(window_s / 4, 0.05)) * sample_rate))
        return max(1, min(fft_size, round(fft_size * (1.0 - overlap))))

    def _emit(self, freqs: np.ndarray, power: np.ndarray) -> None:
        """Queue one (freqs, power, timestamp, port_in_use) item -- to calibration_queue while the TSG is
        active, data_queue otherwise. Shared by both the single-capture and sweep loops."""
        out = (freqs, power, time.time(), self._s.get("port_in_use"))
        target = self._calibration_queue if self._tsg_active else self._data_queue
        try:
            target.put(out)
        except Exception:
            logger.exception("Failed to enqueue spectrum data")

    def _send_average(self, averager: TraceAverager, centers: list[float]) -> None:
        """
        Build the one spectrum that is sent for this averaging window, and queue it. Each segment's mean power is scaled
        to |X/N|^2 (0 dB is a full-scale tone) and put in frequency order. The segments are then joined -- stitched into
        a composite, or whole, as set_sweep() says -- and the lot is squeezed to GRAPH_POINTS by peak detection (done in
        linear power, which keeps the strongest sample exactly), converted to dB with a floor, and corrected by the
        amplitude calibration table. A segment with no capture contributes NaN, which the squeeze and everything
        downstream ignore. `centers` are where each segment actually is (the LO may have locked beside the one asked
        for).
        """
        fft_size, sample_rate = self._s["fft_size"], self._s["sample_rate"]
        offsets = segment_offsets(len(centers), fft_size, self._s["coverage_bins"])
        crop = self._s["sweep_output_mode"] == "composite" or len(centers) == 1  # a lone segment is cropped to the span
        axis = (np.arange(fft_size) - fft_size // 2) * (sample_rate / fft_size)  # each bin's offset from its centre
        scale = 1.0 / fft_size ** 2
        powers, freqs = [], []
        for i, center in enumerate(centers):
            mean = averager.mean(i)
            power = np.fft.fftshift(mean) * scale if mean is not None else np.full(fft_size, np.nan, dtype=np.float32)
            freq = center + axis
            if crop:
                lo, hi = composite_slice(i, offsets, fft_size, self._s["coverage_bins"])
                power, freq = power[lo:hi], freq[lo:hi]
            powers.append(power)
            freqs.append(freq)
        if len(centers) > 1:
            all_freqs, all_power = np.concatenate(freqs), np.concatenate(powers)
        else:
            all_freqs, all_power = freqs[0], powers[0]
        out_freqs, out_power = resample_to_graph(all_freqs, all_power)
        power_db = 10.0 * np.log10(np.maximum(out_power, 1e-30))  # NaN stays NaN
        cal_freqs = self._s.get("cal_freqs_hz")
        cal_offsets = self._s.get("cal_offsets_db")
        if cal_freqs is not None and cal_offsets is not None:
            power_db = power_db - np.interp(out_freqs, cal_freqs, cal_offsets).astype(np.float32)
        self._emit(out_freqs, power_db.astype(np.float32))

    def _run_single_loop(self, engine: FftEngine, read_buf: np.ndarray) -> None:
        """
        Single-capture mode: read samples continuously and form a spectrum from the latest fft_size of them every `hop`
        samples, so successive spectra overlap as in a real-time analyser (see set_overlap()); average them over the
        averaging window and send each average (see _send_average()). center_frequency can change while running
        (set_center_frequency()), and the loopback tone (TSG) can be switched on or off: either way the window of
        samples and the average in progress describe something else, so both are thrown away and a whole new window
        is read.
        """
        fft_size = engine.fft_size
        hop = self._hop_samples(fft_size, self._s["sample_rate"])
        window_s = self._s["average_window_ms"] / 1000.0
        averager = TraceAverager(1, fft_size)
        ring = read_buf  # the latest fft_size samples
        work = np.empty(fft_size, dtype=np.complex64)
        filled = 0
        center_freq = self._s["center_freq"]
        tsg_was_active = self._tsg_active
        last_sent = time.monotonic()
        while not self._stop_event.is_set():
            self._drain_commands()
            if self._s["center_freq"] != center_freq or self._tsg_active != tsg_was_active:
                center_freq, tsg_was_active = self._s["center_freq"], self._tsg_active
                averager.reset()
                filled = 0
                last_sent = time.monotonic()
            if filled == fft_size:  # steady state: slide the window on by one hop
                ring[:fft_size - hop] = ring[hop:]
                filled = fft_size - hop
            filled += self._read_samples(ring[filled:])
            if filled < fft_size:
                continue  # timed out or stopping: not a whole window yet
            if self._s["dc_offset_mode"] in ("software", "both"):
                np.subtract(ring, np.mean(ring), out=work)
                averager.add(0, engine.power(work))
            else:
                averager.add(0, engine.power(ring))
            if averager.total and time.monotonic() - last_sent >= window_s:
                self._send_average(averager, [center_freq])
                averager.reset()
                last_sent = time.monotonic()

    def _run_sweep_loop(self, engine: FftEngine, read_buf: np.ndarray) -> None:
        """
        Sweep mode: visit each segment in turn (retune, capture), and at the end of a sweep, if the averaging window
        has elapsed, send the average of the sweeps since the last one (see _send_average()). A segment that can't be
        tuned or captured simply has no capture that sweep: averages count only the captures there are, and a segment
        with none leaves a gap in what is sent, instead of the whole sweep being lost. Live retuning isn't supported
        while sweeping.
        """
        window_s = self._s["average_window_ms"] / 1000.0
        planned = list(self._s["segment_centers_hz"])
        centers = list(planned)  # where each segment actually is: the LO may lock nearby (see _apply_frequency())
        averager = TraceAverager(len(planned), engine.fft_size)
        tsg_was_active = self._tsg_active
        last_sent = time.monotonic()
        while not self._stop_event.is_set():
            self._drain_commands()
            if self._tsg_active != tsg_was_active:
                tsg_was_active = self._tsg_active
                averager.reset()
                last_sent = time.monotonic()
            captured = False
            for i, center in enumerate(planned):
                if self._stop_event.is_set():
                    return
                actual = self._apply_frequency(center)
                if actual is None:
                    continue
                centers[i] = actual
                power = self._capture_block(engine, read_buf)
                if power is not None:
                    averager.add(i, power)
                    captured = True
            if averager.total and time.monotonic() - last_sent >= window_s:
                self._send_average(averager, centers)
                averager.reset()
                last_sent = time.monotonic()
            elif not captured:
                time.sleep(0.05)  # nothing could be tuned or captured this sweep: don't spin


def _worker_main(
    settings: dict[str, Any],
    command_queue: multiprocessing.Queue,
    data_queue: multiprocessing.Queue,
    calibration_queue: multiprocessing.Queue,
    event_queue: multiprocessing.Queue,
    stop_event: Any,
    finished_event: Any,
) -> None:
    """multiprocessing.Process target -- constructs and runs a _ReceiverWorker."""
    worker = _ReceiverWorker(
        settings, command_queue, data_queue, calibration_queue, event_queue, stop_event, finished_event
    )
    worker.run()


# ----------------------------------------------------------------------------------------------------------------
# Parent-side: SoapyReceiverProcess is what your (QtTinySA) code actually constructs and calls.
# ----------------------------------------------------------------------------------------------------------------
class SoapyReceiverProcess:
    """
    Parent-side handle for a SoapySDR acquisition worker running in its own OS process.

    Public API deliberately mirrors soapy_receiver.SoapySDRReceiver's setters (set_device, set_center_frequency,
    set_span, set_sweep, set_rbw, set_auto_couple, set_rx_gain, set_antenna, set_bandwidth, set_dc_offset_removal,
    set_iq_balance_mode, set_auto_calibrate, set_gfir_lpf_bandwidth, set_oversampling, set_kaiser_beta,
    set_max_fft_size, set_offset_tuning, set_amplitude_calibration, clear_amplitude_calibration, start, stop,
    wait), plus query_gain_stages() (a standalone utility, see its docstring), plus
    set_tx_gain(), set_tx_antenna(), enable_tsg(), disable_tsg() -- new here, since the threading version let
    LimeLoopbackCalibrator reach into receiver.device directly, which isn't possible across a process boundary.

    There is no spectrum_ready signal. Read data_queue (normal operation) and calibration_queue (only populated
    while a TSG tone is active -- see module docstring above) directly; QtTinySA is expected to drain data_queue
    itself in its own dedicated thread. event_queue carries status and error messages as (kind, message) tuples,
    kind being "status" or "error" -- there is only this one queue for both, not separate ones.

    Typical usage:

        rx = SoapyReceiverProcess()
        rx.set_device("lime", {"driver": "lime"}, port_in_use=port_info)
        rx.set_center_frequency(100e6)
        rx.set_rx_gain(30)
        rx.set_span(2e6)
        rx.set_rbw(10e3)
        rx.start()
        rx.set_tx_gain(20)  # TX-side settings only take effect once running -- see set_tx_gain()
        ...
        freqs, power, timestamp, port_in_use = rx.data_queue.get(timeout=1.0)
        ...
        rx.shutdown()  # stops cleanly, or forcibly terminates a wedged worker -- see shutdown()
    """

    def __init__(self) -> None:
        ctx = multiprocessing.get_context()
        self._process: multiprocessing.Process | None = None
        self._command_queue: multiprocessing.Queue = ctx.Queue()
        self.data_queue: multiprocessing.Queue = ctx.Queue()
        self.calibration_queue: multiprocessing.Queue = ctx.Queue()
        self.event_queue: multiprocessing.Queue = ctx.Queue()
        self._stop_event = ctx.Event()
        self._finished_event = ctx.Event()
        self._finished_event.set()  # idle at construction time
        self._active = False

        self._driver: str | None = None
        self._device_args: dict[str, str] = {}
        self._port_in_use: object | None = None
        self._tx_channel: int = 0

        self._center_freq: float = 100e6
        # The span / RBW / FFT layout is never stored piecemeal: it is always plan_layout() of these inputs.
        self._inputs = PlanInputs(presets=tuple(sorted(DEFAULT_PRESET_SAMPLE_RATES)))
        self._layout = plan_layout(self._inputs)
        self._note: str | None = None  # how the layout departs from what was asked, so _change() reports changes only
        self._average_window_ms: float = DEFAULT_AVERAGE_WINDOW_MS
        self._overlap: float | None = None  # None: automatic
        self._bandwidth: float | None = None
        self._rx_gain: float | None = None
        self._rx_agc: bool = False
        self._rx_stage_gains: dict[str, float] = {}
        self._antenna: str | None = None
        self._dc_offset_mode: str = "software"
        self._iq_balance_removal: bool = True
        self._auto_calibrate: bool = True
        self._gfir_lpf_bandwidth: float | None = None
        self._oversampling: int = 0
        self._tuning_offset_hz: float = 0.0
        self._cal_freqs_hz: np.ndarray | None = None
        self._cal_offsets_db: np.ndarray | None = None

    # ------------------------------------------------------------------
    @staticmethod
    def list_devices() -> list[SoapyDeviceInfo]:
        return list_devices()

    @staticmethod
    def query_gain_stages(
        driver: str, device_args: dict[str, str] | None = None, direction: int = SOAPY_SDR_RX, channel: int = 0
    ) -> dict[str, tuple[float, float, float]]:
        """See the module-level query_gain_stages() -- same function, same safety caveats."""
        return query_gain_stages(driver, device_args, direction, channel)

    def _is_lime_driver(self) -> bool:
        return is_lime_driver(self._driver)

    def _check_idle(self, what: str) -> None:
        if self._active:
            raise ReceiverBusyError(
                f"Cannot change {what} while the receiver is running. Call stop() and wait() first."
            )

    # ------------------------------------------------------------------
    # Setters requiring stop()/wait()/start() -- unchanged contract from soapy_receiver.py
    # ------------------------------------------------------------------
    def set_device(
        self, driver: str, device_args: dict[str, str] | None = None, port_in_use: object | None = None,
        tx_channel: int = 0,
    ) -> None:
        """Select which SoapySDR driver/device to use. port_in_use is carried verbatim in every queued
        spectrum tuple; QtTinySA always supplies this. tx_channel selects which TX channel set_tx_antenna()/
        enable_tsg() operate on (default 0)."""
        self._check_idle("device")
        self._driver = driver
        self._device_args = dict(device_args or {"driver": driver})
        self._port_in_use = port_in_use
        self._tx_channel = tx_channel

    def set_antenna(self, antenna: str) -> None:
        self._check_idle("antenna")
        self._antenna = antenna

    # ------------------------------------------------------------------
    # Span / RBW / FFT layout. Every setter here changes ONE input and calls _change(); the layout is always
    # plan_layout() of the inputs (see its docstring for the rules), so the order of these calls doesn't matter.
    # Each returns None, or a short message when the layout departs from what was asked for (or returns to it).
    # ------------------------------------------------------------------
    def _change(self, **changes: Any) -> str | None:
        """
        Apply one change to the plan inputs and re-plan from scratch. Raises ValueError, with nothing modified, if
        the result can't be planned. Returns a short message when the layout now departs from what was asked for
        in a way it didn't before -- or has gone back to what was asked for -- otherwise None.
        """
        inputs = replace(self._inputs, **changes)
        layout = plan_layout(inputs)  # may raise: nothing below has run, so nothing has changed
        note = describe_layout(inputs, layout)
        if note == self._note:
            message = None
        elif note is not None:
            message = note
        elif inputs.sweep is None:
            message = f"Span restored to the requested {layout.sample_rate:.0f} Hz"
        else:
            message = (
                f"Sweep restored to the original plan: {layout.num_segments} segment(s) of "
                f"{layout.sample_rate:.0f} Hz"
            )
        self._inputs, self._layout, self._note = inputs, layout, note
        return message

    def set_span(self, span_hz: float) -> str | None:
        """
        Single-capture span in Hz. The sample rate is the preset that covers it (see plan_layout()); what is sent is
        cropped to the span, rounded up to a multiple of 1024 bins and centred on the centre frequency, and squeezed to
        output_size points -- so the graph shows the span, not the whole sample-rate band. Ends any sweep.
        """
        self._check_idle("span")
        return self._change(span=float(span_hz), sweep=None)

    def set_sweep(self, start_hz: float, stop_hz: float, output_mode: str = "segments") -> str | None:
        """
        Configure a multi-segment sweep from start_hz to stop_hz (one segment is just a single capture). Segments are
        planned by choose_sweep_segmentation() -- fewest segments, or one preset tier finer if that fits the span
        better -- restricted, while auto-couple is on, to the sample rates at which the RBW is achievable (see
        plan_layout()). The sweep retunes between segments, and the worker sends ONE spectrum per averaging window (see
        set_average_window_ms()): output_size points wide, covering the whole sweep, squeezed by peak detection so a
        narrow carrier keeps its true height and place. output_mode decides how the segments are joined first:
          "segments" (the default): joined as captured, overlaps included, so the sweep is num_segments * fft_size bins
              before squeezing, and the frequency axis steps back at each overlap.
          "composite": stitched, with the overlap between neighbours dropped, so every bin of the sweep appears once and
              the frequency axis rises uniformly.
        A segment with no capture in a window leaves a gap (NaN) there. A sweep that fits in one segment is cropped to
        the range asked for too, not shown as the whole sample-rate band.

        set_rbw() may come before or after this; the layout is the same either way. Query num_segments, segment_span_hz,
        fft_size and composite_size after both, to see the plan before start() -- all of them are pure functions of the
        current settings and need no running worker.

        Live center_frequency retuning and RF/NCO offset tuning are not supported while a sweep is configured --
        set_center_frequency() is ignored (logged) during a sweep, and set_offset_tuning() has no effect.
        """
        self._check_idle("sweep")
        if stop_hz <= start_hz:
            raise ValueError("stop_hz must be greater than start_hz")
        if output_mode not in ("segments", "composite"):
            raise ValueError("output_mode must be 'segments' or 'composite'")
        return self._change(sweep=(float(start_hz), float(stop_hz)), output_mode=output_mode)

    def set_rbw(self, rbw_hz: float) -> str | None:
        """Resolution bandwidth in Hz. Raises ValueError, changing nothing, if it can't be had -- see plan_layout()."""
        self._check_idle("RBW")
        if rbw_hz <= 0:
            raise ValueError("rbw_hz must be > 0")
        return self._change(rbw=float(rbw_hz))

    def set_auto_couple(self, enabled: bool) -> str | None:
        """
        Auto-couple on (the default) or off. On: an RBW the requested span can't have narrows the span as little as
        possible (a sweep is re-planned with more segments instead, keeping the span) and comes back automatically
        when the RBW allows. Off: nothing is adjusted and such an RBW raises ValueError. See plan_layout().
        Setting the span does not switch this off. (Earlier versions coupled span to RBW x a ratio, which collapsed
        a wide span to a tiny one for a fine RBW; that mode has been removed.)
        """
        self._check_idle("auto-couple")
        return self._change(auto_couple=bool(enabled))

    def set_preset_sample_rates(self, rates: list[float]) -> str | None:
        """The sample rates your device can really do, in Hz -- see the comment at DEFAULT_PRESET_SAMPLE_RATES."""
        self._check_idle("preset sample rates")
        presets = tuple(sorted(float(r) for r in rates))
        if not presets or presets[0] <= 0:
            raise ValueError("preset sample rates must be a non-empty list of positive rates")
        return self._change(presets=presets)

    def set_kaiser_beta(self, beta: float) -> str | None:
        """Kaiser window beta: higher gives lower sidelobes and a wider main lobe, so needs a bigger FFT for an RBW."""
        self._check_idle("Kaiser beta")
        return self._change(beta=float(beta))

    def set_max_fft_size(self, max_fft_size: int) -> str | None:
        """
        The largest FFT allowed (MAX_FFT_SIZE, 1,048,576 by default -- see its module-level comment for the measured
        timing behind that). Raising it allows a finer RBW at wide spans; lowering it keeps FFT compute time down.
        """
        self._check_idle("max FFT size")
        if max_fft_size < MIN_FFT_SIZE:
            raise ValueError(f"max_fft_size must be >= MIN_FFT_SIZE ({MIN_FFT_SIZE}), got {max_fft_size}")
        return self._change(max_fft_size=int(max_fft_size))

    @property
    def output_size(self) -> int:
        """
        Length of every spectrum the receiver puts on data_queue: always GRAPH_POINTS (1024), in every mode. Size your
        max/min hold and waterfall arrays from this, not from fft_size or composite_size.
        """
        return GRAPH_POINTS

    @property
    def average_window_ms(self) -> float:
        """The averaging window set by set_average_window_ms()."""
        return self._average_window_ms

    def set_average_window_ms(self, window_ms: float) -> None:
        """
        How long the worker averages captures before sending one spectrum, in milliseconds (default 50; your GUI update
        interval is a natural value). 0 sends every capture -- in a sweep, every sweep. Averaging is in linear power and
        counts only the captures that really happened, so a short window is not biased low. A segment with no capture in
        a window comes out as a gap (NaN) in what is sent, so max/min hold and averages that ignore NaN (np.fmax,
        np.fmin, np.nanmean) skip it, and the rest of the sweep is still sent. Takes effect at the next start().
        """
        self._check_idle("average window")
        if window_ms < 0:
            raise ValueError("window_ms must be >= 0 (0 sends every capture)")
        self._average_window_ms = float(window_ms)

    def _single_segment_sweep(self) -> bool:
        return self._inputs.sweep is not None and self._layout.num_segments == 1

    @property
    def overlap(self) -> float | None:
        """The overlap set by set_overlap(): None means automatic."""
        return self._overlap

    def set_overlap(self, overlap: float | None) -> None:
        """
        How much successive spectra overlap in single-capture mode (and in a sweep that fits one segment): the fraction,
        0 to 0.95, of each FFT window that was already in the previous one.

        The RBW fixes how much data one spectrum needs -- about 1.5 / RBW seconds, so 0.3 s at 5 Hz -- but not how
        often a spectrum can be shown. A real-time spectrum analyser makes a new spectrum every fraction of a window,
        each sharing most of its samples with the last, and so updates smoothly at any RBW. This does the same.
        None (the default) is automatic: when a window is longer than 50 ms a new spectrum is made about every 50 ms,
        with at least a quarter of the window new (at most 75% overlap); shorter windows are not overlapped. 0 gives a
        whole new window for every spectrum.

        Overlapped spectra share data, so averaging N of them reduces noise less than N independent captures would;
        levels are unaffected. Not used in sweeps of several segments, where each visit is a fresh capture. Takes
        effect at the next start().
        """
        self._check_idle("overlap")
        if overlap is not None and not 0.0 <= overlap <= 0.95:
            raise ValueError("overlap must be None (automatic) or between 0 and 0.95")
        self._overlap = None if overlap is None else float(overlap)

    def set_rx_gain(self, gain_db: float | None, stage: str | None = None) -> None:
        """
        Set the RX gain. With no stage, this is the overall gain (None enables the device's automatic gain
        control) and the driver distributes it across its gain stages itself.

        With a stage name, sets just that stage -- e.g. stage="LNA" or "TIA" on a LimeSDR (which also has "PGA"), or
        "LNA", "AMP" or "VGA" on a HackRF. Stage names are whatever the driver reports, not a fixed list: SoapyHackRF
        calls its IF gain "LNA" (there is no "IF" stage there, unlike in gr-osmosdr), and a wrong name is reported by
        the worker with the valid ones listed. Use query_gain_stages() to see a device's stage names and ranges ahead
        of time. Stages can be quantized (HackRF's LNA moves in 8 dB steps), in which case the worker reports the
        value actually applied.

        Stage gains are applied after the overall gain, so they win where both are given, and they imply manual
        gain mode, overriding a requested AGC. Passing gain_db=None together with a stage removes that stage's
        override (AGC is a whole-device mode, not a per-stage one). Takes effect at the next start(), like all the
        other RX settings.
        """
        self._check_idle("RX gain")
        if stage is None:
            self._rx_gain = gain_db
            self._rx_agc = gain_db is None
            return
        if not isinstance(stage, str) or not stage.strip():
            raise ValueError("stage must be a non-empty string naming a gain stage")
        if gain_db is None:
            self._rx_stage_gains.pop(stage, None)
        else:
            self._rx_stage_gains[stage] = float(gain_db)

    def set_tx_gain(self, gain_db: float, stage: str | None = None) -> None:
        """
        Set the TX gain used for TSG/loopback purposes (see set_tx_antenna(), enable_tsg()). Only meaningful
        while running -- sent as a command applied against the worker's live device, mirroring
        set_tx_antenna(); a no-op with a logged warning if called before start().

        stage selects a single TX gain stage by its driver-reported name (LimeSDR: "PAD", "IAMP"; HackRF: "AMP",
        "VGA") instead of the overall gain, with the same validation and applied-value reporting as set_rx_gain()'s
        stage argument.

        Fixing this explicitly matters for external-power-meter calibration workflows: the TSG's actual RF
        output level depends on TX gain, which otherwise defaults to whatever the driver picks. Use the
        identical value here in both the power-meter reference-measurement session and the later loopback
        sweep (LimeLoopbackCalibrator), or the two measurements won't agree with each other.
        """
        # Validate on the caller's side so a bad argument fails right here, not as a log line inside the worker.
        if stage is not None and (not isinstance(stage, str) or not stage.strip()):
            raise ValueError("stage must be a non-empty string naming a gain stage")
        gain_db = float(gain_db)
        if self._active:
            self._command_queue.put(("set_tx_gain", gain_db, stage))
        else:
            logger.warning("set_tx_gain() called while not running; command dropped")

    def set_bandwidth(self, bandwidth_hz: float | None) -> None:
        self._check_idle("bandwidth")
        self._bandwidth = bandwidth_hz

    def set_dc_offset_removal(self, mode: str) -> None:
        """
        Set DC offset removal mode: one of DC_OFFSET_MODES ("software", "hardware", "both", "none").
        "hardware" uses the device's own correction where supported (falls back to a no-op, logged, if not);
        "software" subtracts the measured mean IQ offset from every captured block, which always works
        regardless of hardware support; "both" runs both simultaneously -- worth trying if hardware alone isn't
        removing the offset adequately, since hardware handles gross/analog offset before the ADC while software
        mops up whatever residual or drift remains; "none" disables removal entirely.
        """
        if mode not in DC_OFFSET_MODES:
            raise ValueError(f"mode must be one of {DC_OFFSET_MODES}, got {mode!r}")
        self._check_idle("DC offset removal")
        self._dc_offset_mode = mode

    def set_iq_balance_mode(self, enabled: bool) -> None:
        self._check_idle("IQ balance mode")
        self._iq_balance_removal = bool(enabled)

    def set_auto_calibrate(self, enabled: bool) -> None:
        self._check_idle("auto-calibrate")
        self._auto_calibrate = bool(enabled)

    def set_gfir_lpf_bandwidth(self, bandwidth_hz: float | None) -> None:
        """
        Set the LimeSDR digital GFIR low-pass filter bandwidth in Hz. None (the default) leaves LimeSuite's own
        setting alone; 0 disables the filter (via the distinct DISABLE_GFIR_LPF key). Applied by the worker after
        the sample rate and any oversampling change, because LimeSuite requires GFIR to be set after the rate.

        LimeSuite documents the valid range as 0-100% of the sample rate, and exceeding it does not fail cleanly --
        it leaves the datapath returning all-zero samples (-400 dB spectra). The worker therefore clamps to the
        sample rate in use, and reports when it has. Choose a margin below 100% (0.9 of segment_span_hz works
        well) if you don't want the filter edge sitting right at the edge of the span.
        """
        self._check_idle("GFIR LPF bandwidth")
        if bandwidth_hz is not None and bandwidth_hz < 0:
            raise ValueError("bandwidth_hz must be >= 0 (0 disables the filter)")
        self._gfir_lpf_bandwidth = bandwidth_hz

    def set_oversampling(self, ratio: int) -> None:
        if ratio not in LIME_VALID_OVERSAMPLING_RATIOS:
            raise ValueError(f"ratio must be one of {LIME_VALID_OVERSAMPLING_RATIOS}, got {ratio}")
        self._check_idle("oversampling ratio")
        self._oversampling = ratio

    def set_offset_tuning(self, offset_hz: float) -> None:
        self._check_idle("offset tuning")
        self._tuning_offset_hz = float(offset_hz)

    # ------------------------------------------------------------------
    # Live-safe: applied locally now, or sent to the worker if already running
    # ------------------------------------------------------------------
    def set_center_frequency(self, freq_hz: float) -> None:
        """Safe to call while running -- sent to the worker process, applied at the top of its next
        acquisition-block iteration, same timing/semantics as soapy_receiver.SoapySDRReceiver. Has no effect
        (logged, not raised) while a sweep is configured -- see set_sweep()."""
        if self._inputs.sweep is not None:
            logger.warning("set_center_frequency() has no effect while a sweep is configured (see set_sweep())")
            return
        self._center_freq = float(freq_hz)
        if self._active:
            self._command_queue.put(("set_center_frequency", self._center_freq))

    @property
    def num_segments(self) -> int:
        """Number of segments a configured sweep splits into; 1 outside of sweep mode. Pure function of
        current settings -- safe to query before start()."""
        return self._layout.num_segments

    @property
    def segment_span_hz(self) -> float:
        """
        The actual per-capture bandwidth: one segment's width in sweep mode, or the single span otherwise.
        This is also the property to re-read after set_rbw() when auto-couple mode (see set_auto_couple()) is
        enabled, to get the current actual span -- set_rbw()'s return value already tells you when it changed,
        but this always reflects the current value regardless, including on calls where nothing changed.
        """
        return self._layout.sample_rate

    @property
    def composite_size(self) -> int:
        """
        How many bins the output covers before it is squeezed to output_size: the span (or sweep range) rounded up to a
        multiple of GRAPH_POINTS, never more than the whole band for a single capture. It is the length a composite
        sweep is stitched to. In segments mode with several segments the joined length is num_segments * fft_size
        instead, since the segments are not cropped. You rarely need either: what arrives on data_queue is always
        output_size long. Pure function of the current settings, so safe to query before start().
        """
        return self._layout.coverage_bins

    @property
    def output_frequency_range_hz(self) -> tuple[float, float]:
        """
        Frequency of the first and last bin that the output covers, in every mode: the span or sweep range asked for,
        widened a little (by at most 1,023 bins in total) because the coverage is a multiple of GRAPH_POINTS bins. The
        last bin sits one bin below the top edge, as for any even-length FFT.
        """
        layout = self._layout
        bin_hz = layout.sample_rate / layout.fft_size
        if self._inputs.sweep is None:
            left = self._center_freq - layout.coverage_bins * bin_hz / 2
        else:
            left = sweep_left_edge_hz(self._inputs.sweep[0], self._inputs.sweep[1], layout)
        return (left, left + (layout.coverage_bins - 1) * bin_hz)

    @property
    def composite_frequency_range_hz(self) -> tuple[float, float] | None:
        """
        Frequency coverage of the whole sweep as (first bin, last bin). A little wider than the [start_hz, stop_hz]
        given to set_sweep(): the coverage is rounded up to a multiple of GRAPH_POINTS bins and the extra is split
        evenly either side. The last bin sits one bin below the top edge, as for any even-length FFT. None if no sweep
        is configured.
        """
        if self._inputs.sweep is None:
            return None
        start_hz, stop_hz = self._inputs.sweep
        layout = self._layout
        left = sweep_left_edge_hz(start_hz, stop_hz, layout)
        return (left, left + (layout.coverage_bins - 1) * layout.sample_rate / layout.fft_size)

    @property
    def segment_centers_hz(self) -> list[float]:
        """Centre frequency of each segment ([center_freq] outside sweep mode) -- see sweep_segment_centers_hz()."""
        if self._inputs.sweep is None:
            return [self._center_freq]
        return sweep_segment_centers_hz(self._inputs.sweep[0], self._inputs.sweep[1], self._layout)

    def set_amplitude_calibration(self, freqs_hz: np.ndarray, offsets_db: np.ndarray) -> None:
        """
        Install a per-frequency amplitude correction table: every emitted spectrum's power is corrected as
        power - interp(freq, freqs_hz, offsets_db), linearly interpolated between points and holding the
        nearest endpoint's value outside the calibrated range. Typically populated from
        LimeLoopbackCalibrator.run_calibration_sweep()'s result. Safe to call while running -- sent to the
        worker as a command, applied from the next capture onward.
        """
        freqs_hz = np.asarray(freqs_hz, dtype=np.float64)
        offsets_db = np.asarray(offsets_db, dtype=np.float64)
        if freqs_hz.shape != offsets_db.shape or freqs_hz.ndim != 1:
            raise ValueError("freqs_hz and offsets_db must be 1-D arrays of the same length")
        order = np.argsort(freqs_hz)
        self._cal_freqs_hz = freqs_hz[order]
        self._cal_offsets_db = offsets_db[order]
        if self._active:
            self._command_queue.put(("set_amplitude_calibration", self._cal_freqs_hz, self._cal_offsets_db))

    def clear_amplitude_calibration(self) -> None:
        self._cal_freqs_hz = None
        self._cal_offsets_db = None
        if self._active:
            self._command_queue.put(("clear_amplitude_calibration",))

    def set_tx_antenna(self, name: str) -> None:
        """Set the TX antenna used for TSG/loopback purposes. Only meaningful while running -- the worker
        applies it against its live device; there is nothing to do if the device isn't open yet."""
        if self._active:
            self._command_queue.put(("set_tx_antenna", name))
        else:
            logger.warning("set_tx_antenna() called while not running; command dropped")

    def enable_tsg(self, divisor: int = 4, level_dbfs: float = -6.0) -> None:
        """Enable the LimeSDR TSG tone on the TX side. Only meaningful while running. See lime_tsg_mp.py."""
        if self._active:
            self._command_queue.put(("enable_tsg", divisor, level_dbfs))
        else:
            logger.warning("enable_tsg() called while not running; command dropped")

    def disable_tsg(self) -> None:
        if self._active:
            self._command_queue.put(("disable_tsg",))
        else:
            logger.warning("disable_tsg() called while not running; command dropped")

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------
    def _snapshot_settings(self) -> dict[str, Any]:
        return {
            "driver": self._driver,
            "device_args": dict(self._device_args),
            "port_in_use": self._port_in_use,
            "tx_channel": self._tx_channel,
            # A sweep that fits one segment is simply a single capture: no retuning every cycle, and overlapped spectra.
            "center_freq": self.segment_centers_hz[0] if self._single_segment_sweep() else self._center_freq,
            "sweep_active": self._inputs.sweep is not None and not self._single_segment_sweep(),
            "sweep_start_hz": self._inputs.sweep[0] if self._inputs.sweep else None,
            "sweep_stop_hz": self._inputs.sweep[1] if self._inputs.sweep else None,
            "num_segments": self._layout.num_segments,
            "coverage_bins": self._layout.coverage_bins,
            "segment_centers_hz": self.segment_centers_hz,
            "average_window_ms": self._average_window_ms,
            "overlap": self._overlap,
            "sweep_output_mode": self._inputs.output_mode,
            "sample_rate": self._layout.sample_rate,
            "bandwidth": self._bandwidth,
            "rx_gain": self._rx_gain,
            "rx_agc": self._rx_agc,
            "rx_stage_gains": dict(self._rx_stage_gains),
            "antenna": self._antenna,
            "fft_size": self._layout.fft_size,
            "dc_offset_mode": self._dc_offset_mode,
            "iq_balance_removal": self._iq_balance_removal,
            "auto_calibrate": self._auto_calibrate,
            "gfir_lpf_bandwidth": self._gfir_lpf_bandwidth,
            "oversampling": self._oversampling,
            "tuning_offset_hz": self._tuning_offset_hz,
            "kaiser_beta": self._inputs.beta,
            "rbw": self._inputs.rbw,
            "max_fft_size": self._inputs.max_fft_size,
            "cal_freqs_hz": self._cal_freqs_hz,
            "cal_offsets_db": self._cal_offsets_db,
        }

    def start(self) -> None:
        self._check_idle("start")
        if not self._driver:
            raise RuntimeError("No SoapySDR device selected; call set_device() first.")
        ctx = multiprocessing.get_context()
        self._stop_event = ctx.Event()
        self._finished_event = ctx.Event()
        self._active = True
        self._process = ctx.Process(
            target=_worker_main,
            args=(
                self._snapshot_settings(), self._command_queue, self.data_queue, self.calibration_queue,
                self.event_queue, self._stop_event, self._finished_event,
            ),
            daemon=True,
        )
        self._process.start()

    def stop(self) -> None:
        """Request the worker process to stop. Call wait() afterwards to confirm it has."""
        self._stop_event.set()

    def wait(self, timeout: float | None = None) -> bool:
        """
        Block until the worker process has fully exited (device closed), joining the OS process itself so no
        zombie is left behind.

        Anything still sitting in data_queue or calibration_queue when the worker stops is DISCARDED here. That is
        not optional housekeeping: a multiprocessing.Queue child cannot exit while it still holds data it hasn't
        managed to flush into the pipe, and spectra are far larger than the pipe buffer, so unless the reading side
        keeps draining, the worker hangs at exit (and previously made this call stall for its full 5 s join timeout
        every time, leaving the old worker alive beside the next one and its stale spectra at the head of the next
        run's queue). Read whatever you need before calling stop(). event_queue is left alone.
        """
        finished = self._finished_event.wait(timeout)
        if finished and self._process is not None:
            deadline = time.monotonic() + 5.0
            while self._process.is_alive() and time.monotonic() < deadline:
                self._discard_queued_data()
                self._process.join(timeout=0.02)
            self._discard_queued_data()  # whatever the worker flushed on its way out
            self._active = False
        return finished

    def _discard_queued_data(self) -> None:
        """Throw away every spectrum currently readable from data_queue and calibration_queue."""
        for data_queue in (self.data_queue, self.calibration_queue):
            try:
                while True:
                    data_queue.get_nowait()
            except queue.Empty:
                pass

    def shutdown(self, timeout: float = 5.0) -> None:
        """
        Stop the worker process and guarantee it's gone -- the function to call when disconnecting the device or
        closing the application. Tries a clean stop()/wait() first (the worker closes its SoapySDR device and
        stream normally); if it hasn't exited within timeout seconds -- e.g. it's stuck inside a blocked
        readStream() call to a wedged device, or some other hang -- forcibly terminates the OS process instead
        of leaving it orphaned or hanging the caller indefinitely. Safe to call even if start() was never called,
        or if the receiver is already stopped; does nothing harmful in either case.
        """
        self.stop()
        if self.wait(timeout=timeout) and not (self._process is not None and self._process.is_alive()):
            return
        if self._process is not None and self._process.is_alive():
            logger.warning("Worker process did not stop within %.1fs; terminating it forcibly", timeout)
            self._process.terminate()
            self._process.join(timeout=2.0)
            if self._process.is_alive():
                logger.error("Worker process did not respond to terminate(); killing it")
                self._process.kill()
                self._process.join(timeout=2.0)
        self._active = False

    @property
    def port_in_use(self) -> object | None:
        return self._port_in_use

    @property
    def is_running(self) -> bool:
        """
        True while the worker process is alive. It goes False on its own, without stop() being called, if the
        worker exits unexpectedly -- the device failed to open, or couldn't be tuned anywhere near the requested
        frequency at start-up (see _apply_rate_and_freq()). Poll this in any loop that waits on data_queue: a
        worker that has exited will never produce another item, so a wait with no liveness check spins forever.
        """
        return self._process is not None and self._process.is_alive()

    @property
    def fft_size(self) -> int:
        """
        The FFT size: the length of each individual capture, before averaging and squeezing to output_size. Always a
        multiple of GRAPH_POINTS. Purely a parent-side computed value, safe to read at any time, including before
        start() -- it never depends on the worker process being alive.
        """
        return self._layout.fft_size
