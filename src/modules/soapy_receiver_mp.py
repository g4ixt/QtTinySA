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

Requires:
    pip install numpy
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
below were counted afterwards from the development transcript (23 handovers up to 2026-10-04, 10 more since), so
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
"""

RELEASE = 34
RELEASE_DATE = "2026-11-28"
__version__ = str(RELEASE)

import functools
import logging
import math
import multiprocessing
import queue
import time
from dataclasses import dataclass, field, replace
from typing import Any

import numpy as np

# ----------------------------------------------------------------------------------------------------------------
import pyfftw
import time
from PySide6.QtCore import QElapsedTimer
from modules.utility import Calc
# ----------------------------------------------------------------------------------------------------------------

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
MIN_FFT_SIZE = 256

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


def needed_fft_size(
    rbw_hz: float, sample_rate: float, beta: float = DEFAULT_KAISER_BETA, min_fft_size: int = MIN_FFT_SIZE
) -> int:
    """
    The power-of-two FFT length needed to achieve rbw_hz at sample_rate with a Kaiser window of this beta (see
    kaiser_enbw_factor()), with no upper limit applied. This is the one place that relationship is written down;
    everything else -- the cap check, which presets are usable, the layout -- is derived from it.
    """
    ideal = (sample_rate / rbw_hz) * kaiser_enbw_factor(beta)
    return max(min_fft_size, 1 << max(1, int(ideal - 1)).bit_length())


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
        achievable_rbw = (sample_rate / max_fft_size) * kaiser_enbw_factor(beta)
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
    segment_span_nominal_hz: float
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
    """
    fits = lambda rate: needed_fft_size(i.rbw, rate, i.beta) <= i.max_fft_size
    fitting = [r for r in i.presets if fits(r)]
    pool = fitting if i.auto_couple else list(i.presets)
    if i.sweep is not None:
        total = i.sweep[1] - i.sweep[0]
        wanted = choose_sweep_segmentation(total, i.presets)
        n, nominal, rate = choose_sweep_segmentation(total, pool) if pool else (1, 0.0, None)
        unconstrained = (wanted[0], wanted[2])
    elif i.span is None:  # no span asked for, so nothing to fall short of: the widest rate that fits, strict or not
        rate = max(fitting, default=None)
        n, nominal, unconstrained = 1, rate, (1, rate)
    else:
        wanted_rate = choose_sample_rate_for_span(i.span, i.presets)
        rate = max((r for r in pool if r <= wanted_rate), default=None)
        n, nominal, unconstrained = 1, rate, (1, wanted_rate)
    try:  # the single place a refusal is raised; with rate None nothing fits, and the smallest rate says why
        fft_size = calculate_fft_size(
            i.rbw, rate if rate is not None else min(i.presets), i.beta, max_fft_size=i.max_fft_size
        )
    except ValueError as exc:
        hint = "" if i.auto_couple or rate is None else f" {_AUTO_COUPLE_HINT}"  # only when auto-couple would help
        raise ValueError(f"{exc}{hint}") from exc
    return Layout(rate, fft_size, n, nominal, unconstrained)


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


def compute_segment_crop_bins(fft_size: int, sample_rate: float, segment_span_nominal_hz: float) -> int:
    """
    Number of bins to trim from each side of an internal segment boundary when stitching a composite sweep, so
    the result has a precisely predictable total length regardless of rounding. 0 if segments tile exactly with
    no overlap (sample_rate == segment_span_nominal_hz, the normal case when a sweep divides evenly into a
    preset rate).
    """
    excess_hz = sample_rate - segment_span_nominal_hz
    if excess_hz <= 0:
        return 0
    bin_spacing = sample_rate / fft_size
    return max(0, round((excess_hz / 2.0) / bin_spacing))


def composite_slice(index: int, num_segments: int, fft_size: int, crop_bins: int) -> tuple[int, int]:
    """
    The (lo, hi) bin range kept from segment `index` when stitching a composite sweep: crop_bins are trimmed only
    where a segment meets a neighbour, never from the outer edges of the whole sweep. A lone segment therefore
    keeps everything -- it has no neighbours (this used to be treated as "the first segment" and had its top edge
    trimmed, so a single-segment composite came out shorter than composite_size promised).
    """
    lo = 0 if index == 0 else crop_bins
    hi = fft_size if index == num_segments - 1 else fft_size - crop_bins
    return lo, hi


def compute_composite_size(fft_size: int, num_segments: int, crop_bins: int) -> int:
    """
    Total length of a composite spectrum built from num_segments segments of fft_size bins each, with crop_bins
    trimmed from each side of every internal (not outer) segment boundary. Reduces to fft_size when
    num_segments is 1, matching ordinary (non-sweep) single-capture mode.
    """
    if num_segments <= 1:
        return fft_size
    return num_segments * fft_size - (num_segments - 1) * 2 * crop_bins


# def compute_spectrum(iq: np.ndarray, window: np.ndarray) -> np.ndarray:
#     """Apply the (coherent-gain-normalized) window, FFT, and convert to dB: 20*log10(|FFT(iq*window)|/N)."""
#     windowed = iq * window
#     spectrum = np.fft.fftshift(np.fft.fft(windowed))
#     n = len(spectrum)
#     power = 20 * np.log10(np.abs(spectrum) / n + 1e-20)
#     return power.astype(np.float32)


# ----------------------------------------------------------------------------------------------------------------

def compute_fft(fft_object, fft_input, fft_output, iq: np.ndarray, window: np.ndarray) -> np.ndarray:
    """Apply the (coherent-gain-normalized) window, compute FFT, shift and """
    
    # Pass windowed data into the (memory-aligned) pyfftw input buffer
    fft_input[:] = iq * window
    
    # Execute the pre-planned FFT 
    fft_object()
    
    # Calculate the abs magintude squared (signal power) and shift it so 0 Hz is at centre.  
    fft = np.abs(fft_output)
    fft_shifted = np.fft.fftshift(fft)
    fft_size = len(fft_output)
    power = (fft_shifted / fft_size + 1e-20) ** 2
    
    return power

# ----------------------------------------------------------------------------------------------------------------

def compute_power(fft, fft_size):
    power = fft / fft_size
    powerdB = 10 * np.log10(fft)
    return powerdB.astype(np.float32)

# ----------------------------------------------------------------------------------------------------------------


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
            f"FFT size {self._s['fft_size']}, Kaiser beta {self._s['kaiser_beta']:.2f} "
            f"(soapy_receiver_mp release {RELEASE})",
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
            window = make_window(fft_size, self._s["kaiser_beta"])
            read_buf = np.zeros(fft_size, dtype=np.complex64)
            sample_rate = self._s["sample_rate"]

            if self._s.get("sweep_active"):
                self._run_sweep_loop(fft_size, window, read_buf, sample_rate)
            else:
                self._run_single_loop(fft_size, window, read_buf, sample_rate)
        except Exception as exc:
            # Without this the exception would escape run() and the parent would only ever learn that the worker
            # stopped -- the reason would go to the child's stderr, which an application typically never sees.
            logger.exception("Acquisition loop crashed")
            self._event_queue.put(("error", f"Acquisition loop crashed: {exc!r}"))
        finally:
            self._close_device()
            self._event_queue.put(("status", "SoapySDR receiver process stopped"))
            self._finished_event.set()

    # def _capture_block(self, fft_size: int, window: np.ndarray, read_buf: np.ndarray) -> np.ndarray | None:
    #     """
    #     Fill read_buf with fft_size IQ samples via readStream(), apply software DC removal if configured, and
    #     return the computed power spectrum (before calibration correction or any sweep-mode cropping). Returns
    #     None on timeout, an unrecoverable readStream error, or if stop_event fires mid-read -- callers should
    #     treat None as "skip this capture, try again" (or, in composite sweep mode, "discard this whole cycle").
    #     """
    #     n_collected = 0
    #     timed_out = False
    #     while n_collected < fft_size:
    #         sr = self._device.readStream(
    #             self._rx_stream, [read_buf[n_collected:]], fft_size - n_collected, timeoutUs=200_000,
    #         )
    #         if sr.ret > 0:
    #             n_collected += sr.ret
    #         elif sr.ret == SoapySDR.SOAPY_SDR_TIMEOUT:
    #             timed_out = True
    #             break
    #         elif sr.ret == SoapySDR.SOAPY_SDR_OVERFLOW:
    #             logger.debug("SoapySDR overflow, continuing")
    #             continue
    #         else:
    #             self._event_queue.put(("error", f"SoapySDR readStream error: {sr.ret}"))
    #             timed_out = True
    #             break
    #         if self._stop_event.is_set():
    #             return None

    #     if self._stop_event.is_set() or timed_out or n_collected < fft_size:
    #         return None

    #     iq = read_buf.copy()
    #     if self._s["dc_offset_mode"] in ("software", "both"):
    #         iq = iq - np.mean(iq)
    #     return compute_spectrum(iq, window)


# ----------------------------------------------------------------------------------------------------------------

    def _capture_block(self, fft_object, fft_input, fft_output, fft_size: int,
                       window: np.ndarray, read_buf: np.ndarray) -> np.ndarray | None:
        """
        Fill read_buf with fft_size IQ samples via readStream(), apply software DC removal if configured, and
        return the computed power spectrum (before calibration correction or any sweep-mode cropping). Returns
        None on timeout, an unrecoverable readStream error, or if stop_event fires mid-read -- callers should
        treat None as "skip this capture, try again" (or, in composite sweep mode, "discard this whole cycle").
        """
        n_collected = 0
        timed_out = False
        while n_collected < fft_size:
            sr = self._device.readStream(
                self._rx_stream, [read_buf[n_collected:]], fft_size - n_collected, timeoutUs=200_000,
            )
            if sr.ret > 0:
                n_collected += sr.ret
            elif sr.ret == SoapySDR.SOAPY_SDR_TIMEOUT:
                timed_out = True
                break
            elif sr.ret == SoapySDR.SOAPY_SDR_OVERFLOW:
                logger.debug("SoapySDR overflow, continuing")
                continue
            else:
                self._event_queue.put(("error", f"SoapySDR readStream error: {sr.ret}"))
                timed_out = True
                break
            if self._stop_event.is_set():
                return None

        if self._stop_event.is_set() or timed_out or n_collected < fft_size:
            return None
          
        if self._s["dc_offset_mode"] in ("software", "both"):
           # Direct in-place subtraction preserves memory block
           read_buf -= np.mean(read_buf)
        
        # return compute_spectrum(fft_object, fft_input, fft_output, read_buf, window, fft_size)
        return compute_fft(fft_object, fft_input, fft_output, read_buf, window)


# ----------------------------------------------------------------------------------------------------------------

    def _emit(self, freqs: np.ndarray, power: np.ndarray) -> None:
        """Queue one (freqs, power, timestamp, port_in_use) item -- to calibration_queue while the TSG is
        active, data_queue otherwise. Shared by both the single-capture and sweep loops."""
        out = (freqs, power, time.time(), self._s.get("port_in_use"))
        target = self._calibration_queue if self._tsg_active else self._data_queue
        try:
            target.put(out)
        except Exception:
            logger.exception("Failed to enqueue spectrum data")

    # def _run_single_loop(
    #     self, fft_size: int, window: np.ndarray, read_buf: np.ndarray, sample_rate: float
    # ) -> None:
    #     """Ordinary single-frequency acquisition: one capture per iteration at self._s["center_freq"], which
    #     may change live between iterations (see set_center_frequency())."""
    #     center_freq = self._s["center_freq"]
    #     freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + center_freq
    #     freqs = freqs.astype(np.float64)

    #     while not self._stop_event.is_set():
    #         self._drain_commands()

    #         if self._s["center_freq"] != center_freq:
    #             center_freq = self._s["center_freq"]
    #             freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + center_freq
    #             freqs = freqs.astype(np.float64)

    #         if self._device is None or self._rx_stream is None:
    #             time.sleep(IDLE_POLL_INTERVAL_S)
    #             continue

    #         power = self._capture_block(fft_size, window, read_buf)
    #         if power is None:
    #             continue

    #         cal_freqs = self._s.get("cal_freqs_hz")
    #         cal_offsets = self._s.get("cal_offsets_db")
    #         if cal_freqs is not None and cal_offsets is not None:
    #             power = power - np.interp(freqs, cal_freqs, cal_offsets).astype(np.float32)

    #         self._emit(freqs, power)

    # ----------------------------------------------------------------------------------------------------------------

    def _run_single_loop(self, fft_size: int, window: np.ndarray, read_buf: np.ndarray, sample_rate: float) -> None:
        """Ordinary single-frequency acquisition: one capture per iteration at self._s["center_freq"], which
        may change live between iterations (see set_center_frequency())."""
        
        center_freq = self._s["center_freq"]
        freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + center_freq
        freqs = freqs.astype(np.float64)
        
        # Allocate SIMD-aligned memory buffers
        fft_input = pyfftw.empty_aligned(fft_size, dtype='complex64')
        fft_output = pyfftw.empty_aligned(fft_size, dtype='complex64')

        # Create a re-usable FFT plan
        # 'FFTW_MEASURE' spends a few seconds upfront to find the fastest algorithm for the CPU
        logging.info("Planning FFT... may take a few seconds...")

        fft_object = pyfftw.FFTW(fft_input, fft_output, direction='FFTW_FORWARD', flags=('FFTW_MEASURE',), threads=1)
        # Should match threads to CPU core count but threads > 1 is much slower, especially for small FFT size
        
        # set-up for averaging and performance logging
        running_sum = np.zeros(fft_size, dtype=np.float32)
        counter = 0 
        update_nS = 50 * 1e6
        ref_nS = time.perf_counter_ns()  # lower overhead than a QElapsedTimer
        info_count = 0
        
        while not self._stop_event.is_set():
            self._drain_commands()

            if self._s["center_freq"] != center_freq:
                center_freq = self._s["center_freq"]
                freqs = np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + center_freq
                freqs = freqs.astype(np.float64)
                
                # reset the averaging
                running_sum.fill(0.0)
                counter = 0
                #

            if self._device is None or self._rx_stream is None:
                time.sleep(IDLE_POLL_INTERVAL_S)
                continue

            # capture the FFT and convert to power units
            power = self._capture_block(fft_object, fft_input, fft_output, fft_size, window, read_buf)
            
            if power is None:
                continue
            
            # update the fft running sum
            running_sum += power
            counter += 1

            # calculate the average power and put it into the queue if a reading is due, otherwise loop
            elapsed = time.perf_counter_ns() - ref_nS
            if elapsed >= update_nS:  # this needs to be related to, or equal to, 'interval'
                ref_nS = time.perf_counter_ns()

                # calculate a running average of the FFT absolute magnitude squared (not power in dB)
                averaged_fft = running_sum / counter
                sub_freq, sub_power = Calc.resample_spectrum(freqs, averaged_fft)
                
                # convert linear power to dB
                power = compute_power(sub_power, Calc.graph_points)
                
                # if calibrated, convert to dBm using the calibration table
                cal_freqs = self._s.get("cal_freqs_hz")
                cal_offsets = self._s.get("cal_offsets_db")
                if cal_freqs is not None and cal_offsets is not None:
                    power = power - np.interp(sub_freq, cal_freqs, cal_offsets).astype(np.float32)
                
                # self._emit(freqs, power)
                # self._emit(freqs, averaged_fft)
                self._emit(sub_freq, power)
                running_sum.fill(0.0)

                # temporary performance logging
                info_count += 1
                if info_count > 20:
                    logging.info(f'{counter} measurement avg = {round(elapsed * 1e-6 / counter, 2)}mS')
                    info_count = 0
                # temporary performance logging

                counter = 0
            
                # if power is None:
                if averaged_fft is None:
                    logging.info("FFT is None")
                    continue
              
# ----------------------------------------------------------------------------------------------------------------


    def _run_sweep_loop(
        self, fft_size: int, window: np.ndarray, read_buf: np.ndarray, sample_rate: float
    ) -> None:
        """
        Multi-segment sweep: repeatedly steps through every segment's center frequency, capturing one block per
        segment. Segment layout (centers, per-segment frequency axes, crop amount for composite mode) is fixed
        for the lifetime of a configured sweep -- live retuning isn't supported while sweeping, so none of this
        needs to be recomputed mid-loop the way the single-capture path's freqs axis does.

        The one exception: if the LO can't lock at a segment's planned center and _apply_frequency() retunes
        nearby instead, that segment's bins are labeled with the frequency actually tuned (so its axis stays
        truthful) and a status message is queued. In composite mode the array length is still exactly
        composite_size (the crop is a fixed bin count), but seam tiling is no longer guaranteed perfect at that
        segment's edges: if the retune offset exceeds the overlap margin there, the stitched frequency axis can
        show a small gap or a tiny backward step at that seam. Accepted deliberately -- discarding the whole
        cycle instead would mean a persistently unlockable frequency never produces any composite output.
        """
        start_hz = self._s["sweep_start_hz"]
        num_segments = self._s["num_segments"]
        segment_span_nominal = self._s["segment_span_nominal_hz"]
        output_mode = self._s["sweep_output_mode"]
        crop_bins = compute_segment_crop_bins(fft_size, sample_rate, segment_span_nominal)

        segment_centers = [start_hz + segment_span_nominal * (i + 0.5) for i in range(num_segments)]
        segment_freqs = [
            (np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + c).astype(np.float64)
            for c in segment_centers
        ]

        while not self._stop_event.is_set():
            composite_power_parts: list[np.ndarray] = []
            composite_freqs_parts: list[np.ndarray] = []
            cycle_ok = True

            for i, center_freq in enumerate(segment_centers):
                if self._stop_event.is_set():
                    return
                self._drain_commands()

                if self._device is None or self._rx_stream is None:
                    time.sleep(IDLE_POLL_INTERVAL_S)
                    cycle_ok = False
                    continue

                actual_center = self._apply_frequency(center_freq)
                if actual_center is None:
                    cycle_ok = False  # tuning failed even after retries -- treat like any other failed capture
                    continue
                power = self._capture_block(fft_size, window, read_buf)
                if power is None:
                    cycle_ok = False
                    continue

                if actual_center == center_freq:
                    freqs = segment_freqs[i]
                else:
                    # The LO couldn't lock at the planned center and retuned nearby (see _apply_frequency()):
                    # label this segment's bins with the frequency actually tuned, not the one planned.
                    freqs = (
                        np.fft.fftshift(np.fft.fftfreq(fft_size, d=1.0 / sample_rate)) + actual_center
                    ).astype(np.float64)
                cal_freqs = self._s.get("cal_freqs_hz")
                cal_offsets = self._s.get("cal_offsets_db")
                if cal_freqs is not None and cal_offsets is not None:
                    power = power - np.interp(freqs, cal_freqs, cal_offsets).astype(np.float32)

                if output_mode == "segments":
                    self._emit(freqs, power)
                elif cycle_ok:
                    lo, hi = composite_slice(i, num_segments, fft_size, crop_bins)
                    composite_freqs_parts.append(freqs[lo:hi])
                    composite_power_parts.append(power[lo:hi])

            if output_mode == "composite" and cycle_ok and composite_power_parts and not self._stop_event.is_set():
                self._emit(np.concatenate(composite_freqs_parts), np.concatenate(composite_power_parts))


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
        """Single-capture span in Hz, rounded up to a preset sample rate. Ends any sweep. See plan_layout()."""
        self._check_idle("span")
        return self._change(span=float(span_hz), sweep=None)

    def set_sweep(self, start_hz: float, stop_hz: float, output_mode: str = "segments") -> str | None:
        """
        Configure a multi-segment sweep from start_hz to stop_hz, for spans wider than any single preset sample
        rate can capture in one block (and usable for any span: one segment is just a single capture). The
        segments are planned by choose_sweep_segmentation() -- fewest segments, or one preset tier finer if that
        fits the span better -- restricted, while auto-couple is on, to the sample rates at which the RBW is
        achievable (see plan_layout()). The sweep retunes between segments and either emits each segment
        separately (output_mode="segments", the default -- closer to how a normal swept-tuned spectrum analyzer
        behaves) or stitches them into one fixed-length composite spectrum per full sweep cycle
        (output_mode="composite").

        set_rbw() may come before or after this; the layout is the same either way. Query num_segments,
        segment_span_hz, fft_size and (for composite mode) composite_size after both, to size things on your side
        before start() -- all of them are pure functions of the current settings and need no running worker.

        Segments mode: each data_queue item is one full captured segment (freqs, power, timestamp, port_in_use),
        the same 4-tuple shape as always -- including a small amount of overlap at segment edges if the chosen
        sample rate is wider than the nominal per-segment slice, since each segment's own freqs array already
        shows where it sits, so no extra fields are needed to place it. If one segment's capture times out in a
        given cycle, the others are still emitted; composite mode instead drops that whole cycle's composite
        rather than emit a short array (see _run_sweep_loop()).

        Composite mode: segments are cropped at internal boundaries before concatenating, so the composite's
        length is fixed and known ahead of time regardless of rounding; the outer edges of the first and last
        segment are left uncropped, so the composite's actual frequency coverage (see
        composite_frequency_range_hz) is very slightly wider than [start_hz, stop_hz], never narrower.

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
        logging.info(f'offset tuning {offset_hz}')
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
        Length of the stitched array a composite-mode sweep emits. Computed the same way regardless of which
        output_mode set_sweep() was actually given -- it tells you what a composite WOULD be even while
        "segments" mode is configured, which is occasionally useful (e.g. deciding whether to switch modes) but
        is NOT the length of what you'll actually receive from data_queue in segments mode.

        In "segments" mode, every item received is a full, uncropped single segment -- always exactly fft_size
        long, never composite_size. The two are not related by a simple division (composite_size has every
        internal-boundary overlap removed; segments don't), so don't derive one from the other -- use fft_size
        directly for segment length, composite_size only when output_mode="composite".

        Reduces to fft_size when num_segments is 1 (no sweep configured), since there's nothing to crop/stitch.
        Pure function of current settings -- safe to query before start(), so you can size a display buffer
        ahead of time regardless of which mode you're using.
        """
        layout = self._layout
        crop_bins = compute_segment_crop_bins(layout.fft_size, layout.sample_rate, layout.segment_span_nominal_hz)
        return compute_composite_size(layout.fft_size, layout.num_segments, crop_bins)

    @property
    def composite_frequency_range_hz(self) -> tuple[float, float] | None:
        """
        Actual frequency coverage of a composite-mode sweep's output -- slightly wider than the requested
        [start_hz, stop_hz] passed to set_sweep(), since the outer edges of the first/last segment are left
        uncropped rather than clipped. None if no sweep is configured.

        Computed directly from the first/last segment's own uncropped outer bin, matching exactly what the
        worker actually emits -- not reconstructed via crop_bins*bin_spacing, which would disagree with it by a
        rounding error (crop_bins is a rounded integer bin count; the true half-width excess,
        (sample_rate - segment_span_nominal_hz)/2, generally isn't a whole number of bins). The lower and upper
        edges also aren't symmetric around each endpoint's own center: fftshift(fftfreq(...)) for an even-length
        FFT runs from exactly -sample_rate/2 up to +sample_rate/2 - bin_spacing (one bin short), since there's
        one more negative-frequency bin than positive by convention -- confirmed empirically, not just derived.
        """
        if self._inputs.sweep is None:
            return None
        start_hz, stop_hz = self._inputs.sweep
        layout = self._layout
        bin_spacing = layout.sample_rate / layout.fft_size
        half_excess_hz = (layout.sample_rate - layout.segment_span_nominal_hz) / 2.0
        return (start_hz - half_excess_hz, stop_hz + half_excess_hz - bin_spacing)

    @property
    def segment_centers_hz(self) -> list[float]:
        """Center frequency of each segment in a configured sweep; [center_freq] outside of sweep mode."""
        if self._inputs.sweep is None:
            return [self._center_freq]
        start_hz = self._inputs.sweep[0]
        nominal_hz = self._layout.segment_span_nominal_hz
        return [start_hz + nominal_hz * (i + 0.5) for i in range(self._layout.num_segments)]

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
            "center_freq": self._center_freq,
            "sweep_active": self._inputs.sweep is not None,
            "sweep_start_hz": self._inputs.sweep[0] if self._inputs.sweep else None,
            "sweep_stop_hz": self._inputs.sweep[1] if self._inputs.sweep else None,
            "num_segments": self._layout.num_segments,
            "segment_span_nominal_hz": self._layout.segment_span_nominal_hz,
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
        The currently computed FFT size, as last set by set_rbw() -- or the constructor's default if set_rbw()
        hasn't been called yet. This is the length of each individual capture: every data_queue item outside of
        sweep mode, and every segment in "segments" sweep mode -- but NOT a composite-mode sweep's output, which
        is composite_size instead (see its docstring for why the two aren't simply related by num_segments).
        Purely a parent-side computed value; safe to read at any time, including before start() is ever called,
        since it never depends on the worker process being alive.
        """
        return self._layout.fft_size
