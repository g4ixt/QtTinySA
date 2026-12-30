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
spectrum_helpers.py

Qt-free helpers for the SDR spectrum path. They are in their own small file on purpose: a receiver worker process
imports them, and a worker has no use for Qt. QtTinySA uses Qt a lot elsewhere, but importing it costs about 50 ms
and 13 MB for every worker start (measured), and it would also tie the receiver module to the layout of the rest
of the program. Nothing here touches a device.

  FftEngine          The forward FFT of one fixed size, giving |X|^2. Uses pyfftw (4-5x faster than numpy at the sizes
                     used here) when it is installed, and numpy otherwise.
  resample_to_graph  Squeezes a spectrum into the fixed GRAPH_POINTS width of the graph by peak detection.
  GRAPH_POINTS       The width of the graph in points. Every spectrum length the receiver produces is a multiple of it.
  FFT_BACKEND        "pyfftw" or "numpy": which FFT is in use.
"""

import numpy as np

try:
    import pyfftw
except ImportError:  # numpy's FFT is used instead, at a cost in speed
    pyfftw = None

GRAPH_POINTS = 1024
FFT_BACKEND = "pyfftw" if pyfftw is not None else "numpy"


class FftEngine:
    """
    The forward FFT of one fixed size, returning the power |X|^2 of the windowed input.

    With pyfftw the plan is made with FFTW_ESTIMATE. FFTW_MEASURE would pick a slightly faster plan, but takes 1 s at
    65,536 points and 4.7 s at 262,144 on every start, to save only 3-13% per capture; FFTW_ESTIMATE plans in well under
    a millisecond. One thread is used: more is slower at these sizes.
    """

    def __init__(self, fft_size: int, window: np.ndarray):
        self.fft_size = fft_size
        self.window = window
        self.backend = "pyfftw" if pyfftw is not None else "numpy"
        self._power = np.empty(fft_size, dtype=np.float32)
        self._scratch = np.empty(fft_size, dtype=np.float32)
        if pyfftw is not None:
            self._in = pyfftw.empty_aligned(fft_size, dtype="complex64")
            self._out = pyfftw.empty_aligned(fft_size, dtype="complex64")
            self._plan = pyfftw.FFTW(
                self._in, self._out, direction="FFTW_FORWARD", flags=("FFTW_ESTIMATE",), threads=1
            )

    def power(self, iq: np.ndarray) -> np.ndarray:
        """
        |FFT(iq * window)|^2: unshifted, and not scaled by the FFT size. The array returned is reused, so use it before
        the next call.
        """
        if pyfftw is not None:
            np.multiply(iq, self.window, out=self._in)
            self._plan()
            spectrum = self._out
        else:
            spectrum = np.fft.fft(iq * self.window)
        np.multiply(spectrum.real, spectrum.real, out=self._power)
        np.multiply(spectrum.imag, spectrum.imag, out=self._scratch)
        self._power += self._scratch
        return self._power


def resample_to_graph(
    freqs: np.ndarray, power: np.ndarray, points: int = GRAPH_POINTS
) -> tuple[np.ndarray, np.ndarray]:
    """
    Squeeze a spectrum into exactly `points` samples by peak detection: each output sample is the strongest input sample
    of its block, and its frequency is that sample's own frequency. A narrow carrier therefore keeps its true height and
    place however far the spectrum is squeezed.

    len(power) must be a multiple of `points`, which every length the receiver produces is. That is what makes this
    exact -- blocks are all the same size, so there is no interpolation and no uneven block to get wrong. (A spectrum
    that is not a multiple would have to be interpolated, and measured peaks then come out up to 0.84 dB low.)

    Missing values (NaN in power) are ignored: a block holding any real value takes its strongest, and a block that is
    entirely missing comes out as NaN. Returns int64 frequencies (Hz) and float32 power, both `points` long.
    """
    n = len(power)
    if len(freqs) != n:
        raise ValueError(f"freqs and power must be the same length, got {len(freqs)} and {n}")
    if n == 0 or n % points:
        raise ValueError(f"spectrum length {n} is not a multiple of {points}")
    blocks = power.reshape(points, n // points)
    strongest = np.where(np.isnan(blocks), -np.inf, blocks).argmax(axis=1)  # NaN can never win; first maximum on a tie
    position = np.arange(points) * (n // points) + strongest
    return np.round(freqs[position]).astype(np.int64), power[position].astype(np.float32)
