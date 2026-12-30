#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright 2026 Ian Jefferson G4IXT
# SPDX-License-Identifier: GPL-3.0-or-later

"""
Created on Mon Jan 12 11:23:46 2026
@author: ian

Helper functions

"""
import os
import sys
import logging
import numpy as np
from PySide6.QtCore import QObject
from PySide6.QtWidgets import QButtonGroup, QDialog

FREQ_UNIT = {'Hz':1, 'kHz':1e3, 'MHz':1e6, 'GHz':1e9}

logger = logging.getLogger(__name__)

class Calc():
    
    # specification for waterfall, 3D graph and spectrum graph fixed pixel width
    graph_points = 1024

    @staticmethod
    def precision(frequencies, spotF):  # sets the marker indicated frequency precision
        span = frequencies[-1] - frequencies[0]
        HzPp = span / len(frequencies)  # Hz per point
        spotF = abs(spotF)  # delta markers can be 'negative' f
        if span > 0:
            if spotF < 1000:
                decimal = 0
            else:
                decimal = np.clip(int(np.log10(spotF)) - int(np.log10(HzPp)), 0, 6)  # number of decimals
                logger.debug(f'fPrecision: pF = {HzPp} dp = {decimal}')
        else:
            decimal = 6
        return decimal

    @staticmethod
    def unit(spotF):
        index = int(np.log10(abs(spotF)))
        suffix = ['Hz', 'Hz', 'Hz', 'kHz', 'kHz', 'kHz', 'MHz', 'MHz', 'MHz', 'GHz', 'GHz']
        multiple = [1, 1, 1, 1e3, 1e3, 1e3, 1e6, 1e6, 1e6, 1e9, 1e9]
        return suffix[index], multiple[index]

    @staticmethod
    def freq_from_string(freq_str):
        freq_tuple = freq_str.partition(' ')
        num = int(freq_tuple[0] or '0')
        unit = freq_tuple[2] or 'kHz'
        freq_hz = int(num * FREQ_UNIT[unit])
        return freq_hz

    @staticmethod
    def maxMin(frequencies, levels, limits):  # finds the signal max/min (indexes) for setting markers
        maskFreq = limits[0]
        high = limits[1]
        low = limits[2]
        threshold = limits[3]

        # mask outside high/low freq boundary and level threshold lines
        levels = np.ma.masked_where(frequencies > high, levels)
        levels = np.ma.masked_where(frequencies < low, levels)
        levels = np.ma.masked_where(levels <= threshold, levels)

        maxi = [np.argmax(levels)]  # the index of the highest peak in the masked readings array
        mini = [np.argmin(levels)]  # the index of the deepest minimum in the masked readings array
        nextMax = nextMin = levels
        for i in range(8):
            # mask frequencies around detected peaks and find the NEXT 8 highest/lowest peaks
            nextMax = np.ma.masked_where(np.abs(frequencies[maxi[-1]] - frequencies) < maskFreq, nextMax)
            maxi.append(np.argmax(nextMax))
            nextMin = np.ma.masked_where(np.abs(frequencies[mini[-1]] - frequencies) < maskFreq, nextMin)
            mini.append(np.argmin(nextMin))
        return (list(frequencies[maxi]), list(frequencies[mini]))

    @staticmethod
    def kaiser_attenuation(beta):
        """
        Calculate the side-lobe suppression (attenuation in dB) from the Kaiser beta parameter.
        """
        if beta <= 0.0:
            return 21.0  # Base case for a rectangular-like window
            
        # At beta = 0.5842*(29)**0.4 + 0.07886*(29) ≈ 2.7845, switch to the linear >50 dB equation.
        beta_switch = 0.5842 * (29)**0.4 + 0.07886 * (29)
        
        if beta > beta_switch:
            # Attenuation > 50 dB (Linear relationship) beta = 0.1102 * (A - 8.7)
            A = (beta / 0.1102) + 8.7
            return A
        else:
            # 21 <= Attenuation <= 50 dB
            # beta = 0.5842 * (A - 21)**0.4 + 0.07886 * (A - 21)
            # Let x = (A - 21)**0.2. Then: 0.07886*x^5 + 0.5842*x^2 - beta = 0
            coefficients = [0.07886, 0.0, 0.0, 0.5842, 0.0, -beta]
            roots = np.roots(coefficients)
            
            # We only care about the real, positive root
            real_root = roots[np.isreal(roots) & (roots > 0)].real
            
            if len(real_root) > 0:
                x_val = real_root[0]
                A = (x_val ** 5) + 21.0
                return A
            else:
                return 21.0


# N = 16384       # Number of FFT samples
# beta = 8.6      # Kaiser window parameter
# fs = 1e6        # Sample rate in Hz

# # Generate Kaiser window using NumPy
# w = np.kaiser(N, beta)

# # Calculate equivalent noise bandwidth
# enbw_bins = N * np.sum(w**2) / np.sum(w)**2
# enbw_hz = enbw_bins * fs / N

# # Correction to convert noise power to noise density in dB/Hz
# correction_db = 10 * np.log10(enbw_hz)


    @staticmethod
    def resample_spectrum(freq, levl):
        """
        Resamples 'freq' (Hz) and 'levl' to exact 1,024-element arrays.
        
        Parameters:
        - freq: 1D NumPy array of frequencies in Hz.
        - levl: 1D NumPy array of levels (in dBm if is_dBm=True, or linear power if is_dBm=False).
                  
        For SDR (pyFFTW): Pass raw linear squared magnitudes (np.abs(fft_shifted) ** 2)
                  
        Returns:
        - out_freq: 1,024-element array of peak-aligned frequencies (Hz).
        - out_levl: 1,024-element array of levels as linear Power
        """
        num_points = len(levl)
    
        # Convert tinySA dBm to linear power (mW) if interpolating is needed
        # (Skip conversion if num_points is already an exact multiple of Calc.graph_points)
        needs_interp = (num_points < Calc.graph_points) or (num_points % Calc.graph_points != 0)
    
        # Exact Match of 1,024 points
        if num_points == Calc.graph_points:
            out_freq = freq
            out_linear = levl
    
        # Upsample if < 1,024 points, e.g., 450 tinySA points.  [should we prevent SDR FFT < 1024 to avoid upsampling?]
        if num_points < Calc.graph_points:
            old_x = np.linspace(0, 1, num_points)
            new_x = np.linspace(0, 1, Calc.graph_points)
            
            out_freq = np.interp(new_x, old_x, freq)
            out_linear = np.interp(new_x, old_x, levl)
            
            logger.debug(f'upsample {num_points} to {Calc.graph_points}')
    
        # Downsample if > 1,024 points
        else:
            # If size is an exact Power-of-2 multiple (e.g., 16,384 SDR points)
            
            
            if num_points % Calc.graph_points == 0:
                work_freq = freq
                work_levl = levl
                factor = num_points // Calc.graph_points
    
            # If size is an odd point count (e.g., 1,521 tinySA points)
            # Stretch in linear power to the next multiple of 1,024 (e.g., 2,048) before downsampling
            else:

                logger.debug(f'downsample {num_points} to {Calc.graph_points}')

                factor = int(np.ceil(num_points / Calc.graph_points))
                aligned_size = factor * Calc.graph_points
                
                old_x = np.linspace(0, 1, num_points)
                aligned_x = np.linspace(0, 1, aligned_size)
                
                work_freq = np.interp(aligned_x, old_x, freq)
                work_levl = np.interp(aligned_x, old_x, levl)
    
            # Reshape into (1024, factor) blocks and extract peaks
            levl_matrix = work_levl.reshape(Calc.graph_points, factor)
            out_linear = levl_matrix.max(axis=1)
    
            # Find the exact column index of each peak within its block to identify freqs of peaks
            local_peak_idx = levl_matrix.argmax(axis=1)
            flat_peak_idx = (np.arange(Calc.graph_points) * factor) + local_peak_idx
            out_freq = work_freq[flat_peak_idx]
    
        out_levl = out_linear.astype(np.float32)
        out_freq = np.round(out_freq).astype(np.int64)  # Important: freq arrays must be int64 everywhere
    
        return out_freq, out_levl

class FakePortInfo():
    """Mimics serial.tools.list_ports_common.ListPortInfo using values supplied.  This code is from Claude ai"""

    def __init__(self, device, name=None, description="n/a", hwid="n/a",
                 vid=None, pid=None, serial_number=None, location=None,
                 manufacturer=None, product=None, interface=None):
        self.device = device
        self.name = name if name is not None else device.rsplit("/", 1)[-1]
        self.description = description
        self.hwid = hwid
        self.vid = vid
        self.pid = pid
        self.serial_number = serial_number
        self.location = location
        self.manufacturer = manufacturer
        self.product = product
        self.interface = interface

    def __str__(self):
        return "{} - {}".format(self.device, self.description)

    def __eq__(self, other):
        return isinstance(other, FakePortInfo) and self.device == other.device

    def __hash__(self):
        return hash(self.device)

    def __getitem__(self, index):
        return (self.device, self.description, self.hwid)[index]

def resource_path(filename: str) -> str:
    """Get resources path in a safe way to work on terminal AND in macOS app bundles."""
    if getattr(sys, 'frozen', False):
        base = sys._MEIPASS
    else:
        base = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(base, filename)


class Keypad:
    def __init__(self, dialog, one_button: bool = False):
        self._VALID_RBW = [200, 1000, 3000, 10000, 30000, 100000, 300000, 600000, 850000]
        self.dialog = dialog
        self.one_button = one_button
        self.num_text = ''
        self.display_text = ''
        self.freq_hz: int | None = None

         # Find button groups in the ui
        self.numb_group = self.dialog.ui.findChild(QButtonGroup, "numberGroup")
        self.ctrl_group = self.dialog.ui.findChild(QButtonGroup, "controlGroup")
        self.unit_group = self.dialog.ui.findChild(QButtonGroup, "unitGroup")

        # connect the button group signals
        self.numb_group.buttonClicked.connect(self._number_pressed)
        self.ctrl_group.buttonClicked.connect(self._control_pressed)
        self.unit_group.buttonClicked.connect(self._unit_pressed)

    def get_value(self, one_button: bool = None) -> tuple[str, int] | None:
        """
        Opens the keypad modally and returns (formatted_text, value_in_hz).
        Returns None if cancelled or closed.
        """        
        self._reset_state()
        if self.dialog.ui.exec() == QDialog.DialogCode.Accepted and self.freq_hz is not None:
            return (self.display_text, self.freq_hz)
        return None

    def _reset_state(self):
        self.num_text = ''
        self.display_text = ''
        self.freq_hz = None
        self.dialog.ui.frequency.setText('')
        self._set_inputs_enabled(True)
        
    def _number_pressed(self, button: QPushButton):
        numb = button.text()
        if numb == '<':
            self.num_text = self.num_text[:-1]
        elif self._is_valid_num(self.num_text + numb):
            self.num_text += numb

        if self.one_button and len(self.num_text) > 0:
            for btn in self.numb_group.buttons():
                btn.setEnabled(False)

        self.display_text = self.num_text
        self.dialog.ui.frequency.setText(self.display_text)

    def _unit_pressed(self, button: QPushButton):
        unit = button.text()
        if len(self.num_text) > 0 and self.num_text != '.':
            self._set_inputs_enabled(False)

            if unit == 'Hz':
                whole_num = self.num_text.partition('.')[0] or '0'
                self.freq_hz = int(whole_num)
                self.display_text = f"{whole_num} Hz"
            else:
                self.freq_hz = int(round(float(self.num_text) * FREQ_UNIT[unit]))
                self.display_text = f"{self.num_text} {unit}"

            self.dialog.ui.frequency.setText(self.display_text)

    def _control_pressed(self, button: QPushButton):
        ctrl = button.text()

        if ctrl == 'Clear':
            self._reset_state()
        elif ctrl == 'Enter':
            if self.num_text and self.num_text != '.':
                if self.freq_hz is None:
                    clean_num = self.num_text.partition('.')[0] or '0'
                    self.freq_hz = int(clean_num)
                    self.display_text = f"{clean_num} Hz" if not self.one_button else clean_num

                self.dialog.ui.accept()
            else:
                self._reset_state()

    def _set_inputs_enabled(self, enabled: bool):
        for btn in self.numb_group.buttons():
            btn.setEnabled(enabled)
        for btn in self.unit_group.buttons():
            btn.setEnabled(enabled)

    @staticmethod
    def _is_valid_num(numb_text: str) -> bool:
        if numb_text == '.':
            return True
        try:
            float(numb_text)
            return True
        except ValueError:
            return False


