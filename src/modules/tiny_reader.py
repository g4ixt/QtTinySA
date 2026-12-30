#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Sun Nov 22 16:59:47 2026

@author: ian
"""
import queue
import threading
import time
import logging
import numpy as np
from modules.utility import Calc

logger = logging.getLogger(__name__)

class TinySAReader:
    """Thin controller matching the new SoapySDR wrapper interface (swaps cleanly to mp.Process later)."""
    TINYSA_PACKET = np.dtype([('marker', 'u1'), ('val', '<u2')])
    
    def __init__(self, usb, startF, stopF, points, scale, interval_ms=50, loop=True):
        self.data_queue = queue.Queue()
        self.event_queue = queue.Queue()
        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=_tinysa_reader_worker,
                                        args=(usb, self._stop_event, self.data_queue, self.event_queue,
                                              startF, stopF, points, scale, interval_ms, loop), daemon=True)

    def start(self):
        self._worker.start()

    def stop(self):
        self._stop_event.set()

    def wait(self, timeout=2):
        self._worker.join(timeout=timeout)

PACKET_DTYPE = np.dtype([('marker', 'u1'), ('val', '<u2')])

def _tinysa_reader_worker(usb, stop_event, data_queue, event_queue, startF, stopF,
                          points, scale, interval_ms=50, loop=True):
    """
    - Uses in-place NumPy buffers to minimize CPU load and memory allocations.
    - Averages fast scans in linear power over `interval_ms`.
    - Emits partial scans every `interval_ms` during slow sweeps.
    """
    points = int(points)
    startF = int(startF)
    stopF = int(stopF)
    interval_s = interval_ms / 1000.0

    freq = np.linspace(startF, stopF, points, dtype=np.int64)
    levl_db = np.full(points, -140.0, dtype=np.float32)
    linear_sum = np.zeros(points, dtype=np.float64)

    # Pre-allocate scratch buffer and scalar constants to avoid per-sweep allocations
    work_f64 = np.empty(points, dtype=np.float64)
    INV_32 = np.float32(1.0 / 32.0)
    SCALE_F32 = np.float32(scale)

    completed_scans = 0
    rx_buf = bytearray()
    point_indx = 0
    first_run = True

    def send_to_queue(linear_data, is_complete):
        out_freq, out_linear = Calc.resample_spectrum(freq, linear_data)
        out_db = np.round(10.0 * np.log10(np.maximum(out_linear, 1e-20)), 2).astype(np.float32)
        data_queue.put((out_freq, out_db, is_complete))

    try:
        # Start the scan on the tinySA
        usb.timeout = 1.0
        usb.reset_input_buffer()
        mode = 3 if loop else 1
        cmd = f'scanraw {startF} {stopF} {points} {mode}\r'.encode()
        usb.write(cmd)
        header = usb.read_until(cmd + b'\n{')
        if not header.endswith(cmd + b'\n{'):
            raise RuntimeError(f'No scanraw header from tinySA (got {header!r})')

        # Short blocking timeout: returns immediately when bytes arrive on Linux/Windows/macOS,
        # or sleeps up to 20ms at 0% CPU when waiting on slow sweeps
        usb.timeout = 0.02
        last_emit = time.perf_counter()

        while not stop_event.is_set():
            # Re-issue command each sweep only if firmware doesn't support loop=3
            if not first_run and not loop and point_indx == 0:
                usb.write(cmd)
                usb.read_until(cmd + b'\n{')

            # Grab all waiting bytes in one syscall, or block up to 20ms for at least 1 byte
            chunk = usb.read(max(1, usb.in_waiting))
            if chunk:
                rx_buf.extend(chunk)

            # Check for screen touch / jog button ('}')
            if rx_buf.startswith(b'}'):
                event_queue.put(('Info', 'screen touched or jog button pressed'))
                break

            # Unpack as many complete 3-byte points as available up to the end of this sweep
            needed = points - point_indx
            available = min(len(rx_buf) // 3, needed)

            if available > 0:
                n_bytes = available * 3
                packets = np.frombuffer(rx_buf[:n_bytes], dtype=PACKET_DTYPE)
                del rx_buf[:n_bytes]

                if np.any(packets['marker'] == ord('}')):
                    event_queue.put(('Info', 'screen touched or jog button pressed'))
                    break

                # Unpack directly into the target slice of levl_db (zero temporary arrays)
                target = levl_db[point_indx : point_indx + available]
                np.copyto(target, packets['val'])
                np.multiply(target, INV_32, out=target)
                np.subtract(target, SCALE_F32, out=target)
                point_indx += available

            # Check if a full sweep has just finished
            if point_indx == points:
                if loop:
                    # Wait until the 2-byte '}{' end-of-sweep marker arrives
                    while len(rx_buf) < 2 and not stop_event.is_set():
                        more = usb.read(2 - len(rx_buf))
                        if more:
                            rx_buf.extend(more)
                    if stop_event.is_set():
                        break
                    if bytes(rx_buf[:2]) != b'}{':
                        raise RuntimeError('tinySA display out of sync (missing }{ marker)')
                    del rx_buf[:2]

                # Convert dBm -> linear power in-place using work_f64 and accumulate
                np.multiply(levl_db, 0.1, out=work_f64)
                np.power(10.0, work_f64, out=work_f64)
                np.add(linear_sum, work_f64, out=linear_sum)

                completed_scans += 1
                point_indx = 0
                first_run = False

            # Check if the update interval has expired
            now = time.perf_counter()
            if (now - last_emit) >= interval_s:
                if completed_scans > 0:
                    # Fast sweeps: send the linear average of completed sweeps so far
                    np.divide(linear_sum, completed_scans, out=work_f64)
                    send_to_queue(work_f64, True)
                    linear_sum.fill(0.0)
                    completed_scans = 0
                    last_emit = now
                elif point_indx > 0:
                    # Slow sweep: send partial trace so graph updates live
                    np.multiply(levl_db, 0.1, out=work_f64)
                    np.power(10.0, work_f64, out=work_f64)
                    send_to_queue(work_f64, False)
                    last_emit = now

    except Exception as exc:
        logger.exception('tinySA reader error')
        event_queue.put(('Critical', str(exc)))
        data_queue.put((None, None, None))  # wake consumer immediately on error

    finally:
        try:
            usb.write(b'abort\r')
            usb.read_until(b'ch> ')  # leaves tinySA cleanly at prompt for next config command or scanraw
            usb.reset_input_buffer()
        except Exception:
            pass
