"""Logika sensor IR array (murni numpy/Python, bisa diuji tanpa ROS)."""
import math

# Posisi lateral lima sensor (m), urut kiri -> kanan; +Y = kiri (sama dengan config/ir_array.yaml).
SENSOR_Y = (0.040, 0.020, 0.000, -0.020, -0.040)
SENSOR_NAMES = ('left_outer', 'left_inner', 'center', 'right_inner', 'right_outer')
ADC_MAX = 4095.0


def sensor_pixels(width, height, fov, cam_height, positions=SENSOR_Y):
    """Posisi piksel tiap sensor pada kamera virtual yang menghadap lurus ke bawah.

    Pada citra: atas = depan robot, kanan = kanan robot. Kembalikan
    (daftar kolom, baris, meter per piksel).
    """
    m_per_px = 2.0 * cam_height * math.tan(fov / 2.0) / width
    cols = [width / 2.0 - y / m_per_px for y in positions]
    return cols, height / 2.0, m_per_px


def sample_sensors(gray, cols, row, radius=4):
    """Rata-rata nilai abu-abu (0..255) di sekitar tiap sensor; di luar citra dianggap putih."""
    r0 = int(round(row))
    values = []
    for col in cols:
        c0 = int(round(col))
        patch = gray[max(r0 - radius, 0):r0 + radius + 1, max(c0 - radius, 0):c0 + radius + 1]
        values.append(float(patch.mean()) if patch.size else 255.0)
    return values


def gray_to_adc(gray_values):
    """Skala 0..255 -> 0..4095 (terang = nilai tinggi, seperti pantulan pada permukaan putih)."""
    return [v / 255.0 * ADC_MAX for v in gray_values]


def darkness(values, white, black):
    """0 = permukaan terang, 1 = garis gelap.

    `white` dan `black` adalah nilai mentah sensor di atas permukaan terang/garis. Bila sensor
    Anda bernilai tinggi di atas garis hitam, cukup isi black > white; rumus tetap berlaku.
    """
    span = black - white
    if abs(span) < 1e-9:
        return [0.0] * len(values)
    return [min(1.0, max(0.0, (v - white) / span)) for v in values]


def line_error(dark, positions=SENSOR_Y, min_signal=0.25):
    """Posisi garis -1 (kiri) .. +1 (kanan); None bila sinyal garis terlalu lemah."""
    total = sum(dark)
    if total < min_signal:
        return None
    half = max(abs(y) for y in positions)
    return sum(-y / half * d for y, d in zip(positions, dark)) / total
