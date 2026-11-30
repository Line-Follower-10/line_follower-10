"""Deteksi garis dari citra abu-abu (murni numpy, bisa diuji tanpa ROS)."""
import numpy as np


def find_line(gray, threshold=80, roi_top_ratio=0.4, min_area=150.0):
    """Cari garis gelap pada citra abu-abu.

    Hanya baris di bawah `roi_top_ratio * tinggi` yang dipakai (bagian dekat robot).
    Kembalikan (error, cx, cy) dengan error ternormalisasi -1 (kiri) .. +1 (kanan),
    atau None bila piksel garis kurang dari `min_area`.
    """
    height, width = gray.shape[:2]
    top = int(height * roi_top_ratio)
    mask = gray[top:, :] < threshold
    if int(mask.sum()) < min_area:
        return None
    ys, xs = np.nonzero(mask)
    cx = float(xs.mean())
    cy = float(ys.mean()) + top
    error = (cx - width / 2.0) / (width / 2.0)
    return error, cx, cy
