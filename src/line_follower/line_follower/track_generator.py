"""Pembangkit lintasan line follower untuk Gazebo Classic (SDF 1.6).

Lintasan lurus/busur dibuat dari perintah 'turtle' sederhana:

  ('F', d)           garis lurus sepanjang d meter (digambar)
  ('G', d)           celah sepanjang d meter (tidak digambar -> garis putus-putus)
  ('T', derajat)     belok tajam di tempat (sudut siku), + = kiri
  ('A', derajat, r)  busur berjari-jari r meter, + = kiri, - = kanan

Titik awal selalu (0, 0) dan arah awal selalu +X, jadi robot cukup di-spawn di
(0, 0) untuk semua lintasan.
"""
import argparse
import math
import os

# Lebar garis hitam (m). Kisaran umum lomba sekitar 1,8-2,5 cm; cek buku peraturan lomba Anda.
LINE_WIDTH = 0.02
STEP = 0.04              # panjang segmen untuk busur (m)
LINE_THICKNESS = 0.002   # tebal visual garis (m)
TRACK_NAMES = ('oval', 'competition', 'figure8', 'flower')


def _build(commands):
    """Ubah perintah turtle menjadi daftar goresan (stroke) berisi titik (x, y)."""
    x = y = heading = 0.0
    strokes = []
    current = [(x, y)]
    for cmd in commands:
        op = cmd[0]
        if op in ('F', 'G'):
            x += cmd[1] * math.cos(heading)
            y += cmd[1] * math.sin(heading)
            if op == 'F':
                current.append((x, y))
            else:
                if len(current) > 1:
                    strokes.append(current)
                current = [(x, y)]
        elif op == 'T':
            heading += math.radians(cmd[1])
        elif op == 'A':
            angle = math.radians(cmd[1])
            radius = cmd[2]
            sign = 1.0 if angle > 0 else -1.0
            cx = x - sign * radius * math.sin(heading)
            cy = y + sign * radius * math.cos(heading)
            vx, vy = x - cx, y - cy
            n = max(2, int(math.ceil(abs(angle) * radius / STEP)))
            for k in range(1, n + 1):
                a = angle * k / n
                current.append((cx + vx * math.cos(a) - vy * math.sin(a),
                                cy + vx * math.sin(a) + vy * math.cos(a)))
            x, y = current[-1]
            heading += angle
        else:
            raise ValueError('perintah tidak dikenal: %r' % (cmd,))
    if len(current) > 1:
        strokes.append(current)
    return strokes


def _resample(points, step=STEP):
    """Ambil ulang titik kurva tertutup dengan jarak (panjang busur) seragam."""
    closed = list(points) + [points[0]]
    dist = [0.0]
    for p, q in zip(closed[:-1], closed[1:]):
        dist.append(dist[-1] + math.dist(p, q))
    total = dist[-1]
    n = max(8, int(round(total / step)))
    out = []
    j = 0
    for k in range(n):
        s = total * k / n
        while dist[j + 1] < s:
            j += 1
        f = (s - dist[j]) / (dist[j + 1] - dist[j])
        p, q = closed[j], closed[j + 1]
        out.append((p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])))
    return out

def _radius_at(points, i, k=3):
    """Jari-jari lingkaran melalui titik i-k, i, i+k (tak hingga bila lurus)."""
    a, b, c = points[i - k], points[i], points[(i + k) % len(points)]
    cross = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
    if cross < 1e-12:
        return float('inf')
    return math.dist(a, b) * math.dist(b, c) * math.dist(c, a) / (2.0 * cross)

def _normalize(points, straightest=False):
    """Putar/geser kurva tertutup agar mulai di (0, 0) menghadap +X.

    Titik awal: titik terendah, atau (straightest=True) titik yang paling lurus supaya
    garis di depan robot tetap terbaca oleh sensor IR yang sempit (+/- 4 cm).
    """
    n = len(points)
    if straightest:
        i0 = max(range(n), key=lambda i: _radius_at(points, i))
    else:
        i0 = min(range(n), key=lambda i: points[i][1])
    i0 = min(range(n), key=lambda i: points[i][1])
    ax, ay = points[i0]
    bx, by = points[(i0 + 1) % n]
    cx, cy = points[i0 - 1]
    heading = math.atan2(by - cy, bx - cx)
    c, s = math.cos(-heading), math.sin(-heading)
    out = []
    for k in range(n + 1):
        px, py = points[(i0 + k) % n]
        dx, dy = px - ax, py - ay
        out.append((dx * c - dy * s, dx * s + dy * c))
    return out


def _lemniscate(a=1.5, b=1.5, samples=4000):
    """Angka 8 (lemniscate Gerono); a == b memberi perpotongan 90 derajat."""
    pts = []
    for i in range(samples):
        t = 2.0 * math.pi * i / samples
        pts.append((a * math.sin(t), b * math.sin(t) * math.cos(t)))
    return pts


def _flower(radius=1.3, depth=0.16, petals=5, samples=4000):
    """Bunga 5 kelopak: r = R (1 + depth cos(petals t))."""
    pts = []
    for i in range(samples):
        t = 2.0 * math.pi * i / samples
        r = radius * (1.0 + depth * math.cos(petals * t))
        pts.append((r * math.cos(t), r * math.sin(t)))
        return [_normalize(_resample(_flower()), straightest=True)]


def _competition_commands():
    # Setengah putaran = 180 derajat, diulang dua kali -> lintasan pasti tertutup.
    rest = [
        ('T', 90),                   # tikungan siku 90 derajat
        ('F', 0.6),
        ('A', -90, 0.35), ('A', 90, 0.35),   # S-curve (chicane)
        ('F', 0.3), ('G', 0.1), ('F', 0.2), ('G', 0.1), ('F', 0.2),  # garis putus-putus
        ('A', 90, 0.3),              # tikungan halus 90 derajat
    ]
    return [('F', 0.5)] + rest + [('F', 1.0)] + rest + [('F', 0.5)]


def make_strokes(name):
    """Kembalikan daftar goresan [[(x, y), ...], ...] untuk lintasan `name`."""
    if name == 'oval':
        return _build([('F', 1.0), ('A', 180, 0.6), ('F', 2.0), ('A', 180, 0.6), ('F', 1.0)])
    if name == 'competition':
        return _build(_competition_commands())
    if name == 'figure8':
        return [_normalize(_resample(_lemniscate()))]
    if name == 'flower':
        return [_normalize(_resample(_flower()))]
    raise ValueError('lintasan tidak dikenal: %s (pilihan: %s)' % (name, ', '.join(TRACK_NAMES)))


def densify(strokes, spacing=0.01):
    """Titik rapat sepanjang garis; celah ikut dijembatani (untuk pengukuran)."""
    pts = []
    flat = [p for stroke in strokes for p in stroke]
    for p, q in zip(flat[:-1], flat[1:]):
        n = max(1, int(math.ceil(math.dist(p, q) / spacing)))
        for k in range(n):
            f = k / n
            pts.append((p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])))
    pts.append(flat[-1])
    return pts


def track_info(strokes):
    """Panjang total garis tergambar, jari-jari tikungan halus terkecil, ukuran."""
    length = sum(math.dist(p, q) for s in strokes for p, q in zip(s[:-1], s[1:]))
    min_radius = float('inf')
    for s in strokes:
        for a, b, c in zip(s[:-2], s[1:-1], s[2:]):
            ab, bc, ca = math.dist(a, b), math.dist(b, c), math.dist(c, a)
            area2 = abs((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
            turn = math.atan2(
                (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]),
                (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]))
            if area2 > 1e-9 and abs(turn) < math.radians(30.0):
                min_radius = min(min_radius, ab * bc * ca / (2.0 * area2))
    xs = [p[0] for s in strokes for p in s]
    ys = [p[1] for s in strokes for p in s]
    return {
        'length_m': length,
        'min_radius_m': min_radius,
        'bbox_m': (max(xs) - min(xs), max(ys) - min(ys)),
    }


def _material(r, g, b):
    return ('<material><ambient>%g %g %g 1</ambient><diffuse>%g %g %g 1</diffuse>'
            '<specular>0 0 0 1</specular></material>' % (r, g, b, r, g, b))


def _box_visual(name, x, y, z, yaw, sx, sy, sz, rgb):
    return ('<visual name="%s"><pose>%.4f %.4f %.4f 0 0 %.5f</pose><geometry><box>'
            '<size>%.4f %.4f %.4f</size></box></geometry>%s</visual>'
            % (name, x, y, z, yaw, sx, sy, sz, _material(*rgb)))


def _cylinder_visual(name, x, y, z, radius, length, rgb):
    return ('<visual name="%s"><pose>%.4f %.4f %.4f 0 0 0</pose><geometry><cylinder>'
            '<radius>%.4f</radius><length>%.4f</length></cylinder></geometry>%s</visual>'
            % (name, x, y, z, radius, length, _material(*rgb)))


def _track_visuals(strokes, width):
    black = (0.0, 0.0, 0.0)
    z = 0.0015
    out = []
    count = 0
    for stroke in strokes:
        for p, q in zip(stroke[:-1], stroke[1:]):
            length = math.dist(p, q)
            if length < 1e-6:
                continue
            out.append(_box_visual(
                'seg%d' % count, (p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0, z,
                math.atan2(q[1] - p[1], q[0] - p[0]),
                length + 0.001, width, LINE_THICKNESS, black))
            count += 1
        # bulatkan sambungan pada belokan > 10 derajat agar tidak ada celah
        for a, b, c in zip(stroke[:-2], stroke[1:-1], stroke[2:]):
            h1 = math.atan2(b[1] - a[1], b[0] - a[0])
            h2 = math.atan2(c[1] - b[1], c[0] - b[0])
            turn = abs(math.atan2(math.sin(h2 - h1), math.cos(h2 - h1)))
            if turn > math.radians(10.0):
                out.append(_cylinder_visual(
                    'joint%d' % count, b[0], b[1], z, width / 2.0, LINE_THICKNESS, black))
                count += 1
    return out


def world_sdf(name, width=LINE_WIDTH):
    """Teks SDF world lengkap untuk lintasan `name`."""
    visuals = '\n          '.join(_track_visuals(make_strokes(name), width))
    start_pad = _box_visual('start_pad', 0.0, 0.0, 0.0005, 0.0, 0.4, 0.4, 0.001, (0.2, 0.8, 0.2))
    return """<?xml version="1.0"?>
<!-- DIBANGKITKAN OTOMATIS oleh line_follower.track_generator (lintasan: %(name)s). -->
<sdf version="1.6">
  <world name="line_world">
    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_update_rate>500</real_time_update_rate>
    </physics>
    <scene>
      <ambient>0.9 0.9 0.9 1</ambient>
      <background>0.75 0.85 0.95 1</background>
      <shadows>false</shadows>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>0 0 -1</direction>
    </light>
    <gui>
      <camera name="user_camera">
        <pose>-0.9 -0.9 0.8 0 0.62 0.785</pose>
        <view_controller>orbit</view_controller>
      </camera>
    </gui>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          %(white)s
        </visual>
      </link>
    </model>
    <model name="track">
      <static>true</static>
      <link name="link">
          %(pad)s
          %(visuals)s
      </link>
    </model>
  </world>
</sdf>
""" % {'name': name, 'white': _material(1.0, 1.0, 1.0), 'pad': start_pad, 'visuals': visuals}


def write_world(name, out_dir, width=LINE_WIDTH):
    """Tulis <out_dir>/<name>.world dan kembalikan path-nya."""
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, name + '.world')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(world_sdf(name, width))
    return path


def main(args=None):
    parser = argparse.ArgumentParser(description='Bangkitkan world lintasan line follower.')
    parser.add_argument('--out', default='worlds', help='folder keluaran')
    parser.add_argument('--track', default='all', choices=('all',) + TRACK_NAMES)
    parser.add_argument('--width', type=float, default=LINE_WIDTH, help='lebar garis (m)')
    ns = parser.parse_args(args)
    names = TRACK_NAMES if ns.track == 'all' else (ns.track,)
    for name in names:
        path = write_world(name, ns.out, ns.width)
        info = track_info(make_strokes(name))
        print('%-12s %5.1f m garis, radius halus min %.2f m, ukuran %.1f x %.1f m -> %s' % (
            name, info['length_m'], info['min_radius_m'],
            info['bbox_m'][0], info['bbox_m'][1], path))


if __name__ == '__main__':
    main()
