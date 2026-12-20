"""AutoStack V14 dengan kamera tetap. Jalankan py mulai_estimasi.py --port COM7 --color biru."""
import argparse
import json
from pathlib import Path
import sys

import robot_bbox_fixed as robot


def preset(folder, name, data):
    path = folder / name
    if not path.exists():
        path.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
    return str(path)


def main():
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--color', choices=['merah', 'hijau', 'biru'], default='biru')
    parser.add_argument('--base', choices=['merah', 'hijau', 'biru'])
    args, other = parser.parse_known_args()
    team = args.base or args.color
    folder = Path(__file__).resolve().parent / 'preset_estimasi'
    folder.mkdir(exist_ok=True)
    # Asumsi uji. Tick x4 efektif sudah mencakup gearbox.
    odom = preset(folder, 'odometri.json', {
        'left_diameter_m': 0.068, 'right_diameter_m': 0.068, 'wheelbase_m': 0.22,
        'left_ticks_per_rev': 2000, 'right_ticks_per_rev': 2000,
        'measured_pwm': 140, 'left_ticks_per_second_at_pwm': 2000,
        'right_ticks_per_second_at_pwm': 2000
    })
    arena = preset(folder, 'arena.json', {
        'gate_distance_m': {team_name: 0.45 for team_name in ('merah','hijau','biru')},
        'gate_width_m': 0.45, 'robot_width_m': None,
        'approach_m': 0.40, 'auto_exit': True
    })
    hsv = preset(folder, 'warna.json', robot.DEFAULT_HSV)
    stop = preset(folder, 'zona_v9_' + args.color + '.json', robot.photo_zone(args.color))
    print('AUTO tanpa tilt. Sebelum 1, posisikan kamera manual pada 2000 us.')
    print('2 manual | H pulang GMPC | Y rekam gerbang | G rekam ulang zona')
    print('MODE ESTIMASI | Encoder, HSV, zona dan gerbang memakai preset uji.')
    print('Posisi awal mengikuti jarak gerbang di preset arena. Arahkan lurus menuju arena.')
    print('Z di base, B saat lift di bawah dan lengan di depan, lalu 1. Space untuk berhenti.')
    sys.argv = [sys.argv[0], '--color', args.color, '--base', team,
                '--arena', arena, '--config', hsv, '--odom-config', odom,
                '--stop-config', stop, *other]
    return robot.main()


if __name__ == '__main__':
    raise SystemExit(main())
