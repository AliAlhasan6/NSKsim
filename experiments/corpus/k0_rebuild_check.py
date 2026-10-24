#!/usr/bin/env python3
"""The k0 rebuild test (SPEC_b3_step2 §1.9 "First test", §3): compare the maps.

build_offline.py rebuilds B2 k0's four extfix maps from its raw bag
(experiments/logs/b2maps/b2maps_k0/) under a test prefix. This checks them
against B2's own k0 gated extfix maps:

  1. B2's eight map files are unchanged: each still hashes to the value pinned
     below, read on 24 Oct 2026 at ad2b7f4. Otherwise a rebuild that had
     overwritten them would pass check 4 against itself.
  2. The build's summary, <folder>/<prefix>_k0_build_offline.json, says the run
     ended with exit 0, every cut was built from b2maps_k0, robot 0, and every
     map came from the overlay's library, f7171cb029990f75 (BAT:146).
  3. The four new maps are where build_offline.py names them:
     experiments/maps/<prefix>_k0_cut<C>_gated_extfix_robot0.{pgm,yaml}.
  4. Each new pgm's sha256 equals B2's (k0 cut1200 is af2a3dbb..., IN2:330),
     and each new yaml equals B2's apart from its image: line
     (experiments/maps/b2maps_k0_cut60_gated_extfix_robot0.yaml:1), which must
     name the new pgm.

If all four hold, the 2026-10-08 package upgrade did not change the offline
build, which is how SPEC_b3_step2 §1.11 judges it offline.

It reads and prints; it writes nothing. Exit 0 if every check passes, 1 if
any fails, 2 for bad arguments.

    python3 experiments/corpus/k0_rebuild_check.py \\
        --prefix b3test_b2rebuild --folder experiments/logs/b3test
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))

MAPDIR = 'experiments/maps'
B2_BAG = 'experiments/logs/b2maps/b2maps_k0'
CUTS = (60, 120, 240, 1200)
EXTFIX_LIB_SHA = 'f7171cb029990f75'      # BAT:146

# B2's k0 gated extfix maps: (pgm sha256, yaml sha256), `sha256sum`, 24 Oct 2026.
B2_K0 = {
    60: ('58d2edb9096b2adff44f8ec6dbd403c0c23281fc0ce5ff3150bf433aac7b5c5a',
         'b9fa083ec2580cf15b65e2ff274e15763d6ccf391f332dcd2fb006a1c0da8e42'),
    120: ('0025aedea218905e8e344620bc0eb8987c8a57737aa9cf1ef2d238c8747ff555',
          'e933c9b5aa9431772cc5a86a0338e1a1abd36fb75d519ba3181bafd20f7ad4d3'),
    240: ('6621e0a38c30c74c0ec31288dc069f03ab00531c6e293e5a6c88071f5e855e7d',
          '3487753b22abfdc3a42d5350896592758de47f45b1890f63e715c720b10f854e'),
    1200: ('af2a3dbb6448597cf49806c37cf1c7bcd92d27d20999e1f96df8d2a1f3a78fe2',
           '5c747651f7805149831a2bf20700ff4f65463ffd58f9d7fdbfa368a8c1ecc575'),
}


def b2_stem(cut: int) -> str:
    return f'b2maps_k0_cut{cut}_gated_extfix_robot0'


def new_stem(prefix: str, cut: int) -> str:
    return f'{prefix}_k0_cut{cut}_gated_extfix_robot0'      # build_offline.cut_names


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def yaml_problems(new_text: str, old_text: str, stem: str) -> list[str]:
    """Equal apart from the image: line, which must name the new pgm."""
    problems = []
    new_lines = new_text.splitlines(keepends=True)
    old_lines = old_text.splitlines(keepends=True)
    new_img = [ln for ln in new_lines if ln.startswith('image:')]
    old_img = [ln for ln in old_lines if ln.startswith('image:')]
    if len(new_img) != 1 or len(old_img) != 1:
        problems.append(f'image: lines, new {len(new_img)} and B2 {len(old_img)}, '
                        'not one each')
    elif new_img[0].rstrip('\n') != f'image: {stem}.pgm':
        problems.append(f'new image: line is {new_img[0].rstrip()!r}, not '
                        f"'image: {stem}.pgm'")
    new_rest = [ln for ln in new_lines if not ln.startswith('image:')]
    old_rest = [ln for ln in old_lines if not ln.startswith('image:')]
    if new_rest != old_rest:
        diff = [f'new {a!r} / B2 {b!r}' for a, b in zip(new_rest, old_rest) if a != b]
        if len(new_rest) != len(old_rest):
            diff.append(f'{len(new_rest)} lines against {len(old_rest)}')
        problems.append('differs apart from image: ' + '; '.join(diff))
    return problems


def read(path: str) -> str:
    with open(path, encoding='utf-8') as f:
        return f.read()


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--prefix', required=True, help="the rebuild's prefix")
    ap.add_argument('--folder', required=True, help="the rebuild's folder")
    args = ap.parse_args(argv)
    if args.prefix == 'b2maps':
        ap.error("--prefix b2maps would compare B2's maps with themselves")
    folder = os.path.abspath(args.folder)
    os.chdir(REPO_ROOT)

    fails = []

    def check(ok: bool, what: str) -> None:
        print(f"  {'ok  ' if ok else 'FAIL'}  {what}")
        if not ok:
            fails.append(what)

    print(f'k0 rebuild check: prefix {args.prefix}, folder {args.folder}')

    print("\n1. B2's k0 gated extfix maps are unchanged")
    for cut in CUTS:
        for ext, want in zip(('pgm', 'yaml'), B2_K0[cut]):
            path = os.path.join(MAPDIR, f'{b2_stem(cut)}.{ext}')
            got = sha256(path) if os.path.isfile(path) else None
            check(got == want, f'{path} sha256 {got or "MISSING"}')

    print("\n2. the build's summary")
    spath = os.path.join(folder, f'{args.prefix}_k0_build_offline.json')
    summary = None
    try:
        with open(spath, encoding='utf-8') as f:
            summary = json.load(f)
    except (OSError, ValueError) as e:
        check(False, f'{spath} readable ({e})')
    if summary is not None:
        check(summary.get('exit_code') == 0 and summary.get('status') == 'ok',
              f"{spath}: status {summary.get('status')}, exit {summary.get('exit_code')}")
        check(summary.get('robot') == 0, f"robot {summary.get('robot')}")
        bag = os.path.realpath(os.path.join(REPO_ROOT, str(summary.get('bag'))))
        check(bag == os.path.realpath(os.path.join(REPO_ROOT, B2_BAG)),
              f"raw bag {summary.get('bag')}")
        cuts = {c.get('cut'): c for c in summary.get('cuts', [])}
        for cut in CUTS:
            c = cuts.get(cut, {})
            lib = (c.get('library') or {}).get('sha256_16')
            check(c.get('status') == 'built' and lib == EXTFIX_LIB_SHA,
                  f"cut {cut}: {c.get('status', 'absent')}, library {lib}")
            pgm = (c.get('map') or {}).get('pgm')
            check(pgm == os.path.join(MAPDIR, f'{new_stem(args.prefix, cut)}.pgm'),
                  f'cut {cut}: summary names {pgm}')

    print('\n3-4. the new maps against B2\'s')
    for cut in CUTS:
        stem = new_stem(args.prefix, cut)
        pgm = os.path.join(MAPDIR, f'{stem}.pgm')
        yml = os.path.join(MAPDIR, f'{stem}.yaml')
        if not (os.path.isfile(pgm) and os.path.isfile(yml)):
            check(False, f'cut {cut}: {pgm} and .yaml exist')
            continue
        got = sha256(pgm)
        check(got == B2_K0[cut][0], f'cut {cut}: pgm sha256 {got}'
              + ('' if got == B2_K0[cut][0] else f' (B2 {B2_K0[cut][0]})'))
        b2_yaml = os.path.join(MAPDIR, f'{b2_stem(cut)}.yaml')
        problems = (yaml_problems(read(yml), read(b2_yaml), stem)
                    if os.path.isfile(b2_yaml) else [f'{b2_yaml} missing'])
        check(not problems, f'cut {cut}: yaml equal apart from image:'
              + ('' if not problems else ' -- ' + '; '.join(problems)))

    print()
    if fails:
        print(f'K0 REBUILD: FAIL ({len(fails)} check(s) failed)')
        return 1
    print('K0 REBUILD: PASS -- the four maps equal B2\'s, so the 2026-10-08 '
          'upgrade did not change the offline build (SPEC_b3_step2 §1.11)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
