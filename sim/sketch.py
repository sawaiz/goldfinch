#!/usr/bin/env python3
"""Draw one leg of the baseline delta to scale: writes docs/leg.svg."""
import math
from pathlib import Path

from delta import BASELINE as D, BASELINE_Z as Z, SERVO_TRAVEL, analyse

ANKLE, TOOL, DRUM = 12, 18, 8          # platform radius, tool length, servo drum radius
RATIO = SERVO_TRAVEL / analyse(D, Z)["hip_swing"]
SECTOR = DRUM * RATIO
HIP = D.offset + ANKLE
theta = D.ik((0, 0, Z))[0]
knee = (HIP + D.arm * math.cos(theta), -D.arm * math.sin(theta))
drum = (HIP + 50, SECTOR - DRUM)
tip = Z - TOOL


def polar(deg, r=SECTOR):
    return HIP + r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


def line(a, b, cls):
    return f'<line x1="{a[0]:.1f}" y1="{-a[1]:.1f}" x2="{b[0]:.1f}" y2="{-b[1]:.1f}" class="{cls}"/>'


def dot(p, r, cls):
    return f'<circle cx="{p[0]:.1f}" cy="{-p[1]:.1f}" r="{r:.1f}" class="{cls}"/>'


def text(x, y, s, anchor="start"):
    return f'<text x="{x:.1f}" y="{-y:.1f}" text-anchor="{anchor}">{s}</text>'


a, b = polar(80), polar(135)
nail_r = 8.5
out = [
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="-62 -56 222 176" width="888" height="704">',
    '<style>text{font:4.6px sans-serif;fill:#222}.base{stroke:#777;stroke-width:4}'
    '.link{stroke:#b5179e;stroke-width:3.2;stroke-linecap:round}.sector{fill:#f3c4ea;stroke:#b5179e}'
    '.strap{stroke:#111;stroke-width:1}.drum{fill:#ffd166;stroke:#b8860b}'
    '.flex{fill:#fff;stroke:#e85d04;stroke-width:1.2}.tool{stroke:#333;stroke-width:1.6}'
    '.ws{fill:#4cc9f022;stroke:#0077b6;stroke-width:.6;stroke-dasharray:2 1.5}'
    '.nail{fill:#ffd9c7;stroke:#c1674a;stroke-width:.8}</style>',
    '<rect x="-62" y="-56" width="222" height="176" fill="#fff"/>',
    line((-30, 0), (HIP, 0), "base"),
    f'<path d="M{HIP} 0 L{a[0]:.1f} {-a[1]:.1f} A{SECTOR:.1f} {SECTOR:.1f} 0 0 0 '
    f'{b[0]:.1f} {-b[1]:.1f} Z" class="sector"/>',
    line((HIP, SECTOR), (drum[0], SECTOR), "strap"),
    dot(drum, DRUM, "drum"),
    line((HIP, 0), knee, "link"), line(knee, (ANKLE, Z), "link"),
    line((-ANKLE, Z), (ANKLE, Z), "link"), line((0, Z), (0, tip), "tool"),
    f'<rect x="-10" y="{-tip-5:.1f}" width="20" height="10" class="ws"/>',
    f'<path d="M-6.2 {-tip+2.7:.1f} A{nail_r} {nail_r} 0 0 1 6.2 {-tip+2.7:.1f} Z" class="nail"/>',
    dot((HIP, 0), 2.4, "flex"), dot(knee, 2.4, "flex"), dot((ANKLE, Z), 2.4, "flex"),
    text(-60, 4, "fixed base"), text(HIP - 5, -9, "hip flexure", "end"),
    text(knee[0] + 5, knee[1], "knee flexure"), text(ANKLE + 6, Z, "ankle flexure"),
    text(HIP + 2, SECTOR + 4, f"strap: 9 g servo drum r{DRUM} to arm sector r{SECTOR:.0f} ({RATIO:.1f}:1)"),
    text(HIP + D.arm / 2 + 6, -5, f"arm {D.arm} mm"),
    text((knee[0] + ANKLE) / 2 + 6, (knee[1] + Z) / 2 - 3, f"forearm {D.forearm} mm (parallelogram pair)"),
    text(13, tip - 1, "20 x 10 mm workspace, nail to scale"),
    text(-60, -116, "One leg of three, side view, to scale. The return spring that keeps the strap tight is not drawn."),
    "</svg>",
]
path = Path(__file__).resolve().parent.parent / "docs" / "leg.svg"
path.write_text("\n".join(out) + "\n")
print(path)
