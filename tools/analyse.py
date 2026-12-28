"""Reproduce the manual sweep analysis with Python 3. No dependencies."""
import csv
import math
from pathlib import Path

data = Path(__file__).resolve().parents[1] / "data"
with (data / "measurements.csv").open() as src:
    rows = list(csv.DictReader(src))
ref = sum(float(r["output_Vpp"]) for r in rows if r["trial"]=="bypass")/2
fc = 1/(2*math.pi*4900*10e-6)
threshold = -10*math.log10(2)
prev = None
cross = None
with (data / "response.csv").open("w", newline="") as dest:
    out = csv.writer(dest)
    out.writerow(["Hz","measured_Vpp","ideal_Vpp_at_1.94Vpp","gain_dB","ideal_dB"])
    for r in rows:
        if r["trial"] != "C":
            continue
        f, v = int(r["frequency_Hz"]), float(r["output_Vpp"])
        scale = 1/math.sqrt(1+(f/fc)**2)
        g = 20*math.log10(v/ref)
        out.writerow([f,v,round(ref*scale,3),round(g,3),round(20*math.log10(scale),3)])
        if prev and prev[1] > threshold >= g and cross is None:
            f0,g0 = prev
            cross = f0*(f/f0)**((threshold-g0)/(g-g0))
        prev = f,g
print(f"Reference {ref:.2f} Vpp, ideal cutoff {fc:.4f} Hz")
if cross:
    print(f"Interpolated {cross:.4f} Hz, deviation {100*(cross/fc-1):.2f}%, effective tau {1000/(2*math.pi*cross):.2f} ms")
