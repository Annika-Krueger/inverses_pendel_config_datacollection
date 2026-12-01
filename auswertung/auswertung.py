"""
auswertung.py - Auswertung der Messungen des Furuta-Messmoduls

Liest PuTTY-Logdateien (oder beliebige Textdateien), sucht darin alle
Messbloecke zwischen "# START ..." und "# END" und wertet sie aus:

  typ=pendel  (Befehl p)  Ausschwingversuch des Pendels
              -> Periodendauer, Eigenkreisfrequenz w0, Daempfungsgrad zeta,
                 optional Traegheitsmoment J_p und Daempfung b_p
  typ=sprung  (Befehl s)  Sprungantwort des Arms
              -> Motorverstaerkung K und Zeitkonstante T (Modell 1. Ordnung),
                 Totzone aus allen Sprungversuchen zusammen

Fuer jeden Block entstehen im Ausgabeordner eine CSV-Datei mit den
umgerechneten Werten und ein Diagramm (PNG). Die Zusammenfassung steht in
ergebnisse.txt und wird auch auf der Konsole ausgegeben.

Aufruf (PowerShell, im Ordner auswertung):
    python auswertung.py messung.log
    python auswertung.py *.log --u-akku 12.1 --m 0.035 --l 0.12
    python auswertung.py messung.log --n-enc 1080 --out ergebnisse_tag2

Benoetigt: numpy, scipy, matplotlib
"""

from __future__ import annotations

import argparse
import glob
import math
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit
from scipy.signal import find_peaks, medfilt, savgol_filter

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


# ---------------------------------------------------------------------------
# Kalibrierung (Abschnitt 9 / Abschnitt 5 der Anleitung)
# ---------------------------------------------------------------------------
@dataclass
class Kalibrierung:
    # Encoder (Arm): Counts pro Umdrehung. Mit 9.1 nachmessen! 1079,65 ist
    # der Wert aus dem alten Programm.
    n_enc: float = 1079.65
    # Vorzeichen Encoder: Positiver Duty laesst enc FALLEN (Ergebnis 9.3).
    # Mit -1 wird theta1 bei positivem Duty positiv, Stellgroesse und Winkel
    # haben dann dieselbe Richtung (gegen den Uhrzeigersinn von oben).
    sign_enc: int = -1
    # Poti (Pendel): theta2 = sign_pot * (adc0 - adc) / counts_pro_grad
    # 0 = haengend, positiv in Richtung "links" (Wasserwaagen-Kalibrierung).
    adc0: float = 3636.0
    counts_pro_grad: float = 11.79
    sign_pot: int = 1
    # Gemessene Totzone des Potis in Grad (nur Info / Kennzeichnung)
    totzone_deg: tuple[float, float] = (-54.0, -45.0)
    # Versorgungsspannung in V. Ohne Angabe wird K pro 100 % Duty angegeben.
    u_akku: float | None = None
    # Pendel: Masse in kg und Abstand Drehachse-Schwerpunkt in m (optional)
    m: float | None = None
    l: float | None = None


G = 9.81


# ---------------------------------------------------------------------------
# Einlesen
# ---------------------------------------------------------------------------
@dataclass
class Messung:
    quelle: str
    nr: int
    typ: str
    fs: float
    duty: int            # Promille
    step: int
    stepend: int
    i: np.ndarray = field(repr=False)
    enc: np.ndarray = field(repr=False)
    adc: np.ndarray = field(repr=False)

    @property
    def name(self) -> str:
        stem = Path(self.quelle).stem
        if self.typ == "sprung":
            return f"{stem}_{self.nr:02d}_sprung_{self.duty / 10:+.0f}pct"
        return f"{stem}_{self.nr:02d}_{self.typ}"

    @property
    def t(self) -> np.ndarray:
        return self.i / self.fs


START_RE = re.compile(r"#\s*START\s+(.*)")
DATA_RE = re.compile(r"^\s*(\d+)\s*,\s*(-?\d+)\s*,\s*(\d+)\s*$")


def lese_datei(pfad: str) -> list[Messung]:
    text = Path(pfad).read_text(encoding="utf-8", errors="replace")
    messungen: list[Messung] = []
    kopf: dict[str, str] | None = None
    zeilen: list[tuple[int, int, int]] = []
    for zeile in text.splitlines():
        m = START_RE.search(zeile)
        if m:
            kopf = dict(re.findall(r"(\w+)=(\S+)", m.group(1)))
            zeilen = []
            continue
        if kopf is None:
            continue
        if "# END" in zeile:
            if zeilen:
                arr = np.array(zeilen, dtype=float)
                messungen.append(Messung(
                    quelle=pfad, nr=len(messungen) + 1,
                    typ=kopf.get("typ", "?"),
                    fs=float(kopf.get("fs", 1000)),
                    duty=int(kopf.get("duty", 0)),
                    step=int(kopf.get("step", 0)),
                    stepend=int(kopf.get("stepend", 0)),
                    i=arr[:, 0], enc=arr[:, 1], adc=arr[:, 2]))
            else:
                print(f"Warnung: leerer Messblock in {pfad}", file=sys.stderr)
            kopf = None
            continue
        d = DATA_RE.match(zeile)
        if d:
            zeilen.append(tuple(int(x) for x in d.groups()))
    if kopf is not None:
        print(f"Warnung: Messblock ohne '# END' in {pfad} (unvollstaendig, uebersprungen)",
              file=sys.stderr)
    return messungen


# ---------------------------------------------------------------------------
# Umrechnung
# ---------------------------------------------------------------------------
def wrap_deg(x):
    return (np.asarray(x) + 180.0) % 360.0 - 180.0


def theta1_rad(enc: np.ndarray, k: Kalibrierung) -> np.ndarray:
    return k.sign_enc * 2.0 * np.pi * enc / k.n_enc


def theta2_deg(adc: np.ndarray, fs: float, k: Kalibrierung):
    """Pendelwinkel in Grad, ungewickelt (stetig), mit Ausreisser-/Totzonenfilter.

    Gibt (theta_stetig, gueltig) zurueck. Ungueltige Werte (Totzone, Wackel-
    kontakt) werden linear interpoliert und in 'gueltig' als False markiert.
    """
    a = medfilt(adc.astype(float), 3)               # einzelne Ausreisser weg
    roh = wrap_deg(k.sign_pot * (k.adc0 - a) / k.counts_pro_grad)
    # Werte an den Grenzen des ADC-Bereichs sind unsicher (offener Eingang)
    gueltig = (a > 2) & (a < 4093)
    # Unmoegliche Spruenge verwerfen: max. ca. 1500 deg/s
    max_schritt = max(3.0, 1500.0 / fs)
    letzter = None
    for idx in range(len(roh)):
        if not gueltig[idx]:
            continue
        if letzter is not None and abs(wrap_deg(roh[idx] - roh[letzter])) > max_schritt * (idx - letzter):
            gueltig[idx] = False
            continue
        letzter = idx
    if gueltig.sum() < 2:
        return np.full_like(roh, np.nan), gueltig
    idx_ok = np.flatnonzero(gueltig)
    stetig_ok = np.rad2deg(np.unwrap(np.deg2rad(roh[idx_ok])))
    theta = np.interp(np.arange(len(roh)), idx_ok, stetig_ok)
    return theta, gueltig


# ---------------------------------------------------------------------------
# Auswertung Pendel
# ---------------------------------------------------------------------------
@dataclass
class ErgebnisPendel:
    name: str
    n_maxima: int
    t_d: float
    omega_d: float
    delta: float
    zeta: float
    omega0: float
    r2_exp: float
    r2_lin: float
    j_p: float | None
    b_p: float | None
    anteil_ungueltig: float
    hinweis: str = ""


def r_quadrat(y, y_fit):
    ss_res = np.sum((y - y_fit) ** 2)
    ss_tot = np.sum((y - np.mean(y)) ** 2)
    return 1.0 - ss_res / ss_tot if ss_tot > 0 else float("nan")


def werte_pendel(m: Messung, k: Kalibrierung, out: Path) -> ErgebnisPendel | None:
    t = m.t
    th, gueltig = theta2_deg(m.adc, m.fs, k)
    if np.all(np.isnan(th)):
        print(f"{m.name}: keine gueltigen Pendelwerte")
        return None
    n = len(th)
    ruhe = np.median(th[int(0.8 * n):])            # Ruhelage aus dem Ende
    x = th - ruhe
    # Start der freien Schwingung: groesster Ausschlag (Loslassen)
    start = int(np.argmax(np.abs(x[: int(0.5 * n)])))
    # Grobe Periode per FFT fuer den Mindestabstand der Maxima
    xf = x[start:]
    spek = np.abs(np.fft.rfft(xf - xf.mean()))
    freq = np.fft.rfftfreq(len(xf), 1.0 / m.fs)
    f0 = freq[1:][np.argmax(spek[1:])] if len(freq) > 1 else 1.0
    # erste halbe Periode ueberspringen (Haltephase / Loslassen)
    start = min(start + int(0.5 * m.fs / f0), n - 1)
    xs = x[start:]
    ts = t[start:]
    abstand = max(1, int(0.6 * m.fs / f0))
    # Rauschen aus den Differenzen schaetzen (unabhaengig von der Schwingung)
    rausch = max(0.3, 3 * np.std(np.diff(xs)) / math.sqrt(2) if len(xs) > 2 else 0.3)
    peaks, _ = find_peaks(xs, distance=abstand, height=rausch)
    peaks = peaks[(peaks > 0) & (peaks < len(xs) - 1)]
    if len(peaks) < 3:
        print(f"{m.name}: zu wenige Maxima ({len(peaks)}) fuer die Auswertung")
        return None
    # Lage und Hoehe der Maxima per Parabel durch 3 Punkte verfeinern
    ym, y0, yp = xs[peaks - 1], xs[peaks], xs[peaks + 1]
    nenner = ym - 2 * y0 + yp
    versatz = np.where(nenner != 0, 0.5 * (ym - yp) / np.where(nenner != 0, nenner, 1), 0.0)
    versatz = np.clip(versatz, -0.5, 0.5)
    a = y0 - 0.25 * (ym - yp) * versatz
    tp = ts[peaks] + versatz / m.fs
    nn = np.arange(len(peaks))
    # Periodendauer aus Geradenfit t_n = t_0 + n*T_d
    t_d = np.polyfit(nn, tp, 1)[0]
    omega_d = 2 * np.pi / t_d
    # Log. Dekrement aus Geradenfit ln(A_n) = c - delta*n
    p_exp = np.polyfit(nn, np.log(a), 1)
    delta = -p_exp[0]
    zeta = delta / math.sqrt(4 * math.pi ** 2 + delta ** 2)
    omega0 = omega_d / math.sqrt(1 - zeta ** 2)
    r2_exp = r_quadrat(a, np.exp(np.polyval(p_exp, nn)))
    p_lin = np.polyfit(nn, a, 1)
    r2_lin = r_quadrat(a, np.polyval(p_lin, nn))
    j_p = b_p = None
    if k.m and k.l:
        j_p = k.m * G * k.l / omega0 ** 2
        b_p = 2 * zeta * omega0 * j_p
    hinweis = ""
    if r2_lin > r2_exp:
        hinweis = "Amplitude faellt eher linear ab -> trockene (Coulomb-)Reibung pruefen"
    if np.max(np.abs(x)) > 35:
        hinweis += ("; " if hinweis else "") + "Ausschlag > 35 deg, Totzone des Potis moeglich"
    anteil = 1 - gueltig.mean()

    # Speichern
    np.savetxt(out / f"{m.name}.csv",
               np.column_stack([t, m.enc, m.adc, th, gueltig.astype(int)]),
               delimiter=",", header="t_s,enc,adc,theta2_deg,gueltig", comments="", fmt="%.6g")
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7))
    ax1.plot(t, x, lw=0.8, label="θ₂ − Ruhelage")
    ax1.plot(tp, a, "o", ms=4, label="Maxima")
    ax1.plot(t[~gueltig], x[~gueltig], "x", color="red", ms=4, label="ungueltig (interpoliert)")
    ax1.set_xlabel("t [s]"); ax1.set_ylabel("θ₂ [°]"); ax1.grid(alpha=0.3); ax1.legend()
    ax1.set_title(f"{m.name}: T_d = {t_d:.4f} s, ω₀ = {omega0:.3f} rad/s, ζ = {zeta:.4f}")
    ax2.semilogy(nn, a, "o", label="Amplitude")
    ax2.semilogy(nn, np.exp(np.polyval(p_exp, nn)), "-", label=f"exp. Abfall (R² = {r2_exp:.4f})")
    ax2.semilogy(nn, np.clip(np.polyval(p_lin, nn), 1e-3, None), "--", label=f"linearer Abfall (R² = {r2_lin:.4f})")
    ax2.set_xlabel("Nr. des Maximums"); ax2.set_ylabel("A [°]"); ax2.grid(alpha=0.3, which="both"); ax2.legend()
    fig.tight_layout(); fig.savefig(out / f"{m.name}.png", dpi=120); plt.close(fig)

    return ErgebnisPendel(m.name, len(peaks), t_d, omega_d, delta, zeta, omega0,
                          r2_exp, r2_lin, j_p, b_p, anteil, hinweis)


# ---------------------------------------------------------------------------
# Auswertung Sprung
# ---------------------------------------------------------------------------
@dataclass
class ErgebnisSprung:
    name: str
    duty_pct: float
    u: float                 # V oder Duty-Anteil
    bewegt: bool
    delta_enc: int
    omega_end: float | None
    k: float | None
    t_konst: float | None
    stationaer: bool | None
    hinweis: str = ""


def pt1(t, k_u, tau):
    return k_u * (1.0 - np.exp(-t / tau))


def werte_sprung(m: Messung, k: Kalibrierung, out: Path) -> ErgebnisSprung:
    t = m.t
    th1 = theta1_rad(m.enc, k)
    fenster = int(0.02 * m.fs) | 1                   # ca. 20 ms, ungerade
    fenster = max(fenster, 5)
    omega = savgol_filter(th1, fenster, 2, deriv=1, delta=1.0 / m.fs)
    th2, gueltig = theta2_deg(m.adc, m.fs, k)

    duty_anteil = m.duty / 1000.0
    u = duty_anteil * (k.u_akku if k.u_akku else 1.0)
    s0, s1 = m.step, min(m.stepend, len(t) - 1)
    nach = min(s1 + int(0.1 * m.fs), len(t) - 1)
    delta_enc = int(m.enc[nach] - m.enc[s0])
    bewegt = abs(delta_enc) >= 3

    k_wert = tau = omega_end = None
    stationaer = None
    hinweis = ""
    if bewegt and u != 0 and s1 - s0 > 10:
        tt = t[s0:s1 + 1] - t[s0]
        ww = omega[s0:s1 + 1] - np.mean(omega[max(0, s0 - int(0.05 * m.fs)):s0])
        letzte = ww[int(0.8 * len(ww)):]
        try:
            p, _ = curve_fit(pt1, tt, ww, p0=[np.mean(letzte), 0.05],
                             bounds=([-np.inf, 1e-4], [np.inf, 10.0]), maxfev=20000)
            k_u, tau = p
            omega_end = k_u
            k_wert = k_u / u
            stationaer = tt[-1] > 3 * tau
            if not stationaer:
                hinweis = "Endgeschwindigkeit nicht erreicht (Dauer < 3T) -> laengeren Sprung messen"
            if k_wert < 0:
                hinweis += ("; " if hinweis else "") + "K negativ -> Vorzeichen sign_enc pruefen"
        except RuntimeError:
            hinweis = "Kurvenanpassung fehlgeschlagen"

    np.savetxt(out / f"{m.name}.csv",
               np.column_stack([t, m.enc, m.adc, th1, omega, th2, gueltig.astype(int)]),
               delimiter=",", header="t_s,enc,adc,theta1_rad,omega1_rad_s,theta2_deg,gueltig",
               comments="", fmt="%.6g")
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 9), sharex=True)
    for ax in (ax1, ax2, ax3):
        ax.axvspan(t[s0], t[s1], color="orange", alpha=0.15)
        ax.grid(alpha=0.3)
    ax1.plot(t, th1, lw=0.9); ax1.set_ylabel("θ₁ [rad]")
    titel = f"{m.name}: Duty {m.duty / 10:+.1f} %"
    if k_wert is not None:
        einheit = "rad/(s·V)" if k.u_akku else "rad/s pro 100 % Duty"
        titel += f", K = {k_wert:.3f} {einheit}, T = {tau * 1000:.1f} ms"
    elif not bewegt:
        titel += ", Arm hat sich nicht bewegt (Totzone)"
    ax1.set_title(titel)
    ax2.plot(t, omega, lw=0.9, label="ω₁ gemessen")
    if k_wert is not None:
        tt = t[s0:s1 + 1]
        ax2.plot(tt, pt1(tt - t[s0], omega_end, tau), "--", label="Modell 1. Ordnung")
    ax2.set_ylabel("ω₁ [rad/s]"); ax2.legend()
    ax3.plot(t, th2, lw=0.9); ax3.set_ylabel("θ₂ [°]"); ax3.set_xlabel("t [s]")
    fig.tight_layout(); fig.savefig(out / f"{m.name}.png", dpi=120); plt.close(fig)

    return ErgebnisSprung(m.name, m.duty / 10.0, u, bewegt, delta_enc, omega_end,
                          k_wert, tau, stationaer, hinweis)


def totzone(sprunge: list[ErgebnisSprung]) -> list[str]:
    zeilen = []
    for richtung, vz in (("positiv", 1), ("negativ", -1)):
        r = [s for s in sprunge if vz * s.duty_pct > 0]
        if not r:
            continue
        bew = sorted(abs(s.duty_pct) for s in r if s.bewegt)
        steht = sorted(abs(s.duty_pct) for s in r if not s.bewegt)
        if bew and steht:
            zeilen.append(f"  {richtung}: steht bis {max(steht):.1f} %, bewegt ab {min(bew):.1f} %"
                          + ("  (Achtung: widerspruechlich)" if max(steht) > min(bew) else ""))
        elif bew:
            zeilen.append(f"  {richtung}: bewegt ab {min(bew):.1f} % (kleinerer Duty nicht gemessen)")
        else:
            zeilen.append(f"  {richtung}: steht bei allen gemessenen Werten bis {max(steht):.1f} %")
    return zeilen


# ---------------------------------------------------------------------------
# Hauptprogramm
# ---------------------------------------------------------------------------
def fmt(x, f="{:.4g}"):
    return "-" if x is None else f.format(x)


def main():
    ap = argparse.ArgumentParser(description="Auswertung der Furuta-Messungen")
    ap.add_argument("dateien", nargs="+", help="Logdateien (Platzhalter wie *.log erlaubt)")
    ap.add_argument("--out", default="ergebnisse", help="Ausgabeordner (Standard: ergebnisse)")
    ap.add_argument("--n-enc", type=float, help="Encoder-Counts pro Umdrehung")
    ap.add_argument("--sign-enc", type=int, choices=(-1, 1), help="Vorzeichen Encoder")
    ap.add_argument("--adc0", type=float, help="ADC-Wert haengend (Nullpunkt der Geraden)")
    ap.add_argument("--counts-pro-grad", type=float, help="Poti-Steigung in Counts pro Grad")
    ap.add_argument("--u-akku", type=float, help="Akkuspannung in V")
    ap.add_argument("--m", type=float, help="Pendelmasse in kg")
    ap.add_argument("--l", type=float, help="Abstand Drehachse-Schwerpunkt in m")
    args = ap.parse_args()

    k = Kalibrierung()
    for name in ("n_enc", "sign_enc", "adc0", "counts_pro_grad", "u_akku", "m", "l"):
        wert = getattr(args, name)
        if wert is not None:
            setattr(k, name, wert)

    pfade: list[str] = []
    for muster in args.dateien:
        treffer = glob.glob(muster)
        pfade.extend(sorted(treffer) if treffer else [muster])
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    messungen: list[Messung] = []
    for p in pfade:
        if not Path(p).is_file():
            print(f"Datei nicht gefunden: {p}", file=sys.stderr)
            continue
        neu = lese_datei(p)
        print(f"{p}: {len(neu)} Messung(en)")
        messungen.extend(neu)
    if not messungen:
        print("Keine Messbloecke gefunden.")
        return 1

    pendel = [e for m in messungen if m.typ == "pendel" for e in [werte_pendel(m, k, out)] if e]
    sprunge = [werte_sprung(m, k, out) for m in messungen if m.typ == "sprung"]

    z: list[str] = []
    z.append("AUSWERTUNG FURUTA-PENDEL")
    z.append(f"Kalibrierung: N_enc = {k.n_enc}, sign_enc = {k.sign_enc}, adc0 = {k.adc0}, "
             f"{k.counts_pro_grad} Counts/deg, U_Akku = {fmt(k.u_akku)} V, m = {fmt(k.m)} kg, l = {fmt(k.l)} m")
    z.append("")
    if pendel:
        z.append("PENDEL (Ausschwingversuche)")
        z.append(f"  {'Messung':34s} {'Max.':>4s} {'T_d [s]':>8s} {'w0 [rad/s]':>10s} {'zeta':>8s} "
                 f"{'J_p [kg m2]':>11s} {'b_p [N m s]':>11s} {'ungueltig':>9s}")
        for e in pendel:
            z.append(f"  {e.name:34s} {e.n_maxima:4d} {e.t_d:8.4f} {e.omega0:10.4f} {e.zeta:8.5f} "
                     f"{fmt(e.j_p, '{:.3e}'):>11s} {fmt(e.b_p, '{:.3e}'):>11s} {e.anteil_ungueltig:8.1%}")
            if e.hinweis:
                z.append(f"      Hinweis: {e.hinweis}")
        w0 = np.array([e.omega0 for e in pendel]); ze = np.array([e.zeta for e in pendel])
        z.append(f"  Mittelwert: w0 = {w0.mean():.4f} +- {w0.std(ddof=1) if len(w0) > 1 else 0:.4f} rad/s, "
                 f"zeta = {ze.mean():.5f} +- {ze.std(ddof=1) if len(ze) > 1 else 0:.5f}")
        if k.m and k.l:
            jp = k.m * G * k.l / w0.mean() ** 2
            z.append(f"  daraus: J_p = {jp:.4e} kg m^2, b_p = {2 * ze.mean() * w0.mean() * jp:.4e} N m s/rad")
        else:
            z.append("  (fuer J_p und b_p --m und --l angeben)")
        z.append("")
    if sprunge:
        einheit = "rad/(s V)" if k.u_akku else "rad/s pro 100% Duty"
        z.append("ARM (Sprungantworten)")
        z.append(f"  {'Messung':34s} {'Duty':>6s} {'d_enc':>6s} {'w_end':>8s} {'K':>9s} {'T [ms]':>7s} stat.")
        for s in sprunge:
            z.append(f"  {s.name:34s} {s.duty_pct:+6.1f} {s.delta_enc:6d} {fmt(s.omega_end, '{:8.3f}'):>8s} "
                     f"{fmt(s.k, '{:9.4f}'):>9s} {fmt(None if s.t_konst is None else s.t_konst * 1000, '{:7.1f}'):>7s} "
                     f"{'-' if s.stationaer is None else ('ja' if s.stationaer else 'nein')}")
            if s.hinweis:
                z.append(f"      Hinweis: {s.hinweis}")
        gut = [s for s in sprunge if s.k is not None and s.stationaer]
        if gut:
            kk = np.array([s.k for s in gut]); tt = np.array([s.t_konst for s in gut])
            z.append(f"  Mittelwert (nur stationaere Sprunge, n = {len(gut)}): K = {kk.mean():.4f} {einheit}, "
                     f"T = {tt.mean() * 1000:.1f} ms")
        if not k.u_akku:
            z.append("  (mit --u-akku wird K in rad/(s V) angegeben)")
        z.append("")
        z.append("TOTZONE (aus allen Sprungversuchen, 'bewegt' = mind. 3 Counts)")
        z.extend(totzone(sprunge) or ["  keine Daten"])
        z.append("")
    z.append(f"Diagramme und CSV-Dateien: {out.resolve()}")
    text = "\n".join(z)
    print("\n" + text)
    (out / "ergebnisse.txt").write_text(text + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())
