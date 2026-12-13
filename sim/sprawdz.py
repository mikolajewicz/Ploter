"""Lokalny test protokołu, czasu, inercji i krzywych. Bez dostępu do portów."""
from sim.build import EXE, ROOT
import subprocess
import math


def test(p):
    def odczytaj(znacznik):
        wynik = []
        while True:
            w = p.stdout.readline()
            if not w:
                raise RuntimeError("Rdzeń przerwał pracę")
            if w.startswith(znacznik):
                return wynik
            if w.strip():
                wynik.append(w.decode("utf-8", "replace").strip())

    odczytaj(b"@READY")

    def krok(us, tekst=""):
        dane = (tekst + "\n").encode("ascii") if tekst else b""
        p.stdin.write(f"{us} {len(dane)}\n".encode() + dane)
        p.stdin.flush()
        return odczytaj(b"@DONE ")

    def punkty(wiersze):
        return [tuple(map(float, s.split()[1:])) for s in wiersze if s.startswith("POS ")]

    assert "PONG" in krok(1000, "PING")
    assert "MOTORS ENABLED" in krok(9000, "START")
    assert not punkty(krok(4800000, "HOME"))
    koniec = krok(1000000)
    assert "HOME sequence finished" in koniec
    assert math.dist(punkty(koniec)[0], (0., 0.017)) < 0.002
    print("HOME OK", punkty(koniec)[0])
    przed = punkty(krok(200000, "tablet 100 0 0 1"))
    po = punkty(krok(300000, "tablet -100 0 1 1"))
    assert len(przed) == 10 and len(po) == 15
    assert po[0][0] > przed[-1][0] and po[-1][0] < max(x for x, y in po)
    print("Inercja OK, X przy zmianie celu i 20 ms później", przed[-1][0], po[0][0])
    stop = krok(700000, "stop")
    assert "ALL STOPPED" in stop and len(set(punkty(stop)[-10:])) == 1
    assert "CURVE OK" in krok(10000, "CURVE 3;10*sin(t);10*cos(t)")
    for tryb in ("DRAW", "DRAW", "TEST"):
        r = krok(5000000, "CURVE_RUN " + tryb)
        assert "CURVE RUN FINISHED" in r and ("PEN DOWN" in r) == (tryb == "DRAW"), r[-4:]
    print("STOP, DRAW, DRAW, TEST OK")
    assert any(v.startswith("MVS ") for v in krok(4000000, "gcode MVS X0 Y0 A100"))
    program = (ROOT / "pc/Ploter_PC/Przyklad.gcode").read_text().rstrip()
    n = len(program.encode("ascii")) + 1
    assert f"GCODE READY {n}" in krok(10000, f"GCODE_UPLOAD {n}")
    assert "GCODE STORED" in krok(10000, program)
    r = krok(10000000, "GCODE_RUN") + krok(10000000)
    assert "GCODE RUN FINISHED" in r and "PEN DOWN" in r
    assert any(v.startswith("GCODE ARC:") for v in r)
    assert not any(v.startswith("ERR") for v in r)
    print("G-code, łuki, MVS i zapis programu OK")


if __name__ == "__main__":
    with subprocess.Popen([str(EXE)], stdin=subprocess.PIPE, stdout=subprocess.PIPE) as proces:
        try:
            test(proces)
        finally:
            proces.stdin.close()
