"""Kompilacja rdzenia symulatora. Nie uruchamia uploadu ani PlatformIO."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "sim"
EXE = SIM / ("ploter_core.exe" if os.name == "nt" else "ploter_core")


def parser_dir(wskazany):
    if wskazany:
        miejsca = [Path(wskazany).expanduser().resolve()]
    else:
        miejsca = []
        for root in (ROOT, ROOT.parent, Path.cwd()):
            for folder in (".pio/libdeps/ota", ".pio/libdeps/esp32dev", "lib", "sim/vendor"):
                miejsca.append(root / folder)
    for folder in miejsca:
        if folder.is_dir():
            for f in folder.rglob("GCodeParser.h"):
                if (f.parent / "GCodeParser.cpp").is_file():
                    return f.parent
    raise SystemExit("Brak GCodeParser.h i GCodeParser.cpp. Skopiuj folder GCodeParser z "
                     ".pio/libdeps/ota do sim/vendor lub użyj --parser ŚCIEŻKA.")


def kompilator():
    wybor = os.getenv("CXX") or shutil.which("g++") or shutil.which("clang++") or shutil.which("cl")
    if wybor or os.name != "nt":
        return wybor
    for katalog in (r"C:\msys64\ucrt64\bin", r"C:\msys64\mingw64\bin", r"C:\mingw64\bin"):
        plik = Path(katalog) / "g++.exe"
        if plik.is_file():
            os.environ["PATH"] = katalog + os.pathsep + os.environ.get("PATH", "")
            return str(plik)
    vswhere = Path(os.getenv("ProgramFiles(x86)", r"C:\Program Files (x86)")) / "Microsoft Visual Studio/Installer/vswhere.exe"
    if vswhere.is_file():
        vs = subprocess.check_output([str(vswhere), "-latest", "-products", "*", "-requires",
                                      "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                                      "-property", "installationPath", "-utf8"]).decode("utf-8-sig").strip()
        bat = Path(vs) / "VC/Auxiliary/Build/vcvars64.bat"
        if vs and bat.is_file():
            env = subprocess.check_output(f'call "{bat}" >nul && set', shell=True)
            for linia in env.decode("mbcs", "replace").splitlines():
                klucz, sep, wartosc = linia.partition("=")
                if klucz and sep:
                    os.environ[klucz] = wartosc
            return shutil.which("cl")


def build():
    arg = argparse.ArgumentParser()
    arg.add_argument("--parser", help="Katalog używanej biblioteki GCodeParser")
    args = arg.parse_args()
    parser = parser_dir(args.parser)
    print("GCodeParser:", parser, flush=True)
    src = [str(SIM / "core.cpp"), str(parser / "GCodeParser.cpp")]
    inc = [str(SIM), str(ROOT / "include"), str(parser)]
    compiler = kompilator()
    if not compiler:
        raise SystemExit("Brak kompilatora C++17. Użyj g++ (MinGW-w64) w PATH "
                         "lub uruchom skrypt z Developer Command Prompt dla Visual Studio.")
    if Path(compiler).stem.lower() == "cl":
        cmd = [compiler, "/nologo", "/std:c++17", "/O2", "/EHsc", "/utf-8",
               "/D_CRT_SECURE_NO_WARNINGS", "/D_USE_MATH_DEFINES", "/DARDUINO=10819",
               *["/I"+d for d in inc], *src, "/Fe:"+str(EXE)]
    else:
        cmd = [compiler, "-std=c++17", "-O2", "-DARDUINO=10819",
               *["-I"+d for d in inc], *src, "-o", str(EXE)]
        if os.name == "nt" and Path(compiler).stem.lower() == "g++":
            cmd += ["-static", "-static-libstdc++", "-static-libgcc"]
    sys.exit(subprocess.call(cmd, cwd=SIM))


if __name__ == "__main__":
    build()
