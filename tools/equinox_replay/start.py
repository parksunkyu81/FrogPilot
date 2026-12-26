"""What run.bat starts: checks the packages first, offers to install what is missing, then opens the program."""
import importlib
import subprocess
import sys

# import name -> pip name. idna is not used directly: aiohttp needs it, and it can go missing by itself
PACKAGES = {"idna": "idna", "aiohttp": "aiohttp", "av": "av", "capnp": "pycapnp", "numpy": "numpy", "zstandard": "zstandard"}


def missing():
  out = {}
  importlib.invalidate_caches()
  for name, pip in PACKAGES.items():
    try:
      importlib.import_module(name)
    except ImportError as e:
      out[PACKAGES.get(e.name, e.name if e.name and e.name.split(".")[0] != name else pip)] = str(e)
  return out


def main():
  need = missing()
  if need:
    print("재생기에 필요한 파이썬 패키지가 없습니다:")
    for name, why in need.items():
      print(f"  - {name}  ({why})")
    if input("\n지금 인터넷에서 받아 설치할까요? [y/n] ").strip().lower() not in ("y", "yes", "ㅛ"):
      return 1
    if subprocess.run([sys.executable, "-m", "pip", "install", "--disable-pip-version-check", *need], check=False).returncode != 0:
      print("\n설치하지 못했습니다. 위의 오류 내용을 보내 주세요.")
      return 1
    # a module that failed half way stays broken in this process: check in a new one
    return subprocess.run([sys.executable, __file__, *sys.argv[1:]], check=False).returncode
  import app
  app.main()
  return 0


if __name__ == "__main__":
  sys.exit(main())
