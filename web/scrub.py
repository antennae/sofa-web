"""Replace this machine's build path inside dist/ with a neutral one of the same length.
Same length keeps every offset in the wasm binary valid. Run by build.sh after linking."""
import pathlib, sys
root = pathlib.Path(__file__).resolve().parent.parent
old = str(root).encode()
new = b"/build" + b"/" * (len(old) - len(b"/build") - len(b"/sofa_web")) + b"/sofa_web"
assert len(new) == len(old), (old, new)
for name in ("sofa.wasm", "sofa.js"):
    p = pathlib.Path(__file__).resolve().parent / "dist" / name
    data = p.read_bytes()
    n = data.count(old)
    p.write_bytes(data.replace(old, new))
    print(f"{name}: {n} path(s) replaced")
home = str(pathlib.Path.home()).encode()
left = sum((pathlib.Path(__file__).resolve().parent / "dist" / n).read_bytes().count(home) for n in ("sofa.wasm", "sofa.js"))
if left:
    sys.exit(f"{left} home-directory strings remain in dist/")
