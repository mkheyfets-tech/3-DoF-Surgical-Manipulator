# Compiles sdk_reader.cpp against the local Force Dimension SDK
import argparse
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdk", type=Path, default=HERE.parent / "sdk-3.17.7")
    args = parser.parse_args()

    libraries = list(args.sdk.glob("lib/release/mac-*-clang/libdhd.*.dylib"))
    if not libraries:
        parser.error("No macOS SDK library found")

    native = [x for x in libraries if "arm64" in str(x)]
    lib = (native or libraries)[0].resolve()
    arch = "arm64" if "arm64" in str(lib) else "x86_64"
    output = HERE / "sdk_reader"

    subprocess.run(
        [
            "xcrun", "clang++", "-std=c++17", "-O2", "-arch", arch,
            "-DMACOSX", "-fsigned-char",
            "-I" + str(args.sdk / "include"),
            str(HERE / "sdk_reader.cpp"),
            str(lib),
            "-framework", "IOKit",
            "-framework", "CoreFoundation",
            "-o", str(output),
        ],
        check=True,
    )

    # Point the binary to the local SDK library path
    subprocess.run(["install_name_tool", "-change", lib.name, str(lib), str(output)], check=True)
    print(f"Built {arch} reader: {output}")
    subprocess.run([str(output), "--version"], check=True)


if __name__ == "__main__":
    main()
