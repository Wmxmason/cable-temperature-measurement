#!/usr/bin/env python3
"""Check that all trailing /* ... */ comments in C/H files start at 1-based column 80."""

import os
import sys
import unicodedata

TARGET_COL = 80
DEFAULT_DIRS = ("Core", "Driver", "Middlewares", "Tasks", "tests")


def visual_width(text):
    """Return 1-based visual display column width (East Asian W/F = 2)."""
    width = 0
    for ch in text:
        width += 2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
    return width


def check_file(path):
    """Return a list of style violation strings for a single C/H source file."""
    violations = []
    in_block = False

    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for lineno, raw_line in enumerate(handle, start=1):
            line = raw_line.rstrip("\r\n")
            if "\t" in line:
                tab_idx = line.find("\t")
                tab_col = visual_width(line[:tab_idx]) + 1
                violations.append(
                    f"{path}:{lineno}:{tab_col}: tab character is not allowed; "
                    "use 4 spaces for indentation"
                )
            i = 0
            n = len(line)
            in_str = False
            in_char = False

            while i < n:
                if in_block:
                    end = line.find("*/", i)
                    if end == -1:
                        i = n
                    else:
                        in_block = False
                        i = end + 2
                    continue

                ch = line[i]
                if in_str:
                    if ch == "\\" and i + 1 < n:
                        i += 2
                        continue
                    if ch == '"':
                        in_str = False
                    i += 1
                    continue

                if in_char:
                    if ch == "\\" and i + 1 < n:
                        i += 2
                        continue
                    if ch == "'":
                        in_char = False
                    i += 1
                    continue

                if ch == '"':
                    in_str = True
                    i += 1
                    continue

                if ch == "'":
                    in_char = True
                    i += 1
                    continue

                if ch == "/" and i + 1 < n and line[i + 1] == "/":
                    col = visual_width(line[:i]) + 1
                    violations.append(
                        f"{path}:{lineno}:{col}: C++ '//' comment is not allowed; "
                        "use '/* ... */' (col 80 for trailing or standalone line)"
                    )
                    break

                if ch == "/" and i + 1 < n and line[i + 1] == "*":
                    prefix = line[:i]
                    end = line.find("*/", i + 2)
                    col = visual_width(prefix) + 1

                    if prefix.strip() == "":
                        if end == -1:
                            in_block = True
                            break
                        i = end + 2
                        continue

                    if end == -1:
                        violations.append(
                            f"{path}:{lineno}:{col}: multi-line comment must not start "
                            "after code; move to standalone lines"
                        )
                        in_block = True
                        break

                    suffix = line[end + 2 :]
                    if suffix.strip() != "":
                        violations.append(
                            f"{path}:{lineno}:{col}: mid-line comment after code is "
                            "not allowed; move to standalone line or trailing col 80"
                        )
                    elif "\t" in prefix:
                        pass
                    elif col != TARGET_COL:
                        violations.append(
                            f"{path}:{lineno}:{col}: trailing comment starts at col {col}, "
                            f"expected col {TARGET_COL}"
                        )
                    elif i == 0 or prefix[-1] != " ":
                        violations.append(
                            f"{path}:{lineno}:{col}: trailing comment must be preceded "
                            "by at least one space"
                        )
                    i = end + 2
                    continue

                i += 1

    return violations


def collect_files(repo_root, args):
    """Collect .c and .h files from CLI args or default application directories."""
    targets = args if args else [os.path.join(repo_root, d) for d in DEFAULT_DIRS]
    files = []

    for item in targets:
        if os.path.isfile(item):
            if item.endswith((".c", ".h")):
                files.append(item)
        elif os.path.isdir(item):
            for dirpath, dirnames, filenames in os.walk(item):
                dirnames.sort()
                for name in sorted(filenames):
                    if name.endswith((".c", ".h")):
                        files.append(os.path.join(dirpath, name))

    return files


def main(argv):
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    files = collect_files(repo_root, argv)
    all_violations = []

    for filepath in files:
        all_violations.extend(check_file(filepath))

    if all_violations:
        for msg in all_violations:
            print(msg, file=sys.stderr)
        print(
            f"check_style_80col: FAIL ({len(all_violations)} violation(s) in {len(files)} files)",
            file=sys.stderr,
        )
        return 1

    print(f"check_style_80col: PASS ({len(files)} files checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
