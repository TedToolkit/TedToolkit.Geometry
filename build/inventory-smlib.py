"""Generate the port inventory from the pinned NVIDIA source archive."""

import argparse
import csv
from fnmatch import fnmatchcase
from hashlib import file_digest
import io
import json
from pathlib import Path, PurePosixPath
from posixpath import normpath
import re
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
PORTING = ROOT / "docs" / "porting"
PIN = json.loads((ROOT / "smlib-pin.json").read_text(encoding="utf-8"))
OWNERSHIP = json.loads((PORTING / "smlib-ownership.json").read_text(encoding="utf-8"))
KERNEL_ROOTS = ("source/SMLib/", "source/SM_API/")
TEST_ROOTS = ("tests/prog_test/", "tests/SM_API_test/")
FIXTURE_ROOTS = ("TestFiles/pt_TestFiles/", "TestFilesSmb/")
DOC_ROOTS = (".agents/docs/", ".agents/operations/", ".agents/skills/smlib-kernel-", ".agents/skills/smlib-brep-model/")
DEPENDENCY_PATHS = ("premake5-libraries.lua", "premake5-public.lua", "premake5.lua",
                    "prebuild.toml", "deps/", "THIRD_PARTY_NOTICES.md", "BUILDING.md")
INCLUDE = re.compile(r'^\s*#\s*include[ \t]+([<"])([^>"]+)[>"]', re.MULTILINE)
EXPORT = re.compile(r'^\s*SMAPI_EXPORT\s+\S+\s+(SmApi\w+)\s*\(', re.MULTILINE)
COMMENT = re.compile(r'/\*.*?\*/|//[^\r\n]*', re.DOTALL)


def without_comments(source):
    return COMMENT.sub(lambda match: "\n" * match[0].count("\n"), source)


def owners(section):
    result = {}
    for batch, stems in OWNERSHIP[section].items():
        for stem in stems:
            if stem in result:
                raise ValueError(f"Duplicate owner for {stem}")
            result[stem] = batch
    return result


def api_owner(path, name, source_owners):
    overrides = [
        batch for batch, patterns in OWNERSHIP["apiOverrides"].items()
        if any(fnmatchcase(name, pattern) for pattern in patterns)
    ]
    if len(overrides) > 1:
        raise ValueError(f"Conflicting owners for {name}: {overrides}")
    stem = PurePosixPath(path).stem
    if overrides:
        return overrides[0]
    return OWNERSHIP["apiDefaults"].get(stem, source_owners[stem])


def quote_table(header, rows):
    buffer = io.StringIO(newline="")
    writer = csv.writer(buffer, delimiter="\t", lineterminator="\n")
    writer.writerow(header)
    writer.writerows(rows)
    return buffer.getvalue()


def inventory(archive):
    source_owners = owners("stems")
    test_owners = owners("testOwners")
    entries = {
        info.filename.split("/", 1)[1]: info
        for info in archive.infolist() if not info.is_dir()
    }
    paths = sorted(entries)
    headers = {}
    for path in paths:
        if path.endswith(".h"):
            headers.setdefault(PurePosixPath(path).name.casefold(), []).append(path)
    selected = []
    includes = []
    exports = []

    for path in paths:
        file = PurePosixPath(path)
        if path.startswith(KERNEL_ROOTS):
            kind = "kernel" if path.startswith(KERNEL_ROOTS[0]) else "operation-api"
            batch = source_owners[file.stem]
        elif path.startswith(TEST_ROOTS):
            kind, batch = "native-test", test_owners[file.stem]
        elif path.startswith(FIXTURE_ROOTS):
            kind, batch = "native-fixture", "reference"
        elif path.startswith(DOC_ROOTS):
            kind, batch = "upstream-doc", "reference"
        elif path.startswith(DEPENDENCY_PATHS):
            kind, batch = "upstream-build", "reference"
        else:
            continue
        selected.append((path, kind, batch, entries[path].file_size))

        if file.suffix not in (".cpp", ".h"):
            continue
        source = without_comments(archive.read(entries[path]).decode("utf-8-sig", errors="replace"))
        parent = file.parent.as_posix()
        project = "/".join(file.parts[:2])
        for delimiter, include in sorted(set(INCLUDE.findall(source))):
            include = include.replace("\\", "/")
            local = (normpath(f"{parent}/{include}"), normpath(f"{project}/inc/{include}"))
            by_name = [header for header in headers.get(PurePosixPath(include).name.casefold(), ())
                       if header.casefold().endswith("/" + include.casefold())]
            resolved = next((candidate for candidate in local if candidate in entries), "")
            if not resolved and len(by_name) == 1:
                resolved = by_name[0]
            candidates = resolved or "|".join(by_name)
            origin = "internal" if resolved else "ambiguous" if by_name else "external"
            includes.append((path, include, origin, candidates, "quote" if delimiter == '"' else "angle"))

        if kind != "operation-api" or file.parent.name != "inc":
            continue
        for match in EXPORT.finditer(source):
            symbol = match[1]
            line = source.count("\n", 0, match.start(1)) + 1
            exports.append((symbol, path, line, api_owner(path, symbol, source_owners)))

    return {
        "smlib-files.tsv": quote_table(("path", "kind", "owner", "bytes"), selected),
        "smlib-includes.tsv": quote_table(("file", "include", "origin", "resolution", "form"), includes),
        "sm-api-exports.tsv": quote_table(("symbol", "header", "line", "batch"), sorted(exports)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--check", action="store_true", help="verify the checked-in files")
    args = parser.parse_args()

    with args.archive.open("rb") as stream:
        actual = file_digest(stream, "sha256").hexdigest()
    if actual != PIN["sourceArchiveSha256"]:
        raise ValueError(f"Expected the source archive for {PIN['commit']}, got SHA-256 {actual}")

    with ZipFile(args.archive) as archive:
        tables = inventory(archive)
    for filename, contents in tables.items():
        path = PORTING / filename
        if args.check:
            if path.read_text(encoding="utf-8") != contents:
                raise ValueError(f"Stale inventory: {path}")
        else:
            path.write_text(contents, encoding="utf-8", newline="\n")
        print(f"{filename}: {contents.count(chr(10)) - 1} rows")


if __name__ == "__main__":
    main()
