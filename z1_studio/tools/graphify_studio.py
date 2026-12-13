"""Build the local Graphify visualization, including Studio's Qt bindings."""
import base64
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
from urllib.request import urlopen


def localize_viewer(path):
    """Cache Graphify's pinned viewer alongside the HTML for offline browsing."""
    html = path.read_text()
    script = re.search(r'<script src="(https://unpkg.com/vis-network@[^"]+)"\s+'
                       r'integrity="sha384-([^"]+)"\s+crossorigin="anonymous"></script>', html)
    if not script:
        return
    library = path.with_name("vis-network.min.js")
    digest = base64.b64decode(script[2])
    if not library.exists() or hashlib.sha384(library.read_bytes()).digest() != digest:
        with urlopen(script[1], timeout=30) as response:
            data = response.read()
        if hashlib.sha384(data).digest() != digest:
            raise ValueError("Graphify viewer integrity check failed")
        library.write_bytes(data)
    path.write_text(html.replace(script[0], f'<script src="{library.name}"></script>'))


def build():
    os.chdir(Path(__file__).resolve().parents[1])
    path = Path("graphify-out/graph.json")
    # Graphify merges an existing graph even with --force, retaining old QML.
    previous = path.with_suffix(".previous.json")
    if path.exists():
        path.replace(previous)
    try:
        subprocess.run(["graphify", "extract", ".", "--code-only", "--force"], check=True)
        add_qml(path)
        subprocess.run(["graphify", "cluster-only", ".", "--no-label"], check=True)
    except BaseException:
        if previous.exists():
            previous.replace(path)
        raise
    localize_viewer(path.with_name("graph.html"))


def add_qml(path):
    graph = json.loads(path.read_text())
    ids = {(n["source_file"], n["label"]): n["id"] for n in graph["nodes"]}

    def link(source, target, relation, file, line):
        graph["links"].append(dict(source=source, target=target, relation=relation,
                                   source_file=str(file), source_location=f"L{line}",
                                   confidence="EXTRACTED", confidence_score=1.0, weight=1.0))

    components = {p.stem: p for p in sorted(Path("qml").glob("*.qml"))}
    types = {name: f"qml_{name}" for name in components}
    for name, file in components.items():
        graph["nodes"].append(dict(id=types[name], label=file.name, file_type="code",
                                   source_file=str(file), source_location="L1"))
    types["MeshGeometry"] = ids["src/MeshGeometry.h", "MeshGeometry"]

    main = "src/main.cpp"
    entry = ids[main, "main.cpp"]
    objects = {}
    bindings = {}
    for line, code in enumerate(Path(main).read_text().splitlines(), 1):
        if match := re.search(r'z1::(\w+)\s+(\w+)\(', code):
            objects[match[2]] = match[1]
        if match := re.search(r'qmlRegisterSingletonInstance\(.*"(\w+)",\s*&(\w+)\)', code):
            alias, variable = match.groups()
            cls = objects[variable]
            bindings[alias] = ids[f"src/{cls}.h", cls]
            link(entry, bindings[alias], f"registers as {alias}", main, line)
        if match := re.search(r'loadFromModule\("Z1Studio",\s*"(\w+)"', code):
            link(entry, types[match[1]], "loads", main, line)

    # One edge per dependency, citing the first use in the component.
    for name, file in components.items():
        seen = set()
        for line, code in enumerate(file.read_text().splitlines(), 1):
            code = code.split("//", 1)[0]
            for target in re.findall(r"\b(\w+)\s*\{", code):
                if target in types and target not in seen:
                    link(types[name], types[target], "instantiates", file, line)
                    seen.add(target)
            for alias in re.findall(r"\b(\w+)\.", code):
                if alias in bindings and alias not in seen:
                    link(types[name], bindings[alias], f"uses {alias}", file, line)
                    seen.add(alias)

    path.write_text(json.dumps(graph, ensure_ascii=False))


if __name__ == "__main__":
    build()
