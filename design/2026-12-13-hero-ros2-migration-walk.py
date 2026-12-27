#!/usr/bin/env python3
"""List the ROS packages that a robot still needs migrated to ROS 2, in the order to port them.

Walks the tue-env targets from the given roots. Each `ros` target is resolved to its source for the chosen distro,
the same way tue-install does, and the dependencies in its package.xml are followed (test_depend included). A git
package counts as migrated when its package.xml uses ament, and as ROS 1 when it uses catkin.

The ROS 1 packages are then put in layers: a package is in layer N when all its ROS 1 dependencies are in lower
layers, so layer 0 can be ported right away. Packages with a migration branch (`ros2` or `ros2-<repo>`) and those
passed with --exclude (dropped or replaced) are left out of the layers.

Needs `gh` (authenticated), `apt-cache` with the ROS 2 apt repository, PyYAML and catkin_pkg. Example, for the
targets on master:

    mkdir /tmp/targets && git -C tue-env-targets archive origin/master | tar -x -C /tmp/targets
    ./2026-12-13-hero-ros2-migration-walk.py --targets /tmp/targets hero1 hero2 hero-dev-full
"""

import argparse
import collections
import json
import os
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from catkin_pkg.condition import evaluate_condition

DEPEND_TAGS = (
    "build_depend",
    "buildtool_depend",
    "build_export_depend",
    "buildtool_export_depend",
    "exec_depend",
    "depend",
    "run_depend",
    "test_depend",
)


class Walker:
    def __init__(self, targets: Path, cache: Path, distro: str, ubuntu: str):
        self.targets = targets
        self.cache = cache
        self.distro = distro
        self.ubuntu = ubuntu
        apt = subprocess.run(["apt-cache", "pkgnames", f"ros-{distro}-"], capture_output=True, text=True, check=True)
        self.apt = set(apt.stdout.split())
        self.nodes = {}
        self.edges = {}

    def _cached(self, key: str, fetch):
        path = self.cache / re.sub(r"[^A-Za-z0-9_.-]", "_", key)
        if path.exists():
            text = path.read_text()
            return None if text == "__NONE__" else text
        text = fetch()
        path.write_text("__NONE__" if text is None else text)
        return text

    def _gh(self, *args: str):
        result = subprocess.run(["gh", "api", *args], check=False, capture_output=True, text=True)
        return result.stdout if result.returncode == 0 else None

    def gh_file(self, repo: str, path: str, ref: str | None):
        url = f"repos/{repo}/contents/{path}" + (f"?ref={ref}" if ref else "")
        return self._cached(f"{repo}@{ref}@{path}", lambda: self._gh("-H", "Accept: application/vnd.github.raw", url))

    def gh_has_branch(self, repo: str, branch: str) -> bool:
        return self._cached(f"branch@{repo}@{branch}", lambda: self._gh(f"repos/{repo}/branches/{branch}")) is not None

    @staticmethod
    def _for_release(item: dict, key: str, release: str):
        """Value of key in an install.yaml item: top level first, then under the release, then under default."""
        if key in item:
            return item[key]
        for section in (release, "default"):
            if section in item:
                return (item[section] or {}).get(key)
        return None

    def parse_package_xml(self, text: str, ros_version: int):
        doc = ET.fromstring(text)
        env = dict(
            os.environ,
            ROS_VERSION=str(ros_version),
            ROS_DISTRO=self.distro if ros_version == 2 else "noetic",
            ROS_PYTHON_VERSION="3",
        )
        deps = {
            e.text.strip()
            for tag in DEPEND_TAGS
            for e in doc.findall(tag)
            if e.text and evaluate_condition(e.attrib.get("condition"), env)
        }
        build_types = [e.text or "" for export in doc.findall("export") for e in export if e.tag == "build_type"]
        buildtools = [e.text or "" for e in doc.findall("buildtool_depend")]
        return deps, build_types, buildtools

    def kind_of(self, text: str) -> str:
        deps, build_types, buildtools = self.parse_package_xml(text, 2)
        if any(t.startswith("ament") for t in build_types + buildtools):
            return "ros2"
        if "catkin" in build_types + buildtools or "catkin" in deps:
            return "ros1"
        return "unknown"

    def target_dir(self, name: str):
        for candidate in (f"ros-{name}", name):
            if (self.targets / candidate).is_dir():
                return candidate
        return None

    def visit(self, name: str):
        if name in self.nodes:
            return
        info = {"name": name}
        self.nodes[name] = info
        self.edges[name] = set()
        directory = self.targets / name
        if not directory.is_dir():
            info["kind"] = "missing-target"
            return
        children = []
        install_bash = directory / "install.bash"
        if install_bash.exists():
            children += re.findall(r"tue-install-target(?:-now)?\s+([\w.-]+)", install_bash.read_text())
        install_yaml = directory / "install.yaml"
        items = yaml.safe_load(install_yaml.read_text()) if install_yaml.exists() else None
        for item in items or []:
            item_type = item.get("type")
            if item_type in ("target", "target-now"):
                child = self._for_release(item, "name", self.ubuntu)
                if child:
                    children.append(child)
            elif item_type == "ros":
                children += self._visit_ros(info, self._for_release(item, "source", self.distro))
        for child in children:
            self.edges[name].add(child)
            self.visit(child)

    def _visit_ros(self, info: dict, source: dict | None) -> list:
        if source is None:
            info["kind"] = "ros-skipped"
            return []
        if source["type"] == "system":
            info["kind"] = "ros-system"
            info["apt_ok"] = f"ros-{self.distro}-{source['name']}" in self.apt
            return []
        match = re.match(r"https://github.com/([^/]+/[^/.]+?)(?:\.git)?$", source["url"])
        if not match:
            info["kind"] = "ros-git-nongithub"
            return []
        repo, version, subdir = match.group(1), source.get("version"), source.get("sub-dir")
        info.update(repo=repo, version=version, subdir=subdir)
        path = f"{subdir}/package.xml" if subdir else "package.xml"
        text = self.gh_file(repo, path, version)
        if text is None:
            info["kind"] = "ros-git-nopkgxml"
            return []
        kind = self.kind_of(text)
        info["kind"] = f"ros-git-{kind}"
        deps, _, _ = self.parse_package_xml(text, 2 if kind == "ros2" else 1)
        info["deps"] = sorted(deps)
        if kind != "ros2":
            for branch in ("ros2", f"ros2-{repo.split('/')[1]}"):
                if self.gh_has_branch(repo, branch):
                    info["ros2_branch"] = branch
                    break
        children = []
        for dep in sorted(deps):
            target = self.target_dir(dep)
            if target:
                children.append(target)
            else:
                info.setdefault("unresolved", []).append(dep)
        return children

    def layers(self, exclude: set) -> dict:
        ros1 = {k for k, n in self.nodes.items() if n.get("kind") == "ros-git-ros1"}
        todo = {k for k in ros1 if not self.nodes[k].get("ros2_branch")} - exclude
        deps = {k: {d for d in self.edges[k] if d in todo and d != k} for k in todo}
        layer = {}
        while len(layer) < len(todo):
            ready = {k for k in todo - layer.keys() if deps[k] <= layer.keys()}
            if not ready:
                raise RuntimeError(f"dependency cycle among {sorted(todo - layer.keys())}")
            level = len(set(layer.values()))
            layer.update(dict.fromkeys(ready, level))
        dependents = collections.Counter(d for k in todo for d in deps[k])
        return {k: (layer[k], dependents[k]) for k in todo}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("roots", nargs="+", help="targets to start from, e.g. hero1 hero2 hero-dev-full")
    parser.add_argument("--targets", type=Path, required=True, help="checkout of tue-env-targets")
    parser.add_argument("--distro", default="jazzy")
    parser.add_argument("--ubuntu", default="noble")
    parser.add_argument("--cache", type=Path, default=Path.home() / ".cache" / "hero-ros2-migration-walk")
    parser.add_argument("--exclude", nargs="*", default=[], help="ROS 1 packages left out of the layers")
    parser.add_argument("--json", type=Path, help="write the whole graph to this file")
    args = parser.parse_args()

    args.cache.mkdir(parents=True, exist_ok=True)
    walker = Walker(args.targets, args.cache, args.distro, args.ubuntu)
    for root in args.roots:
        walker.visit(root)

    kinds = collections.Counter(n.get("kind", "target") for n in walker.nodes.values())
    print(f"{len(walker.nodes)} targets: " + ", ".join(f"{k} {v}" for k, v in sorted(kinds.items())))
    not_in_apt = sorted(k for k, n in walker.nodes.items() if n.get("kind") == "ros-system" and not n["apt_ok"])
    print(f"ros-system targets missing from apt: {' '.join(not_in_apt) or '-'}")
    with_branch = sorted(f"{k} ({n['ros2_branch']})" for k, n in walker.nodes.items() if n.get("ros2_branch"))
    print(f"ROS 1 packages with a migration branch: {' '.join(with_branch) or '-'}")

    exclude = {walker.target_dir(p) or p for p in args.exclude}
    layers = walker.layers(exclude)
    for level in sorted({lvl for lvl, _ in layers.values()}):
        print(f"\nLayer {level}:")
        for name in sorted(k for k, (lvl, _) in layers.items() if lvl == level):
            print(f"  {name.removeprefix('ros-')} ({layers[name][1]} dependents)")

    if args.json:
        edges = {k: sorted(v) for k, v in walker.edges.items()}
        args.json.write_text(json.dumps({"nodes": walker.nodes, "edges": edges}, indent=1))


if __name__ == "__main__":
    main()
