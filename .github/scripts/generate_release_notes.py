#!/usr/bin/env python3
"""
Automatically discovers all Pull Requests merged between the previous release tag
and the current release tag (including feature PRs merged into `development`
and rolled into `main` via a Release PR), categorizes them by PR title/labels,
and generates structured Pre-release (UAT) or Production Release notes.
"""

import json
import os
import re
import subprocess
import sys
import urllib.error
import urllib.request

PRERELEASE_MARKERS = ("-uat", "-rc", "-alpha", "-beta", "-morse")


def run_git(args):
    res = subprocess.run(["git"] + args, capture_output=True, text=True, check=False)
    return res.stdout.strip()


def is_prerelease_tag(tag_name):
    lower = tag_name.lower()
    return any(m in lower for m in PRERELEASE_MARKERS)


def find_previous_tag(current_tag, current_is_prerelease):
    raw_tags = run_git(["tag", "--merged", "HEAD", "--sort=-v:refname"])
    tags = [t.strip() for t in raw_tags.splitlines() if t.strip() and t.strip() != current_tag]
    if not tags:
        return None

    if current_is_prerelease:
        return tags[0]

    # Production release: compare against the previous production release tag
    # so all features tested across UAT pre-releases are summarized cleanly.
    for t in tags:
        if not is_prerelease_tag(t):
            return t
    return tags[0]


def api_get(url, token):
    headers = {
        "Accept": "application/vnd.github+json",
        "User-Agent": "release-notes-generator",
    }
    if token:
        headers["Authorization"] = f"Bearer {token}"
    req = urllib.request.Request(url, headers=headers)
    with urllib.request.urlopen(req, timeout=20) as resp:
        return json.loads(resp.read().decode("utf-8"))


def discover_prs(repo, prev_tag, token):
    rev_range = f"{prev_tag}..HEAD" if prev_tag else "HEAD"
    shas = [s.strip() for s in run_git(["rev-list", "--max-count=120", rev_range]).splitlines() if s.strip()]

    prs_by_num = {}

    # 1. Fast regex discovery from commit subjects (merge & squash commits)
    subjects = run_git(["log", "--format=%s", rev_range]).splitlines()
    pr_nums_from_msg = set()
    for subj in subjects:
        m_merge = re.search(r"Merge pull request #(\d+)", subj)
        if m_merge:
            pr_nums_from_msg.add(int(m_merge.group(1)))
        m_squash = re.search(r"\(#(\d+)\)$", subj)
        if m_squash:
            pr_nums_from_msg.add(int(m_squash.group(1)))

    for num in sorted(pr_nums_from_msg):
        try:
            pr = api_get(f"https://api.github.com/repos/{repo}/pulls/{num}", token)
            prs_by_num[num] = pr
        except Exception:
            pass

    # 2. Commit-to-PR association API (captures PRs merged into `development` earlier)
    for sha in shas[:80]:
        try:
            items = api_get(f"https://api.github.com/repos/{repo}/commits/{sha}/pulls", token)
            for pr in items:
                num = pr.get("number")
                if num and num not in prs_by_num:
                    prs_by_num[num] = pr
        except Exception:
            pass

    return [prs_by_num[k] for k in sorted(prs_by_num)]


def classify_pr(pr):
    title = (pr.get("title") or "").strip()
    lower = title.lower()
    labels = {lbl.get("name", "").lower() for lbl in pr.get("labels", [])}

    if lower.startswith(("feat", "feature")) or labels & {"feat", "feature", "enhancement"}:
        return "features"
    if lower.startswith(("fix", "bugfix", "hotfix")) or labels & {"fix", "bug", "bugfix"}:
        return "fixes"
    if lower.startswith(("perf", "refactor", "style", "ci", "build", "test")) or labels & {"perf", "refactor", "ci", "build"}:
        return "improvements"
    if lower.startswith("docs") or "docs" in labels:
        return "docs"
    if lower.startswith(("release", "chore")) or labels & {"release", "chore"}:
        return "release"
    return "features"


def main():
    repo = os.environ["GITHUB_REPOSITORY"]
    token = os.environ.get("GITHUB_TOKEN", "")
    current_tag = os.environ["CURRENT_TAG"]
    is_pre = os.environ.get("IS_PRERELEASE", "false").lower() == "true"
    repo_kind = os.environ.get("REPO_KIND", "pc-bridge")
    output_file = os.environ.get("OUTPUT_FILE", "release_notes.md")

    prev_tag = find_previous_tag(current_tag, is_pre)
    prs = discover_prs(repo, prev_tag, token)

    categories = {
        "features": ("🚀 Features", []),
        "fixes": ("🐛 Bug Fixes", []),
        "improvements": ("⚡ Improvements & CI", []),
        "docs": ("📚 Documentation", []),
        "release": ("📦 Releases & Maintenance", []),
    }

    for pr in prs:
        cat = classify_pr(pr)
        num = pr["number"]
        title = pr["title"]
        user = (pr.get("user") or {}).get("login", "contributor")
        url = pr.get("html_url", "")
        categories[cat][1].append(f"- {title} ([#{num}]({url})) by @{user}")

    lines = []

    if "-morse" in current_tag.lower():
        lines.extend([
            "> [!NOTE]",
            "> **Special Variant Release (Morse Code Edition):** Includes the non-blocking Serial Morse Code Engine (`A1:<msg>:` on CH5 / `A2:<msg>:` on CH6).",
            "",
        ])
    elif is_pre:
        lines.extend([
            "> [!IMPORTANT]",
            f"> **UAT Pre-release (`{current_tag}`):** Built from `main`/`development` for User Acceptance Testing (UAT) before final production release.",
            ">",
            "> **UAT Sign-off Checklist:**",
            "> - [ ] Download and verify the attached release package",
            "> - [ ] Confirm serial telemetry / hardware behavior on target setup",
            "> - [ ] Promote to production release once verified",
            "",
        ])

    range_label = f"`{prev_tag}..{current_tag}`" if prev_tag else f"`{current_tag}` (initial baseline)"
    lines.append(f"### What's Changed ({range_label})")
    lines.append("")

    has_prs = False
    for key in ("features", "fixes", "improvements", "docs", "release"):
        heading, entries = categories[key]
        if entries:
            has_prs = True
            lines.append(f"#### {heading}")
            lines.extend(entries)
            lines.append("")

    if not has_prs:
        commits = run_git(["log", "--format=- %s (%h)", f"{prev_tag}..HEAD" if prev_tag else "HEAD"])
        lines.append("#### 📝 Commits")
        lines.append(commits or "- Release build")
        lines.append("")

    if repo_kind == "firmware":
        lines.extend([
            "### 📦 Microcontroller Release Assets",
            f"- **`Universal-RC-Firmware-{current_tag}.zip`** — Complete Arduino `.ino` sketches (`transmitter/` + `receiver/`), compiled `.hex` binaries (Uno & Nano), documentation, and flashing guide.",
            f"- **`transmitter-{current_tag}-uno.hex`** — Pre-compiled firmware for **Arduino Uno R3**.",
            f"- **`receiver-{current_tag}-nano.hex`** — Pre-compiled firmware for **Arduino Nano**.",
            "",
            "### 🔗 Companion Repository",
            "- PC Key-Mapping & Gaming Software: **[Universal-RC-PC-Gamepad-Bridge](https://github.com/Arkadip2007/Universal-RC-PC-Gamepad-Bridge)**",
        ])
    else:
        lines.extend([
            "### 📦 Windows Release Assets",
            f"- **Standalone `.exe`** — Ready-to-run Windows executable (Run as Administrator for full-screen / DirectX games like *Need for Speed*).",
            f"- **Portable `.zip`** — Complete bundle including executable, Python source, `profile_default.json`, launcher `.bat`, `requirements.txt`, and `drivers/ViGEmBus_Setup.exe`.",
            "",
            "### 🔗 Companion Repository",
            "- Arduino TX/RX Hardware & Firmware: **[Universal-RC-Transmitter-Receiver](https://github.com/Arkadip2007/Universal-RC-Transmitter-Receiver)** (enable Receiver USB telemetry on V5–V7 with **D5 x 6 clicks**).",
        ])

    if prev_tag:
        lines.extend([
            "",
            f"**Full Changelog:** https://github.com/{repo}/compare/{prev_tag}...{current_tag}",
        ])

    with open(output_file, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    print(f"Generated {output_file} with {len(prs)} PR(s) from range {range_label}")


if __name__ == "__main__":
    main()
