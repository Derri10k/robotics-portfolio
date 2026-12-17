"""The verification dashboard: every result in one web page.

The Markdown reports are good for reviewing one thing at a time. The dashboard puts the whole
picture on a single page, so anyone (a reviewer, an interviewer, a future you) can see at a glance
whether the robot software is verified, and drill into why:

    requirements   is every system requirement verified, and by what evidence?
    scenarios      which scenarios ran, and how close each requirement came to its limit
    campaigns      Monte Carlo results with their confidence bounds, drawn against the target
    regression     which metrics moved since the accepted baseline

It is a single self-contained HTML file (no internet, no JavaScript libraries), so it works as a
CI artifact, from a laptop, or published on GitHub Pages, which CI does on every push to main.

    python -m verify dashboard     writes results/dashboard/index.html
"""

from __future__ import annotations

import base64
import html
import os
import subprocess
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

from verify.baseline import REGRESSION, UNCHANGED, Change
from verify.trace import VERIFIED, TraceRow

GOOD, BAD, WARN = "good", "bad", "warn"
ICON = {GOOD: "✓", BAD: "✗", WARN: "!"}


def esc(value) -> str:
    return html.escape(str(value))


def badge(kind: str, label: str) -> str:
    return f'<span class="badge {kind}"><span aria-hidden="true">{ICON[kind]}</span> {esc(label)}</span>'


def fmt(value: float | None) -> str:
    if value is None:
        return "-"
    if value == int(value) and abs(value) < 1e6:
        return f"{value:.0f}"
    return f"{value:.0f}" if abs(value) >= 100 else f"{value:.3g}"


# --- one requirement check: how much of its limit was used ---------------------------------------


def usage(requirement: str, worst: float) -> float | None:
    """How much of the allowed range a check used: 0.4 means 40% of the limit, over 1 means broken.

    Only meaningful for limits like 'x <= 1.0' (worst / limit) and 'x >= 200' (limit / worst).
    Equality checks and zero limits return None.
    """
    metric, op, number = requirement.split()
    limit = float(number)
    if op in ("<=", "<") and limit > 0:
        return max(worst, 0.0) / limit
    if op in (">=", ">") and limit > 0:
        return limit / worst if worst > 0 else float("inf")
    return None


def usage_bar(fraction: float | None, title: str, passed: bool) -> str:
    """A small horizontal bar: how much of the limit was used. The tick marks the limit.

    Checks with no "amount used", like collisions == 0, show held or broken instead.
    """
    if fraction is None:
        return badge(GOOD, "held") if passed else badge(BAD, "broken")
    width, limit_x = 120, 96  # the limit sits at 80% of the track, so overshoot stays visible
    length = min(fraction, 1.25) * limit_x
    cls = "over" if fraction > 1 else "used"
    return (
        f'<svg class="usage" width="{width}" height="14" role="img" aria-label="{esc(title)}">'
        f"<title>{esc(title)}</title>"
        f'<rect class="track" x="0" y="4" width="{width}" height="6" rx="3"/>'
        f'<rect class="{cls}" x="0" y="4" width="{max(length, 3):.1f}" height="6" rx="3"/>'
        f'<line class="limit" x1="{limit_x}" x2="{limit_x}" y1="0" y2="14"/></svg>'
        f' <span class="num">{fraction:.0%}</span>'
    )


# --- one campaign target: estimate and confidence range against the target ------------------------


def interval_chart(target: dict) -> str:
    """Estimate (dot), confidence range (bar) and the target (dashed line) on one small axis."""
    metric, op, number = target["target"].rsplit(" ", 2)
    goal = float(number)
    values = [target["low"], target["high"], target["estimate"], goal]
    lo, hi = min(values), max(values)
    pad = (hi - lo) * 0.15 or abs(goal) * 0.05 or 0.05
    lo, hi = lo - pad, hi + pad
    if metric == "success_rate":
        lo, hi = max(lo, 0.0), min(max(hi, 1.0), 1.0)
    width, left, right = 300, 8, 292

    def x(v: float) -> float:
        return left + (v - lo) / (hi - lo) * (right - left)

    label_x, anchor = x(goal), "middle"
    if label_x > right - 30:
        label_x, anchor = right, "end"
    elif label_x < left + 30:
        label_x, anchor = left, "start"
    title = (
        f"{target['target']}: estimate {fmt(target['estimate'])}, "
        f"confidence range {fmt(target['low'])} to {fmt(target['high'])}"
    )
    return (
        f'<svg class="interval" width="{width}" height="34" role="img" aria-label="{esc(title)}">'
        f"<title>{esc(title)}</title>"
        f'<line class="axis" x1="{left}" x2="{right}" y1="14" y2="14"/>'
        f'<rect class="range" x="{x(target["low"]):.1f}" y="9" '
        f'width="{max(x(target["high"]) - x(target["low"]), 2):.1f}" height="10" rx="4"/>'
        f'<circle class="estimate" cx="{x(target["estimate"]):.1f}" cy="14" r="4.5"/>'
        f'<line class="goal" x1="{x(goal):.1f}" x2="{x(goal):.1f}" y1="2" y2="26"/>'
        f'<text class="tick" x="{label_x:.1f}" y="33" text-anchor="{anchor}">target {fmt(goal)}</text>'
        f"</svg>"
    )


# --- page sections -----------------------------------------------------------------------------


def tile(label: str, value: str, kind: str, detail: str) -> str:
    return (
        f'<div class="tile"><div class="label">{esc(label)}</div>'
        f'<div class="value">{esc(value)}</div>{badge(kind, detail)}</div>'
    )


def requirements_section(rows: list[TraceRow]) -> str:
    body = []
    for row in rows:
        req = row.requirement
        kind = GOOD if row.status == VERIFIED else BAD
        evidence = "".join(
            f"<li>{badge(GOOD if e.result == 'pass' else BAD, e.result)} "
            f"<code>{esc(e.kind)}:{esc(e.ref)}</code> <span class='muted'>{esc(e.note)}</span></li>"
            for e in row.evidence
        )
        body.append(
            f"<tr><td><code>{esc(req.id)}</code></td>"
            f"<td><details><summary>{esc(req.title)}</summary><p>{esc(req.text)}</p>"
            f"<ul class='evidence'>{evidence}</ul></details></td>"
            f"<td>{esc(req.priority)}</td><td class='num'>{len(row.evidence)}</td>"
            f"<td>{badge(kind, row.status)}</td></tr>"
        )
    return (
        "<table><thead><tr><th>ID</th><th>Requirement (click for evidence)</th><th>Priority</th>"
        "<th class='num'>Evidence</th><th>Status</th></tr></thead><tbody>"
        + "".join(body)
        + "</tbody></table>"
    )


def scenarios_section(results: list[dict]) -> str:
    body = []
    for r in results:
        kind = GOOD if r["as_expected"] else BAD
        expect = "negative test" if r["expect"] == "fail" else "must pass"
        checks = "".join(
            f"<code>{esc(c['requirement'])}</code><span class='num'>worst {esc(fmt(c['worst']))}</span>"
            f"<span class='bar'>"
            + usage_bar(
                usage(c["requirement"], c["worst"]),
                f"{c['requirement']}: worst {fmt(c['worst'])}",
                c["passed"],
            )
            + "</span>"
            for c in r["requirements"]
        )
        verdict = f"{r['verdict']} as expected" if r["as_expected"] else f"{r['verdict']}, unexpected"
        seeds = len(r["runs"])
        body.append(
            f"<tr><td>{esc(r['name'])}<div class='muted'>{esc(Path(r['file']).name)} · {esc(r['system'])} · "
            f"{seeds} seed{'s' if seeds != 1 else ''} · {expect}</div></td>"
            f"<td><div class='checks'>{checks}</div></td><td>{badge(kind, verdict)}</td></tr>"
        )
    return (
        "<p class='muted'>Bars show how much of each limit the worst seed used. The tick is the limit: "
        "a bar past it breaks the requirement, which is what negative tests are meant to do.</p>"
        "<table><thead><tr><th>Scenario</th><th>Requirement checks</th><th>Result</th></tr></thead><tbody>"
        + "".join(body)
        + "</tbody></table>"
    )


def campaigns_section(results: list[dict]) -> str:
    cards = []
    for r in results:
        kind = GOOD if r["as_expected"] else BAD
        targets = "".join(
            f"<div class='target'><div><code>{esc(t['target'])}</code> "
            f"{badge(GOOD if t['passed'] else WARN, 'met' if t['passed'] else 'not met')}</div>"
            f"{interval_chart(t)}</div>"
            for t in r["targets"]
        )
        negative = " (negative campaign: it is meant to fail)" if r["expect"] == "fail" else ""
        cards.append(
            f"<div class='card'><h3>{esc(r['name'])}</h3>"
            f"<div class='muted'>{r['successes']} of {r['runs']} random runs succeeded{negative}</div>"
            f"{badge(kind, r['verdict'] + (' as expected' if r['as_expected'] else ', unexpected'))}"
            f"{targets}</div>"
        )
    return (
        "<p class='muted'>Dot: the estimate. Bar: the range we are confident the true value lies in. "
        "Dashed line: the target. A target is met only when the whole cautious side of the bar is on "
        "the right side of the line.</p><div class='cards'>" + "".join(cards) + "</div>"
    )


def regression_section(changes: list[Change] | None) -> str:
    if changes is None:
        return "<p class='muted'>No baseline yet. Create one with <code>python -m verify baseline update</code>.</p>"
    moved = [c for c in changes if c.status != UNCHANGED]
    rows = "".join(
        f"<tr><td><code>{esc(c.key)}</code></td><td class='num'>{esc(fmt(c.old))}</td>"
        f"<td class='num'>{esc(fmt(c.new))}</td><td class='num'>{esc(c.percent)}</td>"
        f"<td>{badge(BAD if c.status == REGRESSION else GOOD if c.status == UNCHANGED else WARN, c.status)}</td></tr>"
        for c in sorted(changes, key=lambda c: (c.status == UNCHANGED, c.status != REGRESSION, c.key))
    )
    summary = (
        f"{len(moved)} of {len(changes)} metrics moved since the accepted baseline."
        if moved
        else f"All {len(changes)} tracked metrics match the accepted baseline."
    )
    return (
        f"<p>{esc(summary)}</p><details{' open' if moved else ''}><summary>All metrics</summary>"
        "<table><thead><tr><th>Metric</th><th class='num'>Baseline</th><th class='num'>Now</th>"
        f"<th class='num'>Change</th><th>Result</th></tr></thead><tbody>{rows}</tbody></table></details>"
    )


def image(path: Path, alt: str) -> str:
    if not path.exists():
        return ""
    data = base64.b64encode(path.read_bytes()).decode()
    return f'<figure><img src="data:image/png;base64,{data}" alt="{esc(alt)}"><figcaption>{esc(alt)}</figcaption></figure>'


def junit_totals(path: Path) -> tuple[int, int]:
    """(passed, failed) test cases in a JUnit XML file, counting every parametrised case."""
    if not path.exists():
        return 0, 0
    passed = failed = 0
    for case in ET.parse(path).getroot().iter("testcase"):
        if case.find("failure") is not None or case.find("error") is not None:
            failed += 1
        elif case.find("skipped") is None:
            passed += 1
    return passed, failed


def commit_info() -> str:
    sha = os.environ.get("GITHUB_SHA")
    if not sha:
        try:
            sha = subprocess.run(
                ["git", "rev-parse", "HEAD"], capture_output=True, text=True, check=True
            ).stdout.strip()
        except (OSError, subprocess.CalledProcessError):
            sha = ""
    repo = os.environ.get("GITHUB_REPOSITORY")
    short = sha[:7] if sha else "unknown"
    if repo and sha:
        return f'commit <a href="https://github.com/{esc(repo)}/commit/{esc(sha)}">{esc(short)}</a>'
    return f"commit {esc(short)}"


# --- the page ----------------------------------------------------------------------------------


def build_dashboard(
    rows: list[TraceRow],
    scenarios: list[dict],
    campaigns: list[dict],
    tests: tuple[int, int],
    changes: list[Change] | None,
    images: list[tuple[Path, str]] = (),
) -> str:
    verified = sum(r.status == VERIFIED for r in rows)
    ok_scen = sum(r["as_expected"] for r in scenarios)
    ok_camp = sum(r["as_expected"] for r in campaigns)
    passed_tests, failed_tests = tests
    worse = sum(c.status == REGRESSION for c in changes) if changes is not None else 0
    all_good = (
        verified == len(rows) and ok_scen == len(scenarios) and ok_camp == len(campaigns)
        and failed_tests == 0 and worse == 0 and changes is not None
    )  # fmt: skip
    tiles = "".join(
        [
            tile("Requirements", f"{verified}/{len(rows)}", GOOD if verified == len(rows) else BAD, "verified"),
            tile("Scenarios", f"{ok_scen}/{len(scenarios)}", GOOD if ok_scen == len(scenarios) else BAD,
                 "as expected"),
            tile("Monte Carlo campaigns", f"{ok_camp}/{len(campaigns)}",
                 GOOD if ok_camp == len(campaigns) else BAD, "as expected"),
            tile("Unit and property tests", f"{passed_tests}", GOOD if not failed_tests else BAD,
                 f"{failed_tests} failed"),
            tile("Regression check", "-" if changes is None else f"{worse}",
                 WARN if changes is None else GOOD if not worse else BAD,
                 "no baseline" if changes is None else "metrics got worse"),
        ]
    )  # fmt: skip
    verdict = (
        badge(GOOD, "Verified: every check passed") if all_good else badge(BAD, "Not verified: see below")
    )
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
    figures = "".join(image(p, alt) for p, alt in images)
    sections = [
        ("requirements", "System requirements", requirements_section(rows)),
        ("scenarios", "Scenarios", scenarios_section(scenarios)),
        ("campaigns", "Monte Carlo campaigns", campaigns_section(campaigns)),
        ("regression", "Regression against the accepted baseline", regression_section(changes)),
    ]
    if figures:
        sections.append(("limits", "Fault tolerance limits", f"<div class='figures'>{figures}</div>"))
    nav = "".join(f'<a href="#{key}">{esc(title)}</a>' for key, title, _ in sections)
    content = "".join(
        f'<section id="{key}"><h2>{esc(title)}</h2>{body}</section>' for key, title, body in sections
    )
    return PAGE.format(
        style=STYLE,
        verdict=verdict,
        stamp=esc(stamp),
        commit=commit_info(),
        tiles=tiles,
        nav=nav,
        content=content,
    )


STYLE = """
:root { color-scheme: light; --page:#f9f9f9; --surface:#ffffff; --ink:#191919; --ink2:#666666;
  --hair:#e7e7e7; --axis:#c2c2c2; --series:#257de0; --good:#0aac23; --good-ink:#006c10;
  --bad:#dc3c3d; --warn:#fbb315; --ring:rgba(11,11,11,0.10); }
@media (prefers-color-scheme: dark) { :root { color-scheme: dark; --page:#0b0b0b; --surface:#191919;
  --ink:#efefef; --ink2:#9c9c9c; --hair:#303030; --axis:#474747; --series:#338ced; --good:#0aac23;
  --good-ink:#53c556; --bad:#eb6263; --warn:#fbb315; --ring:rgba(255,255,255,0.10); } }
* { box-sizing: border-box; }
body { margin:0; background:var(--page); color:var(--ink);
  font:15px/1.5 system-ui, -apple-system, "Segoe UI", sans-serif; }
header, main { max-width:1100px; margin:0 auto; padding:24px; }
header h1 { margin:0 0 4px; font-size:26px; }
.muted { color:var(--ink2); font-size:13px; }
nav { display:flex; gap:16px; flex-wrap:wrap; margin-top:12px; }
nav a, a { color:var(--series); text-decoration:none; }
.tiles { display:grid; grid-template-columns:repeat(auto-fit, minmax(180px, 1fr)); gap:12px; margin:20px 0 4px; }
.tile, section, .card { background:var(--surface); border:1px solid var(--ring); border-radius:10px; }
.tile { padding:14px 16px; }
.tile .label { color:var(--ink2); font-size:13px; }
.tile .value { font-size:30px; font-weight:600; margin:2px 0 6px; }
section { padding:8px 20px 20px; margin:20px 0; overflow-x:auto; }
h2 { font-size:19px; } h3 { font-size:15px; margin:0 0 2px; }
table { width:100%; border-collapse:collapse; font-size:14px; }
th { text-align:left; color:var(--ink2); font-weight:500; border-bottom:1px solid var(--axis); padding:6px 8px; }
td { border-bottom:1px solid var(--hair); padding:8px; vertical-align:top; }
.num { text-align:right; font-variant-numeric:tabular-nums; }
code { font-size:12.5px; }
summary { cursor:pointer; }
.badge { display:inline-block; white-space:nowrap; font-size:12.5px; font-weight:600; padding:1px 8px;
  border-radius:999px; border:1px solid currentColor; }
.badge.good { color:var(--good-ink); } .badge.bad { color:var(--bad); }
.badge.warn { color:var(--ink); border-color:var(--warn); }
.badge.warn span { color:var(--warn); }
.verdict .badge { font-size:15px; padding:4px 12px; }
ul.evidence { list-style:none; padding:0; margin:6px 0; } ul.evidence li { margin:3px 0; }
.checks { display:grid; grid-template-columns:auto auto auto; gap:2px 12px; align-items:center;
  font-size:13px; justify-content:start; }
.checks .bar, .checks code, .checks .num { white-space:nowrap; }
svg.usage .track { fill:var(--hair); } svg.usage .used { fill:var(--series); }
svg.usage .over { fill:var(--bad); } svg.usage .limit { stroke:var(--ink2); stroke-width:1.5; }
.cards { display:grid; grid-template-columns:repeat(auto-fit, minmax(330px, 1fr)); gap:12px; }
.card { padding:14px 16px; }
.target { margin-top:10px; font-size:13px; }
svg.interval .axis { stroke:var(--axis); stroke-width:1; }
svg.interval .range { fill:var(--series); opacity:0.35; }
svg.interval .estimate { fill:var(--series); stroke:var(--surface); stroke-width:2; }
svg.interval .goal { stroke:var(--ink); stroke-width:1.5; stroke-dasharray:3 3; }
svg.interval .tick { fill:var(--ink2); font-size:10.5px; }
.figures img { max-width:100%; background:#fff; border-radius:6px; }
figure { margin:0 0 16px; } figcaption { color:var(--ink2); font-size:13px; }
"""

PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Verification dashboard · Robotics portfolio</title>
<style>{style}</style></head>
<body><header>
<h1>Verification dashboard</h1>
<div class="muted">Robot arm and warehouse fleet · {commit} · generated {stamp}</div>
<p class="verdict">{verdict}</p>
<div class="tiles">{tiles}</div>
<nav>{nav}</nav>
</header>
<main>{content}
<p class="muted">Generated by <code>python -m verify dashboard</code> from the scenario, campaign, test
and baseline results of this commit.</p></main>
</body></html>
"""
