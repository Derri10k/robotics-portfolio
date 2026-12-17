"""The verification dashboard: all verification results on one web page.

The page is written for two audiences. Engineers get every requirement, scenario, campaign and
metric, with the evidence behind each verdict. Readers outside robotics get plain-language
explanations: what the two systems are, what each section checks, readable names for every
measurement, and a glossary.

It is a single self-contained HTML file (no network access, no JavaScript libraries), so it works
as a CI artifact, opened locally, or published on GitHub Pages, which CI does on every push to main.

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
from verify.trace import FAILED, VERIFIED, TraceRow

GOOD, BAD, WARN = "good", "bad", "warn"
ICON = {GOOD: "✓", BAD: "✗", WARN: "!"}

# Readable names for every measurement: (label, unit).
METRICS = {
    "max_error_deg": ("Largest tracking error", "°"),
    "rms_error_deg": ("Average tracking error", "°"),
    "final_error_deg": ("Final position error", "°"),
    "peak_torque": ("Peak motor torque", " N·m"),
    "collisions": ("Collisions", ""),
    "stranded": ("Robots with a flat battery", ""),
    "delivered": ("Orders delivered", ""),
    "delivered_per_hour": ("Orders delivered per hour", ""),
    "backlog": ("Orders still waiting at the end", ""),
    "p95_wait_s": ("Wait for a robot (95th percentile)", " s"),
    "mean_order_time_s": ("Average time to complete an order", " s"),
    "utilisation": ("Share of time robots are busy", ""),
    "success_rate": ("Share of runs that succeeded", ""),
}
OPS = {"<=": "at most", "<": "below", ">=": "at least", ">": "above", "==": "exactly"}
STATUS_TEXT = {VERIFIED: "Met", FAILED: "Not met", "INCOMPLETE": "Incomplete", "NOT COVERED": "Not tested"}
GROUPS = [
    ("ARM-", "Robot arm"),
    ("FLT-", "Warehouse fleet"),
    ("VER-", "Test tooling"),
]

GLOSSARY = [
    (
        "Requirement",
        "A rule the system must satisfy, written so that a test can check it. "
        "Must requirements are mandatory; should requirements are desirable.",
    ),
    (
        "Scenario",
        "A simulated situation, such as a normal working hour or a robot breaking down, "
        "together with the requirements that must hold in it.",
    ),
    (
        "Seed",
        "A number that fixes the random choices in a simulation. Running several seeds repeats a "
        "scenario under slightly different conditions, and the same seed always gives the same result.",
    ),
    (
        "Fault injection",
        "Deliberately introducing a problem, such as a noisy sensor, a delayed command "
        "or a broken-down robot, to check that the system copes with it.",
    ),
    (
        "Negative test",
        "A test that is expected to fail. It shows that the checks are able to detect a real problem.",
    ),
    (
        "Monte Carlo campaign",
        "Hundreds of simulation runs under randomly chosen conditions, used to "
        "measure how reliable the system is rather than whether it worked once.",
    ),
    (
        "Confidence interval",
        "The range in which the true value lies, with 95% confidence, given a "
        "limited number of runs. A target is accepted only if the cautious end of this range meets it.",
    ),
    (
        "Regression",
        "A measurement that has become worse than in the last accepted version of the code, "
        "even if it still meets its requirement.",
    ),
    (
        "Tracking error",
        "The difference between where the arm is supposed to be at a given moment and "
        "where it actually is, measured as a joint angle in degrees.",
    ),
    ("Torque", "The turning force a motor applies to a joint, in newton-metres (N·m)."),
    (
        "95th percentile",
        "The value that 95% of cases stay below. It describes the slow or bad cases "
        "without being dominated by a single outlier.",
    ),
    (
        "Kinematics",
        "The geometry of the arm. Forward kinematics computes where the tool is from the "
        "joint angles; inverse kinematics computes the joint angles needed to put the tool at a target.",
    ),
    (
        "Controller",
        "The software that decides how hard each motor should push, many times a second, "
        "so the arm follows its planned path. PID is the most common type.",
    ),
    ("Latency", "The delay between a measurement and the motor command based on it."),
    ("Payload", "The weight the arm is carrying."),
    ("Drop-off station", "The place where a warehouse robot hands over the item it has collected."),
    (
        "Traffic control",
        "The system that reserves each robot's route in advance so that two robots "
        "are never in the same place at the same time.",
    ),
    (
        "Watchdog",
        "A monitor that notices when a robot stops reporting, so the fleet can react to a breakdown.",
    ),
    ("MTBF", "Mean time between failures: how long, on average, a robot runs before it breaks down."),
]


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


def display_name(name: str) -> str:
    """Negative tests carry an 'expected to fail' tag on the page, so the name doesn't repeat it."""
    prefix = "Negative test: "
    return name[len(prefix)].upper() + name[len(prefix) + 1 :] if name.startswith(prefix) else name


def metric_label(metric: str) -> str:
    return METRICS.get(metric, (metric.replace("_", " ").capitalize(), ""))[0]


def describe_check(requirement: str) -> str:
    """'max_error_deg <= 1' -> 'Largest tracking error: at most 1°'."""
    metric, op, number = requirement.split()
    label, unit = METRICS.get(metric, (metric_label(metric), ""))
    value = float(number)
    if op == "==" and value == 0:
        return f"{label}: none"
    return f"{label}: {OPS.get(op, op)} {fmt(value)}{unit}"


def describe_target(target: str) -> str:
    """'mean delivered_per_hour >= 400' -> 'Orders delivered per hour, average over all runs: at least 400'."""
    parts = target.split()
    if parts[0] == "success_rate":
        return f"Share of runs that succeeded: {OPS.get(parts[1], parts[1])} {float(parts[2]):.0%}"
    stat, metric, op, number = parts
    label, unit = METRICS.get(metric, (metric_label(metric), ""))
    scope = "average over all runs" if stat == "mean" else "95th percentile over all runs"
    return f"{label}, {scope}: {OPS.get(op, op)} {fmt(float(number))}{unit}"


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
    """A small bar showing how much of the limit was used. The tick marks the limit.

    Checks without an amount, such as 'collisions == 0', show met or not met instead.
    """
    if fraction is None:
        return badge(GOOD, "met") if passed else badge(BAD, "not met")
    width, limit_x = 120, 96  # the limit sits at 80% of the track, so overshoot stays visible
    length = min(fraction, 1.25) * limit_x
    cls = "over" if fraction > 1 else "used"
    return (
        f'<svg class="usage" width="{width}" height="14" role="img" aria-label="{esc(title)}">'
        f"<title>{esc(title)}</title>"
        f'<rect class="track" x="0" y="4" width="{width}" height="6" rx="3"/>'
        f'<rect class="{cls}" x="0" y="4" width="{max(length, 3):.1f}" height="6" rx="3"/>'
        f'<line class="limit" x1="{limit_x}" x2="{limit_x}" y1="0" y2="14"/></svg>'
        f' <span class="num">{fraction:.0%} of limit</span>'
    )


# --- one campaign target: estimate and confidence range against the target ------------------------


def interval_chart(target: dict) -> str:
    """Estimate (dot), confidence interval (bar) and the target (dashed line) on one small axis."""
    metric, op, number = target["target"].rsplit(" ", 2)
    goal = float(number)
    values = [target["low"], target["high"], target["estimate"], goal]
    lo, hi = min(values), max(values)
    pad = (hi - lo) * 0.15 or abs(goal) * 0.05 or 0.05
    lo, hi = lo - pad, hi + pad
    percent = metric == "success_rate"
    if percent:
        lo, hi = max(lo, 0.0), min(max(hi, 1.0), 1.0)
    width, left, right = 300, 8, 292

    def x(v: float) -> float:
        return left + (v - lo) / (hi - lo) * (right - left)

    def show(v: float) -> str:
        return f"{v:.1%}" if percent else fmt(v)

    goal_text = f"{goal:.0%}" if percent else fmt(goal)
    label_x, anchor = x(goal), "middle"
    if label_x > right - 30:
        label_x, anchor = right, "end"
    elif label_x < left + 30:
        label_x, anchor = left, "start"
    title = (
        f"{describe_target(target['target'])}. Measured {show(target['estimate'])}, "
        f"95% confidence interval {show(target['low'])} to {show(target['high'])}"
    )
    return (
        f'<svg class="interval" width="{width}" height="34" role="img" aria-label="{esc(title)}">'
        f"<title>{esc(title)}</title>"
        f'<line class="axis" x1="{left}" x2="{right}" y1="14" y2="14"/>'
        f'<rect class="range" x="{x(target["low"]):.1f}" y="9" '
        f'width="{max(x(target["high"]) - x(target["low"]), 2):.1f}" height="10" rx="4"/>'
        f'<circle class="estimate" cx="{x(target["estimate"]):.1f}" cy="14" r="4.5"/>'
        f'<line class="goal" x1="{x(goal):.1f}" x2="{x(goal):.1f}" y1="2" y2="26"/>'
        f'<text class="tick" x="{label_x:.1f}" y="33" text-anchor="{anchor}">target {goal_text}</text>'
        f"</svg>"
    )


# --- page sections -----------------------------------------------------------------------------


def tile(label: str, value: str, kind: str, detail: str) -> str:
    return (
        f'<div class="tile"><div class="label">{esc(label)}</div>'
        f'<div class="value">{esc(value)}</div>{badge(kind, detail)}</div>'
    )


def about_section() -> str:
    return """
<div class="systems">
  <div class="card"><h3>Robot arm</h3>
  <p>A simulated six-joint industrial arm, and a simpler two-joint arm used for fast experiments. A
  controller drives the motors so the arm follows a planned path. The tests check that it moves
  accurately, stays within its motor limits, copes with sensor and motor faults, and stops safely
  when something goes wrong.</p></div>
  <div class="card"><h3>Warehouse fleet</h3>
  <p>A team of robots that collect items from shelves and deliver them to packing stations, sharing
  aisles and chargers. The tests check that robots never collide or run out of battery, keep up with
  incoming orders, and recover when a robot breaks down.</p></div>
</div>
<p><strong>How the testing works</strong></p>
<ol class="how">
  <li><strong>Requirements</strong> state what each system must do, as rules a computer can check.</li>
  <li><strong>Scenarios</strong> run the systems in specific situations, often with a fault added on
  purpose, and check the requirements.</li>
  <li><strong>Campaigns</strong> repeat the systems hundreds of times under random conditions and use
  statistics to measure how reliable they are.</li>
  <li><strong>The regression check</strong> compares every measurement with the last accepted version,
  so a change that makes things worse is caught even if the rules still pass.</li>
</ol>"""


def requirements_section(rows: list[TraceRow]) -> str:
    out = [
        "<p class='section-intro'>Each requirement is linked to the scenarios, campaigns and automated "
        "tests that check it. A requirement is met when all of its evidence passes.</p>"
    ]
    for prefix, title in GROUPS:
        group = [r for r in rows if r.requirement.id.startswith(prefix)]
        if not group:
            continue
        body = []
        for row in group:
            req = row.requirement
            kind = GOOD if row.status == VERIFIED else BAD
            evidence = "".join(
                f"<li>{badge(GOOD if e.result == 'pass' else BAD, e.result)} "
                f"<code>{esc(e.kind)}:{esc(e.ref)}</code> <span class='muted'>{esc(e.note)}</span></li>"
                for e in row.evidence
            )
            body.append(
                f"<tr><td>{esc(req.title)} <span class='id'>{esc(req.id)}</span>"
                f"<div class='req-text'>{esc(req.text)}</div>"
                f"<details><summary class='muted'>Evidence ({len(row.evidence)})</summary>"
                f"<ul class='evidence'>{evidence}</ul></details></td>"
                f"<td>{esc(req.priority.capitalize())}</td>"
                f"<td>{badge(kind, STATUS_TEXT.get(row.status, row.status))}</td></tr>"
            )
        out.append(
            f"<h3 class='group'>{esc(title)}</h3>"
            "<table><thead><tr><th>Requirement</th><th>Priority</th><th>Status</th></tr></thead><tbody>"
            + "".join(body)
            + "</tbody></table>"
        )
    return "".join(out)


def scenarios_section(results: list[dict]) -> str:
    body = []
    for r in results:
        negative = r["expect"] == "fail"
        if r["as_expected"]:
            verdict = badge(GOOD, "Failed, as intended" if negative else "Passed")
        else:
            verdict = badge(BAD, "Passed, but should have failed" if negative else "Failed")
        checks = "".join(
            f"<span title='{esc(c['requirement'])}'>{esc(describe_check(c['requirement']))}</span>"
            f"<span class='num'>worst run: {esc(fmt(c['worst']))}</span>"
            f"<span class='bar'>"
            + usage_bar(
                usage(c["requirement"], c["worst"]),
                f"{c['requirement']}: worst {fmt(c['worst'])}",
                c["passed"],
            )
            + "</span>"
            for c in r["requirements"]
        )
        seeds = len(r["runs"])
        tag = "<span class='tag'>expected to fail</span>" if negative else ""
        system = "Robot arm" if r["system"] == "arm" else "Warehouse fleet"
        body.append(
            f"<tr><td>{esc(display_name(r['name']))}{tag}<div class='muted'>{system} · {seeds} "
            f"run{'s' if seeds != 1 else ''} · <code>{esc(Path(r['file']).name)}</code></div></td>"
            f"<td><div class='checks'>{checks}</div></td><td>{verdict}</td></tr>"
        )
    return (
        "<p class='section-intro'>Each scenario runs a system in one situation, several times with "
        "different random conditions, and checks its rules in every run. The bars show how close the worst "
        "run came to each limit: below 100% the rule holds, above 100% it is broken. Scenarios marked "
        "<em>expected to fail</em> deliberately create a situation that breaks a rule, to show that the "
        "checks catch real problems.</p>"
        "<table><thead><tr><th>Scenario</th><th>Rules checked</th><th>Result</th></tr></thead><tbody>"
        + "".join(body)
        + "</tbody></table>"
    )


def campaigns_section(results: list[dict]) -> str:
    cards = []
    for r in results:
        negative = r["expect"] == "fail"
        if r["as_expected"]:
            verdict = badge(GOOD, "Failed, as intended" if negative else "Passed")
        else:
            verdict = badge(BAD, "Passed, but should have failed" if negative else "Failed")
        targets = "".join(
            f"<div class='target'><div>{esc(describe_target(t['target']))} "
            f"{badge(GOOD if t['passed'] else WARN, 'met' if t['passed'] else 'not met')}</div>"
            f"{interval_chart(t)}</div>"
            for t in r["targets"]
        )
        tag = "<span class='tag'>expected to fail</span>" if negative else ""
        cards.append(
            f"<div class='card'><h3>{esc(display_name(r['name']))}{tag}</h3>"
            f"<div class='muted'>{r['successes']} of {r['runs']} random runs succeeded</div>"
            f"{verdict}{targets}</div>"
        )
    return (
        "<p class='section-intro'>A campaign runs a system hundreds of times with randomly chosen "
        "conditions, such as random destinations and loads for the arm, or random demand and breakdowns "
        "for the fleet. Because the number of runs is limited, each result is shown with a 95% confidence "
        "interval. Dot: measured value. Bar: confidence interval. Dashed line: target. A target is met "
        "when the cautious end of the interval is on the passing side of the line.</p>"
        "<div class='cards'>" + "".join(cards) + "</div>"
    )


def metric_name(key: str, names: dict[str, str]) -> str:
    """'scenario/fleet_nominal/collisions' -> 'Fleet of 6 handles 250 orders/hour safely: Collisions'."""
    kind, stem, metric = key.split("/", 2)
    where = names.get(f"{kind}/{stem}", stem)
    if kind == "campaign" and " " in metric:
        stat, name = metric.split(" ", 1)
        scope = "average" if stat == "mean" else "95th percentile"
        return f"{where}: {metric_label(name)} ({scope})"
    return f"{where}: {metric_label(metric)}"


def regression_section(changes: list[Change] | None, names: dict[str, str]) -> str:
    intro = (
        "<p class='section-intro'>The last accepted version of the code recorded a value for each "
        "measurement below. Every new version is compared with it. A measurement that gets worse by more "
        "than a small allowed margin fails the check, even if it still meets its requirement.</p>"
    )
    if changes is None:
        return intro + "<p>No accepted baseline yet.</p>"
    moved = [c for c in changes if c.status != UNCHANGED]
    status_text = {REGRESSION: "Worse", UNCHANGED: "Unchanged", "improvement": "Better", "changed": "Changed",
                   "new": "New", "removed": "Removed"}  # fmt: skip
    rows = "".join(
        f"<tr><td>{esc(metric_name(c.key, names))}<div class='id'>{esc(c.key)}</div></td>"
        f"<td class='num'>{esc(fmt(c.old))}</td>"
        f"<td class='num'>{esc(fmt(c.new))}</td><td class='num'>{esc(c.percent)}</td>"
        f"<td>{badge(BAD if c.status == REGRESSION else GOOD if c.status == UNCHANGED else WARN, status_text.get(c.status, c.status))}</td></tr>"
        for c in sorted(changes, key=lambda c: (c.status == UNCHANGED, c.status != REGRESSION, c.key))
    )
    summary = (
        f"{len(moved)} of {len(changes)} measurements differ from the accepted version."
        if moved
        else f"All {len(changes)} measurements match the accepted version."
    )
    return (
        intro
        + f"<p>{esc(summary)}</p><details{' open' if moved else ''}><summary>Show all measurements</summary>"
        "<table><thead><tr><th>Measurement</th><th class='num'>Accepted</th><th class='num'>Now</th>"
        f"<th class='num'>Change</th><th>Result</th></tr></thead><tbody>{rows}</tbody></table></details>"
    )


def glossary_section() -> str:
    items = "".join(f"<dt>{esc(term)}</dt><dd>{esc(meaning)}</dd>" for term, meaning in GLOSSARY)
    return f"<dl class='glossary'>{items}</dl>"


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
        return f'version <a href="https://github.com/{esc(repo)}/commit/{esc(sha)}">{esc(short)}</a>'
    return f"version {esc(short)}"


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
    names = {f"scenario/{Path(r['file']).stem}": r["name"] for r in scenarios}
    names.update({f"campaign/{Path(r['file']).stem}": r["name"] for r in campaigns})
    tiles = "".join(
        [
            tile("Requirements met", f"{verified} of {len(rows)}", GOOD if verified == len(rows) else BAD,
                 "all met" if verified == len(rows) else f"{len(rows) - verified} not met"),
            tile("Scenarios", f"{ok_scen} of {len(scenarios)}", GOOD if ok_scen == len(scenarios) else BAD,
                 "behaved as expected"),
            tile("Random-run campaigns", f"{ok_camp} of {len(campaigns)}",
                 GOOD if ok_camp == len(campaigns) else BAD, "behaved as expected"),
            tile("Automated code tests", f"{passed_tests}", GOOD if not failed_tests else BAD,
                 f"{failed_tests} failed"),
            tile("Measurements worse than before", "-" if changes is None else f"{worse}",
                 WARN if changes is None else GOOD if not worse else BAD,
                 "no baseline" if changes is None else "none" if not worse else "regression"),
        ]
    )  # fmt: skip
    if all_good:
        verdict = badge(GOOD, "All checks passed")
        headline = f"All {len(rows)} requirements are met, and nothing has become worse since the last accepted version."
    else:
        verdict = badge(BAD, "Some checks failed")
        headline = "At least one check failed. The sections below show which one."
    stamp = datetime.now(timezone.utc).strftime("%d %B %Y, %H:%M UTC")
    figures = "".join(image(p, alt) for p, alt in images)
    sections = [
        ("about", "What is being tested", about_section()),
        ("requirements", "Requirements", requirements_section(rows)),
        ("scenarios", "Scenarios", scenarios_section(scenarios)),
        ("campaigns", "Random-run campaigns", campaigns_section(campaigns)),
        ("regression", "Comparison with the last accepted version", regression_section(changes, names)),
    ]
    if figures:
        sections.append(
            (
                "limits",
                "How far each fault can go",
                "<p class='section-intro'>Each fault was made gradually worse until a rule broke. The "
                "vertical axis shows how much of the most affected rule's limit was used: below 100% the rule "
                "holds, above 100% it is broken. This shows how much safety margin each system has.</p>"
                f"<div class='figures'>{figures}</div>",
            )
        )
    sections.append(("glossary", "Glossary", glossary_section()))
    nav = "".join(f'<a href="#{key}">{esc(title)}</a>' for key, title, _ in sections)
    content = "".join(
        f'<section id="{key}"><h2>{esc(title)}</h2>{body}</section>' for key, title, body in sections
    )
    return PAGE.format(
        style=STYLE, verdict=verdict, headline=esc(headline), stamp=esc(stamp), commit=commit_info(),
        tiles=tiles, nav=nav, content=content,
    )  # fmt: skip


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
.checks { display:grid; grid-template-columns:minmax(220px, auto) auto auto; gap:2px 12px; align-items:center;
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
.intro { max-width:780px; }
.systems { display:grid; grid-template-columns:repeat(auto-fit, minmax(300px, 1fr)); gap:12px; margin:16px 0; }
.systems .card h3 { margin-bottom:4px; }
ol.how { padding-left:20px; margin:8px 0 0; } ol.how li { margin:4px 0; }
.section-intro { color:var(--ink2); max-width:820px; margin-top:-4px; }
h3.group { margin:18px 0 6px; font-size:15px; }
.req-text { color:var(--ink2); font-size:13px; margin-top:2px; }
.id { color:var(--ink2); font-size:11.5px; }
.tag { display:inline-block; font-size:11.5px; color:var(--ink2); border:1px solid var(--ring);
  border-radius:4px; padding:0 6px; margin-left:6px; }
dl.glossary { display:grid; grid-template-columns:minmax(140px, max-content) 1fr; gap:6px 20px; margin:0; }
dl.glossary dt { font-weight:600; } dl.glossary dd { margin:0; color:var(--ink2); }
"""

PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Verification dashboard · Robotics portfolio</title>
<style>{style}</style></head>
<body><header>
<h1>Verification dashboard</h1>
<p class="intro">Automated test results for two simulated robot systems: a robot arm and a fleet of
warehouse robots. The page is rebuilt every time the code changes.</p>
<p class="verdict">{verdict}</p>
<p>{headline}</p>
<div class="tiles">{tiles}</div>
<div class="muted">Results for {commit} · generated {stamp}</div>
<nav>{nav}</nav>
</header>
<main>{content}
<p class="muted">Generated by <code>python -m verify dashboard</code> from the scenario, campaign, test
and baseline results of this version.</p></main>
</body></html>
"""
