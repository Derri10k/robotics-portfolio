# Monte Carlo verification campaigns

_Generated on 2026-12-17 by `python -m verify campaign campaigns/`._

**4/4 campaigns behaved as expected.**

Each campaign runs the system many times under random conditions. A run **succeeds** if it meets every success requirement. Each **target** is then judged on its confidence interval: it passes only if its cautious bound meets it. So `success_rate >= 0.95` at 95% confidence means that the lower 95% confidence bound on the success rate is at least 0.95. Negative campaigns (expected: FAIL) show that the statistics can tell a weak design from a good one.

| Campaign | Runs | Successes | Success rate (95% bounds) | Expected | Verdict | OK |
|---|---|---|---|---|---|---|
| Arm on random moves with random payloads and sensor noise | 200 | 200 | 100.0% (98.5% to 100.0%) | PASS | PASS | yes |
| Rush hour with four drop-off stations | 200 | 200 | 100.0% (98.5% to 100.0%) | PASS | PASS | yes |
| Negative test: rush hour with only two drop-off stations | 100 | 1 | 1.0% (0.1% to 4.7%) | FAIL | FAIL | yes |
| Fleet through random hours of a working day | 200 | 197 | 98.5% (96.2% to 99.6%) | PASS | PASS | yes |

![Campaign results](montecarlo.png)

## Details

### Arm on random moves with random payloads and sensor noise

Every run picks a new goal for both joints, a payload between 1 and 3 times normal, and encoder noise up to 0.004 rad. One run succeeds if the arm tracks within 2 degrees, settles within 0.3 degrees and stays inside the torque limit.

Runs: 200. Confidence: 95%. Drawn at random for each run: `goal.0` uniform [0.5, 2.8], `goal.1` uniform [-2.2, -0.3], `faults.payload.scale` uniform [1, 3], `faults.sensor_noise.std` uniform [0, 0.004].

| Target | Estimate | 95% bounds | Result |
|---|---|---|---|
| `success_rate >= 0.95` | 100.0% | 98.5% to 100.0% | pass |
| `mean max_error_deg <= 1.2` | 1.08 | 1.05 to 1.12 | pass |
| `p95 max_error_deg <= 1.8` | 1.51 | 1.47 to 1.55 | pass |

### Rush hour with four drop-off stations

Eight robots, four drop-off stations, and 380 to 500 orders per hour. Every run uses a new random order stream. One run succeeds if nothing collides or runs flat and the queue is under control at the end of the hour.

Runs: 200. Confidence: 95%. Drawn at random for each run: `orders_per_hour` uniform [380, 500].

| Target | Estimate | 95% bounds | Result |
|---|---|---|---|
| `success_rate >= 0.95` | 100.0% | 98.5% to 100.0% | pass |
| `mean delivered_per_hour >= 400` | 434 | 429 to 438 | pass |

### Negative test: rush hour with only two drop-off stations

The same rush hour, but with two drop-off stations. The stations become the bottleneck, the queue grows all hour, and most runs fail. The statistics must say so with confidence, so this campaign must FAIL. It shows the success-rate check can tell a capable layout from a weak one.

Runs: 100. Confidence: 95%. Drawn at random for each run: `orders_per_hour` uniform [380, 500].

| Target | Estimate | 95% bounds | Result |
|---|---|---|---|
| `success_rate >= 0.95` | 1.0% | 0.1% to 4.7% | **FAIL** |
| `mean delivered_per_hour >= 400` | 326 | 316 to 336 | **FAIL** |

Runs that failed, by requirement: `collisions == 0`: 2, `stranded == 0`: 6, `backlog <= 20`: 99.

### Fleet through random hours of a working day

Six robots, two drop-off stations. Every run is one hour with a random order rate (quiet to busy: 150 to 300 per hour) and random breakdowns (each robot failing every 30 minutes to 2 hours on average). One run succeeds if nothing collides, nothing runs flat and fewer than 20 orders are left waiting at the end of the hour.

Runs: 200. Confidence: 95%. Drawn at random for each run: `orders_per_hour` uniform [150, 300], `faults.breakdowns.mtbf` uniform [1800, 7200].

| Target | Estimate | 95% bounds | Result |
|---|---|---|---|
| `success_rate >= 0.9` | 98.5% | 96.2% to 99.6% | pass |
| `mean delivered_per_hour >= 200` | 218 | 213 to 223 | pass |
| `mean p95_wait_s <= 150` | 103 | 88 to 119 | pass |
| `p95 mean_order_time_s <= 240` | 140 | 105 to 166 | pass |

Runs that failed, by requirement: `backlog <= 20`: 3.

## How many runs are enough?

If every run succeeds, showing a success rate of at least R with confidence C takes ln(1 - C) / ln(R) runs:

| Success rate to show | 90% confidence | 95% confidence | 99% confidence |
|---|---|---|---|
| 90.0% | 22 | 29 | 44 |
| 95.0% | 45 | 59 | 90 |
| 99.0% | 230 | 299 | 459 |
| 99.9% | 2302 | 2995 | 4603 |

Every failure along the way raises the number, so campaigns here use 100 to 200 runs.
