# ReflexGuard cost / break-even report (generated)

Inputs are editable estimates from `cost_model` in the spec (SHA-256 `55b530481809f7fbaa9ad6c50425e5cc1ba517aaec4acaa22ec080137ff3381f`), not quotes.

| Input | Value |
|---|---|
| units_per_year (N) | 500 |
| separate_safety_controller_usd (C) | 1800.00 |
| safety_wiring_and_integration_hours (H_int) | 40 |
| certification_evidence_hours_saved (H_evid) | 160 |
| engineer_hourly_usd (R) | 90.00 |
| qnx_runtime_license_usd_per_unit (L) | unknown (null) |

## Formulas

```
savings_per_unit = C + H_int*R/N + H_evid*R/N
break_even_license_per_unit = savings_per_unit   (ReflexGuard cheaper while L < this)
```

## Result

| Term | Calculation | USD per unit |
|---|---|---|
| Separate safety controller avoided | 1800.00 | 1800.00 |
| Safety wiring & integration | 40 h x 90.00 / 500 | 7.20 |
| Certification evidence effort | 160 h x 90.00 / 500 | 28.80 |
| **Savings per unit** | sum | **1836.00** |

**The QNX runtime license price is unknown.** ReflexGuard is cheaper than the
separate-controller approach as long as the QNX runtime license costs **less than
1836.00 USD per unit** (equivalent to 918000 USD per year at 500 units/year).

## Sensitivity to volume (break-even license price per unit)

| units/year | integration | evidence | break-even USD/unit |
|---|---|---|---|
| 50 | 72.00 | 288.00 | 2160.00 |
| 100 | 36.00 | 144.00 | 1980.00 |
| 250 | 14.40 | 57.60 | 1872.00 |
| 500 | 7.20 | 28.80 | 1836.00 |
| 1000 | 3.60 | 14.40 | 1818.00 |
| 5000 | 0.72 | 2.88 | 1803.60 |

## Caveats

- Integration and evidence hours are treated as one programme cost per year, amortised over units_per_year.
- The comparison assumes the separate safety controller would otherwise be needed; if the product needs a hardware watchdog / second channel anyway, only the difference counts.
- Evidence hours saved are an estimate; ReflexGuard output is a draft, not a certified artefact (see evidence.md).
- Not included: QNX development licence, hardware for the monitor core, maintenance.

