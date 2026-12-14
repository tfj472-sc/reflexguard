# ReflexGuard cost / break-even report (generated)

Inputs are editable estimates from `cost_model` in the spec (SHA-256 `93877fbfa74ea815306629e09d29738f5d4adb6d595ff6c13482c336a57cccdc`), not quotes.

| Input | Value |
|---|---|
| units_per_year (N) | 120 |
| separate_safety_controller_usd (C) | 2200.00 |
| safety_wiring_and_integration_hours (H_int) | 60 |
| certification_evidence_hours_saved (H_evid) | 200 |
| engineer_hourly_usd (R) | 95.00 |
| qnx_runtime_license_usd_per_unit (L) | unknown (null) |

## Formulas

```
savings_per_unit = C + H_int*R/N + H_evid*R/N
break_even_license_per_unit = savings_per_unit   (ReflexGuard cheaper while L < this)
```

## Result

| Term | Calculation | USD per unit |
|---|---|---|
| Separate safety controller avoided | 2200.00 | 2200.00 |
| Safety wiring & integration | 60 h x 95.00 / 120 | 47.50 |
| Certification evidence effort | 200 h x 95.00 / 120 | 158.33 |
| **Savings per unit** | sum | **2405.83** |

**The QNX runtime license price is unknown.** ReflexGuard is cheaper than the
separate-controller approach as long as the QNX runtime license costs **less than
2405.83 USD per unit** (equivalent to 288700 USD per year at 120 units/year).

## Sensitivity to volume (break-even license price per unit)

| units/year | integration | evidence | break-even USD/unit |
|---|---|---|---|
| 50 | 114.00 | 380.00 | 2694.00 |
| 100 | 57.00 | 190.00 | 2447.00 |
| 120 | 47.50 | 158.33 | 2405.83 |
| 250 | 22.80 | 76.00 | 2298.80 |
| 1000 | 5.70 | 19.00 | 2224.70 |
| 5000 | 1.14 | 3.80 | 2204.94 |

## Caveats

- Integration and evidence hours are treated as one programme cost per year, amortised over units_per_year.
- The comparison assumes the separate safety controller would otherwise be needed; if the product needs a hardware watchdog / second channel anyway, only the difference counts.
- Evidence hours saved are an estimate; ReflexGuard output is a draft, not a certified artefact (see evidence.md).
- Not included: QNX development licence, hardware for the monitor core, maintenance.

