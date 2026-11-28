# Judge

`test.py` is the official BC Hacks judging harness, kept unchanged. `main.py` calls its `run_benchmark()` for every strategy in `simulations/strategies/`. To run it by hand:

```bash
python judge/test.py --strategy simulations/strategies/v3_bellman_budget_guard.py --data-dir data --plots-dir results/judge/v3 --public-only
```

Put `BC_Hacks_hidden_judging_stress_test.csv` in `data/` to include the hidden stress test (weight 2.5).
