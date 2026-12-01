# Double serial inverted pendulum

Compare a base-torque-driven chain with a force-driven cart carrying a fully passive chain. Both start from natural hanging rest and are planned to reach upright rest in 4 s, followed by 3 s of balance. See the [unified dynamics, assumptions and algorithms](../../shared/serial_pendulum/README.md).

![Computed synchronized nominal swing-up](serial-animation.svg)

| Nominal metric | Fixed base | Cart base |
| --- | ---: | ---: |
| Absolute actuator work (J) | 4.735 | 9.017 |
| Peak actuator input (approx.) | 2.472 N·m | 8.810 N |
| Peak cart travel (m) | — | 1.002 |

Both nominal rollouts and both rollouts with a 1 mN·m·s midpoint impulse passed the stated sampled acceptance criteria. The cart disturbance trial's maximum position and speed errors over its last half-second were approximately 0.00000262 and 0.00000520 in their respective coordinate units.

## Reproduction

From the repository root (Linux, Python 3.13):

```bash
python -m pip install -r shared/serial_pendulum/requirements.txt
export PYTHONPATH=shared OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python -m serial_pendulum --order 2 --output /tmp/serial-2.html --json /tmp/serial-2.json
python -m serial_pendulum --order 2 --kick .001
python -m unittest discover -s studies/double-serial-pendulum/tests -p 'test_serial.py' -v
```

Open the exported HTML in a browser. Use `--base fixed` or `--base cart` for a single system, `--duration` and `--intervals` to replan, and `--open-loop` for the feedforward baseline. A nonzero exit code indicates a failed solve or audit.
