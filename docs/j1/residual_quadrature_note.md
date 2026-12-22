| `residual_J` [J] by `fine_s` | 2.5 ms | 0.5 ms | 0.25 ms | 0.125 ms | abs(residual)/gross at 2.5 ms |
|---|---|---|---|---|---|
| gravel (freeze flags, parts 4) | -73.70 | -23.26 | -10.31 | -3.54 | 2.0e-4 |
| reference (clay, parts 1, no share/fill stop) | -22.33 | -1.44 | - | - | 5.2e-5 |
| sand (freeze flags, parts 4) | -126.79 | -18.02 | - | - | 3.7e-4 |

Conclusion: first-order sampling quadrature of net hydraulic work (order measured on gravel only); abs(residual)/gross work < 1e-3; factor 1.0, cartesian, no `--soil-after-stop`, code 60b07ca.
