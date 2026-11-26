# Métricas de las tiradas (sección 9 del reto)

Error lateral medido por la percepción, solo con la línea visible (confianza ≥ umbral). La parada respecto de la barra se mide con cinta y se anota a mano.

| Tirada | Tipo | Factor | Final | Duración (s) | e_lat medio (cm) | e_lat máx (cm) | Conf. ≥ umbral (%) | Roll máx (°) | Pitch máx (°) | Interv. | Signo giro OK (%) | Pérdida→PARADA (s) | escala_fin | Parada (cinta, cm) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261126_070147_simulacro | simulacro | 1.0 | EMERGENCIA | 44.6 | 14.4 | 16.5 | 100 | 1.7 | 0.3 | 0 | 100 | — | — |  |
| 20261126_070254_simulacro | simulacro | 1.0 | PARADA | 6.5 | 14.3 | 16.4 | 100 | 1.6 | 0.3 | 0 | 100 | — | — |  |
| 20261126_071541_simulacro | simulacro | 1.0 | PARADA | 14.6 | 13.5 | 14.5 | 2 | 1.7 | 0.5 | 0 | 100 | — | — |  |
| 20261126_072231_simulacro | simulacro | 1.0 | FIN | 59.6 | 16.8 | 45.7 | 93 | 2.7 | 3.1 | 0 | 93 | — | 0.50 |  |
| 20261126_073032_simulacro | simulacro | 1.0 | PARADA | 84.1 | 13.6 | 39.6 | 91 | 3.3 | 2.3 | 0 | 74 | 6.0 | 0.50 |  |
| 20261126_073407_simulacro | simulacro | 1.0 | PARADA | 35.9 | 12.4 | 30.3 | 83 | 2.5 | 2.8 | 0 | 97 | 6.3 | 0.50 |  |
| 20261126_073914_simulacro | simulacro | 1.0 | PARADA | 27.7 | 14.4 | 190.6 | 68 | 2.4 | 2.6 | 0 | 100 | — | — |  |
| 20261126_073948_simulacro | simulacro | 1.0 | FIN | 37.6 | 15.6 | 52.1 | 88 | 4.5 | 2.1 | 0 | 65 | — | 0.84 |  |
| 20261126_074142 | real | 0.5 | PARADA | 17.8 | 2.3 | 9.6 | 93 | 2.8 | 2.6 | 0 | 100 | — | 0.92 |  |
| 20261126_074554 | real | 0.5 | FIN | 20.8 | 2.1 | 7.8 | 82 | 2.4 | 3.5 | 0 | 100 | — | 0.97 |  |

Motivos del final:

- `20261126_070147_simulacro`: EMERGENCIA — Ctrl+C
- `20261126_070254_simulacro`: PARADA — tecla ESPACIO (parada del operador)
- `20261126_071541_simulacro`: PARADA — tecla ESPACIO (parada del operador)
- `20261126_072231_simulacro`: FIN — parado ante la barra (estimado 0.20 m de la pelvis)
- `20261126_073032_simulacro`: PARADA — linea perdida mas de 1.5 s
- `20261126_073407_simulacro`: PARADA — linea perdida mas de 1.5 s
- `20261126_073914_simulacro`: PARADA — tecla ESPACIO (parada del operador)
- `20261126_073948_simulacro`: FIN — parado ante la barra (estimado 0.23 m de la pelvis)
- `20261126_074142`: PARADA — tecla ESPACIO (parada del operador)
- `20261126_074554`: FIN — parado ante la barra (estimado 0.26 m de la pelvis)
