# Vídeos de las pruebas reales

Vídeos del H1-2 real siguiendo la línea en el laboratorio, uno por nivel (478×850 px, 60 fps).

| Vídeo | Nivel | Duración |
|---|---|---|
| `nivel1_recta.mp4` | 1 · recta de 4 m | 43.7 s |
| `nivel2_curva_90.mp4` | 2 · curva de 90° a la derecha | 35.6 s |
| `nivel3_S.mp4` | 3 · S de dos semicírculos | 60.9 s |
| `nivel4_esquina_90.mp4` | 4 · esquina de 90° (el vídeo empieza en la esquina) | 25.8 s |

## Imágenes reales (`imagenes_reales/`)

Fotogramas usados en la presentación y en el informe. Para cada instante se toma el fotograma
más nítido en ±0.3 s (varianza del laplaciano) y se escala ×4 con Real-ESRGAN (`RealESRGAN_x4plus`),
de 478×850 a 1912×3400 px. `percepcion_real.jpg` está recortada a la parte inferior (la cinta y la barra).

| Captura | Vídeo | Segundo |
|---|---|---|
| `portada.jpg` | nivel3_S | 53.4 |
| `n1_a.jpg`, `n1_b.jpg` | nivel1_recta | 30.1, 43.1 |
| `n2_a.jpg`, `n2_b.jpg` | nivel2_curva_90 | 22.2, 34.5 |
| `n3_a.jpg`, `n3_b.jpg` | nivel3_S | 41.8, 59.5 |
| `n4_a.jpg`, `n4_b.jpg` | nivel4_esquina_90 | 11.3, 25.0 |
| `n4_1.jpg` … `n4_4.jpg` | nivel4_esquina_90 | 0.3, 3.2, 6.5, 23.3 (secuencia de la esquina) |
| `percepcion_real.jpg` | nivel3_S | 49.5 |

Para regenerarlas (CPU, ≈4 min por imagen):

```bash
python3 herramientas/capturas_video.py datos_reales/videos RealESRGAN_x4plus.pth
```

Los pesos se descargan de
<https://github.com/xinntao/Real-ESRGAN/releases/download/v0.1.0/RealESRGAN_x4plus.pth>.
