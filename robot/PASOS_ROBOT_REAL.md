# Seguidor de línea en el H1-2 real: paso a paso

**Nada se mueve sin el visto bueno de fenix966.**

Paradas, de más suave a más brusca:
- **ESPACIO** en el terminal 2: el robot se queda de pie.
- **Mover un joystick** del mando: el robot se queda de pie.
- **L2+B**: último recurso. Sin grúa, **el robot se desploma**.

---

## PREPARACIÓN (en tu PC)

**Paso 1.** Cerrar el simulador. Este comando no debe mostrar nada:
```bash
pgrep -af puente_sim
```

**Paso 2.** Copiar el proyecto al robot (solo copia archivos):
```bash
cd ~/Humanoide_ws/seguidor_linea_sim
robot/seguidor_robot.sh instalar
```

**Paso 3.** En la pista: quitar la **marca transversal de 1 m** y dejar libre la franja de 1.5 m.

---

## CÁMARA (terminal 1)

**Paso 4.** Entrar al robot:
```bash
ssh -t unitree@192.168.0.143
cd ~/seguidor_linea_sim
```

**Paso 5.** Cerrar la cámara web, si estaba abierta. Si responde `no estaba corriendo`, está bien:
```bash
/home/unitree/robotics40/camara.sh parar
```

**Paso 6.** Arrancar la cámara (pide la contraseña de sudo):
```bash
robot/seguidor_robot.sh camara
```

**Paso 7.** Comprobar que muestra `emisor OFF` y **~30 fps**. **Dejar este terminal abierto y no escribir más en él.**

> Si falla:
> - "busy" → repetir el paso 5;
> - `VIDIOC_S_FMT errno=5` → `/home/unitree/robotics40/camara.sh reset`, esperar 8 s y repetir el paso 6;
> - pocos fps → `/home/unitree/robotics40/camara.sh usb` debe decir 5000 Mbps.

---

## COMPROBACIÓN (terminal 2, no mueve nada)

**Paso 8.** Colgar el robot en la **grúa**.

**Paso 9.** Poner el robot **de pie en FSM 201** con **L2+arriba**.

**Paso 10.** Colocar el robot **centrado sobre la cinta**, mirando a lo largo de ella.

**Paso 11.** Abrir un terminal nuevo y entrar al robot:
```bash
ssh -X -t unitree@192.168.0.143   ---> si deseo ver el robot real con la camara

ssh -t unitree@192.168.0.143
cd ~/seguidor_linea_sim
```

**Paso 12.** Lanzar la comprobación:
```bash
robot/seguidor_robot.sh comprobar
```

**Paso 13.** Tiene que terminar en **`TODO BIEN`**. Revisar:
- FSM **201** (si dice 1, volver al paso 9);
- desplazamiento de la línea **cerca de 0** y ángulo de menos de ±5° (si no, volver al paso 10);
- postura del torso de **menos de ~2°**.

---

## SIMULACRO (terminal 2, el robot NO recibe órdenes del seguidor)

**Paso 14.** Pedir el **visto bueno de fenix966**. Nadie en la franja.

**Paso 15.** Lanzar el simulacro y escribir `ANDAR`:
```bash
robot/seguidor_robot.sh simulacro

robot/seguidor_robot.sh simulacro --ver  ---> para ver el robot real con el simulador

```

**Paso 16.** El operador lleva el robot **con el mando**, despacio, a lo largo de la línea.

**Paso 17.** Desviarlo un poco a cada lado: con la línea a la izquierda, `vyaw` debe ser **positivo**.

**Paso 18.** Acercarlo a la barra: debe salir `APROX_FIN` y la distancia debe bajar.

**Paso 19.** Pulsar **ESPACIO** para terminar, si no paró solo.

**Paso 20.** En otra tirada de simulacro (pasos 15 y 16), **tapar la cámara** ~2 s con una caja: debe pasar a
`LINEA_PERDIDA` y después a `PARADA`.

**Paso 21.** Traer los registros a tu PC (en un terminal **de tu PC**) y revisarlos:
```bash
rsync -a unitree@192.168.0.143:seguidor_linea_sim/registros_seguidor/ ~/Humanoide_ws/datos_reales/registros_robot/
```

---

## TIRADA REAL (solo si el simulacro salió bien)

**Paso 22.** Robot en la **grúa**, en FSM 201 y centrado en la salida. Visto bueno de fenix966.

**Paso 23.** Lanzar a **media velocidad** y escribir `ANDAR`:
```bash
robot/seguidor_robot.sh andar
```

**Paso 24.** Mantener el **terminal 2 en primer plano** (para ESPACIO) y al operador con el mando.

**Paso 25.** Al terminar, traer los registros (paso 21) y revisar:
- `escala_fin` cerca de 1;
- dónde quedó la puntera respecto de la barra (entre 0 y 30 cm pasada);
- los pies a menos de 30 cm de la línea;
- el `motivo` en el `.json`.

**Paso 26.** Si la tirada falló, **analizar el registro antes de repetir**.

**Paso 27.** Para repetir, volver al paso 22. La velocidad completa (`robot/seguidor_robot.sh andar --factor 1.0`)
solo después de varias tiradas buenas a media velocidad.

---

## FIN DE LA SESIÓN

**Paso 28.** ESPACIO en el terminal 2, si sigue corriendo.

**Paso 29.** **Ctrl+C** en el terminal 1 (cámara).

**Paso 30.** Traer los registros (paso 21).

> Si bash dice `No such file or directory` con dos espacios (`-bash:  ~/...`), se pegó un espacio invisible:
> escribir el comando a mano.
