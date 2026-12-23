# Plan de Ingeniería y Entregables: CubeMars AK-60-39, Swerve Drive y Parada de Emergencia

* **Equipo:** Ali Abdelhamid y Roman Khomenkho (trabajo remoto y asíncrono)
* **Repositorio:** `tars_drivers`
* **Plazo:** 23 dic 2026 – 31 ene 2027
* **Stack:** ROS 2 Jazzy, `ros2_control`, Gazebo Sim

## 1. Alcance Confirmado y Estado de los Motores

Se actualiza la arquitectura de tracción del rover Swerve Drive para utilizar únicamente **8 actuadores CubeMars AK-60-39** (4 de dirección + 4 de tracción, combinando unidades **v2.0 y v3.0**), simplificando el proyecto a un solo driver y un único bus CAN para la base móvil.

> **Cambio clave de alcance (confirmado):** Los motores **Maxon HEJ 70-48-60 quedan descartados al 100 %**. Los **RobStride RS03** se utilizan en el **brazo robótico** del rover, cuyo control ya está resuelto. El posible **orquestador CAN único** queda oficialmente pospuesto para una fase posterior y fuera del plazo de enero de 2027.
>
> **Seguridad (sin STO hardware):** La seta de emergencia **debe cortar la alimentación de potencia por hardware** (contactor/relé en el bus principal) además de llevar consignas a cero y bloquear el rearme automático en software.

| Subsistema | Hardware / Estado | Protocolo / Bus | Alcance en este plan |
| :--- | :--- | :--- | :--- |
| **Base móvil Swerve (8 ejes)** | 8× CubeMars AK-60-39 (mezcla de v2.0 y v3.0, declarados compatibles entre sí). | CAN 2.0 (1 Mbps). Modo por confirmar: MIT (11 bits) o Servo/VESC (29 bits). | **Incluido:** driver `ros2_control`, odometría, límites, `wheel_radius` y seta. |
| **Brazo robótico** | RobStride RS03 (ya resuelto). | CAN 2.0 (ya integrado en su propio paquete). | **Fuera de alcance** (orquestador CAN pospuesto a fase posterior). |
| **Maxon HEJ 70-48-60** | Descartado al 100 %. | EtherCAT (ya no se usa). | **Eliminado** del repositorio y del plan. |

## 2. Estructura del Repositorio en GitHub y Forma de Trabajo

Todo el proyecto se formaliza en un único repositorio de GitHub (`tars_drivers`) trabajando de forma asíncrona sobre un solo entregable activo a la vez. Sin crear una rama por entregable, se mantiene un flujo ligero con revisiones cruzadas (Pull Requests puntuales cuando convenga obligarse a revisar el trabajo del otro). El paquete de `description` del rover se mantiene como repositorio hermano en `~/tars/src/` si ya existe en GitHub.

```text
tars_drivers/
├── README.md
├── .gitignore
├── docs/
│   ├── PLAN_PROYECTO.md
│   ├── datasheets/
│   └── entregables/
│       ├── assets/
│       └── e01.md ... e07.md
└── src/
    ├── hardware/
    │   └── cubemars_ak60_driver/
    ├── controllers/
    │   └── ffw_swerve_drive_controller/
    └── tars_bringup/
```

* **`src/hardware/cubemars_ak60_driver/`:** Plugin `SystemInterface` de `ros2_control` para los 8 CubeMars AK-60-39, empaquetado de tramas CAN, gestión de timeouts/watchdog y tests unitarios.
* **`src/controllers/ffw_swerve_drive_controller/`:** Controlador Swerve Drive existente (cinemática, limitador de velocidad, `odometry.cpp` y configuración YAML).
* **`src/tars_bringup/`:** Archivos `launch/`, YAML de integración (`wheel_radius`, límites, odometría), selector de backend (`mock`, `gazebo`, `ak60`) y lógica SW de la seta.
* **`docs/PLAN_PROYECTO.md` y `docs/entregables/`:** Hoja de ruta viva, datasheets del AK-60-39 en `docs/datasheets/` y documentos de constancia de 1–2 páginas (`e01.md` … `e07.md`).

## 3. Hoja de Ruta y Entregables (23 dic 2026 – 31 ene 2027)

Al eliminar el segundo bus (EtherCAT) y el archivo EDS de RobStride, el esfuerzo de las dos semanas sin taller se concentra en dejar listo el driver de AK-60-39, la simulación y la seguridad sobre `vcan0`.

| ID | Entregable | Ventana | Constancia | Criterio de cierre |
| :--- | :--- | :--- | :--- | :--- |
| **E1** | Repo GitHub limpio + contrato `ros2_control` + revisión Swerve | 23–26 dic (F1) | `e01.md` | Estructura limpia sin Maxon/RS03; joints, interfaces y límites provisionales fijados; compatibilidad de `ffw_swerve_drive_controller` revisada. |
| **E2** | Simulación en Gazebo Sim + guion de odometría | 27–30 dic (F1) | `e02.md` | URDF/xacro con backend intercambiable (`mock`/`gazebo`/`ak60`) funcionando y guion de pruebas de odometría ejecutado. |
| **E3** | Seta de emergencia (diseño HW + lógica SW) | 31 dic–2 ene (F1) | `e03.md` | Esquema de corte físico de potencia documentado y test SW que lleva consignas a cero sin rearme automático. |
| **E4** | Banco `vcan0` + driver `cubemars_ak60_driver` | 3–6 ene (F1) | `e04.md` | Simulador en `vcan0` (directamente en equipo Ubuntu o en Raspberry Pi 3B) y esqueleto/lógica del plugin AK-60-39 compilando y respondiendo a tramas simuladas. |
| **E5** | Seta física + prueba unitaria de AK-60-39 en banco | 7–12 ene (F2) | `e05.md` | Seta corta potencia real; modo CAN (MIT/Servo) confirmado; 1 unidad v2.0 y 1 v3.0 movidas en banco verificando compatibilidad exacta. |
| **E6** | Integración de los 8 AK-60-39 en el rover | 13–22 ene (F2) | `e06.md` | Los 8 ejes integrados en `ros2_control` bajo el controlador Swerve, con timeouts, carga de bus y parada de emergencia validados. |
| **E7** | Calibración real en suelo y cierre | 23–31 ene (F2) | `e07.md` | `wheel_radius`, offsets de dirección (homing), límites dinámicos y odometría calibrados en suelo real; prueba final de seta bajo carga. |

## 4. Plantilla Estándar por Entregable (1–2 páginas)

Cada entregable se cerrará con su archivo Markdown en `docs/entregables/` siguiendo esta estructura fija:

1. **Objetivo y alcance:** Qué problema resuelve el entregable y qué queda fuera.
2. **Decisiones tomadas:** Elecciones técnicas clave y motivo breve (modo CAN, parámetros, arquitectura).
3. **Archivos y commits/PR asociados:** Rutas de paquetes, YAML, URDF y commits o PR donde vive el trabajo.
4. **Cómo se ha verificado:** Comandos exactos lanzados, pruebas pasadas o capturas/logs.
5. **Pendientes / Bloqueos:** Qué queda condicionado al taller o al siguiente entregable.
6. **Revisión:** Fecha y visto bueno de ambos miembros.

## 5. Puntos Pendientes a Confirmar en Taller

* **CubeMars AK-60-39 (v2.0 y v3.0):** Conseguir el datasheet oficial, confirmar si se controla en modo **MIT** o **Servo** y verificar en banco (E5) que ambas versiones responden igual a las mismas tramas y factores de escala.
* **Descripción física y seguridad:** Recibir el paquete `description` del rover si no está ya en GitHub, dimensionar el contactor/relé de la seta para los 8 AK-60-39 y medir en suelo real `wheel_radius`, distancias entre ejes y offsets de cero.
* **Fase posterior (fuera de enero 2027):** El orquestador/enrutador CAN único para compartir bus entre los AK-60-39 de la base y los RobStride RS03 del brazo queda pospuesto por confirmación de dirección.