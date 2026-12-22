# Plan de Ingeniería y Entregables: Drivers, Swerve Drive y Parada de Emergencia

- **Equipo:** 2 personas (trabajo remoto y asíncrono)
- **Plazo:** 22 dic 2026 – 31 ene 2027
- **Stack:** ROS 2 Jazzy, `ros2_control`, Gazebo Sim

---

## 1. Hallazgos Críticos de los Datasheets

El análisis de la documentación oficial del **Maxon HEJ 70-48-60** (rev. 1.0) y del **RobStride RS03** (manual v1.0) introduce dos cambios clave respecto a las suposiciones iniciales que condicionan la arquitectura de drivers y la seguridad del robot:

> **1. Maxon HEJ 70-48-60 usa EtherCAT, no CANopen:** El actuador integra comunicación EtherCAT Full Duplex a 100 Mbit/s con conexión en cadena (*daisy-chain* mediante 2 conectores M8) y tasa máxima de 1 kHz. Su driver deberá construirse sobre un stack EtherCAT (por ejemplo, `ethercat_driver_ros2` sobre IgH EtherCAT Master o SOEM) y requerirá una interfaz Ethernet dedicada, no SocketCAN.
>
> **2. Ningún motor incluye STO certificado:** En el Maxon HEJ 70-48-60 la seguridad funcional figura como *"Under development"*; en el RobStride RS03 solo existe parada rápida por software (Controlword `6040H = 11`) con aviso explícito de riesgo de pico de tensión. Por tanto, la seta de emergencia **debe cortar la alimentación de potencia por hardware** (contactor/relé en el bus de 48 V) además de notificar el estado al software.

| Característica | Maxon HEJ 70-48-60 | RobStride RS03 |
| :--- | :--- | :--- |
| **Bus y protocolo** | EtherCAT (100 Mbit/s, Full Duplex, máx. 1 kHz, *daisy-chain*). | CAN 2.0 (1 Mbps). Protocolo seleccionable tras reinicio: 0 Privado (29 bits, defecto), 1 CANopen (11 bits), 2 MIT (11 bits). |
| **Tensión de alimentación** | 30 V – 60 V DC (nominal 48 V; transitorio máx. 67,0 V). | 24 V – 60 V DC (nominal 48 V DC). |
| **Par nominal / pico** | ±27 Nm continuo / ±62 Nm pico (1–3 s). | 20 Nm nominal / 60 Nm pico (13 s en giro; 1 s bloqueado). |
| **Velocidad máxima** | ±17,8 rad/s a 48 V (±22 rad/s a 60 V). | 200 rpm ±10 % en vacío (~20,9 rad/s; rango protocolo ±20 rad/s). |
| **Corriente** | Máx. continua entrada: 8,0 A RMS (picos < 40 A). | Fase nominal: 12–13 A pk / máx.: 43 A pk. |
| **Sensor de posición** | Encoder absoluto de salida de 14 bits (< 0,01 rad / 0,6°). | Encoder absoluto de 14 bits (16.384 pulsos/vuelta en CANopen). |
| **Modos de control** | Posición, velocidad, par, corriente (FOC) e impedancia (PDO). | CANopen: PP (1), Velocidad (3), Par (4), CSP (5), Homing (6). Privado/MIT: operación (impedancia), corriente, velocidad, PP, CSP. |
| **Reducción y masa** | Actuador integrado con rodamiento cruzado; 1,05 kg; IP67. | Reducción 9:1; 880 g ±20 g. |
| **Conectores** | 4× M8 (1 alimentación, 2 EtherCAT In/Out, 1 ventilador 12 V). | XT30 (potencia) y GH1.25-2P (CAN-H, CAN-L). |
| **Watchdog / Seguridad** | Protección térmica i²t; seguridad funcional en desarrollo. | Watchdog CAN (`0x6099` subíndice 1: 20.000 = 1 s). Sin STO hardware. |

---

## 2. Arquitectura y Forma de Trabajo (2 Personas, Remoto y Asíncrono)

El rover ya opera con cinemática **Swerve Drive** y el objetivo del proyecto es actualizarlo con mejores actuadores. Aunque el robot final montará únicamente 8 motores de una de las dos familias, ambos drivers se desarrollarán como plugins independientes de `ros2_control` (`SystemInterface`) bajo un **único contrato de interfaces** (`position`, `velocity`, `effort`). Así, el controlador Swerve, la odometría, los límites y la lógica de emergencia funcionarán igual con cualquiera de los dos motores, y el driver no seleccionado quedará empaquetado para otros proyectos.

Todo el proyecto se formalizará en un **repositorio de GitHub** compartido para trabajar conjuntamente en un solo objetivo cada vez sin depender de llamadas ni trabajo presencial:

- **Estructura y control en GitHub:** Repositorio único con ramas por entregable (`feat/E01-contrato`, etc.), seguimiento de tareas mediante *Issues* y rama `main` protegida para integrar únicamente código y documentación revisados.
- **Foco único secuencial:** Ambos miembros trabajan sobre el mismo entregable activo hasta cerrarlo antes de abrir el siguiente.
- **División solo a nivel de micro-tarea:** Dentro del entregable en curso, cada persona toma una pieza acotada (por ejemplo, implementación vs. pruebas/YAML) y se integra mediante Pull Request con revisión obligatoria del compañero.
- **Registro corto por entregable:** Ningún entregable se considera cerrado sin su documento Markdown en el repositorio (`docs/entregables/E0X_nombre.md`), dejando constancia de decisiones, pruebas y pendientes.

---

## 3. Hoja de Ruta y Entregables (22 dic 2026 – 31 ene 2027)

El calendario se divide en dos fases claras: dos semanas iniciales sin acceso al taller ni a motores físicos (trabajo en simulación, diseño y pruebas virtuales) y tres semanas y media de integración en taller a partir de la vuelta de vacaciones (~7 de enero).

### Fase 1: Sin taller ni motores físicos (22 dic – ~6 ene)

- **E1. Repositorio GitHub, contrato de interfaz y revisión de `ffw_swerve_drive_controller` (días 1–4):** Inicializar el repositorio de GitHub (estructura de paquetes, `docs/entregables/` y plantilla de PR). Definir nombres de los 8 joints, interfaces `ros2_control`, unidades SI y límites provisionales basados en ambos datasheets. Revisar `ffw_swerve_drive_controller` (cinemática, limitador de velocidad, `odometry.cpp` y YAML) para confirmar que encaja con la geometría del rover y los nuevos motores o listar los ajustes necesarios.
- **E2. Simulación en Gazebo Sim y guion de odometría (días 5–8):** Construir el URDF/xacro del rover Swerve con los 8 actuadores y hardware intercambiable por parámetro (mock/Gazebo, RS03 o Maxon). Validar el controlador Swerve en Gazebo Sim y dejar escrito el protocolo de pruebas de odometría (recta, giro y diagonal frente a *ground truth*) sin sobre-ajustar parámetros que cambiarán en suelo real.
- **E3. Diseño de seta de emergencia (HW + SW) (días 9–11):** Redactar el esquema de corte de potencia hardware (contactor/relé en bus de 48 V, considerando disipación/sobretensión regenerativa) y programar la lógica software en ROS 2 que lleve consignas a cero, desactive controladores de forma segura y bloquee el rearme automático al soltar la seta.
- **E4. Banco virtual y esqueletos de ambos drivers (días 12–14):** Levantar `vcan0` (en Raspberry Pi 3B o VM Linux) con un simulador mínimo de tramas CANopen (11 bits) para RS03 y crear la estructura base compilable de ambos paquetes `SystemInterface` (RobStride RS03 sobre `ros2_canopen` / CiA 402 y Maxon HEJ 70 sobre EtherCAT) respetando el contrato de E1.

### Fase 2: Integración con motores en taller (~7 ene – 31 ene)

- **E5. Seta hardware y prueba unitaria de 1 motor por familia (~7–12 ene):** Cablear y verificar el corte físico de potencia de la seta antes de energizar el robot. Conectar 1 RS03 (comprobar firmware, activar protocolo CANopen `F_CMD = 1`, fijar ID y watchdog `0x6099`, y construir el archivo EDS desde cero a partir del diccionario de objetos del manual) y 1 Maxon HEJ 70 (obtener archivo ESI XML de EtherCAT, validar *daisy-chain* y mapeo PDO).
- **E6. Driver completo de 8 motores — Familia principal (~13–19 ene):** Escalar de 1 a 8 ejes en el candidato elegido para el rover, integrándolo en `ros2_control` bajo el contrato de E1, validando tiempos de ciclo, carga de bus, watchdog y parada de emergencia.
- **E7. Driver completo de 8 motores — Segunda familia (~20–25 ene):** Completar y empaquetar el segundo driver bajo el mismo contrato `ros2_control` para su reutilización futura. *Criterio de riesgo:* si surge un bloqueo grave de hardware en E5–E6, priorizar cerrar el chasis funcional con la familia principal antes de completar la segunda.
- **E8. Calibración real en suelo y cierre (~26–31 ene):** Calibrar `wheel_radius`, distancias entre ejes, offsets de dirección (homing con los encoders absolutos de 14 bits), límites dinámicos y covarianzas de odometría sobre suelo real repitiendo el guion de E2. Ejecutar prueba final de seta bajo carga.

### Tabla Resumen de Entregables

| ID | Entregable | Ventana | Documento de constancia | Criterio de cierre |
| :--- | :--- | :--- | :--- | :--- |
| **E1** | Repo GitHub + contrato `ros2_control` + revisión Swerve | 22–25 dic (F1) | `E01_contrato_swerve.md` | Repo creado, contrato cerrado y compatibilidad de `ffw_swerve_drive_controller` verificada. |
| **E2** | URDF + Gazebo Sim + guion odometría | 26–29 dic (F1) | `E02_simulacion_odometria.md` | Simulación arranca sin errores y guion de pruebas ejecutado en Gazebo. |
| **E3** | Seta de emergencia (diseño HW + lógica SW) | 30 dic–1 ene (F1) | `E03_seta_emergencia.md` | Esquema eléctrico revisado y test SW de parada sin rearme automático. |
| **E4** | Banco `vcan0` + esqueletos RS03 (CANopen) y Maxon | 2–6 ene (F1) | `E04_esqueletos_drivers.md` | Ambos paquetes compilan y RS03 responde en CANopen contra simulador en `vcan0`. |
| **E5** | Seta física + prueba 1 RS03 y 1 HEJ 70 | 7–12 ene (F2) | `E05_validacion_banco.md` | Seta corta 48 V reales; 1 motor de cada familia controlado en banco y EDS base de RS03 validado. |
| **E6** | Driver 8 motores (familia principal) | 13–19 ene (F2) | `E06_driver_principal.md` | 8 ejes integrados en `ros2_control` con watchdog y parada validada. |
| **E7** | Driver 8 motores (segunda familia) | 20–25 ene (F2) | `E07_driver_secundario.md` | Paquete independiente validado bajo el mismo contrato y reutilizable. |
| **E8** | Calibración real en suelo y validación final | 26–31 ene (F2) | `E08_calibracion_cierre.md` | Odometría, `wheel_radius`, límites y seta verificados en suelo real. |

---

## 4. Plantilla Estándar de Documento por Entregable

Cada entregable se cerrará con un archivo Markdown de **1–2 páginas** en `docs/entregables/` siguiendo esta estructura fija para mantener trazabilidad sin burocracia:

1. **Objetivo y alcance:** Qué problema resuelve el entregable y qué queda fuera.
2. **Decisiones tomadas:** Elecciones técnicas clave y motivo breve (ej. protocolo elegido, parámetros, arquitectura).
3. **Archivos y PR asociados:** Rutas de paquetes, YAML, URDF o ramas/PR donde vive el trabajo.
4. **Cómo se ha verificado:** Comandos exactos lanzados, pruebas pasadas o capturas/logs de resultado.
5. **Pendientes / Bloqueos:** Qué queda condicionado al taller o al siguiente entregable.
6. **Revisión:** Fecha y visto bueno de ambos miembros.

---

## 5. Puntos Pendientes a Confirmar al Volver al Taller

- **RobStride RS03 (CANopen):** El archivo EDS oficial no está disponible, por lo que habrá que construirlo desde cero a partir del diccionario de objetos del manual. Comprobar la versión de firmware de las 8 unidades, conmutar todas a protocolo CANopen (`F_CMD = 1` tras reinicio) y dimensionar si conviene repartir los 8 nodos en 1 o 2 buses CAN según la frecuencia de control deseada.
- **Maxon HEJ 70-48-60:** Solicitar a Maxon los archivos ESI (XML) de EtherCAT y los modelos de simulación oficiales; confirmar que el PC de control dispone de interfaz Ethernet adecuada para el maestro EtherCAT y definir si los módulos necesitarán refrigeración forzada (conector X4 de 12 V).
- **Seguridad y potencia:** Dimensionar contactor/relé de la seta para la corriente de pico de los 8 ejes a 48 V y prever protección frente a energía regenerativa al cortar potencia o frenar en seco.
- **Cinemática real:** Medir en el chasis físico el radio efectivo de rueda (`wheel_radius`), la posición exacta (x, y) de cada módulo y los offsets mecánicos de cero de los encoders absolutos de 14 bits.