# Proyecto de integración de unos motores para el controlador Swerve drive

## Resumen

Este proyecto tiene como finalidad actualizar el controlador Swerve drive del rover integrando motores más avanzados (Maxon HEJ 70-48-60 y RobStride RS03) que ofrecen mejores prestaciones y seguridad en comparación con los motores actuales.

## Estructura del Proyecto

El proyecto está organizado en las siguientes carpetas y componentes:

```bash
tars_drivers/
├─ src/ 
│   ├─ controllers/
│   │   └─ ffw_swerve_drive_controller/
│   ├─ hardware/
│       ├─ maxon_hej_ethercat/
│       └─ rs03_canopen/
│   └─ tars_bringup/
│       └─ bringup/
└─ docs/ 
    ├─ roadmap.md # Plan y entregables
    ├─ entregables/ 
    └─ datasheets/ 
```
