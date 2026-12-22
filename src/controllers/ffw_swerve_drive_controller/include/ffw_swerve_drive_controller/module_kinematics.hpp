// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef FFW_SWERVE_DRIVE_CONTROLLER__MODULE_KINEMATICS_HPP_
#define FFW_SWERVE_DRIVE_CONTROLLER__MODULE_KINEMATICS_HPP_

#include <vector>

namespace ffw_swerve_drive_controller
{

/// Velocidad lineal, en el marco del cuerpo, del modulo situado en (mx, my).
struct ModuleVelocity
{
  double vx;
  double vy;
};

ModuleVelocity module_velocity(
  double vx, double vy, double wz, double mx, double my);

/// Resolucion del angulo de direccion dentro de los limites de la junta.
///
/// Un modulo swerve puede servir una direccion de dos maneras: apuntando a
/// ella, o apuntando a la contraria e invirtiendo el motor.
///
/// CON LIMITES DE +-pi/2 cabia EXACTAMENTE UNA, asi que no habia eleccion. Ese
/// era el problema: el pliegue caia justo en el cangrejeo puro (+-90 grados),
/// y cualquier temblor de la consigna alrededor de ahi obligaba a barrer ~180
/// grados con las cuatro ruedas, medio segundo a 6 rad/s con el empuje a
/// cos(error) ~ 0. El operador lo vio en RViz el 2026-08-08: "el limite duro
/// de +-90 confunde al controlador".
///
/// CON GIRO CONTINUO caben las dos, y entonces SI hay eleccion: se toma la mas
/// cercana al angulo ACTUAL del modulo, que es la que menos barrido cuesta.
/// Esa es la optimizacion estandar de un swerve, y solo es posible cuando el
/// rango deja sitio para las dos.
///
/// `reachable == false` si no cabe ninguna.
struct SteeringSolution
{
  double angle;        ///< angulo de junta a mandar [rad]
  double wheel_dir;    ///< +1.0, o -1.0 si hay que invertir el motor
  bool reachable;      ///< false si ni el literal ni el volteado caben
};

SteeringSolution resolve_steering(
  double target_joint_angle, double current_joint_angle,
  double limit_lower, double limit_upper, bool enable_flip);

/// Velocidad plana del cuerpo, en su propio marco.
struct VelocidadPlana
{
  double vx;
  double vy;
};

/// Limita la VELOCIDAD DE GIRO DE LA DIRECCION del vector comandado.
///
/// EL HUECO QUE CIERRA. MPPI trata (vx, vy) como un vector que puede cambiar
/// de direccion instantaneamente. Un swerve no puede: tiene que reorientar
/// cuatro modulos, y mientras lo hace su empuje es cos(error). El suavizador
/// de Nav2 limita vx y vy POR SEPARADO, y eso deja el giro de la direccion sin
/// acotar justo donde mas importa -- a baja velocidad:
///
///   a 0.50 m/s, un cambio de vy de 0.04 gira la direccion  4.6 grados
///   a 0.05 m/s, el MISMO cambio la gira                   38.7 grados
///
/// El modulo cubre unos 17 grados por ciclo a 6 rad/s y 20 Hz, asi que a baja
/// velocidad se le pide mas de lo que puede: nunca alcanza, el empuje se queda
/// en cos(error), el rover no acelera, sigue lento, y se le vuelve a pedir un
/// giro enorme. El bucle se realimenta y el rover gatea a 0.025 m/s con las
/// ruedas moviendose. Medido los dias 07 y 08 de 2026-08.
///
/// Es el `DirectionSlewRate` que la practica del swerve considera el parametro
/// mas importante para no destrozar los modulos, y que Nav2 no tiene.
///
/// Conserva la MAGNITUD pedida y solo recorta el giro: frenar o acelerar en
/// linea recta no se toca. Con `max_rad_s <= 0` queda desactivado. Arrancar
/// desde parado y pararse tampoco se limitan -- ahi no hay direccion previa
/// que respetar y el rover no esta derrapando.
VelocidadPlana limita_giro_de_direccion(
  double vx_cmd, double vy_cmd, double vx_prev, double vy_prev,
  double max_rad_s, double dt);

/// Velocidad por debajo de la cual un vector no tiene direccion util. Es el
/// deadband del suavizador de Nav2 (0.02): por debajo de eso el rover no se
/// mueve ni queriendo, y su "direccion" es ruido.
constexpr double kVelocidadSinDireccion = 0.02;

/// Objetivo de un modulo en el marco del robot: angulo de su rueda y velocidad
/// de rueda (lineal, con signo) que hay que mandarle.
struct ObjetivoModulo
{
  double angulo_robot;  ///< [rad], marco del robot
  double velocidad;     ///< [m/s], con signo a lo largo de `angulo_robot`
};

/// Por encima de kVelocidadSinDireccion, el modulo apunta a su velocidad. Por
/// debajo no hay direccion que perseguir: MANTIENE `angulo_actual_robot` y la
/// rueda lleva la componente de la velocidad en esa direccion. Sin esto, una
/// orden nula llevaba todas las ruedas a 0 grados (atan2(0, 0+)) y una diminuta
/// a donde cayera, y alternandolas (MPPI afinando la llegada) las ruedas no
/// paraban de girar con el rover quieto.
ObjetivoModulo objetivo_modulo(const ModuleVelocity & v, double angulo_actual_robot);

/// Factor de velocidad de rueda de UN modulo cuyo servo va `error_rad`
/// desalineado respecto a su objetivo.
///
/// Dentro de la banda muerta el factor es 1. Fuera, es el COSENO del error,
/// que es la componente de empuje que el modulo aporta de verdad en la
/// direccion pedida, y se satura a 0 a partir de pi/2 (a partir de ahi el
/// modulo empujaria hacia atras). Nunca es negativo.
double wheel_alignment_scale(double error_rad, double deadband_rad);

/// Factores de TODOS los modulos.
///
/// Cada modulo lleva el suyo: uno desalineado NO frena a los demas. La version
/// anterior del controlador ponia a cero las CUATRO ruedas en cuanto un solo
/// modulo se salia de la tolerancia (`all_steering_aligned`), y eso es lo que
/// dejaba al vehiculo inmovil el 72-91 % del tiempo en los episodios de atasco
/// medidos.
std::vector<double> wheel_alignment_scales(
  const std::vector<double> & errors_rad, double deadband_rad);

/// Velocidad de rueda que se le pasa a la ODOMETRIA.
///
/// En lazo CERRADO se devuelve la medida tal cual: la odometria integra cada
/// rueda en el angulo MEDIDO de su direccion, asi que no hay ningun "angulo
/// equivocado" del que protegerse.
///
/// En lazo ABIERTO si lo hay -- el angulo con el que se integra sale del ultimo
/// mandato, no del encoder -- y ahi, mientras el modulo esta lejos de ese
/// mandato, la pareja (velocidad, angulo) es incoherente. Solo en ese caso se
/// descuenta la rueda.
///
/// Medido: con el descuento activo en lazo cerrado, /odom infra-reporta el
/// 14,27 % del camino recorrido (15,86 % en curva) y lee CERO en el 4,27 % de
/// las muestras en que el rover se esta moviendo. Sin el, 4,84 % y 0,13 %.
double wheel_velocity_for_odometry(
  double measured_wheel_velocity, double steering_error_rad,
  double deadband_rad, bool open_loop);

}  // namespace ffw_swerve_drive_controller

#endif  // FFW_SWERVE_DRIVE_CONTROLLER__MODULE_KINEMATICS_HPP_
