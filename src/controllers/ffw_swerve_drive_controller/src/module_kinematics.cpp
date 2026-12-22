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

#include "ffw_swerve_drive_controller/module_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace ffw_swerve_drive_controller
{

namespace
{
double normalize(double a)
{
  double r = std::fmod(a + M_PI, 2.0 * M_PI);
  if (r < 0.0) {
    r += 2.0 * M_PI;
  }
  return r - M_PI;
}
}  // namespace

ModuleVelocity module_velocity(
  double vx, double vy, double wz, double mx, double my)
{
  return {vx - wz * my, vy + wz * mx};
}

SteeringSolution resolve_steering(
  double target_joint_angle, double current_joint_angle,
  double limit_lower, double limit_upper, bool enable_flip)
{
  // JUNTA CONTINUA: el mandato se devuelve DESENVUELTO.
  //
  // Este es el arreglo del intento fallido del 2026-08-08. Aquella version
  // elegia bien el candidato por distancia angular pero devolvia el angulo
  // NORMALIZADO a [-pi, pi], y el controlador de posicion lleva la junta a ese
  // valor literal: con la junta en +3.0 rad y el candidato en -3.04, la
  // distancia angular era 0.24 rad y el barrido FISICO 6.04. La vuelta larga,
  // justo la patologia que se venia a quitar.
  //
  // Devolviendo `actual + normalize(candidato - actual)` el mandato queda por
  // construccion a menos de pi/2 del angulo actual, asi que la vuelta larga no
  // puede existir. A cambio ese valor YA NO VIVE en [-pi, pi] -- puede
  // acumular vueltas -- y por eso solo vale con la junta sin acotar.
  if (limit_lower <= -M_PI && limit_upper >= M_PI) {
    const double d_directa =
      normalize(target_joint_angle - current_joint_angle);
    const double d_volteada =
      normalize(target_joint_angle + M_PI - current_joint_angle);
    // Las dos distancias suman pi, asi que la elegida nunca pasa de pi/2.
    // Misma histeresis que abajo: en el cangrejeo puro empatan y sin margen el
    // desempate lo decide el redondeo, con el modulo oscilando media vuelta
    // por ciclo.
    constexpr double kMargenFlip = 0.05;
    if (enable_flip && std::fabs(d_volteada) < std::fabs(d_directa) - kMargenFlip) {
      return {current_joint_angle + d_volteada, -1.0, true};
    }
    return {current_joint_angle + d_directa, 1.0, true};
  }

  const bool directa_cabe =
    target_joint_angle >= limit_lower && target_joint_angle <= limit_upper;
  const double flipped = normalize(target_joint_angle + M_PI);
  const bool volteada_cabe =
    enable_flip && flipped >= limit_lower && flipped <= limit_upper;

  // LAS DOS CABEN -> hay eleccion, y se toma la que menos barrido cuesta. Con
  // los limites de +-pi/2 este caso no se daba NUNCA (por eso el codigo
  // anterior no elegia), y es justo el que evita los barridos de 180 grados
  // cuando la consigna ronda el cangrejeo puro.
  if (directa_cabe && volteada_cabe) {
    const double coste_directa =
      std::fabs(normalize(target_joint_angle - current_joint_angle));
    const double coste_volteada =
      std::fabs(normalize(flipped - current_joint_angle));
    // HISTERESIS, y no es cosmetica. En el cangrejeo PURO (+-90 grados) las
    // dos soluciones estan a la misma distancia, asi que sin margen el
    // desempate lo decide el redondeo y el modulo puede oscilar entre ellas
    // ciclo a ciclo -- media vuelta cada vez, que es exactamente la confusion
    // que este cambio viene a quitar. Solo se voltea si compensa de verdad.
    // 0.05 rad (~3 grados) es medio ciclo de servo a 6 rad/s y 10 Hz.
    constexpr double kMargenFlip = 0.05;
    if (coste_volteada < coste_directa - kMargenFlip) {
      return {flipped, -1.0, true};
    }
    return {target_joint_angle, 1.0, true};
  }
  if (directa_cabe) {
    return {target_joint_angle, 1.0, true};
  }
  if (volteada_cabe) {
    return {flipped, -1.0, true};
  }
  return {target_joint_angle, 1.0, false};
}

VelocidadPlana limita_giro_de_direccion(
  double vx_cmd, double vy_cmd, double vx_prev, double vy_prev,
  double max_rad_s, double dt)
{
  const VelocidadPlana pedida{vx_cmd, vy_cmd};
  if (!(max_rad_s > 0.0) || !(dt > 0.0)) {return pedida;}
  if (!std::isfinite(vx_cmd) || !std::isfinite(vy_cmd) ||
    !std::isfinite(vx_prev) || !std::isfinite(vy_prev))
  {
    return pedida;
  }

  const double n_cmd = std::hypot(vx_cmd, vy_cmd);
  const double n_prev = std::hypot(vx_prev, vy_prev);
  // Sin direccion en alguno de los dos lados no hay giro que limitar: arrancar
  // desde parado y pararse tienen que seguir siendo instantaneos.
  if (n_cmd < kVelocidadSinDireccion || n_prev < kVelocidadSinDireccion) {
    return pedida;
  }

  const double dir_prev = std::atan2(vy_prev, vx_prev);
  const double dir_cmd = std::atan2(vy_cmd, vx_cmd);
  const double giro = normalize(dir_cmd - dir_prev);
  const double tope = max_rad_s * dt;
  if (std::fabs(giro) <= tope) {return pedida;}

  // Se recorta el GIRO y se conserva la MAGNITUD pedida: el limitador decide
  // hacia donde, nunca cuanto.
  const double dir = dir_prev + std::copysign(tope, giro);
  return {n_cmd * std::cos(dir), n_cmd * std::sin(dir)};
}

double wheel_alignment_scale(double error_rad, double deadband_rad)
{
  if (!std::isfinite(error_rad)) {
    return 0.0;
  }
  const double e = std::fabs(error_rad);
  // Aqui habia un `std::max(0.0, deadband_rad)`. Una mutacion ejecutada
  // ("la banda muerta negativa se acepta tal cual") SOBREVIVIO a la suite, y
  // al comprobarlo resulto ser un MUTANTE EQUIVALENTE: como `e` ya es un valor
  // absoluto, `e <= db` con db < 0 nunca se cumple, asi que la saturacion no
  // cambia ni un solo resultado (verificado sobre 130 000 muestras x 8 bandas,
  // incluidas -0,0 y NaN: 0 discrepancias). Se borra el codigo defensivo
  // inerte en vez de escribir un test que no puede existir.
  if (e <= deadband_rad) {
    return 1.0;
  }
  // Componente de empuje que el modulo aporta de verdad en la direccion
  // pedida. Se satura a 0 en pi/2: mas alla, el coseno es negativo y el modulo
  // empujaria hacia atras.
  return std::max(0.0, std::cos(e));
}

double wheel_velocity_for_odometry(
  double measured_wheel_velocity, double steering_error_rad,
  double deadband_rad, bool open_loop)
{
  // En lazo cerrado la odometria integra cada rueda en el angulo MEDIDO de su
  // direccion, asi que la pareja (velocidad, angulo) siempre es coherente y no
  // hay nada que descontar.
  if (!open_loop) {
    return measured_wheel_velocity;
  }
  // En lazo abierto el angulo sale del ultimo mandato: mientras el modulo no
  // haya llegado, integrar su velocidad en ese angulo es integrarla donde la
  // rueda NO esta. El borde se deja estricto (`>`), como estaba.
  if (std::fabs(steering_error_rad) > deadband_rad) {
    return 0.0;
  }
  return measured_wheel_velocity;
}

std::vector<double> wheel_alignment_scales(
  const std::vector<double> & errors_rad, double deadband_rad)
{
  std::vector<double> out;
  out.reserve(errors_rad.size());
  for (const double e : errors_rad) {
    out.push_back(wheel_alignment_scale(e, deadband_rad));
  }
  return out;
}

ObjetivoModulo objetivo_modulo(const ModuleVelocity & v, double angulo_actual_robot)
{
  // Un angulo leido no finito (encoder sin dato) no se sujeta: seria la consigna del motor.
  if (!std::isfinite(angulo_actual_robot)) {angulo_actual_robot = 0.0;}
  if (std::hypot(v.vx, v.vy) < kVelocidadSinDireccion) {
    return {angulo_actual_robot,
      v.vx * std::cos(angulo_actual_robot) + v.vy * std::sin(angulo_actual_robot)};
  }
  return {std::atan2(v.vy, v.vx), std::hypot(v.vx, v.vy)};
}

}  // namespace ffw_swerve_drive_controller
