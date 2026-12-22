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

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "ffw_swerve_drive_controller/module_kinematics.hpp"

using ffw_swerve_drive_controller::ModuleVelocity;
using ffw_swerve_drive_controller::SteeringSolution;
using ffw_swerve_drive_controller::module_velocity;
static double normalize_para_test(double a)
{
  double r = std::fmod(a + M_PI, 2.0 * M_PI);
  if (r < 0.0) {r += 2.0 * M_PI;}
  return r - M_PI;
}

using ffw_swerve_drive_controller::resolve_steering;
using ffw_swerve_drive_controller::wheel_alignment_scale;
using ffw_swerve_drive_controller::wheel_alignment_scales;
using ffw_swerve_drive_controller::wheel_velocity_for_odometry;

// Geometria y limites del ros2_controllers.yaml desplegado.
static constexpr double kLimLo = -1.5708;
static constexpr double kLimHi = 1.5708;
static constexpr double kDeadband = 0.10;
static constexpr double kMx = 0.225;
static constexpr double kMy = 0.36;

// ===================================================================
// module_velocity
// ===================================================================
TEST(ModuleVelocity, PureTranslationIsTheSameForEveryModule)
{
  const auto fl = module_velocity(0.3, -0.1, 0.0, kMx, kMy);
  const auto rr = module_velocity(0.3, -0.1, 0.0, -kMx, -kMy);
  EXPECT_DOUBLE_EQ(fl.vx, 0.3);
  EXPECT_DOUBLE_EQ(fl.vy, -0.1);
  EXPECT_DOUBLE_EQ(rr.vx, 0.3);
  EXPECT_DOUBLE_EQ(rr.vy, -0.1);
}

TEST(ModuleVelocity, PureRotationIsPerpendicularToTheLeverArm)
{
  // v = w x r  =>  vx = -wz*my,  vy = +wz*mx
  const auto m = module_velocity(0.0, 0.0, 0.5, kMx, kMy);
  EXPECT_DOUBLE_EQ(m.vx, -0.5 * kMy);
  EXPECT_DOUBLE_EQ(m.vy, 0.5 * kMx);
}

TEST(ModuleVelocity, RotationSplitsTheFourModulesIntoDifferentDirections)
{
  // La razon por la que el veto global es destructivo: con wz != 0 los cuatro
  // modulos NO piden el mismo angulo, asi que la probabilidad de que los
  // cuatro esten alineados a la vez es mucho menor que la de uno solo.
  const auto fl = module_velocity(0.1, 0.0, 0.5, kMx, kMy);
  const auto fr = module_velocity(0.1, 0.0, 0.5, kMx, -kMy);
  EXPECT_NE(std::atan2(fl.vy, fl.vx), std::atan2(fr.vy, fr.vx));
}

// ===================================================================
// resolve_steering
// ===================================================================
TEST(ResolveSteering, ForwardNeedsNoFlip)
{
  const auto s = resolve_steering(0.0, 0.0, kLimLo, kLimHi, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_DOUBLE_EQ(s.angle, 0.0);
  EXPECT_DOUBLE_EQ(s.wheel_dir, 1.0);
}

TEST(ResolveSteering, BackwardIsServedByFlippingTheMotor)
{
  // Marcha atras pura: el objetivo literal es +-pi, fuera de limites. La
  // solucion correcta es dejar la direccion a 0 e invertir la rueda; NO girar
  // el modulo 180 grados (que ademas es inalcanzable).
  const auto s = resolve_steering(-M_PI, 0.0, kLimLo, kLimHi, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_NEAR(s.angle, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0);
}

TEST(ResolveSteering, CrabAtTheExactLimitIsReachableWithoutFlip)
{
  const auto s = resolve_steering(kLimHi, 0.0, kLimLo, kLimHi, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_DOUBLE_EQ(s.angle, kLimHi);
  EXPECT_DOUBLE_EQ(s.wheel_dir, 1.0);
}

TEST(ResolveSteering, JustPastTheLimitJumpsToTheOppositeSide)
{
  // ESTA es la discontinuidad estructural de la plataforma y hay que dejarla
  // escrita: 1,57 rad se sirve con el modulo a +1,57, y 1,58 rad -- un cambio
  // de mandato de 0,01 rad -- se sirve con el modulo a -1,56. El servo tiene
  // que recorrer pi rad para un cambio infinitesimal del mandato.
  const auto a = resolve_steering(1.5700, 0.0, kLimLo, kLimHi, true);
  const auto b = resolve_steering(1.5800, 0.0, kLimLo, kLimHi, true);
  ASSERT_TRUE(a.reachable);
  ASSERT_TRUE(b.reachable);
  EXPECT_NEAR(a.angle, 1.5700, 1e-9);
  EXPECT_NEAR(b.angle, 1.5800 - M_PI, 1e-9);
  EXPECT_GT(std::fabs(a.angle - b.angle), 3.0);
  EXPECT_DOUBLE_EQ(a.wheel_dir, 1.0);
  EXPECT_DOUBLE_EQ(b.wheel_dir, -1.0);
}

TEST(ResolveSteering, UnreachableWhenNeitherRepresentationFits)
{
  // Limites estrechos: ni 1,0 ni 1,0-pi = -2,14 caben en [-0,5, 0,5].
  const auto s = resolve_steering(1.0, 0.0, -0.5, 0.5, true);
  EXPECT_FALSE(s.reachable);
}

TEST(ResolveSteering, WithoutFlipAnOutOfRangeTargetIsUnreachable)
{
  const auto s = resolve_steering(-M_PI, 0.0, kLimLo, kLimHi, false);
  EXPECT_FALSE(s.reachable);
}

// Con el circulo entero CABEN LAS DOS soluciones, y entonces hay eleccion. El
// contrato viejo era "nunca voltear" (coger siempre la directa); se cambia a
// proposito por "la que menos barrido cuesta", que es la optimizacion estandar
// de un swerve y solo es posible cuando el rango deja sitio para las dos.
TEST(ResolveSteering, WholeCircleFlipsWhenTheFlipIsNearer)
{
  // Directa a 2.5 rad del angulo actual; volteada a 0.64. Gana la volteada.
  const auto s = resolve_steering(2.5, 0.0, -M_PI, M_PI, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_NEAR(s.angle, 2.5 - M_PI, 1e-9);
  EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0);
}

TEST(ResolveSteering, WholeCircleKeepsDirectWhenDirectIsNearer)
{
  const auto s = resolve_steering(0.5, 0.0, -M_PI, M_PI, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_DOUBLE_EQ(s.angle, 0.5);
  EXPECT_DOUBLE_EQ(s.wheel_dir, 1.0);
}

// EL TEST QUE JUSTIFICA EL CAMBIO ENTERO. El operador vio en RViz (2026-08-08)
// que "el limite duro de +-90 confunde al controlador". Con esos limites, un
// modulo cangrejeando a +89 grados que recibe consigna de +91 no puede servirla
// directamente: tiene que voltear a -89, o sea barrer 178 grados con el empuje
// a cos(error) ~ 0 durante medio segundo, y las cuatro ruedas a la vez.
TEST(ResolveSteering, PureCrabDoesNotCostAHalfTurnAnyMore)
{
  const double actual = 1.553;      // ~89 grados: cangrejeo puro
  const double objetivo = 1.588;    // ~91 grados: un temblor de la consigna

  // Con los limites viejos de +-pi/2 la directa NO cabe y hay que voltear.
  const auto viejo = resolve_steering(objetivo, actual, -M_PI_2, M_PI_2, true);
  EXPECT_TRUE(viejo.reachable);
  EXPECT_GT(std::fabs(viejo.angle - actual), 3.0);   // barrido de ~180 grados

  // Con giro continuo la directa cabe y esta al lado: 2 grados de barrido.
  const auto nuevo = resolve_steering(objetivo, actual, -M_PI, M_PI, true);
  EXPECT_TRUE(nuevo.reachable);
  EXPECT_LT(std::fabs(nuevo.angle - actual), 0.05);
  EXPECT_DOUBLE_EQ(nuevo.wheel_dir, 1.0);
}

// EL EMPATE. En el cangrejeo puro las dos soluciones estan a la misma
// distancia del angulo actual. Sin margen, el desempate lo decide el redondeo
// y el modulo puede alternar entre ellas ciclo a ciclo, media vuelta cada vez.
// El contrato es: ante duda, NO voltear.
TEST(ResolveSteering, TiesDoNotFlipSoTheModuleCannotOscillate)
{
  for (int i = 0; i < 5; ++i) {
    const auto s = resolve_steering(M_PI_2, 0.0, -M_PI, M_PI, true);
    EXPECT_TRUE(s.reachable);
    EXPECT_DOUBLE_EQ(s.wheel_dir, 1.0) << "volteo en un empate: puede oscilar";
    EXPECT_DOUBLE_EQ(s.angle, M_PI_2);
  }
}

// Y una ganancia marginal tampoco justifica media vuelta.
TEST(ResolveSteering, MarginalGainDoesNotJustifyAFlip)
{
  // Objetivo 1.58: la directa cuesta 1.580 y la volteada 1.562, o sea que la
  // volteada gana por 0.018 -- por debajo del margen de 0.05. No compensa.
  // (Con 1.60 la ganancia sube a 0.058 y SI compensa: el margen discrimina.)
  const double actual = 0.0;
  const auto s = resolve_steering(1.58, actual, -M_PI, M_PI, true);
  EXPECT_DOUBLE_EQ(s.wheel_dir, 1.0);
}

// Guarda de regresion: con el rango estrecho no hay eleccion que hacer y el
// comportamiento tiene que ser exactamente el de antes.
TEST(ResolveSteering, NarrowLimitsStillHaveNoChoice)
{
  const auto s = resolve_steering(2.0, 0.0, -M_PI_2, M_PI_2, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_NEAR(s.angle, 2.0 - M_PI, 1e-9);
  EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0);
}

// ===================================================================
// wheel_alignment_scale
// ===================================================================
TEST(WheelAlignmentScale, AlignedModuleRunsAtFullSpeed)
{
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(0.0, kDeadband), 1.0);
}

TEST(WheelAlignmentScale, InsideTheDeadbandThereIsNoDerating)
{
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(0.09, kDeadband), 1.0);
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(-0.09, kDeadband), 1.0);
}

TEST(WheelAlignmentScale, OutsideTheDeadbandItIsTheCosineOfTheError)
{
  EXPECT_NEAR(wheel_alignment_scale(0.5, kDeadband), std::cos(0.5), 1e-12);
  EXPECT_NEAR(wheel_alignment_scale(1.0, kDeadband), std::cos(1.0), 1e-12);
}

TEST(WheelAlignmentScale, IsSymmetricInTheSignOfTheError)
{
  EXPECT_DOUBLE_EQ(
    wheel_alignment_scale(0.7, kDeadband),
    wheel_alignment_scale(-0.7, kDeadband));
}

TEST(WheelAlignmentScale, NeverNegativeBeyondAQuarterTurn)
{
  // A partir de pi/2 el modulo empujaria HACIA ATRAS. Se satura a 0, no se
  // deja pasar el coseno negativo.
  //
  // ERROR PROPIO, dicho en voz alta: la primera version pedia igualdad EXACTA
  // en pi/2 y fallaba en verde, porque M_PI_2 no es exactamente pi/2 en IEEE
  // 754 y cos(M_PI_2) vale 6,12e-17, no 0. Se corrigio la ARITMETICA DEL TEST,
  // no la implementacion: la propiedad que importa es "no negativo y
  // despreciable", no la igualdad binaria con el cero.
  EXPECT_GE(wheel_alignment_scale(M_PI_2, kDeadband), 0.0);
  EXPECT_NEAR(wheel_alignment_scale(M_PI_2, kDeadband), 0.0, 1e-15);
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(2.0, kDeadband), 0.0);
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(M_PI, kDeadband), 0.0);
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(-M_PI, kDeadband), 0.0);
}

TEST(WheelAlignmentScale, IsMonotonicallyDecreasingInTheError)
{
  double prev = wheel_alignment_scale(0.0, kDeadband);
  for (double e = 0.05; e <= M_PI; e += 0.05) {
    const double s = wheel_alignment_scale(e, kDeadband);
    EXPECT_LE(s, prev + 1e-12) << "error = " << e;
    prev = s;
  }
}

TEST(WheelAlignmentScale, ANonAlignedModuleStillContributesThrust)
{
  // El nucleo del arreglo. Con el controlador anterior este caso daba 0,0 y
  // ademas paraba las otras tres ruedas.
  EXPECT_GT(wheel_alignment_scale(0.5, kDeadband), 0.8);
  EXPECT_GT(wheel_alignment_scale(1.0, kDeadband), 0.5);
}

TEST(WheelAlignmentScale, TheDeadbandEdgeItselfIsStillFullSpeed)
{
  // El borde EXACTO pertenece a la banda muerta. Sin este caso, cambiar
  // `e <= db` por `e < db` no lo mata ningun test (mutacion ejecutada).
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(kDeadband, kDeadband), 1.0);
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(-kDeadband, kDeadband), 1.0);
  // Y justo al otro lado ya se deratea.
  EXPECT_LT(wheel_alignment_scale(kDeadband + 1e-6, kDeadband), 1.0);
}

TEST(WheelAlignmentScale, ANegativeDeadbandMeansNoDeadbandAtAll)
{
  EXPECT_NEAR(wheel_alignment_scale(0.3, -1.0), std::cos(0.3), 1e-12);
}

TEST(WheelAlignmentScale, NonFiniteErrorStopsTheWheel)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(wheel_alignment_scale(nan, kDeadband), 0.0);
  EXPECT_DOUBLE_EQ(
    wheel_alignment_scale(std::numeric_limits<double>::infinity(), kDeadband),
    0.0);
}

// ===================================================================
// wheel_alignment_scales  --  LA REGRESION DE ESTA TAREA
// ===================================================================
TEST(WheelAlignmentScales, OneMisalignedModuleDoesNotBrakeTheOtherThree)
{
  // Medido: en los episodios de atasco hay 1,04 modulos fuera de tolerancia de
  // media, y el controlador paraba los cuatro. Sobre plano, reproduciendo el
  // /cmd_vel real de la mision, eso dejaba las ruedas a cero el 72-91 % del
  // tiempo.
  const std::vector<double> errors{0.0, 0.0, 0.0, 1.0};
  const auto s = wheel_alignment_scales(errors, kDeadband);
  ASSERT_EQ(s.size(), 4u);
  EXPECT_DOUBLE_EQ(s[0], 1.0);
  EXPECT_DOUBLE_EQ(s[1], 1.0);
  EXPECT_DOUBLE_EQ(s[2], 1.0);
  EXPECT_NEAR(s[3], std::cos(1.0), 1e-12);
}

TEST(WheelAlignmentScales, EachModuleGetsItsOwnFactor)
{
  const std::vector<double> errors{0.0, 0.3, 0.9, M_PI};
  const auto s = wheel_alignment_scales(errors, kDeadband);
  ASSERT_EQ(s.size(), 4u);
  EXPECT_DOUBLE_EQ(s[0], 1.0);
  EXPECT_NEAR(s[1], std::cos(0.3), 1e-12);
  EXPECT_NEAR(s[2], std::cos(0.9), 1e-12);
  EXPECT_DOUBLE_EQ(s[3], 0.0);
}

TEST(WheelAlignmentScales, AnEmptyVectorGivesAnEmptyResult)
{
  EXPECT_TRUE(wheel_alignment_scales({}, kDeadband).empty());
}

TEST(WheelAlignmentScales, AllAlignedGivesFullSpeedEverywhere)
{
  const auto s = wheel_alignment_scales({0.0, 0.01, -0.02, 0.05}, kDeadband);
  // Sin este ASSERT el bucle recorre un vector vacio y el test pasa en vacio:
  // el esqueleto de la fase roja, que devuelve {}, lo satisfacia.
  ASSERT_EQ(s.size(), 4u);
  for (const double f : s) {
    EXPECT_DOUBLE_EQ(f, 1.0);
  }
}

// ===================================================================
// wheel_velocity_for_odometry
// ===================================================================
TEST(WheelVelocityForOdometry, ClosedLoopAlwaysReportsTheMeasuredVelocity)
{
  // En lazo cerrado la odometria integra en el angulo MEDIDO, asi que la
  // velocidad medida es coherente con el pase lo que pase con la alineacion.
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, 0.0, kDeadband, false), 2.5);
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, 0.5, kDeadband, false), 2.5);
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, M_PI, kDeadband, false), 2.5);
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(-2.5, 1.2, kDeadband, false), -2.5);
}

TEST(WheelVelocityForOdometry, OpenLoopDiscountsAMisalignedModule)
{
  // En lazo abierto el angulo con el que se integra sale del ultimo mandato,
  // no del encoder: mientras el modulo no haya llegado, la pareja
  // (velocidad, angulo) es incoherente y la rueda no debe contar.
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, 0.5, kDeadband, true), 0.0);
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, -0.5, kDeadband, true), 0.0);
}

TEST(WheelVelocityForOdometry, OpenLoopInsideTheDeadbandKeepsTheVelocity)
{
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, 0.09, kDeadband, true), 2.5);
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, 0.0, kDeadband, true), 2.5);
}

TEST(WheelVelocityForOdometry, OpenLoopBoundaryIsStrictLikeTheOriginal)
{
  // El bloque heredado usaba `> umbral`, o sea que el borde EXACTO conservaba
  // la velocidad. Se respeta: este cambio es sobre CUANDO se aplica el
  // descuento, no sobre su borde.
  EXPECT_DOUBLE_EQ(wheel_velocity_for_odometry(2.5, kDeadband, kDeadband, true), 2.5);
  EXPECT_DOUBLE_EQ(
    wheel_velocity_for_odometry(2.5, kDeadband + 1e-6, kDeadband, true), 0.0);
}

TEST(WheelVelocityForOdometry, TheTwoLoopModesDisagreeExactlyWhereItMatters)
{
  // La regresion de esta media tarea: con el modulo desalineado, lazo cerrado
  // informa y lazo abierto descuenta. Si alguien vuelve a igualarlos, este
  // test cae.
  const double abierto = wheel_velocity_for_odometry(3.0, 0.8, kDeadband, true);
  const double cerrado = wheel_velocity_for_odometry(3.0, 0.8, kDeadband, false);
  EXPECT_DOUBLE_EQ(abierto, 0.0);
  EXPECT_DOUBLE_EQ(cerrado, 3.0);
  EXPECT_NE(abierto, cerrado);
}

// ===================================================================
// Casos canonicos de la Tarea I: marcha atras y giro en el sitio
// ===================================================================
TEST(CanonicalManoeuvres, BackwardKeepsEveryModuleStraightAndReversesTheMotor)
{
  // vx = -0,15, vy = 0, wz = 0 -- la conducta BackUp de Nav2.
  const std::vector<double> mx{kMx, kMx, -kMx, -kMx};
  const std::vector<double> my{kMy, -kMy, kMy, -kMy};
  for (size_t i = 0; i < 4; ++i) {
    const auto v = module_velocity(-0.15, 0.0, 0.0, mx[i], my[i]);
    const double target = std::atan2(v.vy, v.vx + 1e-9);
    const auto s = resolve_steering(target, 0.0, kLimLo, kLimHi, true);
    ASSERT_TRUE(s.reachable) << "modulo " << i;
    EXPECT_NEAR(std::fabs(s.angle), 0.0, 1e-6) << "modulo " << i;
    EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0) << "modulo " << i;
  }
}

TEST(CanonicalManoeuvres, SpinInPlacePutsTheModulesOnTheTangentAndIsReachable)
{
  const std::vector<double> mx{kMx, kMx, -kMx, -kMx};
  const std::vector<double> my{kMy, -kMy, kMy, -kMy};
  std::vector<double> angles;
  for (size_t i = 0; i < 4; ++i) {
    const auto v = module_velocity(0.0, 0.0, 0.4, mx[i], my[i]);
    const double target = std::atan2(v.vy, v.vx + 1e-9);
    const auto s = resolve_steering(target, 0.0, kLimLo, kLimHi, true);
    ASSERT_TRUE(s.reachable) << "modulo " << i;
    angles.push_back(s.angle);
    // La tangente al circulo de giro: perpendicular al brazo (mx, my).
    EXPECT_NEAR(
      std::fabs(std::atan2(v.vy, v.vx) - std::atan2(mx[i], -my[i])), 0.0, 1e-9)
      << "modulo " << i;
  }
  // Los cuatro angulos NO son iguales; ese es el motivo de que el giro en el
  // sitio fuera el peor caso del veto global.
  EXPECT_NE(angles[0], angles[1]);
}

// ===================================================================
// limita_giro_de_direccion
// ===================================================================
//
// EL HUECO QUE CIERRA (medido 2026-08-07/08). El suavizador de Nav2 limita vx
// y vy por separado, asi que el giro de la direccion queda sin acotar justo
// donde mas importa: a 0.05 m/s un cambio de vy de 0.04 gira la direccion 38.7
// grados, y el modulo solo cubre ~17 por ciclo. Nunca alcanza, el empuje se
// queda en cos(error), el rover no acelera, y se le vuelve a pedir un giro
// enorme: el bucle se realimenta y el rover gatea a 0.025 m/s con las ruedas
// moviendose.

using ffw_swerve_drive_controller::limita_giro_de_direccion;

TEST(LimitaGiroDireccion, DesactivadoDejaPasarTodo)
{
  const auto s = limita_giro_de_direccion(0.0, 0.5, 0.5, 0.0, 0.0, 0.05);
  EXPECT_DOUBLE_EQ(s.vx, 0.0);
  EXPECT_DOUBLE_EQ(s.vy, 0.5);
}

TEST(LimitaGiroDireccion, UnGiroPequenoPasaIntacto)
{
  // 0.05 rad pedidos, tope 2.0*0.05 = 0.10 rad.
  const double dir = 0.05;
  const auto s = limita_giro_de_direccion(
    0.4 * std::cos(dir), 0.4 * std::sin(dir), 0.4, 0.0, 2.0, 0.05);
  EXPECT_NEAR(std::atan2(s.vy, s.vx), dir, 1e-9);
}

TEST(LimitaGiroDireccion, UnGiroGrandeSeRecortaAlTope)
{
  // 90 grados pedidos de golpe; tope 0.10 rad.
  const auto s = limita_giro_de_direccion(0.0, 0.4, 0.4, 0.0, 2.0, 0.05);
  EXPECT_NEAR(std::atan2(s.vy, s.vx), 0.10, 1e-9);
}

TEST(LimitaGiroDireccion, RecortaEnLOS_DOS_sentidos)
{
  const auto a = limita_giro_de_direccion(0.0, 0.4, 0.4, 0.0, 2.0, 0.05);
  const auto b = limita_giro_de_direccion(0.0, -0.4, 0.4, 0.0, 2.0, 0.05);
  EXPECT_NEAR(std::atan2(a.vy, a.vx), 0.10, 1e-9);
  EXPECT_NEAR(std::atan2(b.vy, b.vx), -0.10, 1e-9);
}

// EL CONTRATO QUE IMPORTA: el limitador decide HACIA DONDE, nunca CUANTO. Si
// tocara la magnitud estaria frenando al rover por su cuenta, y eso es trabajo
// del suavizador y de los criticos, no suyo.
TEST(LimitaGiroDireccion, ConservaLaMagnitudPedida)
{
  for (double n : {0.05, 0.2, 0.65}) {
    const auto s = limita_giro_de_direccion(0.0, n, n, 0.0, 2.0, 0.05);
    EXPECT_NEAR(std::hypot(s.vx, s.vy), n, 1e-9);
  }
}

TEST(LimitaGiroDireccion, ArrancarDesdeParadoNoSeLimita)
{
  // Sin direccion previa no hay giro que respetar, y el rover no derrapa.
  const auto s = limita_giro_de_direccion(0.0, 0.4, 0.0, 0.0, 2.0, 0.05);
  EXPECT_DOUBLE_EQ(s.vx, 0.0);
  EXPECT_DOUBLE_EQ(s.vy, 0.4);
}

TEST(LimitaGiroDireccion, PararseNoSeLimita)
{
  const auto s = limita_giro_de_direccion(0.0, 0.0, 0.4, 0.0, 2.0, 0.05);
  EXPECT_DOUBLE_EQ(s.vx, 0.0);
  EXPECT_DOUBLE_EQ(s.vy, 0.0);
}

// LA TRAMPA DE GATEO, reproducida. A 0.05 m/s el suavizador permite un giro de
// 38.7 grados en un ciclo; el modulo da 17. Con el limitador a 2 rad/s el giro
// pedido baja a 5.7 grados, o sea holgadamente por debajo de lo que la junta
// puede seguir.
TEST(LimitaGiroDireccion, ABajaVelocidadElGiroCabeEnLoQueElModuloPuedeSeguir)
{
  const double v = 0.05, dt = 0.05;
  const double grados_junta = 6.0 * dt * 180.0 / M_PI;      // ~17 grados
  // Sin limitar: vy salta 0.04 y la direccion gira 38.7 grados.
  const double sin_limitar =
    std::fabs(std::atan2(0.04, v)) * 180.0 / M_PI;
  EXPECT_GT(sin_limitar, grados_junta);                     // pide de mas

  const auto s = limita_giro_de_direccion(v, 0.04, v, 0.0, 2.0, dt);
  const double limitado = std::fabs(std::atan2(s.vy, s.vx)) * 180.0 / M_PI;
  EXPECT_LT(limitado, grados_junta);                        // ya cabe
}

TEST(LimitaGiroDireccion, NaNsNoSeConvierteEnBasura)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto s = limita_giro_de_direccion(nan, 0.4, 0.4, 0.0, 2.0, 0.05);
  EXPECT_TRUE(std::isnan(s.vx));      // se devuelve tal cual, no se inventa
}

// ===================================================================
// resolve_steering con junta CONTINUA (mandato desenvuelto)
// ===================================================================
//
// El primer intento de giro continuo (2026-08-08) fallo por devolver el angulo
// NORMALIZADO: el controlador de posicion lo toma literal, asi que un candidato
// al otro lado de +-pi costaba la vuelta larga. Estos tests fijan que el
// mandato salga DESENVUELTO -- siempre a menos de pi/2 del angulo actual.

TEST(ResolveSteeringContinua, ElMandatoNuncaQuedaLejosDelAnguloActual)
{
  // El caso que hundio dos misiones: junta en +3.0, objetivo en 0.1.
  const auto s = resolve_steering(0.1, 3.0, -M_PI, M_PI, true);
  ASSERT_TRUE(s.reachable);
  EXPECT_LT(std::fabs(s.angle - 3.0), M_PI_2)
    << "barrido de " << std::fabs(s.angle - 3.0) << " rad: la vuelta larga";
}

TEST(ResolveSteeringContinua, ElMandatoPuedeSalIrsE_de_menos_pi_a_pi)
{
  // Y por eso la junta tiene que ser continua: el valor correcto esta FUERA
  // del intervalo, y acotarlo obligaria a la vuelta larga otra vez.
  const auto s = resolve_steering(0.1, 3.0, -M_PI, M_PI, true);
  EXPECT_GT(s.angle, M_PI) << "se quedo dentro de [-pi, pi]: sigue envuelto";
  EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0);
}

TEST(ResolveSteeringContinua, SirveLaMismaDireccionQueLaVersionAcotada)
{
  // La direccion FISICA servida tiene que ser la misma; lo que cambia es por
  // donde llega el modulo. Se comprueba con el eje de la rueda, que es el
  // angulo modulo pi con el signo del motor.
  for (double objetivo : {0.1, 1.4, -2.2, 3.0}) {
    const auto s = resolve_steering(objetivo, 3.0, -M_PI, M_PI, true);
    const double servido = normalize_para_test(
      s.angle + (s.wheel_dir < 0 ? M_PI : 0.0));
    EXPECT_NEAR(std::fabs(normalize_para_test(servido - objetivo)), 0.0, 1e-9)
      << "objetivo " << objetivo;
  }
}

TEST(ResolveSteeringContinua, NoOscilaEnElCangrejeoPuro)
{
  // Empate exacto: sin histeresis el modulo alternaria media vuelta por ciclo.
  double actual = M_PI_2;
  for (int i = 0; i < 5; ++i) {
    const auto s = resolve_steering(M_PI_2, actual, -M_PI, M_PI, true);
    EXPECT_LT(std::fabs(s.angle - actual), 0.01);
    actual = s.angle;
  }
}

TEST(ResolveSteeringContinua, ElRangoAcotadoSigueComportandoseIgual)
{
  // Guarda de regresion: con +-pi/2 no entra por la rama continua.
  const auto s = resolve_steering(2.0, 0.0, -M_PI_2, M_PI_2, true);
  EXPECT_TRUE(s.reachable);
  EXPECT_NEAR(s.angle, 2.0 - M_PI, 1e-9);
  EXPECT_DOUBLE_EQ(s.wheel_dir, -1.0);
}

// ── Objetivo de un modulo: sin velocidad no hay direccion que perseguir ──────
// Enric (2026-11-17, v3 en Chrono): "ha llegado, pero no para de mover las ruedas".
// Cerca de la meta MPPI alterna ordenes nulas y diminutas; con atan2 de una
// velocidad de modulo casi nula cada rueda saltaba de 0 grados (orden nula) a
// donde cayera la orden diminuta (hasta 70 grados) y vuelta, a 4,7 rad/s.

using ffw_swerve_drive_controller::ObjetivoModulo;
using ffw_swerve_drive_controller::objetivo_modulo;
using ffw_swerve_drive_controller::kVelocidadSinDireccion;

TEST(ObjetivoModulo, SinVelocidadMantieneElAnguloActual)
{
  const ObjetivoModulo o = objetivo_modulo(ModuleVelocity{0.0, 0.0}, 1.2);
  EXPECT_DOUBLE_EQ(o.angulo_robot, 1.2);
  EXPECT_DOUBLE_EQ(o.velocidad, 0.0);
}

TEST(ObjetivoModulo, PorDebajoDelUmbralMantieneElAnguloYProyectaLaOrden)
{
  const ObjetivoModulo o = objetivo_modulo(ModuleVelocity{0.01, 0.0}, 0.3);
  EXPECT_DOUBLE_EQ(o.angulo_robot, 0.3);
  EXPECT_NEAR(o.velocidad, 0.01 * std::cos(0.3), 1e-12);
}

TEST(ObjetivoModulo, UnaOrdenDiminutaHaciaAtrasNoGiraElModulo)
{
  const ObjetivoModulo o = objetivo_modulo(ModuleVelocity{-0.015, 0.0}, 0.0);
  EXPECT_DOUBLE_EQ(o.angulo_robot, 0.0);
  EXPECT_NEAR(o.velocidad, -0.015, 1e-12);
}

TEST(ObjetivoModulo, OrdenesNulasYDiminutasAlternadasNoMuevenLaDireccion)
{
  const double actual = -0.4;
  for (const ModuleVelocity v : {ModuleVelocity{0.0, 0.0}, ModuleVelocity{0.004, 0.012},
      ModuleVelocity{0.0, 0.0}, ModuleVelocity{-0.011, 0.009}})
  {
    EXPECT_DOUBLE_EQ(objetivo_modulo(v, actual).angulo_robot, actual);
  }
}

TEST(ObjetivoModulo, PorEncimaDelUmbralApuntaALaVelocidad)
{
  const ObjetivoModulo o = objetivo_modulo(ModuleVelocity{0.0, 0.5}, 0.0);
  EXPECT_NEAR(o.angulo_robot, M_PI / 2.0, 1e-9);
  EXPECT_NEAR(o.velocidad, 0.5, 1e-12);
  const double justo = kVelocidadSinDireccion * 1.01;
  EXPECT_NEAR(objetivo_modulo(ModuleVelocity{0.0, -justo}, 0.0).angulo_robot, -M_PI / 2.0, 1e-9);
}

TEST(ObjetivoModulo, UnAnguloActualNoFinitoNuncaSaleComoConsigna)
{
  // Revision final: con el angulo LEIDO como objetivo, un encoder que da NaN
  // (arranque, fallo de lectura) mandaria NaN al motor de direccion.
  for (const double malo : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity()})
  {
    const ObjetivoModulo quieto = objetivo_modulo(ModuleVelocity{0.0, 0.0}, malo);
    EXPECT_DOUBLE_EQ(quieto.angulo_robot, 0.0);
    EXPECT_DOUBLE_EQ(quieto.velocidad, 0.0);
    EXPECT_TRUE(std::isfinite(objetivo_modulo(ModuleVelocity{0.01, 0.0}, malo).velocidad));
  }
}
