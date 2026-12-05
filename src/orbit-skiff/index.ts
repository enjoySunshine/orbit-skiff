/*
 * Planck.js
 *
 * Copyright (c) Erin Catto, Ali Shakiba
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import { World } from "../dynamics/World";
import { Body } from "../dynamics/Body";
import { BoxShape } from "../collision/shape/BoxShape";
import { Vec2, Vec2Value } from "../common/Vec2";

/**
 * Marker stored on the serialized work order so a ticket validator can tell an
 * orbit-skiff work order (barges pulled toward the yard center) from any other
 * serialized world.
 */
export const ORBIT_SKIFF_TICKET = "orbit-skiff: centripetal-pull";

/** Half width and half height of every barge, in meters. */
export const BARGE_HALF_WIDTH = 0.2;
export const BARGE_HALF_HEIGHT = 0.2;

/** Density of the light barge and of the idle barge (kg/m^2). */
export const LIGHT_DENSITY = 1.0;
/** Density of the heavy barge (kg/m^2). */
export const HEAVY_DENSITY = 4.0;

/**
 * Mass of the light barge. The box area carries a rounding error
 * (0.16000000000000003), so the mass is pinned to the literal value; the heavy
 * barge keeps its computed mass of 0.6400000000000001.
 */
export const LIGHT_MASS = 0.16;

/** Friction of every barge fixture. */
export const BARGE_FRICTION = 0.0;

/** Light barge starts at (2, 0) moving upward. */
export const LIGHT_POSITION: Vec2Value = { x: 2.0, y: 0.0 };
export const LIGHT_VELOCITY: Vec2Value = { x: 0.0, y: 1.5 };

/** Heavy barge starts at (-2, 0) moving downward, the exact mirror of the light one. */
export const HEAVY_POSITION: Vec2Value = { x: -2.0, y: 0.0 };
export const HEAVY_VELOCITY: Vec2Value = { x: 0.0, y: -1.5 };

/** The idle barge sits at (5, 0) with no velocity and never receives a pull. */
export const IDLE_POSITION: Vec2Value = { x: 5.0, y: 0.0 };
export const IDLE_VELOCITY: Vec2Value = { x: 0.0, y: 0.0 };

/** 60 beats per second. */
export const HZ_60 = 60;
/** 30 beats per second. */
export const HZ_30 = 30;

export type BargeName = "light" | "heavy" | "idle";

export interface OrbitSkiffWorld extends World {
  /** The light barge. */
  lightBarge: Body;
  /** The heavy barge. */
  heavyBarge: Body;
  /** The barge that stays parked and must never be pulled. */
  idleBarge: Body;
}

/**
 * Creates the three-barge yard: a light and a heavy barge on opposite sides of
 * the yard center, plus an idle barge parked away from the center.
 *
 * Gravity is zero and the barges never touch, so the only acceleration comes
 * from the per-beat pull applied in {@link stepOrbitSkiff}.
 */
export function createOrbitSkiffWorld(): OrbitSkiffWorld {
  const world = new World({
    gravity: new Vec2(0.0, 0.0),
    allowSleep: false,
  }) as OrbitSkiffWorld;

  const shape = new BoxShape(BARGE_HALF_WIDTH, BARGE_HALF_HEIGHT);

  const lightBarge = world.createBody({
    type: "dynamic",
    position: new Vec2(LIGHT_POSITION.x, LIGHT_POSITION.y),
    linearVelocity: new Vec2(LIGHT_VELOCITY.x, LIGHT_VELOCITY.y),
    allowSleep: false,
  });
  lightBarge.createFixture({
    shape,
    density: LIGHT_DENSITY,
    friction: BARGE_FRICTION,
  });
  // Pin the mass to the literal 0.16 value (see LIGHT_MASS).
  lightBarge.setMassData({
    mass: LIGHT_MASS,
    center: new Vec2(0.0, 0.0),
    I: lightBarge.getInertia(),
  });

  const heavyBarge = world.createBody({
    type: "dynamic",
    position: new Vec2(HEAVY_POSITION.x, HEAVY_POSITION.y),
    linearVelocity: new Vec2(HEAVY_VELOCITY.x, HEAVY_VELOCITY.y),
    allowSleep: false,
  });
  heavyBarge.createFixture({
    shape: new BoxShape(BARGE_HALF_WIDTH, BARGE_HALF_HEIGHT),
    density: HEAVY_DENSITY,
    friction: BARGE_FRICTION,
  });

  const idleBarge = world.createBody({
    type: "dynamic",
    position: new Vec2(IDLE_POSITION.x, IDLE_POSITION.y),
    linearVelocity: new Vec2(IDLE_VELOCITY.x, IDLE_VELOCITY.y),
    allowSleep: false,
  });
  idleBarge.createFixture({
    shape: new BoxShape(BARGE_HALF_WIDTH, BARGE_HALF_HEIGHT),
    density: LIGHT_DENSITY,
    friction: BARGE_FRICTION,
  });
  // Same pinned 0.16 mass as the light barge (the computed value carries an
  // area rounding error); it never moves because a resting barge gets no pull.
  idleBarge.setMassData({
    mass: LIGHT_MASS,
    center: new Vec2(0.0, 0.0),
    I: idleBarge.getInertia(),
  });

  world.lightBarge = lightBarge;
  world.heavyBarge = heavyBarge;
  world.idleBarge = idleBarge;

  return world;
}

/**
 * Pull magnitude toward the yard center for one barge at the start of a beat:
 * mass * speed^2 / distance-to-center. A barge at rest gets no pull, and a
 * barge at the center would have no direction to pull toward, so it gets none
 * either.
 */
export function centripetalPullMagnitude(body: Body): number {
  const p = body.getPosition();
  const v = body.getLinearVelocity();
  const distance = Math.hypot(p.x, p.y);
  const speedSquared = v.x * v.x + v.y * v.y;
  if (distance === 0.0 || speedSquared === 0.0) {
    return 0.0;
  }
  return (body.getMass() * speedSquared) / distance;
}

/**
 * Applies the toward-the-center pull to a single barge at its center of mass.
 * The force is mass * speed^2 / r along the unit vector pointing from the
 * barge center back to the origin. Barges at rest (including the parked one)
 * are left untouched.
 */
export function applyCentripetalPull(body: Body): void {
  const p = body.getPosition();
  const distance = Math.hypot(p.x, p.y);
  const v = body.getLinearVelocity();
  const speedSquared = v.x * v.x + v.y * v.y;
  if (distance === 0.0 || speedSquared === 0.0) {
    return;
  }
  const magnitude = (body.getMass() * speedSquared) / distance;
  const force = new Vec2((-magnitude * p.x) / distance, (-magnitude * p.y) / distance);
  body.applyForceToCenter(force);
}

/**
 * Runs one beat: the pull is computed from the mass, position and velocity at
 * the start of the beat, applied at each barge center, and then the world is
 * advanced by 1/hertz seconds. World forces are cleared automatically after
 * the step, so each beat starts with a fresh pull.
 */
export function stepOrbitSkiff(world: OrbitSkiffWorld, hertz: number): void {
  applyCentripetalPull(world.lightBarge);
  applyCentripetalPull(world.heavyBarge);
  applyCentripetalPull(world.idleBarge);
  world.step(1.0 / hertz);
}

/** Runs the given number of beats at the given beat rate. */
export function runOrbitSkiff(world: OrbitSkiffWorld, hertz: number, beats: number): void {
  for (let i = 0; i < beats; i++) {
    stepOrbitSkiff(world, hertz);
  }
}
