import { describe, it, expect } from "vitest";
import Ajv from "ajv";

import {
  ORBIT_SKIFF_TICKET,
  HZ_60,
  HZ_30,
  LIGHT_MASS,
  HEAVY_DENSITY,
  createOrbitSkiffWorld,
  stepOrbitSkiff,
  runOrbitSkiff,
  centripetalPullMagnitude,
  type OrbitSkiffWorld,
} from "../index";
import { Serializer } from "../../serializer";
import schema from "../../serializer/schema.json";
import type { Body } from "../../dynamics/Body";

// Checkpoints taken from the work-order brief.
const BEAT_1_60 = {
  x: 1.9996875,
  y: 0.025,
  vx: -0.01875,
  vy: 1.5,
};

const BEAT_30_60 = {
  x: 1.85600776405475,
  y: 0.7324825311406933,
  vx: -0.5518607236972199,
  vy: 1.398578018121132,
};

const BEAT_60_60 = {
  x: 1.451714063991528,
  y: 1.362059299424578,
  vx: -1.031036053764453,
  vy: 1.099161187803592,
};

const BEAT_1_30 = {
  x: 1.99875,
  y: 0.05,
  vx: -0.0375,
  vy: 1.5,
};

const BEAT_30_30 = {
  x: 1.440030908992675,
  y: 1.360897465032873,
  vx: -1.039462255220635,
  vy: 1.100947515759851,
};

const EPS = 1e-12;

type State = { x: number; y: number; vx: number; vy: number };

function expectState(world: OrbitSkiffWorld, expected: State): void {
  const p = world.lightBarge.getPosition();
  const v = world.lightBarge.getLinearVelocity();
  expect(p.x).closeTo(expected.x, EPS);
  expect(p.y).closeTo(expected.y, EPS);
  expect(v.x).closeTo(expected.vx, EPS);
  expect(v.y).closeTo(expected.vy, EPS);
}

function expectHeavyMirrorsLight(world: OrbitSkiffWorld): void {
  const lp = world.lightBarge.getPosition();
  const lv = world.lightBarge.getLinearVelocity();
  const hp = world.heavyBarge.getPosition();
  const hv = world.heavyBarge.getLinearVelocity();
  expect(hp.x).closeTo(-lp.x, EPS);
  expect(hp.y).closeTo(-lp.y, EPS);
  expect(hv.x).closeTo(-lv.x, EPS);
  expect(hv.y).closeTo(-lv.y, EPS);
}

function expectIdleParked(world: OrbitSkiffWorld): void {
  const p = world.idleBarge.getPosition();
  const v = world.idleBarge.getLinearVelocity();
  expect(p.x).equal(5.0);
  expect(p.y).equal(0.0);
  expect(v.x).equal(0.0);
  expect(v.y).equal(0.0);
}

function bodyList(world: OrbitSkiffWorld): Body[] {
  const bodies: Body[] = [];
  for (let b = world.getBodyList(); b; b = b.getNext()) {
    bodies.push(b);
  }
  return bodies;
}

function reattachBarges(world: OrbitSkiffWorld): OrbitSkiffWorld {
  const bodies = bodyList(world);
  // The world prepends bodies while reading a work order back, so the list
  // order is not the creation order; recognize each barge by its signature.
  for (const body of bodies) {
    const p = body.getPosition();
    const density = body.getFixtureList()!.getDensity();
    if (density === HEAVY_DENSITY) {
      world.heavyBarge = body;
    } else if (Math.abs(p.x - 5) < 1e-9 && Math.abs(p.y) < 1e-9) {
      world.idleBarge = body;
    } else {
      world.lightBarge = body;
    }
  }
  return world;
}

describe("orbit-skiff barges", function (): void {
  it("builds the three barges with the given masses and no friction", function (): void {
    const world = createOrbitSkiffWorld();

    expect(world.lightBarge.getMass()).equal(LIGHT_MASS);
    expect(world.heavyBarge.getMass()).equal(0.6400000000000001);
    expect(world.idleBarge.getMass()).equal(LIGHT_MASS);

    expect(world.lightBarge.getFixtureList()!.getDensity()).equal(1);
    expect(world.heavyBarge.getFixtureList()!.getDensity()).equal(HEAVY_DENSITY);
    expect(world.idleBarge.getFixtureList()!.getDensity()).equal(1);

    for (const body of [world.lightBarge, world.heavyBarge, world.idleBarge]) {
      expect(body.getFixtureList()!.getFriction()).equal(0);
      expect(body.getUserData()).equal(null);
      expect(body.getFixtureList()!.getUserData()).equal(null);
    }

    const lp = world.lightBarge.getPosition();
    const lv = world.lightBarge.getLinearVelocity();
    expect(lp.x).equal(2);
    expect(lp.y).equal(0);
    expect(lv.x).equal(0);
    expect(lv.y).equal(1.5);

    const hp = world.heavyBarge.getPosition();
    const hv = world.heavyBarge.getLinearVelocity();
    expect(hp.x).equal(-2);
    expect(hp.y).equal(0);
    expect(hv.x).equal(0);
    expect(hv.y).equal(-1.5);
  });

  it("does not pull a resting barge", function (): void {
    const world = createOrbitSkiffWorld();
    expect(centripetalPullMagnitude(world.idleBarge)).equal(0);
  });

  it("runs the 60-beats-per-second record", function (): void {
    const world = createOrbitSkiffWorld();

    stepOrbitSkiff(world, HZ_60);
    expectState(world, BEAT_1_60);
    expectHeavyMirrorsLight(world);
    expectIdleParked(world);

    runOrbitSkiff(world, HZ_60, 29);
    expectState(world, BEAT_30_60);
    expectHeavyMirrorsLight(world);
    expectIdleParked(world);

    runOrbitSkiff(world, HZ_60, 30);
    expectState(world, BEAT_60_60);
    expectHeavyMirrorsLight(world);
    expectIdleParked(world);
  });

  it("runs the 30-beats-per-second record with the same force rule", function (): void {
    const world = createOrbitSkiffWorld();

    stepOrbitSkiff(world, HZ_30);
    expectState(world, BEAT_1_30);
    expectHeavyMirrorsLight(world);
    expectIdleParked(world);

    runOrbitSkiff(world, HZ_30, 29);
    expectState(world, BEAT_30_30);
    expectHeavyMirrorsLight(world);
    expectIdleParked(world);
  });

  it("writes a valid work order marked with the yard-center pull", function (): void {
    const world = createOrbitSkiffWorld();
    runOrbitSkiff(world, HZ_30, 30);
    world.ticket = ORBIT_SKIFF_TICKET;

    const json = Serializer.toJson(world);
    const ajv = new Ajv();
    const validate = ajv.compile(schema);
    const valid = validate(json);
    expect(valid, JSON.stringify(validate.errors)).equal(true);

    // The marker is what a work-order validator recognizes.
    expect(json[0]).to.have.property("ticket", ORBIT_SKIFF_TICKET);

    // No remarks are written onto any barge.
    const bodyEntries = json.filter((entry: any) => Array.isArray(entry.fixtures));
    for (const entry of bodyEntries) {
      expect(entry).to.not.have.property("userData");
    }
  });

  it("round-trips the work order and continues to beat 60", function (): void {
    const world = createOrbitSkiffWorld();
    runOrbitSkiff(world, HZ_60, 30);
    world.ticket = ORBIT_SKIFF_TICKET;

    const json = Serializer.toJson(world);
    const text = JSON.stringify(json);
    const restored = reattachBarges(Serializer.fromJson(JSON.parse(text)) as OrbitSkiffWorld);

    expect(restored.ticket).equal(ORBIT_SKIFF_TICKET);

    expect(restored.lightBarge.getMass()).equal(LIGHT_MASS);
    expect(restored.heavyBarge.getMass()).equal(0.6400000000000001);
    expect(restored.idleBarge.getMass()).equal(LIGHT_MASS);
    expect(restored.lightBarge.getUserData()).equal(null);
    expect(restored.lightBarge.getFixtureList()!.getUserData()).equal(null);

    runOrbitSkiff(restored, HZ_60, 30);

    expectState(restored, BEAT_60_60);
    expectHeavyMirrorsLight(restored);
    expectIdleParked(restored);
  });

  it("serializes again to the same work order after being read back", function (): void {
    const world = createOrbitSkiffWorld();
    runOrbitSkiff(world, HZ_60, 30);
    world.ticket = ORBIT_SKIFF_TICKET;

    const json1 = Serializer.toJson(world);
    const restored = Serializer.fromJson(json1);
    const json2 = Serializer.toJson(restored);

    expect(json2).to.deep.equal(json1);
  });

  it("keeps a remark attached through the work order when one is set", function (): void {
    const world = createOrbitSkiffWorld();
    world.lightBarge.setUserData({ note: "inspected" });
    world.lightBarge.getFixtureList()!.setUserData({ tag: "hold" });

    const restored = reattachBarges(Serializer.fromJson(Serializer.toJson(world)) as OrbitSkiffWorld);
    expect(restored.lightBarge.getUserData()).to.deep.equal({ note: "inspected" });
    expect(restored.lightBarge.getFixtureList()!.getUserData()).to.deep.equal({ tag: "hold" });

    // Barges without remarks still carry no remark field.
    const json = Serializer.toJson(restored);
    const bodyEntries = json
      .filter((entry: any) => Array.isArray(entry.fixtures))
      .sort((a: any, b: any) => a.mass - b.mass || a.position.x - b.position.x);
    expect(bodyEntries[0]).to.have.property("userData");
    expect(bodyEntries[1]).to.not.have.property("userData");
    expect(bodyEntries[2]).to.not.have.property("userData");
  });

  it("round-trips a work order written at 30 beats per second too", function (): void {
    const world = createOrbitSkiffWorld();
    runOrbitSkiff(world, HZ_30, 30);
    world.ticket = ORBIT_SKIFF_TICKET;

    const json1 = Serializer.toJson(world);
    const restored = reattachBarges(Serializer.fromJson(json1) as OrbitSkiffWorld);

    expect(restored.ticket).equal(ORBIT_SKIFF_TICKET);
    expectState(restored, BEAT_30_30);
    expectHeavyMirrorsLight(restored);
    expectIdleParked(restored);
    expect(restored.lightBarge.getMass()).equal(LIGHT_MASS);
    expect(restored.heavyBarge.getMass()).equal(0.6400000000000001);

    // The restored world produces an identical work order again.
    expect(Serializer.toJson(restored)).to.deep.equal(json1);
  });
});
